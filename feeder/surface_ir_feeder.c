/*
 * surface_ir_feeder.c - Surface Go 1 OV7251 ip3y IR feeder (C11, single process)
 *
 * Clean-room implementation based on hardware facts and the in-project
 * reference surface_ir_led.py. No third-party code was copied.
 *
 * Safety invariant: whenever the process owns the I2C device with a verified
 * REVID, every exit path (normal, error, or handled signal) attempts to turn
 * WLED2 OFF before stopping capture and closing fds. SIGKILL cannot be caught;
 * the TPS68470 watchdog (~13 s) is the last-resort fallback.
 */

#define _GNU_SOURCE

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include "ip3y_unpack.h"

#ifndef PATH_MAX
#define PATH_MAX 4096
#endif

#define CAPTURE_SYSFS_DIR "/sys/class/video4linux"
#define CAPTURE_SYSFS_NAME "ipu3-cio2 2"
#define LOOPBACK_DEVICE "/dev/video20"
#define SYSFS_TP68470 "/sys/bus/i2c/devices/i2c-INT3472:05"

#define TPS68470_I2C_ADDR 0x4D
#define REVID_REG 0xFF
#define REVID_EXPECTED 0x21

#define WLEDSTAT_REG 0x29
#define WLEDSTAT_FAULT_MASK 0x60
#define WLED_REFRESH_REG 0x36
#define WLED_REFRESH_VALUE 0x0D

#define CAPTURE_FOURCC v4l2_fourcc('i', 'p', '3', 'y')
#define LOOPBACK_FOURCC v4l2_fourcc('B', 'G', 'R', '3')

#define MAX_BUFFERS 8
#define BUFFER_COUNT 4

#define PRE_LED_WARMUP_FRAMES 3
#define POST_LED_WARMUP_FRAMES 5

#define IDLE_READER_POLL_MS 250
#define STREAM_READER_POLL_MS 1000
#define READER_ABSENT_GRACE_MS 3000
#define LED_REFRESH_INTERVAL_MS 1500
#define CMD_TIMEOUT_CHECK_MS 100
#define WARMUP_FRAME_TIMEOUT_MS 2000
#define STREAM_FRAME_TIMEOUT_MS 2000
#define SERVICE_RETRY_MS 2000

#define LOCK_PATH_PRIMARY "/run/surface_ir_feeder.lock"
#define LOCK_PATH_FALLBACK "/tmp/surface_ir_feeder.lock"

static int g_verbose = 0;

static const uint8_t WLED_OFF_SEQUENCE[][2] = {
    {0x36, 0x18},
    {0x35, 0x00},
};
static const uint8_t WLED_ON_SEQUENCE[][2] = {
    {0x29, 0x01},
    {0x2D, 0x01},
    {0x35, 0x01},
    {0x36, 0x0D},
};

enum open_result {
    OR_OK = 0,
    OR_MISSING = 1,
    OR_FATAL = 2,
};

enum mode {
    MODE_NONE = 0,
    MODE_SERVICE,
    MODE_FOREGROUND,
    MODE_STATUS,
    MODE_CHECK,
    MODE_UNPACK,
    MODE_BENCHMARK,
};

enum session_result {
    SESS_OK = 0,
    SESS_READER_GONE,
    SESS_MAX_FRAMES,
    SESS_SIGNAL,
    SESS_TIMEOUT,
    SESS_FAULT,
    SESS_CAPTURE_ERROR,
    SESS_LOOPBACK_FATAL,
    SESS_OFF_FAILED,
};

typedef struct {
    enum mode mode;
    int once;
    double timeout_secs;
    long long max_frames;
    long long iters;
    int iters_given;
    int verbose;
    const char *unpack_in;
    const char *unpack_out;
    const char *bench_file;
} Options;

typedef struct {
    int fd;
    int verified;
    int on;
    int off_unknown;
    uint8_t revid;
    char path[PATH_MAX];
} Led;

typedef struct {
    int fd;
    char path[PATH_MAX];
    uint8_t *bufs[MAX_BUFFERS];
    size_t lengths[MAX_BUFFERS];
    struct v4l2_plane planes[MAX_BUFFERS][1];
    struct v4l2_plane dq_plane[1];
    unsigned int count;
    int streaming;
} CaptureDev;

typedef struct {
    int fd;
    uint8_t *bufs[MAX_BUFFERS];
    size_t lengths[MAX_BUFFERS];
    unsigned int count;
    int streaming;
} LoopbackDev;

typedef struct {
    Led *led;
    const Options *opt;
    int64_t deadline_ms;
    int64_t last_refresh_ms;
    int64_t next_reader_check_ms;
    int64_t absent_since_ms;
    int reader_present;
    dev_t loop_target;
    CaptureDev *cap;
    int64_t started_ms;
} Session;

/* ------------------------------------------------------------------------- */
/* Small utilities                                                           */
/* ------------------------------------------------------------------------- */

static void errmsg(const char *fmt, ...)
{
    va_list ap;
    fputs("surface_ir_feeder: error: ", stderr);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static void warnmsg(const char *fmt, ...)
{
    va_list ap;
    fputs("surface_ir_feeder: warning: ", stderr);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static void infomsg(const char *fmt, ...)
{
    va_list ap;
    fputs("surface_ir_feeder: info: ", stderr);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static int64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + (int64_t)(ts.tv_nsec / 1000000L);
}

static int read_sysfs_trimmed(const char *path, char *buf, size_t buflen)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return -1;
    }
    size_t got = 0;
    while (got + 1 < buflen) {
        ssize_t n = read(fd, buf + got, buflen - 1 - got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            close(fd);
            return -1;
        }
        if (n == 0) {
            break;
        }
        got += (size_t)n;
    }
    close(fd);
    buf[got] = '\0';
    while (got > 0 && isspace((unsigned char)buf[got - 1])) {
        buf[--got] = '\0';
    }
    return 0;
}

/*
 * Device numbering is not stable across reboots, so resolve the OV7251 CIO2
 * capture node by its sysfs name "ipu3-cio2 2" and verify it is a char device.
 */
static int find_capture_device(char *out, size_t outlen, char *err,
                               size_t errlen)
{
    DIR *d = opendir(CAPTURE_SYSFS_DIR);
    if (d == NULL) {
        snprintf(err, errlen, "cannot open %s: %.100s", CAPTURE_SYSFS_DIR,
                 strerror(errno));
        return OR_FATAL;
    }
    char found[PATH_MAX] = "";
    char matched_dev[PATH_MAX] = "";
    int matched_but_not_char = 0;
    int valid_count = 0;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strncmp(de->d_name, "video", 5) != 0 ||
            de->d_name[5] == '\0') {
            continue;
        }
        int numeric = 1;
        for (const char *p = de->d_name + 5; *p != '\0'; p++) {
            if (!isdigit((unsigned char)*p)) {
                numeric = 0;
                break;
            }
        }
        if (!numeric) {
            continue;
        }
        char namepath[PATH_MAX];
        int n = snprintf(namepath, sizeof(namepath), "%s/%s/name",
                         CAPTURE_SYSFS_DIR, de->d_name);
        if (n < 0 || (size_t)n >= sizeof(namepath)) {
            continue;
        }
        char name[256];
        if (read_sysfs_trimmed(namepath, name, sizeof(name)) < 0) {
            continue;
        }
        if (strcmp(name, CAPTURE_SYSFS_NAME) != 0) {
            continue;
        }
        char devpath[PATH_MAX];
        n = snprintf(devpath, sizeof(devpath), "/dev/%s", de->d_name);
        if (n < 0 || (size_t)n >= sizeof(devpath)) {
            continue;
        }
        if (matched_dev[0] == '\0') {
            snprintf(matched_dev, sizeof(matched_dev), "%s", devpath);
        }
        struct stat st;
        if (stat(devpath, &st) < 0 || !S_ISCHR(st.st_mode)) {
            matched_but_not_char = 1;
            continue;
        }
        valid_count++;
        if (valid_count == 1) {
            snprintf(found, sizeof(found), "%s", devpath);
        } else {
            snprintf(err, errlen,
                     "multiple capture devices match sysfs name \"%s\": "
                     "%.200s and %.200s",
                     CAPTURE_SYSFS_NAME, found, devpath);
            closedir(d);
            return OR_FATAL;
        }
    }
    closedir(d);
    if (valid_count == 1) {
        int n = snprintf(out, outlen, "%s", found);
        if (n < 0 || (size_t)n >= outlen) {
            snprintf(err, errlen, "capture device path too long");
            return OR_FATAL;
        }
        return OR_OK;
    }
    if (matched_but_not_char && matched_dev[0] != '\0') {
        snprintf(err, errlen,
                 "capture node %.240s matches sysfs name \"%s\" but is "
                 "missing or not a character device",
                 matched_dev, CAPTURE_SYSFS_NAME);
        return OR_MISSING;
    }
    snprintf(err, errlen,
             "capture device not found: no /dev/videoN has sysfs name "
             "\"%s\" (%s/videoN/name)",
             CAPTURE_SYSFS_NAME, CAPTURE_SYSFS_DIR);
    return OR_MISSING;
}

static void fourcc_to_str(uint32_t f, char out[5])
{
    out[0] = (char)(f & 0xFFu);
    out[1] = (char)((f >> 8) & 0xFFu);
    out[2] = (char)((f >> 16) & 0xFFu);
    out[3] = (char)((f >> 24) & 0xFFu);
    out[4] = '\0';
    for (int i = 0; i < 4; i++) {
        if (!isprint((unsigned char)out[i])) {
            out[i] = '?';
        }
    }
}

static volatile sig_atomic_t g_signal = 0;

static const int HANDLED_SIGNALS[] = {SIGINT, SIGTERM, SIGHUP, SIGQUIT};

static void handle_signal(int sig)
{
    if (g_signal == 0) {
        g_signal = sig;
    }
}

static int install_signal_handlers(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    for (size_t i = 0; i < sizeof(HANDLED_SIGNALS) / sizeof(HANDLED_SIGNALS[0]);
         i++) {
        sigaddset(&sa.sa_mask, HANDLED_SIGNALS[i]);
    }
    sa.sa_flags = 0;
    for (size_t i = 0; i < sizeof(HANDLED_SIGNALS) / sizeof(HANDLED_SIGNALS[0]);
         i++) {
        if (sigaction(HANDLED_SIGNALS[i], &sa, NULL) < 0) {
            errmsg("sigaction(%d) failed: %s", HANDLED_SIGNALS[i],
                   strerror(errno));
            return -1;
        }
    }
    struct sigaction ign;
    memset(&ign, 0, sizeof(ign));
    ign.sa_handler = SIG_IGN;
    sigemptyset(&ign.sa_mask);
    if (sigaction(SIGPIPE, &ign, NULL) < 0) {
        errmsg("sigaction(SIGPIPE) failed: %s", strerror(errno));
        return -1;
    }
    return 0;
}

static void block_handled_signals(sigset_t *old)
{
    sigset_t set;
    sigemptyset(&set);
    for (size_t i = 0; i < sizeof(HANDLED_SIGNALS) / sizeof(HANDLED_SIGNALS[0]);
         i++) {
        sigaddset(&set, HANDLED_SIGNALS[i]);
    }
    sigprocmask(SIG_BLOCK, &set, old);
}

static void restore_sigmask(const sigset_t *old)
{
    sigprocmask(SIG_SETMASK, old, NULL);
}

static void sleep_ms_interruptible(int ms)
{
    int64_t end = mono_ms() + ms;
    while (g_signal == 0) {
        int64_t rem = end - mono_ms();
        if (rem <= 0) {
            break;
        }
        int slice = rem > 50 ? 50 : (int)rem;
        struct timespec ts;
        ts.tv_sec = slice / 1000;
        ts.tv_nsec = (long)(slice % 1000) * 1000000L;
        nanosleep(&ts, NULL);
    }
}

/* ------------------------------------------------------------------------- */
/* I2C + TPS68470 WLED2                                                      */
/* ------------------------------------------------------------------------- */

static int i2c_write_reg_fd(int fd, uint8_t reg, uint8_t value)
{
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = value;
    struct i2c_msg msg;
    memset(&msg, 0, sizeof(msg));
    msg.addr = TPS68470_I2C_ADDR;
    msg.flags = 0;
    msg.len = 2;
    msg.buf = buf;
    struct i2c_rdwr_ioctl_data data;
    memset(&data, 0, sizeof(data));
    data.msgs = &msg;
    data.nmsgs = 1;
    int ret;
    do {
        ret = ioctl(fd, I2C_RDWR, &data);
    } while (ret < 0 && errno == EINTR);
    if (ret < 0) {
        return -1;
    }
    if (ret != 1) {
        errno = EIO;
        return -1;
    }
    return 0;
}

static int i2c_read_reg_fd(int fd, uint8_t reg, uint8_t *value)
{
    uint8_t regbuf[1];
    regbuf[0] = reg;
    uint8_t valbuf[1];
    valbuf[0] = 0;
    struct i2c_msg msgs[2];
    memset(msgs, 0, sizeof(msgs));
    msgs[0].addr = TPS68470_I2C_ADDR;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = regbuf;
    msgs[1].addr = TPS68470_I2C_ADDR;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = 1;
    msgs[1].buf = valbuf;
    struct i2c_rdwr_ioctl_data data;
    memset(&data, 0, sizeof(data));
    data.msgs = msgs;
    data.nmsgs = 2;
    int ret;
    do {
        ret = ioctl(fd, I2C_RDWR, &data);
    } while (ret < 0 && errno == EINTR);
    if (ret < 0) {
        return -1;
    }
    if (ret != 2) {
        errno = EIO;
        return -1;
    }
    *value = valbuf[0];
    return 0;
}

static int resolve_i2c_path(char *out, size_t outlen, char *err,
                            size_t errlen)
{
    struct stat st;
    if (stat(SYSFS_TP68470, &st) < 0) {
        int e = errno;
        if (e == ENOENT || e == ENOTDIR) {
            snprintf(err, errlen, "TPS68470 sysfs entry not found: %s (%s)",
                     SYSFS_TP68470, strerror(e));
            return OR_MISSING;
        }
        snprintf(err, errlen, "cannot stat %s: %s", SYSFS_TP68470,
                 strerror(e));
        return OR_FATAL;
    }

    char *resolved = realpath(SYSFS_TP68470 "/..", NULL);
    if (resolved == NULL) {
        int e = errno;
        if (e == ENOENT || e == ENOTDIR) {
            snprintf(err, errlen, "cannot resolve TPS68470 I2C bus (%s/..): %s",
                     SYSFS_TP68470, strerror(e));
            return OR_MISSING;
        }
        snprintf(err, errlen, "cannot resolve TPS68470 I2C bus (%s/..): %s",
                 SYSFS_TP68470, strerror(e));
        return OR_FATAL;
    }

    const char *base = strrchr(resolved, '/');
    base = (base != NULL) ? base + 1 : resolved;
    if (strncmp(base, "i2c-", 4) != 0 || base[4] == '\0') {
        snprintf(err, errlen, "unexpected TPS68470 parent bus name: %s "
                 "(expected i2c-N)", resolved);
        free(resolved);
        return OR_FATAL;
    }
    for (const char *p = base + 4; *p != '\0'; p++) {
        if (!isdigit((unsigned char)*p)) {
            snprintf(err, errlen, "unexpected TPS68470 parent bus name: %s "
                     "(expected i2c-N)", resolved);
            free(resolved);
            return OR_FATAL;
        }
    }
    errno = 0;
    char *endp = NULL;
    long bus = strtol(base + 4, &endp, 10);
    if (errno != 0 || endp == base + 4 || *endp != '\0' || bus < 0 ||
        bus > INT_MAX) {
        snprintf(err, errlen, "cannot parse TPS68470 I2C bus number: %s",
                 resolved);
        free(resolved);
        return OR_FATAL;
    }
    int n = snprintf(out, outlen, "/dev/i2c-%ld", bus);
    free(resolved);
    if (n < 0 || (size_t)n >= outlen) {
        snprintf(err, errlen, "I2C device path too long");
        return OR_FATAL;
    }
    return OR_OK;
}

/*
 * Read-only open + REVID verification. No register write occurs here.
 */
static int led_open_attempt(Led *led, char *err, size_t errlen)
{
    led->fd = -1;
    led->verified = 0;
    led->on = 0;
    led->off_unknown = 0;
    led->revid = 0;

    char path[PATH_MAX];
    int r = resolve_i2c_path(path, sizeof(path), err, errlen);
    if (r != OR_OK) {
        return r;
    }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        int e = errno;
        if (e == ENOENT || e == ENODEV) {
            snprintf(err, errlen, "I2C device %.240s not found: %.100s", path,
                     strerror(e));
            return OR_MISSING;
        }
        if (e == EACCES || e == EPERM) {
            snprintf(err, errlen,
                     "cannot open I2C device %.240s: %.100s (run as root or "
                     "with sudo for foreground mode)",
                     path, strerror(e));
        } else {
            snprintf(err, errlen, "cannot open I2C device %.240s: %.100s",
                     path, strerror(e));
        }
        return OR_FATAL;
    }

    uint8_t revid = 0;
    if (i2c_read_reg_fd(fd, REVID_REG, &revid) < 0) {
        int e = errno;
        close(fd);
        snprintf(err, errlen,
                 "failed to read TPS68470 REVID from %.240s (addr=0x%02x): "
                 "%.100s",
                 path, TPS68470_I2C_ADDR, strerror(e));
        return OR_FATAL;
    }
    if (revid != REVID_EXPECTED) {
        close(fd);
        snprintf(err, errlen,
                 "TPS68470 REVID mismatch: read 0x%02x, expected 0x%02x "
                 "(%.240s addr=0x%02x)",
                 revid, REVID_EXPECTED, path, TPS68470_I2C_ADDR);
        return OR_FATAL;
    }

    led->fd = fd;
    led->revid = revid;
    led->verified = 1;
    snprintf(led->path, sizeof(led->path), "%s", path);
    return OR_OK;
}

static int led_write_off_sequence(Led *led)
{
    int first_err = 0;
    if (led->fd < 0 || !led->verified) {
        errmsg("refusing LED OFF write: I2C device not open/verified");
        return -1;
    }
    for (size_t i = 0;
         i < sizeof(WLED_OFF_SEQUENCE) / sizeof(WLED_OFF_SEQUENCE[0]); i++) {
        uint8_t reg = WLED_OFF_SEQUENCE[i][0];
        uint8_t val = WLED_OFF_SEQUENCE[i][1];
        if (i2c_write_reg_fd(led->fd, reg, val) < 0) {
            errmsg("WLED2 OFF write failed (reg=0x%02x value=0x%02x): %s",
                   reg, val, strerror(errno));
            first_err = 1;
        }
    }
    return first_err ? -1 : 0;
}

static int led_off(Led *led)
{
    if (led->fd < 0 || !led->verified) {
        led->off_unknown = 1;
        return -1;
    }
    int rc = led_write_off_sequence(led);
    if (rc < 0) {
        /* OFF is not confirmed; callers must treat this as process-fatal. */
        led->off_unknown = 1;
        errmsg("WLED2 OFF failed (both OFF registers were attempted)");
        return -1;
    }
    led->on = 0;
    led->off_unknown = 0;
    return 0;
}

/*
 * OFF-first, then ON sequence, then WLEDSTAT fault check. On any failure or
 * fault, both OFF registers are attempted again before returning -1.
 */
static int led_on(Led *led, uint8_t *status_out)
{
    if (led->fd < 0 || !led->verified) {
        errmsg("refusing LED ON: I2C device not open/verified");
        return -1;
    }
    led->on = 0;
    if (led_write_off_sequence(led) < 0) {
        led->off_unknown = 1;
        errmsg("LED ON aborted: initial OFF sequence failed");
        return -1;
    }
    led->off_unknown = 0;
    for (size_t i = 0;
         i < sizeof(WLED_ON_SEQUENCE) / sizeof(WLED_ON_SEQUENCE[0]); i++) {
        uint8_t reg = WLED_ON_SEQUENCE[i][0];
        uint8_t val = WLED_ON_SEQUENCE[i][1];
        if (i2c_write_reg_fd(led->fd, reg, val) < 0) {
            errmsg("WLED2 ON write failed (reg=0x%02x value=0x%02x): %s",
                   reg, val, strerror(errno));
            if (led_write_off_sequence(led) < 0) {
                led->off_unknown = 1;
                errmsg("WLED2 OFF after ON failure also failed");
            } else {
                led->off_unknown = 0;
            }
            return -1;
        }
    }
    uint8_t status = 0;
    if (i2c_read_reg_fd(led->fd, WLEDSTAT_REG, &status) < 0) {
        errmsg("WLEDSTAT (0x%02x) read failed after LED ON: %s",
               WLEDSTAT_REG, strerror(errno));
        if (led_write_off_sequence(led) < 0) {
            led->off_unknown = 1;
            errmsg("WLED2 OFF after WLEDSTAT read failure also failed");
        } else {
            led->off_unknown = 0;
        }
        return -1;
    }
    if ((status & WLEDSTAT_FAULT_MASK) != 0) {
        errmsg("WLEDSTAT(0x29)=0x%02x: fault bits 0x%02x set; turning LED OFF",
               status, WLEDSTAT_FAULT_MASK);
        if (led_write_off_sequence(led) < 0) {
            led->off_unknown = 1;
            errmsg("WLED2 OFF after fault detection also failed");
        } else {
            led->off_unknown = 0;
        }
        return -1;
    }
    led->on = 1;
    led->off_unknown = 0;
    if (status_out != NULL) {
        *status_out = status;
    }
    return 0;
}

static int led_refresh_health(Led *led)
{
    if (led->fd < 0 || !led->verified) {
        errmsg("LED health check: I2C device not open/verified");
        return -1;
    }
    if (i2c_write_reg_fd(led->fd, WLED_REFRESH_REG,
                         WLED_REFRESH_VALUE) < 0) {
        errmsg("WLED2 refresh write (0x%02x=0x%02x) failed: %s",
               WLED_REFRESH_REG, WLED_REFRESH_VALUE, strerror(errno));
        return -1;
    }
    uint8_t status = 0;
    if (i2c_read_reg_fd(led->fd, WLEDSTAT_REG, &status) < 0) {
        errmsg("WLEDSTAT (0x%02x) read failed during refresh: %s",
               WLEDSTAT_REG, strerror(errno));
        return -1;
    }
    if ((status & WLEDSTAT_FAULT_MASK) != 0) {
        errmsg("WLEDSTAT(0x29)=0x%02x: fault bits 0x%02x set during refresh",
               status, WLEDSTAT_FAULT_MASK);
        return -1;
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/* V4L2 helpers                                                              */
/* ------------------------------------------------------------------------- */

static int v4l2_ioctl(int fd, unsigned long req, void *arg)
{
    int ret;
    do {
        ret = ioctl(fd, req, arg);
    } while (ret < 0 && errno == EINTR && g_signal == 0);
    return ret;
}

static void capture_close(CaptureDev *c)
{
    if (c == NULL) {
        return;
    }
    if (c->fd >= 0) {
        if (c->streaming) {
            enum v4l2_buf_type type =
                V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            if (v4l2_ioctl(c->fd, VIDIOC_STREAMOFF, &type) < 0) {
                warnmsg("capture VIDIOC_STREAMOFF failed: %s",
                        strerror(errno));
            }
            c->streaming = 0;
        }
        for (unsigned int i = 0; i < c->count && i < MAX_BUFFERS; i++) {
            if (c->bufs[i] != NULL) {
                munmap(c->bufs[i], c->lengths[i]);
                c->bufs[i] = NULL;
                c->lengths[i] = 0;
            }
        }
        close(c->fd);
        c->fd = -1;
    }
    c->count = 0;
}

static void loopback_close(LoopbackDev *o)
{
    if (o == NULL) {
        return;
    }
    if (o->fd >= 0) {
        if (o->streaming) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
            if (v4l2_ioctl(o->fd, VIDIOC_STREAMOFF, &type) < 0) {
                warnmsg("loopback VIDIOC_STREAMOFF failed: %s",
                        strerror(errno));
            }
            o->streaming = 0;
        }
        for (unsigned int i = 0; i < o->count && i < MAX_BUFFERS; i++) {
            if (o->bufs[i] != NULL) {
                munmap(o->bufs[i], o->lengths[i]);
                o->bufs[i] = NULL;
                o->lengths[i] = 0;
            }
        }
        close(o->fd);
        o->fd = -1;
    }
    o->count = 0;
}

static int capture_open(CaptureDev *c)
{
    memset(c, 0, sizeof(*c));
    c->fd = -1;

    char err[512];
    int r = find_capture_device(c->path, sizeof(c->path), err, sizeof(err));
    if (r != OR_OK) {
        errmsg("%s", err);
        return r;
    }
    if (g_verbose) {
        infomsg("capture device resolved: %s (sysfs name \"%s\")", c->path,
                CAPTURE_SYSFS_NAME);
    }

    c->fd = open(c->path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (c->fd < 0) {
        int e = errno;
        if (e == ENOENT || e == ENODEV) {
            errmsg("capture device %s not found: %s", c->path, strerror(e));
            return OR_MISSING;
        }
        errmsg("cannot open capture device %s: %s", c->path, strerror(e));
        return OR_FATAL;
    }

    struct v4l2_capability cap;
    memset(&cap, 0, sizeof(cap));
    if (v4l2_ioctl(c->fd, VIDIOC_QUERYCAP, &cap) < 0) {
        errmsg("capture VIDIOC_QUERYCAP failed on %s: %s", c->path,
               strerror(errno));
        goto fail;
    }
    if ((cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE) == 0 &&
        (cap.device_caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) == 0) {
        errmsg("capture device %s does not advertise "
               "V4L2_CAP_VIDEO_CAPTURE_MPLANE (expected Video Capture "
               "Multiplanar)",
               c->path);
        goto fail;
    }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = IP3Y_WIDTH;
    fmt.fmt.pix_mp.height = IP3Y_HEIGHT;
    fmt.fmt.pix_mp.pixelformat = CAPTURE_FOURCC;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    fmt.fmt.pix_mp.plane_fmt[0].bytesperline = IP3Y_STRIDE;
    fmt.fmt.pix_mp.plane_fmt[0].sizeimage = IP3Y_FRAME_SIZE;
    if (v4l2_ioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
        errmsg("capture VIDIOC_S_FMT (MPLANE) failed on %s: %s",
               c->path, strerror(errno));
        goto fail;
    }
    {
        char fcc[5];
        fourcc_to_str(fmt.fmt.pix_mp.pixelformat, fcc);
        if (fmt.fmt.pix_mp.width != IP3Y_WIDTH ||
            fmt.fmt.pix_mp.height != IP3Y_HEIGHT ||
            fmt.fmt.pix_mp.pixelformat != CAPTURE_FOURCC ||
            fmt.fmt.pix_mp.num_planes != 1 ||
            fmt.fmt.pix_mp.plane_fmt[0].bytesperline != IP3Y_STRIDE ||
            fmt.fmt.pix_mp.plane_fmt[0].sizeimage != IP3Y_FRAME_SIZE) {
            errmsg("capture negotiated MPLANE format mismatch: %ux%u "
                   "fourcc=%s planes=%u plane0_bytesperline=%u "
                   "plane0_sizeimage=%u (expected %dx%d fourcc=ip3y planes=1 "
                   "plane0_bytesperline=%d plane0_sizeimage=%d)",
                   fmt.fmt.pix_mp.width, fmt.fmt.pix_mp.height, fcc,
                   fmt.fmt.pix_mp.num_planes,
                   fmt.fmt.pix_mp.plane_fmt[0].bytesperline,
                   fmt.fmt.pix_mp.plane_fmt[0].sizeimage,
                   IP3Y_WIDTH, IP3Y_HEIGHT, IP3Y_STRIDE, IP3Y_FRAME_SIZE);
            goto fail;
        }
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = BUFFER_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (v4l2_ioctl(c->fd, VIDIOC_REQBUFS, &req) < 0) {
        errmsg("capture VIDIOC_REQBUFS (MPLANE) failed: %s",
               strerror(errno));
        goto fail;
    }
    if (req.count == 0 || req.count > MAX_BUFFERS) {
        errmsg("capture VIDIOC_REQBUFS returned invalid count %u",
               req.count);
        goto fail;
    }
    c->count = req.count;

    for (unsigned int i = 0; i < c->count; i++) {
        struct v4l2_buffer qb;
        memset(c->planes[i], 0, sizeof(c->planes[i]));
        memset(&qb, 0, sizeof(qb));
        qb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        qb.memory = V4L2_MEMORY_MMAP;
        qb.index = i;
        qb.length = 1;
        qb.m.planes = c->planes[i];
        if (v4l2_ioctl(c->fd, VIDIOC_QUERYBUF, &qb) < 0) {
            errmsg("capture VIDIOC_QUERYBUF(%u) failed: %s", i,
                   strerror(errno));
            goto fail;
        }
        uint32_t plane_len = c->planes[i][0].length;
        if (plane_len < IP3Y_FRAME_SIZE) {
            errmsg("capture plane 0 buffer %u length %u is smaller than "
                   "frame size %d",
                   i, plane_len, IP3Y_FRAME_SIZE);
            goto fail;
        }
        void *p = mmap(NULL, plane_len, PROT_READ | PROT_WRITE, MAP_SHARED,
                       c->fd, (off_t)c->planes[i][0].m.mem_offset);
        if (p == MAP_FAILED) {
            errmsg("capture mmap(%u) failed: %s", i, strerror(errno));
            goto fail;
        }
        c->bufs[i] = (uint8_t *)p;
        c->lengths[i] = plane_len;
        memset(&qb, 0, sizeof(qb));
        qb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        qb.memory = V4L2_MEMORY_MMAP;
        qb.index = i;
        qb.length = 1;
        qb.m.planes = c->planes[i];
        if (v4l2_ioctl(c->fd, VIDIOC_QBUF, &qb) < 0) {
            errmsg("capture VIDIOC_QBUF(%u) failed: %s", i,
                   strerror(errno));
            goto fail;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (v4l2_ioctl(c->fd, VIDIOC_STREAMON, &type) < 0) {
        errmsg("capture VIDIOC_STREAMON failed: %s", strerror(errno));
        goto fail;
    }
    c->streaming = 1;
    return OR_OK;

fail:
    capture_close(c);
    return OR_FATAL;
}

/*
 * Open/configure loopback writer first (before any reader) with BGR24
 * 640x480 and start output streaming idle. Only the initial empty buffer
 * queue is submitted; no pixel frames are written until a session starts.
 */
static int loopback_open(LoopbackDev *o)
{
    memset(o, 0, sizeof(*o));
    o->fd = -1;

    o->fd = open(LOOPBACK_DEVICE, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (o->fd < 0) {
        int e = errno;
        if (e == ENOENT || e == ENODEV || e == ENXIO) {
            errmsg("loopback device %s not found: %s", LOOPBACK_DEVICE,
                   strerror(e));
            return OR_MISSING;
        }
        errmsg("cannot open loopback device %s: %s", LOOPBACK_DEVICE,
               strerror(e));
        return OR_FATAL;
    }

    struct v4l2_capability cap;
    memset(&cap, 0, sizeof(cap));
    if (v4l2_ioctl(o->fd, VIDIOC_QUERYCAP, &cap) < 0) {
        errmsg("loopback VIDIOC_QUERYCAP failed on %s: %s", LOOPBACK_DEVICE,
               strerror(errno));
        goto fail;
    }
    if ((cap.capabilities & V4L2_CAP_VIDEO_OUTPUT) == 0 &&
        (cap.device_caps & V4L2_CAP_VIDEO_OUTPUT) == 0) {
        errmsg("loopback device %s is not a video output device "
               "(writer must open %s first when exclusive_caps=1)",
               LOOPBACK_DEVICE, LOOPBACK_DEVICE);
        goto fail;
    }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width = BGR_WIDTH;
    fmt.fmt.pix.height = BGR_HEIGHT;
    fmt.fmt.pix.pixelformat = LOOPBACK_FOURCC;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    fmt.fmt.pix.bytesperline = BGR_BYTES_PER_LINE;
    fmt.fmt.pix.sizeimage = BGR_FRAME_SIZE;
    if (v4l2_ioctl(o->fd, VIDIOC_S_FMT, &fmt) < 0) {
        errmsg("loopback VIDIOC_S_FMT failed on %s: %s", LOOPBACK_DEVICE,
               strerror(errno));
        goto fail;
    }
    {
        char fcc[5];
        fourcc_to_str(fmt.fmt.pix.pixelformat, fcc);
        if (fmt.fmt.pix.width != BGR_WIDTH ||
            fmt.fmt.pix.height != BGR_HEIGHT ||
            fmt.fmt.pix.pixelformat != LOOPBACK_FOURCC ||
            fmt.fmt.pix.bytesperline != BGR_BYTES_PER_LINE ||
            fmt.fmt.pix.sizeimage != BGR_FRAME_SIZE) {
            errmsg("loopback negotiated format mismatch: %ux%u fourcc=%s "
                   "bytesperline=%u sizeimage=%u (expected %dx%d fourcc=BGR3 "
                   "bytesperline=%d sizeimage=%d)",
                   fmt.fmt.pix.width, fmt.fmt.pix.height, fcc,
                   fmt.fmt.pix.bytesperline, fmt.fmt.pix.sizeimage,
                   BGR_WIDTH, BGR_HEIGHT, BGR_BYTES_PER_LINE,
                   BGR_FRAME_SIZE);
            goto fail;
        }
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = BUFFER_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    req.memory = V4L2_MEMORY_MMAP;
    if (v4l2_ioctl(o->fd, VIDIOC_REQBUFS, &req) < 0) {
        errmsg("loopback VIDIOC_REQBUFS failed: %s", strerror(errno));
        goto fail;
    }
    if (req.count == 0 || req.count > MAX_BUFFERS) {
        errmsg("loopback VIDIOC_REQBUFS returned invalid count %u",
               req.count);
        goto fail;
    }
    o->count = req.count;

    for (unsigned int i = 0; i < o->count; i++) {
        struct v4l2_buffer qb;
        memset(&qb, 0, sizeof(qb));
        qb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        qb.memory = V4L2_MEMORY_MMAP;
        qb.index = i;
        if (v4l2_ioctl(o->fd, VIDIOC_QUERYBUF, &qb) < 0) {
            errmsg("loopback VIDIOC_QUERYBUF(%u) failed: %s", i,
                   strerror(errno));
            goto fail;
        }
        if (qb.length < BGR_FRAME_SIZE) {
            errmsg("loopback buffer %u length %u is smaller than frame size %d",
                   i, qb.length, BGR_FRAME_SIZE);
            goto fail;
        }
        void *p = mmap(NULL, qb.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                       o->fd, (off_t)qb.m.offset);
        if (p == MAP_FAILED) {
            errmsg("loopback mmap(%u) failed: %s", i, strerror(errno));
            goto fail;
        }
        o->bufs[i] = (uint8_t *)p;
        o->lengths[i] = qb.length;
        memset(o->bufs[i], 0, BGR_FRAME_SIZE);
        memset(&qb, 0, sizeof(qb));
        qb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        qb.memory = V4L2_MEMORY_MMAP;
        qb.index = i;
        qb.bytesused = BGR_FRAME_SIZE;
        if (v4l2_ioctl(o->fd, VIDIOC_QBUF, &qb) < 0) {
            errmsg("loopback VIDIOC_QBUF(%u) failed: %s", i,
                   strerror(errno));
            goto fail;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    if (v4l2_ioctl(o->fd, VIDIOC_STREAMON, &type) < 0) {
        errmsg("loopback VIDIOC_STREAMON failed: %s", strerror(errno));
        goto fail;
    }
    o->streaming = 1;
    return OR_OK;

fail:
    loopback_close(o);
    return OR_FATAL;
}

/* ------------------------------------------------------------------------- */
/* Reader detection via /proc/<pid>/fd/<n>                                   */
/* ------------------------------------------------------------------------- */

static int count_device_openers(dev_t target)
{
    DIR *pd = opendir("/proc");
    if (pd == NULL) {
        errmsg("cannot open /proc for reader detection: %s",
               strerror(errno));
        return -1;
    }
    pid_t self = getpid();
    int count = 0;
    struct dirent *de;
    while ((de = readdir(pd)) != NULL) {
        if (!isdigit((unsigned char)de->d_name[0])) {
            continue;
        }
        char *endp = NULL;
        errno = 0;
        long pid = strtol(de->d_name, &endp, 10);
        if (errno != 0 || endp == de->d_name || *endp != '\0' ||
            pid <= 0 || pid == (long)self) {
            continue;
        }
        char fddir[PATH_MAX];
        int n = snprintf(fddir, sizeof(fddir), "/proc/%ld/fd", pid);
        if (n < 0 || (size_t)n >= sizeof(fddir)) {
            continue;
        }
        DIR *fd = opendir(fddir);
        if (fd == NULL) {
            continue;
        }
        struct dirent *fe;
        while ((fe = readdir(fd)) != NULL) {
            if (fe->d_name[0] == '.') {
                continue;
            }
            char linkpath[PATH_MAX];
            n = snprintf(linkpath, sizeof(linkpath), "%s/%s", fddir,
                         fe->d_name);
            if (n < 0 || (size_t)n >= sizeof(linkpath)) {
                continue;
            }
            struct stat st;
            if (stat(linkpath, &st) == 0 && S_ISCHR(st.st_mode) &&
                st.st_rdev == target) {
                count++;
            }
        }
        closedir(fd);
    }
    closedir(pd);
    return count;
}

/* ------------------------------------------------------------------------- */
/* Session management                                                        */
/* ------------------------------------------------------------------------- */

static int session_service(Session *s)
{
    if (g_signal != 0) {
        return SESS_SIGNAL;
    }
    int64_t now = mono_ms();
    if (s->opt->timeout_secs > 0.0 && now >= s->deadline_ms) {
        return SESS_TIMEOUT;
    }
    if (s->led->on &&
        now - s->last_refresh_ms >= LED_REFRESH_INTERVAL_MS) {
        if (led_refresh_health(s->led) < 0) {
            return SESS_FAULT;
        }
        s->last_refresh_ms = mono_ms();
        if (g_verbose) {
            infomsg("WLED2 refresh OK (0x36=0x0d) and WLEDSTAT 0x29 clean");
        }
    }
    if (now >= s->next_reader_check_ms) {
        int cnt = count_device_openers(s->loop_target);
        if (cnt < 0) {
            return SESS_CAPTURE_ERROR;
        }
        if (cnt > 0) {
            s->reader_present = 1;
            s->absent_since_ms = -1;
        } else {
            s->reader_present = 0;
            if (s->absent_since_ms < 0) {
                s->absent_since_ms = now;
            } else if (now - s->absent_since_ms >=
                       READER_ABSENT_GRACE_MS) {
                if (g_verbose) {
                    infomsg("reader absent for ~3s; ending session");
                }
                return SESS_READER_GONE;
            }
        }
        s->next_reader_check_ms = now + STREAM_READER_POLL_MS;
    }
    return SESS_OK;
}

static int capture_try_dequeue(CaptureDev *c, struct v4l2_buffer *buf)
{
    memset(c->dq_plane, 0, sizeof(c->dq_plane));
    memset(buf, 0, sizeof(*buf));
    buf->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf->memory = V4L2_MEMORY_MMAP;
    buf->length = 1;
    buf->m.planes = c->dq_plane;
    int ret = v4l2_ioctl(c->fd, VIDIOC_DQBUF, buf);
    if (ret < 0) {
        if (errno == EAGAIN || errno == EINTR) {
            return 1;
        }
        errmsg("capture VIDIOC_DQBUF failed: %s", strerror(errno));
        return -1;
    }
    if (buf->index >= c->count || c->bufs[buf->index] == NULL ||
        c->lengths[buf->index] < IP3Y_FRAME_SIZE) {
        errmsg("capture dequeued invalid buffer index=%u length=%zu",
               buf->index, buf->index < MAX_BUFFERS
                                 ? c->lengths[buf->index]
                                 : (size_t)0);
        return -1;
    }
    if (buf->length < 1) {
        errmsg("capture DQBUF returned no planes (length=%u)", buf->length);
        return -1;
    }
    /*
     * Move the returned plane data into persistent per-buffer storage and
     * repoint buf->m.planes there, so the pointer remains valid for QBUF.
     */
    c->planes[buf->index][0] = c->dq_plane[0];
    buf->m.planes = c->planes[buf->index];
    buf->length = 1;
    if (c->planes[buf->index][0].bytesused < IP3Y_FRAME_SIZE) {
        errmsg("capture frame short: plane0 bytesused=%u < frame size %d",
               c->planes[buf->index][0].bytesused, IP3Y_FRAME_SIZE);
        return -1;
    }
    return 0;
}

static int capture_queue(CaptureDev *c, struct v4l2_buffer *buf)
{
    if (buf->index >= c->count || buf->index >= MAX_BUFFERS) {
        errmsg("capture QBUF invalid buffer index=%u", buf->index);
        return -1;
    }
    buf->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf->memory = V4L2_MEMORY_MMAP;
    buf->length = 1;
    buf->m.planes = c->planes[buf->index];
    if (v4l2_ioctl(c->fd, VIDIOC_QBUF, buf) < 0) {
        errmsg("capture VIDIOC_QBUF (MPLANE) failed: %s",
               strerror(errno));
        return -1;
    }
    return 0;
}

static int session_wait_capture(Session *s, struct v4l2_buffer *buf,
                                int timeout_ms, int *out_result)
{
    int64_t end = mono_ms() + timeout_ms;
    for (;;) {
        int sr = session_service(s);
        if (sr != SESS_OK) {
            *out_result = sr;
            return -1;
        }
        int64_t rem = end - mono_ms();
        if (rem <= 0) {
            errmsg("capture frame timeout after %d ms", timeout_ms);
            *out_result = SESS_CAPTURE_ERROR;
            return -1;
        }
        int wait_ms = rem > CMD_TIMEOUT_CHECK_MS ? CMD_TIMEOUT_CHECK_MS
                                                 : (int)rem;
        struct pollfd pfd;
        pfd.fd = s->cap->fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int pr = poll(&pfd, 1, wait_ms);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            errmsg("capture poll failed: %s", strerror(errno));
            *out_result = SESS_CAPTURE_ERROR;
            return -1;
        }
        if (pr == 0) {
            continue;
        }
        if ((pfd.revents & POLLIN) != 0) {
            int dr = capture_try_dequeue(s->cap, buf);
            if (dr == 0) {
                return 0;
            }
            if (dr > 0) {
                continue;
            }
            *out_result = SESS_CAPTURE_ERROR;
            return -1;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            errmsg("capture poll error events=0x%x", pfd.revents);
            *out_result = SESS_CAPTURE_ERROR;
            return -1;
        }
    }
}

/* Returns 0 on buffer acquired, 1 if no free buffer (drop frame), -1 error. */
static int loopback_try_dequeue(LoopbackDev *o, struct v4l2_buffer *buf)
{
    memset(buf, 0, sizeof(*buf));
    buf->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    buf->memory = V4L2_MEMORY_MMAP;
    int ret = v4l2_ioctl(o->fd, VIDIOC_DQBUF, buf);
    if (ret < 0) {
        if (errno == EAGAIN) {
            return 1;
        }
        if (errno == EINTR && g_signal == 0) {
            return 1;
        }
        errmsg("loopback VIDIOC_DQBUF failed: %s", strerror(errno));
        return -1;
    }
    if (buf->index >= o->count || o->bufs[buf->index] == NULL ||
        o->lengths[buf->index] < BGR_FRAME_SIZE) {
        errmsg("loopback dequeued invalid buffer index=%u", buf->index);
        return -1;
    }
    return 0;
}

static int loopback_queue_frame(LoopbackDev *o, struct v4l2_buffer *buf)
{
    buf->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    buf->memory = V4L2_MEMORY_MMAP;
    buf->bytesused = BGR_FRAME_SIZE;
    if (v4l2_ioctl(o->fd, VIDIOC_QBUF, buf) < 0) {
        errmsg("loopback VIDIOC_QBUF failed: %s", strerror(errno));
        return -1;
    }
    return 0;
}

static const char *session_result_name(int r)
{
    switch (r) {
    case SESS_OK:
        return "ok";
    case SESS_READER_GONE:
        return "reader-gone";
    case SESS_MAX_FRAMES:
        return "max-frames";
    case SESS_SIGNAL:
        return "signal";
    case SESS_TIMEOUT:
        return "timeout";
    case SESS_FAULT:
        return "led-fault-or-i2c-error";
    case SESS_CAPTURE_ERROR:
        return "capture-error";
    case SESS_LOOPBACK_FATAL:
        return "loopback-error";
    case SESS_OFF_FAILED:
        return "led-off-failed";
    default:
        return "unknown";
    }
}

/*
 * Run one lighting session. On every exit path this calls led_off() FIRST,
 * with handled signals blocked, then stops STREAMOFF capture and closes the
 * capture fd. Loopback stays open/streaming for idle wait unless the caller
 * exits the process.
 */
static int run_session(Led *led, LoopbackDev *out, const Options *opt,
                       dev_t loop_target, int64_t deadline_ms)
{
    CaptureDev cap;
    memset(&cap, 0, sizeof(cap));
    cap.fd = -1;

    if (capture_open(&cap) != OR_OK) {
        return SESS_CAPTURE_ERROR;
    }
    infomsg("capture device: %s (sysfs name \"%s\")", cap.path,
            CAPTURE_SYSFS_NAME);

    Session s;
    memset(&s, 0, sizeof(s));
    s.led = led;
    s.opt = opt;
    s.deadline_ms = deadline_ms;
    s.next_reader_check_ms = mono_ms() + STREAM_READER_POLL_MS;
    s.absent_since_ms = -1;
    s.reader_present = 1;
    s.loop_target = loop_target;
    s.cap = &cap;
    s.started_ms = mono_ms();

    int result = SESS_OK;
    long long frames_sent = 0;
    long long frames_dropped = 0;

    /* Warmup drain while LED is still OFF. */
    for (int i = 0; i < PRE_LED_WARMUP_FRAMES; i++) {
        struct v4l2_buffer buf;
        int sr = SESS_OK;
        if (session_wait_capture(&s, &buf, WARMUP_FRAME_TIMEOUT_MS,
                                 &sr) < 0) {
            result = sr;
            goto done;
        }
        if (capture_queue(&cap, &buf) < 0) {
            result = SESS_CAPTURE_ERROR;
            goto done;
        }
        if (g_verbose) {
            infomsg("pre-LED warmup frame %d/%d discarded", i + 1,
                    PRE_LED_WARMUP_FRAMES);
        }
    }

    {
        int sr = session_service(&s);
        if (sr != SESS_OK) {
            result = sr;
            goto done;
        }
    }

    {
        uint8_t status = 0;
        if (led_on(led, &status) < 0) {
            result = SESS_FAULT;
            goto done;
        }
        s.last_refresh_ms = mono_ms();
        infomsg("LED ON (WLED2 step 1 = fixed 32.5 mA): WLEDSTAT(0x29)=0x%02x",
                status);
    }

    /* Discard a few frames after LED ON to let exposure settle. */
    for (int i = 0; i < POST_LED_WARMUP_FRAMES; i++) {
        struct v4l2_buffer buf;
        int sr = SESS_OK;
        if (session_wait_capture(&s, &buf, WARMUP_FRAME_TIMEOUT_MS,
                                 &sr) < 0) {
            result = sr;
            goto done;
        }
        if (capture_queue(&cap, &buf) < 0) {
            result = SESS_CAPTURE_ERROR;
            goto done;
        }
        if (g_verbose) {
            infomsg("post-LED warmup frame %d/%d discarded", i + 1,
                    POST_LED_WARMUP_FRAMES);
        }
    }

    /* Streaming loop. */
    for (;;) {
        int sr = session_service(&s);
        if (sr != SESS_OK) {
            result = sr;
            break;
        }
        struct v4l2_buffer cbuf;
        if (session_wait_capture(&s, &cbuf, STREAM_FRAME_TIMEOUT_MS,
                                 &sr) < 0) {
            result = sr;
            break;
        }
        if (cap.lengths[cbuf.index] < IP3Y_FRAME_SIZE) {
            errmsg("capture buffer index=%u too small", cbuf.index);
            (void)capture_queue(&cap, &cbuf);
            result = SESS_CAPTURE_ERROR;
            break;
        }

        struct v4l2_buffer lbuf;
        int lr = loopback_try_dequeue(out, &lbuf);
        if (lr > 0) {
            /* No free loopback buffer: drop this frame instead of buffering. */
            frames_dropped++;
            if (capture_queue(&cap, &cbuf) < 0) {
                result = SESS_CAPTURE_ERROR;
                break;
            }
            continue;
        }
        if (lr < 0) {
            (void)capture_queue(&cap, &cbuf);
            result = SESS_LOOPBACK_FATAL;
            break;
        }

        uint64_t y10_sum = 0;
        uint64_t y8_sum = ip3y_unpack_to_bgr(cap.bufs[cbuf.index],
                                             out->bufs[lbuf.index],
                                             g_verbose ? &y10_sum : NULL);
        if (g_verbose) {
            double y10_mean =
                (double)y10_sum / (double)(IP3Y_WIDTH * IP3Y_HEIGHT);
            double y8_mean =
                (double)y8_sum / (double)(IP3Y_WIDTH * IP3Y_HEIGHT);
            infomsg("frame sent #%lld: Y10 mean=%.2f Y8/BGR mean=%.2f",
                    frames_sent + 1, y10_mean, y8_mean);
        }

        if (loopback_queue_frame(out, &lbuf) < 0) {
            (void)capture_queue(&cap, &cbuf);
            result = SESS_LOOPBACK_FATAL;
            break;
        }
        if (capture_queue(&cap, &cbuf) < 0) {
            result = SESS_CAPTURE_ERROR;
            break;
        }
        frames_sent++;
        if (opt->max_frames > 0 && frames_sent >= opt->max_frames) {
            result = SESS_MAX_FRAMES;
            break;
        }
    }

done:
    {
        sigset_t oldmask;
        block_handled_signals(&oldmask);
        int off_ok = 1;
        if (led->fd >= 0 && led->verified) {
            if (led_off(led) < 0) {
                off_ok = 0;
            }
        }
        capture_close(&cap);
        restore_sigmask(&oldmask);
        if (!off_ok) {
            /*
             * OFF could not be confirmed. Never return to idle waiting for a
             * new reader with the LED possibly ON: caller must exit and let
             * cleanup_all() make a second OFF attempt.
             */
            result = SESS_OFF_FAILED;
        }
    }

    if (g_verbose || frames_sent > 0 || result != SESS_READER_GONE) {
        infomsg("session ended (%s): sent=%lld dropped=%lld duration=%lld ms",
                session_result_name(result), frames_sent, frames_dropped,
                (long long)(mono_ms() - s.started_ms));
    }
    return result;
}

/* ------------------------------------------------------------------------- */
/* Full process cleanup                                                      */
/* ------------------------------------------------------------------------- */

static int cleanup_all(Led *led, CaptureDev *cap, LoopbackDev *out,
                       int lock_fd)
{
    sigset_t oldmask;
    block_handled_signals(&oldmask);
    (void)oldmask;
    int off_ok = 1;
    /* LED OFF strictly first. */
    if (led->fd >= 0 && led->verified) {
        if (led_off(led) < 0) {
            off_ok = 0;
            errmsg("final WLED2 OFF failed; TPS68470 watchdog is the fallback");
        }
    }
    capture_close(cap);
    loopback_close(out);
    if (led->fd >= 0) {
        close(led->fd);
        led->fd = -1;
    }
    led->verified = 0;
    if (lock_fd >= 0) {
        close(lock_fd);
    }
    return off_ok ? 0 : -1;
}

/* ------------------------------------------------------------------------- */
/* Locking                                                                   */
/* ------------------------------------------------------------------------- */

static int open_lock_candidate(const char *path)
{
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_NOCTTY,
                  0600);
    if (fd < 0) {
        errmsg("cannot open lock file %s (O_NOFOLLOW): %s", path,
               strerror(errno));
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) < 0) {
        errmsg("fstat(%s) for lock failed: %s", path, strerror(errno));
        close(fd);
        return -1;
    }
    if (!S_ISREG(st.st_mode)) {
        errmsg("lock path %s is not a regular file", path);
        close(fd);
        return -1;
    }
    if (st.st_uid != geteuid()) {
        errmsg("lock file %s owner uid=%u does not match euid=%u", path,
               (unsigned int)st.st_uid, (unsigned int)geteuid());
        close(fd);
        return -1;
    }
    return fd;
}

static int acquire_lock(char *path_out, size_t path_len)
{
    const char *used = LOCK_PATH_PRIMARY;
    int fd = open_lock_candidate(LOCK_PATH_PRIMARY);
    if (fd < 0) {
        if (geteuid() == 0) {
            errmsg("refusing /tmp lock fallback for root; failing closed");
            return -1;
        }
        warnmsg("primary lock unavailable; non-root falling back to %s",
                LOCK_PATH_FALLBACK);
        used = LOCK_PATH_FALLBACK;
        fd = open_lock_candidate(LOCK_PATH_FALLBACK);
        if (fd < 0) {
            return -1;
        }
    }
    int ret;
    do {
        ret = flock(fd, LOCK_EX | LOCK_NB);
    } while (ret < 0 && errno == EINTR);
    if (ret < 0) {
        if (errno == EWOULDBLOCK || errno == EAGAIN) {
            errmsg("another surface_ir_feeder instance holds %s", used);
        } else {
            errmsg("flock(%s) failed: %s", used, strerror(errno));
        }
        close(fd);
        return -1;
    }
    snprintf(path_out, path_len, "%s", used);
    return fd;
}

/* ------------------------------------------------------------------------- */
/* Service / foreground daemon loop                                          */
/* ------------------------------------------------------------------------- */

static int parse_positive_int(const char *s, long long *out)
{
    if (s == NULL || *s == '\0') {
        return -1;
    }
    errno = 0;
    char *endp = NULL;
    long long v = strtoll(s, &endp, 10);
    if (errno != 0 || endp == s || *endp != '\0' || v <= 0) {
        return -1;
    }
    *out = v;
    return 0;
}

static int parse_positive_double(const char *s, double *out)
{
    if (s == NULL || *s == '\0') {
        return -1;
    }
    errno = 0;
    char *endp = NULL;
    double v = strtod(s, &endp);
    if (errno != 0 || endp == s || *endp != '\0' || !isfinite(v) ||
        v <= 0.0) {
        return -1;
    }
    *out = v;
    return 0;
}

static int run_daemon(const Options *opt, int service_mode)
{
    if (install_signal_handlers() < 0) {
        return 1;
    }

    int64_t start_ms = mono_ms();
    int64_t deadline_ms = 0;
    if (opt->timeout_secs > 0.0) {
        double timeout_ms_d = opt->timeout_secs * 1000.0;
        int64_t add_ms;
        /* Clamp before double->int64 conversion to avoid undefined behavior. */
        if (!isfinite(timeout_ms_d) || timeout_ms_d >= 9.0e15) {
            add_ms = 9000000000000000LL;
        } else if (timeout_ms_d < 1.0) {
            add_ms = 1;
        } else {
            add_ms = (int64_t)(timeout_ms_d + 0.5);
        }
        deadline_ms = start_ms + add_ms;
    }

    Led led;
    memset(&led, 0, sizeof(led));
    led.fd = -1;
    CaptureDev cap;
    memset(&cap, 0, sizeof(cap));
    cap.fd = -1;
    LoopbackDev out;
    memset(&out, 0, sizeof(out));
    out.fd = -1;

    char lock_path[PATH_MAX];
    int lock_fd = acquire_lock(lock_path, sizeof(lock_path));
    if (lock_fd < 0) {
        return 1;
    }
    if (g_verbose) {
        infomsg("acquired exclusive lock %s", lock_path);
    }

    int exit_code = 1;

    /* 1. Resolve I2C, open fd, verify REVID (read-only). */
    for (;;) {
        if (g_signal != 0) {
            exit_code = 128 + (int)g_signal;
            goto cleanup;
        }
        char err[512];
        int r = led_open_attempt(&led, err, sizeof(err));
        if (r == OR_OK) {
            break;
        }
        if (service_mode && r == OR_MISSING) {
            if (g_verbose) {
                infomsg("%s; retrying in %d ms", err,
                        SERVICE_RETRY_MS);
            }
            sleep_ms_interruptible(SERVICE_RETRY_MS);
            continue;
        }
        errmsg("%s", err);
        goto cleanup;
    }
    infomsg("TPS68470: %s addr=0x%02x REVID=0x%02x (expected 0x%02x, OK)",
            led.path, TPS68470_I2C_ADDR, led.revid, REVID_EXPECTED);

    /* 2. Force LED OFF before touching loopback. */
    if (led_off(&led) < 0) {
        errmsg("startup WLED2 OFF failed");
        goto cleanup;
    }
    if (g_verbose) {
        infomsg("WLED2 forced OFF (0x36=0x18, 0x35=0x00)");
    }

    /* 3. Open/configure loopback writer and start idle output streaming. */
    for (;;) {
        if (g_signal != 0) {
            exit_code = 128 + (int)g_signal;
            goto cleanup;
        }
        int r = loopback_open(&out);
        if (r == OR_OK) {
            break;
        }
        if (service_mode && r == OR_MISSING) {
            if (g_verbose) {
                infomsg("loopback device missing; retrying in %d ms",
                        SERVICE_RETRY_MS);
            }
            sleep_ms_interruptible(SERVICE_RETRY_MS);
            continue;
        }
        goto cleanup;
    }
    {
        struct stat st;
        if (fstat(out.fd, &st) < 0) {
            errmsg("fstat(loopback) failed: %s", strerror(errno));
            goto cleanup;
        }
        dev_t loop_target = st.st_rdev;

        infomsg("loopback writer ready: %s BGR3 640x480 streaming idle "
                "(no frames written)",
                LOOPBACK_DEVICE);

        /* 4. Idle wait loop, then sessions. */
        int need_reopen = 0;
        int cap_missing_logged = 0;

        while (g_signal == 0) {
            if (opt->timeout_secs > 0.0 && mono_ms() >= deadline_ms) {
                infomsg("timeout %.2fs reached", opt->timeout_secs);
                exit_code = 124;
                goto cleanup;
            }

            if (service_mode) {
                char cap_path[PATH_MAX];
                char cap_err[512];
                char reason_buf[512];
                const char *reason = NULL;
                int cr = find_capture_device(cap_path, sizeof(cap_path),
                                             cap_err, sizeof(cap_err));
                if (cr == OR_FATAL) {
                    errmsg("%s", cap_err);
                    exit_code = 1;
                    goto cleanup;
                }
                if (cr == OR_MISSING) {
                    reason = cap_err;
                } else {
                    struct stat cst;
                    if (stat(cap_path, &cst) < 0 || !S_ISCHR(cst.st_mode)) {
                        snprintf(reason_buf, sizeof(reason_buf),
                                 "capture device %.200s is missing or not a "
                                 "character device",
                                 cap_path);
                        reason = reason_buf;
                    } else if (access(cap_path, R_OK | W_OK) < 0) {
                        snprintf(reason_buf, sizeof(reason_buf),
                                 "capture device %.200s is not accessible: "
                                 "%.100s",
                                 cap_path, strerror(errno));
                        reason = reason_buf;
                    }
                }
                if (reason != NULL) {
                    if (!cap_missing_logged) {
                        warnmsg("%s; retrying every %d ms", reason,
                                SERVICE_RETRY_MS);
                        cap_missing_logged = 1;
                    }
                    sleep_ms_interruptible(SERVICE_RETRY_MS);
                    continue;
                }
                if (cap_missing_logged) {
                    infomsg("capture device %s (sysfs name \"%s\") is ready",
                            cap_path, CAPTURE_SYSFS_NAME);
                    cap_missing_logged = 0;
                } else if (g_verbose) {
                    infomsg("capture device resolved: %s (sysfs name \"%s\")",
                            cap_path, CAPTURE_SYSFS_NAME);
                }
            }

            int openers = count_device_openers(loop_target);
            if (openers < 0) {
                sleep_ms_interruptible(IDLE_READER_POLL_MS);
                continue;
            }
            if (need_reopen) {
                if (openers == 0) {
                    need_reopen = 0;
                    if (g_verbose) {
                        infomsg("reader closed; re-arming for next reader");
                    }
                } else {
                    sleep_ms_interruptible(IDLE_READER_POLL_MS);
                    continue;
                }
            }
            if (openers == 0) {
                sleep_ms_interruptible(IDLE_READER_POLL_MS);
                continue;
            }

            if (g_verbose) {
                infomsg("reader detected on loopback (%d open fd(s))", openers);
            }
            int sr = run_session(&led, &out, opt, loop_target, deadline_ms);

            if (sr == SESS_SIGNAL) {
                exit_code = 128 + (int)g_signal;
                goto cleanup;
            }
            if (sr == SESS_TIMEOUT) {
                exit_code = 124;
                goto cleanup;
            }
            if (sr == SESS_OFF_FAILED) {
                errmsg("WLED2 OFF could not be confirmed; aborting process "
                       "(never idling with LED possibly ON)");
                exit_code = 1;
                goto cleanup;
            }
            if (sr == SESS_LOOPBACK_FATAL) {
                errmsg("loopback error; shutting down");
                exit_code = 1;
                goto cleanup;
            }
            if (sr == SESS_FAULT || sr == SESS_CAPTURE_ERROR) {
                need_reopen = 1;
                if (opt->once) {
                    exit_code = 1;
                    goto cleanup;
                }
                continue;
            }
            if (sr == SESS_READER_GONE) {
                if (opt->once) {
                    exit_code = 0;
                    goto cleanup;
                }
                continue;
            }
            if (sr == SESS_MAX_FRAMES) {
                if (opt->once) {
                    exit_code = 0;
                    goto cleanup;
                }
                need_reopen = 1;
                continue;
            }
            /* Unknown result: be conservative. */
            need_reopen = 1;
            if (opt->once) {
                exit_code = 1;
                goto cleanup;
            }
        }
        exit_code = (g_signal != 0) ? 128 + (int)g_signal : 0;
    }

cleanup:
    if (cleanup_all(&led, &cap, &out, lock_fd) < 0 && exit_code == 0) {
        exit_code = 1;
    }
    return exit_code;
}

/* ------------------------------------------------------------------------- */
/* Read-only modes                                                           */
/* ------------------------------------------------------------------------- */

static int run_status(void)
{
    Led led;
    memset(&led, 0, sizeof(led));
    led.fd = -1;
    char err[512];
    if (led_open_attempt(&led, err, sizeof(err)) != OR_OK) {
        errmsg("%s", err);
        return 1;
    }
    printf("TPS68470 read-only status (no I2C writes)\n");
    printf("I2C: %s addr=0x%02x REVID=0x%02x (expected 0x%02x, OK)\n",
           led.path, TPS68470_I2C_ADDR, led.revid, REVID_EXPECTED);
    static const struct {
        uint8_t reg;
        const char *label;
    } regs[] = {
        {0x29, "WLEDSTAT (0x29)"},
        {0x2D, "WLED2 0x2d"},
        {0x35, "WLED2 0x35"},
        {0x36, "WLED2 0x36"},
    };
    int ret = 0;
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint8_t v = 0;
        if (i2c_read_reg_fd(led.fd, regs[i].reg, &v) < 0) {
            errmsg("  read 0x%02x %s failed: %s", regs[i].reg,
                   regs[i].label, strerror(errno));
            ret = 1;
        } else {
            printf("  0x%02x %s = 0x%02x\n", regs[i].reg, regs[i].label, v);
        }
    }
    /* Status is read-only: close without ever calling led_off(). */
    close(led.fd);
    led.fd = -1;
    return ret;
}

static int run_check(void)
{
    int fail = 0;

    printf("surface_ir_feeder read-only preflight (no STREAMON, no LED writes)\n");

    /* TPS68470 presence + REVID (read-only). */
    Led led;
    memset(&led, 0, sizeof(led));
    led.fd = -1;
    char err[512];
    if (led_open_attempt(&led, err, sizeof(err)) != OR_OK) {
        printf("TPS68470: FAIL: %s\n", err);
        fail = 1;
    } else {
        printf("TPS68470: OK: %s addr=0x%02x REVID=0x%02x\n", led.path,
               TPS68470_I2C_ADDR, led.revid);
        close(led.fd);
        led.fd = -1;
    }

    /* Capture presence (resolved by sysfs name) and format query. */
    char cap_path[PATH_MAX];
    char cap_err[512];
    int cr = find_capture_device(cap_path, sizeof(cap_path), cap_err,
                                 sizeof(cap_err));
    if (cr != OR_OK) {
        printf("capture (sysfs name \"%s\"): FAIL: %s\n",
               CAPTURE_SYSFS_NAME, cap_err);
        fail = 1;
    } else {
        struct stat cst;
        if (stat(cap_path, &cst) < 0 || !S_ISCHR(cst.st_mode)) {
            printf("capture %s (sysfs name \"%s\"): FAIL: missing or not a "
                   "character device\n",
                   cap_path, CAPTURE_SYSFS_NAME);
            fail = 1;
        } else {
            int fd = open(cap_path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) {
                printf("capture %s (sysfs name \"%s\"): FAIL: cannot open: "
                       "%s\n",
                       cap_path, CAPTURE_SYSFS_NAME, strerror(errno));
                fail = 1;
            } else {
                struct v4l2_capability cap;
                memset(&cap, 0, sizeof(cap));
                if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
                    printf("capture %s (sysfs name \"%s\"): FAIL: "
                           "VIDIOC_QUERYCAP: %s\n",
                           cap_path, CAPTURE_SYSFS_NAME, strerror(errno));
                    fail = 1;
                } else if (((cap.capabilities | cap.device_caps) &
                            V4L2_CAP_VIDEO_CAPTURE_MPLANE) == 0) {
                    printf("capture %s (sysfs name \"%s\"): FAIL: does not "
                           "advertise V4L2_CAP_VIDEO_CAPTURE_MPLANE\n",
                           cap_path, CAPTURE_SYSFS_NAME);
                    fail = 1;
                } else {
                    struct v4l2_format fmt;
                    memset(&fmt, 0, sizeof(fmt));
                    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
                    if (ioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
                        printf("capture %s (sysfs name \"%s\"): FAIL: "
                               "VIDIOC_G_FMT (MPLANE): %s\n",
                               cap_path, CAPTURE_SYSFS_NAME,
                               strerror(errno));
                        fail = 1;
                    } else {
                        char fcc[5];
                        fourcc_to_str(fmt.fmt.pix_mp.pixelformat, fcc);
                        int fmt_ok =
                            fmt.fmt.pix_mp.width == IP3Y_WIDTH &&
                            fmt.fmt.pix_mp.height == IP3Y_HEIGHT &&
                            fmt.fmt.pix_mp.pixelformat == CAPTURE_FOURCC &&
                            fmt.fmt.pix_mp.num_planes == 1 &&
                            fmt.fmt.pix_mp.plane_fmt[0].bytesperline ==
                                IP3Y_STRIDE &&
                            fmt.fmt.pix_mp.plane_fmt[0].sizeimage ==
                                IP3Y_FRAME_SIZE;
                        printf("capture %s (sysfs name \"%s\"): %s: Video "
                               "Capture Multiplanar %ux%u fourcc=%s planes=%u "
                               "plane0_bytesperline=%u plane0_sizeimage=%u\n",
                               cap_path, CAPTURE_SYSFS_NAME,
                               fmt_ok ? "OK" : "FAIL",
                               fmt.fmt.pix_mp.width, fmt.fmt.pix_mp.height,
                               fcc,
                               (unsigned int)fmt.fmt.pix_mp.num_planes,
                               fmt.fmt.pix_mp.plane_fmt[0].bytesperline,
                               fmt.fmt.pix_mp.plane_fmt[0].sizeimage);
                        if (!fmt_ok) {
                            printf("  expected 640x480 fourcc=ip3y planes=1 "
                                   "plane0_bytesperline=832 "
                                   "plane0_sizeimage=399360\n");
                            fail = 1;
                        }
                    }
                }
                close(fd);
            }
        }
    }

    /* Loopback presence only (do not open writer in preflight). */
    struct stat st;
    if (stat(LOOPBACK_DEVICE, &st) < 0 || !S_ISCHR(st.st_mode)) {
        printf("loopback %s: FAIL: missing or not a character device\n",
               LOOPBACK_DEVICE);
        fail = 1;
    } else {
        printf("loopback %s: OK: present\n", LOOPBACK_DEVICE);
    }

    return fail ? 1 : 0;
}

/* ------------------------------------------------------------------------- */
/* Offline unpack + benchmark                                                */
/* ------------------------------------------------------------------------- */

static int read_exact_or_eof(int fd, uint8_t *buf, size_t len,
                             size_t *out_got)
{
    size_t got = 0;
    while (got < len) {
        ssize_t n = read(fd, buf + got, len - got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            break;
        }
        got += (size_t)n;
    }
    *out_got = got;
    return 0;
}

static int write_full(int fd, const uint8_t *buf, size_t len)
{
    size_t done = 0;
    while (done < len) {
        ssize_t n = write(fd, buf + done, len - done);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            errno = EIO;
            return -1;
        }
        done += (size_t)n;
    }
    return 0;
}

static int run_unpack(const Options *opt)
{
    if (opt->unpack_in == NULL || opt->unpack_out == NULL) {
        errmsg("--unpack-file requires --out-bgr OUT");
        return 2;
    }
    int infd = open(opt->unpack_in, O_RDONLY | O_CLOEXEC);
    if (infd < 0) {
        errmsg("cannot open input %s: %s", opt->unpack_in, strerror(errno));
        return 1;
    }
    struct stat st;
    if (fstat(infd, &st) < 0) {
        errmsg("fstat(%s) failed: %s", opt->unpack_in, strerror(errno));
        close(infd);
        return 1;
    }
    if (!S_ISREG(st.st_mode)) {
        errmsg("input %s is not a regular file", opt->unpack_in);
        close(infd);
        return 1;
    }
    if (st.st_size <= 0 ||
        (unsigned long long)st.st_size % IP3Y_FRAME_SIZE != 0) {
        errmsg("input size %lld is not a positive multiple of frame size %d",
               (long long)st.st_size, IP3Y_FRAME_SIZE);
        close(infd);
        return 1;
    }
    unsigned long long total_frames =
        (unsigned long long)st.st_size / IP3Y_FRAME_SIZE;

    int outfd = open(opt->unpack_out, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
                     0600);
    if (outfd < 0) {
        errmsg("cannot open output %s: %s", opt->unpack_out,
               strerror(errno));
        close(infd);
        return 1;
    }
    if (fchmod(outfd, 0600) < 0) {
        errmsg("cannot set output %s mode 0600: %s", opt->unpack_out,
               strerror(errno));
        close(infd);
        close(outfd);
        return 1;
    }

    uint8_t *inbuf = malloc(IP3Y_FRAME_SIZE);
    uint8_t *outbuf = malloc(BGR_FRAME_SIZE);
    if (inbuf == NULL || outbuf == NULL) {
        errmsg("out of memory");
        free(inbuf);
        free(outbuf);
        close(infd);
        close(outfd);
        return 1;
    }

    int ret = 0;
    unsigned long long frame = 0;
    double y10_min = 0.0, y10_max = 0.0;
    double y8_min = 0.0, y8_max = 0.0;
    for (; frame < total_frames; frame++) {
        size_t got = 0;
        if (read_exact_or_eof(infd, inbuf, IP3Y_FRAME_SIZE, &got) < 0) {
            errmsg("read failed at frame %llu: %s", frame,
                   strerror(errno));
            ret = 1;
            break;
        }
        if (got != IP3Y_FRAME_SIZE) {
            errmsg("short read at frame %llu: got %zu bytes", frame, got);
            ret = 1;
            break;
        }
        uint64_t y10_sum = 0;
        uint64_t y8_sum = ip3y_unpack_to_bgr(inbuf, outbuf, &y10_sum);
        const double npix = (double)(IP3Y_WIDTH * IP3Y_HEIGHT);
        double y10_mean = (double)y10_sum / npix;
        double y8_mean = (double)y8_sum / npix;
        if (frame == 0) {
            y10_min = y10_max = y10_mean;
            y8_min = y8_max = y8_mean;
        } else {
            if (y10_mean < y10_min) y10_min = y10_mean;
            if (y10_mean > y10_max) y10_max = y10_mean;
            if (y8_mean < y8_min) y8_min = y8_mean;
            if (y8_mean > y8_max) y8_max = y8_mean;
        }
        if (opt->verbose) {
            printf("frame %llu: Y10 mean=%.4f Y8/BGR mean=%.4f\n", frame,
                   y10_mean, y8_mean);
        }
        if (write_full(outfd, outbuf, BGR_FRAME_SIZE) < 0) {
            errmsg("write failed at frame %llu: %s", frame,
                   strerror(errno));
            ret = 1;
            break;
        }
    }

    free(inbuf);
    free(outbuf);
    if (close(infd) < 0 && ret == 0) {
        errmsg("close input failed: %s", strerror(errno));
        ret = 1;
    }
    if (close(outfd) < 0 && ret == 0) {
        errmsg("close output failed: %s", strerror(errno));
        ret = 1;
    }
    if (ret == 0) {
        printf("unpacked %llu frames: %s (%llu bytes) -> %s (%llu bytes)\n",
               frame, opt->unpack_in, (unsigned long long)st.st_size,
               opt->unpack_out,
               frame * (unsigned long long)BGR_FRAME_SIZE);
        printf("Y10 frame-mean range=%.4f..%.4f; Y8/BGR frame-mean "
               "range=%.4f..%.4f\n",
               y10_min, y10_max, y8_min, y8_max);
    }
    return ret;
}

static int run_benchmark(const Options *opt)
{
    if (opt->bench_file == NULL) {
        errmsg("--benchmark requires a FILE");
        return 2;
    }
    int fd = open(opt->bench_file, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        errmsg("cannot open benchmark input %s: %s", opt->bench_file,
               strerror(errno));
        return 1;
    }
    struct stat st;
    if (fstat(fd, &st) < 0) {
        errmsg("fstat(%s) failed: %s", opt->bench_file, strerror(errno));
        close(fd);
        return 1;
    }
    if (!S_ISREG(st.st_mode) || st.st_size <= 0 ||
        (unsigned long long)st.st_size % IP3Y_FRAME_SIZE != 0) {
        errmsg("benchmark input must be a non-empty multiple of %d bytes",
               IP3Y_FRAME_SIZE);
        close(fd);
        return 1;
    }
    size_t size = (size_t)st.st_size;
    uint8_t *data = malloc(size);
    uint8_t *out = malloc(BGR_FRAME_SIZE);
    if (data == NULL || out == NULL) {
        errmsg("out of memory loading benchmark input (%zu bytes)", size);
        free(data);
        free(out);
        close(fd);
        return 1;
    }
    size_t got = 0;
    if (read_exact_or_eof(fd, data, size, &got) < 0 || got != size) {
        errmsg("failed to read benchmark input %s", opt->bench_file);
        free(data);
        free(out);
        close(fd);
        return 1;
    }
    close(fd);

    size_t frames_per_iter = size / IP3Y_FRAME_SIZE;
    long long iters = opt->iters > 0 ? opt->iters : 100;

    /* Warmup. */
    volatile uint64_t sink = 0;
    for (int w = 0; w < 2; w++) {
        sink += ip3y_unpack_to_bgr(data, out, NULL);
        sink += out[BGR_FRAME_SIZE - 1];
    }

    uint64_t acc = 0;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (long long it = 0; it < iters; it++) {
        for (size_t f = 0; f < frames_per_iter; f++) {
            uint64_t s = ip3y_unpack_to_bgr(
                data + f * (size_t)IP3Y_FRAME_SIZE, out, NULL);
            acc += s + out[0] + out[BGR_FRAME_SIZE - 1];
        }
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    sink += acc;

    double elapsed = (double)(t1.tv_sec - t0.tv_sec) +
                     (double)(t1.tv_nsec - t0.tv_nsec) / 1e9;
    unsigned long long total_frames =
        (unsigned long long)iters * (unsigned long long)frames_per_iter;
    double ms_per_frame = elapsed * 1000.0 / (double)total_frames;
    double fps = (double)total_frames / elapsed;
    double mib_per_sec = ((double)BGR_FRAME_SIZE / (1024.0 * 1024.0)) * fps;

    printf("benchmark: file=%s frames_per_iter=%zu iters=%lld "
           "total_frames=%llu elapsed=%.6f s\n",
           opt->bench_file, frames_per_iter, iters, total_frames, elapsed);
    printf("benchmark: %.4f ms/frame, %.1f fps, BGR24 write rate %.1f MiB/s "
           "(sink=%llu)\n",
           ms_per_frame, fps, mib_per_sec,
           (unsigned long long)(sink & 0xFFFFFFFFu));

    free(data);
    free(out);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* CLI                                                                       */
/* ------------------------------------------------------------------------- */

static void print_help(FILE *fp)
{
    fprintf(fp,
        "surface_ir_feeder - Surface Go 1 OV7251 ip3y IR feeder (C11)\n"
        "\n"
        "Usage:\n"
        "  surface_ir_feeder --service\n"
        "  surface_ir_feeder --foreground [--once] [--timeout=SECS] "
        "[--max-frames=N]\n"
        "  surface_ir_feeder --status\n"
        "  surface_ir_feeder --check\n"
        "  surface_ir_feeder --unpack-file IN --out-bgr OUT\n"
        "  surface_ir_feeder --benchmark FILE [--iters N]\n"
        "  surface_ir_feeder --help\n"
        "\n"
        "Modes:\n"
        "  --service          Idle-wait loop; retries missing devices every "
        "2s at boot.\n"
        "                     REVID mismatch is fatal. Exclusive flock held.\n"
        "  --foreground       Manual run on a terminal (needs root for I2C).\n"
        "                     --once exits after one session.\n"
        "                     --timeout=SECS is an overall run timeout.\n"
        "                     --max-frames=N ends a session after N sent "
        "frames.\n"
        "  --status           Read-only REVID + WLED2 register dump "
        "(zero I2C writes).\n"
        "  --check            Read-only preflight: dynamic capture/loopback "
        "presence, capture format query, REVID. No STREAMON, no LED writes.\n"
        "  --unpack-file IN --out-bgr OUT\n"
        "                     Offline ip3y -> BGR24 unpack (no hardware "
        "access).\n"
        "  --benchmark FILE [--iters N]\n"
        "                     Offline in-memory unpack benchmark (default "
        "100 passes).\n"
        "  --verbose          More diagnostics (stderr).\n"
        "\n"
        "Devices:\n"
        "  capture:  /dev/videoN whose /sys/class/video4linux/videoN/name is "
        "exactly\n"
        "            \"ipu3-cio2 2\" (device numbering can change across "
        "reboots)\n"
        "  loopback: " LOOPBACK_DEVICE " (Surface_IR), BGR24 640x480 "
        "single-planar output\n"
        "  PMIC:     /dev/i2c-N resolved from " SYSFS_TP68470 "/..\n"
        "\n"
        "Safety:\n"
        "  - WLED2 current is fixed at step 1 = 32.5 mA. There is no "
        "current/brightness option.\n"
        "  - REVID (0xff) must be 0x21 before any write.\n"
        "  - LED OFF (0x36=0x18, 0x35=0x00) is attempted first on every exit "
        "path and handled signal.\n"
        "  - While ON, 0x36=0x0d is refreshed every 1.5 s and WLEDSTAT (0x29) "
        "fault bits 0x60 are checked.\n"
        "  - SIGKILL cannot be caught; TPS68470 ~13 s watchdog is the final "
        "fallback.\n"
        "  - Does not modify kernel, /etc, systemd units, or PAM/Howdy config.\n"
        "\n"
        "Exit codes: 0 ok, 1 error/fault, 2 usage error, 124 timeout, "
        "128+signal on handled signal.\n");
}

static int set_mode(Options *opt, enum mode m)
{
    if (opt->mode != MODE_NONE && opt->mode != m) {
        errmsg("conflicting modes specified");
        return -1;
    }
    opt->mode = m;
    return 0;
}

static int parse_args(int argc, char **argv, Options *opt)
{
    memset(opt, 0, sizeof(*opt));
    opt->iters = 100;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) {
            print_help(stdout);
            return 1; /* handled as immediate success */
        } else if (strcmp(a, "--verbose") == 0) {
            opt->verbose = 1;
            g_verbose = 1;
        } else if (strcmp(a, "--service") == 0) {
            if (set_mode(opt, MODE_SERVICE) < 0) return -1;
        } else if (strcmp(a, "--foreground") == 0) {
            if (set_mode(opt, MODE_FOREGROUND) < 0) return -1;
        } else if (strcmp(a, "--status") == 0) {
            if (set_mode(opt, MODE_STATUS) < 0) return -1;
        } else if (strcmp(a, "--check") == 0) {
            if (set_mode(opt, MODE_CHECK) < 0) return -1;
        } else if (strcmp(a, "--unpack-file") == 0) {
            if (set_mode(opt, MODE_UNPACK) < 0) return -1;
            if (++i >= argc) {
                errmsg("--unpack-file requires an argument");
                return -1;
            }
            opt->unpack_in = argv[i];
        } else if (strncmp(a, "--unpack-file=", 14) == 0) {
            if (set_mode(opt, MODE_UNPACK) < 0) return -1;
            opt->unpack_in = a + 14;
        } else if (strcmp(a, "--out-bgr") == 0) {
            if (++i >= argc) {
                errmsg("--out-bgr requires an argument");
                return -1;
            }
            opt->unpack_out = argv[i];
        } else if (strncmp(a, "--out-bgr=", 10) == 0) {
            opt->unpack_out = a + 10;
        } else if (strcmp(a, "--benchmark") == 0) {
            if (set_mode(opt, MODE_BENCHMARK) < 0) return -1;
            if (++i >= argc) {
                errmsg("--benchmark requires a FILE");
                return -1;
            }
            opt->bench_file = argv[i];
        } else if (strncmp(a, "--benchmark=", 12) == 0) {
            if (set_mode(opt, MODE_BENCHMARK) < 0) return -1;
            opt->bench_file = a + 12;
        } else if (strcmp(a, "--once") == 0) {
            opt->once = 1;
        } else if (strncmp(a, "--timeout=", 10) == 0) {
            if (parse_positive_double(a + 10, &opt->timeout_secs) < 0) {
                errmsg("invalid --timeout value: %s", a + 10);
                return -1;
            }
        } else if (strcmp(a, "--timeout") == 0) {
            if (++i >= argc) {
                errmsg("--timeout requires SECS");
                return -1;
            }
            if (parse_positive_double(argv[i], &opt->timeout_secs) < 0) {
                errmsg("invalid --timeout value: %s", argv[i]);
                return -1;
            }
        } else if (strncmp(a, "--max-frames=", 13) == 0) {
            if (parse_positive_int(a + 13, &opt->max_frames) < 0) {
                errmsg("invalid --max-frames value: %s", a + 13);
                return -1;
            }
        } else if (strcmp(a, "--max-frames") == 0) {
            if (++i >= argc) {
                errmsg("--max-frames requires N");
                return -1;
            }
            if (parse_positive_int(argv[i], &opt->max_frames) < 0) {
                errmsg("invalid --max-frames value: %s", argv[i]);
                return -1;
            }
        } else if (strncmp(a, "--iters=", 8) == 0) {
            if (parse_positive_int(a + 8, &opt->iters) < 0) {
                errmsg("invalid --iters value: %s", a + 8);
                return -1;
            }
            opt->iters_given = 1;
        } else if (strcmp(a, "--iters") == 0) {
            if (++i >= argc) {
                errmsg("--iters requires N");
                return -1;
            }
            if (parse_positive_int(argv[i], &opt->iters) < 0) {
                errmsg("invalid --iters value: %s", argv[i]);
                return -1;
            }
            opt->iters_given = 1;
        } else {
            errmsg("unknown option: %s (no current/brightness option exists)",
                   a);
            return -1;
        }
    }

    if (opt->mode == MODE_NONE) {
        print_help(stdout);
        return 1; /* immediate success */
    }

    if (opt->mode == MODE_UNPACK) {
        if (opt->unpack_in == NULL || opt->unpack_out == NULL) {
            errmsg("--unpack-file requires --out-bgr OUT");
            return -1;
        }
    } else if (opt->unpack_out != NULL) {
        errmsg("--out-bgr is only valid with --unpack-file");
        return -1;
    }

    if (opt->mode != MODE_FOREGROUND &&
        (opt->once || opt->timeout_secs > 0.0 || opt->max_frames > 0)) {
        errmsg("--once/--timeout/--max-frames are only valid with "
               "--foreground");
        return -1;
    }

    if (opt->iters_given && opt->mode != MODE_BENCHMARK) {
        errmsg("--iters is only valid with --benchmark");
        return -1;
    }

    return 0;
}

int main(int argc, char **argv)
{
    Options opt;
    int pr = parse_args(argc, argv, &opt);
    if (pr > 0) {
        return 0;
    }
    if (pr < 0) {
        return 2;
    }

    switch (opt.mode) {
    case MODE_SERVICE:
        return run_daemon(&opt, 1);
    case MODE_FOREGROUND:
        return run_daemon(&opt, 0);
    case MODE_STATUS:
        return run_status();
    case MODE_CHECK:
        return run_check();
    case MODE_UNPACK:
        return run_unpack(&opt);
    case MODE_BENCHMARK:
        return run_benchmark(&opt);
    default:
        print_help(stderr);
        return 2;
    }
}
