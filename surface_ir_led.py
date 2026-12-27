#!/usr/bin/env python3
"""Surface Go 1 userspace IR illuminator helper (OV7251 + TPS68470 WLED2).

This script runs solely in user space and does not touch kernel, PAM/Howdy, or
systemd configuration. It controls the TPS68470 PMIC WLED2 (IR LED) over I2C.

Safety assumptions:
- Current is fixed at step 1 = 32.5 mA. There is intentionally no CLI option
  to raise the current (changing it requires separate review and confirmation).
- Before any write, REVID (0xff) == 0x21 is always verified.
- On normal exit, exception, or SIGINT/SIGTERM/SIGHUP/SIGQUIT, led_off() is
  executed and the v4l2-ctl child process is also terminated.
- SIGKILL and power loss cannot be caught. Even in that case, the TPS68470
  ~13 s watchdog turns the LED off as the final fallback.
- While ON, 0x36=0x0d is written every 1.5 s to refresh the watchdog.
- This script does not call sudo internally. If the I2C device cannot be
  opened, it advises the user to run it with sudo in their own terminal.
"""

from __future__ import annotations

import argparse
import contextlib
import ctypes
import fcntl
import os
import re
import shlex
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time

# ---------------------------------------------------------------------------
# Hardware constants (Surface Go 1: OV7251 IR camera + TPS68470 PMIC)
# ---------------------------------------------------------------------------

SYSFS_TP68470_DEVICE = "/sys/bus/i2c/devices/i2c-INT3472:05"
TPS68470_I2C_ADDR = 0x4D
REVID_REG = 0xFF
REVID_EXPECTED = 0x21

WLEDSTAT_REG = 0x29
WLEDSTAT_FAULT_MASK = 0x60  # LEDF / TSD fault bits

# WLED2 register values from public Surface Go 1 prior art.
# OFF: 0x36=0x18, 0x35=0x00
# ON (step 1 = 32.5 mA, fixed): 0x29=0x01, 0x2d=0x01, 0x35=0x01, 0x36=0x0d
WLED_OFF_SEQUENCE = ((0x36, 0x18), (0x35, 0x00))
WLED_ON_SEQUENCE = ((0x29, 0x01), (0x2D, 0x01), (0x35, 0x01), (0x36, 0x0D))
WLED_REFRESH_REG = 0x36
WLED_REFRESH_VALUE = 0x0D
WLED_CURRENT_STEP = 1  # do not expose a CLI option to raise this
WLED_CURRENT_MA = 32.5
WLED_REFRESH_INTERVAL_SECONDS = 1.5
WLED_REFRESH_JOIN_TIMEOUT_SECONDS = 2.0

VIDEO_DEVICE = "/dev/video12"
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
FRAME_STRIDE = 832
FRAME_SIZE = FRAME_STRIDE * FRAME_HEIGHT  # 399360 bytes
PACKED_GROUP_PIXELS = 25
PACKED_GROUP_BYTES = 32
STREAM_COUNT = 90
START_MIN_FRAMES = 6
LED_ON_HOLD_SECONDS = 1.0
OFF_SETTLE_SECONDS = 0.15
CAPTURE_START_TIMEOUT_SECONDS = 8.0
CAPTURE_FINISH_TIMEOUT_SECONDS = 15.0

# Contrast verdict threshold for the self-test (raw byte mean difference).
# This is only a guide for judging whether the IR LED visibly changed frames.
MIN_RAW_MEAN_DELTA = 0.25

# Linux i2c-dev ioctls / flags
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001

HANDLED_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT)


# ---------------------------------------------------------------------------
# Errors
# ---------------------------------------------------------------------------


class SurfaceIrError(Exception):
    """Base class for expected helper errors."""


class I2cAccessError(SurfaceIrError):
    """I2C open/read/write failure."""


class I2cPermissionError(I2cAccessError):
    """The user lacks permission to open the I2C device."""


class RevidMismatchError(SurfaceIrError):
    """TPS68470 REVID did not match the expected value."""


class LedFaultError(SurfaceIrError):
    """WLEDSTAT reported an LEDF/TSD fault."""


class CaptureError(SurfaceIrError):
    """v4l2-ctl capture failed or did not start/finish as expected."""


class SignalTermination(BaseException):
    """Raised from a signal handler so finally blocks run and turn the LED off."""

    def __init__(self, signum: int) -> None:
        self.signum = signum
        try:
            name = signal.Signals(signum).name
        except ValueError:
            name = f"signal {signum}"
        super().__init__(name)


# ---------------------------------------------------------------------------
# Signal safety
# ---------------------------------------------------------------------------

_cleanup_depth = 0
_signal_received: int | None = None


@contextlib.contextmanager
def _cleanup_guard():
    """Prevent further signals from interrupting cleanup (LED OFF, child stop)."""
    global _cleanup_depth
    _cleanup_depth += 1
    try:
        yield
    finally:
        _cleanup_depth -= 1


def _handle_termination_signal(signum, frame):
    global _signal_received
    if _cleanup_depth > 0 or _signal_received is not None:
        # Already unwinding due to the first signal. Do not raise on
        # subsequent signals so cleanup (led_off) can complete.
        if _signal_received is None:
            _signal_received = signum
        return
    _signal_received = signum
    raise SignalTermination(signum)


@contextlib.contextmanager
def _install_signal_handlers():
    global _signal_received
    _signal_received = None
    old_handlers = {}
    try:
        for sig in HANDLED_SIGNALS:
            old_handlers[sig] = signal.getsignal(sig)
            signal.signal(sig, _handle_termination_signal)
    except BaseException:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        raise
    try:
        yield
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


# ---------------------------------------------------------------------------
# Low-level I2C (Linux i2c-dev, I2C_RDWR)
# ---------------------------------------------------------------------------


class _I2cMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.POINTER(ctypes.c_uint8)),
    ]


class _I2cRdwrData(ctypes.Structure):
    _fields_ = [
        ("msgs", ctypes.POINTER(_I2cMsg)),
        ("nmsgs", ctypes.c_uint32),
    ]


def _u8_ptr(array):
    return ctypes.cast(array, ctypes.POINTER(ctypes.c_uint8))


def _i2c_write_reg_fd(fd: int, reg: int, value: int) -> None:
    buf = (ctypes.c_uint8 * 2)(reg & 0xFF, value & 0xFF)
    msg = _I2cMsg(TPS68470_I2C_ADDR, 0, 2, _u8_ptr(buf))
    data = _I2cRdwrData(ctypes.pointer(msg), 1)
    while True:
        try:
            fcntl.ioctl(fd, I2C_RDWR, data)
            return
        except InterruptedError:
            continue
        except OSError as e:
            raise I2cAccessError(
                f"I2C write failed (addr=0x{TPS68470_I2C_ADDR:02x}, "
                f"reg=0x{reg:02x}, value=0x{value:02x}): {e}"
            ) from e


def _i2c_read_reg_fd(fd: int, reg: int) -> int:
    reg_buf = (ctypes.c_uint8 * 1)(reg & 0xFF)
    value_buf = (ctypes.c_uint8 * 1)(0)
    msgs = (_I2cMsg * 2)()
    msgs[0] = _I2cMsg(TPS68470_I2C_ADDR, 0, 1, _u8_ptr(reg_buf))
    msgs[1] = _I2cMsg(TPS68470_I2C_ADDR, I2C_M_RD, 1, _u8_ptr(value_buf))
    data = _I2cRdwrData(msgs, 2)
    while True:
        try:
            fcntl.ioctl(fd, I2C_RDWR, data)
            return int(value_buf[0])
        except InterruptedError:
            continue
        except OSError as e:
            raise I2cAccessError(
                f"I2C read failed (addr=0x{TPS68470_I2C_ADDR:02x}, reg=0x{reg:02x}): {e}"
            ) from e


def find_tps68470_i2c_device() -> str:
    """Resolve /sys/bus/i2c/devices/i2c-INT3472:05/.. to /dev/i2c-N dynamically."""
    if not os.path.exists(SYSFS_TP68470_DEVICE):
        raise SurfaceIrError(
            f"TPS68470 sysfs entry not found: {SYSFS_TP68470_DEVICE}"
        )
    try:
        parent = os.path.realpath(os.path.join(SYSFS_TP68470_DEVICE, ".."))
    except OSError as e:
        raise SurfaceIrError(
            f"Cannot resolve TPS68470 I2C bus ({SYSFS_TP68470_DEVICE}): {e}"
        ) from e
    bus_name = os.path.basename(os.path.normpath(parent))
    m = re.fullmatch(r"i2c-(\d+)", bus_name)
    if not m:
        raise SurfaceIrError(
            f"Cannot parse TPS68470 parent bus name: {parent} (expected: i2c-N)"
        )
    bus_number = int(m.group(1))
    return f"/dev/i2c-{bus_number}"


def _open_i2c_device(path: str) -> int:
    try:
        return os.open(path, os.O_RDWR)
    except PermissionError as e:
        script = os.path.abspath(__file__)
        raise I2cPermissionError(
            f"Cannot open I2C device {path} ({e.strerror}).\n"
            "This script does not call sudo internally.\n"
            "Run it with sudo in your own terminal:\n"
            f"  sudo python3 {script} --self-test"
        ) from e
    except FileNotFoundError as e:
        raise I2cAccessError(f"I2C device {path} not found: {e}") from e
    except OSError as e:
        raise I2cAccessError(f"Cannot open I2C device {path}: {e}") from e


# ---------------------------------------------------------------------------
# TPS68470 WLED2 emitter
# ---------------------------------------------------------------------------


class SurfaceIrLed:
    """TPS68470 WLED2 IR emitter control with fixed 32.5 mA current.

    Opening the class verifies REVID (0xff == 0x21) before any register write.
    The class never calls sudo; the caller must have permission to open
    /dev/i2c-N.
    """

    def __init__(self, bus_path: str | None = None) -> None:
        self._lock = threading.RLock()
        self.fd: int | None = None
        self._verified = False
        self._on = False
        self._refresh_stop: threading.Event | None = None
        self._refresh_thread: threading.Thread | None = None
        self._refresh_error: BaseException | None = None
        self.revid: int | None = None

        self.bus_path = bus_path or find_tps68470_i2c_device()
        try:
            self.fd = _open_i2c_device(self.bus_path)
            # Verification is read-only; no write is allowed before this passes.
            self.revid = self._read_reg_unlocked(REVID_REG)
        except BaseException:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None
            raise

        if self.revid != REVID_EXPECTED:
            try:
                os.close(self.fd)
            finally:
                self.fd = None
            raise RevidMismatchError(
                f"TPS68470 REVID mismatch: read=0x{self.revid:02x}, "
                f"expected=0x{REVID_EXPECTED:02x} ({self.bus_path}, addr=0x{TPS68470_I2C_ADDR:02x})"
            )
        self._verified = True

    # -- internal I/O -------------------------------------------------------

    def _read_reg_unlocked(self, reg: int) -> int:
        if self.fd is None:
            raise I2cAccessError("I2C device is closed")
        return _i2c_read_reg_fd(self.fd, reg)

    def _write_reg_unlocked(self, reg: int, value: int) -> None:
        if not self._verified:
            raise SurfaceIrError("Refusing I2C write because REVID has not been verified")
        if self.fd is None:
            raise I2cAccessError("I2C device is closed")
        _i2c_write_reg_fd(self.fd, reg, value)

    def read_reg(self, reg: int) -> int:
        with self._lock:
            return self._read_reg_unlocked(reg)

    def _write_off_unlocked(self) -> None:
        """Write the OFF sequence, attempting both registers even on error."""
        first_error: BaseException | None = None
        for reg, value in WLED_OFF_SEQUENCE:
            try:
                self._write_reg_unlocked(reg, value)
            except BaseException as e:
                if first_error is None:
                    first_error = e
        if first_error is not None:
            raise first_error

    # -- keepalive refresh thread ------------------------------------------

    def _refresh_loop(self, stop_event: threading.Event) -> None:
        # Refresh 0x36=0x0d every 1.5 s while ON. The TPS68470 watchdog is
        # about 13 s; this background thread also covers long holds.
        while not stop_event.wait(WLED_REFRESH_INTERVAL_SECONDS):
            with self._lock:
                if not self._on:
                    return
                try:
                    self._write_reg_unlocked(WLED_REFRESH_REG, WLED_REFRESH_VALUE)
                except BaseException as e:
                    self._refresh_error = e
                    self._on = False
                    try:
                        self._write_off_unlocked()
                    except BaseException:
                        pass
                    return

    def _stop_refresh(self) -> None:
        stop_event = self._refresh_stop
        if stop_event is not None:
            stop_event.set()
        thread = self._refresh_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=WLED_REFRESH_JOIN_TIMEOUT_SECONDS)
        if thread is None or not thread.is_alive():
            self._refresh_thread = None

    def check_health(self) -> None:
        """Raise if the periodic refresh failed while the LED was ON."""
        with self._lock:
            if self._refresh_error is not None:
                err = self._refresh_error
                self._refresh_error = None
                if isinstance(err, SurfaceIrError):
                    raise I2cAccessError(
                        f"Periodic refresh failed while LED was ON: {err}"
                    ) from err
                raise I2cAccessError(
                    f"Periodic refresh failed while LED was ON: {err!r}"
                ) from err
            if self._on and (
                self._refresh_thread is None or not self._refresh_thread.is_alive()
            ):
                raise I2cAccessError(
                    "Periodic refresh thread stopped while LED was ON"
                )

    # -- public LED control --------------------------------------------------

    def led_off(self) -> None:
        """Turn WLED2 OFF: 0x36=0x18, 0x35=0x00."""
        self._stop_refresh()
        with self._lock:
            try:
                self._write_off_unlocked()
            finally:
                self._on = False

    def led_on(self) -> int:
        """Turn WLED2 ON at step 1 (32.5 mA, fixed) and start 1.5 s refresh.

        Writes the OFF state first, then 0x29=0x01, 0x2d=0x01, 0x35=0x01,
        0x36=0x0d, then reads WLEDSTAT (0x29). If (status & 0x60) != 0, the LED
        is turned OFF and LedFaultError is raised. Returns WLEDSTAT.
        """
        self._stop_refresh()
        with self._lock:
            self._refresh_error = None
            try:
                # OFF state first so a partially configured emitter is reset.
                self._write_off_unlocked()
                for reg, value in WLED_ON_SEQUENCE:
                    self._write_reg_unlocked(reg, value)
                status = self._read_reg_unlocked(WLEDSTAT_REG)
                if status & WLEDSTAT_FAULT_MASK:
                    raise LedFaultError(
                        f"WLEDSTAT(0x29)=0x{status:02x}: LEDF/TSD fault bit "
                        f"(0x{WLEDSTAT_FAULT_MASK:02x}) detected; turning LED OFF"
                    )
            except BaseException:
                self._on = False
                try:
                    self._write_off_unlocked()
                except BaseException:
                    pass
                raise

            self._on = True
            stop_event = threading.Event()
            self._refresh_stop = stop_event
            thread = threading.Thread(
                target=self._refresh_loop,
                args=(stop_event,),
                name="wled2-refresh",
                daemon=True,
            )
            self._refresh_thread = thread
            thread.start()
            return status

    def close(self, turn_off: bool = True) -> None:
        """Stop refresh, optionally write OFF, and close the I2C fd.

        Status-only users must pass turn_off=False to keep the access read-only.
        """
        error: BaseException | None = None
        if self.fd is None:
            self._stop_refresh()
            return
        if turn_off and self._verified:
            try:
                self.led_off()
            except BaseException as e:
                error = e
        else:
            self._stop_refresh()
        self._on = False
        self._verified = False
        fd = self.fd
        self.fd = None
        try:
            os.close(fd)
        except OSError as e:
            if error is None:
                error = e
        if error is not None:
            raise error

    def __enter__(self) -> "SurfaceIrLed":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        try:
            self.close()
        except Exception:
            if exc is None:
                raise
        return False


# ---------------------------------------------------------------------------
# v4l2-ctl capture management
# ---------------------------------------------------------------------------


class CaptureProcess:
    def __init__(
        self,
        v4l2_ctl: str,
        device: str,
        path: str,
        stream_count: int,
        frame_size: int,
    ) -> None:
        self.v4l2_ctl = v4l2_ctl
        self.device = device
        self.path = path
        self.stream_count = stream_count
        self.frame_size = frame_size
        self.command: list[str] = []
        self.proc: subprocess.Popen[bytes] | None = None
        self.returncode: int | None = None
        self._stderr_bytes: bytes | None = None

    @property
    def command_line(self) -> str:
        return " ".join(shlex.quote(part) for part in self.command)

    @property
    def stderr_text(self) -> str:
        if not self._stderr_bytes:
            return ""
        return self._stderr_bytes.decode("utf-8", errors="replace").strip()

    def start(self) -> None:
        self.command = [
            self.v4l2_ctl,
            "-d",
            self.device,
            f"--set-fmt-video=width={FRAME_WIDTH},height={FRAME_HEIGHT},pixelformat=ip3y",
            "--stream-mmap",
            f"--stream-count={self.stream_count}",
            f"--stream-to={self.path}",
        ]
        try:
            self.proc = subprocess.Popen(
                self.command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
        except OSError as e:
            raise CaptureError(f"Failed to start v4l2-ctl: {e}") from e

    def frames_written(self) -> int:
        try:
            return os.path.getsize(self.path) // self.frame_size
        except OSError:
            return 0

    def poll(self) -> int | None:
        if self.proc is None:
            return -1
        return self.proc.poll()

    def _collect_stderr(self, timeout: float = 1.0) -> None:
        if self._stderr_bytes is not None or self.proc is None:
            return
        try:
            _, err = self.proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            return
        self._stderr_bytes = err or b""

    def wait_for_frames(self, min_frames: int, timeout: float) -> int:
        deadline = time.monotonic() + timeout
        while True:
            frames = self.frames_written()
            rc = self.poll()
            if frames >= min_frames:
                return frames
            if rc is not None:
                self.returncode = rc
                self._collect_stderr()
                detail = f" stderr: {self.stderr_text}" if self.stderr_text else ""
                raise CaptureError(
                    f"v4l2-ctl exited after {frames} frames (rc={rc}).{detail}"
                )
            if time.monotonic() >= deadline:
                raise CaptureError(
                    f"Capture did not start within {timeout:.1f} seconds "
                    f"({frames} frames)"
                )
            time.sleep(0.02)

    def wait(self, timeout: float) -> tuple[int, str]:
        if self.proc is None:
            raise CaptureError("Capture has not been started")
        try:
            rc = self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired as e:
            self.stop()
            raise CaptureError(
                f"Capture did not finish within {timeout:.1f} seconds"
            ) from e
        self.returncode = rc
        self._collect_stderr()
        return rc, self.stderr_text

    def stop(self) -> None:
        """Terminate the child if still running and reap it."""
        if self.proc is None:
            return
        if self.proc.poll() is None:
            try:
                self.proc.terminate()
            except OSError:
                pass
            try:
                self.proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                try:
                    self.proc.kill()
                except OSError:
                    pass
                try:
                    self.proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass
        rc = self.proc.poll()
        if rc is not None:
            self.returncode = rc
            self._collect_stderr()


# ---------------------------------------------------------------------------
# Frame analysis (ip3y: 640x480, stride 832, 25 pixels per 32 bytes)
# ---------------------------------------------------------------------------


def raw_byte_mean(frame: bytes) -> float:
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"frame size mismatch: {len(frame)} != {FRAME_SIZE}")
    return sum(frame) / len(frame)


def unpacked_y10_mean(frame: bytes) -> float:
    """Mean of unpacked 10-bit luma values (0..1023) for one ip3y frame.

    IPU3 packed Y10 stores 25 pixels in 32 bytes as a little-endian bitstream:
    pixel j (0..24) is bits [10*j, 10*j+9] of the 32-byte block, with the top
    6 bits of the block padded. Each 832-byte row contains 26 such blocks;
    the final block holds only the remaining 15 valid pixels (640 - 25*25).
    """
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"frame size mismatch: {len(frame)} != {FRAME_SIZE}")
    mv = memoryview(frame)
    groups_per_row = (FRAME_WIDTH + PACKED_GROUP_PIXELS - 1) // PACKED_GROUP_PIXELS
    total = 0
    for row in range(FRAME_HEIGHT):
        row_off = row * FRAME_STRIDE
        for group in range(groups_per_row):
            off = row_off + group * PACKED_GROUP_BYTES
            block = int.from_bytes(
                mv[off : off + PACKED_GROUP_BYTES], "little"
            )
            first = group * PACKED_GROUP_PIXELS
            count = min(PACKED_GROUP_PIXELS, FRAME_WIDTH - first)
            for j in range(count):
                total += (block >> (10 * j)) & 0x3FF
    return total / (FRAME_WIDTH * FRAME_HEIGHT)


def _read_frame(path: str, index: int) -> bytes:
    with open(path, "rb") as f:
        f.seek(index * FRAME_SIZE)
        data = f.read(FRAME_SIZE)
    if len(data) != FRAME_SIZE:
        raise SurfaceIrError(
            f"Cannot read frame {index} (got {len(data)} bytes, expected {FRAME_SIZE})"
        )
    return data


def _compress_ranges(indices: list[int]) -> str:
    if not indices:
        return "none"
    parts: list[str] = []
    start = prev = indices[0]
    for i in indices[1:]:
        if i == prev + 1:
            prev = i
        else:
            parts.append(str(start) if start == prev else f"{start}..{prev}")
            start = prev = i
    parts.append(str(start) if start == prev else f"{start}..{prev}")
    return ", ".join(parts)


def _mean_stats(raw_means: list[float], indices: list[int]):
    if not indices:
        return None
    values = [raw_means[i] for i in indices]
    return {
        "count": len(values),
        "avg": sum(values) / len(values),
        "min": min(values),
        "max": max(values),
    }


def _closest_to_median(raw_means: list[float], indices: list[int]) -> int | None:
    if not indices:
        return None
    median = statistics.median([raw_means[i] for i in indices])
    return min(indices, key=lambda i: abs(raw_means[i] - median))


def analyze_capture(path: str) -> dict:
    size = os.path.getsize(path)
    total_frames = size // FRAME_SIZE
    trailing = size % FRAME_SIZE
    if total_frames == 0:
        raise SurfaceIrError(
            f"Capture file contains no complete frames: {path} ({size} bytes)"
        )

    raw_means: list[float] = []
    with open(path, "rb") as f:
        for _ in range(total_frames):
            buf = f.read(FRAME_SIZE)
            if len(buf) < FRAME_SIZE:
                break
            raw_means.append(sum(buf) / FRAME_SIZE)
    n = len(raw_means)
    if n == 0:
        raise SurfaceIrError(f"Cannot analyze capture file: {path}")

    pre_count = min(START_MIN_FRAMES, n)
    off_ref = statistics.median(raw_means[:pre_count])
    peak_idx = max(range(n), key=lambda i: raw_means[i])
    peak_raw = raw_means[peak_idx]
    delta_raw = peak_raw - off_ref

    off_before: list[int] = []
    rise: list[int] = []
    plateau: list[int] = []
    mid: list[int] = []
    fall: list[int] = []
    off_after: list[int] = []

    if delta_raw > 0.0:
        low_thresh = off_ref + 0.15 * delta_raw
        high_thresh = off_ref + 0.80 * delta_raw
        active = [i for i in range(n) if raw_means[i] > low_thresh]
        plateau_all = [i for i in range(n) if raw_means[i] >= high_thresh]
        if active and plateau_all:
            first_active, last_active = active[0], active[-1]
            p_first, p_last = plateau_all[0], plateau_all[-1]
            off_before = list(range(0, first_active))
            rise = list(range(first_active, p_first))
            plateau = [
                i for i in range(p_first, p_last + 1) if raw_means[i] >= high_thresh
            ]
            mid = [
                i for i in range(p_first, p_last + 1) if raw_means[i] < high_thresh
            ]
            fall = list(range(p_last + 1, last_active + 1))
            off_after = list(range(last_active + 1, n))
        else:
            off_before = list(range(n))
    else:
        off_before = list(range(n))

    transition = rise + mid + fall

    # Representative frames: OFF before, ON peak, OFF after.
    if off_before:
        off_rep_idx = _closest_to_median(raw_means, off_before)
    else:
        off_rep_idx = min(range(n), key=lambda i: raw_means[i])
    on_rep_idx = peak_idx
    after_rep_idx = _closest_to_median(raw_means, off_after)

    off_y10 = unpacked_y10_mean(_read_frame(path, off_rep_idx))
    on_y10 = unpacked_y10_mean(_read_frame(path, on_rep_idx))
    after_y10 = (
        unpacked_y10_mean(_read_frame(path, after_rep_idx))
        if after_rep_idx is not None
        else None
    )
    y10_delta = on_y10 - off_y10
    rep_raw_delta = raw_means[on_rep_idx] - raw_means[off_rep_idx]

    off_before_stats = _mean_stats(raw_means, off_before)
    plateau_stats = _mean_stats(raw_means, plateau)
    off_after_stats = _mean_stats(raw_means, off_after)
    contrast_ok = delta_raw > 0.0 and rep_raw_delta >= MIN_RAW_MEAN_DELTA

    return {
        "path": path,
        "file_size": size,
        "trailing_bytes": trailing,
        "total_frames": n,
        "raw_means": raw_means,
        "off_ref": off_ref,
        "peak_idx": peak_idx,
        "peak_raw": peak_raw,
        "delta_raw": delta_raw,
        "off_before": off_before,
        "rise": rise,
        "plateau": plateau,
        "mid": mid,
        "fall": fall,
        "off_after": off_after,
        "transition": transition,
        "off_before_stats": off_before_stats,
        "plateau_stats": plateau_stats,
        "off_after_stats": off_after_stats,
        "off_rep_idx": off_rep_idx,
        "on_rep_idx": on_rep_idx,
        "after_rep_idx": after_rep_idx,
        "off_rep_raw": raw_means[off_rep_idx],
        "on_rep_raw": raw_means[on_rep_idx],
        "after_rep_raw": raw_means[after_rep_idx] if after_rep_idx is not None else None,
        "off_y10": off_y10,
        "on_y10": on_y10,
        "after_y10": after_y10,
        "y10_delta": y10_delta,
        "rep_raw_delta": rep_raw_delta,
        "contrast_ok": contrast_ok,
    }


def print_analysis(result: dict) -> None:
    raw_means: list[float] = result["raw_means"]
    print()
    print("=== Frame analysis (frame# is 0-based) ===")
    print(
        f"File: {result['path']} "
        f"({result['file_size']} bytes, {result['total_frames']} frames, "
        f"trailing incomplete data: {result['trailing_bytes']} bytes)"
    )
    print("Format: 640x480 ip3y / frame=399360 bytes / stride=832 / 25px per 32B")
    print()
    print("[Raw-byte mean by state (simple average over 0..255)]")
    labels = [
        ("OFF (before LED ON)", result["off_before"]),
        ("ON (plateau/peak)", result["plateau"]),
        ("OFF (after LED OFF)", result["off_after"]),
    ]
    for label, indices in labels:
        stats = _mean_stats(raw_means, indices)
        if stats is None:
            print(f"- {label}: none")
            continue
        print(
            f"- {label}: frames {_compress_ranges(indices)} "
            f"({stats['count']} frames), mean={stats['avg']:.4f}, "
            f"range={stats['min']:.4f}..{stats['max']:.4f}"
        )

    transition = result["transition"]
    if transition:
        print(f"- Transition frames ({len(transition)} frames):")
        for i in transition:
            tag = "rise" if i < result["plateau"][0] else "fall/within plateau"
            print(f"    frame#{i}: raw-byte mean={raw_means[i]:.4f} ({tag})")
    else:
        print("- Transition frames: none")

    transition_ranges = _compress_ranges(transition)
    print()
    print("[Dark/bright frame ranges]")
    print(f"- Dark frame range (OFF): {_compress_ranges(result['off_before'] + result['off_after'])}")
    print(f"- Bright frame range (ON plateau): {_compress_ranges(result['plateau'])}")
    print(f"- Transition frames: {transition_ranges}")

    print()
    print("[Representative frame raw-byte mean / unpacked Y10 mean]")
    print(
        f"- OFF (before LED ON) frame#{result['off_rep_idx']}: "
        f"raw-byte mean={result['off_rep_raw']:.4f}, "
        f"Y10 mean={result['off_y10']:.2f} (10bit: 0..1023)"
    )
    print(
        f"- ON (peak) frame#{result['on_rep_idx']}: "
        f"raw-byte mean={result['on_rep_raw']:.4f}, "
        f"Y10 mean={result['on_y10']:.2f}"
    )
    if result["after_rep_idx"] is not None:
        print(
            f"- OFF (after LED OFF) frame#{result['after_rep_idx']}: "
            f"raw-byte mean={result['after_rep_raw']:.4f}, "
            f"Y10 mean={result['after_y10']:.2f}"
        )
    else:
        print("- OFF (after LED OFF): no representative frame (ended before returning to OFF)")
    print(
        f"- Delta (ON peak - OFF before): raw-byte mean={result['rep_raw_delta']:+.4f}, "
        f"Y10 mean={result['y10_delta']:+.2f}"
    )
    print(
        f"- Reference: whole-file raw-byte mean range="
        f"{min(raw_means):.4f}..{max(raw_means):.4f}, "
        f"max frame#{result['peak_idx']}={result['peak_raw']:.4f}, "
        f"OFF reference (median of first {min(START_MIN_FRAMES, len(raw_means))} frames)={result['off_ref']:.4f}"
    )
    print()


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------


def _chown_capture_for_user(path: str) -> None:
    """When run via sudo, give the kept capture file back to the invoking user."""
    if os.geteuid() != 0:
        return
    uid = os.environ.get("SUDO_UID")
    gid = os.environ.get("SUDO_GID")
    if not uid or not gid:
        return
    try:
        os.chown(path, int(uid), int(gid))
    except (OSError, ValueError):
        pass


def run_self_test() -> int:
    capture: CaptureProcess | None = None
    led: SurfaceIrLed | None = None
    capture_path: str | None = None
    exit_code = 0
    t0 = time.monotonic()

    if not os.path.exists(VIDEO_DEVICE):
        print(
            f"Error: {VIDEO_DEVICE} not found. Check the OV7251 media-ctl link setup and "
            "that the device exists (no writes to I2C).",
            file=sys.stderr,
        )
        return 1
    if not os.access(VIDEO_DEVICE, os.R_OK | os.W_OK):
        print(
            f"Error: cannot read/write {VIDEO_DEVICE}. Check video group permissions, etc. "
            "(no writes to I2C).",
            file=sys.stderr,
        )
        return 1

    v4l2_ctl = shutil.which("v4l2-ctl")
    if v4l2_ctl is None:
        print(
            "Error: v4l2-ctl not found (v4l-utils is required). "
            "No writes to I2C.",
            file=sys.stderr,
        )
        return 1

    try:
        fd, capture_path = tempfile.mkstemp(
            prefix="surface_ir_selftest_", suffix=".ip3y.raw"
        )
        os.close(fd)
    except OSError as e:
        print(f"Error: cannot create temporary capture file: {e}", file=sys.stderr)
        return 1

    print("=== Surface Go 1 IR LED self-test ===")
    print(f"capture file: {capture_path}")

    with _install_signal_handlers():
        try:
            capture = CaptureProcess(
                v4l2_ctl, VIDEO_DEVICE, capture_path, STREAM_COUNT, FRAME_SIZE
            )
            capture.start()
            print(f"capture command: {capture.command_line}")
            frames0 = capture.wait_for_frames(
                START_MIN_FRAMES, timeout=CAPTURE_START_TIMEOUT_SECONDS
            )
            print(
                f"capture flowing: confirmed at least {frames0} frames "
                f"(t={time.monotonic() - t0:.3f}s)"
            )

            # Open + verify REVID (read only). No writes happen before this.
            led = SurfaceIrLed()
            print(
                f"TPS68470: {led.bus_path} addr=0x{TPS68470_I2C_ADDR:02x} "
                f"REVID=0x{led.revid:02x} (expected 0x{REVID_EXPECTED:02x}, OK)"
            )

            # Explicit OFF state and OFF baseline period.
            led.led_off()
            print(
                f"WLED2 OFF (baseline): 0x36=0x18, 0x35=0x00 "
                f"(t={time.monotonic() - t0:.3f}s)"
            )
            time.sleep(OFF_SETTLE_SECONDS)

            if capture.poll() is not None:
                capture.stop()
                raise CaptureError(
                    f"v4l2-ctl exited before LED ON (rc={capture.returncode}, "
                    f"frames={capture.frames_written()}). stderr: {capture.stderr_text}"
                )

            # Turn ON at fixed step 1 = 32.5 mA.
            t_on = time.monotonic()
            status_on = led.led_on()
            print(
                f"WLED2 ON (step {WLED_CURRENT_STEP} = {WLED_CURRENT_MA} mA fixed): "
                f"0x29=0x01, 0x2d=0x01, 0x35=0x01, 0x36=0x0d; "
                f"WLEDSTAT(0x29)=0x{status_on:02x} (t={t_on - t0:.3f}s)"
            )
            print("  refresh: auto-refreshing 0x36=0x0d every 1.5 s (background)")

            # Hold about 1 s. Background refresh covers longer holds.
            hold_until = t_on + LED_ON_HOLD_SECONDS
            while True:
                remaining = hold_until - time.monotonic()
                if remaining <= 0:
                    break
                time.sleep(min(0.05, remaining))
                led.check_health()

            status_hold = led.read_reg(WLEDSTAT_REG)
            print(f"WLEDSTAT(0x29) during ON = 0x{status_hold:02x}")
            if status_hold & WLEDSTAT_FAULT_MASK:
                raise LedFaultError(
                    f"WLEDSTAT(0x29)=0x{status_hold:02x}: LEDF/TSD fault bit "
                    f"(0x{WLEDSTAT_FAULT_MASK:02x}) detected"
                )
            led.check_health()

            t_off = time.monotonic()
            led.led_off()
            print(
                f"WLED2 OFF: 0x36=0x18, 0x35=0x00 "
                f"(ON hold {t_off - t_on:.3f}s, t={t_off - t0:.3f}s)"
            )

            rc, stderr_text = capture.wait(timeout=CAPTURE_FINISH_TIMEOUT_SECONDS)
            if rc != 0:
                detail = f" stderr: {stderr_text}" if stderr_text else ""
                raise CaptureError(f"v4l2-ctl exited abnormally (rc={rc}).{detail}")
            print(
                f"capture finished: rc={rc}, {capture.frames_written()} frames written "
                f"(t={time.monotonic() - t0:.3f}s)"
            )

            result = analyze_capture(capture_path)
            print_analysis(result)

            after_off_present = bool(result["off_after"])
            contrast_ok = bool(result["contrast_ok"])
            print("[Verdict]")
            print(
                f"- ON/OFF contrast (representative frame raw-byte mean difference "
                f">= {MIN_RAW_MEAN_DELTA:.2f}): "
                f"{'detected' if contrast_ok else 'unclear'} "
                f"(delta {result['rep_raw_delta']:+.4f}, Y10 delta {result['y10_delta']:+.2f})"
            )
            print(
                f"- Dark frames after LED OFF: "
                f"{'present' if after_off_present else 'none'}"
                + (
                    f" (avg raw-byte mean={result['off_after_stats']['avg']:.4f}, "
                    f"delta vs before OFF={result['off_after_stats']['avg'] - result['off_before_stats']['avg']:+.4f})"
                    if result["off_after_stats"] and result["off_before_stats"]
                    else ""
                )
            )
            if contrast_ok and after_off_present:
                print("- Overall: OK (brighter with LED ON and returns to dark state after OFF)")
                exit_code = 0
            else:
                reasons = []
                if not contrast_ok:
                    reasons.append("ON/OFF brightness difference is unclear")
                if not after_off_present:
                    reasons.append("no dark frames after LED OFF")
                print(f"- Overall: WARNING ({', '.join(reasons)}; exit 2)")
                exit_code = 2
        except SignalTermination as e:
            print(
                f"\nSignal received: {e}. Turning LED OFF and stopping capture.",
                file=sys.stderr,
            )
            exit_code = 128 + e.signum
        except SurfaceIrError as e:
            print(f"Error: {e}", file=sys.stderr)
            exit_code = 1
        except Exception as e:
            print(f"Error: {type(e).__name__}: {e}", file=sys.stderr)
            exit_code = 1
        finally:
            with _cleanup_guard():
                if led is not None:
                    try:
                        led.close()
                    except BaseException as e:
                        print(
                            f"Warning: error during LED OFF / I2C close: {e}",
                            file=sys.stderr,
                        )
                        if exit_code in (0, 2):
                            exit_code = 1
                if capture is not None:
                    try:
                        capture.stop()
                    except BaseException as e:
                        print(
                            f"Warning: error while stopping capture process: {e}",
                            file=sys.stderr,
                        )
                if capture_path is not None and os.path.exists(capture_path):
                    _chown_capture_for_user(capture_path)
                    print(f"capture file kept: {capture_path}")

    return exit_code


# ---------------------------------------------------------------------------
# Read-only status mode
# ---------------------------------------------------------------------------


def run_status() -> int:
    print("TPS68470 read-only status (no I2C writes)")
    try:
        led = SurfaceIrLed()
    except SurfaceIrError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    try:
        print(
            f"I2C: {led.bus_path} addr=0x{TPS68470_I2C_ADDR:02x} "
            f"REVID=0x{led.revid:02x} (expected 0x{REVID_EXPECTED:02x}, OK)"
        )
        for reg, label in (
            (0x29, "WLEDSTAT (0x29)"),
            (0x2D, "WLED2 0x2d"),
            (0x35, "WLED2 0x35"),
            (0x36, "WLED2 0x36"),
        ):
            try:
                value = led.read_reg(reg)
                print(f"  0x{reg:02x} {label} = 0x{value:02x}")
            except SurfaceIrError as e:
                print(f"  0x{reg:02x} {label}: read failed: {e}", file=sys.stderr)
    finally:
        try:
            led.close(turn_off=False)
        except OSError as e:
            print(f"Warning: failed to close I2C: {e}", file=sys.stderr)
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="surface_ir_led.py",
        description=(
            "Helper that controls the Surface Go 1 OV7251 IR camera (/dev/video12, ip3y) and "
            "the TPS68470 WLED2 IR illuminator from user space. "
            "I2C current is fixed at step 1 = 32.5 mA. Does not change PAM/Howdy or kernel settings."
        ),
        epilog=(
            "Examples (run with sudo in your own terminal):\n"
            "  sudo python3 surface_ir_led.py --self-test\n"
            "  sudo python3 surface_ir_led.py --status\n"
            "Note: SIGKILL cannot be caught. The TPS68470 ~13 s watchdog is the final safeguard."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--self-test",
        action="store_true",
        help=(
            "Capture 90 frames from /dev/video12 with v4l2-ctl, run OFF->ON (32.5 mA, ~1 s)->OFF "
            "and check WLEDSTAT, and analyze raw-byte mean / unpacked Y10 mean"
        ),
    )
    group.add_argument(
        "--status",
        action="store_true",
        help="Show TPS68470 REVID and WLED registers read-only (no writes)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if args.status:
        return run_status()
    parser.print_help()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nInterrupted.", file=sys.stderr)
        sys.exit(130)
