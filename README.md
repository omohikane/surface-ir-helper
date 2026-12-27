# surface-ir-helper

A userspace helper for the IR camera and IR illuminator of the **Surface Go 1 (1st generation) only**.

- Target device: **Surface Go 1st generation (Surface Go 1) only**
- Tested environment: EndeavourOS / Arch Linux with the linux-surface custom kernel **7.3.10**
- **Operation on other Surface models or other kernels is untested** (the hardware configuration and ACPI topology are assumed)

This repository converts `ip3y` frames from the OV7251 IR camera to BGR24 in userspace and writes them to v4l2loopback, while controlling WLED2 of the TPS68470 PMIC as the IR illuminator. It is intended for face-recognition consumers such as Howdy to read from `/dev/video20`.

> **Automated PAM / face authentication setup is not performed.** Installing or editing Howdy or PAM is left entirely to the user's own judgment and responsibility (see below).

---

## How it works

### Video pipeline

| Stage | Description |
| --- | --- |
| Sensor / bus | OV7251 IR camera, Intel IPU3 / CIO2 path (`ipu3-csi2 2` → `ipu3-cio2 2`) |
| Capture format | `ip3y`, 640x480, Y10 (10-bit monochrome) |
| Conversion | The C11 `surface_ir_feeder` converts to BGR24 using a scalar `ip3y` unpack implementation |
| Output | v4l2loopback `Surface_IR` device `/dev/video20` (BGR24 640x480) |
| Consumers | Howdy and other V4L2 consumers |

`ip3y` packs 10-bit luminance (Y10), and the Y8 representation on the C side is `y10 >> 2` (integer shift). Therefore `mean(Y8) == mean(Y10) / 4` does not hold (see the measured values below).

### IR illuminator (TPS68470 PMIC)

- I2C path: `i2c-INT3472:05`, address `0x4D`
- Before startup, `REVID (0xFF) == 0x21` is verified; on mismatch, no writes are performed and the process exits
- **The IR current is fixed at step 1 = 32.5 mA** (there is no CLI option for current or brightness)
- While the LED is ON, `0x36 = 0x0d` is written **every 1.5 seconds** as a watchdog refresh, and `WLEDSTAT (0x29)` is monitored
- On **every handled exit path** — normal shutdown, errors, catchable signals, etc. — LED OFF (`0x36=0x18`, `0x35=0x00`) is attempted
- **SIGKILL cannot be caught.** The TPS68470's approximately **13-second** hardware watchdog is the final fallback

### Setup and service

- `feeder/deploy/surface-ir-media-setup`
  - Discovers the `ipu3-cio2` media device and enables the OV7251 → `ipu3-csi2 2` link
  - Sets the format to `Y10_1X10/640x480`
  - Configures the capture node for `ip3y` 640x480
  - Sets `exposure=1704` and `analogue_gain=256` on the OV7251 subdevice
- `feeder/deploy/surface-ir-feeder.service`
  - Runs `modprobe i2c-dev`, `modprobe v4l2loopback`, and `surface-ir-media-setup` via `ExecStartPre`
  - Starts `/usr/local/libexec/surface-ir-feeder --service`
  - Configures systemd sandboxing (`ProtectSystem=strict`, `ProtectHome=yes`, `PrivateTmp=yes`, `NoNewPrivileges=yes`, etc.)
- `surface_ir_led.py`
  - Standalone I2C LED self-test / status helper (`--self-test`, `--status`)
  - Does not modify kernel, PAM, or systemd configuration
  - Requires root / I2C access. **Do not operate the same camera / I2C bus simultaneously with the feeder**

---

## Measured reference values (not guarantees)

The following are reference measurements taken on this machine; results vary with individual hardware, kernel, and environment.

| Item | Value |
| --- | --- |
| Y10 frame mean | LED OFF approx. **64.03** → LED ON approx. **239.37** |
| Y8 / BGR mean | **15.66** → **59.48** (C output Y8 is `y10 >> 2`, so it does not equal `mean(Y10)/4`) |
| Software unpack benchmark | **1.0505 ms/frame (approx. 1.1 ms/frame, 951.9 fps)** |

The benchmark is an **offline** measurement using 90 synthetic frames × 100 iterations. It is not the throughput or capture rate of the real camera.

---

## Requirements

- **Surface Go 1**
- linux-surface custom kernel and headers (install `linux-surface` and `linux-surface-headers` from the `[linux-surface]` repository)
- Arch Linux / EndeavourOS
- Packages: `v4l2loopback-dkms`, `v4l2loopback-utils`, `v4l-utils` (`media-ctl`, `v4l2-ctl`), `gcc`, `make`, `python3`, `systemd`
- root / sudo privileges for I2C, module, and service operations

### v4l2loopback module configuration

Add the following to `/etc/modprobe.d/v4l2loopback.conf`:

```conf
options v4l2loopback devices=1 video_nr=20 card_label=Surface_IR exclusive_caps=1
```

### Howdy and AVX note

The Surface Go 1 CPU **does not support AVX**. Building the AUR `python-dlib` package as-is can cause Howdy to fail with `Illegal instruction` and similar errors:

1. Build `python-dlib` with `_build_cuda=0` and `USE_AVX_INSTRUCTIONS=OFF`
2. Before installing, verify that the generated `_dlib_pybind11*.so` contains no `ymm` / `zmm` register instructions (e.g. `objdump -d ... | grep -E '\b(y|z)mm'`, `strings`, etc.)
3. Then build and install `howdy`

Example Howdy configuration (`/etc/howdy/config.ini`):

```ini
[video]
device_path = /dev/video20
max_height = 240
timeout = 8
certainty = 3.5
```

Start tuning `certainty` around **3.5–4.0** as an initial value.

> Face models, captured images, and AUR build trees are not included in this repository. Face models are private per-user data.

---

## Installation

Run the following from the repository root.

### 1. Build

```bash
make -C feeder
```

This produces `feeder/surface_ir_feeder` (the build artifact is gitignored).

### 2. v4l2loopback configuration and module loading

```bash
printf 'options v4l2loopback devices=1 video_nr=20 card_label=Surface_IR exclusive_caps=1\n' \
  | sudo tee /etc/modprobe.d/v4l2loopback.conf
sudo modprobe i2c-dev v4l2loopback
```

### 3. Install files and enable the service

```bash
sudo install -D -o root -g root -m 0755 feeder/surface_ir_feeder /usr/local/libexec/surface-ir-feeder
sudo install -D -o root -g root -m 0755 feeder/deploy/surface-ir-media-setup /usr/local/libexec/surface-ir-media-setup
sudo install -D -o root -g root -m 0644 feeder/deploy/surface-ir-feeder.service /etc/systemd/system/surface-ir-feeder.service
sudo systemctl daemon-reload && sudo systemctl enable --now surface-ir-feeder.service
```

### 4. Verification

```bash
systemctl status surface-ir-feeder.service
v4l2-ctl --list-devices          # Surface_IR /dev/video20 should appear
sudo /usr/local/libexec/surface-ir-feeder --check
sudo /usr/local/libexec/surface-ir-feeder --status
```

Example LED helper invocations:

```bash
sudo python3 surface_ir_led.py --status
sudo python3 surface_ir_led.py --self-test
```

`--self-test` / `--status` require root (I2C access). Do not operate the same camera / I2C bus while the feeder service is running (stop the service temporarily if needed).

---

## Usage / CLI

### `feeder/surface_ir_feeder` (after installation: `/usr/local/libexec/surface-ir-feeder`)

| Mode / option | Description |
| --- | --- |
| `--service` | Device-wait loop (for the systemd service) |
| `--foreground [--once] [--timeout=SECS] [--max-frames=N]` | Manual run in a terminal. `--once` exits after one session, `--timeout` limits total runtime, `--max-frames` limits the number of frames sent |
| `--status` | Read-only REVID + WLED2 register dump |
| `--check` | Read-only preflight (capture / loopback format check, REVID verification; no STREAMON and no LED writes) |
| `--unpack-file IN --out-bgr OUT` | Convert an `ip3y` file to a BGR24 file |
| `--benchmark FILE [--iters N]` | Offline unpack speed benchmark |
| `--verbose` | Output detailed diagnostics to stderr |
| `--help` | Display help |

`--once` / `--timeout` / `--max-frames` may only be specified together with `--foreground`. `--iters` is exclusive to `--benchmark`.

### `surface_ir_led.py`

| Mode | Description |
| --- | --- |
| `--self-test` | Captures 90 frames with `v4l2-ctl`, checks OFF → ON (32.5 mA, approx. 1 second) → OFF and WLEDSTAT, and analyzes raw-byte / Y10 means |
| `--status` | Read-only display of TPS68470 REVID and WLED registers (no writes) |

---

## Included test scripts

The scripts in `test-scripts/` assume the installed service (`/usr/local/libexec/surface-ir-feeder` and `surface-ir-feeder.service`). Many require root / sudo and create temporary capture files in `/tmp`. No personal paths are included.

| Script | Purpose |
| --- | --- |
| `gate1-v4l2loopback.sh` | v4l2loopback installation, module options, and synthetic writer/reader verification |
| `gate3-test.sh` | LED ON/OFF, signal, and reader disconnect tests using the in-repo built feeder |
| `gate3-signal-test.sh` | Same as above, focused on verifying LED OFF on SIGINT / SIGTERM |
| `gate4-postboot.sh` | Service, media link, and capture verification after reboot |
| `gate5-brightness-check.sh` | Brightness / dark-pixel ratio analysis of BGR24 captures |
| `gate5-exposure-test.sh` | Change OV7251 `exposure` / `analogue_gain` and check brightness (`[gain] [exposure]`) |
| `gate5-howdy-test.sh` | Run Howdy test plus LED state check (`[user]`, defaults to the current user) |
| `gate5-recognition-check.sh` | Howdy distance / recognition score diagnostics (`[user] [seconds]`, requires Howdy installed) |

Run examples:

```bash
# After installation and with the service running
sudo bash test-scripts/gate4-postboot.sh
sudo bash test-scripts/gate5-brightness-check.sh
bash test-scripts/gate5-howdy-test.sh          # defaults to the current user when omitted
bash test-scripts/gate5-recognition-check.sh   # [user] [seconds]

# gate3-* uses the in-repo binary built by make -C feeder
sudo bash test-scripts/gate3-test.sh
sudo bash test-scripts/gate3-signal-test.sh
```

`gate3-*` supports overriding the binary path via the `FEEDER` environment variable.

---

## PAM / face authentication (not automated)

**This repository does not install or modify Howdy or PAM.** Adding `auth sufficient pam_howdy.so` to files such as `/etc/pam.d/sudo`, `/etc/pam.d/kde`, and `/etc/pam.d/swaylock` is **entirely manual** and done at your own risk.

Safety recommendations:

- Always keep a password fallback (`auth include ...`)
- Back up PAM files before editing
- Ensure TTY or SSH access remains available as a recovery path
- `swaylock` calls PAM only when Enter is pressed and does not display PAM text messages. Depending on the version, an additional Enter / Unlock action may be required after authentication. Behavior differs between desktop lockers, so beware of locking yourself out
- Face model data is not included in this repository. Manage enrollment and models separately as private per-user data

---

## Known limitations

- Kernel messages such as `ipu3-cio2 ... CSI-2 receiver port 2: DPHY synchronization error` can occur frequently on this hardware. Capture continued during testing, but noise and kernel-version-dependent behavior are possible
- **Surface Go 1 only.** It is tied to the `/dev/video20` loopback and the OV7251 / TPS68470 ACPI topology. Dynamic resolution of the `ipu3-cio2 2` capture node is implemented, but other hardware is unsupported
- The IR emitter current is **fixed at 32.5 mA** by design, with no option to change brightness or current. The helper itself does not modify kernel, PAM, or systemd configuration
- Initial frames right after LED ON are discarded, but dark or noisy frames may still occur. `--benchmark` measures offline unpack speed, not the real capture rate
- Behavior may vary due to DPHY errors, internal `media-ctl` links, or firmware / kernel differences. Use `media-ctl -p` / `v4l2-ctl --list-devices` for investigation
- **SIGKILL cannot be caught.** Only the approximately 13-second TPS68470 watchdog serves as the final fallback, so exit cleanly whenever possible

---

## Repository layout

```text
surface-ir-helper/
├── LICENSE                                  # MIT License
├── README.md                                # This file
├── .gitignore                               # Ignore build artifacts / captures
├── surface_ir_led.py                        # TPS68470 WLED2 standalone test / status
├── feeder/
│   ├── Makefile                             # C11 build
│   ├── ip3y_unpack.c / ip3y_unpack.h        # ip3y (Y10) -> BGR24 unpack
│   ├── surface_ir_feeder.c                  # Capture / LED control / loopback writing
│   └── deploy/
│       ├── surface-ir-media-setup           # media-ctl / v4l2-ctl setup script
│       └── surface-ir-feeder.service        # systemd unit
└── test-scripts/
    ├── gate1-v4l2loopback.sh
    ├── gate3-test.sh
    ├── gate3-signal-test.sh
    ├── gate4-postboot.sh
    ├── gate5-brightness-check.sh
    ├── gate5-exposure-test.sh
    ├── gate5-howdy-test.sh
    └── gate5-recognition-check.sh
```

---

## License

MIT License (see [LICENSE](LICENSE) for details; Copyright (c) 2026 surface-ir-helper contributors).

**Clean-room statement**: The C11, Python, and shell code in this project is a clean-room implementation; no code was copied from prior third-party projects. `surface_ir_feeder.c` was written against hardware facts and this project's own `surface_ir_led.py` reference. Register values (such as the TPS68470 WLED2 sequences) and the `ip3y` format calculations are based on publicly available hardware information and measurements performed within this project. External dependencies (linux-surface, v4l2loopback, v4l-utils, Howdy) are separate projects governed by their own licenses.

## Disclaimer

This software is provided **AS IS, without warranty of any kind**. Because it manipulates PMIC registers over I2C and controls the IR emitter, misconfiguration or hardware differences may affect the device. Use is at your own risk, and the authors and contributors accept no liability for any damage. Verify the contents before use, and keep backups and a recovery path available.
