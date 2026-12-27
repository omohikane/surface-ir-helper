#!/usr/bin/env bash
set -u

GAIN=${1:-128}
EXPOSURE=${2:-1704}
BIN=/usr/local/libexec/surface-ir-feeder
TS=$(date +%s)
CAP=/tmp/gate5_exposure_${TS}.raw

sudo -v || { echo 'sudo auth failed'; exit 1; }

check_off() {
  local out=$1 label=$2
  local v36 v35
  v36=$(printf '%s\n' "$out" | awk '/0x36 WLED2 0x36 =/{print $NF}')
  v35=$(printf '%s\n' "$out" | awk '/0x35 WLED2 0x35 =/{print $NF}')
  if [ -n "$v36" ] && [ $((v36 & 4)) -eq 0 ] && [ "$v35" = "0x00" ]; then
    echo "[$label] OFF (EN=0, WLEDC2=0): OK"
  else
    echo "[$label] OFF: CHECK (v36=$v36 v35=$v35)"
  fi
}

SUBDEV=""
for s in /sys/class/video4linux/v4l-subdev*; do
  [ -e "$s/name" ] || continue
  name=$(cat "$s/name" 2>/dev/null || true)
  if [ "$name" = "ov7251 9-0060" ]; then
    SUBDEV=/dev/$(basename "$s")
    break
  fi
done
[ -n "$SUBDEV" ] || { echo 'ERROR: ov7251 subdev not found'; exit 1; }
echo "ov7251 subdev: $SUBDEV"

echo "=== set exposure=$EXPOSURE analogue_gain=$GAIN ==="
sudo -n /usr/bin/v4l2-ctl -d "$SUBDEV" --set-ctrl "exposure=${EXPOSURE},analogue_gain=${GAIN}" || { echo 'set-ctrl failed'; exit 1; }
sudo -n /usr/bin/v4l2-ctl -d "$SUBDEV" --list-ctrls 2>&1 | grep -E 'exposure|analogue_gain' || true

echo '=== service / idle status ==='
systemctl is-active surface-ir-feeder.service 2>&1 || true
st=$(sudo -n "$BIN" --status 2>&1)
printf '%s\n' "$st"
check_off "$st" "before capture"

echo '=== capture 30 BGR24 frames via root reader ==='
sudo -n /usr/bin/v4l2-ctl -d /dev/video20 --stream-mmap --stream-count=30 --stream-to="$CAP" 2>&1
RC=$?
echo "reader_rc=$RC size=$(stat -c%s "$CAP" 2>/dev/null || echo 0)"
sudo -n chown "$(id -u):$(id -g)" "$CAP" 2>/dev/null || true
sleep 4

echo '=== feeder journal tail ==='
sudo -n journalctl -u surface-ir-feeder.service -n 15 --no-pager 2>&1 | tail -n 15 || true

echo '=== brightness analysis ==='
python3 - "$CAP" <<'PY'
import os, sys
import numpy as np
p = sys.argv[1]
fs = 640 * 480 * 3
if not os.path.exists(p):
    print('capture missing')
    raise SystemExit(0)
data = open(p, 'rb').read()
n = len(data) // fs
print(f'file={p} bytes={len(data)} frames={n} remainder={len(data) % fs}')
darks = []
for i in range(n):
    arr = np.frombuffer(data[i*fs:(i+1)*fs], dtype=np.uint8).reshape(480, 640, 3)
    g = arr[:, :, 0]
    mean = float(g.mean())
    dark = float((g < 32).mean() * 100.0)
    darks.append(dark)
    if i < 5 or i % 5 == 0 or i == n - 1:
        print(f'frame {i:2d}: mean={mean:.2f} dark<32={dark:.3f}%')
if darks:
    print(f'dark<32 avg={sum(darks)/len(darks):.3f}% min={min(darks):.3f}% max={max(darks):.3f}%')
PY

echo '=== status after capture ==='
st=$(sudo -n "$BIN" --status 2>&1)
printf '%s\n' "$st"
check_off "$st" "after capture"
systemctl is-active surface-ir-feeder.service 2>&1 || true
echo "capture: $CAP"
