#!/usr/bin/env bash
set -u

BIN=/usr/local/libexec/surface-ir-feeder
DEV=/dev/video20
TS=$(date +%s)
CAP=/tmp/gate4_postboot_capture_${TS}.raw
RPID=""

cleanup() {
  [ -n "$RPID" ] && sudo -n pkill -TERM -x v4l2-ctl 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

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

check_on() {
  local out=$1 label=$2
  local v36 v35
  v36=$(printf '%s\n' "$out" | awk '/0x36 WLED2 0x36 =/{print $NF}')
  v35=$(printf '%s\n' "$out" | awk '/0x35 WLED2 0x35 =/{print $NF}')
  if [ -n "$v36" ] && [ $((v36 & 4)) -ne 0 ] && [ $((v36 & 3)) -eq 1 ]; then
    echo "[$label] ON (EN=1, MODE=torch): OK (v36=$v36 v35=$v35)"
  else
    echo "[$label] ON: CHECK (v36=$v36 v35=$v35)"
  fi
}

echo '=== boot ==='
uptime -s 2>&1 || true
uptime -p 2>&1 || true

echo '=== service enabled/active ==='
systemctl is-enabled surface-ir-feeder.service 2>&1 || true
systemctl is-active surface-ir-feeder.service 2>&1 || true
systemctl show -p ActiveState -p Result -p ExecMainStatus -p ExecMainPID surface-ir-feeder.service 2>&1 || true

echo '=== modules / module params / config ==='
lsmod | grep -E '^(i2c_dev|v4l2loopback) ' || true
for f in /sys/module/v4l2loopback/parameters/exclusive_caps /sys/module/v4l2loopback/parameters/video_nr; do
  [ -r "$f" ] && echo "$(basename "$f")=$(cat "$f")"
done
cat /etc/modprobe.d/v4l2loopback.conf 2>&1 || true

echo '=== loopback device ==='
ls -l "$DEV" 2>&1 || true
cat /sys/class/video4linux/video20/name 2>&1 || true

echo '=== media link state ==='
LINK_OK=0
for m in /dev/media*; do
  [ -e "$m" ] || continue
  out=$(sudo -n /usr/bin/media-ctl -d "$m" -p 2>&1) || continue
  if ! printf '%s\n' "$out" | grep -q 'driver *ipu3-cio2'; then
    continue
  fi
  echo "media device: $m"
  printf '%s\n' "$out" | grep -A6 'ipu3-csi2 2 (' | head -n 16 || true
  link_line=$(printf '%s\n' "$out" | awk '/ipu3-csi2 2 \(/{f=1} f&&/ov7251 [0-9]*-[0-9a-f]*/{print; exit}')
  echo "link_line=$link_line"
  if printf '%s\n' "$link_line" | grep -q '\[ENABLED\]'; then
    LINK_OK=1
  fi
  break
done
if [ "$LINK_OK" -eq 1 ]; then
  echo 'media link ov7251 -> ipu3-csi2 2: ENABLED'
else
  echo 'media link ov7251 -> ipu3-csi2 2: NOT ENABLED'
fi

echo '=== read-only preflight --check ==='
sudo -n "$BIN" --check 2>&1 || true

echo '=== idle status ==='
st=$(sudo -n "$BIN" --status 2>&1)
printf '%s\n' "$st"
check_off "$st" "idle after reboot"

if [ "$LINK_OK" -eq 1 ] && systemctl is-active --quiet surface-ir-feeder.service; then
  echo '=== reader test after reboot ==='
  echo 'reader runs as root (matches Howdy/PAM) because postboot device ACL may belong to plasmalogin'
  rm -f "$CAP"
  sudo -n /usr/bin/v4l2-ctl -d "$DEV" --stream-mmap --stream-count=90 --stream-to="$CAP" >/tmp/gate4_postboot_reader_${TS}.log 2>&1 &
  RPID=$!
  sleep 1.5
  st=$(sudo -n "$BIN" --status 2>&1)
  printf '%s\n' "$st"
  check_on "$st" "during reader after reboot"
  wait "$RPID"; RRC=$?; RPID=""
  echo "reader rc=$RRC size=$(stat -c%s "$CAP" 2>/dev/null || echo 0)"
  sudo -n chown "$(id -u):$(id -g)" "$CAP" 2>/dev/null || true
  sleep 4
  st=$(sudo -n "$BIN" --status 2>&1)
  printf '%s\n' "$st"
  check_off "$st" "after reader after reboot"
else
  echo 'reader test skipped: media link not enabled or service not active'
fi

echo '=== journal tail ==='
sudo -n journalctl -u surface-ir-feeder.service -n 40 --no-pager 2>&1 | tail -n 40 || true

echo "capture: $CAP"
