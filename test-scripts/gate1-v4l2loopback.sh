#!/usr/bin/env bash
set -u
DEV=/dev/video20
TMP=$(mktemp /tmp/v4l2loopback_synth.XXXXXX.raw)
FFPID=""

cleanup() {
  if [ -n "$FFPID" ]; then
    kill "$FFPID" 2>/dev/null || true
    wait "$FFPID" 2>/dev/null || true
  fi
  rm -f "$TMP"
}
trap cleanup EXIT INT TERM

echo '=== Secure Boot / kernel ==='
bootctl status 2>&1 | grep -iE 'Secure Boot|Setup Mode' || true
uname -r

echo '=== install v4l2loopback ==='
sudo pacman -S --needed --noconfirm v4l2loopback-dkms v4l2loopback-utils || { echo 'pacman failed'; exit 1; }

echo '=== dkms status ==='
sudo dkms status 2>&1 || true

echo '=== load module with options ==='
sudo modprobe -r v4l2loopback 2>/dev/null || true
sudo modprobe v4l2loopback devices=1 video_nr=20 card_label=Surface_IR exclusive_caps=1 || { echo 'modprobe failed'; exit 1; }
sleep 1

echo '=== loopback device ==='
ls -l "$DEV" 2>&1 || true
getfacl -p "$DEV" 2>&1 || true
v4l2-ctl --list-devices 2>&1
cat /sys/class/video4linux/video20/name 2>&1 || true

echo '=== module params ==='
for f in /sys/module/v4l2loopback/parameters/*; do
  [ -e "$f" ] || continue
  printf '%s=' "$(basename "$f")"; cat "$f"; echo
done

echo '=== caps before writer ==='
v4l2-ctl -d "$DEV" --list-formats-out 2>&1 || true
v4l2-ctl -d "$DEV" --list-formats-in 2>&1 || true
v4l2-ctl -d "$DEV" --info 2>&1 || true

echo '=== start synthetic writer ==='
ffmpeg -hide_banner -loglevel error -re -f lavfi -i testsrc=size=640x480:rate=30 -pix_fmt yuv420p -f v4l2 "$DEV" &
FFPID=$!
sleep 1
if ! kill -0 "$FFPID" 2>/dev/null; then
  echo 'ffmpeg writer exited early'
  wait "$FFPID" 2>/dev/null || true
  FFPID=""
  exit 1
fi

echo '=== caps while writer open ==='
v4l2-ctl -d "$DEV" --list-formats-out 2>&1 || true
v4l2-ctl -d "$DEV" --list-formats-in 2>&1 || true
v4l2-ctl -d "$DEV" --get-fmt-video 2>&1 || true

echo '=== openers via /proc fd scan ==='
python3 - "$DEV" <<'PY'
import os, glob, sys
dev=sys.argv[1]
st=os.stat(dev)
found=0
for p in sorted(glob.glob('/proc/[0-9]*/fd/*')):
    try:
        if os.stat(p).st_rdev == st.st_rdev:
            print(p, '->', os.readlink(p))
            found += 1
    except OSError:
        pass
print('openers_found=', found)
PY

echo '=== reader test ==='
timeout 8 v4l2-ctl -d "$DEV" --stream-mmap --stream-count=30 --stream-to="$TMP" 2>&1
RC=$?
SZ=$(stat -c%s "$TMP" 2>/dev/null || echo 0)
echo "reader_rc=$RC raw_size=$SZ"
if [ "$RC" -eq 0 ] && [ "$SZ" -gt 0 ]; then
  echo 'reader test OK'
else
  echo 'reader test FAILED'
fi

kill "$FFPID" 2>/dev/null || true
wait "$FFPID" 2>/dev/null || true
FFPID=""

if [ "$RC" -eq 0 ] && [ "$SZ" -gt 0 ]; then
  echo '=== write /etc/modprobe.d/v4l2loopback.conf ==='
  printf 'options v4l2loopback devices=1 video_nr=20 card_label=Surface_IR exclusive_caps=1\n' | sudo tee /etc/modprobe.d/v4l2loopback.conf
  echo '=== reload from config ==='
  sudo modprobe -r v4l2loopback
  sudo modprobe v4l2loopback
  sleep 1
  ls -l "$DEV"
  cat /sys/class/video4linux/video20/name 2>&1 || true
else
  echo 'reader test failed; persistent config not written'
fi
