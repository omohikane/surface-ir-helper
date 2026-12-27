#!/usr/bin/env bash
set -u

BIN=/usr/local/libexec/surface-ir-feeder
HOWDY_USER="${1:-$(id -un)}"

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

echo '=== service state before test ==='
systemctl is-active surface-ir-feeder.service 2>&1 || true
st=$(sudo -n "$BIN" --status 2>&1)
printf '%s\n' "$st"
check_off "$st" "before howdy test"

echo '=== howdy test (offscreen, timeout 8s) ==='
sudo -n env QT_QPA_PLATFORM=offscreen timeout 8 howdy -U "$HOWDY_USER" test 2>&1
RC=$?
echo "howdy test rc=$RC (124 expected from timeout; 0/124 acceptable if no Qt crash)"
sleep 4

echo '=== feeder journal tail ==='
sudo -n journalctl -u surface-ir-feeder.service -n 25 --no-pager 2>&1 | tail -n 25 || true

echo '=== status after test ==='
st=$(sudo -n "$BIN" --status 2>&1)
printf '%s\n' "$st"
check_off "$st" "after howdy test"
systemctl is-active surface-ir-feeder.service 2>&1 || true
