#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
FEEDER="${FEEDER:-$REPO_ROOT/feeder/surface_ir_feeder}"
DEV=/dev/video20
TS=$(date +%s)
CAP=/tmp/gate3_capture_${TS}.raw
LOG=/tmp/gate3_feeder_${TS}.log
RLOG=/tmp/gate3_reader_${TS}.log
FPID=""
RPID=""

pattern="^${FEEDER} --foreground"

kill_feeder() {
  local sig=${1:-TERM}
  pkill -"$sig" -f "$pattern" 2>/dev/null || true
}

cleanup() {
  [ -n "$RPID" ] && kill "$RPID" 2>/dev/null || true
  kill_feeder TERM
  wait 2>/dev/null || true
  if pgrep -f "$pattern" >/dev/null 2>&1; then
    kill_feeder TERM
    sleep 1
  fi
}
trap cleanup EXIT INT TERM

wait_feeder_ready() {
  local log=$1
  for _ in $(seq 1 80); do
    grep -q 'loopback writer ready' "$log" 2>/dev/null && return 0
    sleep 0.1
  done
  return 1
}

wait_pid_exit() {
  local pid=$1 secs=$2
  local n=$((secs * 10))
  for _ in $(seq 1 "$n"); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  return 1
}

show_status() {
  sudo -n "$FEEDER" --status 2>&1
}

check_off() {
  local out=$1 label=$2
  if printf '%s\n' "$out" | grep -q '0x36 WLED2 0x36 = 0x18' && \
     printf '%s\n' "$out" | grep -q '0x35 WLED2 0x35 = 0x00'; then
    echo "[$label] LED OFF registers: OK"
  else
    echo "[$label] LED OFF registers: CHECK"
  fi
}

check_on() {
  local out=$1 label=$2
  if printf '%s\n' "$out" | grep -q '0x36 WLED2 0x36 = 0x0d' && \
     printf '%s\n' "$out" | grep -q '0x35 WLED2 0x35 = 0x01'; then
    echo "[$label] LED ON registers: OK"
  else
    echo "[$label] LED ON registers: CHECK"
  fi
}

echo "=== sudo auth ==="
sudo -v || { echo 'sudo auth failed'; exit 1; }

if pgrep -f "$pattern" >/dev/null 2>&1; then
  echo 'ERROR: surface_ir_feeder foreground is already running'
  pgrep -af "$pattern" || true
  exit 1
fi

echo "=== preflight --check ==="
sudo -n "$FEEDER" --check || { echo 'preflight failed'; exit 1; }

echo "=== Test 1: --foreground --once --timeout 10 ==="
: > "$LOG"
sudo -n "$FEEDER" --foreground --once --timeout 10 --verbose >"$LOG" 2>&1 &
FPID=$!
if ! wait_feeder_ready "$LOG"; then
  echo 'FAIL: feeder did not become ready'
  cat "$LOG"
  exit 1
fi
echo 'loopback ready'
st_pre=$(show_status)
printf '%s\n' "$st_pre"
check_off "$st_pre" "before reader"

rm -f "$CAP"
: > "$RLOG"
v4l2-ctl -d "$DEV" --stream-mmap --stream-count=90 --stream-to="$CAP" >"$RLOG" 2>&1 &
RPID=$!
sleep 1.5
st_on=$(show_status)
printf '%s\n' "$st_on"
check_on "$st_on" "during reader"
wait "$RPID"; RRC=$?; RPID=""
echo "reader rc=$RRC size=$(stat -c%s "$CAP" 2>/dev/null || echo 0)"

if wait_pid_exit "$FPID" 12; then
  wait "$FPID"; FRC=$?
else
  echo 'feeder did not exit within 12s; sending SIGTERM'
  kill_feeder TERM
  wait "$FPID"; FRC=$?
fi
FPID=""
echo "feeder rc=$FRC"

st_post=$(show_status)
printf '%s\n' "$st_post"
check_off "$st_post" "after feeder exit"

echo '--- feeder log ---'
tail -n 80 "$LOG" || true
echo '--- reader log ---'
tail -n 20 "$RLOG" || true

echo '--- capture analysis ---'
python3 - "$CAP" <<'PY'
import os, sys
path = sys.argv[1]
fs = 640 * 480 * 3
if not os.path.exists(path):
    print('capture missing')
    raise SystemExit(0)
data = open(path, 'rb').read()
n = len(data) // fs
print(f'file={path} bytes={len(data)} frames={n} remainder={len(data)%fs}')
if n:
    means = [sum(data[i*fs:(i+1)*fs]) / fs for i in range(n)]
    for i in range(0, n, 5):
        print(f'frame {i:3d}: mean={means[i]:.2f}')
    print(f'min_mean={min(means):.2f} max_mean={max(means):.2f} nonzero_frames={sum(1 for m in means if m > 0.5)}')
PY

for sig in INT TERM; do
  echo "=== Test 2: SIG$sig while LED ON ==="
  LOG2=/tmp/gate3_sig_${sig}_${TS}.log
  : > "$LOG2"
  sudo -n "$FEEDER" --foreground --timeout 20 --verbose >"$LOG2" 2>&1 &
  FPID=$!
  if ! wait_feeder_ready "$LOG2"; then
    echo "FAIL: feeder not ready for SIG$sig"
    tail -n 40 "$LOG2"
    exit 1
  fi
  v4l2-ctl -d "$DEV" --stream-mmap --stream-count=1000 >/dev/null 2>&1 &
  RPID=$!
  sleep 1.5
  st=$(show_status)
  printf '%s\n' "$st"
  check_on "$st" "SIG$sig before signal"
  kill_feeder "$sig"
  if wait_pid_exit "$FPID" 6; then
    wait "$FPID"; SRC=$?
  else
    echo "feeder did not exit after SIG$sig; killing"
    kill_feeder TERM
    wait "$FPID"; SRC=$?
  fi
  FPID=""
  kill "$RPID" 2>/dev/null || true
  wait "$RPID" 2>/dev/null || true
  RPID=""
  echo "signal exit rc=$SRC (expected $([ "$sig" = INT ] && echo 130 || echo 143))"
  st2=$(show_status)
  printf '%s\n' "$st2"
  check_off "$st2" "SIG$sig after signal"
  echo '--- signal feeder log tail ---'
  tail -n 40 "$LOG2" || true
done

echo '=== Test 3: reader kill -9 ==='
LOG3=/tmp/gate3_reader_kill_${TS}.log
: > "$LOG3"
sudo -n "$FEEDER" --foreground --once --timeout 20 --verbose >"$LOG3" 2>&1 &
FPID=$!
if ! wait_feeder_ready "$LOG3"; then
  echo 'FAIL: feeder not ready for reader-kill test'
  tail -n 40 "$LOG3"
  exit 1
fi
v4l2-ctl -d "$DEV" --stream-mmap --stream-count=1000 >/dev/null 2>&1 &
RPID=$!
sleep 1.5
st=$(show_status)
printf '%s\n' "$st"
check_on "$st" "before reader kill"
kill -9 "$RPID" 2>/dev/null || true
wait "$RPID" 2>/dev/null || true
RPID=""
echo 'reader killed -9; waiting for feeder to end session'
if wait_pid_exit "$FPID" 8; then
  wait "$FPID"; KRC=$?
else
  echo 'feeder did not exit after reader kill; sending SIGTERM'
  kill_feeder TERM
  wait "$FPID"; KRC=$?
fi
FPID=""
echo "feeder rc=$KRC (expected 0 for --once reader-gone)"
st2=$(show_status)
printf '%s\n' "$st2"
check_off "$st2" "after reader kill"
echo '--- reader-kill feeder log tail ---'
tail -n 60 "$LOG3" || true

echo '=== final status ==='
final=$(show_status)
printf '%s\n' "$final"
check_off "$final" "final"
echo '=== running feeder check ==='
if pgrep -f "$pattern" >/dev/null 2>&1; then
  echo 'WARNING: feeder still running'
  pgrep -af "$pattern" || true
else
  echo 'no feeder process running'
fi

echo "log: $LOG"
echo "capture: $CAP"
