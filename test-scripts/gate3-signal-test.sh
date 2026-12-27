#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
FEEDER="${FEEDER:-$REPO_ROOT/feeder/surface_ir_feeder}"
DEV=/dev/video20
TS=$(date +%s)
FPID=""
RPID=""

cleanup() {
  [ -n "$RPID" ] && kill "$RPID" 2>/dev/null || true
  sudo -n pkill -TERM -x surface_ir_feed 2>/dev/null || true
  sudo -n pkill -TERM -f "^${FEEDER} --foreground" 2>/dev/null || true
  wait 2>/dev/null || true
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

check_on() {
  local out=$1 label=$2
  if printf '%s\n' "$out" | grep -q '0x36 WLED2 0x36 = 0x0d' && \
     printf '%s\n' "$out" | grep -q '0x35 WLED2 0x35 = 0x01'; then
    echo "[$label] LED ON registers: OK"
  else
    echo "[$label] LED ON registers: CHECK"
  fi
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

get_feeder_pids() {
  sudo -n pgrep -x surface_ir_feed 2>/dev/null || \
    sudo -n pgrep -f "^${FEEDER} --foreground" 2>/dev/null || true
}

send_signal() {
  local sig=$1
  local pids
  pids=$(get_feeder_pids)
  if [ -z "$pids" ]; then
    echo "ERROR: no feeder PID found"
    return 1
  fi
  echo "sending SIG$sig to PID(s): $pids"
  sudo -n kill -"$sig" $pids
}

echo '=== sudo auth ==='
sudo -v || { echo 'sudo auth failed'; exit 1; }

if [ -n "$(get_feeder_pids)" ]; then
  echo 'ERROR: feeder already running:'
  get_feeder_pids
  exit 1
fi

for sig in INT TERM; do
  echo "=== Signal test: SIG$sig while LED ON ==="
  LOG=/tmp/gate3_signal_${sig}_${TS}.log
  : > "$LOG"
  sudo -n "$FEEDER" --foreground --timeout 20 --verbose >"$LOG" 2>&1 &
  FPID=$!
  if ! wait_feeder_ready "$LOG"; then
    echo "FAIL: feeder not ready for SIG$sig"
    tail -n 60 "$LOG"
    exit 1
  fi
  echo 'loopback ready'
  v4l2-ctl -d "$DEV" --stream-mmap --stream-count=1000 >/dev/null 2>&1 &
  RPID=$!
  sleep 1.5
  st=$(show_status)
  printf '%s\n' "$st"
  check_on "$st" "SIG$sig before signal"
  echo 'current feeder PID(s):'
  get_feeder_pids
  if ! send_signal "$sig"; then
    echo "FAIL: could not signal feeder for SIG$sig"
    exit 1
  fi
  if wait_pid_exit "$FPID" 6; then
    wait "$FPID"; SRC=$?
  else
    echo "FAIL: feeder did not exit after SIG$sig"
    sudo -n pkill -TERM -x surface_ir_feed 2>/dev/null || true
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
  tail -n 50 "$LOG" || true
done

echo '=== final status ==='
final=$(show_status)
printf '%s\n' "$final"
check_off "$final" "final"
echo '=== running feeder check ==='
pids=$(get_feeder_pids)
if [ -n "$pids" ]; then
  echo "WARNING: feeder still running: $pids"
else
  echo 'no feeder process running'
fi
