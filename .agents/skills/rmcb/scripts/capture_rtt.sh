#!/usr/bin/env bash
# Stream SEGGER RTT channel 0 through OpenOCD and mirror it to a file.
set -u
set -o pipefail

usage() {
  cat <<'EOF'
Usage: capture_rtt.sh [options]

Options:
  --config PATH           OpenOCD config file (default: openocd.cfg)
  --output PATH           Capture file (default: log/rtt.txt)
  --append                Append instead of replacing the output file
  --channel N             RTT channel number (default: 0)
  --port N                Local RTT server port (default: choose a free port)
  --duration SECONDS      Stop after positive N seconds (default: 10)
  --continuous            Capture until interrupted
  --rtt-address ADDRESS   RTT search start (default: 0x20000000)
  --rtt-size SIZE         RTT search size (default: 0x20000)
  --polling-ms N          OpenOCD RTT polling interval (default: 10)
  --connect-timeout N     Seconds to wait for the server (default: 15)
  --openocd PATH          OpenOCD executable (default: PATH or OPENOCD)
  -h, --help              Show this help
EOF
}

die() {
  printf 'error: %s\n' "$*" >&2
  exit 1
}

show_openocd_log() {
  if [[ -s "${LOG_FILE:-}" ]]; then
    printf '%s\n' '--- OpenOCD log ---' >&2
    cat "$LOG_FILE" >&2
    printf '%s\n' '--- end OpenOCD log ---' >&2
  fi
}

CONFIG=openocd.cfg
OUTPUT=log/rtt.txt
APPEND=0
CHANNEL=0
PORT=
DURATION=10
CONTINUOUS=0
DURATION_SPECIFIED=0
RTT_ADDRESS=0x20000000
RTT_SIZE=0x20000
POLLING_MS=10
CONNECT_TIMEOUT=15
OPENOCD=${OPENOCD:-openocd}
LOG_FILE=
OPENOCD_PID=

while (($#)); do
  case "$1" in
    --config) [[ $# -ge 2 ]] || die "$1 requires a value"; CONFIG=$2; shift 2 ;;
    --output) [[ $# -ge 2 ]] || die "$1 requires a value"; OUTPUT=$2; shift 2 ;;
    --append) APPEND=1; shift ;;
    --channel) [[ $# -ge 2 ]] || die "$1 requires a value"; CHANNEL=$2; shift 2 ;;
    --port) [[ $# -ge 2 ]] || die "$1 requires a value"; PORT=$2; shift 2 ;;
    --duration) [[ $# -ge 2 ]] || die "$1 requires a value"; DURATION=$2; DURATION_SPECIFIED=1; shift 2 ;;
    --continuous) CONTINUOUS=1; shift ;;
    --rtt-address) [[ $# -ge 2 ]] || die "$1 requires a value"; RTT_ADDRESS=$2; shift 2 ;;
    --rtt-size) [[ $# -ge 2 ]] || die "$1 requires a value"; RTT_SIZE=$2; shift 2 ;;
    --polling-ms) [[ $# -ge 2 ]] || die "$1 requires a value"; POLLING_MS=$2; shift 2 ;;
    --connect-timeout) [[ $# -ge 2 ]] || die "$1 requires a value"; CONNECT_TIMEOUT=$2; shift 2 ;;
    --openocd) [[ $# -ge 2 ]] || die "$1 requires a value"; OPENOCD=$2; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown option: $1" ;;
  esac
done

[[ -f "$CONFIG" ]] || die "OpenOCD config not found: $CONFIG"
((CONTINUOUS == 0 || DURATION_SPECIFIED == 0)) || die '--continuous and --duration are mutually exclusive'
check_integer() {
  [[ "$2" =~ ^[0-9]+$ ]] && awk -v n="$2" -v min="$3" -v max="$4" 'BEGIN {exit !(n >= min && n <= max)}' || die "--$1 is out of range"
}
check_integer channel "$CHANNEL" 0 2147483647
check_integer polling-ms "$POLLING_MS" 1 2147483647
check_integer connect-timeout "$CONNECT_TIMEOUT" 1 2147483647
[[ "$RTT_SIZE" =~ ^(0[xX][0-9a-fA-F]+|[0-9]+)$ ]] || die '--rtt-size must be an integer'
[[ "$RTT_ADDRESS" =~ ^(0[xX][0-9a-fA-F]+|[0-9]+)$ ]] || die '--rtt-address must be an integer'
# Normalize decimal numbers before shell arithmetic (leading zero must not mean octal).
for key in RTT_ADDRESS RTT_SIZE; do
  value=${!key}
  if [[ "$value" =~ ^0[xX] ]]; then
    digits=${value:2}
    digits=$(printf '%s' "$digits" | sed 's/^0*//')
    ((${#digits} <= 8)) || die "invalid $key: exceeds uint32"
    value=$((16#${digits:-0}))
  else
    awk -v n="$value" 'BEGIN {exit !(n <= 4294967295)}' || die "invalid $key: exceeds uint32"
    value=$(awk -v n="$value" 'BEGIN {printf "%.0f", n}')
  fi
  printf -v "$key" '%s' "$value"
done
((RTT_SIZE > 0)) || die '--rtt-size must be positive'
CONNECT_TIMEOUT=$(awk -v n="$CONNECT_TIMEOUT" 'BEGIN {printf "%.0f", n}')
CHANNEL=$(awk -v n="$CHANNEL" 'BEGIN {printf "%.0f", n}')
POLLING_MS=$(awk -v n="$POLLING_MS" 'BEGIN {printf "%.0f", n}')
if [[ -n "$PORT" ]]; then
  check_integer port "$PORT" 1 65535
  PORT=$(awk -v n="$PORT" 'BEGIN {printf "%.0f", n}')
fi
[[ "$DURATION" =~ ^[0-9]+([.][0-9]+)?$ ]] && awk -v n="$DURATION" 'BEGIN {exit !(n > 0 && n <= 1.7976931348623157e308)}' || die '--duration must be positive and finite'
if ((CONTINUOUS == 0)); then
  command -v timeout >/dev/null 2>&1 || die 'timeout is required when --duration is used'
fi

if [[ -x "$OPENOCD" ]]; then
  OPENOCD_PATH=$OPENOCD
else
  OPENOCD_PATH=$(command -v "$OPENOCD" 2>/dev/null || true)
fi
[[ -n "$OPENOCD_PATH" ]] || die "OpenOCD executable not found: $OPENOCD"

OPENOCD_CONFIG=$CONFIG
if command -v cygpath >/dev/null 2>&1; then
  OPENOCD_CONFIG=$(cygpath -w "$CONFIG")
fi

if [[ -z "$PORT" ]]; then
  for _ in {1..30}; do
    PORT=$((20000 + RANDOM % 40000))
    if ! { exec 3<>"/dev/tcp/127.0.0.1/$PORT"; } 2>/dev/null; then
      break
    fi
    exec 3>&-
    PORT=
  done
  [[ -n "$PORT" ]] || die 'could not choose a free local TCP port'
fi

LOG_FILE=$(mktemp "${TMPDIR:-/tmp}/openocd-rtt.XXXXXX.log") || die 'could not create temporary log'
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  exec 3>&- 2>/dev/null || true
  if [[ -n "$OPENOCD_PID" ]] && kill -0 "$OPENOCD_PID" 2>/dev/null; then
    kill "$OPENOCD_PID" 2>/dev/null || true
    wait "$OPENOCD_PID" 2>/dev/null || true
  fi
  rm -f "$LOG_FILE"
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$OPENOCD_PATH" \
  -f "$OPENOCD_CONFIG" \
  -c 'gdb port disabled; telnet port disabled; tcl port disabled' \
  -c "init; rtt setup $RTT_ADDRESS $RTT_SIZE; rtt polling_interval $POLLING_MS; rtt start; rtt server start $PORT $CHANNEL" \
  >"$LOG_FILE" 2>&1 &
OPENOCD_PID=$!

connected=0
deadline=$((SECONDS + CONNECT_TIMEOUT))
while ((SECONDS < deadline)); do
  if ! kill -0 "$OPENOCD_PID" 2>/dev/null; then
    wait "$OPENOCD_PID" 2>/dev/null || true
    show_openocd_log
    die 'OpenOCD exited before the RTT server became ready'
  fi
  if { exec 3<>"/dev/tcp/127.0.0.1/$PORT"; } 2>/dev/null; then
    connected=1
    break
  fi
  sleep 0.1
done
if ((connected == 0)); then
  show_openocd_log
  die "timed out connecting to OpenOCD RTT server on port $PORT"
fi

mkdir -p -- "$(dirname -- "$OUTPUT")" || die "could not create output directory for $OUTPUT"
printf 'Capturing RTT channel %s -> %s (Ctrl+C to stop)\n' "$CHANNEL" "$OUTPUT" >&2
tee_args=()
if ((APPEND == 1)); then
  tee_args=(-a)
fi

if ((CONTINUOUS == 0)); then
  timeout "$DURATION" cat <&3 | tee "${tee_args[@]}" -- "$OUTPUT"
  statuses=("${PIPESTATUS[@]}")
  if ((statuses[0] != 124)); then
    show_openocd_log
    die 'RTT connection closed or failed before capture duration elapsed'
  fi
  if ((statuses[1] != 0)); then
    die "failed to write RTT data to $OUTPUT"
  fi
else
  cat <&3 | tee "${tee_args[@]}" -- "$OUTPUT"
  statuses=("${PIPESTATUS[@]}")
  if ((statuses[0] != 0)); then
    show_openocd_log
    die 'failed while reading the RTT channel'
  fi
  if ((statuses[1] != 0)); then
    die "failed to write RTT data to $OUTPUT"
  fi
  show_openocd_log
  die 'RTT connection closed during continuous capture'
fi

if ! kill -0 "$OPENOCD_PID" 2>/dev/null; then
  wait "$OPENOCD_PID" 2>/dev/null || true
  show_openocd_log
  die 'OpenOCD exited unexpectedly'
fi

printf '\nCapture stopped; saved raw RTT data to %s\n' "$OUTPUT" >&2
