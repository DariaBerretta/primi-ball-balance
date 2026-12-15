#!/usr/bin/env bash
# Record YARP Bottle streams, including Bottle-compatible event packets.
set -Eeuo pipefail
usage() { echo "Usage: $0 SESSION_NAME STREAM_NAME SOURCE_PORT [STREAM_NAME SOURCE_PORT ...]"; }
if [[ ${1:-} == --help ]]; then usage; exit 0; fi
if (( $# < 3 || $# % 2 == 0 )); then usage >&2; exit 2; fi
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name=$1; shift
names=(); sources=(); ports=(); pids=(); connected=0; session=""
[[ $name =~ ^[a-zA-Z0-9_-]+$ ]] || exit 2
for cmd in yarp yarpdatadumper timeout; do
    command -v "$cmd" >/dev/null || { echo "Missing command: $cmd" >&2; exit 1; }
done
while (( $# )); do
    [[ $1 =~ ^[a-zA-Z0-9_-]+$ && $2 == /* ]] || { usage >&2; exit 2; }
    for previous in "${names[@]}"; do
        [[ $1 != "$previous" ]] || { echo "Duplicate stream: $1" >&2; exit 2; }
    done
    timeout 3 yarp exists "$2" >/dev/null 2>&1 || { echo "Source unavailable: $2" >&2; exit 1; }
    names+=("$1"); sources+=("$2"); shift 2
done

wait_for_port() {
    local port=$1 pid=$2 deadline=$((SECONDS + 15))
    while (( SECONDS < deadline )) && kill -0 "$pid" 2>/dev/null; do
        if timeout 2 yarp exists "$port" >/dev/null 2>&1; then return 0; fi
        sleep 0.2
    done
    echo "Dumper port not ready: $port" >&2; return 1
}

stop_dumpers() {
    local i pid deadline failed=0
    for ((i=0; i<connected; i++)); do
        timeout 3 yarp disconnect "${sources[i]}" "${ports[i]}" >/dev/null 2>&1 || failed=1
    done
    connected=0
    for i in "${!pids[@]}"; do
        pid=${pids[i]}
        if ! kill -0 "$pid" 2>/dev/null ||
           ! printf 'quit\n' | timeout 3 yarp rpc "${ports[i]}/rpc" >/dev/null 2>&1; then
            echo "[WARN] Dumper did not stop via RPC: ${names[i]}" >&2
            kill -TERM "$pid" 2>/dev/null || true; failed=1
        fi
    done
    for pid in "${pids[@]}"; do
        deadline=$((SECONDS + 10))
        while kill -0 "$pid" 2>/dev/null && (( SECONDS < deadline )); do sleep 0.2; done
        if kill -0 "$pid" 2>/dev/null; then kill -KILL "$pid" 2>/dev/null || true; failed=1; fi
        wait "$pid" || failed=1
    done
    pids=()
    return "$failed"
}
cleanup() {
    local result=$?
    trap - EXIT; trap '' INT TERM
    stop_dumpers || result=1
    if (( result != 0 )) && [[ -n $session ]]; then echo "[WARN] Recording incomplete: $session" >&2; fi
    exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Prepare disconnected dumpers before the start key to minimize startup skew.
mkdir -p "$ROOT/data"
session=$(mktemp -d "$ROOT/data/${name}_$(date +%Y%m%d_%H%M%S)_XXXXXX")
cd "$session"
for i in "${!sources[@]}"; do
    port="/primi-ball-balance/record/${HOSTNAME:-localhost}/${session##*/}/${names[i]}"
    ports+=("$port")
    env -u YARP_CLOCK yarpdatadumper --name "$port" --type bottle \
        --dir "${names[i]}" --txTime --rxTime </dev/null &
    pids+=("$!")
done
for i in "${!pids[@]}"; do
    wait_for_port "${ports[i]}" "${pids[i]}"
    wait_for_port "${ports[i]}/rpc" "${pids[i]}"
done
printf '[INFO] Streams: %s\n' "${names[*]}"
read -r -p 'Press ENTER to start recording. ' _
for i in "${!sources[@]}"; do
    timeout 5 yarp connect "${sources[i]}" "${ports[i]}" tcp
    connected=$((connected + 1))
done
echo '[INFO] Recording started.'
printf 'Press ENTER to stop recording. '
while true; do
    if read -r -t 1 _; then break; else status=$?; fi
    if (( status <= 128 )); then exit 1; fi
    for i in "${!pids[@]}"; do
        if ! kill -0 "${pids[i]}" 2>/dev/null || ! timeout 2 yarp exists "${sources[i]}" >/dev/null 2>&1; then
            echo "[ERROR] Stream or dumper lost: ${names[i]}" >&2; exit 1
        fi
    done
done
trap '' INT TERM
stop_dumpers
for stream in "${names[@]}"; do
    [[ -s $stream/data.log ]] || { echo "[ERROR] No samples saved for $stream" >&2; exit 1; }
done
echo "[INFO] Recording saved: $session"
