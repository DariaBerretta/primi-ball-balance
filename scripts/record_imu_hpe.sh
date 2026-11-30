#!/usr/bin/env bash
# Start existing producers in order, then record numerical outputs.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
if (( $# )); then echo "Usage: $0" >&2; exit 2; fi
source config/bma400.env
source config/moveEnetOFK.env
[[ $CAMERA == left || $CAMERA == right ]] || { echo 'Invalid CAMERA' >&2; exit 2; }
for cmd in yarp yarpdatadumper timeout setsid; do
    command -v "$cmd" >/dev/null || { echo "Missing command: $cmd" >&2; exit 1; }
done
timeout 5 yarp where >/dev/null 2>&1 || { echo '[ERROR] Start the YARP cluster first.' >&2; exit 1; }
event_source="/primi-ball-balance/eventCameraStream/$CAMERA/source:o"
base="/primi-ball-balance/moveEnetOFK/$CAMERA"
movenet="$base/movenet/skeleton:o"
ofk="$base/ofk/skeleton:o"
owned_pids=(); owned_names=(); recorder_pid=""
cleanup() {
    local result=$? i pid
    trap - EXIT; trap '' INT TERM
    if [[ -n $recorder_pid ]]; then
        kill -TERM "$recorder_pid" 2>/dev/null || true
        wait "$recorder_pid" 2>/dev/null || true
    fi
    # Let each existing launcher manage its own children.
    for ((i=${#owned_pids[@]}-1; i>=0; i--)); do
        pid=${owned_pids[i]}
        echo "[INFO] Stopping ${owned_names[i]}..."
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
    exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
port_exists() { timeout 2 yarp exists "$1" >/dev/null 2>&1; }
start_producer() {
    echo "[INFO] Starting $1..."
    PRIMI_SENSOR_GROUP=1 setsid bash "$2" </dev/null &
    owned_pids+=("$!"); owned_names+=("$1")
}
wait_for_data() {
    local label=$1 source=$2 seconds=$3 deadline pid attempt=0
    deadline=$((SECONDS + seconds))
    echo "[INFO] Waiting for $label data..."
    while (( SECONDS < deadline )); do
        for pid in "${owned_pids[@]}"; do
            kill -0 "$pid" 2>/dev/null || { echo '[ERROR] A producer exited during startup.' >&2; return 1; }
        done
        attempt=$((attempt + 1))
        if port_exists "$source" && timeout -k 2 5 yarp read "/primi-ball-balance/readiness/${HOSTNAME:-localhost}/$$/$attempt/$label" "$source" once >/dev/null 2>&1; then
            echo "[INFO] $label ready."; return 0
        fi
        sleep 0.2
    done
    echo "[ERROR] No data received from $source" >&2; return 1
}
# Reuse existing producers; never stop a process owned by another terminal.
if ! port_exists "$event_source"; then start_producer 'event cameras' "$ROOT/run_event_cameras.sh"; fi
wait_for_data events "$event_source" 100
if ! port_exists "$BMA400_YARP_PORT"; then start_producer BMA400 "$ROOT/run_bma400.sh"; fi
wait_for_data BMA400 "$BMA400_YARP_PORT" 25
if ! port_exists "$movenet" && ! port_exists "$ofk"; then start_producer HPE "$ROOT/scripts/run_moveenet_ofk.sh"; fi
wait_for_data MoveEnet "$movenet" 100
wait_for_data OFK "$ofk" 30
echo '[INFO] All streams ready.'
# Preserve terminal input for the background recorder; parent owns shutdown.
exec 3<&0
bash "$ROOT/scripts/record_streams.sh" imu_hpe \
    imu "$BMA400_YARP_PORT" movenet "$movenet" ofk "$ofk" <&3 &
recorder_pid=$!
wait "$recorder_pid"
recorder_pid=""
