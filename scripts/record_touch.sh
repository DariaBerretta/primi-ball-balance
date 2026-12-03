#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s [--bma400] [--bma400-filtered] [TOUCH_LAUNCHER]\n' "${0##*/}"
    printf '  --bma400-filtered  Record raw BMA400 data and an additional vertical-acceleration log.\n'
}

with_bma400=false
with_bma400_filtered=false
while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --bma400) with_bma400=true ;;
        --bma400-filtered) with_bma400=true; with_bma400_filtered=true ;;
        --) shift; break ;;
        -*) usage >&2; exit 2 ;;
        *) break ;;
    esac
    shift
done
if (( $# > 1 )); then
    usage >&2
    exit 2
fi

# Select producer ports and record each stream independently.
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
touch_launcher="${1:-$PROJECT_DIR/run_touch.sh}"
touch_source="${RIGHT_COMPENSATED_SOURCE:-/icub/skin/right_hand_comp}"
spike_source="${RIGHT_SPIKE_OUTPUT:-/primi-ball-balance/skin/right_hand/spikes:o}"
sources=("$touch_source" "$spike_source")
stream_names=(touch touch_spikes)
if "$with_bma400"; then
    if [[ -z "${BMA400_YARP_PORT:-}" ]]; then
        BMA400_YARP_PORT="$(
            source "$PROJECT_DIR/config/bma400.env"
            printf '%s' "$BMA400_YARP_PORT"
        )"
    fi
    sources+=("$BMA400_YARP_PORT")
    stream_names+=(bma400)
fi
if "$with_bma400_filtered"; then
    filtered_port="${BMA400_YARP_PORT%:o}/filtered:o"
    sources+=("$filtered_port")
    stream_names+=(bma400_filtered)
fi

for command in yarp yarpdatadumper timeout; do
    command -v "$command" >/dev/null || { echo "Missing command: $command" >&2; exit 1; }
done

launcher_pids=()
dumper_pids=()
dumper_ports=()
connected=0

port_exists() {
    timeout 2 yarp exists "$1" >/dev/null 2>&1
}

wait_for_port() {
    local port="$1" pid="$2"
    local deadline=$((SECONDS + $3))
    while (( SECONDS < deadline )) && kill -0 "$pid" 2>/dev/null; do
        if port_exists "$port"; then
            return 0
        fi
        sleep 0.2
    done
    printf 'Failed to open %s (process %s). Check its output above.\n' "$port" "$pid" >&2
    return 1
}

stop_dumpers() {
    local ok=0 i pid attempt
    for ((i = 0; i < connected; ++i)); do
        timeout 3 yarp disconnect "${sources[i]}" "${dumper_ports[i]}" >/dev/null 2>&1 || ok=1
    done
    connected=0

    for i in "${!dumper_pids[@]}"; do
        pid="${dumper_pids[i]}"
        if ! kill -0 "$pid" 2>/dev/null ||
           ! printf 'quit\n' | timeout 3 yarp rpc "${dumper_ports[i]}/rpc" >/dev/null 2>&1; then
            printf 'Could not stop the %s dumper cleanly.\n' "${stream_names[i]}" >&2
            kill -TERM "$pid" 2>/dev/null || true
            ok=1
        fi
    done
    for i in "${!dumper_pids[@]}"; do
        pid="${dumper_pids[i]}"
        for ((attempt = 0; attempt < 50; ++attempt)); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.2
        done
        if kill -0 "$pid" 2>/dev/null; then
            printf '%s dumper did not exit; its log may be incomplete.\n' "${stream_names[i]}" >&2
            kill -KILL "$pid" 2>/dev/null || true
            ok=1
        fi
        wait "$pid" || ok=1
    done
    dumper_pids=()
    return "$ok"
}

cleanup() {
    stop_dumpers || true
    if (( ${#launcher_pids[@]} )); then
        kill -TERM "${launcher_pids[@]}" 2>/dev/null || true
        wait "${launcher_pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if ! port_exists "$touch_source" || ! port_exists "$spike_source"; then
    bash "$touch_launcher" &
    touch_pid=$!
    launcher_pids+=("$touch_pid")
    wait_for_port "$touch_source" "$touch_pid" 75
    wait_for_port "$spike_source" "$touch_pid" 15 || {
        printf 'The touch reader must publish spikes on %s. Check the reader build and RIGHT_SPIKE_OUTPUT.\n' "$spike_source" >&2
        exit 1
    }
fi

if "$with_bma400"; then
    if port_exists "$BMA400_YARP_PORT"; then
        if "$with_bma400_filtered" && ! port_exists "$filtered_port"; then
            printf 'The running BMA400 reader has no filtered port at %s.\n' "$filtered_port" >&2
            printf 'Stop that reader and rerun, or restart it with --filtered-yarp-port %s.\n' \
                "$filtered_port" >&2
            exit 1
        fi
    else
        reader_args=(--yarp-port "$BMA400_YARP_PORT")
        if "$with_bma400_filtered"; then
            reader_args+=(--filtered-yarp-port "$filtered_port")
        fi
        bash "$PROJECT_DIR/run_bma400.sh" "${reader_args[@]}" &
        bma400_pid=$!
        launcher_pids+=("$bma400_pid")
        wait_for_port "$BMA400_YARP_PORT" "$bma400_pid" 20
        if "$with_bma400_filtered"; then
            wait_for_port "$filtered_port" "$bma400_pid" 20
        fi
    fi
fi

while read -r -p "Type yes to start recording: " answer; do
    [[ "$answer" == yes ]] && break
done
[[ "${answer:-}" == yes ]] || exit 0

output_root="$PROJECT_DIR/data"
mkdir -p "$output_root"
session="$(mktemp -d "$output_root/touch_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
cd "$session"
echo "Session directory: $session"

# Create one YARP dumper per stream. Receiver times share the host clock;
# they do not guarantee hardware-synchronous sampling.
for i in "${!sources[@]}"; do
    port="/primi-ball-balance/record/${HOSTNAME:-localhost}/${session##*/}/${stream_names[i]}"
    dumper_ports+=("$port")
    # All dumpers timestamp reception using the recording PC's system clock.
    env -u YARP_CLOCK yarpdatadumper --name "$port" --type bottle \
        --dir "${stream_names[i]}" --txTime --rxTime &
    dumper_pids+=("$!")
done

for i in "${!sources[@]}"; do
    wait_for_port "${dumper_ports[i]}" "${dumper_pids[i]}" 10
    wait_for_port "${dumper_ports[i]}/rpc" "${dumper_pids[i]}" 10
done
for i in "${!sources[@]}"; do
    if ! timeout 5 yarp connect "${sources[i]}" "${dumper_ports[i]}" tcp; then
        printf 'Could not connect %s. Recording incomplete. Check %s\n' "${sources[i]}" "$session" >&2
        exit 1
    fi
    connected=$((connected + 1))
done

echo "Recording ${stream_names[*]}."
while read -r -p "Type stop to finish: " answer; do
    [[ "$answer" == stop ]] && break
done

result=0
stop_dumpers || result=1
for stream in "${stream_names[@]}"; do
    if [[ "$stream" == touch_spikes && -f "$stream/data.log" && ! -s "$stream/data.log" ]]; then
        echo "No spike batches received during this recording."
    elif [[ ! -s "$stream/data.log" ]]; then
        printf 'No samples saved for %s.\n' "$stream" >&2
        result=1
    fi
done
if (( result )); then
    printf 'Recording incomplete. Check %s\n' "$session" >&2
else
    printf 'Recording saved in %s\n' "$session"
fi
exit "$result"