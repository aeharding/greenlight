#!/bin/sh
# Greenlight OS — Lightweight POSIX Crash-Restart Supervisor (Issue #26)
#
# Supervises long-running userspace services (greenlight-vpu --daemon, greenlight-v4l2-cam,
# greenlight-carplay-rx, greenlight-recorder) with:
# - Immediate initial spawn (0 s startup penalty)
# - Bounded exponential backoff on rapid crashes (1 -> 2 -> 4 -> 8 -> 15 s; resets after 30 s uptime)
# - Bounded tmpfs log rotation (keeps at most 1 .prev backup; protects 1 GiB CMU RAM)
# - Clean SIGTERM/SIGINT forwarding and PID file cleanup
# - Optional crash-loop auto-rescue into factory Mazda Connect via kexec-stock (#52)
#
# Usage: supervise.sh <service-name> <log-file> <max-log-bytes> [--crash-rescue-stock <img_path> [window_s]] -- <cmd> [args...]

set -u

if [ "$#" -lt 5 ]; then
    echo "Usage: $0 <name> <log_file> <max_log_bytes> [--crash-rescue-stock <img_path> [window_s]] -- <cmd> [args...]" >&2
    exit 2
fi

SVC_NAME="$1"
LOG_FILE="$2"
MAX_LOG_BYTES="$3"
shift 3

RESCUE_STOCK_IMG=""
RESCUE_WINDOW_S=30
while [ "$#" -gt 0 ]; do
    case "$1" in
        --crash-rescue-stock)
            if [ "$#" -lt 2 ] || [ -z "$2" ]; then
                echo "supervise: --crash-rescue-stock requires a file path" >&2
                exit 2
            fi
            RESCUE_STOCK_IMG="$2"
            shift 2
            if [ "$#" -gt 0 ] && [ "$1" != "--" ]; then
                case "$1" in
                    ""|*[!0-9]*)
                        echo "supervise: invalid --crash-rescue-stock window_s: $1" >&2
                        exit 2
                        ;;
                esac
                if [ "$1" -le 0 ]; then
                    echo "supervise: --crash-rescue-stock window_s must be > 0: $1" >&2
                    exit 2
                fi
                RESCUE_WINDOW_S="$1"
                shift
            fi
            ;;
        --)
            shift
            break
            ;;
        *)
            echo "Usage: $0 <name> <log_file> <max_log_bytes> [--crash-rescue-stock <img_path> [window_s]] -- <cmd> [args...]" >&2
            exit 2
            ;;
    esac
done

if [ "$#" -lt 1 ]; then
    echo "Usage: $0 <name> <log_file> <max_log_bytes> [--crash-rescue-stock <img_path> [window_s]] -- <cmd> [args...]" >&2
    exit 2
fi

case "$SVC_NAME" in
    ""|*[!A-Za-z0-9._-]*)
        echo "supervise: invalid service name: $SVC_NAME" >&2
        exit 2
        ;;
esac
case "$MAX_LOG_BYTES" in
    ""|*[!0-9]*) MAX_LOG_BYTES=262144 ;;
esac

RUN_DIR="${GL_SUPERVISE_RUN_DIR:-/run/greenlight}"
MAX_RESTARTS="${GL_SUPERVISE_MAX_RESTARTS:-0}"
BACKOFF_MAX="${GL_SUPERVISE_BACKOFF_MAX:-15}"
HEALTHY_UPTIME_S="${GL_SUPERVISE_HEALTHY_S:-30}"
RESCUE_BOOT_BIN="${GL_BOOT_BIN:-/bin/greenlight-boot}"

mkdir -p "$RUN_DIR" "$(dirname "$LOG_FILE")" 2>/dev/null || true
SUP_PID_FILE="$RUN_DIR/supervise-${SVC_NAME}.pid"
CHILD_PID_FILE="$RUN_DIR/${SVC_NAME}.pid"

echo "$$" > "$SUP_PID_FILE"

CHILD_PID=""
SLEEP_PID=""
STOPPING=0

mono_secs() {
    if [ -r /proc/uptime ]; then
        awk '{print int($1)}' /proc/uptime 2>/dev/null || date +%s
    else
        date +%s
    fi
}

rotate_log_if_needed() {
    [ -f "$LOG_FILE" ] && [ ! -L "$LOG_FILE" ] || return 0
    sz=$(wc -c < "$LOG_FILE" 2>/dev/null | tr -d ' ')
    case "$sz" in
        ""|*[!0-9]*) return 0 ;;
    esac
    if [ "$sz" -gt "$MAX_LOG_BYTES" ]; then
        mv -f "$LOG_FILE" "${LOG_FILE}.prev" 2>/dev/null || : > "$LOG_FILE"
    fi
}

cleanup_and_exit() {
    STOPPING=1
    if [ -n "$SLEEP_PID" ] && kill -0 "$SLEEP_PID" 2>/dev/null; then
        kill -TERM "$SLEEP_PID" 2>/dev/null || true
    fi
    if [ -n "$CHILD_PID" ] && kill -0 "$CHILD_PID" 2>/dev/null; then
        kill -TERM "$CHILD_PID" 2>/dev/null || true
        i=0
        while [ "$i" -lt 20 ]; do
            kill -0 "$CHILD_PID" 2>/dev/null || break
            if command -v usleep >/dev/null 2>&1; then
                usleep 100000
            else
                sleep 1
                i=$((i + 9))
            fi
            i=$((i + 1))
        done
        if kill -0 "$CHILD_PID" 2>/dev/null; then
            kill -KILL "$CHILD_PID" 2>/dev/null || true
        fi
        wait "$CHILD_PID" 2>/dev/null || true
    fi
    rm -f "$CHILD_PID_FILE" "$SUP_PID_FILE"
    exit 0
}

trap cleanup_and_exit TERM INT HUP

restarts=0
backoff=1
crash_t1=""
crash_t2=""

while [ "$STOPPING" -eq 0 ]; do
    rotate_log_if_needed
    start_s=$(mono_secs)
    printf '[supervise:%s] starting (attempt=%d): %s\n' "$SVC_NAME" "$((restarts + 1))" "$1" >> "$LOG_FILE"

    "$@" >> "$LOG_FILE" 2>&1 &
    CHILD_PID=$!
    echo "$CHILD_PID" > "$CHILD_PID_FILE"

    wait "$CHILD_PID"
    rc=$?
    CHILD_PID=""
    rm -f "$CHILD_PID_FILE"

    [ "$STOPPING" -eq 0 ] || break

    end_s=$(mono_secs)
    lived=$((end_s - start_s))
    restarts=$((restarts + 1))

    rotate_log_if_needed
    printf '[supervise:%s] exited rc=%d after %ds (restarts=%d)\n' "$SVC_NAME" "$rc" "$lived" "$restarts" >> "$LOG_FILE"

    # Real-car crash-loop auto-rescue lifeline (#52): if the supervised service exits 3 times
    # within RESCUE_WINDOW_S monotonic seconds and the Split-TOOB Stock image exists, drop
    # cleanly back into factory Mazda Connect via kexec-stock so a daemon bug never strands a driver.
    if [ "$lived" -ge "$HEALTHY_UPTIME_S" ]; then
        backoff=1
        crash_t1=""
        crash_t2=""
    elif [ -n "$RESCUE_STOCK_IMG" ]; then
        if [ -n "$crash_t1" ] && [ $((end_s - crash_t1)) -le "$RESCUE_WINDOW_S" ]; then
            if [ -f "$RESCUE_STOCK_IMG" ] && [ ! -L "$RESCUE_STOCK_IMG" ] && [ -x "$RESCUE_BOOT_BIN" ]; then
                rescue_msg="CRASH_LOOP_AUTO_RESCUE: service=${SVC_NAME} crashes=3 window_s=${RESCUE_WINDOW_S} img=${RESCUE_STOCK_IMG} -> kexec-stock"
                printf '[supervise:%s] %s\n' "$SVC_NAME" "$rescue_msg" >> "$LOG_FILE"
                echo "$rescue_msg"
                "$RESCUE_BOOT_BIN" kexec-stock --ffx00-image "$RESCUE_STOCK_IMG" >> "$LOG_FILE" 2>&1 || true
            fi
            crash_t1=""
            crash_t2=""
        else
            crash_t1="$crash_t2"
            crash_t2="$end_s"
        fi
    fi

    if [ "$MAX_RESTARTS" -gt 0 ] && [ "$restarts" -ge "$MAX_RESTARTS" ]; then
        break
    fi

    # Interruptible sleep so SIGTERM shuts down immediately
    sleep "$backoff" &
    SLEEP_PID=$!
    wait "$SLEEP_PID" 2>/dev/null || true
    SLEEP_PID=""

    next_backoff=$((backoff * 2))
    if [ "$next_backoff" -gt "$BACKOFF_MAX" ]; then
        backoff="$BACKOFF_MAX"
    else
        backoff="$next_backoff"
    fi
done

rm -f "$CHILD_PID_FILE" "$SUP_PID_FILE"
exit 0
