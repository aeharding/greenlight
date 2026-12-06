#!/bin/sh
# Greenlight OS — Warm Fast-Connect Bluetooth Bring-Up & Active Paging (Issue #3 / #26 AC #4)
#
# Zero-battery-risk warm boot optimizations:
# 1. Waits for hci0 to register via btattach.
# 2. Enables `btmgmt --index 0 power on`, `connectable on`, `fast-conn on`.
# 3. Reads & strictly validates the last-paired iPhone MAC from GL_DATA / BlueZ vault.
# 4. Runs bounded, race-free stepped active paging (stops immediately once connected).
#
# Usage: bt-fast-connect.sh [DATA_DIR] [BLUEZ_DIR]

set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=board/mazda-gen1/init/lib-runtime.sh
. "$SCRIPT_DIR/lib-runtime.sh"

DATA_DIR="${1:-/mnt/data}"
BLUEZ_DIR="${2:-/var/lib/bluetooth}"
HCI_SYSFS="${GL_HCI_SYSFS:-/sys/class/bluetooth/hci0}"
BTMGMT_BIN="${GL_BTMGMT_BIN:-/usr/bin/btmgmt}"
BTCTL_BIN="${GL_BTCTL_BIN:-/usr/bin/bluetoothctl}"
SKIP_SLEEPS="${GL_BT_TEST_NO_SLEEP:-0}"

# Single-owner hci0 guard (#41): when greenlight-carplay-rx owns hci0 directly,
# bt-fast-connect.sh MUST NOT contend on btmgmt / bluetoothctl.
if [ "${GL_CARPLAY_RX_OWNS_HCI:-0}" = "1" ]; then
    echo "BT_FAST_CONNECT_SKIP: owned_by_carplay_rx"
    exit 0
fi

# 1. Wait up to 5 s for hci0 (20 ms poll for instant wakeup)
i=0
while [ "$i" -lt 250 ]; do
    [ -d "$HCI_SYSFS" ] && break
    if [ "$SKIP_SLEEPS" = "1" ]; then
        break
    fi
    if command -v usleep >/dev/null 2>&1; then
        usleep 20000
    else
        sleep 1
        i=$((i + 49))
    fi
    i=$((i + 1))
done

if [ ! -d "$HCI_SYSFS" ]; then
    echo "BT_FAST_CONNECT_SKIP: hci0 unavailable"
    exit 0
fi

boot_stage "bt_hci_ready"

# 2. Enable fast connectable page-scan mode on hci0 (via O_RDWR FIFO helper so stdin=/dev/null never drops replies)
if [ -x "$BTMGMT_BIN" ]; then
    run_btmgmt "$BTMGMT_BIN" --index 0 power on >/dev/null 2>&1 || true
    run_btmgmt "$BTMGMT_BIN" --index 0 connectable on >/dev/null 2>&1 || true
    run_btmgmt "$BTMGMT_BIN" --index 0 fast-conn on >/dev/null 2>&1 || true
    echo "BT_FAST_CONN_ENABLED: hci0"
fi

# 3. Discover and strictly validate last-paired iPhone MAC from GL_DATA / BlueZ
TARGET_MAC=$(find_last_paired_bt_mac "$DATA_DIR" "$BLUEZ_DIR" 2>/dev/null || true)
if [ -z "$TARGET_MAC" ] || ! validate_bt_mac "$TARGET_MAC"; then
    echo "BT_ACTIVE_PAGE_SKIP: no_paired_iphone_mac"
    exit 0
fi

if [ ! -x "$BTCTL_BIN" ]; then
    echo "BT_ACTIVE_PAGE_SKIP: bluetoothctl_missing mac=$TARGET_MAC"
    exit 0
fi

# 4. Bounded stepped active paging (5 attempts max, 4 s per connect timeout, yields immediately if connected)
echo "BT_ACTIVE_PAGE_START: mac=$TARGET_MAC"
attempt=0
for delay_s in 0 1 2 3 4; do
    attempt=$((attempt + 1))
    if [ "$delay_s" -gt 0 ] && [ "$SKIP_SLEEPS" != "1" ]; then
        sleep "$delay_s"
    fi

    if "$BTCTL_BIN" info "$TARGET_MAC" 2>/dev/null | grep -Fq "Connected: yes"; then
        echo "BT_ACTIVE_PAGE_CONNECTED: mac=$TARGET_MAC attempt=$attempt"
        boot_stage "bt_iphone_connected"
        exit 0
    fi

    if command -v timeout >/dev/null 2>&1; then
        timeout 4 "$BTCTL_BIN" connect "$TARGET_MAC" >/dev/null 2>&1 || true
    else
        "$BTCTL_BIN" connect "$TARGET_MAC" >/dev/null 2>&1 || true
    fi

    if "$BTCTL_BIN" info "$TARGET_MAC" 2>/dev/null | grep -Fq "Connected: yes"; then
        echo "BT_ACTIVE_PAGE_CONNECTED: mac=$TARGET_MAC attempt=$attempt"
        boot_stage "bt_iphone_connected"
        exit 0
    fi
done

echo "BT_ACTIVE_PAGE_DONE: mac=$TARGET_MAC attempts=$attempt (passive fast-conn remains active)"
exit 0
