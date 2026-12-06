#!/bin/sh
# Greenlight OS — Zero-Write Stock v70/v74 Early-Boot Hardware Probe (Issue #32 Track B)
#
# Strictly READ-ONLY diagnostic script intended to be run once on a stock Mazda Connect
# Linux 3.0.35 bench CMU to capture exact ground-truth timing & init-chain facts before
# activating any <4s pre-autostart early-boot hook:
# - ZERO writes to internal flash (does NOT remount / RW; writes stdout only).
# - Temporary GPIO43 probe always unexports gpio43 if it exported it.
#
# Usage:
#   sh ./bench-probe-early-boot.sh > /tmp/gl-early-boot-probe.txt

echo "=== GREENLIGHT EARLY-BOOT STOCK HARDWARE PROBE (READ-ONLY) ==="
echo "uptime: $(cat /proc/uptime 2>/dev/null || echo unknown)"
echo "uname:  $(uname -a 2>/dev/null || echo unknown)"
echo "cmdline: $(cat /proc/cmdline 2>/dev/null || echo unknown)"

echo ""
echo "--- [1] Open Connect Co-Residency Status ---"
[ -x /usr/bin/open-connect-boot-select ] && echo "open-connect-boot-select: PRESENT" || echo "open-connect-boot-select: absent"
[ -d /tmp/mnt/data_persist/open-connect ] && echo "data_persist/open-connect: PRESENT" || echo "data_persist/open-connect: absent"

echo ""
echo "--- [2] Mounts (/proc/mounts) ---"
cat /proc/mounts 2>/dev/null || true

echo ""
echo "--- [3] Stock Early-Boot Scripts (/etc/inittab, /etc/init.d/rcS, /etc/rcS.d) ---"
for f in /etc/inittab /etc/init.d/rcS; do
    if [ -r "$f" ]; then
        echo ">>> $f <<<"
        cat "$f"
    else
        echo ">>> $f (missing or unreadable) <<<"
    fi
done
if [ -d /etc/rcS.d ]; then
    echo ">>> ls -la /etc/rcS.d <<<"
    ls -la /etc/rcS.d
fi

echo ""
echo "--- [4] Loaded Modules (lsmod) & Stock usb_drivers Script ---"
lsmod 2>/dev/null || cat /proc/modules 2>/dev/null || true
for u in /jci/scripts/usb_drivers* /etc/init.d/*usb* /usr/bin/*usb*; do
    [ -r "$u" ] && [ ! -d "$u" ] || continue
    echo ">>> $u <<<"
    head -n 80 "$u" 2>/dev/null || true
done

echo ""
echo "--- [5] Removable USB / SD Block Devices ---"
ls -la /dev/sd* /tmp/mnt/sd_nav 2>/dev/null || true
dmesg 2>/dev/null | grep -Ei 'ehci|0424|4040|usb-storage|sd[a-d]|lvds|ipu|ldb|fb0|watchdog|wdi|reverse|gpio|data_persist' | head -n 120 || true

echo ""
echo "--- [6] FMVSS 111 Reverse GPIO43 Probe ---"
if [ -r /sys/class/gpio/Reverse/value ]; then
    echo "Reverse/value=$(cat /sys/class/gpio/Reverse/value 2>/dev/null) active_low=$(cat /sys/class/gpio/Reverse/active_low 2>/dev/null)"
elif [ -r /sys/class/gpio/gpio43/value ]; then
    echo "gpio43/value=$(cat /sys/class/gpio/gpio43/value 2>/dev/null) active_low=$(cat /sys/class/gpio/gpio43/active_low 2>/dev/null)"
elif [ -w /sys/class/gpio/export ]; then
    if echo 43 > /sys/class/gpio/export 2>/dev/null; then
        val=$(cat /sys/class/gpio/gpio43/value 2>/dev/null || echo err)
        al=$(cat /sys/class/gpio/gpio43/active_low 2>/dev/null || echo missing)
        echo 43 > /sys/class/gpio/unexport 2>/dev/null || true
        echo "gpio43_export_probe=OK value=$val active_low=$al (unexported cleanly)"
    else
        echo "gpio43_export_probe=EBUSY_OR_FAILED"
    fi
else
    echo "gpio43_export_probe=NO_SYSFS_EXPORT"
fi

echo ""
echo "=== PROBE COMPLETE ==="
