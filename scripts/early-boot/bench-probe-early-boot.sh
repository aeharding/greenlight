#!/bin/sh
# Greenlight OS — Zero-Write Stock v70/v74 Early-Boot Hardware Probe v2 (Issue #32 Track B)
#
# Strictly READ-ONLY diagnostic script intended to be run on a stock Mazda Connect Linux 3.0.35
# bench CMU to capture exact ground-truth PID 1 init-chain, USB hub VBUS power / authorization,
# and pre-autostart timing facts before activating any <4s early-boot hook:
# - ZERO writes to internal flash (does NOT remount / RW; writes stdout only).
# - Skips ELF binaries and binary/NUL files (zero raw binary garbage in probe output).
# - Temporary GPIO43 probe always unexports gpio43 if it exported it.
# - Optional `GL_PROBE_ROOT` env var (default empty) enables hermetic host testing.
#
# Usage:
#   sh ./bench-probe-early-boot.sh > /tmp/gl-early-boot-probe2.txt

R="${GL_PROBE_ROOT:-}"
ELF_MAGIC="$(printf '\177ELF')"

# Portable POSIX + BusyBox text-file detector: rejects ELF binaries and NUL-containing binaries.
is_text_file() {
    _f="$1"
    [ -f "$_f" ] && [ -r "$_f" ] || return 1
    _hdr="$(dd if="$_f" bs=4 count=1 2>/dev/null | LC_ALL=C tr '\000' '?')"
    case "$_hdr" in
        "$ELF_MAGIC") return 1 ;;
    esac
    _raw_n="$(dd if="$_f" bs=512 count=1 2>/dev/null | wc -c | tr -d ' \t\r\n')"
    _clean_n="$(dd if="$_f" bs=512 count=1 2>/dev/null | LC_ALL=C tr -d '\000' | wc -c | tr -d ' \t\r\n')"
    [ "${_raw_n:-0}" = "${_clean_n:-0}" ] || return 1
    return 0
}

dump_text_head() {
    _path="$1"
    _lines="${2:-80}"
    if [ ! -e "$_path" ] && [ ! -L "$_path" ]; then
        return 0
    fi
    if [ -d "$_path" ]; then
        return 0
    fi
    if is_text_file "$_path"; then
        echo ">>> $_path <<<"
        head -n "$_lines" "$_path" 2>/dev/null || true
    else
        echo ">>> $_path (skipped binary/unreadable) <<<"
    fi
}

echo "=== GREENLIGHT EARLY-BOOT STOCK HARDWARE PROBE v2 (READ-ONLY) ==="
echo "uptime: $(cat "${R}/proc/uptime" 2>/dev/null || echo unknown)"
echo "uname:  $(uname -a 2>/dev/null || echo unknown)"
echo "cmdline: $(cat "${R}/proc/cmdline" 2>/dev/null || echo unknown)"

echo ""
echo "--- [1] Open Connect Co-Residency Status ---"
[ -x "${R}/usr/bin/open-connect-boot-select" ] && echo "open-connect-boot-select: PRESENT" || echo "open-connect-boot-select: absent"
[ -d "${R}/tmp/mnt/data_persist/open-connect" ] && echo "data_persist/open-connect: PRESENT" || echo "data_persist/open-connect: absent"

echo ""
echo "--- [2] Mounts (/proc/mounts) ---"
cat "${R}/proc/mounts" 2>/dev/null || true

echo ""
echo "--- [3] PID 1 Init Chain & Stock Early-Boot Scripts (Probe #2) ---"
if [ -r "${R}/proc/1/cmdline" ]; then
    echo "pid1_cmdline: $(LC_ALL=C tr '\000' ' ' < "${R}/proc/1/cmdline" 2>/dev/null || echo unreadable)"
else
    echo "pid1_cmdline: unreadable"
fi
[ -r "${R}/proc/1/comm" ] && echo "pid1_comm: $(cat "${R}/proc/1/comm" 2>/dev/null)" || true
ls -la "${R}/proc/1/exe" "${R}/sbin/init" "${R}/init" "${R}/linuxrc" "${R}/usr/bin/autostart" 2>/dev/null || true

for f in \
    "${R}/etc/inittab" \
    "${R}/etc/init.d/rcS" \
    "${R}/etc/rc.sysinit" \
    "${R}/etc/rc.local" \
    "${R}/etc/rc.d/rc.sysinit" \
    "${R}/etc/rc.d/rcS" \
    "${R}/etc/rc.d/rc.local"; do
    if [ -e "$f" ] || [ -L "$f" ]; then
        dump_text_head "$f" 120
    else
        echo ">>> $f (missing) <<<"
    fi
done

for d in "${R}/etc/rcS.d" "${R}/etc/rc.d" "${R}/etc/rc0.d" "${R}/etc/rc2.d" "${R}/etc/rc3.d" "${R}/etc/rc5.d" "${R}/etc/init.d"; do
    if [ -d "$d" ]; then
        echo ">>> ls -la $d <<<"
        ls -la "$d" 2>/dev/null || true
    fi
done

# Read-only inspection of /usr/bin/autostart & /jci/sm/sm.conf (NEVER modified)
if is_text_file "${R}/usr/bin/autostart"; then
    echo ">>> /usr/bin/autostart (read-only key lines) <<<"
    grep -nE 'rc|init|usb|sm|stage|mount|gpio|vbus|autostart|open-connect|MESSAGE_NORMALMODE' "${R}/usr/bin/autostart" 2>/dev/null | head -n 80 || true
fi
if is_text_file "${R}/jci/sm/sm.conf"; then
    echo ">>> /jci/sm/sm.conf (read-only USB/stage_1/vim/devices stanzas) <<<"
    grep -niE 'stage_1|usb|usbmgr|sd_nav|hub|vbus|power|vim|autostart|devices|gpio' "${R}/jci/sm/sm.conf" 2>/dev/null | head -n 120 || true
fi

echo ""
echo "--- [4] Loaded Modules, Text USB Scripts & 0424:2640 Hub VBUS / Auth Discovery ---"
if [ -z "$R" ]; then
    lsmod 2>/dev/null || cat /proc/modules 2>/dev/null || true
else
    cat "${R}/proc/modules" 2>/dev/null || true
fi

for u in \
    "${R}"/jci/scripts/*usb* \
    "${R}"/jci/scripts/*sd* \
    "${R}"/jci/scripts/stage_1* \
    "${R}"/jci/scripts/devices* \
    "${R}"/etc/init.d/*usb* \
    "${R}"/usr/bin/*usb* \
    "${R}"/etc/udev/rules.d/*usb* \
    "${R}"/etc/udev/rules.d/*sd* \
    "${R}"/lib/udev/rules.d/*usb*; do
    [ -e "$u" ] || continue
    dump_text_head "$u" 80
done

echo ">>> USB sysfs authorization & hub hierarchy (/sys/bus/usb/devices) <<<"
for udev in "${R}"/sys/bus/usb/devices/*; do
    [ -d "$udev" ] || continue
    _name="$(basename "$udev")"
    _vid="$(cat "$udev/idVendor" 2>/dev/null || echo -)"
    _pid="$(cat "$udev/idProduct" 2>/dev/null || echo -)"
    _prod="$(cat "$udev/product" 2>/dev/null | LC_ALL=C tr '\r\n' '  ' || echo -)"
    _auth="$(cat "$udev/authorized" 2>/dev/null || echo -)"
    _authdef="$(cat "$udev/authorized_default" 2>/dev/null || echo -)"
    _cfg="$(cat "$udev/bConfigurationValue" 2>/dev/null || echo -)"
    _pwr="$(cat "$udev/power/control" 2>/dev/null || echo -)"
    echo "usb_dev=${_name} vid_pid=${_vid}:${_pid} auth=${_auth} auth_default=${_authdef} cfg=${_cfg} pwr=${_pwr} product=${_prod}"
done

echo ">>> Exported GPIOs & Regulator VBUS Status <<<"
if [ -d "${R}/sys/class/gpio" ]; then
    ls -la "${R}/sys/class/gpio" 2>/dev/null || true
    for g in "${R}"/sys/class/gpio/*; do
        [ -d "$g" ] || continue
        _gname="$(basename "$g")"
        case "$_gname" in
            gpiochip*) continue ;;
        esac
        _gdir="$(cat "$g/direction" 2>/dev/null || echo -)"
        _gval="$(cat "$g/value" 2>/dev/null || echo -)"
        _gal="$(cat "$g/active_low" 2>/dev/null || echo -)"
        echo "gpio=${_gname} dir=${_gdir} val=${_gval} active_low=${_gal}"
    done
fi
if [ -r "${R}/sys/kernel/debug/gpio" ]; then
    echo ">>> /sys/kernel/debug/gpio <<<"
    cat "${R}/sys/kernel/debug/gpio" 2>/dev/null | head -n 120 || true
fi
for reg in "${R}"/sys/class/regulator/regulator.*; do
    [ -d "$reg" ] || continue
    _rname="$(cat "$reg/name" 2>/dev/null || basename "$reg")"
    _rstate="$(cat "$reg/state" 2>/dev/null || echo -)"
    _ruv="$(cat "$reg/microvolts" 2>/dev/null || echo -)"
    echo "regulator=${_rname} state=${_rstate} uV=${_ruv}"
done

if [ -z "$R" ]; then
    echo ">>> Process snapshot (init/sm/usb/vim/udev) <<<"
    ps 2>/dev/null | grep -Ei 'PID|init|autostart|sm|usb|vim|udev|jci' | head -n 40 || true
fi

echo ""
echo "--- [5] Removable USB / SD Block Devices & Kernel Boot Timings ---"
ls -la "${R}"/dev/sd* "${R}/tmp/mnt/sd_nav" 2>/dev/null || true
if [ -z "$R" ]; then
    dmesg 2>/dev/null | grep -Ei 'ehci|0424|2640|4040|usb-storage|authorized|vbus|regulator|sd[a-d]|lvds|ipu|ldb|fb0|watchdog|wdi|reverse|gpio|data_persist|usb_oc|init' | head -n 160 || true
fi

echo ""
echo "--- [6] FMVSS 111 Reverse GPIO43 Probe ---"
if [ -r "${R}/sys/class/gpio/Reverse/value" ]; then
    echo "Reverse/value=$(cat "${R}/sys/class/gpio/Reverse/value" 2>/dev/null) active_low=$(cat "${R}/sys/class/gpio/Reverse/active_low" 2>/dev/null)"
elif [ -r "${R}/sys/class/gpio/gpio43/value" ]; then
    echo "gpio43/value=$(cat "${R}/sys/class/gpio/gpio43/value" 2>/dev/null) active_low=$(cat "${R}/sys/class/gpio/gpio43/active_low" 2>/dev/null)"
elif [ -z "$R" ] && [ -w /sys/class/gpio/export ]; then
    if echo 43 > /sys/class/gpio/export 2>/dev/null; then
        val="$(cat /sys/class/gpio/gpio43/value 2>/dev/null || echo err)"
        al="$(cat /sys/class/gpio/gpio43/active_low 2>/dev/null || echo missing)"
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
