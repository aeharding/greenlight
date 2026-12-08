#!/usr/bin/env python3
"""
Greenlight OS — 1-Command Interactive Fresh-Pair Bench Harness (Track 5.3)

Safely tests a clean N=0 -> N=1 wireless CarPlay fresh pairing flow (e.g. iOS 26)
against a bench Mazda Connect Gen-1 CMU over UART2 or SSH without risking the
bench CMU's existing unattended pairing vault:

  1. Backs up & SHA-256 checksums /var/lib/greenlight/carplay/{homekit.bin,bt-last.txt}
     and /var/lib/bluetooth/ both on-CMU and locally on the host (0600 permissions),
     failing closed BEFORE clearing a single byte if verification fails.
  2. Clears ONLY live RAM pairing state to N=0 (never touches GL_DATA persistence)
     and enables #64 direct BlueZ D-Bus Discoverable=true (120 s).
  3. Streams and timestamps every bring-up milestone live on screen:
       Phase 1: #64 GREENLIGHT_BLUEZ_AGENT_ACCEPT (headless SSP pairing)
       Phase 2: BT iAP2 MFi Auth + Identification + 0x5703 Wi-Fi credentials
       Phase 3: POST /pair-setup M1..M6 SRP-6a + persisted homekit.bin (N=0 -> N=1)
       Phase 4: POST /pair-verify M1..M4 + POST /auth-setup + GET /info +
                SETUP + RECORD + SCREEN_FIRST_IDR
       Phase 5: Interactive soft_home (AcHomePulse) + AltAudio / DuckAudio check
  4. Guaranteed try/finally + SIGINT/SIGTERM restore of the verified pre-test vault
     (with automatic host-backup re-upload fallback and post-restore SHA-256 check).

Zero hardcoded private IPs, hostnames, serial paths, MACs, or UDIDs — supply
--uart / GL_BENCH_UART or --ssh / GL_BENCH_SSH and --backup-dir / GL_BENCH_BACKUP_DIR.
"""

import argparse
import base64
import hashlib
import ipaddress
import json
import os
import re
import select
import shlex
import signal
import subprocess
import sys
import tempfile
import termios
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple


DEFAULT_BAUD = 115200
MAX_UART_LINE_BYTES = 210
HOMEKIT_HEADER_BYTES = 102
HOMEKIT_ENTRY_BYTES = 49

_RE_PATH = re.compile(r"^/[A-Za-z0-9_./-]+$")
_RE_SSH_USER = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")
_RE_SSH_HOST = re.compile(r"^[A-Za-z0-9][A-Za-z0-9.-]{0,252}$")
_RE_SSH_OPT = re.compile(r"^[A-Za-z0-9]+=[A-Za-z0-9_.,:/@~-]+$")
_RE_SHA256 = re.compile(r"^[0-9a-f]{64}$")

_RE_BOOT_STAGE = re.compile(
    r"^BOOT_STAGE\s+stage=([A-Za-z0-9_.-]+)\s+ts_us=(\d+)(?:\s+detail=(\S+))?"
)
_RE_CPRXD_LIFE = re.compile(
    r"^\[\s*(\d+)\.(\d{3})s\s+LIFE\s+cprxd\]\s+([A-Z0-9_]+)(?::\s*(.*))?$"
)
_RE_CPRXD_ERR = re.compile(
    r"(ERROR\s+cprxd\]|CARPLAY_MFI_ERROR|CARPLAY_PAIR_VERIFY_FAIL|SCREEN_ERROR:|BT_ERROR:)"
)
_RE_AUDIO_TRIM = re.compile(
    r"(Trimmed src buffer|Missing audio|\btrims=[1-9]|\baudio_trims=[1-9])",
    re.IGNORECASE,
)


def validate_uart_path(path: str) -> str:
    if not _RE_PATH.fullmatch(path) or ".." in path.split("/"):
        raise ValueError(f"invalid UART device path: {path!r}")
    return path


def validate_ssh_target(target: str) -> str:
    if "@" in target:
        user, host = target.split("@", 1)
        if not _RE_SSH_USER.fullmatch(user):
            raise ValueError(f"invalid SSH user: {user!r}")
    else:
        host = target
    try:
        ipaddress.ip_address(host)
    except ValueError:
        if not _RE_SSH_HOST.fullmatch(host):
            raise ValueError(f"invalid SSH host: {host!r}")
    return target


def validate_ssh_port(port: int) -> int:
    if port < 1 or port > 65535:
        raise ValueError(f"invalid SSH port: {port}")
    return port


def validate_ssh_opt(opt: str) -> str:
    if not _RE_SSH_OPT.fullmatch(opt):
        raise ValueError(f"invalid SSH -o option: {opt!r}")
    return opt


def validate_timeouts(timeout_sec: int, audio_observe_sec: int) -> Tuple[int, int]:
    if timeout_sec < 10 or timeout_sec > 900:
        raise ValueError(f"timeout_sec must be in 10..900, got {timeout_sec}")
    if audio_observe_sec < 0 or audio_observe_sec > 300:
        raise ValueError(f"audio_observe_sec must be in 0..300, got {audio_observe_sec}")
    return timeout_sec, audio_observe_sec


def parse_homekit_controller_count(size_bytes: int) -> Optional[int]:
    """Return paired controller count N from exact homekit.bin size (102 + 49*N bytes)."""
    if size_bytes == 0:
        return 0
    if size_bytes >= HOMEKIT_HEADER_BYTES and (size_bytes - HOMEKIT_HEADER_BYTES) % HOMEKIT_ENTRY_BYTES == 0:
        return (size_bytes - HOMEKIT_HEADER_BYTES) // HOMEKIT_ENTRY_BYTES
    return None


def parse_scalar(text: str, key: str) -> Optional[str]:
    m = re.search(rf"^{re.escape(key)}=(.*)$", text, re.MULTILINE)
    return m.group(1).strip() if m else None


def slice_between(text: str, start: str, end: str) -> Optional[str]:
    s = text.find(start)
    if s < 0:
        return None
    e = text.find(end, s + len(start))
    if e < 0:
        return None
    return text[s + len(start) : e]


# ============================================================================
# Remote POSIX sh Script Builders (BusyBox ash safe, < 180B per line)
# ============================================================================


def build_backup_script() -> str:
    return """#!/bin/sh
set -u
umask 077
BK=/tmp/gl-fresh-pair-backup.tar.gz
rm -f "$BK" /tmp/gl-fresh-pair-backup.sha256
HK=/var/lib/greenlight/carplay/homekit.bin
BL=/var/lib/greenlight/carplay/bt-last.txt
BD=/var/lib/bluetooth

if [ -f "$HK" ]; then
  echo "HOMEKIT_PRESENT=1"
  echo "HOMEKIT_SIZE=$(wc -c < "$HK" | awk '{print $1+0}')"
  echo "HOMEKIT_SHA=$(sha256sum "$HK" | awk '{print $1}')"
else
  echo "HOMEKIT_PRESENT=0"
  echo "HOMEKIT_SIZE=0"
  echo "HOMEKIT_SHA=NONE"
fi

if [ -f "$BL" ]; then
  echo "BTLAST_PRESENT=1"
  echo "BTLAST_SHA=$(sha256sum "$BL" | awk '{print $1}')"
else
  echo "BTLAST_PRESENT=0"
  echo "BTLAST_SHA=NONE"
fi

BT_CNT=0
BT_SHA="NONE"
if [ -d "$BD" ]; then
  BT_CNT=$(find "$BD" -type f 2>/dev/null | wc -l | awk '{print $1+0}')
  if [ "$BT_CNT" -gt 0 ]; then
    BT_SHA=$(find "$BD" -type f 2>/dev/null | LC_ALL=C sort | while IFS= read -r f; do sha256sum "$f"; done | sha256sum | awk '{print $1}')
  fi
fi
echo "BTDIR_FILES=$BT_CNT"
echo "BTDIR_SHA=$BT_SHA"

ITEMS=""
[ -f "$HK" ] && ITEMS="$ITEMS var/lib/greenlight/carplay/homekit.bin"
[ -f "$BL" ] && ITEMS="$ITEMS var/lib/greenlight/carplay/bt-last.txt"
[ "$BT_CNT" -gt 0 ] && ITEMS="$ITEMS var/lib/bluetooth"

if [ -z "$ITEMS" ]; then
  echo "EMPTY_BACKUP=1"
  mkdir -p /tmp/gl-fp-empty
  tar -czf "$BK" -C /tmp/gl-fp-empty . || exit 1
  rmdir /tmp/gl-fp-empty 2>/dev/null || true
else
  echo "EMPTY_BACKUP=0"
  # shellcheck disable=SC2086
  tar -czf "$BK" -C / $ITEMS || exit 1
fi

tar -tzf "$BK" >/dev/null || exit 1
SHA=$(sha256sum "$BK" | awk '{print $1}')
echo "$SHA" > /tmp/gl-fresh-pair-backup.sha256
echo "BACKUP_SHA256=$SHA"
echo "=== FP_B64_START ==="
base64 "$BK"
echo "=== FP_B64_END ==="
"""


def build_reset_n0_script() -> str:
    return """#!/bin/sh
set -u
GD_LOG=/tmp/greenlightd.log
RX_LOG=/tmp/carplay-rx.log
GD_START=$(wc -l < "$GD_LOG" 2>/dev/null | awk '{print $1+0}')
RX_START=$(wc -l < "$RX_LOG" 2>/dev/null | awk '{print $1+0}')
echo "GD_LINE_START=$GD_START"
echo "RX_LINE_START=$RX_START"

glctl pair-cancel >/dev/null 2>&1 || true

BTPID=$(pidof bluetoothd 2>/dev/null || true)
if [ -n "$BTPID" ]; then
  kill $BTPID 2>/dev/null || true
  i=0
  while [ "$i" -lt 30 ]; do
    pidof bluetoothd >/dev/null 2>&1 || break
    usleep 100000 2>/dev/null || sleep 1
    i=$((i + 1))
  done
  BTPID=$(pidof bluetoothd 2>/dev/null || true)
  [ -n "$BTPID" ] && kill -9 $BTPID 2>/dev/null || true
fi

RXPID=$(pidof greenlight-carplay-rx 2>/dev/null || true)
[ -z "$RXPID" ] && RXPID=$(pidof cprxd 2>/dev/null || true)
if [ -n "$RXPID" ]; then
  kill $RXPID 2>/dev/null || true
  i=0
  while [ "$i" -lt 15 ]; do
    kill -0 $RXPID 2>/dev/null || break
    usleep 100000 2>/dev/null || sleep 1
    i=$((i + 1))
  done
fi

rm -f /var/lib/greenlight/carplay/homekit.bin
rm -f /var/lib/greenlight/carplay/bt-last.txt
if [ -d /var/lib/bluetooth ]; then
  rm -rf /var/lib/bluetooth/*
fi

if [ -x /usr/libexec/bluetooth/bluetoothd ]; then
  /usr/libexec/bluetooth/bluetoothd -n >>/tmp/bluetoothd.log 2>&1 &
fi

RXPID2=$(pidof greenlight-carplay-rx 2>/dev/null || true)
[ -z "$RXPID2" ] && RXPID2=$(pidof cprxd 2>/dev/null || true)
[ -n "$RXPID2" ] && kill $RXPID2 2>/dev/null || true

i=0
DBUS_READY=0
while [ "$i" -lt 80 ]; do
  if tail -n +$((GD_START + 1)) "$GD_LOG" 2>/dev/null | grep -q 'GREENLIGHT_BLUEZ_DBUS_READY'; then
    DBUS_READY=1
    break
  fi
  usleep 100000 2>/dev/null || sleep 1
  i=$((i + 1))
done
echo "RESET_DBUS_READY=$DBUS_READY"

HK_SZ=0
[ -f /var/lib/greenlight/carplay/homekit.bin ] && HK_SZ=$(wc -c < /var/lib/greenlight/carplay/homekit.bin | awk '{print $1+0}')
BL_EX=0
[ -f /var/lib/greenlight/carplay/bt-last.txt ] && BL_EX=1
echo "N0_HOMEKIT_SIZE=$HK_SZ"
echo "N0_BTLAST_EXISTS=$BL_EX"

glctl pair >/dev/null 2>&1 || true
echo "DISCOVERABLE_REQUESTED=1"
"""


def build_poll_script(gd_from: int, rx_from: int) -> str:
    if gd_from < 0 or rx_from < 0:
        raise ValueError("log offsets must be non-negative")
    return f"""#!/bin/sh
set -u
GD_LOG=/tmp/greenlightd.log
RX_LOG=/tmp/carplay-rx.log
GD_NOW=$(wc -l < "$GD_LOG" 2>/dev/null | awk '{{print $1+0}}')
RX_NOW=$(wc -l < "$RX_LOG" 2>/dev/null | awk '{{print $1+0}}')
HK_SZ=0
[ -f /var/lib/greenlight/carplay/homekit.bin ] && HK_SZ=$(wc -c < /var/lib/greenlight/carplay/homekit.bin | awk '{{print $1+0}}')
BL_EX=0
[ -f /var/lib/greenlight/carplay/bt-last.txt ] && BL_EX=1
echo "POLL_GD_LINES=$GD_NOW"
echo "POLL_RX_LINES=$RX_NOW"
echo "POLL_HOMEKIT_SIZE=$HK_SZ"
echo "POLL_BTLAST_EXISTS=$BL_EX"
echo "=== FP_GD_CHUNK_START ==="
if [ "$GD_NOW" -gt {gd_from} ]; then
  sed -n '{gd_from + 1},{gd_from + 200}p' "$GD_LOG" 2>/dev/null || true
fi
echo "=== FP_GD_CHUNK_END ==="
echo "=== FP_RX_CHUNK_START ==="
if [ "$RX_NOW" -gt {rx_from} ]; then
  sed -n '{rx_from + 1},{rx_from + 200}p' "$RX_LOG" 2>/dev/null || true
fi
echo "=== FP_RX_CHUNK_END ==="
"""


def build_soft_home_script() -> str:
    return """#!/bin/sh
set -u
glctl view carplay >/dev/null 2>&1 || true
usleep 200000 2>/dev/null || sleep 1
glctl home-short >/dev/null 2>&1 || true
echo "SOFT_HOME_SENT=1"
"""


def build_restore_script(expected_backup_sha: str, empty_backup: bool) -> str:
    if not _RE_SHA256.fullmatch(expected_backup_sha):
        raise ValueError(f"invalid expected backup SHA-256: {expected_backup_sha!r}")
    empty_flag = "1" if empty_backup else "0"
    return f"""#!/bin/sh
set -u
BK=/tmp/gl-fresh-pair-backup.tar.gz
EXP_SHA={shlex.quote(expected_backup_sha)}
EMPTY_BK={shlex.quote(empty_flag)}

glctl pair-cancel >/dev/null 2>&1 || true

GOT_SHA=$(sha256sum "$BK" 2>/dev/null | awk '{{print $1}}')
if [ "$GOT_SHA" != "$EXP_SHA" ]; then
  echo "RESTORE_NEED_UPLOAD=1"
  exit 2
fi

BTPID=$(pidof bluetoothd 2>/dev/null || true)
if [ -n "$BTPID" ]; then
  kill $BTPID 2>/dev/null || true
  i=0
  while [ "$i" -lt 30 ]; do
    pidof bluetoothd >/dev/null 2>&1 || break
    usleep 100000 2>/dev/null || sleep 1
    i=$((i + 1))
  done
  BTPID=$(pidof bluetoothd 2>/dev/null || true)
  [ -n "$BTPID" ] && kill -9 $BTPID 2>/dev/null || true
fi

RXPID=$(pidof greenlight-carplay-rx 2>/dev/null || true)
[ -z "$RXPID" ] && RXPID=$(pidof cprxd 2>/dev/null || true)
if [ -n "$RXPID" ]; then
  kill $RXPID 2>/dev/null || true
  i=0
  while [ "$i" -lt 15 ]; do
    kill -0 $RXPID 2>/dev/null || break
    usleep 100000 2>/dev/null || sleep 1
    i=$((i + 1))
  done
fi

rm -f /var/lib/greenlight/carplay/homekit.bin
rm -f /var/lib/greenlight/carplay/bt-last.txt
if [ -d /var/lib/bluetooth ]; then
  rm -rf /var/lib/bluetooth/*
fi
mkdir -p /var/lib/greenlight/carplay /var/lib/bluetooth

if [ "$EMPTY_BK" != "1" ]; then
  tar -xzf "$BK" -C / || exit 1
fi

HK=/var/lib/greenlight/carplay/homekit.bin
BL=/var/lib/greenlight/carplay/bt-last.txt
if [ -f "$HK" ]; then
  echo "RESTORED_HOMEKIT_PRESENT=1"
  echo "RESTORED_HOMEKIT_SHA=$(sha256sum "$HK" | awk '{{print $1}}')"
else
  echo "RESTORED_HOMEKIT_PRESENT=0"
  echo "RESTORED_HOMEKIT_SHA=NONE"
fi
if [ -f "$BL" ]; then
  echo "RESTORED_BTLAST_PRESENT=1"
  echo "RESTORED_BTLAST_SHA=$(sha256sum "$BL" | awk '{{print $1}}')"
else
  echo "RESTORED_BTLAST_PRESENT=0"
  echo "RESTORED_BTLAST_SHA=NONE"
fi
BT_CNT=$(find /var/lib/bluetooth -type f 2>/dev/null | wc -l | awk '{{print $1+0}}')
BT_SHA="NONE"
if [ "$BT_CNT" -gt 0 ]; then
  BT_SHA=$(find /var/lib/bluetooth -type f 2>/dev/null | LC_ALL=C sort | while IFS= read -r f; do sha256sum "$f"; done | sha256sum | awk '{{print $1}}')
fi
echo "RESTORED_BTDIR_FILES=$BT_CNT"
echo "RESTORED_BTDIR_SHA=$BT_SHA"

if [ -x /usr/libexec/bluetooth/bluetoothd ]; then
  /usr/libexec/bluetooth/bluetoothd -n >>/tmp/bluetoothd.log 2>&1 &
fi

RXPID2=$(pidof greenlight-carplay-rx 2>/dev/null || true)
[ -z "$RXPID2" ] && RXPID2=$(pidof cprxd 2>/dev/null || true)
[ -n "$RXPID2" ] && kill $RXPID2 2>/dev/null || true

rm -f "$BK" /tmp/gl-fresh-pair-backup.sha256 /tmp/gl_fp_step.sh
echo "RESTORE_COMPLETE=1"
"""


def build_reupload_backup_script(raw_bytes: bytes) -> str:
    """Re-upload host backup tarball to /tmp/gl-fresh-pair-backup.tar.gz in UART-safe lines."""
    b64 = base64.b64encode(raw_bytes).decode("ascii")
    chunks = [b64[i : i + 72] for i in range(0, len(b64), 72)]
    body = "\n".join(chunks)
    return (
        "#!/bin/sh\n"
        "set -u\n"
        "umask 077\n"
        "cat <<'GLFPB64EOF' | base64 -d > /tmp/gl-fresh-pair-backup.tar.gz\n"
        f"{body}\n"
        "GLFPB64EOF\n"
        "echo UPLOAD_SHA256=$(sha256sum /tmp/gl-fresh-pair-backup.tar.gz | awk '{print $1}')\n"
    )


# ============================================================================
# Transports (UART2 termios & SSH)
# ============================================================================


class CmuTransport:
    def exec_shell(self, script: str, timeout_s: float = 30.0) -> Tuple[int, str]:
        raise NotImplementedError

    def close(self) -> None:
        pass


def extract_uart_framed_stdout(raw_text: str, start_marker: str, end_marker: str) -> Tuple[int, str]:
    """Extract only framed script stdout between echo-split start/end markers (ignores TTY echo)."""
    framed = slice_between(raw_text, start_marker, end_marker)
    if framed is None:
        return 124, ""
    rc_s = parse_scalar(framed, "FP_STEP_RC")
    rc = int(rc_s) if rc_s and rc_s.lstrip("-").isdigit() else 124
    return rc, framed


class UartTransport(CmuTransport):
    """Blocking termios UART2 transport with 16B pacing, RX echo drain, and framed stdout."""

    def __init__(self, device: str, baud: int = DEFAULT_BAUD):
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
        self._seq = 0
        try:
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            speed = getattr(termios, f"B{baud}")
            attrs[4] = speed
            attrs[5] = speed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 1
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            self._drain()
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def _drain(self, wait_s: float = 0.05) -> None:
        while select.select([self.fd], [], [], wait_s)[0]:
            if not os.read(self.fd, 4096):
                break

    def _send_line(self, line: str, drain_rx: bool = True) -> None:
        raw = (line + "\n").encode("utf-8")
        if len(raw) > MAX_UART_LINE_BYTES:
            raise ValueError(f"UART line exceeds {MAX_UART_LINE_BYTES}B: {line[:60]!r}")
        for i in range(0, len(raw), 16):
            os.write(self.fd, raw[i : i + 16])
            time.sleep(0.012)
            # Drain echoed TX bytes continuously so multi-KiB uploads never overflow USB-serial RX.
            if drain_rx:
                self._drain(wait_s=0.0)

    def _read_until(self, token: str, timeout_s: float) -> str:
        out = bytearray()
        deadline = time.time() + timeout_s
        tok_b = token.encode("utf-8")
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], 0.2)
            if r:
                chunk = os.read(self.fd, 8192)
                if chunk:
                    out.extend(chunk)
                    if tok_b in out:
                        break
        return out.decode("utf-8", errors="replace")

    def exec_shell(self, script: str, timeout_s: float = 30.0) -> Tuple[int, str]:
        self._seq += 1
        tag = f"{self._seq}_{int(time.time()) % 10000}"
        eof_tok = f"GLFPSH_{self._seq}"
        up_marker = f"GLFP_UP_{tag}"
        start_marker = f"GLFP_START_{tag}"
        end_marker = f"GLFP_END_{tag}"

        def _split(m: str) -> str:
            return f"{m[:4]}''{m[4:]}"

        # Cancel any interrupted foreground command/heredoc before uploading next step.
        os.write(self.fd, b"\x03\n")
        time.sleep(0.15)
        self._drain()
        self._send_line(f"cat <<'{eof_tok}' > /tmp/gl_fp_step.sh")
        for line in script.splitlines():
            self._send_line(line)
        self._send_line(eof_tok)
        self._send_line(f"echo {_split(up_marker)}", drain_rx=False)
        up_out = self._read_until(up_marker, timeout_s=5.0)
        if up_marker not in up_out:
            return 124, ""
        self._drain()

        self._send_line(
            f"echo {_split(start_marker)}; sh /tmp/gl_fp_step.sh; echo FP_STEP_RC=$?; echo {_split(end_marker)}",
            drain_rx=False,
        )
        raw_text = self._read_until(end_marker, timeout_s=timeout_s)
        return extract_uart_framed_stdout(raw_text, start_marker, end_marker)


class SshTransport(CmuTransport):
    """Non-interactive SSH transport (`sh -s`) with strict option validation."""

    def __init__(self, target: str, port: int = 22, extra_opts: Optional[List[str]] = None):
        self.target = validate_ssh_target(target)
        self.port = validate_ssh_port(port)
        self.extra_opts = [validate_ssh_opt(o) for o in (extra_opts or [])]

    def exec_shell(self, script: str, timeout_s: float = 30.0) -> Tuple[int, str]:
        cmd = [
            "ssh",
            "-p",
            str(self.port),
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=8",
        ]
        for opt in self.extra_opts:
            cmd.extend(["-o", opt])
        cmd.extend(["--", self.target, "sh -s"])
        proc = subprocess.run(
            cmd,
            input=script,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        return proc.returncode, proc.stdout + ("\n" + proc.stderr if proc.stderr else "")


# ============================================================================
# Vault Backup & Guaranteed Restore
# ============================================================================


@dataclass
class BackupManifest:
    backup_sha256: str
    empty_backup: bool
    homekit_present: bool
    homekit_size: int
    homekit_sha256: str
    btlast_present: bool
    btlast_sha256: str
    btdir_files: int
    btdir_sha256: str
    local_tar_path: Path


def _write_secret_file_0600(path: Path, data: bytes) -> None:
    """Atomically write secret backup/manifest data with O_NOFOLLOW, 0600 fchmod, and full write."""
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, "O_NOFOLLOW", 0)
    fd = os.open(str(path), flags, 0o600)
    try:
        os.fchmod(fd, 0o600)
        fh = os.fdopen(fd, "wb")
    except Exception:
        os.close(fd)
        raise
    with fh:
        fh.write(data)


def backup_cmu_vault(transport: CmuTransport, backup_dir: Path, max_attempts: int = 3) -> BackupManifest:
    """Create and locally SHA-256 verify the CMU's existing pairing vault (fail-closed)."""
    backup_dir.mkdir(parents=True, exist_ok=True)
    last_err = "unknown backup error"
    script = build_backup_script()

    for attempt in range(1, max_attempts + 1):
        rc, out = transport.exec_shell(script, timeout_s=45.0)
        if rc != 0:
            last_err = f"attempt {attempt}: remote backup failed (rc={rc})"
            continue
        remote_sha = parse_scalar(out, "BACKUP_SHA256") or ""
        b64_block = slice_between(out, "=== FP_B64_START ===", "=== FP_B64_END ===")
        if not _RE_SHA256.fullmatch(remote_sha) or b64_block is None:
            last_err = f"attempt {attempt}: missing BACKUP_SHA256 or base64 block"
            continue
        cleaned = re.sub(r"\s+", "", b64_block)
        try:
            raw = base64.b64decode(cleaned, validate=True)
        except Exception as exc:
            last_err = f"attempt {attempt}: base64 decode failed ({exc})"
            continue
        local_sha = hashlib.sha256(raw).hexdigest()
        if local_sha != remote_sha:
            last_err = f"attempt {attempt}: SHA-256 mismatch (remote={remote_sha} local={local_sha})"
            continue

        tar_path = backup_dir / "cmu-vault-backup.tar.gz"
        _write_secret_file_0600(tar_path, raw)

        manifest = BackupManifest(
            backup_sha256=remote_sha,
            empty_backup=parse_scalar(out, "EMPTY_BACKUP") == "1",
            homekit_present=parse_scalar(out, "HOMEKIT_PRESENT") == "1",
            homekit_size=int(parse_scalar(out, "HOMEKIT_SIZE") or "0"),
            homekit_sha256=parse_scalar(out, "HOMEKIT_SHA") or "NONE",
            btlast_present=parse_scalar(out, "BTLAST_PRESENT") == "1",
            btlast_sha256=parse_scalar(out, "BTLAST_SHA") or "NONE",
            btdir_files=int(parse_scalar(out, "BTDIR_FILES") or "0"),
            btdir_sha256=parse_scalar(out, "BTDIR_SHA") or "NONE",
            local_tar_path=tar_path,
        )
        manifest_path = backup_dir / "backup-manifest.json"
        _write_secret_file_0600(
            manifest_path,
            (
                json.dumps(
                    {
                        "backup_sha256": manifest.backup_sha256,
                        "empty_backup": manifest.empty_backup,
                        "homekit_present": manifest.homekit_present,
                        "homekit_size": manifest.homekit_size,
                        "homekit_sha256": manifest.homekit_sha256,
                        "btlast_present": manifest.btlast_present,
                        "btlast_sha256": manifest.btlast_sha256,
                        "btdir_files": manifest.btdir_files,
                        "btdir_sha256": manifest.btdir_sha256,
                    },
                    indent=2,
                )
                + "\n"
            ).encode("utf-8"),
        )
        return manifest

    raise RuntimeError(f"FAIL-CLOSED: backup verification failed after {max_attempts} attempts: {last_err}")


def restore_cmu_vault(transport: CmuTransport, manifest: BackupManifest) -> Dict[str, object]:
    """Restore the backed-up vault on the CMU (re-uploading from host if needed) and verify SHA-256."""
    script = build_restore_script(manifest.backup_sha256, manifest.empty_backup)
    rc, out = transport.exec_shell(script, timeout_s=45.0)
    reuploaded = False

    if rc == 2 or parse_scalar(out, "RESTORE_NEED_UPLOAD") == "1":
        raw = manifest.local_tar_path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != manifest.backup_sha256:
            raise RuntimeError("local backup tarball corrupted; refusing restore")
        up_rc, up_out = transport.exec_shell(build_reupload_backup_script(raw), timeout_s=60.0)
        up_sha = parse_scalar(up_out, "UPLOAD_SHA256")
        if up_rc != 0 or up_sha != manifest.backup_sha256:
            raise RuntimeError(f"backup re-upload failed (rc={up_rc} sha={up_sha})")
        reuploaded = True
        rc, out = transport.exec_shell(script, timeout_s=45.0)

    if rc != 0 or parse_scalar(out, "RESTORE_COMPLETE") != "1":
        raise RuntimeError(f"vault restore script failed (rc={rc})")

    hk_ok = (parse_scalar(out, "RESTORED_HOMEKIT_PRESENT") == ("1" if manifest.homekit_present else "0")) and (
        parse_scalar(out, "RESTORED_HOMEKIT_SHA") == manifest.homekit_sha256
    )
    bl_ok = (parse_scalar(out, "RESTORED_BTLAST_PRESENT") == ("1" if manifest.btlast_present else "0")) and (
        parse_scalar(out, "RESTORED_BTLAST_SHA") == manifest.btlast_sha256
    )
    bt_files = int(parse_scalar(out, "RESTORED_BTDIR_FILES") or "0")
    bt_sha = parse_scalar(out, "RESTORED_BTDIR_SHA") or "NONE"
    bt_ok = bt_files == manifest.btdir_files and bt_sha == manifest.btdir_sha256

    verified = hk_ok and bl_ok and bt_ok
    if not verified:
        raise RuntimeError(
            f"post-restore checksum mismatch: hk_ok={hk_ok} bl_ok={bl_ok} bt_files={bt_files}/{manifest.btdir_files} bt_sha={bt_sha}/{manifest.btdir_sha256}"
        )
    return {
        "verified": True,
        "reuploaded_from_host": reuploaded,
        "homekit_sha256": manifest.homekit_sha256,
        "btlast_sha256": manifest.btlast_sha256,
        "btdir_files": bt_files,
        "btdir_sha256": bt_sha,
    }


# ============================================================================
# Live Fresh-Pair Milestone Tracker (Phases 1..5)
# ============================================================================

MILESTONE_LABELS: List[Tuple[str, str]] = [
    ("bluez_dbus_ready", "Phase 1a: #64 Direct BlueZ D-Bus ready"),
    ("bluez_agent_accept", "Phase 1b: #64 GREENLIGHT_BLUEZ_AGENT_ACCEPT (SSP pairing)"),
    ("iap2_connected", "Phase 2a: BT iAP2 RFCOMM connected"),
    ("iap2_auth_ok", "Phase 2b: BT iAP2 MFi Authentication succeeded"),
    ("iap2_identified", "Phase 2c: BT iAP2 Identification accepted"),
    ("iap2_wifi_sent", "Phase 2d: BT iAP2 0x5703 Wi-Fi credentials sent"),
    ("pair_setup_persisted", "Phase 3 : POST /pair-setup M1..M6 SRP-6a + homekit.bin (N=0 -> N>=1)"),
    ("rtsp_accept", "Phase 4a: RTSP TCP accepted"),
    ("pair_verify_ok", "Phase 4b: POST /pair-verify M1..M4 succeeded"),
    ("auth_setup_ok", "Phase 4c: POST /auth-setup succeeded (optional on HAP-only iOS)"),
    ("info_sent", "Phase 4d: GET /info bplist sent"),
    ("rtsp_setup", "Phase 4e: RTSP SETUP negotiated"),
    ("record_session_live", "Phase 4f: RTSP RECORD -> SESSION_CONNECTED"),
    ("screen_first_idr", "Phase 4g: SCREEN_FIRST_IDR (first H.264 IDR live!)"),
    ("bt_coex_off", "Phase 4h: WL1285Q BT_COEX state=0 engaged"),
    ("soft_home_sent", "Phase 5a: soft_home (AcHomePulse) sent"),
    ("alt_audio_active", "Phase 5b: AltAudio active edge observed"),
    ("audio_duck", "Phase 5c: DuckAudio observed"),
    ("audio_unduck", "Phase 5d: UnduckAudio observed"),
]

REQUIRED_BRINGUP_MILESTONES: Tuple[str, ...] = (
    "bluez_dbus_ready",
    "bluez_agent_accept",
    "iap2_auth_ok",
    "iap2_wifi_sent",
    "pair_setup_persisted",
    "rtsp_accept",
    "pair_verify_ok",
    "info_sent",
    "rtsp_setup",
    "record_session_live",
    "screen_first_idr",
)


@dataclass
class FreshPairTracker:
    started_at: float
    on_milestone: Optional[Callable[[str, float, str], None]] = None
    milestones: Dict[str, Dict[str, object]] = field(default_factory=dict)
    homekit_size: int = 0
    homekit_controllers: Optional[int] = 0
    btlast_exists: bool = False
    cprxd_errors: List[str] = field(default_factory=list)
    audio_trims: int = 0
    screen_cadence_count: int = 0

    def record(self, key: str, detail: str = "", now: Optional[float] = None) -> None:
        if key in self.milestones:
            return
        elapsed = round((time.monotonic() if now is None else now) - self.started_at, 3)
        self.milestones[key] = {"elapsed_s": elapsed, "detail": detail}
        if self.on_milestone is not None:
            self.on_milestone(key, elapsed, detail)

    def feed_greenlightd_lines(self, text: str, now: Optional[float] = None) -> None:
        for raw in text.splitlines():
            line = raw.strip()
            if not line:
                continue
            if "GREENLIGHT_BLUEZ_DBUS_READY" in line:
                self.record("bluez_dbus_ready", line, now)
            if "GREENLIGHT_BLUEZ_AGENT_ACCEPT" in line:
                self.record("bluez_agent_accept", line, now)

    def feed_carplay_rx_lines(self, text: str, now: Optional[float] = None) -> None:
        for raw in text.splitlines():
            line = raw.strip()
            if not line:
                continue
            if _RE_CPRXD_ERR.search(line):
                self.cprxd_errors.append(line)
            if _RE_AUDIO_TRIM.search(line):
                self.audio_trims += 1

            m_bs = _RE_BOOT_STAGE.match(line)
            if m_bs:
                stage, detail = m_bs.group(1), m_bs.group(3) or ""
                stage_map = {
                    "iap2_connected": "iap2_connected",
                    "iap2_auth_ok": "iap2_auth_ok",
                    "iap2_wifi_sent": "iap2_wifi_sent",
                    "rtsp_accept": "rtsp_accept",
                    "pair_verify_ok": "pair_verify_ok",
                    "auth_setup_ok": "auth_setup_ok",
                    "info_sent": "info_sent",
                    "rtsp_setup": "rtsp_setup",
                    "screen_first_idr": "screen_first_idr",
                    "first_idr": "screen_first_idr",
                }
                if stage in stage_map:
                    self.record(stage_map[stage], detail or line, now)
                continue

            m_life = _RE_CPRXD_LIFE.match(line)
            if m_life:
                event, detail = m_life.group(3), (m_life.group(4) or "").strip()
                if event == "BT_IAP2_CONNECTED":
                    self.record("iap2_connected", detail, now)
                elif event == "BT_IAP2_EVENT":
                    if re.search(r"\bevent=Authenticated\b", detail):
                        self.record("iap2_auth_ok", detail, now)
                    elif re.search(r"\bevent=Identified\b", detail):
                        self.record("iap2_identified", detail, now)
                    elif re.search(r"\bevent=WifiCredentialsSent\b", detail):
                        self.record("iap2_wifi_sent", detail, now)
                elif event == "RTSP_SETUP":
                    self.record("rtsp_setup", detail, now)
                elif event == "SESSION_CONNECTED":
                    self.record("record_session_live", detail, now)
                elif event == "SCREEN_FIRST_IDR":
                    self.record("screen_first_idr", detail, now)
                elif event == "BT_COEX" and re.search(r"\bstate=0\b", detail):
                    self.record("bt_coex_off", detail, now)
                elif event == "SCREEN_CADENCE":
                    self.screen_cadence_count += 1
                elif event == "CARPLAY_ALT_AUDIO_STATE" and "active=true" in detail:
                    self.record("alt_audio_active", detail, now)
                elif event == "CARPLAY_AUDIO_DUCK":
                    self.record("audio_duck", detail, now)
                elif event == "CARPLAY_AUDIO_UNDUCK":
                    self.record("audio_unduck", detail, now)
                continue

            if "HAP Pair-Setup M6 completed & persisted" in line:
                self.record("pair_setup_persisted", line, now)

    def feed_homekit_stat(self, size_bytes: int, btlast_exists: bool, now: Optional[float] = None) -> None:
        self.homekit_size = size_bytes
        self.homekit_controllers = parse_homekit_controller_count(size_bytes)
        self.btlast_exists = btlast_exists
        if self.homekit_controllers is not None and self.homekit_controllers >= 1:
            self.record(
                "pair_setup_persisted",
                f"homekit.bin={size_bytes}B (N={self.homekit_controllers})",
                now,
            )

    def bringup_complete(self) -> bool:
        return "screen_first_idr" in self.milestones and "pair_setup_persisted" in self.milestones

    def summary(self) -> Dict[str, object]:
        missing = [k for k in REQUIRED_BRINGUP_MILESTONES if k not in self.milestones]
        bringup_pass = len(missing) == 0 and len(self.cprxd_errors) == 0 and self.audio_trims == 0
        return {
            "bringup_pass": bringup_pass,
            "missing_required": missing,
            "homekit_size": self.homekit_size,
            "homekit_controllers": self.homekit_controllers,
            "btlast_exists": self.btlast_exists,
            "cprxd_error_count": len(self.cprxd_errors),
            "cprxd_errors": self.cprxd_errors[:20],
            "audio_trims": self.audio_trims,
            "screen_cadence_count": self.screen_cadence_count,
            "milestones": self.milestones,
        }


# ============================================================================
# Main Orchestration Flow
# ============================================================================


def _format_milestone_line(key: str, elapsed_s: float, detail: str) -> str:
    label_map = dict(MILESTONE_LABELS)
    label = label_map.get(key, key)
    short = detail if len(detail) <= 100 else detail[:97] + "..."
    return f"[+{elapsed_s:6.2f}s] [OK] {label}" + (f"  ({short})" if short else "")


def run_fresh_pair_session(
    transport: CmuTransport,
    backup_dir: Path,
    timeout_sec: int = 150,
    interactive: bool = True,
    audio_observe_sec: int = 10,
    keep_new_pairing: bool = False,
    poll_interval_s: float = 0.5,
    prompt_fn: Callable[[str], str] = input,
    emit_fn: Callable[[str], None] = print,
) -> Dict[str, object]:
    """Execute full backup -> N=0 reset -> live fresh-pair trace -> soft_home/audio -> guaranteed restore."""
    emit_fn(f"=== [1/5] Backing up & SHA-256 verifying existing CMU vault -> {backup_dir} ===")
    manifest = backup_cmu_vault(transport, backup_dir)
    emit_fn(
        f"BACKUP_VERIFIED sha256={manifest.backup_sha256[:16]}... "
        f"homekit={'yes' if manifest.homekit_present else 'no'}({manifest.homekit_size}B) "
        f"bt_last={'yes' if manifest.btlast_present else 'no'} bt_files={manifest.btdir_files}"
    )

    started = time.monotonic()
    tracker = FreshPairTracker(
        started_at=started,
        on_milestone=lambda k, el, d: emit_fn(_format_milestone_line(k, el, d)),
    )
    transcript_gd: List[str] = []
    transcript_rx: List[str] = []
    restore_result: Optional[Dict[str, object]] = None
    restore_error: Optional[str] = None
    session_error: Optional[str] = None

    def poll_once() -> Tuple[int, int]:
        nonlocal gd_off, rx_off
        rc, out = transport.exec_shell(build_poll_script(gd_off, rx_off), timeout_s=15.0)
        if rc != 0:
            return gd_off, rx_off
        gd_chunk = slice_between(out, "=== FP_GD_CHUNK_START ===", "=== FP_GD_CHUNK_END ===") or ""
        rx_chunk = slice_between(out, "=== FP_RX_CHUNK_START ===", "=== FP_RX_CHUNK_END ===") or ""
        gd_now = int(parse_scalar(out, "POLL_GD_LINES") or str(gd_off))
        rx_now = int(parse_scalar(out, "POLL_RX_LINES") or str(rx_off))
        hk_sz = int(parse_scalar(out, "POLL_HOMEKIT_SIZE") or "0")
        bl_ex = parse_scalar(out, "POLL_BTLAST_EXISTS") == "1"
        if gd_chunk.strip():
            transcript_gd.append(gd_chunk.strip())
            tracker.feed_greenlightd_lines(gd_chunk)
        if rx_chunk.strip():
            transcript_rx.append(rx_chunk.strip())
            tracker.feed_carplay_rx_lines(rx_chunk)
        tracker.feed_homekit_stat(hk_sz, bl_ex)
        gd_off = 0 if gd_now < gd_off else min(gd_now, gd_off + 200)
        rx_off = 0 if rx_now < rx_off else min(rx_now, rx_off + 200)
        return gd_off, rx_off

    gd_off = 0
    rx_off = 0

    try:
        emit_fn("=== [2/5] Clearing live RAM pairing state to N=0 & enabling #64 Discoverable (120 s) ===")
        rc, reset_out = transport.exec_shell(build_reset_n0_script(), timeout_s=30.0)
        if rc != 0:
            raise RuntimeError(f"N=0 reset failed (rc={rc})")
        gd_off = int(parse_scalar(reset_out, "GD_LINE_START") or "0")
        rx_off = int(parse_scalar(reset_out, "RX_LINE_START") or "0")
        n0_hk_sz = int(parse_scalar(reset_out, "N0_HOMEKIT_SIZE") or "0")
        n0_bl_ex = parse_scalar(reset_out, "N0_BTLAST_EXISTS") == "1"
        n0_cnt = parse_homekit_controller_count(n0_hk_sz)
        if n0_cnt != 0 or n0_bl_ex:
            raise RuntimeError(f"failed to reach clean N=0 state: homekit={n0_hk_sz}B bt_last={n0_bl_ex}")
        if parse_scalar(reset_out, "RESET_DBUS_READY") == "1":
            tracker.record("bluez_dbus_ready", "GREENLIGHT_BLUEZ_DBUS_READY (post-reset)")

        emit_fn(
            "\n=== [3/5] READY FOR FRESH PAIR ===\n"
            "Bring your iPhone near the bench CMU -> Settings -> General -> CarPlay -> 'Mazda Greenlight'\n"
            f"Streaming live milestones (timeout {timeout_sec}s; Ctrl-C restores bench backup cleanly)...\n"
        )

        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            poll_once()
            if tracker.bringup_complete():
                break
            time.sleep(poll_interval_s)

        if tracker.bringup_complete():
            emit_fn("\n=== [4/5] Interactive soft_home & AltAudio/DuckAudio Check ===")
            if interactive:
                prompt_fn("CarPlay is LIVE! Press Enter to send soft_home (AcHomePulse)...")
            sh_rc, sh_out = transport.exec_shell(build_soft_home_script(), timeout_s=15.0)
            if sh_rc == 0 and parse_scalar(sh_out, "SOFT_HOME_SENT") == "1":
                tracker.record("soft_home_sent", "glctl view carplay && glctl home-short")

            if interactive:
                emit_fn(
                    "Trigger a Maps turn prompt or Siri prompt on the iPhone to verify AltAudio / DuckAudio.\n"
                    f"Polling live audio logs for {audio_observe_sec}s..."
                )
            obs_end = time.monotonic() + audio_observe_sec
            while time.monotonic() < obs_end:
                poll_once()
                if "alt_audio_active" in tracker.milestones and "audio_duck" in tracker.milestones:
                    break
                time.sleep(poll_interval_s)
            if interactive:
                prompt_fn("Press Enter to finish and restore the bench CMU's pre-test vault...")
        else:
            emit_fn("\nWARN: Timed out before SCREEN_FIRST_IDR + homekit.bin (N>=1) completed.")
    except BaseException as exc:
        session_error = f"{type(exc).__name__}: {exc}"
        emit_fn(f"\nINTERRUPTED ({session_error}) — restoring pre-test bench vault...")
        if not isinstance(exc, KeyboardInterrupt):
            # Re-raise after guaranteed restore below
            pass
        raise_after = exc if not isinstance(exc, KeyboardInterrupt) else None
    else:
        raise_after = None
    finally:
        if keep_new_pairing and tracker.summary()["bringup_pass"] and session_error is None:
            emit_fn("=== [5/5] --keep-new-pairing set & bringup passed: keeping new pairing (backup retained locally) ===")
            restore_result = {"verified": False, "skipped_by_flag": True}
        else:
            emit_fn("=== [5/5] Restoring & SHA-256 verifying pre-test CMU vault (signals shielded) ===")
            prev_int = signal.getsignal(signal.SIGINT)
            prev_term = signal.getsignal(signal.SIGTERM)
            try:
                signal.signal(signal.SIGINT, signal.SIG_IGN)
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
            except ValueError:
                prev_int = prev_term = None
            try:
                restore_result = restore_cmu_vault(transport, manifest)
                emit_fn(
                    f"RESTORE_VERIFIED sha256={manifest.backup_sha256[:16]}... "
                    f"reuploaded={restore_result['reuploaded_from_host']} bt_files={restore_result['btdir_files']}"
                )
            except Exception as r_exc:
                restore_error = str(r_exc)
                emit_fn(f"CRITICAL: automatic vault restore failed: {r_exc} (local backup safe at {manifest.local_tar_path})")
            finally:
                if prev_int is not None:
                    signal.signal(signal.SIGINT, prev_int)
                if prev_term is not None:
                    signal.signal(signal.SIGTERM, prev_term)

    if transcript_gd:
        (backup_dir / "greenlightd-fresh-pair.log").write_text("\n".join(transcript_gd) + "\n", encoding="utf-8")
    if transcript_rx:
        (backup_dir / "carplay-rx-fresh-pair.log").write_text("\n".join(transcript_rx) + "\n", encoding="utf-8")

    summary = tracker.summary()
    result: Dict[str, object] = {
        "overall_pass": bool(summary["bringup_pass"]) and restore_error is None and session_error is None,
        "session_error": session_error,
        "restore": restore_result,
        "restore_error": restore_error,
        "backup_dir": str(backup_dir),
        **summary,
    }
    (backup_dir / "fresh-pair-summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if raise_after is not None:
        raise raise_after
    return result


# ============================================================================
# Offline Self-Tests (Zero Hardware Required)
# ============================================================================


def _expect_value_error(fn, *args) -> None:
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError(f"expected ValueError for {fn.__name__}{args!r}")


class _MockCmuTransport(CmuTransport):
    """In-memory mock bench CMU covering backup, N=0 reset, 5-phase fresh pair, and restore."""

    def __init__(self, corrupt_b64_once: bool = False, drop_remote_backup_on_restore: bool = False, interrupt_on_poll: int = 0):
        self.homekit_bytes = b"H" * 151  # Existing bench SE vault (N=1)
        self.btlast_bytes = b"AA:BB:CC:DD:EE:01\n"
        self.btdir_files = 3
        self.remote_backup_tar: Optional[bytes] = None
        self.remote_backup_sha: str = ""
        self.reset_called = False
        self.soft_home_called = False
        self.restore_calls = 0
        self.poll_count = 0
        self.corrupt_b64_once = corrupt_b64_once
        self.drop_remote_backup_on_restore = drop_remote_backup_on_restore
        self.interrupt_on_poll = interrupt_on_poll

    def _make_mock_tar(self) -> bytes:
        payload = json.dumps({
            "hk": base64.b64encode(self.homekit_bytes).decode("ascii"),
            "bl": base64.b64encode(self.btlast_bytes).decode("ascii"),
            "bt_cnt": self.btdir_files,
        }).encode("utf-8")
        return payload

    def exec_shell(self, script: str, timeout_s: float = 30.0) -> Tuple[int, str]:
        if "BACKUP_SHA256=" in script:
            tar_bytes = self._make_mock_tar()
            self.remote_backup_tar = tar_bytes
            self.remote_backup_sha = hashlib.sha256(tar_bytes).hexdigest()
            b64 = base64.b64encode(tar_bytes).decode("ascii")
            if self.corrupt_b64_once:
                b64 = base64.b64encode(b"corrupted").decode("ascii")
            return 0, "\n".join([
                "HOMEKIT_PRESENT=1",
                f"HOMEKIT_SIZE={len(self.homekit_bytes)}",
                f"HOMEKIT_SHA={hashlib.sha256(self.homekit_bytes).hexdigest()}",
                "BTLAST_PRESENT=1",
                f"BTLAST_SHA={hashlib.sha256(self.btlast_bytes).hexdigest()}",
                f"BTDIR_FILES={self.btdir_files}",
                f"BTDIR_SHA={hashlib.sha256(f'bt:{self.btdir_files}'.encode()).hexdigest()}",
                "EMPTY_BACKUP=0",
                f"BACKUP_SHA256={self.remote_backup_sha}",
                "=== FP_B64_START ===",
                b64,
                "=== FP_B64_END ===",
            ])

        if "DISCOVERABLE_REQUESTED=1" in script:
            self.reset_called = True
            self.homekit_bytes = b""
            self.btlast_bytes = b""
            self.btdir_files = 0
            return 0, "\n".join([
                "GD_LINE_START=10",
                "RX_LINE_START=20",
                "RESET_DBUS_READY=1",
                "N0_HOMEKIT_SIZE=0",
                "N0_BTLAST_EXISTS=0",
                "DISCOVERABLE_REQUESTED=1",
            ])

        if "POLL_GD_LINES=" in script:
            self.poll_count += 1
            if self.interrupt_on_poll and self.poll_count == self.interrupt_on_poll:
                raise KeyboardInterrupt("simulated Ctrl-C mid-pairing")
            if self.poll_count == 1:
                gd = "[   10.100] GREENLIGHT_BLUEZ_AGENT_ACCEPT: AuthorizeService dev=/org/bluez/hci0/dev_11_22_33_44_55_66"
                rx = "\n".join([
                    "BOOT_STAGE stage=iap2_connected ts_us=10200000 detail=11:22:33:44:55:66",
                    "[   10.400s LIFE  cprxd] BT_IAP2_EVENT: peer_mac=11:22:33:44:55:66 event=Authenticated",
                    "[   10.500s LIFE  cprxd] BT_IAP2_EVENT: peer_mac=11:22:33:44:55:66 event=Identified",
                    "BOOT_STAGE stage=iap2_wifi_sent ts_us=10600000 detail=11:22:33:44:55:66",
                ])
                return 0, f"POLL_GD_LINES=11\nPOLL_RX_LINES=24\nPOLL_HOMEKIT_SIZE=0\nPOLL_BTLAST_EXISTS=0\n=== FP_GD_CHUNK_START ===\n{gd}\n=== FP_GD_CHUNK_END ===\n=== FP_RX_CHUNK_START ===\n{rx}\n=== FP_RX_CHUNK_END ===\n"
            if self.poll_count == 2:
                self.homekit_bytes = b"N" * 151  # New iPhone persisted (N=1)
                self.btlast_bytes = b"11:22:33:44:55:66\n"
                self.btdir_files = 1
                rx = "\n".join([
                    "BOOT_STAGE stage=rtsp_accept ts_us=12000000 detail=[fe80::2]:52000",
                    "[   12.005s LIFE  cprxd] BT_COEX: state=0 reason=rtsp_accept path=/sys/bus/platform/devices/wl12xx.0.auto/bt_coex_state",
                    "[   12.300s INFO  cprxd] HAP Pair-Setup M6 completed & persisted",
                    "BOOT_STAGE stage=pair_verify_ok ts_us=12400000 detail=IPHONE-NEW",
                    "BOOT_STAGE stage=auth_setup_ok ts_us=12450000",
                    "BOOT_STAGE stage=info_sent ts_us=12500000 detail=4100B",
                    "BOOT_STAGE stage=rtsp_setup ts_us=12600000 detail=iPhone",
                    "[   12.700s LIFE  cprxd] SESSION_CONNECTED: device=Some(\"iPhone\") wireless=true",
                    "BOOT_STAGE stage=screen_first_idr ts_us=12900000 detail=26000B",
                    "[   12.900s LIFE  cprxd] SCREEN_FIRST_IDR: bytes=26000",
                    "[   42.900s LIFE  cprxd] SCREEN_CADENCE: frames=1800 dt_p50_ms=16.6 dt_p95_ms=17.2 dt_p99_ms=18.0 dt_max_ms=22.4 gt25=0 gt35=0 gt50=0",
                ])
                return 0, f"POLL_GD_LINES=11\nPOLL_RX_LINES=35\nPOLL_HOMEKIT_SIZE=151\nPOLL_BTLAST_EXISTS=1\n=== FP_GD_CHUNK_START ===\n=== FP_GD_CHUNK_END ===\n=== FP_RX_CHUNK_START ===\n{rx}\n=== FP_RX_CHUNK_END ===\n"
            rx = "\n".join([
                "[   16.000s LIFE  cprxd] CARPLAY_ALT_AUDIO_STATE: active=true",
                "[   16.010s LIFE  cprxd] CARPLAY_AUDIO_DUCK: volume=0.20 duration_ms=100",
                "[   18.000s LIFE  cprxd] CARPLAY_AUDIO_UNDUCK: duration_ms=200",
            ])
            return 0, f"POLL_GD_LINES=11\nPOLL_RX_LINES=38\nPOLL_HOMEKIT_SIZE=151\nPOLL_BTLAST_EXISTS=1\n=== FP_GD_CHUNK_START ===\n=== FP_GD_CHUNK_END ===\n=== FP_RX_CHUNK_START ===\n{rx}\n=== FP_RX_CHUNK_END ===\n"

        if "SOFT_HOME_SENT=1" in script:
            self.soft_home_called = True
            return 0, "SOFT_HOME_SENT=1\n"

        if "GLFPB64EOF" in script:
            b64_data = slice_between(script, "cat <<'GLFPB64EOF' | base64 -d > /tmp/gl-fresh-pair-backup.tar.gz\n", "\nGLFPB64EOF") or ""
            raw = base64.b64decode(re.sub(r"\s+", "", b64_data))
            self.remote_backup_tar = raw
            self.remote_backup_sha = hashlib.sha256(raw).hexdigest()
            return 0, f"UPLOAD_SHA256={self.remote_backup_sha}\n"

        if "RESTORE_COMPLETE=1" in script:
            self.restore_calls += 1
            if self.drop_remote_backup_on_restore and self.restore_calls == 1:
                self.remote_backup_tar = None
                return 2, "RESTORE_NEED_UPLOAD=1\n"
            assert self.remote_backup_tar is not None
            data = json.loads(self.remote_backup_tar.decode("utf-8"))
            self.homekit_bytes = base64.b64decode(data["hk"])
            self.btlast_bytes = base64.b64decode(data["bl"])
            self.btdir_files = int(data["bt_cnt"])
            return 0, "\n".join([
                "RESTORED_HOMEKIT_PRESENT=1",
                f"RESTORED_HOMEKIT_SHA={hashlib.sha256(self.homekit_bytes).hexdigest()}",
                "RESTORED_BTLAST_PRESENT=1",
                f"RESTORED_BTLAST_SHA={hashlib.sha256(self.btlast_bytes).hexdigest()}",
                f"RESTORED_BTDIR_FILES={self.btdir_files}",
                f"RESTORED_BTDIR_SHA={hashlib.sha256(f'bt:{self.btdir_files}'.encode()).hexdigest()}",
                "RESTORE_COMPLETE=1",
            ])

        raise AssertionError(f"unexpected mock script: {script[:80]!r}")


def run_selftest() -> int:
    # 1. Input validation (fail-closed)
    _expect_value_error(validate_uart_path, "/dev/ttyUSB0;rm -rf /")
    _expect_value_error(validate_uart_path, "relative/tty")
    _expect_value_error(validate_uart_path, "/dev/../etc/passwd")
    _expect_value_error(validate_ssh_target, "root@192.0.2.1;id")
    _expect_value_error(validate_ssh_target, "-oProxyCommand=id@host")
    _expect_value_error(validate_ssh_port, 0)
    _expect_value_error(validate_ssh_port, 70000)
    _expect_value_error(validate_ssh_opt, "ProxyCommand=sh -c id")
    _expect_value_error(validate_timeouts, 5, 10)
    _expect_value_error(validate_timeouts, 60, -1)

    assert validate_uart_path("/dev/ttyUSB0") == "/dev/ttyUSB0"
    assert validate_ssh_target("root@192.0.2.99") == "root@192.0.2.99"
    assert validate_ssh_opt("StrictHostKeyChecking=accept-new") == "StrictHostKeyChecking=accept-new"

    # 2. homekit.bin N=0 / N=1 / N=2 exact byte-length parser
    assert parse_homekit_controller_count(0) == 0
    assert parse_homekit_controller_count(102) == 0
    assert parse_homekit_controller_count(151) == 1
    assert parse_homekit_controller_count(200) == 2
    assert parse_homekit_controller_count(100) is None
    assert parse_homekit_controller_count(150) is None

    # 2b. Verify every generated POSIX script obeys UART2 < 210B line discipline
    for name, body in [
        ("backup", build_backup_script()),
        ("reset_n0", build_reset_n0_script()),
        ("poll", build_poll_script(0, 0)),
        ("soft_home", build_soft_home_script()),
        ("restore", build_restore_script("0" * 64, False)),
        ("reupload", build_reupload_backup_script(b"test-tar-bytes" * 20)),
    ]:
        for ln in body.splitlines():
            assert len((ln + "\n").encode("utf-8")) <= MAX_UART_LINE_BYTES, f"{name} line too long: {ln!r}"

    # 2c. Verify UART2 framed stdout ignores echoed heredoc lines containing FP_B64_START (P1-2)
    real_b64 = base64.b64encode(b"REAL_VAULT_PAYLOAD").decode("ascii")
    echoed_uart = "\n".join([
        "cat <<'GLFPSH_1' > /tmp/gl_fp_step.sh",
        'echo "=== FP_B64_START ==="',
        'base64 "$BK"',
        'echo "=== FP_B64_END ==="',
        "GLFPSH_1",
        "echo GLFP''_START_1_99; sh /tmp/gl_fp_step.sh; echo FP_STEP_RC=$?; echo GLFP''_END_1_99",
        "GLFP_START_1_99",
        "=== FP_B64_START ===",
        real_b64,
        "=== FP_B64_END ===",
        "FP_STEP_RC=0",
        "GLFP_END_1_99",
    ])
    f_rc, f_out = extract_uart_framed_stdout(echoed_uart, "GLFP_START_1_99", "GLFP_END_1_99")
    assert f_rc == 0, f_rc
    b64_extracted = re.sub(r"\s+", "", slice_between(f_out, "=== FP_B64_START ===", "=== FP_B64_END ===") or "")
    assert base64.b64decode(b64_extracted) == b"REAL_VAULT_PAYLOAD", b64_extracted
    assert extract_uart_framed_stdout("no markers", "GLFP_START_1_99", "GLFP_END_1_99") == (124, "")

    with tempfile.TemporaryDirectory(prefix="gl-fp-selftest-") as td:
        td_p = Path(td)

        # 2d. Verify _write_secret_file_0600 tightens 0644 -> 0600 & rejects symlinks (P2-2)
        loose = td_p / "loose.bin"
        loose.write_bytes(b"old")
        os.chmod(loose, 0o644)
        _write_secret_file_0600(loose, b"secret")
        assert (os.stat(loose).st_mode & 0o777) == 0o600
        sym = td_p / "sym.bin"
        os.symlink(loose, sym)
        try:
            _write_secret_file_0600(sym, b"bad")
            raise AssertionError("expected O_NOFOLLOW to reject symlink")
        except OSError:
            pass

        # 3. Full 5-phase happy path + backup 0600 + verified restore
        mock_ok = _MockCmuTransport()
        orig_hk = mock_ok.homekit_bytes
        orig_bl = mock_ok.btlast_bytes
        res = run_fresh_pair_session(
            mock_ok,
            td_p / "happy",
            timeout_sec=15,
            interactive=False,
            audio_observe_sec=1,
            poll_interval_s=0.01,
            emit_fn=lambda _: None,
        )
        assert res["overall_pass"] is True, res
        assert res["homekit_controllers"] == 1, res
        assert mock_ok.soft_home_called is True
        assert mock_ok.homekit_bytes == orig_hk and mock_ok.btlast_bytes == orig_bl
        assert mock_ok.btdir_files == 3
        tar_mode = os.stat(td_p / "happy" / "cmu-vault-backup.tar.gz").st_mode & 0o777
        assert tar_mode == 0o600, f"expected 0600 backup perms, got {oct(tar_mode)}"
        for req in list(REQUIRED_BRINGUP_MILESTONES) + [
            "iap2_connected", "iap2_identified", "auth_setup_ok",
            "bt_coex_off", "soft_home_sent", "alt_audio_active", "audio_duck", "audio_unduck",
        ]:
            assert req in res["milestones"], f"missing milestone {req}: {res}"

        # 4. Guaranteed restore on mid-test Ctrl-C + missing remote backup (host re-upload fallback!)
        mock_int = _MockCmuTransport(drop_remote_backup_on_restore=True, interrupt_on_poll=2)
        res_int = run_fresh_pair_session(
            mock_int,
            td_p / "interrupted",
            timeout_sec=15,
            interactive=False,
            audio_observe_sec=1,
            poll_interval_s=0.01,
            emit_fn=lambda _: None,
        )
        assert res_int["overall_pass"] is False
        assert res_int["restore"]["verified"] is True
        assert res_int["restore"]["reuploaded_from_host"] is True
        assert mock_int.homekit_bytes == orig_hk and mock_int.btlast_bytes == orig_bl and mock_int.btdir_files == 3

        # 5. Fail-closed on backup SHA-256 corruption -> NEVER touches CMU live state!
        mock_bad = _MockCmuTransport(corrupt_b64_once=True)
        try:
            run_fresh_pair_session(mock_bad, td_p / "corrupt", emit_fn=lambda _: None)
            raise AssertionError("expected fail-closed RuntimeError on corrupt backup")
        except RuntimeError as exc:
            assert "FAIL-CLOSED" in str(exc)
        assert mock_bad.reset_called is False
        assert mock_bad.homekit_bytes == orig_hk

    print("BENCH_FRESH_PAIR_SELFTEST_OK (10 validation + 6 homekit-size + full 5-phase + Ctrl-C re-upload restore + fail-closed backup checks passed)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Greenlight OS 1-Command Interactive Fresh-Pair Bench Harness")
    ap.add_argument("--selftest", action="store_true", help="Run offline unit tests (zero hardware) and exit")
    ap.add_argument("--dry-run", action="store_true", help="Render remote backup/reset/poll/restore POSIX scripts into --backup-dir and exit")
    ap.add_argument("--uart", default=os.environ.get("GL_BENCH_UART", ""), help="UART2 serial device path (e.g. /dev/ttyUSB0)")
    ap.add_argument("--ssh", default=os.environ.get("GL_BENCH_SSH", ""), help="SSH target (e.g. root@192.0.2.99)")
    ap.add_argument("--ssh-port", type=int, default=int(os.environ.get("GL_BENCH_SSH_PORT", "22")), help="SSH port (default: 22)")
    ap.add_argument("--ssh-opt", action="append", default=[], help="Extra validated SSH -o Key=Value option (repeatable)")
    ap.add_argument(
        "--backup-dir",
        default=os.environ.get("GL_BENCH_BACKUP_DIR", f"./dist/fresh-pair-{time.strftime('%Y%m%d-%H%M%S')}"),
        help="Local host directory for 0600 vault backup + fresh-pair-summary.json",
    )
    ap.add_argument("--timeout-sec", type=int, default=150, help="Fresh-pair bring-up timeout in seconds (default: 150)")
    ap.add_argument("--audio-observe-sec", type=int, default=10, help="AltAudio/DuckAudio observation window in seconds (default: 10)")
    ap.add_argument("--no-interactive", action="store_true", help="Run non-interactively without waiting for Enter prompts")
    ap.add_argument("--keep-new-pairing", action="store_true", help="Opt-in: keep new pairing on CMU if bring-up passes (default: ALWAYS restore pre-test vault)")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()

    try:
        timeout_sec, audio_observe_sec = validate_timeouts(args.timeout_sec, args.audio_observe_sec)
        if args.uart and args.ssh:
            raise ValueError("specify either --uart or --ssh, not both")
        uart_path = validate_uart_path(args.uart) if args.uart else ""
        ssh_target = validate_ssh_target(args.ssh) if args.ssh else ""
        ssh_port = validate_ssh_port(args.ssh_port)
        ssh_opts = [validate_ssh_opt(o) for o in args.ssh_opt]
    except ValueError as exc:
        ap.error(str(exc))

    backup_dir = Path(args.backup_dir)
    if args.dry_run:
        backup_dir.mkdir(parents=True, exist_ok=True)
        scripts = {
            "01_backup.sh": build_backup_script(),
            "02_reset_n0.sh": build_reset_n0_script(),
            "03_poll.sh": build_poll_script(0, 0),
            "04_soft_home.sh": build_soft_home_script(),
            "05_restore.sh": build_restore_script("0" * 64, False),
        }
        for name, content in scripts.items():
            (backup_dir / name).write_text(content, encoding="utf-8")
        print(f"DRY_RUN_OK: wrote {len(scripts)} POSIX scripts into {backup_dir}")
        return 0

    if not uart_path and not ssh_target:
        ap.error("provide --uart (GL_BENCH_UART) or --ssh (GL_BENCH_SSH), or use --selftest / --dry-run")

    def _handle_sigterm(signum: int, _frame: object) -> None:
        raise KeyboardInterrupt(f"signal {signum}")

    prev_sigterm = signal.signal(signal.SIGTERM, _handle_sigterm)
    transport: CmuTransport = UartTransport(uart_path) if uart_path else SshTransport(ssh_target, ssh_port, ssh_opts)
    try:
        result = run_fresh_pair_session(
            transport=transport,
            backup_dir=backup_dir,
            timeout_sec=timeout_sec,
            interactive=(not args.no_interactive and sys.stdin.isatty()),
            audio_observe_sec=audio_observe_sec,
            keep_new_pairing=args.keep_new_pairing,
        )
        print(json.dumps(result, indent=2))
        return 0 if result["overall_pass"] else 1
    finally:
        transport.close()
        signal.signal(signal.SIGTERM, prev_sigterm)


if __name__ == "__main__":
    sys.exit(main())
