#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Greenlight OS — Pure Layer-2 Guest Static Safety, GLSL ES 1.00, DRM & Privacy Gate
#
# Enforces Layer-2 Guest invariants locally and in CI (< 1 second):
#   [1/9] GPL-3.0-or-later license & clean-room dependencies (zero proprietary CarPlay blobs)
#   [2/9] Public-repo privacy & zero local host paths (/Users/*, private IPs, RFC8375, UDIDs)
#   [3/9] Strict Layer-2 isolation (zero Layer-1 board/boot/SPI/GPIO/UART/dev-mem paths)
#   [4/9] Strict DRM node discovery (zero hardcoded /dev/dri/card0 call sites)
#   [5/9] Zero RFC 8032 test-vector keys in production code
#   [6/9] Vivante GC2000 GLSL ES 1.00 shader hygiene (no GLES3/smoothstep-bad/texture())
#   [7/9] mzd-guest.toml & mzd-kit.lock contract presence and schema sanity
#   [8/9] Unreaped Command::spawn() guard across production Rust sources
#   [9/9] Cold-boot CLOCK_MONOTONIC guard (zero `Instant::now() -` / `.sub()` panics)
#
# Usage:
#   ./scripts/check-safety-invariants.sh [--root <repo_dir>] [--strict]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --root)
      ROOT_DIR="$2"
      shift 2
      ;;
    --strict|--fastboot-emmc-boot1)
      shift
      ;;
    --zimage|--initrd)
      shift 2
      ;;
    -h|--help)
      sed -n '2,18p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

ROOT_DIR="$(cd "${ROOT_DIR}" && pwd)"
FAILURES=0

pass() { printf '  [PASS] %s\n' "$1"; }
fail() { printf '  [FAIL] %s\n' "$1" >&2; FAILURES=$((FAILURES + 1)); }

echo "=== Greenlight OS Pure Guest Safety Gate (root: ${ROOT_DIR}) ==="

# Collect production Rust source files under crates/ (excluding tests/ and target/)
PROD_RS=()
while IFS= read -r f; do
  [[ -z "$f" ]] && continue
  PROD_RS+=("$f")
done < <(find "${ROOT_DIR}/crates" -type f -name "*.rs" ! -path "*/tests/*" ! -path "*/target/*" | sort)

# [1/9] License & clean-room dependencies
echo "[1/9] GPL-3.0-or-later license & clean-room dependencies"
if [[ -f "${ROOT_DIR}/LICENSE" ]] && grep -q 'license = "GPL-3.0-or-later"' "${ROOT_DIR}/Cargo.toml"; then
  pass "GPL-3.0-or-later LICENSE & workspace manifest verified"
else
  fail "Missing LICENSE or GPL-3.0-or-later in Cargo.toml"
fi
if grep -rnE 'carplay-proprietary|apple-mfi-blob' "${ROOT_DIR}/Cargo.toml" "${ROOT_DIR}/crates/" --include="Cargo.toml" >/dev/null 2>&1; then
  fail "Forbidden proprietary crate dependency detected"
else
  pass "Zero proprietary CarPlay/MFi crate dependencies across Cargo manifests"
fi

# [2/9] Public-repo privacy & zero hardcoded /Users/* paths
echo "[2/9] Public-repo privacy guard & zero local host paths"
PRIV_HITS=$(grep -rnE \
  '(\.home\.arpa|10\.94\.[0-9]+\.[0-9]+|0000[0-9A-Fa-f]{4}-[0-9A-Fa-f]{16}|/Users/[a-zA-Z0-9._-]+)' \
  "${ROOT_DIR}/Cargo.toml" \
  "${ROOT_DIR}/mzd-guest.toml" \
  "${ROOT_DIR}/mzd-kit.lock" \
  "${ROOT_DIR}/README.md" \
  "${ROOT_DIR}/crates/" \
  --exclude-dir=target 2>/dev/null || true)
if [[ -n "${PRIV_HITS}" ]]; then
  echo "${PRIV_HITS}" >&2
  fail "Private host/IP/UDID or local /Users/* path leaked into tracked Guest files"
else
  pass "Zero private IPs, RFC8375 hostnames, UDIDs, or local /Users/* paths"
fi

# [3/9] Strict Layer-2 isolation (zero direct Mazda Gen-1 hardware paths or crates)
echo "[3/9] Strict Layer-2 isolation (zero embedded Mazda hardware HAL / SPI / GPIO / UART / /dev/mem)"
if [[ -d "${ROOT_DIR}/board" || -d "${ROOT_DIR}/crates/greenlight-hal-mazda-gen1" || -d "${ROOT_DIR}/crates/greenlight-boot" || -d "${ROOT_DIR}/crates/greenlight-persist" ]]; then
  fail "Duplicated Layer-1 directory still present in pure Guest repository"
else
  pass "Zero duplicated Layer-1 board/boot/hal/persist directories present"
fi
HW_HITS=$(grep -rnE '(/dev/spidev|/sys/class/gpio|/dev/ttymxc|/dev/mem|/dev/mtd[0-9]|mmcblk0boot1)' "${PROD_RS[@]}" 2>/dev/null \
  | grep -vE '^[[:space:]]*[^:]+:[0-9]+:[[:space:]]*(//|/\*|\*)' || true)
if [[ -n "${HW_HITS}" ]]; then
  echo "${HW_HITS}" >&2
  fail "Direct Layer-1 hardware path found in Layer-2 Guest source"
else
  pass "Zero /dev/spidev, /sys/class/gpio, /dev/ttymxc, /dev/mem, /dev/mtd[0-9], or mmcblk0boot1 accesses across ${#PROD_RS[@]} source file(s)"
fi

# [4/9] Strict DRM node discovery (zero hardcoded /dev/dri/card0 call sites)
echo "[4/9] Strict DRM node discovery (zero hardcoded /dev/dri/card0)"
CARD0_HITS=$(grep -rn '"/dev/dri/card0"' "${PROD_RS[@]}" 2>/dev/null \
  | grep -vE '^[[:space:]]*[^:]+:[0-9]+:[[:space:]]*(//|/\*|\*)' || true)
if [[ -n "${CARD0_HITS}" ]]; then
  echo "${CARD0_HITS}" >&2
  fail "Hardcoded /dev/dri/card0 call site detected"
else
  pass "Zero hardcoded /dev/dri/card0 call sites across ${#PROD_RS[@]} production source file(s)"
fi

# [5/9] Zero RFC 8032 test-vector keys in production code
echo "[5/9] Zero RFC 8032 test-vector private keys"
RFC_HITS=$(grep -rnE '(9d61b19deffd5a60ba844af492ec2cc4|4ccd089b28ff96da9db6c346ec114e0f|c5aa8df43f9f837bedb7442f31dcb7b1)' "${PROD_RS[@]}" 2>/dev/null || true)
if [[ -n "${RFC_HITS}" ]]; then
  echo "${RFC_HITS}" >&2
  fail "RFC 8032 test-vector hex key found in production source"
else
  pass "Zero RFC 8032 test-vector keys across ${#PROD_RS[@]} production source file(s)"
fi

# [6/9] Vivante GC2000 GLSL ES 1.00 shader hygiene
echo "[6/9] Vivante GC2000 GLSL ES 1.00 shader hygiene"
SHADER_BAD=$(grep -rnE '(#version[[:space:]]+300[[:space:]]+es|\btexture\(|highp[[:space:]]+float.*frag)' \
  "${ROOT_DIR}/crates/greenlight-kodo/src/" 2>/dev/null \
  | grep -vE '^[[:space:]]*[^:]+:[0-9]+:[[:space:]]*//' || true)
if [[ -n "${SHADER_BAD}" ]]; then
  echo "${SHADER_BAD}" >&2
  fail "Non-GLES2 / Vivante GC2000-incompatible shader construct detected"
else
  pass "Vivante GC2000 GLSL ES 1.00 shader hygiene verified in greenlight-kodo"
fi

# [7/9] mzd-guest.toml, mzd-kit.lock & crates.io SDK parity verification
echo "[7/9] mzd-guest.toml, mzd-kit.lock & crates.io mzd-protocol/mzd-dmabuf-egl parity check"
if [[ -f "${ROOT_DIR}/mzd-guest.toml" && -f "${ROOT_DIR}/mzd-kit.lock" ]] \
  && grep -q 'id = "greenlight"' "${ROOT_DIR}/mzd-guest.toml" \
  && grep -q 'protocol_version = 1' "${ROOT_DIR}/mzd-guest.toml" \
  && grep -q 'schema = 1' "${ROOT_DIR}/mzd-kit.lock"; then
  pass "mzd-guest.toml and mzd-kit.lock present with canonical v1 schema"
else
  fail "Missing or malformed mzd-guest.toml / mzd-kit.lock"
fi

if [[ -e "${ROOT_DIR}/vendor/mzd-protocol" || -e "${ROOT_DIR}/crates/greenlight-daemon/src/video_ipc.rs" ]]; then
  fail "Duplicated Layer-1 SDK file present (must consume crates.io mzd-protocol & mzd-dmabuf-egl)"
else
  LOCKED_KIT_VER=$(sed -n 's/^kit_version = "\([^"]*\)"$/\1/p' "${ROOT_DIR}/mzd-kit.lock" | head -n 1)
  for sdk_crate in mzd-protocol mzd-dmabuf-egl; do
    if [[ -n "${LOCKED_KIT_VER}" ]] \
      && grep -Eq "^${sdk_crate}[[:space:]]*=[[:space:]]*\"${LOCKED_KIT_VER}\"" "${ROOT_DIR}/Cargo.toml" \
      && awk -v pkg="${sdk_crate}" -v ver="${LOCKED_KIT_VER}" '
        /^\[\[package\]\]/ { ok_name = 0; ok_ver = 0; ok_src = 0 }
        $0 == "name = \"" pkg "\"" { ok_name = 1 }
        $0 == "version = \"" ver "\"" { ok_ver = 1 }
        /^source = "registry\+https:\/\/github\.com\/rust-lang\/crates\.io-index"$/ { ok_src = 1 }
        ok_name && ok_ver && ok_src { found = 1 }
        END { exit(found ? 0 : 1) }
      ' "${ROOT_DIR}/Cargo.lock"; then
      pass "${sdk_crate} ${LOCKED_KIT_VER} resolved cleanly from crates.io (matches mzd-kit.lock)"
    else
      fail "${sdk_crate} crates.io version parity mismatch with mzd-kit.lock (expected ${LOCKED_KIT_VER:-<missing>})"
    fi
  done
fi

# [8/9] Unreaped Command::spawn() guard
echo "[8/9] Unreaped Command::spawn() guard across production Rust crates"
SPAWN_BAD=$(grep -rnE 'let[[:space:]]+_[[:space:]]*=.*\.spawn\(' "${PROD_RS[@]}" 2>/dev/null || true)
if [[ -n "${SPAWN_BAD}" ]]; then
  echo "${SPAWN_BAD}" >&2
  fail "Discarded Command::spawn() handle detected (zombie risk)"
else
  pass "Zero discarded Command::spawn() handles across ${#PROD_RS[@]} production source file(s)"
fi

# [9/9] Cold-boot CLOCK_MONOTONIC guard: ban `Instant::now() -` and `Instant::now().sub(...)`
# On Linux cold boots (< 60 s uptime), `Instant::now() - Duration` panics when CLOCK_MONOTONIC < Duration.
# Use `Option<Instant>` or `Instant::now().checked_sub(...)` instead.
echo "[9/9] Cold-boot Instant::now() subtraction ban across production Rust crates"
INSTANT_SUB_BAD=$(awk '
  FNR == 1 { in_block = 0; prev_instant_now = 0 }
  {
    raw = $0
    line = $0
    if (in_block) {
      e = index(line, "*/")
      if (e > 0) {
        line = substr(line, e + 2)
        in_block = 0
      } else {
        line = ""
      }
    }
    while (!in_block && (s = index(line, "/*")) > 0) {
      rest = substr(line, s + 2)
      e = index(rest, "*/")
      if (e > 0) {
        line = substr(line, 1, s - 1) " " substr(rest, e + 2)
      } else {
        line = substr(line, 1, s - 1)
        in_block = 1
      }
    }
    sub(/\/\/.*/, "", line)
    if (line ~ /Instant::now\(\)[[:space:]]*(-([^>]|$)|\.sub[[:space:]]*\()/ ||
        (prev_instant_now && line ~ /^[[:space:]]*(-([^>]|$)|\.sub[[:space:]]*\()/)) {
      printf "%s:%d:%s\n", FILENAME, FNR, raw
    }
    trimmed = line
    sub(/[[:space:]]+$/, "", trimmed)
    if (trimmed != "") {
      prev_instant_now = (trimmed ~ /Instant::now\(\)$/) ? 1 : 0
    }
  }
' "${PROD_RS[@]}" 2>/dev/null || true)
if [[ -n "${INSTANT_SUB_BAD}" ]]; then
  echo "${INSTANT_SUB_BAD}" >&2
  fail "Forbidden Instant::now() subtraction detected (use Option<Instant> or checked_sub())"
else
  pass "Zero Instant::now() subtraction panics across ${#PROD_RS[@]} production source file(s)"
fi

echo "-------------------------------------------------------------------"
if [[ ${FAILURES} -gt 0 ]]; then
  echo "SAFETY GATE FAILED: ${FAILURES} failure(s)." >&2
  exit 1
fi
echo "SAFETY GATE PASSED: 0 failures."
