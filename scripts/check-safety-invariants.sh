#!/usr/bin/env bash
# Greenlight OS — Static Zero-Brick, GLSL ES 1.00, DRM & Licensing Safety Gate
#
# Enforces AGENTS.md non-negotiable invariants locally and in CI (<1 second).
#
# Usage:
#   ./scripts/check-safety-invariants.sh [--root <repo_dir>] [--strict]
#
# Flags:
#   --root <dir>  Repository root to check (default: parent of scripts/)
#   --strict      Fail even on tracked Issue #7 legacy /dev/dri/card0 call sites

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
STRICT=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --root)
      ROOT_DIR="$2"
      shift 2
      ;;
    --strict)
      STRICT=1
      shift
      ;;
    -h|--help)
      sed -n '2,12p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if [[ "${GREENLIGHT_STRICT_DRI:-0}" == "1" ]]; then
  STRICT=1
fi

FAILURES=0
WARNINGS=0

pass() { printf '  [PASS] %s\n' "$1"; }
warn() { printf '  [WARN] %s\n' "$1"; WARNINGS=$((WARNINGS + 1)); }
fail() { printf '  [FAIL] %s\n' "$1" >&2; FAILURES=$((FAILURES + 1)); }

echo "=== Greenlight OS Safety Invariants Gate (root: ${ROOT_DIR}) ==="

# ---------------------------------------------------------------------------
# 1. Zero-Brick DTS Hardware Locks (ecspi1, gpmi, usdhc3, ocotp, gpu_vg)
# ---------------------------------------------------------------------------
echo "[1/6] Zero-Brick DTS hardware locks"
DTS_FILE="${ROOT_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"
if [[ ! -f "${DTS_FILE}" ]]; then
  fail "Missing DTS file: ${DTS_FILE}"
else
  # Parse every &<node> { ... } block in the DTS (stripping /* ... */ and // comments)
  # and verify forbidden flash/fuse/vg nodes are explicitly disabled and never okay.
  DTS_REPORT="$(awk '
    BEGIN { in_block_comment = 0; cur_node = ""; brace_depth = 0; }
    {
      line = $0
      # Strip C-style block comments (may span lines)
      out = ""
      while (length(line) > 0) {
        if (in_block_comment) {
          idx = index(line, "*/")
          if (idx == 0) {
            line = ""
          } else {
            line = substr(line, idx + 2)
            in_block_comment = 0
          }
        } else {
          idx = index(line, "/*")
          if (idx == 0) {
            out = out line
            line = ""
          } else {
            out = out substr(line, 1, idx - 1)
            line = substr(line, idx + 2)
            in_block_comment = 1
          }
        }
      }
      # Strip // line comments
      sub(/\/\/.*/, "", out)

      # Detect top-level &node { definitions
      if (brace_depth == 0 && match(out, /&([A-Za-z0-9_]+)[[:space:]]*\{/)) {
        tmp = substr(out, RSTART + 1, RLENGTH - 1)
        sub(/[[:space:]]*\{$/, "", tmp)
        cur_node = tmp
      }

      # Track status = "..." inside current node
      if (cur_node != "" && match(out, /status[[:space:]]*=[[:space:]]*"[^"]+"/)) {
        st = substr(out, RSTART, RLENGTH)
        sub(/^status[[:space:]]*=[[:space:]]*"/, "", st)
        sub(/"$/, "", st)
        last_status[cur_node] = st
        if (st != "disabled") {
          ever_non_disabled[cur_node] = st
        }
      }

      # Update brace depth
      n_open = gsub(/\{/, "{", out)
      n_close = gsub(/\}/, "}", out)
      brace_depth += n_open - n_close
      if (brace_depth <= 0) {
        brace_depth = 0
        cur_node = ""
      }
    }
    END {
      n_nodes = split("ecspi1 gpmi usdhc3 ocotp gpu_vg", nodes, " ")
      for (i = 1; i <= n_nodes; i++) {
        n = nodes[i]
        if (n in ever_non_disabled) {
          printf "BAD:%s:enabled_as_%s\n", n, ever_non_disabled[n]
        } else if (last_status[n] != "disabled") {
          printf "BAD:%s:missing_disabled_status\n", n
        } else {
          printf "OK:%s\n", n
        }
      }
    }
  ' "${DTS_FILE}")"

  while IFS= read -r row; do
    case "${row}" in
      OK:*)
        node="${row#OK:}"
        pass "DTS &${node} explicitly status = \"disabled\""
        ;;
      BAD:*)
        rest="${row#BAD:}"
        node="${rest%%:*}"
        reason="${rest#*:}"
        fail "Zero-Brick DTS violation on &${node}: ${reason} (${DTS_FILE})"
        ;;
    esac
  done <<< "${DTS_REPORT}"
fi

# ---------------------------------------------------------------------------
# 2. Zero-Brick Kernel Config Locks (kernel.fragment)
# ---------------------------------------------------------------------------
echo "[2/6] Zero-Brick kernel.fragment locks"
KFRAG="${ROOT_DIR}/board/mazda-gen1/kernel.fragment"
if [[ ! -f "${KFRAG}" ]]; then
  fail "Missing kernel fragment: ${KFRAG}"
else
  for sym in CONFIG_MTD CONFIG_NVMEM CONFIG_NVMEM_IMX_OCOTP CONFIG_IMX_THERMAL; do
    if grep -Eq "^# ${sym} is not set$" "${KFRAG}"; then
      pass "kernel.fragment disables ${sym}"
    else
      fail "kernel.fragment missing required zero-brick lock: '# ${sym} is not set'"
    fi
  done

  BAD_KCONFIG="$(grep -En '^(CONFIG_MTD(_[A-Z0-9_]+)?|CONFIG_NVMEM(_[A-Z0-9_]+)?|CONFIG_IMX_THERMAL)=(y|m)' "${KFRAG}" || true)"
  if [[ -n "${BAD_KCONFIG}" ]]; then
    while IFS= read -r badline; do
      fail "Forbidden internal-flash/fuse Kconfig enabled in kernel.fragment: ${badline}"
    done <<< "${BAD_KCONFIG}"
  else
    pass "No forbidden MTD/NVMEM/OCOTP/IMX_THERMAL drivers enabled"
  fi
fi

# ---------------------------------------------------------------------------
# 3. GLSL ES 1.00 / Vivante GC2000 Static Hygiene
# ---------------------------------------------------------------------------
echo "[3/6] GLSL ES 1.00 / Vivante GC2000 shader hygiene"
SHADER_FILES=()
SHADER_SCAN_DIRS=()
[[ -d "${ROOT_DIR}/crates" ]] && SHADER_SCAN_DIRS+=("${ROOT_DIR}/crates")
[[ -d "${ROOT_DIR}/tools" ]] && SHADER_SCAN_DIRS+=("${ROOT_DIR}/tools")
if [[ ${#SHADER_SCAN_DIRS[@]} -gt 0 ]]; then
  while IFS= read -r f; do
    [[ -z "${f}" ]] && continue
    SHADER_FILES+=("${f}")
  done < <(
    find "${SHADER_SCAN_DIRS[@]}" -type f \
      \( -name "*.rs" -o -name "*.glsl" -o -name "*.frag" -o -name "*.vert" \) \
      ! -path "*/tests/*" ! -name "tests.rs" \
      -exec grep -lE 'gl_FragColor|gl_Position' {} + 2>/dev/null | sort -u
  )
fi

if [[ ${#SHADER_FILES[@]} -eq 0 ]]; then
  warn "No shader source files found under ${ROOT_DIR}/crates"
else
  GLSL_ISSUES=0
  for sf in "${SHADER_FILES[@]}"; do
    rel="${sf#"${ROOT_DIR}/"}"
    # Extract GLSL source blocks:
    # - For .rs files: extract raw string literals r#" ... "# BEFORE #[cfg(test)]
    # - For raw .glsl/.vert/.frag files: check full file
    REPORT="$(awk -v is_rs="$( [[ "${sf}" == *.rs ]] && echo 1 || echo 0 )" '
      BEGIN {
        in_test = 0
        in_raw = 0
        shader_idx = 0
        cur_shader = ""
        cur_start_line = 0
      }
      function check_shader(idx, start_ln, body,    lines, n, i, l, m, a, b, rest, comma1, comma2, p1, p2) {
        # Only inspect raw strings that actually look like GLSL shaders
        if (body !~ /gl_FragColor|gl_Position|void[[:space:]]+main[[:space:]]*\(/) {
          return
        }
        has_ext_sampler = (body ~ /samplerExternalOES/)
        has_ext_pragma  = (body ~ /#extension[[:space:]]+GL_OES_EGL_image_external[[:space:]]*:[[:space:]]*(require|enable)/)
        if (has_ext_sampler && !has_ext_pragma) {
          printf "ERR:%d:samplerExternalOES used without #extension GL_OES_EGL_image_external\n", start_ln
        }
        n = split(body, lines, "\n")
        for (i = 1; i <= n; i++) {
          l = lines[i]
          sub(/\/\/.*/, "", l)
          ln = start_ln + i - 1
          if (l ~ /OES_standard_derivatives/) {
            printf "ERR:%d:forbidden OES_standard_derivatives (GC2000 unsupported)\n", ln
          }
          if (l ~ /(^|[^A-Za-z0-9_])(fwidth|dFdx|dFdy)[[:space:]]*\(/) {
            printf "ERR:%d:forbidden derivative builtin (fwidth/dFdx/dFdy)\n", ln
          }
          if (l ~ /#version[[:space:]]+(300|310|320|130|140|150|330|4[0-9][0-9])/) {
            printf "ERR:%d:non-GLSL-ES-1.00 #version directive\n", ln
          }
          if (l ~ /(^|[^A-Za-z0-9_])pow[[:space:]]*\(/) {
            printf "ERR:%d:forbidden pow() in GLSL ES 1.00 (UB for x<=0 on GC2000; use x*x or exp)\n", ln
          }
          # Check literal numeric smoothstep(edge0, edge1, ...) for edge0 >= edge1 (§8.3 UB)
          rest = l
          while (match(rest, /smoothstep[[:space:]]*\([[:space:]]*-?[0-9]+(\.[0-9]+)?[[:space:]]*,[[:space:]]*-?[0-9]+(\.[0-9]+)?[[:space:]]*,/)) {
            m = substr(rest, RSTART, RLENGTH)
            rest = substr(rest, RSTART + RLENGTH)
            sub(/^smoothstep[[:space:]]*\([[:space:]]*/, "", m)
            sub(/,$/, "", m)
            split(m, args, ",")
            gsub(/[[:space:]]/, "", args[1])
            gsub(/[[:space:]]/, "", args[2])
            a = args[1] + 0.0
            b = args[2] + 0.0
            if (a >= b) {
              printf "ERR:%d:inverted smoothstep(%s, %s, ...) violates GLSL ES 1.00 §8.3 (edge0 >= edge1)\n", ln, args[1], args[2]
            }
          }
        }
      }
      {
        if (is_rs == 1) {
          if ($0 ~ /^[[:space:]]*#\[cfg\(test\)\]/) {
            in_test = 1
          }
          if (in_test) next
          if (!in_raw) {
            if (match($0, /r#"/)) {
              in_raw = 1
              shader_idx++
              cur_start_line = NR
              after = substr($0, RSTART + RLENGTH)
              if (match(after, /"#/)) {
                cur_shader = substr(after, 1, RSTART - 1)
                check_shader(shader_idx, cur_start_line, cur_shader)
                cur_shader = ""
                in_raw = 0
              } else {
                cur_shader = after "\n"
              }
            }
          } else {
            if (match($0, /"#/)) {
              cur_shader = cur_shader substr($0, 1, RSTART - 1)
              check_shader(shader_idx, cur_start_line, cur_shader)
              cur_shader = ""
              in_raw = 0
            } else {
              cur_shader = cur_shader $0 "\n"
            }
          }
        } else {
          cur_shader = cur_shader $0 "\n"
        }
      }
      END {
        if (is_rs == 0 && length(cur_shader) > 0) {
          check_shader(1, 1, cur_shader)
        }
      }
    ' "${sf}")"

    if [[ -n "${REPORT}" ]]; then
      while IFS= read -r errline; do
        fail "GLSL violation in ${rel}: ${errline#ERR:}"
        GLSL_ISSUES=$((GLSL_ISSUES + 1))
      done <<< "${REPORT}"
    fi
  done

  if [[ ${GLSL_ISSUES} -eq 0 ]]; then
    pass "All ${#SHADER_FILES[@]} shader source file(s) obey GLSL ES 1.00 & GC2000 rules"
  fi
fi

# ---------------------------------------------------------------------------
# 4. No Hardcoded /dev/dri/card0 or /dev/mem in Production Code
# ---------------------------------------------------------------------------
echo "[4/6] DRM node discovery (/dev/dri/card0) & zero /dev/mem checks"
CARD0_NEW=0
CARD0_LEGACY=0
DEVMEM_HITS=0

if [[ -d "${ROOT_DIR}/crates" || -d "${ROOT_DIR}/tools" ]]; then
  SCAN_DIRS=()
  [[ -d "${ROOT_DIR}/crates" ]] && SCAN_DIRS+=("${ROOT_DIR}/crates")
  [[ -d "${ROOT_DIR}/tools" ]] && SCAN_DIRS+=("${ROOT_DIR}/tools")

  while IFS= read -r src; do
    rel="${src#"${ROOT_DIR}/"}"
    # Strip comments and #[cfg(test)] sections; find literal "/dev/dri/card0" or "/dev/mem"
    HITS="$(awk '
      BEGIN { in_test = 0; in_bc = 0 }
      {
        line = $0
        if (line ~ /^[[:space:]]*#\[cfg\(test\)\]/) { in_test = 1 }
        if (in_test) next
        # Strip /* ... */ comments
        out = ""
        while (length(line) > 0) {
          if (in_bc) {
            idx = index(line, "*/")
            if (idx == 0) { line = "" } else { line = substr(line, idx + 2); in_bc = 0 }
          } else {
            idx = index(line, "/*")
            if (idx == 0) { out = out line; line = "" } else { out = out substr(line, 1, idx - 1); line = substr(line, idx + 2); in_bc = 1 }
          }
        }
        sub(/\/\/.*/, "", out)
        # Skip diagnostic log messages (eprintln!/println!/format!) while catching open/path literals
        if (out ~ /"\/dev\/dri\/card0"/ && out !~ /e?println!/) {
          printf "CARD0:%d:%s\n", NR, out
        }
        if (out ~ /"\/dev\/mem"/) {
          printf "DEVMEM:%d:%s\n", NR, out
        }
      }
    ' "${src}")"

    if [[ -n "${HITS}" ]]; then
      while IFS= read -r hit; do
        case "${hit}" in
          CARD0:*)
            rest="${hit#CARD0:}"
            ln="${rest%%:*}"
            # Tracked Issue #7 migration sites (replaced by /dev/dri/card0..card7 KMS scanner in #7)
            if [[ "${rel}" == "crates/greenlight-daemon/src/display.rs" || "${rel}" == "crates/greenlight-kodo/src/platform/drm_egl.rs" ]]; then
              CARD0_LEGACY=$((CARD0_LEGACY + 1))
              if [[ ${STRICT} -eq 1 ]]; then
                fail "Hardcoded /dev/dri/card0 in ${rel}:${ln} (--strict mode)"
              else
                warn "Tracked Issue #7 legacy /dev/dri/card0 site: ${rel}:${ln} (pass --strict to enforce)"
              fi
            else
              fail "Forbidden hardcoded /dev/dri/card0 in ${rel}:${ln} — scan /dev/dri/card0..card7 for KMS connectors!"
              CARD0_NEW=$((CARD0_NEW + 1))
            fi
            ;;
          DEVMEM:*)
            rest="${hit#DEVMEM:}"
            ln="${rest%%:*}"
            # Layer 1 board HAL crates (greenlight-hal-*) own SoC MMIO; Layer 2 & tools MUST NEVER touch /dev/mem!
            case "${rel}" in
              crates/greenlight-hal-mazda-gen1/*)
                ;;
              *)
                fail "Forbidden /dev/mem direct access outside Layer-1 board HAL in ${rel}:${ln}"
                DEVMEM_HITS=$((DEVMEM_HITS + 1))
                ;;
            esac
            ;;
        esac
      done <<< "${HITS}"
    fi
  done < <(find "${SCAN_DIRS[@]}" -type f \( -name "*.rs" -o -name "*.c" -o -name "*.cpp" -o -name "*.h" \) ! -path "*/tests/*" | sort)
fi

if [[ ${CARD0_NEW} -eq 0 && ${CARD0_LEGACY} -eq 0 ]]; then
  pass "Zero hardcoded /dev/dri/card0 call sites in production code"
elif [[ ${CARD0_NEW} -eq 0 && ${STRICT} -eq 0 ]]; then
  pass "Zero new hardcoded /dev/dri/card0 sites (${CARD0_LEGACY} tracked #7 legacy site(s) warned)"
fi

if [[ ${DEVMEM_HITS} -eq 0 ]]; then
  pass "Zero /dev/mem accesses in Layer-2 crates and tools"
fi

# ---------------------------------------------------------------------------
# 5. Strict 2-Layer Car HAL Boundary (Layer-2 crates must not depend on board HAL)
# ---------------------------------------------------------------------------
echo "[5/6] Strict 2-layer HAL boundary"
HAL_BOUNDARY_BAD=0
if [[ -d "${ROOT_DIR}/crates" ]]; then
  while IFS= read -r manifest; do
    rel="${manifest#"${ROOT_DIR}/"}"
    case "${rel}" in
      crates/greenlight-daemon/Cargo.toml|crates/greenlight-hal-*/Cargo.toml)
        continue
        ;;
    esac
    # Check ONLY [dependencies] / [target.*.dependencies] (not [dev-dependencies])
    BAD_DEP="$(awk '
      BEGIN { sec = "" }
      /^[[:space:]]*\[/ { sec = $0; next }
      sec !~ /dev-dependencies/ && $0 ~ /greenlight-hal-mazda-gen1/ && $0 !~ /^[[:space:]]*#/ {
        print NR ":" $0
      }
    ' "${manifest}")"
    if [[ -n "${BAD_DEP}" ]]; then
      fail "Layer-2 crate ${rel} depends on board HAL greenlight-hal-mazda-gen1 (${BAD_DEP})"
      HAL_BOUNDARY_BAD=$((HAL_BOUNDARY_BAD + 1))
    fi
  done < <(find "${ROOT_DIR}/crates" -maxdepth 2 -name "Cargo.toml" | sort)
fi

if [[ ${HAL_BOUNDARY_BAD} -eq 0 ]]; then
  pass "All Layer-2 crates stay cleanly decoupled from board-specific HAL crates"
fi

# ---------------------------------------------------------------------------
# 6. Licensing & Clean-Room Hygiene (Zero Proprietary CarPlay / Firmware Blobs)
# ---------------------------------------------------------------------------
echo "[6/6] Licensing & clean-room hygiene"
PROP_HITS=0
while IFS= read -r badpath; do
  [[ -z "${badpath}" ]] && continue
  rel="${badpath#"${ROOT_DIR}/"}"
  fail "Forbidden proprietary stack or firmware blob found in repository: ${rel}"
  PROP_HITS=$((PROP_HITS + 1))
done < <(
  find "${ROOT_DIR}" \
    \( -path "${ROOT_DIR}/.git" -o -path "${ROOT_DIR}/target" -o -path "*/target" \) -prune -o \
    \( \
      -iname "*catplay-eval*" \
      -o -iname "*vpu_fw_imx6*.bin" \
      -o -iname "*wl128*-fw*.bin" \
      -o -iname "*wl127*-fw*.bin" \
      -o -iname "*.fw" \
      -o -iname "libMFi*" \
    \) -print 2>/dev/null | sort
)

if [[ -f "${ROOT_DIR}/Cargo.toml" ]] && grep -Eq 'catplay(-eval)?[[:space:]]*=' "${ROOT_DIR}/Cargo.toml"; then
  fail "Forbidden unlicensed CarPlay crate referenced in workspace Cargo.toml"
  PROP_HITS=$((PROP_HITS + 1))
fi

if [[ ${PROP_HITS} -eq 0 ]]; then
  pass "Zero vendored proprietary CarPlay stacks or NXP/TI firmware blobs"
fi

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
echo "-------------------------------------------------------------------"
if [[ ${FAILURES} -gt 0 ]]; then
  echo "SAFETY GATE FAILED: ${FAILURES} failure(s), ${WARNINGS} warning(s)." >&2
  exit 1
fi
echo "SAFETY GATE PASSED: 0 failures, ${WARNINGS} warning(s)."
exit 0
