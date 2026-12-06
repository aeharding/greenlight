#!/usr/bin/env bash
# Greenlight OS — Fail-Closed Static Zero-Brick, GLSL ES 1.00, DRM & Licensing Safety Gate
#
# Enforces AGENTS.md non-negotiable invariants locally and in CI (<1 second).
#
# Usage:
#   ./scripts/check-safety-invariants.sh [--root <repo_dir>] [--strict]
#
# Flags:
#   --root <dir>  Repository root to check (default: parent of scripts/)
#   --strict      Accepted for compatibility (strict zero-/dev/dri/card0 enforcement is always on)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --root)
      if [[ $# -lt 2 || -z "${2:-}" ]]; then
        echo "Error: --root requires a non-empty directory path" >&2
        exit 2
      fi
      ROOT_DIR="$2"
      shift 2
      ;;
    --strict)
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

FAILURES=0

pass() { printf '  [PASS] %s\n' "$1"; }
fail() { printf '  [FAIL] %s\n' "$1" >&2; FAILURES=$((FAILURES + 1)); }

# ---------------------------------------------------------------------------
# Preflight — Fail Closed on Missing Tools or Repository Structure
# ---------------------------------------------------------------------------
for tool in awk grep find sort; do
  if ! command -v "${tool}" >/dev/null 2>&1; then
    echo "SAFETY GATE PREFLIGHT FAILED: required tool '${tool}' not found in PATH" >&2
    exit 1
  fi
done

if [[ ! -d "${ROOT_DIR}" ]]; then
  echo "SAFETY GATE PREFLIGHT FAILED: root directory does not exist: ${ROOT_DIR}" >&2
  exit 1
fi
ROOT_DIR="$(cd "${ROOT_DIR}" && pwd)"

echo "=== Greenlight OS Safety Invariants Gate (root: ${ROOT_DIR}) ==="

for req_dir in "board/mazda-gen1" "crates"; do
  if [[ ! -d "${ROOT_DIR}/${req_dir}" ]]; then
    fail "Missing required repository directory: ${ROOT_DIR}/${req_dir}"
  fi
done
if [[ ! -f "${ROOT_DIR}/Cargo.toml" ]]; then
  fail "Missing workspace Cargo.toml: ${ROOT_DIR}/Cargo.toml"
fi

if [[ ${FAILURES} -gt 0 ]]; then
  echo "-------------------------------------------------------------------"
  echo "SAFETY GATE FAILED: ${FAILURES} preflight failure(s)." >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 1. Zero-Brick DTS Hardware Locks (ecspi1, gpmi, usdhc3, ocotp, gpu_vg)
# ---------------------------------------------------------------------------
echo "[1/7] Zero-Brick DTS hardware locks"
DTS_FILE="${ROOT_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"
if [[ ! -f "${DTS_FILE}" ]]; then
  fail "Missing DTS file: ${DTS_FILE}"
else
  # Scan primary DTS + any sibling *.dts / *.dtsi under board/mazda-gen1/
  DTS_FILES=()
  while IFS= read -r dtsf; do
    [[ -n "${dtsf}" ]] && DTS_FILES+=("${dtsf}")
  done < <(find "${ROOT_DIR}/board/mazda-gen1" -maxdepth 2 -type f \( -name "*.dts" -o -name "*.dtsi" \) | sort)
  if [[ ${#DTS_FILES[@]} -eq 0 ]]; then
    fail "No DTS files found under ${ROOT_DIR}/board/mazda-gen1"
  else
    DTS_REPORT=""
    if ! DTS_REPORT="$(awk '
      BEGIN {
        in_block_comment = 0
        cur_node = ""
        pending_node = ""
        brace_depth = 0
        in_str = 0
        stmt = ""
        forbidden_addr_re = "(ecspi@0*2008000|gpmi(-nand)?@0*112000|usdhc@0*2198000|ocotp@0*21bc000)"
      }
      function handle_stmt(s, node, depth,    st) {
        gsub(/^[[:space:]]+|[[:space:]]+$/, "", s)
        if (s == "") return
        # Reject any full-path / unit-address node targeting internal flash/eMMC/eFuse controllers
        if (s ~ forbidden_addr_re) {
          printf "BAD:unit_addr:forbidden_unit_address_override_in_%s\n", FILENAME
        }
        if (node == "" || depth != 1) return
        if (s ~ /^\/delete-property\/[[:space:]]+status$/) {
          deleted_status[node] = 1
          delete last_status[node]
        } else if (match(s, /^status[[:space:]]*=[[:space:]]*"[^"]*"$/)) {
          st = s
          sub(/^status[[:space:]]*=[[:space:]]*"/, "", st)
          sub(/"$/, "", st)
          last_status[node] = st
          if (st != "disabled") {
            ever_non_disabled[node] = st
          }
        }
      }
      {
        line = $0
        # Strip C-style /* ... */ block comments across lines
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
        # Strip // line comments (outside string literals)
        sub(/\/\/.*/, "", out)

        # Scan full-path reference syntax &{/soc/...} or unit-address overrides on stripped line
        if (out ~ forbidden_addr_re) {
          printf "BAD:unit_addr:forbidden_unit_address_or_path_override\n"
        }

        # Character-level state machine for exact brace_depth, multiline &label, and statements
        n = length(out)
        for (i = 1; i <= n; i++) {
          ch = substr(out, i, 1)
          if (in_str) {
            stmt = stmt ch
            if (ch == "\\" && i < n) {
              i++
              stmt = stmt substr(out, i, 1)
            } else if (ch == "\"") {
              in_str = 0
            }
            continue
          }
          if (ch == "\"") {
            in_str = 1
            stmt = stmt ch
          } else if (ch == "{") {
            if (brace_depth == 0) {
              # Resolve node label from accumulated stmt (handles both single-line and multiline &ecspi1\n{)
              tmp = stmt
              gsub(/^[[:space:]]+|[[:space:]]+$/, "", tmp)
              if (tmp ~ /^&[A-Za-z0-9_]+$/) {
                cur_node = substr(tmp, 2)
              } else if (tmp ~ /^&\{/) {
                cur_node = ""
              } else {
                cur_node = ""
              }
            }
            stmt = ""
            brace_depth++
          } else if (ch == "}") {
            handle_stmt(stmt, cur_node, brace_depth)
            stmt = ""
            if (brace_depth > 0) brace_depth--
            if (brace_depth == 0) {
              cur_node = ""
            }
          } else if (ch == ";") {
            handle_stmt(stmt, cur_node, brace_depth)
            stmt = ""
          } else {
            stmt = stmt ch
          }
        }
        stmt = stmt " "
      }
      END {
        n_nodes = split("ecspi1 gpmi usdhc3 ocotp gpu_vg", nodes, " ")
        for (i = 1; i <= n_nodes; i++) {
          nd = nodes[i]
          if (nd in deleted_status) {
            printf "BAD:%s:status_deleted_via_delete_property\n", nd
          } else if (nd in ever_non_disabled) {
            printf "BAD:%s:enabled_as_%s\n", nd, ever_non_disabled[nd]
          } else if (last_status[nd] != "disabled") {
            printf "BAD:%s:missing_top_level_disabled_status\n", nd
          } else {
            printf "OK:%s\n", nd
          }
        }
      }
    ' "${DTS_FILES[@]}")"; then
      fail "DTS parser failed unexpectedly"
    else
      VERDICT_COUNT=0
      while IFS= read -r row; do
        [[ -z "${row}" ]] && continue
        case "${row}" in
          OK:*)
            node="${row#OK:}"
            pass "DTS &${node} explicitly status = \"disabled\" (top-level, never re-enabled/deleted)"
            VERDICT_COUNT=$((VERDICT_COUNT + 1))
            ;;
          BAD:unit_addr:*)
            fail "Zero-Brick DTS violation: forbidden unit-address/path override targeting internal flash/eMMC/eFuse (${DTS_FILE})"
            ;;
          BAD:*)
            rest="${row#BAD:}"
            node="${rest%%:*}"
            reason="${rest#*:}"
            fail "Zero-Brick DTS violation on &${node}: ${reason} (${DTS_FILE})"
            VERDICT_COUNT=$((VERDICT_COUNT + 1))
            ;;
        esac
      done <<< "${DTS_REPORT}"
      if [[ ${VERDICT_COUNT} -lt 5 ]]; then
        fail "DTS Zero-Brick check produced fewer than 5 node verdicts (${VERDICT_COUNT})"
      fi
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 2. Zero-Brick Kernel Config Locks (ALL 13 mandatory lock-offs in kernel.fragment)
# ---------------------------------------------------------------------------
echo "[2/7] Zero-Brick kernel.fragment locks (all 13 mandatory symbols)"
KFRAG="${ROOT_DIR}/board/mazda-gen1/kernel.fragment"
if [[ ! -f "${KFRAG}" ]]; then
  fail "Missing kernel fragment: ${KFRAG}"
else
  MANDATORY_KCONFIG_LOCKS=(
    CONFIG_IMX_THERMAL
    CONFIG_MTD
    CONFIG_MTD_BLOCK
    CONFIG_MTD_SPI_NOR
    CONFIG_MTD_RAW_NAND
    CONFIG_MTD_NAND_GPMI_NAND
    CONFIG_SPI_FSL_QUADSPI
    CONFIG_DRM_MSM
    CONFIG_RTC_NVMEM
    CONFIG_NVMEM
    CONFIG_NVMEM_IMX_OCOTP
    CONFIG_NVMEM_IMX_IIM
    CONFIG_NVMEM_SNVS_LPGPR
  )
  KFRAG_OK=0
  for sym in "${MANDATORY_KCONFIG_LOCKS[@]}"; do
    if grep -Eq "^# ${sym} is not set$" "${KFRAG}"; then
      KFRAG_OK=$((KFRAG_OK + 1))
    else
      fail "kernel.fragment missing required zero-brick lock: '# ${sym} is not set'"
    fi
  done
  if [[ ${KFRAG_OK} -eq ${#MANDATORY_KCONFIG_LOCKS[@]} ]]; then
    pass "All ${#MANDATORY_KCONFIG_LOCKS[@]} mandatory zero-brick Kconfig symbols explicitly '# ... is not set'"
  fi

  BAD_KCONFIG="$(grep -En '^(CONFIG_MTD(_[A-Z0-9_]+)?|CONFIG_NVMEM(_[A-Z0-9_]+)?|CONFIG_SPI_FSL_QUADSPI|CONFIG_DRM_MSM|CONFIG_RTC_NVMEM|CONFIG_IMX_THERMAL)=' "${KFRAG}" || true)"
  if [[ -n "${BAD_KCONFIG}" ]]; then
    while IFS= read -r badline; do
      fail "Forbidden internal-flash/fuse/transitive-NVMEM Kconfig enabled in kernel.fragment: ${badline}"
    done <<< "${BAD_KCONFIG}"
  else
    pass "Zero forbidden MTD/NVMEM/QuadSPI/DRM_MSM/RTC_NVMEM/IMX_THERMAL drivers enabled"
  fi
fi

# ---------------------------------------------------------------------------
# 3. GLSL ES 1.00 / Vivante GC2000 Static Hygiene
# ---------------------------------------------------------------------------
echo "[3/7] GLSL ES 1.00 / Vivante GC2000 shader hygiene"
SHADER_CANDIDATES=()
SHADER_SCAN_DIRS=("${ROOT_DIR}/crates")
[[ -d "${ROOT_DIR}/tools" ]] && SHADER_SCAN_DIRS+=("${ROOT_DIR}/tools")

RAW_SHADER_LIST="$(find "${SHADER_SCAN_DIRS[@]}" -type f \
  \( -name "*.rs" -o -name "*.glsl" -o -name "*.frag" -o -name "*.vert" \) \
  ! -path "*/tests/*" ! -name "tests.rs" | sort)"
if [[ -n "${RAW_SHADER_LIST}" ]]; then
  while IFS= read -r f; do
    [[ -z "${f}" ]] && continue
    if grep -qE 'gl_FragColor|gl_Position' "${f}"; then
      SHADER_CANDIDATES+=("${f}")
    fi
  done <<< "${RAW_SHADER_LIST}"
fi

if [[ ${#SHADER_CANDIDATES[@]} -eq 0 ]]; then
  fail "Fail-closed: 0 GLSL shader source files found under ${ROOT_DIR}/crates"
else
  GLSL_ISSUES=0
  GLSL_SHADERS_SCANNED=0
  for sf in "${SHADER_CANDIDATES[@]}"; do
    rel="${sf#"${ROOT_DIR}/"}"
    IS_RS=0
    [[ "${sf}" == *.rs ]] && IS_RS=1

    REPORT="$(awk -v is_rs="${IS_RS}" '
      BEGIN {
        # Rust lexer state (correctly tracks #[cfg(test)] scope AND arbitrary r(#*)"..."\1 raw strings!)
        in_rs_bc = 0
        test_attr_pending = 0
        in_test_block = 0
        test_brace_depth = 0
        in_raw = 0
        raw_hashes = 0
        in_norm_str = 0
        cur_str = ""
        cur_start_ln = 0
        shader_count = 0
      }

      function strip_glsl_comments(src,    out, i, n, ch, nxt, in_bc, in_lc) {
        out = ""
        n = length(src)
        in_bc = 0
        in_lc = 0
        for (i = 1; i <= n; i++) {
          ch = substr(src, i, 1)
          nxt = (i < n) ? substr(src, i + 1, 1) : ""
          if (in_bc) {
            if (ch == "*" && nxt == "/") {
              in_bc = 0
              i++
            } else if (ch == "\n") {
              out = out "\n"
            }
          } else if (in_lc) {
            if (ch == "\n") {
              in_lc = 0
              out = out "\n"
            }
          } else if (ch == "/" && nxt == "*") {
            in_bc = 1
            i++
          } else if (ch == "/" && nxt == "/") {
            in_lc = 1
            i++
          } else {
            out = out ch
          }
        }
        return out
      }

      function check_glsl_body(start_ln, raw_body,    clean, lines, n, i, l, ln, rest, m, args, a, b, num_re) {
        clean = strip_glsl_comments(raw_body)
        if (clean !~ /gl_FragColor|gl_Position/) {
          return
        }
        shader_count++
        if ((clean ~ /samplerExternalOES/) && (clean !~ /#extension[[:space:]]+GL_OES_EGL_image_external[[:space:]]*:[[:space:]]*(require|enable)/)) {
          printf "ERR:%d:samplerExternalOES used without #extension GL_OES_EGL_image_external\n", start_ln
        }
        num_re = "-?([0-9]+(\\.[0-9]*)?|\\.[0-9]+)"
        n = split(clean, lines, "\n")
        for (i = 1; i <= n; i++) {
          l = lines[i]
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
          rest = l
          while (match(rest, "smoothstep[[:space:]]*\\([[:space:]]*" num_re "[[:space:]]*,[[:space:]]*" num_re "[[:space:]]*,")) {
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
        if (is_rs == 0) {
          cur_str = cur_str $0 "\n"
          next
        }

        line = $0
        # Detect #[cfg(test)] outside strings/block comments (supports single-line #[cfg(test)] fn foo() {})
        if (!in_raw && !in_norm_str && !in_rs_bc && !in_test_block && match(line, /^[[:space:]]*#\[cfg\(test\)\]/)) {
          test_attr_pending = 1
          line = substr(line, RSTART + RLENGTH)
        }

        n = length(line)
        i = 1
        while (i <= n) {
          ch = substr(line, i, 1)
          nxt = (i < n) ? substr(line, i + 1, 1) : ""

          if (in_raw) {
            if (ch == "\"") {
              # Check if followed by exactly raw_hashes `#` characters
              ok_close = 1
              for (h = 1; h <= raw_hashes; h++) {
                if (i + h > n || substr(line, i + h, 1) != "#") {
                  ok_close = 0
                  break
                }
              }
              if (ok_close) {
                if (!in_test_block) {
                  check_glsl_body(cur_start_ln, cur_str)
                }
                cur_str = ""
                in_raw = 0
                i += 1 + raw_hashes
                continue
              }
            }
            cur_str = cur_str ch
            i++
            continue
          }

          if (in_norm_str) {
            if (ch == "\\" && i < n) {
              esc = substr(line, i + 1, 1)
              if (esc == "n") cur_str = cur_str "\n"
              else cur_str = cur_str esc
              i += 2
              continue
            }
            if (ch == "\"") {
              if (!in_test_block) {
                check_glsl_body(cur_start_ln, cur_str)
              }
              cur_str = ""
              in_norm_str = 0
              i++
              continue
            }
            cur_str = cur_str ch
            i++
            continue
          }

          if (in_rs_bc) {
            if (ch == "*" && nxt == "/") {
              in_rs_bc = 0
              i += 2
            } else {
              i++
            }
            continue
          }

          if (ch == "/" && nxt == "/") {
            break
          }
          if (ch == "/" && nxt == "*") {
            in_rs_bc = 1
            i += 2
            continue
          }

          # Track #[cfg(test)] scope braces accurately so scanning RESUMES after test block closes!
          if (test_attr_pending) {
            if (ch == "{") {
              test_attr_pending = 0
              in_test_block = 1
              test_brace_depth = 1
              i++
              continue
            } else if (ch == ";") {
              test_attr_pending = 0
              i++
              continue
            }
          } else if (in_test_block) {
            if (ch == "{") {
              test_brace_depth++
            } else if (ch == "}") {
              test_brace_depth--
              if (test_brace_depth <= 0) {
                in_test_block = 0
                test_brace_depth = 0
              }
            }
            # Still skip strings inside test blocks so braces inside test strings do not skew depth
            if (ch == "r") {
              prev_ch = (i > 1) ? substr(line, i - 1, 1) : ""
              if (prev_ch !~ /[A-Za-z0-9_]/) {
                j = i + 1
                while (j <= n && substr(line, j, 1) == "#") j++
                if (j <= n && substr(line, j, 1) == "\"") {
                  in_raw = 1
                  raw_hashes = j - (i + 1)
                  cur_str = ""
                  cur_start_ln = NR
                  i = j + 1
                  continue
                }
              }
            }
            if (ch == "\"") {
              in_norm_str = 1
              cur_str = ""
              cur_start_ln = NR
              i++
              continue
            }
            i++
            continue
          }

          # Outside test block: detect Rust raw string r(#*)" (including r"...", r#"..."#, r##"..."##)
          if (ch == "r") {
            prev_ch = (i > 1) ? substr(line, i - 1, 1) : ""
            if (prev_ch !~ /[A-Za-z0-9_]/) {
              j = i + 1
              while (j <= n && substr(line, j, 1) == "#") j++
              if (j <= n && substr(line, j, 1) == "\"") {
                in_raw = 1
                raw_hashes = j - (i + 1)
                cur_str = ""
                cur_start_ln = NR
                i = j + 1
                continue
              }
            }
          }

          if (ch == "\"") {
            in_norm_str = 1
            cur_str = ""
            cur_start_ln = NR
            i++
            continue
          }

          i++
        }

        if (in_raw) {
          cur_str = cur_str "\n"
        }
      }

      END {
        if (is_rs == 0 && length(cur_str) > 0) {
          check_glsl_body(1, cur_str)
        }
        printf "COUNT:%d\n", shader_count
      }
    ' "${sf}")"

    while IFS= read -r rline; do
      [[ -z "${rline}" ]] && continue
      case "${rline}" in
        COUNT:*)
          GLSL_SHADERS_SCANNED=$((GLSL_SHADERS_SCANNED + ${rline#COUNT:}))
          ;;
        ERR:*)
          fail "GLSL violation in ${rel}: ${rline#ERR:}"
          GLSL_ISSUES=$((GLSL_ISSUES + 1))
          ;;
      esac
    done <<< "${REPORT}"
  done

  if [[ ${GLSL_SHADERS_SCANNED} -eq 0 ]]; then
    fail "Fail-closed: 0 production GLSL shader bodies parsed across ${#SHADER_CANDIDATES[@]} candidate file(s)"
  elif [[ ${GLSL_ISSUES} -eq 0 ]]; then
    pass "All ${GLSL_SHADERS_SCANNED} production GLSL shader(s) across ${#SHADER_CANDIDATES[@]} file(s) obey GLSL ES 1.00 & GC2000 rules"
  fi
fi

# ---------------------------------------------------------------------------
# 4. Strict Zero Hardcoded /dev/dri/card0 & Zero Layer-2 /dev/mem
# ---------------------------------------------------------------------------
echo "[4/7] Strict DRM node discovery (zero /dev/dri/card0) & zero Layer-2 /dev/mem"
CARD0_HITS=0
DEVMEM_HITS=0
SRC_SCANNED=0

SCAN_DIRS=("${ROOT_DIR}/crates")
[[ -d "${ROOT_DIR}/tools" ]] && SCAN_DIRS+=("${ROOT_DIR}/tools")

SRC_LIST="$(find "${SCAN_DIRS[@]}" -type f \
  \( -name "*.rs" -o -name "*.c" -o -name "*.cpp" -o -name "*.h" \) \
  ! -path "*/tests/*" ! -name "tests.rs" | sort)"

if [[ -z "${SRC_LIST}" ]]; then
  fail "Fail-closed: 0 production source files found under ${ROOT_DIR}/crates"
else
  while IFS= read -r src; do
    [[ -z "${src}" ]] && continue
    SRC_SCANNED=$((SRC_SCANNED + 1))
    rel="${src#"${ROOT_DIR}/"}"
    IS_RS=0
    [[ "${src}" == *.rs ]] && IS_RS=1

    # Strip comments AND track #[cfg(test)] block depth cleanly (resumes after test block closes!)
    HITS="$(awk -v is_rs="${IS_RS}" '
      BEGIN {
        in_bc = 0
        test_attr_pending = 0
        in_test_block = 0
        test_brace_depth = 0
      }
      {
        line = $0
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

        if (is_rs == 1 && !in_test_block && match(out, /^[[:space:]]*#\[cfg\(test\)\]/)) {
          test_attr_pending = 1
          out = substr(out, RSTART + RLENGTH)
        }

        if (is_rs == 1 && (test_attr_pending || in_test_block)) {
          n = length(out)
          in_q = 0
          for (i = 1; i <= n; i++) {
            ch = substr(out, i, 1)
            if (in_q) {
              if (ch == "\\" && i < n) { i++; continue }
              if (ch == "\"") in_q = 0
              continue
            }
            if (ch == "\"") { in_q = 1; continue }
            if (test_attr_pending) {
              if (ch == "{") {
                test_attr_pending = 0
                in_test_block = 1
                test_brace_depth = 1
              } else if (ch == ";") {
                test_attr_pending = 0
              }
            } else if (in_test_block) {
              if (ch == "{") {
                test_brace_depth++
              } else if (ch == "}") {
                test_brace_depth--
                if (test_brace_depth <= 0) {
                  in_test_block = 0
                  test_brace_depth = 0
                }
              }
            }
          }
          next
        }

        if (out ~ /"\/dev\/dri\/card0"/) {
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
            fail "Forbidden hardcoded /dev/dri/card0 in ${rel}:${ln} — scan /dev/dri/card0..card7 for KMS connectors!"
            CARD0_HITS=$((CARD0_HITS + 1))
            ;;
          DEVMEM:*)
            rest="${hit#DEVMEM:}"
            ln="${rest%%:*}"
            # Only Layer-1 board HAL crates (greenlight-hal-*, excluding greenlight-hal-sim)
            # and Layer-0 carrier DDR3 kexec stager (greenlight-boot/src/platform.rs) may map /dev/mem
            case "${rel}" in
              crates/greenlight-hal-sim/*)
                fail "Forbidden /dev/mem direct access in Layer-2 simulator HAL ${rel}:${ln}"
                DEVMEM_HITS=$((DEVMEM_HITS + 1))
                ;;
              crates/greenlight-hal-*/*|crates/greenlight-boot/src/platform.rs)
                ;;
              *)
                fail "Forbidden /dev/mem direct access outside Layer-1 board HAL / Layer-0 boot stager in ${rel}:${ln}"
                DEVMEM_HITS=$((DEVMEM_HITS + 1))
                ;;
            esac
            ;;
        esac
      done <<< "${HITS}"
    fi
  done <<< "${SRC_LIST}"

  if [[ ${SRC_SCANNED} -eq 0 ]]; then
    fail "Fail-closed: 0 production source files scanned in [4/7]"
  else
    if [[ ${CARD0_HITS} -eq 0 ]]; then
      pass "Zero hardcoded /dev/dri/card0 call sites across ${SRC_SCANNED} production source file(s)"
    fi
    if [[ ${DEVMEM_HITS} -eq 0 ]]; then
      pass "Zero /dev/mem accesses in Layer-2 crates and tools"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 5. Strict 2-Layer Car HAL Boundary (No Layer-2 Crate Depends on Any Board HAL)
# ---------------------------------------------------------------------------
echo "[5/7] Strict 2-layer HAL boundary"
HAL_BOUNDARY_BAD=0
LAYER2_MANIFESTS_SCANNED=0

MANIFEST_LIST="$(find "${ROOT_DIR}/crates" -maxdepth 2 -name "Cargo.toml" | sort)"
if [[ -z "${MANIFEST_LIST}" ]]; then
  fail "Fail-closed: 0 crate Cargo.toml manifests found under ${ROOT_DIR}/crates"
else
  while IFS= read -r manifest; do
    [[ -z "${manifest}" ]] && continue
    rel="${manifest#"${ROOT_DIR}/"}"
    # Only greenlight-daemon (top-level binary) and Layer-1 board HAL crates (NOT greenlight-hal-sim!) are exempt
    case "${rel}" in
      crates/greenlight-daemon/Cargo.toml)
        continue
        ;;
      crates/greenlight-hal-sim/Cargo.toml)
        # Layer-2 simulator HAL MUST be checked!
        ;;
      crates/greenlight-hal-*/Cargo.toml)
        continue
        ;;
    esac

    LAYER2_MANIFESTS_SCANNED=$((LAYER2_MANIFESTS_SCANNED + 1))
    # Inspect BOTH [...] section headers AND key/value lines (blocks [dependencies.greenlight-hal-<board>]!)
    BAD_DEP="$(awk '
      BEGIN { in_dev_deps = 0 }
      {
        line = $0
        sub(/#.*/, "", line)
        if (line ~ /^[[:space:]]*\[/) {
          in_dev_deps = (line ~ /dev-dependencies/)
        }
        if (!in_dev_deps && match(line, /greenlight-hal-[A-Za-z0-9_-]+/)) {
          matched = substr(line, RSTART, RLENGTH)
          if (matched != "greenlight-hal-sim") {
            printf "%d:%s\n", NR, matched
          }
        }
      }
    ' "${manifest}")"

    if [[ -n "${BAD_DEP}" ]]; then
      while IFS= read -r bad_entry; do
        fail "Layer-2 crate ${rel} depends on board HAL (${bad_entry})"
        HAL_BOUNDARY_BAD=$((HAL_BOUNDARY_BAD + 1))
      done <<< "${BAD_DEP}"
    fi
  done <<< "${MANIFEST_LIST}"
fi

if [[ ${LAYER2_MANIFESTS_SCANNED} -eq 0 ]]; then
  fail "Fail-closed: 0 Layer-2 crate manifests scanned in [5/7]"
elif [[ ${HAL_BOUNDARY_BAD} -eq 0 ]]; then
  pass "All ${LAYER2_MANIFESTS_SCANNED} Layer-2 crate manifest(s) stay cleanly decoupled from board-specific HAL crates"
fi

# ---------------------------------------------------------------------------
# 6. Licensing & Clean-Room Hygiene (Zero Proprietary CarPlay / Firmware Blobs)
# ---------------------------------------------------------------------------
echo "[6/7] Licensing & clean-room hygiene"
PROP_HITS=0

BAD_FILES="$(find "${ROOT_DIR}" \
  \( -path "${ROOT_DIR}/.git" -o -path "${ROOT_DIR}/target" -o -path "*/target" \) -prune -o \
  \( \
    -iname "*catplay-eval*" \
    -o -iname "*vpu_fw_imx6*.bin" \
    -o -iname "*wl128*-fw*.bin" \
    -o -iname "*wl127*-fw*.bin" \
    -o -iname "*.fw" \
    -o -iname "libMFi*" \
  \) -print | sort)"

if [[ -n "${BAD_FILES}" ]]; then
  while IFS= read -r badpath; do
    [[ -z "${badpath}" ]] && continue
    rel="${badpath#"${ROOT_DIR}/"}"
    fail "Forbidden proprietary stack or firmware blob found in repository: ${rel}"
    PROP_HITS=$((PROP_HITS + 1))
  done <<< "${BAD_FILES}"
fi

# Scan root Cargo.toml, Cargo.lock (if present), AND every crates/*/Cargo.toml for unlicensed catplay / libMFi refs
LICENSE_MANIFESTS=("${ROOT_DIR}/Cargo.toml")
[[ -f "${ROOT_DIR}/Cargo.lock" ]] && LICENSE_MANIFESTS+=("${ROOT_DIR}/Cargo.lock")
while IFS= read -r cm; do
  [[ -n "${cm}" ]] && LICENSE_MANIFESTS+=("${cm}")
done <<< "${MANIFEST_LIST}"

for lm in "${LICENSE_MANIFESTS[@]}"; do
  rel="${lm#"${ROOT_DIR}/"}"
  BAD_REF="$(awk '
    {
      line = $0
      sub(/#.*/, "", line)
      if (tolower(line) ~ /(catplay|libmfi)/) {
        printf "%d:%s\n", NR, line
      }
    }
  ' "${lm}")"
  if [[ -n "${BAD_REF}" ]]; then
    while IFS= read -r ref_hit; do
      fail "Forbidden unlicensed CarPlay/MFi dependency reference in ${rel}:${ref_hit}"
      PROP_HITS=$((PROP_HITS + 1))
    done <<< "${BAD_REF}"
  fi
done

if [[ ${PROP_HITS} -eq 0 ]]; then
  pass "Zero vendored proprietary CarPlay stacks or NXP/TI firmware blobs across manifests & tree"
fi

# ---------------------------------------------------------------------------
# 7. Public-Repo Privacy Guard (Zero personal home paths, private lab hostnames/IPs)
# ---------------------------------------------------------------------------
echo "[7/7] Public-repo privacy guard (zero personal paths, private hostnames, or lab IPs)"
PRIVACY_HITS=0
PRIVACY_FILES_SCANNED=0

# Construct regexes without literal forbidden strings so this script itself is scanned with
# ZERO file exemptions!
PRIV_RE_MAC_HOME='(^|[^A-Za-z0-9_])/'Users'/[A-Za-z0-9._-]+'
PRIV_RE_HOME_ARPA='(^|[^A-Za-z0-9_-])([A-Za-z0-9._-]+[.]home[.]arpa|home[.]arpa)([^A-Za-z0-9_-]|$)'
PRIV_RE_LAB_IP='(^|[^0-9.])10[.]94[.]([0-9]{1,3}|[*])([.]([0-9]{1,3}|[*]))?([^0-9.]|$)'

PRIVACY_FILES=()
if command -v git >/dev/null 2>&1 && git -C "${ROOT_DIR}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  # Scan every tracked file AND every non-gitignored untracked file in the worktree.
  while IFS= read -r -d '' rel_path; do
    [[ -z "${rel_path}" ]] && continue
    full_path="${ROOT_DIR}/${rel_path}"
    if [[ -f "${full_path}" && ! -L "${full_path}" ]]; then
      PRIVACY_FILES+=("${full_path}")
    fi
  done < <(git -C "${ROOT_DIR}" ls-files -z --cached --others --exclude-standard)
else
  # Non-git fallback (used by synthetic --root fixture tests): scan all regular non-symlink files.
  while IFS= read -r -d '' full_path; do
    [[ -z "${full_path}" ]] && continue
    if [[ -f "${full_path}" && ! -L "${full_path}" ]]; then
      PRIVACY_FILES+=("${full_path}")
    fi
  done < <(find "${ROOT_DIR}" \
    \( -path "${ROOT_DIR}/.git" -o -path "${ROOT_DIR}/target" -o -path "*/target" \
       -o -path "${ROOT_DIR}/dist" -o -path "${ROOT_DIR}/build" \) -prune -o \
    -type f -print0)
fi

PRIVACY_FILES_SCANNED=${#PRIVACY_FILES[@]}
if [[ ${PRIVACY_FILES_SCANNED} -eq 0 ]]; then
  fail "Fail-closed: 0 repository files scanned in [7/7]"
else
  scan_privacy_batch() {
    local label="$1"
    local grep_flags="$2"
    local pattern="$3"
    shift 3
    local matches=""
    local rc=0
    matches="$(grep ${grep_flags} -- "${pattern}" "$@")" || rc=$?
    if [[ ${rc} -gt 1 ]]; then
      fail "Fail-closed: privacy guard grep failed (exit ${rc}) while scanning for ${label}"
      PRIVACY_HITS=$((PRIVACY_HITS + 1))
      return
    fi
    if [[ -n "${matches}" ]]; then
      while IFS= read -r mline; do
        [[ -z "${mline}" ]] && continue
        local rel_m="${mline#"${ROOT_DIR}/"}"
        local file_ln="${rel_m%%:*}"
        local rest="${rel_m#*:}"
        local ln="${rest%%:*}"
        fail "Public-repo privacy violation (${label}) in ${file_ln}:${ln}"
        PRIVACY_HITS=$((PRIVACY_HITS + 1))
      done <<< "${matches}"
    fi
  }

  BATCH_SIZE=200
  idx=0
  while [[ ${idx} -lt ${PRIVACY_FILES_SCANNED} ]]; do
    batch=("${PRIVACY_FILES[@]:idx:BATCH_SIZE}")
    scan_privacy_batch "personal macOS home path" "-IHnE" "${PRIV_RE_MAC_HOME}" "${batch[@]}"
    scan_privacy_batch "private local lab hostname" "-IHnEi" "${PRIV_RE_HOME_ARPA}" "${batch[@]}"
    scan_privacy_batch "hardcoded private lab subnet IP" "-IHnE" "${PRIV_RE_LAB_IP}" "${batch[@]}"
    idx=$((idx + BATCH_SIZE))
  done

  if [[ ${PRIVACY_HITS} -eq 0 ]]; then
    pass "Zero personal home paths, private lab hostnames, or hardcoded lab IPs across ${PRIVACY_FILES_SCANNED} file(s)"
  fi
fi

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
echo "-------------------------------------------------------------------"
if [[ ${FAILURES} -gt 0 ]]; then
  echo "SAFETY GATE FAILED: ${FAILURES} failure(s)." >&2
  exit 1
fi
echo "SAFETY GATE PASSED: 0 failures."
exit 0
