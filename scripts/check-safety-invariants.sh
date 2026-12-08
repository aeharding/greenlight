#!/usr/bin/env bash
# Greenlight OS — Fail-Closed Static Zero-Brick, GLSL ES 1.00, DRM & Licensing Safety Gate
#
# Enforces AGENTS.md non-negotiable invariants locally and in CI (<1 second).
#
# Usage:
#   ./scripts/check-safety-invariants.sh [--root <repo_dir>] [--strict] [--fastboot-emmc-boot1] [--zimage <path>] [--initrd <path>]
#
# Flags:
#   --root <dir>             Repository root to check (default: parent of scripts/)
#   --strict                 Accepted for compatibility (strict zero-/dev/dri/card0 enforcement is always on)
#   --fastboot-emmc-boot1    Opt-in Phase 2B Fast-Boot profile: verifies default SD-only &usdhc3 stays disabled
#                            AND audits opt-in imx6q-mazda-cmu-fastboot.dts + kernel-fastboot.fragment +
#                            kernel hard-RO block.c guard (0010) + head.S initrd reloc (0009) + permanent locks
#   --zimage <path>          Optional ARM zImage binary to inspect for double-compressed initramfs
#   --initrd <path>          Optional Split-TOOB external type=1 initrd (.cpio.zst/.cpio.gz) to validate

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ZIMAGE_PATH=""
INITRD_PATH=""
FASTBOOT_EMMC_BOOT1=0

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
    --zimage)
      if [[ $# -lt 2 || -z "${2:-}" ]]; then
        echo "Error: --zimage requires a non-empty file path" >&2
        exit 2
      fi
      ZIMAGE_PATH="$2"
      shift 2
      ;;
    --initrd)
      if [[ $# -lt 2 || -z "${2:-}" ]]; then
        echo "Error: --initrd requires a non-empty file path" >&2
        exit 2
      fi
      INITRD_PATH="$2"
      shift 2
      ;;
    --fastboot-emmc-boot1)
      FASTBOOT_EMMC_BOOT1=1
      shift
      ;;
    --strict)
      shift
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

PROFILE_LABEL="sd-only"
[[ ${FASTBOOT_EMMC_BOOT1} -eq 1 ]] && PROFILE_LABEL="fastboot-emmc-boot1"
echo "=== Greenlight OS Safety Invariants Gate (root: ${ROOT_DIR}, profile: ${PROFILE_LABEL}) ==="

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
echo "[1/11] Zero-Brick DTS hardware locks (profile: ${PROFILE_LABEL})"
DTS_FILE="${ROOT_DIR}/board/mazda-gen1/imx6q-mazda-cmu.dts"
FASTBOOT_DTS_FILE="${ROOT_DIR}/board/mazda-gen1/imx6q-mazda-cmu-fastboot.dts"
if [[ ! -f "${DTS_FILE}" ]]; then
  fail "Missing DTS file: ${DTS_FILE}"
else
  # Scan primary SD-only DTS + any sibling *.dts / *.dtsi under board/mazda-gen1/,
  # isolating the explicitly named opt-in Phase 2B imx6q-mazda-cmu-fastboot.dts
  # so default SD-only files ALWAYS strictly forbid &usdhc3 while the opt-in file
  # is audited separately for permanent locks + mandatory mazda,boot1-only-rw guard!
  DEFAULT_DTS_FILES=()
  while IFS= read -r dtsf; do
    [[ -z "${dtsf}" ]] && continue
    if [[ "${dtsf}" == "${FASTBOOT_DTS_FILE}" ]]; then
      continue
    fi
    DEFAULT_DTS_FILES+=("${dtsf}")
  done < <(find "${ROOT_DIR}/board/mazda-gen1" -maxdepth 2 -type f \( -name "*.dts" -o -name "*.dtsi" \) | sort)
  if [[ ${#DEFAULT_DTS_FILES[@]} -eq 0 ]]; then
    fail "No default SD-only DTS files found under ${ROOT_DIR}/board/mazda-gen1"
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
    ' "${DEFAULT_DTS_FILES[@]}")"; then
      fail "DTS parser failed unexpectedly"
    else
      VERDICT_COUNT=0
      while IFS= read -r row; do
        [[ -z "${row}" ]] && continue
        case "${row}" in
          OK:*)
            node="${row#OK:}"
            pass "Default SD-only DTS &${node} explicitly status = \"disabled\" (top-level, never re-enabled/deleted)"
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

  # Opt-in Phase 2B Fast-Boot DTS & kernel hard-RO guard verification (#52):
  # - Always audit imx6q-mazda-cmu-fastboot.dts when present so permanent locks
  #   (ecspi1, gpmi, ocotp, gpu_vg) and mazda,boot1-only-rw can never regress.
  # - Under --fastboot-emmc-boot1, fail closed if fastboot DTS or patches 0009/0010 are absent.
  if [[ ${FASTBOOT_EMMC_BOOT1} -eq 1 && ! -f "${FASTBOOT_DTS_FILE}" ]]; then
    fail "Missing opt-in Phase 2B Fast-Boot DTS: ${FASTBOOT_DTS_FILE}"
  elif [[ -f "${FASTBOOT_DTS_FILE}" ]]; then
    FB_DTS_REPORT=""
    if ! FB_DTS_REPORT="$(awk '
      BEGIN {
        in_block_comment = 0
        cur_node = ""
        cur_subnode = ""
        brace_depth = 0
        in_str = 0
        stmt = ""
        has_include_base = 0
        usdhc3_boot1_guard = 0
        usdhc3_boot1_deleted = 0
        usdhc3_no_18v = 0
        usdhc3_no_18v_deleted = 0
        alias_mmc0_usdhc3 = 0
        alias_mmc2_deleted = 0
        forbidden_addr_re = "(ecspi@0*2008000|gpmi(-nand)?@0*112000|usdhc@0*2198000|ocotp@0*21bc000)"
      }
      function handle_stmt(s, node, subnode, depth,    st) {
        gsub(/^[[:space:]]+|[[:space:]]+$/, "", s)
        if (s == "") return
        if (s ~ forbidden_addr_re) {
          printf "BAD:unit_addr:forbidden_unit_address_override_in_%s\n", FILENAME
        }
        if (node == "/" && subnode == "aliases" && depth == 2) {
          if (s ~ /^mmc0[[:space:]]*=[[:space:]]*&usdhc3$/) {
            alias_mmc0_usdhc3 = 1
          } else if (s ~ /^\/delete-property\/[[:space:]]+mmc0$/ || s ~ /^mmc0[[:space:]]*=/) {
            alias_mmc0_usdhc3 = 0
          } else if (s ~ /^\/delete-property\/[[:space:]]+mmc2$/) {
            alias_mmc2_deleted = 1
          } else if (s ~ /^mmc2[[:space:]]*=/) {
            alias_mmc2_deleted = 0
          }
          return
        }
        if (node == "" || depth != 1) return
        if (s ~ /^\/delete-property\/[[:space:]]+status$/) {
          deleted_status[node] = 1
          delete last_status[node]
        } else if (node == "usdhc3" && s ~ /^\/delete-property\/[[:space:]]+mazda,boot1-only-rw$/) {
          usdhc3_boot1_deleted = 1
          usdhc3_boot1_guard = 0
        } else if (node == "usdhc3" && s == "mazda,boot1-only-rw") {
          usdhc3_boot1_guard = 1
        } else if (node == "usdhc3" && s ~ /^\/delete-property\/[[:space:]]+no-1-8-v$/) {
          usdhc3_no_18v_deleted = 1
          usdhc3_no_18v = 0
        } else if (node == "usdhc3" && s == "no-1-8-v") {
          usdhc3_no_18v = 1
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
        if (line ~ /^[[:space:]]*#include[[:space:]]+"imx6q-mazda-cmu\.dts"[[:space:]]*$/) {
          has_include_base = 1
          next
        }
        if (line ~ /^[[:space:]]*#/) {
          next
        }
        out = ""
        while (length(line) > 0) {
          if (in_block_comment) {
            idx = index(line, "*/")
            if (idx == 0) { line = "" } else { line = substr(line, idx + 2); in_block_comment = 0 }
          } else {
            idx = index(line, "/*")
            if (idx == 0) { out = out line; line = "" } else { out = out substr(line, 1, idx - 1); line = substr(line, idx + 2); in_block_comment = 1 }
          }
        }
        sub(/\/\/.*/, "", out)
        if (out ~ forbidden_addr_re) {
          printf "BAD:unit_addr:forbidden_unit_address_or_path_override\n"
        }
        n = length(out)
        for (i = 1; i <= n; i++) {
          ch = substr(out, i, 1)
          if (in_str) {
            stmt = stmt ch
            if (ch == "\\" && i < n) { i++; stmt = stmt substr(out, i, 1) } else if (ch == "\"") { in_str = 0 }
            continue
          }
          if (ch == "\"") { in_str = 1; stmt = stmt ch }
          else if (ch == "{") {
            tmp = stmt
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", tmp)
            if (brace_depth == 0) {
              if (tmp ~ /^&[A-Za-z0-9_]+$/) { cur_node = substr(tmp, 2) }
              else if (tmp == "/") { cur_node = "/" }
              else { cur_node = "" }
              cur_subnode = ""
            } else if (brace_depth == 1 && cur_node == "/") {
              cur_subnode = tmp
            }
            stmt = ""
            brace_depth++
          } else if (ch == "}") {
            handle_stmt(stmt, cur_node, cur_subnode, brace_depth)
            stmt = ""
            if (brace_depth > 0) brace_depth--
            if (brace_depth == 1) cur_subnode = ""
            if (brace_depth == 0) { cur_node = ""; cur_subnode = "" }
          } else if (ch == ";") {
            handle_stmt(stmt, cur_node, cur_subnode, brace_depth)
            stmt = ""
          } else {
            stmt = stmt ch
          }
        }
        stmt = stmt " "
      }
      END {
        if (!has_include_base) {
          printf "BAD:include:missing_base_imx6q_mazda_cmu_dts_include\n"
        }
        n_nodes = split("ecspi1 gpmi ocotp gpu_vg", nodes, " ")
        for (i = 1; i <= n_nodes; i++) {
          nd = nodes[i]
          if (nd in deleted_status) {
            printf "BAD:%s:status_deleted_via_delete_property\n", nd
          } else if (nd in ever_non_disabled) {
            printf "BAD:%s:enabled_as_%s\n", nd, ever_non_disabled[nd]
          } else if (last_status[nd] != "disabled") {
            printf "BAD:%s:missing_top_level_disabled_status\n", nd
          } else {
            printf "OK_PERM:%s\n", nd
          }
        }
        if ("usdhc3" in deleted_status) {
          printf "BAD:usdhc3:status_deleted_via_delete_property\n"
        } else if (last_status["usdhc3"] == "okay") {
          if (usdhc3_boot1_deleted || !usdhc3_boot1_guard) {
            printf "BAD:usdhc3:enabled_without_mazda_boot1_only_rw_guard\n"
          } else if (usdhc3_no_18v_deleted || !usdhc3_no_18v) {
            printf "BAD:usdhc3:enabled_without_no_1_8_v_3v3_rail_guard\n"
          } else if (!alias_mmc0_usdhc3 || !alias_mmc2_deleted) {
            printf "BAD:usdhc3:missing_aliases_mmc0_usdhc3_or_delete_mmc2\n"
          } else {
            printf "OK_USDHC3:guarded\n"
          }
        } else {
          printf "BAD:usdhc3:expected_status_okay_in_fastboot_dts\n"
        }
      }
    ' "${FASTBOOT_DTS_FILE}")"; then
      fail "Fast-Boot DTS parser failed unexpectedly"
    else
      FB_PERM_OK=0
      FB_USDHC3_OK=0
      while IFS= read -r row; do
        [[ -z "${row}" ]] && continue
        case "${row}" in
          OK_PERM:*)
            FB_PERM_OK=$((FB_PERM_OK + 1))
            ;;
          OK_USDHC3:guarded)
            FB_USDHC3_OK=1
            ;;
          BAD:unit_addr:*)
            fail "Zero-Brick Fast-Boot DTS violation: forbidden unit-address/path override (${FASTBOOT_DTS_FILE})"
            ;;
          BAD:*)
            rest="${row#BAD:}"
            node="${rest%%:*}"
            reason="${rest#*:}"
            fail "Zero-Brick Fast-Boot DTS violation on ${node}: ${reason} (${FASTBOOT_DTS_FILE})"
            ;;
        esac
      done <<< "${FB_DTS_REPORT}"
      if [[ ${FB_PERM_OK} -eq 4 && ${FB_USDHC3_OK} -eq 1 ]]; then
        pass "Opt-in Fast-Boot DTS keeps ecspi1/gpmi/ocotp/gpu_vg disabled and gates &usdhc3 with mazda,boot1-only-rw + no-1-8-v + aliases mmc0=&usdhc3"
      else
        fail "Opt-in Fast-Boot DTS incomplete verdict (perm=${FB_PERM_OK}/4, usdhc3_guarded=${FB_USDHC3_OK})"
      fi
    fi

    # Audit the 3-layer kernel hard-RO block.c guard + mmc.c kexec CMD0 idle patch (0010) + head.S reloc (0009)
    P_RELOC="${ROOT_DIR}/board/mazda-gen1/patches/0009-arm-compressed-reloc-ibc-initrd-0x1c000000.patch"
    P_HARDRO="${ROOT_DIR}/board/mazda-gen1/patches/0010-mmc-block-mazda-boot1-only-rw.patch"
    if [[ ! -f "${P_HARDRO}" ]]; then
      fail "Missing mandatory Phase 2B kernel hard-RO eMMC guard patch: ${P_HARDRO}"
    else
      HARDRO_OK=1
      for pat_spec in \
        '^\+.*of_machine_is_compatible\("mazda,cmu-gen1"\)|mazda,cmu-gen1 machine gate' \
        '^\+.*of_property_read_bool\(.*"mazda,boot1-only-rw"\)|mazda,boot1-only-rw DT property gate' \
        '^\+.*EXT_CSD_PART_CONFIG_ACC_BOOT0 \+ 1|boot1 partition selector' \
        '^\+#define MAZDA_BOOT1_MIN_SECTORS|dynamic >= 512 KiB boot1 floor' \
        '^\+.*md->read_only = 1;|un-bypassable md->read_only = 1 lock' \
        '^\+.*\.set_read_only[[:space:]]*=[[:space:]]*mmc_blk_set_read_only|BLKROSET rejection hook' \
        '^\+.*skipping RPMB partition|RPMB allocation skip' \
        '^\+.*refusing write/erase op|mmc_blk_mq_issue_rq write/discard/erase rejection' \
        '^\+.*rq_data_dir\(req\) == WRITE|mmc_blk_rw_rq_prep write rejection' \
        '^\+.*mmc_blk_part_switch\(card, md->part_type\)|mmc_blk_shutdown PARTITION_ACCESS=0 restore' \
        '^\+#include <linux/kexec\.h>|mmc.c kexec_in_progress header' \
        '^\+.*kexec_in_progress|mmc_shutdown warm kexec_in_progress gate' \
        '^\+.*_mmc_flush_cache\(host\)|mmc_shutdown kexec cache flush' \
        '^\+.*mmc_deselect_cards\(host\)|mmc_shutdown kexec card deselect' \
        '^\+.*mmc_go_idle\(host\)|mmc_shutdown kexec CMD0 GO_IDLE_STATE'; do
        pat="${pat_spec%%|*}"
        desc="${pat_spec#*|}"
        if ! grep -Eq "${pat}" "${P_HARDRO}"; then
          fail "Fast-Boot hard-RO patch 0010 missing required added-line guard (${desc}): ${P_HARDRO}"
          HARDRO_OK=0
        fi
      done
      # Ensure power_ro_lock_store, MMC_IOC_CMD, and MMC_IOC_MULTI_CMD paths return -EPERM in added lines
      if [[ "$(grep -cE '^\+.*return -EPERM;' "${P_HARDRO}" || true)" -lt 3 ]]; then
        fail "Fast-Boot hard-RO patch 0010 must return -EPERM in power_ro_lock_store, MMC_IOC_CMD, and MMC_IOC_MULTI_CMD"
        HARDRO_OK=0
      fi
      if [[ "$(grep -cE '^\+.*-EROFS;' "${P_HARDRO}" || true)" -lt 3 ]]; then
        fail "Fast-Boot hard-RO patch 0010 must return -EROFS in force_ro_store, mmc_blk_set_read_only, and mmc_blk_rw_rq_prep"
        HARDRO_OK=0
      fi
      if [[ ${HARDRO_OK} -eq 1 ]]; then
        pass "Kernel hard-RO + kexec idle patch 0010 verified (mazda,cmu-gen1 + boot1-only-rw, force_ro/BLKROSET/-EROFS, RPMB skip, MMC_IOC_*/-EPERM, rq_prep/mq_issue write reject, shutdown part_switch + mmc_go_idle)"
      fi
    fi

    if [[ ${FASTBOOT_EMMC_BOOT1} -eq 1 ]]; then
      if [[ ! -f "${P_RELOC}" ]]; then
        fail "Missing mandatory Phase 2B head.S initrd relocation patch: ${P_RELOC}"
      elif grep -Eq '^\+#ifdef CONFIG_ARM_ATAG_DTB_COMPAT' "${P_RELOC}" \
        && grep -Eq '^\+.*0x10800000' "${P_RELOC}" \
        && grep -Eq '^\+.*0x1C000000' "${P_RELOC}" \
        && grep -Eq '^\+.*0x54420005' "${P_RELOC}"; then
        pass "Split-TOOB head.S initrd relocation patch 0009 verified (0x10800000 -> 0x1C000000 under CONFIG_ARM_ATAG_DTB_COMPAT)"
      else
        fail "Split-TOOB head.S patch 0009 missing required ATAG_INITRD2 0x10800000 -> 0x1C000000 relocation markers"
      fi
    fi
  fi

  # Audit PID-1 Stock-3.0.35 flash-helper (when present, or mandatory under --fastboot-emmc-boot1):
  # MUST NEVER touch SPI-NOR (spidev0.0 / ecspi1 / mtd*); only VIP MCU spidev1.0 (ecspi2) is allowed!
  PID1_HELPER="${ROOT_DIR}/tools/option-a2-ffx00/src/pid1_helper.rs"
  if [[ ${FASTBOOT_EMMC_BOOT1} -eq 1 && ! -f "${PID1_HELPER}" ]]; then
    fail "Missing mandatory Phase 2B PID-1 flash-helper: ${PID1_HELPER}"
  elif [[ -f "${PID1_HELPER}" ]]; then
    PID1_BAD="$(awk '
      BEGIN {
        in_bc = 0
        test_attr_pending = 0
        in_test_block = 0
        test_brace_depth = 0
      }
      {
        line = $0
        out = ""
        while (length(line) > 0) {
          if (in_bc) {
            idx = index(line, "*/")
            if (idx == 0) { line = "" } else { line = substr(line, idx + 2); in_bc = 0 }
          } else {
            idx_lc = index(line, "//")
            idx_bc = index(line, "/*")
            if (idx_lc > 0 && (idx_bc == 0 || idx_lc < idx_bc)) {
              out = out substr(line, 1, idx_lc - 1)
              line = ""
            } else if (idx_bc > 0) {
              out = out substr(line, 1, idx_bc - 1)
              line = substr(line, idx_bc + 2)
              in_bc = 1
            } else {
              out = out line
              line = ""
            }
          }
        }
        if (!in_test_block && match(out, /^[[:space:]]*#\[cfg\(test\)\]/)) {
          test_attr_pending = 1
          out = substr(out, RSTART + RLENGTH)
        }
        if (test_attr_pending || in_test_block) {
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
              if (ch == "{") { test_attr_pending = 0; in_test_block = 1; test_brace_depth = 1 }
              else if (ch == ";") { test_attr_pending = 0 }
            } else if (in_test_block) {
              if (ch == "{") { test_brace_depth++ }
              else if (ch == "}") { test_brace_depth--; if (test_brace_depth <= 0) { in_test_block = 0; test_brace_depth = 0 } }
            }
          }
          next
        }
        low = tolower(out)
        if (low ~ /(spidev0(\.[0-9]+)?|ecspi1|\/dev\/mtd|\/sys\/class\/mtd|(^|[^a-z0-9_])mtd([0-9]+|block)?([^a-z0-9_]|$))/) {
          printf "%d:%s\n", NR, out
        }
      }
    ' "${PID1_HELPER}")"
    if [[ -n "${PID1_BAD}" ]]; then
      while IFS= read -r bad_pid1; do
        [[ -z "${bad_pid1}" ]] && continue
        fail "Zero-Brick violation in tools/option-a2-ffx00/src/pid1_helper.rs:${bad_pid1%%:*} — forbidden SPI-NOR/MTD reference (only VIP /dev/spidev1.0 allowed!)"
      done <<< "${PID1_BAD}"
    else
      pass "PID-1 flash-helper (pid1_helper.rs) references zero SPI-NOR spidev0.0 / ecspi1 / mtd paths (VIP spidev1.0 only)"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 2. Zero-Brick Kernel Config Locks (ALL 13 mandatory lock-offs in kernel.fragment)
# ---------------------------------------------------------------------------
echo "[2/11] Zero-Brick kernel.fragment locks (all 13 mandatory symbols)"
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

  if grep -Eq '^CONFIG_ARM_ATAG_DTB_COMPAT=' "${KFRAG}"; then
    fail "Default SD-only kernel.fragment MUST NOT enable CONFIG_ARM_ATAG_DTB_COMPAT (Phase 1 soft-kexec would ingest stale Stock 3.0.35 ATAGs!)"
  fi
fi

KFRAG_FB="${ROOT_DIR}/board/mazda-gen1/kernel-fastboot.fragment"
if [[ ${FASTBOOT_EMMC_BOOT1} -eq 1 && ! -f "${KFRAG_FB}" ]]; then
  fail "Missing opt-in Phase 2B Fast-Boot Kconfig fragment: ${KFRAG_FB}"
elif [[ -f "${KFRAG_FB}" ]]; then
  FB_KFRAG_OK=0
  for sym in "${MANDATORY_KCONFIG_LOCKS[@]}"; do
    if grep -Eq "^# ${sym} is not set$" "${KFRAG_FB}"; then
      FB_KFRAG_OK=$((FB_KFRAG_OK + 1))
    else
      fail "kernel-fastboot.fragment missing required zero-brick lock: '# ${sym} is not set'"
    fi
  done
  BAD_FB_KCONFIG="$(grep -En '^(CONFIG_MTD(_[A-Z0-9_]+)?|CONFIG_NVMEM(_[A-Z0-9_]+)?|CONFIG_SPI_FSL_QUADSPI|CONFIG_DRM_MSM|CONFIG_RTC_NVMEM|CONFIG_IMX_THERMAL)=' "${KFRAG_FB}" || true)"
  if [[ -n "${BAD_FB_KCONFIG}" ]]; then
    while IFS= read -r badline; do
      fail "Forbidden internal-flash/fuse/transitive-NVMEM Kconfig enabled in kernel-fastboot.fragment: ${badline}"
    done <<< "${BAD_FB_KCONFIG}"
  elif [[ ${FB_KFRAG_OK} -eq ${#MANDATORY_KCONFIG_LOCKS[@]} ]]; then
    pass "Opt-in kernel-fastboot.fragment preserves all ${#MANDATORY_KCONFIG_LOCKS[@]} zero-brick Kconfig locks"
  fi
  if [[ ${FASTBOOT_EMMC_BOOT1} -eq 1 ]]; then
    FB_CONTRACT_OK=1
    for req_line in \
      '^CONFIG_ARM_ATAG_DTB_COMPAT=y$' \
      '^CONFIG_ARM_ATAG_DTB_COMPAT_CMDLINE_EXTEND=y$' \
      '^# CONFIG_ARM_ATAG_DTB_COMPAT_CMDLINE_FROM_BOOTLOADER is not set$' \
      '^CONFIG_RD_ZSTD=y$' \
      '^CONFIG_INITRAMFS_SOURCE=""$'; do
      if ! grep -Eq "${req_line}" "${KFRAG_FB}"; then
        fail "kernel-fastboot.fragment missing required Split-TOOB setting matching '${req_line}'"
        FB_CONTRACT_OK=0
      fi
    done
    if grep -Eq '^CONFIG_ARM_ATAG_DTB_COMPAT_CMDLINE_FROM_BOOTLOADER=y' "${KFRAG_FB}"; then
      fail "kernel-fastboot.fragment MUST NOT enable CMDLINE_FROM_BOOTLOADER (would clobber DTB /chosen/bootargs!)"
      FB_CONTRACT_OK=0
    fi
    if [[ ${FB_CONTRACT_OK} -eq 1 ]]; then
      pass "Opt-in kernel-fastboot.fragment Split-TOOB contract verified (ATAG_DTB_COMPAT_CMDLINE_EXTEND + RD_ZSTD + external initrd)"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 3. GLSL ES 1.00 / Vivante GC2000 Static Hygiene
# ---------------------------------------------------------------------------
echo "[3/11] GLSL ES 1.00 / Vivante GC2000 shader hygiene"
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
# 4. Strict Zero Hardcoded /dev/dri/card0, Zero Layer-2 /dev/mem & Zero RFC 8032 Test Keys
# ---------------------------------------------------------------------------
echo "[4/11] Strict DRM node discovery (zero /dev/dri/card0), zero Layer-2 /dev/mem & zero RFC 8032 prod keys"
CARD0_HITS=0
DEVMEM_HITS=0
RFC8032_HITS=0
SRC_SCANNED=0

SCAN_DIRS=("${ROOT_DIR}/crates")
[[ -d "${ROOT_DIR}/tools" ]] && SCAN_DIRS+=("${ROOT_DIR}/tools")

SRC_LIST="$(find "${SCAN_DIRS[@]}" -type f \
  \( -name "*.rs" -o -name "*.c" -o -name "*.cpp" -o -name "*.h" \) \
  ! -path "*/tests/*" ! -name "tests.rs" ! -name "*_tests.rs" | sort)"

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
            idx_lc = index(line, "//")
            idx_bc = index(line, "/*")
            if (idx_lc > 0 && (idx_bc == 0 || idx_lc < idx_bc)) {
              out = out substr(line, 1, idx_lc - 1)
              line = ""
            } else if (idx_bc > 0) {
              out = out substr(line, 1, idx_bc - 1)
              line = substr(line, idx_bc + 2)
              in_bc = 1
            } else {
              out = out line
              line = ""
            }
          }
        }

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
        # Static ban on RFC 8032 §7.1 Test Vector #1..#3 hex seeds/pubkeys in production src/
        low = tolower(out)
        if (low ~ /(9d61b19deffd5a60|d75a980182b10ab7|4ccd089b28ff96da|3d4017c3e843895a|c5aa8df43f9f837b|fc51cd8e6218a1a3)/) {
          printf "RFC8032:%d:%s\n", NR, out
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
          RFC8032:*)
            rest="${hit#RFC8032:}"
            ln="${rest%%:*}"
            fail "Forbidden RFC 8032 TV#1..#3 public test seed/pubkey hex in production source ${rel}:${ln}!"
            RFC8032_HITS=$((RFC8032_HITS + 1))
            ;;
        esac
      done <<< "${HITS}"
    fi
  done <<< "${SRC_LIST}"

  if [[ ${SRC_SCANNED} -eq 0 ]]; then
    fail "Fail-closed: 0 production source files scanned in [4/11]"
  else
    if [[ ${CARD0_HITS} -eq 0 ]]; then
      pass "Zero hardcoded /dev/dri/card0 call sites across ${SRC_SCANNED} production source file(s)"
    fi
    if [[ ${DEVMEM_HITS} -eq 0 ]]; then
      pass "Zero /dev/mem accesses in Layer-2 crates and tools"
    fi
    if [[ ${RFC8032_HITS} -eq 0 ]]; then
      pass "Zero RFC 8032 TV#1..#3 hex seeds/pubkeys across ${SRC_SCANNED} production source file(s)"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 5. Strict 2-Layer Car HAL Boundary (No Layer-2 Crate Depends on Any Board HAL)
# ---------------------------------------------------------------------------
echo "[5/11] Strict 2-layer HAL boundary"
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
  fail "Fail-closed: 0 Layer-2 crate manifests scanned in [5/11]"
elif [[ ${HAL_BOUNDARY_BAD} -eq 0 ]]; then
  pass "All ${LAYER2_MANIFESTS_SCANNED} Layer-2 crate manifest(s) stay cleanly decoupled from board-specific HAL crates"
fi

# ---------------------------------------------------------------------------
# 6. Licensing & Clean-Room Hygiene (Zero Proprietary CarPlay / Firmware Blobs)
# ---------------------------------------------------------------------------
echo "[6/11] Licensing & clean-room hygiene"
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
echo "[7/11] Public-repo privacy guard (zero personal paths, private hostnames, or lab IPs)"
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
  fail "Fail-closed: 0 repository files scanned in [7/11]"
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
# 8. Target BusyBox / POSIX `sh -n` & GNU-Flag Lint (#44)
# ---------------------------------------------------------------------------
echo "[8/11] Target BusyBox POSIX sh -n & GNU-flag lint"
TARGET_SH_FILES=()
TARGET_SH_DIRS_PRESENT=0

if [[ -d "${ROOT_DIR}/board/mazda-gen1/init" ]]; then
  TARGET_SH_DIRS_PRESENT=$((TARGET_SH_DIRS_PRESENT + 1))
  while IFS= read -r f; do
    [[ -n "${f}" ]] && TARGET_SH_FILES+=("${f}")
  done < <(find "${ROOT_DIR}/board/mazda-gen1/init" -maxdepth 1 -type f | sort)
fi
for sh_dir in "scripts/carrier-hook" "scripts/early-boot" "scripts/bootstrap" "scripts/usb-key"; do
  if [[ -d "${ROOT_DIR}/${sh_dir}" ]]; then
    TARGET_SH_DIRS_PRESENT=$((TARGET_SH_DIRS_PRESENT + 1))
    while IFS= read -r f; do
      [[ -n "${f}" ]] && TARGET_SH_FILES+=("${f}")
    done < <(find "${ROOT_DIR}/${sh_dir}" -maxdepth 1 -type f -name "*.sh" | sort)
  fi
done

if [[ ${TARGET_SH_DIRS_PRESENT} -eq 0 ]]; then
  pass "No target POSIX init/hook directories present in synthetic root (skipped)"
elif [[ ${#TARGET_SH_FILES[@]} -eq 0 ]]; then
  fail "Fail-closed: target POSIX script directory present but 0 scripts found in [8/11]"
else
  SH_LINT_ISSUES=0
  SH_PARSER_LABEL="sh"
  if command -v busybox >/dev/null 2>&1 && busybox sh -c 'exit 0' >/dev/null 2>&1; then
    SH_PARSER_LABEL="busybox sh"
  fi

  for tsf in "${TARGET_SH_FILES[@]}"; do
    rel="${tsf#"${ROOT_DIR}/"}"
    first_line="$(head -n 1 "${tsf}" 2>/dev/null || true)"
    if [[ "${first_line}" != "#!/bin/sh" ]]; then
      fail "Target BusyBox script ${rel}:1 must start with '#!/bin/sh' (found: '${first_line}')"
      SH_LINT_ISSUES=$((SH_LINT_ISSUES + 1))
    fi

    if [[ "${SH_PARSER_LABEL}" == "busybox sh" ]]; then
      if ! busybox sh -n "${tsf}" 2>/dev/null; then
        fail "BusyBox ash syntax error (busybox sh -n) in ${rel}"
        SH_LINT_ISSUES=$((SH_LINT_ISSUES + 1))
      fi
    else
      if ! sh -n "${tsf}" 2>/dev/null; then
        fail "POSIX sh syntax error (sh -n) in ${rel}"
        SH_LINT_ISSUES=$((SH_LINT_ISSUES + 1))
      fi
    fi

    # Strip `#` comments and single/double-quoted literals (including multiline `awk '...'`)
    # so we inspect only real shell commands/tokens for Bashisms and GNU-only BusyBox traps.
    # Keep `no_comment` (for single-line quoted args like `date "+%s%N"`) separate from multiline `'...'`.
    SH_HITS="$(awk '
      BEGIN {
        sq = sprintf("%c", 39)
        in_sq = 0
        in_dq = 0
      }
      {
        line = $0
        n = length(line)
        code = ""
        no_comment = ""
        started_in_sq = in_sq
        for (i = 1; i <= n; i++) {
          ch = substr(line, i, 1)
          if (in_sq) {
            if (!started_in_sq) no_comment = no_comment ch
            if (ch == sq) {
              in_sq = 0
            }
            continue
          }
          if (in_dq) {
            no_comment = no_comment ch
            if (ch == "\\" && i < n) {
              i++
              no_comment = no_comment substr(line, i, 1)
              continue
            }
            if (ch == "\"") {
              in_dq = 0
            }
            continue
          }
          if (ch == "\\" && i < n) {
            nxt = substr(line, i + 1, 1)
            code = code ch nxt
            no_comment = no_comment ch nxt
            i++
            continue
          }
          if (ch == sq) {
            in_sq = 1
            code = code " "
            if (!started_in_sq) no_comment = no_comment ch
            continue
          }
          if (ch == "\"") {
            in_dq = 1
            code = code " "
            no_comment = no_comment ch
            continue
          }
          if (ch == "#") {
            prev = (i > 1) ? substr(line, i - 1, 1) : ""
            if (i == 1 || prev ~ /[[:space:];|&()]/) {
              break
            }
          }
          code = code ch
          no_comment = no_comment ch
        }

        if (code ~ /(^|[[:space:];|&()!])\[\[([[:space:]]|$)/) {
          printf "%d:Bashism [[ ... ]] (use POSIX [ ... ])\n", NR
        }
        if (code ~ /(^|[[:space:];|&()])(declare|typeset)[[:space:]]/) {
          printf "%d:Bashism declare/typeset unsupported in BusyBox ash\n", NR
        }
        if (code ~ /(^|[[:space:];|&()])function[[:space:]]+[A-Za-z_][A-Za-z0-9_]*/) {
          printf "%d:Bashism function keyword (use POSIX name() { ... })\n", NR
        }
        if (code ~ /<<</) {
          printf "%d:Bashism here-string <<< unsupported in BusyBox ash\n", NR
        }
        if (code ~ /(^|[^0-9])&>/) {
          printf "%d:Bashism &> redirection (use >file 2>&1)\n", NR
        }
        if (code ~ /(^|[[:space:];|&()\/])ps[[:space:]]+(aux|-ef|-eo)([[:space:]]|$)/) {
          printf "%d:BusyBox-incompatible GNU ps flag (use ps or ps w / /proc)\n", NR
        }
        if (no_comment ~ /(^|[[:space:];|&()\/])date[[:space:]]+[^;|&]*%N/) {
          printf "%d:BusyBox-incompatible GNU date %%N nanosecond specifier\n", NR
        }
        if (code ~ /(^|[[:space:];|&()\/])grep[[:space:]]+-[A-Za-z]*P([[:space:]]|$)/) {
          printf "%d:BusyBox-incompatible GNU grep -P (PCRE)\n", NR
        }
        if (code ~ /(^|[[:space:];|&()\/])sed[[:space:]]+-[A-Za-z]*r([[:space:]]|$)/) {
          printf "%d:GNU sed -r flag (use POSIX BRE or sed -E)\n", NR
        }
        if (code ~ /(^|[[:space:];|&()\/])find[[:space:]].*[[:space:]]-printf([[:space:]]|$)/) {
          printf "%d:BusyBox-incompatible GNU find -printf\n", NR
        }
        if (code ~ /(^|[[:space:];|&()\/])sort[[:space:]]+-[A-Za-z]*V([[:space:]]|$)/) {
          printf "%d:BusyBox-incompatible GNU sort -V\n", NR
        }
      }
    ' "${tsf}")"

    if [[ -n "${SH_HITS}" ]]; then
      while IFS= read -r hit; do
        [[ -z "${hit}" ]] && continue
        ln="${hit%%:*}"
        reason="${hit#*:}"
        fail "BusyBox/POSIX lint violation in ${rel}:${ln}: ${reason}"
        SH_LINT_ISSUES=$((SH_LINT_ISSUES + 1))
      done <<< "${SH_HITS}"
    fi
  done

  if [[ ${SH_LINT_ISSUES} -eq 0 ]]; then
    pass "All ${#TARGET_SH_FILES[@]} target POSIX script(s) pass ${SH_PARSER_LABEL} -n and BusyBox GNU-flag lint"
  fi
fi

# ---------------------------------------------------------------------------
# 9. GL_* / GREENLIGHT_* Producer<->Consumer Env Cross-Check (#44)
# ---------------------------------------------------------------------------
echo "[9/11] GL_* / GREENLIGHT_* producer<->consumer env cross-check"
INIT_DIR="${ROOT_DIR}/board/mazda-gen1/init"
if [[ ! -d "${INIT_DIR}" ]]; then
  pass "No board/mazda-gen1/init directory present in synthetic root (skipped)"
else
  INIT_SCRIPTS=()
  while IFS= read -r isf; do
    [[ -n "${isf}" ]] && INIT_SCRIPTS+=("${isf}")
  done < <(find "${INIT_DIR}" -maxdepth 1 -type f | sort)

  if [[ ${#INIT_SCRIPTS[@]} -eq 0 ]]; then
    fail "Fail-closed: board/mazda-gen1/init exists with 0 scripts in [9/11]"
  else
    ENV_ISSUES=0
    ENV_EXPORTS_CHECKED=0

    # Documented external receiver (`greenlight-carplay-rx`) ABI environment contract.
    EXTERNAL_RECEIVER_ENV_REGEX='^(GL_PRIMARY_INPUT|GL_IFACE|GL_SSID|GL_PASS|GL_DECODER|GL_OEM_ICON_DIR|GL_OEM_RETURN_TAKE_SCREEN|GL_CONTINUITY_SOCK|GL_HOMEKIT|GL_BSSID|GL_BT_CACHE|GL_CHANNEL|GL_GPS_MOCK|GL_VERBOSE)$'
    # Child-process env vars that MUST be exported (never left as bare shell-local assignments).
    CHILD_CONTRACT_ENV_REGEX='^(GL_PRIMARY_INPUT|GL_IFACE|GL_SSID|GL_PASS|GL_DECODER|GL_OEM_ICON_DIR|GL_OEM_RETURN_TAKE_SCREEN|GL_CONTINUITY_SOCK|GL_HOMEKIT|GL_BSSID|GL_BT_CACHE|GL_CHANNEL|GL_GPS_MOCK|GL_VPU_STREAM_SOCK|GL_VPU_VIDEO_SOCK|GL_COLLECTOR_HOST|GREENLIGHT_[A-Z0-9_]+)$'

    CONSUMER_SCAN_DIRS=()
    [[ -d "${ROOT_DIR}/crates" ]] && CONSUMER_SCAN_DIRS+=("${ROOT_DIR}/crates")
    [[ -d "${ROOT_DIR}/tools" ]] && CONSUMER_SCAN_DIRS+=("${ROOT_DIR}/tools")

    for isf in "${INIT_SCRIPTS[@]}"; do
      rel="${isf#"${ROOT_DIR}/"}"
      ENV_REPORT="$(awk -v child_re="${CHILD_CONTRACT_ENV_REGEX}" '
        BEGIN {
          sq = sprintf("%c", 39)
          sq_inline_re = "^" sq "[^" sq "]*" sq "[[:space:]]+[^#[:space:]]"
          bare_inline_re = "^[^\"" sq "[:space:]]+[[:space:]]+[^#[:space:]]"
        }
        {
          line = $0
          sub(/^[[:space:]]+/, "", line)
          if (line == "" || substr(line, 1, 1) == "#") next

          # Track explicit `export VAR` or `export VAR=...`
          if (line ~ /^export[[:space:]]+/) {
            rest = line
            sub(/^export[[:space:]]+/, "", rest)
            sub(/[[:space:]]+#.*/, "", rest)
            n = split(rest, toks, /[[:space:]]+/)
            for (i = 1; i <= n; i++) {
              tok = toks[i]
              if (tok ~ /^(GL_|GREENLIGHT_)[A-Z0-9_]+(=.*)?$/) {
                v = tok
                sub(/=.*/, "", v)
                exported[v] = 1
                if (!(v in export_ln)) export_ln[v] = NR
              }
            }
            next
          }

          # Detect standalone bare assignment `VAR=value` (ignoring inline `VAR=val cmd ...`)
          if (match(line, /^(GL_|GREENLIGHT_)[A-Z0-9_]+=/)) {
            v = substr(line, RSTART, RLENGTH - 1)
            rhs = substr(line, RSTART + RLENGTH)
            # Strip trailing comment and check whether a command token follows the assignment value
            # (inline `FOO=1 /usr/bin/bar` passes FOO to bar directly without needing export).
            inline_cmd = 0
            if (rhs ~ /^"[^"]*"[[:space:]]+[^#[:space:]]/ || rhs ~ sq_inline_re || rhs ~ bare_inline_re) {
              inline_cmd = 1
            }
            if (!inline_cmd && v ~ child_re) {
              if (!(v in bare_ln)) bare_ln[v] = NR
            }
          }
        }
        END {
          for (v in bare_ln) {
            if (!(v in exported)) {
              printf "UNEXPORTED:%d:%s\n", bare_ln[v], v
            }
          }
          for (v in export_ln) {
            printf "EXPORTED:%d:%s\n", export_ln[v], v
          }
        }
      ' "${isf}")"

      if [[ -n "${ENV_REPORT}" ]]; then
        while IFS= read -r erow; do
          [[ -z "${erow}" ]] && continue
          case "${erow}" in
            UNEXPORTED:*)
              rest="${erow#UNEXPORTED:}"
              ln="${rest%%:*}"
              var="${rest#*:}"
              fail "Unexported child env contract '${var}' in ${rel}:${ln} — must use 'export ${var}=...'"
              ENV_ISSUES=$((ENV_ISSUES + 1))
              ;;
            EXPORTED:*)
              rest="${erow#EXPORTED:}"
              ln="${rest%%:*}"
              var="${rest#*:}"
              ENV_EXPORTS_CHECKED=$((ENV_EXPORTS_CHECKED + 1))
              if [[ "${var}" =~ ${EXTERNAL_RECEIVER_ENV_REGEX} ]]; then
                continue
              fi
              CONSUMER_FOUND=0
              if [[ ${#CONSUMER_SCAN_DIRS[@]} -gt 0 ]] && grep -rqE "(^|[^A-Za-z0-9_])${var}([^A-Za-z0-9_]|$)" "${CONSUMER_SCAN_DIRS[@]}" 2>/dev/null; then
                CONSUMER_FOUND=1
              fi
              if [[ ${CONSUMER_FOUND} -eq 0 ]]; then
                fail "Orphaned/unknown exported env '${var}' in ${rel}:${ln} (no consumer in crates/, tools/, or receiver ABI allowlist)"
                ENV_ISSUES=$((ENV_ISSUES + 1))
              fi
              ;;
          esac
        done <<< "${ENV_REPORT}"
      fi
    done

    if [[ ${ENV_ISSUES} -eq 0 ]]; then
      pass "All ${ENV_EXPORTS_CHECKED} exported GL_*/GREENLIGHT_* contract(s) across ${#INIT_SCRIPTS[@]} init script(s) verified (0 unexported, 0 orphans)"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 10. No Double-Compressed zImage + Initramfs Check (#44)
# ---------------------------------------------------------------------------
echo "[10/11] No double-compressed zImage + initramfs check"
DBL_COMP_ISSUES=0
if [[ -f "${KFRAG}" ]]; then
  BAD_INITRAMFS_COMP="$(grep -En '^CONFIG_INITRAMFS_COMPRESSION_(GZIP|BZIP2|LZMA|XZ|LZO|LZ4|ZSTD)=y' "${KFRAG}" || true)"
  if [[ -n "${BAD_INITRAMFS_COMP}" ]]; then
    while IFS= read -r badline; do
      fail "Double-compressed initramfs config enabled in board/mazda-gen1/kernel.fragment: ${badline} (embed uncompressed .cpio into zImage!)"
      DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
    done <<< "${BAD_INITRAMFS_COMP}"
  fi
fi
if [[ -f "${KFRAG_FB}" ]]; then
  BAD_FB_INITRAMFS_COMP="$(grep -En '^CONFIG_INITRAMFS_COMPRESSION_(GZIP|BZIP2|LZMA|XZ|LZO|LZ4|ZSTD)=y' "${KFRAG_FB}" || true)"
  if [[ -n "${BAD_FB_INITRAMFS_COMP}" ]]; then
    while IFS= read -r badline; do
      fail "Double-compressed embedded initramfs enabled in board/mazda-gen1/kernel-fastboot.fragment: ${badline}"
      DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
    done <<< "${BAD_FB_INITRAMFS_COMP}"
  fi
fi

if [[ -n "${ZIMAGE_PATH}" ]]; then
  if [[ ! -f "${ZIMAGE_PATH}" || ! -s "${ZIMAGE_PATH}" ]]; then
    fail "Missing or empty --zimage binary: ${ZIMAGE_PATH}"
    DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
  elif ! command -v python3 >/dev/null 2>&1; then
    fail "python3 is required for --zimage binary double-compression inspection"
    DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
  else
    ZIMG_OUT=""
    ZIMG_RC=0
    ZIMG_OUT="$(python3 -B - "${ZIMAGE_PATH}" << 'PYEOF'
import lzma, struct, subprocess, sys, zlib

path = sys.argv[1]
data = open(path, "rb").read()

LZ4_LEGACY_MAGIC = b"\x02\x21\x4c\x18"
ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"
MAX_LZ4_LEGACY_BLOCK = 9 * 1024 * 1024

def lz4_decompress_block(src, max_out=None):
    out = bytearray()
    i = 0
    n = len(src)
    while i < n:
        token = src[i]
        i += 1
        lit_len = token >> 4
        if lit_len == 15:
            while True:
                if i >= n:
                    raise ValueError("truncated literal length")
                b = src[i]
                i += 1
                lit_len += b
                if b != 255:
                    break
        if i + lit_len > n:
            raise ValueError("truncated literals")
        out.extend(src[i : i + lit_len])
        i += lit_len
        if max_out is not None and len(out) >= max_out:
            return bytes(out[:max_out])
        if i == n:
            break
        if i + 2 > n:
            raise ValueError("truncated match offset")
        offset = src[i] | (src[i + 1] << 8)
        i += 2
        if offset == 0 or offset > len(out):
            raise ValueError("invalid match offset")
        match_len = (token & 0x0F) + 4
        if (token & 0x0F) == 15:
            while True:
                if i >= n:
                    raise ValueError("truncated match length")
                b = src[i]
                i += 1
                match_len += b
                if b != 255:
                    break
        start = len(out) - offset
        if offset >= match_len:
            out.extend(out[start : start + match_len])
        else:
            pattern = bytes(out[start:])
            reps, rem = divmod(match_len, len(pattern))
            out.extend(pattern * reps)
            if rem:
                out.extend(pattern[:rem])
        if max_out is not None and len(out) >= max_out:
            return bytes(out[:max_out])
    return bytes(out)

def decompress_lz4_legacy(blob, pos, max_out=None):
    if blob[pos : pos + 4] != LZ4_LEGACY_MAGIC:
        return None
    cur = pos + 4
    n = len(blob)
    out = bytearray()
    blocks = 0
    while cur + 4 <= n:
        # Stop cleanly if a concatenated legacy header or non-block trailer begins after >= 1 block
        if blocks > 0 and blob[cur : cur + 4] == LZ4_LEGACY_MAGIC:
            cur += 4
            continue
        blk_len = struct.unpack_from("<I", blob, cur)[0]
        if blk_len == 0 or blk_len > MAX_LZ4_LEGACY_BLOCK or cur + 4 + blk_len > n:
            break
        try:
            remaining = None if max_out is None else max(0, max_out - len(out))
            dec = lz4_decompress_block(blob[cur + 4 : cur + 4 + blk_len], max_out=remaining)
        except ValueError:
            break
        out.extend(dec)
        cur += 4 + blk_len
        blocks += 1
        if max_out is not None and len(out) >= max_out:
            return (bytes(out[:max_out]), cur)
    if blocks == 0:
        return None
    return (bytes(out), cur)

def try_decompress_piggy(blob):
    # Search for legacy LZ4 (CONFIG_KERNEL_LZ4=y), gzip, xz, or zstd piggy payloads inside ARM zImage.
    # Track each candidate's (kind, start_pos, end_pos, out), discard candidates strictly nested
    # inside an outer candidate's compressed byte span (e.g. gzip stored as literals inside LZ4!),
    # and pick the largest top-level payload so ARM stub literal-pool constants never spoof piggy.
    candidates = []
    def consider(kind, pos, end_pos, out):
        if out is not None and len(out) >= 64 and end_pos > pos:
            candidates.append((kind, pos, end_pos, out))

    idx = 0
    while True:
        pos = blob.find(LZ4_LEGACY_MAGIC, idx)
        if pos < 0:
            break
        res = decompress_lz4_legacy(blob, pos)
        if res is not None:
            consider("lz4", pos, res[1], res[0])
        idx = pos + 1

    idx = 0
    while True:
        pos = blob.find(b"\x1f\x8b\x08", idx)
        if pos < 0:
            break
        try:
            d = zlib.decompressobj(16 + zlib.MAX_WBITS)
            out = d.decompress(blob[pos:])
            end_pos = len(blob) - len(d.unused_data)
            consider("gzip", pos, end_pos, out)
        except Exception:
            pass
        idx = pos + 1

    idx = 0
    while True:
        pos = blob.find(b"\xfd7zXZ\x00", idx)
        if pos < 0:
            break
        try:
            dec = lzma.LZMADecompressor()
            out = dec.decompress(blob[pos:])
            end_pos = len(blob) - len(dec.unused_data)
            consider("xz", pos, end_pos, out)
        except Exception:
            pass
        idx = pos + 1

    idx = 0
    while True:
        pos = blob.find(ZSTD_MAGIC, idx)
        if pos < 0:
            break
        try:
            p = subprocess.run(["zstd", "-dc"], input=blob[pos:], capture_output=True, timeout=5)
            consider("zstd", pos, len(blob), p.stdout)
        except Exception:
            pass
        idx = pos + 1

    top_level = [
        c for c in candidates
        if not any(o[1] < c[1] < o[2] for o in candidates)
    ]
    if not top_level:
        return None
    kind, pos, _end, out = max(top_level, key=lambda c: len(c[3]))
    return (kind, pos, out)

piggy = try_decompress_piggy(data)
if piggy is None:
    print("ERR:no_recognized_compressed_piggy_payload")
    sys.exit(1)

kind, off, image = piggy

# Scan decompressed kernel Image for a nested compressed initramfs that decompresses to newc cpio (070701/070702)
def find_nested_cpio(img):
    # Check nested legacy LZ4
    idx = 0
    while True:
        pos = img.find(LZ4_LEGACY_MAGIC, idx)
        if pos < 0:
            break
        res = decompress_lz4_legacy(img, pos, max_out=64)
        if res is not None and (res[0].startswith(b"070701") or res[0].startswith(b"070702")):
            return ("lz4", pos)
        idx = pos + 1

    # Check nested gzip
    idx = 0
    while True:
        pos = img.find(b"\x1f\x8b\x08", idx)
        if pos < 0:
            break
        try:
            d = zlib.decompressobj(16 + zlib.MAX_WBITS)
            head = d.decompress(img[pos:pos + 262144], 64)
            if head.startswith(b"070701") or head.startswith(b"070702"):
                return ("gzip", pos)
        except Exception:
            pass
        idx = pos + 1

    # Check nested xz
    idx = 0
    while True:
        pos = img.find(b"\xfd7zXZ\x00", idx)
        if pos < 0:
            break
        try:
            dec = lzma.LZMADecompressor()
            head = dec.decompress(img[pos:pos + 262144], max_length=64)
            if head.startswith(b"070701") or head.startswith(b"070702"):
                return ("xz", pos)
        except Exception:
            pass
        idx = pos + 1

    # Check nested zstd (via zstd CLI if present)
    idx = 0
    while True:
        pos = img.find(ZSTD_MAGIC, idx)
        if pos < 0:
            break
        try:
            p = subprocess.run(["zstd", "-dc"], input=img[pos:pos + 262144], capture_output=True, timeout=2)
            if p.stdout.startswith(b"070701") or p.stdout.startswith(b"070702"):
                return ("zstd", pos)
        except Exception:
            pass
        idx = pos + 1

    return None

nested = find_nested_cpio(image)
if nested is not None:
    print(f"DOUBLE_COMPRESSED:piggy={kind}@{off},nested_initramfs={nested[0]}@{nested[1]}")
    sys.exit(2)

has_raw_cpio = (b"070701" in image) or (b"070702" in image)
print(f"OK:piggy={kind}@{off},image_bytes={len(image)},raw_cpio={has_raw_cpio}")
PYEOF
    )" || ZIMG_RC=$?
    if [[ ${ZIMG_RC} -ne 0 ]]; then
      fail "Double-compressed or invalid zImage (${ZIMAGE_PATH}): ${ZIMG_OUT}"
      DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
    else
      pass "zImage binary verified single-stage compressed (${ZIMG_OUT#OK:})"
    fi
  fi
fi

if [[ -n "${INITRD_PATH}" ]]; then
  if [[ ! -f "${INITRD_PATH}" || ! -s "${INITRD_PATH}" ]]; then
    fail "Missing or empty --initrd binary: ${INITRD_PATH}"
    DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
  elif ! command -v python3 >/dev/null 2>&1; then
    fail "python3 is required for --initrd Split-TOOB inspection"
    DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
  else
    IRD_OUT=""
    IRD_RC=0
    IRD_OUT="$(python3 -B - "${INITRD_PATH}" "${ZIMAGE_PATH}" << 'PYEOF'
import os, subprocess, sys, zlib

initrd_path = sys.argv[1]
zimg_path = sys.argv[2] if len(sys.argv) > 2 else ""
data = open(initrd_path, "rb").read()

HEX_BYTES = set(b"0123456789abcdefABCDEF")

def is_valid_newc_cpio(buf, off=0):
    if off + 110 > len(buf):
        return False
    magic = buf[off:off + 6]
    if magic not in (b"070701", b"070702"):
        return False
    return all(b in HEX_BYTES for b in buf[off + 6:off + 110])

def find_zstd_frame_end(blob, start=0):
    # RFC 8878 §3.1.1 standard Zstandard frame boundary parser (supports concatenated
    # [ZSTD initrd] + [0..3 NUL pad] + [raw 070701 Stock CPIO trailer] Split-TOOB blobs!).
    pos = start
    n = len(blob)
    if pos + 5 > n or blob[pos:pos + 4] != b"\x28\xb5\x2f\xfd":
        return None
    pos += 4
    fhd = blob[pos]
    pos += 1
    fcs_flag = (fhd >> 6) & 3
    single_seg = (fhd >> 5) & 1
    has_checksum = (fhd >> 2) & 1
    dict_flag = fhd & 3
    if not single_seg:
        pos += 1
    pos += (0, 1, 2, 4)[dict_flag]
    if fcs_flag == 0:
        pos += 1 if single_seg else 0
    else:
        pos += (0, 2, 4, 8)[fcs_flag]
    if pos > n:
        return None
    while True:
        if pos + 3 > n:
            return None
        bh = blob[pos] | (blob[pos + 1] << 8) | (blob[pos + 2] << 16)
        pos += 3
        last_block = bh & 1
        btype = (bh >> 1) & 3
        bsize = bh >> 3
        if btype == 3:
            return None
        pos += 1 if btype == 1 else bsize
        if pos > n:
            return None
        if last_block:
            break
    if has_checksum:
        pos += 4
        if pos > n:
            return None
    return pos

trailer_bytes = 0
if data.startswith(b"\x28\xb5\x2f\xfd"):
    kind = "zstd"
    zstd_end = 0
    while zstd_end < len(data) and data[zstd_end:zstd_end + 4] == b"\x28\xb5\x2f\xfd":
        nxt = find_zstd_frame_end(data, zstd_end)
        if nxt is None:
            print(f"ERR:malformed_zstd_frame_at_{zstd_end}")
            sys.exit(1)
        zstd_end = nxt
    try:
        p = subprocess.run(["zstd", "-dc"], input=data[:zstd_end], capture_output=True, timeout=30)
    except FileNotFoundError:
        print("ERR:zstd_cli_not_installed")
        sys.exit(1)
    if p.returncode != 0 or not p.stdout:
        print(f"ERR:zstd_decompress_failed_rc={p.returncode}")
        sys.exit(1)
    raw = p.stdout
    if zstd_end < len(data):
        # Verify Linux init/initramfs.c 4-byte NUL alignment + trailing uncompressed newc CPIO
        tail = zstd_end
        while tail < len(data) and data[tail] == 0:
            tail += 1
        if tail < len(data):
            if (tail & 3) != 0:
                print(f"ERR:unaligned_cpio_trailer_at_{tail}")
                sys.exit(2)
            if not is_valid_newc_cpio(data, tail):
                print(f"ERR:invalid_trailer_after_zstd_at_{tail}")
                sys.exit(2)
            trailer_bytes = len(data) - tail
            kind = "zstd+raw_cpio"
elif data.startswith(b"\x1f\x8b\x08"):
    kind = "gzip"
    try:
        d = zlib.decompressobj(16 + zlib.MAX_WBITS)
        raw = d.decompress(data)
        if d.unused_data:
            tail = len(data) - len(d.unused_data)
            while tail < len(data) and data[tail] == 0:
                tail += 1
            if tail < len(data):
                if (tail & 3) != 0 or not is_valid_newc_cpio(data, tail):
                    print(f"ERR:invalid_trailer_after_gzip_at_{tail}")
                    sys.exit(2)
                trailer_bytes = len(data) - tail
                kind = "gzip+raw_cpio"
    except Exception as exc:
        print(f"ERR:gzip_decompress_failed:{exc}")
        sys.exit(1)
elif is_valid_newc_cpio(data, 0):
    kind = "raw"
    raw = data
else:
    print("ERR:unrecognized_initrd_magic")
    sys.exit(1)

if not is_valid_newc_cpio(raw, 0):
    print(f"ERR:initrd_payload_not_newc_cpio(kind={kind})")
    sys.exit(2)

extra = ""
if trailer_bytes:
    extra += f",trailer_cpio_bytes={trailer_bytes}"
if zimg_path and os.path.isfile(zimg_path):
    total = os.path.getsize(zimg_path) + len(data)
    safe_cap = 36472 * 512  # 17.808 MiB safe IBC /dev/ffx00 cap (64-sector tail headroom)
    extra += f",split_total={total}/{safe_cap}"
    if total > safe_cap:
        print(f"ERR:split_toob_exceeds_safe_ibc_cap({total}>{safe_cap})")
        sys.exit(3)

print(f"OK:initrd={kind},comp_bytes={len(data)},raw_cpio_bytes={len(raw)}{extra}")
PYEOF
    )" || IRD_RC=$?
    if [[ ${IRD_RC} -ne 0 ]]; then
      fail "Invalid Split-TOOB --initrd (${INITRD_PATH}): ${IRD_OUT}"
      DBL_COMP_ISSUES=$((DBL_COMP_ISSUES + 1))
    else
      pass "Split-TOOB initrd verified (${IRD_OUT#OK:})"
    fi
  fi
fi

if [[ ${DBL_COMP_ISSUES} -eq 0 ]]; then
  pass "Zero double-compressed initramfs Kconfig locks across kernel fragments"
fi

# ---------------------------------------------------------------------------
# 11. Unreaped Command::spawn() Guard Across Production Rust Crates (#44)
# ---------------------------------------------------------------------------
echo "[11/11] Unreaped Command::spawn() guard across crates/"
SPAWN_ISSUES=0
SPAWN_FILES_CHECKED=0

RS_PROD_LIST="$(find "${ROOT_DIR}/crates" -type f -name "*.rs" \
  ! -path "*/tests/*" ! -name "tests.rs" ! -name "*_tests.rs" | sort)"

if [[ -z "${RS_PROD_LIST}" ]]; then
  fail "Fail-closed: 0 production .rs files found under ${ROOT_DIR}/crates in [11/11]"
else
  while IFS= read -r rsf; do
    [[ -z "${rsf}" ]] && continue
    rel="${rsf#"${ROOT_DIR}/"}"

    # Strip comments and #[cfg(test)] blocks; verify any file calling zero-arg `.spawn()` on a
    # `Command` neither discards the `Child` (`let _ = ...spawn()`) nor omits `.wait`/`.try_wait`.
    SPAWN_VERDICT="$(awk '
      BEGIN {
        in_bc = 0
        test_attr_pending = 0
        test_paren_depth = 0
        in_test_block = 0
        test_brace_depth = 0
        has_cmd = 0
        spawn_ln = 0
        discarded_ln = 0
        discard_stmt = 0
        has_reaper = 0
      }
      {
        line = $0
        out = ""
        while (length(line) > 0) {
          if (in_bc) {
            idx = index(line, "*/")
            if (idx == 0) { line = "" } else { line = substr(line, idx + 2); in_bc = 0 }
          } else {
            idx_lc = index(line, "//")
            idx_bc = index(line, "/*")
            if (idx_lc > 0 && (idx_bc == 0 || idx_lc < idx_bc)) {
              out = out substr(line, 1, idx_lc - 1)
              line = ""
            } else if (idx_bc > 0) {
              out = out substr(line, 1, idx_bc - 1)
              line = substr(line, idx_bc + 2)
              in_bc = 1
            } else {
              out = out line
              line = ""
            }
          }
        }

        if (!in_test_block && match(out, /^[[:space:]]*#\[cfg\(test\)\]/)) {
          test_attr_pending = 1
          test_paren_depth = 0
          out = substr(out, RSTART + RLENGTH)
        }

        if (test_attr_pending || in_test_block) {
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
              if (ch == "(" || ch == "[" || ch == "<") {
                test_paren_depth++
              } else if ((ch == ")" || ch == "]" || ch == ">") && test_paren_depth > 0) {
                test_paren_depth--
              } else if (ch == "{") {
                test_attr_pending = 0
                test_paren_depth = 0
                in_test_block = 1
                test_brace_depth = 1
              } else if (ch == ";" || (ch == "," && test_paren_depth == 0)) {
                test_attr_pending = 0
                test_paren_depth = 0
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

        if (out ~ /Command::new[[:space:]]*\(/) {
          has_cmd = 1
        }
        if (out ~ /(^|[^A-Za-z0-9_])let[[:space:]]+_[[:space:]]*=/) {
          discard_stmt = 1
        }
        if (out ~ /\.spawn[[:space:]]*\([[:space:]]*\)/) {
          if (spawn_ln == 0) spawn_ln = NR
          if (discard_stmt || out ~ /let[[:space:]]+_[[:space:]]*=.*\.spawn[[:space:]]*\([[:space:]]*\)/) {
            if (discarded_ln == 0) discarded_ln = NR
          }
        }
        if (discard_stmt && out ~ /;/) {
          discard_stmt = 0
        }
        if (out ~ /(\.wait[[:space:]]*\(|\.try_wait[[:space:]]*\(|\.wait_with_output[[:space:]]*\(|waitpid[[:space:]]*\()/) {
          has_reaper = 1
        }
      }
      END {
        if (has_cmd && spawn_ln > 0) {
          if (discarded_ln > 0) {
            printf "DISCARD:%d\n", discarded_ln
          } else if (!has_reaper) {
            printf "UNREAPED:%d\n", spawn_ln
          } else {
            printf "OK:%d\n", spawn_ln
          }
        }
      }
    ' "${rsf}")"

    case "${SPAWN_VERDICT}" in
      OK:*)
        SPAWN_FILES_CHECKED=$((SPAWN_FILES_CHECKED + 1))
        ;;
      DISCARD:*)
        ln="${SPAWN_VERDICT#DISCARD:}"
        fail "Discarded Command::spawn() Child handle in ${rel}:${ln} (causes zombie processes!)"
        SPAWN_ISSUES=$((SPAWN_ISSUES + 1))
        ;;
      UNREAPED:*)
        ln="${SPAWN_VERDICT#UNREAPED:}"
        fail "Unreaped Command::spawn() in ${rel}:${ln} (file has no .wait()/.try_wait()/.wait_with_output()/waitpid)"
        SPAWN_ISSUES=$((SPAWN_ISSUES + 1))
        ;;
    esac
  done <<< "${RS_PROD_LIST}"

  if [[ ${SPAWN_ISSUES} -eq 0 ]]; then
    pass "All ${SPAWN_FILES_CHECKED} production file(s) using Command::spawn() explicitly reap children (0 unreaped/discarded)"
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
