#!/usr/bin/env bash
# Greenlight OS — Optional DPS-150 ATOD Calibration & VIP Hard-Cut Bench Harness (Issue #4 / #31)
#
# Staged for bench validation AFTER the v1.0 offline gate (#30) completes.
# Strictly opt-in: live CMU actions require BOTH `--cmu-ip` (or `CMU_IP` env var) AND `--confirm-bench`.
# Never writes to internal flash/eMMC/NOR/NAND; read-only telemetry capture + offline math only.
#
# Usage:
#   ./scripts/bench-postdrive-atod.sh --mode dry-run [--out-dir <DIR>]
#   ./scripts/bench-postdrive-atod.sh --mode calibrate --sweep-csv <CSV> \
#       [--msg-id 0x0081] [--byte-offset 0] [--width u16le] [--max-residual-mv 50] [--out <JSON>]
#   ./scripts/bench-postdrive-atod.sh --mode hard-cut --analyze-times <T_ACC_OFF_S> <T_USB_DROP_S> <T_HARD_CUT_S>
#   CMU_IP=192.0.2.10 ./scripts/bench-postdrive-atod.sh --mode atod-sweep --confirm-bench [--out-dir <DIR>]
#   CMU_IP=192.0.2.10 ./scripts/bench-postdrive-atod.sh --mode hard-cut --confirm-bench [--out-dir <DIR>]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE=""
CMU_IP="${CMU_IP:-}"
CONFIRM_BENCH=0
OUT_DIR="${ROOT_DIR}/bench-postdrive-results"
SWEEP_CSV=""
MSG_ID="0x0081"
BYTE_OFFSET="0"
WIDTH="u16le"
MAX_RESIDUAL_MV="50"
OUT_JSON=""
ATOD_BIN="${ATOD_BIN:-}"
ANALYZE_TIMES=()
DRY_RUN_WORK_DIR=""

cleanup_dry_run() {
  if [[ -n "${DRY_RUN_WORK_DIR}" && -d "${DRY_RUN_WORK_DIR}" ]]; then
    rm -rf "${DRY_RUN_WORK_DIR}"
  fi
}
trap cleanup_dry_run EXIT

# Safety floor: NEVER step bench supply below 11.0 V (protects CMU regulators & vehicle battery margin)
MIN_SAFE_BENCH_MV=11000
MAX_PLAUSIBLE_MV=20000
DEFAULT_CALIBRATED_HOLD_S=90
REQUIRED_HARD_CUT_MARGIN_S=10

usage() {
  sed -n '2,18p' "$0"
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

resolve_atod_bin() {
  if [[ -n "${ATOD_BIN}" ]]; then
    [[ -x "${ATOD_BIN}" ]] || die "ATOD_BIN is not executable: ${ATOD_BIN}"
    printf '%s\n' "${ATOD_BIN}"
    return 0
  fi
  local target_dir="${CARGO_TARGET_DIR:-${ROOT_DIR}/target}"
  case "${target_dir}" in
    /*) ;;
    *) target_dir="${ROOT_DIR}/${target_dir}" ;;
  esac
  local cand
  for cand in \
    "${target_dir}/debug/greenlight-mazda-atod" \
    "${target_dir}/release/greenlight-mazda-atod"; do
    if [[ -x "${cand}" ]]; then
      printf '%s\n' "${cand}"
      return 0
    fi
  done
  if command -v greenlight-mazda-atod >/dev/null 2>&1; then
    command -v greenlight-mazda-atod
    return 0
  fi
  if command -v cargo >/dev/null 2>&1; then
    (cd "${ROOT_DIR}" && cargo build -q --locked -p greenlight-hal-mazda-gen1 --bin greenlight-mazda-atod) \
      || die "failed building greenlight-mazda-atod"
    printf '%s\n' "${target_dir}/debug/greenlight-mazda-atod"
    return 0
  fi
  die "greenlight-mazda-atod binary not found and cargo is unavailable (set ATOD_BIN=/path/to/greenlight-mazda-atod)"
}

validate_cmu_ip() {
  [[ -n "${CMU_IP}" ]] || die "CMU_IP env var or --cmu-ip <IP> is required for live bench mode (e.g. CMU_IP=192.0.2.10)"
  if [[ ! "${CMU_IP}" =~ ^[0-9A-Za-z.:-]+$ ]] || [[ "${CMU_IP}" == -* ]]; then
    die "invalid CMU_IP value: ${CMU_IP}"
  fi
}

# Parse CSV of `mv,raw_u16` (ignoring blank lines and `#` comments), derive two-point calibration
# from min/max voltage endpoints, and validate every intermediate point against --max-residual-mv.
run_calibrate_csv() {
  local csv_path="$1"
  local out_json="$2"
  [[ -f "${csv_path}" ]] || die "sweep CSV not found: ${csv_path}"

  local rows=()
  local line mv raw
  while IFS= read -r line || [[ -n "${line}" ]]; do
    line="${line%%#*}"
    line="$(printf '%s' "${line}" | tr -d '[:space:]')"
    [[ -z "${line}" ]] && continue
    [[ "${line}" == mv,* ]] && continue
    IFS=',' read -r mv raw <<< "${line}"
    if [[ ! "${mv}" =~ ^[0-9]+$ ]]; then
      die "invalid millivolt value '${mv}' in ${csv_path}"
    fi
    if [[ ! "${raw}" =~ ^(0[xX][0-9a-fA-F]+|[0-9]+)$ ]]; then
      die "invalid raw ADC value '${raw}' in ${csv_path}"
    fi
    if (( mv < MIN_SAFE_BENCH_MV || mv > MAX_PLAUSIBLE_MV )); then
      die "sweep point ${mv} mV outside safe bench window [${MIN_SAFE_BENCH_MV}, ${MAX_PLAUSIBLE_MV}] mV"
    fi
    rows+=("${mv},${raw}")
  done < "${csv_path}"

  if (( ${#rows[@]} < 2 )); then
    die "sweep CSV ${csv_path} requires at least 2 points (got ${#rows[@]})"
  fi

  local sorted_rows=()
  while IFS= read -r line; do
    [[ -n "${line}" ]] && sorted_rows+=("${line}")
  done < <(printf '%s\n' "${rows[@]}" | sort -t',' -k1,1n)

  local low_row="${sorted_rows[0]}"
  local high_row="${sorted_rows[${#sorted_rows[@]}-1]}"
  local mv_low raw_low mv_high raw_high
  IFS=',' read -r mv_low raw_low <<< "${low_row}"
  IFS=',' read -r mv_high raw_high <<< "${high_row}"

  local bin
  bin="$(resolve_atod_bin)"

  local cmd=(
    "${bin}" calibrate
    --msg-id "${MSG_ID}"
    --byte-offset "${BYTE_OFFSET}"
    --width "${WIDTH}"
    --raw-low "${raw_low}"
    --mv-low "${mv_low}"
    --raw-high "${raw_high}"
    --mv-high "${mv_high}"
    --min-valid-mv 5000
    --max-valid-mv "${MAX_PLAUSIBLE_MV}"
    --max-residual-mv "${MAX_RESIDUAL_MV}"
  )

  local idx mid_mv mid_raw
  if (( ${#sorted_rows[@]} > 2 )); then
    for (( idx = 1; idx < ${#sorted_rows[@]} - 1; idx++ )); do
      IFS=',' read -r mid_mv mid_raw <<< "${sorted_rows[${idx}]}"
      cmd+=(--check-raw "${mid_raw}@${mid_mv}")
    done
  fi

  if [[ -n "${out_json}" ]]; then
    mkdir -p "$(dirname "${out_json}")"
    cmd+=(--out "${out_json}")
  fi

  echo "=== Running Layer-1 ATOD Two-Point Calibration & Sweep Residual Check ===" >&2
  echo "  endpoints: low=(${mv_low} mV, raw=${raw_low}) high=(${mv_high} mV, raw=${raw_high})" >&2
  echo "  msg_id=${MSG_ID} byte_offset=${BYTE_OFFSET} width=${WIDTH} max_residual=±${MAX_RESIDUAL_MV} mV" >&2
  "${cmd[@]}"
}

analyze_hard_cut_timings() {
  local t_acc="$1"
  local t_usb="$2"
  local t_cut="$3"

  awk -v t_acc="${t_acc}" -v t_usb="${t_usb}" -v t_cut="${t_cut}" \
      -v hold_s="${DEFAULT_CALIBRATED_HOLD_S}" -v margin_s="${REQUIRED_HARD_CUT_MARGIN_S}" '
    BEGIN {
      if (t_acc !~ /^[0-9]+(\.[0-9]+)?$/ || t_usb !~ /^[0-9]+(\.[0-9]+)?$/ || t_cut !~ /^[0-9]+(\.[0-9]+)?$/) {
        print "ERROR: timings must be non-negative decimal seconds" > "/dev/stderr"
        exit 1
      }
      dt_usb = t_usb - t_acc
      dt_cut = t_cut - t_acc
      safe_hold_max = dt_cut - margin_s
      printf "=== Test 1 — VIP Hard-Cut & 0.41 s USB Power-Cut Timing Analysis ===\n"
      printf "  t_acc_off     = %.3f s\n", t_acc
      printf "  t_usb_drop    = %.3f s (delta = %.3f s; expected ~0.41 s)\n", t_usb, dt_usb
      printf "  t_hard_cut    = %.3f s (hold ceiling = %.3f s)\n", t_cut, dt_cut
      printf "  safe_hold_max = %.3f s (hard_cut - %d s margin)\n", safe_hold_max, margin_s
      if (dt_usb <= 0 || dt_cut <= 0) {
        print "FAIL: non-monotonic timestamps (t_usb_drop and t_hard_cut must be > t_acc_off)" > "/dev/stderr"
        exit 2
      }
      if (dt_usb < 0.25) {
        printf "WARN: USB/SD dropped in %.3f s (< 0.250 s DEFAULT_STORAGE_QUIESCE_DEADLINE_MS) — tighten quiesce deadline!\n", dt_usb
      }
      if (hold_s <= safe_hold_max) {
        printf "PASS: DEFAULT_CALIBRATED_HOLD_MS (%d s) fits cleanly under VIP hard-cut (%.1f s margin)\n", hold_s, dt_cut - hold_s
        exit 0
      } else {
        printf "WARN: VIP hard-cut (%.1f s) is below %d s + %d s margin -> clamp PostDrivePolicy.max_hold_ms to <= %.0f s!\n", dt_cut, hold_s, margin_s, (safe_hold_max > 0 ? safe_hold_max : 0)
        exit 3
      }
    }
  '
}

run_dry_run() {
  DRY_RUN_WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/greenlight-atod-dryrun.XXXXXX")"

  local csv="${DRY_RUN_WORK_DIR}/synthetic-dps150-sweep.csv"
  local out_json="${DRY_RUN_WORK_DIR}/atod-calibration.json"

  cat > "${csv}" <<'EOF'
# Synthetic DPS-150 6-point bench sweep (10-bit ADC ~17.647 mV/LSB, 0x0081 offset 2 u16le)
mv,raw_u16
14200,805
13200,748
12600,714
12200,691
11900,674
11500,652
EOF

  MSG_ID="0x0081"
  BYTE_OFFSET="2"
  WIDTH="u16le"
  MAX_RESIDUAL_MV="50"

  run_calibrate_csv "${csv}" "${out_json}"
  grep -q '"msg_id": 129' "${out_json}" || die "dry-run JSON missing expected msg_id 129 (0x0081)"
  grep -q '"byte_offset": 2' "${out_json}" || die "dry-run JSON missing expected byte_offset 2"

  analyze_hard_cut_timings 0.000 0.410 120.000
  echo "DRY_RUN_PASS: Layer-1 ATOD calibration, ±50 mV residual gate & VIP hard-cut analyzer verified offline."
}

run_live_atod_sweep() {
  [[ "${CONFIRM_BENCH}" -eq 1 ]] || die "live bench mode requires explicit --confirm-bench (only run AFTER #30 closes!)"
  validate_cmu_ip
  mkdir -p "${OUT_DIR}"

  local csv_out="${OUT_DIR}/atod-sweep-$(date -u +%Y%m%dT%H%M%SZ).csv"
  local raw_log="${OUT_DIR}/atod-frames-$(date -u +%Y%m%dT%H%M%SZ).log"
  printf '# DPS-150 ATOD Calibration Sweep (recorded UTC %s)\nmv,raw_u16\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "${csv_out}"

  echo "======================================================================="
  echo "  Test 2 — DPS-150 ATOD (0x0081 / 0x0083) Voltage Calibration Sweep"
  echo "  Target CMU: ${CMU_IP}  |  Output CSV: ${csv_out}"
  echo "  SAFETY FLOOR: NEVER drop DPS-150 below 11.0 V (11000 mV)!"
  echo "======================================================================="

  local mv_step raw_input
  for mv_step in 14200 13200 12600 12200 11900 11500; do
    echo ""
    echo "[Step] Set DPS-150 to ${mv_step} mV ($(awk -v m="${mv_step}" 'BEGIN { printf "%.1f", m/1000.0 }') V), let settle 2 s."
    echo "       Inspect raw VIP 0x0081 / 0x0083 ATOD sample from CMU ${CMU_IP} (e.g. dmesg / greenlightd log)."
    read -r -p "  Enter observed raw ADC count (decimal or 0xHEX) for ${mv_step} mV: " raw_input
    raw_input="$(printf '%s' "${raw_input}" | tr -d '[:space:]')"
    [[ "${raw_input}" =~ ^(0[xX][0-9a-fA-F]+|[0-9]+)$ ]] || die "invalid ADC reading '${raw_input}'"
    printf '%s,%s\n' "${mv_step}" "${raw_input}" >> "${csv_out}"
    printf '%s mv=%s raw=%s msg_id=%s offset=%s width=%s\n' \
      "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "${mv_step}" "${raw_input}" "${MSG_ID}" "${BYTE_OFFSET}" "${WIDTH}" >> "${raw_log}"
  done

  local json_out="${OUT_JSON:-${OUT_DIR}/atod-calibration.json}"
  run_calibrate_csv "${csv_out}" "${json_out}"
  echo "SWEEP_COMPLETE: calibration saved to ${json_out}"
}

run_live_hard_cut() {
  if [[ ${#ANALYZE_TIMES[@]} -eq 3 ]]; then
    analyze_hard_cut_timings "${ANALYZE_TIMES[0]}" "${ANALYZE_TIMES[1]}" "${ANALYZE_TIMES[2]}"
    return 0
  fi

  [[ "${CONFIRM_BENCH}" -eq 1 ]] || die "live bench mode requires explicit --confirm-bench (or pass --analyze-times <T_ACC> <T_USB> <T_CUT>)"
  validate_cmu_ip
  mkdir -p "${OUT_DIR}"

  echo "======================================================================="
  echo "  Test 1 — Renesas VIP Hard-Cut Failsafe Ceiling & 0.41 s USB Drop"
  echo "  Target CMU: ${CMU_IP}"
  echo "======================================================================="
  echo "1. Confirm Greenlight OS is booted on ${CMU_IP} with MSG_POWER_HOLD=1,"
  echo "   MSG_MAP_POWERDOWN_READY=0, DO_WDI + 0x0030 heartbeats active, backlight=0."
  echo "2. Drop ACC relay OFF at t = 0.000 s and observe:"
  echo "   - t_acc_off  (VIP 0x0041/0x0044 RX timestamp in seconds)"
  echo "   - t_usb_drop (dmesg USB/SD /dev/sda disconnect timestamp; expect ~0.41 s)"
  echo "   - t_hard_cut (DPS-150 current drop to 0.001-0.002 A)"
  local t_acc t_usb t_cut
  read -r -p "  t_acc_off  (s, e.g. 0.000): " t_acc
  read -r -p "  t_usb_drop (s, e.g. 0.410): " t_usb
  read -r -p "  t_hard_cut (s, e.g. 120.0): " t_cut

  local report="${OUT_DIR}/vip-hard-cut-$(date -u +%Y%m%dT%H%M%SZ).txt"
  analyze_hard_cut_timings "${t_acc}" "${t_usb}" "${t_cut}" | tee "${report}"
  echo "Report saved to ${report}"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      [[ $# -ge 2 ]] || die "--mode requires a value"
      MODE="$2"
      shift 2
      ;;
    --cmu-ip)
      [[ $# -ge 2 ]] || die "--cmu-ip requires a value"
      CMU_IP="$2"
      shift 2
      ;;
    --confirm-bench)
      CONFIRM_BENCH=1
      shift
      ;;
    --out-dir)
      [[ $# -ge 2 ]] || die "--out-dir requires a value"
      OUT_DIR="$2"
      shift 2
      ;;
    --sweep-csv)
      [[ $# -ge 2 ]] || die "--sweep-csv requires a value"
      SWEEP_CSV="$2"
      shift 2
      ;;
    --msg-id)
      [[ $# -ge 2 ]] || die "--msg-id requires a value"
      MSG_ID="$2"
      shift 2
      ;;
    --byte-offset)
      [[ $# -ge 2 ]] || die "--byte-offset requires a value"
      BYTE_OFFSET="$2"
      shift 2
      ;;
    --width)
      [[ $# -ge 2 ]] || die "--width requires a value"
      WIDTH="$2"
      shift 2
      ;;
    --max-residual-mv)
      [[ $# -ge 2 ]] || die "--max-residual-mv requires a value"
      MAX_RESIDUAL_MV="$2"
      shift 2
      ;;
    --out)
      [[ $# -ge 2 ]] || die "--out requires a value"
      OUT_JSON="$2"
      shift 2
      ;;
    --analyze-times)
      [[ $# -ge 4 ]] || die "--analyze-times requires 3 decimal seconds: <T_ACC_OFF> <T_USB_DROP> <T_HARD_CUT>"
      ANALYZE_TIMES=("$2" "$3" "$4")
      shift 4
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "unknown option: $1 (try --help)"
      ;;
  esac
done

case "${MODE}" in
  dry-run)
    run_dry_run
    ;;
  calibrate)
    [[ -n "${SWEEP_CSV}" ]] || die "--mode calibrate requires --sweep-csv <PATH>"
    run_calibrate_csv "${SWEEP_CSV}" "${OUT_JSON}"
    ;;
  atod-sweep)
    run_live_atod_sweep
    ;;
  hard-cut)
    run_live_hard_cut
    ;;
  "")
    usage
    exit 1
    ;;
  *)
    die "unsupported --mode '${MODE}' (expected dry-run, calibrate, atod-sweep, or hard-cut)"
    ;;
esac
