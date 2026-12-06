use greenlight_hal_mazda_gen1::{AtodByteOrder, AtodCalibration, AtodSampleWidth};
use std::process::Command;

#[test]
fn mazda_atod_cli_calibrates_and_validates_residuals() {
    let bin = env!("CARGO_BIN_EXE_greenlight-mazda-atod");

    // 1. Valid two-point calibration with 0x0083 BE + residual check PASS
    let out = Command::new(bin)
        .args([
            "calibrate",
            "--msg-id",
            "0x0083",
            "--byte-offset",
            "4",
            "--width",
            "u16be",
            "--raw-low",
            "652",
            "--mv-low",
            "11500",
            "--raw-high",
            "805",
            "--mv-high",
            "14200",
            "--check-raw",
            "714@12600",
            "--max-residual-mv",
            "50",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    let cal: AtodCalibration = serde_json::from_str(&stdout).expect("stdout must be pure JSON");
    assert_eq!(cal.msg_id, 0x0083);
    assert_eq!(cal.byte_offset, 4);
    assert_eq!(cal.width, AtodSampleWidth::U16(AtodByteOrder::BigEndian));
    assert!(stderr.contains("check raw=714"));
    assert!(stderr.contains("PASS"));

    // 2. Residual outside tolerance fails closed with exit code 2
    let fail_res = Command::new(bin)
        .args([
            "calibrate",
            "--raw-low",
            "652",
            "--mv-low",
            "11500",
            "--raw-high",
            "805",
            "--mv-high",
            "14200",
            "--check-raw",
            "714@13200",
            "--max-residual-mv",
            "50",
        ])
        .output()
        .unwrap();
    assert_eq!(fail_res.status.code(), Some(2));

    // 3. Invalid non-ATOD msg_id fails closed
    let bad_id = Command::new(bin)
        .args([
            "calibrate",
            "--msg-id",
            "0x0043",
            "--raw-low",
            "652",
            "--mv-low",
            "11500",
            "--raw-high",
            "805",
            "--mv-high",
            "14200",
        ])
        .output()
        .unwrap();
    assert!(!bad_id.status.success());
}
