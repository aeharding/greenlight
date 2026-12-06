//! `greenlight-sync` CLI — Signed OTA Manifest Utility & DPS-150 ATOD Calibration Helper.

use greenlight_sync::{
    AtodCalibration, ByteOrder, Ed25519PublicKey, Ed25519SigningKey, MSG_VIP_ATOD_0081,
    OtaManifest, OtaVerifyPolicy, SampleWidth, SignedOtaEnvelope, TrustedKeyring,
    verify_signed_envelope,
};
use greenlight_sync::ota::MAX_MANIFEST_ENVELOPE_BYTES;
use std::fs::{self, OpenOptions};
use std::io::Read;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn read_bounded_utf8(path: &Path, max_bytes: u64) -> Result<String, String> {
    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW)
        .open(path)
        .map_err(|e| format!("open {}: {e}", path.display()))?;
    let mut buf = Vec::new();
    f.take(max_bytes + 1)
        .read_to_end(&mut buf)
        .map_err(|e| format!("read {}: {e}", path.display()))?;
    if buf.len() as u64 > max_bytes {
        return Err(format!("{} exceeds {max_bytes} byte limit", path.display()));
    }
    String::from_utf8(buf).map_err(|e| format!("{} invalid UTF-8: {e}", path.display()))
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if matches!(args[0].as_str(), "-V" | "--version") {
        println!("greenlight-sync {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    let code = match args[0].as_str() {
        "pubkey" => cmd_pubkey(&args[1..]),
        "sign-manifest" => cmd_sign_manifest(&args[1..]),
        "verify-manifest" => cmd_verify_manifest(&args[1..]),
        "atod-calibrate" => cmd_atod_calibrate(&args[1..]),
        other => {
            eprintln!("error: unknown subcommand `{other}`\n");
            print_usage();
            1
        }
    };
    ExitCode::from(code as u8)
}

fn print_usage() {
    println!(
        "\
greenlight-sync {} — Post-Drive Sync, Ed25519 OTA & VIP ATOD Tool

USAGE:
  greenlight-sync pubkey --seed-hex <64-HEX>
  greenlight-sync sign-manifest --key-id <ID> --seed-hex <64-HEX> --in <MANIFEST.json> --out <SIGNED.json>
  greenlight-sync verify-manifest --key-id <ID> --pubkey-hex <64-HEX> --in <SIGNED.json> [--current-version <N>] [--now-epoch <S>]
  greenlight-sync atod-calibrate --raw-low <U16> --mv-low <MV> --raw-high <U16> --mv-high <MV> [--check-raw <U16>]",
        env!("CARGO_PKG_VERSION")
    );
}

fn next_val(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`"))
}

fn cmd_pubkey(args: &[String]) -> i32 {
    let mut seed_hex: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--seed-hex" => match next_val(args, &mut i, "--seed-hex") {
                Ok(v) => seed_hex = Some(v),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 1;
                }
            },
            other => {
                eprintln!("error: unknown arg `{other}`");
                return 1;
            }
        }
        i += 1;
    }
    let Some(seed_hex) = seed_hex else {
        eprintln!("error: --seed-hex required");
        return 1;
    };
    match Ed25519SigningKey::from_seed_hex(&seed_hex) {
        Ok(sk) => {
            println!("{}", sk.public_key().to_hex());
            0
        }
        Err(e) => {
            eprintln!("error: {e}");
            1
        }
    }
}

fn cmd_sign_manifest(args: &[String]) -> i32 {
    let mut key_id = None;
    let mut seed_hex = None;
    let mut in_path = None;
    let mut out_path = None;
    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--key-id" => key_id = Some(next_val(args, &mut i, "--key-id")?),
                "--seed-hex" => seed_hex = Some(next_val(args, &mut i, "--seed-hex")?),
                "--in" => in_path = Some(PathBuf::from(next_val(args, &mut i, "--in")?)),
                "--out" => out_path = Some(PathBuf::from(next_val(args, &mut i, "--out")?)),
                other => return Err(format!("unknown arg `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = r {
            eprintln!("error: {e}");
            return 1;
        }
        i += 1;
    }
    let (Some(key_id), Some(seed_hex), Some(in_path), Some(out_path)) =
        (key_id, seed_hex, in_path, out_path)
    else {
        eprintln!("error: --key-id, --seed-hex, --in, and --out are required");
        return 1;
    };

    let sk = match Ed25519SigningKey::from_seed_hex(&seed_hex) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    let raw = match read_bounded_utf8(&in_path, MAX_MANIFEST_ENVELOPE_BYTES) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error reading {}: {e}", in_path.display());
            return 1;
        }
    };
    let manifest: OtaManifest = match serde_json::from_str(&raw) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("error parsing manifest JSON: {e}");
            return 1;
        }
    };
    let env = match SignedOtaEnvelope::sign(key_id, &sk, &manifest) {
        Ok(e) => e,
        Err(e) => {
            eprintln!("error signing manifest: {e}");
            return 1;
        }
    };
    let json = serde_json::to_string_pretty(&env).expect("serialize envelope");
    if let Err(e) = fs::write(&out_path, json) {
        eprintln!("error writing {}: {e}", out_path.display());
        return 1;
    }
    println!(
        "SIGN_OK: out={} key_id={} pubkey={}",
        out_path.display(),
        env.key_id,
        sk.public_key()
    );
    0
}

fn cmd_verify_manifest(args: &[String]) -> i32 {
    let mut key_id = None;
    let mut pubkey_hex = None;
    let mut in_path = None;
    let mut policy = OtaVerifyPolicy::default();
    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--key-id" => key_id = Some(next_val(args, &mut i, "--key-id")?),
                "--pubkey-hex" => pubkey_hex = Some(next_val(args, &mut i, "--pubkey-hex")?),
                "--in" => in_path = Some(PathBuf::from(next_val(args, &mut i, "--in")?)),
                "--current-version" => {
                    let v = next_val(args, &mut i, "--current-version")?;
                    policy.current_version_code =
                        v.parse().map_err(|_| format!("invalid --current-version `{v}`"))?;
                }
                "--now-epoch" => {
                    let v = next_val(args, &mut i, "--now-epoch")?;
                    policy.now_epoch_s =
                        v.parse().map_err(|_| format!("invalid --now-epoch `{v}`"))?;
                }
                other => return Err(format!("unknown arg `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = r {
            eprintln!("error: {e}");
            return 1;
        }
        i += 1;
    }
    let (Some(key_id), Some(pubkey_hex), Some(in_path)) = (key_id, pubkey_hex, in_path) else {
        eprintln!("error: --key-id, --pubkey-hex, and --in are required");
        return 1;
    };
    let pk = match Ed25519PublicKey::from_hex(&pubkey_hex) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("error: {e}");
            return 1;
        }
    };
    let raw = match read_bounded_utf8(&in_path, MAX_MANIFEST_ENVELOPE_BYTES) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error reading {}: {e}", in_path.display());
            return 1;
        }
    };
    let env: SignedOtaEnvelope = match serde_json::from_str(&raw) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error parsing signed envelope: {e}");
            return 1;
        }
    };
    let mut keyring = TrustedKeyring::new();
    keyring.add_key(key_id, pk);
    match verify_signed_envelope(&env, &keyring, &policy) {
        Ok(m) => {
            println!(
                "VERIFY_OK: release={} version_code={} board={} assets={}",
                m.release_id,
                m.version_code,
                m.board,
                m.assets.len()
            );
            0
        }
        Err(e) => {
            eprintln!("VERIFY_FAIL: {e}");
            1
        }
    }
}

fn cmd_atod_calibrate(args: &[String]) -> i32 {
    let mut raw_low: Option<u16> = None;
    let mut mv_low: Option<u32> = None;
    let mut raw_high: Option<u16> = None;
    let mut mv_high: Option<u32> = None;
    let mut check_raw: Option<u16> = None;

    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--raw-low" => raw_low = Some(next_val(args, &mut i, "--raw-low")?.parse().map_err(|_| "bad --raw-low")?),
                "--mv-low" => mv_low = Some(next_val(args, &mut i, "--mv-low")?.parse().map_err(|_| "bad --mv-low")?),
                "--raw-high" => raw_high = Some(next_val(args, &mut i, "--raw-high")?.parse().map_err(|_| "bad --raw-high")?),
                "--mv-high" => mv_high = Some(next_val(args, &mut i, "--mv-high")?.parse().map_err(|_| "bad --mv-high")?),
                "--check-raw" => check_raw = Some(next_val(args, &mut i, "--check-raw")?.parse().map_err(|_| "bad --check-raw")?),
                other => return Err(format!("unknown arg `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = r {
            eprintln!("error: {e}");
            return 1;
        }
        i += 1;
    }

    let (Some(rl), Some(ml), Some(rh), Some(mh)) = (raw_low, mv_low, raw_high, mv_high) else {
        eprintln!("error: --raw-low, --mv-low, --raw-high, and --mv-high are required");
        return 1;
    };
    match AtodCalibration::from_two_points(
        MSG_VIP_ATOD_0081,
        0,
        SampleWidth::U16(ByteOrder::LittleEndian),
        rl,
        ml,
        rh,
        mh,
    ) {
        Ok(cal) => {
            println!("{}", serde_json::to_string_pretty(&cal).unwrap());
            if let Some(sample) = check_raw {
                println!(
                    "check raw={sample} -> {} mV",
                    cal.raw_to_mv(sample).unwrap_or(0)
                );
            }
            0
        }
        Err(e) => {
            eprintln!("error: {e}");
            1
        }
    }
}
