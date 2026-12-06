//! `greenlight-sync` CLI — Signed OTA Manifest Utility & DPS-150 ATOD Calibration Helper.

use greenlight_sync::ota::MAX_MANIFEST_ENVELOPE_BYTES;
use greenlight_sync::{
    AtodCalibration, ByteOrder, Ed25519PublicKey, Ed25519SigningKey, MSG_VIP_ATOD_0081,
    OtaManifest, OtaVerifyPolicy, SampleWidth, SignedOtaEnvelope, TrustedKeyring,
    atomic_write_sync, verify_signed_envelope, zeroize_bytes, zeroize_string,
};
use std::fs::OpenOptions;
use std::io::{self, Read};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const MAX_SEED_FILE_BYTES: u64 = 256;

fn read_bounded_utf8(path: &Path, max_bytes: u64) -> Result<String, String> {
    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| format!("open {}: {e}", path.display()))?;
    let meta = f
        .metadata()
        .map_err(|e| format!("stat {}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!("{} is not a regular file", path.display()));
    }
    let mut buf = Vec::new();
    f.take(max_bytes.saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| format!("read {}: {e}", path.display()))?;
    if buf.len() as u64 > max_bytes {
        return Err(format!("{} exceeds {max_bytes} byte limit", path.display()));
    }
    String::from_utf8(buf).map_err(|e| format!("{} invalid UTF-8: {e}", path.display()))
}

/// Read an Ed25519 64-hex seed from a `0600`/`0400` non-symlink file, scrubbing RAM buffers.
fn load_signing_key_from_file(path: &Path) -> Result<Ed25519SigningKey, String> {
    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| format!("open seed file {}: {e}", path.display()))?;
    let meta = f
        .metadata()
        .map_err(|e| format!("stat seed file {}: {e}", path.display()))?;
    if !meta.file_type().is_file() {
        return Err(format!("seed file {} is not a regular file", path.display()));
    }
    let mode = meta.mode() & 0o777;
    if (mode & 0o077) != 0 {
        return Err(format!(
            "seed file {} has overly broad permissions 0{mode:03o} (must be 0600 or 0400)",
            path.display()
        ));
    }

    let mut raw = Vec::new();
    let read_res = f
        .take(MAX_SEED_FILE_BYTES.saturating_add(1))
        .read_to_end(&mut raw);
    if let Err(e) = read_res {
        zeroize_bytes(&mut raw);
        return Err(format!("read seed file {}: {e}", path.display()));
    }
    if raw.len() as u64 > MAX_SEED_FILE_BYTES {
        zeroize_bytes(&mut raw);
        return Err(format!(
            "seed file {} exceeds {MAX_SEED_FILE_BYTES} byte limit",
            path.display()
        ));
    }

    let mut text = match String::from_utf8(raw) {
        Ok(s) => s,
        Err(e) => {
            let mut bytes = e.into_bytes();
            zeroize_bytes(&mut bytes);
            return Err(format!("seed file {} is not valid UTF-8", path.display()));
        }
    };
    let key_res = Ed25519SigningKey::from_seed_hex(text.trim()).map_err(|e| e.to_string());
    zeroize_string(&mut text);
    key_res
}

/// Read an Ed25519 64-hex seed from stdin (bounded to 256 bytes), scrubbing RAM buffers.
fn load_signing_key_from_stdin() -> Result<Ed25519SigningKey, String> {
    let mut raw = Vec::new();
    let stdin = io::stdin();
    let read_res = stdin
        .lock()
        .take(MAX_SEED_FILE_BYTES.saturating_add(1))
        .read_to_end(&mut raw);
    if let Err(e) = read_res {
        zeroize_bytes(&mut raw);
        return Err(format!("read seed from stdin: {e}"));
    }
    if raw.len() as u64 > MAX_SEED_FILE_BYTES {
        zeroize_bytes(&mut raw);
        return Err(format!(
            "stdin seed exceeds {MAX_SEED_FILE_BYTES} byte limit"
        ));
    }
    let mut text = match String::from_utf8(raw) {
        Ok(s) => s,
        Err(e) => {
            let mut bytes = e.into_bytes();
            zeroize_bytes(&mut bytes);
            return Err("stdin seed is not valid UTF-8".to_string());
        }
    };
    let key_res = Ed25519SigningKey::from_seed_hex(text.trim()).map_err(|e| e.to_string());
    zeroize_string(&mut text);
    key_res
}

fn atomic_write_out_path(out_path: &Path, bytes: &[u8]) -> Result<(), String> {
    let filename = out_path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| format!("invalid output file path {}", out_path.display()))?;
    let parent = match out_path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    atomic_write_sync(parent, filename, bytes).map_err(|e| e.to_string())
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
  greenlight-sync pubkey (--seed-file <0600-PATH> | --seed-stdin)
  greenlight-sync sign-manifest --key-id <ID> (--seed-file <0600-PATH> | --seed-stdin) --in <MANIFEST.json> --out <SIGNED.json>
  greenlight-sync verify-manifest --key-id <ID> --pubkey-hex <64-HEX> --in <SIGNED.json> [--current-version <N>] [--now-epoch <S> | --allow-unverified-clock]
  greenlight-sync atod-calibrate --raw-low <U16> --mv-low <MV> --raw-high <U16> --mv-high <MV> [--msg-id <0x0081|0x0083>] [--byte-offset <N>] [--width <u8|u16le|u16be>] [--check-raw <U16>]",
        env!("CARGO_PKG_VERSION")
    );
}

fn next_val(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`"))
}

fn parse_u16_auto(raw: &str) -> Result<u16, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u16::from_str_radix(hex, 16).map_err(|_| format!("invalid hex u16 `{raw}`"))
    } else {
        raw.parse::<u16>()
            .map_err(|_| format!("invalid u16 `{raw}`"))
    }
}

fn parse_sample_width(raw: &str) -> Result<SampleWidth, String> {
    match raw.to_ascii_lowercase().as_str() {
        "u8" => Ok(SampleWidth::U8),
        "u16le" | "u16-le" | "le" => Ok(SampleWidth::U16(ByteOrder::LittleEndian)),
        "u16be" | "u16-be" | "be" => Ok(SampleWidth::U16(ByteOrder::BigEndian)),
        _ => Err(format!(
            "invalid --width `{raw}` (expected u8, u16le, or u16be)"
        )),
    }
}

fn cmd_pubkey(args: &[String]) -> i32 {
    let mut seed_file: Option<PathBuf> = None;
    let mut seed_stdin = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--seed-file" => match next_val(args, &mut i, "--seed-file") {
                Ok(v) => seed_file = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("error: {e}");
                    return 1;
                }
            },
            "--seed-stdin" => seed_stdin = true,
            "--seed-hex" => {
                eprintln!(
                    "error: --seed-hex on CLI argv is disabled for key hygiene; use --seed-file (0600) or --seed-stdin"
                );
                return 1;
            }
            other => {
                eprintln!("error: unknown arg `{other}`");
                return 1;
            }
        }
        i += 1;
    }

    let sk_res = match (seed_file, seed_stdin) {
        (Some(_), true) => Err("specify either --seed-file or --seed-stdin, not both".to_string()),
        (Some(path), false) => load_signing_key_from_file(&path),
        (None, true) => load_signing_key_from_stdin(),
        (None, false) => Err("--seed-file or --seed-stdin is required".to_string()),
    };

    match sk_res {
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
    let mut seed_file: Option<PathBuf> = None;
    let mut seed_stdin = false;
    let mut in_path = None;
    let mut out_path = None;
    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--key-id" => key_id = Some(next_val(args, &mut i, "--key-id")?),
                "--seed-file" => {
                    seed_file = Some(PathBuf::from(next_val(args, &mut i, "--seed-file")?))
                }
                "--seed-stdin" => seed_stdin = true,
                "--seed-hex" => {
                    return Err(
                        "--seed-hex on CLI argv is disabled for key hygiene; use --seed-file (0600) or --seed-stdin"
                            .to_string(),
                    );
                }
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
    let (Some(key_id), Some(in_path), Some(out_path)) = (key_id, in_path, out_path) else {
        eprintln!(
            "error: --key-id, (--seed-file or --seed-stdin), --in, and --out are required"
        );
        return 1;
    };

    let sk = match (seed_file, seed_stdin) {
        (Some(_), true) => {
            eprintln!("error: specify either --seed-file or --seed-stdin, not both");
            return 1;
        }
        (Some(path), false) => match load_signing_key_from_file(&path) {
            Ok(k) => k,
            Err(e) => {
                eprintln!("error: {e}");
                return 1;
            }
        },
        (None, true) => match load_signing_key_from_stdin() {
            Ok(k) => k,
            Err(e) => {
                eprintln!("error: {e}");
                return 1;
            }
        },
        (None, false) => {
            eprintln!("error: --seed-file or --seed-stdin is required");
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
    if let Err(e) = atomic_write_out_path(&out_path, json.as_bytes()) {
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
                    policy.current_version_code = v
                        .parse()
                        .map_err(|_| format!("invalid --current-version `{v}`"))?;
                }
                "--now-epoch" => {
                    let v = next_val(args, &mut i, "--now-epoch")?;
                    policy.now_epoch_s = v
                        .parse()
                        .map_err(|_| format!("invalid --now-epoch `{v}`"))?;
                }
                "--allow-unverified-clock" => {
                    policy.allow_unverified_clock = true;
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
    let mut msg_id: u16 = MSG_VIP_ATOD_0081;
    let mut byte_offset: usize = 0;
    let mut width = SampleWidth::U16(ByteOrder::LittleEndian);
    let mut check_raw: Option<u16> = None;

    let mut i = 0;
    while i < args.len() {
        let r: Result<(), String> = (|| {
            match args[i].as_str() {
                "--raw-low" => {
                    raw_low = Some(
                        next_val(args, &mut i, "--raw-low")?
                            .parse()
                            .map_err(|_| "bad --raw-low")?,
                    )
                }
                "--mv-low" => {
                    mv_low = Some(
                        next_val(args, &mut i, "--mv-low")?
                            .parse()
                            .map_err(|_| "bad --mv-low")?,
                    )
                }
                "--raw-high" => {
                    raw_high = Some(
                        next_val(args, &mut i, "--raw-high")?
                            .parse()
                            .map_err(|_| "bad --raw-high")?,
                    )
                }
                "--mv-high" => {
                    mv_high = Some(
                        next_val(args, &mut i, "--mv-high")?
                            .parse()
                            .map_err(|_| "bad --mv-high")?,
                    )
                }
                "--msg-id" => {
                    msg_id = parse_u16_auto(&next_val(args, &mut i, "--msg-id")?)?;
                }
                "--byte-offset" => {
                    byte_offset = next_val(args, &mut i, "--byte-offset")?
                        .parse()
                        .map_err(|_| "bad --byte-offset")?;
                }
                "--width" => {
                    width = parse_sample_width(&next_val(args, &mut i, "--width")?)?;
                }
                "--check-raw" => {
                    check_raw = Some(
                        next_val(args, &mut i, "--check-raw")?
                            .parse()
                            .map_err(|_| "bad --check-raw")?,
                    )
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

    let (Some(rl), Some(ml), Some(rh), Some(mh)) = (raw_low, mv_low, raw_high, mv_high) else {
        eprintln!("error: --raw-low, --mv-low, --raw-high, and --mv-high are required");
        return 1;
    };
    match AtodCalibration::from_two_points(msg_id, byte_offset, width, rl, ml, rh, mh) {
        Ok(cal) => {
            println!("{}", serde_json::to_string_pretty(&cal).unwrap());
            if let Some(sample) = check_raw {
                match cal.raw_to_mv(sample) {
                    Some(mv) => println!("check raw={sample} -> {mv} mV"),
                    None => println!("check raw={sample} -> OUT_OF_RANGE (fault)"),
                }
            }
            0
        }
        Err(e) => {
            eprintln!("error: {e}");
            1
        }
    }
}
