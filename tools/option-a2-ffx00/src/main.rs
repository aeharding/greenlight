//! CLI for isolated opt-in Option A2 `/dev/ffx00` tool (Gate 2A, #46).

use option_a2_ffx00::sha256::Digest;
use option_a2_ffx00::{
    DEFAULT_LINUX7_CMDLINE, FFX00_TOTAL_BYTES, InstallOptions, RevertOptions, WriteSafetyAuth,
    inspect_target, install_option_a2, revert_to_factory, verify_option_a2,
};
use std::path::PathBuf;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }

    let code = match args[0].as_str() {
        "inspect" => cmd_inspect(&args[1..]),
        "install" => cmd_install(&args[1..]),
        "verify" => cmd_verify(&args[1..]),
        "revert" => cmd_revert(&args[1..]),
        other => {
            eprintln!("error: unknown subcommand `{other}`");
            print_usage();
            1
        }
    };
    ExitCode::from(code as u8)
}

fn print_usage() {
    println!(
        "\
option-a2-ffx00 — Isolated Opt-In Option A2 /dev/ffx00 Tool (Gate 2A, #46)

USAGE:
  option-a2-ffx00 inspect --target <PATH>
  option-a2-ffx00 install --target <PATH> --zimage-dtb <FILE> --factory-sector0 <FILE>
                          [--cmdline <STR>] [--expected-stock-sha256 <HEX>] [--expected-zimage-sha256 <HEX>]
                          [--allow-upgrade] [--stage-a-only] [--dry-run]
                          [--allow-regular-file | --i-have-human-signoff-and-backup --confirm-device-size {FFX00_TOTAL_BYTES}]
  option-a2-ffx00 verify  --target <PATH> --zimage-dtb <FILE> [--expected-stock-sha256 <HEX>]
  option-a2-ffx00 revert  --target <PATH> --factory-sector0 <FILE> [--expected-stock-sha256 <HEX>]
                          [--restore-erased-fill] [--dry-run]
                          [--allow-regular-file | --i-have-human-signoff-and-backup --confirm-device-size {FFX00_TOTAL_BYTES}]"
    );
}

fn next_val(args: &[String], i: &mut usize, flag: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`"))
}

fn cmd_inspect(args: &[String]) -> i32 {
    let mut target: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--target" => match next_val(args, &mut i, "--target") {
                Ok(v) => target = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("INSPECT_FAIL: {e}");
                    return 1;
                }
            },
            other => {
                eprintln!("INSPECT_FAIL: unknown argument `{other}`");
                return 1;
            }
        }
        i += 1;
    }
    let Some(target) = target else {
        eprintln!("INSPECT_FAIL: `--target <PATH>` is required");
        return 1;
    };

    match inspect_target(&target) {
        Ok(rep) => {
            println!(
                "INSPECT_OK: bytes={} sectors={} block_dev={} sector0_sha256={} stock_1_7788_sha256={} tail_erased_fe={} ibc_sim_ok={}",
                rep.size_bytes,
                rep.total_sectors,
                usize::from(rep.is_block_device),
                rep.sector0_sha256,
                rep.stock_protected_sha256,
                usize::from(rep.tail_is_erased_fe),
                usize::from(rep.ibc_sim_all_ok),
            );
            if let Some(tbl) = rep.toob {
                for (idx, e) in tbl.entries.iter().enumerate() {
                    println!(
                        "  entry[{idx}]: type={} payload_bytes={} start_sector={} num_sectors={} end_excl={}",
                        e.kind,
                        e.payload_bytes,
                        e.start_sector,
                        e.num_sectors,
                        e.start_sector + e.num_sectors
                    );
                }
            } else if let Some(err) = rep.toob_error {
                println!("  toob_status: INVALID ({err})");
            }
            0
        }
        Err(e) => {
            eprintln!("INSPECT_FAIL: {e}");
            2
        }
    }
}

fn cmd_install(args: &[String]) -> i32 {
    let mut target: Option<PathBuf> = None;
    let mut zimage: Option<PathBuf> = None;
    let mut factory_s0: Option<PathBuf> = None;
    let mut opts = InstallOptions {
        cmdline: DEFAULT_LINUX7_CMDLINE.to_string(),
        dry_run: false,
        ..InstallOptions::default()
    };

    let mut i = 0;
    while i < args.len() {
        let step: Result<(), String> = (|| {
            match args[i].as_str() {
                "--target" => target = Some(PathBuf::from(next_val(args, &mut i, "--target")?)),
                "--zimage-dtb" => {
                    zimage = Some(PathBuf::from(next_val(args, &mut i, "--zimage-dtb")?))
                }
                "--factory-sector0" => {
                    factory_s0 = Some(PathBuf::from(next_val(args, &mut i, "--factory-sector0")?))
                }
                "--cmdline" => opts.cmdline = next_val(args, &mut i, "--cmdline")?,
                "--expected-stock-sha256" => {
                    let h = next_val(args, &mut i, "--expected-stock-sha256")?;
                    opts.expected_stock_sha256 = Some(Digest::from_hex(&h)?);
                }
                "--expected-zimage-sha256" => {
                    let h = next_val(args, &mut i, "--expected-zimage-sha256")?;
                    opts.expected_zimage_sha256 = Some(Digest::from_hex(&h)?);
                }
                "--allow-upgrade" => opts.allow_upgrade_from_option_a2 = true,
                "--stage-a-only" => opts.stage_a_only = true,
                "--dry-run" => opts.dry_run = true,
                "--allow-regular-file" => opts.auth.allow_regular_file = true,
                "--i-have-human-signoff-and-backup" => opts.auth.human_signoff_and_backup = true,
                "--confirm-device-size" => {
                    let raw = next_val(args, &mut i, "--confirm-device-size")?;
                    let v = raw
                        .parse::<u64>()
                        .map_err(|_| format!("invalid --confirm-device-size `{raw}`"))?;
                    opts.auth.confirmed_device_size = Some(v);
                }
                other => return Err(format!("unknown argument `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = step {
            eprintln!("INSTALL_FAIL: {e}");
            return 1;
        }
        i += 1;
    }

    let (Some(target), Some(zimage), Some(factory_s0)) = (target, zimage, factory_s0) else {
        eprintln!(
            "INSTALL_FAIL: `--target`, `--zimage-dtb`, and `--factory-sector0` are all required"
        );
        return 1;
    };

    match install_option_a2(&target, &zimage, &factory_s0, &opts) {
        Ok(rep) => {
            println!(
                "INSTALL_OK: dry_run={} stage_a_only={} sector0_flipped={} zimage_bytes={} zimage_sectors={} tail_margin_sectors={} zimage_sha256={} stock_1_7788_sha256={} new_sector0_sha256={}",
                usize::from(rep.dry_run),
                usize::from(rep.stage_a_only),
                usize::from(rep.sector0_flipped),
                rep.zimage_bytes,
                rep.zimage_sectors,
                rep.tail_margin_sectors,
                rep.zimage_sha256,
                rep.stock_protected_sha256,
                rep.new_sector0_sha256,
            );
            0
        }
        Err(e) => {
            eprintln!("INSTALL_FAIL: {e}");
            2
        }
    }
}

fn cmd_verify(args: &[String]) -> i32 {
    let mut target: Option<PathBuf> = None;
    let mut zimage: Option<PathBuf> = None;
    let mut expected_stock: Option<Digest> = None;

    let mut i = 0;
    while i < args.len() {
        let step: Result<(), String> = (|| {
            match args[i].as_str() {
                "--target" => target = Some(PathBuf::from(next_val(args, &mut i, "--target")?)),
                "--zimage-dtb" => {
                    zimage = Some(PathBuf::from(next_val(args, &mut i, "--zimage-dtb")?))
                }
                "--expected-stock-sha256" => {
                    let h = next_val(args, &mut i, "--expected-stock-sha256")?;
                    expected_stock = Some(Digest::from_hex(&h)?);
                }
                other => return Err(format!("unknown argument `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = step {
            eprintln!("VERIFY_FAIL: {e}");
            return 1;
        }
        i += 1;
    }

    let (Some(target), Some(zimage)) = (target, zimage) else {
        eprintln!("VERIFY_FAIL: `--target` and `--zimage-dtb` are required");
        return 1;
    };

    match verify_option_a2(&target, &zimage, expected_stock) {
        Ok(rep) => {
            println!(
                "VERIFY_OK: sector0_sha256={} stock_1_7788_sha256={} zimage_sha256={} zimage_bytes={} start_sector={} sectors={} tail_margin_sectors={} cmdline={:?}",
                rep.sector0_sha256,
                rep.stock_protected_sha256,
                rep.zimage_sha256,
                rep.zimage_bytes,
                rep.zimage_start_sector,
                rep.zimage_sectors,
                rep.tail_margin_sectors,
                rep.cmdline,
            );
            0
        }
        Err(e) => {
            eprintln!("VERIFY_FAIL: {e}");
            2
        }
    }
}

fn cmd_revert(args: &[String]) -> i32 {
    let mut target: Option<PathBuf> = None;
    let mut factory_s0: Option<PathBuf> = None;
    let mut opts = RevertOptions {
        dry_run: false,
        auth: WriteSafetyAuth::default(),
        ..RevertOptions::default()
    };

    let mut i = 0;
    while i < args.len() {
        let step: Result<(), String> = (|| {
            match args[i].as_str() {
                "--target" => target = Some(PathBuf::from(next_val(args, &mut i, "--target")?)),
                "--factory-sector0" => {
                    factory_s0 = Some(PathBuf::from(next_val(args, &mut i, "--factory-sector0")?))
                }
                "--expected-stock-sha256" => {
                    let h = next_val(args, &mut i, "--expected-stock-sha256")?;
                    opts.expected_stock_sha256 = Some(Digest::from_hex(&h)?);
                }
                "--restore-erased-fill" => opts.restore_erased_fill = true,
                "--dry-run" => opts.dry_run = true,
                "--allow-regular-file" => opts.auth.allow_regular_file = true,
                "--i-have-human-signoff-and-backup" => opts.auth.human_signoff_and_backup = true,
                "--confirm-device-size" => {
                    let raw = next_val(args, &mut i, "--confirm-device-size")?;
                    let v = raw
                        .parse::<u64>()
                        .map_err(|_| format!("invalid --confirm-device-size `{raw}`"))?;
                    opts.auth.confirmed_device_size = Some(v);
                }
                other => return Err(format!("unknown argument `{other}`")),
            }
            Ok(())
        })();
        if let Err(e) = step {
            eprintln!("REVERT_FAIL: {e}");
            return 1;
        }
        i += 1;
    }

    let (Some(target), Some(factory_s0)) = (target, factory_s0) else {
        eprintln!("REVERT_FAIL: `--target` and `--factory-sector0` are required");
        return 1;
    };

    match revert_to_factory(&target, &factory_s0, &opts) {
        Ok(rep) => {
            println!(
                "REVERT_OK: dry_run={} restored_erased_fill={} factory_sector0_sha256={} stock_1_7788_sha256={} full_image_sha256={}",
                usize::from(rep.dry_run),
                usize::from(rep.restored_erased_fill),
                rep.factory_sector0_sha256,
                rep.stock_protected_sha256,
                rep.full_image_sha256,
            );
            0
        }
        Err(e) => {
            eprintln!("REVERT_FAIL: {e}");
            2
        }
    }
}
