//! Clean-room `~4 s` Stock-3.0.35 PID-1 Flash-Helper Engine (`#53`, Phase 2B).
//!
//! When `greenlight-boot kexec-stock --flash-helper-action uninstall|update` boots the user's own
//! Stock `3.0.35` `zImage` with `rdinit=/gl-flash-helper`, this static ARMv7 musl binary runs
//! directly as **PID 1** with **zero `/bin/sh`, zero BusyBox, zero external CLI binaries, and
//! zero proprietary Mazda files in git**:
//!
//! 1. Mounts `proc` (`/proc`), `sysfs` (`/sys`), and `devtmpfs` (`/dev`, `size=8M`) and redirects
//!    stdin/stdout/stderr to `/dev/console` (`ttymxc1`).
//! 2. Triggers `/proc/deferred_init` (`"1"`, matching Stock `/init` `0x8c1c`) and loads the
//!    user's own FlashFX block driver stack from Stock's initrd in exact verified dependency order
//!    via `SYS_init_module`:
//!    - `/lib/modules/<release>/kernel/datalight/ffxos/ffxos.ko`
//!    - `/lib/modules/<release>/kernel/datalight/flashfx/flashfx.ko`
//!    - `/lib/modules/<release>/kernel/datalight/ffxblk/ffxblk.ko`
//! 3. Waits up to 5 s for `/dev/ffx00` (with `SYS_mknodat` fallback from `/sys/block/ffx00/dev`).
//! 4. Parses strictly validated `/gl-fh/action.env` (`KEY=VALUE`, `<= 8 KiB`, `O_NOFOLLOW`, zero
//!    shell evaluation!) and executes in-process `revert_to_factory`, `install_split_toob`, or
//!    `install_option_a2` with full Stage-0 safety and SHA-256 readback verification.
//! 5. Emits `GL_FLASH_HELPER_OK` / `GL_FLASH_HELPER_FAIL`, calls `sync(); sync();`, and invokes
//!    `reboot(LINUX_REBOOT_CMD_RESTART)` (`~3–4 s` round-trip, skipping Stock JCI/Opera!).

#[cfg(target_os = "linux")]
use crate::FFX00_TOTAL_BYTES;
use crate::sha256::Digest;
use crate::{
    DEFAULT_LINUX7_CMDLINE, InstallOptions, OptionA2Error, RevertOptions, SplitInstallOptions,
    WriteSafetyAuth, install_option_a2, install_split_toob, revert_to_factory,
};
use std::fs::OpenOptions;
use std::io::Read;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};

/// Default PID-1 action config path inside the clean-room initrd overlay.
pub const DEFAULT_ACTION_ENV_PATH: &str = "/gl-fh/action.env";
/// Default factory Sector 0 backup path inside the clean-room initrd overlay.
pub const DEFAULT_FACTORY_SECTOR0_PATH: &str = "/gl-fh/factory-sector0.bin";
/// Maximum bounded size of `action.env` (`8 KiB`).
pub const MAX_ACTION_ENV_BYTES: u64 = 8 * 1024;

/// Parsed, strictly validated action specification from `/gl-fh/action.env`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FlashHelperConfig {
    Uninstall {
        factory_sector0_path: PathBuf,
        restore_erased_fill: bool,
        expected_stock_sha256: Option<Digest>,
    },
    Update {
        factory_sector0_path: PathBuf,
        kernel_path: PathBuf,
        expected_kernel_sha256: Digest,
        initramfs_path: Option<PathBuf>,
        expected_initramfs_sha256: Option<Digest>,
        cmdline: String,
        embed_stock_cpio: bool,
        expected_stock_sha256: Option<Digest>,
    },
}

/// Outcome summary returned by [`execute_flash_helper_action`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FlashHelperExecReport {
    pub action: &'static str,
    pub detail: String,
}

fn strip_optional_single_quotes(raw: &str) -> &str {
    if raw.len() >= 2 && raw.starts_with('\'') && raw.ends_with('\'') {
        &raw[1..raw.len() - 1]
    } else {
        raw
    }
}

fn parse_bool01(val: &str, key: &str) -> Result<bool, OptionA2Error> {
    match val {
        "0" | "false" => Ok(false),
        "1" | "true" => Ok(true),
        _ => Err(OptionA2Error::InvalidInput(format!(
            "invalid boolean `{val}` for {key} (expected 0/1)"
        ))),
    }
}

/// Strictly parse `action.env` text into a [`FlashHelperConfig`] without invoking any shell.
pub fn parse_action_env(raw: &str) -> Result<FlashHelperConfig, OptionA2Error> {
    let mut action: Option<String> = None;
    let mut factory_sector0: PathBuf = PathBuf::from(DEFAULT_FACTORY_SECTOR0_PATH);
    let mut restore_erased_fill = false;
    let mut expected_stock_sha256: Option<Digest> = None;
    let mut kernel_path: Option<PathBuf> = None;
    let mut expected_kernel_sha256: Option<Digest> = None;
    let mut initramfs_path: Option<PathBuf> = None;
    let mut expected_initramfs_sha256: Option<Digest> = None;
    let mut cmdline = DEFAULT_LINUX7_CMDLINE.to_string();
    let mut embed_stock_cpio = true;

    for (line_idx, raw_line) in raw.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Some((key, val_raw)) = line.split_once('=') else {
            return Err(OptionA2Error::InvalidInput(format!(
                "action.env line {} missing '='",
                line_idx + 1
            )));
        };
        let key = key.trim();
        let val = strip_optional_single_quotes(val_raw.trim());
        match key {
            "GL_FH_ACTION" => action = Some(val.to_string()),
            "GL_FH_FACTORY_SECTOR0" => {
                if val.is_empty() {
                    return Err(OptionA2Error::InvalidInput(
                        "GL_FH_FACTORY_SECTOR0 must not be empty".to_string(),
                    ));
                }
                factory_sector0 = PathBuf::from(val);
            }
            "GL_FH_RESTORE_ERASED_FILL" => {
                restore_erased_fill = parse_bool01(val, key)?;
            }
            "GL_FH_EXPECTED_STOCK_SHA256" => {
                if !val.is_empty() {
                    expected_stock_sha256 =
                        Some(Digest::from_hex(val).map_err(OptionA2Error::InvalidInput)?);
                }
            }
            "GL_FH_KERNEL_PATH" => {
                if !val.is_empty() {
                    kernel_path = Some(PathBuf::from(val));
                }
            }
            "GL_FH_KERNEL_SHA256" => {
                if !val.is_empty() {
                    expected_kernel_sha256 =
                        Some(Digest::from_hex(val).map_err(OptionA2Error::InvalidInput)?);
                }
            }
            "GL_FH_INITRAMFS_PATH" => {
                if !val.is_empty() {
                    initramfs_path = Some(PathBuf::from(val));
                }
            }
            "GL_FH_INITRAMFS_SHA256" => {
                if !val.is_empty() {
                    expected_initramfs_sha256 =
                        Some(Digest::from_hex(val).map_err(OptionA2Error::InvalidInput)?);
                }
            }
            "GL_FH_CMDLINE" => {
                if val.is_empty() {
                    return Err(OptionA2Error::InvalidInput(
                        "GL_FH_CMDLINE must not be empty".to_string(),
                    ));
                }
                cmdline = val.to_string();
            }
            "GL_FH_EMBED_STOCK" => {
                embed_stock_cpio = parse_bool01(val, key)?;
            }
            other => {
                return Err(OptionA2Error::InvalidInput(format!(
                    "unknown key `{other}` in action.env line {}",
                    line_idx + 1
                )));
            }
        }
    }

    match action.as_deref() {
        Some("uninstall") => Ok(FlashHelperConfig::Uninstall {
            factory_sector0_path: factory_sector0,
            restore_erased_fill,
            expected_stock_sha256,
        }),
        Some("update") => {
            let kpath = kernel_path.ok_or_else(|| {
                OptionA2Error::InvalidInput(
                    "update action missing GL_FH_KERNEL_PATH".to_string(),
                )
            })?;
            let ksha = expected_kernel_sha256.ok_or_else(|| {
                OptionA2Error::InvalidInput(
                    "update action missing GL_FH_KERNEL_SHA256".to_string(),
                )
            })?;
            if initramfs_path.is_some() && expected_initramfs_sha256.is_none() {
                return Err(OptionA2Error::InvalidInput(
                    "update action with GL_FH_INITRAMFS_PATH requires GL_FH_INITRAMFS_SHA256"
                        .to_string(),
                ));
            }
            if initramfs_path.is_none() && expected_initramfs_sha256.is_some() {
                return Err(OptionA2Error::InvalidInput(
                    "GL_FH_INITRAMFS_SHA256 supplied without GL_FH_INITRAMFS_PATH".to_string(),
                ));
            }
            Ok(FlashHelperConfig::Update {
                factory_sector0_path: factory_sector0,
                kernel_path: kpath,
                expected_kernel_sha256: ksha,
                initramfs_path,
                expected_initramfs_sha256,
                cmdline,
                embed_stock_cpio,
                expected_stock_sha256,
            })
        }
        Some(other) => Err(OptionA2Error::InvalidInput(format!(
            "unsupported GL_FH_ACTION `{other}` (expected uninstall or update)"
        ))),
        None => Err(OptionA2Error::InvalidInput(
            "action.env missing GL_FH_ACTION".to_string(),
        )),
    }
}

/// Read and parse a bounded regular `action.env` file (`O_NOFOLLOW | O_CLOEXEC`).
pub fn load_action_env(path: &Path) -> Result<FlashHelperConfig, OptionA2Error> {
    let sym = std::fs::symlink_metadata(path)
        .map_err(|e| OptionA2Error::Io(format!("lstat {}: {e}", path.display())))?;
    if sym.file_type().is_symlink() {
        return Err(OptionA2Error::InvalidInput(format!(
            "refusing symlink action.env: {}",
            path.display()
        )));
    }
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(crate::os_o_nofollow() | crate::os_o_cloexec())
        .open(path)
        .map_err(|e| OptionA2Error::Io(format!("open {}: {e}", path.display())))?;
    let meta = file
        .metadata()
        .map_err(|e| OptionA2Error::Io(format!("fstat {}: {e}", path.display())))?;
    if !meta.file_type().is_file() || meta.len() > MAX_ACTION_ENV_BYTES {
        return Err(OptionA2Error::InvalidInput(format!(
            "action.env {} must be a regular file <= {MAX_ACTION_ENV_BYTES} bytes",
            path.display()
        )));
    }
    let mut buf = Vec::with_capacity(meta.len() as usize);
    file.take(MAX_ACTION_ENV_BYTES + 1)
        .read_to_end(&mut buf)
        .map_err(|e| OptionA2Error::Io(format!("read {}: {e}", path.display())))?;
    if buf.len() as u64 > MAX_ACTION_ENV_BYTES {
        return Err(OptionA2Error::InvalidInput(format!(
            "action.env {} grew beyond {MAX_ACTION_ENV_BYTES} bytes",
            path.display()
        )));
    }
    let text = std::str::from_utf8(&buf)
        .map_err(|e| OptionA2Error::InvalidInput(format!("non-UTF-8 action.env: {e}")))?;
    parse_action_env(text)
}

/// Execute a validated [`FlashHelperConfig`] directly in-process against `target`.
pub fn execute_flash_helper_action(
    cfg: &FlashHelperConfig,
    target: &Path,
    auth: WriteSafetyAuth,
) -> Result<FlashHelperExecReport, OptionA2Error> {
    match cfg {
        FlashHelperConfig::Uninstall {
            factory_sector0_path,
            restore_erased_fill,
            expected_stock_sha256,
        } => {
            let rep = revert_to_factory(
                target,
                factory_sector0_path,
                &RevertOptions {
                    expected_stock_sha256: *expected_stock_sha256,
                    restore_erased_fill: *restore_erased_fill,
                    dry_run: false,
                    auth,
                },
            )?;
            Ok(FlashHelperExecReport {
                action: "uninstall",
                detail: format!(
                    "factory_sector0_sha256={} stock_1_7788_sha256={} restored_erased_fill={}",
                    rep.factory_sector0_sha256,
                    rep.stock_protected_sha256,
                    usize::from(rep.restored_erased_fill),
                ),
            })
        }
        FlashHelperConfig::Update {
            factory_sector0_path,
            kernel_path,
            expected_kernel_sha256,
            initramfs_path,
            expected_initramfs_sha256,
            cmdline,
            embed_stock_cpio,
            expected_stock_sha256,
        } => {
            if let Some(ir_path) = initramfs_path {
                let rep = install_split_toob(
                    target,
                    kernel_path,
                    ir_path,
                    factory_sector0_path,
                    &SplitInstallOptions {
                        cmdline: cmdline.clone(),
                        expected_stock_sha256: *expected_stock_sha256,
                        expected_kernel_sha256: Some(*expected_kernel_sha256),
                        expected_initramfs_sha256: *expected_initramfs_sha256,
                        embed_stock_cpio: *embed_stock_cpio,
                        backup_stock_out: None,
                        allow_upgrade_from_option_a2: true,
                        require_clean_canvas: true,
                        stage_a_only: false,
                        dry_run: false,
                        auth,
                    },
                )?;
                Ok(FlashHelperExecReport {
                    action: "update",
                    detail: format!(
                        "layout=split-toob kernel_sha256={} initrd_sha256={} new_sector0_sha256={} stock_1_7788_sha256={} embedded_stock={}",
                        rep.kernel_sha256,
                        rep.initrd_total_sha256,
                        rep.new_sector0_sha256,
                        rep.stock_protected_sha256,
                        usize::from(rep.embedded_stock_cpio),
                    ),
                })
            } else {
                let rep = install_option_a2(
                    target,
                    kernel_path,
                    factory_sector0_path,
                    &InstallOptions {
                        cmdline: cmdline.clone(),
                        expected_stock_sha256: *expected_stock_sha256,
                        expected_zimage_sha256: Some(*expected_kernel_sha256),
                        allow_upgrade_from_option_a2: true,
                        stage_a_only: false,
                        dry_run: false,
                        auth,
                    },
                )?;
                Ok(FlashHelperExecReport {
                    action: "update",
                    detail: format!(
                        "layout=single-toob zimage_sha256={} new_sector0_sha256={} stock_1_7788_sha256={}",
                        rep.zimage_sha256,
                        rep.new_sector0_sha256,
                        rep.stock_protected_sha256,
                    ),
                })
            }
        }
    }
}

/// Return `true` iff this process was invoked directly as Stock 3.0.35 PID 1 via
/// `rdinit=/gl-flash-helper` (basename `gl-flash-helper` AND Linux `getpid() == 1`).
pub fn should_auto_run_pid1(argv0: Option<&str>) -> bool {
    let Some(a0) = argv0 else {
        return false;
    };
    let base = Path::new(a0)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("");
    if base != "gl-flash-helper" {
        return false;
    }
    #[cfg(target_os = "linux")]
    {
        // SAFETY: POSIX `getpid()` has no preconditions and always succeeds.
        unsafe { linux_sys::getpid() == 1 }
    }
    #[cfg(not(target_os = "linux"))]
    {
        false
    }
}

/// Relative paths of Stock Mazda Connect's FlashFX block modules in exact dependency order:
/// `ffxos.ko` (`depends=`) -> `flashfx.ko` (`depends=ffxos`) -> `ffxblk.ko` (`depends=flashfx`).
pub const FLASHFX_MODULE_REL_PATHS: [&str; 3] = [
    "kernel/datalight/ffxos/ffxos.ko",
    "kernel/datalight/flashfx/flashfx.ko",
    "kernel/datalight/ffxblk/ffxblk.ko",
];

/// Resolve Stock's 3 FlashFX `.ko` module paths under `modules_root` (`/lib/modules`), checking:
/// 1. `<modules_root>/<osrelease>/kernel/datalight/...`
/// 2. `<modules_root>/3.0.35/kernel/datalight/...` (handles `-localversion` kernel suffixes)
/// 3. Deterministic sorted scan of `<modules_root>/*` for any firmware revision directory that
///    contains all 3 non-symlink regular `.ko` files.
pub fn resolve_flashfx_module_paths(modules_root: &Path, osrelease: &str) -> Vec<PathBuf> {
    let has_all_mods = |base: &Path| -> Option<Vec<PathBuf>> {
        let mut paths = Vec::with_capacity(FLASHFX_MODULE_REL_PATHS.len());
        for rel in FLASHFX_MODULE_REL_PATHS {
            let p = base.join(rel);
            let meta = std::fs::symlink_metadata(&p).ok()?;
            if !meta.file_type().is_file() {
                return None;
            }
            paths.push(p);
        }
        Some(paths)
    };

    let primary = modules_root.join(osrelease);
    if let Some(found) = has_all_mods(&primary) {
        return found;
    }
    if osrelease != "3.0.35" {
        let fallback_3035 = modules_root.join("3.0.35");
        if let Some(found) = has_all_mods(&fallback_3035) {
            return found;
        }
    }
    if let Ok(rd) = std::fs::read_dir(modules_root) {
        let mut entries: Vec<PathBuf> = rd
            .filter_map(|e| e.ok())
            .filter(|e| e.file_type().ok().is_some_and(|ft| ft.is_dir()))
            .map(|e| e.path())
            .collect();
        entries.sort();
        for dir in entries {
            if let Some(found) = has_all_mods(&dir) {
                return found;
            }
        }
    }
    FLASHFX_MODULE_REL_PATHS
        .iter()
        .map(|rel| primary.join(rel))
        .collect()
}

/// Execute the full Stock 3.0.35 PID-1 clean-room Flash-Helper sequence on Linux.
#[cfg(target_os = "linux")]
pub fn run_as_pid1() -> ! {
    use std::ffi::CString;
    use std::os::unix::fs::FileTypeExt;
    use std::time::Duration;

    let _ = std::fs::create_dir_all("/proc");
    let _ = std::fs::create_dir_all("/sys");
    let _ = std::fs::create_dir_all("/dev");

    linux_sys::mount_fs("none", "/proc", "proc", "");
    linux_sys::mount_fs("none", "/sys", "sysfs", "");
    linux_sys::mount_fs("none", "/dev", "devtmpfs", "size=8M");
    linux_sys::attach_console();

    println!("GL_FLASH_HELPER_START: pid=1");

    // Match Stock `/init` (`0x8c1c`): trigger deferred platform device init before loading FlashFX.
    let _ = std::fs::write("/proc/deferred_init", b"1");

    let release = std::fs::read_to_string("/proc/sys/kernel/osrelease")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "3.0.35".to_string());

    // Exact verified dependency order from Stock 74.00.324A initrd `/init`:
    // ffxos.ko (depends=) -> flashfx.ko (depends=ffxos) -> ffxblk.ko (depends=flashfx).
    let mods = resolve_flashfx_module_paths(Path::new("/lib/modules"), &release);
    let mut mod_err: Option<String> = None;
    for mpath in &mods {
        if let Err(e) = linux_sys::insmod_file(mpath) {
            mod_err = Some(format!("insmod {}: {e}", mpath.display()));
            break;
        }
        println!("GL_FLASH_HELPER_INSMOD_OK: {}", mpath.display());
    }

    if let Some(err) = mod_err {
        eprintln!("GL_FLASH_HELPER_FAIL: {err}");
        linux_sys::sync_and_reboot();
    }

    // Wait up to 5 s for `/dev/ffx00` (with SYS_mknodat fallback from `/sys/block/ffx00/dev`).
    let ffx_path = Path::new("/dev/ffx00");
    let mut ffx_ready = false;
    for _ in 0..50 {
        if let Ok(m) = std::fs::symlink_metadata(ffx_path)
            && m.file_type().is_block_device()
        {
            ffx_ready = true;
            break;
        }
        if let Ok(dev_txt) = std::fs::read_to_string("/sys/block/ffx00/dev")
            && let Some((maj_s, min_s)) = dev_txt.trim().split_once(':')
            && let (Ok(maj), Ok(min)) = (maj_s.parse::<u32>(), min_s.parse::<u32>())
            && let Ok(cpath) = CString::new("/dev/ffx00")
        {
            linux_sys::mknod_blk(&cpath, maj, min);
        }
        std::thread::sleep(Duration::from_millis(100));
    }

    if !ffx_ready {
        eprintln!("GL_FLASH_HELPER_FAIL: /dev/ffx00 did not appear within 5 s");
        linux_sys::sync_and_reboot();
    }

    let auth = WriteSafetyAuth {
        allow_regular_file: false,
        human_signoff_and_backup: true,
        confirmed_device_size: Some(FFX00_TOTAL_BYTES),
    };

    match load_action_env(Path::new(DEFAULT_ACTION_ENV_PATH))
        .and_then(|cfg| execute_flash_helper_action(&cfg, ffx_path, auth))
    {
        Ok(rep) => {
            println!("GL_FLASH_HELPER_OK: action={} {}", rep.action, rep.detail);
        }
        Err(e) => {
            eprintln!("GL_FLASH_HELPER_FAIL: {e}");
        }
    }

    linux_sys::sync_and_reboot();
}

#[cfg(target_os = "linux")]
mod linux_sys {
    use std::ffi::{CString, c_char, c_int, c_long, c_ulong, c_void};
    use std::path::Path;
    use std::time::Duration;

    const O_RDWR: c_int = 2;
    const S_IFCHR: u32 = 0o020_000;
    const S_IFBLK: u32 = 0o060_000;
    const AT_FDCWD: c_int = -100;
    const EEXIST: i32 = 17;
    const LINUX_REBOOT_CMD_RESTART: c_int = 0x0123_4567;

    #[cfg(target_arch = "arm")]
    const SYS_INIT_MODULE: c_long = 128;
    #[cfg(target_arch = "x86_64")]
    const SYS_INIT_MODULE: c_long = 175;
    #[cfg(target_arch = "aarch64")]
    const SYS_INIT_MODULE: c_long = 105;

    #[cfg(target_arch = "arm")]
    const SYS_MKNODAT: c_long = 324;
    #[cfg(target_arch = "x86_64")]
    const SYS_MKNODAT: c_long = 259;
    #[cfg(target_arch = "aarch64")]
    const SYS_MKNODAT: c_long = 33;

    unsafe extern "C" {
        pub(super) fn getpid() -> c_int;
        fn mount(
            source: *const c_char,
            target: *const c_char,
            fstype: *const c_char,
            flags: c_ulong,
            data: *const c_void,
        ) -> c_int;
        fn open(path: *const c_char, oflag: c_int, ...) -> c_int;
        fn dup2(oldfd: c_int, newfd: c_int) -> c_int;
        fn close(fd: c_int) -> c_int;
        fn sync();
        fn reboot(cmd: c_int) -> c_int;
        fn syscall(num: c_long, ...) -> c_long;
    }

    #[inline]
    fn encode_linux_dev(major: u32, minor: u32) -> c_ulong {
        let v = (minor & 0xff) | ((major & 0xfff) << 8) | ((minor & !0xff) << 12);
        v as c_ulong
    }

    pub(super) fn mount_fs(source: &str, target: &str, fstype: &str, data: &str) {
        let Ok(c_src) = CString::new(source) else {
            return;
        };
        let Ok(c_tgt) = CString::new(target) else {
            return;
        };
        let Ok(c_fs) = CString::new(fstype) else {
            return;
        };
        let Ok(c_data) = CString::new(data) else {
            return;
        };
        // SAFETY: All pointers are valid NUL-terminated CStrings for the duration of the call.
        unsafe {
            let _ = mount(
                c_src.as_ptr(),
                c_tgt.as_ptr(),
                c_fs.as_ptr(),
                0,
                c_data.as_ptr().cast::<c_void>(),
            );
        }
    }

    pub(super) fn mknod_blk(path: &CString, major: u32, minor: u32) {
        let mode: c_ulong = (S_IFBLK | 0o600) as c_ulong;
        let dev = encode_linux_dev(major, minor);
        // SAFETY: Valid AT_FDCWD + NUL-terminated path + kernel-encoded dev_t.
        unsafe {
            let _ = syscall(SYS_MKNODAT, AT_FDCWD as c_long, path.as_ptr(), mode, dev);
        }
    }

    pub(super) fn attach_console() {
        let Ok(c_console) = CString::new("/dev/console") else {
            return;
        };
        // SAFETY: NUL-terminated path, creates /dev/console (5,1) only if absent.
        unsafe {
            let mut fd = open(c_console.as_ptr(), O_RDWR);
            if fd < 0 {
                let mode: c_ulong = (S_IFCHR | 0o600) as c_ulong;
                let dev = encode_linux_dev(5, 1);
                let _ = syscall(
                    SYS_MKNODAT,
                    AT_FDCWD as c_long,
                    c_console.as_ptr(),
                    mode,
                    dev,
                );
                fd = open(c_console.as_ptr(), O_RDWR);
            }
            if fd >= 0 {
                let _ = dup2(fd, 0);
                let _ = dup2(fd, 1);
                let _ = dup2(fd, 2);
                if fd > 2 {
                    let _ = close(fd);
                }
            }
        }
    }

    pub(super) fn insmod_file(path: &Path) -> Result<(), String> {
        use std::fs::OpenOptions;
        use std::io::Read;
        use std::os::unix::fs::OpenOptionsExt;

        const MAX_KO_BYTES: u64 = 2 * 1024 * 1024;
        let sym = std::fs::symlink_metadata(path).map_err(|e| format!("lstat failed: {e}"))?;
        if sym.file_type().is_symlink() {
            return Err("refusing symlink kernel module".to_string());
        }
        let file = OpenOptions::new()
            .read(true)
            .custom_flags(crate::os_o_nofollow() | crate::os_o_cloexec())
            .open(path)
            .map_err(|e| format!("open failed: {e}"))?;
        let meta = file.metadata().map_err(|e| format!("fstat failed: {e}"))?;
        if !meta.file_type().is_file() || meta.len() == 0 || meta.len() > MAX_KO_BYTES {
            return Err(format!(
                "module must be a regular file in 1..={MAX_KO_BYTES} bytes"
            ));
        }
        let mut bytes = Vec::with_capacity(meta.len() as usize);
        file.take(MAX_KO_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(|e| format!("read failed: {e}"))?;
        if bytes.len() as u64 > MAX_KO_BYTES {
            return Err(format!("module grew beyond {MAX_KO_BYTES} bytes"));
        }
        let empty = CString::new("").unwrap();
        // SAFETY: `bytes` stays alive across `SYS_init_module` and `empty` is NUL-terminated.
        let rc = unsafe {
            syscall(
                SYS_INIT_MODULE,
                bytes.as_ptr(),
                bytes.len() as c_ulong,
                empty.as_ptr(),
            )
        };
        if rc == 0 {
            return Ok(());
        }
        let err = std::io::Error::last_os_error();
        if err.raw_os_error() == Some(EEXIST) {
            return Ok(());
        }
        Err(format!("SYS_init_module failed: {err}"))
    }

    pub(super) fn sync_and_reboot() -> ! {
        // SAFETY: Standard Linux sync() + reboot(LINUX_REBOOT_CMD_RESTART) as PID 1.
        unsafe {
            sync();
            sync();
        }
        std::thread::sleep(Duration::from_millis(250));
        unsafe {
            let _ = reboot(LINUX_REBOOT_CMD_RESTART);
        }
        let _ = std::fs::write("/proc/sysrq-trigger", b"b");
        loop {
            std::thread::sleep(Duration::from_secs(10));
        }
    }
}
