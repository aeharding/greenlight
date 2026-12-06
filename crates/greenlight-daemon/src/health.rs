//! Atomic Daemon Health Gate for `greenlight-boot settle` (Issue #26).
//!
//! Ensures `greenlight-boot settle --boot-dir /mnt/cmuboot` ONLY marks a boot as healthy
//! once **all three** runtime health invariants are proven live:
//! 1. DRM/KMS scanout has physically painted and flipped at least one frame (`drm_painted`).
//! 2. Renesas VIP SPI link has received at least one live ACK (`vip_acks > 0`).
//! 3. External hardware watchdog (`DO_WDI`) has been kicked at least once (`wdi_kicks > 0`).
//!
//! If any of those invariants fails (e.g. broken kernel, black screen, dead VIP SPI bus),
//! `/run/greenlight/healthy` is never written and `max_unsettled_boots = 2` safely falls
//! back to stock Mazda Connect after 2 failed boots.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

/// Default runtime readiness stamp consumed by `/etc/greenlight/init/settle-boot.sh`.
pub const DEFAULT_HEALTH_PATH: &str = "/run/greenlight/healthy";

/// Fail-closed readiness tracker that atomically publishes [`DEFAULT_HEALTH_PATH`] once
/// DRM/KMS scanout, Renesas VIP heartbeat ACKs, and `DO_WDI` kicks are all verified live.
#[derive(Debug, Clone)]
pub struct DaemonHealthGate {
    path: PathBuf,
    drm_painted: bool,
    mode: &'static str,
    published: bool,
}

impl Default for DaemonHealthGate {
    fn default() -> Self {
        Self::new(DEFAULT_HEALTH_PATH)
    }
}

impl DaemonHealthGate {
    pub fn new(path: impl Into<PathBuf>) -> Self {
        Self {
            path: path.into(),
            drm_painted: false,
            mode: "uninitialized",
            published: false,
        }
    }

    /// Remove any stale health marker on daemon startup so a prior crash or warm restart
    /// can never falsely satisfy `settle-boot.sh`.
    pub fn clear_stale(&mut self) {
        self.published = false;
        let _ = fs::remove_file(&self.path);
    }

    /// Record that DRM/KMS modeset and initial frame presentation succeeded.
    pub fn mark_drm_painted(&mut self, mode: &'static str) {
        self.drm_painted = true;
        self.mode = mode;
    }

    pub fn mode(&self) -> &'static str {
        self.mode
    }

    pub fn is_published(&self) -> bool {
        self.published
    }

    /// Evaluate all three health preconditions; if healthy and not yet published,
    /// atomically write the health stamp via sibling temp file + `fsync` + `rename` + dir `fsync`.
    ///
    /// Returns `Ok(true)` on the single transition from unhealthy -> published, `Ok(false)`
    /// when not yet ready or already published, and `Err` on filesystem/symlink violations.
    pub fn evaluate_and_publish(&mut self, vip_acks: u64, wdi_kicks: u64) -> io::Result<bool> {
        if self.published || !self.drm_painted || vip_acks == 0 || wdi_kicks == 0 {
            return Ok(false);
        }

        write_atomic_health_file(&self.path, self.mode, vip_acks, wdi_kicks)?;
        self.published = true;
        Ok(true)
    }
}

fn write_atomic_health_file(
    path: &Path,
    mode: &str,
    vip_acks: u64,
    wdi_kicks: u64,
) -> io::Result<()> {
    let parent = path.parent().ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "health stamp path must have a parent directory",
        )
    })?;
    fs::create_dir_all(parent)?;

    // Refuse symlinked parent directory or target file (fail-closed).
    if fs::symlink_metadata(parent)?.file_type().is_symlink() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "health stamp parent directory must not be a symlink",
        ));
    }
    if let Ok(meta) = fs::symlink_metadata(path)
        && meta.file_type().is_symlink()
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "health stamp target must not be a symlink",
        ));
    }

    let file_name = path
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid health filename"))?;
    let tmp_path = parent.join(format!(".{file_name}.tmp.{}", std::process::id()));
    let _ = fs::remove_file(&tmp_path);

    let mut opts = OpenOptions::new();
    opts.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o644);
        #[cfg(target_os = "linux")]
        opts.custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC);
    }

    let body = format!(
        "status=healthy\nmode={mode}\nvip_acks={vip_acks}\nwdi_kicks={wdi_kicks}\n"
    );

    let write_res = (|| -> io::Result<()> {
        let mut f = opts.open(&tmp_path)?;
        f.write_all(body.as_bytes())?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(e) = write_res {
        let _ = fs::remove_file(&tmp_path);
        return Err(e);
    }

    if let Err(e) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(e);
    }

    if let Ok(dir) = fs::File::open(parent) {
        let _ = dir.sync_all();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn temp_test_dir(tag: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "gl-health-{tag}-{}-{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn health_gate_requires_all_three_invariants_and_publishes_once() {
        let dir = temp_test_dir("gate");
        let path = dir.join("healthy");
        let mut gate = DaemonHealthGate::new(&path);

        // Pre-clear removes any stale marker
        fs::write(&path, "status=healthy\n").unwrap();
        gate.clear_stale();
        assert!(!path.exists());

        // Missing DRM paint -> must NOT publish even with VIP + WDI alive
        assert!(!gate.evaluate_and_publish(10, 5).unwrap());
        assert!(!path.exists());

        gate.mark_drm_painted("kodo_gles2");

        // Missing VIP ACKs -> must NOT publish
        assert!(!gate.evaluate_and_publish(0, 5).unwrap());
        assert!(!path.exists());

        // Missing WDI kicks -> must NOT publish
        assert!(!gate.evaluate_and_publish(10, 0).unwrap());
        assert!(!path.exists());

        // All 3 satisfied -> atomic publish succeeds once
        assert!(gate.evaluate_and_publish(4, 2).unwrap());
        assert!(gate.is_published());
        let text = fs::read_to_string(&path).unwrap();
        assert!(text.contains("status=healthy\n"));
        assert!(text.contains("mode=kodo_gles2\n"));
        assert!(text.contains("vip_acks=4\n"));
        assert!(text.contains("wdi_kicks=2\n"));

        // Subsequent calls are idempotent no-ops
        assert!(!gate.evaluate_and_publish(99, 50).unwrap());

        let _ = fs::remove_dir_all(&dir);
    }

    #[cfg(unix)]
    #[test]
    fn health_gate_rejects_symlink_target() {
        use std::os::unix::fs::symlink;
        let dir = temp_test_dir("symlink");
        let decoy = dir.join("decoy");
        let link = dir.join("healthy");
        fs::write(&decoy, "untouched").unwrap();
        symlink(&decoy, &link).unwrap();

        let mut gate = DaemonHealthGate::new(&link);
        gate.mark_drm_painted("cpu_drm");
        let err = gate.evaluate_and_publish(1, 1).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidInput);
        assert_eq!(fs::read_to_string(&decoy).unwrap(), "untouched");

        let _ = fs::remove_dir_all(&dir);
    }
}
