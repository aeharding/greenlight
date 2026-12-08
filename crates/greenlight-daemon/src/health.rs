// SPDX-License-Identifier: GPL-3.0-or-later
//! Atomic Guest Health Gate for `mzd-kit` (`/run/mzd/healthy`, `PROTOCOL_V1.md` §1).
//!
//! Atomically publishes `<MZD_RUN_DIR>/healthy` (default `/run/mzd/healthy`) via sibling temp
//! file + `fsync` + `rename` + dir `fsync` (with `O_NOFOLLOW` symlink fail-closed) once DRM/KMS
//! Frame 0 has physically swapped to glass. Also mirrors `/run/greenlight/healthy` when that
//! legacy runtime directory exists so `settle-boot.sh` and early WDI handoff work seamlessly.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

/// Canonical Layer-2 readiness sentinel (`$MZD_RUN_DIR/healthy`, default `/run/mzd/healthy`).
pub fn default_health_path() -> PathBuf {
    mzd_protocol::runtime_dir().join(mzd_protocol::HEALTHY_FILE)
}

/// Fail-closed readiness tracker publishing `/run/mzd/healthy` exactly once after Frame 0 swap.
#[derive(Debug, Clone)]
pub struct DaemonHealthGate {
    path: PathBuf,
    legacy_mirror: Option<PathBuf>,
    drm_painted: bool,
    mode: &'static str,
    published: bool,
}

impl Default for DaemonHealthGate {
    fn default() -> Self {
        let primary = default_health_path();
        let legacy = PathBuf::from("/run/greenlight/healthy");
        let legacy_mirror = (primary != legacy).then_some(legacy);
        Self {
            path: primary,
            legacy_mirror,
            drm_painted: false,
            mode: "uninitialized",
            published: false,
        }
    }
}

impl DaemonHealthGate {
    #[cfg(test)]
    pub fn new(path: impl Into<PathBuf>) -> Self {
        Self {
            path: path.into(),
            legacy_mirror: None,
            drm_painted: false,
            mode: "uninitialized",
            published: false,
        }
    }

    /// Remove any stale health marker on startup so a prior crash never falsely settles boot.
    pub fn clear_stale(&mut self) {
        self.published = false;
        let _ = fs::remove_file(&self.path);
        if let Some(ref legacy) = self.legacy_mirror {
            let _ = fs::remove_file(legacy);
        }
    }

    pub fn mark_drm_painted(&mut self, mode: &'static str) {
        self.drm_painted = true;
        self.mode = mode;
    }

    pub fn is_published(&self) -> bool {
        self.published
    }

    /// Publish health sentinel once Frame 0 has painted AND `mzdd` is reachable (`hal_ready`).
    pub fn evaluate_and_publish(&mut self, hal_ready: bool) -> io::Result<bool> {
        if self.published || !self.drm_painted || !hal_ready {
            return Ok(false);
        }
        write_atomic_health_file(&self.path, self.mode)?;
        if let Some(ref legacy) = self.legacy_mirror
            && legacy.parent().is_some_and(|p| p.is_dir())
        {
            let _ = write_atomic_health_file(legacy, self.mode);
        }
        self.published = true;
        Ok(true)
    }
}

pub fn write_atomic_health_file(path: &Path, mode: &str) -> io::Result<()> {
    let parent = path.parent().ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "health stamp path must have a parent directory",
        )
    })?;
    fs::create_dir_all(parent)?;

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

    let body = format!("status=healthy\nguest=greenlight\nmode={mode}\n");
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
        let dir = PathBuf::from(format!(
            "/tmp/gl-health-{tag}-{}-{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn health_gate_requires_drm_and_hal_ready_and_publishes_once() {
        let dir = temp_test_dir("gate");
        let path = dir.join("healthy");
        let mut gate = DaemonHealthGate::new(&path);

        fs::write(&path, "status=healthy\n").unwrap();
        gate.clear_stale();
        assert!(!path.exists());

        assert!(!gate.evaluate_and_publish(true).unwrap());
        assert!(!path.exists());

        gate.mark_drm_painted("kodo_gles2");
        assert!(!gate.evaluate_and_publish(false).unwrap());
        assert!(!path.exists());

        assert!(gate.evaluate_and_publish(true).unwrap());
        assert!(gate.is_published());
        let text = fs::read_to_string(&path).unwrap();
        assert!(text.contains("status=healthy\n"));
        assert!(text.contains("guest=greenlight\n"));
        assert!(text.contains("mode=kodo_gles2\n"));

        assert!(!gate.evaluate_and_publish(true).unwrap());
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
        let err = gate.evaluate_and_publish(true).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::InvalidInput);
        assert_eq!(fs::read_to_string(&decoy).unwrap(), "untouched");

        let _ = fs::remove_dir_all(&dir);
    }
}
