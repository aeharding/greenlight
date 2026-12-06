//! Adapter #1 (`docs/wireless-android-auto.md` §7): OpenSSL 3.x `BIO_s_mem()` `AapCipher`.
//!
//! Dynamically loads `libssl.so.3` / `libcrypto.so.3` (already shipped on the Mazda Gen-1
//! CMU image) via `libc::dlopen` so `greenlight-daemon` adds ZERO external C/Rust crate
//! dependencies and never fails startup on minimal systems where Android Auto is disabled.
//!
//! Security & 1 GiB CMU invariants:
//! - Enforces TLS 1.2 (`TLS1_2_VERSION = 0x0303`) with `SSL_OP_NO_COMPRESSION` matching
//!   Android Auto Gearhead's in-band `CTRL_SSL_HANDSHAKE (0x0003)` protocol.
//! - Loads PEM certificates and private keys via `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`
//!   regular-file checks capped at `64 KiB`, verifies key/cert match (`SSL_CTX_check_private_key`),
//!   and volatile-zeroizes private-key PEM bytes immediately after parsing.
//! - Bounds both `BIO_read` handshake/ciphertext drains (`MAX_HANDSHAKE_OUTPUT_BYTES`) and
//!   `SSL_read` decrypted output (`MAX_DECRYPTED_OUTPUT_BYTES`) to prevent TLS record amplification.
//! - Strict OpenSSL ownership: `SSL_set_bio` transfers `rbio`/`wbio` ownership to `SSL*`,
//!   `SSL_CTX_ctrl(SSL_CTRL_EXTRA_CHAIN_CERT)` transfers chain `X509*` ownership on success,
//!   and `Drop` releases `SSL*` and `SSL_CTX*` exactly once with zero leaks or double-frees.

use greenlight_aa::{AapCipher, FrameError, frame::MAX_WIRE_FRAME_LEN};
use std::ffi::{CStr, CString, c_char, c_int, c_long, c_void};
use std::fs::File;
use std::io::Read;
use std::os::unix::ffi::OsStrExt;
use std::os::unix::io::FromRawFd;
use std::path::Path;
use std::ptr;
use std::sync::OnceLock;
use std::sync::atomic::{Ordering, compiler_fence};

/// Hard cap for a PEM certificate chain or private key file (`64 KiB`).
pub const MAX_PEM_FILE_BYTES: usize = 64 * 1024;
/// Hard cap for a single handshake step's outgoing TLS flight (`64 KiB`).
const MAX_HANDSHAKE_OUTPUT_BYTES: usize = 64 * 1024;
/// Hard cap for decrypted bytes returned by one `AapCipher::decrypt` call (`64 KiB`).
const MAX_DECRYPTED_OUTPUT_BYTES: usize = 64 * 1024;
/// Hard cap on queued unread bytes inside OpenSSL `rbio` (`128 KiB`, P2-1 defense-in-depth).
const MAX_RBIO_PENDING_BYTES: usize = 128 * 1024;

// OpenSSL 3.x ABI constants verified against `/usr/include/openssl/ssl.h` & `tls1.h`
const SSL_VERIFY_NONE: c_int = 0x00;
const SSL_ERROR_WANT_READ: c_int = 2;
const SSL_ERROR_WANT_WRITE: c_int = 3;
const SSL_ERROR_ZERO_RETURN: c_int = 6;

const SSL_CTRL_EXTRA_CHAIN_CERT: c_int = 14;
const SSL_CTRL_SET_MIN_PROTO_VERSION: c_int = 123;
const SSL_CTRL_SET_MAX_PROTO_VERSION: c_int = 124;
const TLS1_2_VERSION: c_long = 0x0303;
const SSL_OP_NO_COMPRESSION: u64 = 1u64 << 17;

#[repr(C)]
struct SslMethod {
    _private: [u8; 0],
}
#[repr(C)]
struct SslCtx {
    _private: [u8; 0],
}
#[repr(C)]
struct Ssl {
    _private: [u8; 0],
}
#[repr(C)]
struct BioMethod {
    _private: [u8; 0],
}
#[repr(C)]
struct Bio {
    _private: [u8; 0],
}
#[repr(C)]
struct X509 {
    _private: [u8; 0],
}
#[repr(C)]
struct EvpPkey {
    _private: [u8; 0],
}

type FnTlsMethod = unsafe extern "C" fn() -> *const SslMethod;
type FnSslCtxNew = unsafe extern "C" fn(*const SslMethod) -> *mut SslCtx;
type FnSslCtxFree = unsafe extern "C" fn(*mut SslCtx);
type FnSslCtxCtrl = unsafe extern "C" fn(*mut SslCtx, c_int, c_long, *mut c_void) -> c_long;
type FnSslCtxSetOptions = unsafe extern "C" fn(*mut SslCtx, u64) -> u64;
type FnSslCtxSetVerify = unsafe extern "C" fn(*mut SslCtx, c_int, *const c_void);
type FnSslCtxUseCertificate = unsafe extern "C" fn(*mut SslCtx, *mut X509) -> c_int;
type FnSslCtxUsePrivateKey = unsafe extern "C" fn(*mut SslCtx, *mut EvpPkey) -> c_int;
type FnSslCtxCheckPrivateKey = unsafe extern "C" fn(*const SslCtx) -> c_int;
type FnSslNew = unsafe extern "C" fn(*mut SslCtx) -> *mut Ssl;
type FnSslFree = unsafe extern "C" fn(*mut Ssl);
type FnSslSetBio = unsafe extern "C" fn(*mut Ssl, *mut Bio, *mut Bio);
type FnSslSetState = unsafe extern "C" fn(*mut Ssl);
type FnSslDoHandshake = unsafe extern "C" fn(*mut Ssl) -> c_int;
type FnSslIsInitFinished = unsafe extern "C" fn(*const Ssl) -> c_int;
type FnSslRead = unsafe extern "C" fn(*mut Ssl, *mut c_void, c_int) -> c_int;
type FnSslWrite = unsafe extern "C" fn(*mut Ssl, *const c_void, c_int) -> c_int;
type FnSslGetError = unsafe extern "C" fn(*const Ssl, c_int) -> c_int;

type FnBioSMem = unsafe extern "C" fn() -> *const BioMethod;
type FnBioNew = unsafe extern "C" fn(*const BioMethod) -> *mut Bio;
type FnBioNewMemBuf = unsafe extern "C" fn(*const c_void, c_int) -> *mut Bio;
type FnBioFree = unsafe extern "C" fn(*mut Bio) -> c_int;
type FnBioRead = unsafe extern "C" fn(*mut Bio, *mut c_void, c_int) -> c_int;
type FnBioWrite = unsafe extern "C" fn(*mut Bio, *const c_void, c_int) -> c_int;
type FnBioCtrlPending = unsafe extern "C" fn(*mut Bio) -> usize;
type FnPemReadBioX509 =
    unsafe extern "C" fn(*mut Bio, *mut *mut X509, *const c_void, *mut c_void) -> *mut X509;
type FnPemReadBioPrivateKey =
    unsafe extern "C" fn(*mut Bio, *mut *mut EvpPkey, *const c_void, *mut c_void) -> *mut EvpPkey;
type FnX509Free = unsafe extern "C" fn(*mut X509);
type FnEvpPkeyFree = unsafe extern "C" fn(*mut EvpPkey);
type FnErrGetError = unsafe extern "C" fn() -> libc::c_ulong;
type FnErrErrorStringN = unsafe extern "C" fn(libc::c_ulong, *mut c_char, usize);

struct OpenSslApi {
    _ssl_handle: *mut c_void,
    _crypto_handle: *mut c_void,
    tls_client_method: FnTlsMethod,
    #[cfg(test)]
    tls_server_method: FnTlsMethod,
    ssl_ctx_new: FnSslCtxNew,
    ssl_ctx_free: FnSslCtxFree,
    ssl_ctx_ctrl: FnSslCtxCtrl,
    ssl_ctx_set_options: FnSslCtxSetOptions,
    ssl_ctx_set_verify: FnSslCtxSetVerify,
    ssl_ctx_use_certificate: FnSslCtxUseCertificate,
    ssl_ctx_use_private_key: FnSslCtxUsePrivateKey,
    ssl_ctx_check_private_key: FnSslCtxCheckPrivateKey,
    ssl_new: FnSslNew,
    ssl_free: FnSslFree,
    ssl_set_bio: FnSslSetBio,
    ssl_set_connect_state: FnSslSetState,
    #[cfg(test)]
    ssl_set_accept_state: FnSslSetState,
    ssl_do_handshake: FnSslDoHandshake,
    ssl_is_init_finished: FnSslIsInitFinished,
    ssl_read: FnSslRead,
    ssl_write: FnSslWrite,
    ssl_get_error: FnSslGetError,
    bio_s_mem: FnBioSMem,
    bio_new: FnBioNew,
    bio_new_mem_buf: FnBioNewMemBuf,
    bio_free: FnBioFree,
    bio_read: FnBioRead,
    bio_write: FnBioWrite,
    bio_ctrl_pending: FnBioCtrlPending,
    pem_read_bio_x509: FnPemReadBioX509,
    pem_read_bio_private_key: FnPemReadBioPrivateKey,
    x509_free: FnX509Free,
    evp_pkey_free: FnEvpPkeyFree,
    err_get_error: FnErrGetError,
    err_error_string_n: FnErrErrorStringN,
}

// SAFETY: `OpenSslApi` stores immutable resolved function pointers and process-lifetime `dlopen`
// handles loaded once inside a `OnceLock`.
unsafe impl Send for OpenSslApi {}
unsafe impl Sync for OpenSslApi {}

static OPENSSL_API: OnceLock<Result<OpenSslApi, String>> = OnceLock::new();

unsafe fn dlopen_first(candidates: &[&str]) -> Option<*mut c_void> {
    for &name in candidates {
        let Ok(cname) = CString::new(name) else {
            continue;
        };
        let handle = unsafe { libc::dlopen(cname.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if !handle.is_null() {
            return Some(handle);
        }
    }
    None
}

unsafe fn load_sym<T: Copy>(handle: *mut c_void, name: &str) -> Result<T, String> {
    let cname = CString::new(name).map_err(|_| format!("invalid symbol name: {name}"))?;
    let ptr = unsafe { libc::dlsym(handle, cname.as_ptr()) };
    if ptr.is_null() {
        return Err(format!("OpenSSL symbol missing: {name}"));
    }
    // SAFETY: Caller specifies exact C function pointer signature matching OpenSSL 3.x ABI.
    Ok(unsafe { std::mem::transmute_copy(&ptr) })
}

fn load_openssl_api() -> Result<&'static OpenSslApi, String> {
    let res = OPENSSL_API.get_or_init(|| {
        #[cfg(target_os = "linux")]
        const CRYPTO_LIBS: &[&str] = &["libcrypto.so.3"];
        #[cfg(target_os = "linux")]
        const SSL_LIBS: &[&str] = &["libssl.so.3"];

        #[cfg(target_os = "macos")]
        const CRYPTO_LIBS: &[&str] = &[
            "/opt/homebrew/opt/openssl@3/lib/libcrypto.3.dylib",
            "/opt/homebrew/opt/openssl@3.5/lib/libcrypto.3.dylib",
            "/usr/local/opt/openssl@3/lib/libcrypto.3.dylib",
            "libcrypto.3.dylib",
        ];
        #[cfg(target_os = "macos")]
        const SSL_LIBS: &[&str] = &[
            "/opt/homebrew/opt/openssl@3/lib/libssl.3.dylib",
            "/opt/homebrew/opt/openssl@3.5/lib/libssl.3.dylib",
            "/usr/local/opt/openssl@3/lib/libssl.3.dylib",
            "libssl.3.dylib",
        ];

        #[cfg(not(any(target_os = "linux", target_os = "macos")))]
        const CRYPTO_LIBS: &[&str] = &["libcrypto.so.3"];
        #[cfg(not(any(target_os = "linux", target_os = "macos")))]
        const SSL_LIBS: &[&str] = &["libssl.so.3"];

        unsafe {
            let crypto_h = dlopen_first(CRYPTO_LIBS)
                .ok_or_else(|| "unable to dlopen OpenSSL 3 libcrypto".to_string())?;
            let ssl_h = dlopen_first(SSL_LIBS).ok_or_else(|| {
                libc::dlclose(crypto_h);
                "unable to dlopen OpenSSL 3 libssl".to_string()
            })?;

            let api = (|| -> Result<OpenSslApi, String> {
                Ok(OpenSslApi {
                    _ssl_handle: ssl_h,
                    _crypto_handle: crypto_h,
                    tls_client_method: load_sym(ssl_h, "TLS_client_method")?,
                    #[cfg(test)]
                    tls_server_method: load_sym(ssl_h, "TLS_server_method")?,
                    ssl_ctx_new: load_sym(ssl_h, "SSL_CTX_new")?,
                    ssl_ctx_free: load_sym(ssl_h, "SSL_CTX_free")?,
                    ssl_ctx_ctrl: load_sym(ssl_h, "SSL_CTX_ctrl")?,
                    ssl_ctx_set_options: load_sym(ssl_h, "SSL_CTX_set_options")?,
                    ssl_ctx_set_verify: load_sym(ssl_h, "SSL_CTX_set_verify")?,
                    ssl_ctx_use_certificate: load_sym(ssl_h, "SSL_CTX_use_certificate")?,
                    ssl_ctx_use_private_key: load_sym(ssl_h, "SSL_CTX_use_PrivateKey")?,
                    ssl_ctx_check_private_key: load_sym(ssl_h, "SSL_CTX_check_private_key")?,
                    ssl_new: load_sym(ssl_h, "SSL_new")?,
                    ssl_free: load_sym(ssl_h, "SSL_free")?,
                    ssl_set_bio: load_sym(ssl_h, "SSL_set_bio")?,
                    ssl_set_connect_state: load_sym(ssl_h, "SSL_set_connect_state")?,
                    #[cfg(test)]
                    ssl_set_accept_state: load_sym(ssl_h, "SSL_set_accept_state")?,
                    ssl_do_handshake: load_sym(ssl_h, "SSL_do_handshake")?,
                    ssl_is_init_finished: load_sym(ssl_h, "SSL_is_init_finished")?,
                    ssl_read: load_sym(ssl_h, "SSL_read")?,
                    ssl_write: load_sym(ssl_h, "SSL_write")?,
                    ssl_get_error: load_sym(ssl_h, "SSL_get_error")?,
                    bio_s_mem: load_sym(crypto_h, "BIO_s_mem")?,
                    bio_new: load_sym(crypto_h, "BIO_new")?,
                    bio_new_mem_buf: load_sym(crypto_h, "BIO_new_mem_buf")?,
                    bio_free: load_sym(crypto_h, "BIO_free")?,
                    bio_read: load_sym(crypto_h, "BIO_read")?,
                    bio_write: load_sym(crypto_h, "BIO_write")?,
                    bio_ctrl_pending: load_sym(crypto_h, "BIO_ctrl_pending")?,
                    pem_read_bio_x509: load_sym(crypto_h, "PEM_read_bio_X509")?,
                    pem_read_bio_private_key: load_sym(crypto_h, "PEM_read_bio_PrivateKey")?,
                    x509_free: load_sym(crypto_h, "X509_free")?,
                    evp_pkey_free: load_sym(crypto_h, "EVP_PKEY_free")?,
                    err_get_error: load_sym(crypto_h, "ERR_get_error")?,
                    err_error_string_n: load_sym(crypto_h, "ERR_error_string_n")?,
                })
            })();
            if api.is_err() {
                libc::dlclose(ssl_h);
                libc::dlclose(crypto_h);
            }
            api
        }
    });
    match res {
        Ok(api) => Ok(api),
        Err(e) => Err(e.clone()),
    }
}

impl OpenSslApi {
    fn drain_error_string(&self) -> String {
        let mut msgs = Vec::new();
        for _ in 0..8 {
            let code = unsafe { (self.err_get_error)() };
            if code == 0 {
                break;
            }
            let mut buf = [0 as c_char; 256];
            unsafe { (self.err_error_string_n)(code, buf.as_mut_ptr(), buf.len()) };
            let text = unsafe { CStr::from_ptr(buf.as_ptr()) }
                .to_string_lossy()
                .into_owned();
            msgs.push(text);
        }
        if msgs.is_empty() {
            "unknown OpenSSL error".to_string()
        } else {
            msgs.join("; ")
        }
    }

    fn clear_error_queue(&self) {
        for _ in 0..32 {
            if unsafe { (self.err_get_error)() } == 0 {
                break;
            }
        }
    }
}

/// TLS endpoint role for `OpenSslBioCipher`.
///
/// In Android Auto (AAP), the **Head Unit** acts as [`TlsRole::Client`] (initiating
/// `ClientHello` inside `CTRL_SSL_HANDSHAKE` with its head-unit client cert/key),
/// while the **Android phone** acts as [`TlsRole::Server`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TlsRole {
    Client,
    #[cfg(test)]
    Server,
}

/// Volatile-zeroize a secret byte vector in place before dropping.
pub fn zeroize_bytes(buf: &mut Vec<u8>) {
    for b in buf.iter_mut() {
        unsafe { ptr::write_volatile(b, 0) };
    }
    compiler_fence(Ordering::SeqCst);
    buf.clear();
}

/// Read a regular non-symlink PEM file with `O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`,
/// enforcing `fstat` `S_IFREG` and `<= max_bytes`.
pub fn read_pem_file_secure(path: &Path, max_bytes: usize) -> Result<Vec<u8>, FrameError> {
    let cpath = CString::new(path.as_os_str().as_bytes())
        .map_err(|_| FrameError::CipherError("PEM path contains NUL byte".into()))?;
    let fd = unsafe {
        libc::open(
            cpath.as_ptr(),
            libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(FrameError::CipherError(format!(
            "cannot open PEM '{}': {}",
            path.display(),
            std::io::Error::last_os_error()
        )));
    }
    // SAFETY: `fd` was just opened exclusively by `libc::open`.
    let file = unsafe { File::from_raw_fd(fd) };
    let mut st: libc::stat = unsafe { std::mem::zeroed() };
    if unsafe { libc::fstat(fd, &mut st) } != 0 {
        return Err(FrameError::CipherError(format!(
            "fstat PEM '{}' failed: {}",
            path.display(),
            std::io::Error::last_os_error()
        )));
    }
    if (st.st_mode & libc::S_IFMT) != libc::S_IFREG {
        return Err(FrameError::CipherError(format!(
            "PEM '{}' is not a regular file",
            path.display()
        )));
    }
    let mut buf = Vec::with_capacity((st.st_size.max(0) as usize).min(max_bytes));
    file.take((max_bytes as u64).saturating_add(1))
        .read_to_end(&mut buf)
        .map_err(|e| {
            FrameError::CipherError(format!("reading PEM '{}' failed: {e}", path.display()))
        })?;
    if buf.is_empty() || buf.len() > max_bytes {
        zeroize_bytes(&mut buf);
        return Err(FrameError::CipherError(format!(
            "PEM '{}' size out of bounds (1..={max_bytes} B)",
            path.display()
        )));
    }
    Ok(buf)
}

/// Real OpenSSL 3.x memory-BIO TLS 1.2 cipher implementing `greenlight_aa::AapCipher`.
pub struct OpenSslBioCipher {
    api: &'static OpenSslApi,
    role: TlsRole,
    ctx: *mut SslCtx,
    ssl: *mut Ssl,
    rbio: *mut Bio,
    wbio: *mut Bio,
    established: bool,
    reset_failed: bool,
}

// SAFETY: `OpenSslBioCipher` exclusively owns its `SSL_CTX*` and `SSL*` pointers and is never
// accessed concurrently without `&mut self`.
unsafe impl Send for OpenSslBioCipher {}

impl OpenSslBioCipher {
    /// Construct a Head-Unit (`TlsRole::Client`) cipher from PEM files on disk (enforcing
    /// `O_NOFOLLOW`, `S_IFREG`, `<= 64 KiB`, and immediate key-buffer zeroization).
    pub fn from_pem_files(
        role: TlsRole,
        cert_pem_path: &Path,
        key_pem_path: &Path,
    ) -> Result<Self, FrameError> {
        let cert_pem = read_pem_file_secure(cert_pem_path, MAX_PEM_FILE_BYTES)?;
        let mut key_pem = read_pem_file_secure(key_pem_path, MAX_PEM_FILE_BYTES)?;
        let res = Self::from_pem_bytes(role, &cert_pem, &key_pem);
        zeroize_bytes(&mut key_pem);
        res
    }

    /// Construct an `OpenSslBioCipher` directly from in-memory PEM certificate chain + private key.
    pub fn from_pem_bytes(
        role: TlsRole,
        cert_pem: &[u8],
        key_pem: &[u8],
    ) -> Result<Self, FrameError> {
        if cert_pem.is_empty()
            || cert_pem.len() > MAX_PEM_FILE_BYTES
            || key_pem.is_empty()
            || key_pem.len() > MAX_PEM_FILE_BYTES
        {
            return Err(FrameError::CipherError(
                "PEM cert/key length out of bounds".into(),
            ));
        }

        let api = load_openssl_api().map_err(FrameError::CipherError)?;
        api.clear_error_queue();

        let method = unsafe {
            match role {
                TlsRole::Client => (api.tls_client_method)(),
                #[cfg(test)]
                TlsRole::Server => (api.tls_server_method)(),
            }
        };
        let ctx = unsafe { (api.ssl_ctx_new)(method) };
        if ctx.is_null() {
            return Err(FrameError::CipherError(format!(
                "SSL_CTX_new failed: {}",
                api.drain_error_string()
            )));
        }

        let setup = (|| -> Result<(), FrameError> {
            unsafe {
                // Enforce TLS 1.2 matching Android Auto Gearhead in-band AAP TLS.
                if (api.ssl_ctx_ctrl)(ctx, SSL_CTRL_SET_MIN_PROTO_VERSION, TLS1_2_VERSION, ptr::null_mut()) != 1
                    || (api.ssl_ctx_ctrl)(ctx, SSL_CTRL_SET_MAX_PROTO_VERSION, TLS1_2_VERSION, ptr::null_mut()) != 1
                {
                    return Err(FrameError::CipherError(format!(
                        "failed to pin TLS 1.2: {}",
                        api.drain_error_string()
                    )));
                }
                let _ = (api.ssl_ctx_set_options)(ctx, SSL_OP_NO_COMPRESSION);
                // AAP performs mutual auth via AA certificate chain without external CA store.
                (api.ssl_ctx_set_verify)(ctx, SSL_VERIFY_NONE, ptr::null());

                // Load leaf certificate and any intermediate chain certificates from `cert_pem`.
                let cert_bio =
                    (api.bio_new_mem_buf)(cert_pem.as_ptr() as *const c_void, cert_pem.len() as c_int);
                if cert_bio.is_null() {
                    return Err(FrameError::CipherError("BIO_new_mem_buf(cert) failed".into()));
                }
                let leaf = (api.pem_read_bio_x509)(
                    cert_bio,
                    ptr::null_mut(),
                    ptr::null(),
                    ptr::null_mut(),
                );
                if leaf.is_null() {
                    (api.bio_free)(cert_bio);
                    return Err(FrameError::CipherError(format!(
                        "PEM_read_bio_X509 failed: {}",
                        api.drain_error_string()
                    )));
                }
                let use_rc = (api.ssl_ctx_use_certificate)(ctx, leaf);
                (api.x509_free)(leaf);
                if use_rc != 1 {
                    (api.bio_free)(cert_bio);
                    return Err(FrameError::CipherError(format!(
                        "SSL_CTX_use_certificate failed: {}",
                        api.drain_error_string()
                    )));
                }
                for _ in 0..8 {
                    let chain_cert = (api.pem_read_bio_x509)(
                        cert_bio,
                        ptr::null_mut(),
                        ptr::null(),
                        ptr::null_mut(),
                    );
                    if chain_cert.is_null() {
                        api.clear_error_queue();
                        break;
                    }
                    // Ownership of `chain_cert` transfers to `ctx` on success (rc == 1).
                    if (api.ssl_ctx_ctrl)(
                        ctx,
                        SSL_CTRL_EXTRA_CHAIN_CERT,
                        0,
                        chain_cert as *mut c_void,
                    ) != 1
                    {
                        (api.x509_free)(chain_cert);
                        (api.bio_free)(cert_bio);
                        return Err(FrameError::CipherError(format!(
                            "SSL_CTX_add_extra_chain_cert failed: {}",
                            api.drain_error_string()
                        )));
                    }
                }
                (api.bio_free)(cert_bio);

                // Load private key from `key_pem`.
                let key_bio =
                    (api.bio_new_mem_buf)(key_pem.as_ptr() as *const c_void, key_pem.len() as c_int);
                if key_bio.is_null() {
                    return Err(FrameError::CipherError("BIO_new_mem_buf(key) failed".into()));
                }
                let pkey = (api.pem_read_bio_private_key)(
                    key_bio,
                    ptr::null_mut(),
                    ptr::null(),
                    ptr::null_mut(),
                );
                (api.bio_free)(key_bio);
                if pkey.is_null() {
                    return Err(FrameError::CipherError(format!(
                        "PEM_read_bio_PrivateKey failed: {}",
                        api.drain_error_string()
                    )));
                }
                let key_rc = (api.ssl_ctx_use_private_key)(ctx, pkey);
                (api.evp_pkey_free)(pkey);
                if key_rc != 1 {
                    return Err(FrameError::CipherError(format!(
                        "SSL_CTX_use_PrivateKey failed: {}",
                        api.drain_error_string()
                    )));
                }
                if (api.ssl_ctx_check_private_key)(ctx) != 1 {
                    return Err(FrameError::CipherError(format!(
                        "SSL_CTX_check_private_key failed: {}",
                        api.drain_error_string()
                    )));
                }
            }
            Ok(())
        })();

        if let Err(err) = setup {
            unsafe { (api.ssl_ctx_free)(ctx) };
            return Err(err);
        }

        let (ssl, rbio, wbio) = match Self::allocate_ssl_session(api, ctx, role) {
            Ok(parts) => parts,
            Err(err) => {
                unsafe { (api.ssl_ctx_free)(ctx) };
                return Err(err);
            }
        };

        Ok(Self {
            api,
            role,
            ctx,
            ssl,
            rbio,
            wbio,
            established: false,
            reset_failed: false,
        })
    }

    fn allocate_ssl_session(
        api: &'static OpenSslApi,
        ctx: *mut SslCtx,
        role: TlsRole,
    ) -> Result<(*mut Ssl, *mut Bio, *mut Bio), FrameError> {
        unsafe {
            let ssl = (api.ssl_new)(ctx);
            if ssl.is_null() {
                return Err(FrameError::CipherError(format!(
                    "SSL_new failed: {}",
                    api.drain_error_string()
                )));
            }
            let rbio = (api.bio_new)((api.bio_s_mem)());
            let wbio = (api.bio_new)((api.bio_s_mem)());
            if rbio.is_null() || wbio.is_null() {
                if !rbio.is_null() {
                    (api.bio_free)(rbio);
                }
                if !wbio.is_null() {
                    (api.bio_free)(wbio);
                }
                (api.ssl_free)(ssl);
                return Err(FrameError::CipherError("BIO_new(BIO_s_mem) failed".into()));
            }
            // Ownership of both BIOs transfers to `ssl`; `SSL_free` frees them automatically.
            (api.ssl_set_bio)(ssl, rbio, wbio);
            match role {
                TlsRole::Client => (api.ssl_set_connect_state)(ssl),
                #[cfg(test)]
                TlsRole::Server => (api.ssl_set_accept_state)(ssl),
            }
            Ok((ssl, rbio, wbio))
        }
    }

    fn write_rbio(&mut self, bytes: &[u8]) -> Result<(), FrameError> {
        if bytes.is_empty() {
            return Ok(());
        }
        let pending = unsafe { (self.api.bio_ctrl_pending)(self.rbio) };
        if pending.saturating_add(bytes.len()) > MAX_RBIO_PENDING_BYTES {
            return Err(FrameError::CipherError(format!(
                "OpenSSL rbio pending ({pending} + {} B) exceeds {MAX_RBIO_PENDING_BYTES} B cap",
                bytes.len()
            )));
        }
        let mut written = 0usize;
        while written < bytes.len() {
            let chunk = &bytes[written..];
            let chunk_len = chunk.len().min(c_int::MAX as usize) as c_int;
            let rc = unsafe { (self.api.bio_write)(self.rbio, chunk.as_ptr() as *const c_void, chunk_len) };
            if rc <= 0 {
                return Err(FrameError::CipherError(format!(
                    "BIO_write(rbio) failed: {}",
                    self.api.drain_error_string()
                )));
            }
            written += rc as usize;
        }
        Ok(())
    }

    fn drain_wbio(&mut self, max_bytes: usize) -> Result<Vec<u8>, FrameError> {
        let pending = unsafe { (self.api.bio_ctrl_pending)(self.wbio) };
        if pending == 0 {
            return Ok(Vec::new());
        }
        if pending > max_bytes {
            return Err(FrameError::CipherError(format!(
                "OpenSSL wbio pending ({pending} B) exceeds {max_bytes} B cap"
            )));
        }
        let mut out = vec![0u8; pending];
        let mut offset = 0usize;
        while offset < pending {
            let rem = (pending - offset).min(c_int::MAX as usize) as c_int;
            let rc = unsafe {
                (self.api.bio_read)(
                    self.wbio,
                    out.as_mut_ptr().add(offset) as *mut c_void,
                    rem,
                )
            };
            if rc <= 0 {
                break;
            }
            offset += rc as usize;
        }
        out.truncate(offset);
        Ok(out)
    }

    #[cfg(test)]
    pub fn is_openssl_available() -> bool {
        load_openssl_api().is_ok()
    }
}

impl Drop for OpenSslBioCipher {
    fn drop(&mut self) {
        unsafe {
            if !self.ssl.is_null() {
                (self.api.ssl_free)(self.ssl);
                self.ssl = ptr::null_mut();
                self.rbio = ptr::null_mut();
                self.wbio = ptr::null_mut();
            }
            if !self.ctx.is_null() {
                (self.api.ssl_ctx_free)(self.ctx);
                self.ctx = ptr::null_mut();
            }
        }
    }
}

impl AapCipher for OpenSslBioCipher {
    fn is_established(&self) -> bool {
        self.established
    }

    fn reset(&mut self) {
        self.established = false;
        self.api.clear_error_queue();
        match Self::allocate_ssl_session(self.api, self.ctx, self.role) {
            Ok((new_ssl, new_rbio, new_wbio)) => {
                unsafe {
                    if !self.ssl.is_null() {
                        (self.api.ssl_free)(self.ssl);
                    }
                }
                self.ssl = new_ssl;
                self.rbio = new_rbio;
                self.wbio = new_wbio;
                self.reset_failed = false;
            }
            Err(_) => {
                self.reset_failed = true;
            }
        }
    }

    fn step_handshake(&mut self, incoming: &[u8]) -> Result<Vec<u8>, FrameError> {
        if self.reset_failed || self.ssl.is_null() {
            return Err(FrameError::CipherError(
                "OpenSslBioCipher is in failed reset state".into(),
            ));
        }
        if incoming.len() > MAX_HANDSHAKE_OUTPUT_BYTES {
            return Err(FrameError::CipherError(format!(
                "incoming TLS handshake flight ({} B) exceeds cap",
                incoming.len()
            )));
        }
        self.api.clear_error_queue();
        self.write_rbio(incoming)?;

        let rc = unsafe { (self.api.ssl_do_handshake)(self.ssl) };
        let outgoing = self.drain_wbio(MAX_HANDSHAKE_OUTPUT_BYTES)?;
        if rc == 1 || unsafe { (self.api.ssl_is_init_finished)(self.ssl) } != 0 {
            self.established = true;
            return Ok(outgoing);
        }

        let err = unsafe { (self.api.ssl_get_error)(self.ssl, rc) };
        match err {
            SSL_ERROR_WANT_READ | SSL_ERROR_WANT_WRITE => Ok(outgoing),
            SSL_ERROR_ZERO_RETURN => Err(FrameError::CipherError(
                "peer closed TLS during handshake".into(),
            )),
            _ => Err(FrameError::CipherError(format!(
                "SSL_do_handshake failed (err={err}): {}",
                self.api.drain_error_string()
            ))),
        }
    }

    fn encrypt(&mut self, plaintext: &[u8]) -> Result<Vec<u8>, FrameError> {
        if self.reset_failed || !self.established || self.ssl.is_null() {
            return Err(FrameError::CipherError(
                "OpenSslBioCipher::encrypt called before TLS established".into(),
            ));
        }
        if plaintext.len() > MAX_WIRE_FRAME_LEN {
            return Err(FrameError::CipherError(format!(
                "plaintext ({} B) exceeds frame cap",
                plaintext.len()
            )));
        }
        self.api.clear_error_queue();
        let mut written = 0usize;
        while written < plaintext.len() {
            let chunk = &plaintext[written..];
            let rc = unsafe {
                (self.api.ssl_write)(
                    self.ssl,
                    chunk.as_ptr() as *const c_void,
                    chunk.len() as c_int,
                )
            };
            if rc <= 0 {
                let err = unsafe { (self.api.ssl_get_error)(self.ssl, rc) };
                return Err(FrameError::CipherError(format!(
                    "SSL_write failed (err={err}): {}",
                    self.api.drain_error_string()
                )));
            }
            written += rc as usize;
        }
        self.drain_wbio(MAX_WIRE_FRAME_LEN.saturating_add(4096))
    }

    fn decrypt(&mut self, ciphertext: &[u8]) -> Result<Vec<u8>, FrameError> {
        if self.reset_failed || !self.established || self.ssl.is_null() {
            return Err(FrameError::CipherError(
                "OpenSslBioCipher::decrypt called before TLS established".into(),
            ));
        }
        if ciphertext.len() > MAX_WIRE_FRAME_LEN {
            return Err(FrameError::CipherError(format!(
                "ciphertext ({} B) exceeds frame cap",
                ciphertext.len()
            )));
        }
        self.api.clear_error_queue();
        self.write_rbio(ciphertext)?;

        let mut out = Vec::new();
        let mut scratch = [0u8; 4096];
        loop {
            let rc = unsafe {
                (self.api.ssl_read)(
                    self.ssl,
                    scratch.as_mut_ptr() as *mut c_void,
                    scratch.len() as c_int,
                )
            };
            if rc > 0 {
                let n = rc as usize;
                if out.len().saturating_add(n) > MAX_DECRYPTED_OUTPUT_BYTES {
                    return Err(FrameError::CipherError(format!(
                        "decrypted TLS record exceeded {MAX_DECRYPTED_OUTPUT_BYTES} B cap"
                    )));
                }
                out.extend_from_slice(&scratch[..n]);
                continue;
            }
            let err = unsafe { (self.api.ssl_get_error)(self.ssl, rc) };
            match err {
                SSL_ERROR_WANT_READ => break,
                SSL_ERROR_ZERO_RETURN => {
                    return Err(FrameError::CipherError("TLS peer sent close_notify".into()));
                }
                _ => {
                    return Err(FrameError::CipherError(format!(
                        "SSL_read failed (err={err}): {}",
                        self.api.drain_error_string()
                    )));
                }
            }
        }
        Ok(out)
    }
}
