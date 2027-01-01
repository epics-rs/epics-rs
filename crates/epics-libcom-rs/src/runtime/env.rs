//! EPICS environment parameters — C's `envSubr.c`.
//!
//! The **only** declaration of an EPICS environment default in this workspace is
//! the generated [`super::env_table`], which `env-codegen` derives from the
//! vendored `configure/CONFIG_ENV` + `CONFIG_SITE_ENV` the same way C's
//! `bldEnvData.pl` derives `envData.c`. Everything else resolves *through* it.
//!
//! That is enforced by shape, not by convention: [`EnvParam`] has no public
//! constructor (only the generated table, inside this crate, can mint one), and
//! none of its accessors takes a `default` argument. A caller that could supply
//! a default would be a second declaration source, so no caller can.
//!
//! [`get`] remains for the handful of variables that are NOT EPICS Base
//! `ENV_PARAM`s — C reads those with a plain `getenv` and its caller owns the
//! fallback, so this port does too.

use std::borrow::Cow;
use std::collections::HashMap;
use std::ffi::{OsStr, OsString, c_long};

use parking_lot::RwLock;

use super::stdlib::{epics_parse_double, scanf_long};

/// One row of C's `ENV_PARAM` table (`envDefs.h:41-45`): a parameter name and
/// the default compiled in from `configure/CONFIG_ENV`.
///
/// Values of this type exist only in the generated [`super::env_table`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnvParam {
    name: &'static str,
    default: &'static str,
}

impl EnvParam {
    /// Crate-private: the generated table is the only declaration source.
    pub(crate) const fn new(name: &'static str, default: &'static str) -> Self {
        Self { name, default }
    }

    pub const fn name(&self) -> &'static str {
        self.name
    }

    /// The compiled-in default string, exactly as it appears in C's
    /// `envData.c`.
    pub const fn default_str(&self) -> &'static str {
        self.default
    }

    /// C `envGetConfigParamPtr` (`envSubr.c:81-100`): the environment string,
    /// falling back to the compiled default — with an **empty** result mapped to
    /// `None`.
    ///
    /// The `None`/`Some` answer is a load-bearing *presence* test, not just an
    /// absence check: `caservertask.c:492-509` uses it to pick *which* of two
    /// parameters to resolve, so `FOO=` must read as "not configured".
    pub fn get(&self) -> Option<String> {
        let v = match get_lossy(self.name) {
            Some(v) => v,
            None => self.default.to_string(),
        };
        if v.is_empty() { None } else { Some(v) }
    }

    /// C `envGetLongConfigParam` (`envSubr.c:303-320`) — `sscanf("%ld")` over the
    /// resolved value, out of the first 127 bytes (all C's `char text[128]`
    /// keeps).
    ///
    /// `None` is C's non-zero status. A set-but-unparseable value also prints
    /// C's stderr line first; an *unresolvable* one (empty value and empty
    /// default) prints nothing, because `envGetConfigParam` returned NULL before
    /// `sscanf` ever ran.
    pub fn long(&self) -> Option<c_long> {
        let text = self.get()?;
        let text = truncate_to_c_buffer(&text);
        match sscanf_long(text) {
            Some(v) => Some(v),
            None => {
                crate::stderr_println!("Unable to find an integer in {}={text}", self.name);
                None
            }
        }
    }

    /// The C caller idiom for a long-valued parameter:
    ///
    /// ```c
    /// long i = 50;                            /* == the table default */
    /// envGetLongConfigParam(&IOCSH_HISTSIZE, &i);
    /// ```
    ///
    /// i.e. a rejected value leaves the compiled default standing. The `50` in
    /// C's source is a hand-copy of the table; here it comes from the table.
    pub fn long_or_default(&self) -> c_long {
        self.long()
            .or_else(|| sscanf_long(self.default))
            .unwrap_or(0)
    }

    /// C `envGetInetAddrConfigParam` (`envSubr.c:247-265`) — `aToIPAddr` with
    /// port 0 over the resolved value's first 127 bytes, keeping the address.
    ///
    /// `None` is C's -1. A value that does not resolve also prints C's stderr
    /// line first; an unresolvable parameter prints nothing, as for [`Self::long`].
    pub fn inet_addr(&self) -> Option<std::net::Ipv4Addr> {
        let text = self.get()?;
        let text = truncate_to_c_buffer(&text);
        match super::socket::a_to_ip_addr(text, 0) {
            Some((addr, _)) => Some(*addr.ip()),
            None => {
                crate::stderr_println!(
                    "Unable to find an IP address or valid host name in {}={text}",
                    self.name
                );
                None
            }
        }
    }

    /// C `envGetDoubleConfigParam` (`envSubr.c:191-211`) — `epicsScanDouble` over
    /// the resolved value.
    ///
    /// An unset parameter resolves to its compiled default and parses, so
    /// `Ok(30.0)` for `EPICS_CA_CONN_TMO` on a clean shell. `Err` is C's non-zero
    /// status: the value (or the default) is empty, or it did not scan — and in
    /// the latter case C's stderr line has already been printed. C's callers then
    /// print their own named diagnostic on top of it.
    pub fn double(&self) -> Result<f64, EnvDoubleError> {
        let raw = self.get().ok_or(EnvDoubleError::Unresolvable)?;
        epics_parse_double(&raw).map_err(|_| {
            crate::stderr_println!("Unable to find a real number in {}={raw}", self.name);
            EnvDoubleError::Invalid
        })
    }

    /// C `envGetBoolConfigParam` (`envSubr.c:324-333`):
    /// `*pBool = epicsStrCaseCmp(text, "yes") == 0`, i.e. true **iff** the
    /// resolved value is the word `yes`, any case. `"1"`, `"true"`, `"on"`,
    /// `"yes "` are all false.
    ///
    /// `None` is C's -1 status — nothing to compare, so C leaves the caller's
    /// variable untouched. The caller's `unwrap_or(..)` is then C's own
    /// initializer, not a second copy of the table default.
    pub fn bool(&self) -> Option<bool> {
        Some(self.get()?.eq_ignore_ascii_case("yes"))
    }

    /// C `envGetInetPortConfigParam` (`envSubr.c:397-424`).
    ///
    /// `fallback` is the *compiled* port the C caller passes as `defaultPort`
    /// — for the `EPICS_CAS_*` overrides that is a **different** parameter's
    /// default (`caservertask.c:493-494` passes `CA_SERVER_PORT`), which is why
    /// it is an argument rather than `self.default`. Derive it with
    /// [`EnvParam::default_port`] so it still comes from the table.
    ///
    /// - Not resolvable, or no integer found: the "integer fetch failed"
    ///   diagnostics, then `fallback`.
    /// - `<= IPPORT_USERRESERVED` (5000) or `> USHRT_MAX`: the "out of range"
    ///   diagnostics, then `fallback`.
    ///
    /// The diagnostics are byte-identical to compiled C, once per resolution —
    /// there is no dedup in C:
    ///
    /// ```text
    /// Unable to find an integer in EPICS_CA_SERVER_PORT=abc
    /// EPICS Environment "EPICS_CA_SERVER_PORT" integer fetch failed
    /// setting "EPICS_CA_SERVER_PORT" = 5064
    /// ```
    /// ```text
    /// EPICS Environment "EPICS_CA_SERVER_PORT" out of range
    /// Setting "EPICS_CA_SERVER_PORT" = 5064
    /// ```
    pub fn inet_port(&self, fallback: u16) -> u16 {
        let port = match self.long() {
            Some(v) => v,
            None => {
                crate::stderr_println!("EPICS Environment \"{}\" integer fetch failed", self.name);
                crate::stderr_println!("setting \"{}\" = {fallback}", self.name);
                c_long::from(fallback)
            }
        };

        match u16::try_from(port) {
            Ok(port) if u32::from(port) > IPPORT_USERRESERVED => port,
            _ => {
                crate::stderr_println!("EPICS Environment \"{}\" out of range", self.name);
                crate::stderr_println!("Setting \"{}\" = {fallback}", self.name);
                fallback
            }
        }
    }

    /// The compiled default read as a port, at compile time.
    ///
    /// This is how a `pub const CA_SERVER_PORT: u16` is derived from the table
    /// instead of hand-written next to it: a default that is not a valid port
    /// fails const-evaluation, so the constant cannot drift from `CONFIG_ENV`.
    pub const fn default_port(&self) -> u16 {
        let bytes = self.default.as_bytes();
        assert!(!bytes.is_empty(), "parameter has no compiled default port");
        let mut i = 0;
        let mut value: u32 = 0;
        while i < bytes.len() {
            let d = bytes[i];
            assert!(d.is_ascii_digit(), "compiled default is not a port number");
            value = value * 10 + (d - b'0') as u32;
            assert!(
                value <= u16::MAX as u32,
                "compiled default exceeds USHRT_MAX"
            );
            i += 1;
        }
        value as u16
    }

    /// C `envPrtConfigParam` (`envSubr.c:353-364`) — one line of
    /// `epicsPrtEnvParams`.
    pub fn describe(&self) -> String {
        match self.get() {
            Some(v) => format!("{}: {v}", self.name),
            None => format!("{} is undefined", self.name),
        }
    }
}

/// Why [`EnvParam::double`] did not yield a value — C's non-zero status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvDoubleError {
    /// The value and the compiled default are both empty, so
    /// `envGetConfigParam` returned NULL before `epicsScanDouble` ran. No
    /// diagnostic.
    Unresolvable,
    /// `epicsScanDouble` rejected the value. C's stderr line is already printed.
    Invalid,
}

/// A plain `getenv`, no default and no `ENV_PARAM` behind it.
///
/// Only for variables that are NOT in C's table (`EPICS_CA_USE_SHELL_VARS`, the
/// pvxs `EPICS_PVA*` set, the port's own `EPICS_RS_*`); C reads those with
/// `getenv` too and its caller owns the fallback. Every EPICS Base `ENV_PARAM`
/// must go through [`super::env_table`].
///
/// The value is C's bytes, not UTF-8 checked: a caller that carries it on (a
/// path, a record's VAL) keeps every byte, and one that parses it as text
/// says so with [`get_lossy`].
pub fn get(key: impl AsRef<std::ffi::OsStr>) -> Option<std::ffi::OsString> {
    // Held over the read, so that none is left in libc when `hold` returns.
    let held = HELD.read();
    match &*held {
        Some(copy) => copy.get(&*copy_key(key.as_ref())).cloned(),
        None => std::env::var_os(key),
    }
}

/// What [`get`] answers from once [`hold`] was called.
static HELD: RwLock<Option<HashMap<OsString, OsString>>> = RwLock::new(None);

/// Copy the environment for every later [`get`], which then asks libc
/// nothing; [`set`] and [`unset`] change the copy too. Each call copies anew.
///
/// For a process whose other code calls `setenv` beside this port's threads,
/// as Python's `os.environ` does: libc's `getenv` may crash there, and
/// `std::env`'s lock covers only Rust's own calls. Call it where that code
/// cannot run meanwhile (Python: with the GIL held), before starting what
/// reads the environment. What that code sets later is not seen.
///
/// What tokio and glibc read once in a process, they read here. Left to
/// libc are the account lookup for each connection of a PVA server, a name
/// lookup after `/etc/resolv.conf` changed, and the text of an error where the
/// program has set `LC_MESSAGES`: such code best sets its names before the
/// first server or client.
pub fn hold() {
    let mut held = HELD.write();
    let mut copy = HashMap::new();
    for (name, value) in std::env::vars_os() {
        // `getenv` finds the first of a name that stands twice.
        copy.entry(copy_key(&name).into_owned()).or_insert(value);
    }
    *held = Some(copy);
    // Under the lock, which keeps `set` out of libc meanwhile; so nothing
    // here may call `get`.
    #[cfg(tokio_backend)]
    std::sync::LazyLock::force(&super::task::RUNTIME_BUILDERS);
    read_for_name_lookups();
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    zone_of_libc(0);
    drop(held);
}

/// glibc reads `RES_OPTIONS` and others at a process's first name lookup,
/// else on a thread of this port. No DNS query can carry a label of 64 bytes,
/// so this lookup asks nobody, and fails.
fn read_for_name_lookups() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        static ONCE: std::sync::Once = std::sync::Once::new();
        ONCE.call_once(|| {
            let _ = std::net::ToSocketAddrs::to_socket_addrs(&("x".repeat(64) + ".", 0));
        });
    }
}

/// The local zone at `time` by glibc, which reads `TZ` at the first call of a
/// process only.
#[cfg(all(target_os = "linux", target_env = "gnu"))]
fn zone_of_libc(time: i64) -> Option<chrono::FixedOffset> {
    // SAFETY: a `tm` of zeros is one.
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    // SAFETY: both are valid for the call.
    if unsafe { libc::localtime_r(&(time as libc::time_t), &mut tm) }.is_null() {
        return None;
    }
    chrono::FixedOffset::east_opt(tm.tm_gmtoff as i32)
}

/// The local time now in chrono's `format`, for a line that a thread of this
/// port writes: chrono's `Local` reads `TZ` anew every second.
#[doc(hidden)]
pub fn local_now(format: &str) -> String {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    if HELD.read().is_some() {
        let now = chrono::Utc::now();
        if let Some(zone) = zone_of_libc(now.timestamp()) {
            return now.with_timezone(&zone).format(format).to_string();
        }
    }
    chrono::Local::now().format(format).to_string()
}

/// Windows finds a variable whatever the case of its name.
fn copy_key(name: &OsStr) -> Cow<'_, OsStr> {
    if cfg!(windows) {
        name.to_ascii_uppercase().into()
    } else {
        name.into()
    }
}

/// The one writer of the environment and [`hold`]'s copy.
///
/// # Safety
/// As `std::env::set_var` and `remove_var`.
unsafe fn write(name: &OsStr, value: Option<&OsStr>) {
    let mut held = HELD.write();
    match value {
        // SAFETY: the caller's.
        Some(value) => unsafe { std::env::set_var(name, value) },
        // SAFETY: the caller's.
        None => unsafe { std::env::remove_var(name) },
    }
    if let Some(copy) = &mut *held {
        let key = copy_key(name);
        match value {
            Some(value) => copy.insert(key.into_owned(), value.to_owned()),
            None => copy.remove(&*key),
        };
    }
}

/// [`get`] for a caller that parses the value as text. A non-UTF-8 sequence
/// becomes U+FFFD; every ASCII byte a C parser looks at is kept.
pub fn get_lossy(key: impl AsRef<std::ffi::OsStr>) -> Option<String> {
    get(key).map(|v| v.to_string_lossy().into_owned())
}

/// Lowest port number a configurable EPICS port may take.
///
/// C parity: `IPPORT_USERRESERVED` is `#define`d to `5000` on every
/// supported platform (`osi/os/*/osdSock.h`). `envGetInetPortConfigParam`
/// rejects any port `<= IPPORT_USERRESERVED` or `> USHRT_MAX`.
pub const IPPORT_USERRESERVED: u32 = 5000;

/// C `envGetConfigParam` copies into `char text[128]` with `strncpy`, so only
/// the first 127 bytes ever reach `sscanf`.
fn truncate_to_c_buffer(raw: &str) -> &str {
    let mut end = raw.len().min(127);
    while !raw.is_char_boundary(end) {
        end -= 1;
    }
    &raw[..end]
}

/// C `sscanf(text, "%ld", pLong) == 1` (`envSubr.c:314`), as libcom's glibc
/// `%ld`.
fn sscanf_long(text: &str) -> Option<c_long> {
    scanf_long(text, 10).map(|(v, _)| v)
}

/// C `epicsPrtEnvParams` (`envSubr.c:383-392`) — every parameter EPICS Base
/// knows, with its effective value, in `env_param_list[]` order.
pub fn prt_env_params() -> impl Iterator<Item = String> {
    super::env_table::ENV_PARAM_LIST
        .iter()
        .map(EnvParam::describe)
}

/// C `iocshRegisterCommon` (`iocshRegisterCommon.c:54-67`) — the environment
/// variables an IOC shell publishes about *itself*, so a `.db`, a `.substitutions`
/// or an `st.cmd` can expand `$(EPICS_VERSION_FULL)` or `$(ARCH)`.
///
/// These are outputs, not inputs: they are not `ENV_PARAM`s, they have no
/// compiled default to fall back to, and C sets them with `epicsEnvSet`, which
/// overwrites whatever the shell had. So does this — but only once per process,
/// because a re-entrant `set_var` is what makes it unsound.
///
/// `ARCH` is C's `envGetConfigParam(&EPICS_BUILD_TARGET_ARCH)`, which is the
/// build that produced the binary; here that is [`super::build_info`], reached
/// through the generated table like every other parameter.
pub fn register_iocsh_env_vars() {
    use super::version as v;
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        // C: `if (targetArch) epicsEnvSet("ARCH", targetArch)` — an unresolvable
        // parameter is a NULL, and NULL is not published as an empty `ARCH`.
        let mut vars: Vec<(&str, String)> = super::env_table::EPICS_BUILD_TARGET_ARCH
            .get()
            .map(|arch| ("ARCH", arch))
            .into_iter()
            .collect();
        vars.extend([
            ("EPICS_VERSION_MAJOR", v::EPICS_VERSION.to_string()),
            ("EPICS_VERSION_MIDDLE", v::EPICS_REVISION.to_string()),
            ("EPICS_VERSION_MINOR", v::EPICS_MODIFICATION.to_string()),
            ("EPICS_VERSION_PATCH", v::EPICS_PATCH_LEVEL.to_string()),
            ("EPICS_VERSION_SNAPSHOT", v::EPICS_DEV_SNAPSHOT.to_string()),
            ("EPICS_VERSION_SITE", v::EPICS_SITE_VERSION.to_string()),
            ("EPICS_VERSION_SHORT", v::EPICS_VERSION_SHORT.to_string()),
            ("EPICS_VERSION_FULL", v::EPICS_VERSION_FULL.to_string()),
        ]);
        for (name, value) in vars {
            // SAFETY: `Once`, and called from `IocShell::new` — C registers these
            // at the same point, before any script or record can read them.
            unsafe { write(name.as_ref(), Some(value.as_ref())) };
        }
    });
}

/// Set an environment variable — the environment half of C `epicsEnvSet`
/// (`os/default/osdEnv.c:47-52`).
///
/// The shell-macro half is not here: `epicsEnvSet` also clears the iocsh macro
/// of the same name, and that macro scope is thread-local to the shell, so only
/// a caller running on the shell thread can clear it. The `epicsEnvSet` command
/// does both; a caller off that thread (a server publishing a port it has just
/// bound) reaches only the environment, which is what it owns.
///
/// A pair the environment cannot hold is reported as C reports it and
/// skipped, where `std::env::set_var` panics.
///
/// # Safety
/// Uses `std::env::set_var`, which is unsafe in multi-threaded programs. Call it
/// from IOC startup or from a single known thread, not from arbitrary tasks.
pub fn set(name: impl AsRef<std::ffi::OsStr>, value: impl AsRef<std::ffi::OsStr>) {
    let (name, value) = (c_str(name.as_ref()), c_str(value.as_ref()));
    if !is_name(name) {
        let (name, value) = (name.as_encoded_bytes(), value.as_encoded_bytes());
        super::log::errlog_printf_bytes(&[b"setenv(\"", name, b"\", \"", value, REFUSED]);
        return;
    }
    // SAFETY: as documented — startup or a single owning thread.
    unsafe { write(name, Some(value)) };
}

/// Remove an environment variable — the environment half of C `epicsEnvUnset`
/// (`os/default/osdEnv.c:58-63`), with [`set`]'s split and refusal.
///
/// # Safety
/// As [`set`].
pub fn unset(name: impl AsRef<std::ffi::OsStr>) {
    let name = c_str(name.as_ref());
    if !is_name(name) {
        super::log::errlog_printf_bytes(&[b"unsetenv(\"", name.as_encoded_bytes(), REFUSED]);
        return;
    }
    // SAFETY: as documented — startup or a single owning thread.
    unsafe { write(name, None) };
}

/// How C ends its line about a refused name: 22 is EINVAL.
const REFUSED: &[u8] = b"\") -> 22\n";

/// What `setenv(3)` takes for a name.
fn is_name(name: &std::ffi::OsStr) -> bool {
    !name.is_empty() && !name.as_encoded_bytes().contains(&b'=')
}

/// `s` as C holds it: up to its first NUL.
fn c_str(s: &std::ffi::OsStr) -> &std::ffi::OsStr {
    let s = s.as_encoded_bytes();
    let end = s.iter().position(|&b| b == 0).unwrap_or(s.len());
    // SAFETY: bytes of an `OsStr`, cut at an ASCII character.
    unsafe { std::ffi::OsStr::from_encoded_bytes_unchecked(&s[..end]) }
}

/// Set an environment variable only if it is not already set. A path a
/// startup script reads as `$(NAME)` goes through [`set_default_path`].
///
/// # Safety
/// Uses `std::env::set_var` which is unsafe in multi-threaded programs.
/// Call this early in main(), before spawning threads.
pub fn set_default(name: &str, value: &str) {
    if get(name).is_none() {
        set(name, value);
    }
}

/// [`set_default`] for a directory a startup script reads as `$(NAME)`, the
/// envPaths `epicsEnvSet` of C. convertRelease.pl writes it with `UnixPath`,
/// `/` for every `\` on Windows: iocsh and macLib take a `\` as an escape.
pub fn set_default_path(name: &str, path: &str) {
    set_default(name, &unix_path(path));
}

fn unix_path(path: &str) -> std::borrow::Cow<'_, str> {
    if cfg!(windows) {
        path.replace('\\', "/").into()
    } else {
        path.into()
    }
}

/// Set an environment variable to a path relative to a crate's `CARGO_MANIFEST_DIR`.
///
/// `manifest_dir` must be the manifest dir of the crate that *owns* the assets,
/// and `relative` a path beneath it. Reaching out of the crate (`../other-crate`)
/// produces a path that only exists in a sibling-checkout layout: under a
/// registry checkout the sibling is version-suffixed (`ad-core-rs-0.22.1`) and
/// the path never resolves. To point at another crate's assets, use the dir that
/// crate exports (e.g. `ad_core_rs::AD_CORE_DIR`, `motor_rs::MOTOR_IOC_DIR`).
///
/// Usage:
/// ```ignore
/// // In a binary crate, expose that crate's own db/ directory:
/// epics_base_rs::runtime::env::set_crate_path("MYIOC", env!("CARGO_MANIFEST_DIR"), "db");
/// ```
pub fn set_crate_path(name: &str, manifest_dir: &str, relative: &str) {
    set_default_path(name, &format!("{manifest_dir}/{relative}"));
}

/// `gethostname`'s bytes. `None` is a failed call, whose fallback each
/// caller picks (libca `<unknown host>`, pvxs `invalidhost.`, ca-gateway
/// `gateway`); C never substitutes `localhost`.
pub fn hostname() -> Option<Vec<u8>> {
    host_bytes(hostname::get().ok()?)
}

fn host_bytes(name: std::ffi::OsString) -> Option<Vec<u8>> {
    #[cfg(unix)]
    let name = std::os::unix::ffi::OsStringExt::into_vec(name);
    #[cfg(not(unix))]
    let name = name.into_string().ok()?.into_bytes();
    Some(name)
}

/// libca `localHostName` (localHostName.cpp:28-41): `gethostname` into a
/// 128-byte cache, `<unknown host>` when it fails.
pub fn ca_local_host_name() -> Vec<u8> {
    let mut name = hostname().unwrap_or_else(|| b"<unknown host>".to_vec());
    name.truncate(127);
    name
}

/// C `osiGetUserName` into its callers' 256-byte buffer: the passwd name of
/// the real uid (`posix/osdProcess.c:39`), never `$USER`, and on Windows
/// `GetUserName` (`WIN32/osdProcess.c:39`). `None` is `osiGetUserNameFail`,
/// whose fallback each caller picks (libca `""`, pvxs `"nobody"`).
pub fn user_name() -> Option<Vec<u8>> {
    #[cfg(all(unix, not(epics_embedded_target)))]
    let name = {
        let lookup = |pw, buf, len, out| {
            // SAFETY: `nss_entry` passes its own live `pw`, `buf` of `len`
            // bytes, and `out`.
            unsafe { libc::getpwuid_r(libc::getuid(), pw, buf, len, out) }
        };
        let read = |pw: &libc::passwd| {
            // SAFETY: `getpwuid_r` points `pw_name` at a NUL-terminated name.
            unsafe { std::ffi::CStr::from_ptr(pw.pw_name) }
                .to_bytes()
                .to_vec()
        };
        // SAFETY: `getpwuid_r` fills its entry as `nss_entry` requires.
        unsafe { nss_entry(lookup, read) }.unwrap_or_else(|e| {
            tracing::warn!(error = %e, "passwd lookup failed; no user name");
            None
        })?
    };
    #[cfg(windows)]
    let name = {
        let mut buf = [0u8; 256];
        let mut size = buf.len() as u32;
        // SAFETY: `size` is `buf`'s length, which bounds what the call writes.
        let ok = unsafe {
            windows_sys::Win32::System::WindowsProgramming::GetUserNameA(
                buf.as_mut_ptr(),
                &mut size,
            )
        };
        if ok == 0 {
            return None;
        }
        // `size` counts the NUL.
        buf[..(size as usize).saturating_sub(1)].to_vec()
    };
    #[cfg(target_os = "rtems")]
    let name = b"rtems".to_vec();
    #[cfg(not(any(all(unix, not(epics_embedded_target)), target_os = "rtems", windows)))]
    let name: Vec<u8> = Vec::new();
    // `osdProcess.c`: empty, or no room for the NUL in 256 bytes, fails.
    (!name.is_empty() && name.len() + 1 < 256).then_some(name)
}

/// Most bytes an account-database lookup buffer grows to. glibc's
/// `getpwuid` and `getgrgid`, which C calls, grow theirs without limit, so an
/// NSS module that keeps answering "too small" would take the host's memory.
/// This leaves room for a group of over a million members.
#[cfg(all(unix, not(epics_embedded_target)))]
pub const LOOKUP_BUF_MAX: usize = 64 << 20;

/// Why [`grow_lookup_buffer`] could not grow an account-database lookup
/// buffer.
#[cfg(all(unix, not(epics_embedded_target)))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum LookupBufError {
    /// The entry wants more room than [`LOOKUP_BUF_MAX`] allows.
    Outgrown,
    /// Growing the buffer to `.0` bytes found no memory.
    OutOfMemory(usize),
}

#[cfg(all(unix, not(epics_embedded_target)))]
impl std::fmt::Display for LookupBufError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Outgrown => write!(
                f,
                "entry outgrew the {LOOKUP_BUF_MAX}-byte lookup buffer limit"
            ),
            Self::OutOfMemory(to) => {
                write!(f, "out of memory growing a lookup buffer to {to} bytes")
            }
        }
    }
}

#[cfg(all(unix, not(epics_embedded_target)))]
impl std::error::Error for LookupBufError {}

/// Grows a lookup buffer to `len` elements, the new ones `fill`, within
/// [`LOOKUP_BUF_MAX`] bytes. A `len` within its length leaves it as it is.
#[cfg(all(unix, not(epics_embedded_target)))]
pub fn grow_lookup_buffer<T: Clone>(
    buf: &mut Vec<T>,
    len: usize,
    fill: T,
) -> Result<(), LookupBufError> {
    if len <= buf.len() {
        return Ok(());
    }
    let bytes = len.saturating_mul(std::mem::size_of::<T>());
    if bytes > LOOKUP_BUF_MAX {
        return Err(LookupBufError::Outgrown);
    }
    if buf.try_reserve_exact(len - buf.len()).is_err() {
        return Err(LookupBufError::OutOfMemory(bytes));
    }
    buf.resize(len, fill);
    Ok(())
}

/// What `read` takes from the entry a reentrant account lookup
/// (`getpwuid_r`, `getpwnam_r`, `getgrgid_r`, `getgrnam_r`) fills; `None` for
/// an unknown entry or a failed lookup. The buffer doubles on `ERANGE` until
/// the entry fits, as glibc's non-reentrant forms grow theirs (a group entry
/// carries its whole member list), or outgrows [`LOOKUP_BUF_MAX`].
///
/// # Safety
///
/// `lookup(entry, buf, len, result)` must behave as those calls do: when it
/// returns 0 with `*result` non-null, `*result` is `entry`, filled with
/// pointers into the `len` bytes at `buf`.
#[cfg(all(unix, not(epics_embedded_target)))]
pub unsafe fn nss_entry<E, R>(
    lookup: impl Fn(*mut E, *mut libc::c_char, libc::size_t, *mut *mut E) -> libc::c_int,
    read: impl FnOnce(&E) -> R,
) -> Result<Option<R>, LookupBufError> {
    let mut buf = vec![0 as libc::c_char; 1024];
    loop {
        let mut entry = std::mem::MaybeUninit::<E>::uninit();
        let mut out: *mut E = std::ptr::null_mut();
        let rc = lookup(entry.as_mut_ptr(), buf.as_mut_ptr(), buf.len(), &mut out);
        if rc == libc::ERANGE {
            let doubled = buf.len().saturating_mul(2);
            grow_lookup_buffer(&mut buf, doubled, 0)?;
            continue;
        }
        if rc != 0 || out.is_null() {
            return Ok(None);
        }
        // SAFETY: by the caller's contract a non-null `out` is `entry`,
        // filled with pointers into `buf`, which outlives `read`.
        return Ok(Some(read(unsafe { &*out })));
    }
}

#[cfg(test)]
mod tests {
    use super::super::env_table::*;
    use super::*;

    /// Setting a non-UTF-8 host name needs root, so the conversion is tested
    /// on its own.
    #[cfg(unix)]
    #[test]
    fn host_bytes_keeps_a_non_utf8_host_name() {
        use std::os::unix::ffi::OsStringExt;
        let name = std::ffi::OsString::from_vec(b"h\xff".to_vec());
        assert_eq!(host_bytes(name).as_deref(), Some(&b"h\xff"[..]));
    }

    #[test]
    fn a_published_path_is_unix_path_on_this_os() {
        let want = if cfg!(windows) {
            "C:/a/b/db"
        } else {
            "C:\\a\\b/db"
        };
        assert_eq!(unix_path("C:\\a\\b/db"), want);
    }

    /// A scratch parameter: the accessors are the unit under test, and the
    /// generated table is not the place to add fixtures.
    const SCRATCH: EnvParam = EnvParam::new("_EPICS_RT_TEST_VAR", "");
    const SCRATCH_PORT: EnvParam = EnvParam::new("_EPICS_RT_TEST_PORT", "5064");

    /// `p` removed, in a test's own process.
    fn clear(p: EnvParam) {
        own_process::assert_alone(p.name());
        // SAFETY: these tests start no thread; the only other one is
        // libtest's, waiting for the test.
        unsafe { std::env::remove_var(p.name()) };
    }
    /// `p` set to `v`, in a test's own process.
    fn set(p: EnvParam, v: impl AsRef<std::ffi::OsStr>) {
        own_process::assert_alone(p.name());
        // SAFETY: see `clear`.
        unsafe { std::env::set_var(p.name(), v) };
    }

    /// What a child that asserts compiled defaults starts with: nothing the
    /// generated table knows about is set.
    ///
    /// Hand-picked names cannot establish it, because the list that is
    /// cleared and the list that is asserted on are then maintained apart:
    /// `unset_resolves_to_the_compiled_default` cleared three parameters and
    /// asserted on five, so a developer shell exporting
    /// `EPICS_CA_AUTO_ADDR_LIST=NO` — which a shell that sets
    /// `EPICS_CA_ADDR_LIST` normally does — failed it, on a table the test
    /// never doubted. Walking `ENV_PARAM_LIST` deletes the second list:
    /// whatever a test asserts on, the table has already covered.
    fn silent_table() -> Vec<(&'static str, Option<&'static str>)> {
        ENV_PARAM_LIST.iter().map(|p| (p.name(), None)).collect()
    }

    #[test]
    fn test_get_missing() {
        assert_eq!(get("_EPICS_RT_NONEXISTENT_VAR_12345"), None);
    }

    #[cfg(unix)]
    #[test]
    fn get_returns_a_non_utf8_value_s_bytes() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use std::os::unix::ffi::OsStrExt;
        let raw = std::ffi::OsStr::from_bytes(b"a\xffb");
        set(SCRATCH, raw);
        assert_eq!(get(SCRATCH.name()).as_deref(), Some(raw));
        assert_eq!(get_lossy(SCRATCH.name()).as_deref(), Some("a\u{fffd}b"));
    }

    #[test]
    fn test_sscanf_long_lenient_parsing() {
        // C `sscanf("%ld")` semantics: leading whitespace skipped,
        // sign accepted, trailing garbage tolerated.
        assert_eq!(sscanf_long("5064"), Some(5064));
        assert_eq!(sscanf_long("  6064"), Some(6064));
        assert_eq!(sscanf_long("\t6064\n"), Some(6064));
        assert_eq!(sscanf_long("5064abc"), Some(5064));
        assert_eq!(sscanf_long("+6064"), Some(6064));
        assert_eq!(sscanf_long("-1"), Some(-1));
        assert_eq!(sscanf_long("not_a_number"), None);
        assert_eq!(sscanf_long(""), None);
        assert_eq!(sscanf_long("   "), None);
        assert_eq!(sscanf_long("\u{a0}5064"), None);
        // glibc's `%ld` is `strtol`, saturating at C `long`'s bounds.
        if c_long::BITS == 64 {
            assert_eq!(sscanf_long("-9223372036854775809"), Some(c_long::MIN));
        }
    }

    /// C `sscanf` skips leading whitespace by `isspace`, which includes the
    /// vertical tab (`envSubr.c:315`). `EPICS_CA_SERVER_PORT=$'\v5064'`
    /// therefore resolves to 5064 on a C IOC; reading no integer here would
    /// discard the operator's port and silently bind the compiled default.
    #[test]
    fn a_leading_vertical_tab_is_whitespace_as_it_is_to_c() {
        assert_eq!(sscanf_long("\u{0b}5064"), Some(5064));
        assert_eq!(sscanf_long("\u{0b}\t \u{0c}-1"), Some(-1));
        assert_eq!(sscanf_long("\u{0b}"), None);
    }

    /// The compiled default resolves when the environment is silent — the whole
    /// point of the table.
    #[test]
    fn unset_resolves_to_the_compiled_default() {
        if own_process::rerun_with_env(&silent_table()) {
            return;
        }
        assert_eq!(EPICS_CA_CONN_TMO.double(), Ok(30.0));
        assert_eq!(EPICS_CA_SERVER_PORT.long(), Some(5064));
        assert_eq!(EPICS_CA_AUTO_ADDR_LIST.bool(), Some(true));
        // Empty compiled default: `envGetConfigParamPtr` answers NULL.
        assert_eq!(EPICS_CA_ADDR_LIST.get(), None);
        assert_eq!(EPICS_CAS_SERVER_PORT.get(), None);
    }

    /// `default_port()` is const-evaluated, so this is really a compile-time
    /// assertion that the table still holds C's ports.
    #[test]
    fn default_port_is_const_derived_from_the_table() {
        const SERVER: u16 = EPICS_CA_SERVER_PORT.default_port();
        const REPEATER: u16 = EPICS_CA_REPEATER_PORT.default_port();
        const LOG: u16 = EPICS_IOC_LOG_PORT.default_port();
        assert_eq!((SERVER, REPEATER, LOG), (5064, 5065, 7004));
    }

    #[test]
    fn test_env_inet_port_valid() {
        if own_process::rerun_with_env(&[(SCRATCH_PORT.name(), "8080")]) {
            return;
        }
        assert_eq!(SCRATCH_PORT.inet_port(5064), 8080);
    }

    #[test]
    fn test_env_inet_port_invalid_and_missing() {
        if own_process::rerun_with_env(&[(SCRATCH_PORT.name(), "not_a_number")]) {
            return;
        }
        assert_eq!(SCRATCH_PORT.inet_port(5064), 5064);
        clear(SCRATCH_PORT);
        // Unset: the compiled "5064" default parses, silently.
        assert_eq!(SCRATCH_PORT.inet_port(5064), 5064);
    }

    /// An empty value is "not configured" for `envGetConfigParamPtr`, so
    /// `envGetLongConfigParam` fails and the port falls back to `fallback`.
    #[test]
    fn test_env_inet_port_empty_value_is_a_failed_fetch() {
        if own_process::rerun_with_env(&[(SCRATCH.name(), "")]) {
            return;
        }
        assert_eq!(SCRATCH.get(), None);
        assert_eq!(SCRATCH.inet_port(5064), 5064);
    }

    #[test]
    fn test_env_inet_port_lenient_whitespace_and_suffix() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // C `sscanf("%ld")` accepts leading whitespace + trailing junk;
        // `u16::parse` would reject both.
        set(SCRATCH_PORT, " 6064");
        assert_eq!(SCRATCH_PORT.inet_port(5064), 6064);
        set(SCRATCH_PORT, "6064abc");
        assert_eq!(SCRATCH_PORT.inet_port(5064), 6064);
    }

    /// C copies the value into `char text[128]`, so a digit run that only
    /// starts past byte 127 is invisible to `sscanf`.
    #[test]
    fn test_env_inet_port_truncates_at_the_c_buffer_length() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        set(SCRATCH_PORT, format!("{}6064", " ".repeat(130)));
        assert_eq!(SCRATCH_PORT.inet_port(5064), 5064);
        // The same digits inside the first 127 bytes are seen.
        set(SCRATCH_PORT, format!("{}6064", " ".repeat(100)));
        assert_eq!(SCRATCH_PORT.inet_port(5064), 6064);
    }

    #[test]
    fn test_env_inet_port_rejects_reserved_and_out_of_range_ports() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // C `envGetInetPortConfigParam` rejects port <= IPPORT_USERRESERVED
        // (5000) or > USHRT_MAX, falling back to the compiled default.
        for bad in [
            "0", "1", "80", "443", "3000", "5000", "-1", "65536", "70000", "99999",
        ] {
            set(SCRATCH_PORT, bad);
            assert_eq!(
                SCRATCH_PORT.inet_port(5064),
                5064,
                "out-of-range port {bad:?} must fall back to default"
            );
        }
        // 5001 is the first acceptable port (> IPPORT_USERRESERVED).
        set(SCRATCH_PORT, "5001");
        assert_eq!(SCRATCH_PORT.inet_port(5064), 5001);
        set(SCRATCH_PORT, "65535");
        assert_eq!(SCRATCH_PORT.inet_port(5064), 65535);
    }

    #[test]
    fn test_get_bool_only_yes_case_insensitive() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // C `envGetBoolConfigParam`: true iff epicsStrCaseCmp(text,"yes")==0.
        for truthy in &["yes", "YES", "Yes", "yEs", "yeS"] {
            set(SCRATCH, truthy);
            assert_eq!(SCRATCH.bool(), Some(true), "{truthy:?} must be true");
        }
        for falsy in &[
            "1", "true", "TRUE", "on", "yes ", " yes", "yes\n", "no", "0",
        ] {
            set(SCRATCH, falsy);
            assert_eq!(SCRATCH.bool(), Some(false), "{falsy:?} must be false");
        }
        // Empty value AND empty compiled default: C's -1 status, caller's
        // initializer survives.
        set(SCRATCH, "");
        assert_eq!(SCRATCH.bool(), None);
        clear(SCRATCH);
        assert_eq!(SCRATCH.bool(), None);
        // Not UTF-8 is set and not `yes`; it never falls back to the default.
        #[cfg(unix)]
        {
            use std::os::unix::ffi::OsStrExt;
            let yes = EnvParam::new(SCRATCH.name(), "YES");
            set(yes, std::ffi::OsStr::from_bytes(b"y\xffes"));
            assert_eq!(yes.bool(), Some(false));
        }
    }

    /// `long_or_default` is C's `long i = <default>; envGetLongConfigParam(...)`
    /// — a rejected value leaves the compiled default standing.
    #[test]
    fn test_long_or_default_keeps_the_table_default_on_garbage() {
        if own_process::rerun_with_env(&[(IOCSH_HISTSIZE.name(), None::<&str>)]) {
            return;
        }
        assert_eq!(IOCSH_HISTSIZE.long_or_default(), 50);
        set(IOCSH_HISTSIZE, "garbage");
        assert_eq!(IOCSH_HISTSIZE.long_or_default(), 50);
        set(IOCSH_HISTSIZE, "1000");
        assert_eq!(IOCSH_HISTSIZE.long_or_default(), 1000);
    }

    /// `envPrtConfigParam`: `NAME: value`, or `NAME is undefined` when the
    /// resolved value is empty. Both forms verified against compiled C
    /// (`env -i softIoc <<< epicsPrtEnvParams`).
    #[test]
    fn describe_matches_env_prt_config_param() {
        if own_process::rerun_with_env(&silent_table()) {
            return;
        }
        assert_eq!(
            EPICS_CA_ADDR_LIST.describe(),
            "EPICS_CA_ADDR_LIST is undefined"
        );
        assert_eq!(
            EPICS_CA_SERVER_PORT.describe(),
            "EPICS_CA_SERVER_PORT: 5064"
        );
        set(EPICS_CA_ADDR_LIST, "10.0.0.1");
        assert_eq!(
            EPICS_CA_ADDR_LIST.describe(),
            "EPICS_CA_ADDR_LIST: 10.0.0.1"
        );
    }

    #[cfg(unix)]
    #[test]
    fn hostname_is_the_gethostname_bytes() {
        let mut buf = [0u8; 256];
        // SAFETY: `buf` outlives the call and its length is passed.
        assert_eq!(
            unsafe { libc::gethostname(buf.as_mut_ptr().cast(), buf.len()) },
            0
        );
        let len = buf.iter().position(|&b| b == 0).unwrap();
        assert_eq!(hostname(), Some(buf[..len].to_vec()));
    }

    /// The row-by-row diff against the BUILT C.
    ///
    /// The fixture is the verbatim stdout of
    ///
    /// ```text
    /// printf 'epicsPrtEnvParams\nexit\n' | env -i epics-base/bin/linux-x86_64/softIoc
    /// ```
    ///
    /// i.e. C walking its generated `env_param_list[]` with nothing in the
    /// environment. Every name, every position, and every compiled default is
    /// pinned by it — a dropped parameter, a reordered one, or a default that
    /// drifts from `CONFIG_ENV` all fail here.
    ///
    /// This reads the TABLE, not the process environment, so it is independent
    /// of whatever the developer's shell exports (and needs no `#[serial]`).
    /// `describe()`'s env-override path is covered by
    /// `describe_matches_env_prt_config_param`.
    #[test]
    #[cfg(all(target_os = "linux", target_arch = "x86_64", target_env = "gnu"))]
    fn env_param_list_matches_compiled_c() {
        let expected = include_str!("testdata/epicsPrtEnvParams.txt");
        let ours: Vec<String> = ENV_PARAM_LIST
            .iter()
            .map(|p| {
                if p.default_str().is_empty() {
                    format!("{} is undefined", p.name())
                } else {
                    format!("{}: {}", p.name(), p.default_str())
                }
            })
            .collect();
        let theirs: Vec<&str> = expected.lines().collect();
        assert_eq!(
            ours.len(),
            theirs.len(),
            "C's env_param_list[] has {} rows, ours has {}",
            theirs.len(),
            ours.len()
        );
        for (i, (a, b)) in ours.iter().zip(&theirs).enumerate() {
            assert_eq!(a, b, "row {i} differs from compiled C");
        }
    }

    /// The IOC shell's own environment, diffed against compiled C.
    ///
    /// Fixture: `printf 'epicsEnvShow\nexit\n' | env -i softIoc` (7.0.10.1-DEV,
    /// linux-x86_64), keeping the variables `iocshRegisterCommon` sets and
    /// dropping the two the OS supplies (`PWD`) — nine names, nine values.
    ///
    /// A `.db` or an `st.cmd` that expands `$(EPICS_VERSION_FULL)` or `$(ARCH)`
    /// resolves under C; before this it silently did not resolve here. Note
    /// `EPICS_VERSION_SITE` is *set and empty*, not absent — an empty
    /// `epicsEnvSet` value is still a variable, and `$(EPICS_VERSION_SITE)`
    /// expands to nothing rather than failing.
    #[test]
    #[cfg(all(target_os = "linux", target_arch = "x86_64", target_env = "gnu"))]
    fn iocsh_registers_the_version_env_vars_c_does() {
        let expected = include_str!("testdata/iocshRegisterCommon.txt");
        let unset: Vec<(&str, Option<&str>)> = expected
            .lines()
            .filter_map(|l| l.split_once('='))
            .map(|(name, _)| (name, None))
            .collect();
        if own_process::rerun_with_env(&unset) {
            return;
        }

        register_iocsh_env_vars();

        for (i, line) in expected.lines().enumerate() {
            let (name, value) = line.split_once('=').expect("NAME=value");
            assert_eq!(
                std::env::var(name).ok().as_deref(),
                Some(value),
                "line {i}: C's iocshRegisterCommon publishes `{line}`"
            );
        }
    }

    #[test]
    fn a_pair_the_environment_cannot_hold_is_reported_and_skipped() {
        if own_process::rerun_with_env(&[(SCRATCH.name(), None::<&str>)]) {
            return;
        }
        let before: Vec<_> = std::env::vars_os().collect();
        let log = crate::runtime::log::ErrlogCapture::start();
        super::set("", "x");
        super::set("=A", "x");
        super::set("A=B", "x");
        super::set("\0A", "x\0y");
        super::set_default("A=B", "x");
        super::unset("");
        super::unset("A=B");
        assert_eq!(
            log.finish(),
            [
                "setenv(\"\", \"x\") -> 22\n",
                "setenv(\"=A\", \"x\") -> 22\n",
                "setenv(\"A=B\", \"x\") -> 22\n",
                "setenv(\"\", \"x\") -> 22\n",
                "setenv(\"A=B\", \"x\") -> 22\n",
                "unsetenv(\"\") -> 22\n",
                "unsetenv(\"A=B\") -> 22\n",
            ]
        );
        assert_eq!(std::env::vars_os().collect::<Vec<_>>(), before);

        let cut = format!("{}\0Z", SCRATCH.name());
        super::set(&cut, "v=w\0y");
        assert_eq!(std::env::var(SCRATCH.name()).as_deref(), Ok("v=w"));
        super::unset(&cut);
        assert_eq!(std::env::var_os(SCRATCH.name()), None);
    }

    #[test]
    fn a_held_environment_answers_until_the_next_hold() {
        const LATER: &str = "_EPICS_RT_TEST_LATER";
        let p = SCRATCH.name();
        if own_process::rerun_with_env(&[(p, Some("start")), (LATER, None)]) {
            return;
        }
        let other = |name: &str, value: &str| {
            // SAFETY: the only other thread is libtest's, waiting for this test.
            unsafe { own_process::set_in_own_process(name, value) };
        };
        let live = |name| std::env::var(name).ok();
        let some = |value: &str| Some(value.to_string());

        other(p, "before");
        assert_eq!(get_lossy(p), some("before"));
        hold();
        other(p, "after");
        other(LATER, "after");
        assert_eq!(get_lossy(p), some("before"));
        assert_eq!(get(LATER), None);
        #[cfg(windows)]
        assert_eq!(get_lossy(p.to_ascii_lowercase()), some("before"));

        super::set(p, "set");
        assert_eq!((get_lossy(p), live(p)), (some("set"), some("set")));
        super::set_default(p, "default");
        assert_eq!(get_lossy(p), some("set"));
        super::unset(p);
        assert_eq!((get(p), live(p)), (None, None));
        super::set_default(p, "default");
        assert_eq!((get_lossy(p), live(p)), (some("default"), some("default")));
        register_iocsh_env_vars();
        assert_eq!(
            get_lossy("EPICS_VERSION_FULL").as_deref(),
            Some(crate::runtime::version::EPICS_VERSION_FULL)
        );

        other(p, "later");
        hold();
        assert_eq!(get_lossy(p), some("later"));
        assert_eq!(get_lossy(LATER), some("after"));
    }

    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn the_local_time_of_a_held_environment_is_in_the_zone_of_the_hold() {
        if own_process::rerun_with_env(&[("TZ", Some("XST-05:30"))]) {
            return;
        }
        assert_eq!(local_now("%z"), "+0530");
        hold();
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("TZ", "YST-01") };
        assert_eq!(local_now("%z"), "+0530");
    }

    /// glibc opens the file `TZ` names, a fifo here, so that `hold` is in
    /// glibc for as long as this test wants.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn no_other_thread_sets_a_variable_while_hold_is_in_a_library() {
        if own_process::rerun_holding(|| {
            let dir = tempfile::tempdir().unwrap();
            let fifo = dir.path().join("zone").to_str().unwrap().to_string();
            let path = std::ffi::CString::new(fifo.as_str()).unwrap();
            // SAFETY: the path is a C string.
            assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
            (dir, vec![("TZ", format!(":{fifo}"))])
        }) {
            return;
        }
        let zone = std::env::var("TZ").unwrap();
        std::thread::scope(|s| {
            s.spawn(hold);
            // Returns when glibc has opened the other end; it reads until
            // this one is closed.
            let zone = std::fs::OpenOptions::new()
                .write(true)
                .open(&zone[1..])
                .unwrap();
            assert!(HELD.try_write().is_none());
            drop(zone);
        });
        super::set(SCRATCH.name(), "after");
        assert_eq!(get_lossy(SCRATCH.name()).as_deref(), Some("after"));
    }

    /// No walk of the environment survives the array this leaves in its
    /// place.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn a_held_environment_leaves_the_libraries_nothing_to_read() {
        unsafe extern "C" {
            static mut environ: *const *const libc::c_char;
        }
        if own_process::rerun_with_env(&[(SCRATCH.name(), Some("v"))]) {
            return;
        }
        hold();
        // SAFETY: as in the test above; a walk faults, which is the test.
        let whole = unsafe { environ };
        // SAFETY: as above.
        unsafe { environ = std::ptr::dangling() };
        assert_eq!(get_lossy(SCRATCH.name()).as_deref(), Some("v"));
        #[cfg(tokio_backend)]
        {
            super::super::task::current_thread_runtime().unwrap();
            super::super::task::own_runtime().unwrap();
        }
        let found = std::net::ToSocketAddrs::to_socket_addrs(&("localhost", 0));
        local_now("%z");
        // SAFETY: as above.
        unsafe { environ = whole };
        assert!(found.is_ok());
    }

    /// `setenv` moves the table under a `getenv`: without the `hold`, glibc
    /// before 2.41 ends this by SIGSEGV.
    #[cfg(all(unix, not(epics_embedded_target)))]
    #[test]
    fn a_held_environment_is_read_beside_a_foreign_setenv() {
        use std::sync::atomic::{AtomicBool, Ordering};
        if own_process::rerun_with_env(&[(SCRATCH.name(), Some("v"))]) {
            return;
        }
        hold();
        let done = AtomicBool::new(false);
        std::thread::scope(|s| {
            for _ in 0..4 {
                s.spawn(|| {
                    while !done.load(Ordering::Relaxed) {
                        assert_eq!(SCRATCH.get().as_deref(), Some("v"));
                        assert_eq!(get("_EPICS_RT_NONEXISTENT_VAR_12345"), None);
                    }
                });
            }
            for i in 0..20_000 {
                let name = std::ffi::CString::new(format!("_EPICS_RT_TEST_{i}")).unwrap();
                // SAFETY: two NUL-terminated strings, and no thread of this
                // process reads the environment through libc.
                assert_eq!(unsafe { libc::setenv(name.as_ptr(), name.as_ptr(), 1) }, 0);
            }
            done.store(true, Ordering::Relaxed);
        });
    }

    #[cfg(all(unix, not(epics_embedded_target)))]
    #[test]
    fn user_name_is_the_passwd_name_not_user() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use std::os::unix::ffi::OsStrExt;
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("USER", std::ffi::OsStr::from_bytes(b"op\xff")) };
        let got = user_name();
        // SAFETY: getpwuid on the test thread; fields are copied before return.
        let want = unsafe {
            let pw = libc::getpwuid(libc::getuid());
            assert!(!pw.is_null(), "test needs a passwd entry");
            std::ffi::CStr::from_ptr((*pw).pw_name).to_bytes().to_vec()
        };
        assert_eq!(got, Some(want));
    }

    /// A passwd entry whose lookup needs a buffer of several MiB is still
    /// read, as C's `getpwuid` reads it.
    #[cfg(all(unix, not(epics_embedded_target)))]
    #[test]
    fn a_passwd_entry_that_needs_several_mebibytes_is_read() {
        const NEEDS: usize = 4 << 20;
        let lookup = |pw: *mut libc::passwd, buf: *mut libc::c_char, len, out: *mut *mut _| {
            if len < NEEDS {
                return libc::ERANGE;
            }
            // SAFETY: `nss_entry` passes its own live `pw`, `buf` of `len`
            // bytes, and `out`; the entry is zeroed before its name is set.
            unsafe {
                std::ptr::copy_nonoverlapping(c"op".as_ptr(), buf, 3);
                pw.write(std::mem::zeroed());
                (*pw).pw_name = buf;
                *out = pw;
            }
            0
        };
        // SAFETY: `lookup` fills its entry as `nss_entry` requires, and
        // points `pw_name` at a NUL-terminated name.
        let name = unsafe {
            nss_entry(lookup, |pw| {
                std::ffi::CStr::from_ptr(pw.pw_name).to_bytes().to_vec()
            })
        };
        assert_eq!(name, Ok(Some(b"op".to_vec())));
    }

    /// An NSS module that answers "too small" at every size is refused at
    /// [`LOOKUP_BUF_MAX`], having tried that size, instead of growing into
    /// the host's memory.
    #[cfg(all(unix, not(epics_embedded_target)))]
    #[test]
    fn an_entry_that_never_fits_is_refused_at_the_bound() {
        let largest = std::cell::Cell::new(0);
        // SAFETY: the lookup never reports an entry.
        let got = unsafe {
            nss_entry(
                |_: *mut libc::group, _, len, _| {
                    largest.set(len);
                    libc::ERANGE
                },
                |_| (),
            )
        };
        assert_eq!(got, Err(LookupBufError::Outgrown));
        assert_eq!(largest.get(), LOOKUP_BUF_MAX);
    }

    /// A lookup buffer only grows: a length at or below its own keeps every
    /// element, and a longer one appends `fill`.
    #[cfg(all(unix, not(epics_embedded_target)))]
    #[test]
    fn a_lookup_buffer_never_shrinks() {
        let mut buf = vec![7u8; 8];
        assert_eq!(grow_lookup_buffer(&mut buf, 4, 0), Ok(()));
        assert_eq!(buf, [7; 8]);
        assert_eq!(grow_lookup_buffer(&mut buf, 8, 0), Ok(()));
        assert_eq!(buf, [7; 8]);
        assert_eq!(grow_lookup_buffer(&mut buf, 10, 0), Ok(()));
        assert_eq!(buf, [7, 7, 7, 7, 7, 7, 7, 7, 0, 0]);
    }

    /// A Windows process has a user, so a CA client there is not nameless.
    #[cfg(windows)]
    #[test]
    fn user_name_reports_the_windows_user() {
        assert!(user_name().is_some());
    }
}
