//! Helpers shared across `interop_pvxs.rs` sub-modules.
//!
//! pvxs binaries are not on PATH by default. We look them up
//! under `<pvxs>/bin/<host-arch>/` (the layout a local build
//! produces), then fall back to PATH. When spawning
//! the binary, prepend `<pvxs>/lib/<host-arch>/` to
//! `DYLD_LIBRARY_PATH` (mac) / `LD_LIBRARY_PATH` (linux) so the
//! bundled libpvxs is found.

// main.rs declares it once: the wire_golden modules use it too.
#[cfg(tokio_backend)]
pub(crate) use crate::interop_helpers_pv_builders as pv_builders;

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use named_port::HeldPort;

/// The pvxs checkout, via the shared resolver (`PVXS_HOME` overrides it).
///
/// This used to fall back to `$HOME/codes/pvxs`, and before that to a
/// hard-coded `/Users/<name>/codes/pvxs`; on a machine where the checkout
/// lives anywhere else every interop test silently reported SKIP — which
/// nextest prints as a pass. Resolution failure is now fatal, matching the
/// parity guards, and so is a resolved tree whose binaries are not built
/// (see `require_pvxs`).
fn pvxs_home() -> PathBuf {
    epics_base_rs::reference::reference_root(epics_base_rs::reference::ReferenceTree::Pvxs)
}

/// The EPICS base checkout, via the same resolver (`EPICS_BASE` overrides it).
///
/// Only the C++ helper builds below need it, and they used to resolve it
/// themselves with a `$HOME/epics/epics-base` fallback — six copies of it.
/// On any host where base lives elsewhere that fallback failed a path
/// check and skipped, so `reverse_server`-backed interop ran nowhere but
/// the author's laptop while reporting green everywhere else.
fn epics_base_home() -> PathBuf {
    epics_base_rs::reference::reference_root(epics_base_rs::reference::ReferenceTree::Base)
}

/// The TLS-enabled pvxs build, when this host has one.
///
/// pvxs master still links without OpenSSL — the feature lives on the
/// upstream `tls` branch, so it is a *separate* checkout from
/// [`pvxs_home`] and a host without it is normal, which is why this
/// returns `None` instead of resolving through
/// `epics_base_rs::reference` (that resolver is deliberately fatal).
///
/// `PVXS_TLS_HOME` names it; otherwise we walk the ancestors of this
/// crate for a `pvxs-tls` sibling, the convention `reference` uses,
/// rather than the `$HOME/codes/pvxs-tls` that `tls_interop` and
/// `tls_mtls` each hard-coded — on a host that keeps it anywhere else
/// both tests skipped, and nextest prints a skip as a pass.
#[cfg(all(feature = "tls", tokio_backend))]
pub fn pvxs_tls_home() -> Option<PathBuf> {
    const CANDIDATES: &[&str] = &[
        "pvxs-tls",
        "codes/pvxs-tls",
        "work/pvxs-tls",
        "epics-modules/pvxs-tls",
        "work/epics-modules/pvxs-tls",
    ];
    // A built tree is the sentinel: the point of this checkout is the
    // binaries, and an unbuilt one is as useless as an absent one.
    let built = |root: PathBuf| root.join("bin").join(pvxs_arch()).is_dir().then_some(root);
    if let Ok(explicit) = std::env::var("PVXS_TLS_HOME") {
        return built(PathBuf::from(explicit));
    }
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .flat_map(|a| CANDIDATES.iter().map(move |c| a.join(c)))
        .find_map(built)
}

/// Host-arch name pvxs uses for its `bin/` and `lib/`
/// subdirectories. Matches `EPICS_HOST_ARCH`. We only support
/// the platforms the maintainer actually builds on.
pub fn pvxs_arch() -> &'static str {
    #[cfg(all(target_os = "macos", target_arch = "aarch64"))]
    {
        "darwin-aarch64"
    }
    #[cfg(all(target_os = "macos", target_arch = "x86_64"))]
    {
        "darwin-x86_64"
    }
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    {
        "linux-x86_64"
    }
    #[cfg(all(target_os = "linux", target_arch = "aarch64"))]
    {
        "linux-aarch64"
    }
    #[cfg(not(any(target_os = "macos", target_os = "linux")))]
    {
        ""
    }
}

pub fn pvxs_bin_dir() -> PathBuf {
    pvxs_home().join("bin").join(pvxs_arch())
}

pub fn pvxs_lib_dir() -> PathBuf {
    pvxs_home().join("lib").join(pvxs_arch())
}

pub fn pvxs_dbd_dir() -> PathBuf {
    pvxs_home().join("dbd")
}

/// Locate a pvxs binary by name. Returns the full path if found,
/// `None` otherwise. Searches the resolved tree's `bin/<arch>/<name>`
/// first; falls back to PATH via `which`.
pub fn locate_pvxs(name: &str) -> Option<PathBuf> {
    let direct = pvxs_bin_dir().join(name);
    if direct.is_file() {
        return Some(direct);
    }
    Command::new("which")
        .arg(name)
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .output()
        .ok()
        .and_then(|out| {
            if !out.status.success() {
                return None;
            }
            let s = String::from_utf8(out.stdout).ok()?;
            let p = PathBuf::from(s.trim());
            p.is_file().then_some(p)
        })
}

/// Resolve the named pvxs binary, failing the test when it cannot be found:
/// an early return would score as a pass.
pub fn require_pvxs(name: &str) -> PathBuf {
    locate_pvxs(name).unwrap_or_else(|| {
        panic!(
            "pvxs binary `{name}` not found under {:?} or on PATH; \
             build pvxs in `{:?}` to run this interop test.",
            pvxs_bin_dir(),
            pvxs_home(),
        )
    })
}

/// How many times a pvxs process is started before its failure stands.
const RANDOM_UDP_ATTEMPTS: usize = 8;

/// Whether a pvxs process's output shows it lost a port to another socket,
/// the only failure a fresh attempt is allowed to absorb. The rerun is
/// justified only because the test needs the port it picked: the number was
/// free when picked and released, and pvxs itself refuses a taken one.
///
/// - `Unable to bind random UDP`: a client context binds a random UDP4 port,
///   then the same port on UDP6 (`client.cpp:576-594`), and no variable skips
///   the second bind. It throws before sending anything. Every process that
///   builds a client prints it: the tools, softIocPVX's pvalink, a client
///   helper.
/// - `Error in pvxsBaseRegistrar : Address already in use`: softIocPVX's
///   server binds the search port a test picked and released
///   (`server.cpp:423`, `udp_collector.cpp:151`) at registration, and the
///   registrar prints the throw (`iochooks.cpp:509`) and serves nothing.
/// - `Server unable to bind port`: a server's picked TCP port was taken, and
///   it serves on another one (`serverconn.cpp:443-463`).
/// - RSRV's report that softIocPVX's CA server lost its probed
///   `EPICS_CAS_SERVER_PORT`, read as softIoc's is
///   ([`named_port::verdict::softioc_verdict`]).
pub fn port_collision(text: &str) -> bool {
    text.contains("Unable to bind random UDP")
        || text.contains("Error in pvxsBaseRegistrar : Address already in use")
        || text.contains("Server unable to bind port")
        || named_port::verdict::softioc_verdict(text)
            == named_port::verdict::SoftIocVerdict::PortTaken
}

/// Run `attempt` until the output `text` reads from its result does not show
/// [`port_collision`], at most [`RANDOM_UDP_ATTEMPTS`] times.
pub fn rerun_pvxs<T>(mut attempt: impl FnMut() -> T, text: impl Fn(&T) -> String) -> T {
    for _ in 1..RANDOM_UDP_ATTEMPTS {
        let out = attempt();
        if !port_collision(&text(&out)) {
            return out;
        }
    }
    attempt()
}

/// `Command::output` for a pvxs process that runs to completion, through
/// [`rerun_pvxs`].
pub trait PvxsOutput {
    fn pvxs_output(&mut self) -> std::io::Result<std::process::Output>;
}

impl PvxsOutput for Command {
    fn pvxs_output(&mut self) -> std::io::Result<std::process::Output> {
        rerun_pvxs(
            || self.output(),
            |out| match out {
                Ok(out) => String::from_utf8_lossy(&out.stderr).into_owned(),
                Err(_) => String::new(),
            },
        )
    }
}

/// Where a [`start_pvxs`] process writes its stdout and stderr.
pub struct PvxsLogs {
    pub out: PathBuf,
    pub err: PathBuf,
}

impl PvxsLogs {
    /// `<tag>.out` / `<tag>.err` in `dir`.
    pub fn in_dir(dir: &Path, tag: &str) -> Self {
        Self {
            out: dir.join(format!("{tag}.out")),
            err: dir.join(format!("{tag}.err")),
        }
    }

    /// Both logs, stdout first.
    pub fn text(&self) -> String {
        [&self.out, &self.err]
            .map(|f| std::fs::read_to_string(f).unwrap_or_default())
            .join("\n")
    }

    /// Where attempt `n`'s logs are kept once a later attempt replaces it.
    pub fn kept(&self, n: usize) -> Self {
        let tag = |p: &Path| PathBuf::from(format!("{}.{n}", p.display()));
        Self {
            out: tag(&self.out),
            err: tag(&self.err),
        }
    }

    /// The logs and every attempt's kept copy.
    pub fn remove_all(&self) {
        for logs in (1..=RANDOM_UDP_ATTEMPTS).map(|n| self.kept(n)) {
            let _ = std::fs::remove_file(&logs.out);
            let _ = std::fs::remove_file(&logs.err);
        }
        let _ = std::fs::remove_file(&self.out);
        let _ = std::fs::remove_file(&self.err);
    }
}

/// Start a long-running pvxs process: `build` makes one attempt's command and
/// the value `ready` is judged against, and the process is returned once
/// `ready` holds on its logs. Only a [`port_collision`] is built afresh, at
/// most [`RANDOM_UDP_ATTEMPTS`] times, its logs kept at [`PvxsLogs::kept`]; an
/// exit or 5 s without `ready` is the error, with its whole output.
pub fn start_pvxs<T>(
    logs: &PvxsLogs,
    mut build: impl FnMut() -> (Command, T),
    mut ready: impl FnMut(&T, &str) -> bool,
) -> Result<(DropChild, T), String> {
    let mut kept = Vec::new();
    // A lost attempt's value, and the leases in it, outlive the search, so a
    // rerun cannot redraw a number a killed attempt's beacons still name.
    let mut lost = Vec::new();
    let mut last = String::new();
    let fail = |why: String, text: String, kept: &[PathBuf]| {
        Err(format!(
            "{why}; earlier attempts' logs: {kept:?}\n--- output ---\n{text}"
        ))
    };
    for n in 1..=RANDOM_UDP_ATTEMPTS {
        let (mut cmd, value) = build();
        let child = cmd
            .stdout(std::fs::File::create(&logs.out).expect("create stdout log"))
            .stderr(std::fs::File::create(&logs.err).expect("create stderr log"))
            .spawn()
            .unwrap_or_else(|e| panic!("spawn {:?}: {e}", cmd.get_program()));
        let mut proc = DropChild {
            child,
            ports: Vec::new(),
        };
        let mut polls = 0;
        loop {
            // Exit first, so the text read after it is the whole output.
            let exit = proc.child.try_wait().ok().flatten();
            let text = logs.text();
            if port_collision(&text) {
                last = text;
                break;
            }
            if exit.is_none() && ready(&value, &text) {
                return Ok((proc, value));
            }
            if let Some(status) = exit {
                return fail(format!("attempt {n} exited: {status}"), text, &kept);
            }
            polls += 1;
            if polls == 50 {
                return fail(format!("attempt {n} not ready within 5 s"), text, &kept);
            }
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
        drop(proc);
        lost.push(value);
        let to = logs.kept(n);
        std::fs::rename(&logs.out, &to.out).expect("keep stdout log");
        std::fs::rename(&logs.err, &to.err).expect("keep stderr log");
        kept.extend([to.out, to.err]);
    }
    fail(
        format!("all {RANDOM_UDP_ATTEMPTS} attempts lost a port"),
        last,
        &kept,
    )
}

/// A lost attempt's value is still alive when the next attempt is built.
#[test]
fn a_lost_attempts_value_lives_until_start_pvxs_returns() {
    struct Alive(std::rc::Rc<std::cell::Cell<usize>>);
    impl Drop for Alive {
        fn drop(&mut self) {
            self.0.set(self.0.get() - 1);
        }
    }
    let dir = tempfile::tempdir().expect("tempdir");
    let alive = std::rc::Rc::new(std::cell::Cell::new(0));
    let mut built = 0;
    let build = || {
        built += 1;
        assert_eq!(alive.get(), built - 1, "a lost attempt's value was dropped");
        alive.set(built);
        let say = if built == 1 {
            "Server unable to bind port"
        } else {
            "ready"
        };
        let mut cmd = Command::new("sh");
        cmd.args(["-c", &format!("echo '{say}'; exec sleep 30")]);
        (cmd, Alive(alive.clone()))
    };
    let logs = PvxsLogs::in_dir(dir.path(), "fake");
    let started = start_pvxs(&logs, build, |_, text| text.contains("ready"));
    assert!(started.is_ok(), "{:?}", started.err());
}

/// An IOC is ready once iocInit has ended and `addr` accepts. The listen
/// socket accepts before iocInit runs, and the pvalink client context built
/// inside iocInit can still abort, so the connect alone proves nothing.
pub fn ioc_ready(addr: &std::net::SocketAddr, text: &str) -> bool {
    text.contains("All initialization complete")
        && std::net::TcpStream::connect_timeout(addr, std::time::Duration::from_millis(100)).is_ok()
}

/// Build a `Command` for a pvxs binary, with `DYLD_LIBRARY_PATH`
/// (macOS) / `LD_LIBRARY_PATH` (linux) extended with the libpvxs directory
/// of the tree it came from — `<root>/lib/<arch>` beside `<root>/bin/<arch>`,
/// so a [`pvxs_tls_home`] binary loads its own — else [`pvxs_lib_dir`].
pub fn pvxs_command(bin: &Path) -> Command {
    let mut cmd = Command::new(bin);
    let lib = bin
        .ancestors()
        .nth(3)
        .map(|root| root.join("lib").join(pvxs_arch()))
        .filter(|lib| lib.is_dir())
        .unwrap_or_else(pvxs_lib_dir);
    if lib.is_dir() {
        let var = if cfg!(target_os = "macos") {
            "DYLD_LIBRARY_PATH"
        } else {
            "LD_LIBRARY_PATH"
        };
        let prev = std::env::var(var).unwrap_or_default();
        let joined = if prev.is_empty() {
            lib.display().to_string()
        } else {
            format!("{}:{}", lib.display(), prev)
        };
        cmd.env(var, joined);
    }
    cmd
}

/// softIocPVX on `db` with `-S`, serving CA on `ca`, and the leases of the
/// PVA TCP and search numbers it names, TCP first.
///
/// The CA port is named, because `0` is out of range and falls back to 5064
/// (`envSubr.c:410`), where another IOC's steal suspends this one's iocInit.
pub fn soft_ioc_pvx_command(ioc_bin: &Path, db: &Path, ca: u16) -> (Command, [HeldPort; 2]) {
    let (tcp, search) = (HeldPort::tcp(), HeldPort::udp());
    let mut cmd = pvxs_command(ioc_bin);
    cmd.arg("-D")
        .arg(pvxs_dbd_dir().join("softIocPVX.dbd"))
        .arg("-d")
        .arg(db)
        .arg("-S")
        .env("EPICS_PVAS_SERVER_PORT", tcp.port.to_string())
        .env("EPICS_PVAS_BROADCAST_PORT", search.port.to_string())
        .env("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_CAS_SERVER_PORT", ca.to_string())
        .env("EPICS_CA_SERVER_PORT", ca.to_string());
    (cmd, [tcp, search])
}

/// softIocPVX on `db` with `-S`, its output in `dir`'s `ioc.out`/`ioc.err`,
/// and the PVA TCP port it serves.
#[cfg(tokio_backend)]
pub fn spawn_soft_ioc_pvx(ioc_bin: &Path, db: &Path, dir: &Path) -> (DropChild, u16) {
    let logs = PvxsLogs::in_dir(dir, "ioc");
    let build = || {
        let ca = HeldPort::tcp_and_udp();
        let (cmd, [tcp, search]) = soft_ioc_pvx_command(ioc_bin, db, ca.port);
        (cmd, [tcp, search, ca])
    };
    let ready = |ports: &[HeldPort; 3], text: &str| {
        ioc_ready(
            &std::net::SocketAddr::from(([127, 0, 0, 1], ports[0].port)),
            text,
        )
    };
    match start_pvxs(&logs, build, ready) {
        Ok((mut ioc, ports)) => {
            let tcp = ports[0].port;
            ioc.ports.extend(ports);
            (ioc, tcp)
        }
        Err(text) => panic!("softIocPVX did not come up:\n{text}"),
    }
}

/// [`start_pvxs`] for a `cpp_helpers` server, ready once it writes `ready`,
/// and the port it serves. Its logs go next to the ready file and are gone
/// once it is up; a failed start leaves them for the error to name.
pub fn start_cpp_server(helper: &Path, ready: &ReadyFile, extra: &[&str]) -> (DropChild, u16) {
    let logs = PvxsLogs {
        out: ready.path().with_extension("out"),
        err: ready.path().with_extension("err"),
    };
    let build = || {
        // A failed attempt's file would read as this one's.
        let _ = std::fs::remove_file(ready.path());
        let port = HeldPort::tcp();
        let mut cmd = pvxs_command(helper);
        cmd.arg("--port")
            .arg(port.port.to_string())
            .arg("--ready")
            .arg(ready.path())
            .args(extra);
        (cmd, port)
    };
    let started = start_pvxs(&logs, build, |_, _| ready.is_up());
    if started.is_ok() {
        logs.remove_all();
    }
    match started {
        Ok((mut srv, port)) => {
            let n = port.port;
            srv.ports.push(port);
            (srv, n)
        }
        Err(text) => panic!("{} did not become ready:\n{text}", helper.display()),
    }
}

/// A helper's "I am listening" handshake file, on a path no other process can
/// pick.
///
/// The five call sites each spelled this as
/// `std::env::temp_dir().join(format!("<tag>.{port}"))`, which is machine-global
/// twice over: `/tmp` is shared by every checkout and every concurrent panel on
/// the host, and the only thing distinguishing one test's file from another's
/// was an ephemeral port that the OS is free to hand to a different process a
/// moment later. A stale file left by a killed run — or a live one from a
/// sibling worktree — reads as "the helper is up" before it has bound anything,
/// and the test then talks to a port nobody is listening on and times out.
///
/// The path is minted from the pid and a counter instead, under this checkout's
/// own `target/tmp` ([`helper_out_dir`]), so it is unique by construction rather
/// than unique by luck, and `Drop` removes it on every exit path including a
/// panicking one.
pub struct ReadyFile {
    path: PathBuf,
}

impl ReadyFile {
    pub fn new(tag: &str) -> Self {
        static SEQ: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = helper_out_dir();
        std::fs::create_dir_all(&dir).ok();
        Self {
            path: dir.join(format!("{tag}.{}.{n}.ready", std::process::id())),
        }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The helper writes the file once its listener is bound.
    pub fn is_up(&self) -> bool {
        self.path.exists()
    }
}

impl Drop for ReadyFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// A test's private view of what the Rust server logged while it ran.
///
/// The two tests that assert on server debug output each used to install
/// *the* process-global `tracing` subscriber themselves — `try_init()` with
/// the `Err` discarded, writing into a buffer private to that module. Only
/// the first install in a process takes effect, so when both tests ran in
/// one process the loser's buffer stayed empty and its assertion read that
/// emptiness as evidence: `pipeline_r20` reported
/// `monitor_pipeline_options` as regressed while the parser was fine and
/// the protocol had worked. It failed 8 of 8 runs at `--test-threads` 2 and
/// 4, and passed serially only because libtest orders tests alphabetically
/// and `pipeline_r20` sorts before `put_cross_impl`.
///
/// The subscriber is now installed once, by [`LogCapture::start`], and
/// writes to every live capture. Whoever starts first no longer decides who
/// gets output, and there is no `Err` to discard: a second installer would
/// mean some other code claimed the global, which panics here rather than
/// silently blinding a test.
///
/// Each capture owns a fresh buffer, so `text()` is what was logged since
/// `start()` — no snapshot-the-length-first arithmetic, which was the other
/// half of the old shape.
///
/// What this does NOT give you is isolation from a concurrently running
/// test: events carry no field naming the server that emitted them (see
/// `MONITOR INIT pipeline negotiated`, `server_native/tcp.rs:6938`, which
/// carries `ioid`/`queue_size`/`initial_nack` and nothing about the
/// instance), so a capture can see another test's server too. That direction
/// can only produce a false PASS, never the false FAILURE this type exists
/// to remove.
#[cfg(tokio_backend)]
pub struct LogCapture {
    id: u64,
    buf: std::sync::Arc<std::sync::Mutex<Vec<u8>>>,
}

#[cfg(tokio_backend)]
type CaptureList = std::sync::Mutex<Vec<(u64, std::sync::Arc<std::sync::Mutex<Vec<u8>>>)>>;

#[cfg(tokio_backend)]
fn live_captures() -> &'static CaptureList {
    static LIVE: std::sync::OnceLock<CaptureList> = std::sync::OnceLock::new();
    LIVE.get_or_init(Default::default)
}

/// Writes each formatted event into every live capture.
#[derive(Clone, Copy)]
#[cfg(tokio_backend)]
struct FanOut;

#[cfg(tokio_backend)]
impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for FanOut {
    type Writer = FanOut;
    fn make_writer(&'a self) -> Self::Writer {
        *self
    }
}

#[cfg(tokio_backend)]
impl std::io::Write for FanOut {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        // One `write` per formatted event, and the registry lock is held
        // across the fan-out, so an event lands whole in every buffer
        // rather than interleaved with a concurrent one.
        let live = live_captures().lock().unwrap_or_else(|e| e.into_inner());
        for (_, buf) in live.iter() {
            buf.lock()
                .unwrap_or_else(|e| e.into_inner())
                .extend_from_slice(bytes);
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[cfg(tokio_backend)]
impl LogCapture {
    /// Begin capturing `epics_pva_rs` debug output for this test.
    pub fn start() -> Self {
        static INSTALLED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
        static NEXT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

        let buf = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let id = NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        // Register before installing, so the installing test cannot miss an
        // event emitted between the two.
        live_captures()
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push((id, buf.clone()));

        INSTALLED.get_or_init(|| {
            use tracing_subscriber::{EnvFilter, fmt};
            fmt()
                .with_env_filter(
                    EnvFilter::try_new("epics_pva_rs=debug")
                        .unwrap_or_else(|_| EnvFilter::new("debug")),
                )
                .with_writer(FanOut)
                .with_ansi(false)
                .with_target(true)
                .try_init()
                .expect(
                    "LogCapture must own the process-global tracing subscriber; \
                     something else in this test binary installed one first, which \
                     leaves every capture empty and turns an assertion on server \
                     output into a false regression report",
                );
        });

        Self { id, buf }
    }

    /// Everything `epics_pva_rs` has logged since [`Self::start`].
    pub fn text(&self) -> String {
        let g = self.buf.lock().unwrap_or_else(|e| e.into_inner());
        String::from_utf8_lossy(&g).to_string()
    }
}

#[cfg(tokio_backend)]
impl Drop for LogCapture {
    fn drop(&mut self) {
        let mut live = live_captures().lock().unwrap_or_else(|e| e.into_inner());
        live.retain(|(id, _)| *id != self.id);
    }
}

/// Spawn a child process the test will tear down when dropped.
pub struct DropChild {
    pub child: Child,
    /// The numbers the child was named, leased until it is gone.
    pub ports: Vec<HeldPort>,
}

impl Drop for DropChild {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

// Convenience aliases — pvxs binary names actually used.
pub const PVXGET: &str = "pvxget";
pub const PVXPUT: &str = "pvxput";
#[cfg(tokio_backend)]
pub const PVXMONITOR: &str = "pvxmonitor";
pub const SOFT_IOC_PVX: &str = "softIocPVX";

// ─── C++ interop helpers ─────────────────────────────────────────────

/// The C++ helpers under `cpp_helpers/`, with the extra flags each needs.
///
/// Table-driven so the owner below has no per-helper branch: a helper is
/// its source stem plus its flags, and everything else about the build is
/// the same for all of them.
const CPP_HELPERS: &[(&str, &[&str])] = &[
    ("reverse_server", &[]),
    ("be_reverse_server", &["-DPVXS_ENABLE_EXPERT_API"]),
    ("r20_typed_monitor", &[]),
    ("partial_put", &[]),
    ("request_server", &[]),
];

/// Built helpers, keyed by name, so one process compiles each helper once.
///
/// It is NOT the concurrency guard, though it was written as one: nextest runs
/// every test in its own PROCESS, so a `static` mutex serialises nothing
/// between the four test modules that want `reverse_server`. What makes the
/// build safe against a concurrent one is [`publish_helper`]'s rename, not this
/// lock.
static CPP_HELPER_CACHE: std::sync::OnceLock<
    std::sync::Mutex<std::collections::HashMap<&'static str, PathBuf>>,
> = std::sync::OnceLock::new();

/// Compile `cpp_helpers/<name>.cpp` against the resolved pvxs and base
/// trees and return the binary, panicking if it cannot be produced.
///
/// Nothing here skips. `pvxs_home` / `epics_base_home` already panic on an
/// unresolvable tree; once they resolve, an absent library or a failed
/// compile is a broken checkout, and nextest reads an early return as a
/// pass — which is how this suite reported 25/25 green with six helper
/// builds failing. `name` must be in [`CPP_HELPERS`].
pub fn cpp_helper(name: &'static str) -> PathBuf {
    let (_, defines) = CPP_HELPERS
        .iter()
        .find(|(n, _)| *n == name)
        .unwrap_or_else(|| panic!("unknown C++ interop helper {name:?}"));

    let cache = CPP_HELPER_CACHE.get_or_init(Default::default);
    let mut built = cache.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(cached) = built.get(name) {
        return cached.clone();
    }
    let out = build_cpp_helper(name, defines);
    built.insert(name, out.clone());
    out
}

/// The compiler driver the helpers build with: `$CXX` when set, else `c++`.
fn cpp_compiler() -> String {
    std::env::var("CXX").unwrap_or_else(|_| "c++".to_string())
}

/// The one gate for "this host has no C++ compiler".
///
/// An absent `c++` fails the test like everything past this gate — a helper
/// source that is missing, a compile that fails, a library that is not
/// built — because a skip reports as a pass. It returns the driver so a
/// caller cannot read "no compiler" and "the build failed" as the same
/// `None`.
pub fn require_cxx() -> String {
    let driver = cpp_compiler();
    if let Err(e) = Command::new(&driver).arg("--version").output() {
        panic!(
            "no C++ compiler: `{driver}` would not run ({e}); set $CXX \
             or install one to run the pvxs interop helpers."
        );
    }
    driver
}

/// base ships `include/compiler/clang` and `include/compiler/gcc`, and the
/// two are not interchangeable — naming the wrong one is a compile error,
/// which is exactly what used to turn into a SKIP line. Ask the driver
/// which family it is rather than assuming.
fn base_compiler_include(base: &Path) -> PathBuf {
    let banner = Command::new(cpp_compiler())
        .arg("--version")
        .output()
        .map(|o| String::from_utf8_lossy(&o.stdout).to_ascii_lowercase())
        .unwrap_or_default();
    let family = if banner.contains("clang") {
        "clang"
    } else {
        "gcc"
    };
    base.join("include/compiler").join(family)
}

/// Where built helpers are published: this checkout's own `target/tmp`,
/// resolved at COMPILE time.
///
/// This used to be `std::env::var("CARGO_TARGET_TMPDIR")` with a
/// `std::env::temp_dir()` fallback, and the fallback was not a fallback — it
/// was the only arm ever taken. Cargo sets `CARGO_TARGET_TMPDIR` for the
/// COMPILATION of an integration test, not in the test process's environment,
/// so the runtime read is `Err(NotPresent)` (measured, under both nextest and
/// `cargo test`) and every helper was published to `/tmp/<name>`: one path
/// shared by every checkout, every worktree, and every concurrent test process
/// on the host. `env!` reads the same variable where it actually exists.
pub fn helper_out_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
}

/// Move a freshly linked helper onto its published path.
///
/// `rename` within one directory is atomic, which is the whole point: a reader
/// sees the previous complete binary or the new complete one, never the
/// half-written file a linker leaves behind. Linking straight onto the
/// published path — what this did before — let one `c++` truncate a binary
/// another test process was about to `exec`, which surfaces as ETXTBSY, as a
/// helper that dies on startup, or as the test simply timing out waiting for a
/// server that never came up.
fn publish_helper(staged: &Path, out: &Path) {
    if let Err(e) = std::fs::rename(staged, out) {
        let _ = std::fs::remove_file(staged);
        panic!("could not publish {staged:?} as {out:?}: {e}");
    }
}

fn build_cpp_helper(name: &str, defines: &[&str]) -> PathBuf {
    let src = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/integration/interop_pvxs_mods/cpp_helpers")
        .join(format!("{name}.cpp"));
    assert!(src.is_file(), "C++ interop helper source missing: {src:?}");
    let out_dir = helper_out_dir();
    std::fs::create_dir_all(&out_dir).ok();
    let out = out_dir.join(name);
    let up_to_date = out.is_file()
        && std::fs::metadata(&src).and_then(|m| m.modified()).ok()
            <= std::fs::metadata(&out).and_then(|m| m.modified()).ok();
    if up_to_date {
        return out;
    }
    // Private to this process; `publish_helper` puts it in place. Two processes
    // may still both compile, which wastes a compile and is all it wastes.
    let staged = out_dir.join(format!("{name}.{}.staged", std::process::id()));

    let pvxs = pvxs_home();
    let base = epics_base_home();
    let arch = pvxs_arch();
    let pvxs_lib = pvxs.join("lib").join(arch);
    let base_lib = base.join("lib").join(arch);
    assert!(
        pvxs_lib.is_dir() && base_lib.is_dir(),
        "{name} needs built libraries; {pvxs_lib:?} or {base_lib:?} is absent \
         (the checkouts resolved, so build pvxs and base for {arch})."
    );
    let base_os_include = if cfg!(target_os = "macos") {
        base.join("include/os/Darwin")
    } else {
        base.join("include/os/Linux")
    };

    let status = Command::new(cpp_compiler())
        .args(["-std=c++17", "-O0", "-g"])
        .args(defines)
        .arg(format!("-I{}", pvxs.join("include").display()))
        .arg(format!("-I{}", base.join("include").display()))
        .arg(format!("-I{}", base_compiler_include(&base).display()))
        .arg(format!("-I{}", base_os_include.display()))
        .arg(&src)
        .arg(format!("-L{}", pvxs_lib.display()))
        .arg("-lpvxs")
        .arg(format!("-L{}", base_lib.display()))
        .arg("-lCom")
        .arg(format!("-Wl,-rpath,{}", pvxs_lib.display()))
        .arg(format!("-Wl,-rpath,{}", base_lib.display()))
        .arg("-o")
        .arg(&staged)
        .status();
    match status {
        Ok(s) if s.success() => {
            publish_helper(&staged, &out);
            out
        }
        Ok(s) => {
            let _ = std::fs::remove_file(&staged);
            panic!("{} build of {name} failed (exit {s})", cpp_compiler())
        }
        // `require_cxx` ran the driver moments ago, so a spawn failure here is
        // the toolchain going away mid-run, not an absent prerequisite.
        Err(e) => {
            let _ = std::fs::remove_file(&staged);
            panic!(
                "{} ran for `require_cxx` and now will not: {e}",
                cpp_compiler()
            )
        }
    }
}
