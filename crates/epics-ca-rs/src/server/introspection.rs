//! Tiny HTTP introspection endpoint for the CA server.
//!
//! Exposes a handful of read-only routes so an external supervisor
//! (Kubernetes liveness/readiness probe, Grafana scraper, oncall
//! dashboard) can answer "is this IOC alive, and what is it doing?"
//! without speaking CA. Intentionally minimal — we do not want a
//! heavyweight HTTP framework in the IOC's runtime dependency graph,
//! so the implementation is plain tokio + manual HTTP/1.1 line
//! parsing. Suitable for the scale this serves: low QPS, friendly
//! callers.
//!
//! Routes:
//! - `GET /healthz`   — 200 OK if the server is up. Smoke for probes.
//! - `GET /info`      — JSON: port, uptime, build version
//! - `GET /clients`   — JSON list of currently-connected peer addrs
//! - `GET /queues`    — JSON: configured per-client caps and limits
//!
//! Anything else returns 404. The endpoint is bind-protected: bind to
//! `127.0.0.1:<port>` for IOC-local probes, or `0.0.0.0:<port>` if
//! you've cleared the network policy explicitly. There is no auth —
//! treat this like `/proc`.

// RTEMS-EXEC-MODEL-ALLOW(2): end_to_end_healthz and
// reload_acf_runs_on_the_access_security_offload bind a tokio::net TCP
// listener for a real request, which needs the reactor. These run and pass in the
// exec-backend suite on the tokio driver.
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Mutex;

/// Live-updating snapshot the HTTP handlers read from. Concurrent
/// writers (the TCP listener task) just bump the atomic counters; the
/// peer list is mutex-guarded but only touched on connect/disconnect.
pub struct IntrospectionState {
    /// CA TCP listener port.
    pub ca_port: u16,
    /// Server start instant — used for `uptime_secs`.
    pub started: Instant,
    pub clients_active: AtomicU64,
    pub channels_active: AtomicU64,
    pub peers: Mutex<Vec<SocketAddr>>,
    /// Configured limits, surfaced verbatim by /queues.
    pub max_channels_per_client: u64,
    pub max_subs_per_channel: u64,
    pub rate_limit_msgs_per_sec: u64,
    pub rate_limit_burst: u64,
    /// Drain flag, shared with the TCP listener. POST /drain flips it.
    pub drain: Arc<std::sync::atomic::AtomicBool>,
    /// Hook for POST /reload-acf. None when the server has no ACF
    /// source path registered.
    pub reload_acf: Option<Arc<dyn Fn() -> Result<(), String> + Send + Sync>>,
    /// Hook for POST /reload-tls. None when the server has no TLS
    /// source paths registered.
    pub reload_tls: Option<Arc<dyn Fn() -> Result<(), String> + Send + Sync>>,
    /// Optional shared-secret token. When `Some`, every POST request
    /// must include `X-Reload-Token: <token>` (case-insensitive
    /// header name) or the server replies 401. When `None`,
    /// authenticated mutations are allowed unauthenticated — keep
    /// the bind on loopback or trusted admin networks in that case.
    pub reload_token: Option<String>,
    /// Concurrent-connection cap. Slowloris guard so a peer that
    /// dribbles bytes (or completes TCP and never sends any) can't
    /// pin spawned tasks indefinitely.
    pub conn_semaphore: Arc<tokio::sync::Semaphore>,
}

impl IntrospectionState {
    pub fn new(ca_port: u16) -> Arc<Self> {
        Arc::new(Self {
            ca_port,
            started: Instant::now(),
            clients_active: AtomicU64::new(0),
            channels_active: AtomicU64::new(0),
            peers: Mutex::new(Vec::new()),
            max_channels_per_client: 0,
            max_subs_per_channel: 0,
            rate_limit_msgs_per_sec: 0,
            rate_limit_burst: 0,
            drain: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            reload_acf: None,
            reload_tls: None,
            reload_token: None,
            // 32 concurrent admin requests is generous for what is in
            // practice a probe / dashboard endpoint. Above that we
            // 503 instead of accepting and queueing.
            conn_semaphore: Arc::new(tokio::sync::Semaphore::new(32)),
        })
    }

    /// Set a shared-secret token required for POST routes
    /// (`/drain`, `/reload-acf`, `/reload-tls`). Without this, any
    /// process that can reach the bind address can mutate live
    /// server config.
    ///
    /// Returns the original Arc unchanged if the Arc has already
    /// been cloned (configuration must precede sharing). Logs a
    /// warning instead of panicking — this avoids the previous
    /// `Arc::get_mut(&mut self).expect(...)` panic on shared Arc.
    pub fn with_reload_token(mut self: Arc<Self>, token: String) -> Arc<Self> {
        if let Some(inner) = Arc::get_mut(&mut self) {
            inner.reload_token = Some(token);
        } else {
            tracing::warn!(
                "IntrospectionState::with_reload_token: Arc already shared; ignoring \
                 (configure builders BEFORE sharing the Arc)"
            );
        }
        self
    }

    /// Builder-style: set the shared drain flag (so POST /drain
    /// signals the same bool the TCP listener checks).
    pub fn with_drain(mut self: Arc<Self>, drain: Arc<std::sync::atomic::AtomicBool>) -> Arc<Self> {
        if let Some(inner) = Arc::get_mut(&mut self) {
            inner.drain = drain;
        } else {
            tracing::warn!("IntrospectionState::with_drain: Arc already shared; ignoring");
        }
        self
    }

    pub fn with_reload_acf(
        mut self: Arc<Self>,
        f: Arc<dyn Fn() -> Result<(), String> + Send + Sync>,
    ) -> Arc<Self> {
        if let Some(inner) = Arc::get_mut(&mut self) {
            inner.reload_acf = Some(f);
        } else {
            tracing::warn!("IntrospectionState::with_reload_acf: Arc already shared; ignoring");
        }
        self
    }

    pub fn with_reload_tls(
        mut self: Arc<Self>,
        f: Arc<dyn Fn() -> Result<(), String> + Send + Sync>,
    ) -> Arc<Self> {
        if let Some(inner) = Arc::get_mut(&mut self) {
            inner.reload_tls = Some(f);
        } else {
            tracing::warn!("IntrospectionState::with_reload_tls: Arc already shared; ignoring");
        }
        self
    }

    pub async fn add_peer(&self, peer: SocketAddr) {
        self.clients_active.fetch_add(1, Ordering::AcqRel);
        let mut p = self.peers.lock().await;
        p.push(peer);
    }

    pub async fn remove_peer(&self, peer: SocketAddr) {
        self.clients_active.fetch_sub(1, Ordering::AcqRel);
        let mut p = self.peers.lock().await;
        if let Some(idx) = p.iter().position(|&a| a == peer) {
            p.swap_remove(idx);
        }
    }

    pub fn add_channel(&self) {
        self.channels_active.fetch_add(1, Ordering::AcqRel);
    }

    pub fn remove_channel(&self) {
        self.channels_active.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Bind the HTTP introspection listener and serve until the listener
/// is dropped. Spawn this on a tokio task; cancellation is by
/// dropping the JoinHandle.
///
/// This one path is deliberately outside the "spawn through a held `Reactor`"
/// rule the rest of `server` follows (`server::spawn_capability_guard`).
/// `handle_request` reads and writes a `tokio::net::TcpStream`, so its task
/// belongs on the tokio runtime and nowhere else; handing it the seam
/// `Reactor` puts it on a background-executor worker under `exec_backend` and
/// it panics on the first poll. The ambient read is safe here because the
/// `TcpListener::bind` below has already succeeded on this task, which is only
/// possible inside a tokio runtime — reaching the spawn proves the context the
/// spawn needs.
pub async fn run_introspection(
    addr: SocketAddr,
    state: Arc<IntrospectionState>,
) -> std::io::Result<()> {
    let listener = TcpListener::bind(addr).await?;
    tracing::info!(bind = %addr, "introspection HTTP server listening");
    // Aborted with this future, as the CA circuits are with their listener.
    let mut requests = tokio::task::JoinSet::new();
    loop {
        while requests.try_join_next().is_some() {}
        let (stream, peer) = match listener.accept().await {
            Ok(v) => v,
            Err(e) => {
                tracing::warn!(error = %e, "introspection accept failed");
                continue;
            }
        };
        // Concurrency cap. Without this, a peer opening N
        // trickle connections holds N tasks for the per-line read
        // timeout × header count = ~2.5 minutes each. The semaphore
        // permit lives for the duration of the spawned handler.
        let permit = match state.conn_semaphore.clone().try_acquire_owned() {
            Ok(p) => p,
            Err(_) => {
                tracing::warn!(peer = %peer, "introspection: rejecting (semaphore full)");
                let mut s = stream;
                let _ = write_response_raw(
                    &mut s,
                    503,
                    "Service Unavailable",
                    "{\"error\":\"too many connections\"}",
                )
                .await;
                continue;
            }
        };
        let state = state.clone();
        spawn_on_the_listeners_runtime(&mut requests, async move {
            let _permit = permit; // released on task drop
            if let Err(e) = handle_request(stream, state).await {
                tracing::debug!(peer = %peer, error = %e, "introspection request error");
            }
        });
    }
}

/// The one place under `crate::server` that starts a task on the ambient tokio
/// runtime instead of a [`Reactor`](epics_base_rs::runtime::task::Reactor)
/// handed down from the driver entry point, which is why
/// `crate::server::spawn_capability_guard` leaves this file off its list.
///
/// The exemption is not a preference. [`handle_request`] reads and writes a
/// `tokio::net::TcpStream`, so its task belongs on the tokio runtime and
/// nowhere else. Handing it the seam `Reactor` compiles and looks tidier, and
/// under `exec_backend` it puts the handler on a `cbMedium` callback worker
/// where the first read panics — *"there is no reactor running, must be called
/// from the context of a Tokio 1.x runtime"*, raised inside [`handle_request`]
/// and measured there by `end_to_end_healthz`. The conversion is silent under
/// the default backend, so only the exec-backend suite catches it.
///
/// The ambient read is sound here, and only here, because
/// [`run_introspection`]'s `TcpListener::bind` has already succeeded on this
/// same task: that is possible only inside a tokio runtime, so reaching this
/// call proves the context the call needs. Nothing else in this file has that
/// proof, and `ambient_spawn_is_confined_to_one_documented_site` fails if a
/// second site appears or if this one is converted away.
fn spawn_on_the_listeners_runtime<F>(requests: &mut tokio::task::JoinSet<()>, future: F)
where
    F: std::future::Future<Output = ()> + Send + 'static,
{
    requests.spawn(future);
}

async fn write_response_raw(
    stream: &mut TcpStream,
    status: u16,
    text: &str,
    body: &str,
) -> std::io::Result<()> {
    let resp = format!(
        "HTTP/1.1 {status} {text}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(resp.as_bytes()).await?;
    stream.flush().await
}

async fn handle_request(stream: TcpStream, state: Arc<IntrospectionState>) -> std::io::Result<()> {
    // Slowloris guard: a peer that completes TCP and never sends bytes
    // (or trickles them one byte at a time) would otherwise pin a
    // tokio task forever. 5 s is generous for a local-admin HTTP
    // request; reject silently on timeout.
    const HEADER_READ_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);
    const MAX_HEADERS: usize = 32;
    let mut reader = BufReader::new(stream);
    let mut request_line = String::new();
    let read_request_line =
        tokio::time::timeout(HEADER_READ_TIMEOUT, reader.read_line(&mut request_line))
            .await
            .map_err(|_| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "request line timeout")
            })??;
    if read_request_line == 0 {
        return Ok(());
    }
    // Capture headers so we can check X-Reload-Token on POST routes.
    // RFC 7230 requires reading until the empty line.
    let mut headers: Vec<(String, String)> = Vec::new();
    loop {
        if headers.len() >= MAX_HEADERS {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "too many headers",
            ));
        }
        let mut header = String::new();
        let read_n = tokio::time::timeout(HEADER_READ_TIMEOUT, reader.read_line(&mut header))
            .await
            .map_err(|_| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "header read timeout")
            })??;
        if read_n == 0 {
            break;
        }
        if header == "\r\n" || header == "\n" {
            break;
        }
        if let Some((name, value)) = header.split_once(':') {
            headers.push((
                name.trim().to_ascii_lowercase(),
                value.trim().trim_end_matches(['\r', '\n']).to_string(),
            ));
        }
    }

    let (method, path) = parse_request_line(&request_line);
    let (status, body) = match (method, path) {
        ("GET", "/healthz") => (200, "{\"status\":\"ok\"}".to_string()),
        ("GET", "/info") => (200, render_info(&state)),
        ("GET", "/clients") => (200, render_clients(&state).await),
        ("GET", "/queues") => (200, render_queues(&state)),
        ("POST", route) if matches!(route, "/drain" | "/reload-acf" | "/reload-tls") => {
            // Authn. When reload_token is configured, every
            // mutating POST must present X-Reload-Token. Without
            // configuration the routes fall through to the legacy
            // unauthenticated path; bind on loopback or trusted
            // admin nets in that case.
            let token_ok = match &state.reload_token {
                Some(expected) => headers
                    .iter()
                    .find(|(k, _)| k == "x-reload-token")
                    .map(|(_, v)| v == expected)
                    .unwrap_or(false),
                None => true,
            };
            if !token_ok {
                (401, "{\"error\":\"unauthorized\"}".to_string())
            } else {
                match route {
                    "/drain" => {
                        state
                            .drain
                            .store(true, std::sync::atomic::Ordering::Release);
                        metrics::counter!("ca_server_drain_total").increment(1);
                        (200, "{\"drain\":true}".to_string())
                    }
                    "/reload-acf" => match state.reload_acf.clone() {
                        Some(f) => {
                            // The hook reads and parses the file, HAG lookups
                            // included: access security's blocking work, so
                            // it runs where the rest of it does.
                            let reloaded = epics_base_rs::server::access_security::AS_OFFLOAD
                                .run(move || f())
                                .map_err(|e| e.to_string());
                            let reloaded = match reloaded {
                                Ok(job) => job.await,
                                Err(e) => Err(e),
                            };
                            match reloaded {
                                Ok(()) => (200, "{\"reload_acf\":\"ok\"}".to_string()),
                                Err(e) => (500, format!("{{\"error\":\"{}\"}}", escape_json(&e))),
                            }
                        }
                        None => (501, "{\"error\":\"reload_acf not configured\"}".to_string()),
                    },
                    "/reload-tls" => match state.reload_tls.clone() {
                        Some(f) => match epics_base_rs::runtime::task::spawn_blocking(move || f())
                            .await
                        {
                            Ok(Ok(())) => (200, "{\"reload_tls\":\"ok\"}".to_string()),
                            Ok(Err(e)) => (500, format!("{{\"error\":\"{}\"}}", escape_json(&e))),
                            Err(e) => (
                                500,
                                format!("{{\"error\":\"{}\"}}", escape_json(&e.to_string())),
                            ),
                        },
                        None => (501, "{\"error\":\"reload_tls not configured\"}".to_string()),
                    },
                    _ => unreachable!(),
                }
            }
        }
        ("GET", _) | ("POST", _) => (404, "{\"error\":\"not_found\"}".to_string()),
        _ => return write_response(reader.into_inner(), 405, "Method Not Allowed", "").await,
    };
    write_response(reader.into_inner(), status, status_text(status), &body).await
}

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            c if (c as u32) < 0x20 => {
                use std::fmt::Write;
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

fn parse_request_line(line: &str) -> (&str, &str) {
    let line = line.trim_end();
    let mut parts = line.split(' ');
    let method = parts.next().unwrap_or("");
    let path = parts.next().unwrap_or("/");
    (method, path)
}

fn status_text(code: u16) -> &'static str {
    match code {
        200 => "OK",
        404 => "Not Found",
        405 => "Method Not Allowed",
        500 => "Internal Server Error",
        501 => "Not Implemented",
        _ => "OK",
    }
}

async fn write_response(
    mut stream: TcpStream,
    code: u16,
    status: &str,
    body: &str,
) -> std::io::Result<()> {
    let response = format!(
        "HTTP/1.1 {code} {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(response.as_bytes()).await?;
    stream.flush().await?;
    Ok(())
}

fn render_info(state: &IntrospectionState) -> String {
    let uptime = state.started.elapsed().as_secs();
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!(
        "{{\"ca_port\":{},\"uptime_secs\":{},\"now_unix\":{},\"version\":\"{}\",\"clients\":{},\"channels\":{}}}",
        state.ca_port,
        uptime,
        now,
        env!("CARGO_PKG_VERSION"),
        state.clients_active.load(Ordering::Acquire),
        state.channels_active.load(Ordering::Acquire),
    )
}

async fn render_clients(state: &IntrospectionState) -> String {
    let peers = state.peers.lock().await;
    let mut s = String::from("{\"clients\":[");
    for (i, p) in peers.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        s.push('"');
        s.push_str(&p.to_string());
        s.push('"');
    }
    s.push_str("]}");
    s
}

fn render_queues(state: &IntrospectionState) -> String {
    format!(
        "{{\"max_channels_per_client\":{},\"max_subs_per_channel\":{},\"rate_limit_msgs_per_sec\":{},\"rate_limit_burst\":{}}}",
        state.max_channels_per_client,
        state.max_subs_per_channel,
        state.rate_limit_msgs_per_sec,
        state.rate_limit_burst,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A loopback address for `run_introspection` to bind, its number held
    /// from first bind to last ([`named_port::HeldPort::tcp`]).
    fn held_addr() -> (named_port::HeldPort, SocketAddr) {
        let held = named_port::HeldPort::tcp();
        let addr = SocketAddr::from(([127, 0, 0, 1], held.port));
        (held, addr)
    }

    #[test]
    fn parse_request_line_basic() {
        let (m, p) = parse_request_line("GET /healthz HTTP/1.1\r\n");
        assert_eq!(m, "GET");
        assert_eq!(p, "/healthz");
    }

    #[test]
    fn render_info_contains_expected_fields() {
        let s = IntrospectionState::new(5064);
        s.clients_active.store(3, Ordering::Release);
        let body = render_info(&s);
        assert!(body.contains("\"ca_port\":5064"));
        assert!(body.contains("\"clients\":3"));
        assert!(body.contains("\"version\":"));
    }

    #[epics_macros_rs::epics_test]
    async fn render_clients_handles_empty() {
        let s = IntrospectionState::new(5064);
        assert_eq!(render_clients(&s).await, "{\"clients\":[]}");
    }

    #[tokio::test]
    async fn end_to_end_healthz() {
        // Bind ephemeral port, fire a real GET /healthz, parse the
        // response. Catches issues with the request reader/writer
        // that the unit-level tests don't exercise.
        let (_held, addr) = held_addr();
        let state = IntrospectionState::new(5064);
        let st = state.clone();
        let server = tokio::spawn(async move {
            let _ = run_introspection(addr, st).await;
        });
        // give the listener a moment to bind
        tokio::time::sleep(std::time::Duration::from_millis(50)).await;

        let mut stream = TcpStream::connect(addr).await.unwrap();
        stream
            .write_all(b"GET /healthz HTTP/1.1\r\nHost: x\r\n\r\n")
            .await
            .unwrap();
        let mut buf = vec![0u8; 256];
        let n = tokio::io::AsyncReadExt::read(&mut stream, &mut buf)
            .await
            .unwrap();
        let s = String::from_utf8_lossy(&buf[..n]);
        assert!(s.contains("200 OK"));
        assert!(s.contains("\"status\":\"ok\""));
        server.abort();
    }

    /// POST /reload-acf runs its hook on `AS_OFFLOAD`, where the rest of access
    /// security's blocking work runs.
    #[tokio::test]
    async fn reload_acf_runs_on_the_access_security_offload() {
        let (_held, addr) = held_addr();
        let ran_on = Arc::new(std::sync::Mutex::new(None));
        let seen = ran_on.clone();
        let state = IntrospectionState::new(5064).with_reload_acf(Arc::new(move || {
            *seen.lock().unwrap() = std::thread::current().name().map(str::to_owned);
            Ok(())
        }));
        let st = state.clone();
        let server = tokio::spawn(async move {
            let _ = run_introspection(addr, st).await;
        });
        tokio::time::sleep(std::time::Duration::from_millis(50)).await;

        let mut stream = TcpStream::connect(addr).await.unwrap();
        stream
            .write_all(b"POST /reload-acf HTTP/1.1\r\nHost: x\r\n\r\n")
            .await
            .unwrap();
        let mut buf = vec![0u8; 256];
        let n = tokio::io::AsyncReadExt::read(&mut stream, &mut buf)
            .await
            .unwrap();
        assert!(String::from_utf8_lossy(&buf[..n]).contains("200 OK"));
        let name = ran_on.lock().unwrap().clone().unwrap_or_default();
        assert!(name.starts_with("asOffload"), "the hook ran on {name:?}");
        server.abort();
    }
}

#[cfg(test)]
mod ambient_spawn_exemption {
    //! Keeps [`super::spawn_on_the_listeners_runtime`] the single ambient
    //! spawn in this file. `crate::server::spawn_capability_guard` cannot do
    //! it: that guard works by excluding this file wholesale, so without a
    //! local counter the exemption is an unbounded licence rather than one
    //! documented site.
    //!
    //! Needles are built with `concat!` so this module's own text cannot
    //! satisfy the check.

    use source_guard::{Comments, production};

    #[test]
    fn ambient_spawn_is_confined_to_one_documented_site() {
        let prod = production(include_str!("introspection.rs"), Comments::Strip);
        assert!(
            prod.contains("pub async fn run_introspection("),
            "production slice no longer covers the accept loop"
        );

        assert_eq!(prod.matches(concat!("tokio", "::spawn(")).count(), 0);
        let needle = concat!("requests", ".spawn(");
        assert_eq!(
            prod.matches(needle).count(),
            1,
            "this file is exempt from the held-Reactor rule for exactly one \
             call, in `spawn_on_the_listeners_runtime`. A second `{needle}` \
             has no `TcpListener::bind` above it to prove the runtime it \
             reads; give it the reactor its caller holds, or extend the \
             exemption here with the proof that makes it sound."
        );

        let helper = prod
            .find("fn spawn_on_the_listeners_runtime")
            .expect("the documented exemption site still exists");
        let body_end = helper
            + prod[helper..]
                .find("\n}\n")
                .expect("the exemption helper still has a body");
        let call = prod.find(needle).unwrap();
        assert!(
            helper < call && call < body_end,
            "the ambient spawn moved out of `spawn_on_the_listeners_runtime`, \
             where the reason for it is written"
        );
    }

    /// The blocking pool is a different requirement from the reactor, and the
    /// seam says so: a caller whose work is reactor-free by nature takes
    /// `runtime::task::spawn_blocking`, which needs no runtime at all under
    /// `exec_backend`. The TLS reload hook does `std::fs` reads, so it qualifies;
    /// naming tokio's directly re-introduces the ambient read this file is
    /// only narrowly exempt from, in a spelling the exemption's own counter
    /// does not see.
    #[test]
    fn blocking_work_goes_through_the_seam() {
        let needle = concat!("tokio::task", "::spawn_blocking(");
        assert_eq!(
            production(include_str!("introspection.rs"), Comments::Strip)
                .matches(needle)
                .count(),
            0,
            "the reload hooks are reactor-free `std::fs` work — spawn them \
             with `epics_base_rs::runtime::task::spawn_blocking`"
        );
    }
}
