//! PVA-to-PVA gateway daemon binary.
//!
//! Two run modes:
//!
//! ```text
//! # 1. Flag mode — one upstream client, one downstream server:
//! pva-gateway-rs [--bind 0.0.0.0|::|::1] [--tcp-port 5075] [--udp-port 5076]
//!                [--connect-timeout-secs 5] [--cleanup-interval-secs 30]
//!                [--prefetch PV1 PV2 ...]
//!
//! # 2. Config mode — pva2pva-compatible JSON describing named clients
//! #    and servers (mirrors `pva2pva` `[-vhiIC] <config file>`):
//! pva-gateway-rs [-C] <config.json>
//! ```
//!
//! `--bind` accepts both IPv4 (`0.0.0.0`, `127.0.0.1`, ...) and IPv6
//! (`::`, `::1`, ...) addresses (PR #205 IPv6 Stage 1). On Linux a
//! `[::]` bind dual-stacks automatically; BSD/macOS need a parallel
//! v4 instance for dual-stack.
//!
//! ## pva2pva JSON config (config mode)
//!
//! Mirrors the schema `pva2pva/p2pApp/gwmain.cpp:39-59` defines and the
//! `loopback.conf` example: a top-level `version` / `readOnly`, a
//! `clients` array (each carrying `provider` / `addrlist` /
//! `autoaddrlist` / `serverport` / `bcastport`), and a `servers` array
//! (each selecting named `clients`, with `interface` / `addrlist` /
//! `autoaddrlist` / `serverport` / `bcastport` / `control_prefix`).
//! A server also takes p4p's `access` (ACF) and `pvlist` files and a
//! `putlog` file, each relative to the config file; `-C` reads them too.
//!
//! Validation mirrors `gwmain.cpp:99-130` (at least one client and one
//! server; version 1, or p4p's version 2) plus `:291-322` (duplicate names rejected,
//! each server must resolve every referenced client). `-C` /
//! `--check-config` parses and validates without binding any socket,
//! mirroring `gwmain.cpp`'s `-C` preflight. Named clients/servers are
//! wired through `MultiTenantPvaGatewayBuilder`, so one downstream can
//! be backed by a selected subset of named upstream providers
//! (`gwmain.cpp:133-188`), instead of collapsing to one client/server
//! pair.
//!
//! One faithful-but-bounded mapping, because epics-pva-rs's PVA stack is
//! the only provider available here: a client's `provider` must be
//! `"pva"`; a `"ca"` upstream would need a CA client (a different binary),
//! so it is rejected with a clear error rather than silently ignored.
//!
//! The client section's `addrlist` / `autoaddrlist` / `serverport` /
//! `bcastport` configure the upstream pvAccess client's UDP SEARCH exactly
//! as `pva2pva` maps them onto `EPICS_PVA_*` (`gwmain.cpp:141-144`
//! `configure_client`): `addrlist` is the SEARCH destination list (sent on
//! the broadcast port, NOT TCP name servers), `autoaddrlist` toggles
//! per-NIC directed-broadcast expansion, `serverport` is the default
//! connect port, and `bcastport` is the UDP SEARCH / beacon port. The
//! server section's `interface` becomes `EPICS_PVAS_INTF_ADDR_LIST`
//! (`gwmain.cpp:164`). pva2pva's pvAccessCPP reads that as one IPv4 address
//! (`configuration.cpp:84-99`, `serverContext.cpp:122-128`, `TODO multiple
//! addresses`); taking a pvxs-style list that binds every entry is an rs
//! extension. p4p's version 2 also takes a JSON list of such strings
//! (`gw.py:563-587`); the entries join into one list for one server,
//! where p4p starts one server per entry.

// On `exec_backend` this program's `main` refuses instead of running, so
// everything below it is unreachable in that configuration by construction.
// The lint is reporting the intent, not dead code: the default build still
// lints this file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::fs;
use std::net::IpAddr;
use std::num::{NonZeroU64, NonZeroUsize};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

use clap::Parser;
use serde::Deserialize;

#[cfg(tokio_backend)]
use epics_base_rs::runtime::task::Period;
#[cfg(tokio_backend)]
use epics_bridge_rs::putlog::PutLog;
#[cfg(tokio_backend)]
use epics_bridge_rs::pva_gateway::{
    GatewayPolicy, MultiTenantPvaGateway, MultiTenantPvaGatewayBuilder, PolicyFiles, PvaGateway,
    PvaGatewayConfig,
};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::server_native::PvaServerConfig;

#[derive(Parser, Debug)]
#[command(
    name = "pva-gateway-rs",
    about = "Pure Rust PVA-to-PVA gateway (mirrors pva2pva)",
    version
)]
struct Args {
    /// pva2pva-compatible JSON config file. When given, the gateway runs
    /// in multi-client / multi-server mode from the file and the
    /// single-gateway flags below are ignored. Without it, the flags
    /// configure one upstream client and one downstream server.
    #[arg(value_name = "CONFIG")]
    config: Option<PathBuf>,

    /// Validate the config file and exit without binding any socket
    /// (mirrors pva2pva `-C`). Requires `<CONFIG>`.
    #[arg(short = 'C', long = "check-config")]
    check_config: bool,

    /// Bind IP for the downstream TCP listener (flag mode only).
    #[arg(long, default_value = "0.0.0.0")]
    bind: IpAddr,

    /// Downstream TCP port (flag mode only). Precedence: this flag
    /// overrides `EPICS_PVAS_SERVER_PORT` / `EPICS_PVA_SERVER_PORT`,
    /// which override 5075.
    #[arg(long)]
    tcp_port: Option<u16>,

    /// Downstream UDP search port (flag mode only). Precedence: this flag
    /// overrides `EPICS_PVAS_BROADCAST_PORT` / `EPICS_PVA_BROADCAST_PORT`,
    /// which override 5076.
    #[arg(long)]
    udp_port: Option<u16>,

    /// Per-PV upstream connect timeout in seconds. Precedence: this
    /// flag overrides `EPICS_PVA_GW_CONNECT_TMO`, which overrides the
    /// 5 s default. Omit to take the env value (or the default).
    #[arg(long)]
    connect_timeout_secs: Option<u64>,

    /// Cache cleanup interval in seconds (idle entries dropped after
    /// one full tick with zero downstream subscribers). Precedence:
    /// this flag overrides `EPICS_PVA_GW_CLEANUP_INTERVAL`, which
    /// overrides the 30 s default. Omit to take the env value (or the
    /// default).
    // Nonzero: the period feeds `runtime::task::interval`, which panics on 0.
    #[arg(long)]
    cleanup_interval_secs: Option<NonZeroU64>,

    /// Pre-warm the cache with these PV names (flag mode only). Useful
    /// when you know the workload ahead of time and want the first
    /// downstream search to hit the fast path.
    #[arg(long = "prefetch", num_args = 1.., value_delimiter = ',')]
    prefetch: Vec<String>,

    /// Tokio worker threads [default: TOKIO_WORKER_THREADS if set, else 1].
    /// One worker costs the least CPU per update; in tests, 12 workers
    /// connected 10,000 PVs no faster than 4 and spent more CPU per update.
    #[arg(long)]
    workers: Option<NonZeroUsize>,

    /// Bump tracing verbosity. Repeat for more (`-v` info, `-vv`
    /// debug, `-vvv` trace).
    #[arg(short, long, action = clap::ArgAction::Count)]
    verbose: u8,
}

// ── pva2pva JSON config schema (gwmain.cpp:39-59) ──────────────────────

/// Top-level config object. `version` defaults to 0 so a missing key is
/// distinguishable from an explicit `1` (gwmain.cpp:112-113 warns on a
/// missing version and assumes 1).
#[derive(Debug, Deserialize)]
struct GatewayConfigFile {
    #[serde(default)]
    version: u32,
    #[serde(rename = "readOnly", default)]
    read_only: bool,
    #[serde(default)]
    clients: Vec<ClientSpec>,
    #[serde(default)]
    servers: Vec<ServerSpec>,
}

#[derive(Debug, Deserialize)]
struct ClientSpec {
    name: String,
    #[serde(default = "default_provider")]
    provider: String,
    #[serde(default)]
    addrlist: String,
    #[serde(default)]
    autoaddrlist: bool,
    #[serde(default = "default_server_port")]
    serverport: u16,
    #[serde(default = "default_bcast_port")]
    bcastport: u16,
}

#[derive(Debug, Deserialize)]
struct ServerSpec {
    name: String,
    #[serde(default)]
    clients: Vec<String>,
    #[serde(default = "default_interface")]
    interface: Interface,
    #[serde(default)]
    addrlist: String,
    #[serde(default)]
    autoaddrlist: bool,
    #[serde(default = "default_server_port")]
    serverport: u16,
    #[serde(default = "default_bcast_port")]
    bcastport: u16,
    #[serde(default)]
    control_prefix: Option<String>,
    /// B6 (gateway-rs extension): ACF file gating the writable control
    /// RPCs (`<prefix>:flush` / `:drop` / `:reload`). Absent ⇒ the
    /// writable control surface stays closed; destructive controls are
    /// opt-in. Only meaningful with `control_prefix`.
    #[serde(default)]
    control_acf: Option<String>,
    /// B6 (gateway-rs extension): default ACF path the `:reload` RPC
    /// re-parses (for the PROXIED-PV policy) when the caller omits an
    /// explicit `path` argument.
    #[serde(default)]
    control_reload_acf: Option<String>,
    /// p4p: ACF file for the proxied PVs.
    #[serde(default)]
    access: Option<String>,
    /// p4p: pvlist file deciding the names served, per peer, and their
    /// upstream name, ASG and ASL.
    #[serde(default)]
    pvlist: Option<String>,
    /// gateway-rs extension: put log file for PUTs an ACF `TRAPWRITE`
    /// rule grants (p4p sends these lines to its `audit` logger).
    #[serde(default)]
    putlog: Option<String>,
    /// p4p: the client the ACF's `INP*` inputs are read through; absent,
    /// the first of `clients`.
    #[serde(default)]
    acf_client: Option<String>,
}

fn default_provider() -> String {
    "pva".to_string()
}
fn default_server_port() -> u16 {
    5075
}
fn default_bcast_port() -> u16 {
    5076
}
fn default_interface() -> Interface {
    Interface::One("0.0.0.0".to_string())
}

/// A server's `interface`: one `EPICS_PVAS_INTF_ADDR_LIST` string, or
/// p4p's version 2 list of them.
#[derive(Debug, Deserialize)]
#[serde(untagged, expecting = "a string or a list of strings")]
enum Interface {
    One(String),
    List(Vec<String>),
}

impl Interface {
    /// One server for every entry, where p4p starts one per entry and drops
    /// `addrlist`: one GUID keeps beacons to `addrlist` from flapping.
    fn addr_list(&self) -> String {
        match self {
            Self::One(list) => list.clone(),
            Self::List(entries) => entries.join(" "),
        }
    }
}

/// The warnings a loadable config earns: a missing `version`
/// (`gwmain.cpp:112-113`), and an `interface` list under version 1
/// (`gw.py:567-573`).
fn config_warnings(cfg: &GatewayConfigFile) -> Vec<String> {
    let mut warnings = Vec::new();
    if cfg.version == 0 {
        warnings.push("Warning: config file missing \"version\" key. Assuming 1".to_string());
    }
    if cfg.version <= 1 {
        for s in &cfg.servers {
            if let Interface::List(_) = s.interface {
                warnings.push(format!(
                    "Warning: server '{}': interface list should specify JSON scheme version 2",
                    s.name
                ));
            }
        }
    }
    warnings
}

/// Strip `//` line and `/* */` block comments from JSON text, leaving the
/// contents of string literals untouched.
///
/// pva2pva parses its config through `pvd::parseJSON` (gwmain.cpp:107),
/// which enables yajl comment tolerance
/// (`pvData/src/json/parseinto.cpp:271`
/// `yajl_config(handle, yajl_allow_comments, 1)`); plain `serde_json`
/// rejects comments. To keep comment-annotated `loopback.conf`-style files
/// working, strip comments before parsing. Stripped bytes become spaces and
/// newlines are preserved, so a `serde_json` parse error still reports the
/// correct line/column in the original source.
fn strip_json_comments(src: &str) -> String {
    let mut out = String::with_capacity(src.len());
    let mut chars = src.chars().peekable();
    let mut in_string = false;
    let mut escaped = false;
    while let Some(c) = chars.next() {
        if in_string {
            out.push(c);
            if escaped {
                escaped = false;
            } else if c == '\\' {
                escaped = true;
            } else if c == '"' {
                in_string = false;
            }
            continue;
        }
        match c {
            '"' => {
                in_string = true;
                out.push(c);
            }
            '/' if chars.peek() == Some(&'/') => {
                // Line comment: drop to end of line, preserving the newline.
                chars.next();
                out.push_str("  ");
                for n in chars.by_ref() {
                    if n == '\n' {
                        out.push('\n');
                        break;
                    }
                    out.push(if n == '\r' { '\r' } else { ' ' });
                }
            }
            '/' if chars.peek() == Some(&'*') => {
                // Block comment: drop to the closing `*/`, preserving newlines.
                chars.next();
                out.push_str("  ");
                let mut prev = '\0';
                for n in chars.by_ref() {
                    out.push(match n {
                        '\n' => '\n',
                        '\r' => '\r',
                        _ => ' ',
                    });
                    if prev == '*' && n == '/' {
                        break;
                    }
                    prev = n;
                }
            }
            _ => out.push(c),
        }
    }
    out
}

fn parse_config(text: &str) -> Result<GatewayConfigFile, String> {
    let stripped = strip_json_comments(text);
    serde_json::from_str(&stripped).map_err(|e| format!("config file is not valid JSON: {e}"))
}

/// Validate a parsed config without touching the network. Mirrors the
/// gwmain.cpp checks: version (`:111-117`, widened to p4p's 1 and 2,
/// `gw.py:519-521`), non-empty clients/servers
/// (`:118-125`), unique names + server→client resolution (`:291-322`),
/// plus the PVA-only-provider constraint specific to this binary.
fn validate(cfg: &GatewayConfigFile) -> Result<(), String> {
    if cfg.version > 2 {
        return Err(format!(
            "config file version mis-match: expect 1 or 2, found {}",
            cfg.version
        ));
    }
    if cfg.clients.is_empty() {
        return Err("No clients configured".to_string());
    }
    if cfg.servers.is_empty() {
        return Err("No servers configured".to_string());
    }
    // Unique client names — duplicates would silently shadow under
    // server→client resolution.
    for (i, a) in cfg.clients.iter().enumerate() {
        // C gwmain.cpp:298-299 rejects an empty client name before the
        // duplicate check, configure_client, or any provider use.
        if a.name.is_empty() {
            return Err("Client with empty name not allowed".to_string());
        }
        if a.provider != "pva" {
            return Err(format!(
                "client '{}': provider '{}' is not supported by pva-gateway-rs \
                 (PVA-to-PVA only); use a CA gateway for CA upstreams",
                a.name, a.provider
            ));
        }
        for b in &cfg.clients[i + 1..] {
            if a.name == b.name {
                return Err(format!("duplicate client name '{}'", a.name));
            }
        }
    }
    for (i, a) in cfg.servers.iter().enumerate() {
        // C gwmain.cpp:314-315 rejects an empty server name before the
        // duplicate check.
        if a.name.is_empty() {
            return Err("Server with empty name not allowed".to_string());
        }
        for b in &cfg.servers[i + 1..] {
            if a.name == b.name {
                return Err(format!("duplicate server name '{}'", a.name));
            }
        }
        if a.clients.is_empty() {
            return Err(format!(
                "server '{}' must reference at least one client",
                a.name
            ));
        }
        for needed in a.clients.iter().chain(&a.acf_client) {
            if !cfg.clients.iter().any(|c| &c.name == needed) {
                return Err(format!(
                    "server '{}' references non-existent client '{needed}'",
                    a.name
                ));
            }
        }
    }
    Ok(())
}

/// The downstream server config for one `servers` entry. `interface` is
/// `EPICS_PVAS_INTF_ADDR_LIST` (`gwmain.cpp:164`): a single IPv4 address in
/// pva2pva's pvAccessCPP (`serverContext.cpp:122-128`), a list here as an rs
/// extension, resolved, sorted and refused exactly as the env list is.
fn downstream_config(s: &ServerSpec) -> Result<PvaServerConfig, String> {
    let interfaces =
        epics_pva_rs::config::resolve_server_intf_addr_list(&s.interface.addr_list(), s.serverport)
            .map_err(|e| format!("server '{}': {e}", s.name))?
            .unwrap_or_default();
    // server addrlist × bcastport → beacon destinations
    // (EPICS_PVAS_BEACON_ADDR_LIST; gwmain.cpp:160-166 configure_server).
    // Use the endpoint-preserving parser so a multicast beacon target's
    // `,ttl@iface` modifiers (pvxs SockEndpoint grammar) reach the UDP
    // send path. Malformed tokens are dropped with a debug log — pvxs
    // parity: a bad beacon address never aborts server startup.
    let beacon = epics_pva_rs::config::parse_endpoints_with_port(&s.addrlist, s.bcastport);
    Ok(PvaServerConfig {
        tcp_port: s.serverport,
        udp_port: s.bcastport,
        interfaces,
        beacon_destinations: beacon,
        auto_beacon: s.autoaddrlist,
        ..PvaServerConfig::default()
    })
}

/// A file key's path: absent or empty is no file, and a relative path is
/// taken from the config file's directory (p4p `readnproc`).
#[cfg(tokio_backend)]
fn server_file(key: &Option<String>, config_dir: &Path) -> Option<PathBuf> {
    key.as_deref()
        .filter(|p| !p.is_empty())
        .map(|p| config_dir.join(p))
}

/// Read every server's `access` and `pvlist` files and open its put log,
/// in `cfg.servers` order. Servers naming one put log path share one writer.
#[cfg(tokio_backend)]
async fn load_server_policies(
    cfg: &GatewayConfigFile,
    config_dir: &Path,
) -> Result<Vec<(GatewayPolicy, Option<Arc<PutLog>>)>, String> {
    let mut putlogs: std::collections::HashMap<PathBuf, Arc<PutLog>> =
        std::collections::HashMap::new();
    let mut out = Vec::with_capacity(cfg.servers.len());
    for s in &cfg.servers {
        if s.acf_client.is_none() && s.clients.len() > 1 && s.access.is_some() {
            epics_base_rs::stderr_println!(
                "Warning: server '{}': multiple clients and ACF is ambiguous. \
                 Add key 'acf_client' to disambiguate",
                s.name
            );
        }
        let files = PolicyFiles {
            access: server_file(&s.access, config_dir),
            pvlist: server_file(&s.pvlist, config_dir),
        };
        let policy = GatewayPolicy::load(files)
            .await
            .map_err(|e| format!("server '{}': {e}", s.name))?;
        let putlog = server_file(&s.putlog, config_dir).map(|path| {
            Arc::clone(
                putlogs
                    .entry(path.clone())
                    .or_insert_with(|| Arc::new(PutLog::new(path))),
            )
        });
        out.push((policy, putlog));
    }
    Ok(out)
}

/// Build (but do not run) the multi-tenant gateway described by `cfg`,
/// with `policies` from [`load_server_policies`].
/// Assumes `cfg` already passed [`validate`].
///
/// `cleanup` / `connect` / `max_cache_entries` / `max_subscribers` are the
/// gateway-rs knobs absent from the pva2pva JSON schema; they arrive already
/// resolved against `EPICS_PVA_GW_*` env. The schema's `readOnly` /
/// `control_prefix` stay file-authoritative and are read from `cfg`.
#[cfg(tokio_backend)]
fn build_gateway(
    reactor: &epics_base_rs::runtime::task::Reactor,
    cfg: &GatewayConfigFile,
    cleanup: Period,
    connect: Duration,
    max_cache_entries: usize,
    max_subscribers: usize,
    policies: Vec<(GatewayPolicy, Option<Arc<PutLog>>)>,
) -> Result<MultiTenantPvaGateway, String> {
    let mut builder = MultiTenantPvaGatewayBuilder::new()
        .cleanup_interval(cleanup)
        .connect_timeout(connect)
        .max_cache_entries(max_cache_entries)
        .max_subscribers(max_subscribers);

    for c in &cfg.clients {
        // gwmain.cpp:141-144 configure_client maps the client section onto
        // the pvAccess client's UDP-SEARCH env: addrlist → EPICS_PVA_ADDR_LIST
        // (SEARCH destinations sent on the broadcast port, NOT TCP name
        // servers — search_engine.rs ClientSearchConfig), autoaddrlist →
        // EPICS_PVA_AUTO_ADDR_LIST, serverport → EPICS_PVA_SERVER_PORT,
        // bcastport → EPICS_PVA_BROADCAST_PORT. An addrlist entry without an
        // explicit port takes the broadcast port (ClientSearchConfig::from_env).
        let addr_list = epics_pva_rs::config::parse_endpoints_with_port(&c.addrlist, c.bcastport);
        let cb = PvaClient::builder()
            .addr_list(addr_list)
            .auto_addr_list(c.autoaddrlist)
            .broadcast_port(c.bcastport)
            .server_port(c.serverport);
        builder = builder.add_upstream(c.name.clone(), Arc::new(cb.build()));
    }

    for (s, (policy, putlog)) in cfg.servers.iter().zip(policies) {
        let server_config = downstream_config(s)?;
        let upstream_refs: Vec<&str> = s.clients.iter().map(String::as_str).collect();
        let control_prefix = s.control_prefix.as_ref().filter(|p| !p.is_empty()).cloned();
        let control_acf = s.control_acf.as_ref().filter(|p| !p.is_empty()).cloned();
        let control_reload_acf = s
            .control_reload_acf
            .as_ref()
            .filter(|p| !p.is_empty())
            .cloned();
        builder = builder
            .add_downstream(
                s.name.clone(),
                server_config,
                &upstream_refs,
                control_prefix,
            )
            // Top-level readOnly applies to every downstream (gwmain.cpp
            // sets the global `p2pReadOnly` at :117). No ACL / audit from
            // the pva2pva schema.
            .downstream_access(None, cfg.read_only, None)
            // B6: gate the writable control RPCs through the configured
            // control ACF (closed when absent); wire the `:reload`
            // default path. Parse errors surface at `builder.start()`.
            .downstream_control_acf(control_acf, control_reload_acf)
            .downstream_policy(policy, putlog);
        if let Some(label) = &s.acf_client {
            builder = builder.downstream_acf_client(label.clone());
        }
    }

    builder.start(reactor).map_err(|e| e.to_string())
}

#[cfg(tokio_backend)]
async fn run_from_config(
    path: &Path,
    check_only: bool,
    cleanup: Period,
    connect: Duration,
    max_cache_entries: usize,
    max_subscribers: usize,
) -> ExitCode {
    let text = match fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            epics_base_rs::stderr_println!(
                "pva-gateway-rs: cannot read config '{}': {e}",
                path.display()
            );
            return ExitCode::FAILURE;
        }
    };
    let cfg = match parse_config(&text) {
        Ok(c) => c,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };
    for warning in config_warnings(&cfg) {
        epics_base_rs::stderr_println!("{warning}");
    }
    if let Err(e) = validate(&cfg) {
        epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
        return ExitCode::FAILURE;
    }
    let config_dir = path.parent().unwrap_or(Path::new(""));
    let policies = match load_server_policies(&cfg, config_dir).await {
        Ok(p) => p,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };
    if check_only {
        epics_base_rs::stderr_println!("Config file OK");
        return ExitCode::SUCCESS;
    }

    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("run_from_config is awaited on the daemon's runtime");
    let gw = match build_gateway(
        &reactor,
        &cfg,
        cleanup,
        connect,
        max_cache_entries,
        max_subscribers,
        policies,
    ) {
        Ok(g) => g,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: failed to start: {e}");
            return ExitCode::FAILURE;
        }
    };
    epics_base_rs::stderr_println!(
        "pva-gateway-rs: {} upstream client(s), {} downstream server(s) (Ctrl-C to stop)",
        gw.upstream_count(),
        gw.downstream_count()
    );
    if let Err(e) = tokio::signal::ctrl_c().await {
        epics_base_rs::stderr_println!("pva-gateway-rs: signal wait failed: {e}");
    }
    gw.stop_all();
    ExitCode::SUCCESS
}

fn init_tracing(verbose: u8) {
    let level = match verbose {
        0 => "warn",
        1 => "info",
        2 => "debug",
        _ => "trace",
    };
    let filter = std::env::var("RUST_LOG").unwrap_or_else(|_| level.to_string());
    let _ = tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::new(filter))
        .try_init();
}

/// Single owner of `EPICS_PVA_GW_*` resolution, shared by both run modes.
///
/// Precedence is **type default < `EPICS_PVA_GW_*` env < explicit CLI
/// flag**. `base` is [`PvaGatewayConfig::default`] with [`with_env`]
/// applied, so it already carries env-resolved `max_cache_entries` /
/// `max_subscribers` / `control_prefix` / `read_only`; `cleanup` /
/// `connect` then layer the explicit CLI flag (the `Option` timeout
/// args) over the env value, so an explicit flag wins by construction
/// rather than by a runtime "was it the default?" check.
///
/// [`with_env`]: PvaGatewayConfig::with_env
#[cfg(tokio_backend)]
struct ResolvedConfig {
    base: PvaGatewayConfig,
    cleanup: Period,
    connect: Duration,
}

#[cfg(tokio_backend)]
impl ResolvedConfig {
    fn from_args(args: &Args) -> Self {
        let base = PvaGatewayConfig::default().with_env();
        let cleanup = args
            .cleanup_interval_secs
            .map(Period::from_secs)
            .unwrap_or(base.cleanup_interval);
        let connect = args
            .connect_timeout_secs
            .map(Duration::from_secs)
            .unwrap_or(base.connect_timeout);
        Self {
            base,
            cleanup,
            connect,
        }
    }

    /// Flag-mode single-gateway config: the env-resolved base with the
    /// CLI-derived downstream `server_config` and the env/CLI timeouts.
    /// `server_config` keeps `..PvaServerConfig::default()` (not the
    /// base's server config) so the existing flag-mode server defaults
    /// are unchanged by this resolution.
    fn into_flag_config(self, args: &Args) -> PvaGatewayConfig {
        // epics-base PR #205 IPv6 Stage 1: `PvaServerConfig::bind_ip` is
        // `IpAddr` so v4 and v6 bind addresses pass through unchanged.
        //
        // Port precedence is flag > EPICS env > compiled default; the
        // two env readers carry pvxs's `PickOne` order (server-specific
        // `EPICS_PVAS_*` before the shared `EPICS_PVA_*`).
        let server_config = PvaServerConfig {
            tcp_port: args
                .tcp_port
                .unwrap_or_else(epics_pva_rs::config::env::pvas_server_port),
            udp_port: args
                .udp_port
                .unwrap_or_else(epics_pva_rs::config::env::server_broadcast_port),
            bind_ip: args.bind,
            ..PvaServerConfig::default()
        };
        PvaGatewayConfig {
            server_config,
            cleanup_interval: self.cleanup,
            connect_timeout: self.connect,
            ..self.base
        }
    }
}

#[cfg(tokio_backend)]
fn main() -> ExitCode {
    let args = Args::parse();
    init_tracing(args.verbose);
    let workers = match epics_bridge_rs::runtime_workers::gateway_workers(args.workers) {
        Ok(n) => n,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };
    tracing::info!(
        workers = workers.get(),
        "pva-gateway-rs: tokio worker threads"
    );
    // Multi-thread flavor even at one worker, so `block_on_sync` works from
    // runtime tasks.
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .worker_threads(workers.get())
        .enable_all()
        .build()
    {
        Ok(rt) => rt,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: failed to build tokio runtime: {e}");
            return ExitCode::FAILURE;
        }
    };
    runtime.block_on(async_main(args))
}

#[cfg(tokio_backend)]
async fn async_main(args: Args) -> ExitCode {
    // Single owner of EPICS_PVA_GW_* resolution (type default < env <
    // explicit CLI flag), shared by both run modes.
    let resolved = ResolvedConfig::from_args(&args);

    // Config mode (pva2pva-compatible JSON) takes precedence over the
    // single-gateway flags when a <CONFIG> path is supplied. The JSON
    // `readOnly` / `control_prefix` stay file-authoritative (pva2pva
    // gwmain.cpp has no env layer); only the gateway-rs knobs with no
    // pva2pva schema field are taken from the env layer here.
    if let Some(path) = args.config.as_ref() {
        return run_from_config(
            path,
            args.check_config,
            resolved.cleanup,
            resolved.connect,
            resolved.base.max_cache_entries,
            resolved.base.max_subscribers,
        )
        .await;
    }
    if args.check_config {
        epics_base_rs::stderr_println!("pva-gateway-rs: --check-config requires a <CONFIG> file");
        return ExitCode::FAILURE;
    }

    // Flag mode: one upstream client, one downstream server.
    let cfg = resolved.into_flag_config(&args);

    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("main is awaited on the daemon's runtime");
    let gateway = match PvaGateway::start(&reactor, cfg) {
        Ok(g) => g,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: failed to start: {e}");
            return ExitCode::FAILURE;
        }
    };

    if !args.prefetch.is_empty() {
        let names: Vec<&str> = args.prefetch.iter().map(String::as_str).collect();
        tracing::info!(count = names.len(), "pre-warming gateway cache");
        gateway.prefetch(&names).await;
    }

    let report = gateway.report();
    epics_base_rs::stderr_println!(
        "pva-gateway-rs listening tcp/{} udp/{} (Ctrl-C to stop)",
        report.tcp_port,
        report.udp_port
    );

    match gateway.run().await {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: stopped with error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// The `exec_backend` arm. The gateway is a PVA client *and* a PVA server, both
/// through the reactor-bound front-end, so on the reactor-free backend neither
/// half exists. Nothing replaces it: an RTEMS image runs an IOC, not a gateway.
#[cfg(exec_backend)]
fn main() -> ExitCode {
    epics_base_rs::runtime::task::refuse_backend(
        "pva-gateway-rs: this build selects the reactor-free execution backend \
         (EPICS_RS_BUILD_EXEC_BACKEND=thread), and both the upstream PVA client \
         and the downstream PVA server need a tokio reactor. Unset that variable \
         and rebuild to run the gateway.",
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::SocketAddr;

    // The loopback.conf shipped with pva2pva — the canonical example.
    const LOOPBACK: &str = r#"{
        "version":1,
        "readOnly":false,
        "clients":[
            {"name":"theclient","provider":"pva","addrlist":"127.0.0.1",
             "autoaddrlist":false,"serverport":5085,"bcastport":5086}
        ],
        "servers":[
            {"name":"theserver","clients":["theclient"],"interface":"127.0.0.1",
             "addrlist":"127.255.255.255","autoaddrlist":false,
             "serverport":5075,"bcastport":5076}
        ]
    }"#;

    #[test]
    fn loopback_config_parses_and_validates() {
        let cfg = parse_config(LOOPBACK).expect("parse");
        assert_eq!(cfg.version, 1);
        assert!(!cfg.read_only);
        assert_eq!(cfg.clients.len(), 1);
        assert_eq!(cfg.servers.len(), 1);
        assert_eq!(cfg.clients[0].serverport, 5085);
        assert_eq!(cfg.servers[0].clients, vec!["theclient".to_string()]);
        validate(&cfg).expect("loopback.conf must validate");
    }

    #[test]
    fn missing_clients_is_rejected() {
        let cfg = parse_config(r#"{"version":1,"servers":[]}"#).expect("parse");
        assert_eq!(validate(&cfg).unwrap_err(), "No clients configured");
    }

    #[test]
    fn missing_servers_is_rejected() {
        let cfg =
            parse_config(r#"{"version":1,"clients":[{"name":"c","provider":"pva"}],"servers":[]}"#)
                .expect("parse");
        assert_eq!(validate(&cfg).unwrap_err(), "No servers configured");
    }

    #[test]
    fn server_referencing_unknown_client_is_rejected() {
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"c1","provider":"pva"}],
                "servers":[{"name":"s1","clients":["nope"]}]}"#,
        )
        .expect("parse");
        assert_eq!(
            validate(&cfg).unwrap_err(),
            "server 's1' references non-existent client 'nope'"
        );
    }

    /// p4p looks `acf_client` up among every configured client, not only
    /// the server's own.
    #[test]
    fn an_acf_client_must_name_a_configured_client() {
        let with_acf_client = |name: &str| {
            parse_config(&format!(
                r#"{{"version":1,
                    "clients":[{{"name":"c1","provider":"pva"}},{{"name":"c2","provider":"pva"}}],
                    "servers":[{{"name":"s1","clients":["c1"],"acf_client":"{name}"}}]}}"#
            ))
            .expect("parse")
        };
        validate(&with_acf_client("c2")).expect("c2 is configured");
        assert_eq!(
            validate(&with_acf_client("nope")).unwrap_err(),
            "server 's1' references non-existent client 'nope'"
        );
    }

    fn with_version(version: u32) -> GatewayConfigFile {
        parse_config(&format!(
            r#"{{"version":{version},"clients":[{{"name":"c","provider":"pva"}}],
                "servers":[{{"name":"s","clients":["c"]}}]}}"#
        ))
        .expect("parse")
    }

    #[test]
    fn version_mismatch_is_rejected() {
        assert_eq!(
            validate(&with_version(3)).unwrap_err(),
            "config file version mis-match: expect 1 or 2, found 3"
        );
    }

    /// p4p writes version 2 (its `example.conf`) and accepts 1 and 2.
    #[test]
    fn version_2_validates() {
        validate(&with_version(2)).expect("p4p's version 2 is accepted");
    }

    #[test]
    fn non_pva_provider_is_rejected() {
        let cfg = parse_config(
            r#"{"version":1,"clients":[{"name":"c","provider":"ca"}],
                "servers":[{"name":"s","clients":["c"]}]}"#,
        )
        .expect("parse");
        assert!(
            validate(&cfg)
                .unwrap_err()
                .contains("provider 'ca' is not supported")
        );
    }

    #[test]
    fn duplicate_client_names_rejected() {
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"c","provider":"pva"},{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":["c"]}]}"#,
        )
        .expect("parse");
        assert_eq!(validate(&cfg).unwrap_err(), "duplicate client name 'c'");
    }

    #[test]
    fn empty_client_name_rejected() {
        // C gwmain.cpp:298-299
        // rejects an empty client name before the duplicate check.
        let cfg = parse_config(
            r#"{"version":1,"clients":[{"name":"","provider":"pva"}],
                "servers":[{"name":"s","clients":[""]}]}"#,
        )
        .expect("parse");
        assert_eq!(
            validate(&cfg).unwrap_err(),
            "Client with empty name not allowed"
        );
    }

    #[test]
    fn empty_server_name_rejected() {
        // C gwmain.cpp:314-315
        // rejects an empty server name before the duplicate check.
        let cfg = parse_config(
            r#"{"version":1,"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"","clients":["c"]}]}"#,
        )
        .expect("parse");
        assert_eq!(
            validate(&cfg).unwrap_err(),
            "Server with empty name not allowed"
        );
    }

    #[test]
    fn server_with_no_clients_rejected() {
        let cfg = parse_config(
            r#"{"version":1,"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":[]}]}"#,
        )
        .expect("parse");
        assert_eq!(
            validate(&cfg).unwrap_err(),
            "server 's' must reference at least one client"
        );
    }

    #[test]
    fn missing_version_warns_but_validates() {
        // version key absent → defaults to 0 → caller warns + assumes 1.
        let cfg = parse_config(
            r#"{"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":["c"]}]}"#,
        )
        .expect("parse");
        assert_eq!(cfg.version, 0);
        validate(&cfg).expect("version 0 (missing) is accepted as 1");
        assert_eq!(
            config_warnings(&cfg),
            ["Warning: config file missing \"version\" key. Assuming 1"]
        );
    }

    fn with_interface(version: u32, interface: &str) -> GatewayConfigFile {
        parse_config(&format!(
            r#"{{"version":{version},"clients":[{{"name":"c","provider":"pva"}}],
                "servers":[{{"name":"s","clients":["c"],"interface":{interface},
                             "addrlist":"127.255.255.255","serverport":5395,"bcastport":5396}}]}}"#
        ))
        .expect("parse")
    }

    fn interface_ep(s: &str) -> epics_pva_rs::config::Endpoint {
        epics_pva_rs::config::Endpoint::parse(s, 0).unwrap()
    }

    /// A string is one interface list under either version; p4p's version 2
    /// would start a server per character of it.
    #[test]
    fn interface_string_is_one_interface_list() {
        for version in [1, 2] {
            let cfg = with_interface(version, r#""127.0.0.2 127.0.0.1""#);
            validate(&cfg).expect("validate");
            assert!(config_warnings(&cfg).is_empty());
            assert_eq!(
                downstream_config(&cfg.servers[0]).unwrap().interfaces,
                vec![interface_ep("127.0.0.1"), interface_ep("127.0.0.2")]
            );
        }
    }

    /// p4p's list binds every entry, here through one server that keeps
    /// `addrlist`; an empty list is the wildcard, as p4p's `['0.0.0.0']`.
    #[test]
    fn interface_list_binds_every_entry() {
        let cfg = with_interface(2, r#"["127.0.0.2","127.0.0.1"]"#);
        validate(&cfg).expect("validate");
        assert!(config_warnings(&cfg).is_empty());
        let config = downstream_config(&cfg.servers[0]).unwrap();
        assert_eq!(
            config.interfaces,
            vec![interface_ep("127.0.0.1"), interface_ep("127.0.0.2")]
        );
        assert_eq!(
            config
                .beacon_destinations
                .iter()
                .map(|e| e.addr)
                .collect::<Vec<_>>(),
            ["127.255.255.255:5396".parse::<SocketAddr>().unwrap()]
        );
        let empty = with_interface(2, "[]");
        assert!(
            downstream_config(&empty.servers[0])
                .unwrap()
                .interfaces
                .is_empty()
        );
    }

    #[test]
    fn interface_list_under_version_1_warns() {
        let cfg = with_interface(1, r#"["127.0.0.2","127.0.0.1"]"#);
        validate(&cfg).expect("validate");
        assert_eq!(
            config_warnings(&cfg),
            ["Warning: server 's': interface list should specify JSON scheme version 2"]
        );
        assert_eq!(
            downstream_config(&cfg.servers[0]).unwrap().interfaces,
            vec![interface_ep("127.0.0.1"), interface_ep("127.0.0.2")]
        );
    }

    #[test]
    fn interface_of_another_type_is_refused() {
        let e = parse_config(
            r#"{"version":2,"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":["c"],"interface":5}]}"#,
        )
        .unwrap_err();
        assert!(e.contains("a string or a list of strings"), "{e}");
    }

    #[test]
    #[cfg(tokio_backend)]
    fn flag_config_applies_env_with_cli_precedence() {
        // The defect this guards: flag mode used to build the config with
        // `..PvaGatewayConfig::default()`, so the documented EPICS_PVA_GW_*
        // knobs (incl. EPICS_PVA_GW_READONLY -> ReadOnlyLayer) had no effect.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_GW_READONLY", Some("YES")),
            ("EPICS_PVA_GW_MAX_SUBSCRIBERS", Some("7")),
            ("EPICS_PVA_GW_MAX_CACHE_ENTRIES", Some("13")),
            ("EPICS_PVA_GW_CLEANUP_INTERVAL", Some("11")),
        ]) {
            return;
        }

        // No --cleanup-interval-secs flag: env value applies.
        // Explicit --connect-timeout-secs: CLI overrides env/default.
        let args = Args::parse_from(["pva-gateway-rs", "--connect-timeout-secs", "9"]);
        let resolved = ResolvedConfig::from_args(&args);
        let cfg = resolved.into_flag_config(&args);

        assert!(
            cfg.read_only,
            "EPICS_PVA_GW_READONLY=YES must enable the ReadOnlyLayer"
        );
        assert_eq!(
            cfg.max_subscribers, 7,
            "EPICS_PVA_GW_MAX_SUBSCRIBERS applied"
        );
        assert_eq!(
            cfg.max_cache_entries, 13,
            "EPICS_PVA_GW_MAX_CACHE_ENTRIES applied"
        );
        assert_eq!(
            cfg.cleanup_interval.get(),
            Duration::from_secs(11),
            "env cleanup interval applies when the flag is omitted"
        );
        assert_eq!(
            cfg.connect_timeout,
            Duration::from_secs(9),
            "explicit --connect-timeout-secs overrides EPICS_PVA_GW_CONNECT_TMO"
        );
    }

    /// The cleanup period feeds `runtime::task::interval`, which panics on
    /// zero: 0 is a usage error and 1 is the floor.
    #[test]
    fn a_zero_cleanup_interval_flag_is_a_usage_error() {
        let e = Args::try_parse_from(["pva-gateway-rs", "--cleanup-interval-secs", "0"])
            .expect_err("0 is refused");
        assert_eq!(e.kind(), clap::error::ErrorKind::ValueValidation);
        assert_eq!(e.exit_code(), 2);
        let args = Args::try_parse_from(["pva-gateway-rs", "--cleanup-interval-secs", "1"])
            .expect("1 s is the floor");
        assert_eq!(args.cleanup_interval_secs.map(u64::from), Some(1));
    }

    #[test]
    fn client_addrlist_maps_to_udp_search_on_bcastport() {
        // gwmain.cpp:141-144 configure_client: a client `addrlist` is
        // EPICS_PVA_ADDR_LIST — UDP SEARCH destinations sent on the broadcast
        // port — NOT TCP name servers. A bare-IP entry takes the broadcast
        // port (bcastport), not the server port (serverport).
        let cfg = parse_config(LOOPBACK).expect("parse");
        let c = &cfg.clients[0];
        assert_eq!(c.addrlist, "127.0.0.1");
        assert_eq!(c.bcastport, 5086);
        assert_eq!(c.serverport, 5085);
        let eps = epics_pva_rs::config::parse_endpoints_with_port(&c.addrlist, c.bcastport);
        assert_eq!(eps.len(), 1);
        assert_eq!(
            eps[0].addr.to_string(),
            "127.0.0.1:5086",
            "bare addrlist entry takes the broadcast port, not the server port"
        );
    }

    /// The gateway's interface list goes through the env list's resolver:
    /// `192.0.2.1 127.0.0.1` sorts to 127.0.0.1 first, so the unassigned
    /// 192.0.2.1 is a later interface and fails `after fallback`, as on the
    /// env path and in softIocPVX 1.5.3. Bare entries keep port 0 for
    /// `serverport` to fill at bind.
    #[test]
    fn downstream_config_sorts_the_interface_list() {
        let config = |interface: &str| {
            let cfg = parse_config(&format!(
                r#"{{"version":1,"clients":[],"servers":[
                    {{"name":"s","interface":"{interface}","serverport":5393}}]}}"#
            ))
            .expect("parse");
            downstream_config(&cfg.servers[0])
        };
        let ep = |s: &str| epics_pva_rs::config::Endpoint::parse(s, 0).unwrap();
        assert_eq!(
            config("192.0.2.1 127.0.0.1").unwrap().interfaces,
            vec![ep("127.0.0.1"), ep("192.0.2.1")]
        );
        assert_eq!(
            config("localhost 127.0.0.1:5393 224.0.2.3,5@lo")
                .unwrap()
                .interfaces,
            vec![ep("127.0.0.1"), ep("224.0.2.3,5@lo")]
        );
        assert!(config("").unwrap().interfaces.is_empty());
        assert!(config("no-such-nic.invalid").is_err());
    }

    /// A wildcard entry does not swallow the list: `127.0.0.1 0.0.0.0:7000`
    /// reaches the runtime whole, which binds the wildcard last as it does
    /// for that `EPICS_PVAS_INTF_ADDR_LIST` (and fails, as softIocPVX 1.5.3
    /// does).
    #[test]
    fn downstream_config_keeps_every_interface_entry() {
        let cfg = parse_config(
            r#"{"version":1,"clients":[],"servers":[
                {"name":"s","interface":"127.0.0.1 0.0.0.0:7000","serverport":5385}]}"#,
        )
        .expect("parse");
        let config = downstream_config(&cfg.servers[0]).expect("config");
        assert_eq!(
            config.interfaces,
            vec![
                "0.0.0.0:7000".parse::<SocketAddr>().unwrap().into(),
                "127.0.0.1:0".parse::<SocketAddr>().unwrap().into(),
            ]
        );
        assert_eq!(config.tcp_port, 5385);
    }

    #[test]
    fn json_config_tolerates_line_and_block_comments() {
        // pva2pva parses with yajl comment tolerance (gwmain.cpp:107 →
        // pvData parseinto.cpp:271 yajl_allow_comments); a comment-annotated
        // config must parse.
        let with_comments = r#"{
            // top-level line comment
            "version":1,
            "readOnly":false, /* inline block */
            "clients":[
                {"name":"c","provider":"pva"} // trailing line comment
            ],
            /* multi-line
               block comment */
            "servers":[{"name":"s","clients":["c"]}]
        }"#;
        let cfg = parse_config(with_comments).expect("comments must be tolerated");
        assert_eq!(cfg.version, 1);
        assert_eq!(cfg.clients.len(), 1);
        assert_eq!(cfg.servers.len(), 1);
        validate(&cfg).expect("validate");
    }

    #[test]
    fn comment_markers_inside_strings_are_preserved() {
        // `//` and `/*` inside a JSON string are data, not comment starts.
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"a//b","provider":"pva","addrlist":"1.2.3.4"}],
                "servers":[{"name":"s/*x*/","clients":["a//b"]}]}"#,
        )
        .expect("parse");
        assert_eq!(cfg.clients[0].name, "a//b");
        assert_eq!(cfg.clients[0].addrlist, "1.2.3.4");
        assert_eq!(cfg.servers[0].name, "s/*x*/");
        validate(&cfg).expect("validate");
    }

    /// A config without the p4p policy keys loads the empty policy and no
    /// put log: the gateway serves every name unchanged, as before the keys.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_config_without_policy_keys_loads_no_policy() {
        let cfg = parse_config(LOOPBACK).expect("parse");
        let s = &cfg.servers[0];
        assert_eq!((&s.access, &s.pvlist, &s.putlog), (&None, &None, &None));
        let policies = load_server_policies(&cfg, Path::new("/nonexistent"))
            .await
            .expect("no file is read");
        assert_eq!(policies.len(), 1);
        assert_eq!(policies[0].0.files(), &PolicyFiles::default());
        assert!(policies[0].1.is_none());
    }

    /// Policy files resolve from the config file's directory, and servers
    /// naming one put log share one writer.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn policy_files_resolve_from_the_config_dir_and_share_one_putlog() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("gw.pvlist"), ".* ALLOW\n").unwrap();
        std::fs::write(
            dir.path().join("gw.acf"),
            "ASG(DEFAULT) {\n RULE(1, READ)\n}\n",
        )
        .unwrap();
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"c","provider":"pva"}],
                "servers":[
                  {"name":"a","clients":["c"],"access":"gw.acf","pvlist":"gw.pvlist","putlog":"put.log"},
                  {"name":"b","clients":["c"],"access":"","putlog":"put.log"}]}"#,
        )
        .expect("parse");
        let policies = load_server_policies(&cfg, dir.path()).await.expect("load");
        assert_eq!(
            policies[0].0.files(),
            &PolicyFiles {
                access: Some(dir.path().join("gw.acf")),
                pvlist: Some(dir.path().join("gw.pvlist")),
            }
        );
        assert_eq!(policies[1].0.files(), &PolicyFiles::default());
        let (a, b) = (policies[0].1.as_ref(), policies[1].1.as_ref());
        assert!(Arc::ptr_eq(a.unwrap(), b.unwrap()));
        assert_eq!(a.unwrap().path(), &dir.path().join("put.log"));
    }

    #[test]
    fn strip_comments_preserves_newlines_for_error_positions() {
        // Stripped bytes become spaces, newlines are kept, so a `serde_json`
        // error still points at the right source line.
        let stripped = strip_json_comments("// a\n// bb\n\"x\"");
        assert_eq!(stripped, "    \n     \n\"x\"");
    }
}
