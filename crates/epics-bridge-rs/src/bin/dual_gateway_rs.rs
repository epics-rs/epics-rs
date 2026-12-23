//! Dual-protocol gateway daemon — single process running the CA
//! gateway and the PVA gateway side by side.
//!
//! Two independent gateway runtimes share one process; they don't
//! cross-translate (CA stays CA, PVA stays PVA). Use this when ops
//! prefers managing one daemon over two but the upstream IOC fleet
//! speaks both protocols (or different IOCs each speak one).
//!
//! Usage:
//!
//! ```text
//! dual-gateway-rs \
//!   --ca-pvlist /etc/gw/gateway.pvlist --ca-access /etc/gw/access.acf \
//!   --ca-port 5064 \
//!   --pva-tcp-port 5075 --pva-udp-port 5076
//! ```
//!
//! Either side can be disabled at runtime:
//!
//! ```text
//! dual-gateway-rs --no-ca   # PVA only
//! dual-gateway-rs --no-pva  # CA only (equivalent to ca-gateway-rs)
//! ```
//!
//! Each half runs on its own thread with its own runtime, two workers
//! unless `--ca-workers` / `--pva-workers` say otherwise, as
//! `ca-gateway-rs` and `pva-gateway-rs` do: a half's tasks never wait for
//! the other's workers, but nothing pins either half to a core, so a busy
//! half's workers take whichever cores they find. Lifecycle: the first
//! half to exit, Ctrl-C or SIGTERM asks every half to stop; each runs its
//! own clean shutdown, and the exit code reflects every half's result.
//! After SIGTERM the process ends killed by it (status 143). With
//! `EPICS_CAS_DRAIN_GRACE_SECS` set, both halves serve on until the CA
//! half's drain is over.
//!
//! The PVA half takes its TLS settings from the environment, as
//! `pva-gateway-rs` does: `EPICS_PVAS_TLS_KEYCHAIN`, `EPICS_PVAS_TLS_PORT`
//! and `EPICS_PVAS_TLS_OPTIONS` for its server, each unset one taken from its
//! `EPICS_PVA_TLS_*` form, and `EPICS_PVA_TLS_KEYCHAIN` for its client. An
//! empty `EPICS_PVAS_TLS_KEYCHAIN` keeps the server's TLS off.

// On `exec_backend` this program's `main` refuses instead of running, so
// everything below it is unreachable in that configuration by construction.
// The lint is reporting the intent, not dead code: the default build still
// lints this file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::convert::Infallible;
use std::future::Future;
use std::net::IpAddr;
use std::num::{NonZeroU64, NonZeroUsize};
use std::path::PathBuf;
use std::pin::Pin;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

use clap::parser::ValueSource;
use clap::{ArgMatches, CommandFactory, FromArgMatches, Parser};

#[cfg(tokio_backend)]
use epics_base_rs::runtime::task::Period;
#[cfg(tokio_backend)]
use epics_base_rs::server::shutdown_signal::{self, ShutdownSignal};
#[cfg(tokio_backend)]
use epics_bridge_rs::ca_gateway::{GatewayConfig, GatewayServer, PutLogScope};
#[cfg(tokio_backend)]
use epics_bridge_rs::putlog::PutLog;
#[cfg(tokio_backend)]
use epics_bridge_rs::pva_gateway::{GatewayPolicy, PolicyFiles, PvaGateway, PvaGatewayConfig};
use epics_pva_rs::server_native::PvaServerConfig;

#[derive(Parser, Debug)]
#[command(
    name = "dual-gateway-rs",
    about = "Pure Rust EPICS dual-protocol gateway: runs CA and PVA gateways in one process",
    version
)]
struct Args {
    // ── CA-side flags ────────────────────────────────────────────────
    /// Disable the CA gateway entirely (PVA-only mode). Alias:
    /// `--pva-only`.
    #[arg(long, alias = "pva-only", conflicts_with = "no_pva")]
    no_ca: bool,

    /// Path to .pvlist access list file (CA gateway) (default:
    /// gateway.pvlist in the working directory, if there is one).
    #[arg(long)]
    ca_pvlist: Option<PathBuf>,

    /// Path to .access ACF file (CA gateway) (default: gateway.access in
    /// the working directory, if there is one).
    #[arg(long)]
    ca_access: Option<PathBuf>,

    /// Path to put-event log file (CA gateway). TRAPWRITE-scoped by
    /// default (C contract); see `--ca-putlog-all`.
    #[arg(long)]
    ca_putlog: Option<PathBuf>,

    /// Broaden the CA gateway put log to a fail-loud audit: record every
    /// client write attempt with its outcome, not only TRAPWRITE-matched
    /// granted writes. Not the C ca-gateway contract.
    ///
    /// A client told it may not write sends no put, so one that may read a
    /// PV is told it may write it too; its put is refused with
    /// `ECA_PUTFAIL` and logged `DENIED`.
    #[arg(long)]
    ca_putlog_all: bool,

    /// Path to a literal-PV preload list (CA gateway).
    #[arg(long)]
    ca_preload: Option<PathBuf>,

    /// Path to a SIGUSR1-triggered command file (CA gateway, Unix only)
    /// (default: gateway.command in the working directory, if there is one
    /// when the gateway starts).
    #[arg(long)]
    ca_command: Option<PathBuf>,

    /// CA gateway: R1/R2/R3 report file (C `-report`). Overrides the default
    /// `gateway.report`. Report commands and the SIGUSR2 shortcut append
    /// C-compatible sections here.
    #[arg(long)]
    ca_report: Option<PathBuf>,

    /// CA gateway: disable the report file entirely (Rust-only). C ca-gateway
    /// always has a report file (defaults to `gateway.report`); pass
    /// `--ca-no-report` to opt out so no report is written.
    #[arg(long, conflicts_with = "ca_report")]
    ca_no_report: bool,

    /// CA server port (downstream side). Omit to take
    /// `EPICS_CAS_SERVER_PORT`, then `EPICS_CA_SERVER_PORT`, then 5064.
    /// `--ca-port 0` binds an ephemeral port.
    #[arg(long)]
    ca_port: Option<u16>,

    /// CA gateway: downstream listen-interface list (C `-sip`), sets
    /// `EPICS_CAS_INTF_ADDR_LIST`. Space-separated.
    #[arg(long)]
    ca_sip: Option<String>,

    /// CA gateway: tokio worker threads [default: TOKIO_WORKER_THREADS if
    /// set, else 2]. Over 10,000 PVs two forwarded 240k events/s where one
    /// lost events above 160k, for 20 % more CPU per event; four went no
    /// further.
    #[arg(long)]
    ca_workers: Option<NonZeroUsize>,

    /// CA gateway: downstream ignore-address list (C `-signore`), sets
    /// `EPICS_CAS_IGNORE_ADDR_LIST`. Space-separated.
    #[arg(long)]
    ca_signore: Option<String>,

    /// CA gateway: upstream search-address list (C `-cip`), sets
    /// `EPICS_CA_ADDR_LIST` AND forces `EPICS_CA_AUTO_ADDR_LIST=NO` for the
    /// upstream client. Space-separated.
    #[arg(long)]
    ca_cip: Option<String>,

    /// CA gateway: upstream CA search port (C `-cport`), sets
    /// `EPICS_CA_SERVER_PORT` for the upstream client.
    #[arg(long)]
    ca_cport: Option<u16>,

    /// CA gateway: read-only mode (rejects all puts).
    #[arg(long)]
    ca_read_only: bool,

    /// CA gateway: disable caching (C `-no_cache`): forward every get
    /// request to the IOC and create the upstream monitor only while a
    /// downstream client is monitoring the PV. Default is caching on.
    #[arg(long)]
    ca_no_cache: bool,

    /// CA gateway: upstream monitor event mask (C `-mask`). DBE selector
    /// characters `v`=value, `a`=alarm, `l`=log/archive, `p`=property
    /// (case-insensitive). Unset — or no recognised selector — keeps the
    /// ca-gateway default `va` (DBE_VALUE|DBE_ALARM), which excludes
    /// DBE_LOG.
    #[arg(long)]
    ca_mask: Option<String>,

    /// CA gateway: archive mode (C `-archive`). A downstream monitor
    /// selecting DBE_LOG gets the IOC's DBE_LOG events from an upstream
    /// DBE_LOG monitor of its own, so the record's archive deadband (ADEL)
    /// applies, instead of every value change.
    #[arg(long)]
    ca_archive: bool,

    /// CA gateway: stats PV namespace (C `-prefix`). The `:` separator is
    /// inserted automatically (`<prefix>:<name>`); pass the bare namespace.
    /// Defaults to the host name (fallback `gateway`); an explicit empty
    /// string disables stats PVs.
    #[arg(long)]
    ca_stats_prefix: Option<String>,

    /// CA gateway: heartbeat interval in seconds (0 = disable).
    #[arg(long, default_value_t = 1)]
    ca_heartbeat_interval: u64,

    // The three interval periods feed `runtime::task::interval`, which
    // panics on zero, so their CLI and TOML types refuse 0.
    /// CA gateway: cleanup interval in seconds.
    #[arg(long, default_value = "10")]
    ca_cleanup_interval: NonZeroU64,

    /// CA gateway: stats refresh interval in seconds.
    #[arg(long, default_value = "10")]
    ca_stats_interval: NonZeroU64,

    /// CA gateway: upstream connect timeout in seconds
    /// (C `-connect_timeout`).
    #[arg(long, default_value_t = 1)]
    ca_connect_timeout: u64,

    /// CA gateway: inactive-PV retention in seconds
    /// (C `-inactive_timeout`).
    #[arg(long, default_value_t = 60 * 60 * 2)]
    ca_inactive_timeout: u64,

    /// CA gateway: dead-PV retention in seconds (C `-dead_timeout`).
    #[arg(long, default_value_t = 60 * 2)]
    ca_dead_timeout: u64,

    /// CA gateway: disconnected-PV retention in seconds
    /// (C `-disconnect_timeout`).
    #[arg(long, default_value_t = 60 * 60 * 2)]
    ca_disconnect_timeout: u64,

    /// CA gateway: reconnect beacon-anomaly inhibit window in seconds
    /// (C `-reconnect_inhibit`).
    #[arg(long, default_value_t = 60 * 5)]
    ca_reconnect_inhibit: u64,

    // ── PVA-side flags ───────────────────────────────────────────────
    /// Disable the PVA gateway entirely (CA-only mode). Alias:
    /// `--ca-only`.
    #[arg(long, alias = "ca-only", conflicts_with = "no_ca")]
    no_pva: bool,

    /// Bind IP for the downstream PVA TCP listener.
    #[arg(long, default_value = "0.0.0.0")]
    pva_bind: IpAddr,

    /// Downstream PVA TCP port. Omit to take `EPICS_PVAS_SERVER_PORT`,
    /// then `EPICS_PVA_SERVER_PORT`, then 5075.
    #[arg(long)]
    pva_tcp_port: Option<u16>,

    /// Downstream PVA UDP search port. Omit to take
    /// `EPICS_PVAS_BROADCAST_PORT`, then `EPICS_PVA_BROADCAST_PORT`,
    /// then 5076.
    #[arg(long)]
    pva_udp_port: Option<u16>,

    /// Per-PV upstream connect timeout in seconds (PVA gateway). Omit to
    /// take `EPICS_PVA_GW_CONNECT_TMO`, then the 5 s default.
    #[arg(long)]
    pva_connect_timeout_secs: Option<u64>,

    /// PVA gateway: tokio worker threads [default: TOKIO_WORKER_THREADS if
    /// set, else 2]. Two kept p99 delay under 10 ms to 160k events/s where
    /// one passed it at 40k, for 1.5x the CPU per event; four went no
    /// further.
    #[arg(long)]
    pva_workers: Option<NonZeroUsize>,

    /// PVA cache cleanup interval in seconds. Omit to take
    /// `EPICS_PVA_GW_CLEANUP_INTERVAL`, then the 30 s default.
    #[arg(long)]
    pva_cleanup_interval_secs: Option<NonZeroU64>,

    /// PVA control_prefix for runtime-diagnostic PVs. An explicit empty
    /// string disables the feature; omit to take
    /// `EPICS_PVA_GW_CONTROL_PREFIX`.
    #[arg(long)]
    pva_control_prefix: Option<String>,

    /// Pre-warm the PVA cache with these names (comma-separated).
    #[arg(long = "pva-prefetch", num_args = 1.., value_delimiter = ',')]
    pva_prefetch: Vec<String>,

    /// Path to a pvlist file (PVA gateway; p4p `pvlist`).
    #[arg(long)]
    pva_pvlist: Option<PathBuf>,

    /// Path to an ACF file for the proxied PVs (PVA gateway; p4p `access`).
    #[arg(long)]
    pva_access: Option<PathBuf>,

    /// Path to the put log of TRAPWRITE-granted PUTs (PVA gateway). Must
    /// differ from `--ca-putlog`: each file has one writer.
    #[arg(long)]
    pva_putlog: Option<PathBuf>,

    // ── shared flags ─────────────────────────────────────────────────
    /// Path to a TOML config file. Values from the file fill in
    /// defaults; explicit CLI flags still take precedence so
    /// operators can override per-run without editing the file.
    /// See `--print-default-config` for the schema.
    #[arg(long)]
    config: Option<PathBuf>,

    /// Print a default TOML config to stdout and exit. Useful as a
    /// `--config` template.
    #[arg(long)]
    print_default_config: bool,

    /// Bump tracing verbosity. Repeat for more (`-v` info, `-vv`
    /// debug, `-vvv` trace).
    #[arg(short, long, action = clap::ArgAction::Count)]
    verbose: u8,
}

/// TOML schema. All fields optional — anything missing falls back
/// to the CLI default. CLI flags override TOML when both are
/// supplied. Section names mirror the `--ca-*` / `--pva-*`
/// flag prefixes so config files read like the CLI. An unknown key or a
/// value of the wrong type fails the parse, which names it.
///
/// `Deserialize` only: a derived `Serialize` reads every field, and the
/// compiler could no longer report one `merge_config` forgets.
#[derive(Debug, Default, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct ConfigFile {
    #[serde(default)]
    ca: CaSection,
    #[serde(default)]
    pva: PvaSection,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
struct CaSection {
    enabled: Option<bool>,
    pvlist: Option<PathBuf>,
    access: Option<PathBuf>,
    putlog: Option<PathBuf>,
    putlog_all: Option<bool>,
    preload: Option<PathBuf>,
    command: Option<PathBuf>,
    report: Option<PathBuf>,
    no_report: Option<bool>,
    port: Option<u16>,
    sip: Option<String>,
    workers: Option<NonZeroUsize>,
    signore: Option<String>,
    cip: Option<String>,
    cport: Option<u16>,
    read_only: Option<bool>,
    no_cache: Option<bool>,
    mask: Option<String>,
    archive: Option<bool>,
    stats_prefix: Option<String>,
    heartbeat_interval: Option<u64>,
    cleanup_interval: Option<NonZeroU64>,
    stats_interval: Option<NonZeroU64>,
    connect_timeout: Option<u64>,
    inactive_timeout: Option<u64>,
    dead_timeout: Option<u64>,
    disconnect_timeout: Option<u64>,
    reconnect_inhibit: Option<u64>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
struct PvaSection {
    enabled: Option<bool>,
    bind: Option<IpAddr>,
    workers: Option<NonZeroUsize>,
    tcp_port: Option<u16>,
    udp_port: Option<u16>,
    connect_timeout_secs: Option<u64>,
    cleanup_interval_secs: Option<NonZeroU64>,
    control_prefix: Option<String>,
    prefetch: Option<Vec<String>>,
    pvlist: Option<PathBuf>,
    access: Option<PathBuf>,
    putlog: Option<PathBuf>,
}

fn load_config(path: &PathBuf) -> Result<ConfigFile, String> {
    let raw = std::fs::read_to_string(path)
        .map_err(|e| format!("read config {}: {e}", path.display()))?;
    toml::from_str::<ConfigFile>(&raw).map_err(|e| format!("parse config {}: {e}", path.display()))
}

fn default_config_toml() -> &'static str {
    r#"# dual-gateway-rs configuration. Every value is optional; missing
# fields use the CLI default. CLI flags override TOML at runtime.

[ca]
# enabled = true                        # set false to disable the CA gateway
# Without pvlist, access or command the CA gateway takes gateway.pvlist,
# gateway.access and gateway.command from the working directory when they
# exist. A gateway.access found there can grant writes.
# pvlist = "/etc/gw/gateway.pvlist"
# access = "/etc/gw/access.acf"
# putlog = "/var/log/gateway-puts.log"
# putlog_all = false                    # true = broader fail-loud audit (non-C)
# preload = "/etc/gw/preload.txt"
# command = "/etc/gw/command.cmd"      # SIGUSR1-triggered (Unix)
# report = "/var/log/gateway.report"   # override default report file (gateway.report)
# no_report = false                     # true = disable the report file entirely
# port = 5064
# workers = 2                            # tokio worker threads
# sip = "192.168.1.10"                   # -sip: EPICS_CAS_INTF_ADDR_LIST
# signore = "192.168.9.0"                # -signore: EPICS_CAS_IGNORE_ADDR_LIST
# cip = "10.0.0.1 10.0.0.2"              # -cip: EPICS_CA_ADDR_LIST (+AUTO=NO)
# cport = 5066                           # -cport: EPICS_CA_SERVER_PORT
# read_only = false
# no_cache = false                       # -no_cache: forward gets, lazy monitor
# mask = "va"                            # -mask: upstream monitor events (v a l p)
# archive = false                        # -archive: DBE_LOG monitors of their own
# stats_prefix = "gateway"               # bare namespace; ':' added at publish
# heartbeat_interval = 1
# cleanup_interval = 10
# stats_interval = 10
# connect_timeout = 1                    # upstream connect timeout (s)
# inactive_timeout = 7200                # idle PV -> inactive (s)
# dead_timeout = 120                     # disconnected PV -> dead (s)
# disconnect_timeout = 7200              # active PV disconnect grace (s)
# reconnect_inhibit = 300                # post-beacon reconnect inhibit (s)

[pva]
# enabled = true                        # set false to disable the PVA gateway
# bind = "0.0.0.0"
# workers = 2                           # tokio worker threads
# tcp_port = 5075
# udp_port = 5076
# connect_timeout_secs = 5
# cleanup_interval_secs = 30
# control_prefix = "gw"
# prefetch = ["UPS:VOLTAGE", "UPS:CURRENT"]
# pvlist = "/etc/gw/pva.pvlist"
# access = "/etc/gw/pva.acf"
# putlog = "/var/log/pva-gateway-puts.log"  # must differ from [ca] putlog
"#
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
        .with_writer(epics_base_rs::runtime::log::queued_stdout)
        .with_env_filter(tracing_subscriber::EnvFilter::new(filter))
        .try_init();
}

#[cfg(tokio_backend)]
async fn run_ca_gateway(args: &Args, stop: Stop) -> Result<(), String> {
    let config = GatewayConfig {
        pvlist_path: args.ca_pvlist.clone(),
        pvlist_content: None,
        access_path: args.ca_access.clone(),
        putlog_path: args.ca_putlog.clone(),
        putlog_scope: if args.ca_putlog_all {
            PutLogScope::AllWrites
        } else {
            PutLogScope::TrapWrite
        },
        command_path: args.ca_command.clone(),
        report_path: GatewayConfig::resolve_report_path(args.ca_report.clone(), args.ca_no_report),
        preload_path: args.ca_preload.clone(),
        server_port: args.ca_port,
        timeouts: epics_bridge_rs::ca_gateway::CacheTimeouts {
            connect_timeout: Duration::from_secs(args.ca_connect_timeout),
            inactive_timeout: Duration::from_secs(args.ca_inactive_timeout),
            dead_timeout: Duration::from_secs(args.ca_dead_timeout),
            disconnect_timeout: Duration::from_secs(args.ca_disconnect_timeout),
        },
        reconnect_inhibit: Duration::from_secs(args.ca_reconnect_inhibit),
        stats_prefix: args
            .ca_stats_prefix
            .clone()
            .unwrap_or_else(epics_bridge_rs::ca_gateway::default_stats_prefix),
        cleanup_interval: Period::from_secs(args.ca_cleanup_interval),
        stats_interval: Period::from_secs(args.ca_stats_interval),
        heartbeat_interval: NonZeroU64::new(args.ca_heartbeat_interval).map(Period::from_secs),
        read_only: args.ca_read_only,
        // C `cacheMode` / `-no_cache`: NoCache forwards every get to the
        // IOC and lazily creates the upstream monitor only while a
        // downstream client is monitoring; default Cached keeps a
        // persistent upstream monitor and serves gets from the cache.
        cache_mode: if args.ca_no_cache {
            epics_bridge_rs::ca_gateway::CacheMode::NoCache
        } else {
            epics_bridge_rs::ca_gateway::CacheMode::Cached
        },
        // C `-mask` resolution (gateway.cc:736-766 / :1146): absent or
        // unrecognised spec keeps DBE_VALUE|DBE_ALARM, never the
        // DBE_LOG-bearing CaChannel subscribe() default.
        event_mask: epics_bridge_rs::ca_gateway::resolve_event_mask(args.ca_mask.as_deref()),
        archive: args.ca_archive,
        #[cfg(feature = "ca-gateway-tls")]
        tls: None,
        // B10: the dual-gateway binary does not yet expose upstream
        // TLS flags; upstream TLS falls back to the `EPICS_CA_TLS_*`
        // environment variables honoured by `CaClient::new`.
        #[cfg(feature = "ca-gateway-tls")]
        upstream_tls: None,
        #[cfg(feature = "ca-gateway-tls")]
        upstream_tls_server_name: None,
    };
    tracing::info!("dual-gateway-rs: building CA gateway");
    let server = tokio::select! {
        built = GatewayServer::build(config) => {
            built.map_err(|e| format!("CA build failed: {e}"))?
        }
        () = stop.clone().requested() => return Ok(()),
    };
    let shutdown = server.shutdown_handle();
    stop.may_wait(server.shutdown_bound());
    let run = server.run_to_end();
    tokio::pin!(run);
    let ended_first = tokio::select! {
        r = &mut run => Some(r),
        () = stop.requested() => None,
    };
    let result = match ended_first {
        Some(r) => r,
        None => {
            shutdown.request();
            run.await
        }
    };
    result
        .map(|_| ())
        .map_err(|e| format!("CA runtime error: {e}"))
}

#[cfg(tokio_backend)]
async fn run_pva_gateway(args: &Args) -> Result<(), String> {
    // Precedence is flag > TOML > EPICS env > compiled default. The TOML
    // layer has already been merged into `args` (`merge_config`), so a
    // still-`None` field means neither source spoke and the environment
    // decides.
    //
    // PR #205 IPv6 Stage 1: PvaServerConfig::bind_ip is `IpAddr`.
    let server_config = PvaServerConfig {
        tcp_port: args
            .pva_tcp_port
            .unwrap_or_else(epics_pva_rs::config::env::pvas_server_port),
        udp_port: args
            .pva_udp_port
            .unwrap_or_else(epics_pva_rs::config::env::server_broadcast_port),
        bind_ip: args.pva_bind,
        ..PvaServerConfig::default()
    }
    .with_tls_env()
    .map_err(|e| format!("PVA server: {e}"))?;
    let base = PvaGatewayConfig::default().with_env();
    let control_prefix = match args.pva_control_prefix.as_deref() {
        // An explicit empty string is the operator disabling the feature.
        Some(s) if s.trim().is_empty() => None,
        Some(s) => Some(s.to_string()),
        None => base.control_prefix.clone(),
    };
    let policy = GatewayPolicy::load(PolicyFiles {
        access: args.pva_access.clone(),
        pvlist: args.pva_pvlist.clone(),
    })
    .await
    .map_err(|e| format!("PVA policy: {e}"))?;
    let cfg = PvaGatewayConfig {
        upstream_client: None,
        server_config,
        cleanup_interval: args
            .pva_cleanup_interval_secs
            .map(Period::from_secs)
            .unwrap_or(base.cleanup_interval),
        connect_timeout: args
            .pva_connect_timeout_secs
            .map(Duration::from_secs)
            .unwrap_or(base.connect_timeout),
        control_prefix,
        policy,
        putlog: args.pva_putlog.clone().map(|p| Arc::new(PutLog::new(p))),
        ..base
    };
    tracing::info!("dual-gateway-rs: starting PVA gateway");
    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("run_pva_gateway is awaited on the PVA half's runtime");
    let gateway = PvaGateway::start(&reactor, cfg).map_err(|e| format!("PVA start failed: {e}"))?;
    if !args.pva_prefetch.is_empty() {
        let names: Vec<&str> = args.pva_prefetch.iter().map(String::as_str).collect();
        tracing::info!(count = names.len(), "pva-gateway: pre-warming cache");
        gateway.prefetch(&names).await;
    }
    let report = gateway.report();
    tracing::info!(
        tcp = report.tcp_port,
        udp = report.udp_port,
        "dual-gateway-rs: PVA listener up"
    );
    gateway
        .run()
        .await
        .map_err(|e| format!("PVA runtime error: {e}"))
}

/// Merge a TOML `ConfigFile` into the CLI [`Args`]. A TOML value fills a
/// field only when the operator did NOT pass that flag on the command
/// line; an explicit CLI flag always wins.
///
/// Which fields came from the command line is read from clap via
/// [`ArgMatches::value_source`], not by comparing each field against its
/// hardcoded default literal. The literal comparison silently stopped
/// honouring the TOML the moment a default changed, and could not tell
/// "operator typed the default value" from "operator typed nothing" —
/// `value_source` distinguishes them by construction.
fn merge_config(args: &mut Args, cfg: &ConfigFile, matches: &ArgMatches) {
    // True when flag `id` was supplied on the command line (its value did
    // not come from clap's default), so the CLI must override the TOML.
    let cli_set = |id: &str| {
        !matches!(
            matches.value_source(id),
            None | Some(ValueSource::DefaultValue)
        )
    };

    // ── CA section ────────────────────────────────────────────────
    // `enabled = false` disables the CA side. `--no-ca` already set the
    // flag and TOML never clears it, so an explicit CLI still wins.
    if cfg.ca.enabled == Some(false) {
        args.no_ca = true;
    }
    if !cli_set("ca_pvlist") {
        if let Some(v) = &cfg.ca.pvlist {
            args.ca_pvlist = Some(v.clone());
        }
    }
    if !cli_set("ca_access") {
        if let Some(v) = &cfg.ca.access {
            args.ca_access = Some(v.clone());
        }
    }
    if !cli_set("ca_putlog") {
        if let Some(v) = &cfg.ca.putlog {
            args.ca_putlog = Some(v.clone());
        }
    }
    if !cli_set("ca_putlog_all") {
        if let Some(v) = cfg.ca.putlog_all {
            args.ca_putlog_all = v;
        }
    }
    if !cli_set("ca_preload") {
        if let Some(v) = &cfg.ca.preload {
            args.ca_preload = Some(v.clone());
        }
    }
    if !cli_set("ca_command") {
        if let Some(v) = &cfg.ca.command {
            args.ca_command = Some(v.clone());
        }
    }
    if !cli_set("ca_report") {
        if let Some(v) = &cfg.ca.report {
            args.ca_report = Some(v.clone());
        }
    }
    // `--ca-report` asks for the file `no_report` turns off.
    if !cli_set("ca_no_report") && !cli_set("ca_report") {
        if let Some(v) = cfg.ca.no_report {
            args.ca_no_report = v;
        }
    }
    if !cli_set("ca_port") {
        if let Some(v) = cfg.ca.port {
            args.ca_port = Some(v);
        }
    }
    if !cli_set("ca_workers") {
        if let Some(v) = cfg.ca.workers {
            args.ca_workers = Some(v);
        }
    }
    if !cli_set("ca_sip") {
        if let Some(v) = &cfg.ca.sip {
            args.ca_sip = Some(v.clone());
        }
    }
    if !cli_set("ca_signore") {
        if let Some(v) = &cfg.ca.signore {
            args.ca_signore = Some(v.clone());
        }
    }
    if !cli_set("ca_cip") {
        if let Some(v) = &cfg.ca.cip {
            args.ca_cip = Some(v.clone());
        }
    }
    if !cli_set("ca_cport") {
        if let Some(v) = cfg.ca.cport {
            args.ca_cport = Some(v);
        }
    }
    if !cli_set("ca_read_only") {
        if let Some(v) = cfg.ca.read_only {
            args.ca_read_only = v;
        }
    }
    if !cli_set("ca_no_cache") {
        if let Some(v) = cfg.ca.no_cache {
            args.ca_no_cache = v;
        }
    }
    if !cli_set("ca_mask") {
        if let Some(v) = &cfg.ca.mask {
            args.ca_mask = Some(v.clone());
        }
    }
    if !cli_set("ca_archive") {
        if let Some(v) = cfg.ca.archive {
            args.ca_archive = v;
        }
    }
    if !cli_set("ca_stats_prefix") {
        if let Some(v) = &cfg.ca.stats_prefix {
            args.ca_stats_prefix = Some(v.clone());
        }
    }
    if !cli_set("ca_heartbeat_interval") {
        if let Some(v) = cfg.ca.heartbeat_interval {
            args.ca_heartbeat_interval = v;
        }
    }
    if !cli_set("ca_cleanup_interval") {
        if let Some(v) = cfg.ca.cleanup_interval {
            args.ca_cleanup_interval = v;
        }
    }
    if !cli_set("ca_stats_interval") {
        if let Some(v) = cfg.ca.stats_interval {
            args.ca_stats_interval = v;
        }
    }
    if !cli_set("ca_connect_timeout") {
        if let Some(v) = cfg.ca.connect_timeout {
            args.ca_connect_timeout = v;
        }
    }
    if !cli_set("ca_inactive_timeout") {
        if let Some(v) = cfg.ca.inactive_timeout {
            args.ca_inactive_timeout = v;
        }
    }
    if !cli_set("ca_dead_timeout") {
        if let Some(v) = cfg.ca.dead_timeout {
            args.ca_dead_timeout = v;
        }
    }
    if !cli_set("ca_disconnect_timeout") {
        if let Some(v) = cfg.ca.disconnect_timeout {
            args.ca_disconnect_timeout = v;
        }
    }
    if !cli_set("ca_reconnect_inhibit") {
        if let Some(v) = cfg.ca.reconnect_inhibit {
            args.ca_reconnect_inhibit = v;
        }
    }

    // ── PVA section ───────────────────────────────────────────────
    if cfg.pva.enabled == Some(false) {
        args.no_pva = true;
    }
    if !cli_set("pva_bind") {
        if let Some(v) = cfg.pva.bind {
            args.pva_bind = v;
        }
    }
    if !cli_set("pva_workers") {
        if let Some(v) = cfg.pva.workers {
            args.pva_workers = Some(v);
        }
    }
    if !cli_set("pva_tcp_port") {
        if let Some(v) = cfg.pva.tcp_port {
            args.pva_tcp_port = Some(v);
        }
    }
    if !cli_set("pva_udp_port") {
        if let Some(v) = cfg.pva.udp_port {
            args.pva_udp_port = Some(v);
        }
    }
    if !cli_set("pva_connect_timeout_secs") {
        if let Some(v) = cfg.pva.connect_timeout_secs {
            args.pva_connect_timeout_secs = Some(v);
        }
    }
    if !cli_set("pva_cleanup_interval_secs") {
        if let Some(v) = cfg.pva.cleanup_interval_secs {
            args.pva_cleanup_interval_secs = Some(v);
        }
    }
    if !cli_set("pva_control_prefix") {
        if let Some(s) = &cfg.pva.control_prefix {
            args.pva_control_prefix = Some(s.clone());
        }
    }
    if !cli_set("pva_prefetch") {
        if let Some(v) = &cfg.pva.prefetch {
            args.pva_prefetch = v.clone();
        }
    }
    if !cli_set("pva_pvlist") {
        if let Some(v) = &cfg.pva.pvlist {
            args.pva_pvlist = Some(v.clone());
        }
    }
    if !cli_set("pva_access") {
        if let Some(v) = &cfg.pva.access {
            args.pva_access = Some(v.clone());
        }
    }
    if !cli_set("pva_putlog") {
        if let Some(v) = &cfg.pva.putlog {
            args.pva_putlog = Some(v.clone());
        }
    }
}

/// The CA and PVA put logs are written by separate writers, so one path
/// may not name both.
fn check_putlog_owners(args: &Args) -> Result<(), String> {
    match (&args.ca_putlog, &args.pva_putlog) {
        (Some(ca), Some(pva)) if ca == pva && !args.no_ca && !args.no_pva => Err(format!(
            "the CA and PVA put logs both name '{}'; give each its own file",
            ca.display()
        )),
        _ => Ok(()),
    }
}

#[cfg(tokio_backend)]
fn main() -> ExitCode {
    // Keep the raw `ArgMatches` so `merge_config` can ask clap which
    // flags the operator actually typed (vs. clap-supplied defaults),
    // then materialise the typed `Args` from the same matches.
    let matches = Args::command().get_matches();
    let mut args = match Args::from_arg_matches(&matches) {
        Ok(args) => args,
        Err(e) => e.exit(),
    };
    init_tracing(args.verbose);

    if args.print_default_config {
        print!("{}", default_config_toml());
        return ExitCode::SUCCESS;
    }

    if let Some(path) = args.config.clone() {
        match load_config(&path) {
            Ok(cfg) => merge_config(&mut args, &cfg, &matches),
            Err(e) => {
                epics_base_rs::stderr_println!("dual-gateway-rs: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    if args.no_ca && args.no_pva {
        epics_base_rs::stderr_println!(
            "dual-gateway-rs: --no-ca and --no-pva together leave nothing to run"
        );
        return ExitCode::FAILURE;
    }
    if let Err(e) = check_putlog_owners(&args) {
        epics_base_rs::stderr_println!("dual-gateway-rs: {e}");
        return ExitCode::FAILURE;
    }
    let workers = epics_bridge_rs::runtime_workers::gateway_workers;
    let (ca_workers, pva_workers) = match (workers(args.ca_workers), workers(args.pva_workers)) {
        (Ok(ca), Ok(pva)) => (ca, pva),
        (Err(e), _) | (_, Err(e)) => {
            epics_base_rs::stderr_println!("dual-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };

    // Apply the CA gateway's split network routing (-sip/-signore/-cip/-cport)
    // by exporting the EPICS env vars C's `startEverything` sets
    // (gateway.cc:359-402) BEFORE the tokio runtime spawns worker threads, so
    // the downstream CaServer (EPICS_CAS_*) and upstream CaClient (EPICS_CA_*)
    // read them at construction. Only when the CA side is enabled; the PVA
    // side uses the EPICS_PVA_* namespace and is unaffected.
    if !args.no_ca {
        // C reads the *current* EPICS_CAS_AUTO_BEACON_ADDR_LIST via getenv
        // inside the -cip branch (gateway.cc:367-372) and rewrites a present
        // non-NO value to YES; mirror that read here and pass it in.
        let beacon_auto = epics_base_rs::runtime::env::get_lossy("EPICS_CAS_AUTO_BEACON_ADDR_LIST");
        let routing = epics_bridge_rs::ca_gateway::routing_env_pairs(
            args.ca_sip.as_deref(),
            args.ca_signore.as_deref(),
            args.ca_cip.as_deref(),
            args.ca_cport,
            beacon_auto.as_deref(),
        );
        // SAFETY: still single-threaded — `serve` builds the runtimes and
        // starts the half threads after this loop returns.
        unsafe {
            for (key, value) in &routing {
                std::env::set_var(key, value);
            }
        }
    }

    tracing::info!(
        ca_enabled = !args.no_ca,
        pva_enabled = !args.no_pva,
        ca_workers = ca_workers.get(),
        pva_workers = pva_workers.get(),
        "dual-gateway-rs: starting"
    );
    let args = Arc::new(args);
    let ca = (!args.no_ca).then(|| {
        let args = Arc::clone(&args);
        let body = half(move |stop| async move { run_ca_gateway(&args, stop).await });
        (ca_workers, body)
    });
    let pva = (!args.no_pva).then(|| {
        let args = Arc::clone(&args);
        let body = half(move |stop| async move {
            // `PvaServer::run`'s own SIGINT arm only returns Ok, so dropping
            // the gateway here is the shutdown the standalone bin gets.
            tokio::select! {
                r = run_pva_gateway(&args) => r,
                () = stop.requested() => Ok(()),
            }
        });
        (pva_workers, body)
    });
    let signal = async {
        let name = tokio::select! {
            _ = tokio::signal::ctrl_c() => "SIGINT",
            () = shutdown_signal::recv(ShutdownSignal::Terminate) => "SIGTERM",
        };
        tracing::info!("dual-gateway-rs: {name} received");
    };
    if serve(ca, pva, signal).is_err() {
        return ExitCode::FAILURE;
    }
    // SIGINT ends with 0, as p4p's gateway does.
    if shutdown_signal::received() == Some(ShutdownSignal::Terminate) {
        shutdown_signal::exit_if_received();
    }
    ExitCode::SUCCESS
}

/// The coordinator's request that a half stop, and how long that may take
/// it. Once raised it stays raised, so a half that first looks after the
/// request still sees it.
#[cfg(tokio_backend)]
#[derive(Clone)]
struct Stop {
    raised: tokio::sync::watch::Receiver<bool>,
    waits: Arc<std::sync::OnceLock<Duration>>,
}

#[cfg(tokio_backend)]
impl Stop {
    fn new(raised: tokio::sync::watch::Receiver<bool>) -> Self {
        Self {
            raised,
            waits: Arc::default(),
        }
    }

    async fn requested(mut self) {
        let _ = self.raised.wait_for(|stop| *stop).await;
    }

    /// Said by a half whose gateway, asked to stop, may wait `longest` for
    /// its peers.
    fn may_wait(&self, longest: Duration) {
        self.waits
            .set(longest)
            .expect("a half states its gateway's wait once");
    }

    /// How long after the request the half is given up as stuck.
    fn bound(&self) -> Duration {
        let waits = self.waits.get().copied().unwrap_or_default();
        TEARDOWN_BOUND.saturating_add(waits)
    }
}

#[cfg(tokio_backend)]
type HalfFuture = Pin<Box<dyn Future<Output = Result<(), String>>>>;

/// Builds a half's future on that half's own thread, so the future need not
/// be `Send`. The future must end on its own once [`Stop`] is requested.
#[cfg(tokio_backend)]
type HalfBody = Box<dyn FnOnce(Stop) -> HalfFuture + Send>;

#[cfg(tokio_backend)]
fn half<Fut>(body: impl FnOnce(Stop) -> Fut + Send + 'static) -> HalfBody
where
    Fut: Future<Output = Result<(), String>> + 'static,
{
    Box::new(move |stop| -> HalfFuture { Box::pin(body(stop)) })
}

/// Multi-thread flavor even at one worker, so `block_on_sync` works from
/// runtime tasks.
#[cfg(tokio_backend)]
fn half_runtime(workers: NonZeroUsize) -> std::io::Result<tokio::runtime::Runtime> {
    epics_base_rs::runtime::task::ioc_runtime_builder()
        .worker_threads(workers.get())
        .build()
}

/// How long a half may take to end besides what it states with
/// [`Stop::may_wait`].
#[cfg(tokio_backend)]
const TEARDOWN_BOUND: Duration = Duration::from_secs(10);

/// How a half's thread ended: its result, or the panic it raised.
#[cfg(tokio_backend)]
type HalfEnd = std::thread::Result<Result<(), String>>;

/// Runs `body` to completion on its own thread and reports how it ended only
/// after the runtime, and every task on it, has been dropped. `alive` drops
/// once the thread is done.
#[cfg(tokio_backend)]
fn spawn_half(
    name: &'static str,
    runtime: tokio::runtime::Runtime,
    body: HalfBody,
    stop: Stop,
    alive: std::sync::mpsc::Sender<Infallible>,
    ended: tokio::sync::mpsc::UnboundedSender<(&'static str, HalfEnd)>,
) -> std::io::Result<()> {
    std::thread::Builder::new()
        .name(format!("{}-gateway", name.to_ascii_lowercase()))
        .spawn(move || {
            let _alive = alive;
            let end = epics_base_rs::runtime::background::facility::contain(
                std::panic::AssertUnwindSafe(|| runtime.block_on(body(stop))),
            );
            drop(runtime);
            let _ = ended.send((name, end));
        })
        .map(drop)
}

#[cfg(tokio_backend)]
#[derive(Default)]
struct Verdict {
    failed: Option<String>,
    panicked: Option<Box<dyn std::any::Any + Send>>,
}

#[cfg(tokio_backend)]
impl Verdict {
    fn record(&mut self, name: &str, end: HalfEnd) {
        match end {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                tracing::error!(error = %e, "dual-gateway-rs: {name} gateway failed");
                self.failed.get_or_insert(e);
            }
            Err(panic) => {
                self.panicked.get_or_insert(panic);
            }
        }
    }

    fn into_result(self) -> Result<(), String> {
        if let Some(panic) = self.panicked {
            epics_base_rs::runtime::background::facility::resume(panic);
        }
        self.failed.map_or(Ok(()), Err)
    }
}

/// Runs each enabled half on its own thread and runtime until `signal` or
/// the first half ends, then asks every half to stop and waits for each, up
/// to its [`Stop::bound`]. The result is every half's: any failure fails it,
/// and a half's panic is resumed here.
///
/// The end of the CA server's drain, and a signal during the stop, end the
/// process from elsewhere: the exit callback registered here stops the PVA
/// half first.
#[cfg(tokio_backend)]
fn serve(
    ca: Option<(NonZeroUsize, HalfBody)>,
    pva: Option<(NonZeroUsize, HalfBody)>,
    signal: impl Future<Output = ()>,
) -> Result<(), String> {
    let setup_failed = |e: String| {
        epics_base_rs::stderr_println!("dual-gateway-rs: {e}");
        e
    };
    let runtimes = || {
        let coordinator = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        let ca = ca
            .map(|(n, b)| half_runtime(n).map(|rt| (rt, b)))
            .transpose()?;
        let pva = pva
            .map(|(n, b)| half_runtime(n).map(|rt| (rt, b)))
            .transpose()?;
        std::io::Result::Ok((coordinator, ca, pva))
    };
    let (coordinator, ca, pva) =
        runtimes().map_err(|e| setup_failed(format!("failed to build tokio runtime: {e}")))?;

    let (stop_tx, raised) = tokio::sync::watch::channel(false);
    let (ended_tx, mut ended) = tokio::sync::mpsc::unbounded_channel();
    let mut verdict = Verdict::default();
    let mut running = Vec::new();
    for (name, side) in [("CA", ca), ("PVA", pva)] {
        let Some((runtime, body)) = side else {
            continue;
        };
        if verdict.failed.is_some() {
            break;
        }
        let stop = Stop::new(raised.clone());
        let (alive, gone) = std::sync::mpsc::channel();
        if name == "PVA" {
            // Before the thread, or an exit just after its start ends the
            // process under it.
            let (stop_tx, stop) = (stop_tx.clone(), stop.clone());
            epics_base_rs::runtime::exit::at_exit("dual-gateway PVA half", move || {
                stop_tx.send_replace(true);
                let _ = gone.recv_timeout(stop.bound());
            });
        }
        match spawn_half(name, runtime, body, stop.clone(), alive, ended_tx.clone()) {
            Ok(()) => running.push((name, stop)),
            Err(e) => {
                let e = setup_failed(format!("failed to start the {name} thread: {e}"));
                verdict.failed = Some(e);
            }
        }
    }
    drop(ended_tx);

    coordinator.block_on(async {
        if verdict.failed.is_none() {
            tokio::select! {
                biased;
                () = signal => {}
                () = Stop::new(raised).requested() => {}
                first = ended.recv() => {
                    if let Some((name, end)) = first {
                        running.retain(|(n, _)| *n != name);
                        if matches!(end, Ok(Ok(()))) {
                            let other = if name == "CA" { "PVA" } else { "CA" };
                            tracing::warn!(
                                "dual-gateway-rs: {name} gateway exited; tearing down {other}"
                            );
                        }
                        verdict.record(name, end);
                    }
                }
            }
        }
        stop_tx.send_replace(true);
        let asked = std::time::Instant::now();
        // Read anew each time: a half may state its wait after the request.
        while let Some(bound) = running.iter().map(|(_, stop)| stop.bound()).max() {
            let left = bound.saturating_sub(asked.elapsed());
            match tokio::time::timeout(left, ended.recv()).await {
                Ok(Some((name, end))) => {
                    running.retain(|(n, _)| *n != name);
                    verdict.record(name, end);
                }
                Err(_) if !left.is_zero() => {}
                Ok(None) | Err(_) => break,
            }
        }
        for (name, stop) in running {
            let e = format!("{name} gateway did not stop within {:?}", stop.bound());
            tracing::error!("dual-gateway-rs: {e}");
            verdict.failed.get_or_insert(e);
        }
    });
    verdict.into_result()
}

/// The `exec_backend` arm. Both gateways are clients *and* servers through the
/// reactor-bound front-ends, so on the reactor-free backend neither half
/// exists. Nothing replaces it: an RTEMS image runs an IOC, not a gateway.
#[cfg(exec_backend)]
fn main() -> ExitCode {
    epics_base_rs::runtime::task::refuse_backend(
        "dual-gateway-rs: this build selects the reactor-free execution \
         backend (EPICS_RS_BUILD_EXEC_BACKEND=thread), and the CA and PVA gateway halves both \
         need a tokio reactor. Rebuild without that feature to run the gateway.",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args_and_matches(argv: &[&str]) -> (Args, ArgMatches) {
        let matches = Args::command()
            .try_get_matches_from(argv)
            .expect("args parse");
        let args = Args::from_arg_matches(&matches).expect("args from matches");
        (args, matches)
    }

    fn cfg(toml_src: &str) -> ConfigFile {
        toml::from_str(toml_src).expect("toml parse")
    }

    #[test]
    fn toml_fills_fields_the_cli_omitted() {
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        let c =
            cfg("[ca]\ndead_timeout = 45\npvlist = \"/etc/gw.pvlist\"\n[pva]\ntcp_port = 6000\n");
        merge_config(&mut args, &c, &matches);
        assert_eq!(args.ca_dead_timeout, 45);
        assert_eq!(
            args.ca_pvlist.as_deref(),
            Some(std::path::Path::new("/etc/gw.pvlist"))
        );
        assert_eq!(args.pva_tcp_port, Some(6000));
    }

    /// The command line decides whether there is a report file whenever it
    /// names or refuses one; only then does the TOML.
    #[cfg(tokio_backend)]
    #[test]
    fn a_report_flag_wins_over_the_toml_report_keys() {
        for (flags, toml_src, want) in [
            (
                &["--ca-report", "cli.txt"][..],
                "no_report = true",
                Some("cli.txt"),
            ),
            (
                &["--ca-report", "cli.txt"],
                "report = \"toml.txt\"",
                Some("cli.txt"),
            ),
            (&["--ca-no-report"], "report = \"toml.txt\"", None),
            (&[], "report = \"toml.txt\"", Some("toml.txt")),
            (&[], "no_report = true", None),
        ] {
            let (mut args, matches) = args_and_matches(&[&["dual-gateway-rs"], flags].concat());
            merge_config(&mut args, &cfg(&format!("[ca]\n{toml_src}\n")), &matches);
            assert_eq!(
                GatewayConfig::resolve_report_path(args.ca_report, args.ca_no_report),
                want.map(PathBuf::from),
                "{flags:?} with {toml_src}"
            );
        }
    }

    /// A key or value the gateway cannot take fails the load, and the error
    /// names it.
    #[test]
    fn a_config_the_gateway_cannot_take_is_refused_by_name() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.toml");
        for (toml_src, named) in [
            ("[pva]\nbind = \"127.0.0.l\"\n", "bind"),
            ("[pva]\nbnid = \"127.0.0.1\"\n", "bnid"),
            ("[ca]\nreadonly = true\n", "readonly"),
            ("[pvs]\nbind = \"127.0.0.1\"\n", "pvs"),
            ("[ca]\nworkers = 0\n", "workers"),
        ] {
            std::fs::write(&path, toml_src).unwrap();
            let e = load_config(&path).expect_err(toml_src);
            assert!(e.contains(named), "{toml_src}: {e}");
        }
    }

    /// Every `--ca-*` and `--pva-*` flag has its TOML key, and the printed
    /// template lists it: the template uncommented loads.
    #[test]
    fn the_template_names_every_gateway_flag() {
        let template: String = default_config_toml()
            .lines()
            .map(|line| match line.strip_prefix("# ") {
                Some(rest)
                    if rest
                        .split_once(" = ")
                        .is_some_and(|(key, _)| !key.contains(' ')) =>
                {
                    format!("{rest}\n")
                }
                _ => format!("{line}\n"),
            })
            .collect();
        toml::from_str::<ConfigFile>(&template).expect("the uncommented template loads");
        let keys: toml::Table = toml::from_str(&template).unwrap();
        for arg in Args::command().get_arguments() {
            let id = arg.get_id().as_str();
            let Some((section, key)) = id.split_once('_') else {
                continue;
            };
            if section != "ca" && section != "pva" {
                continue;
            }
            assert!(keys[section].get(key).is_some(), "[{section}] {key}");
        }
    }

    #[test]
    fn the_worker_mask_and_archive_keys_merge_under_the_flags() {
        let toml_src = "[ca]\nworkers = 3\nmask = \"val\"\narchive = true\n[pva]\nworkers = 4\nbind = \"127.0.0.1\"\n";
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        merge_config(&mut args, &cfg(toml_src), &matches);
        assert_eq!(args.ca_workers, NonZeroUsize::new(3));
        assert_eq!(args.ca_mask.as_deref(), Some("val"));
        assert!(args.ca_archive);
        assert_eq!(args.pva_workers, NonZeroUsize::new(4));
        assert_eq!(args.pva_bind, IpAddr::from([127, 0, 0, 1]));

        let (mut args, matches) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-workers=1",
            "--ca-mask=v",
            "--pva-workers=1",
            "--pva-bind=127.0.0.2",
        ]);
        merge_config(&mut args, &cfg(toml_src), &matches);
        assert_eq!(args.ca_workers, NonZeroUsize::new(1));
        assert_eq!(args.ca_mask.as_deref(), Some("v"));
        assert_eq!(args.pva_workers, NonZeroUsize::new(1));
        assert_eq!(args.pva_bind, IpAddr::from([127, 0, 0, 2]));
    }

    #[test]
    fn explicit_cli_flag_beats_toml() {
        let (mut args, matches) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-dead-timeout",
            "999",
            "--pva-tcp-port",
            "7000",
        ]);
        let c = cfg("[ca]\ndead_timeout = 45\n[pva]\ntcp_port = 6000\n");
        merge_config(&mut args, &c, &matches);
        assert_eq!(args.ca_dead_timeout, 999);
        assert_eq!(args.pva_tcp_port, Some(7000));
    }

    #[test]
    fn cli_typing_the_default_value_still_blocks_toml() {
        // The exact case the old default-literal comparison got wrong:
        // typing the clap default (`120`) explicitly must still count as
        // an operator choice and block the TOML override.
        let (mut args, matches) =
            args_and_matches(&["dual-gateway-rs", "--ca-dead-timeout", "120"]);
        let c = cfg("[ca]\ndead_timeout = 45\n");
        merge_config(&mut args, &c, &matches);
        assert_eq!(args.ca_dead_timeout, 120);
    }

    #[test]
    fn defaults_survive_when_neither_source_sets() {
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        merge_config(&mut args, &cfg(""), &matches);
        assert_eq!(args.ca_dead_timeout, 120);
    }

    /// A port neither the CLI nor the TOML set must stay `None` all the
    /// way through `merge_config`, so the EPICS environment — not a clap
    /// literal — decides the bind port. Asserting a concrete 5064/5075
    /// here is exactly what pinned R19-22: the literal shadowed
    /// `EPICS_CAS_SERVER_PORT` / `EPICS_PVAS_SERVER_PORT`.
    #[test]
    fn unset_ports_stay_none_for_the_environment_to_resolve() {
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        merge_config(&mut args, &cfg(""), &matches);
        assert_eq!(args.ca_port, None);
        assert_eq!(args.pva_tcp_port, None);
        assert_eq!(args.pva_udp_port, None);
        assert_eq!(args.pva_connect_timeout_secs, None);
        assert_eq!(args.pva_cleanup_interval_secs, None);
    }

    /// The PVA policy keys stay unset without flag or TOML (no policy, as
    /// before the keys), and a flag outranks the TOML key.
    #[test]
    fn the_pva_policy_keys_merge_from_toml_under_the_flags() {
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        merge_config(&mut args, &cfg(""), &matches);
        assert_eq!(
            (&args.pva_pvlist, &args.pva_access, &args.pva_putlog),
            (&None, &None, &None)
        );

        let (mut args, matches) =
            args_and_matches(&["dual-gateway-rs", "--pva-access", "/cli.acf"]);
        merge_config(
            &mut args,
            &cfg("[pva]\npvlist = \"/gw.pvlist\"\naccess = \"/toml.acf\"\nputlog = \"/pva.log\"\n"),
            &matches,
        );
        assert_eq!(args.pva_pvlist, Some(PathBuf::from("/gw.pvlist")));
        assert_eq!(args.pva_access, Some(PathBuf::from("/cli.acf")));
        assert_eq!(args.pva_putlog, Some(PathBuf::from("/pva.log")));
    }

    /// One put log path may not be given to both gateways while both run.
    #[test]
    fn one_putlog_path_for_both_gateways_is_refused() {
        let run = |argv: &[&str]| check_putlog_owners(&args_and_matches(argv).0);
        let both = [
            "dual-gateway-rs",
            "--ca-putlog",
            "/p.log",
            "--pva-putlog",
            "/p.log",
        ];
        assert!(run(&both).is_err());
        assert!(
            run(&[
                "dual-gateway-rs",
                "--ca-putlog",
                "/p.log",
                "--pva-putlog",
                "/q.log"
            ])
            .is_ok()
        );
        assert!(run(&[&both[..], &["--no-ca"]].concat()).is_ok());
    }

    /// The CA cleanup/stats and PVA cleanup periods feed
    /// `runtime::task::interval`, which panics on zero: 0 is a usage error
    /// on the command line and a parse error in the TOML; 1 is the floor.
    #[test]
    fn a_zero_period_is_refused_on_the_cli_and_in_toml() {
        for flag in [
            "--ca-cleanup-interval",
            "--ca-stats-interval",
            "--pva-cleanup-interval-secs",
        ] {
            let e = Args::command()
                .try_get_matches_from(["dual-gateway-rs", flag, "0"])
                .expect_err(flag);
            assert_eq!(e.kind(), clap::error::ErrorKind::ValueValidation, "{flag}");
            assert_eq!(e.exit_code(), 2, "{flag}");
        }
        for src in [
            "[ca]\ncleanup_interval = 0\n",
            "[ca]\nstats_interval = 0\n",
            "[pva]\ncleanup_interval_secs = 0\n",
        ] {
            assert!(toml::from_str::<ConfigFile>(src).is_err(), "{src}");
        }

        let (args, _) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-cleanup-interval",
            "1",
            "--ca-stats-interval",
            "1",
            "--pva-cleanup-interval-secs",
            "1",
        ]);
        assert_eq!(u64::from(args.ca_cleanup_interval), 1);
        assert_eq!(u64::from(args.ca_stats_interval), 1);
        assert_eq!(args.pva_cleanup_interval_secs.map(u64::from), Some(1));
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        let c = cfg(
            "[ca]\ncleanup_interval = 1\nstats_interval = 1\n[pva]\ncleanup_interval_secs = 1\n",
        );
        merge_config(&mut args, &c, &matches);
        assert_eq!(u64::from(args.ca_cleanup_interval), 1);
        assert_eq!(u64::from(args.ca_stats_interval), 1);
        assert_eq!(args.pva_cleanup_interval_secs.map(u64::from), Some(1));
    }

    #[test]
    fn toml_enabled_false_disables_that_side_only() {
        let (mut args, matches) = args_and_matches(&["dual-gateway-rs"]);
        merge_config(&mut args, &cfg("[pva]\nenabled = false\n"), &matches);
        assert!(args.no_pva);
        assert!(!args.no_ca);
    }

    #[cfg(tokio_backend)]
    use fact_budget::FACT_BUDGET;
    #[cfg(tokio_backend)]
    use std::sync::mpsc;
    #[cfg(tokio_backend)]
    use tokio::sync::oneshot;

    #[cfg(tokio_backend)]
    struct Torn(mpsc::Sender<()>);

    #[cfg(tokio_backend)]
    impl Drop for Torn {
        fn drop(&mut self) {
            let _ = self.0.send(());
        }
    }

    /// A half that runs until asked to stop. `started` fires once it holds a
    /// task on its runtime; `torn` fires when that runtime drops the task,
    /// which the half's future ending alone does not do.
    #[cfg(tokio_backend)]
    fn running_half() -> (HalfBody, mpsc::Receiver<()>, mpsc::Receiver<()>) {
        let (started_tx, started) = mpsc::channel();
        let (torn_tx, torn) = mpsc::channel();
        let body = half(move |stop| async move {
            let torn = Torn(torn_tx);
            tokio::spawn(async move {
                let _torn = torn;
                std::future::pending::<()>().await
            });
            let _ = started_tx.send(());
            stop.requested().await;
            Ok(())
        });
        (body, started, torn)
    }

    #[cfg(tokio_backend)]
    fn ending_half(result: Result<(), String>) -> (HalfBody, oneshot::Sender<()>) {
        let (go, gone) = oneshot::channel();
        let body = half(move |_stop| async move {
            let _ = gone.await;
            result
        });
        (body, go)
    }

    #[cfg(tokio_backend)]
    fn panicking_half() -> (HalfBody, oneshot::Sender<()>) {
        let (go, gone) = oneshot::channel::<()>();
        let body = half(move |_stop| async move {
            let _ = gone.await;
            panic!("the CA half panicked")
        });
        (body, go)
    }

    #[cfg(tokio_backend)]
    fn serve_on_thread(
        ca: Option<HalfBody>,
        pva: Option<HalfBody>,
        ctrl_c: impl Future<Output = ()> + Send + 'static,
    ) -> mpsc::Receiver<std::thread::Result<Result<(), String>>> {
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let one = |b| (NonZeroUsize::MIN, b);
            let served = epics_base_rs::runtime::background::facility::contain(
                std::panic::AssertUnwindSafe(|| serve(ca.map(one), pva.map(one), ctrl_c)),
            );
            let _ = tx.send(served);
        });
        rx
    }

    /// Ends one half once the other is running; returns what `serve` gave
    /// back after checking the running half's runtime was already dropped.
    #[cfg(tokio_backend)]
    fn end_one_half(
        ca_ends: bool,
        (ender, go): (HalfBody, oneshot::Sender<()>),
    ) -> std::thread::Result<Result<(), String>> {
        let (survivor, started, torn) = running_half();
        let (ca, pva) = if ca_ends {
            (ender, survivor)
        } else {
            (survivor, ender)
        };
        let served = serve_on_thread(Some(ca), Some(pva), std::future::pending());
        started
            .recv_timeout(FACT_BUDGET)
            .expect("the surviving half starts");
        go.send(()).expect("the ending half waits for go");
        let result = served
            .recv_timeout(FACT_BUDGET)
            .expect("serve returns once one half ends");
        torn.try_recv()
            .expect("the surviving half's runtime is dropped before serve returns");
        result
    }

    #[cfg(tokio_backend)]
    #[test]
    fn the_first_half_to_end_tears_down_the_other() {
        assert_eq!(end_one_half(true, ending_half(Ok(()))).unwrap(), Ok(()));
        let failed = Err("PVA runtime error: down".to_owned());
        assert_eq!(
            end_one_half(false, ending_half(failed.clone())).unwrap(),
            failed
        );
        let panic = end_one_half(true, panicking_half()).expect_err("serve resumes the panic");
        assert_eq!(panic.downcast_ref::<&str>(), Some(&"the CA half panicked"));
    }

    #[cfg(tokio_backend)]
    #[test]
    fn ctrl_c_stops_every_running_half() {
        for pva_enabled in [true, false] {
            let (ca, ca_started, ca_torn) = running_half();
            let (pva, pva_started, pva_torn) = running_half();
            let (ctrl_c, pressed) = oneshot::channel::<()>();
            let served = serve_on_thread(Some(ca), pva_enabled.then_some(pva), async move {
                let _ = pressed.await;
            });
            ca_started.recv_timeout(FACT_BUDGET).expect("CA starts");
            if pva_enabled {
                pva_started.recv_timeout(FACT_BUDGET).expect("PVA starts");
            }
            ctrl_c.send(()).expect("serve waits on Ctrl-C");
            let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
            assert_eq!(result.unwrap(), Ok(()));
            ca_torn.try_recv().expect("the CA runtime is dropped");
            if pva_enabled {
                pva_torn.try_recv().expect("the PVA runtime is dropped");
            }
        }
    }

    /// The CA server runs the exit callbacks from its own runtime, so they
    /// stop the PVA half and return while the CA half still runs.
    #[cfg(tokio_backend)]
    #[test]
    fn the_exit_callbacks_stop_the_pva_half() {
        if own_process::rerun_on_loopback() {
            return;
        }
        let (ca, go) = ending_half(Ok(()));
        let (pva, started, torn) = running_half();
        let served = serve_on_thread(Some(ca), Some(pva), std::future::pending());
        started.recv_timeout(FACT_BUDGET).expect("PVA starts");
        epics_base_rs::runtime::exit::call_at_exits();
        torn.try_recv()
            .expect("the PVA runtime is dropped before the callbacks return");
        go.send(()).expect("the CA half still runs");
        let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
        assert_eq!(result.unwrap(), Ok(()));
    }

    /// The real CA half, asked to stop the moment it starts: its `run` must
    /// reach its own teardown and return, which a half dropped on Ctrl-C
    /// never does.
    #[cfg(tokio_backend)]
    #[test]
    fn ctrl_c_lets_the_ca_gateway_finish_its_shutdown() {
        let (args, _) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-port",
            "0",
            "--ca-no-report",
            "--ca-stats-prefix",
            "",
        ]);
        let (finished_tx, finished) = mpsc::channel::<()>();
        let ca = half(move |stop| async move {
            let r = run_ca_gateway(&args, stop).await;
            let _ = finished_tx.send(());
            r
        });
        let served = serve_on_thread(Some(ca), None, std::future::ready(()));
        let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
        assert_eq!(result.unwrap(), Ok(()));
        finished
            .try_recv()
            .expect("the CA gateway's run returned from its own teardown");
    }

    /// Asked to stop while its preload still waits on an upstream that
    /// never answers, the CA half stops at once instead of waiting it out
    /// past the bound.
    #[cfg(tokio_backend)]
    #[test]
    fn ctrl_c_during_the_ca_preload_stops_the_ca_gateway() {
        let dir = std::env::temp_dir().join(format!("dual-gw-preload-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let preload = dir.join("preload.txt");
        std::fs::write(&preload, "DUAL:GW:PRELOAD:NEVER:ANSWERS\n").unwrap();
        let (args, _) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-port",
            "0",
            "--ca-no-report",
            "--ca-stats-prefix",
            "",
            "--ca-connect-timeout",
            "3600",
            "--ca-preload",
            preload.to_str().unwrap(),
        ]);
        let ca = half(move |stop| async move { run_ca_gateway(&args, stop).await });
        let served = serve_on_thread(Some(ca), None, std::future::ready(()));
        let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(result.unwrap(), Ok(()));
    }

    /// Ctrl-C is seen before the CA half's failure reaches the coordinator;
    /// the failure still decides the exit.
    #[cfg(tokio_backend)]
    #[test]
    fn a_failure_beside_ctrl_c_still_fails() {
        let (pressed, ctrl_c) = oneshot::channel::<()>();
        let ca = half(move |_stop| async move {
            let _ = pressed.send(());
            Err("CA runtime error: down".to_owned())
        });
        let (pva, _, pva_torn) = running_half();
        let served = serve_on_thread(Some(ca), Some(pva), async move {
            let _ = ctrl_c.await;
        });
        let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
        assert_eq!(result.unwrap(), Err("CA runtime error: down".to_owned()));
        pva_torn.try_recv().expect("the PVA runtime is dropped");
    }

    /// A half that never stops fails the exit once its bound has passed,
    /// also when it states its gateway's wait only during the stop.
    #[cfg(tokio_backend)]
    #[test]
    fn a_half_that_never_stops_fails_the_exit_after_its_bound() {
        const WAIT: Duration = Duration::from_secs(1);
        let fails_after = |stated_at: Option<Duration>, bound: Duration| {
            let ca = half(move |stop| async move {
                if let Some(at) = stated_at {
                    // not-a-wait: the half's own delay before it states its wait.
                    tokio::time::sleep(at).await;
                    stop.may_wait(WAIT);
                }
                std::future::pending().await
            });
            let asked = std::time::Instant::now();
            let result = serve_on_thread(Some(ca), None, std::future::ready(()))
                .recv_timeout(FACT_BUDGET)
                .expect("serve returns at the bound");
            assert!(asked.elapsed() >= bound, "{:?}", asked.elapsed());
            assert_eq!(
                result.unwrap(),
                Err(format!("CA gateway did not stop within {bound:?}"))
            );
        };
        std::thread::scope(|cases| {
            cases.spawn(|| fails_after(None, TEARDOWN_BOUND));
            cases.spawn(|| fails_after(Some(Duration::ZERO), TEARDOWN_BOUND + WAIT));
            cases.spawn(|| fails_after(Some(WAIT), TEARDOWN_BOUND + WAIT));
        });
    }

    /// How long the CA half may take is what its own gateway says, which
    /// follows `EPICS_CA_CONN_TMO`.
    #[cfg(tokio_backend)]
    #[test]
    fn the_ca_half_has_as_long_to_stop_as_its_gateway_says() {
        use epics_ca_rs::protocol::CA_PROTO_ECHO;
        use std::io::{Read, Write};
        if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", "1")]) {
            return;
        }
        let waits = half_runtime(NonZeroUsize::MIN).unwrap().block_on(async {
            GatewayServer::build(GatewayConfig {
                server_port: Some(0),
                report_path: None,
                ..Default::default()
            })
            .await
            .expect("gateway")
            .shutdown_bound()
        });

        let port = named_port::HeldPort::tcp();
        let (args, _) = args_and_matches(&[
            "dual-gateway-rs",
            "--ca-port",
            &port.port.to_string(),
            "--ca-no-report",
            "--ca-stats-prefix",
            "",
        ]);
        let ca = half(move |stop| async move {
            run_ca_gateway(&args, stop).await?;
            std::future::pending().await
        });
        let (ctrl_c, pressed) = oneshot::channel::<()>();
        let served = serve_on_thread(Some(ca), None, async move {
            let _ = pressed.await;
        });
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], port.port));
        let started = std::time::Instant::now();
        let mut circuit = loop {
            match std::net::TcpStream::connect(addr) {
                Ok(circuit) => break circuit,
                Err(e) => assert!(started.elapsed() < FACT_BUDGET, "the CA half listens: {e}"),
            }
            std::thread::yield_now();
        };
        circuit.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let mut echo = [0; 16];
        echo[..2].copy_from_slice(&CA_PROTO_ECHO.to_be_bytes());
        circuit.write_all(&echo).unwrap();
        circuit.read_exact(&mut echo).expect("the CA half serves");

        ctrl_c.send(()).expect("serve waits on Ctrl-C");
        let result = served
            .recv_timeout(TEARDOWN_BOUND + waits + FACT_BUDGET)
            .expect("serve returns at the bound");
        assert_eq!(
            result.unwrap(),
            Err(format!(
                "CA gateway did not stop within {:?}",
                TEARDOWN_BOUND + waits
            ))
        );
    }

    /// The CA runtime's one worker is parked in a blocking call for the
    /// whole GET; on a runtime shared by both halves that GET never runs.
    #[cfg(tokio_backend)]
    #[test]
    fn a_blocked_ca_worker_leaves_the_pva_half_serving() {
        let (blocked_tx, blocked) = mpsc::channel::<()>();
        let (release, release_rx) = mpsc::channel::<()>();
        let ca = half(move |stop| async move {
            tokio::spawn(async move {
                let _ = blocked_tx.send(());
                let _ = release_rx.recv();
            });
            stop.requested().await;
            Ok(())
        });
        let (port_tx, port) = mpsc::channel();
        let pva = half(move |stop| async move {
            let reactor = epics_base_rs::runtime::task::Reactor::current()
                .expect("the PVA half runs on its runtime");
            let gateway = PvaGateway::start(
                &reactor,
                PvaGatewayConfig {
                    server_config: PvaServerConfig::isolated(),
                    control_prefix: Some("gw".to_owned()),
                    ..PvaGatewayConfig::default()
                },
            )
            .map_err(|e| e.to_string())?;
            let _ = port_tx.send(gateway.report().tcp_port);
            tokio::select! {
                r = gateway.run() => r.map_err(|e| e.to_string()),
                () = stop.requested() => Ok(()),
            }
        });
        let (ctrl_c, pressed) = oneshot::channel::<()>();
        let served = serve_on_thread(Some(ca), Some(pva), async move {
            let _ = pressed.await;
        });
        blocked
            .recv_timeout(FACT_BUDGET)
            .expect("the CA worker blocks");
        let port = port
            .recv_timeout(FACT_BUDGET)
            .expect("the PVA gateway starts");

        let client_rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .enable_all()
            .build()
            .expect("client runtime");
        let got = client_rt.block_on(async {
            let client = epics_pva_rs::client::PvaClient::builder()
                .server_addr(std::net::SocketAddr::from(([127, 0, 0, 1], port)))
                .timeout(FACT_BUDGET)
                .build();
            tokio::time::timeout(FACT_BUDGET, client.pvget("gw:cacheSize")).await
        });
        assert!(
            matches!(got, Ok(Ok(_))),
            "the PVA half did not serve while the CA worker was blocked: {got:?}"
        );

        release.send(()).expect("the CA worker is still blocked");
        ctrl_c.send(()).expect("serve waits on Ctrl-C");
        let result = served.recv_timeout(FACT_BUDGET).expect("serve returns");
        assert_eq!(result.unwrap(), Ok(()));
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
