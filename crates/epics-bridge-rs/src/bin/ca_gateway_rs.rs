//! CA gateway daemon binary.
//!
//! Usage:
//!
//! ```text
//! ca-gateway-rs --pvlist gateway.pvlist [--access gateway.access]
//!               [--preload preload.txt] [--port 5064]
//!               [--read-only] [--no-stats]
//! ```
// On `exec_backend` this program's `main` refuses instead of running, so
// everything below it is unreachable in that configuration by construction.
// The lint is reporting the intent, not dead code: the default build still
// lints this file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::num::{NonZeroU64, NonZeroUsize};
use std::path::PathBuf;
use std::process::ExitCode;

use clap::Parser;

#[cfg(tokio_backend)]
use epics_base_rs::runtime::exit::CALL_LIMIT;
#[cfg(tokio_backend)]
use epics_base_rs::runtime::task::Period;
#[cfg(tokio_backend)]
use epics_base_rs::server::shutdown_signal::{Application, ShutdownSignal, exit_if_received, recv};
#[cfg(tokio_backend)]
use epics_bridge_rs::ca_gateway::{GatewayConfig, GatewayServer, RunEnd};
use epics_bridge_rs::ca_gateway::{PutLogScope, RestartPolicy, supervise};

#[derive(Parser, Debug)]
#[command(
    name = "ca-gateway-rs",
    about = "Pure Rust port of the EPICS CA gateway",
    version
)]
struct Args {
    /// Path to .pvlist access list file (default: gateway.pvlist in the
    /// working directory, if there is one)
    #[arg(long)]
    pvlist: Option<PathBuf>,

    /// Path to .access ACF file (default: gateway.access in the working
    /// directory, if there is one). It governs the served PVs and the
    /// gateway's own stat and control PVs. Without one every read is
    /// allowed and every put refused.
    #[arg(long)]
    access: Option<PathBuf>,

    /// Path to a file listing literal upstream PV names to pre-subscribe
    /// (one per line, blank/# lines ignored).
    #[arg(long)]
    preload: Option<PathBuf>,

    /// Path to put-event log file. By default the log is TRAPWRITE-scoped
    /// (C ca-gateway contract): only granted writes whose matched ACF rule
    /// carries `TRAPWRITE` are recorded, without an outcome token.
    #[arg(long)]
    putlog: Option<PathBuf>,

    /// Broaden `--putlog` to a fail-loud audit: record every client write
    /// attempt — including access-denied and upstream-failed writes — with
    /// its `OK`/`DENIED`/`FAILED` outcome. Not the C ca-gateway contract.
    ///
    /// A client told it may not write sends no put, so one that may read a
    /// PV is told it may write it too; its put is refused with
    /// `ECA_PUTFAIL` and logged `DENIED`. A client that may not read is
    /// still told it may do neither, and nothing of it is logged.
    #[arg(long)]
    putlog_all: bool,

    /// Path to a command file processed when the gateway receives SIGUSR1
    /// (Unix) (default: gateway.command in the working directory, if there
    /// is one when the gateway starts).
    #[arg(long)]
    command: Option<PathBuf>,

    /// Path to the R1/R2/R3 report file (C `-report`). Overrides the
    /// default `gateway.report`. The R1/R2/R3 commands and the SIGUSR2
    /// shortcut append C-compatible report sections here.
    #[arg(long)]
    report: Option<PathBuf>,

    /// Disable the report file entirely (Rust-only). C ca-gateway always
    /// has a report file (defaults to `gateway.report`, `gateResources.cc:334`);
    /// pass `--no-report` to opt out so no report is written.
    #[arg(long, conflicts_with = "report")]
    no_report: bool,

    /// CA server port (downstream side). Omit to take
    /// `EPICS_CAS_SERVER_PORT`, then `EPICS_CA_SERVER_PORT`, then 5064 —
    /// C's `-sport` sets `EPICS_CAS_SERVER_PORT` and the CAS reads it
    /// back (`gateway.cc:398-401`). `--port 0` binds an ephemeral port.
    #[arg(long)]
    port: Option<u16>,

    /// Downstream listen-interface list (C `-sip`): sets
    /// `EPICS_CAS_INTF_ADDR_LIST` so the gateway's CA server binds only the
    /// given interfaces. Space-separated, EPICS env-list syntax.
    #[arg(long)]
    sip: Option<String>,

    /// Downstream ignore-address list (C `-signore`): sets
    /// `EPICS_CAS_IGNORE_ADDR_LIST` so searches from these addresses are
    /// dropped. Space-separated.
    #[arg(long)]
    signore: Option<String>,

    /// Upstream search-address list (C `-cip`): sets `EPICS_CA_ADDR_LIST`
    /// for the gateway's upstream CA client AND forces
    /// `EPICS_CA_AUTO_ADDR_LIST=NO`, so the gateway searches only the named
    /// IOC domain and never broadcasts back onto its own downstream
    /// segment. Space-separated.
    #[arg(long)]
    cip: Option<String>,

    /// Upstream CA search port (C `-cport`): sets `EPICS_CA_SERVER_PORT`
    /// for the gateway's upstream client, letting it search an IOC domain
    /// on a non-default port.
    #[arg(long)]
    cport: Option<u16>,

    /// Read-only mode: reject all puts, those to the control PVs too.
    #[arg(long)]
    read_only: bool,

    /// Disable caching (C `-no_cache`): forward every get request to the
    /// IOC and create the upstream monitor only while a downstream client
    /// is monitoring the PV. Default is caching on (a persistent upstream
    /// monitor per PV, GETs served from the cached value).
    #[arg(long)]
    no_cache: bool,

    /// Upstream monitor event mask (C `-mask`). A string of DBE selector
    /// characters: `v`=value, `a`=alarm, `l`=log/archive, `p`=property
    /// (case-insensitive; e.g. `va`, `v`, `vap`). Unset — or a value that
    /// names no recognised selector — keeps the ca-gateway default
    /// `va` (DBE_VALUE|DBE_ALARM); notably the default does NOT include
    /// `l`, so the gateway does not request DBE_LOG traffic unless asked.
    #[arg(long)]
    mask: Option<String>,

    /// Archive mode (C `-archive`). A downstream monitor selecting DBE_LOG
    /// gets the IOC's DBE_LOG events from an upstream DBE_LOG monitor of
    /// its own, so the record's archive deadband (ADEL) applies, instead
    /// of every value change.
    #[arg(long)]
    archive: bool,

    /// Disable statistics PV publication.
    #[arg(long)]
    no_stats: bool,

    /// Statistics PV namespace (C `-prefix`). The `:` separator is added
    /// automatically, so PVs are published as `<prefix>:<name>` — pass the
    /// bare namespace, not a trailing `:`. Defaults to the host name
    /// (falling back to `gateway`), matching C ca-gateway. Use --no-stats
    /// to disable stats PVs entirely.
    #[arg(long)]
    stats_prefix: Option<String>,

    /// Heartbeat interval in seconds (0 = disable).
    #[arg(long, default_value_t = 1)]
    heartbeat_interval: u64,

    // Both periods feed `runtime::task::interval`, which panics on zero; C
    // has neither option, so 0 is refused here.
    /// Cleanup interval in seconds.
    #[arg(long, default_value = "10")]
    cleanup_interval: NonZeroU64,

    /// Statistics refresh interval in seconds.
    #[arg(long, default_value = "10")]
    stats_interval: NonZeroU64,

    /// Upstream connect timeout in seconds (C `-connect_timeout`): how
    /// long a first search waits for the upstream IOC before the shadow
    /// PV is demoted from Connecting to Dead.
    #[arg(long, default_value_t = 1)]
    connect_timeout: u64,

    /// Inactive-PV retention in seconds (C `-inactive_timeout`): how long
    /// a cached PV with no downstream clients is kept before eviction.
    #[arg(long, default_value_t = 60 * 60 * 2)]
    inactive_timeout: u64,

    /// Dead-PV retention in seconds (C `-dead_timeout`): how long a PV
    /// whose upstream search never resolved is kept before eviction.
    #[arg(long, default_value_t = 60 * 2)]
    dead_timeout: u64,

    /// Disconnected-PV retention in seconds (C `-disconnect_timeout`):
    /// how long a PV is kept after its upstream disconnects.
    #[arg(long, default_value_t = 60 * 60 * 2)]
    disconnect_timeout: u64,

    /// Reconnect beacon-anomaly inhibit window in seconds
    /// (C `-reconnect_inhibit`): minimum spacing between
    /// upstream-reconnect beacon anomalies.
    #[arg(long, default_value_t = 60 * 5)]
    reconnect_inhibit: u64,

    /// Run under auto-restart supervisor (NRESTARTS pattern). A put to the
    /// gateway's `quitFlag` then starts the next gateway; `quitServerFlag`
    /// ends the supervisor too.
    #[arg(long)]
    supervised: bool,

    /// Max restarts within window (default 10).
    #[arg(long, default_value_t = 10)]
    max_restarts: u32,

    /// Restart window in seconds (default 600).
    #[arg(long, default_value_t = 600)]
    restart_window: u64,

    /// Restart delay in seconds (default 10).
    #[arg(long, default_value_t = 10)]
    restart_delay: u64,

    /// Tokio worker threads [default: TOKIO_WORKER_THREADS if set, else 2].
    /// Over 10,000 PVs two forwarded 240k events/s where one lost events
    /// above 160k, for 20 % more CPU per event; four went no further.
    /// Above four the order of the PVs costs throughput: ten clients got 3.4M
    /// events/s with four and 1.9M to 2.0M with eight.
    #[arg(long)]
    workers: Option<NonZeroUsize>,

    /// Server certificate chain (PEM). Required for TLS termination.
    /// Pair with --tls-key. Available with `--features ca-gateway-tls`.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires = "tls_key")]
    tls_cert: Option<PathBuf>,

    /// Server private key (PEM). Pair with --tls-cert.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires = "tls_cert")]
    tls_key: Option<PathBuf>,

    /// Optional client CA bundle (PEM) — when set, the gateway
    /// requires mTLS (client cert verified against this trust pool).
    /// Needs --tls-cert and --tls-key.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires = "tls_cert")]
    tls_client_ca: Option<PathBuf>,

    /// B10: CA-authority bundle (PEM) for verifying the *upstream*
    /// IOC's server certificate. When set, the gateway's upstream
    /// CaClient connects to the real IOC over TLS. Independent of the
    /// downstream `--tls-*` termination. Available with
    /// `--features ca-gateway-tls`.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long)]
    upstream_tls_roots: Option<PathBuf>,

    /// B10: client certificate (PEM) presented to the upstream IOC
    /// for mTLS. Pair with --upstream-tls-client-key and
    /// --upstream-tls-roots. Optional — omit for server-auth-only
    /// upstream TLS.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires_all = ["upstream_tls_roots", "upstream_tls_client_key"])]
    upstream_tls_client_cert: Option<PathBuf>,

    /// B10: client private key (PEM) for upstream mTLS. Pair with
    /// --upstream-tls-client-cert.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires = "upstream_tls_client_cert")]
    upstream_tls_client_key: Option<PathBuf>,

    /// B10: SNI / cert-hostname-verification name for the upstream
    /// TLS connection. Set to the DNS name in the upstream IOC's
    /// server certificate when it is hostname-bound rather than
    /// IP-bound. Needs --upstream-tls-roots.
    #[cfg(feature = "ca-gateway-tls")]
    #[arg(long, requires = "upstream_tls_roots")]
    upstream_tls_server_name: Option<String>,
}

#[cfg(feature = "ca-gateway-tls")]
fn build_tls(
    args: &Args,
) -> Result<Option<std::sync::Arc<epics_ca_rs::tls::ServerConfig>>, String> {
    use epics_ca_rs::tls::{TlsConfig, load_certs, load_private_key, load_root_store};
    let (Some(cert_path), Some(key_path)) = (&args.tls_cert, &args.tls_key) else {
        return Ok(None);
    };
    let chain = load_certs(cert_path.to_str().unwrap_or_default())
        .map_err(|e| format!("loading cert chain: {e}"))?;
    let key = load_private_key(key_path.to_str().unwrap_or_default())
        .map_err(|e| format!("loading key: {e}"))?;
    let cfg = if let Some(ca_path) = &args.tls_client_ca {
        let roots = load_root_store(ca_path.to_str().unwrap_or_default())
            .map_err(|e| format!("loading client CA: {e}"))?;
        TlsConfig::server_mtls_from_pem(chain, key, roots)
    } else {
        TlsConfig::server_from_pem(chain, key)
    }
    .map_err(|e| format!("TLS server build: {e}"))?;
    match cfg {
        TlsConfig::Server(arc) => Ok(Some(arc)),
        TlsConfig::Client(_) => Err("expected server TlsConfig".into()),
    }
}

/// B10: build the upstream-side TLS client config from the
/// `--upstream-tls-*` flags. Returns `Ok(None)` when
/// `--upstream-tls-roots` is unset (upstream stays plaintext, or
/// falls back to `EPICS_CA_TLS_*` env vars inside `CaClient::new`).
#[cfg(feature = "ca-gateway-tls")]
fn build_upstream_tls(args: &Args) -> Result<Option<epics_ca_rs::tls::TlsConfig>, String> {
    use epics_ca_rs::tls::{TlsConfig, load_certs, load_private_key, load_root_store};
    let roots_path = match &args.upstream_tls_roots {
        Some(p) => p,
        None => return Ok(None),
    };
    let roots = load_root_store(roots_path.to_str().unwrap_or_default())
        .map_err(|e| format!("loading upstream TLS roots: {e}"))?;
    let cfg = match (
        &args.upstream_tls_client_cert,
        &args.upstream_tls_client_key,
    ) {
        (Some(cert), Some(key)) => {
            let chain = load_certs(cert.to_str().unwrap_or_default())
                .map_err(|e| format!("loading upstream client cert: {e}"))?;
            let priv_key = load_private_key(key.to_str().unwrap_or_default())
                .map_err(|e| format!("loading upstream client key: {e}"))?;
            TlsConfig::client_mtls(roots, chain, priv_key)
                .map_err(|e| format!("upstream mTLS build: {e}"))?
        }
        _ => TlsConfig::client_from_roots(roots),
    };
    Ok(Some(cfg))
}

/// Runs one gateway on a runtime of its own: a gateway leaves its CA server's
/// tasks running, and with them the port the next one of a supervisor binds.
#[cfg(tokio_backend)]
fn run_once(config: GatewayConfig, workers: NonZeroUsize) -> Result<RunEnd, String> {
    tracing::info!(
        archive_monitor = if config.archive {
            "enabled"
        } else {
            "disabled"
        },
        "ca-gateway-rs: starting"
    );
    // Multi-thread flavor even at one worker, so `block_on_sync` works from
    // runtime tasks.
    let runtime = epics_base_rs::runtime::task::ioc_runtime_builder()
        .worker_threads(workers.get())
        .build()
        .map_err(|e| format!("failed to build tokio runtime: {e}"))?;
    let end = runtime.block_on(async {
        GatewayServer::build(config)
            .await
            .map_err(|e| format!("build failed: {e}"))?
            .run_to_end()
            .await
            .map_err(|e| format!("runtime error: {e}"))
    });
    runtime.shutdown_timeout(CALL_LIMIT);
    end
}

/// [`run_once`] on a thread of its own.
#[cfg(tokio_backend)]
async fn run_apart(config: GatewayConfig, workers: NonZeroUsize) -> Result<RunEnd, String> {
    epics_base_rs::runtime::task::spawn_blocking(move || run_once(config, workers))
        .await
        .unwrap_or_else(|e| Err(format!("gateway task: {e}")))
}

/// Runs gateways one after the other until one asks for the end of the
/// supervisor too, or the policy refuses the next.
#[cfg(tokio_backend)]
async fn run_supervised(
    policy: RestartPolicy,
    config: GatewayConfig,
    workers: NonZeroUsize,
) -> Result<(), String> {
    supervise(policy, || {
        let config = config.clone();
        async move {
            match run_apart(config, workers).await? {
                RunEnd::QuitServer => Ok(()),
                RunEnd::Quit => Err("the gateway quit".to_string()),
            }
        }
    })
    .await
    .map_err(|e| e.to_string())
}

/// Waits for `gateways` and, from before the first is built, for SIGTERM and
/// SIGINT. The exit on either waits for the gateway running, see
/// [`GatewayServer::run_to_end`].
#[cfg(tokio_backend)]
fn until_signalled(gateways: impl Future<Output = ExitCode>) -> ExitCode {
    let _application = Application::begin();
    let main = match tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(e) => {
            tracing::error!(error = %e, "ca-gateway-rs: failed to build tokio runtime");
            return ExitCode::FAILURE;
        }
    };
    let ended = main.block_on(async {
        let by = tokio::select! {
            code = gateways => return Some(code),
            () = recv(ShutdownSignal::Terminate) => "SIGTERM",
            () = recv(ShutdownSignal::Interrupt) => "SIGINT",
        };
        tracing::info!("ca-gateway-rs: {by} received");
        None
    });
    exit_if_received();
    let Some(code) = ended else {
        // No POSIX signal to end by, nor a default action for a second Ctrl-C.
        main.block_on(async {
            tokio::select! {
                _ = epics_base_rs::runtime::task::spawn_blocking(
                    epics_base_rs::runtime::exit::call_at_exits,
                ) => {}
                () = recv(ShutdownSignal::Interrupt) => {}
            }
        });
        main.shutdown_background();
        return ExitCode::SUCCESS;
    };
    main.shutdown_timeout(CALL_LIMIT);
    code
}

#[cfg(tokio_backend)]
fn main() -> ExitCode {
    let args = Args::parse();

    // Apply C ca-gateway's split network routing (-sip/-signore/-cip/-cport)
    // by exporting the EPICS env vars `startEverything` sets
    // (gateway.cc:359-402) BEFORE the tokio runtime spawns worker threads,
    // so the downstream CaServer (EPICS_CAS_*) and upstream CaClient
    // (EPICS_CA_*) read them at construction. Distinct namespaces => the
    // two sides cannot collide. Done here, while the process is still
    // single-threaded, to satisfy `set_var`'s safety contract.
    // C reads the *current* EPICS_CAS_AUTO_BEACON_ADDR_LIST via getenv inside
    // the -cip branch (gateway.cc:367-372) and rewrites a present non-NO value
    // to YES; mirror that read here and pass it into the pure mapping.
    let beacon_auto = epics_base_rs::runtime::env::get_lossy("EPICS_CAS_AUTO_BEACON_ADDR_LIST");
    let routing = epics_bridge_rs::ca_gateway::routing_env_pairs(
        args.sip.as_deref(),
        args.signore.as_deref(),
        args.cip.as_deref(),
        args.cport,
        beacon_auto.as_deref(),
    );
    // SAFETY: no runtime threads exist yet — the tokio runtimes are built
    // below, after this loop returns.
    unsafe {
        for (key, value) in &routing {
            std::env::set_var(key, value);
        }
    }

    let workers = match epics_bridge_rs::runtime_workers::gateway_workers(args.workers) {
        Ok(n) => n,
        Err(e) => {
            epics_base_rs::stderr_println!("ca-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };
    // Initialize structured logging — RUST_LOG controls verbosity. The
    // gateway's hot paths (cache eviction, command processing, signal
    // handler, conn-event dispatch) all emit via `tracing` so a
    // single env-filter governs the lot.
    let _ = tracing_subscriber::fmt()
        .with_writer(epics_base_rs::runtime::log::queued_stdout)
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();
    tracing::info!(
        workers = workers.get(),
        "ca-gateway-rs: tokio worker threads"
    );

    let config = GatewayConfig {
        pvlist_path: args.pvlist.clone(),
        pvlist_content: None,
        access_path: args.access.clone(),
        putlog_path: args.putlog.clone(),
        putlog_scope: if args.putlog_all {
            PutLogScope::AllWrites
        } else {
            PutLogScope::TrapWrite
        },
        command_path: args.command.clone(),
        report_path: GatewayConfig::resolve_report_path(args.report.clone(), args.no_report),
        preload_path: args.preload.clone(),
        server_port: args.port,
        timeouts: epics_bridge_rs::ca_gateway::CacheTimeouts {
            connect_timeout: std::time::Duration::from_secs(args.connect_timeout),
            inactive_timeout: std::time::Duration::from_secs(args.inactive_timeout),
            dead_timeout: std::time::Duration::from_secs(args.dead_timeout),
            disconnect_timeout: std::time::Duration::from_secs(args.disconnect_timeout),
        },
        reconnect_inhibit: std::time::Duration::from_secs(args.reconnect_inhibit),
        stats_prefix: if args.no_stats {
            String::new()
        } else {
            args.stats_prefix
                .clone()
                .unwrap_or_else(epics_bridge_rs::ca_gateway::default_stats_prefix)
        },
        cleanup_interval: Period::from_secs(args.cleanup_interval),
        stats_interval: Period::from_secs(args.stats_interval),
        heartbeat_interval: NonZeroU64::new(args.heartbeat_interval).map(Period::from_secs),
        read_only: args.read_only,
        // C `cacheMode` / `-no_cache` (gateway.cc:238/1162): NoCache
        // forwards each get to the IOC and gates the upstream monitor on
        // live downstream monitor interest.
        cache_mode: if args.no_cache {
            epics_bridge_rs::ca_gateway::CacheMode::NoCache
        } else {
            epics_bridge_rs::ca_gateway::CacheMode::Cached
        },
        // C `-mask` resolution (gateway.cc:736-766 char→DBE, :1146
        // keep-default-if-empty): an absent/unrecognised spec keeps the
        // DBE_VALUE|DBE_ALARM default rather than the DBE_LOG-bearing
        // CaChannel subscribe() default.
        event_mask: epics_bridge_rs::ca_gateway::resolve_event_mask(args.mask.as_deref()),
        archive: args.archive,
        #[cfg(feature = "ca-gateway-tls")]
        tls: build_tls(&args).unwrap_or_else(|e| {
            tracing::error!(error = %e, "ca-gateway-rs: TLS init failed");
            std::process::exit(2);
        }),
        #[cfg(feature = "ca-gateway-tls")]
        upstream_tls: build_upstream_tls(&args).unwrap_or_else(|e| {
            tracing::error!(error = %e, "ca-gateway-rs: upstream TLS init failed");
            std::process::exit(2);
        }),
        #[cfg(feature = "ca-gateway-tls")]
        upstream_tls_server_name: args.upstream_tls_server_name.clone(),
    };

    if args.supervised {
        let policy = RestartPolicy {
            max_restarts: args.max_restarts,
            window: std::time::Duration::from_secs(args.restart_window),
            delay: std::time::Duration::from_secs(args.restart_delay),
        };
        tracing::info!(
            max_restarts = args.max_restarts,
            window_secs = args.restart_window,
            "ca-gateway-rs: running under supervisor"
        );
        until_signalled(async move {
            match run_supervised(policy, config, workers).await {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    tracing::error!(error = %e, "ca-gateway-rs: supervisor exit");
                    ExitCode::FAILURE
                }
            }
        })
    } else {
        until_signalled(async move {
            match run_apart(config, workers).await {
                Ok(_) => ExitCode::SUCCESS,
                Err(e) => {
                    tracing::error!(error = %e, "ca-gateway-rs: error");
                    ExitCode::FAILURE
                }
            }
        })
    }
}

/// The `exec_backend` arm. The gateway is a CA client *and* a CA server, both
/// through the async front-ends, so on the reactor-free backend neither half
/// exists. Nothing replaces it: an RTEMS image runs an IOC, not a gateway.
#[cfg(exec_backend)]
fn main() -> ExitCode {
    epics_base_rs::runtime::task::refuse_backend(
        "ca-gateway-rs: this build selects the reactor-free execution backend \
         (EPICS_RS_BUILD_EXEC_BACKEND=thread), and both the upstream CA client and the \
         downstream CA server need a tokio reactor. Rebuild without that \
         feature.",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Both periods feed `runtime::task::interval`, which panics on zero. C
    /// has neither option, so 0 is a usage error and 1 is the floor.
    #[test]
    fn a_zero_cleanup_or_stats_interval_is_a_usage_error() {
        for flag in ["--cleanup-interval", "--stats-interval"] {
            let e = Args::try_parse_from(["ca-gateway-rs", flag, "0"]).expect_err(flag);
            assert_eq!(e.kind(), clap::error::ErrorKind::ValueValidation, "{flag}");
            assert_eq!(e.exit_code(), 2, "{flag}");
        }
        let args = Args::try_parse_from([
            "ca-gateway-rs",
            "--cleanup-interval",
            "1",
            "--stats-interval",
            "1",
        ])
        .expect("1 s is the floor");
        assert_eq!(u64::from(args.cleanup_interval), 1);
        assert_eq!(u64::from(args.stats_interval), 1);
    }

    /// A TLS option that does nothing without another is a usage error
    /// without it, so no gateway serves or connects in plaintext that was
    /// asked for TLS.
    #[cfg(feature = "ca-gateway-tls")]
    #[test]
    fn an_incomplete_tls_option_set_is_a_usage_error() {
        let parse = |flags: &str| {
            Args::try_parse_from(
                std::iter::once("ca-gateway-rs")
                    .chain(flags.split_whitespace().flat_map(|flag| [flag, "x"])),
            )
        };
        for flags in [
            "--tls-client-ca",
            "--tls-cert",
            "--tls-key",
            "--tls-client-ca --tls-cert",
            "--tls-client-ca --tls-key",
            "--upstream-tls-client-cert",
            "--upstream-tls-client-key",
            "--upstream-tls-server-name",
            "--upstream-tls-client-cert --upstream-tls-client-key",
            "--upstream-tls-roots --upstream-tls-client-cert",
            "--upstream-tls-roots --upstream-tls-client-key",
            "--tls-cert --tls-key --upstream-tls-server-name",
        ] {
            let e = parse(flags).expect_err(flags);
            assert_eq!(
                e.kind(),
                clap::error::ErrorKind::MissingRequiredArgument,
                "{flags}"
            );
            assert_eq!(e.exit_code(), 2, "{flags}");
        }
        for flags in [
            "",
            "--tls-cert --tls-key",
            "--tls-cert --tls-key --tls-client-ca",
            "--upstream-tls-roots",
            "--upstream-tls-roots --upstream-tls-server-name",
            "--upstream-tls-roots --upstream-tls-client-cert --upstream-tls-client-key",
        ] {
            parse(flags).unwrap_or_else(|e| panic!("{flags}: {e}"));
        }
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
