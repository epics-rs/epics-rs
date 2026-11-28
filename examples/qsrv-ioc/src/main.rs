//! qsrv-ioc — Dual-protocol IOC (Channel Access + pvAccess) with group PV.
//!
//! Loads records from a `.db` file and group PV definitions from JSON,
//! then serves everything over **both** CA and PVA simultaneously using
//! the same PvDatabase.
//!
//! # Usage
//!
//! ```text
//! cargo run --release -p qsrv-ioc --features ioc -- ioc/st.cmd
//! ```
//!
//! # Test
//!
//! ```text
//! # Channel Access (port 5064)
//! caget  DEMO:AI
//! caput  DEMO:AO 42.5
//! camonitor DEMO:AI
//!
//! # pvAccess (port 5075)
//! pvget  DEMO:AI              # NTScalar
//! pvget  DEMO:GROUP           # Group PV (PVA only)
//! pvmonitor DEMO:GROUP        # Live group updates
//! pvput  DEMO:AO 42.5
//! ```

// On `exec_backend` this program's `main` refuses instead of running, so the
// script parser and the simulator below are unreachable in that configuration
// by construction. The default build still lints the file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::GroupLoadRequest;
use epics_base_rs::server::ioc_builder::BareIoc;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::build_qsrv_mount;
#[cfg(tokio_backend)]
use epics_ca_rs::server::CaServer;
#[cfg(tokio_backend)]
use epics_pva_rs::server::PvaServer;
use epics_pva_rs::server_native::{ChannelSource, CompositeSource};

#[cfg(tokio_backend)]
#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    let args: Vec<String> = std::env::args().collect();

    // The IOC entry point owns every task started below, so it is where the
    // reactor capability is taken.
    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("epics_main enters the IOC runtime");

    // C `envGetInetPortConfigParam` semantics (5000 floor, sscanf leniency,
    // diagnostics) — a strict `parse()` here diverged from a C IOC.
    let ca_port: u16 = epics_base_rs::runtime::net::cas_server_port();

    // pvxs `PickOne` semantics (config.cpp:402-408): the server-specific
    // `EPICS_PVAS_SERVER_PORT` wins over the shared `EPICS_PVA_SERVER_PORT`,
    // and `0` means "bind an ephemeral port". Not the CA rule above — pvxs has
    // no 5000 floor and no out-of-range diagnostic. For the banner only: the
    // server is handed `None` and reads the same variables itself.
    let pva_port: u16 = epics_pva_rs::config::env::pvas_server_port();

    epics_base_rs::runtime::env::set_default_path("QSRV_IOC", env!("CARGO_MANIFEST_DIR"));

    // With no script the demo runs its own `ioc/st.cmd`, which is where the
    // `P` its database needs is set.
    let script_path = match args.get(1) {
        Some(arg) if !arg.starts_with('-') => arg.clone(),
        _ => format!("{}/ioc/st.cmd", env!("CARGO_MANIFEST_DIR")),
    };
    let script = std::fs::read_to_string(&script_path)
        .unwrap_or_else(|e| panic!("cannot read {script_path}: {e}"));
    let (ioc, group_file) = parse_and_build(&script).await?;
    let db = Arc::clone(ioc.database());

    // ── Build both servers from the same database ──
    // The policy cell the build's `asInit` loaded, for both protocols and the
    // shell, so a shell `asInit` reloads what CA and PVA enforce together.
    let acf = ioc.acf().clone();
    // Group PVs (PVA-only) from the records' info(Q:group) tags and then the
    // group file, as every QSRV IOC builds them.
    let group_files: Vec<GroupLoadRequest> = group_file
        .into_iter()
        .map(|filename| GroupLoadRequest {
            filename,
            macros: String::new(),
        })
        .collect();
    // Singles on `qsrvSingle`, groups on `qsrvGroup`, as every QSRV IOC
    // mounts them.
    let composite = CompositeSource::new();
    build_qsrv_mount(&db, acf.clone(), &group_files)
        .await
        .install_channel_sources(&db, &composite)
        .map_err(epics_base_rs::error::CaError::InvalidValue)?;

    let pv_list = composite.list_pvs();
    epics_base_rs::stderr_println!("qsrv-ioc: dual-protocol IOC");
    epics_base_rs::stderr_println!("  CA  port: {ca_port}");
    epics_base_rs::stderr_println!("  PVA port: {pva_port}");
    epics_base_rs::stderr_println!("  PVs ({}):", pv_list.len());
    for pv in &pv_list {
        epics_base_rs::stderr_println!("    {pv}");
    }

    // ── Simulator ──
    // Off to pair with a C softIocPVA, where nothing writes the records.
    if std::env::var_os("QSRV_IOC_NO_SIMULATOR").is_none() {
        spawn_simulator(&reactor, db.clone());
    }

    // ── Scan start (C iocInit owns it, the servers do not scan) ──
    // One core-owned scan owner covers both front-ends; held to the end
    // of main so periodic SCAN fields stay live while the IOC serves.
    let _scan_owner = ioc.run().await;

    let ca_server =
        CaServer::from_parts(db.clone(), ca_port, None, acf.clone(), None, None).await?;
    let pva_server = PvaServer::from_parts(db, None, acf, None, None);

    // CA runs in background, PVA runs with iocsh (shell exit stops everything)
    let ca_handle = reactor.clone().spawn(async move { ca_server.run().await });

    let result = pva_server
        .run_with_source_and_shell(composite, |_shell| {
            // iocsh commands (dbl, dbgf, dbpf, etc.) are built-in
        })
        .await;

    ca_handle.abort();
    result
}

/// Parse a simplified st.cmd — returns the built IOC + optional group file.
async fn parse_and_build(script: &str) -> CaResult<(BareIoc, Option<String>)> {
    let mut macros: HashMap<String, String> = HashMap::new();
    // Seed QSRV_IOC so $(QSRV_IOC) expands in st.cmd
    macros.insert("QSRV_IOC".into(), env!("CARGO_MANIFEST_DIR").into());
    // A st.cmd goes on past a failed `dbLoadRecords`, unlike `softIoc -d`.
    // softIocPVX's two link sets: dbCa, which every C IOC links, and pvxs's
    // `lsetPVX`. Without them a bare remote link or a `{pva:…}` one is dead.
    let reactor =
        epics_base_rs::runtime::task::Reactor::current().expect("main runs on the IOC's reactor");
    let mut ioc = epics_pva_rs::server::pvxs_ioc_builder()
        .boot_past_failed_loads()
        .register_link_type("ca", move |db| {
            epics_ca_rs::calink::calink_link_set_install(db, reactor)
        });
    let mut group_file: Option<String> = None;

    for raw_line in script.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }

        if line.starts_with("epicsEnvSet") {
            if let Some((key, val)) = parse_env_set(line) {
                let expanded = expand_macros(&val, &macros);
                macros.insert(key, expanded);
            }
            continue;
        }

        if line.starts_with("dbLoadRecords") {
            if let Some((path, mac_str)) = parse_db_load(line) {
                let path = expand_macros(&path, &macros);
                let mut db_macros = macros.clone();
                for pair in mac_str.split(',') {
                    if let Some((k, v)) = pair.split_once('=') {
                        db_macros.insert(k.trim().to_string(), expand_macros(v.trim(), &macros));
                    }
                }
                ioc = ioc.db_file(&path, &db_macros)?;
            }
            continue;
        }

        // Before `iocInit`, where C's `asInit` reads them (`iocInit.c:187`).
        if line.starts_with("asSetFilename") {
            if let Some(path) = parse_single_arg(line) {
                ioc = ioc.as_set_filename(&expand_macros(&path, &macros));
            }
            continue;
        }

        if line.starts_with("asSetSubstitutions") {
            if let Some(subs) = parse_single_arg(line) {
                ioc = ioc.as_set_substitutions(&expand_macros(&subs, &macros));
            }
            continue;
        }

        if line.starts_with("qsrvGroupLoadConfig") {
            if let Some(path) = parse_single_arg(line) {
                group_file = Some(expand_macros(&path, &macros));
            }
            continue;
        }
    }

    Ok((ioc.build_ioc().await?, group_file))
}

const SIMULATOR_PERIOD: epics_base_rs::runtime::task::Period =
    epics_base_rs::runtime::task::Period::from_millis(std::num::NonZeroU64::new(500).unwrap());

fn spawn_simulator(reactor: &epics_base_rs::runtime::task::Reactor, db: Arc<PvDatabase>) {
    reactor.spawn(async move {
        let mut tick = 0.0_f64;
        let mut interval = epics_base_rs::runtime::task::interval(SIMULATOR_PERIOD);
        loop {
            interval.tick().await;
            tick += 0.1;
            let temp = 22.0 + (tick * 0.5).sin();
            let _ = db
                .put_record_field_from_ca("DEMO:AI", "VAL", EpicsValue::Double(temp))
                .await;
            // Toggle every 5 seconds (tick += 0.1 per 500ms → 0.2/sec)
            let bi_val = if (tick as u64).is_multiple_of(2) {
                0
            } else {
                1
            };
            let _ = db
                .put_record_field_from_ca("DEMO:BI", "VAL", EpicsValue::Enum(bi_val))
                .await;
        }
    });
}

// ── Minimal st.cmd parser helpers ──────────────────────────────────────

fn parse_env_set(line: &str) -> Option<(String, String)> {
    let inner = line.strip_prefix("epicsEnvSet(")?.strip_suffix(')')?;
    let (k, v) = inner.split_once(',')?;
    Some((unquote(k.trim()), unquote(v.trim())))
}

fn parse_db_load(line: &str) -> Option<(String, String)> {
    let inner = line.strip_prefix("dbLoadRecords(")?.strip_suffix(')')?;
    let (path, mac) = inner.split_once(',')?;
    Some((unquote(path.trim()), unquote(mac.trim())))
}

fn parse_single_arg(line: &str) -> Option<String> {
    let start = line.find('(')?;
    let inner = line[start + 1..].strip_suffix(')')?;
    Some(unquote(inner.trim()))
}

fn unquote(s: &str) -> String {
    s.trim_matches('"').to_string()
}

fn expand_macros(s: &str, macros: &HashMap<String, String>) -> String {
    let mut result = s.to_string();
    for _ in 0..10 {
        let prev = result.clone();
        for (key, val) in macros {
            result = result.replace(&format!("$({key})"), val);
        }
        if result == prev {
            break;
        }
    }
    result
}

/// The `exec_backend` arm: the demo stands both protocol servers up itself,
/// and neither `CaServer` nor `PvaServer` is compiled on the reactor-free
/// backend.
#[cfg(exec_backend)]
fn main() -> CaResult<()> {
    epics_base_rs::runtime::task::refuse_backend(
        "qsrv-ioc serves CA and PVA through the async servers; this build \
         selects the reactor-free backend (EPICS_RS_BUILD_EXEC_BACKEND=thread), \
         which does not have them.",
    )
}
