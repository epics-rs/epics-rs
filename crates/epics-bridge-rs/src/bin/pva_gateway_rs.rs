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
//! A server also takes p4p's `access` (ACF) and `pvlist` files, a `putlog`
//! file, and the control PVs' `control_acf` and `control_reload_acf`, each
//! relative to the config file; `-C` reads every one startup reads.
//! Clients and servers take p4p's `EPICS_PVA*` keys as pvxs settings and a
//! server p4p's `ignoreaddr`; every key that configures nothing warns.
//! Its p4p `statusprefix` serves the gateway's status PVs under that prefix,
//! and the top-level `statsdb` names the sqlite file their tables go to.
//!
//! Validation mirrors `gwmain.cpp:99-130` (at least one client and one
//! server; version 1, or p4p's version 2) plus `:291-322` (duplicate names rejected,
//! each server must resolve every referenced client). `-C` /
//! `--check-config` parses and validates, reading every client's and
//! server's settings as startup reads them, without binding any socket,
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
//!
//! In both modes the TLS settings come from the environment, as those of any
//! other PVA server and client: `EPICS_PVAS_TLS_KEYCHAIN`,
//! `EPICS_PVAS_TLS_PORT` and `EPICS_PVAS_TLS_OPTIONS` for the downstream
//! servers, `EPICS_PVA_TLS_KEYCHAIN` for the upstream clients. A server
//! variable that is unset takes its `EPICS_PVA_TLS_*` form, so a client
//! keychain with a server certificate also turns the servers' TLS on; an
//! empty `EPICS_PVAS_TLS_KEYCHAIN` keeps it off. A keychain that does not
//! load, or `disable_plaintext=true` on a server without one, fails startup
//! and `-C`. Of several servers on one address the first gets the TLS port,
//! unless an entry's own port is the same, and each other a free one.

// On `exec_backend` this program's `main` refuses instead of running, so
// everything below it is unreachable in that configuration by construction.
// The lint is reporting the intent, not dead code: the default build still
// lints this file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::collections::BTreeMap;
use std::fs;
use std::net::{IpAddr, SocketAddr};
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
use epics_base_rs::server::shutdown_signal::{self, ShutdownSignal};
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

    /// Tokio worker threads [default: TOKIO_WORKER_THREADS if set, else 2].
    /// Two kept p99 delay under 10 ms to 160k events/s where one passed it
    /// at 40k, for 1.5x the CPU per event; four went no further.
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
    /// p4p: the sqlite file the status tables are written to, relative to
    /// the working directory as p4p opens it. Absent or empty, they stay in
    /// memory.
    #[serde(default)]
    statsdb: Option<String>,
    #[serde(flatten)]
    other: BTreeMap<String, serde_json::Value>,
}

/// The keys p4p maps onto pvxs settings stay `None` when absent: their
/// defaults are applied in [`client_defs`] / [`server_defs`].
#[derive(Debug, Deserialize)]
struct ClientSpec {
    name: String,
    #[serde(default = "default_provider")]
    provider: String,
    addrlist: Option<String>,
    autoaddrlist: Option<bool>,
    serverport: Option<Port>,
    bcastport: Option<Port>,
    #[serde(flatten)]
    other: BTreeMap<String, serde_json::Value>,
}

#[derive(Debug, Deserialize)]
struct ServerSpec {
    name: String,
    #[serde(default)]
    clients: Vec<String>,
    interface: Option<AddrList>,
    addrlist: Option<String>,
    autoaddrlist: Option<bool>,
    /// p4p: the peers whose searches and connections are dropped.
    ignoreaddr: Option<AddrList>,
    serverport: Option<Port>,
    bcastport: Option<Port>,
    #[serde(default)]
    control_prefix: Option<String>,
    /// B6 (gateway-rs extension): ACF file gating the writable control
    /// RPCs (`<prefix>:flush` / `:drop` / `:reload`). Absent ⇒ the
    /// writable control surface stays closed; destructive controls are
    /// opt-in. Read only with `control_prefix`.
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
    /// p4p: prefix of the gateway status PVs this server serves. Present,
    /// even empty, serves them, as p4p tests for the key.
    #[serde(default)]
    statusprefix: Option<String>,
    /// p4p: seconds an upstream GET of one PV holds off the next; with zero
    /// or less only a GET made while one is in flight joins it.
    getholdoff: Option<f64>,
    #[serde(flatten)]
    other: BTreeMap<String, serde_json::Value>,
}

fn default_provider() -> String {
    "pva".to_string()
}

/// The keys p4p hands to pvxs unchanged (`gw.py:547-549`, `:620-622`).
const CLIENT_PASS_THROUGH: &str = "EPICS_PVA_";
const SERVER_PASS_THROUGH: &str = "EPICS_PVA";

/// pvxs server `_fromDefs` settings, each as the names its `PickOne`
/// tries (`config.cpp:402-436`).
const SERVER_PORT: &[&str] = &["EPICS_PVAS_SERVER_PORT", "EPICS_PVA_SERVER_PORT"];
const SERVER_BCAST_PORT: &[&str] = &["EPICS_PVAS_BROADCAST_PORT", "EPICS_PVA_BROADCAST_PORT"];
const SERVER_INTF: &[&str] = &["EPICS_PVAS_INTF_ADDR_LIST"];
const SERVER_IGNORE: &[&str] = &["EPICS_PVAS_IGNORE_ADDR_LIST"];
const SERVER_BEACON: &[&str] = &["EPICS_PVAS_BEACON_ADDR_LIST", "EPICS_PVA_ADDR_LIST"];
const SERVER_AUTO_BEACON: &[&str] = &[
    "EPICS_PVAS_AUTO_BEACON_ADDR_LIST",
    "EPICS_PVA_AUTO_ADDR_LIST",
];
const CONN_TMO: &[&str] = &["EPICS_PVA_CONN_TMO"];
const SERVER_SETTINGS: &[&[&str]] = &[
    SERVER_PORT,
    SERVER_BCAST_PORT,
    SERVER_INTF,
    SERVER_IGNORE,
    SERVER_BEACON,
    SERVER_AUTO_BEACON,
    CONN_TMO,
];

/// pvxs client `_fromDefs` settings (`config.cpp:556-599`) but
/// `EPICS_PVA_INTF_ADDR_LIST`, which `PvaClient::builder` cannot take.
const CLIENT_BCAST_PORT: &[&str] = &["EPICS_PVA_BROADCAST_PORT"];
const CLIENT_SERVER_PORT: &[&str] = &["EPICS_PVA_SERVER_PORT", "EPICS_PVAS_SERVER_PORT"];
const CLIENT_ADDR_LIST: &[&str] = &["EPICS_PVA_ADDR_LIST"];
const CLIENT_NAME_SERVERS: &[&str] = &["EPICS_PVA_NAME_SERVERS"];
const CLIENT_AUTO_ADDR_LIST: &[&str] = &["EPICS_PVA_AUTO_ADDR_LIST"];
const CLIENT_SETTINGS: &[&[&str]] = &[
    CLIENT_BCAST_PORT,
    CLIENT_SERVER_PORT,
    CLIENT_ADDR_LIST,
    CLIENT_NAME_SERVERS,
    CLIENT_AUTO_ADDR_LIST,
    CONN_TMO,
];

/// One entry's pvxs `Config::applyDefs` map as p4p builds it
/// (`gw.py:539-550`, `:610-622`): the entry's keys under their pvxs names,
/// then its pass-through keys over them.
#[derive(Debug, Default)]
struct Defs {
    vars: BTreeMap<String, String>,
    /// The entry key that set each var the entry gave itself.
    keys: BTreeMap<&'static str, &'static str>,
    passed: Vec<String>,
}

impl Defs {
    fn set(
        &mut self,
        var: &'static str,
        key: &'static str,
        given: Option<String>,
        default: Option<&str>,
    ) {
        if given.is_some() {
            self.keys.insert(var, key);
        }
        if let Some(value) = given.or(default.map(str::to_string)) {
            self.vars.insert(var.to_string(), value);
        }
    }

    fn pass_through(&mut self, other: &BTreeMap<String, serde_json::Value>, prefix: &str) {
        for (var, value) in other {
            if let (true, Some(value)) = (var.starts_with(prefix), value.as_str()) {
                self.vars.insert(var.clone(), value.to_string());
                self.passed.push(var.clone());
            }
        }
    }

    /// pvxs `PickOne` (`config.cpp:229-255`): the first of `names` set.
    fn pick(&self, names: &[&'static str]) -> Option<(&'static str, &str)> {
        names
            .iter()
            .find_map(|&name| self.vars.get(name).map(|v| (name, v.as_str())))
    }

    fn port(&self, names: &[&'static str]) -> Result<Option<u16>, String> {
        self.pick(names)
            .map(|(name, v)| {
                epics_pva_rs::config::env::parse_port_env(v)
                    .map_err(|what| format!("{name} invalid integer : {what}"))
            })
            .transpose()
    }

    /// pvxs `parse_bool`'s grammar (`config.cpp:199-209`).
    fn yes_no(&self, names: &[&'static str]) -> Result<Option<bool>, String> {
        self.pick(names)
            .map(|(name, v)| {
                if v.eq_ignore_ascii_case("YES") || v == "1" {
                    Ok(true)
                } else if v.eq_ignore_ascii_case("NO") || v == "0" {
                    Ok(false)
                } else {
                    Err(format!("{name} invalid bool value (YES/NO) : '{v}'"))
                }
            })
            .transpose()
    }

    /// The effective TCP timeout pvxs derives from `EPICS_PVA_CONN_TMO`.
    fn timeout(&self, names: &[&'static str]) -> Result<Option<Duration>, String> {
        use epics_pva_rs::config::env::{effective_tcp_timeout_secs, parse_timeout_env};
        self.pick(names)
            .map(|(name, v)| {
                parse_timeout_env(name, v)
                    .map(|t| {
                        epics_base_rs::runtime::time::duration_from_secs(
                            effective_tcp_timeout_secs(t),
                        )
                    })
                    .ok_or_else(|| format!("{name} invalid double value : '{v}'"))
            })
            .transpose()
    }

    /// A warning for each pass-through key that sets nothing, and for each
    /// entry key a pass-through key replaces.
    fn warnings(&self, entry: &str, settings: &[&[&'static str]]) -> Vec<String> {
        self.passed
            .iter()
            .filter_map(|var| {
                if let Some(key) = self.keys.get(var.as_str()) {
                    return Some(format!(
                        "Warning: {entry}key '{key}' is overridden by '{var}'"
                    ));
                }
                match settings.iter().find(|s| s.contains(&var.as_str())) {
                    None => Some(format!(
                        "Warning: {entry}key '{var}' is not implemented, ignored"
                    )),
                    Some(setting) => match self.pick(setting) {
                        Some((picked, _)) if picked != var => Some(format!(
                            "Warning: {entry}key '{var}' is overridden by '{picked}'"
                        )),
                        _ => None,
                    },
                }
            })
            .collect()
    }
}

fn yes_no_text(on: bool) -> String {
    if on { "YES" } else { "NO" }.to_string()
}

/// An omitted `autoaddrlist`: on under version 2, p4p's schema
/// (`gw.py:541`, `:613`), and off under version 1, as it always was here.
fn omitted_autoaddrlist(version: u32) -> &'static str {
    if version == 2 { "YES" } else { "NO" }
}

/// p4p's client settings (`gw.py:539-550`). Under version 2 an omitted
/// port is left to the environment, as p4p's client reads it.
fn client_defs(c: &ClientSpec, version: u32) -> Defs {
    let v1 = |port| (version != 2).then_some(port);
    let mut d = Defs::default();
    d.set(
        "EPICS_PVA_ADDR_LIST",
        "addrlist",
        c.addrlist.clone(),
        Some(""),
    );
    let auto = c.autoaddrlist.map(yes_no_text);
    let auto_default = Some(omitted_autoaddrlist(version));
    d.set(
        "EPICS_PVA_AUTO_ADDR_LIST",
        "autoaddrlist",
        auto,
        auto_default,
    );
    let bcast = c.bcastport.map(Port::text);
    d.set("EPICS_PVA_BROADCAST_PORT", "bcastport", bcast, v1("5076"));
    let server = c.serverport.map(Port::text);
    d.set("EPICS_PVA_SERVER_PORT", "serverport", server, v1("5075"));
    d.pass_through(&c.other, CLIENT_PASS_THROUGH);
    d
}

/// p4p's server settings (`gw.py:610-622`).
fn server_defs(s: &ServerSpec, version: u32) -> Defs {
    let mut d = Defs::default();
    // One server for every entry, where p4p starts one per entry and drops
    // `addrlist`: one GUID keeps beacons to `addrlist` from flapping.
    let intf = s.interface.as_ref().map(AddrList::addr_list);
    d.set(
        "EPICS_PVAS_INTF_ADDR_LIST",
        "interface",
        intf,
        Some("0.0.0.0"),
    );
    let beacon = s.addrlist.clone();
    d.set("EPICS_PVAS_BEACON_ADDR_LIST", "addrlist", beacon, Some(""));
    let auto = s.autoaddrlist.map(yes_no_text);
    d.set(
        "EPICS_PVAS_AUTO_BEACON_ADDR_LIST",
        "autoaddrlist",
        auto,
        Some(omitted_autoaddrlist(version)),
    );
    let ignore = s.ignoreaddr.as_ref().map(AddrList::addr_list);
    d.set(
        "EPICS_PVAS_IGNORE_ADDR_LIST",
        "ignoreaddr",
        ignore,
        Some(""),
    );
    d.set(
        "EPICS_PVAS_BROADCAST_PORT",
        "bcastport",
        s.bcastport.map(Port::text),
        None,
    );
    d.set(
        "EPICS_PVAS_SERVER_PORT",
        "serverport",
        s.serverport.map(Port::text),
        None,
    );
    d.pass_through(&s.other, SERVER_PASS_THROUGH);
    d
}

/// A warning for each key of `other` that is not passed through to pvxs.
fn other_key_warnings(
    entry: &str,
    other: &BTreeMap<String, serde_json::Value>,
    pass_through: Option<&str>,
) -> Vec<String> {
    other
        .keys()
        .filter(|key| !pass_through.is_some_and(|p| key.starts_with(p)))
        .map(|key| format!("Warning: {entry}unknown key '{key}', ignored"))
        .collect()
}

/// A port key: a number, or the text p4p's `str(..)` accepts in its place.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(try_from = "PortKey")]
struct Port(u16);

#[derive(Deserialize)]
#[serde(untagged, expecting = "a port number, or one in a string")]
enum PortKey {
    Number(u64),
    Text(String),
}

impl TryFrom<PortKey> for Port {
    type Error = String;

    fn try_from(key: PortKey) -> Result<Self, String> {
        let (port, given) = match key {
            PortKey::Number(port) => (port, port.to_string()),
            PortKey::Text(text) => {
                let port = epics_pva_rs::pvdata::convert::parse_to_u64(&text)
                    .map_err(|e| format!("port '{text}': {e}"))?;
                (port, text)
            }
        };
        u16::try_from(port)
            .map(Self)
            .map_err(|_| format!("port '{given}' is not in 0 to 65535"))
    }
}

impl Port {
    fn text(self) -> String {
        self.0.to_string()
    }
}

/// A server's `interface` or `ignoreaddr`: one address list string, or a
/// list of entries, as p4p's documented example gives both.
#[derive(Debug, Deserialize)]
#[serde(untagged, expecting = "a string or a list of strings")]
enum AddrList {
    One(String),
    List(Vec<String>),
}

impl AddrList {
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
    warnings.extend(other_key_warnings("", &cfg.other, None));
    for c in &cfg.clients {
        let entry = format!("client '{}': ", c.name);
        warnings.extend(client_defs(c, cfg.version).warnings(&entry, CLIENT_SETTINGS));
        warnings.extend(other_key_warnings(
            &entry,
            &c.other,
            Some(CLIENT_PASS_THROUGH),
        ));
    }
    for s in &cfg.servers {
        let entry = format!("server '{}': ", s.name);
        if s.clients.is_empty() {
            warnings.push(format!(
                "Warning: {entry}no clients, so it serves no upstream PVs"
            ));
        }
        if cfg.version <= 1 && matches!(s.interface, Some(AddrList::List(_))) {
            warnings.push(format!(
                "Warning: {entry}interface list should specify JSON scheme version 2"
            ));
        }
        warnings.extend(server_defs(s, cfg.version).warnings(&entry, SERVER_SETTINGS));
        warnings.extend(other_key_warnings(
            &entry,
            &s.other,
            Some(SERVER_PASS_THROUGH),
        ));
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
        let entry = format!("client '{}'", a.name);
        pass_through_is_text(&entry, &a.other, CLIENT_PASS_THROUGH)?;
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
        let entry = format!("server '{}'", a.name);
        pass_through_is_text(&entry, &a.other, SERVER_PASS_THROUGH)?;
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

/// A valid config and what it starts, in its order: each client, which
/// opens no socket until it is used, and each server's config, refused here
/// exactly as startup would refuse them.
struct Plan<'a> {
    cfg: &'a GatewayConfigFile,
    clients: Vec<PvaClient>,
    servers: Vec<PvaServerConfig>,
}

fn plan(cfg: &GatewayConfigFile) -> Result<Plan<'_>, String> {
    validate(cfg)?;
    let clients = cfg
        .clients
        .iter()
        .map(|c| upstream_client(c, cfg.version))
        .collect::<Result<_, _>>()?;
    let mut servers = cfg
        .servers
        .iter()
        .map(|s| downstream_config(s, cfg.version))
        .collect::<Result<Vec<_>, _>>()?;
    give_way_with_tls_ports(&cfg.servers, &mut servers)?;
    Ok(Plan {
        cfg,
        clients,
        servers,
    })
}

/// Give each server whose TLS port another listener of `servers` has, on an
/// address they share, port 0 instead: one the system picks and its search
/// replies name. The environment has one TLS port for all of them, and
/// without this the server started first takes it, even where it is the port
/// a later entry asks for, whose clients then reach the wrong server.
fn give_way_with_tls_ports(
    entries: &[ServerSpec],
    servers: &mut [PvaServerConfig],
) -> Result<(), String> {
    let shared = |a: &SocketAddr, b: &SocketAddr| {
        let wildcard = a.ip().is_unspecified() || b.ip().is_unspecified();
        a.port() != 0 && a.port() == b.port() && (a.ip() == b.ip() || wildcard)
    };
    let mut taken = Vec::new();
    let mut tls = Vec::new();
    for (entry, config) in entries.iter().zip(&*servers) {
        let listeners = |config: &PvaServerConfig| {
            config
                .tcp_listeners()
                .map_err(|e| format!("server '{}': {e}", entry.name))
        };
        let plaintext = listeners(&PvaServerConfig {
            tls: None,
            ..config.clone()
        })?;
        tls.push(listeners(config)?.split_off(plaintext.len()));
        taken.extend(plaintext);
    }
    for ((entry, config), tls) in entries.iter().zip(servers).zip(tls) {
        if tls.iter().any(|a| taken.iter().any(|b| shared(a, b))) {
            config.tls_port = 0;
            epics_base_rs::stderr_println!(
                "Warning: server '{}': another listener of this config has its TLS port, \
                 so it serves TLS on a free one",
                entry.name
            );
        } else {
            taken.extend(tls);
        }
    }
    Ok(())
}

/// pvxs takes every definition as text, and p4p fails on any other.
fn pass_through_is_text(
    entry: &str,
    other: &BTreeMap<String, serde_json::Value>,
    prefix: &str,
) -> Result<(), String> {
    match other
        .iter()
        .find(|(key, value)| key.starts_with(prefix) && !value.is_string())
    {
        Some((key, _)) => Err(format!("{entry}: key '{key}' must be a string")),
        None => Ok(()),
    }
}

/// The downstream server config for one `servers` entry: its
/// [`server_defs`] read as pvxs server `_fromDefs` reads them
/// (`config.cpp:398-436`), without the environment but for the TLS
/// settings, which no key gives; p4p's gateway server (`useenv=False`)
/// takes none of it. `EPICS_PVAS_INTF_ADDR_LIST` is a single IPv4
/// address in pva2pva's pvAccessCPP (`serverContext.cpp:122-128`), a list
/// here as in pvxs, resolved, sorted and refused exactly as the env list
/// is. An invalid port, bool or timeout is refused where pvxs logs it and
/// keeps its default.
fn downstream_config(s: &ServerSpec, version: u32) -> Result<PvaServerConfig, String> {
    let err = |e: String| format!("server '{}': {e}", s.name);
    let defs = server_defs(s, version);
    let resolve = |names: &[&'static str], port: u16| match defs.pick(names) {
        Some((_, list)) => epics_pva_rs::config::resolve_server_intf_addr_list(list, port)
            .map(Option::unwrap_or_default)
            .map_err(err),
        None => Ok(Vec::new()),
    };
    let mut config = PvaServerConfig::default();
    if let Some(port) = defs.port(SERVER_PORT).map_err(err)? {
        config.tcp_port = port;
    }
    if let Some(port) = defs.port(SERVER_BCAST_PORT).map_err(err)? {
        config.udp_port = port;
    }
    config.interfaces = resolve(SERVER_INTF, config.tcp_port)?;
    config.ignore_addrs = resolve(SERVER_IGNORE, 0)?;
    // Endpoint-preserving, so a multicast beacon target keeps its
    // `,ttl@iface`; a malformed token is dropped, as pvxs drops it.
    if let Some((_, list)) = defs.pick(SERVER_BEACON) {
        config.beacon_destinations =
            epics_pva_rs::config::parse_endpoints_with_port(list, config.udp_port);
    }
    if let Some(on) = defs.yes_no(SERVER_AUTO_BEACON).map_err(err)? {
        config.auto_beacon = on;
    }
    if let Some(timeout) = defs.timeout(CONN_TMO).map_err(err)? {
        config.idle_timeout = timeout;
        config.send_timeout = timeout;
    }
    let tls = |e: std::io::Error| err(e.to_string());
    let config = config.with_tls_env().map_err(tls)?;
    config.check_tls_is_served(true).map_err(tls)?;
    Ok(config)
}

/// The upstream client for one `clients` entry: its [`client_defs`] read
/// as pvxs client `_fromDefs` reads them (`config.cpp:552-599`) over the
/// environment the builder starts from, as p4p's client (`useenv=True`).
/// `addrlist` is the UDP SEARCH destination list on the broadcast port,
/// not TCP name servers (`gwmain.cpp:141-144`, `search_engine.rs`
/// `ClientSearchConfig`).
fn upstream_client(c: &ClientSpec, version: u32) -> Result<PvaClient, String> {
    let err = |e: String| format!("client '{}': {e}", c.name);
    let defs = client_defs(c, version);
    let mut builder = PvaClient::builder();
    let udp_port = match defs.port(CLIENT_BCAST_PORT).map_err(err)? {
        Some(port) => {
            builder = builder.broadcast_port(port);
            port
        }
        None => epics_pva_rs::config::broadcast_port(),
    };
    let tcp_port = match defs.port(CLIENT_SERVER_PORT).map_err(err)? {
        Some(port) => {
            builder = builder.server_port(port);
            port
        }
        None => epics_pva_rs::config::server_port(),
    };
    if let Some((_, list)) = defs.pick(CLIENT_ADDR_LIST) {
        builder = builder.addr_list(epics_pva_rs::config::parse_endpoints_with_port(
            list, udp_port,
        ));
    }
    if let Some((_, list)) = defs.pick(CLIENT_NAME_SERVERS) {
        builder = builder.name_servers(epics_pva_rs::config::parse_addr_list_with_port(
            list, tcp_port,
        ));
    }
    if let Some(on) = defs.yes_no(CLIENT_AUTO_ADDR_LIST).map_err(err)? {
        builder = builder.auto_addr_list(on);
    }
    if let Some(timeout) = defs.timeout(CONN_TMO).map_err(err)? {
        builder = builder.tcp_timeout(timeout);
    }
    builder.try_build().map_err(|e| err(e.to_string()))
}

/// A file key's path: absent or empty is no file, and a relative path is
/// taken from the config file's directory (p4p `readnproc`).
#[cfg(tokio_backend)]
fn server_file(key: &Option<String>, config_dir: &Path) -> Option<PathBuf> {
    key.as_deref()
        .filter(|p| !p.is_empty())
        .map(|p| config_dir.join(p))
}

/// What one server's file keys name, resolved by [`server_file`].
#[cfg(tokio_backend)]
struct ServerFiles {
    policy: GatewayPolicy,
    putlog: Option<Arc<PutLog>>,
    control_acf: Option<String>,
    control_reload_acf: Option<String>,
}

/// Read every server's `access`, `pvlist` and `control_acf` files and open
/// its put log, in `cfg.servers` order. Servers naming one put log path share
/// one writer.
#[cfg(tokio_backend)]
async fn load_server_files(
    cfg: &GatewayConfigFile,
    config_dir: &Path,
) -> Result<Vec<ServerFiles>, String> {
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
        let err = |e: &dyn std::fmt::Display| format!("server '{}': {e}", s.name);
        let files = PolicyFiles {
            access: server_file(&s.access, config_dir),
            pvlist: server_file(&s.pvlist, config_dir),
        };
        let policy = GatewayPolicy::load(files).await.map_err(|e| err(&e))?;
        let control_file = |key: &Option<String>| {
            server_file(key, config_dir)
                .filter(|_| control_prefix(s).is_some())
                .map(|path| {
                    path.into_os_string()
                        .into_string()
                        .map_err(|path| err(&format!("path {path:?} is not UTF-8")))
                })
                .transpose()
        };
        let control_acf = control_file(&s.control_acf)?;
        if let Some(path) = &control_acf {
            let files = PolicyFiles {
                access: Some(path.into()),
                pvlist: None,
            };
            GatewayPolicy::load(files)
                .await
                .map_err(|e| err(&format!("control_acf: {e}")))?;
        }
        let putlog = server_file(&s.putlog, config_dir).map(|path| {
            Arc::clone(
                putlogs
                    .entry(path.clone())
                    .or_insert_with(|| Arc::new(PutLog::new(path))),
            )
        });
        out.push(ServerFiles {
            policy,
            putlog,
            control_acf,
            control_reload_acf: control_file(&s.control_reload_acf)?,
        });
    }
    Ok(out)
}

/// The prefix of the control PVs `server` serves, if it serves them.
#[cfg(tokio_backend)]
fn control_prefix(server: &ServerSpec) -> Option<&str> {
    server.control_prefix.as_deref().filter(|p| !p.is_empty())
}

/// Build (but do not run) the multi-tenant gateway `plan` describes, with
/// `files` from [`load_server_files`].
///
/// `cleanup` / `connect` / `max_cache_entries` / `max_subscribers` are the
/// gateway-rs knobs absent from the pva2pva JSON schema; they arrive already
/// resolved against `EPICS_PVA_GW_*` env. The schema's `readOnly` /
/// `control_prefix` stay file-authoritative and are read from the file.
#[cfg(tokio_backend)]
fn build_gateway(
    reactor: &epics_base_rs::runtime::task::Reactor,
    plan: Plan<'_>,
    cleanup: Period,
    connect: Duration,
    max_cache_entries: usize,
    max_subscribers: usize,
    files: Vec<ServerFiles>,
) -> Result<MultiTenantPvaGateway, String> {
    let mut builder = MultiTenantPvaGatewayBuilder::new()
        .cleanup_interval(cleanup)
        .connect_timeout(connect)
        .max_cache_entries(max_cache_entries)
        .max_subscribers(max_subscribers);
    let cfg = plan.cfg;
    if let Some(path) = cfg.statsdb.as_deref().filter(|p| !p.is_empty()) {
        builder = builder.statsdb(path);
    }

    for (c, client) in cfg.clients.iter().zip(plan.clients) {
        builder = builder.add_upstream(c.name.clone(), Arc::new(client));
    }

    for ((s, server_config), files) in cfg.servers.iter().zip(plan.servers).zip(files) {
        let upstream_refs: Vec<&str> = s.clients.iter().map(String::as_str).collect();
        builder = builder
            .add_downstream(
                s.name.clone(),
                server_config,
                &upstream_refs,
                control_prefix(s).map(str::to_string),
            )
            // Top-level readOnly applies to every downstream (gwmain.cpp
            // sets the global `p2pReadOnly` at :117). No ACL / audit from
            // the pva2pva schema.
            .downstream_access(None, cfg.read_only, None)
            // B6: gate the writable control RPCs through the configured
            // control ACF (closed when absent); wire the `:reload`
            // default path.
            .downstream_control_acf(files.control_acf, files.control_reload_acf)
            .downstream_policy(files.policy, files.putlog)
            .downstream_get_holdoff(epics_base_rs::runtime::time::duration_from_secs(
                s.getholdoff.unwrap_or(0.0).max(0.0),
            ));
        if let Some(label) = &s.acf_client {
            builder = builder.downstream_acf_client(label.clone());
        }
        if let Some(prefix) = &s.statusprefix {
            builder = builder.downstream_status_prefix(prefix.clone());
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
    let plan = match plan(&cfg) {
        Ok(p) => p,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };
    let config_dir = path.parent().unwrap_or(Path::new(""));
    let files = match load_server_files(&cfg, config_dir).await {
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
        plan,
        cleanup,
        connect,
        max_cache_entries,
        max_subscribers,
        files,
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
        .with_writer(epics_base_rs::runtime::log::queued_stdout)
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
    /// are unchanged by this resolution, but for the TLS settings.
    fn into_flag_config(self, args: &Args) -> std::io::Result<PvaGatewayConfig> {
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
        }
        .with_tls_env()?;
        Ok(PvaGatewayConfig {
            server_config,
            cleanup_interval: self.cleanup,
            connect_timeout: self.connect,
            ..self.base
        })
    }
}

/// How long the end of the process waits for a blocking call, such as a put
/// log write, that has started.
#[cfg(tokio_backend)]
const SHUTDOWN_BOUND: Duration = Duration::from_secs(10);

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
    let runtime = match epics_base_rs::runtime::task::ioc_runtime_builder()
        .worker_threads(workers.get())
        .build()
    {
        Ok(rt) => rt,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: failed to build tokio runtime: {e}");
            return ExitCode::FAILURE;
        }
    };
    let code = runtime.block_on(async {
        tokio::select! {
            biased;
            () = shutdown_signal::recv(ShutdownSignal::Terminate) => ExitCode::SUCCESS,
            code = async_main(args) => code,
        }
    });
    // The server answers SIGTERM as well, so either arm may have ended the wait.
    let terminated = shutdown_signal::received() == Some(ShutdownSignal::Terminate);
    if terminated {
        tracing::info!("pva-gateway-rs: SIGTERM received");
    }
    runtime.shutdown_timeout(SHUTDOWN_BOUND);
    // SIGINT ends with 0, as p4p's gateway does.
    if terminated {
        shutdown_signal::exit_if_received();
    }
    code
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
    let cfg = match resolved.into_flag_config(&args) {
        Ok(c) => c,
        Err(e) => {
            epics_base_rs::stderr_println!("pva-gateway-rs: {e}");
            return ExitCode::FAILURE;
        }
    };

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
        assert_eq!(cfg.clients[0].serverport, Some(Port(5085)));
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
    fn a_status_only_server_loads_with_warnings() {
        let cfg = parse_config(
            r#"{"version":2,"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":[],"statusprefix":"sts:"}]}"#,
        )
        .expect("parse");
        validate(&cfg).expect("p4p's status-only server loads");
        assert_eq!(
            config_warnings(&cfg),
            ["Warning: server 's': no clients, so it serves no upstream PVs"]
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
                downstream_config(&cfg.servers[0], cfg.version)
                    .unwrap()
                    .interfaces,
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
        let config = downstream_config(&cfg.servers[0], cfg.version).unwrap();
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
            downstream_config(&empty.servers[0], empty.version)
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
            downstream_config(&cfg.servers[0], cfg.version)
                .unwrap()
                .interfaces,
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

    /// An omitted `autoaddrlist` is on under version 2 and off under
    /// version 1, for clients and servers; a given one wins under either.
    #[test]
    fn omitted_autoaddrlist_follows_the_version() {
        let cases = [
            (1, "", false),
            (2, "", true),
            (2, r#","autoaddrlist":false"#, false),
            (1, r#","autoaddrlist":true"#, true),
        ];
        for (version, key, on) in cases {
            let cfg = parse_config(&format!(
                r#"{{"version":{version},"clients":[{{"name":"c","provider":"pva"{key}}}],
                    "servers":[{{"name":"s","clients":["c"]{key}}}]}}"#
            ))
            .expect("parse");
            let server = downstream_config(&cfg.servers[0], version).unwrap();
            assert_eq!(server.auto_beacon, on, "version {version} {key}");
            let client = client_defs(&cfg.clients[0], version);
            assert_eq!(client.yes_no(CLIENT_AUTO_ADDR_LIST), Ok(Some(on)));
        }
    }

    /// Under version 2 an omitted client port is the environment's, as p4p's
    /// client reads it; under version 1 it stays 5076 / 5075.
    #[test]
    fn omitted_client_ports_follow_the_version() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", Some("5196")),
            ("EPICS_PVA_SERVER_PORT", Some("5195")),
        ]) {
            return;
        }
        for (version, ports) in [(1, (5076, 5075)), (2, (5196, 5195))] {
            let cfg = with_version(version);
            let client = upstream_client(&cfg.clients[0], version).unwrap();
            let config = client.config();
            assert_eq!(
                (config.udp_port, config.tcp_port),
                ports,
                "version {version}"
            );
        }
    }

    fn with_server(keys: &str) -> GatewayConfigFile {
        parse_config(&format!(
            r#"{{"version":2,"clients":[{{"name":"c","provider":"pva"}}],
                "servers":[{{"name":"s","clients":["c"],{keys}}}]}}"#
        ))
        .expect("parse")
    }

    /// `ignoreaddr` and an `EPICS_PVA*` key reach the server, and a pass-through
    /// port applies where the entry names none, as in p4p's `server_conf`.
    #[test]
    fn ignoreaddr_and_pass_through_keys_configure_the_server() {
        let cfg = with_server(
            r#""ignoreaddr":"127.0.0.9 127.0.0.8:5000",
               "EPICS_PVA_BROADCAST_PORT":"5196","EPICS_PVA_CONN_TMO":"30""#,
        );
        validate(&cfg).expect("validate");
        assert!(config_warnings(&cfg).is_empty());
        let config = downstream_config(&cfg.servers[0], cfg.version).unwrap();
        let mut ignore: Vec<_> = config.ignore_addrs.iter().map(|e| e.addr).collect();
        ignore.sort();
        assert_eq!(
            ignore,
            [
                "127.0.0.8:5000".parse().unwrap(),
                "127.0.0.9:0".parse().unwrap()
            ]
        );
        assert_eq!((config.tcp_port, config.udp_port), (5075, 5196));
        assert_eq!(config.idle_timeout, Duration::from_secs(40));
        assert_eq!(config.send_timeout, Duration::from_secs(40));

        let bad = with_server(r#""EPICS_PVA_CONN_TMO":"soon""#);
        assert_eq!(
            downstream_config(&bad.servers[0], bad.version)
                .err()
                .as_deref(),
            Some("server 's': EPICS_PVA_CONN_TMO invalid double value : 'soon'")
        );
    }

    /// p4p's documented example gives `ignoreaddr` as a list, joined as an
    /// `interface` list is, under either version.
    #[test]
    fn ignoreaddr_may_be_a_list() {
        for version in [1, 2] {
            let cfg = parse_config(&format!(
                r#"{{"version":{version},"clients":[{{"name":"c","provider":"pva"}}],
                    "servers":[{{"name":"s","clients":["c"],
                                 "ignoreaddr":["127.0.0.9","127.0.0.8:5000"]}}]}}"#
            ))
            .expect("parse");
            validate(&cfg).expect("validate");
            assert!(config_warnings(&cfg).is_empty(), "version {version}");
            let config = downstream_config(&cfg.servers[0], cfg.version).unwrap();
            let mut ignore: Vec<_> = config.ignore_addrs.iter().map(|e| e.addr).collect();
            ignore.sort();
            assert_eq!(
                ignore,
                [
                    "127.0.0.8:5000".parse().unwrap(),
                    "127.0.0.9:0".parse().unwrap()
                ],
                "version {version}"
            );
        }
        let err =
            parse_config(r#"{"version":2,"clients":[],"servers":[{"name":"s","ignoreaddr":[5]}]}"#)
                .unwrap_err();
        assert!(err.contains("a string or a list of strings"), "{err}");
    }

    /// pvxs `PickOne` takes `EPICS_PVAS_*` over `EPICS_PVA_*`, and p4p's
    /// pass-through replaces the entry's own key; either loser warns.
    #[test]
    fn a_pass_through_key_that_loses_or_replaces_a_key_warns() {
        let cfg = with_server(
            r#""addrlist":"127.0.0.1","EPICS_PVA_ADDR_LIST":"127.0.0.9",
               "serverport":5100,"EPICS_PVAS_SERVER_PORT":"5200""#,
        );
        assert_eq!(
            config_warnings(&cfg),
            [
                "Warning: server 's': key 'serverport' is overridden by \
                 'EPICS_PVAS_SERVER_PORT'",
                "Warning: server 's': key 'EPICS_PVA_ADDR_LIST' is overridden by \
                 'EPICS_PVAS_BEACON_ADDR_LIST'",
            ]
        );
        let config = downstream_config(&cfg.servers[0], cfg.version).unwrap();
        assert_eq!(config.tcp_port, 5200);
        assert_eq!(
            config
                .beacon_destinations
                .iter()
                .map(|e| e.addr)
                .collect::<Vec<_>>(),
            ["127.0.0.1:5076".parse::<SocketAddr>().unwrap()]
        );
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn pass_through_keys_configure_the_client() {
        let cfg = parse_config(
            r#"{"version":2,"clients":[{"name":"c","provider":"pva","autoaddrlist":false,
                "EPICS_PVA_NAME_SERVERS":"127.0.0.1:5999","EPICS_PVA_CONN_TMO":"3"}],
                "servers":[{"name":"s","clients":["c"]}]}"#,
        )
        .expect("parse");
        assert!(config_warnings(&cfg).is_empty());
        let config = upstream_client(&cfg.clients[0], cfg.version)
            .unwrap()
            .config();
        assert_eq!(
            config.name_servers,
            ["127.0.0.1:5999".parse::<SocketAddr>().unwrap()]
        );
        assert_eq!(config.tcp_timeout, 4.0);
    }

    /// Every key that configures nothing earns one warning.
    #[test]
    fn each_key_that_configures_nothing_warns() {
        let cfg = parse_config(
            r#"{"version":2,"statsdb":"gw.sqlite","typo":1,
                "clients":[{"name":"c","provider":"pva",
                  "EPICS_PVA_INTF_ADDR_LIST":"127.0.0.1","EPICS_PVAS_SERVER_PORT":"5"}],
                "servers":[{"name":"s","clients":["c"],"statusprefix":"sts:",
                  "EPICS_PVAS_TLS_PORT":"5986","colour":"red"}]}"#,
        )
        .expect("parse");
        validate(&cfg).expect("validate");
        assert_eq!(
            config_warnings(&cfg),
            [
                "Warning: unknown key 'typo', ignored",
                "Warning: client 'c': key 'EPICS_PVA_INTF_ADDR_LIST' is not implemented, ignored",
                "Warning: client 'c': unknown key 'EPICS_PVAS_SERVER_PORT', ignored",
                "Warning: server 's': key 'EPICS_PVAS_TLS_PORT' is not implemented, ignored",
                "Warning: server 's': unknown key 'colour', ignored",
            ]
        );
    }

    #[test]
    fn a_pass_through_key_must_be_text() {
        let cfg = with_server(r#""EPICS_PVA_CONN_TMO":30"#);
        assert_eq!(
            validate(&cfg).unwrap_err(),
            "server 's': key 'EPICS_PVA_CONN_TMO' must be a string"
        );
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
        let cfg = resolved.into_flag_config(&args).unwrap();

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

    /// gwmain.cpp:141-144 configure_client: a client `addrlist` is
    /// EPICS_PVA_ADDR_LIST, UDP SEARCH destinations on the broadcast port,
    /// not TCP name servers; a bare entry takes `bcastport`.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn client_addrlist_maps_to_udp_search_on_bcastport() {
        let cfg = parse_config(LOOPBACK).expect("parse");
        let config = upstream_client(&cfg.clients[0], cfg.version)
            .unwrap()
            .config();
        assert_eq!((config.udp_port, config.tcp_port), (5086, 5085));
        assert_eq!(config.address_list, vec![interface_ep("127.0.0.1:5086")]);
        assert!(config.name_servers.is_empty());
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
            downstream_config(&cfg.servers[0], cfg.version)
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
        let config = downstream_config(&cfg.servers[0], cfg.version).expect("config");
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
        assert_eq!(cfg.clients[0].addrlist.as_deref(), Some("1.2.3.4"));
        assert_eq!(cfg.servers[0].name, "s/*x*/");
        validate(&cfg).expect("validate");
    }

    /// p4p's `example.conf`, byte for byte (p4p 666ad49, `src/p4p/example.conf`).
    #[cfg(tokio_backend)]
    const P4P_EXAMPLE: &str = include_str!("../../tests/fixtures/p4p_example.conf");

    /// The status-only server of p4p's `example.conf` (`"clients": []`)
    /// serves the status PVs under its own prefix, `asTest` answering from
    /// its own policy. Only the sockets move to loopback: the file binds
    /// 1.2.3.4 and 5.6.7.8.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn the_p4p_example_status_only_server_serves_its_status_pvs() {
        use epics_pva_rs::nt::NTURI;
        use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue};

        let mut cfg = parse_config(P4P_EXAMPLE).expect("parse");
        validate(&cfg).expect("validate");
        assert_eq!(cfg.servers[1].name, "stserver");
        assert!(cfg.servers[1].clients.is_empty());
        for s in &mut cfg.servers {
            s.interface = Some(AddrList::One("127.0.0.1".to_owned()));
            s.addrlist = None;
            (s.serverport, s.bcastport) = (Some(Port(0)), Some(Port(0)));
        }
        let files = load_server_files(&cfg, Path::new("/nonexistent"))
            .await
            .expect("no policy file is named");
        let base = PvaGatewayConfig::default();
        let gw = build_gateway(
            &epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
            plan(&cfg).expect("plan"),
            base.cleanup_interval,
            base.connect_timeout,
            base.max_cache_entries,
            base.max_subscribers,
            files,
        )
        .expect("gateway starts");
        let client = PvaClient::builder()
            .server_addr(gw.downstream("stserver").expect("stserver").tcp_addr())
            .user("alice")
            .timeout(fact_budget::FACT_BUDGET)
            .build();

        for name in ["stsc:clients", "stsc:cache"] {
            match client.pvget(name).await.expect(name) {
                PvField::Structure(s) => assert_eq!(s.struct_id, "epics:nt/NTScalarArray:1.0"),
                other => panic!("{name}: {other:?}"),
            }
        }

        let uri = NTURI::new()
            .arg_scalar("pv", ScalarType::String)
            .arg_scalar("peer", ScalarType::String);
        let desc = uri.build();
        let mut args = uri.create();
        if let PvField::Structure(root) = &mut args
            && let Some(PvField::Structure(query)) = root.get_field_mut("query")
        {
            query.set("pv", PvField::Scalar(ScalarValue::String("ANY:PV".into())));
            query.set(
                "peer",
                PvField::Scalar(ScalarValue::String("127.0.0.1".into())),
            );
        }
        let reply = client
            .pvrpc("stsc:asTest", &desc, &args)
            .await
            .expect("asTest");
        let Some((_, PvField::Structure(permission))) = reply.into_value() else {
            panic!("asTest answers a structure");
        };
        assert_eq!(permission.struct_id, "epics:p2p/Permission:1.0");
        for (field, want) in [
            ("pv", ScalarValue::String("ANY:PV".into())),
            ("account", ScalarValue::String("alice".into())),
            ("asg", ScalarValue::String("DEFAULT".into())),
            ("asl", ScalarValue::Int(0)),
        ] {
            match permission.get_field(field) {
                Some(PvField::Scalar(v)) => assert_eq!(v, &want, "{field}"),
                other => panic!("{field}: {other:?}"),
            }
        }
    }

    /// A config without the p4p policy keys loads the empty policy and no
    /// put log: the gateway serves every name unchanged, as before the keys.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_config_without_policy_keys_loads_no_policy() {
        let cfg = parse_config(LOOPBACK).expect("parse");
        let s = &cfg.servers[0];
        assert_eq!((&s.access, &s.pvlist, &s.putlog), (&None, &None, &None));
        let files = load_server_files(&cfg, Path::new("/nonexistent"))
            .await
            .expect("no file is read");
        assert_eq!(files.len(), 1);
        assert_eq!(files[0].policy.files(), &PolicyFiles::default());
        assert!(files[0].putlog.is_none());
    }

    /// `-C` reads every client's and server's settings as startup does, so
    /// it fails a config whose pass-through value only those settings read.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn check_config_refuses_a_value_startup_refuses() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.json");
        let period = Period::new(Duration::from_secs(30)).unwrap();
        let cases = [
            ("", "", ExitCode::SUCCESS),
            ("", r#","EPICS_PVA_CONN_TMO":"soon""#, ExitCode::FAILURE),
            ("", r#","EPICS_PVAS_SERVER_PORT":"x""#, ExitCode::FAILURE),
            ("", r#","serverport":"x""#, ExitCode::FAILURE),
            (r#","bcastport":70000"#, "", ExitCode::FAILURE),
            (r#","bcastport":"70000""#, "", ExitCode::FAILURE),
            ("", r#","serverport":"65536""#, ExitCode::FAILURE),
            ("", r#","serverport":"65535""#, ExitCode::SUCCESS),
            ("", r#","serverport":"-1""#, ExitCode::FAILURE),
            (
                r#","bcastport":"5086""#,
                r#","serverport":"5085""#,
                ExitCode::SUCCESS,
            ),
            (
                r#","EPICS_PVA_AUTO_ADDR_LIST":"maybe""#,
                "",
                ExitCode::FAILURE,
            ),
        ];
        for (client, server, exit) in cases {
            std::fs::write(
                &path,
                format!(
                    r#"{{"version":2,"clients":[{{"name":"c","provider":"pva"{client}}}],
                        "servers":[{{"name":"s","clients":["c"]{server}}}]}}"#
                ),
            )
            .unwrap();
            let checked = run_from_config(&path, true, period, Duration::from_secs(5), 1, 1);
            assert_eq!(checked.await, exit, "client {client:?} server {server:?}");
        }
    }

    /// Clients take their TLS from the environment, and one whose keychain
    /// does not load could reach nothing: `-C` and startup refuse it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn check_config_refuses_a_client_keychain_that_does_not_load() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_TLS_KEYCHAIN", "/no-such-dir/client.p12"),
            ("EPICS_PVAS_TLS_KEYCHAIN", ""),
        ]) {
            return;
        }
        let cfg = with_server(r#""serverport":0"#);
        let refused = plan(&cfg).err().expect("the plan is refused");
        assert!(refused.starts_with("client 'c': "), "{refused}");
        assert!(refused.contains("/no-such-dir/client.p12"), "{refused}");

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.json");
        std::fs::write(&path, LOOPBACK).unwrap();
        let period = Period::new(Duration::from_secs(30)).unwrap();
        let checked = run_from_config(&path, true, period, Duration::from_secs(5), 1, 1);
        assert_eq!(checked.await, ExitCode::FAILURE);
    }

    /// What `--tcp-port 0 --udp-port 0` and the keys saying the same serve,
    /// with `tls_port` for TLS: nothing of the environment's addresses and
    /// timeouts.
    #[cfg(tokio_backend)]
    fn assert_servers_are_configured_but_for(tls_port: u16) {
        let args = Args::parse_from(["pva-gateway-rs", "--tcp-port", "0", "--udp-port", "0"]);
        let flags = ResolvedConfig::from_args(&args).into_flag_config(&args);
        let json = with_server(r#""serverport":0,"bcastport":0"#);
        let json = downstream_config(&json.servers[0], json.version).unwrap();
        let default = PvaServerConfig::default();
        for (config, interfaces) in [
            (flags.unwrap().server_config, vec![]),
            (json, vec![IpAddr::from([0, 0, 0, 0])]),
        ] {
            assert!(config.tls.is_none());
            assert_eq!(config.tls_port, tls_port);
            assert!(!config.disable_plaintext);
            assert_eq!(config.tls_handshake_timeout, default.tls_handshake_timeout);
            assert_eq!((config.tcp_port, config.udp_port), (0, 0));
            assert_eq!(config.bind_ip, default.bind_ip);
            let on: Vec<_> = config.interfaces.iter().map(|e| e.addr.ip()).collect();
            assert_eq!(on, interfaces);
            assert_eq!(config.ignore_addrs, default.ignore_addrs);
            assert_eq!(config.beacon_destinations, default.beacon_destinations);
            assert_eq!(config.idle_timeout, default.idle_timeout);
        }
    }

    #[cfg(tokio_backend)]
    #[test]
    fn without_a_tls_variable_a_server_is_what_its_config_says() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_IGNORE_ADDR_LIST", "127.0.0.9"),
            ("EPICS_PVA_CONN_TMO", "77"),
        ]) {
            return;
        }
        assert_servers_are_configured_but_for(PvaServerConfig::default().tls_port);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn a_server_takes_only_its_tls_from_the_environment() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_PORT", "7001"),
            ("EPICS_PVAS_IGNORE_ADDR_LIST", "127.0.0.9"),
            ("EPICS_PVA_CONN_TMO", "77"),
        ]) {
            return;
        }
        assert_servers_are_configured_but_for(7001);
    }

    /// The one TLS port the environment names goes to no server whose address
    /// has it taken by another entry's listener: a later one's `serverport`
    /// or an earlier one's TLS.
    #[test]
    fn a_tls_port_gives_way_to_the_config_s_other_listeners() {
        let keychain = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../epics-pva-rs/tests/fixtures/pkcs12/aes-sha384.p12;pw"
        );
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", keychain),
            ("EPICS_PVAS_TLS_PORT", "7001"),
        ]) {
            return;
        }
        let tls_ports = |servers: &[(&str, u16)]| -> Vec<u16> {
            let servers: Vec<_> = servers
                .iter()
                .enumerate()
                .map(|(i, (interface, port))| {
                    format!(
                        r#"{{"name":"s{i}","clients":["c"],"interface":"{interface}",
                            "serverport":{port}}}"#
                    )
                })
                .collect();
            let cfg = parse_config(&format!(
                r#"{{"version":2,"clients":[{{"name":"c","provider":"pva"}}],
                    "servers":[{}]}}"#,
                servers.join(",")
            ))
            .expect("parse");
            let plan = plan(&cfg).expect("plan");
            assert!(plan.servers.iter().all(|s| s.tls.is_some()));
            let asked: Vec<_> = cfg.servers.iter().map(|s| s.serverport).collect();
            let given: Vec<_> = plan.servers.iter().map(|s| s.tcp_port).collect();
            assert_eq!(
                given,
                asked.into_iter().map(|p| p.unwrap().0).collect::<Vec<_>>()
            );
            plan.servers.iter().map(|s| s.tls_port).collect()
        };
        for (servers, expected) in [
            (&[("127.0.0.1", 7000)][..], &[7001][..]),
            (&[("127.0.0.1", 7001)], &[7001]),
            (&[("127.0.0.1", 7000), ("127.0.0.1", 7001)], &[0, 7001]),
            (&[("127.0.0.1", 7001), ("127.0.0.1", 7000)], &[7001, 0]),
            (&[("127.0.0.1", 7000), ("127.0.0.2", 7001)], &[7001, 7001]),
            (&[("0.0.0.0", 7000), ("127.0.0.2", 7001)], &[0, 7001]),
            (&[("127.0.0.1", 7000), ("0.0.0.0", 7001)], &[0, 7001]),
            (&[("127.0.0.1", 7000), ("127.0.0.1", 7002)], &[7001, 0]),
            (&[("127.0.0.1", 7000), ("127.0.0.2", 7002)], &[7001, 7001]),
            // A plaintext listener of the server's own serves TLS too.
            (&[("127.0.0.1:7000 127.0.0.2:7001", 7000)], &[7001]),
            (&[("127.0.0.1:7001 127.0.0.2", 7000)], &[7001]),
            (
                &[("127.0.0.1", 7000), ("127.0.0.1 127.0.0.2:7001", 7002)],
                &[7001, 0],
            ),
            // A wildcard's own port is not used.
            (&[("0.0.0.0:7001", 7000), ("127.0.0.1", 7001)], &[0, 7001]),
            (&[("0.0.0.0:7002", 7001)], &[7001]),
            // An entry without a port takes `serverport`, not its neighbour's.
            (
                &[("127.0.0.2", 7000), ("127.0.0.1:7100 127.0.0.2", 7001)],
                &[0, 7001],
            ),
            // A wildcard takes its neighbour's, not `serverport`.
            (&[("127.0.0.1:7001 0.0.0.0", 7000)], &[7001]),
            // A multicast entry listens on the wildcard or its interface.
            (&[("224.0.1.1", 7000), ("127.0.0.1", 7001)], &[0, 7001]),
            (&[("127.0.0.2:7100 224.0.1.1@127.0.0.1", 7001)], &[7001]),
            (
                &[("127.0.0.2", 7000), ("224.0.1.1@127.0.0.1", 7001)],
                &[7001, 7001],
            ),
        ] {
            assert_eq!(tls_ports(servers), expected, "{servers:?}");
        }
    }

    /// The check refuses an interface that startup cannot listen on.
    #[test]
    fn plan_refuses_a_multicast_interface_this_host_does_not_have() {
        let cfg = parse_config(
            r#"{"version":2,"clients":[{"name":"c","provider":"pva"}],
                "servers":[{"name":"s","clients":["c"],
                    "interface":"224.0.1.1@no-such-nic"}]}"#,
        )
        .expect("parse");
        let refused = plan(&cfg).err().expect("refused");
        assert!(refused.starts_with("server 's': "), "{refused}");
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
        let files = load_server_files(&cfg, dir.path()).await.expect("load");
        assert_eq!(
            files[0].policy.files(),
            &PolicyFiles {
                access: Some(dir.path().join("gw.acf")),
                pvlist: Some(dir.path().join("gw.pvlist")),
            }
        );
        assert_eq!(files[1].policy.files(), &PolicyFiles::default());
        let (a, b) = (files[0].putlog.as_ref(), files[1].putlog.as_ref());
        assert!(Arc::ptr_eq(a.unwrap(), b.unwrap()));
        assert_eq!(a.unwrap().path(), &dir.path().join("put.log"));
    }

    /// `-C` and startup read a relative `control_acf` from the config file's
    /// directory, and refuse one that is missing or does not parse. Neither
    /// reads it for a server without control PVs.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn check_config_reads_the_control_acf_startup_reads() {
        let dir = tempfile::tempdir().unwrap();
        let acf = "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n";
        std::fs::write(dir.path().join("control.acf"), acf).unwrap();
        std::fs::write(dir.path().join("broken.acf"), "ASG(DEFAULT) {").unwrap();
        let path = dir.path().join("gw.json");
        let period = Period::new(Duration::from_secs(30)).unwrap();
        for (keys, accepted) in [
            (r#""control_prefix":"gw","control_acf":"control.acf""#, true),
            (
                r#""control_prefix":"gw","control_acf":"missing.acf""#,
                false,
            ),
            (r#""control_prefix":"gw","control_acf":"broken.acf""#, false),
            (r#""control_acf":"missing.acf""#, true),
        ] {
            let text = format!(
                r#"{{"version":1,"clients":[{{"name":"c","provider":"pva","addrlist":"127.0.0.1",
                    "autoaddrlist":false}}],"servers":[{{"name":"s","clients":["c"],
                    "interface":"127.0.0.1","addrlist":"127.0.0.1","autoaddrlist":false,
                    "serverport":0,"bcastport":0,{keys}}}]}}"#
            );
            std::fs::write(&path, &text).unwrap();
            let checked = run_from_config(&path, true, period, Duration::from_secs(5), 1, 1).await;
            assert_eq!(checked == ExitCode::SUCCESS, accepted, "-C with {keys}");

            let cfg = parse_config(&text).unwrap();
            let started = match load_server_files(&cfg, dir.path()).await {
                Ok(files) => build_gateway(
                    &epics_base_rs::runtime::task::Reactor::current().unwrap(),
                    plan(&cfg).unwrap(),
                    period,
                    Duration::from_secs(5),
                    1,
                    1,
                    files,
                )
                .map(|gw| gw.stop_all()),
                Err(e) => Err(e),
            };
            assert_eq!(started.is_ok(), accepted, "start with {keys}: {started:?}");
        }
    }

    /// The `:reload` RPC's default ACF path resolves as `access` does.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn control_reload_acf_resolves_from_the_config_dir() {
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"c","provider":"pva"}],
                "servers":[
                  {"name":"a","clients":["c"],"control_prefix":"gw","control_reload_acf":"r.acf"},
                  {"name":"b","clients":["c"],"control_prefix":"gw","control_reload_acf":"/r.acf"},
                  {"name":"c","clients":["c"],"control_prefix":"gw","control_reload_acf":""}]}"#,
        )
        .expect("parse");
        let files = load_server_files(&cfg, Path::new("/etc/gw")).await;
        let reload: Vec<Option<String>> = files
            .expect("load")
            .into_iter()
            .map(|f| f.control_reload_acf)
            .collect();
        assert_eq!(
            reload,
            [Some("/etc/gw/r.acf".into()), Some("/r.acf".into()), None]
        );
    }

    /// p4p serves the status PVs whenever a server has `statusprefix`, so
    /// an empty one serves them unprefixed and only a missing key does not.
    #[test]
    fn statusprefix_is_served_when_present_even_empty() {
        let cfg = parse_config(
            r#"{"version":1,
                "clients":[{"name":"c","provider":"pva"}],
                "servers":[
                  {"name":"a","clients":["c"],"statusprefix":"GW:"},
                  {"name":"b","clients":["c"],"statusprefix":""},
                  {"name":"c","clients":["c"]}]}"#,
        )
        .expect("parse");
        let prefixes: Vec<Option<&str>> = cfg
            .servers
            .iter()
            .map(|s| s.statusprefix.as_deref())
            .collect();
        assert_eq!(prefixes, [Some("GW:"), Some(""), None]);
    }

    #[test]
    fn strip_comments_preserves_newlines_for_error_positions() {
        // Stripped bytes become spaces, newlines are kept, so a `serde_json`
        // error still points at the right source line.
        let stripped = strip_json_comments("// a\n// bb\n\"x\"");
        assert_eq!(stripped, "    \n     \n\"x\"");
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
