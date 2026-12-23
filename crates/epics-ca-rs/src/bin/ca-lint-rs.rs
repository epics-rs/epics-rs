//! Static configuration linter for EPICS Channel Access deployments.
//!
//! Catches the kinds of mistakes that traditionally land at the
//! operator at 3 a.m.: a typo'd `EPICS_CAS_ATUO_BEACON_ADDR_LIST`, a
//! `.db` that declares `MOTOR:VAL` as two record types, an `.acf` referencing a
//! HAG that was renamed in the previous PR. None of these are syntax
//! errors libca catches; they happen quietly and surface as
//! mysterious connection failures hours later.
//!
//! Usage:
//! ```bash
//! ca-lint-rs --env                                # check EPICS_CA*
//! ca-lint-rs --db path/motor.db --db path/bpm.db  # check DB files
//! ca-lint-rs --acf path/site.acf                  # check ACF
//! ca-lint-rs --env --db x.db --acf y.acf          # everything
//! ```
//!
//! Exit code: 0 on no issues, 1 on warnings, 2 on errors.

use clap::Parser;
use epics_base_rs::runtime::env_table::ENV_PARAM_LIST;
use epics_base_rs::runtime::stdlib::epics_parse_double;
use std::collections::{HashMap, HashSet};

#[derive(Parser)]
#[command(name = "ca-lint-rs")]
struct Args {
    /// Check `EPICS_CA*` / `EPICS_CAS*` environment variables.
    #[arg(long)]
    env: bool,

    /// One or more .db files to lint.
    #[arg(long = "db", value_name = "FILE")]
    db: Vec<String>,

    /// One or more .acf files to lint.
    #[arg(long = "acf", value_name = "FILE")]
    acf: Vec<String>,

    /// Macro substitution `KEY=VALUE` for DB parsing. Repeatable.
    #[arg(long = "macro", short = 'm', value_name = "KEY=VALUE")]
    macros: Vec<String>,
}

#[derive(Debug)]
enum Issue {
    Warn(String),
    Error(String),
}

impl Issue {
    fn print(&self) {
        match self {
            Issue::Warn(s) => epics_libcom_rs::epics_println!("warning: {s}"),
            Issue::Error(s) => epics_libcom_rs::epics_println!("error: {s}"),
        }
    }
}

/// The `EPICS_CA*` variables this workspace reads beside the ones EPICS Base
/// declares, which [`ENV_PARAM_LIST`] holds.
const RUST_ENV: &[&str] = &[
    "EPICS_CA_BEACON_REQUIRE_SIGNED",
    "EPICS_CA_DISCOVERY",
    "EPICS_CA_DNS_REFRESH_SECS",
    "EPICS_CA_JSON_PUT_LOG_ADDR",
    "EPICS_CA_MONITOR_QUEUE",
    "EPICS_CA_NAMESERVER_QUEUE_DEPTH",
    "EPICS_CA_PUT_LOG_ADDR",
    "EPICS_CA_RS_CHAOS",
    "EPICS_CA_TLS_CLIENT_CERT",
    "EPICS_CA_TLS_CLIENT_KEY",
    "EPICS_CA_TLS_HANDSHAKE_TMO",
    "EPICS_CA_TLS_ROOTS_FILE",
    "EPICS_CA_TLS_SERVER_NAME",
    "EPICS_CA_TLS_SNI_MAP",
    "EPICS_CA_USE_SHELL_VARS",
    "EPICS_CAS_AUDIT",
    "EPICS_CAS_AUDIT_FILE",
    "EPICS_CAS_DRAIN_GRACE_SECS",
    "EPICS_CAS_INACTIVITY_TMO",
    "EPICS_CAS_INTROSPECTION_ADDR",
    "EPICS_CAS_MAX_CHANNELS",
    "EPICS_CAS_MAX_EVENTS_PER_CHAN",
    "EPICS_CAS_MAX_SUBSCRIBERS_PER_PV",
    "EPICS_CAS_MAX_SUBS_PER_CHAN",
    "EPICS_CAS_RATE_LIMIT_BURST",
    "EPICS_CAS_RATE_LIMIT_MSGS_PER_SEC",
    "EPICS_CAS_RATE_LIMIT_STRIKES",
    "EPICS_CAS_SEND_TMO",
    "EPICS_CAS_TLS_CERT_FILE",
    "EPICS_CAS_TLS_CLIENT_CA_FILE",
    "EPICS_CAS_TLS_HANDSHAKE_TMO",
    "EPICS_CAS_TLS_KEY_FILE",
    "EPICS_CAS_TLS_MODE",
    "EPICS_CAS_UDP_SEARCH_RATE_LIMIT",
];

fn lint_env(issues: &mut Vec<Issue>) {
    let known: HashSet<&str> = ENV_PARAM_LIST
        .iter()
        .map(|p| p.name())
        .chain(RUST_ENV.iter().copied())
        .collect();
    // `vars()` panics on an entry that is not UTF-8.
    for (k, v) in std::env::vars_os() {
        let (k, v) = (k.to_string_lossy(), v.to_string_lossy());
        if !(k.starts_with("EPICS_CA") || k.starts_with("EPICS_CAS")) {
            continue;
        }
        if !known.contains(k.as_ref()) {
            issues.push(Issue::Warn(format!(
                "{k} is not a recognized EPICS env var (typo? new since this lint?)",
            )));
            continue;
        }
        match k.as_ref() {
            "EPICS_CA_ADDR_LIST" => {
                for tok in v.split_whitespace() {
                    if !tok.contains(|c: char| c == '.' || c.is_alphabetic()) {
                        issues.push(Issue::Warn(format!(
                            "EPICS_CA_ADDR_LIST entry {tok:?} looks like neither an IP address nor a host name",
                        )));
                    }
                }
            }
            "EPICS_CA_CONN_TMO" if epics_parse_double(&v).is_err() => {
                issues.push(Issue::Error(format!("{k}={v:?} is not a number")));
            }
            _ => {}
        }
    }
}

fn lint_db_file(path: &str, macros: &HashMap<String, String>, issues: &mut Vec<Issue>) {
    use epics_base_rs::server::db_loader;
    let cfg = db_loader::DbLoadConfig::default();
    let recs = match db_loader::parse_db_file(std::path::Path::new(path), macros, &cfg) {
        Ok(r) => r,
        Err(e) => {
            issues.push(Issue::Error(format!("{path}: parse failed: {e}")));
            return;
        }
    };
    let mut types: HashMap<epics_base_rs::types::RecordName, &str> = HashMap::new();
    for (i, r) in recs.iter().enumerate() {
        // The loader merges a second block of the same type into the record,
        // as it does a `*` block, and a `#` block deletes the record.
        match r.record_type.as_str() {
            "*" => {}
            "#" => {
                types.remove(&r.name);
            }
            this => match types.get(&r.name) {
                Some(first) if *first != this => issues.push(Issue::Error(format!(
                    "{path}: record {:?} is declared as {first} and again as {this}",
                    r.name
                ))),
                Some(_) => {}
                None => {
                    types.insert(r.name.clone(), this);
                }
            },
        }
        if r.name.is_empty() {
            issues.push(Issue::Error(format!(
                "{path}: record {i} has an empty name"
            )));
        }
        // Distinguish "unsubstituted macro" (loud, common cause of bugs)
        // from generic odd-character warnings.
        if r.name.windows(2).any(|w| w == b"$(") {
            issues.push(Issue::Warn(format!(
                "{path}: record name {:?} contains unsubstituted macro — pass macros via --macro KEY=VALUE",
                r.name
            )));
        } else {
            for c in r.name.to_str_lossy().chars() {
                if !(c.is_ascii_alphanumeric() || "_-+:[]<>;{}".contains(c)) {
                    issues.push(Issue::Warn(format!(
                        "{path}: record name {:?} contains unusual character {c:?}",
                        r.name
                    )));
                    break;
                }
            }
        }
    }
    epics_libcom_rs::epics_println!("{path}: parsed {} record(s)", recs.len());
}

fn lint_acf_file(path: &str, issues: &mut Vec<Issue>) {
    use epics_base_rs::server::access_security;
    let content = match std::fs::read(path) {
        Ok(s) => s,
        Err(e) => {
            issues.push(Issue::Error(format!("{path}: cannot read: {e}")));
            return;
        }
    };
    let cfg = match access_security::parse_acf(&content) {
        Ok(c) => c,
        Err(e) => {
            issues.push(Issue::Error(format!("{path}: parse failed: {e}")));
            return;
        }
    };
    epics_libcom_rs::epics_println!(
        "{path}: parsed {} UAG, {} HAG, {} ASG",
        cfg.uag.len(),
        cfg.hag.len(),
        cfg.asg.len(),
    );
    // The parser adds an empty DEFAULT to a file that has none.
    if cfg
        .asg
        .get(b"DEFAULT".as_slice())
        .is_none_or(|asg| asg.rules.is_empty())
    {
        issues.push(Issue::Warn(format!(
            "{path}: ASG DEFAULT has no RULE — records without an ASG of their own cannot be read or written",
        )));
    }
    // Cross-check: every UAG/HAG referenced in any rule must be defined.
    let shown = |name: &[u8]| String::from_utf8_lossy(name).into_owned();
    let known_uag: HashSet<&[u8]> = cfg.uag.keys().map(Vec::as_slice).collect();
    let known_hag: HashSet<&[u8]> = cfg.hag.keys().map(Vec::as_slice).collect();
    for (asg_name, asg) in &cfg.asg {
        let asg_name = shown(asg_name);
        for (i, rule) in asg.rules.iter().enumerate() {
            for u in &rule.uag {
                if !known_uag.contains(u.as_slice()) {
                    issues.push(Issue::Error(format!(
                        "{path}: ASG {asg_name:?} rule {i} references undefined UAG {:?}",
                        shown(u)
                    )));
                }
            }
            for h in &rule.hag {
                if !known_hag.contains(h.as_slice()) {
                    issues.push(Issue::Error(format!(
                        "{path}: ASG {asg_name:?} rule {i} references undefined HAG {:?}",
                        shown(h)
                    )));
                }
            }
        }
    }
    // Reverse: warn on UAG/HAG that no rule references (probably stale).
    let mut used_uag: HashSet<&[u8]> = HashSet::new();
    let mut used_hag: HashSet<&[u8]> = HashSet::new();
    for asg in cfg.asg.values() {
        for rule in &asg.rules {
            for u in &rule.uag {
                used_uag.insert(u);
            }
            for h in &rule.hag {
                used_hag.insert(h);
            }
        }
    }
    for u in known_uag.difference(&used_uag) {
        issues.push(Issue::Warn(format!(
            "{path}: UAG {:?} defined but unused",
            shown(u)
        )));
    }
    for h in known_hag.difference(&used_hag) {
        issues.push(Issue::Warn(format!(
            "{path}: HAG {:?} defined but unused",
            shown(h)
        )));
    }
}

fn main() {
    let args = Args::parse();
    let did_anything = args.env || !args.db.is_empty() || !args.acf.is_empty();
    if !did_anything {
        epics_libcom_rs::stderr_println!(
            "ca-lint-rs: nothing to do — pass --env, --db FILE, and/or --acf FILE.\n\
             See `ca-lint-rs --help`."
        );
        std::process::exit(2);
    }
    let mut issues: Vec<Issue> = Vec::new();
    if args.env {
        lint_env(&mut issues);
    }
    let mut macros: HashMap<String, String> = HashMap::new();
    for kv in &args.macros {
        if let Some((k, v)) = kv.split_once('=') {
            macros.insert(k.trim().to_string(), v.trim().to_string());
        } else {
            epics_libcom_rs::stderr_println!(
                "warning: --macro expects KEY=VALUE, got {kv:?}; skipping"
            );
        }
    }
    for db in &args.db {
        lint_db_file(db, &macros, &mut issues);
    }
    for acf in &args.acf {
        lint_acf_file(acf, &mut issues);
    }
    let mut warns = 0;
    let mut errs = 0;
    for i in &issues {
        i.print();
        match i {
            Issue::Warn(_) => warns += 1,
            Issue::Error(_) => errs += 1,
        }
    }
    epics_libcom_rs::epics_println!("ca-lint-rs: {errs} error(s), {warns} warning(s)");
    if errs > 0 {
        std::process::exit(2);
    }
    if warns > 0 {
        std::process::exit(1);
    }
}
