//! Helpers shared across the PVA command-line binaries (`pvget`,
//! `pvput`, `pvmonitor`, `pvinfo`, `pvcall`, `pvlist`, `pvxvct`,
//! `mshim`): timeout parsing, the `-v` effective-config diagnostic,
//! and the `-V` version-information text.

use std::time::Duration;

use epics_libcom_rs::runtime::getopt::{Getopt, HasArg, OptName};

/// Parse the command line, exiting the way the C tools exit.
///
/// clap's own `Error::exit` uses 2 for a usage error. No pvAccess tool
/// does: `getopt`'s three failure arms all `return 1`
/// (`pvget.cpp:340,357,362,365`, `pvput.cpp:342,351,356,359`), and `-h`
/// / `-V` `return 0` (`pvget.cpp:283,300`). Measured on the built
/// binaries: `pvget -Z` exits 1. clap already routes help and version to
/// stdout and errors to stderr, and `use_stderr()` is exactly that
/// split, so only the code is ours.
pub fn parse_or_exit<T: clap::Parser>() -> T {
    parse_or_exit_styled(UsageErrorStyle::PvTools)
}

/// Which upstream family a tool's usage errors follow. Both exit 1;
/// they differ in whether upstream has a message worth reproducing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsageErrorStyle {
    /// The pvAccess `pvtoolsSrc` family (`pvget`, `pvput`, `pvinfo`,
    /// `pvlist`, `pvcall`, and the monitor mode of `pvget`), whose two
    /// fixed lines `c_option_error` reproduces.
    PvTools,
    /// The pvxs `tools` family (`mshim`, `pvxvct`). Their message is
    /// NOT reproduced: their `getopt` optstring has no leading `:`, so
    /// the `default:` arm runs with `opt == '?'` and
    /// `std::cerr<<char(opt)` prints a literal `?` where the code means
    /// to print the offending letter (`tools/mshim.cpp:271-274`,
    /// `tools/pvxvct.cpp:140-144`). clap's message is kept; only the
    /// exit code is upstream's.
    Pvxs,
}

/// [`parse_or_exit`] for a tool that follows a different upstream
/// family — see [`UsageErrorStyle`].
pub fn parse_or_exit_styled<T: clap::Parser>(style: UsageErrorStyle) -> T {
    let cmd = <T as clap::CommandFactory>::command();
    let argv: Vec<std::ffi::OsString> = std::env::args_os().collect();
    let argv = getopt(&cmd).respell(&argv);
    match T::try_parse_from(&argv) {
        Ok(args) => args,
        Err(e) => {
            match (style == UsageErrorStyle::PvTools)
                .then(|| c_option_error(&e, &cmd, &argv))
                .flatten()
            {
                Some(msg) => epics_libcom_rs::stderr_print!("{msg}"),
                None => {
                    let _ = e.print();
                }
            }
            exit_as_c(e.use_stderr())
        }
    }
}

/// Report a command line the parser accepted and the tool cannot use, and
/// exit as [`parse_or_exit`] does for one it refuses.
pub fn usage_error(message: impl std::fmt::Display) -> ! {
    epics_libcom_rs::stderr_println!("{message}");
    exit_as_c(true)
}

fn exit_as_c(refused: bool) -> ! {
    std::process::exit(i32::from(refused))
}

/// The options of `cmd` as `getopt` knows them.
///
/// A command whose values trail the PV name is C's
/// `putenv("POSIXLY_CORRECT=")` (`pvput.cpp:274`): the values may begin
/// with `-`.
fn getopt(cmd: &clap::Command) -> Getopt<impl Fn(OptName<'_>) -> Option<HasArg>> {
    Getopt {
        has_arg: |name: OptName<'_>| {
            cmd.get_arguments()
                .find(|a| match name {
                    OptName::Short(letter) => a.get_short() == Some(letter),
                    OptName::Long(name) => a.get_long() == Some(name),
                })
                .map(|a| {
                    if a.get_action().takes_values() {
                        HasArg::Required
                    } else {
                        HasArg::No
                    }
                })
        },
        posixly_correct: cmd
            .get_positionals()
            .any(clap::Arg::is_trailing_var_arg_set),
    }
}

/// C's wording for the two `getopt` failures every pvAccess tool
/// answers itself, or `None` when C has no such answer and clap's own
/// message stands.
///
/// `getopt` is given a leading-`:` optstring (`pvget.cpp:279`), so it
/// reports an unknown letter as `'?'` and a letter whose argument is
/// missing as `':'`, and each arm prints one fixed line naming the
/// letter and the tool (`pvget.cpp:353-362`; identically in
/// `pvput.cpp:349-356`, `pvinfo.cpp:152-159`, `pvlist.cpp:571-578`,
/// `pvcall.cpp:156-163`). clap's text says neither.
///
/// The letter comes from clap's `InvalidArg` context, which names the
/// offending option in its CANONICAL spelling plus a value placeholder
/// — the long form whenever the option has one, whichever form was
/// typed. C only ever has the letter, and every long form here is a
/// port addition on top of a C short option, so a canonical long is
/// mapped back through the command's own argument table. `argv`
/// decides between the two spellings: naming `-F` to someone who typed
/// `--format` would name an option they never used, so a long
/// invocation keeps clap's message. So does an option with no short
/// form at all, and so does any long that `getopt` would never have
/// seen as an option in the first place (it takes `--anything` as the
/// end of options).
fn c_option_error(
    err: &clap::Error,
    cmd: &clap::Command,
    argv: &[std::ffi::OsString],
) -> Option<String> {
    use clap::error::{ContextKind, ContextValue, ErrorKind};

    let ContextValue::String(invalid_arg) = err.get(ContextKind::InvalidArg)? else {
        return None;
    };
    let letter = short_form(invalid_arg.split_whitespace().next()?, cmd, argv)?;
    let exec = cmd.get_name();

    match err.kind() {
        ErrorKind::UnknownArgument => Some(format!(
            "Unrecognized option: '-{letter}'. ('{exec} -h' for help.)\n"
        )),
        // clap folds "no value supplied" into `InvalidValue` with an
        // empty value (`clap_builder/src/error/format.rs:208-221`).
        ErrorKind::InvalidValue if matches!(err.get(ContextKind::InvalidValue), Some(ContextValue::String(v)) if v.is_empty()) => {
            Some(format!(
                "Option '-{letter}' requires an argument. ('{exec} -h' for help.)\n"
            ))
        }
        _ => None,
    }
}

/// The short letter `token` stands for, when the command line used the
/// short spelling. `None` for a long invocation, a long-only option,
/// and anything that is not an option token.
fn short_form(token: &str, cmd: &clap::Command, argv: &[std::ffi::OsString]) -> Option<char> {
    if let Some(long) = token.strip_prefix("--") {
        let short = cmd
            .get_arguments()
            .find(|a| a.get_long() == Some(long))?
            .get_short()?;
        // `--long`, `--long=value`; a prefix abbreviation is clap-only
        // and reads as a long invocation either way.
        let typed_long = argv.iter().filter_map(|a| a.to_str()).any(|a| {
            let Some(spelling) = a.strip_prefix("--") else {
                return false;
            };
            let spelling = spelling.split('=').next().unwrap_or(spelling);
            !spelling.is_empty() && long.starts_with(spelling)
        });
        return (!typed_long).then_some(short);
    }
    let mut letters = token.strip_prefix('-')?.chars();
    let letter = letters.next()?;
    letters.next().is_none().then_some(letter)
}

/// The client a tool runs on. Exits with 1 when the environment names a TLS
/// keychain that cannot be loaded, whatever the tool does with the errors of
/// its single operations.
#[cfg(feature = "client")]
pub fn client_or_exit(
    builder: crate::client_native::context::PvaClientBuilder,
) -> crate::client_native::context::PvaClient {
    builder.try_build().unwrap_or_else(|e| {
        epics_libcom_rs::stderr_println!("{e}");
        std::process::exit(1);
    })
}

/// Default PVA CLI timeout in seconds when a user-supplied `-w`
/// is missing or not a number. Matches `pvget-rs` default of 5.0 s
/// (epics-base `pvget` likewise defaults to 5 s, vs CA tools' 1 s).
pub const DEFAULT_CLI_TIMEOUT_SECS: f64 = 5.0;

/// Convert a user-supplied timeout (CLI `-w`) into a
/// `std::time::Duration`: any NaN or non-positive value is
/// [`DEFAULT_CLI_TIMEOUT_SECS`], and an infinite one never expires.
pub fn timeout_duration(secs: f64) -> Duration {
    let s = if secs > 0.0 {
        secs
    } else {
        DEFAULT_CLI_TIMEOUT_SECS
    };
    secs_to_duration(s)
}

/// The single owner of every `-w` second → [`Duration`] conversion in the
/// CLI helpers. `Duration::from_secs_f64` panics above `u64::MAX` seconds,
/// which the `> 0.0` guard each helper applies lets through. pvxs's tools
/// hand `-w` to `epicsEvent::wait(double)`, which simply blocks for a
/// duration no run will outlive, so an out-of-range or infinite `-w`
/// saturates to the runtime's one "never",
/// [`epics_libcom_rs::runtime::time::FAR_FUTURE`] (~30 years), rather than
/// panicking. Values the callers have already rejected (NaN, negative)
/// never reach this function.
fn secs_to_duration(secs: f64) -> Duration {
    epics_libcom_rs::runtime::time::duration_from_secs(secs)
}

/// CLI `-w` timeout policy for tools whose pvxs semantics treat a
/// non-positive `-w` as **no deadline** rather than the 5 s clamp of
/// [`timeout_duration`].
///
/// pvxs `-w 0` does not mean one thing across the tools, so a single
/// duration-valued helper cannot serve all of them. `pvxlist` documents
/// `-w 0` as "disables timeout" and waits with `done.wait()` (no
/// deadline) in BOTH discovery and query mode
/// (`tools/list.cpp:55-58,154-203`). This type names that regime so a
/// tool derives one consistent policy from `-w` and applies it
/// identically in every mode, instead of one mode treating `-w 0` as
/// no-deadline while another clamps it to 5 s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeoutPolicy {
    /// A bounded operation deadline.
    Finite(Duration),
    /// No deadline — wait until the operation completes or the user
    /// interrupts.
    Forever,
}

impl TimeoutPolicy {
    /// `pvxlist`'s `-w` rule: a finite, strictly-positive value is a
    /// bounded deadline; `0`, a negative, or a non-finite value
    /// (NaN/±Inf) is "no timeout" (`tools/list.cpp:55-58,154-203`). This
    /// is the no-timeout-on-zero regime — the inverse of `pvxcall`'s
    /// immediate-on-zero and distinct from the 5 s clamp
    /// ([`timeout_duration`]).
    pub fn wait_or_forever(secs: f64) -> Self {
        if secs.is_finite() && secs > 0.0 {
            TimeoutPolicy::Finite(secs_to_duration(secs))
        } else {
            TimeoutPolicy::Forever
        }
    }

    /// The bounded wait duration, or `None` for [`TimeoutPolicy::Forever`].
    /// A discovery loop maps this to an `Option<Instant>` deadline so
    /// `Forever` becomes a genuinely unbounded receive wait.
    pub fn finite_duration(self) -> Option<Duration> {
        match self {
            TimeoutPolicy::Finite(d) => Some(d),
            TimeoutPolicy::Forever => None,
        }
    }

    /// The operation timeout to hand the Duration-based client builder.
    /// `-w 0` ("no timeout") cannot be a truly unbounded wait there
    /// (`client::PvaClient`'s `timeout` takes a `Duration`, fed to
    /// `tokio::time::timeout`), so `Forever` maps to the runtime's one
    /// "never", [`epics_libcom_rs::runtime::time::FAR_FUTURE`]. Matches
    /// pvxs `pvxlist`'s `done.wait()` (`tools/list.cpp:154-203`).
    pub fn op_timeout(self) -> Duration {
        match self {
            TimeoutPolicy::Finite(d) => d,
            TimeoutPolicy::Forever => epics_libcom_rs::runtime::time::FAR_FUTURE,
        }
    }
}

/// The `done.wait(timeout)` `-w` rule shared by every pvxs tool that
/// waits on an `epicsEvent` for operation completion (`pvxget`, `pvxput`,
/// `pvxinfo`, `pvxcall`) — distinct from both [`timeout_duration`] (the
/// 5 s clamp) and [`TimeoutPolicy::wait_or_forever`] (no-timeout-on-zero).
///
/// Those tools parse `-w` into a `double timeout` and, after issuing the
/// operation, wait with `done.wait(timeout)` (`tools/get.cpp:72,132`,
/// `tools/put.cpp:64,153`, `tools/info.cpp:66,112`,
/// `tools/call.cpp:44-65,150-155`). EPICS `epicsEvent::wait(double)`
/// treats a timeout of zero or less as `tryWait()` — a non-blocking poll
/// that returns immediately (`libcom/src/osi/epicsEvent.h:101-107,
/// 192-201`). So `-w 0` on any of them is an immediate completion poll,
/// neither a 5 s wait (the prior `timeout_duration` behavior) nor
/// pvxlist's no-deadline wait.
///
/// Maps a strictly-positive `-w` to that duration, an infinite one to no
/// deadline, and any NaN or non-positive value to `Duration::ZERO`, which
/// the client operation path (`tokio::time::timeout`) treats as an immediate
/// timeout — the `tryWait()` analogue.
pub fn wait_timeout_duration(secs: f64) -> Duration {
    if secs > 0.0 {
        secs_to_duration(secs)
    } else {
        Duration::ZERO
    }
}

/// What `-M` selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputMode {
    Raw,
    Nt,
    Json,
}

impl OutputMode {
    /// `-M`'s argument as `pvget` takes it (`pvget.cpp:305-316`): a mode it
    /// does not know is reported on stderr and read as `raw`.
    pub fn from_option(arg: &str) -> Self {
        match arg {
            "raw" => OutputMode::Raw,
            "nt" => OutputMode::Nt,
            "json" => OutputMode::Json,
            _ => {
                epics_libcom_rs::stderr_println!("Unknown output mode '{arg}'");
                OutputMode::Raw
            }
        }
    }
}

/// The shared `-V` / `--version` text for the PVA CLI tools, the
/// analogue of pvxs `version_information` (`src/describe.cpp:135-140`).
///
/// pvxs routes every tool's `-V` through
/// `std::cout << pvxs::version_information; return 0;`
/// (`tools/get.cpp:62-64`, `put.cpp:55`, `list.cpp:75-82`,
/// `monitor.cpp:63`, `call.cpp:55`, …), which prints the PVXS library
/// version, the EPICS Base version string (`EPICS_VERSION_STRING`,
/// `src/describe.cpp:138`), and the libevent version — the
/// protocol/toolchain stack an operator pastes into a bug report.
/// Clap's generated `--version` reports only `<binary> <crate-version>`,
/// losing that dependency context.
///
/// The Rust analogue reports the three facts the linked libraries know
/// at compile time without a build script:
///   - the `epics-pva-rs` crate version (the PVA implementation, the
///     PVXS analogue),
///   - the EPICS Base release the port targets
///     ([`epics_base_rs::EPICS_BASE_VERSION`], from
///     `configure/CONFIG_BASE_VERSION`), printed `EPICS <ver>` as
///     `EPICS_VERSION_STRING` is, and
///   - the PVA wire-protocol version it speaks
///     ([`crate::proto::PVA_VERSION`]) — the interop-critical fact a
///     "talks to pvxs/Java but not X" report needs, the analogue of
///     pvxs's libevent/runtime line.
///
/// The EPICS Base version names the upstream C release being ported,
/// which tracks EPICS Base's release cadence rather than the
/// `epics-base-rs` crate version, so it is a genuinely separate line
/// and not a duplicate of [`crate::VERSION`].
pub fn version_information() -> &'static str {
    use std::sync::OnceLock;
    static V: OnceLock<String> = OnceLock::new();
    V.get_or_init(|| {
        format!(
            "epics-pva-rs {}\nEPICS {}\nPVA protocol version {}\n",
            crate::VERSION,
            epics_base_rs::EPICS_BASE_VERSION,
            crate::proto::PVA_VERSION
        )
    })
}

/// Print the effective PVA client configuration, the shared `-v`
/// ("make more noise") verbose path for the pvxs-compatible tools.
///
/// pvxs routes `-v` through `verbose=true` and, after building the
/// context, prints `Effective config\n` followed by `ctxt.config()` —
/// `tools/get.cpp:102-103`, `tools/monitor.cpp:113-114`,
/// `tools/put.cpp:117-118`, `tools/call.cpp:125-126`, and
/// `tools/info.cpp:81-82`. That is the context's own post-`expand()`
/// config ([`crate::client_native::context::PvaClient::config`]), not a
/// second read of the environment, so the environment's warnings print
/// once. pvxs writes it to `std::cerr`.
#[cfg(all(feature = "client", not(epics_embedded_target)))]
pub fn print_effective_config(client: &crate::client_native::context::PvaClient) {
    epics_libcom_rs::stderr_print!("{}", effective_config_string(client));
}

/// Render one resolved [`crate::config::env::Endpoint`] the way pvxs prints
/// an effective address-list entry: the address as `SockAddr` prints it
/// (`:port` only when non-zero, `util.cpp:660-690`), and a multicast entry's
/// `,ttl@iface` modifiers as `SockEndpoint::operator<<` prints them
/// (`config.cpp:125-135`).
#[cfg(not(epics_embedded_target))]
fn format_endpoint(ep: &crate::config::env::Endpoint) -> String {
    use std::fmt::Write;
    let mut s = crate::config::env::sock_addr_text(ep.addr);
    if ep.addr.ip().is_multicast() {
        if ep.ttl != 0 {
            let _ = write!(s, ",{}", ep.ttl);
        }
        if let Some(iface) = &ep.iface {
            let _ = write!(s, "@{iface}");
        }
    }
    s
}

/// pvxs `client::Config`'s `operator<<` (`config.cpp:653-663`): the sorted
/// `updateDefs()` map (`config.cpp:613-622`), one `KEY=value` per line, each
/// behind the stream's current `indent{}` (`util.cpp:128-139`): none for
/// `-v`.
#[cfg(not(epics_embedded_target))]
fn client_config_lines(cfg: &crate::config::env::Config, indent: &str) -> String {
    use std::fmt::Write;
    let join = |eps: &[crate::config::env::Endpoint]| {
        eps.iter()
            .map(format_endpoint)
            .collect::<Vec<_>>()
            .join(" ")
    };
    let name_servers = cfg
        .name_servers
        .iter()
        .map(|a| a.to_string())
        .collect::<Vec<_>>()
        .join(" ");
    let mut s = String::new();
    let _ = writeln!(s, "{indent}EPICS_PVA_ADDR_LIST={}", join(&cfg.address_list));
    let _ = writeln!(
        s,
        "{indent}EPICS_PVA_AUTO_ADDR_LIST={}",
        if cfg.auto_addr_list { "YES" } else { "NO" }
    );
    let _ = writeln!(s, "{indent}EPICS_PVA_BROADCAST_PORT={}", cfg.udp_port);
    let _ = writeln!(
        s,
        "{indent}EPICS_PVA_CONN_TMO={}",
        crate::pvdata::fmt::format_g(cfg.conn_tmo(), 6)
    );
    let _ = writeln!(
        s,
        "{indent}EPICS_PVA_INTF_ADDR_LIST={}",
        join(&cfg.interfaces)
    );
    let _ = writeln!(s, "{indent}EPICS_PVA_NAME_SERVERS={name_servers}");
    let _ = writeln!(s, "{indent}EPICS_PVA_SERVER_PORT={}", cfg.tcp_port);
    s
}

/// Render the `Effective config` block as a string (see
/// [`print_effective_config`]). Split out so the verbose output is
/// unit-testable without capturing process stderr.
///
/// Host-only, as [`crate::config::env::Config`].
#[cfg(all(feature = "client", not(epics_embedded_target)))]
pub fn effective_config_string(client: &crate::client_native::context::PvaClient) -> String {
    format!(
        "Effective config\n{}",
        client_config_lines(&client.config(), "")
    )
}

/// The `-D` client block's lines: pvxs `target_information` reads a fresh
/// `client::Config::fromEnv()` and `expand()`s it (`describe.cpp:115-120`),
/// so this one does read the environment.
#[cfg(not(epics_embedded_target))]
pub fn env_client_config_lines(indent: &str) -> String {
    let mut cfg = crate::config::env::Config::from_client_env();
    cfg.expand_client();
    client_config_lines(&cfg, indent)
}

/// The effective **server** (`EPICS_PVAS_*`) configuration lines —
/// the server-side companion to `effective_config_string`, used by the
/// `pvinfo -D` host-troubleshooting report.
///
/// pvxs `target_information` prints both an "Effective Client config" and
/// an "Effective Server config" section under `pvxinfo -D`
/// (`src/describe.cpp:115-129`); the latter is `server::Config::fromEnv()`
/// after `expand()`, whose `operator<<` emits ONLY the `EPICS_PVAS_*`
/// variants of the def map, sorted (`src/config.cpp:474-545`). The
/// client-only `-v` block never shows these, so an operator debugging why
/// a *server* does or does not advertise on a network needs this distinct
/// block — which is why `-D` carries it and plain `-v` does not.
///
/// Keys and order mirror pvxs's sorted server def map. `EPICS_PVA_CONN_TMO`
/// is intentionally absent: pvxs sets it in `updateDefs` but its server
/// `operator<<` filters to the `EPICS_PVAS_` prefix, so it never appears in
/// the server section. Values come from
/// [`crate::config::env::Config::from_server_env`], which reads (and logs)
/// the environment as `server::Config::fromEnv` does, then
/// [`crate::config::env::Config::expand_server`].
///
/// An invalid interface or ignore entry is pvxs `Config::fromEnv`'s throw,
/// returned as its `what()`. Host-only, as [`crate::config::env::Config`].
#[cfg(not(epics_embedded_target))]
pub fn env_server_config_lines(indent: &str) -> Result<String, String> {
    let mut cfg = crate::config::env::Config::from_server_env()?;
    let interfaces = cfg.expand_server();
    Ok(server_config_lines(&cfg, &interfaces, indent))
}

/// pvxs `server::Config`'s `operator<<` (`config.cpp:531-545`): the sorted
/// `updateDefs()` map, `EPICS_PVAS_*` keys only. `interfaces` is the text
/// [`crate::config::env::Config::expand_server`] returned.
#[cfg(not(epics_embedded_target))]
fn server_config_lines(
    cfg: &crate::config::env::Config,
    interfaces: &[String],
    indent: &str,
) -> String {
    use std::fmt::Write;
    let join = |eps: &[crate::config::env::Endpoint]| {
        eps.iter()
            .map(format_endpoint)
            .collect::<Vec<_>>()
            .join(" ")
    };
    let ignore = cfg
        .ignore_addrs
        .iter()
        .map(|&(ip, port)| crate::config::env::sock_addr_text(std::net::SocketAddr::new(ip, port)))
        .collect::<Vec<_>>()
        .join(" ");
    let mut s = String::new();
    let _ = writeln!(
        s,
        "{indent}EPICS_PVAS_AUTO_BEACON_ADDR_LIST={}",
        if cfg.auto_beacon { "YES" } else { "NO" }
    );
    let _ = writeln!(
        s,
        "{indent}EPICS_PVAS_BEACON_ADDR_LIST={}",
        join(&cfg.beacon_destinations)
    );
    let _ = writeln!(s, "{indent}EPICS_PVAS_BROADCAST_PORT={}", cfg.udp_port);
    let _ = writeln!(s, "{indent}EPICS_PVAS_IGNORE_ADDR_LIST={ignore}");
    let _ = writeln!(
        s,
        "{indent}EPICS_PVAS_INTF_ADDR_LIST={}",
        interfaces.join(" ")
    );
    let _ = writeln!(s, "{indent}EPICS_PVAS_SERVER_PORT={}", cfg.tcp_port);
    s
}

/// Resolve a PVA tool endpoint **body** (the address part of `mshim
/// -L/-F` and `pvxvct -B`) to a single IPv4 address. A literal IPv4
/// string is used directly; any other token is resolved through the
/// system resolver and the first IPv4 result is taken.
///
/// pvxs routes these endpoints through `SockEndpoint` →
/// `SockAddr::setAddress` (`util.cpp:523-538`), which accepts DNS
/// hostnames and prefers IPv4 "for maximum compatibility". Both tools
/// are IPv4-only (mshim is an IPv4 multicast shim whose `parseEP`
/// rejects any non-AF_INET resolved endpoint, `mshim.cpp:66-68`; pvxvct
/// binds AF_INET), so a name with no IPv4 address is an error rather
/// than an IPv6 fallback. This is the single owner both tools share, so
/// they cannot diverge on hostname handling the way they did when one
/// resolved names and the other required a literal `IpAddr`.
pub fn resolve_host_ipv4(host: &str) -> Result<std::net::Ipv4Addr, String> {
    use std::net::{IpAddr, Ipv4Addr, ToSocketAddrs};
    if let Ok(v4) = host.parse::<Ipv4Addr>() {
        return Ok(v4);
    }
    (host, 0u16)
        .to_socket_addrs()
        .map_err(|e| format!("cannot resolve {host:?}: {e}"))?
        .find_map(|sa| match sa.ip() {
            IpAddr::V4(v4) => Some(v4),
            IpAddr::V6(_) => None,
        })
        .ok_or_else(|| format!("no IPv4 address for {host:?}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timeout_duration_clamps_pathological_floats() {
        assert_eq!(
            timeout_duration(f64::NAN).as_secs_f64(),
            DEFAULT_CLI_TIMEOUT_SECS
        );
        assert_eq!(
            timeout_duration(f64::NEG_INFINITY).as_secs_f64(),
            DEFAULT_CLI_TIMEOUT_SECS
        );
        assert_eq!(
            timeout_duration(-1.0).as_secs_f64(),
            DEFAULT_CLI_TIMEOUT_SECS
        );
        assert_eq!(
            timeout_duration(0.0).as_secs_f64(),
            DEFAULT_CLI_TIMEOUT_SECS
        );
    }

    #[test]
    fn timeout_duration_preserves_positive_finite() {
        let d = timeout_duration(3.5);
        assert!((d.as_secs_f64() - 3.5).abs() < 1e-9);
    }

    /// `pvxlist` `-w 0` means "no timeout": the policy is `Forever`, and
    /// non-positive / non-finite inputs collapse the same way
    /// (`tools/list.cpp:55-58,154-203`). This is the inverse of the
    /// `timeout_duration` 5 s clamp above.
    #[test]
    fn wait_or_forever_treats_nonpositive_as_forever() {
        for secs in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                TimeoutPolicy::wait_or_forever(secs),
                TimeoutPolicy::Forever,
                "secs={secs}"
            );
        }
        // Forever has no finite deadline (discovery → unbounded wait)
        // and a far-future operation timeout (query → effectively no
        // deadline).
        assert_eq!(TimeoutPolicy::Forever.finite_duration(), None);
        assert!(TimeoutPolicy::Forever.op_timeout() >= Duration::from_secs(365 * 24 * 3600));
    }

    /// A finite, strictly-positive `-w` is a bounded deadline, applied
    /// identically by discovery (`finite_duration`) and query
    /// (`op_timeout`).
    #[test]
    fn wait_or_forever_preserves_positive_finite() {
        let p = TimeoutPolicy::wait_or_forever(3.0);
        assert_eq!(p, TimeoutPolicy::Finite(Duration::from_secs(3)));
        assert_eq!(p.finite_duration(), Some(Duration::from_secs(3)));
        assert_eq!(p.op_timeout(), Duration::from_secs(3));
    }

    /// `-w 0` on any `done.wait(timeout)` tool (`pvxget`/`pvxput`/
    /// `pvxinfo`/`pvxcall`) is an immediate completion poll (epicsEvent
    /// `tryWait`, `epicsEvent.h:101-107`): the mapping yields
    /// `Duration::ZERO`, which the client treats as an immediate timeout
    /// — NOT the 5 s clamp and NOT pvxlist's no-deadline wait.
    #[test]
    fn wait_timeout_duration_maps_nonpositive_to_immediate() {
        for secs in [0.0, -1.0, f64::NAN, f64::NEG_INFINITY] {
            assert_eq!(wait_timeout_duration(secs), Duration::ZERO, "secs={secs}");
        }
    }

    /// A finite, strictly-positive `-w` is preserved as a bounded
    /// completion timeout.
    #[test]
    fn wait_timeout_duration_preserves_positive_finite() {
        assert_eq!(wait_timeout_duration(2.5), Duration::from_millis(2500));
    }

    /// R16-32 (same panic family as the env doubles): a huge-but-finite
    /// `-w` passed every helper's `is_finite() && > 0.0` guard and then
    /// panicked in `Duration::from_secs_f64` ("cannot convert float seconds
    /// to Duration"), aborting the tool. pvxs's `epicsEvent::wait(1e300)`
    /// just blocks; the port now saturates to the runtime's "never".
    #[test]
    fn out_of_range_w_saturates_instead_of_panicking() {
        use epics_libcom_rs::runtime::time::FAR_FUTURE;
        for huge in [1e300, 1e19, f64::INFINITY] {
            assert_eq!(timeout_duration(huge), FAR_FUTURE, "-w {huge}");
            assert_eq!(wait_timeout_duration(huge), FAR_FUTURE, "-w {huge}");
        }
        for huge in [1e300, 1e19] {
            assert_eq!(
                TimeoutPolicy::wait_or_forever(huge),
                TimeoutPolicy::Finite(FAR_FUTURE),
                "-w {huge}"
            );
        }
    }

    /// The shared `-v` verbose path emits the pvxs `Effective config`
    /// block with the resolved client configuration keys. This is the
    /// text every pvxs-compatible tool (`pvget`/`pvmonitor`/`pvput`/
    /// `pvcall`/`pvinfo`) prints on `-v`; asserting on the fixed keys
    /// keeps the check environment-independent.
    #[test]
    #[cfg(feature = "client")]
    fn effective_config_emits_config_keys() {
        let s =
            effective_config_string(&crate::client_native::context::PvaClient::builder().build());
        assert!(s.starts_with("Effective config\n"), "got: {s:?}");
        for key in [
            "EPICS_PVA_ADDR_LIST=",
            "EPICS_PVA_AUTO_ADDR_LIST=",
            "EPICS_PVA_BROADCAST_PORT=",
            // pvxs prints the connection timeout (config.cpp:211-227); the
            // readback must include it, not omit it as before.
            "EPICS_PVA_CONN_TMO=",
            // pvxs key name, NOT the non-pvxs `interfaces=` used before.
            "EPICS_PVA_INTF_ADDR_LIST=",
            "EPICS_PVA_NAME_SERVERS=",
            "EPICS_PVA_SERVER_PORT=",
        ] {
            assert!(s.contains(key), "missing {key:?} in:\n{s}");
        }
        // The non-pvxs `interfaces=` key must be gone.
        assert!(
            !s.contains("  interfaces="),
            "non-pvxs `interfaces=` key must be replaced: {s}"
        );
    }

    /// The `-v` block reports the *effective* (post-`expand()`) client
    /// config, not the raw environment: a configured `EPICS_PVA_ADDR_LIST`
    /// comes back with its effective UDP port, and `EPICS_PVA_AUTO_ADDR_LIST`
    /// always reads `NO` because `expand()` folds the broadcast fan-out into
    /// the list and clears the flag — exactly what pvxs prints, since it too
    /// renders `ctxt.config()` post-`expand()` (src/client.cpp:542-547,
    /// config.cpp:640-644).
    #[test]
    #[cfg(feature = "client")]
    fn effective_config_shows_expanded_addr_list_not_raw_env() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_ADDR_LIST", Some("1.2.3.4")),
            ("EPICS_PVA_AUTO_ADDR_LIST", Some("NO")),
            ("EPICS_PVA_BROADCAST_PORT", None),
        ]) {
            return;
        }
        let s =
            effective_config_string(&crate::client_native::context::PvaClient::builder().build());
        // The configured address is rendered with its effective UDP port
        // (default 5076), proving the readback ran through `expand()` instead
        // of echoing the raw env string.
        assert!(
            s.contains("\nEPICS_PVA_ADDR_LIST=1.2.3.4:5076\n"),
            "expanded address list with effective port expected, got:\n{s}"
        );
        // AUTO_ADDR_LIST=NO disables broadcast fan-out, so the effective list
        // is exactly the one configured address.
        assert!(s.contains("\nEPICS_PVA_AUTO_ADDR_LIST=NO\n"), "got:\n{s}");
    }

    /// With AUTO_ADDR_LIST=YES the *raw* env says YES, but the effective
    /// (post-`expand()`) config always reports NO — the parity fix.
    #[test]
    #[cfg(feature = "client")]
    fn effective_config_reads_auto_addr_list_no_when_the_env_says_yes() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_ADDR_LIST", Some("1.2.3.4")),
            ("EPICS_PVA_AUTO_ADDR_LIST", Some("YES")),
            ("EPICS_PVA_BROADCAST_PORT", None),
        ]) {
            return;
        }
        let s =
            effective_config_string(&crate::client_native::context::PvaClient::builder().build());
        assert!(
            s.contains("\nEPICS_PVA_AUTO_ADDR_LIST=NO\n"),
            "post-expand AUTO_ADDR_LIST must read NO even when env=YES, got:\n{s}"
        );
    }

    /// The `-v` block is the client's own config, pvxs `ctxt.config()`: a
    /// builder override shows although the environment says otherwise, the
    /// empty interface list reads as `expand()`'s wildcard, and
    /// `EPICS_PVA_CONN_TMO` is `tcpTimeout/tmoScale` of the client's timeout.
    #[test]
    #[cfg(feature = "client")]
    fn effective_config_is_the_clients_not_the_environments() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_ADDR_LIST", Some("1.2.3.4")),
            ("EPICS_PVA_AUTO_ADDR_LIST", Some("NO")),
            ("EPICS_PVA_INTF_ADDR_LIST", None),
        ]) {
            return;
        }
        let client = crate::client_native::context::PvaClient::builder()
            .addr_list(vec![crate::config::Endpoint::from(
                "5.6.7.8:5076".parse::<std::net::SocketAddr>().unwrap(),
            )])
            .tcp_timeout(Duration::from_secs(4))
            .build();
        let s = effective_config_string(&client);
        assert!(
            s.contains("\nEPICS_PVA_ADDR_LIST=5.6.7.8:5076\n"),
            "got:\n{s}"
        );
        assert!(
            s.contains("\nEPICS_PVA_INTF_ADDR_LIST=0.0.0.0\n"),
            "got:\n{s}"
        );
        assert!(s.contains("\nEPICS_PVA_CONN_TMO=3\n"), "got:\n{s}");
    }

    /// The `pvinfo -D` server block emits the pvxs `EPICS_PVAS_*` key set
    /// (`src/config.cpp:474-545`), and the client `-v` block stays
    /// client-only: it must carry no `EPICS_PVAS_` key. `EPICS_PVA_CONN_TMO`
    /// is deliberately absent from the server block — pvxs's server
    /// `operator<<` filters to the `EPICS_PVAS_` prefix.
    #[test]
    fn effective_server_config_emits_pvas_keys_and_v_stays_client_only() {
        let s = env_server_config_lines("").unwrap();
        for key in [
            "EPICS_PVAS_AUTO_BEACON_ADDR_LIST=",
            "EPICS_PVAS_BEACON_ADDR_LIST=",
            "EPICS_PVAS_BROADCAST_PORT=",
            "EPICS_PVAS_IGNORE_ADDR_LIST=",
            "EPICS_PVAS_INTF_ADDR_LIST=",
            "EPICS_PVAS_SERVER_PORT=",
        ] {
            assert!(s.contains(key), "missing {key:?} in:\n{s}");
        }
        // pvxs filters CONN_TMO out of the server section (no PVAS prefix).
        assert!(
            !s.contains("EPICS_PVA_CONN_TMO"),
            "CONN_TMO must not appear in the server block: {s}"
        );
        // The client `-v` block is client-only: no EPICS_PVAS_ key.
        #[cfg(feature = "client")]
        {
            let client = effective_config_string(
                &crate::client_native::context::PvaClient::builder().build(),
            );
            assert!(
                !client.contains("EPICS_PVAS_"),
                "the `-v` client block must not carry server keys: {client}"
            );
        }
    }

    /// The shared `-V` text reports more than `<binary> <crate-version>`:
    /// it names the `epics-pva-rs` library version, the EPICS Base
    /// release the port targets, and the PVA wire-protocol version (the
    /// pvxs `version_information` analogue). This is the
    /// dependency/protocol context clap's crate-only `--version` dropped.
    #[test]
    fn version_information_includes_protocol_stack() {
        let v = super::version_information();
        assert!(
            v.contains(&format!("epics-pva-rs {}", crate::VERSION)),
            "got: {v:?}"
        );
        assert!(
            v.contains(&format!("\nEPICS {}\n", epics_base_rs::EPICS_BASE_VERSION)),
            "got: {v:?}"
        );
        assert!(
            v.contains(&format!(
                "PVA protocol version {}",
                crate::proto::PVA_VERSION
            )),
            "got: {v:?}"
        );
        // Strictly more than the bare crate version: at least three lines
        // (crate version, EPICS Base version, PVA protocol version).
        assert!(
            v.lines().count() >= 3,
            "version output must carry dependency context, got: {v:?}"
        );
    }

    /// `resolve_host_ipv4` accepts a literal IPv4 verbatim and resolves a
    /// hostname to IPv4, preferring IPv4 over any IPv6 the resolver also
    /// returns (`localhost` is typically dual-stack). pvxs `setAddress`
    /// makes the same IPv4-preferring choice (`util.cpp:529-538`).
    #[test]
    fn resolve_host_ipv4_literal_and_hostname() {
        assert_eq!(
            resolve_host_ipv4("192.168.1.5").unwrap(),
            std::net::Ipv4Addr::new(192, 168, 1, 5)
        );
        let lo = resolve_host_ipv4("localhost").expect("localhost resolves");
        assert!(lo.is_loopback(), "expected IPv4 loopback, got {lo}");
    }

    /// The two `getopt` failure lines every pvAccess tool prints for
    /// itself (`pvget.cpp:353-362`), and the cases where C has no such
    /// line and clap's message must stand.
    mod c_option_wording {
        use super::super::c_option_error;
        use clap::{CommandFactory, Parser};

        /// The shape every pvAccess tool has: C short options, some of
        /// which the port also spells long (`pvget-rs -F` /
        /// `--format`).
        #[derive(Parser, Debug)]
        #[command(name = "pvget-rs")]
        struct Args {
            #[arg(short = 'w')]
            timeout: Option<f64>,
            #[arg(short = 'F', long = "format")]
            format: Option<String>,
            #[arg(short = 'm')]
            monitor: bool,
            names: Vec<String>,
        }

        fn c_error(argv: &[&str]) -> Option<String> {
            let argv: Vec<std::ffi::OsString> = argv.iter().map(Into::into).collect();
            let err = Args::try_parse_from(&argv).expect_err("must be a usage error");
            c_option_error(&err, &Args::command(), &argv)
        }

        #[test]
        fn an_unknown_short_option_names_the_letter_and_the_tool() {
            assert_eq!(
                c_error(&["pvget-rs", "-Z", "X"]).as_deref(),
                Some("Unrecognized option: '-Z'. ('pvget-rs -h' for help.)\n")
            );
        }

        #[test]
        fn a_short_option_missing_its_value_says_so() {
            assert_eq!(
                c_error(&["pvget-rs", "-w"]).as_deref(),
                Some("Option '-w' requires an argument. ('pvget-rs -h' for help.)\n")
            );
        }

        /// clap names `-F` by its long spelling in the error context;
        /// the letter is what C prints and what the user typed.
        #[test]
        fn a_short_option_that_also_has_a_long_form_still_names_the_letter() {
            assert_eq!(
                c_error(&["pvget-rs", "-F"]).as_deref(),
                Some("Option '-F' requires an argument. ('pvget-rs -h' for help.)\n")
            );
        }

        #[test]
        fn a_long_invocation_keeps_claps_message() {
            // `getopt` treats `--anything` as the end of options, so C
            // has no wording for a long form at all, and the letter
            // behind `--format` is not what this user typed.
            assert_eq!(c_error(&["pvget-rs", "--nope"]), None);
            assert_eq!(c_error(&["pvget-rs", "--format"]), None);
        }

        #[test]
        fn a_bad_value_keeps_claps_message() {
            // C's `:` arm is "missing", not "malformed"; a malformed
            // value is the tool's own `epicsParseDouble` diagnostic.
            assert_eq!(c_error(&["pvget-rs", "-w", "abc"]), None);
        }
    }
}
