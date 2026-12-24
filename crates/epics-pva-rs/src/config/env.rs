//! Environment-variable parsers for `EPICS_PVA_*` / `EPICS_PVAS_*`.
//!
//! Pure functions — they read the environment directly so the
//! caller doesn't need to thread a Config struct. Where pvxs has
//! Config::fromEnv() that builds an internal config object, we expose
//! one helper per variable. Server-side helpers fall back to the
//! corresponding client-side variable when the `EPICS_PVAS_*` form is
//! not set, matching pvxs's `Config::server()` behavior.

use std::collections::HashMap;
use std::ffi::{OsStr, OsString};
use std::net::Ipv4Addr;
use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::env;
use epics_base_rs::runtime::env::get_lossy as getenv;

/// Expand `$(VAR)` and `${VAR}` references in `input` against the
/// process environment. Mirrors pvxs `Config::expand()` (server.h:219).
/// Unrecognised refs (no env entry) substitute to an empty string —
/// matching the C IOC `dbLoadRecords` macro-expansion behaviour. A
/// literal `$` followed by non-`(`/`{` is preserved verbatim.
pub fn expand_dollar_vars(input: impl AsRef<OsStr>) -> OsString {
    // Bytes, as pvxs's `std::string`: a value is `getenv`'s, spliced in
    // unchecked, and every cut below is at an ASCII byte.
    let bytes = input.as_ref().as_encoded_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let close = match bytes.get(i + 1) {
            Some(b'(') if bytes[i] == b'$' => Some(b')'),
            Some(b'{') if bytes[i] == b'$' => Some(b'}'),
            _ => None,
        };
        let Some(end) = close else {
            out.push(bytes[i]);
            i += 1;
            continue;
        };
        let name = &bytes[i + 2..];
        match name.iter().position(|&b| b == end) {
            Some(j) => {
                // SAFETY: cut from `input`'s encoded bytes at ASCII bytes.
                let name = unsafe { OsStr::from_encoded_bytes_unchecked(&name[..j]) };
                // Unset → empty (pvxs Config::expand parity).
                if let Some(val) = epics_base_rs::runtime::env::get(name) {
                    out.extend_from_slice(val.as_encoded_bytes());
                }
                i += 3 + j;
            }
            None => {
                // Unterminated $( … — emit as-is including the open
                // bracket so the caller's parser can fail loudly
                // rather than silently consuming text.
                out.extend_from_slice(&bytes[i..]);
                i = bytes.len();
            }
        }
    }
    // SAFETY: `out` is `input`'s bytes and whole env values, joined at ASCII
    // bytes.
    unsafe { OsString::from_encoded_bytes_unchecked(out) }
}

/// Seed a name→value map of EPICS_PVA / EPICS_PVAS overrides into the
/// **process environment** so subsequent `*_from_env`-style reads pick
/// them up. A startup-only, `st.cmd`-style global seeder for callers
/// holding a dictionary of overrides (e.g. parsed from a config file).
///
/// This is deliberately **not** the pvxs `Config::applyDefs` analogue —
/// it mutates global state shared by every later reader, so it cannot
/// scope definitions to one client/server config. For pvxs-style
/// per-config definitions that leave the environment untouched, use
/// [`PvaConfigDefs::apply_defs`].
///
/// Semantics: for each `(name, value)` pair, sets `name=value` in the
/// process environment when `name` isn't already set, OR replaces the
/// existing value when `replace_existing` is true. Returns the number of
/// variables that were actually written; one whose name the environment
/// cannot hold is reported and skipped ([`env::set`]). Nothing checks that a
/// name is a real `EPICS_PVA[S]_*` one.
///
/// Call it from startup, before a thread that reads the environment runs.
pub fn seed_env_overrides(map: &HashMap<String, String>, replace_existing: bool) -> usize {
    let mut applied = 0usize;
    for (name, value) in map {
        let exists = std::env::var_os(name).is_some();
        if exists && !replace_existing {
            continue;
        }
        env::set(name, value);
        applied += usize::from(std::env::var_os(name).is_some());
    }
    applied
}

/// Per-config EPICS_PVA / EPICS_PVAS definitions, scoped to one
/// client/server configuration.
///
/// This is the Rust analogue of pvxs `Config::applyDefs(defs)`
/// (`src/pvxs/server.h:197-203`, `src/pvxs/client.h:1053-1059`,
/// implemented in `src/config.cpp:468-472` / `:607-611`): it captures the
/// supplied definitions **into this object** and leaves the process
/// environment unchanged. Two `PvaConfigDefs` built from two different
/// maps are fully independent — building one does not affect the other or
/// any [`seed_env_overrides`]-seeded global, so a single process can hold
/// several named client/server configs (pva2pva-style) without
/// cross-contamination.
///
/// Scoped definitions and the ambient environment are two SEPARATE
/// sources, mirroring pvxs's `PickOne{useenv}` (config.cpp:229-255):
/// [`PvaConfigDefs::get`] reads only this config's definitions
/// (pvxs `useenv=false`), while the ambient process environment is read
/// through this module's `*_from_env` helpers / `std::env::var`
/// (pvxs `useenv=true`). They are deliberately NOT a fallback chain — a
/// missing scoped key must not silently inherit an unrelated process
/// variable, which is the cross-config contamination this primitive
/// exists to prevent. Compose `get` with the pure parsers in this module
/// ([`parse_addr_list_with_port`], integer/`parse_bool` parsing) to derive
/// typed config values without reading global state for a scoped key.
#[derive(Debug, Clone, Default)]
pub struct PvaConfigDefs {
    defs: HashMap<String, String>,
}

impl PvaConfigDefs {
    /// Capture `map` as this config's definitions. Does **not** touch the
    /// process environment (pvxs `Config::applyDefs` contract). Keys are
    /// stored verbatim; the caller supplies real `EPICS_PVA[S]_*` names.
    pub fn apply_defs(map: &HashMap<String, String>) -> Self {
        Self { defs: map.clone() }
    }

    /// Resolve `name` against this config's scoped definitions ONLY.
    ///
    /// pvxs `applyDefs(defs)` runs `_fromDefs(..., useenv=false)`, whose
    /// `PickOne` searches only the supplied `defs` map and NEVER calls
    /// `getenv()` (config.cpp:229-255, :468-472, :607-611); an absent key
    /// leaves the config field at its current/default value. So a key this
    /// config does not define returns `None` — it does **not** fall back to
    /// the ambient environment. The earlier fallback re-introduced exactly
    /// the cross-config contamination scoped defs prevent: two configs
    /// could each inherit unrelated process variables (e.g.
    /// `EPICS_PVA_NAME_SERVERS`) through their missing keys. For the pvxs
    /// `fromEnv` source (`useenv=true`), read the process environment
    /// explicitly via this module's `*_from_env` helpers.
    pub fn get(&self, name: &str) -> Option<String> {
        self.defs.get(name).cloned()
    }

    /// True when `name` is defined by this config (independent of the
    /// process environment).
    pub fn contains(&self, name: &str) -> bool {
        self.defs.contains_key(name)
    }
}

/// Parse a `EPICS_PVA_ADDR_LIST`-style string into a list of
/// `SocketAddr`, discarding any per-entry multicast modifiers but a v6
/// group's interface, which is its scope. Entries are
/// **whitespace-separated** (pvxs `split_addr_into`, `config.cpp:151-183`);
/// each is an `<addr>[,ttl][@iface]` [`Endpoint`] whose address is kept.
/// Accepts plain IPs (gets `default_port` appended), `ip:port`, DNS
/// hostnames, and `hostname:port`; an invalid entry is dropped with
/// [`parse_endpoints_with_port`]'s warning. The environment's lists are read
/// by `split_addr_list` instead.
///
/// The comma is **not** a separator — it is multicast-TTL syntax inside an
/// entry, matching pvxs. Callers that must honour the TTL / interface
/// modifiers on the UDP send path use [`parse_endpoints_with_port`]
/// instead.
pub fn parse_addr_list_with_port(env: &str, default_port: u16) -> Vec<SocketAddr> {
    fixed_addrs(&parse_endpoints_with_port(env, default_port))
}

/// A parsed address-list entry: a destination socket address plus the
/// optional multicast modifiers pvxs carries in a `SockEndpoint`
/// (`config.cpp:32-61`):
///
/// ```text
/// <IP46>
/// <IP46>,<ttl#>
/// <IP46>@ifacename
/// <IP46>,<ttl#>@ifacename
/// ```
///
/// The comma (multicast TTL) must precede the `@` (outgoing interface).
/// `ttl`/`iface` are only meaningful for multicast destinations: pvxs's
/// `operator<<` re-prints them only when `addr.isMCast()`, and the send
/// path applies `IP_MULTICAST_TTL` / `IP_MULTICAST_IF` only for multicast
/// (`evhelper.cpp:556-592`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Endpoint {
    /// Resolved destination (IP + port). It has no scope while `iface` names
    /// the interface; [`Self::scoped_addr`] adds the index it has now.
    pub addr: SocketAddr,
    /// Multicast TTL (`,<n>` modifier), pvxs's `int ttl=-1`
    /// (`osiSockExt.h:142`): -1 when the token names none, or one that no
    /// socket takes. Applied only when `addr` is a multicast group.
    pub ttl: i32,
    /// The interface: its name, from `@name` or the `%scope` of a v6 group or
    /// link-local address, or for `@address` that address. The latter is the
    /// interface that holds it whenever [`IfaceMap`](super::IfaceMap) is asked,
    /// under whatever name. `None` = OS default route. Applied only to those two
    /// and v4 groups.
    pub iface: Option<String>,
    /// `iface` came as the `%scope` of a v6 group. It is joined and sent to on
    /// that interface as with `@name`, but as an entry of a server's interface
    /// list it opens the wildcard and not the interface's address.
    pub scoped: bool,
}

impl Endpoint {
    /// Parse one address-list entry, pvxs `SockEndpoint::SockEndpoint`
    /// (`config.cpp:32-61`) with `split_addr_into`'s port-0 fill
    /// (`config.cpp:167-168`), failing with the `what()` pvxs's lists print.
    pub fn parse(token: &str, default_port: u16) -> Result<Endpoint, String> {
        let comma = token.find(',');
        let at = token.find('@');
        if let (Some(c), Some(a)) = (comma, at) {
            if c > a {
                return Err(format!(
                    "\"{}\" comma expected before @",
                    crate::pvdata::fmt::escape(token)
                ));
            }
        }
        let addr_str = &token[..comma.or(at).unwrap_or(token.len())];
        let mut addr = super::sockaddr::set_address(addr_str, default_port)?;
        if addr.port() == 0 {
            addr.set_port(default_port);
        }
        let ttl_str = match (comma, at) {
            (Some(c), Some(a)) => Some(&token[c + 1..a]),
            (Some(c), None) => Some(&token[c + 1..]),
            _ => None,
        };
        let named = match ttl_str {
            Some(s) => crate::pvdata::convert::parse_to_i64(s).map_err(|e| e.to_string())?,
            None => -1,
        };
        let ttl = if (-1..=255).contains(&named) {
            named as i32
        } else {
            crate::pvxs_log::log(
                crate::pvxs_log::CONFIG,
                crate::pvxs_log::Level::Warn,
                format_args!("Ignoring TTL {named} of {token} : not 0 to 255"),
            );
            -1
        };
        let iface = at
            .map(|a| token[a + 1..].to_string())
            .filter(|i| !i.is_empty());
        let iface = iface.and_then(|i| super::IfaceMap::current().normalize(addr, Some(i)));
        Ok(Endpoint {
            ttl,
            ..Endpoint::on(addr, iface)
        })
    }

    /// `addr` through `iface`. The scope of a v6 group or link-local address
    /// is its interface spelled the other way, so it is moved there: the name
    /// stays right when the interface is made anew with another index.
    fn on(mut addr: SocketAddr, mut iface: Option<String>) -> Endpoint {
        let mut scoped = false;
        if let SocketAddr::V6(v6) = &mut addr
            && (v6.ip().is_multicast() || v6.ip().is_unicast_link_local())
        {
            if iface.is_none() && v6.scope_id() != 0 {
                iface = super::iface::name_of_index(v6.scope_id());
                scoped = iface.is_some() && v6.ip().is_multicast();
            }
            if iface.is_some() {
                v6.set_scope_id(0);
            }
        }
        Endpoint {
            addr,
            ttl: -1,
            iface,
            scoped,
        }
    }

    /// The address to bind, connect or send to: `addr` with the index that the
    /// interface of a v6 group or link-local address has in `ifmap` as its
    /// scope. An error while that interface is not up.
    pub fn scoped_addr(&self, ifmap: &super::IfaceMap) -> std::io::Result<SocketAddr> {
        self.addr_on(|name| ifmap.index_of(name))
    }

    /// [`Self::scoped_addr`] for a caller that keeps an address alone and so
    /// never asks again: the interface has to exist, not to be up.
    fn fixed_addr(&self) -> std::io::Result<SocketAddr> {
        self.addr_on(|iface| {
            let held = || super::IfaceMap::current().index_of(iface).ok();
            let index = super::iface::index_of_name(iface).or_else(held);
            index.ok_or_else(|| {
                let none = format!("there is no interface {iface}");
                std::io::Error::new(std::io::ErrorKind::AddrNotAvailable, none)
            })
        })
    }

    fn addr_on(
        &self,
        index_of: impl FnOnce(&str) -> std::io::Result<u32>,
    ) -> std::io::Result<SocketAddr> {
        let mut addr = self.addr;
        if let (SocketAddr::V6(v6), Some(iface)) = (&mut addr, &self.iface)
            && (v6.ip().is_multicast() || v6.ip().is_unicast_link_local())
        {
            v6.set_scope_id(index_of(iface)?);
        }
        Ok(addr)
    }

    /// Whether the interface of this address is its scope: the index an
    /// interface has changes when it is made anew.
    pub(crate) fn is_scoped_by_iface(&self) -> bool {
        let ip = self.addr.ip();
        self.iface.is_some() && matches!(ip, IpAddr::V6(v6) if v6.is_unicast_link_local())
    }

    /// Whether `peer` is this host, at this port or any for a port of 0. A
    /// link-local address with a scope is the host on that interface alone; a
    /// peer without a scope could be on any.
    pub(crate) fn is_peer(&self, peer: SocketAddr) -> bool {
        if self.addr.ip() != peer.ip() || ![0, peer.port()].contains(&self.addr.port()) {
            return false;
        }
        let (SocketAddr::V6(addr), SocketAddr::V6(peer)) = (self.addr, peer) else {
            return true;
        };
        let anywhere = self.iface.is_none() && addr.scope_id() == 0;
        !addr.ip().is_unicast_link_local()
            || anywhere
            || [0, addr.scope_id()].contains(&peer.scope_id())
    }

    /// The TTL / hop limit pvxs `mcast_prep_sendto` sets for this endpoint
    /// (`evhelper.cpp:588`, `:601`): its `ttl` default `-1` is the kernel's 1,
    /// and so is any other value no socket takes.
    pub fn mcast_ttl(&self) -> u32 {
        u8::try_from(self.ttl).map_or(1, u32::from)
    }

    /// Where a server listens for this group, an entry of its interface list:
    /// on the address of its `@iface`, or on the wildcard of its family while
    /// it has none or nobody holds the address given for it. `None` for a name
    /// that gives no address. [`group_listeners`] has which of them it needs.
    pub(crate) fn group_bind_addr(&self, ifmap: &super::IfaceMap) -> Option<SocketAddr> {
        match &self.iface {
            Some(iface) if !self.scoped && !self.is_on_unheld_address(ifmap) => {
                ifmap.bind_address_of(iface)
            }
            _ => Some(match self.addr {
                SocketAddr::V4(_) => (Ipv4Addr::UNSPECIFIED, 0).into(),
                SocketAddr::V6(_) => (std::net::Ipv6Addr::UNSPECIFIED, 0).into(),
            }),
        }
    }

    /// Whether the interface is given as `@address` and none of `ifmap` holds
    /// it.
    pub(crate) fn is_on_unheld_address(&self, ifmap: &super::IfaceMap) -> bool {
        let unheld = |iface: &String| {
            iface.parse::<IpAddr>().is_ok() && ifmap.bind_address_of(iface).is_none()
        };
        !self.scoped && self.iface.as_ref().is_some_and(unheld)
    }

    /// The v4 interface pvxs joins and sends this endpoint on
    /// (`config.cpp:101-106`, `evhelper.cpp:584-592`): `0.0.0.0` when it names
    /// none, an error when the one it names is not up.
    pub fn mcast_iface_v4(&self, ifmap: &super::IfaceMap) -> std::io::Result<Ipv4Addr> {
        let named = self.iface.as_deref().map(|n| ifmap.address_of_v4(n));
        named.unwrap_or(Ok(Ipv4Addr::UNSPECIFIED))
    }

    /// The v6 interface index the same way (`config.cpp:112-117`,
    /// `evhelper.cpp:597-606`): the scope the address has, 0 for none, when it
    /// names no interface.
    pub fn mcast_iface_v6(&self, ifmap: &super::IfaceMap) -> std::io::Result<u32> {
        let scope = match self.addr {
            SocketAddr::V6(v6) => v6.scope_id(),
            SocketAddr::V4(_) => 0,
        };
        let named = self.iface.as_deref().map(|n| ifmap.index_of(n));
        named.unwrap_or(Ok(scope))
    }
}

/// Which of `of_groups`, the [`Endpoint::group_bind_addr`] of each group in a
/// server's interface list, it listens on beside the addresses `listed` there:
/// those that no other entry accepts. A wildcard of either family accepts every
/// address, as its listeners are of both. A port of 0 is `port`.
pub(crate) fn group_listeners(
    listed: &[SocketAddr],
    of_groups: &[SocketAddr],
    port: u16,
) -> Vec<SocketAddr> {
    let on_port = |addr: &SocketAddr| {
        let mut addr = *addr;
        if addr.port() == 0 {
            addr.set_port(port);
        }
        addr
    };
    let mut every = listed.iter().chain(of_groups);
    let any = every.any(|a| a.ip().is_unspecified());
    let mut out: Vec<SocketAddr> = Vec::new();
    for addr in of_groups {
        let same = |a: &SocketAddr| on_port(a) == on_port(addr);
        let accepted = any && !addr.ip().is_unspecified();
        if !accepted && !listed.iter().chain(&out).any(same) {
            out.push(*addr);
        }
    }
    out
}

/// A server's ignore list as the loop that answers SEARCHes holds it.
pub(crate) struct IgnoreList {
    listed: Vec<Endpoint>,
    /// `listed` for [`Endpoint::is_peer`]: a link-local entry has the index its
    /// interface had last, or no interface until they were read once.
    entries: Vec<Endpoint>,
    /// When the interfaces were last asked for.
    read: Option<Instant>,
}

impl IgnoreList {
    pub(crate) fn new(listed: Vec<Endpoint>) -> Self {
        let mut entries = listed.clone();
        for entry in entries.iter_mut().filter(|e| e.is_scoped_by_iface()) {
            entry.iface = None;
        }
        Self {
            listed,
            entries,
            read: None,
        }
    }

    /// The entries, a link-local one with the index its interface has now. The
    /// interfaces are read once per [`IfaceMap::RECHECK`] and not per peer, so
    /// that a flood costs no more.
    ///
    /// [`IfaceMap::RECHECK`]: super::IfaceMap::RECHECK
    pub(crate) fn current(&mut self) -> &[Endpoint] {
        self.current_at(Instant::now(), super::IfaceMap::read)
    }

    /// The index of the last read stays when this one fails or has no such
    /// interface.
    fn current_at(
        &mut self,
        now: Instant,
        read: impl FnOnce() -> std::io::Result<super::IfaceMap>,
    ) -> &[Endpoint] {
        let due = |read| now.saturating_duration_since(read) >= super::IfaceMap::RECHECK;
        if self.read.is_none_or(due) && self.listed.iter().any(Endpoint::is_scoped_by_iface) {
            self.read = Some(now);
            if let Ok(ifmap) = read() {
                for (listed, entry) in self.listed.iter().zip(&mut self.entries) {
                    if listed.is_scoped_by_iface() {
                        entry.iface.clone_from(&listed.iface);
                        entry.addr = listed.scoped_addr(&ifmap).unwrap_or(entry.addr);
                    }
                }
            }
        }
        &self.entries
    }
}

impl From<SocketAddr> for Endpoint {
    /// `addr` with the default TTL, the scope of a v6 group or link-local
    /// address as its `iface`.
    fn from(addr: SocketAddr) -> Self {
        Endpoint::on(addr, None)
    }
}

/// The addresses alone of `eps`, without those whose interface does not exist:
/// a scope of 0 would send them out of another one.
pub(crate) fn fixed_addrs(eps: &[Endpoint]) -> Vec<SocketAddr> {
    let known = |ep: &Endpoint| match ep.fixed_addr() {
        Ok(addr) => Some(addr),
        Err(e) => {
            let text = sock_endpoint_text(ep);
            crate::pvxs_log::log(
                crate::pvxs_log::CONFIG,
                crate::pvxs_log::Level::Warn,
                format_args!("Ignoring {text} : {e}"),
            );
            None
        }
    };
    eps.iter().filter_map(known).collect()
}

/// Endpoint-preserving variant of [`parse_addr_list_with_port`]: splits on
/// WHITESPACE only (pvxs `split_addr_into`, `config.cpp:151-183` — the
/// comma is multicast-TTL syntax, never a list separator) and keeps each
/// entry's multicast TTL / interface modifiers for the UDP send path.
///
/// This is a caller's list, not the environment's, so an invalid entry is
/// what pvxs `parseAddresses` warns about and skips when `expand()` meets it
/// (`config.cpp:257-269`).
pub fn parse_endpoints_with_port(env: &str, default_port: u16) -> Vec<Endpoint> {
    split_tokens(env, default_port)
        .filter_map(|(token, ep)| match ep {
            Ok(ep) => Some(ep),
            Err(what) => {
                crate::pvxs_log::log(
                    crate::pvxs_log::CONFIG,
                    crate::pvxs_log::Level::Warn,
                    format_args!("Ignoring {token} : {what}"),
                );
                None
            }
        })
        .collect()
}

/// The entries of an address list, `$(VAR)` expanded (PVA-466), each parsed
/// as pvxs `split_addr_into` parses it (`config.cpp:159-170`), lazily so a
/// required list stops at its first invalid entry as pvxs's throw does.
fn split_tokens(
    raw: &str,
    default_port: u16,
) -> impl Iterator<Item = (String, Result<Endpoint, String>)> {
    let raw = expand_dollar_vars(raw).to_string_lossy().into_owned();
    let tokens: Vec<String> = raw.split_whitespace().map(str::to_owned).collect();
    tokens.into_iter().map(move |token| {
        let ep = Endpoint::parse(&token, default_port);
        (token, ep)
    })
}

/// pvxs `split_addr_into` for a list it reads with `required=false`
/// (`config.cpp:175`): an invalid entry is logged on `pvxs.config` and
/// skipped, the rest come back in [`split_order`].
pub(crate) fn split_addr_list(name: &str, raw: &str, default_port: u16) -> Vec<Endpoint> {
    let eps = split_tokens(raw, default_port)
        .filter_map(|(token, ep)| match ep {
            Ok(ep) => Some(ep),
            Err(what) => {
                crate::pvxs_log::log(
                    crate::pvxs_log::CONFIG,
                    crate::pvxs_log::Level::Err,
                    format_args!("{name} ignoring invalid '{token}' : {what}"),
                );
                None
            }
        })
        .collect();
    split_order(eps, default_port)
}

/// pvxs `split_addr_into` for a list it reads with `required=true`, the
/// server's interface and ignore lists (`config.cpp:418-424`): the first
/// invalid entry fails the whole configuration (`config.cpp:172-173`).
/// `default_port` goes into the [`split_order`] key only: an entry naming no
/// port keeps 0, so the server's resolved port still reaches the bind.
pub(crate) fn split_addr_list_required(
    raw: &str,
    default_port: u16,
) -> Result<Vec<Endpoint>, String> {
    let eps = split_tokens(raw, 0)
        .map(|(token, ep)| ep.map_err(|what| format!("invalid endpoint \"{token}\" {what}")))
        .collect::<Result<_, _>>()?;
    Ok(split_order(eps, default_port))
}

/// The tail of pvxs `split_addr_into` (`config.cpp:166-182`): each endpoint
/// printed with `default_port` filled in, the list sorted and deduped by
/// those strings. Order is load-bearing on the server, whose first interface
/// is the one that may fall back (`server.cpp:476-486`), and a duplicate
/// entry is a duplicate search, beacon or name-server connection.
fn split_order(eps: Vec<Endpoint>, default_port: u16) -> Vec<Endpoint> {
    let mut printed: Vec<(String, Endpoint)> = eps
        .into_iter()
        .map(|ep| {
            let mut key = ep.clone();
            if key.addr.port() == 0 {
                key.addr.set_port(default_port);
            }
            (sock_endpoint_text(&key), ep)
        })
        .collect();
    printed.sort_by(|a, b| a.0.cmp(&b.0));
    printed.dedup_by(|a, b| a.0 == b.0);
    printed.into_iter().map(|(_, ep)| ep).collect()
}

/// `split_addr_into` onto a list that already holds entries, as
/// `Config::applyEnv` does with a caller's (`config.cpp:151-183`): `add` is
/// appended and the whole list put in [`split_order`].
pub(crate) fn split_addr_into(out: &mut Vec<Endpoint>, add: Vec<Endpoint>, default_port: u16) {
    out.extend(add);
    *out = split_order(std::mem::take(out), default_port);
}

/// Collapse duplicate beacon endpoints, mirroring pvxs
/// `removeDups<SockEndpoint>` (`config.cpp:349-371`): duplicates are keyed
/// by `(addr, iface)` and combined into the FIRST occurrence carrying the
/// LONGEST TTL, preserving first-appearance order. pvxs applies this to
/// `beaconDestinations` in `Config::expand()` (`config.cpp:523`), AFTER
/// auto-broadcast / multicast-group expansion, so `removeDups` sees the
/// fully assembled list.
///
/// Without it, `EPICS_PVAS_BEACON_ADDR_LIST="224.0.2.3,1 224.0.2.3,8"`
/// emitted two multicast beacons (TTL 1 and TTL 8) where pvxs emits one at
/// TTL 8, and `@iface` duplicates double-beaconed a NIC.
pub fn dedup_endpoints(endpoints: Vec<Endpoint>) -> Vec<Endpoint> {
    let mut out: Vec<Endpoint> = Vec::with_capacity(endpoints.len());
    for ep in endpoints {
        if let Some(existing) = out
            .iter_mut()
            .find(|e| e.addr == ep.addr && e.iface == ep.iface)
        {
            // duplicate (addr, iface): keep the longest TTL on the
            // first-seen entry — pvxs `if(ep.ttl > orig.ttl) orig.ttl = ep.ttl`.
            if ep.ttl > existing.ttl {
                existing.ttl = ep.ttl;
            }
        } else {
            out.push(ep);
        }
    }
    out
}

/// Default-port variant using `EPICS_PVA_BROADCAST_PORT` (5076 fallback).
pub fn parse_addr_list(env: &str) -> Vec<SocketAddr> {
    parse_addr_list_with_port(env, broadcast_port())
}

/// Parse a PVA boolean env value, returning `None` for any value pvxs
/// would reject so the caller **preserves its default** rather than
/// collapsing an invalid string to `false`.
///
/// pvxs `parse_bool` (config.cpp:199-208) assigns the destination only
/// for `YES`/`1` (true) or `NO`/`0` (false); on any other value it logs
/// `"<name> invalid bool value (YES/NO)"` and leaves the destination at
/// its prior/default state. Collapsing e.g. `EPICS_PVA_AUTO_ADDR_LIST=maybe`
/// to `false` silently disabled discovery on a typo; returning `None`
/// keeps the documented default enabled, matching pvxs.
///
/// The accepted grammar is EXACT to pvxs for env parity: case-insensitive
/// `YES`/`NO` (`epicsStrCaseCmp`) or the literal `1`/`0` (`val=="1"` /
/// `val=="0"`), with NO surrounding-whitespace tolerance. `Y`, `TRUE`,
/// `N`, `FALSE`, and any trimmed value such as `" NO "` are invalid
/// (`None` + a warning), so the caller keeps its default — pvxs treats
/// them the same.
fn parse_bool(name: &str, raw: &str) -> Option<bool> {
    if raw.eq_ignore_ascii_case("YES") || raw == "1" {
        Some(true)
    } else if raw.eq_ignore_ascii_case("NO") || raw == "0" {
        Some(false)
    } else {
        crate::pvxs_log::log(
            crate::pvxs_log::CONFIG,
            crate::pvxs_log::Level::Err,
            format_args!("{name} invalid bool value (YES/NO) : '{raw}'"),
        );
        None
    }
}

/// Largest timeout pvxs `parse_timeout` accepts: `double(time_t::max)`
/// (`config.cpp:218`). Anything above it is out-of-range and the
/// destination keeps its default.
const TIMEOUT_SECS_MAX: f64 = i64::MAX as f64;

/// The single owner of every PVA timeout/period env double, reproducing
/// pvxs `parse_timeout` (`config.cpp:211-227`): parse with `parseTo<double>`
/// ([`crate::pvdata::convert::parse_to_f64`]), then REJECT a value that is
/// non-finite, negative, or above `double(time_t::max)` — logging and
/// leaving the destination at its default rather than saturating it. (This is deliberately unlike
/// `epics-ca-rs`'s `envGetDoubleConfigParam`, which is epics-base's clamp
/// semantics; pvxs governs here.)
///
/// Before this owner existed each getter did `parse::<f64>()` + a bare
/// `is_finite() && > 0.0` filter and handed the result to
/// `Duration::from_secs_f64`, which **panics** above `u64::MAX` seconds:
/// `EPICS_PVA_CONN_TMO=1e300` passed the filter and aborted every client
/// and server at startup. The range gate here makes that unrepresentable —
/// a value that survives is always convertible to a `Duration`, including
/// after the 4/3 `tmoScale` its owners apply (`TIMEOUT_SECS_MAX`).
///
/// Zero is rejected here rather than passed through as pvxs does, because
/// every caller's default is what pvxs's `enforceTimeout` (`config.cpp:373-391`)
/// / floor rule turns a zero into anyway: `EPICS_PVA_CONN_TMO=0` yields
/// pvxs's 40 s effective idle timeout, and the port's default 30 s × 4/3 is
/// the same 40 s.
pub fn parse_timeout_env(name: &str, raw: &str) -> Option<f64> {
    match crate::pvdata::convert::parse_to_f64(raw).ok() {
        Some(v) if v.is_finite() && v > 0.0 && v <= TIMEOUT_SECS_MAX => Some(v),
        // pvxs takes zero without a word.
        Some(0.0) => None,
        _ => {
            crate::pvxs_log::log(
                crate::pvxs_log::SERVER_SETUP,
                crate::pvxs_log::Level::Err,
                format_args!("{name} invalid double value : '{raw}'"),
            );
            None
        }
    }
}

/// A port value as pvxs `_fromDefs` parses it: `parseTo<uint64_t>`
/// assigned into the `unsigned short` port field (`src/pvxs/server.h:168/170`,
/// `src/pvxs/client.h:1030/1033`), so `70000` is `4464`. The error is
/// `parseTo`'s `what()`.
pub fn parse_port_env(raw: &str) -> Result<u16, String> {
    crate::pvdata::convert::parse_to_u64(raw)
        .map(|v| v as u16)
        .map_err(|e| e.to_string())
}

/// pvxs `PickOne` (`config.cpp:229-255`) over port variables: the first of
/// `names` that is set, parsed by [`parse_port_env`]. The error is the
/// `"<name> invalid integer : <what>"` line the `fromEnv` owners log.
pub(crate) fn pick_port(names: &[&'static str]) -> Option<Result<u16, String>> {
    let (name, raw) = names.iter().find_map(|n| getenv(n).map(|v| (*n, v)))?;
    Some(parse_port_env(&raw).map_err(|what| format!("{name} invalid integer : {what}")))
}

/// pvxs client `_fromDefs` ports (`config.cpp:556-578`) and the zero
/// `tcp_port` `Config::expand` restores (`config.cpp:631-632`), as
/// `(udp_port, tcp_port)`. `warn` gets each line pvxs logs at WARN on
/// `pvxs.client.setup`, which only the `fromEnv` owners log
/// ([`client_ports_logged`]).
pub(crate) fn client_ports(mut warn: impl FnMut(&str)) -> (u16, u16) {
    let udp = match pick_port(&["EPICS_PVA_BROADCAST_PORT"]) {
        Some(Ok(0)) => {
            warn("ignoring EPICS_PVA_BROADCAST_PORT=0");
            5076
        }
        Some(Ok(p)) => p,
        Some(Err(e)) => {
            warn(&e);
            5076
        }
        None => 5076,
    };
    // pvxs's `tcp_port==0 && !nameServers.empty()` warning cannot fire
    // here: `fromEnv` reads the name servers after the port.
    let tcp = match pick_port(&["EPICS_PVA_SERVER_PORT", "EPICS_PVAS_SERVER_PORT"]) {
        Some(Ok(p)) if p != 0 => p,
        Some(Err(e)) => {
            warn(&e);
            5075
        }
        _ => 5075,
    };
    (udp, tcp)
}

/// [`client_ports`] as a client `fromEnv` reads them, logging.
pub(crate) fn client_ports_logged() -> (u16, u16) {
    client_ports(|line| {
        crate::pvxs_log::log(
            crate::pvxs_log::CLIENT_SETUP,
            crate::pvxs_log::Level::Warn,
            format_args!("{line}"),
        )
    })
}

/// One server port as server `_fromDefs` reads it (`config.cpp:402-416`):
/// set from the first of `names` set, or logged at ERR and left as it was.
pub(crate) fn server_port_logged(names: &[&'static str], port: &mut u16) {
    match pick_port(names) {
        Some(Ok(v)) => *port = v,
        Some(Err(line)) => crate::pvxs_log::log(
            crate::pvxs_log::SERVER_SETUP,
            crate::pvxs_log::Level::Err,
            format_args!("{line}"),
        ),
        None => {}
    }
}

/// The client UDP search/beacon port, `client_ports`'s `udp_port`:
/// `EPICS_PVA_BROADCAST_PORT`, 5076 when unset, invalid or zero.
pub fn broadcast_port() -> u16 {
    client_ports(|_| ()).0
}

/// `EPICS_PVAS_BROADCAST_PORT` falling back to `EPICS_PVA_BROADCAST_PORT`,
/// `None` when neither is set or the picked one is invalid, so
/// [`crate::server_native::PvaServerConfig::with_env`] keeps a
/// caller-supplied port (pvxs `PickOne`, `config.cpp:410-416`).
pub fn server_broadcast_port_opt() -> Option<u16> {
    pick_port(SERVER_BROADCAST_PORT_VARS)?.ok()
}

/// `EPICS_PVAS_BROADCAST_PORT` falling back to `EPICS_PVA_BROADCAST_PORT`.
pub fn server_broadcast_port() -> u16 {
    server_broadcast_port_opt().unwrap_or(5076)
}

/// The server's `PickOne` order for its TCP port (`config.cpp:402`).
pub(crate) const SERVER_PORT_VARS: &[&str] = &["EPICS_PVAS_SERVER_PORT", "EPICS_PVA_SERVER_PORT"];
/// The server's `PickOne` order for its UDP port (`config.cpp:410`).
pub(crate) const SERVER_BROADCAST_PORT_VARS: &[&str] =
    &["EPICS_PVAS_BROADCAST_PORT", "EPICS_PVA_BROADCAST_PORT"];

/// The client default TCP destination port, `client_ports`'s `tcp_port`:
/// the port a port-less `EPICS_PVA_NAME_SERVERS` entry takes. Zero is a
/// server's ephemeral bind but never a client destination, so it is 5075.
pub fn server_port() -> u16 {
    client_ports(|_| ()).1
}

/// The server TCP port: `EPICS_PVAS_SERVER_PORT`, then
/// `EPICS_PVA_SERVER_PORT`, then 5075 (pvxs `config.cpp:402-408`).
pub fn pvas_server_port() -> u16 {
    pvas_server_port_opt().unwrap_or(5075)
}

/// Presence-aware [`pvas_server_port`] — `None` when neither variable is
/// set or the picked one is invalid, so `with_env` keeps a caller-supplied
/// `tcp_port`.
pub fn pvas_server_port_opt() -> Option<u16> {
    pick_port(SERVER_PORT_VARS)?.ok()
}

/// Presence-aware server **TLS** listen port — `EPICS_PVAS_TLS_PORT`
/// first, then the shared `EPICS_PVA_TLS_PORT`, returning `None` when
/// neither is set so [`crate::server_native::PvaServerConfig::with_env`]
/// preserves a caller-supplied `tls_port`.
///
/// Mirrors pvxs `server::Config::_fromDefs` `PickOne` precedence
/// (`config.cpp:495-501`, `tls` `b3a10bf0`): the server reads the
/// server-specific `EPICS_PVAS_TLS_PORT` first and falls back to the shared
/// `EPICS_PVA_TLS_PORT`. The compiled default (pvxs `netcommon.h:133`,
/// `tls_port = 5076`) lives on
/// [`crate::server_native::PvaServerConfig::default`], not here, so an absent
/// variable never overwrites the caller value.
pub fn pvas_tls_port_opt() -> Option<u16> {
    pick_port(&["EPICS_PVAS_TLS_PORT", "EPICS_PVA_TLS_PORT"])?.ok()
}

/// `EPICS_PVA_AUTO_ADDR_LIST` — default YES. When truthy, the search
/// engine adds per-NIC broadcast addresses to the SEARCH targets list.
pub fn auto_addr_list_enabled() -> bool {
    match getenv("EPICS_PVA_AUTO_ADDR_LIST") {
        // Present-but-invalid preserves the default (`true`), matching
        // pvxs which leaves `autoAddrList` untouched on a bad value.
        Some(v) => parse_bool("EPICS_PVA_AUTO_ADDR_LIST", &v).unwrap_or(true),
        None => true,
    }
}

/// `EPICS_PVAS_AUTO_BEACON_ADDR_LIST` — default YES. When truthy,
/// beacons fan out to each interface's limited broadcast (255.255.255.255
/// scoped to the NIC).
///
/// pvxs `config.cpp:426-432` falls back to
/// `EPICS_PVA_AUTO_ADDR_LIST` when the server-specific var is unset
/// so shared deployment config still drives the server's beacon
/// auto-discovery.
pub fn auto_beacon_addr_list_enabled() -> bool {
    auto_beacon_addr_list_enabled_opt().unwrap_or(true)
}

/// Presence-aware [`auto_beacon_addr_list_enabled`] — `None` when neither
/// `EPICS_PVAS_AUTO_BEACON_ADDR_LIST` nor `EPICS_PVA_AUTO_ADDR_LIST` is
/// set, so `with_env` preserves a caller-supplied `auto_beacon`.
pub fn auto_beacon_addr_list_enabled_opt() -> Option<bool> {
    // pvxs PickOne (config.cpp:430-432): first-present of the two vars
    // wins; the var name is carried into `parse_bool` for the diagnostic.
    // A present-but-invalid value yields `None` here so `with_env`
    // preserves the caller-supplied `auto_beacon` (matching pvxs's
    // leave-destination-unchanged-on-invalid contract), instead of the
    // old `false` collapse.
    let (name, raw) = getenv("EPICS_PVAS_AUTO_BEACON_ADDR_LIST")
        .map(|v| ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", v))
        .or_else(|| getenv("EPICS_PVA_AUTO_ADDR_LIST").map(|v| ("EPICS_PVA_AUTO_ADDR_LIST", v)))?;
    parse_bool(name, &raw)
}

/// `EPICS_PVAS_BEACON_PERIOD` — default 15s. Controls the *short*
/// burst-interval; see [`crate::server_native::PvaServerConfig`]
/// for the burst-then-slowdown semantics. Rust extension — pvxs has no
/// configurable beacon interval (fixed 15s/180s, `src/server.cpp:45-46`).
///
/// Returns a [`Duration`] built with
/// [`epics_base_rs::runtime::time::duration_from_secs`] so a
/// sub-second positive request (`0.5`) is honored as 500ms rather than
/// truncated to zero. The 100ms floor is applied *after* the float
/// conversion, so every `0 < value` survives as a real delay instead of
/// collapsing into a `Duration::ZERO` emit-loop.
pub fn beacon_period() -> Duration {
    beacon_period_opt().unwrap_or(Duration::from_secs(15))
}

/// Presence-aware [`beacon_period`] — `None` when `EPICS_PVAS_BEACON_PERIOD`
/// is unset (or rejected as non-positive/non-finite), so `with_env`
/// preserves a caller-supplied `beacon_period`.
pub fn beacon_period_opt() -> Option<Duration> {
    getenv("EPICS_PVAS_BEACON_PERIOD")
        // Negatives, zero, NaN, infinity, and out-of-range values are
        // rejected by the shared resolver, so the conversion cannot panic.
        .and_then(|s| parse_timeout_env("EPICS_PVAS_BEACON_PERIOD", &s))
        .map(epics_base_rs::runtime::time::duration_from_secs)
        .map(|d| d.max(Duration::from_millis(100)))
}

/// `EPICS_PVAS_BEACON_PERIOD_LONG` — explicit long-interval override.
/// `None` falls back to 12× the short interval (pvxs 15→180 ratio).
/// Sub-second precision preserved via
/// [`epics_base_rs::runtime::time::duration_from_secs`] with a
/// post-conversion 100ms floor, same as [`beacon_period`].
pub fn beacon_period_long() -> Option<Duration> {
    getenv("EPICS_PVAS_BEACON_PERIOD_LONG")
        .and_then(|s| parse_timeout_env("EPICS_PVAS_BEACON_PERIOD_LONG", &s))
        .map(epics_base_rs::runtime::time::duration_from_secs)
        .map(|d| d.max(Duration::from_millis(100)))
}

/// `EPICS_PVAS_MAX_CONNECTIONS` — server hard cap on simultaneous
/// client connections. Excess accept()s are immediately closed. Default
/// 1024.
pub fn max_connections() -> usize {
    max_connections_opt().unwrap_or(1024)
}

/// Presence-aware [`max_connections`] — `None` when
/// `EPICS_PVAS_MAX_CONNECTIONS` is unset or non-positive.
pub fn max_connections_opt() -> Option<usize> {
    getenv("EPICS_PVAS_MAX_CONNECTIONS")
        .and_then(|s| s.parse::<usize>().ok())
        .filter(|&v| v > 0)
}

/// `EPICS_PVA_CONN_TMO` — connection idle timeout (default 30s, pvxs
/// uses 30s for ECHO probe interval too). When the connection is idle
/// for this long, the client sends an ECHO; without a response within
/// the same window it declares the link dead.
///
/// Returned as `f64` so an operator's fractional seconds survive to the
/// TCP-timeout owners. pvxs keeps the configured value as a `double`
/// (`config.cpp:211-227 parse_timeout`) and each owner applies the
/// `tmoScale` (4/3) and the `enforceTimeout` floor (`config.cpp:373-391`);
/// truncating to integer seconds here would shorten e.g. `2.5` to `2`
/// before any owner scaled it.
pub fn conn_timeout_secs() -> f64 {
    conn_timeout_secs_opt().unwrap_or(CONN_TMO_DEFAULT)
}

/// pvxs's configured `EPICS_PVA_CONN_TMO` default (`config.cpp:482`
/// publishes `tcpTimeout/tmoScale`).
const CONN_TMO_DEFAULT: f64 = 30.0;

/// pvxs's `tcpTimeout` with no `EPICS_PVA_CONN_TMO`: the configured
/// default through the 4/3 scale, 40 s (`server.h:176`, `client.h:1040`).
pub(crate) fn default_tcp_timeout() -> Duration {
    epics_base_rs::runtime::time::duration_from_secs(effective_tcp_timeout_secs(CONN_TMO_DEFAULT))
}

/// Presence-aware [`conn_timeout_secs`] — `None` when `EPICS_PVA_CONN_TMO`
/// is unset (or non-positive/non-finite), so `with_env` preserves a
/// caller-supplied `idle_timeout`. The 4/3 scale and the `>= 2s` clamp
/// belong to each effective-timeout owner (pvxs `parse_timeout` /
/// `enforceTimeout`), not to this parser, so the raw positive-finite
/// double is returned unscaled.
pub fn conn_timeout_secs_opt() -> Option<f64> {
    getenv("EPICS_PVA_CONN_TMO").and_then(|s| parse_timeout_env("EPICS_PVA_CONN_TMO", &s))
}

/// `EPICS_PVAS_SEND_TMO` — the server's write timeout, overriding the
/// effective `EPICS_PVA_CONN_TMO` pvxs arms it with (40 s by default; see
/// `PvaServerConfig::send_timeout`). Floored at 0.1s so a misconfigured `0`
/// doesn't make every send instantly fail.
pub fn send_timeout_secs() -> f64 {
    send_timeout_secs_opt().unwrap_or_else(|| effective_tcp_timeout_secs(conn_timeout_secs()))
}

/// Presence-aware [`send_timeout_secs`] — `None` when `EPICS_PVAS_SEND_TMO`
/// is unset (or non-positive/non-finite).
pub fn send_timeout_secs_opt() -> Option<f64> {
    getenv("EPICS_PVAS_SEND_TMO")
        .and_then(|s| parse_timeout_env("EPICS_PVAS_SEND_TMO", &s))
        .map(|v| v.max(0.1))
}

/// `EPICS_PVAS_TLS_HANDSHAKE_TMO` — server-side TLS handshake timeout
/// (default 10s). Without an upper bound on `TlsAcceptor::accept` a
/// peer that completes TCP but stalls during ClientHello holds a slot
/// in `max_connections` until OS keepalive reaps the half-open TCP
/// (~30s on default keepalive); coordinated peers can exhaust the
/// connection limit. Floored at 1.0s.
pub fn tls_handshake_timeout_secs() -> f64 {
    tls_handshake_timeout_secs_opt().unwrap_or(10.0)
}

/// Presence-aware [`tls_handshake_timeout_secs`] — `None` when
/// `EPICS_PVAS_TLS_HANDSHAKE_TMO` is unset (or non-positive/non-finite).
pub fn tls_handshake_timeout_secs_opt() -> Option<f64> {
    getenv("EPICS_PVAS_TLS_HANDSHAKE_TMO")
        .and_then(|s| parse_timeout_env("EPICS_PVAS_TLS_HANDSHAKE_TMO", &s))
        .map(|v| v.max(1.0))
}

/// Non-pvxs fallback password for a server-side TLS keychain.
///
/// pvxs has no `*_TLS_KEYCHAIN_PASSWORD` variable: it sources the
/// PKCS#12 password solely from the `;password` suffix of the keychain
/// spec (`ossl.cpp:223-229` on pvxs `tls` `b3a10bf0`, see
/// [`split_keychain_spec`]). This helper is a Rust-only convenience
/// consulted ONLY when the keychain spec
/// carries no inline `;` suffix. It reads
/// `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD`, falling back to
/// `EPICS_PVA_TLS_KEYCHAIN_PASSWORD`. `$(VAR)` / `${VAR}` refs are
/// expanded (PVA-466) so operators can template
/// `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD="$(SECRET_DIR)/..."` style
/// indirections. Returns `None` when neither variable is set; an empty
/// string is preserved as `Some("")` (a deliberately password-less
/// PKCS#12 is distinct from "unset").
pub fn server_tls_keychain_password() -> Option<OsString> {
    env::get("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD")
        .or_else(|| env::get("EPICS_PVA_TLS_KEYCHAIN_PASSWORD"))
        .map(expand_dollar_vars)
}

/// Keychain path for a server-side TLS endpoint.
///
/// Reads `EPICS_PVAS_TLS_KEYCHAIN`, falling back to `EPICS_PVA_TLS_KEYCHAIN`
/// when the server-specific form is unset — matching pvxs `Config::server()`
/// `pickone({"EPICS_PVAS_TLS_KEYCHAIN", "EPICS_PVA_TLS_KEYCHAIN"})`
/// (`config.cpp:479`, `tls` `b3a10bf0`), which takes the first variable
/// present. A server configured with only the shared `EPICS_PVA_TLS_KEYCHAIN`
/// must still enable TLS (pvxs does); reading the server-specific form alone
/// left such a server with TLS silently disabled. The client path stays
/// `EPICS_PVA_TLS_KEYCHAIN`-only (pvxs `config.cpp:654`, `tls` `b3a10bf0`).
/// `$(VAR)` / `${VAR}` refs are expanded (PVA-466 parity). Returns `None`
/// when neither variable is set, or the one taken is empty: an empty
/// `EPICS_PVAS_TLS_KEYCHAIN` keeps a server off the shared keychain. Like the
/// client's two, it is also `None` while [`tls_disabled`].
pub fn server_tls_keychain() -> Option<OsString> {
    server_tls_keychain_and_variable().map(|(keychain, _)| keychain)
}

/// The keychain variable a host's clients and servers share.
pub(crate) const SHARED_TLS_KEYCHAIN: &str = "EPICS_PVA_TLS_KEYCHAIN";

/// [`server_tls_keychain`] and the variable that names it.
pub(crate) fn server_tls_keychain_and_variable() -> Option<(OsString, &'static str)> {
    named_keychain(&["EPICS_PVAS_TLS_KEYCHAIN", SHARED_TLS_KEYCHAIN])
}

/// `EPICS_PVA_TLS_KEYCHAIN`, the keychain of a client; `None` when unset or
/// empty.
pub fn client_tls_keychain() -> Option<OsString> {
    named_keychain(&[SHARED_TLS_KEYCHAIN]).map(|(keychain, _)| keychain)
}

/// `EPICS_PVA_TLS_CA_KEYCHAIN`, further root CAs for a client, which pvxs
/// does not have; `None` when unset or empty.
pub fn client_tls_ca_keychain() -> Option<OsString> {
    named_keychain(&["EPICS_PVA_TLS_CA_KEYCHAIN"]).map(|(keychain, _)| keychain)
}

/// Whether `EPICS_PVA_TLS_DISABLE` is `YES`, `1` or `TRUE` in any case, which
/// turns off the TLS the other variables configure, a server's included.
pub fn tls_disabled() -> bool {
    getenv("EPICS_PVA_TLS_DISABLE").is_some_and(|v| {
        ["YES", "1", "TRUE"]
            .iter()
            .any(|on| v.trim().eq_ignore_ascii_case(on))
    })
}

fn named_keychain(variables: &[&'static str]) -> Option<(OsString, &'static str)> {
    if tls_disabled() {
        return None;
    }
    let (value, variable) = variables
        .iter()
        .find_map(|&variable| Some((env::get(variable)?, variable)))?;
    // Before the expansion: a reference to an unset variable names a keychain
    // that cannot be loaded, not the absence of one.
    (!value.is_empty()).then(|| (expand_dollar_vars(value), variable))
}

/// TLS option string for a server-side endpoint.
///
/// Reads `EPICS_PVAS_TLS_OPTIONS`, falling back to `EPICS_PVA_TLS_OPTIONS`
/// when the server-specific form is unset — matching pvxs `Config::server()`
/// `pickone({"EPICS_PVAS_TLS_OPTIONS", "EPICS_PVA_TLS_OPTIONS"})`
/// (`config.cpp:483`, `tls` `b3a10bf0`), which takes the first variable
/// present and ignores the other (no merge). An operator who sets only the
/// server form (e.g. `EPICS_PVAS_TLS_OPTIONS=client_cert=require`) must see
/// it honoured; reading the shared `EPICS_PVA_TLS_OPTIONS` alone silently
/// dropped the requirement and let the server accept certless clients
/// (fail-open). Options are not `$(VAR)`-expanded (pvxs parity; the string is
/// option tokens like `client_cert=require`, not a path). Empty when neither
/// set.
pub fn server_tls_options() -> String {
    server_tls_options_and_variable().0
}

/// The variables a server's TLS identity is loaded from, as they read now.
#[derive(PartialEq, Eq)]
pub(crate) struct ServerTlsEnv {
    keychain: Option<OsString>,
    password: Option<OsString>,
    options: String,
}

impl ServerTlsEnv {
    pub(crate) fn read() -> Self {
        Self {
            keychain: server_tls_keychain(),
            password: server_tls_keychain_password(),
            options: server_tls_options(),
        }
    }
}

fn server_tls_options_and_variable() -> (String, &'static str) {
    ["EPICS_PVAS_TLS_OPTIONS", "EPICS_PVA_TLS_OPTIONS"]
        .into_iter()
        .find_map(|variable| Some((getenv(variable)?, variable)))
        .unwrap_or_default()
}

/// What [`server_tls_options`] says; `None` where it says nothing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct ServerTlsOptions {
    pub(crate) require_client_cert: Option<bool>,
    pub(crate) disable_plaintext: Option<bool>,
}

impl ServerTlsOptions {
    /// Each option as `self` says, else as `in_code` does.
    pub(crate) fn or(self, in_code: Self) -> Self {
        let Self {
            require_client_cert,
            disable_plaintext,
        } = self;
        Self {
            require_client_cert: require_client_cert.or(in_code.require_client_cert),
            disable_plaintext: disable_plaintext.or(in_code.disable_plaintext),
        }
    }

    /// `parseTLSOptions` (`config.cpp:435-465`, `tls` `b3a10bf0`): `key=value`
    /// tokens between whitespace, the later of two counts, and a key it does
    /// not know is logged and ignored. A value it does not know pvxs ignores
    /// too; here it is an error, as each option is a protection someone asked
    /// for, and so is what is left of the text when it names one of the two, for
    /// the same reason. Case, `-` for `_` and quotes make no other key of one.
    ///
    /// `disable_plaintext` is on no branch of upstream pvxs. It takes `true`
    /// and `false`, and what pvxs's `parse_bool` (`config.cpp:276-287`) takes:
    /// `YES`, `NO`, `1` and `0`.
    pub(crate) fn from_env() -> Result<Self, String> {
        let (options, variable) = server_tls_options_and_variable();
        let mut read = Self::default();
        let mut unknown = Vec::new();
        for option in options.split_ascii_whitespace() {
            let (key, value) = option.split_once('=').unwrap_or((option, ""));
            let [key, value] = [key, value].map(|s| s.trim_matches(['"', '\'']));
            let key = key.to_ascii_lowercase().replace('-', "_");
            let is = |spellings: &[&str]| spellings.iter().any(|s| value.eq_ignore_ascii_case(s));
            let (setting, known, usage) = match key.as_str() {
                "client_cert" => (
                    &mut read.require_client_cert,
                    match value {
                        "require" => Some(true),
                        "optional" => Some(false),
                        _ => None,
                    },
                    CLIENT_CERT_OPTION,
                ),
                "disable_plaintext" => (
                    &mut read.disable_plaintext,
                    match value {
                        _ if is(&["true", "yes", "1"]) => Some(true),
                        _ if is(&["false", "no", "0"]) => Some(false),
                        _ => None,
                    },
                    DISABLE_PLAINTEXT_OPTION,
                ),
                _ => {
                    unknown.push(option);
                    continue;
                }
            };
            *setting = Some(known.ok_or_else(|| {
                format!(
                    "{variable}: cannot read the value of `{option}`: use `{usage}`. \
                     {OPTIONS_SEPARATED}"
                )
            })?);
        }
        if let Some(meant) = misspelt_tls_option(&unknown) {
            return Err(format!(
                "{variable}: unknown TLS option `{}`: did you mean `{meant}`? {OPTIONS_SEPARATED}",
                unknown.join(" ")
            ));
        }
        for option in unknown {
            crate::pvxs_log::log(
                crate::pvxs_log::CONFIG,
                crate::pvxs_log::Level::Warn,
                format_args!("{variable}: ignore unknown TLS option key {option}"),
            );
        }
        Ok(read)
    }
}

const CLIENT_CERT_OPTION: &str = "client_cert=require|optional";
const DISABLE_PLAINTEXT_OPTION: &str = "disable_plaintext=true|false";

const OPTIONS_SEPARATED: &str = "Options are separated by blanks";

/// The one of the two options that the `unknown` ones, read as one text, stand
/// for. Whatever is no letter or digit may stand for the `_` of a name or its
/// `=`: a name counts wherever its letters follow each other, and so do whole
/// words that two letters or fewer turn into it. `plain` stands for
/// `disable_plaintext`: pvxs has none. Any other option may be a newer pvxs's.
fn misspelt_tls_option(unknown: &[&str]) -> Option<&'static str> {
    let text = unknown.join(" ").to_lowercase();
    let words: Vec<_> = text
        .split(|c: char| !c.is_alphanumeric())
        .filter(|word| !word.is_empty())
        .collect();
    let letters = |s: &str| s.chars().collect::<Vec<_>>();
    let means = |name: &str| {
        let name = name.replace('_', "");
        let is_near = |run: &[&str]| is_within_edits(2, &letters(&run.concat()), &letters(&name));
        words.concat().contains(&name)
            || (1..=name.len()).any(|count| words.windows(count).any(is_near))
    };
    if means("client_cert") {
        Some(CLIENT_CERT_OPTION)
    } else if means("disable_plaintext") || text.contains("plain") {
        Some(DISABLE_PLAINTEXT_OPTION)
    } else {
        None
    }
}

/// Whether `edits` letters inserted, dropped, changed or swapped with their
/// neighbour, or fewer, turn `a` into `b`.
fn is_within_edits(edits: usize, a: &[char], b: &[char]) -> bool {
    let same = a.iter().zip(b).take_while(|(a, b)| a == b).count();
    let (a, b) = (&a[same..], &b[same..]);
    if a.is_empty() && b.is_empty() {
        return true;
    }
    let Some(left) = edits.checked_sub(1) else {
        return false;
    };
    let after = |dropped: usize, inserted: usize| {
        a.len() >= dropped
            && b.len() >= inserted
            && is_within_edits(left, &a[dropped..], &b[inserted..])
    };
    let swapped = matches!((a, b), ([a, c, ..], [b, d, ..]) if a == d && c == b);
    after(1, 0) || after(0, 1) || after(1, 1) || (swapped && after(2, 2))
}

/// `disable_plaintext` in the server TLS options
/// (`EPICS_PVAS_TLS_OPTIONS` → `EPICS_PVA_TLS_OPTIONS`, see
/// [`server_tls_options`]); `None` when they do not name it. Options that
/// cannot be read, which
/// [`with_tls_env`](crate::server_native::PvaServerConfig::with_tls_env)
/// refuses, count as `true`.
pub fn server_tls_disable_plaintext_opt() -> Option<bool> {
    ServerTlsOptions::from_env().map_or(Some(true), |options| options.disable_plaintext)
}

/// Non-pvxs fallback password for a client-side TLS keychain.
///
/// pvxs sources the PKCS#12 password from the `;password` suffix of the
/// keychain spec (`ossl.cpp:223-229` on pvxs `tls` `b3a10bf0`, see
/// [`split_keychain_spec`]), not from a dedicated env var. This Rust-only
/// convenience is consulted
/// ONLY when the keychain spec carries no inline `;` suffix. Reads
/// `EPICS_PVA_TLS_KEYCHAIN_PASSWORD`; `$(VAR)` / `${VAR}` refs are
/// expanded. Returns `None` when unset.
pub fn client_tls_keychain_password() -> Option<OsString> {
    env::get("EPICS_PVA_TLS_KEYCHAIN_PASSWORD").map(expand_dollar_vars)
}

/// Split a TLS keychain spec into `(path, inline_password)` the way pvxs
/// `ossl.cpp:223-229` does: text before the FIRST `;` is the keychain
/// path, text after it (when a `;` is present) is the PKCS#12 password.
///
/// The `ossl.cpp` citations here and in `crate::auth::tls` name pvxs `tls`
/// `b3a10bf0`: `src/ossl.cpp` is on no default-branch revision of pvxs, so the
/// crate's pin table — *no settled pin* for `pvxs` — cannot resolve them.
/// `tls` is the unmerged upstream x509 branch on `epics-base/pvxs`.
///
/// - `"cert.p12"`        → `("cert.p12", None)`     (no inline password)
/// - `"cert.p12;secret"` → `("cert.p12", Some("secret"))`
/// - `"cert.p12;"`       → `("cert.p12", Some(""))` (explicit empty password)
/// - `"cert.p12;a;b"`    → `("cert.p12", Some("a;b"))` (split at FIRST `;`)
///
/// `Some("")` (a deliberately password-less PKCS#12) is distinct from
/// `None` (no inline password — the caller may then consult the non-pvxs
/// `*_TLS_KEYCHAIN_PASSWORD` fallback). The inline suffix is the pvxs
/// source of truth and takes precedence at the call sites.
pub fn split_keychain_spec(spec: impl AsRef<OsStr>) -> (PathBuf, Option<OsString>) {
    let spec = spec.as_ref();
    let bytes = spec.as_encoded_bytes();
    match bytes.iter().position(|&b| b == b';') {
        Some(i) => {
            // SAFETY: both halves are cut from `spec` at an ASCII `;`.
            let (path, password) = unsafe {
                (
                    OsStr::from_encoded_bytes_unchecked(&bytes[..i]),
                    OsStr::from_encoded_bytes_unchecked(&bytes[i + 1..]),
                )
            };
            (path.into(), Some(password.to_owned()))
        }
        None => (spec.into(), None),
    }
}

/// Resolve a `EPICS_PVA*_INTF_ADDR_LIST` value to a deduplicated list of
/// bind addresses, each with its token's own port, 0 when it names none.
///
/// pvxs parses interface lists through the SAME `split_addr_into` /
/// `SockEndpoint` path as every other address list (config.cpp:151-183,
/// 418-419, 592-593), so a DNS hostname is resolved before it constrains
/// the bind/search interfaces: `SockEndpoint` calls `SockAddr::setAddress`
/// (util.cpp:523-540), which falls back to a synchronous DNS lookup,
/// IPv4-preferred. The earlier `parse::<IpAddr>()`-only split dropped any
/// hostname token, silently turning a constrained interface list into the
/// empty all-NIC default (client search/broadcast) or wildcard bind
/// (server listener) — a broader exposure than pvxs.
///
/// The list comes back in pvxs's `split_addr_into` order, `default_port` in the key
/// only: the port stays 0 in the entry itself, so the bind fills it from the
/// port the server ends up with, an explicit one included. A multicast entry keeps its `@iface`: the server expands it into
/// an interface of its own (`config.cpp:497-509`). An invalid entry is
/// dropped as [`parse_endpoints_with_port`] drops it; the environment's lists
/// fail or log as pvxs's do.
pub fn resolve_intf_addr_list(value: &str, default_port: u16) -> Vec<Endpoint> {
    split_order(parse_endpoints_with_port(value, 0), default_port)
}

/// pvxs `SockEndpoint`'s text (`config.cpp:125-135`): the modifiers print
/// for a multicast address only, and an unset TTL is pvxs's `-1`
/// (`osiSockExt.h:142`), so `pvxsr` shows a bare `224.0.2.3` as
/// `224.0.2.3,-1`; a TTL of 0 prints nothing. Beyond pvxs, a link-local
/// address prints its interface as given while there is none of that name.
pub(crate) fn sock_endpoint_text(ep: &Endpoint) -> String {
    let group = ep.addr.ip().is_multicast();
    let link_local = ep.is_scoped_by_iface();
    let named = |by: bool| ep.iface.as_ref().filter(|_| by);
    let index = named(ep.scoped || link_local).and_then(|n| super::iface::index_of_name(n));
    let index = index.map(|i| i.to_string());
    let scope = index.as_ref().or(named(ep.scoped));
    let mut text = match scope {
        Some(_) => text_on_scope(ep.addr, scope),
        None => sock_addr_text(ep.addr),
    };
    if group && ep.ttl != 0 {
        text.push_str(&format!(",{}", ep.ttl));
    }
    if let Some(iface) = named((group || link_local) && scope.is_none()) {
        text.push_str(&format!("@{iface}"));
    }
    text
}

/// pvxs `SockAddr`'s text (`util.cpp:660-690`): `[v6]%scope`, and no port
/// when it is 0.
pub(crate) fn sock_addr_text(addr: SocketAddr) -> String {
    let scope = match addr {
        SocketAddr::V6(a) if a.scope_id() != 0 => Some(a.scope_id().to_string()),
        _ => None,
    };
    text_on_scope(addr, scope.as_ref())
}

fn text_on_scope(addr: SocketAddr, scope: Option<&String>) -> String {
    let mut text = match addr {
        SocketAddr::V4(a) => a.ip().to_string(),
        SocketAddr::V6(a) => format!("[{}]", a.ip()),
    };
    if let Some(scope) = scope {
        text.push_str(&format!("%{scope}"));
    }
    if addr.port() != 0 {
        text.push_str(&format!(":{}", addr.port()));
    }
    text
}

/// `EPICS_PVA_INTF_ADDR_LIST` as endpoints, multicast modifiers kept: the
/// client's `Config::interfaces`.
pub fn client_intf_endpoints() -> Vec<Endpoint> {
    getenv("EPICS_PVA_INTF_ADDR_LIST")
        .map(|s| split_addr_list("EPICS_PVA_INTF_ADDR_LIST", &s, 0))
        .unwrap_or_default()
}

/// Parse `EPICS_PVA_INTF_ADDR_LIST` — client-side interface bind list.
/// Empty = bind to 0.0.0.0 (default behaviour). DNS hostnames resolve
/// (IPv4-preferred) and `$(VAR)` / `${VAR}` refs expand. An `IpAddr` has no
/// interface: [`client_intf_endpoints`] has the one of a link-local entry.
pub fn list_intf_addresses() -> Vec<IpAddr> {
    let mut out: Vec<IpAddr> = Vec::new();
    for ip in client_intf_endpoints().iter().map(|ep| ep.addr.ip()) {
        if !out.contains(&ip) {
            out.push(ip);
        }
    }
    out
}

/// `EPICS_PVAS_INTF_ADDR_LIST`, the server's interfaces, a port-less entry
/// left at 0 for the bind to fill from `tcp_port`. `None` when unset; an
/// invalid entry fails it as pvxs's `required=true` does
/// (`config.cpp:418-419`). The server has no `EPICS_PVA_INTF_ADDR_LIST`
/// fallback: pvxs reads that one for the client only (`config.cpp:418` vs
/// `592`), and softIocPVX 1.5.3 with only `EPICS_PVA_INTF_ADDR_LIST=10.99.99.99`
/// serves on the wildcard.
pub fn server_intf_addr_list_opt() -> Result<Option<Vec<Endpoint>>, String> {
    // The server reads `EPICS_PVAS_SERVER_PORT` before the interface list
    // (`config.cpp:402-419`), so that port is in the strings it sorts.
    match getenv("EPICS_PVAS_INTF_ADDR_LIST") {
        Some(raw) => split_addr_list_required(&raw, pvas_server_port()).map(Some),
        None => Ok(None),
    }
}

/// [`server_intf_addr_list_opt`], empty when unset.
pub fn server_intf_addr_list() -> Result<Vec<Endpoint>, String> {
    Ok(server_intf_addr_list_opt()?.unwrap_or_default())
}

/// [`server_intf_addr_list_opt`] on a given value: a server interface list
/// from somewhere other than the environment (pva-gateway-rs's `interface`)
/// parses, sorts and fails exactly as the env list does. `default_port` goes
/// into the sort key only; the entries keep 0 so the server's resolved port
/// still reaches the bind.
pub fn resolve_server_intf_addr_list(
    raw: &str,
    default_port: u16,
) -> Result<Option<Vec<Endpoint>>, String> {
    let eps = split_addr_list_required(raw, default_port)?;
    Ok((!eps.is_empty()).then_some(eps))
}

/// `EPICS_PVAS_IGNORE_ADDR_LIST`, the peers whose UDP searches the server
/// drops, pvxs `Config::ignoreAddrs`; their TCP connections are served. Each
/// entry is an IP and a port, 0 matching any port from that IP, and for a
/// link-local IP the interface it is on. `None` when unset; an invalid entry
/// fails it as pvxs's `required=true` does (`config.cpp:422-423`).
pub fn server_ignore_addr_list_opt() -> Result<Option<Vec<Endpoint>>, String> {
    getenv("EPICS_PVAS_IGNORE_ADDR_LIST")
        .map(|raw| split_addr_list_required(&raw, 0))
        .transpose()
}

/// [`server_ignore_addr_list_opt`], empty when unset.
pub fn server_ignore_addr_list() -> Result<Vec<Endpoint>, String> {
    Ok(server_ignore_addr_list_opt()?.unwrap_or_default())
}

/// Parse `EPICS_PVAS_BEACON_ADDR_LIST` — explicit beacon destinations
/// (default port = `EPICS_PVAS_BROADCAST_PORT`). Falls back to empty
/// when unset (caller should auto-discover NIC broadcasts).
///
/// pvxs `config.cpp:426-432` falls back to
/// `EPICS_PVA_ADDR_LIST` when the server-specific list isn't set
/// (shared deployment config). Pre-fix Rust read only the
/// `EPICS_PVAS_*` var, so a site that listed beacon targets in
/// `EPICS_PVA_ADDR_LIST` had no beacons emitted.
pub fn server_beacon_addr_list() -> Vec<SocketAddr> {
    server_beacon_addr_list_opt().unwrap_or_default()
}

/// Presence-aware [`server_beacon_addr_list`] — `None` when neither
/// `EPICS_PVAS_BEACON_ADDR_LIST` nor `EPICS_PVA_ADDR_LIST` is set, so
/// `with_env` preserves caller-supplied `beacon_destinations`. Address-only
/// projection of [`server_beacon_endpoints_opt`], a v6 group's interface as
/// its scope.
pub fn server_beacon_addr_list_opt() -> Option<Vec<SocketAddr>> {
    server_beacon_endpoints_opt().map(|eps| fixed_addrs(&eps))
}

/// Endpoint-preserving variant of [`server_beacon_addr_list_opt`]: keeps each
/// beacon destination's multicast TTL / interface modifiers so the UDP send
/// path can apply `IP_MULTICAST_TTL` / outgoing-interface selection per pvxs
/// (`evhelper.cpp:556-592`). Same env source + fallback
/// (`EPICS_PVAS_BEACON_ADDR_LIST` → `EPICS_PVA_ADDR_LIST`, `config.cpp:426-432`).
pub fn server_beacon_endpoints_opt() -> Option<Vec<Endpoint>> {
    server_beacon_endpoints_on(server_broadcast_port())
}

/// [`server_beacon_endpoints_opt`] with a port-less entry taking
/// `default_port`, a configuration's own `udp_port` (`config.cpp:427`).
pub(crate) fn server_beacon_endpoints_on(default_port: u16) -> Option<Vec<Endpoint>> {
    let (name, raw) = ["EPICS_PVAS_BEACON_ADDR_LIST", "EPICS_PVA_ADDR_LIST"]
        .into_iter()
        .find_map(|name| getenv(name).map(|raw| (name, raw)))?;
    Some(split_addr_list(name, &raw, default_port))
}

/// Discover per-NIC IPv4 broadcast addresses. Used to fan SEARCH
/// requests / BEACONs across all subnets the host is attached to.
/// Skips loopback and interfaces without a broadcast address.
///
/// Enumerates through [`epics_base_rs::net::iface_v4`], so it exists on every
/// target. The eligibility and destination rules
/// are `IfaceV4::search_destination`'s, which are C's
/// (`osdNetIfAddrs.c:130-151`): up and non-loopback, the broadcast address
/// unless it is `0.0.0.0`, else a point-to-point peer. The `if-addrs` version
/// this replaces tested neither `IFF_UP` nor the point-to-point case, so a
/// configured-but-down NIC contributed a destination and a VPN tunnel
/// contributed none.
pub fn list_broadcast_addresses(port: u16) -> Vec<SocketAddr> {
    epics_base_rs::net::iface_v4::broadcast_addrs()
        .into_iter()
        .map(|ip| SocketAddr::new(IpAddr::V4(ip), port))
        .collect()
}

/// pvxs `expandAddrList` (`config.cpp:284-308`): C
/// `osiSockDiscoverBroadcastAddresses` matched to each interface — every
/// NIC's destination for a wildcard, `127.0.0.1` itself for `127.0.0.1`
/// (`osdNetIfAddrs.c:42-55`), else the destination of the NIC holding that
/// address. No limited broadcast. An empty list expands to nothing: pvxs
/// makes the unconfigured default `0.0.0.0` before it gets here
/// (`config.cpp:491-493`).
pub fn expand_addr_list(interfaces: &[Ipv4Addr], port: u16) -> Vec<SocketAddr> {
    let host = epics_base_rs::net::iface_v4::enumerate().unwrap_or_default();
    expand_addr_list_over(&host, interfaces, port)
}

/// [`expand_addr_list`] over `host`, interfaces already enumerated.
pub(crate) fn expand_addr_list_over(
    host: &[epics_base_rs::net::iface_v4::IfaceV4],
    interfaces: &[Ipv4Addr],
    port: u16,
) -> Vec<SocketAddr> {
    let mut out = Vec::new();
    for &want in interfaces {
        if want == Ipv4Addr::LOCALHOST {
            out.push(want);
            continue;
        }
        out.extend(
            host.iter()
                .filter(|i| want.is_unspecified() || i.ip == want)
                .filter_map(|i| i.search_destination()),
        );
    }
    out.into_iter()
        .map(|ip| SocketAddr::new(IpAddr::V4(ip), port))
        .collect()
}

/// pvxs idle-timeout scale (`config.cpp:149` `tmoScale = 4.0/3.0`): a
/// configured `EPICS_PVA_CONN_TMO` of 30 s yields a 40 s effective
/// inactivity timeout, so the server's reap window does not race a Java
/// client's 30 s echo cadence. The raw env parser [`conn_timeout_secs`]
/// keeps the *configured* seconds; `Config` is the effective-timeout
/// owner that applies this scale (`parse_timeout`, `config.cpp:211-227`).
const TMO_SCALE: f64 = 4.0 / 3.0;

/// Clamp an effective (already `4/3`-scaled) TCP idle timeout to the pvxs
/// bounds, mirroring `enforceTimeout` (`config.cpp:373-391`). A
/// non-finite, non-positive, or `>= time_t::max` value resets to the 40 s
/// default; anything under the 2 s floor is raised to 2 s, so a
/// misconfigured timeout can never fall below the echo cadence.
fn enforce_timeout(tmo: &mut f64) {
    if !tmo.is_finite() || *tmo <= 0.0 || *tmo >= i64::MAX as f64 {
        *tmo = 40.0;
    } else if *tmo < 2.0 {
        *tmo = 2.0;
    }
}

/// `secs` through `enforceTimeout`.
pub(crate) fn enforced_timeout(secs: f64) -> Duration {
    let mut tmo = secs;
    enforce_timeout(&mut tmo);
    epics_base_rs::runtime::time::duration_from_secs(tmo)
}

/// The ECHO cadence for an *effective* (already scaled + `enforceTimeout`d)
/// TCP timeout: pvxs `max(1.0, min(15.0, tcpTimeout * 3.0/8.0))`
/// (`clientconn.cpp:163`) — "tcpTimeout(40) -> 15 second echo period,
/// bound echo to range [1, 15]".
///
/// SINGLE OWNER of "effective TCP timeout → echo period". Both the
/// env-derived `client_native::server_conn::heartbeat_interval` and the
/// per-connection heartbeat task (which uses the builder-supplied
/// `tcp_timeout`) derive their cadence here, so a connection cannot echo on
/// a different clock than the API says it does.
///
/// The 15 s CAP is the half C keeps and the port dropped: without it a
/// large CONN_TMO stretched the echo period without bound (a 100 s CONN_TMO
/// echoed every 50 s instead of C's 15 s), so a peer that had already
/// stopped responding was probed far later than pvxs probes it (R17-36).
///
/// The input is always a finite, positive effective timeout — it comes from
/// [`effective_tcp_timeout_secs`] (which maps NaN / non-positive to 40 s) or
/// from a `Duration` — so `clamp`'s NaN caveat cannot be reached here.
pub fn echo_period_secs(tcp_timeout_secs: f64) -> f64 {
    (tcp_timeout_secs * 3.0 / 8.0).clamp(1.0, 15.0)
}

/// [`echo_period_secs`] as the period both echo tickers arm; its 1 s floor
/// is the `Period` floor.
pub fn echo_period(tcp_timeout: Duration) -> epics_base_rs::runtime::task::Period {
    epics_base_rs::runtime::task::Period::at_least(
        epics_base_rs::runtime::time::duration_from_secs(echo_period_secs(
            tcp_timeout.as_secs_f64(),
        )),
        epics_base_rs::runtime::task::Period::from_secs(std::num::NonZeroU64::MIN),
    )
}

/// The EFFECTIVE TCP inactivity timeout for a *configured*
/// `EPICS_PVA_CONN_TMO` value: the `tmoScale` (4/3) followed by pvxs
/// `enforceTimeout` (`config.cpp:373-391`), which C applies to the SCALED
/// `tcpTimeout` (`config.cpp:527`/`:650`, after `parse_timeout` already
/// multiplied by the scale).
///
/// SINGLE OWNER of "configured CONN_TMO → effective idle timeout". Both
/// ends derive their window here — the native server's `idle_timeout` and
/// the client's `heartbeat_timeout` — so neither can reproduce half the
/// rule. The rule has BOTH bounds: `>= double(time_t::max)` (or
/// non-finite / non-positive) resets to 40 s, and only then is the 2 s
/// floor applied. Reproducing the floor alone left `CONN_TMO` in
/// `[6.92e18, 9.22e18]` — values `parse_timeout` accepts, whose scaled
/// form crosses `time_t::max` — running with a ~1.2e19 s window where
/// pvxs falls back to 40 s (R17-34).
pub fn effective_tcp_timeout_secs(configured: f64) -> f64 {
    let mut tmo = configured * TMO_SCALE;
    enforce_timeout(&mut tmo);
    tmo
}

/// Give every port-less entry the list's default port, as the strings
/// pvxs `split_addr_into` stores do (`config.cpp:167-168`). The server's
/// interface list keeps 0 for its bind, so its `Config` copy is filled here.
fn set_default_port(eps: &mut [Endpoint], port: u16) {
    for e in eps.iter_mut() {
        if e.addr.port() == 0 {
            e.addr.set_port(port);
        }
    }
}

/// pvxs `expandAddrList` then `addGroups` (`config.cpp:284-336`): each v4
/// interface's broadcasts join `dest` with port 0 (`[::]` counts as
/// `0.0.0.0` on Linux), then every multicast entry of `dest` joins `ifaces`,
/// once per external interface when it names none.
fn auto_expand(ifaces: &mut Vec<Endpoint>, dest: &mut Vec<Endpoint>) {
    let v4: Vec<Ipv4Addr> = ifaces
        .iter()
        .filter_map(|e| match e.addr.ip() {
            IpAddr::V4(v4) => Some(v4),
            IpAddr::V6(v6) if cfg!(target_os = "linux") && v6.is_unspecified() => {
                Some(Ipv4Addr::UNSPECIFIED)
            }
            IpAddr::V6(_) => None,
        })
        .collect();
    dest.extend(expand_addr_list(&v4, 0).into_iter().map(Endpoint::from));
    let mut external: Option<Vec<String>> = None;
    for ep in dest.iter().filter(|ep| ep.addr.ip().is_multicast()) {
        if ep.iface.is_some() {
            ifaces.push(ep.clone());
        } else {
            let names = external.get_or_insert_with(|| super::iface::IfaceMap::current().names());
            for name in names.iter() {
                ifaces.push(Endpoint {
                    iface: Some(name.clone()),
                    ..ep.clone()
                });
            }
        }
    }
}

/// The effective PVA configuration value — a client+server union of
/// `pvxs::client::Config` and `pvxs::server::Config` (`config.cpp`),
/// seeded from the environment via [`Config::from_client_env`] /
/// [`Config::from_server_env`] and finalised by [`Config::expand_client`] /
/// [`Config::expand_server`].
///
/// `expand()` is the single owner that turns the *as-configured* value
/// into the *as-used* value: it normalises the protocol ports, fills the
/// wildcard interface, fans the auto-address / auto-beacon broadcasts
/// into the destination lists, gives each destination its effective
/// port, collapses duplicates, and clamps the idle timeout — mirroring
/// pvxs `Config::expand()` (`config.cpp:485-529` server, `:624-651`
/// client). The post-`expand()` value is what an effective-config
/// readback (`pvinfo -D`, `operator<<`) should render.
#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    /// `EPICS_PVA_BROADCAST_PORT` — UDP SEARCH / beacon port (pvxs
    /// `udp_port`); the default port for UDP address-list and beacon
    /// destinations.
    pub udp_port: u16,
    /// `EPICS_PVA_SERVER_PORT` — TCP server / name-server port (pvxs
    /// `tcp_port`).
    pub tcp_port: u16,
    /// `EPICS_PVA_AUTO_ADDR_LIST` — when set, `expand()` appends each
    /// interface's directed broadcast to [`Self::address_list`] and then
    /// clears the flag (pvxs `autoAddrList`, `config.cpp:640-644`).
    pub auto_addr_list: bool,
    /// `EPICS_PVAS_AUTO_BEACON_ADDR_LIST` — server analogue of
    /// `auto_addr_list` for [`Self::beacon_destinations`] (pvxs
    /// `auto_beacon`, `config.cpp:512-519`).
    pub auto_beacon: bool,
    /// `EPICS_PVA[S]_INTF_ADDR_LIST` — interface bind / broadcast-source
    /// list. Empty means the wildcard, which `expand()` fills with
    /// `0.0.0.0` (`config.cpp:492-494, 637-638`).
    pub interfaces: Vec<Endpoint>,
    /// `EPICS_PVA_ADDR_LIST` — UDP SEARCH targets. pva2pva treats these,
    /// together with [`Self::udp_port`], as UDP SEARCH destinations,
    /// never TCP name servers.
    pub address_list: Vec<Endpoint>,
    /// `EPICS_PVA_NAME_SERVERS` — persistent TCP SEARCH peers (distinct
    /// from [`Self::address_list`]).
    pub name_servers: Vec<SocketAddr>,
    /// `EPICS_PVAS_BEACON_ADDR_LIST` — explicit beacon destinations.
    pub beacon_destinations: Vec<Endpoint>,
    /// `EPICS_PVAS_IGNORE_ADDR_LIST` — peers to drop (`port == 0` matches
    /// any port from that IP).
    pub ignore_addrs: Vec<Endpoint>,
    /// Effective (`4/3`-scaled) TCP idle timeout, seconds. `expand()`
    /// clamps it to the pvxs bounds via `enforce_timeout`.
    pub tcp_timeout: f64,
}

impl Config {
    /// Seed a client-role config from the `EPICS_PVA_*` environment.
    /// Mirrors `client::Config::fromEnv` (`config.cpp:552-599`): each
    /// field comes from the matching env accessor, the address list is
    /// parsed against the UDP port, and the timeout is scaled. Call
    /// [`Self::expand_client`] before use.
    pub fn from_client_env() -> Self {
        // `_fromDefs`'s read order, which is the order its warnings print.
        let (udp_port, tcp_port) = client_ports_logged();
        let address_list = getenv("EPICS_PVA_ADDR_LIST")
            .map(|s| split_addr_list("EPICS_PVA_ADDR_LIST", &s, udp_port))
            .unwrap_or_default();
        let name_servers = getenv("EPICS_PVA_NAME_SERVERS")
            .map(|s| split_addr_list("EPICS_PVA_NAME_SERVERS", &s, tcp_port))
            .map(|eps| fixed_addrs(&eps))
            .unwrap_or_default();
        let auto_addr_list = auto_addr_list_enabled();
        let interfaces = client_intf_endpoints();
        let tcp_timeout = conn_timeout_secs() * TMO_SCALE;
        Self {
            udp_port,
            tcp_port,
            auto_addr_list,
            auto_beacon: false,
            interfaces,
            address_list,
            name_servers,
            beacon_destinations: Vec::new(),
            ignore_addrs: Vec::new(),
            tcp_timeout,
        }
    }

    /// [`Self::tcp_timeout`] through `enforceTimeout`, as `expand` leaves it.
    pub fn enforced_tcp_timeout(&self) -> std::time::Duration {
        enforced_timeout(self.tcp_timeout)
    }

    /// Seed a server-role config from the `EPICS_PVAS_*` environment
    /// (falling back to `EPICS_PVA_*`). Mirrors `server::Config::fromEnv`
    /// (`config.cpp:397-443`), failing with the `what()` of an invalid
    /// interface or ignore entry. Call [`Self::expand_server`] before use.
    pub fn from_server_env() -> Result<Self, String> {
        // pvxs's read order: the ports, then an invalid interface stops it
        // before the beacon list logs anything.
        let (mut tcp_port, mut udp_port) = (5075, 5076);
        server_port_logged(SERVER_PORT_VARS, &mut tcp_port);
        server_port_logged(SERVER_BROADCAST_PORT_VARS, &mut udp_port);
        let mut interfaces = server_intf_addr_list()?;
        set_default_port(&mut interfaces, tcp_port);
        let ignore_addrs = server_ignore_addr_list()?;
        Ok(Self {
            udp_port,
            tcp_port,
            auto_addr_list: false,
            auto_beacon: auto_beacon_addr_list_enabled(),
            interfaces,
            address_list: Vec::new(),
            name_servers: Vec::new(),
            beacon_destinations: server_beacon_endpoints_on(udp_port).unwrap_or_default(),
            ignore_addrs,
            tcp_timeout: conn_timeout_secs() * TMO_SCALE,
        })
    }

    /// pvxs `client::Config::expand()` (`config.cpp:624-651`). Idempotent:
    /// `auto_addr_list` is cleared once consumed, as pvxs does.
    pub fn expand_client(&mut self) {
        // pvxs throws on a zero UDP port; `from_client_env` has already
        // replaced one, so this only covers a hand-built value.
        if self.udp_port == 0 {
            self.udp_port = 5076;
        }
        if self.tcp_port == 0 {
            self.tcp_port = 5075;
        }
        if self.interfaces.is_empty() {
            self.interfaces.push(Endpoint::from(SocketAddr::new(
                IpAddr::V4(Ipv4Addr::UNSPECIFIED),
                0,
            )));
        }
        if self.auto_addr_list {
            auto_expand(&mut self.interfaces, &mut self.address_list);
            self.auto_addr_list = false;
        }
        // The client dedups its destinations, not its interfaces.
        self.address_list = dedup_endpoints(std::mem::take(&mut self.address_list));
        enforce_timeout(&mut self.tcp_timeout);
    }

    /// `EPICS_PVA_CONN_TMO` as pvxs `updateDefs` writes it back:
    /// `tcpTimeout/tmoScale` (`config.cpp:620`).
    pub fn conn_tmo(&self) -> f64 {
        self.tcp_timeout / TMO_SCALE
    }

    /// pvxs `server::Config::expand()` (`config.cpp:485-529`). Idempotent:
    /// `auto_beacon` is cleared once consumed, as pvxs does.
    ///
    /// Returns pvxs's `interfaces` text after `expand()`. A group whose
    /// `@iface` names no interface derives pvxs's empty `SockAddr`
    /// (`evhelper.cpp:889-896`), printed `<>` (`util.cpp:690`): it binds
    /// nothing and expands to no beacon, so it is in the text only, never
    /// in `self.interfaces`.
    pub fn expand_server(&mut self) -> Vec<String> {
        if self.interfaces.is_empty() {
            self.interfaces.push(Endpoint::from(SocketAddr::new(
                IpAddr::V4(Ipv4Addr::UNSPECIFIED),
                0,
            )));
        }
        // `None` is the empty `SockAddr`.
        let mut slots: Vec<Option<Endpoint>> = self.interfaces.drain(..).map(Some).collect();
        // A group interface also binds its interface's address, or the
        // wildcard of its family (`config.cpp:498-509`).
        let (groups, addrs): (Vec<Endpoint>, Vec<Endpoint>) = slots
            .iter()
            .flatten()
            .cloned()
            .partition(|ep| ep.addr.ip().is_multicast());
        let map = if groups.is_empty() {
            super::IfaceMap::default()
        } else {
            super::IfaceMap::current()
        };
        let of_groups: Vec<_> = groups.iter().map(|ep| ep.group_bind_addr(&map)).collect();
        let bound: Vec<SocketAddr> = of_groups.iter().flatten().copied().collect();
        let listens_at = |ep: &Endpoint| ep.scoped_addr(&map).unwrap_or(ep.addr);
        let listed: Vec<SocketAddr> = addrs.iter().map(listens_at).collect();
        let listeners = group_listeners(&listed, &bound, self.tcp_port);
        slots.extend(
            of_groups
                .into_iter()
                .filter(|addr| addr.is_none_or(|a| listeners.contains(&a)))
                .map(|addr| addr.map(Endpoint::from)),
        );
        if self.auto_beacon {
            let mut ifaces: Vec<Endpoint> = slots.iter().flatten().cloned().collect();
            ifaces.extend(bound.into_iter().map(Endpoint::from));
            let before = ifaces.len();
            auto_expand(&mut ifaces, &mut self.beacon_destinations);
            slots.extend(ifaces.drain(before..).map(Some));
            self.auto_beacon = false;
        }
        // pvxs `removeDups` keys every empty address alike, so one `<>`
        // stays, after the distinct entries that precede its first sighting.
        let empty_at = slots.iter().position(Option::is_none);
        let kept: Vec<Endpoint> = slots.into_iter().flatten().collect();
        // No slot before the first `None` is empty, so it indexes `kept` too.
        let empty_at = empty_at.map(|at| dedup_endpoints(kept[..at].to_vec()).len());
        self.interfaces = dedup_endpoints(kept);
        let mut text: Vec<String> = self.interfaces.iter().map(sock_endpoint_text).collect();
        if let Some(at) = empty_at {
            text.insert(at, "<>".to_string());
        }
        self.beacon_destinations = dedup_endpoints(std::mem::take(&mut self.beacon_destinations));
        self.ignore_addrs = dedup_endpoints(std::mem::take(&mut self.ignore_addrs));
        enforce_timeout(&mut self.tcp_timeout);
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::runtime::time::deadline_after;

    #[test]
    fn seed_env_overrides_writes_when_unset_and_skips_when_set_unless_replace() {
        if own_process::rerun_with_env(&[
            ("EPICS_RS_AUDIT_DEFS_A", None),
            ("EPICS_RS_AUDIT_DEFS_B", Some("preset")),
        ]) {
            return;
        }
        let mut map = HashMap::new();
        map.insert("EPICS_RS_AUDIT_DEFS_A".to_string(), "from-defs".to_string());
        map.insert(
            "EPICS_RS_AUDIT_DEFS_B".to_string(),
            "would-replace".to_string(),
        );
        let written = seed_env_overrides(&map, false);
        assert_eq!(written, 1, "B should not be replaced when not asked");
        assert_eq!(std::env::var("EPICS_RS_AUDIT_DEFS_A").unwrap(), "from-defs");
        assert_eq!(std::env::var("EPICS_RS_AUDIT_DEFS_B").unwrap(), "preset");
        // replace_existing = true overwrites
        let written2 = seed_env_overrides(&map, true);
        assert_eq!(written2, 2);
        assert_eq!(
            std::env::var("EPICS_RS_AUDIT_DEFS_B").unwrap(),
            "would-replace"
        );
    }

    #[test]
    fn seed_env_overrides_skips_a_name_the_environment_refuses() {
        if own_process::rerun_with_env(&[("EPICS_RS_AUDIT_DEFS_A", None::<&str>)]) {
            return;
        }
        let map = [("", "x"), ("C=D", "x"), ("EPICS_RS_AUDIT_DEFS_A", "a\0b")]
            .map(|(name, value)| (name.to_string(), value.to_string()))
            .into();
        assert_eq!(seed_env_overrides(&map, true), 1);
        assert_eq!(std::env::var("EPICS_RS_AUDIT_DEFS_A").as_deref(), Ok("a"));
    }

    #[test]
    fn pva_config_defs_are_independent_and_do_not_touch_env() {
        // pvxs `Config::applyDefs` contract: definitions are scoped to the
        // config object and the process environment is left unchanged, so
        // two configs built from two maps cannot contaminate each other.
        const KEY_ADDR: &str = "EPICS_PVA_ADDR_LIST";
        const KEY_PORT: &str = "EPICS_PVAS_SERVER_PORT";
        const UNSET: &str = "EPICS_RS_AUDIT_PVACFG_UNSET";
        // A uniquely-named scoped key that is also placed in the map, so
        // its absence from the env after apply_defs proves no global write.
        const AUDIT_KEY: &str = "EPICS_RS_AUDIT_PVACFG_SCOPED";
        if own_process::rerun_with_env(&[(UNSET, None::<&str>), (AUDIT_KEY, None)]) {
            return;
        }

        let mut a = HashMap::new();
        a.insert(KEY_ADDR.to_string(), "10.0.0.1".to_string());
        a.insert(KEY_PORT.to_string(), "5085".to_string());
        a.insert(AUDIT_KEY.to_string(), "scoped-only".to_string());
        let mut b = HashMap::new();
        b.insert(KEY_ADDR.to_string(), "192.168.1.1".to_string());
        b.insert(KEY_PORT.to_string(), "5095".to_string());

        let cfg_a = PvaConfigDefs::apply_defs(&a);
        let cfg_b = PvaConfigDefs::apply_defs(&b);

        // Independent: each config keeps its own definitions.
        assert_eq!(cfg_a.get(KEY_ADDR).as_deref(), Some("10.0.0.1"));
        assert_eq!(cfg_b.get(KEY_ADDR).as_deref(), Some("192.168.1.1"));
        assert_eq!(cfg_a.get(KEY_PORT).as_deref(), Some("5085"));
        assert_eq!(cfg_b.get(KEY_PORT).as_deref(), Some("5095"));

        // Scoped value parses through the existing pure parser without
        // reading global state.
        let addrs = parse_addr_list_with_port(&cfg_a.get(KEY_ADDR).unwrap(), 5076);
        assert_eq!(addrs.len(), 1);
        assert_eq!(addrs[0].ip().to_string(), "10.0.0.1");

        // apply_defs must NOT have written the process environment: a
        // scoped-only key resolves through the config but stays absent
        // from the env.
        assert_eq!(cfg_a.get(AUDIT_KEY).as_deref(), Some("scoped-only"));
        assert!(
            std::env::var(AUDIT_KEY).is_err(),
            "apply_defs must not seed the process environment"
        );

        // A key this config does not define resolves to None — pvxs
        // `useenv=false` reads only the defs map, never the env.
        assert!(cfg_a.get(UNSET).is_none(), "undefined key resolves to None");
        assert!(!cfg_a.contains(UNSET));
    }

    /// pvxs `applyDefs(defs)` -> `_fromDefs(useenv=false)`: `PickOne`
    /// searches only the defs map and never calls `getenv()`
    /// (config.cpp:229-255, :468-472). A key present in the process
    /// environment but absent from the scoped defs must NOT leak into the
    /// scoped config — that ambient fallback was the contamination this
    /// primitive exists to prevent.
    #[test]
    fn pva_config_defs_get_does_not_fall_back_to_ambient_env() {
        const KEY: &str = "EPICS_PVA_NAME_SERVERS";
        if own_process::rerun_with_env(&[(KEY, "10.9.9.9:5075")]) {
            return;
        }
        // Scoped defs deliberately omit KEY.
        let scoped = PvaConfigDefs::apply_defs(&HashMap::new());
        let scoped_got = scoped.get(KEY);
        // The ambient-env source (pvxs `useenv=true`) still holds the value
        // — the two sources are distinct, not chained.
        let env_seen = std::env::var(KEY).ok();
        assert!(
            scoped_got.is_none(),
            "scoped get() must not fall back to ambient env (pvxs useenv=false)"
        );
        assert_eq!(
            env_seen.as_deref(),
            Some("10.9.9.9:5075"),
            "the ambient process-env source still resolves the value independently"
        );
    }

    /// A key absent from one config's defs must not bleed in from another
    /// config's map nor from the process environment.
    #[test]
    fn pva_config_defs_absent_key_does_not_bleed_between_maps_or_env() {
        const KEY: &str = "EPICS_PVA_ADDR_LIST";
        if own_process::rerun_with_env(&[(KEY, "172.16.0.1")]) {
            return;
        }
        let mut a = HashMap::new();
        a.insert(KEY.to_string(), "10.0.0.1".to_string());
        let cfg_a = PvaConfigDefs::apply_defs(&a);
        // Map B omits KEY.
        let cfg_b = PvaConfigDefs::apply_defs(&HashMap::new());
        let a_got = cfg_a.get(KEY);
        let b_got = cfg_b.get(KEY);
        assert_eq!(
            a_got.as_deref(),
            Some("10.0.0.1"),
            "map A keeps its own scoped definition"
        );
        assert!(
            b_got.is_none(),
            "map B must not inherit KEY from map A or from the process env"
        );
    }

    /// The env bool grammar
    /// must be EXACT to pvxs `parse_bool` (config.cpp:199-208). Tested by
    /// the accept/reject boundary, not a narrative: case-insensitive
    /// `YES`/`NO` and literal `1`/`0` accept; `Y`, `TRUE`, `N`, `FALSE`,
    /// and any whitespace-padded value reject (→ `None` → default kept).
    #[test]
    fn parse_bool_exact_to_pvxs_yes_no_one_zero_only() {
        const N: &str = "EPICS_PVA_AUTO_ADDR_LIST";
        // pvxs true set: case-insensitive YES, literal 1.
        assert_eq!(parse_bool(N, "YES"), Some(true));
        assert_eq!(parse_bool(N, "yes"), Some(true));
        assert_eq!(parse_bool(N, "Yes"), Some(true));
        assert_eq!(parse_bool(N, "1"), Some(true));
        // pvxs false set: case-insensitive NO, literal 0.
        assert_eq!(parse_bool(N, "NO"), Some(false));
        assert_eq!(parse_bool(N, "no"), Some(false));
        assert_eq!(parse_bool(N, "0"), Some(false));
        // Non-pvxs extensions are now invalid → None (keep default).
        assert_eq!(parse_bool(N, "Y"), None);
        assert_eq!(parse_bool(N, "TRUE"), None);
        assert_eq!(parse_bool(N, "true"), None);
        assert_eq!(parse_bool(N, "N"), None);
        assert_eq!(parse_bool(N, "FALSE"), None);
        assert_eq!(parse_bool(N, "false"), None);
        // No trimming: a padded YES/NO is invalid, exactly as pvxs's
        // `epicsStrCaseCmp(" NO ", "NO") != 0`.
        assert_eq!(parse_bool(N, " NO "), None);
        assert_eq!(parse_bool(N, " YES"), None);
        assert_eq!(parse_bool(N, "1 "), None);
        // Other invalid values → None so the caller preserves its default.
        assert_eq!(parse_bool(N, "maybe"), None);
        assert_eq!(parse_bool(N, ""), None);
    }

    /// Caller side: a non-pvxs bool value on a default-enabled var must leave
    /// the default ON, matching pvxs leaving `autoAddrList` untouched on an
    /// invalid value. One test per value, each read in a process of its own.
    fn auto_addr_list_is(raw: Option<&str>, want: bool) {
        if own_process::rerun_with_env(&[("EPICS_PVA_AUTO_ADDR_LIST", raw)]) {
            return;
        }
        assert_eq!(
            auto_addr_list_enabled(),
            want,
            "EPICS_PVA_AUTO_ADDR_LIST={raw:?}"
        );
    }

    #[test]
    fn auto_addr_list_n_keeps_the_default() {
        auto_addr_list_is(Some("N"), true);
    }

    #[test]
    fn auto_addr_list_upper_false_keeps_the_default() {
        auto_addr_list_is(Some("FALSE"), true);
    }

    #[test]
    fn auto_addr_list_padded_no_keeps_the_default() {
        auto_addr_list_is(Some(" NO "), true);
    }

    #[test]
    fn auto_addr_list_lower_false_keeps_the_default() {
        auto_addr_list_is(Some("false"), true);
    }

    /// The old truthy-collapse turned it OFF on any non-true string.
    #[test]
    fn auto_addr_list_misspelt_keeps_the_default() {
        auto_addr_list_is(Some("maybe"), true);
    }

    #[test]
    fn auto_addr_list_exact_no_disables() {
        auto_addr_list_is(Some("NO"), false);
    }

    #[test]
    fn auto_addr_list_unset_is_enabled() {
        auto_addr_list_is(None, true);
    }

    /// pvxs ignores `EPICS_PVA_BROADCAST_PORT=0` and restores 5076 for the
    /// client (a SEARCH to UDP port 0 can never reach a server).
    fn broadcast_port_is(raw: Option<&str>, want: u16) {
        if own_process::rerun_with_env(&[("EPICS_PVA_BROADCAST_PORT", raw)]) {
            return;
        }
        assert_eq!(broadcast_port(), want, "EPICS_PVA_BROADCAST_PORT={raw:?}");
    }

    #[test]
    fn broadcast_port_zero_falls_back_to_5076() {
        broadcast_port_is(Some("0"), 5076);
    }

    #[test]
    fn broadcast_port_explicit_is_honoured() {
        broadcast_port_is(Some("5099"), 5099);
    }

    #[test]
    fn broadcast_port_unparsable_falls_back_to_5076() {
        broadcast_port_is(Some("garbage"), 5076);
    }

    #[test]
    fn broadcast_port_unset_is_5076() {
        broadcast_port_is(None, 5076);
    }

    /// The server path is distinct: pvxs allows `EPICS_PVAS_BROADCAST_PORT=0`
    /// for a server random bind/readback, so 0 is preserved there.
    #[test]
    fn server_broadcast_port_zero_is_preserved() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", None),
            ("EPICS_PVAS_BROADCAST_PORT", Some("0")),
        ]) {
            return;
        }
        assert_eq!(server_broadcast_port(), 0);
    }

    #[test]
    fn parse_port_env_matches_pvxs_uint64_truncation() {
        // pvxs parseTo<uint64_t> then assigns to `unsigned short`:
        // EPICS_PVAS_SERVER_PORT=70000 -> 70000 & 0xFFFF = 4464.
        assert_eq!(parse_port_env("70000"), Ok(4464));
        assert_eq!(parse_port_env("65536"), Ok(0));
        assert_eq!(parse_port_env(" 5076 "), Ok(5076));
        assert_eq!(parse_port_env("\t5075\n"), Ok(5075));
        assert_eq!(parse_port_env("5075"), Ok(5075));
        assert_eq!(parse_port_env("0"), Ok(0));
        // stoull base 0.
        assert_eq!(parse_port_env("0x13c4"), Ok(5060));
        assert_eq!(parse_port_env("010"), Ok(8));
        assert_eq!(
            parse_port_env("[::1"),
            Err("Invalid input : \"[::1\"".to_string())
        );
        assert_eq!(
            parse_port_env("5076x"),
            Err("Extraneous characters after integer: \"5076x\"".to_string())
        );
        assert!(parse_port_env("").is_err());
        assert!(parse_port_env("999999999999999999999999999").is_err());
    }

    /// `EPICS_PVAS_SERVER_PORT=70000` is pvxs TCP port 4464, not the default
    /// 5075 a strict u16 parse fell back to.
    #[test]
    fn server_port_getter_truncates_out_of_range_like_pvxs() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_SERVER_PORT", "70000")]) {
            return;
        }
        assert_eq!(pvas_server_port(), 4464);
    }

    /// Nonzero after truncation, so no fallback.
    #[test]
    fn broadcast_port_getter_truncates_out_of_range_like_pvxs() {
        broadcast_port_is(Some("70000"), 4464);
    }

    #[test]
    fn broadcast_port_getter_accepts_a_whitespace_wrapped_port() {
        broadcast_port_is(Some(" 5099 "), 5099);
    }

    #[test]
    fn parse_addr_list_default_port() {
        let addrs = parse_addr_list_with_port("1.2.3.4 5.6.7.8:9876", 1234);
        assert_eq!(addrs.len(), 2);
        assert_eq!(addrs[0].port(), 1234);
        assert_eq!(addrs[1].port(), 9876);
    }

    /// pvxs `SockEndpoint` grammar (`config.cpp:32-61`): the four legal
    /// forms `<addr>`, `<addr>,<ttl>`, `<addr>@iface`, `<addr>,<ttl>@iface`,
    /// plus an explicit port carried in the address part.
    #[test]
    fn endpoint_parse_all_grammar_forms() {
        let plain = Endpoint::parse("224.0.2.3", 5076).expect("plain addr");
        assert_eq!(plain.addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(plain.ttl, -1);
        assert_eq!(plain.iface, None);

        let ttl = Endpoint::parse("224.0.2.3,5", 5076).expect("addr,ttl");
        assert_eq!(ttl.addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(ttl.ttl, 5);
        assert_eq!(ttl.iface, None);

        let iface = Endpoint::parse("224.0.2.3@eth0", 5076).expect("addr@iface");
        assert_eq!(iface.ttl, -1);
        assert_eq!(iface.iface.as_deref(), Some("eth0"));

        let both = Endpoint::parse("224.0.2.3,5@eth0", 5076).expect("addr,ttl@iface");
        assert_eq!(both.addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(both.ttl, 5);
        assert_eq!(both.iface.as_deref(), Some("eth0"));

        // An explicit port in the address part survives the modifiers.
        let ported = Endpoint::parse("224.0.2.3:9999,5@eth0", 5076).expect("addr:port,ttl@iface");
        assert_eq!(ported.addr, "224.0.2.3:9999".parse().unwrap());
        assert_eq!(ported.ttl, 5);
        assert_eq!(ported.iface.as_deref(), Some("eth0"));
    }

    /// Fails without the rule only on a host that has an interface down.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_v6_scope_names_an_interface_that_is_not_up() {
        for (name, index) in epics_base_rs::net::iface_indexes().unwrap() {
            for addr in ["ff02::1:77", "fe80::1"] {
                let ep = Endpoint::parse(&format!("[{addr}%{index}]:45990"), 5076).unwrap();
                assert_eq!(ep.iface.as_deref(), Some(name.as_str()), "{addr}");
            }
        }
    }

    /// The text the server reports for an endpoint reads back as it.
    #[cfg(target_os = "linux")]
    #[test]
    fn an_endpoint_on_an_interface_reads_back_from_its_text() {
        for token in [
            "[ff02::42:1%lo]:45990,3",
            "[ff02::42:1%lo]",
            "[ff02::42:1]:45990,3@lo",
            "[fe80::1%lo]:45990",
            "[fe80::1%lo]",
            "[fe80::1]:45990@down0",
        ] {
            let ep = Endpoint::parse(token, 0).unwrap();
            let text = sock_endpoint_text(&ep);
            assert_eq!(Endpoint::parse(&text, 0), Ok(ep), "{text}");
        }
    }

    /// The `%scope` of a v6 group or link-local address names its interface
    /// as `@iface` does, which wins when both do.
    #[cfg(target_os = "linux")]
    #[test]
    fn endpoint_takes_a_v6_scope_as_its_interface() {
        let map = super::super::IfaceMap::current();
        let lo = map.index_of("lo").unwrap();
        let at = Endpoint::parse("[ff02::1:77]:45990@lo", 5076).unwrap();
        assert_eq!(at.mcast_iface_v6(&map).unwrap(), lo);
        let both = Endpoint::parse("[ff02::1:77%lo]:45990@lo", 5076);
        assert_eq!(both.as_ref(), Ok(&at));
        let scoped = Endpoint {
            scoped: true,
            ..at.clone()
        };
        let token = "[ff02::1:77%lo]:45990";
        assert_eq!(Endpoint::parse(token, 5076).as_ref(), Ok(&scoped));
        let group = "ff02::1:77".parse().unwrap();
        let addr = std::net::SocketAddrV6::new(group, 45990, 0, lo);
        assert_eq!(Endpoint::from(SocketAddr::V6(addr)), scoped);

        let other = Endpoint::parse("[ff02::1:77%lo]:45990@nosuch", 5076).unwrap();
        assert_eq!(other.iface.as_deref(), Some("nosuch"));

        let scope = |ep: &Endpoint| match ep.addr {
            SocketAddr::V6(a) => a.scope_id(),
            SocketAddr::V4(a) => panic!("{a}"),
        };
        let unicast = Endpoint::parse("[fe80::1%lo]:45990", 5076).unwrap();
        assert_eq!((unicast.iface.as_deref(), scope(&unicast)), (Some("lo"), 0));
        let named = Endpoint::parse("[fe80::1]:45990@lo", 5076);
        assert_eq!(named.as_ref(), Ok(&unicast));
        let other = Endpoint::parse("[fe80::1%lo]:45990@nosuch", 5076).unwrap();
        assert_eq!((other.iface.as_deref(), scope(&other)), (Some("nosuch"), 0));
    }

    /// Where an entry on an interface goes follows that interface: another
    /// index or address when it is made anew, nowhere while it is down. An
    /// entry on none, and one that a route finds, goes out either way.
    #[test]
    fn an_entry_on_an_interface_goes_out_of_it_or_nowhere() {
        type Out = (Option<SocketAddr>, Option<Ipv4Addr>, Option<u32>);
        let on = |addr: &str, iface: Option<&str>| Endpoint {
            addr: addr.parse().unwrap(),
            ttl: -1,
            iface: iface.map(str::to_string),
            scoped: false,
        };
        let host = |index, v4| {
            super::super::IfaceMap::from_ifaces(vec![super::super::iface::Iface {
                name: "eth1".into(),
                index,
                v4: vec![v4],
                bcast: Vec::new(),
                v6: vec!["fe80::7".parse().unwrap()],
            }])
        };
        let (first, anew) = (Ipv4Addr::new(10, 0, 0, 1), Ipv4Addr::new(10, 0, 0, 2));
        let down = super::super::IfaceMap::default();
        let out = |ep: &Endpoint, map: &super::super::IfaceMap| -> Out {
            let v4 = ep.addr.is_ipv4();
            (
                ep.scoped_addr(map).ok(),
                ep.mcast_iface_v4(map).ok().filter(|_| v4),
                ep.mcast_iface_v6(map).ok().filter(|_| !v4),
            )
        };
        let at = |addr: &str| Some(addr.parse().unwrap());
        let any = Some(Ipv4Addr::UNSPECIFIED);

        let ep = on("224.0.2.3:9", Some("eth1"));
        assert_eq!(
            out(&ep, &host(2, first)),
            (at("224.0.2.3:9"), Some(first), None)
        );
        assert_eq!(
            out(&ep, &host(5, anew)),
            (at("224.0.2.3:9"), Some(anew), None)
        );
        assert_eq!(out(&ep, &down), (at("224.0.2.3:9"), None, None));
        for ip in ["ff02::42:1", "fe80::9"] {
            let ep = on(&format!("[{ip}]:9"), Some("eth1"));
            for index in [2, 5] {
                let there = at(&format!("[{ip}%{index}]:9"));
                assert_eq!(out(&ep, &host(index, first)), (there, None, Some(index)));
            }
            assert_eq!(out(&ep, &down), (None, None, None), "{ip}");

            let numbered = format!("[{ip}%99]:9");
            let nameless = (at(&numbered), None, Some(99));
            assert_eq!(out(&on(&numbered, None), &down), nameless);
        }
        assert_eq!(
            out(&on("224.0.2.3:9", None), &down),
            (at("224.0.2.3:9"), any, None)
        );
        assert_eq!(
            out(&on("[ff02::1]:9", None), &down),
            (at("[ff02::1]:9"), None, Some(0))
        );
        for addr in ["10.0.0.9:9", "[fd00::1]:9"] {
            assert_eq!(out(&on(addr, Some("eth1")), &down).0, at(addr));
        }
    }

    /// An interface given by address is whichever holds the address: the same
    /// one under a new name, not another one that takes the old name, and the
    /// next one that gets the address. What prints the entry prints the address.
    #[test]
    fn an_interface_given_by_address_is_the_one_that_holds_it() {
        let host = |ifaces: &[(&str, u32, [u8; 4])]| {
            let iface = |&(name, index, v4): &(&str, u32, [u8; 4])| super::super::iface::Iface {
                name: name.into(),
                index,
                v4: vec![v4.into()],
                bcast: Vec::new(),
                v6: Vec::new(),
            };
            super::super::IfaceMap::from_ifaces(ifaces.iter().map(iface).collect())
        };
        let (held, other) = ([127, 0, 0, 1], [10, 254, 0, 2]);
        let hosts = [
            (host(&[("e0", 2, held)]), Some(2)),
            (host(&[("e0", 3, other), ("zz0", 2, held)]), Some(2)),
            (host(&[("e0", 3, other)]), None),
            (host(&[("e0", 3, held)]), Some(3)),
        ];
        let read = |entry| Endpoint::parse(entry, 9).unwrap();
        let v4 = read("239.1.1.1@127.0.0.1");
        let v6 = read("[ff02::42:1]@127.0.0.1");
        let link_local = read("[fe80::1]@127.0.0.1");
        let mut ignored = IgnoreList::new(vec![link_local.clone()]);
        let peer = |index| -> SocketAddr { format!("[fe80::1%{index}]:9").parse().unwrap() };
        let mut now = Instant::now();
        let mut last = 0;
        for (map, index) in &hosts {
            assert_eq!(v4.mcast_iface_v4(map).ok(), index.map(|_| held.into()));
            assert_eq!(v6.mcast_iface_v6(map).ok(), *index);
            assert_eq!(link_local.scoped_addr(map).ok(), index.map(peer));
            let opens = index.map_or([0, 0, 0, 0], |_| held);
            assert_eq!(v4.group_bind_addr(map), Some((opens, 0).into()));

            last = index.unwrap_or(last);
            let list = ignored.current_at(now, || Ok(map.clone()));
            let of = [2, 3].map(|index| list.iter().any(|e| e.is_peer(peer(index))));
            assert_eq!(of, [2, 3].map(|index| index == last));
            now = deadline_after(now, super::super::IfaceMap::RECHECK);
        }
        for (entry, text) in [
            (&v4, "239.1.1.1:9,-1@127.0.0.1"),
            (&v6, "[ff02::42:1]:9,-1@127.0.0.1"),
            (&link_local, "[fe80::1]:9@127.0.0.1"),
        ] {
            assert_eq!(sock_endpoint_text(entry), text);
        }
    }

    /// A list of addresses alone cannot say which interface an entry is on
    /// when there is none of that name, so it leaves the entry out. The label of
    /// one of its addresses is a name of an interface too.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_list_of_addresses_alone_has_no_entry_on_an_interface_that_does_not_exist() {
        let list = "[fe80::1]@nosuch [fe80::2]@lo [fe80::3]@lo:1 [fe80::4]@127.0.0.1 [ff02::1]@nosuch 224.0.2.3@nosuch [fd00::1]@nosuch";
        if own_process::rerun_with_env(&[("EPICS_PVA_NAME_SERVERS", list)]) {
            return;
        }
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        let want = [
            format!("[fe80::2%{lo}]:5075"),
            format!("[fe80::3%{lo}]:5075"),
            format!("[fe80::4%{lo}]:5075"),
            "224.0.2.3:5075".into(),
            "[fd00::1]:5075".into(),
        ];
        let want = want.map(|a| a.parse::<SocketAddr>().unwrap());
        let mut parsed = parse_addr_list_with_port(list, 5075);
        let mut servers = Config::from_client_env().name_servers;
        for got in [&mut parsed, &mut servers] {
            got.sort_by_key(|a| want.iter().position(|w| w == a));
            assert_eq!(*got, want);
        }
    }

    /// One case per way a peer is or is not the entry's host: the port, a
    /// v4 or routed address whose interface does not matter, and a
    /// link-local one by scope and without a scope to tell.
    #[cfg(target_os = "linux")]
    #[test]
    fn is_peer_takes_a_link_local_address_on_its_own_interface_alone() {
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        let peer = |ip: &str, scope, port| {
            let ip = ip.parse().unwrap();
            SocketAddr::from(std::net::SocketAddrV6::new(ip, port, 0, scope))
        };
        let on = |addr, iface: Option<&str>| Endpoint {
            addr,
            ttl: -1,
            iface: iface.map(str::to_string),
            scoped: false,
        };
        let v4: Endpoint = SocketAddr::from(([10, 0, 0, 9], 0)).into();
        assert!(v4.is_peer(([10, 0, 0, 9], 7).into()));
        assert!(!v4.is_peer(([10, 0, 0, 8], 7).into()));
        let ported: Endpoint = SocketAddr::from(([10, 0, 0, 9], 7)).into();
        assert!(ported.is_peer(([10, 0, 0, 9], 7).into()));
        assert!(!ported.is_peer(([10, 0, 0, 9], 8).into()));
        let routed = on(peer("fd00::1", 0, 0), Some("lo"));
        assert!(routed.is_peer(peer("fd00::1", lo + 1, 7)));

        let of = |scope| peer("fe80::1", scope, 7);
        let entry = on(peer("fe80::1", lo, 0), Some("lo"));
        assert!(entry.is_peer(of(lo)) && entry.is_peer(of(0)));
        assert!(!entry.is_peer(of(lo + 1)));
        assert!(!entry.is_peer(peer("fe80::2", lo, 7)));
        let down = on(peer("fe80::1", 0, 0), Some("nosuch"));
        assert!(!down.is_peer(of(lo)));
        let anywhere = on(peer("fe80::1", 0, 0), None);
        assert!(anywhere.is_peer(of(lo)) && anywhere.is_peer(of(lo + 1)));
    }

    /// A flood reads the interfaces once a period, whether the peer is
    /// ignored, on another interface than the entry's or the read fails; an
    /// interface made anew is followed by the next read, and one that is down
    /// keeps its index.
    #[test]
    fn an_ignore_list_follows_an_interface_at_one_read_a_period() {
        let peer = |scope| std::net::SocketAddrV6::new("fe80::1".parse().unwrap(), 7, 0, scope);
        let entry = |ip: &str| Endpoint {
            addr: SocketAddr::new(ip.parse().unwrap(), 0),
            ttl: -1,
            iface: Some("eth1".into()),
            scoped: false,
        };
        let iface = |name: &str, index| {
            Ok(super::super::IfaceMap::from_ifaces(vec![
                super::super::iface::Iface {
                    name: name.into(),
                    index,
                    v4: Vec::new(),
                    bcast: Vec::new(),
                    v6: Vec::new(),
                },
            ]))
        };
        let eth1 = |index| iface("eth1", index);
        let failed = || Err(std::io::ErrorKind::Other.into());
        let reads = std::cell::Cell::new(0);
        let start = Instant::now();
        // 100 datagrams of `scope` at `at`: whether each was ignored.
        let flood = |list: &mut IgnoreList, at, scope, host: &dyn Fn() -> std::io::Result<_>| {
            let ignored: Vec<bool> = (0..100)
                .map(|_| {
                    let read = || {
                        reads.set(reads.get() + 1);
                        host()
                    };
                    let entries = list.current_at(deadline_after(start, at), read);
                    entries.iter().any(|e| e.is_peer(peer(scope).into()))
                })
                .collect();
            assert!(ignored.iter().all(|i| *i == ignored[0]), "{ignored:?}");
            (ignored[0], reads.get())
        };
        let period = super::super::IfaceMap::RECHECK;
        let within = period - Duration::from_nanos(1);
        let list = &mut IgnoreList::new(vec![entry("fe80::1")]);
        assert_eq!(flood(list, Duration::ZERO, 2, &|| eth1(2)), (true, 1));
        assert_eq!(flood(list, within, 3, &|| eth1(3)), (false, 1));
        assert_eq!(flood(list, period, 3, &|| eth1(3)), (true, 2));
        assert_eq!(flood(list, period, 2, &|| eth1(3)), (false, 2));
        assert_eq!(flood(list, period * 2, 3, &failed), (true, 3));
        let down = || iface("eth0", 1);
        assert_eq!(flood(list, period * 3, 3, &down), (true, 4));

        let routed = &mut IgnoreList::new(vec![entry("fd00::1"), entry("10.0.0.9")]);
        assert_eq!(flood(routed, period * 4, 2, &|| eth1(2)), (false, 4));

        // Until the interfaces were read once the entry is on any of them; one
        // read without its own leaves it on none.
        let unread = &mut IgnoreList::new(vec![entry("fe80::1")]);
        assert_eq!(flood(unread, Duration::ZERO, 2, &failed), (true, 5));
        assert_eq!(flood(unread, period, 2, &down), (false, 6));
        assert_eq!(flood(unread, period * 2, 2, &failed), (false, 7));
        assert_eq!(flood(unread, period * 3, 2, &|| eth1(2)), (true, 8));
    }

    /// Two link-local entries are one only on one interface, also while
    /// neither interface is up; the `@iface` of a v4 unicast one, which
    /// nothing applies, does not tell two apart.
    #[cfg(target_os = "linux")]
    #[test]
    fn split_order_keeps_link_local_entries_on_different_interfaces() {
        let read = |raw: &str| {
            let list = split_addr_list_required(raw, 0).unwrap();
            list.iter().map(sock_endpoint_text).collect::<Vec<_>>()
        };
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        assert_eq!(
            read("[fe80::1]@down1 [fe80::1]@down0 [fe80::1%lo] [fe80::1]@lo"),
            [
                format!("[fe80::1]%{lo}").as_str(),
                "[fe80::1]@down0",
                "[fe80::1]@down1",
            ]
        );
        assert_eq!(read("10.0.0.1@down0 10.0.0.1@lo 10.0.0.1"), ["10.0.0.1"]);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn parse_addr_list_keeps_a_v6_interface_as_its_scope() {
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        let v6 = |ip: &str, scope| {
            SocketAddr::V6(std::net::SocketAddrV6::new(
                ip.parse().unwrap(),
                5076,
                0,
                scope,
            ))
        };
        for (entry, addr) in [
            ("[ff02::42:1%lo]:5076", v6("ff02::42:1", lo)),
            ("[ff02::42:1]:5076@lo", v6("ff02::42:1", lo)),
            ("[ff02::42:1]:5076", v6("ff02::42:1", 0)),
            ("[fe80::1%lo]:5076", v6("fe80::1", lo)),
            ("[fe80::1]:5076@lo", v6("fe80::1", lo)),
            ("[fe80::1]:5076", v6("fe80::1", 0)),
            ("[ff02::42:1]:5076@127.0.0.1", v6("ff02::42:1", lo)),
        ] {
            assert_eq!(parse_addr_list_with_port(entry, 5076), [addr], "{entry}");
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn server_beacon_addr_list_keeps_a_v6_groups_interface_as_its_scope() {
        if own_process::rerun_with_env(&[(
            "EPICS_PVAS_BEACON_ADDR_LIST",
            "[ff02::42:1%lo]:5076 [ff02::42:2]:5076@lo [ff02::42:3]:5076 [fe80::1%lo]:5076",
        )]) {
            return;
        }
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        let list = server_beacon_addr_list();
        assert_eq!(server_beacon_addr_list_opt().as_ref(), Some(&list));
        let mut got: Vec<_> = list
            .iter()
            .map(|a| match a {
                SocketAddr::V6(a) => (a.ip().to_string(), a.scope_id()),
                SocketAddr::V4(a) => panic!("{a}"),
            })
            .collect();
        got.sort();
        let want = [
            ("fe80::1", lo),
            ("ff02::42:1", lo),
            ("ff02::42:2", lo),
            ("ff02::42:3", 0),
        ];
        assert_eq!(got, want.map(|(ip, scope)| (ip.to_string(), scope)));
    }

    /// A malformed entry fails with the `what()` pvxs's `SockEndpoint` throws.
    #[test]
    fn endpoint_parse_rejects_malformed() {
        assert_eq!(
            Endpoint::parse("224.0.2.3@eth0,5", 5076),
            Err("\"224.0.2.3@eth0,5\" comma expected before @".to_string())
        );
        assert_eq!(
            Endpoint::parse("224.0.2.3,abc", 5076),
            Err("Invalid input : \"abc\"".to_string())
        );
        // An empty address goes to the resolver, as `setAddress("")` does:
        // unix getaddrinfo refuses "", Windows answers with the host's own
        // addresses, and libevent hands "" to it on both (`evutil.c:1676`).
        let empty = super::super::sockaddr::set_address("", 5076);
        if !cfg!(windows) {
            let err = empty.as_ref().unwrap_err();
            assert!(err.starts_with("Error resolving \"\" : "), "{err}");
        }
        for token in [",5", "@eth0"] {
            assert_eq!(
                Endpoint::parse(token, 5076).map(|e| e.addr),
                empty,
                "{token}"
            );
        }
    }

    /// A TTL is read in any base, as pvxs's; one no socket takes is as none
    /// given, whose `-1` prints and re-parses, so it neither fails the entry
    /// nor outlasts a usable duplicate.
    #[test]
    fn an_endpoint_keeps_only_a_ttl_a_socket_takes() {
        for (token, ttl, sent) in [
            ("224.0.2.3", -1, 1),
            ("224.0.2.3,-1", -1, 1),
            ("224.0.2.3,0", 0, 0),
            ("224.0.2.3,0x10", 16, 16),
            ("224.0.2.3,255", 255, 255),
            ("224.0.2.3,256", -1, 1),
            ("224.0.2.3,-2", -1, 1),
            ("224.0.2.3,4294967328", -1, 1),
        ] {
            let ep = Endpoint::parse(token, 5076).expect(token);
            assert_eq!((ep.ttl, ep.mcast_ttl()), (ttl, sent), "{token}");
        }
        let ep = Endpoint::parse("224.0.2.3", 5076).unwrap();
        assert_eq!(sock_endpoint_text(&ep), "224.0.2.3:5076,-1");
        let list = parse_endpoints_with_port("224.0.2.3,300 224.0.2.3,8", 5076);
        let one = dedup_endpoints(list);
        assert_eq!(one.iter().map(|ep| ep.ttl).collect::<Vec<_>>(), [8]);
    }

    /// A hand-built endpoint can hold any `ttl`; what is sent fits a socket.
    #[test]
    fn a_hand_built_ttl_no_socket_takes_is_sent_at_the_default() {
        let addr = "224.0.2.3:5076".parse().unwrap();
        for (ttl, sent) in [(i32::MIN, 1), (-2, 1), (0, 0), (255, 255), (256, 1)] {
            let ep = Endpoint {
                addr,
                ttl,
                iface: None,
                scoped: false,
            };
            assert_eq!(ep.mcast_ttl(), sent, "{ttl}");
        }
    }

    /// A programmatic `SocketAddr` carries no multicast modifiers, so the
    /// `From` shim that lets `Vec<SocketAddr>` callers feed the endpoint-typed
    /// beacon list must yield a modifier-less endpoint.
    #[test]
    fn endpoint_from_socket_addr_has_no_modifiers() {
        let sa: SocketAddr = "224.0.2.3:5076".parse().unwrap();
        let ep: Endpoint = sa.into();
        assert_eq!(ep.addr, sa);
        assert_eq!(ep.ttl, -1);
        assert_eq!(ep.iface, None);
    }

    #[test]
    fn a_bracketed_v6_address_takes_the_default_port() {
        let got = parse_endpoints_with_port("[::] [::1]:7 [ff02::42:1],1@lo", 5076);
        let addrs: Vec<String> = got.iter().map(|e| e.addr.to_string()).collect();
        assert_eq!(addrs, ["[::]:5076", "[::1]:7", "[ff02::42:1]:5076"]);
        assert_eq!((got[2].ttl, got[2].iface.as_deref()), (1, Some("lo")));
    }

    /// A caller's invalid entry is skipped with pvxs `parseAddresses`'s
    /// warning (`config.cpp:263-265`), the valid ones kept.
    #[test]
    fn a_callers_invalid_entry_warns_as_parse_addresses() {
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let eps = parse_endpoints_with_port("10.0.0.1 10.0.0.2:x", 5076);
        let heard: String = errlog
            .finish()
            .iter()
            .filter_map(|m| m.split_once(' ').map(|(_time, line)| line))
            .filter(|line| line.contains(" Ignoring 10.0.0.2:x "))
            .collect();
        assert_eq!(eps.len(), 1);
        assert!(
            heard.starts_with("WARN pvxs.config Ignoring 10.0.0.2:x : "),
            "{heard:?}"
        );
    }

    /// The list splits on WHITESPACE only (pvxs `split_addr_into`); a comma
    /// is endpoint syntax, so it never multiplies the entry count.
    #[test]
    fn parse_endpoints_whitespace_only_split() {
        let eps = parse_endpoints_with_port("224.0.2.3,5@eth0 10.0.0.1 192.168.0.1:9", 5076);
        assert_eq!(eps.len(), 3, "three whitespace-separated endpoints");
        assert_eq!(eps[0].addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(eps[0].ttl, 5);
        assert_eq!(eps[0].iface.as_deref(), Some("eth0"));
        assert_eq!(eps[1].addr, "10.0.0.1:5076".parse().unwrap());
        assert_eq!(eps[2].addr, "192.168.0.1:9".parse().unwrap());

        // `parse_addr_list_with_port` is the addr-only projection: same
        // count, modifiers discarded.
        let addrs = parse_addr_list_with_port("224.0.2.3,5@eth0 10.0.0.1", 5076);
        assert_eq!(addrs.len(), 2);
        assert_eq!(addrs[0], "224.0.2.3:5076".parse().unwrap());
    }

    #[test]
    fn dedup_beacon_endpoints_combines_longest_ttl() {
        // pvxs `removeDups<SockEndpoint>` collapses same-(addr,iface)
        // duplicates into the first occurrence carrying the longest TTL.
        let eps = parse_endpoints_with_port("224.0.2.3,1 224.0.2.3,8", 5076);
        assert_eq!(eps.len(), 2, "two raw tokens before dedup");
        let deduped = dedup_endpoints(eps);
        assert_eq!(deduped.len(), 1, "same (addr,iface) collapses to one");
        assert_eq!(deduped[0].addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(deduped[0].ttl, 8, "longest TTL survives the combine");
    }

    #[test]
    fn dedup_beacon_endpoints_explicit_ttl_beats_default() {
        // `None` (OS default) TTL ranks below any explicit TTL via `Option`
        // ordering — a specified TTL always wins regardless of token order.
        let default_first =
            dedup_endpoints(parse_endpoints_with_port("224.0.2.3 224.0.2.3,4", 5076));
        assert_eq!(default_first.len(), 1);
        assert_eq!(default_first[0].ttl, 4);
        let explicit_first =
            dedup_endpoints(parse_endpoints_with_port("224.0.2.3,4 224.0.2.3", 5076));
        assert_eq!(explicit_first.len(), 1);
        assert_eq!(explicit_first[0].ttl, 4);
    }

    #[test]
    fn dedup_beacon_endpoints_keeps_distinct_iface() {
        // Same multicast group on two different interfaces is two distinct
        // destinations (pvxs keys dedup by `(addr, iface)`, not addr alone).
        let eps = parse_endpoints_with_port("224.0.2.3,8@eth8 224.0.2.3,8@eth9", 5076);
        let deduped = dedup_endpoints(eps);
        assert_eq!(deduped.len(), 2, "distinct @iface stays separate");
        assert_eq!(deduped[0].iface.as_deref(), Some("eth8"));
        assert_eq!(deduped[1].iface.as_deref(), Some("eth9"));
    }

    #[test]
    fn dedup_beacon_endpoints_preserves_first_seen_order() {
        // Non-duplicate endpoints keep first-appearance order; the surviving
        // duplicate stays in its first-seen slot, not the later one.
        let eps = parse_endpoints_with_port("10.0.0.1 224.0.2.3,1 10.0.0.2 224.0.2.3,8", 5076);
        let deduped = dedup_endpoints(eps);
        assert_eq!(deduped.len(), 3, "one (224.0.2.3) duplicate collapsed");
        assert_eq!(deduped[0].addr, "10.0.0.1:5076".parse().unwrap());
        assert_eq!(deduped[1].addr, "224.0.2.3:5076".parse().unwrap());
        assert_eq!(deduped[1].ttl, 8, "merged TTL on the first-seen slot");
        assert_eq!(deduped[2].addr, "10.0.0.2:5076".parse().unwrap());
    }

    #[test]
    fn expand_dollar_vars_substitutes_set_var() {
        if own_process::rerun_with_env(&[("EPICS_RS_AUDIT_X", "10.1.2.3")]) {
            return;
        }
        let out = expand_dollar_vars("$(EPICS_RS_AUDIT_X):5076");
        assert_eq!(out, "10.1.2.3:5076");
        let out2 = expand_dollar_vars("${EPICS_RS_AUDIT_X}");
        assert_eq!(out2, "10.1.2.3");
    }

    #[test]
    fn expand_dollar_vars_unset_collapses_to_empty() {
        // Unset variables match pvxs Config::expand semantics: empty.
        if own_process::rerun_with_env(&[("EPICS_RS_AUDIT_UNSET", None::<&str>)]) {
            return;
        }
        let out = expand_dollar_vars("a$(EPICS_RS_AUDIT_UNSET)b");
        assert_eq!(out, "ab");
    }

    #[test]
    fn expand_dollar_vars_preserves_unterminated() {
        // Unterminated $( … without closing should not eat the rest
        // of the string silently.
        let out = expand_dollar_vars("foo$(BAR");
        assert_eq!(out, "foo$(BAR");
    }

    #[test]
    fn list_broadcast_addresses_has_no_limited_broadcast() {
        // `osiSockDiscoverBroadcastAddresses` names NICs, never 255.255.255.255.
        let bcasts = list_broadcast_addresses(5076);
        assert!(
            !bcasts
                .iter()
                .any(|a| a.ip() == IpAddr::V4(Ipv4Addr::BROADCAST))
        );
    }

    #[test]
    fn expand_addr_list_is_pvxs_expand_addr_list() {
        let port = 5076;
        assert_eq!(
            expand_addr_list(&[Ipv4Addr::LOCALHOST], port),
            vec![SocketAddr::from((Ipv4Addr::LOCALHOST, port))]
        );
        assert!(expand_addr_list(&[Ipv4Addr::new(192, 0, 2, 1)], port).is_empty());
        assert!(expand_addr_list(&[], port).is_empty());
        let all = expand_addr_list(&[Ipv4Addr::UNSPECIFIED], port);
        assert!(
            all.iter()
                .all(|a| a.ip() != IpAddr::V4(Ipv4Addr::BROADCAST) && a.port() == port)
        );
    }

    /// PVA-466: $(VAR) expansion must apply to PVAS_INTF / PVA_INTF /
    /// PVAS_IGNORE addr lists, not only EPICS_PVA_ADDR_LIST. Without
    /// the wiring, ops who templated their st.cmd-style addr lists
    /// see literal `$(IFACE_IP)` tokens silently dropped as invalid.
    #[test]
    fn intf_and_ignore_addr_lists_expand_dollar_vars() {
        if own_process::rerun_with_env(&[
            ("EPICS_RS_AUDIT_IFACE", "127.0.0.1"),
            ("EPICS_PVA_INTF_ADDR_LIST", "$(EPICS_RS_AUDIT_IFACE)"),
            ("EPICS_PVAS_INTF_ADDR_LIST", "${EPICS_RS_AUDIT_IFACE}"),
            (
                "EPICS_PVAS_IGNORE_ADDR_LIST",
                "$(EPICS_RS_AUDIT_IFACE):5076",
            ),
        ]) {
            return;
        }
        let client = list_intf_addresses();
        let server = server_intf_addr_list().unwrap();
        let ignore = server_ignore_addr_list().unwrap();
        assert_eq!(
            client,
            vec![IpAddr::V4(Ipv4Addr::new(127, 0, 0, 1))],
            "EPICS_PVA_INTF_ADDR_LIST $(VAR) must expand"
        );
        assert_eq!(
            server,
            vec![Endpoint::from(SocketAddr::new(
                Ipv4Addr::LOCALHOST.into(),
                0
            ))],
            "EPICS_PVAS_INTF_ADDR_LIST ${{VAR}} must expand"
        );
        assert_eq!(
            ignore,
            vec![Endpoint::from(SocketAddr::new(
                Ipv4Addr::LOCALHOST.into(),
                5076
            ))],
            "EPICS_PVAS_IGNORE_ADDR_LIST $(VAR) must expand"
        );
    }

    /// A DNS hostname in `EPICS_PVA_INTF_ADDR_LIST` /
    /// `EPICS_PVAS_INTF_ADDR_LIST` must resolve to its (IPv4-preferred)
    /// address, matching pvxs `SockAddr::setAddress` (util.cpp:523-540),
    /// not be dropped to an empty list. Pre-fix the parser required a
    /// literal IP, so `localhost` produced `[]` — the all-NIC / wildcard
    /// default — broadening the bind/search surface beyond pvxs.
    #[test]
    fn intf_addr_list_resolves_hostname_to_loopback() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_INTF_ADDR_LIST", "localhost"),
            ("EPICS_PVAS_INTF_ADDR_LIST", "localhost"),
        ]) {
            return;
        }
        let client = list_intf_addresses();
        let server = server_intf_addr_list().unwrap();
        assert_eq!(
            client,
            vec![IpAddr::V4(Ipv4Addr::LOCALHOST)],
            "EPICS_PVA_INTF_ADDR_LIST=localhost must resolve to 127.0.0.1, not drop to []"
        );
        assert_eq!(
            server,
            vec![Endpoint::from(SocketAddr::new(
                Ipv4Addr::LOCALHOST.into(),
                0
            ))],
            "EPICS_PVAS_INTF_ADDR_LIST=localhost must resolve to 127.0.0.1, not drop to []"
        );
    }

    /// The server list is `EPICS_PVAS_INTF_ADDR_LIST` alone: softIocPVX
    /// 1.5.3 with only `EPICS_PVA_INTF_ADDR_LIST=10.99.99.99` listens on
    /// `*:5291` with no bind error, and `pvxsr` shows
    /// `EPICS_PVAS_INTF_ADDR_LIST=0.0.0.0`.
    /// pvxs parses interface tokens as `SockEndpoint`s (`config.cpp:32-61`),
    /// so a `,ttl@iface` token is an interface, modifiers kept, not an
    /// unresolvable name.
    #[test]
    fn intf_list_keeps_multicast_modifier_tokens() {
        assert_eq!(
            resolve_intf_addr_list("224.0.2.3,5@lo 10.0.0.1", 0),
            vec![
                Endpoint::parse("10.0.0.1", 0).unwrap(),
                Endpoint::parse("224.0.2.3,5@lo", 0).unwrap(),
            ]
        );
    }

    /// The sort key is pvxs's `SockEndpoint` text: softIocPVX 1.5.3 with
    /// `EPICS_PVAS_INTF_ADDR_LIST="224.0.2.30 224.0.2.3"` shows
    /// `224.0.2.3,-1 224.0.2.30,-1 0.0.0.0` in `pvxsr`.
    #[test]
    fn sock_endpoint_text_prints_pvxs_multicast_modifiers() {
        let text = |t| sock_endpoint_text(&Endpoint::parse(t, 0).unwrap());
        assert_eq!(text("224.0.2.3"), "224.0.2.3,-1");
        assert_eq!(text("224.0.2.3,5@lo"), "224.0.2.3,5@lo");
        assert_eq!(text("224.0.2.3,0"), "224.0.2.3");
        assert_eq!(text("10.0.0.1,5@lo"), "10.0.0.1");
    }

    #[test]
    fn server_intf_list_ignores_the_client_variable() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_INTF_ADDR_LIST", None),
            ("EPICS_PVA_INTF_ADDR_LIST", Some("10.99.99.99")),
        ]) {
            return;
        }
        let got = (
            server_intf_addr_list_opt(),
            server_intf_addr_list(),
            list_intf_addresses(),
        );
        let client = IpAddr::V4(Ipv4Addr::new(10, 99, 99, 99));
        assert_eq!(got, (Ok(None), Ok(Vec::new()), vec![client]));
    }

    /// Every list comes back sorted and deduped by its printed text, the
    /// default port filled in, as `split_addr_into` leaves it; a required
    /// list keeps an entry's absent port 0.
    #[test]
    fn split_lists_sort_and_dedup_by_printed_text() {
        let addrs = |eps: Vec<Endpoint>| eps.iter().map(|e| e.addr.to_string()).collect::<Vec<_>>();
        // "10.0.0.10:5076" < "10.0.0.1:5076": ':' sorts after '0'.
        let got = split_addr_list("T", "10.0.0.2 10.0.0.1 10.0.0.10 10.0.0.1:5076", 5076);
        assert_eq!(
            addrs(got),
            ["10.0.0.10:5076", "10.0.0.1:5076", "10.0.0.2:5076"]
        );
        let got = split_addr_list_required("10.0.0.2 10.0.0.1 10.0.0.10 10.0.0.1:5075", 5075);
        assert_eq!(
            addrs(got.unwrap()),
            ["10.0.0.10:0", "10.0.0.1:0", "10.0.0.2:0"]
        );
    }

    /// The server's interface and ignore lists are pvxs `required=true`
    /// lists (`config.cpp:418-424`): unset or blank leaves the caller's value,
    /// and one invalid entry fails the list, the valid ones beside it
    /// included, where dropping it would bind or filter less than was asked.
    /// One test per value, which both lists read in a process of its own.
    fn required_lists_read(raw: Option<&str>, check: impl Fn(&str, Result<Option<usize>, String>)) {
        const VARS: [&str; 2] = ["EPICS_PVAS_INTF_ADDR_LIST", "EPICS_PVAS_IGNORE_ADDR_LIST"];
        if own_process::rerun_with_env(&VARS.map(|var| (var, raw))) {
            return;
        }
        check(
            VARS[0],
            server_intf_addr_list_opt().map(|v| v.map(|v| v.len())),
        );
        check(
            VARS[1],
            server_ignore_addr_list_opt().map(|v| v.map(|v| v.len())),
        );
    }

    #[test]
    fn server_required_lists_unset_leave_the_callers_value() {
        required_lists_read(None, |var, got| assert_eq!(got, Ok(None), "{var}"));
    }

    #[test]
    fn server_required_lists_blank_is_empty() {
        required_lists_read(Some("   "), |var, got| {
            assert_eq!(got, Ok(Some(0)), "{var}")
        });
    }

    #[test]
    fn server_required_lists_take_addresses_and_hosts() {
        required_lists_read(Some("127.0.0.1 localhost:7"), |var, got| {
            assert_eq!(got, Ok(Some(2)), "{var}")
        });
    }

    #[test]
    fn server_required_lists_fail_on_a_malformed_entry() {
        required_lists_read(Some("127.0.0.1 127.0.0.2@lo,5"), |var, got| {
            assert_eq!(
                got,
                Err(
                    "invalid endpoint \"127.0.0.2@lo,5\" \"127.0.0.2@lo,5\" comma \
                     expected before @"
                        .to_string()
                ),
                "{var}"
            )
        });
    }

    /// RFC 6761: `.invalid` never resolves.
    #[test]
    fn server_required_lists_fail_on_an_unresolvable_entry() {
        required_lists_read(Some("nosuchhost.invalid 127.0.0.1"), |var, got| {
            let err = got.unwrap_err();
            assert!(
                err.starts_with(
                    "invalid endpoint \"nosuchhost.invalid\" Error resolving \
                     \"nosuchhost.invalid\" : "
                ),
                "{var}: {err}"
            );
        });
    }

    /// Interface lists deduplicate after resolution, preserving
    /// first-appearance order (pvxs normalizes then `removeDups`). A
    /// hostname that resolves to an IP already listed collapses into the
    /// existing entry.
    #[test]
    fn intf_addr_list_dedups_after_resolution() {
        if own_process::rerun_with_env(&[(
            "EPICS_PVA_INTF_ADDR_LIST",
            "127.0.0.1 localhost 127.0.0.1",
        )]) {
            return;
        }
        let client = list_intf_addresses();
        assert_eq!(
            client,
            vec![IpAddr::V4(Ipv4Addr::LOCALHOST)],
            "literal 127.0.0.1 and resolved localhost must collapse to a single entry"
        );
    }

    /// PVA-40: an ignore entry keeps pvxs port semantics — a bare IP or host
    /// is a wildcard (port 0 matches any port from that IP), `ip:port` and
    /// `host:port` keep theirs — and a hostname resolves.
    #[test]
    fn server_ignore_addr_list_resolves_hostname_tokens() {
        if own_process::rerun_with_env(&[(
            "EPICS_PVAS_IGNORE_ADDR_LIST",
            "localhost localhost:5076 10.0.0.1:5075 192.168.1.1",
        )]) {
            return;
        }
        let list = server_ignore_addr_list().unwrap();
        // In `split_order`: "10.0.0.1:5075" < "127.0.0.1" < "127.0.0.1:5076".
        let ports: Vec<u16> = list.iter().map(|e| e.addr.port()).collect();
        assert_eq!(ports, [5075, 0, 5076, 0], "{list:?}");
        let ip = |i: usize| list[i].addr.ip();
        assert_eq!(ip(0), IpAddr::V4(Ipv4Addr::new(10, 0, 0, 1)));
        assert!(ip(1).is_loopback() && ip(2).is_loopback(), "{list:?}");
        assert_eq!(ip(3), IpAddr::V4(Ipv4Addr::new(192, 168, 1, 1)));
    }

    /// Env-driven server caps fall back to safe defaults when
    /// the var is unset, parses positive integers, and rejects 0 (which
    /// would otherwise let an operator misconfigure the cap to "no
    /// connections allowed").
    #[test]
    fn server_caps_fall_back_to_defaults_when_unset() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_MAX_CONNECTIONS", None::<&str>)]) {
            return;
        }
        assert_eq!(max_connections(), 1024);
    }

    /// server TLS options resolve PVAS-first, then shared PVA (pvxs
    /// `pickone({EPICS_PVAS_TLS_OPTIONS, EPICS_PVA_TLS_OPTIONS})`,
    /// config.cpp:483, `tls` `b3a10bf0`) — first present wins, no merge.
    fn server_tls_options_is(pvas: Option<&str>, pva: Option<&str>, want: &str) {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_OPTIONS", pvas),
            ("EPICS_PVA_TLS_OPTIONS", pva),
        ]) {
            return;
        }
        assert_eq!(server_tls_options(), want, "PVAS={pvas:?} PVA={pva:?}");
    }

    #[test]
    fn server_tls_options_prefers_pvas() {
        server_tls_options_is(
            Some("client_cert=require"),
            Some("client_cert=optional"),
            "client_cert=require",
        );
    }

    #[test]
    fn server_tls_options_falls_back_to_pva() {
        server_tls_options_is(None, Some("client_cert=optional"), "client_cert=optional");
    }

    #[test]
    fn server_tls_options_neither_set_is_empty() {
        server_tls_options_is(None, None, "");
    }

    /// pvxs `pickone` takes the first variable `getenv` returns, bytes and
    /// all: a PVAS value that is not UTF-8 still wins over the PVA one.
    #[test]
    #[cfg(unix)]
    fn server_tls_options_takes_a_pvas_value_that_is_not_utf8() {
        use std::os::unix::ffi::OsStrExt;
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", "client_cert=optional")]) {
            return;
        }
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_PVAS_TLS_OPTIONS",
                OsStr::from_bytes(b"client_cert=require \xff"),
            )
        };
        assert_eq!(server_tls_options(), "client_cert=require \u{FFFD}");
    }

    /// What `EPICS_PVAS_TLS_OPTIONS=value` says, and what the log says of it.
    fn tls_options(value: &str) -> (Result<ServerTlsOptions, String>, Vec<String>) {
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_OPTIONS", value) };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        (ServerTlsOptions::from_env(), errlog.finish())
    }

    fn options(client: Option<bool>, plaintext: Option<bool>) -> ServerTlsOptions {
        ServerTlsOptions {
            require_client_cert: client,
            disable_plaintext: plaintext,
        }
    }

    #[test]
    fn tls_options_that_can_be_read() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        let (on, off) = (Some(true), Some(false));
        for (value, want) in [
            ("", options(None, None)),
            ("client_cert=require", options(on, None)),
            ("client_cert=optional", options(off, None)),
            ("disable_plaintext=true", options(None, on)),
            ("disable_plaintext=True", options(None, on)),
            ("disable_plaintext=yes", options(None, on)),
            ("disable_plaintext=YES", options(None, on)),
            ("disable_plaintext=1", options(None, on)),
            ("disable_plaintext=false", options(None, off)),
            ("disable_plaintext=no", options(None, off)),
            ("disable_plaintext=0", options(None, off)),
            ("DISABLE_PLAINTEXT=true", options(None, on)),
            ("Disable-Plaintext=yes", options(None, on)),
            ("\"disable_plaintext\"='true'", options(None, on)),
            ("'disable-plaintext=no'", options(None, off)),
            ("Client_Cert=require", options(on, None)),
            ("client-cert=\"optional\"", options(off, None)),
            (
                "\"client_cert=require disable_plaintext=true\"",
                options(on, on),
            ),
            (
                "client_cert=require\t disable_plaintext=yes",
                options(on, on),
            ),
            // The later one counts, as in pvxs.
            (
                "client_cert=require client_cert=optional",
                options(off, None),
            ),
            (
                "disable_plaintext=no disable_plaintext=yes",
                options(None, on),
            ),
        ] {
            assert_eq!(tls_options(value), (Ok(want), Vec::new()), "{value:?}");
        }
    }

    #[test]
    fn a_tls_option_value_that_cannot_be_read_is_an_error() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        for option in [
            "disable_plaintext=on",
            "disable_plaintext=",
            "disable_plaintext",
            "client_cert=yes",
            "client_cert=required",
            "client_cert=requre",
            "client_cert=Require",
            "client_cert",
            "client_cert=require,disable_plaintext=true",
            "Client-Cert=yes",
            "disable_plaintext='on'",
        ] {
            let value = format!("{option} client_cert=optional disable_plaintext=no");
            let refused = tls_options(&value).0.expect_err(option);
            assert!(refused.contains(&format!("`{option}`")), "{refused}");
            assert!(refused.contains("EPICS_PVAS_TLS_OPTIONS"), "{refused}");
            assert_eq!(server_tls_disable_plaintext_opt(), Some(true), "{option}");
        }
    }

    /// A blank before the value leaves the option without one.
    #[test]
    fn a_tls_option_apart_from_its_value_is_told_how_to_write_it() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        for (options, usage) in [
            ("client_cert require", "client_cert=require|optional"),
            ("client_cert = require", "client_cert=require|optional"),
            ("client_cert= require", "client_cert=require|optional"),
            ("disable_plaintext true", "disable_plaintext=true|false"),
            ("disable_plaintext = true", "disable_plaintext=true|false"),
            ("disable_plaintext= true", "disable_plaintext=true|false"),
            ("disable_plaintext", "disable_plaintext=true|false"),
        ] {
            let refused = tls_options(options).0.expect_err(options);
            assert!(refused.contains(&format!("`{usage}`")), "{refused}");
        }
    }

    /// Up to two letters inserted, dropped, changed or swapped, any option with
    /// the name in it and any key about plaintext.
    #[test]
    fn a_misspelt_tls_option_key_is_told_the_right_spelling() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        let cert = "client_cert=require|optional";
        let plaintext = "disable_plaintext=true|false";
        for (option, meant) in [
            ("clientcert=require", cert),
            ("client_certs=require", cert),
            ("client_cart=require", cert),
            ("cleint_cert=require", cert),
            ("cleint_cret=require", cert),
            ("cleintcret=require", cert),
            ("Clien-Certs=require", cert),
            ("lient_cer=optional", cert),
            ("client\u{2011}cert=require", cert),
            ("client_certfo", cert),
            ("client_certfor=require", cert),
            ("client_cert:require", cert),
            ("\"client_cert\":\"require\"", cert),
            ("client_certificate=require", cert),
            ("Client-Certificate=require", cert),
            ("no_client_cert=require", cert),
            ("disable_palintext=true", plaintext),
            ("dissable_palintext=true", plaintext),
            ("disabelpalintext=true", plaintext),
            ("Disable-Plain-Text=true", plaintext),
            ("disable_plaintext:true", plaintext),
            ("\"disable_plaintext\":true", plaintext),
            ("no_plaintext=true", plaintext),
            ("cleint cert=require", cert),
            ("client certs = require", cert),
            ("no client cret require", cert),
            ("cleint=cert=require", cert),
            ("disabel palintext = true", plaintext),
            ("disable=palintext true", plaintext),
            ("disable = plain = true", plaintext),
            ("no=plaintext", plaintext),
            ("PLAINTEXT=no", plaintext),
            ("a=b,disable_palintext=true", plaintext),
        ] {
            let refused = tls_options(option).0.expect_err(option);
            assert!(refused.contains(&format!("`{option}`")), "{refused}");
            assert!(refused.contains("EPICS_PVAS_TLS_OPTIONS"), "{refused}");
            assert!(refused.contains(&format!("mean `{meant}`?")), "{refused}");
            assert_eq!(server_tls_disable_plaintext_opt(), Some(true), "{option}");
        }
    }

    /// Whatever stands between the options, `client_cert` and
    /// `disable_plaintext` are in force where they are written, or the server
    /// does not start.
    #[test]
    fn a_tls_option_that_is_written_is_in_force_or_refused() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        let orders: [&[usize]; 15] = [
            &[0],
            &[1],
            &[2],
            &[0, 1],
            &[1, 0],
            &[0, 2],
            &[2, 0],
            &[1, 2],
            &[2, 1],
            &[0, 1, 2],
            &[0, 2, 1],
            &[1, 0, 2],
            &[1, 2, 0],
            &[2, 0, 1],
            &[2, 1, 0],
        ];
        let spellings = [
            ["client_cert", "disable_plaintext", "on_expiration"],
            ["Client-Cert", "DISABLE-PLAINTEXT", "Client-Key"],
        ];
        let values = ["require", "true", "standby"];
        let quotings: [fn(&str, &str) -> String; 5] = [
            |key, value| format!("{key}={value}"),
            |key, value| format!("\"{key}={value}\""),
            |key, value| format!("'{key}'={value}"),
            |key, value| format!("{key}=\"{value}\""),
            |key, value| format!("\"{key}\"='{value}'"),
        ];
        for order in orders {
            for names in spellings {
                for quoted in quotings {
                    for separator in [" ", "\t", " \t ", ",", ", ", ";", ":", "=", "/", "|", ""] {
                        let written: Vec<_> =
                            order.iter().map(|&i| quoted(names[i], values[i])).collect();
                        let text = written.join(separator);
                        let on = |i| order.contains(&i).then_some(true);
                        let want = options(on(0), on(1));
                        match tls_options(&text).0 {
                            Ok(read) => assert_eq!(read, want, "{text:?}"),
                            Err(refused) => {
                                let blank = separator.trim_ascii().is_empty();
                                let readable = blank && !separator.is_empty();
                                assert!(!readable && order.len() > 1, "{text:?}: {refused}");
                                assert!(refused.contains("separated by blanks"), "{refused}");
                            }
                        }
                    }
                }
            }
        }
    }

    /// The names with something else for the `_`, and with anything around the
    /// `=`, alone and among other options.
    #[test]
    fn a_tls_option_with_another_separator_is_in_force_or_refused() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        let separators = [
            "_", " ", "\t", "   ", " \t ", "", "-", "--", " - ", "_ ", " _", "=", " = ", ":", ": ",
            ".", ",", ", ", ";", "|", "/", " / ", "+", "\\", "\\_", "\"", "' '", "\n", "\u{b}",
            "\u{a0}", "\u{2011}", "\u{3000}", " /", "//",
        ];
        let assigns = [
            "=", " =", "= ", " = ", "\t=\t", "   =", "==", " ", "\t", ":", " : ", ": ", "-", "/",
            "",
        ];
        let among = [
            ("", ""),
            ("on_expiration=standby ", ""),
            ("", " on_expiration=standby"),
            ("on_expiration = standby\t", "  no_stapling"),
            ("client_key=x ", " client_key=x"),
            ("client_cert=optional disable_plaintext=no ", ""),
            ("crl=/etc/pki/crl.pem ", " crl = /etc/pki/crl.pem"),
            ("on_expiration=standby,", ",no_stapling"),
            ("on_expiration=standby", ""),
        ];
        let mut spellings = Vec::new();
        for (first, last, value) in [
            ("client", "cert", "require"),
            ("CLIENT", "Cert", "'require'"),
            ("disable", "plaintext", "true"),
            ("Disable", "PlainText", "\"yes\""),
        ] {
            for separator in separators {
                let name = [first, separator, last].concat();
                spellings.extend(assigns.map(|assign| [&name, assign, value].concat()));
            }
        }
        let mut in_force = 0;
        for spelling in &spellings {
            for (before, after) in among {
                let text = [before, spelling, after].concat();
                match tls_options(&text).0 {
                    Ok(read) => {
                        let asked = [read.require_client_cert, read.disable_plaintext];
                        assert!(asked.contains(&Some(true)), "{text:?}");
                        in_force += 1;
                    }
                    Err(refused) => assert!(refused.contains("separated by blanks"), "{refused}"),
                }
            }
        }
        // `_` or `-`, and `=`, in each name, before nothing or a blank.
        assert_eq!(in_force, 2 * 4 * 7);
    }

    #[test]
    fn a_tls_option_key_that_is_not_known_is_logged_and_ignored() {
        if own_process::rerun_with_env(&[("EPICS_PVAS_TLS_OPTIONS", "")]) {
            return;
        }
        for option in [
            "on_expiration=standby",
            "clnt_crt=require",
            "clntcrt=require",
            "client_key=require",
            "disable_plntxt=true",
            "cert",
            "tls",
            "cert=client",
            "crl=/etc/pki/crl.pem",
        ] {
            let (read, logged) = tls_options(option);
            assert_eq!(read, Ok(options(None, None)), "{option}");
            let [line] = &logged[..] else {
                panic!("one warning, not {logged:?}");
            };
            assert!(line.contains(option), "{line}");
        }
        for (options, warnings) in [
            ("on expiration = standby client key = require", 8),
            ("client_key=x\tcert=y  no_stapling", 3),
            ("crl = /etc/pki/crl.pem", 3),
        ] {
            let (read, logged) = tls_options(options);
            assert_eq!(read, Ok(self::options(None, None)), "{options}");
            assert_eq!(logged.len(), warnings, "{logged:?}");
        }
    }

    /// server TLS keychain resolves PVAS-first, then shared PVA (pvxs
    /// `pickone({EPICS_PVAS_TLS_KEYCHAIN, EPICS_PVA_TLS_KEYCHAIN})`,
    /// config.cpp:479, `tls` `b3a10bf0`). The client path stays PVA-only
    /// (config.cpp:654).
    fn server_tls_keychain_is(pvas: Option<&str>, pva: Option<&str>, want: Option<&str>) {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", pvas),
            ("EPICS_PVA_TLS_KEYCHAIN", pva),
        ]) {
            return;
        }
        assert_eq!(
            server_tls_keychain().as_deref(),
            want.map(OsStr::new),
            "PVAS={pvas:?} PVA={pva:?}"
        );
    }

    #[test]
    fn server_tls_keychain_prefers_pvas() {
        server_tls_keychain_is(
            Some("/srv/server.p12"),
            Some("/cli/client.p12"),
            Some("/srv/server.p12"),
        );
    }

    #[test]
    fn server_tls_keychain_falls_back_to_pva() {
        server_tls_keychain_is(None, Some("/cli/client.p12"), Some("/cli/client.p12"));
    }

    #[test]
    fn server_tls_keychain_neither_set_is_none() {
        server_tls_keychain_is(None, None, None);
    }

    #[test]
    fn an_empty_pvas_tls_keychain_keeps_the_server_off_the_shared_one() {
        server_tls_keychain_is(Some(""), Some("/cli/client.p12"), None);
    }

    #[test]
    fn a_tls_keychain_that_expands_to_nothing_is_still_named() {
        server_tls_keychain_is(Some("$(EPICS_RS_AUDIT_UNSET)"), None, Some(""));
    }

    /// `split_keychain_spec` matches pvxs `ossl.cpp:223-229` (`tls`
    /// `b3a10bf0`): split at the FIRST `;`, path before, password after;
    /// no `;` → no inline password;
    /// trailing `;` → explicit empty password. One case per boundary.
    #[test]
    fn split_keychain_spec_matches_pvxs_first_semicolon() {
        fn split_text(spec: &str) -> (String, Option<String>) {
            let (path, password) = split_keychain_spec(spec);
            (
                path.into_os_string().into_string().unwrap(),
                password.map(|p| p.into_string().unwrap()),
            )
        }
        // No `;`: whole spec is the path, no inline password.
        assert_eq!(split_text("cert.p12"), ("cert.p12".to_string(), None));
        // `;secret`: path + non-empty password.
        assert_eq!(
            split_text("cert.p12;secret"),
            ("cert.p12".to_string(), Some("secret".to_string()))
        );
        // Trailing `;`: explicit empty password (distinct from None).
        assert_eq!(
            split_text("cert.p12;"),
            ("cert.p12".to_string(), Some(String::new()))
        );
        // Multiple `;`: split at the FIRST only; the rest is the password
        // verbatim (pvxs find_first_of + substr(sep+1)).
        assert_eq!(
            split_text("cert.p12;a;b"),
            ("cert.p12".to_string(), Some("a;b".to_string()))
        );
        // Leading `;`: empty path, password is the remainder (pvxs would
        // then fail to open the empty path — we preserve the same split).
        assert_eq!(
            split_text(";onlypw"),
            (String::new(), Some("onlypw".to_string()))
        );
    }

    /// The keychain spec is `getenv`'s bytes: a non-UTF-8 path and password
    /// reach the loader unchanged, `$(VAR)` values included.
    #[cfg(unix)]
    #[test]
    fn a_non_utf8_keychain_spec_keeps_its_bytes() {
        use std::os::unix::ffi::OsStrExt;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // SAFETY: no other thread of the child reads the environment.
        unsafe {
            own_process::set_in_own_process(
                "EPICS_RS_TEST_KEYCHAIN_DIR",
                OsStr::from_bytes(b"/d\xff"),
            )
        };
        let spec = expand_dollar_vars(OsStr::from_bytes(
            b"$(EPICS_RS_TEST_KEYCHAIN_DIR)/k\xfe.p12;p\xfdw",
        ));
        let (path, password) = split_keychain_spec(&spec);
        assert_eq!(path.as_os_str().as_bytes(), b"/d\xff/k\xfe.p12");
        assert_eq!(
            password.as_deref().map(OsStr::as_bytes),
            Some(&b"p\xfdw"[..])
        );
    }

    /// `EPICS_PVA_CONN_TMO` keeps fractional seconds. pvxs parses it as a
    /// `double` (`config.cpp:211-227`); the effective-timeout owners apply
    /// the 4/3 scale + floor on that double. Truncating to integer seconds
    /// here (the pre-fix `as u64`) shortened e.g. `2.5` to `2` before any
    /// owner scaled it.
    #[test]
    fn conn_tmo_preserves_fractional_seconds() {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", "2.5")]) {
            return;
        }
        assert_eq!(
            conn_timeout_secs_opt(),
            Some(2.5),
            "fractional CONN_TMO must survive un-truncated"
        );
        assert_eq!(conn_timeout_secs(), 2.5);
    }

    #[test]
    fn conn_tmo_unset_is_the_30s_default() {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", None::<&str>)]) {
            return;
        }
        assert_eq!(conn_timeout_secs_opt(), None);
        assert_eq!(conn_timeout_secs(), 30.0);
    }

    /// R16-32: every PVA timeout/period env double goes through
    /// `parse_timeout_env`, which reproduces pvxs `parse_timeout`
    /// (config.cpp:211-227) over `parseTo<double>` (util.cpp:769-783).
    #[test]
    fn parse_timeout_env_matches_pvxs_parse_timeout() {
        const N: &str = "EPICS_PVA_CONN_TMO";
        // Plain doubles.
        assert_eq!(parse_timeout_env(N, "30"), Some(30.0));
        assert_eq!(parse_timeout_env(N, "2.5"), Some(2.5));
        assert_eq!(parse_timeout_env(N, "1e3"), Some(1000.0));
        // stod skips leading whitespace; parseTo tolerates trailing.
        assert_eq!(parse_timeout_env(N, " 45"), Some(45.0));
        assert_eq!(parse_timeout_env(N, "45 "), Some(45.0));
        assert_eq!(parse_timeout_env(N, "\t45\n"), Some(45.0));
        // stod accepts C99 hex floats (binary exponent optional).
        assert_eq!(parse_timeout_env(N, "0x10"), Some(16.0));
        assert_eq!(parse_timeout_env(N, "0x1.8p1"), Some(3.0));
        assert_eq!(parse_timeout_env(N, "-0x1p2"), None, "negative → reject");
        // Out of range: > double(time_t::max) → pvxs throws out_of_range and
        // keeps the default. The port used to accept these and then PANIC in
        // Duration::from_secs_f64.
        assert_eq!(parse_timeout_env(N, "1e300"), None);
        assert_eq!(parse_timeout_env(N, "1e19"), None);
        assert_eq!(parse_timeout_env(N, "1e400"), None, "overflows to inf");
        // stod's ERANGE also covers a tiny inexact result, and its skip is
        // C `isspace`, not Unicode's.
        assert_eq!(parse_timeout_env(N, "1e-310"), None);
        assert_eq!(parse_timeout_env(N, "\u{a0}45"), None);
        // Non-finite / non-positive / garbage → keep default.
        assert_eq!(parse_timeout_env(N, "inf"), None);
        assert_eq!(parse_timeout_env(N, "nan"), None);
        assert_eq!(parse_timeout_env(N, "-1"), None);
        assert_eq!(parse_timeout_env(N, "0"), None);
        assert_eq!(parse_timeout_env(N, "45abc"), None, "extraneous chars");
        assert_eq!(parse_timeout_env(N, ""), None);
        // Anything accepted is convertible to a Duration, even after the
        // 4/3 tmoScale its owners apply — this is what closes the panic.
        let max = parse_timeout_env(N, &format!("{TIMEOUT_SECS_MAX}")).expect("time_t::max is ok");
        assert!(Duration::try_from_secs_f64(max * 4.0 / 3.0).is_ok());
    }

    /// R16-32: a large-but-finite `EPICS_PVA_CONN_TMO` used to pass the
    /// `is_finite() && > 0.0` filter and panic every client/server at
    /// startup inside `Duration::from_secs_f64`. pvxs logs and keeps the
    /// default; so does the port now. Also covers the whitespace-tolerant
    /// values pvxs accepts but the port silently dropped.
    #[test]
    fn conn_tmo_out_of_range_keeps_default_instead_of_panicking() {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", "1e300")]) {
            return;
        }
        assert_eq!(conn_timeout_secs_opt(), None, "out of range → keep default");
        assert_eq!(conn_timeout_secs(), 30.0);
        // The consumers' conversion is what panicked; exercise it.
        assert!(Duration::try_from_secs_f64((conn_timeout_secs() * 4.0 / 3.0).max(2.0)).is_ok());
    }

    /// pvxs stod/parseTo tolerate surrounding whitespace.
    #[test]
    fn conn_tmo_takes_a_whitespace_wrapped_value() {
        if own_process::rerun_with_env(&[("EPICS_PVA_CONN_TMO", " 45 ")]) {
            return;
        }
        assert_eq!(conn_timeout_secs_opt(), Some(45.0));
    }

    /// R16-32 siblings: the port-only timeout/period doubles carry the same
    /// unguarded chain into `Duration::from_secs_f64`.
    const PORT_ONLY_TIMEOUT_VARS: [&str; 4] = [
        "EPICS_PVAS_BEACON_PERIOD",
        "EPICS_PVAS_BEACON_PERIOD_LONG",
        "EPICS_PVAS_SEND_TMO",
        "EPICS_PVAS_TLS_HANDSHAKE_TMO",
    ];

    #[test]
    fn port_only_timeout_vars_reject_out_of_range() {
        let vars = PORT_ONLY_TIMEOUT_VARS.map(|n| (n, Some("1e300")));
        if own_process::rerun_with_env(&[&vars[..], &[("EPICS_PVA_CONN_TMO", None)]].concat()) {
            return;
        }
        assert_eq!(beacon_period_opt(), None);
        assert_eq!(beacon_period(), Duration::from_secs(15));
        assert_eq!(beacon_period_long(), None);
        assert_eq!(send_timeout_secs_opt(), None);
        assert_eq!(send_timeout_secs(), 40.0);
        assert_eq!(tls_handshake_timeout_secs_opt(), None);
        assert_eq!(tls_handshake_timeout_secs(), 10.0);
    }

    #[test]
    fn port_only_timeout_vars_take_a_whitespace_wrapped_value() {
        if own_process::rerun_with_env(&PORT_ONLY_TIMEOUT_VARS.map(|n| (n, " 3 "))) {
            return;
        }
        assert_eq!(beacon_period_opt(), Some(Duration::from_secs(3)));
        assert_eq!(beacon_period_long(), Some(Duration::from_secs(3)));
        assert_eq!(send_timeout_secs_opt(), Some(3.0));
        assert_eq!(tls_handshake_timeout_secs_opt(), Some(3.0));
    }

    /// `EPICS_PVA_SERVER_PORT=0` is a valid server ephemeral-bind request
    /// but never a usable client TCP destination, so the client default
    /// port expands a zero back to 5075 (pvxs `Config::expand()`,
    /// config.cpp:631-632). An explicit non-zero value and the unset
    /// default are unchanged.
    fn server_port_is(pva: Option<&str>, want: u16) {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_SERVER_PORT", None),
            ("EPICS_PVA_SERVER_PORT", pva),
        ]) {
            return;
        }
        assert_eq!(server_port(), want, "EPICS_PVA_SERVER_PORT={pva:?}");
    }

    #[test]
    fn server_port_zero_expands_to_protocol_default() {
        server_port_is(Some("0"), 5075);
    }

    #[test]
    fn server_port_explicit_is_preserved() {
        server_port_is(Some("1234"), 1234);
    }

    #[test]
    fn server_port_unset_is_5075() {
        server_port_is(None, 5075);
    }

    /// The ports `Config::from_client_env` takes for the name servers, with
    /// `EPICS_PVAS_SERVER_PORT` unset.
    fn name_server_ports_are(
        pva_server_port: Option<&str>,
        name_servers: Option<&str>,
        want: &[u16],
    ) {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_SERVER_PORT", None),
            ("EPICS_PVA_SERVER_PORT", pva_server_port),
            ("EPICS_PVA_NAME_SERVERS", name_servers),
        ]) {
            return;
        }
        let ports: Vec<u16> = Config::from_client_env()
            .name_servers
            .iter()
            .map(SocketAddr::port)
            .collect();
        assert_eq!(
            ports, want,
            "EPICS_PVA_SERVER_PORT={pva_server_port:?} EPICS_PVA_NAME_SERVERS={name_servers:?}"
        );
    }

    /// With `EPICS_PVA_SERVER_PORT=0`, a bare `EPICS_PVA_NAME_SERVERS`
    /// token must resolve to the expanded default port 5075, not `:0`.
    #[test]
    fn name_servers_bare_token_uses_expanded_port_under_server_port_zero() {
        name_server_ports_are(Some("0"), Some("127.0.0.1"), &[5075]);
    }

    #[test]
    fn name_servers_explicit_port_is_preserved_verbatim() {
        name_server_ports_are(Some("0"), Some("127.0.0.1:9876"), &[9876]);
    }

    #[test]
    fn name_servers_unset_yields_no_addresses() {
        name_server_ports_are(Some("0"), None, &[]);
    }

    /// An explicit `host:0` in `EPICS_PVA_NAME_SERVERS` must normalize to the
    /// effective client TCP port (5075), not survive as a literal port-0 TCP
    /// destination — pvxs `split_addr_into` (`config.cpp:167-168`) sets the
    /// list default on any `port==0` token.
    #[test]
    fn name_servers_explicit_zero_port_normalizes_to_effective_tcp_port() {
        name_server_ports_are(None, Some("127.0.0.1:0"), &[5075]);
    }

    /// `EPICS_PVA_SERVER_PORT=0` expands to 5075 (server_port zero rule),
    /// and `:0` resolves through it to 5075.
    #[test]
    fn name_servers_explicit_zero_port_under_server_port_zero_is_5075() {
        name_server_ports_are(Some("0"), Some("127.0.0.1:0"), &[5075]);
    }

    // ---- Config::expand() ----

    /// Build a bare client config (no env reads) for `expand()` unit tests.
    fn bare_config() -> Config {
        Config {
            udp_port: 5076,
            tcp_port: 5075,
            auto_addr_list: false,
            auto_beacon: false,
            interfaces: Vec::new(),
            address_list: Vec::new(),
            name_servers: Vec::new(),
            beacon_destinations: Vec::new(),
            ignore_addrs: Vec::new(),
            tcp_timeout: 40.0,
        }
    }

    /// `expand()` promotes a zero UDP/TCP port to the protocol defaults —
    /// pvxs `config.cpp:563-566, 575-578, 628-632` (a zero effective port is
    /// never a usable destination).
    #[test]
    fn config_expand_promotes_zero_ports() {
        let mut c = bare_config();
        c.udp_port = 0;
        c.tcp_port = 0;
        c.expand_client();
        assert_eq!(c.udp_port, 5076);
        assert_eq!(c.tcp_port, 5075);
    }

    /// An empty interface list expands to the wildcard `0.0.0.0` — pvxs
    /// "no addresses isn't interesting" (`config.cpp:492-494, 637-638`).
    #[test]
    fn config_expand_fills_wildcard_interface() {
        let mut c = bare_config();
        c.expand_client();
        assert!(
            c.interfaces
                .iter()
                .any(|e| e.addr.ip() == IpAddr::V4(Ipv4Addr::UNSPECIFIED)),
            "empty interface list must expand to the wildcard: {:?}",
            c.interfaces
        );
    }

    /// `auto_addr_list` appends the limited broadcast to the SEARCH targets
    /// and then clears the flag — pvxs `autoAddrList` consumption
    /// (`config.cpp:640-644`). The flag is idempotent: a second `expand()`
    /// adds nothing.
    #[test]
    fn config_expand_consumes_auto_addr_list() {
        let mut c = bare_config();
        c.auto_addr_list = true;
        c.expand_client();
        assert!(
            !c.auto_addr_list,
            "auto_addr_list must be cleared after expand"
        );
        // pvxs `expandAddrList` adds them with port 0 (`config.cpp:304`).
        // and `removeDups` follows (`config.cpp:636`): two addresses in one
        // subnet give one broadcast address twice.
        let mut want: Vec<SocketAddr> = Vec::new();
        for addr in expand_addr_list(&[Ipv4Addr::UNSPECIFIED], 0) {
            if !want.contains(&addr) {
                want.push(addr);
            }
        }
        let got: Vec<SocketAddr> = c.address_list.iter().map(|e| e.addr).collect();
        assert_eq!(
            got, want,
            "auto expansion is expandAddrList over the wildcard"
        );
        let n = c.address_list.len();
        c.expand_client();
        assert_eq!(
            n,
            c.address_list.len(),
            "re-expand must not duplicate targets"
        );
    }

    /// Duplicate destinations collapse to one, keeping the longest TTL and
    /// first-seen order — pvxs `removeDups` (`config.cpp:349-371, 647`).
    #[test]
    fn config_expand_dedups_endpoints_longest_ttl() {
        let mut c = bare_config();
        let mcast = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(224, 0, 2, 3)), 5076);
        c.address_list = vec![
            Endpoint {
                addr: mcast,
                ttl: 1,
                iface: None,
                scoped: false,
            },
            Endpoint {
                addr: mcast,
                ttl: 8,
                iface: None,
                scoped: false,
            },
        ];
        c.expand_client();
        assert_eq!(
            c.address_list.len(),
            1,
            "duplicate (addr,iface) must collapse"
        );
        assert_eq!(c.address_list[0].ttl, 8, "longest TTL must win");
    }

    /// An auto-expanded broadcast keeps port 0, so it is not a duplicate of
    /// the same address given with the UDP port (`config.cpp:304, 647`).
    #[test]
    fn config_expand_keeps_auto_broadcasts_portless() {
        let mut c = bare_config();
        c.auto_addr_list = true;
        let Some(first) = expand_addr_list(&[Ipv4Addr::UNSPECIFIED], 0)
            .first()
            .copied()
        else {
            return;
        };
        let mut explicit = first;
        explicit.set_port(5076);
        c.address_list = vec![Endpoint::from(explicit)];
        c.expand_client();
        let got: Vec<SocketAddr> = c.address_list.iter().map(|e| e.addr).collect();
        assert!(got.contains(&explicit) && got.contains(&first), "{got:?}");
    }

    /// The server's group interface also binds the wildcard of its family,
    /// and its auto beacons clear the flag (`config.cpp:498-519`).
    #[test]
    fn config_expand_server_adds_group_wildcard() {
        let mut c = bare_config();
        let group = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(224, 0, 2, 3)), 0);
        c.interfaces = vec![Endpoint::from(group)];
        c.auto_beacon = true;
        c.expand_server();
        assert!(!c.auto_beacon);
        let got: Vec<SocketAddr> = c.interfaces.iter().map(|e| e.addr).collect();
        assert_eq!(
            got,
            vec![group, SocketAddr::new(IpAddr::V4(Ipv4Addr::UNSPECIFIED), 0)]
        );
    }

    /// The expanded list holds no address that a server cannot bind beside its
    /// others, so that a second pass, or a server given the text, keeps it.
    #[cfg(target_os = "linux")]
    #[test]
    fn config_expand_server_adds_a_groups_address_where_none_accepts_it() {
        let lo = super::super::IfaceMap::current().index_of("lo").unwrap();
        let scoped = format!("[ff02::42:1]%{lo},-1");
        for (entries, want) in [
            ("224.0.2.3@lo", vec!["224.0.2.3,-1@lo", "127.0.0.1"]),
            ("[ff02::42:1%lo]", vec![&scoped, "[::]"]),
            ("0.0.0.0 224.0.2.3@lo", vec!["0.0.0.0", "224.0.2.3,-1@lo"]),
            ("224.0.2.3@lo [::]", vec!["224.0.2.3,-1@lo", "[::]"]),
            (
                "127.0.0.1:5075 224.0.2.3@lo",
                vec!["127.0.0.1:5075", "224.0.2.3,-1@lo"],
            ),
            (
                "127.0.0.1:5077 224.0.2.3@lo",
                vec!["127.0.0.1:5077", "224.0.2.3,-1@lo", "127.0.0.1"],
            ),
        ] {
            let mut c = bare_config();
            c.tcp_port = 5075;
            c.interfaces = parse_endpoints_with_port(entries, 0);
            assert_eq!(c.expand_server(), want, "{entries}");
            assert_eq!(c.expand_server(), want, "{entries} again");
        }
    }

    /// The broadcasts of a group's interface are beacon destinations whether
    /// or not its address is listened on.
    #[test]
    fn config_expand_server_beacons_from_a_groups_interface_it_does_not_listen_on() {
        let beacons = |entries: &str| {
            let mut c = bare_config();
            c.interfaces = parse_endpoints_with_port(entries, 0);
            c.auto_beacon = true;
            c.expand_server();
            c.beacon_destinations
        };
        assert_eq!(
            beacons("0.0.0.0 224.0.2.3@lo"),
            [beacons("0.0.0.0"), beacons("224.0.2.3@lo")].concat()
        );
    }

    /// A group interface whose address nobody holds binds the wildcard; one
    /// whose name nobody has binds nothing.
    #[test]
    fn config_expand_server_tells_an_unheld_address_from_an_unknown_name() {
        for (iface, bound) in [("192.0.2.7", "0.0.0.0"), ("nosuch", "<>")] {
            let entry = format!("224.0.2.3,1@{iface}");
            let mut c = bare_config();
            c.interfaces = vec![Endpoint::parse(&entry, 0).unwrap()];
            assert_eq!(c.expand_server(), [entry.as_str(), bound]);
        }
    }

    /// The idle timeout is clamped to the pvxs `enforceTimeout` bounds
    /// (`config.cpp:373-391`): non-positive → 40 s default, below the 2 s
    /// floor → 2 s, a sane value is preserved.
    #[test]
    fn config_expand_enforces_timeout_bounds() {
        let mut zero = bare_config();
        zero.tcp_timeout = 0.0;
        zero.expand_client();
        assert_eq!(zero.tcp_timeout, 40.0);

        let mut tiny = bare_config();
        tiny.tcp_timeout = 1.0;
        tiny.expand_client();
        assert_eq!(tiny.tcp_timeout, 2.0);

        let mut sane = bare_config();
        sane.tcp_timeout = 40.0;
        sane.expand_client();
        assert_eq!(sane.tcp_timeout, 40.0);

        let mut nan = bare_config();
        nan.tcp_timeout = f64::NAN;
        nan.expand_client();
        assert_eq!(nan.tcp_timeout, 40.0);
    }

    /// `echo_period_secs` is pvxs's `max(1, min(15, tcpTimeout*3/8))`
    /// (clientconn.cpp:163). Boundaries: the documented 40 s → 15 s pair,
    /// the interior, and both bounds. The 15 s CAP is the half the port had
    /// dropped (R17-36).
    #[test]
    fn echo_period_is_bounded_to_one_through_fifteen_seconds() {
        // pvxs's own worked example: "tcpTimeout(40) -> 15 second echo".
        assert_eq!(echo_period_secs(40.0), 15.0);
        // Interior: the plain 3/8.
        assert_eq!(echo_period_secs(8.0), 3.0);
        // Upper bound: anything above 40 s stays at the 15 s cap.
        assert_eq!(echo_period_secs(133.0), 15.0);
        assert_eq!(echo_period_secs(1e18), 15.0);
        // Lower bound: below 8/3 s the period floors at 1 s.
        assert_eq!(echo_period_secs(2.0), 1.0);
        assert_eq!(echo_period_secs(0.0), 1.0);
    }

    /// `effective_tcp_timeout_secs` is the single owner of "configured
    /// CONN_TMO → effective idle window": `tmoScale` (4/3) then pvxs
    /// `enforceTimeout` (config.cpp:373-391), which has BOTH an upper
    /// reset and a lower floor. Boundaries, one per case.
    #[test]
    fn effective_tcp_timeout_applies_both_enforce_timeout_bounds() {
        // Default: 30 × 4/3 = 40 s, pvxs's documented effective timeout.
        assert_eq!(effective_tcp_timeout_secs(30.0), 40.0);

        // Lower floor: 1.0 × 4/3 = 1.333 < 2 → 2 s.
        assert_eq!(effective_tcp_timeout_secs(1.0), 2.0);
        // Exactly at the floor after scaling.
        assert_eq!(effective_tcp_timeout_secs(1.5), 2.0);
        // Above the floor: the scaled double survives verbatim.
        assert_eq!(effective_tcp_timeout_secs(2.5), 2.5 * TMO_SCALE);

        // Upper reset. `parse_timeout` ACCEPTS a configured value up to
        // `time_t::max` (~9.22e18), and `enforceTimeout` then runs on the
        // SCALED value — so any configured value above 3/4 of that (here
        // 7e18 × 4/3 ≈ 9.33e18 ≥ time_t::max) resets to 40 s. Pre-fix the
        // scale-then-floor sites kept the ~9.33e18 s window.
        let accepted = 7e18_f64.min(TIMEOUT_SECS_MAX);
        assert_eq!(accepted, 7e18, "7e18 must be an ACCEPTED CONN_TMO");
        assert_eq!(effective_tcp_timeout_secs(accepted), 40.0);
        assert_eq!(effective_tcp_timeout_secs(TIMEOUT_SECS_MAX), 40.0);

        // Non-positive / non-finite also reset to 40 s.
        assert_eq!(effective_tcp_timeout_secs(0.0), 40.0);
        assert_eq!(effective_tcp_timeout_secs(-1.0), 40.0);
        assert_eq!(effective_tcp_timeout_secs(f64::INFINITY), 40.0);
        assert_eq!(effective_tcp_timeout_secs(f64::NAN), 40.0);
    }

    /// `from_client_env` reads `EPICS_PVA_*`, scaling `CONN_TMO` by 4/3 and
    /// parsing the address list against the UDP port (pvxs
    /// `client::Config::fromEnv`, `config.cpp:552-599`).
    #[test]
    fn config_from_client_env_reads_pva_vars() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_BROADCAST_PORT", Some("5099")),
            ("EPICS_PVA_SERVER_PORT", Some("5098")),
            ("EPICS_PVA_ADDR_LIST", Some("10.0.0.5")),
            ("EPICS_PVA_AUTO_ADDR_LIST", Some("NO")),
            ("EPICS_PVA_CONN_TMO", Some("30")),
            ("EPICS_PVA_INTF_ADDR_LIST", None),
            ("EPICS_PVA_NAME_SERVERS", None),
        ]) {
            return;
        }
        let c = Config::from_client_env();
        assert_eq!(c.udp_port, 5099);
        assert_eq!(c.tcp_port, 5098);
        assert!(!c.auto_addr_list);
        // CONN_TMO 30 s scaled by 4/3 → 40 s effective.
        assert!((c.tcp_timeout - 40.0).abs() < 1e-9);
        assert!(
            c.address_list
                .iter()
                .any(|e| e.addr == SocketAddr::new(IpAddr::V4(Ipv4Addr::new(10, 0, 0, 5)), 5099)),
            "addr list must parse against the UDP port: {:?}",
            c.address_list
        );
    }
}
