//! Peer address → the text libca shows for it.
//!
//! Everywhere a CA client names the server it is talking to — `cainfo`'s
//! `Host:` line (`ca_host_name`), the `host=%s ctx=%s` an exception block
//! carries — libca prints a REVERSE-RESOLVED host name, not the dotted IP.
//! The port printed the dotted IP at every one of those sites (W10-B5), so
//! the divergence is not one line in `cainfo`; it is "the port has no
//! `ipAddrToA`". This module is that missing function, and the single owner
//! of the address → text direction.
//!
//! Two entry points, because libca has two:
//!
//! * [`ip_addr_to_a`] is libcom's `ipAddrToA` (`osiSock.c:92-113`) — a
//!   synchronous `getnameinfo` that BLOCKS on the resolver, for the full
//!   timeout when no DNS server answers.
//! * `HostName` is libca's `hostNameCache` (`hostNameCache.cpp`), one per
//!   circuit — it NEVER blocks: the lookup begins with the circuit, and until
//!   it has answered the name is the dotted IP. `ca_host_name` and every
//!   exception block read it (`tcpiiu::getHostName`).

use std::collections::VecDeque;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::background::facility::contain;
use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::ThreadPriority;
use parking_lot::Mutex;
use tokio::sync::watch;

static ENGINE: Engine = Engine::new(ip_addr_to_a);

/// libca's `ipAddrToAsciiEngine` (`ipToAsciiProxy`,
/// `ipAddrToAsciiAsynchronous.cpp:174`, `epicsThreadPriorityLow`): every
/// circuit's lookup in the process, in turn on one thread, which is all a
/// dead resolver holds. The queue is not the pool's own, whose jobs cannot be
/// taken out again: here nothing waits but one lookup per living circuit.
pub(crate) struct Engine {
    thread: OffloadPool,
    resolve: fn(SocketAddr) -> Vec<u8>,
    /// The lookups waiting for the job on the thread that takes them, `None`
    /// while there is no such job.
    waiting: Mutex<Option<VecDeque<Arc<Lookup>>>>,
}

struct Lookup {
    addr: SocketAddr,
    answer: watch::Sender<Option<Vec<u8>>>,
}

impl Engine {
    const fn new(resolve: fn(SocketAddr) -> Vec<u8>) -> Self {
        Self {
            thread: OffloadPool::with_max_workers("ipToAscii", ThreadPriority::Low, 1),
            resolve,
            waiting: Mutex::new(None),
        }
    }

    pub(crate) fn look_up(&'static self, addr: SocketAddr) -> HostName {
        let name = self.unasked(addr);
        let mut waiting = self.waiting.lock();
        if waiting.is_none() && self.thread.spawn(move || self.work()).is_err() {
            name.lookup.settle(None);
        } else {
            waiting
                .get_or_insert_default()
                .push_back(name.lookup.clone());
        }
        drop(waiting);
        name
    }

    fn unasked(&'static self, addr: SocketAddr) -> HostName {
        HostName {
            engine: self,
            lookup: Arc::new(Lookup {
                addr,
                answer: watch::Sender::new(None),
            }),
        }
    }

    fn work(&self) {
        loop {
            let mut waiting = self.waiting.lock();
            let Some(lookup) = waiting.as_mut().and_then(VecDeque::pop_front) else {
                *waiting = None;
                return;
            };
            drop(waiting);
            let (resolve, addr) = (self.resolve, lookup.addr);
            lookup.settle(contain(move || resolve(addr)).ok());
        }
    }
}

#[cfg(test)]
impl Engine {
    pub(crate) fn leaked(resolve: fn(SocketAddr) -> Vec<u8>) -> &'static Self {
        Box::leak(Box::new(Self::new(resolve)))
    }

    fn waiting(&self) -> usize {
        self.waiting.lock().as_ref().map_or(0, VecDeque::len)
    }
}

impl Lookup {
    fn settle(&self, name: Option<Vec<u8>>) {
        let name = name.unwrap_or_else(|| self.addr.to_string().into_bytes());
        self.answer.send_replace(Some(name));
    }
}

/// The name of one circuit's server, libca's `hostNameCache`: what the lookup
/// begun with the circuit answered, `<name>:<port>`, and the dotted
/// `<ip>:<port>` before that and where there is no name. An answer reaches the
/// circuit that asked and no later one to the same address.
pub(crate) struct HostName {
    engine: &'static Engine,
    lookup: Arc<Lookup>,
}

impl HostName {
    /// Begin the lookup, as `tcpiiu`'s constructor does (`tcpiiu.cpp:600`).
    pub(crate) fn look_up(addr: SocketAddr) -> Self {
        ENGINE.look_up(addr)
    }

    /// A name nothing is looked up for.
    #[cfg(test)]
    pub(crate) fn unasked(addr: SocketAddr) -> Self {
        ENGINE.unasked(addr)
    }

    /// libca `hostNameCache::getName`. Never waits.
    pub(crate) fn get(&self) -> Vec<u8> {
        let answer = self.lookup.answer.borrow();
        match &*answer {
            Some(name) => name.clone(),
            None => self.lookup.addr.to_string().into_bytes(),
        }
    }

    /// Until the lookup has answered; one withdrawn before that never does.
    pub(crate) async fn answered(&self) {
        let _ = self
            .lookup
            .answer
            .subscribe()
            .wait_for(Option::is_some)
            .await;
    }

    /// The circuit has ended: a lookup still waiting its turn is not made.
    pub(crate) fn withdraw(&self) {
        if let Some(waiting) = &mut *self.engine.waiting.lock() {
            waiting.retain(|one| !Arc::ptr_eq(one, &self.lookup));
        }
    }
}

impl Drop for HostName {
    fn drop(&mut self) {
        self.withdraw();
    }
}

/// libcom `ipAddrToA` (`osiSock.c:92-113`): reverse-resolve the address and
/// return `<name>:<port>`; on ANY resolver failure fall back to
/// `ipAddrToDottedIP`'s `<a.b.c.d>:<port>`, which is what `SocketAddr`'s
/// `Display` already writes.
///
/// The lookup is libcom's `ipAddrToHostName` (`os/posix/osdSock.c:229-248`):
/// `getnameinfo` with `NI_NAMEREQD`, so an address with no PTR record is a
/// failure rather than a stringified IP — that flag is what makes C's
/// fallback branch reachable at all.
///
/// BLOCKING: never from a task or a thread others wait for.
pub fn ip_addr_to_a(addr: SocketAddr) -> Vec<u8> {
    ip_addr_to_a_from(addr, ip_addr_to_host_name(addr))
}

/// [`ip_addr_to_a`] given the lookup's answer, so the formatting is testable
/// without a PTR record to resolve.
fn ip_addr_to_a_from(addr: SocketAddr, name: Option<Vec<u8>>) -> Vec<u8> {
    match name {
        Some(mut name) => {
            name.extend_from_slice(format!(":{}", addr.port()).as_bytes());
            name
        }
        None => addr.to_string().into_bytes(),
    }
}

/// libcom `ipAddrToHostName`. `None` is C's `return 0` — "no name", which is
/// the only thing the caller is allowed to distinguish.
///
/// The reverse lookup itself is the OS `getnameinfo(NI_NAMEREQD)` — the same
/// call C libcom makes. It lives behind [`resolve_ptr`] because that symbol is
/// in `libc` on unix but in Winsock on Windows.
fn ip_addr_to_host_name(addr: SocketAddr) -> Option<Vec<u8>> {
    // `socket2` owns the `SocketAddr` → `sockaddr` conversion (and its
    // length), so this module does not hand-roll a `sockaddr_in`.
    let sa = socket2::SockAddr::from(addr);
    resolve_ptr(&sa)
}

/// POSIX `getnameinfo(NI_NAMEREQD)` — the resolver C libcom uses on unix.
#[cfg(unix)]
fn resolve_ptr(sa: &socket2::SockAddr) -> Option<Vec<u8>> {
    let mut buf = [0 as libc::c_char; 256];
    // SAFETY: `sa` outlives the call and reports its own length; `buf` is
    // `buf.len()` bytes of writable storage. `getnameinfo` NUL-terminates
    // within that bound or returns non-zero.
    let rc = unsafe {
        libc::getnameinfo(
            sa.as_ptr(),
            sa.len(),
            buf.as_mut_ptr(),
            buf.len() as libc::socklen_t,
            std::ptr::null_mut(),
            0,
            libc::NI_NAMEREQD,
        )
    };
    if rc != 0 {
        return None;
    }
    // SAFETY: `getnameinfo` returned 0, so `buf` holds a NUL-terminated name.
    ptr_name(unsafe { std::ffi::CStr::from_ptr(buf.as_ptr()) })
}

/// Winsock `getnameinfo(NI_NAMEREQD)` — the same resolver C EPICS uses on
/// Windows, where the symbol lives in `ws2_32` rather than the CRT. Winsock is
/// already initialised: no socket in this process exists without it.
#[cfg(windows)]
fn resolve_ptr(sa: &socket2::SockAddr) -> Option<Vec<u8>> {
    use windows_sys::Win32::Networking::WinSock::{NI_NAMEREQD, SOCKADDR, getnameinfo};
    let mut buf = [0u8; 256];
    // SAFETY: `sa` outlives the call and reports its own length; `buf` is
    // `buf.len()` bytes of writable storage. The `SockAddr` is a C `sockaddr`
    // by layout, so the cross-crate pointer cast is a reinterpret of the same
    // bytes Winsock expects. `getnameinfo` NUL-terminates within the bound or
    // returns non-zero.
    let rc = unsafe {
        getnameinfo(
            sa.as_ptr() as *const SOCKADDR,
            sa.len() as i32,
            buf.as_mut_ptr(),
            buf.len() as u32,
            std::ptr::null_mut(),
            0,
            NI_NAMEREQD as i32,
        )
    };
    if rc != 0 {
        return None;
    }
    // SAFETY: `getnameinfo` returned 0, so `buf` holds a NUL-terminated name.
    ptr_name(unsafe { std::ffi::CStr::from_ptr(buf.as_ptr() as *const libc::c_char) })
}

/// The name `getnameinfo` wrote, as the bytes C copies into its buffer: a
/// PTR name that is not UTF-8 is still a name, not a lookup failure.
fn ptr_name(name: &std::ffi::CStr) -> Option<Vec<u8>> {
    let name = name.to_bytes();
    (!name.is_empty()).then(|| name.to_vec())
}

#[cfg(test)]
pub(crate) mod test_dns {
    use super::{SocketAddr, VecDeque};
    use fact_budget::FACT_BUDGET;
    use std::sync::{Condvar, Mutex};

    /// A DNS server that is silent until told an answer.
    pub(crate) struct Dns {
        /// The addresses asked for, and the answers not given yet.
        state: Mutex<(Vec<SocketAddr>, VecDeque<&'static str>)>,
        changed: Condvar,
    }

    impl Dns {
        pub(crate) const fn new() -> Self {
            Self {
                state: Mutex::new((Vec::new(), VecDeque::new())),
                changed: Condvar::new(),
            }
        }

        pub(crate) fn resolve(&self, addr: SocketAddr) -> Vec<u8> {
            let mut state = self.state.lock().unwrap();
            state.0.push(addr);
            self.changed.notify_all();
            let (mut state, _) = self
                .changed
                .wait_timeout_while(state, FACT_BUDGET, |state| state.1.is_empty())
                .unwrap();
            let name = state.1.pop_front();
            drop(state);
            name.expect("an answer").into()
        }

        pub(crate) fn answer(&self, name: &'static str) {
            self.state.lock().unwrap().1.push_back(name);
            self.changed.notify_all();
        }

        /// Every address asked for, once there are `n`.
        pub(crate) fn asked(&self, n: usize) -> Vec<SocketAddr> {
            let state = self.state.lock().unwrap();
            let (state, waited) = self
                .changed
                .wait_timeout_while(state, FACT_BUDGET, |state| state.0.len() < n)
                .unwrap();
            assert!(!waited.timed_out(), "{n} lookups were made");
            state.0.clone()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_dns::Dns;
    use super::*;
    use epics_base_rs::runtime::task::timeout;
    use fact_budget::FACT_BUDGET;

    /// `127.0.0.1` reverse-resolves through `/etc/hosts` on every platform the
    /// CA tools run on, and C's `cainfo` prints `Host: localhost:5064` for a
    /// softIoc on the loopback. The port must produce the same shape:
    /// the NAME, then `:`, then the port — never the dotted IP.
    ///
    /// Unix-only: the loopback-PTR invariant holds via `/etc/hosts` on unix,
    /// not on Windows, where CI has no guaranteed 127.0.0.1 PTR record and
    /// `getnameinfo(NI_NAMEREQD)` correctly fails into the dotted-IP fallback.
    #[cfg(unix)]
    #[test]
    fn loopback_resolves_to_a_name_and_keeps_the_port() {
        let a: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let got = String::from_utf8(ip_addr_to_a(a)).unwrap();
        let (name, port) = got.rsplit_once(':').expect("`<host>:<port>`");
        assert_eq!(port, "5064");
        // Not asserting `localhost` literally: the PTR for 127.0.0.1 is the
        // host's own `/etc/hosts`, and a machine is free to name it otherwise.
        // What C guarantees — and the port broke — is that it is a NAME.
        assert_ne!(
            name, "127.0.0.1",
            "reverse resolution did not happen: {got}"
        );
        assert!(!name.is_empty());
    }

    /// C's fallback: `ipAddrToHostName` fails (`NI_NAMEREQD` with no PTR) and
    /// `ipAddrToA` falls back to `ipAddrToDottedIP`, port included. `192.0.2.0/24`
    /// is TEST-NET-1 (RFC 5737) — reserved for documentation, so it has no PTR
    /// record anywhere.
    #[test]
    fn an_unresolvable_address_falls_back_to_the_dotted_ip() {
        let a: SocketAddr = "192.0.2.1:5064".parse().unwrap();
        assert_eq!(ip_addr_to_a(a), b"192.0.2.1:5064");
    }

    /// A PTR name that is not UTF-8 is still the name `ipAddrToHostName`
    /// copies out; only an empty one is "no name".
    #[test]
    fn a_non_utf8_ptr_name_is_kept_as_its_bytes() {
        assert_eq!(ptr_name(c"caf\xe9.lab"), Some(b"caf\xe9.lab".to_vec()));
        assert_eq!(ptr_name(c""), None);
    }

    /// The bytes `getnameinfo` wrote reach the `<name>:<port>` that
    /// `ca_host_name` hands to dbcar and cainfo unchanged.
    #[test]
    fn a_non_utf8_ptr_name_reaches_the_host_text_as_its_bytes() {
        let a: SocketAddr = "192.0.2.3:5064".parse().unwrap();
        assert_eq!(
            ip_addr_to_a_from(a, ptr_name(c"caf\xe9.lab")),
            b"caf\xe9.lab:5064"
        );
        assert_eq!(ip_addr_to_a_from(a, None), b"192.0.2.3:5064");
    }

    fn addr(host: u8) -> SocketAddr {
        SocketAddr::from(([192, 0, 2, host], 5064))
    }

    async fn answered(name: &HostName) -> Vec<u8> {
        timeout(FACT_BUDGET, name.answered())
            .await
            .expect("the lookup answered");
        name.get()
    }

    #[epics_macros_rs::epics_test]
    async fn the_name_is_the_address_until_the_lookup_has_answered() {
        static DNS: Dns = Dns::new();
        let name = Engine::leaked(|a| DNS.resolve(a)).look_up(addr(1));
        DNS.asked(1);
        assert_eq!(name.get(), b"192.0.2.1:5064");
        DNS.answer("ioc.lab:5064");
        assert_eq!(answered(&name).await, b"ioc.lab:5064");
    }

    /// C asks anew for each circuit, so a DNS server that was away for one is
    /// not away for good.
    #[epics_macros_rs::epics_test]
    async fn an_address_without_a_name_is_asked_for_again_by_the_next_circuit() {
        static DNS: Dns = Dns::new();
        let engine = Engine::leaked(|a| DNS.resolve(a));
        DNS.answer("192.0.2.1:5064");
        let first = engine.look_up(addr(1));
        assert_eq!(answered(&first).await, b"192.0.2.1:5064");
        DNS.answer("ioc.lab:5064");
        let next = engine.look_up(addr(1));
        assert_eq!(answered(&next).await, b"ioc.lab:5064");
        assert_eq!(first.get(), b"192.0.2.1:5064");
    }

    /// The first circuit goes while its lookup hangs; the second, to the same
    /// address, has the answer to its own.
    #[epics_macros_rs::epics_test]
    async fn a_late_answer_is_not_the_next_circuits() {
        static DNS: Dns = Dns::new();
        let engine = Engine::leaked(|a| DNS.resolve(a));
        let gone = engine.look_up(addr(1));
        DNS.asked(1);
        drop(gone);
        let next = engine.look_up(addr(1));
        DNS.answer("late.lab:5064");
        DNS.asked(2);
        assert_eq!(next.get(), b"192.0.2.1:5064");
        DNS.answer("ioc.lab:5064");
        assert_eq!(answered(&next).await, b"ioc.lab:5064");
    }

    /// A dead resolver holds one thread and nothing others work on, and what
    /// waits for it is the living circuits, however often they reconnect.
    #[epics_macros_rs::epics_test]
    async fn a_silent_resolver_holds_one_thread_and_the_living_circuits() {
        static DNS: Dns = Dns::new();
        let engine = Engine::leaked(|a| DNS.resolve(a));
        let _asked = engine.look_up(addr(0));
        DNS.asked(1);
        let mut circuits: Vec<_> = (0..300).map(|i| engine.look_up(addr(i as u8))).collect();
        for _ in 0..10 {
            for circuit in &mut circuits {
                *circuit = engine.look_up(circuit.lookup.addr);
            }
        }
        assert_eq!(engine.waiting(), 300);
        assert_eq!(engine.thread.worker_count(), 1);
        assert_eq!(engine.thread.queue_depth(), (0, 1));
        let wrote = timeout(FACT_BUDGET, epics_base_rs::runtime::fs::blocking(|| Ok(7))).await;
        assert_eq!(wrote.expect("fs::blocking was held up").unwrap(), 7);
        drop(circuits);
        assert_eq!(engine.waiting(), 0);
        assert_eq!(DNS.asked(1).len(), 1);
    }

    #[epics_macros_rs::epics_test]
    async fn a_lookup_that_panics_leaves_the_address_and_the_next_lookup() {
        let engine = Engine::leaked(|a| {
            assert_ne!(a, addr(1), "the lookup's own");
            b"ioc.lab:5064".to_vec()
        });
        let (panics, next) = (engine.look_up(addr(1)), engine.look_up(addr(2)));
        assert_eq!(answered(&panics).await, b"192.0.2.1:5064");
        assert_eq!(answered(&next).await, b"ioc.lab:5064");
    }

    /// The exec backend's client dials from a thread without a tokio runtime.
    #[test]
    fn a_circuit_made_on_a_bare_thread_is_looked_up() {
        static DNS: Dns = Dns::new();
        assert!(
            tokio::runtime::Handle::try_current().is_err(),
            "the case is only meaningful with no ambient runtime to read"
        );
        let _name = Engine::leaked(|a| DNS.resolve(a)).look_up(addr(1));
        assert_eq!(DNS.asked(1), [addr(1)]);
    }
}
