//! The thread a client context's tasks run on, on the exec backend.
//!
//! libca runs a context on threads of its own (`cac.cpp:140-141`,
//! `udpiiu.cpp:128-132`, `tcpiiu.cpp:676-682`), none of them a band the
//! IOC's record callbacks share. Here the sockets keep their pump threads —
//! libca's `CAC-UDP`, `CAC-TCP-recv` and `CAC-TCP-send` — and every protocol
//! future of the context runs on this one, libca's timer queue: a thread
//! parked in `recv` wakes only for its socket, and those futures also wait
//! on timers and on each other. dbCa's link work runs here too, as C dbCa
//! waits on libca's threads.

use std::sync::Arc;

use epics_base_rs::runtime::background::DedicatedExecutor;
use epics_base_rs::runtime::task::{Reactor, ThreadPriority};

/// libca allocates the timer queue `lowestPriorityLevelAbove` the thread
/// that creates the context (`cac.cpp:140-141`), which for dbCa is
/// `dbCaLink` at Medium (`dbCa.c:327`).
const CAC_TIMER_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::Medium.value() + 1);

/// A context's thread, and the reactor that spawns onto it. Dropped by its
/// last owner; dropped on its own thread, it joins nothing.
pub(crate) struct ContextThread {
    reactor: Reactor,
    _exec: DedicatedExecutor,
}

impl ContextThread {
    /// Start the thread, with `reactor`'s capabilities and its spawns bound
    /// to it.
    pub(crate) fn start(reactor: &Reactor) -> std::io::Result<Arc<Self>> {
        let exec = DedicatedExecutor::new("CAC-timer", CAC_TIMER_PRIORITY, 1)?;
        Ok(Arc::new(Self {
            reactor: reactor.with_executor(&exec),
            _exec: exec,
        }))
    }

    pub(crate) fn reactor(&self) -> &Reactor {
        &self.reactor
    }
}
