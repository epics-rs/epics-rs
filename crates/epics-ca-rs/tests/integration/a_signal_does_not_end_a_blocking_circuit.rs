//! **A signal that interrupts a client thread's read costs the client
//! nothing.**
//!
//! C `camsgtask` makes an interrupted `recv` again (`camsgtask.c:85-87`). The
//! blocking server's client thread took `EINTR` as the end of the circuit, so
//! any handler installed without `SA_RESTART` dropped the clients that were
//! idle when its signal came.

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::CA_PROTO_READ_NOTIFY;
use raw_ca::{connect_and_handshake, create_channel, read_notify_frame};
use std::sync::Arc;

const ROUNDS: u32 = 200;

extern "C" fn ignore(_: libc::c_int) {}

/// Signal every thread of this process named `name…`.
fn signal_threads(name: &str) -> usize {
    let mut signalled = 0;
    for task in std::fs::read_dir("/proc/self/task").expect("task list") {
        let dir = task.expect("task").path();
        let Ok(comm) = std::fs::read_to_string(dir.join("comm")) else {
            continue;
        };
        if comm.starts_with(name) {
            let tid: libc::pid_t = dir.file_name().unwrap().to_str().unwrap().parse().unwrap();
            // SAFETY: tgkill takes three integers.
            let sent =
                unsafe { libc::syscall(libc::SYS_tgkill, libc::getpid(), tid, libc::SIGUSR1) };
            assert_eq!(sent, 0, "tgkill: {}", std::io::Error::last_os_error());
            signalled += 1;
        }
    }
    signalled
}

#[test]
fn a_signal_does_not_end_a_blocking_circuit() {
    // SAFETY: an all-zero `sigaction` is an empty mask with no flags, and the
    // handler touches nothing.
    unsafe {
        let mut action: libc::sigaction = std::mem::zeroed();
        action.sa_sigaction = ignore as *const () as libc::sighandler_t;
        assert_eq!(
            libc::sigaction(libc::SIGUSR1, &action, std::ptr::null_mut()),
            0
        );
    }
    let db = Arc::new(epics_base_rs::server::database::PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(db.add_pv("SIG:PV", EpicsValue::Double(1.0)))
        .expect("block_on_sync")
        .expect("add pv");
    let (server, addr, accept) = raw_ca::start_server(db);
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "SIG:PV");
    for ioid in 0..ROUNDS {
        assert_ne!(signal_threads("CAS-client"), 0, "no client thread");
        c.send(&read_notify_frame(sid, ioid));
        let reply = c.expect(CA_PROTO_READ_NOTIFY, "the GET after a signal");
        assert_eq!(reply[12..16], ioid.to_be_bytes());
    }
    server.shutdown();
    accept.join().unwrap();
}
