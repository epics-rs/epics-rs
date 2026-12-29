//! MQ4's far half: does an IOC exit actually put a DISCONNECT **on the wire**?
//!
//! The near half is already pinned elsewhere — `IocApplication::run` calls
//! `epics_libcom_rs::runtime::exit::call_at_exits`, asyn registers every port
//! there, and stopping a port actor drops the driver, so `MqttDriver::drop`
//! runs
//! (`crates/epics-base-rs/tests/integration/ioc_run_is_the_shutdown_owner.rs`,
//! `crates/asyn-rs/tests/integration/ioc_exit_stops_every_port_actor.rs`). None
//! of that says a byte left the process. The DISCONNECT is written by a
//! *different* task on the tokio runtime, out of rumqttc's command channel, and
//! only `MqttDriver::drop` waiting for that task keeps process exit from
//! overtaking it.
//!
//! C has no such gap: `~MqttClient` calls `disconnect()` and that call *waits*
//! for the packet (mqttClient.cpp:37-41,51-55), on the thread that is exiting.
//!
//! So this test asserts the wire, not the call graph, and it does it against a
//! real process exit — a child re-exec of this same test binary that boots an
//! IOC the way `examples/mqtt-ioc` does (`#[epics_main]`'s multi-threaded
//! runtime, `register_mqtt_commands`, an `st.cmd` with `mqttDriverConfigure`,
//! `IocApplication::run`) and then simply ends. The parent is the broker: it
//! answers the CONNECT or stays silent ([`Broker`]), releases the child, and
//! records every control packet until the socket dies. An in-process
//! `call_at_exits()` could not test this — the race being tested *is* the
//! process ending.

#![allow(clippy::disallowed_macros, reason = "tests may keep eprintln!")]
#![cfg(feature = "ioc")]

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

use fact_budget::with_read_timeout;

/// What the child is told: the whole handshake.
const READY_PORT: &str = "MQ4_READY_PORT";
const SCRIPT: &str = "MQ4_SCRIPT";

/// MQTT control packet types (v5 §2.1.2), the two this test names.
const CONNECT: u8 = 1;
const DISCONNECT: u8 = 14;

/// What the broker does with the CONNECT.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Broker {
    /// CONNACKs before the child is released to exit. The child's event loop
    /// may not have read it by then.
    Answers,
    /// Takes it and never says a word.
    Silent,
}

#[test]
fn an_ioc_exit_puts_a_disconnect_on_the_wire() {
    exits_against(Broker::Answers);
}

/// With the CONNECT out and unanswered the session is not down, only not yet
/// known to be up: the exit owes the same DISCONNECT, answered or not.
#[test]
fn an_ioc_exit_disconnects_from_a_silent_broker() {
    exits_against(Broker::Silent);
}

fn exits_against(kind: Broker) {
    if own_process::is_child() {
        be_the_ioc();
    }
    be_the_broker(kind);
}

// ---------------------------------------------------------------------------
// The broker half (parent)
// ---------------------------------------------------------------------------

fn be_the_broker(kind: Broker) {
    let broker = TcpListener::bind("127.0.0.1:0").expect("bind a broker socket");
    // The child's protocol runner blocks reading one byte from here, written
    // only once the CONNECT is in: a fast child could otherwise reach exit
    // while rumqttc is still connecting, where the event loop deliberately
    // sends nothing.
    let ready = TcpListener::bind("127.0.0.1:0").expect("bind the release socket");
    let broker_port = broker.local_addr().unwrap().port();
    let ready_port = ready.local_addr().unwrap().port();

    // The port too: under `cargo test` the tests here share a process.
    let script =
        std::env::temp_dir().join(format!("mq4-st-{}-{broker_port}.cmd", std::process::id()));
    std::fs::write(
        &script,
        format!(
            // A script without iocInit builds no IOC, as C's custom main
            // does, so the driver would never connect.
            "mqttDriverConfigure(\"MQ4\", \"tcp://127.0.0.1:{broker_port}\", \"mq4-client\", 0)\niocInit\n"
        ),
    )
    .expect("write the child's st.cmd");

    let mut child = own_process::Child::of_this_test();
    child
        .command()
        .env(READY_PORT, ready_port.to_string())
        .env(SCRIPT, &script)
        .stdout(std::process::Stdio::inherit())
        .stderr(std::process::Stdio::inherit());
    let mut child = child.spawn();

    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let outcome = broker_session(&broker, &ready, kind, deadline);

    // Let the child end by itself. The question is what an *exiting* process
    // put on the wire, so killing it the moment its socket closed would answer
    // a different one — and would hide a DISCONNECT that only ever arrives
    // because the test held the process open.
    let status = wait_before(child.process(), deadline);
    child.wait_with_output();
    let _ = std::fs::remove_file(&script);

    let session = outcome.unwrap_or_else(|e| panic!("broker session failed: {e} (child {status})"));

    // The whole subject of this test is which packets arrived, so say so even
    // on the pass: a green line with an empty list would be the tell that the
    // session ended before the assertion could mean anything.
    println!("MQ4: packet types after CONNECT: {session:?}; child exited {status}");

    assert!(
        status.contains("exit status: 0"),
        "the IOC child must run to a clean exit, not die in its protocol runner; \
         child exited {status}, packets after CONNECT: {session:?}"
    );
    assert_eq!(
        session,
        [DISCONNECT],
        "an IOC exit must put a DISCONNECT on the wire — C's `~MqttClient` \
         disconnects and waits for the packet (mqttClient.cpp:37-41,51-55). \
         Packets seen after CONNECT: {session:?}; child exited {status}"
    );
}

/// Take the CONNECT as `kind` says, release the child, then record every packet
/// type until the session ends. The CONNECT itself is asserted, not recorded.
fn broker_session(
    broker: &TcpListener,
    ready: &TcpListener,
    kind: Broker,
    deadline: Instant,
) -> Result<Vec<u8>, String> {
    // Both listeners' ephemeral ports are open to every process on the box: a
    // connection that ends before its first byte is someone else's, skipped.
    let left = || deadline.saturating_duration_since(Instant::now());
    let mut sock = loop {
        let sock = accept_before(broker, deadline)?;
        let first = next_packet(with_read_timeout(&sock, left()));
        match first {
            Ok(CONNECT) => break sock,
            Ok(other) => return Err(format!("first packet was type {other}, expected CONNECT")),
            Err(e) if e == END => {}
            Err(e) => return Err(format!("no CONNECT from the IOC child: {e}")),
        }
    };

    if kind == Broker::Answers {
        // v5 CONNACK: session_present=0, reason=Success, no properties.
        sock.write_all(&[0x20, 0x03, 0x00, 0x00, 0x00])
            .and_then(|()| sock.flush())
            .map_err(|e| format!("send CONNACK: {e}"))?;
    }

    let mut go = loop {
        let mut go = accept_before(ready, deadline)?;
        match fill(&mut go, &mut [0u8; 1]) {
            Ok(()) => break go,
            Err(e) if e == END => {}
            Err(e) => return Err(format!("no hello on the release socket: {e}")),
        }
    };
    go.write_all(b"g")
        .and_then(|()| go.flush())
        .map_err(|e| format!("release the child: {e}"))?;

    let mut seen = Vec::new();
    loop {
        match next_packet(with_read_timeout(&sock, left())) {
            Ok(t) => seen.push(t),
            // Both endings are "the session is over": a clean FIN, or the
            // socket dying with the process. Neither carries a DISCONNECT.
            Err(_) => return Ok(seen),
        }
    }
}

/// Wait for the child to exit on its own, killing it only if it overruns the
/// whole-test bound.
fn wait_before(child: &mut std::process::Child, deadline: Instant) -> String {
    loop {
        match child.try_wait() {
            Ok(Some(status)) => return status.to_string(),
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    return "did not exit within the test bound (killed)".to_string();
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            Err(e) => return format!("could not be reaped: {e}"),
        }
    }
}

fn accept_before(listener: &TcpListener, deadline: Instant) -> Result<TcpStream, String> {
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("set_nonblocking: {e}"))?;
    let result = loop {
        match listener.accept() {
            Ok((sock, _)) => break Ok(sock),
            Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                if Instant::now() >= deadline {
                    break Err("timed out waiting for the IOC child to connect".to_string());
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            Err(e) => break Err(format!("accept: {e}")),
        }
    };
    let _ = listener.set_nonblocking(false);
    let sock = result?;
    sock.set_nonblocking(false)
        .map_err(|e| format!("set_nonblocking(false): {e}"))?;
    Ok(sock)
}

/// Read one whole MQTT control packet and return its type nibble. The body is
/// consumed and discarded: this test is about which packets arrive, not what
/// they carry.
fn next_packet(mut sock: impl Read) -> Result<u8, String> {
    let mut header = [0u8; 1];
    fill(&mut sock, &mut header)?;

    // Remaining Length: a 1..=4 byte varint (v5 §1.5.5).
    let mut remaining = 0usize;
    let mut shift = 0u32;
    loop {
        let mut b = [0u8; 1];
        fill(&mut sock, &mut b)?;
        remaining |= ((b[0] & 0x7f) as usize) << shift;
        if b[0] & 0x80 == 0 {
            break;
        }
        shift += 7;
        if shift > 21 {
            return Err("malformed Remaining Length".to_string());
        }
    }

    if remaining > 0 {
        let mut body = vec![0u8; remaining];
        fill(&mut sock, &mut body)?;
    }
    Ok(header[0] >> 4)
}

/// [`fill`]'s error for a peer that closed.
const END: &str = "end of session";

fn fill(sock: &mut impl Read, buf: &mut [u8]) -> Result<(), String> {
    let mut done = 0;
    while done < buf.len() {
        match sock.read(&mut buf[done..]) {
            Ok(0) => return Err(END.to_string()),
            Ok(n) => done += n,
            Err(ref e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset => {
                return Err(END.to_string());
            }
            Err(e) => return Err(format!("read: {e}")),
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The IOC half (child)
// ---------------------------------------------------------------------------

/// Boot an IOC the way `examples/mqtt-ioc/src/bin/mqtt_ioc.rs` does, then end
/// the process the way it does — by letting `main` fall off the end.
/// Deliberately no grace period and no `runtime::exit::exit`: the question is
/// whether the shipped shape reaches the wire.
fn be_the_ioc() -> ! {
    let ready_port: u16 = std::env::var(READY_PORT)
        .expect(READY_PORT)
        .parse()
        .expect("READY_PORT is a port number");
    let script = std::env::var(SCRIPT).expect(SCRIPT);

    // Exactly what `#[epics_main]` expands to.
    let runtime = epics_base_rs::runtime::task::ioc_runtime_builder()
        .build()
        .expect("failed to build tokio runtime");
    let outcome = epics_base_rs::runtime::exit::run_main(runtime, async move {
        let handle = epics_base_rs::runtime::task::runtime_handle();
        let reactor = handle.clone();
        let app = epics_ca_rs::server::ioc_app::IocApplication::new();
        let app = mqtt_rs::ioc::register_mqtt_commands(app, handle);
        app.startup_script(&script)
            .run(move |_config| async move {
                // The broker has the CONNECT by the time this byte arrives.
                //
                // The runner is polled on a callback thread under the thread
                // backend, which has no tokio reactor: a `tokio::net` socket
                // built here panics there. The socket lives on the runtime.
                reactor
                    .spawn(async move {
                        use tokio::io::{AsyncReadExt, AsyncWriteExt};
                        let mut go = tokio::net::TcpStream::connect(("127.0.0.1", ready_port))
                            .await
                            .expect("connect to the release socket");
                        // The hello that tells this connection from a stray.
                        go.write_all(b"c").await.expect("say hello to the broker");
                        let mut b = [0u8; 1];
                        go.read_exact(&mut b)
                            .await
                            .expect("wait for the broker's release byte");
                    })
                    .await
                    .expect("the release wait ran to completion");
                Ok(())
            })
            .await
    });

    match outcome {
        Ok(()) => std::process::exit(0),
        Err(e) => {
            eprintln!("MQ4 child: the IOC failed to run: {e}");
            std::process::exit(2)
        }
    }
}
