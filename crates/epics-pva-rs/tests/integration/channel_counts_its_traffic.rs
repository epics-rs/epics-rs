//! A channel's report counts its CREATE_CHANNEL, keeps its counts across a
//! reconnect, and counts no reply that faulted the circuit.
//!
//! pvxs adds the CREATE_CHANNEL request and reply to the channel's
//! `statTx` / `statRx` (`clientconn.cpp:113`, `:366`), and those counters
//! are `Channel` members (`clientimpl.h:213`), so a new circuit keeps them.
//! An op reply adds to `statRx` only once it decodes and fits the op's
//! state (`clientget.cpp:496`, `clientintrospect.cpp:151`,
//! `clientmon.cpp:608`); one that does not resets the circuit first.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - all run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use epics_pva_rs::client_native::ops_v2::MonitorEventMask;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::oneshot;

use epics_pva_rs::client_native::context::{ChanReport, PvaClient};
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "CC:A";

/// What crossed the wire for the channel, frames' headers included: the
/// requests the server answered (`tx`), the replies it sent that decode
/// (`rx`) and those that do not (`bad`). `creates` counts the
/// CREATE_CHANNELs, `closed` the circuits the client closed; `other` names
/// any command the server left unanswered.
#[derive(Debug, Default, Clone)]
struct Wire {
    tx: u64,
    rx: u64,
    bad: u64,
    creates: u32,
    closed: u32,
    other: Vec<u8>,
}

/// The reply the first circuit sends truncated, so that it does not decode.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Poison {
    GetData,
    GetField,
    MonitorData,
}

fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
}

/// `changed` marking `value`, then `value` unless the frame is poisoned.
fn put_value(p: &mut Vec<u8>, poisoned: bool) {
    p.put_u8(0x01); // bitset: one byte follows
    p.put_u8(0x02); // bit 1 = `value`
    if !poisoned {
        p.extend_from_slice(&1.0f64.to_le_bytes());
    }
}

/// The reply to one request, and whether it is poisoned; `None` leaves the
/// request unanswered. Only the first circuit (`first`) answers MONITOR.
fn reply(cmd: u8, payload: &[u8], first: bool, poison: Option<Poison>) -> Option<(Vec<u8>, bool)> {
    let poisoned = |p| first && poison == Some(p);
    if cmd == Command::CreateChannel.code() {
        let mut p = Vec::new();
        p.put_u32(u32_at(payload, 2), ORDER);
        p.put_u32(42, ORDER);
        Status::ok().write_into(ORDER, &mut p);
        Some((app_frame(cmd, p), false))
    } else if cmd == Command::Get.code() {
        let (ioid, subcmd) = (u32_at(payload, 4), payload[8]);
        let mut p = Vec::new();
        p.put_u32(ioid, ORDER);
        p.put_u8(subcmd);
        Status::ok().write_into(ORDER, &mut p);
        if subcmd & 0x08 != 0 {
            epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
            Some((app_frame(cmd, p), false))
        } else {
            let bad = poisoned(Poison::GetData);
            put_value(&mut p, bad);
            Some((app_frame(cmd, p), bad))
        }
    } else if cmd == Command::GetField.code() {
        let mut p = Vec::new();
        p.put_u32(u32_at(payload, 4), ORDER);
        Status::ok().write_into(ORDER, &mut p);
        let bad = poisoned(Poison::GetField);
        if bad {
            p.put_u8(0x80); // a structure type code with no body
        } else {
            epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
        }
        Some((app_frame(cmd, p), bad))
    } else if cmd == Command::Monitor.code() && first {
        let (ioid, subcmd) = (u32_at(payload, 4), payload[8]);
        let mut p = Vec::new();
        p.put_u32(ioid, ORDER);
        if subcmd & 0x08 != 0 {
            p.put_u8(0x08);
            Status::ok().write_into(ORDER, &mut p);
            epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
            Some((app_frame(cmd, p), false))
        } else if subcmd & 0x44 == 0x44 {
            p.put_u8(0x00); // DATA
            let bad = poisoned(Poison::MonitorData);
            put_value(&mut p, bad);
            if !bad {
                p.put_u8(0x00); // empty overrun bitset
            }
            Some((app_frame(cmd, p), bad))
        } else {
            None
        }
    } else {
        None
    }
}

/// Serves one circuit until the client closes it or `kill` fires.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    wire: Arc<Mutex<Wire>>,
    mut kill: Option<oneshot::Receiver<()>>,
    first: bool,
    poison: Option<Poison>,
) {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
    if sock.write_all(&hello).await.is_err() {
        return;
    }

    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let n = tokio::select! {
            r = sock.read(&mut chunk) => match r {
                Ok(0) | Err(_) => {
                    wire.lock().unwrap().closed += 1;
                    return;
                }
                Ok(n) => n,
            },
            _ = async {
                match kill.as_mut() {
                    Some(k) => {
                        let _ = k.await;
                    }
                    None => std::future::pending().await,
                }
            } => return,
        };
        buf.extend_from_slice(&chunk[..n]);
        while buf.len() >= 8 {
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let (control, cmd) = (buf[2] & 0x01 != 0, buf[3]);
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);
            if control {
                continue;
            }

            let out = if cmd == Command::ConnectionValidation.code() {
                app_frame(Command::ConnectionValidated.code(), vec![0xFF])
            } else {
                let Some((out, bad)) = reply(cmd, &payload, first, poison) else {
                    wire.lock().unwrap().other.push(cmd);
                    continue;
                };
                let mut w = wire.lock().unwrap();
                w.creates += u32::from(cmd == Command::CreateChannel.code());
                w.tx += (8 + len) as u64;
                if bad {
                    w.bad += out.len() as u64;
                } else {
                    w.rx += out.len() as u64;
                }
                out
            };
            if sock.write_all(&out).await.is_err() {
                return;
            }
        }
    }
}

/// A scripted server whose first circuit drops when the returned sender
/// fires and sends `poison` malformed, and a client pointed at it.
async fn setup(poison: Option<Poison>) -> (PvaClient, Arc<Mutex<Wire>>, oneshot::Sender<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let wire = Arc::new(Mutex::new(Wire::default()));
    let (kill_tx, kill_rx) = oneshot::channel();
    let server_wire = wire.clone();
    tokio::spawn(async move {
        let mut kill = Some(kill_rx);
        while let Ok((sock, _)) = listener.accept().await {
            let first = kill.is_some();
            tokio::spawn(serve_conn(
                sock,
                server_wire.clone(),
                kill.take(),
                first,
                poison,
            ));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, wire, kill_tx)
}

async fn pvget(client: &PvaClient) {
    tokio::time::timeout(FACT_BUDGET, client.pvget(PV))
        .await
        .expect("pvget timed out")
        .unwrap_or_else(|e| panic!("{PV}: {e:?}"));
}

/// The channel's report entries, over every connection the report lists.
fn chan_reports(client: &PvaClient) -> Vec<ChanReport> {
    client
        .report_zeroed(false)
        .connections
        .into_iter()
        .flat_map(|c| c.channels)
        .filter(|c| c.name == PV)
        .collect()
}

fn one_report(client: &PvaClient, why: &str) -> ChanReport {
    let mut got = chan_reports(client);
    assert_eq!(got.len(), 1, "{why}: one report entry for {PV}: {got:?}");
    got.remove(0)
}

fn assert_counts(client: &PvaClient, wire: &Arc<Mutex<Wire>>, why: &str) {
    let w = wire.lock().unwrap().clone();
    let got = one_report(client, why);
    assert_eq!(
        (got.bytes_tx, got.bytes_rx),
        (w.tx, w.rx),
        "{why}: the channel's (tx, rx) should be every CREATE_CHANNEL and \
         GET the server got for it and every reply it sent. Wire: {w:?}"
    );
}

/// Asserts the channel's rx is every reply that decoded and none that
/// faulted the circuit.
fn assert_rx_skips_the_bad_reply(client: &PvaClient, wire: &Arc<Mutex<Wire>>, why: &str) {
    let w = wire.lock().unwrap().clone();
    assert!(
        w.bad > 0,
        "{why}: the server never sent the bad reply: {w:?}"
    );
    let got = one_report(client, why);
    assert_eq!(
        got.bytes_rx, w.rx,
        "{why}: rx should hold the replies that decoded and not the {} bytes \
         of the one that faulted the circuit. Wire: {w:?}",
        w.bad
    );
}

async fn wait_circuit_down(client: &PvaClient) {
    tokio::time::timeout(FACT_BUDGET, async {
        while client
            .report_zeroed(false)
            .connections
            .iter()
            .any(|c| c.alive)
        {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the client never saw the first circuit drop");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_channel_counts_its_create_channel_request_and_reply() {
    let (client, wire, _kill) = setup(None).await;
    pvget(&client).await;
    assert_counts(
        &client,
        &wire,
        "pvxs counts CREATE_CHANNEL against the channel (clientconn.cpp:113, :366)",
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_channel_keeps_its_counts_across_a_reconnect() {
    let (client, wire, kill) = setup(None).await;
    pvget(&client).await;
    kill.send(()).expect("first circuit already gone");
    wait_circuit_down(&client).await;
    pvget(&client).await;
    assert_eq!(wire.lock().unwrap().creates, 2, "the second GET reconnects");
    assert_counts(
        &client,
        &wire,
        "pvxs keeps statTx/statRx on the Channel across circuits (clientimpl.h:213)",
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_reply_that_faults_the_circuit_is_not_counted() {
    let (client, wire, _kill) = setup(Some(Poison::GetData)).await;
    // The bad reply resets the circuit and the GET runs again on a new one.
    pvget(&client).await;
    assert_rx_skips_the_bad_reply(
        &client,
        &wire,
        "pvxs counts a GET reply at clientget.cpp:496",
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_field_reply_that_faults_the_circuit_is_not_counted() {
    let (client, wire, _kill) = setup(Some(Poison::GetField)).await;
    // Whether the op fails or runs again on a new circuit is not this
    // test's concern; the GET then brings the channel back up.
    let _ = tokio::time::timeout(FACT_BUDGET, client.pvinfo(PV))
        .await
        .expect("pvinfo timed out");
    pvget(&client).await;
    assert_rx_skips_the_bad_reply(
        &client,
        &wire,
        "pvxs counts a GET_FIELD reply at clientintrospect.cpp:151",
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_frame_that_faults_the_circuit_is_not_counted() {
    let (client, wire, _kill) = setup(Some(Poison::MonitorData)).await;
    let sub = {
        let client = client.clone();
        tokio::spawn(async move {
            client
                .pvmonitor_events(PV, None, MonitorEventMask::default(), |_| {})
                .await
        })
    };
    // The bad DATA frame resets the circuit. The GET starts only once the
    // client has closed it, so no reply the client dropped with it counts
    // as sent; the second circuit leaves any new MONITOR unanswered.
    tokio::time::timeout(FACT_BUDGET, async {
        while wire.lock().unwrap().closed == 0 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the client never closed the circuit the bad frame came on");
    pvget(&client).await;
    assert_rx_skips_the_bad_reply(
        &client,
        &wire,
        "pvxs counts a MONITOR frame at clientmon.cpp:608",
    );
    sub.abort();
}
