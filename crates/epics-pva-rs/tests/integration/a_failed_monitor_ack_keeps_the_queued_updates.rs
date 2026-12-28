//! A pipelined monitor whose ACK cannot be sent still delivers what it read.
//!
//! pvxs keeps every update it queued when the channel or circuit ends, and
//! delivers it before the end it read after them (`clientmon.cpp:409-421`,
//! `:743-747`). The scripted server sends four updates, FINISH and
//! DESTROY_CHANNEL while the first update's callback is held, so the ACK the
//! second update earns finds the channel gone.

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
mod scripted {
    use epics_base_rs::runtime::sync::mpsc;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    use epics_pva_rs::proto::{
        BitSet, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
        encode_string_into,
    };
    use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};

    const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
    const SID: u32 = 42;
    /// The SID of [`barrier`]'s channel, which no client channel waits for.
    const BARRIER_SID: u32 = 0xB0;

    fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
        let mut out = Vec::new();
        PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
        out.extend_from_slice(&payload);
        out
    }

    fn u32_at(p: &[u8], at: usize) -> u32 {
        u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
    }

    fn pv_type() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        }
    }

    fn update(ioid: u32, value: f64) -> Vec<u8> {
        let mut p = Vec::new();
        p.put_u32(ioid, ORDER);
        p.put_u8(0x00);
        let mut changed = BitSet::new();
        changed.set(1);
        p.extend_from_slice(&changed.encode(ORDER));
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(value)));
        epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
            &PvField::Structure(s),
            &pv_type(),
            &changed,
            0,
            ORDER,
            &mut p,
        )
        .unwrap();
        p.extend_from_slice(&BitSet::new().encode(ORDER));
        app_frame(Command::Monitor.code(), p)
    }

    /// A CREATE_CHANNEL reply for a CID no channel waits for, which the
    /// client's reader answers with DESTROY_CHANNEL (pvxs
    /// `clientconn.cpp:341-362`) only after handling what came before it.
    fn barrier() -> Vec<u8> {
        let mut p = Vec::new();
        p.put_u32(u32::MAX - 1, ORDER);
        p.put_u32(BARRIER_SID, ORDER);
        Status::ok().write_into(ORDER, &mut p);
        app_frame(Command::CreateChannel.code(), p)
    }

    /// Answers INIT, and START with four updates, FINISH, DESTROY_CHANNEL
    /// and a [`barrier`], reporting the barrier's answer on `passed`.
    pub(super) async fn serve(mut sock: tokio::net::TcpStream, passed: mpsc::UnboundedSender<()>) {
        let mut hello = Vec::new();
        PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0)
            .write_into(&mut hello);
        let mut p = Vec::new();
        p.put_u32(0x10000, ORDER);
        p.put_u16(32_767, ORDER);
        encode_size_into(1, ORDER, &mut p);
        encode_string_into("anonymous", ORDER, &mut p);
        hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
        if sock.write_all(&hello).await.is_err() {
            return;
        }
        let mut created = false;
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            let Ok(got) = sock.read(&mut chunk).await else {
                return;
            };
            if got == 0 {
                return;
            }
            buf.extend_from_slice(&chunk[..got]);
            while buf.len() >= 8 {
                if buf[2] & 0x01 != 0 {
                    buf.drain(..8);
                    continue;
                }
                let len = u32_at(&buf, 4) as usize;
                if buf.len() < 8 + len {
                    break;
                }
                let cmd = buf[3];
                let payload = buf[8..8 + len].to_vec();
                buf.drain(..8 + len);
                let reply = if cmd == Command::ConnectionValidation.code() {
                    Some(app_frame(Command::ConnectionValidated.code(), vec![0xFF]))
                } else if cmd == Command::CreateChannel.code() && !created {
                    // A re-create after the destroy goes unanswered.
                    created = true;
                    let mut p = Vec::new();
                    p.put_u32(u32_at(&payload, 2), ORDER);
                    p.put_u32(SID, ORDER);
                    Status::ok().write_into(ORDER, &mut p);
                    Some(app_frame(Command::CreateChannel.code(), p))
                } else if cmd == Command::Monitor.code() {
                    let ioid = u32_at(&payload, 4);
                    let subcmd = payload[8];
                    if subcmd & 0x08 != 0 {
                        let mut p = Vec::new();
                        p.put_u32(ioid, ORDER);
                        p.put_u8(0x08);
                        Status::ok().write_into(ORDER, &mut p);
                        epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                        Some(app_frame(Command::Monitor.code(), p))
                    } else if subcmd & 0x40 != 0 {
                        let mut out: Vec<u8> =
                            (1..=4).flat_map(|v| update(ioid, v as f64)).collect();
                        let mut p = Vec::new();
                        p.put_u32(ioid, ORDER);
                        p.put_u8(0x10);
                        Status::ok().write_into(ORDER, &mut p);
                        out.extend_from_slice(&app_frame(Command::Monitor.code(), p));
                        let mut p = Vec::new();
                        p.put_u32(SID, ORDER);
                        p.put_u32(1, ORDER);
                        out.extend_from_slice(&app_frame(Command::DestroyChannel.code(), p));
                        out.extend_from_slice(&barrier());
                        Some(out)
                    } else {
                        None
                    }
                } else if cmd == Command::DestroyChannel.code()
                    && u32_at(&payload, 0) == BARRIER_SID
                {
                    let _ = passed.send(());
                    None
                } else {
                    None
                };
                if let Some(out) = reply
                    && sock.write_all(&out).await.is_err()
                {
                    return;
                }
            }
        }
    }

    #[derive(Debug, PartialEq)]
    pub(super) enum Seen {
        Value(f64),
        Disconnected,
        Finished,
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_failed_monitor_ack_keeps_the_queued_updates() {
    use epics_base_rs::runtime::sync::mpsc;

    use epics_pva_rs::client_native::context::PvaClient;
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pv_request::PvRequestExpr;
    use epics_pva_rs::pvdata::{PvField, ScalarValue};
    use fact_budget::FACT_BUDGET;
    use scripted::{Seen, serve};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (passed_tx, mut passed) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve(sock, passed_tx).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let mut held = Some(held);
    let request = PvRequestExpr::parse("record[pipeline=true,queueSize=4]").expect("pvRequest");
    let monitor = client.pvmonitor_events(
        "MON:PV",
        Some(&request),
        MonitorEventMask::default(),
        move |ev| {
            let _ = seen_tx.send(match ev {
                MonitorEvent::Data { value, .. } => match value {
                    PvField::Structure(s) => match s.get_field("value") {
                        Some(PvField::Scalar(ScalarValue::Double(v))) => Seen::Value(*v),
                        other => panic!("update without a double value: {other:?}"),
                    },
                    other => panic!("update is not a structure: {other:?}"),
                },
                MonitorEvent::Disconnected => Seen::Disconnected,
                MonitorEvent::Finished => Seen::Finished,
                MonitorEvent::Connected { .. } => return,
            });
            // The first update's callback waits until the reader has
            // handled DESTROY_CHANNEL.
            if let Some(held) = held.take() {
                let _ = held.recv();
            }
        },
    );
    // The drain runs on its own task once the future has started it; the
    // future is kept, since dropping it ends the subscription.
    let mut monitor = Box::pin(monitor);
    tokio::select! {
        got = tokio::time::timeout(FACT_BUDGET, passed.recv()) => {
            got.expect("the client never answered the barrier after DESTROY_CHANNEL")
                .expect("the scripted server stopped");
        }
        end = &mut monitor => panic!("the monitor ended before its updates were read: {end:?}"),
    }
    drop(release);
    let mut events = Vec::new();
    while let Ok(Some(ev)) = tokio::time::timeout(FACT_BUDGET, seen.recv()).await {
        let end = matches!(ev, Seen::Disconnected | Seen::Finished);
        events.push(ev);
        if end {
            break;
        }
    }
    assert_eq!(
        events,
        [
            Seen::Value(1.0),
            Seen::Value(2.0),
            Seen::Value(3.0),
            Seen::Value(4.0),
            Seen::Finished
        ],
        "the updates read before the channel ended, then its FINISH (pvxs \
         clientmon.cpp:743-747)"
    );
    drop(monitor);
    drop(client);
}
