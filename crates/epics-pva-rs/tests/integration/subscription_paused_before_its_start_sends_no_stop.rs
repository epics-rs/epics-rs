//! A subscription paused before its cycle's START leaves the op Idle until
//! it resumes. pvxs sends STOP only from Running (`clientmon.cpp:133`), and a
//! pvxs server hands any STOP to its source's `onStart(false)`
//! (`servermon.cpp:671-684`), so a STOP to an Idle op unbalances a source
//! that counts its starts.
//!
//! The scripted server holds the INIT reply until the test has paused, and
//! records the START and STOP the client sends.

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

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(super) enum Seen {
        Init { ioid: u32 },
        Start,
        Stop,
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

    fn pv_type() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        }
    }

    pub(super) fn init_reply(ioid: u32) -> Vec<u8> {
        let mut p = Vec::new();
        p.put_u32(ioid, ORDER);
        p.put_u8(0x08);
        Status::ok().write_into(ORDER, &mut p);
        epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
        app_frame(Command::Monitor.code(), p)
    }

    pub(super) fn update(ioid: u32, value: f64) -> Vec<u8> {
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

    /// Answers validation and CREATE_CHANNEL, records MONITOR INIT, START and
    /// STOP without answering them, and writes what `pokes` hands it.
    pub(super) async fn serve(
        mut sock: tokio::net::TcpStream,
        mut pokes: mpsc::UnboundedReceiver<Vec<u8>>,
        seen: mpsc::UnboundedSender<Seen>,
    ) {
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
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            let got = tokio::select! {
                got = sock.read(&mut chunk) => got,
                Some(out) = pokes.recv() => {
                    if sock.write_all(&out).await.is_err() {
                        return;
                    }
                    continue;
                }
            };
            let Ok(got) = got else {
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
                } else if cmd == Command::CreateChannel.code() {
                    let mut p = Vec::new();
                    p.put_u32(u32_at(&payload, 2), ORDER);
                    p.put_u32(SID, ORDER);
                    Status::ok().write_into(ORDER, &mut p);
                    Some(app_frame(Command::CreateChannel.code(), p))
                } else if cmd == Command::Monitor.code() {
                    let ioid = u32_at(&payload, 4);
                    let _ = seen.send(match payload[8] {
                        s if s & 0x08 != 0 => Seen::Init { ioid },
                        s if s & 0x40 != 0 => Seen::Start,
                        _ => Seen::Stop,
                    });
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
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_paused_before_its_start_sends_no_stop() {
    use epics_base_rs::runtime::sync::mpsc;

    use epics_pva_rs::client_native::context::PvaClient;
    use fact_budget::FACT_BUDGET;
    use scripted::{Seen, init_reply, serve, update};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (poke, pokes) = mpsc::unbounded_channel();
    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve(sock, pokes, seen_tx).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (data_tx, mut data) = mpsc::unbounded_channel();
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_handle(
            "MON:PV",
            move |_, _| {
                let _ = data_tx.send(());
            },
            |_| {},
        ),
    )
    .await
    .expect("monitor setup timed out")
    .expect("subscribe");
    handle.pause().await;
    let ioid = match tokio::time::timeout(FACT_BUDGET, seen.recv()).await {
        Ok(Some(Seen::Init { ioid })) => ioid,
        other => panic!("the server saw no MONITOR INIT first: {other:?}"),
    };
    // The update reaches the callback only after the cycle's START step.
    poke.send([init_reply(ioid), update(ioid, 2.5)].concat())
        .expect("server running");
    tokio::time::timeout(FACT_BUDGET, data.recv())
        .await
        .expect("the update never reached the callback")
        .expect("the callback was dropped");
    handle.resume().await;
    let mut frames = Vec::new();
    while let Ok(Some(f)) = tokio::time::timeout(FACT_BUDGET, seen.recv()).await {
        frames.push(f);
        if f == Seen::Start {
            break;
        }
    }
    assert_eq!(
        frames,
        [Seen::Start],
        "the paused op was stopped before its resume started it"
    );
    handle.stop_sync().await;
    drop(client);
}
