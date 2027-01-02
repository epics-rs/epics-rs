//! A subscription's `nCliSquash` and `queueMax` stay zero after
//! `stats(true)` until the queue squashes or grows again, as pvxs resets them
//! in place (`clientmon.cpp:153-164`), and `nQueue` is the queue's depth
//! when read, which the reset leaves alone.
//!
//! The first update's callback is held while the server sends five more into
//! a two-deep queue, so the last three squash onto its tail. With a local
//! depth of four only the last does.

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
    use fact_budget::FACT_BUDGET;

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

    /// Answers INIT, and START with update 1; then sends the updates
    /// `pokes` names to each monitor started, each batch followed by a [`barrier`] whose answer it
    /// reports on `passed`. It closes the circuit once nobody pokes.
    pub(super) async fn serve(
        mut sock: tokio::net::TcpStream,
        mut pokes: mpsc::UnboundedReceiver<Vec<f64>>,
        passed: mpsc::UnboundedSender<()>,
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
        let mut ioids = Vec::new();
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            let got = tokio::select! {
                got = sock.read(&mut chunk) => got,
                values = pokes.recv() => {
                    let Some(values) = values else {
                        return;
                    };
                    assert!(!ioids.is_empty(), "poked before the monitor started");
                    let mut out = Vec::new();
                    for value in values {
                        out.extend(ioids.iter().flat_map(|ioid| update(*ioid, value)));
                    }
                    out.extend_from_slice(&barrier());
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
                    let op = u32_at(&payload, 4);
                    let subcmd = payload[8];
                    if subcmd & 0x08 != 0 {
                        let mut p = Vec::new();
                        p.put_u32(op, ORDER);
                        p.put_u8(0x08);
                        Status::ok().write_into(ORDER, &mut p);
                        epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                        Some(app_frame(Command::Monitor.code(), p))
                    } else if subcmd & 0x40 != 0 {
                        ioids.push(op);
                        Some(update(op, 1.0))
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

    pub(super) async fn next(delivered: &mut mpsc::UnboundedReceiver<()>) {
        tokio::time::timeout(FACT_BUDGET, delivered.recv())
            .await
            .expect("an update never reached the callback")
            .expect("the callback was dropped");
    }

    /// The reader has queued every update poked before the barrier.
    pub(super) async fn barrier_passed(passed: &mut mpsc::UnboundedReceiver<()>) {
        tokio::time::timeout(FACT_BUDGET, passed.recv())
            .await
            .expect("the client never answered the barrier")
            .expect("the scripted server stopped");
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn monitor_stats_reset_sticks() {
    use epics_base_rs::runtime::sync::mpsc;

    use epics_pva_rs::client_native::context::PvaClient;
    use epics_pva_rs::pv_request::PvRequestExpr;
    use fact_budget::FACT_BUDGET;
    use scripted::{barrier_passed, next, serve};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (poke, pokes) = mpsc::unbounded_channel();
    let (passed_tx, mut passed) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve(sock, pokes, passed_tx).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (delivered_tx, mut delivered) = mpsc::unbounded_channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let mut held = Some(held);
    let request = PvRequestExpr::parse("record[queueSize=2]")
        .expect("pvRequest")
        .to_pv_field();
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_raw_frames_handle_with_request(
            "MON:PV",
            request,
            move |_, _, _| {
                let _ = delivered_tx.send(());
                if let Some(held) = held.take() {
                    let _ = held.recv();
                }
            },
            |_| {},
        ),
    )
    .await
    .expect("monitor setup timed out")
    .expect("subscribe");
    next(&mut delivered).await;
    poke.send(vec![2.0, 3.0, 4.0, 5.0, 6.0])
        .expect("server running");
    barrier_passed(&mut passed).await;
    let s = handle.stats(true);
    assert_eq!(
        (s.n_cli_squash, s.max_queue, s.n_queue),
        (3, 2, 2),
        "three updates squash onto the tail of a two-deep queue"
    );
    let s = handle.stats(false);
    assert_eq!(
        (s.n_cli_squash, s.max_queue, s.n_queue),
        (0, 0, 2),
        "the reset leaves the two updates still queued"
    );
    drop(release);
    // Update 2, then 3 with 4, 5 and 6 squashed onto it.
    next(&mut delivered).await;
    next(&mut delivered).await;
    assert_eq!(handle.stats(false).n_queue, 0, "both were taken");

    poke.send(vec![7.0]).expect("server running");
    barrier_passed(&mut passed).await;
    next(&mut delivered).await;
    let s = handle.stats(false);
    assert_eq!(
        (s.n_cli_squash, s.max_queue),
        (0, 1),
        "after stats(true), one unsquashed update queued alone (pvxs resets \
         in place, clientmon.cpp:162)"
    );
    handle.stop_sync().await;
    drop(client);
}

/// The caller's local depth holds what the request's `queueSize` would merge,
/// on every circuit, and a disconnect is told after all of it.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_raw_monitor_waits_to_its_local_depth_on_every_circuit() {
    use epics_base_rs::runtime::sync::mpsc;

    use epics_pva_rs::client_native::context::PvaClient;
    use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
    use epics_pva_rs::pv_request::PvRequestExpr;
    use fact_budget::FACT_BUDGET;
    use scripted::{barrier_passed, serve};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (circuits, mut next_circuit) = mpsc::unbounded_channel();
    let (passed_tx, mut passed) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Some(pokes) = next_circuit.recv().await {
            let (sock, _) = listener.accept().await.expect("accept");
            serve(sock, pokes, passed_tx.clone()).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (told, mut tells) = mpsc::unbounded_channel();
    let told_conn = told.clone();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let request = PvRequestExpr::parse("record[queueSize=2]")
        .expect("pvRequest")
        .to_pv_field();
    let (mut poke, pokes) = mpsc::unbounded_channel();
    circuits.send(pokes).expect("server running");
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_raw_frames_handle_with_local_depth(
            "MON:PV",
            request,
            4,
            move |_, body, _| {
                // Behind the length and the one byte of `changed`.
                let value = f64::from_le_bytes(body[2..10].try_into().expect("a double"));
                let _ = told.send(value.to_string());
                if value == 1.0 {
                    let _ = held.recv();
                }
            },
            move |event| {
                let _ = told_conn.send(match event {
                    MonitorConnEvent::Connected { .. } => "connected".into(),
                    MonitorConnEvent::Initialized { .. } => "initialized".into(),
                    MonitorConnEvent::Disconnected => "disconnected".into(),
                    other => format!("{other:?}"),
                });
            },
        ),
    )
    .await
    .expect("monitor setup timed out")
    .expect("subscribe");
    let mut expect = async |wanted: &[&str]| {
        for wanted in wanted {
            let told = tokio::time::timeout(FACT_BUDGET, tells.recv()).await;
            assert_eq!(told.expect("told in time").as_deref(), Some(*wanted));
        }
    };

    for _circuit in 1..=2 {
        expect(&["connected", "initialized", "1"]).await;
        handle.stats(true);
        poke.send(vec![2.0, 3.0, 4.0, 5.0, 6.0])
            .expect("server running");
        barrier_passed(&mut passed).await;
        let s = handle.stats(false);
        assert_eq!((s.n_cli_squash, s.max_queue, s.n_queue), (1, 4, 4));
        assert_eq!(s.limit_queue, 2, "what the server was asked for");
        let (next, pokes) = mpsc::unbounded_channel();
        circuits.send(pokes).expect("server running");
        drop(std::mem::replace(&mut poke, next));
        release.send(()).expect("the callback waits");
        expect(&["2", "3", "4", "6", "disconnected"]).await;
    }
    handle.stop_sync().await;
    drop(client);
}

/// A client's monitors have 1,024 updates past their `queueSize` waiting in
/// all, each time its callback thread falls behind.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_raw_monitors_of_a_client_wait_1024_longer_together() {
    use epics_base_rs::runtime::sync::mpsc;

    use epics_pva_rs::client_native::context::PvaClient;
    use epics_pva_rs::pv_request::PvRequestExpr;
    use fact_budget::FACT_BUDGET;
    use scripted::{barrier_passed, serve};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (poke, pokes) = mpsc::unbounded_channel();
    let (passed_tx, mut passed) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve(sock, pokes, passed_tx).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (told, mut tells) = mpsc::unbounded_channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let mut held = Some(held);
    let mut handles = Vec::new();
    for monitor in 0..2 {
        let (told, held) = (told.clone(), held.take());
        let subscribed = client.pvmonitor_raw_frames_handle_with_local_depth(
            "MON:PV",
            PvRequestExpr::parse("record[queueSize=2]")
                .expect("pvRequest")
                .to_pv_field(),
            1000,
            move |_, body, _| {
                // Behind the length and the one byte of `changed`.
                let value = f64::from_le_bytes(body[2..10].try_into().expect("a double"));
                let _ = told.send((monitor, value));
                if let (Some(held), 0.0) = (&held, value) {
                    let _ = held.recv();
                }
            },
            |_| {},
        );
        let handle = tokio::time::timeout(FACT_BUDGET, subscribed).await;
        handles.push(handle.expect("setup in time").expect("subscribe"));
    }
    let mut reached = async |mut wanted: Vec<(i32, f64)>| {
        while !wanted.is_empty() {
            let told = tokio::time::timeout(FACT_BUDGET, tells.recv()).await;
            let told = told.expect("told in time").expect("callbacks alive");
            wanted.retain(|w| *w != told);
        }
    };

    reached(vec![(0, 1.0), (1, 1.0)]).await;
    for _ in 0..2 {
        poke.send(vec![0.0]).expect("server running");
        barrier_passed(&mut passed).await;
        reached(vec![(0, 0.0)]).await;
        poke.send((1..=800).map(f64::from).collect())
            .expect("server running");
        barrier_passed(&mut passed).await;
        let waiting: Vec<_> = handles.iter().map(|h| h.stats(false).n_queue).collect();
        assert_eq!(waiting.iter().sum::<u32>(), 2 * 2 + 1024, "{waiting:?}");
        release.send(()).expect("the callback waits");
        reached(vec![(0, 800.0), (1, 800.0)]).await;
    }
    for handle in handles {
        handle.stop_sync().await;
    }
    drop(client);
}
