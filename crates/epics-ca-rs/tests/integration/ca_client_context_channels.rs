//! The CA client a record opens its own channels on (sscan's recDynLink):
//! `ca_create_channel` on a context `dbServiceIOInit` gave `dbContext`
//! (`dbContext.cpp:59-66`), so a name the IOC serves is an in-process
//! channel and any other goes to the network context.
#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::{
    ClientChannel, ClientSubscription, Connect, Connection, PvDatabase,
};
use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_CTRL_DOUBLE, DBR_STRING, DBR_TIME_DOUBLE, DbFieldType, EpicsValue};
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CaHeader};
use epics_ca_rs::server::CaServer;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream, UdpSocket};

/// Run `db_text` through iocInit with the `ca` link set installed, then hand
/// the database to `body`. Only in
/// a process of its own: the iocInit is the process's one, and the
/// `iocShutdown` the run ends in stops the callback bands every other test of
/// the process uses.
async fn with_ioc<F, Fut>(db_text: &str, body: F)
where
    F: FnOnce(Arc<PvDatabase>) -> Fut + Send + 'static,
    Fut: std::future::Future<Output = ()> + Send + 'static,
{
    let dir = tempfile::tempdir().expect("temp dir");
    let db_path = dir.path().join("client.db");
    std::fs::write(&db_path, db_text).expect("write db");
    let stcmd_path = dir.path().join("st.cmd");
    // Without the `iocInit` the script is a custom `main`'s and the body
    // never runs.
    std::fs::write(
        &stcmd_path,
        format!("dbLoadRecords(\"{}\")\niocInit\n", db_path.display()),
    )
    .expect("write st.cmd");
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let outcome = IocApplication::new()
        .startup_script(stcmd_path.to_str().unwrap())
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        .run_outcome(move |config| async move {
            body(config.db.clone()).await;
            Ok(())
        })
        .await
        .expect("IOC run");
    assert_eq!(outcome, RunOutcome::Served);
}

async fn within<T>(what: &str, fut: impl std::future::Future<Output = T>) -> T {
    tokio::time::timeout(fact_budget::FACT_BUDGET, fut)
        .await
        .unwrap_or_else(|_| panic!("{what}"))
}

/// A `DBR_TIME_DOUBLE` subscription of `ch` and the values it delivers.
async fn subscribe(
    ch: &dyn ClientChannel,
) -> (
    ClientSubscription,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<Snapshot>,
) {
    let (tx, rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let callback = Box::new(move |event: CaResult<Snapshot>| {
        if let Ok(s) = event {
            let _ = tx.send(s);
        }
    });
    let sub = ch
        .subscribe(DBR_TIME_DOUBLE, 1, 5, callback)
        .await
        .expect("monitor");
    (sub, rx)
}

/// A served name connects at once, and a put callback completes only when
/// the target's processing does — here after the calcout's ODLY.
#[epics_macros_rs::epics_test]
async fn a_served_name_is_an_in_process_channel() {
    if own_process::rerun_on_loopback() {
        return;
    }
    with_ioc(
        "record(ao, \"CC:AO\") { field(VAL, \"2\") field(DRVH, \"9\") field(PREC, \"3\") }\n\
         record(calcout, \"CC:CO\") { field(CALC, \"A\") field(ODLY, \"0.4\") }\n",
        |db| async move {
            let ctx = db.ca_client();
            let ao = ctx.create_channel("CC:AO").await.expect("served name");
            assert!(ao.connected().await.is_some());
            assert_eq!(ao.element_count(), Some(1));

            let ctrl = ao.get(DBR_CTRL_DOUBLE, 1).await.expect("ctrl get");
            assert_eq!(ctrl.value.to_f64(), Some(2.0));

            let (_sub, mut monitor) = subscribe(&*ao).await;
            let first = within("no first event", monitor.recv()).await.unwrap();
            assert_eq!(
                first.value.to_f64(),
                Some(2.0),
                "the first event is the value"
            );

            assert!(
                ao.put(EpicsValue::Double(4.0), false)
                    .await
                    .unwrap()
                    .is_none()
            );
            let next = within("the put was not seen", monitor.recv())
                .await
                .unwrap();
            assert_eq!(next.value.to_f64(), Some(4.0));

            let co = ctx.create_channel("CC:CO.A").await.expect("served name");
            let started = Instant::now();
            let done = co
                .put(EpicsValue::Double(1.0), true)
                .await
                .expect("put callback issued")
                .expect("a put callback has a completion");
            within("the put callback never completed", done)
                .await
                .expect("completed");
            assert!(
                started.elapsed() >= Duration::from_millis(350),
                "completed after {:?}, ahead of the ODLY",
                started.elapsed()
            );
        },
    )
    .await;
}

/// A name the IOC does not serve goes to the network context: it connects
/// when its server answers and reports the disconnect when it goes away.
#[epics_macros_rs::epics_test]
async fn an_unserved_name_goes_to_the_network_context() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    // The server runs on a runtime of its own, so dropping that runtime
    // closes its circuits: the disconnect the channel must report.
    let (ready_tx, ready_rx) = std::sync::mpsc::channel();
    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel::<()>();
    let serving = std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .expect("server runtime");
        rt.block_on(async move {
            let server = CaServer::builder()
                .port(port)
                .tcp_port(0)
                .record("CCNET:AI", AiRecord::new(3.0))
                .build()
                .await
                .expect("CA server");
            ready_tx.send(()).unwrap();
            tokio::spawn(async move { server.run().await });
            let _ = stop_rx.await;
        });
        rt.shutdown_timeout(Duration::from_secs(1));
    });
    ready_rx.recv().expect("the server is up");
    with_ioc("record(ao, \"CC:LOCAL\") {}\n", move |db| async move {
        let ai = db
            .ca_client()
            .create_channel("CCNET:AI")
            .await
            .expect("a network half is registered");
        let (changes, mut changed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handler = ai
            .subscribe_connection(Box::new(move |c| {
                let _ = changes.send(c);
            }))
            .expect("a connection handler");
        assert_eq!(
            within("never connected", changed.recv()).await,
            Some(Connection::Connected(Connect {
                native_type: DbFieldType::Double,
                element_count: 1,
                access: (true, true),
            }))
        );
        let ctrl = ai.get(DBR_CTRL_DOUBLE, 1).await.expect("ctrl get");
        assert_eq!(ctrl.value.to_f64(), Some(3.0));
        let (_sub, mut monitor) = subscribe(&*ai).await;
        let first = within("no first event", monitor.recv()).await.unwrap();
        assert_eq!(first.value.to_f64(), Some(3.0));

        let done = ai
            .put(EpicsValue::Double(6.0), true)
            .await
            .expect("issued")
            .expect("a completion");
        within("never completed", done).await.expect("completed");
        let next = within("the put was not seen", monitor.recv())
            .await
            .unwrap();
        assert_eq!(next.value.to_f64(), Some(6.0));

        stop_tx.send(()).unwrap();
        assert_eq!(
            within("the disconnect was not reported", changed.recv()).await,
            Some(Connection::Disconnected)
        );
    })
    .await;
    serving.join().unwrap();
}

/// A network subscription asks for its DBR type on the wire, as
/// `ca_create_subscription(DBR_STRING, ...)` does, so a `DBR_STRING`
/// monitor of an enum delivers the server's state string.
#[epics_macros_rs::epics_test]
async fn a_network_string_monitor_of_an_enum_delivers_its_state_string() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            "record(bi, \"CCNET:BI\") { field(ZNAM, \"Open\") field(ONAM, \"Closed\") field(VAL, \"1\") }\n",
            &std::collections::HashMap::new(),
        )
        .expect("db")
        .build()
        .await
        .expect("CA server");
    let serving = tokio::spawn(async move { server.run().await });
    with_ioc("record(ao, \"CC:LOCAL\") {}\n", move |db| async move {
        let bi = db
            .ca_client()
            .create_channel("CCNET:BI")
            .await
            .expect("a network half is registered");
        assert!(within("never connected", bi.connected()).await.is_some());
        let (tx, mut monitor) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let callback = Box::new(move |event: CaResult<Snapshot>| {
            if let Ok(s) = event {
                let _ = tx.send(s.value);
            }
        });
        let _sub = bi
            .subscribe(DBR_STRING, 1, 5, callback)
            .await
            .expect("monitor");
        assert_eq!(
            within("no first event", monitor.recv()).await,
            Some(EpicsValue::String("Closed".into()))
        );
    })
    .await;
    serving.abort();
}

/// A program's put goes out under the type of its own value, as
/// `ca_array_put(typeToCA(type), ...)` sends one: the server converts it, so
/// it does what the same put sent by hand under that type does.
#[epics_macros_rs::epics_test]
async fn a_network_put_does_what_its_own_type_does_at_the_server() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"
            record(bo, "CCNET:bo") { field(ZNAM, "Open") field(ONAM, "Closed") }
            record(mbbo, "CCNET:mbbo") { field(ZRST, "zero") field(ONST, "one") field(TWST, "two") }
            record(ai, "CCNET:ai") {}
            record(longin, "CCNET:longin") {}
            record(stringin, "CCNET:stringin") {}
            record(int64in, "CCNET:int64in") {}
            record(waveform, "CCNET:doublewf") { field(FTVL, "DOUBLE") field(NELM, "4") }
            record(waveform, "CCNET:charwf") { field(FTVL, "CHAR") field(NELM, "8") }
            record(waveform, "CCNET:stringwf") { field(FTVL, "STRING") field(NELM, "4") }
            "#,
            &std::collections::HashMap::new(),
        )
        .expect("db")
        .build()
        .await
        .expect("CA server");
    let served = server.database().clone();
    let serving = tokio::spawn(async move { server.run().await });

    let text = |s: &str| EpicsValue::String(s.into());
    let texts = |s: &[&str]| {
        EpicsValue::StringArray(s.iter().map(|s| (*s).into()).collect::<Vec<_>>().into())
    };
    let doubles = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
    let chars = |v: &[u8]| EpicsValue::CharArray(v.to_vec().into());
    // The value each record starts a put with, the put, and what it leaves
    // in the record: `None` where the server refuses it.
    let puts = vec![
        (
            "bo",
            EpicsValue::Enum(0),
            text("Closed"),
            Some(EpicsValue::Enum(1)),
        ),
        ("bo", EpicsValue::Enum(1), text("junk"), None),
        (
            "bo",
            EpicsValue::Enum(0),
            EpicsValue::Double(1.0),
            Some(EpicsValue::Enum(1)),
        ),
        (
            "bo",
            EpicsValue::Enum(0),
            EpicsValue::Long(1),
            Some(EpicsValue::Enum(1)),
        ),
        (
            "mbbo",
            EpicsValue::Enum(1),
            text("two"),
            Some(EpicsValue::Enum(2)),
        ),
        (
            "mbbo",
            EpicsValue::Enum(1),
            text("2"),
            Some(EpicsValue::Enum(2)),
        ),
        ("mbbo", EpicsValue::Enum(1), text("junk"), None),
        (
            "mbbo",
            EpicsValue::Enum(1),
            EpicsValue::Double(2.0),
            Some(EpicsValue::Enum(2)),
        ),
        (
            "mbbo",
            EpicsValue::Enum(1),
            EpicsValue::Short(2),
            Some(EpicsValue::Enum(2)),
        ),
        (
            "ai",
            EpicsValue::Double(7.0),
            text("12.5"),
            Some(EpicsValue::Double(12.5)),
        ),
        ("ai", EpicsValue::Double(7.0), text("abc"), None),
        (
            "ai",
            EpicsValue::Double(7.0),
            EpicsValue::Long(3),
            Some(EpicsValue::Double(3.0)),
        ),
        (
            "ai",
            EpicsValue::Double(7.0),
            EpicsValue::Char(200),
            Some(EpicsValue::Double(200.0)),
        ),
        ("ai", EpicsValue::Double(7.0), doubles(&[1.0, 2.0]), None),
        (
            "longin",
            EpicsValue::Long(7),
            text("12"),
            Some(EpicsValue::Long(12)),
        ),
        ("longin", EpicsValue::Long(7), text("abc"), None),
        (
            "longin",
            EpicsValue::Long(7),
            text("1.5e3"),
            Some(EpicsValue::Long(1)),
        ),
        (
            "longin",
            EpicsValue::Long(7),
            EpicsValue::Double(2.75),
            Some(EpicsValue::Long(2)),
        ),
        ("stringin", text("base"), text("two"), Some(text("two"))),
        (
            "stringin",
            text("base"),
            EpicsValue::Long(70000),
            Some(text("70000")),
        ),
        (
            "stringin",
            text("base"),
            EpicsValue::Double(1.5),
            Some(text("1.500000")),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            doubles(&[1.0, 2.0]),
            Some(doubles(&[1.0, 2.0])),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            EpicsValue::LongArray(vec![3, 4].into()),
            Some(doubles(&[3.0, 4.0])),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            texts(&["1.5", "2.5"]),
            Some(doubles(&[1.5, 2.5])),
        ),
        ("doublewf", doubles(&[9.0]), text("abc"), None),
        (
            "doublewf",
            doubles(&[9.0]),
            EpicsValue::Double(5.0),
            Some(doubles(&[5.0])),
        ),
        ("charwf", chars(b"base"), text("abc"), None),
        ("charwf", chars(b"base"), text("12"), Some(chars(&[12]))),
        ("charwf", chars(b"base"), chars(b"hi"), Some(chars(b"hi"))),
        (
            "stringwf",
            texts(&["base"]),
            texts(&["a", "b"]),
            Some(texts(&["a", "b"])),
        ),
        (
            "stringwf",
            texts(&["base"]),
            EpicsValue::LongArray(vec![1, 2].into()),
            Some(texts(&["1", "2"])),
        ),
    ];

    with_ioc("record(ao, \"CC:LOCAL\") {}\n", move |db| async move {
        let ctx = db.ca_client();
        let client = CaClient::new().await.expect("client");
        let mut wrong = Vec::new();
        for (record, start, value, want) in puts {
            let name = format!("CCNET:{record}");
            let ch = ctx.create_channel(&name).await.expect("a network half");
            assert!(within("never connected", ch.connected()).await.is_some());
            let by_hand = client.create_channel(&name);
            by_hand
                .wait_connected(fact_budget::FACT_BUDGET)
                .await
                .expect("connects");
            let dbr_type = value.dbr_type() as u16;
            for callback in [false, true] {
                let what = format!("{record} {value:?} callback={callback}");
                let mut stored = Vec::new();
                for own in [false, true] {
                    served
                        .put_pv(&name, start.clone())
                        .await
                        .expect("start value");
                    let put = if own {
                        if callback {
                            match by_hand.put_as_dbr_with_completion(dbr_type, &value).await {
                                Ok(done) => within(&what, done).await.is_ok(),
                                Err(_) => false,
                            }
                        } else {
                            by_hand.put_as_dbr_nowait(dbr_type, &value).await.is_ok()
                        }
                    } else {
                        match ch.put(value.clone(), callback).await {
                            Ok(Some(done)) => within(&what, done).await.is_ok(),
                            Ok(None) => true,
                            Err(_) => false,
                        }
                    };
                    // The circuit answers a read after the put ahead of it.
                    if own {
                        by_hand
                            .get_with_timeout(fact_budget::FACT_BUDGET)
                            .await
                            .expect("get");
                    } else {
                        ch.get(DBR_STRING, 1).await.expect("get");
                    }
                    stored.push((put, served.get_pv(&name).expect("served")));
                }
                if stored[0] != stored[1]
                    || stored[0].1 != want.clone().unwrap_or(start.clone())
                    || (callback && stored[0].0 != want.is_some())
                {
                    wrong.push(format!("{what}: {stored:?}, want {want:?}"));
                }
            }
        }
        // An integer CA has no type for stays an integer to a string.
        let ch = ctx
            .create_channel("CCNET:stringin")
            .await
            .expect("a network half");
        assert!(within("never connected", ch.connected()).await.is_some());
        for value in [
            EpicsValue::Int64(5),
            EpicsValue::UInt64(6),
            EpicsValue::ULong(7),
        ] {
            let done = ch.put(value.clone(), true).await.expect("issued");
            within("no answer", done.expect("a completion"))
                .await
                .expect("stored");
            let stored = served.get_pv("CCNET:stringin").expect("served");
            if stored != value.convert_to(DbFieldType::String) {
                wrong.push(format!("stringin {value:?}: {stored:?}"));
            }
        }
        // And is stored as the nearest double or refused where the channel's
        // type is another.
        let rounded = EpicsValue::Int64(1 << 53);
        for (name, value, stores) in [
            ("CCNET:longin", EpicsValue::Int64(1 << 31), None),
            ("CCNET:longin", EpicsValue::ULong(u32::MAX), None),
            (
                "CCNET:int64in",
                EpicsValue::Int64((1 << 53) + 1),
                Some(rounded),
            ),
        ] {
            let ch = ctx.create_channel(name).await.expect("a network half");
            assert!(within("never connected", ch.connected()).await.is_some());
            for callback in [false, true] {
                served
                    .put_pv(name, EpicsValue::Long(9))
                    .await
                    .expect("start value");
                let start = served.get_pv(name).expect("served");
                let put = match ch.put(value.clone(), callback).await {
                    Ok(Some(done)) => within("no answer", done).await.is_ok(),
                    Ok(None) => true,
                    Err(_) => false,
                };
                ch.get(DBR_STRING, 1).await.expect("get");
                let stored = served.get_pv(name).expect("served");
                let want = stores.clone().unwrap_or(start);
                if stored != want || (callback && put != stores.is_some()) {
                    wrong.push(format!(
                        "{name} {value:?} callback={callback}: {put} {stored:?}, want {want:?}"
                    ));
                }
            }
        }
        client.shutdown().await;
        assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    })
    .await;
    serving.abort();
}

/// A proxy searched on the held `search_port` in front of a server's search
/// port `udp` and circuit port `tcp` that relays both but swallows every
/// `CA_PROTO_READ_NOTIFY` the client sends, so a get on a connected channel
/// is never answered.
async fn read_swallowing_proxy(search_port: u16, udp: u16, tcp: u16) {
    let search =
        std::net::UdpSocket::bind((std::net::Ipv4Addr::LOCALHOST, search_port)).expect("proxy UDP");
    search.set_nonblocking(true).expect("nonblocking proxy UDP");
    let search = UdpSocket::from_std(search).expect("proxy UDP");
    let circuits = TcpListener::bind(("127.0.0.1", 0))
        .await
        .expect("proxy TCP");
    let circuit_port = circuits.local_addr().unwrap().port();
    let server: SocketAddr = ([127, 0, 0, 1], udp).into();
    tokio::spawn(async move {
        let upstream = UdpSocket::bind(("127.0.0.1", 0))
            .await
            .expect("upstream UDP");
        let mut buf = [0u8; 4096];
        while let Ok((n, client)) = search.recv_from(&mut buf).await {
            let _ = upstream.send_to(&buf[..n], server).await;
            let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_secs(1), upstream.recv(&mut buf)).await
            else {
                continue;
            };
            // The reply's data type carries the circuit port: make it ours.
            let mut at = 0;
            while at + CaHeader::SIZE <= n {
                if u16::from_be_bytes([buf[at], buf[at + 1]]) == CA_PROTO_SEARCH {
                    buf[at + 4..at + 6].copy_from_slice(&circuit_port.to_be_bytes());
                }
                at += CaHeader::SIZE + usize::from(u16::from_be_bytes([buf[at + 2], buf[at + 3]]));
            }
            let _ = search.send_to(&buf[..n], client).await;
        }
    });
    tokio::spawn(async move {
        while let Ok((client, _)) = circuits.accept().await {
            let upstream = TcpStream::connect(("127.0.0.1", tcp))
                .await
                .expect("upstream TCP");
            let ((mut cr, mut cw), (mut sr, mut sw)) = (client.into_split(), upstream.into_split());
            tokio::spawn(async move { tokio::io::copy(&mut sr, &mut cw).await });
            tokio::spawn(async move {
                // Frames are scalar-sized: no extended header.
                let mut buf = Vec::new();
                let mut chunk = [0u8; 4096];
                while let Ok(n @ 1..) = cr.read(&mut chunk).await {
                    buf.extend_from_slice(&chunk[..n]);
                    while buf.len() >= CaHeader::SIZE {
                        let len =
                            CaHeader::SIZE + usize::from(u16::from_be_bytes([buf[2], buf[3]]));
                        if buf.len() < len {
                            break;
                        }
                        let frame: Vec<u8> = buf.drain(..len).collect();
                        let command = u16::from_be_bytes([frame[0], frame[1]]);
                        if command != CA_PROTO_READ_NOTIFY && sw.write_all(&frame).await.is_err() {
                            return;
                        }
                    }
                }
            });
        }
    });
}

/// A get on a network channel is `ca_array_get_callback`, which has no
/// deadline: one the server never answers is still waiting past 30 s, and
/// ends with the disconnect.
#[epics_macros_rs::epics_test]
async fn a_network_get_waits_for_its_answer_with_no_deadline() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (port_tx, port_rx) = std::sync::mpsc::channel();
    let (stop_tx, stop_rx) = tokio::sync::oneshot::channel::<()>();
    let serving = std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .expect("server runtime");
        rt.block_on(async move {
            let server = CaServer::builder()
                .port(0)
                .record("CCGET:AI", AiRecord::new(3.0))
                .build()
                .await
                .expect("CA server");
            port_tx
                .send((server.udp_port(), server.tcp_port()))
                .unwrap();
            tokio::spawn(async move { server.run().await });
            let _ = stop_rx.await;
        });
        rt.shutdown_timeout(Duration::from_secs(1));
    });
    let (udp, tcp) = port_rx.recv().expect("server ports");
    read_swallowing_proxy(port, udp, tcp).await;
    let db = Arc::new(PvDatabase::new());
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    install_calink_resolver(&db, reactor).await;
    let ai = db
        .ca_client()
        .create_channel("CCGET:AI")
        .await
        .expect("a network half is registered");
    assert!(within("never connected", ai.connected()).await.is_some());
    let mut got = std::pin::pin!(ai.get(DBR_TIME_DOUBLE, 1));
    let early = tokio::time::timeout(Duration::from_secs(31), got.as_mut()).await;
    assert!(early.is_err(), "the get ended unanswered: {early:?}");
    stop_tx.send(()).unwrap();
    let late = within("the disconnect did not end the get", got).await;
    assert!(late.is_err(), "an unanswered get read {late:?}");
    serving.join().unwrap();
}
