//! The pv layer against an IOC: a name the IOC serves is an in-process
//! channel, any other goes to the network client, as `pvCa.c` over libca
//! with `dbContext` installed.

use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocApplication, IocInitDecision, RunOutcome, ServerInitArgs};
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use epics_seq_rs::pv::{PvEvent, PvEventType, PvSystem, PvVar};
use epics_seq_rs::{PvSevr, PvStat, PvType};
use named_port::HeldPort;

#[derive(Debug, Clone, PartialEq)]
enum Ev {
    Conn(&'static str, bool),
    Done {
        pv: &'static str,
        evt: PvEventType,
        count: u32,
        value: Option<Vec<f64>>,
        message: String,
    },
}

fn event(pv: &'static str, ev: PvEvent<'_>) -> Ev {
    let normal = ev.message == Some("Normal successful completion");
    let status = match ev.message {
        _ if normal => PvStat::Ok,
        Some("Virtual circuit disconnect") => PvStat::Disconn,
        _ => PvStat::Error,
    };
    assert_eq!(ev.status, status, "{:?}", ev.message);
    assert_eq!(ev.severity == PvSevr::None, normal, "{:?}", ev.message);
    Ev::Done {
        pv,
        evt: ev.evt,
        count: ev.count,
        value: ev
            .value
            .map(|s| match s.value.convert_to(DbFieldType::Double) {
                EpicsValue::Double(v) => vec![v],
                EpicsValue::DoubleArray(a) => a.to_vec(),
                other => panic!("{other:?}"),
            }),
        message: ev.message.unwrap().to_string(),
    }
}

struct Events {
    tx: mpsc::UnboundedSender<Ev>,
    rx: mpsc::UnboundedReceiver<Ev>,
}

impl Events {
    fn new() -> Events {
        let (tx, rx) = mpsc::unbounded_channel();
        Events { tx, rx }
    }

    fn conn(&self, pv: &'static str) -> impl Fn(Option<u32>) + Send + Sync + 'static {
        let tx = self.tx.clone();
        move |connect: Option<u32>| tx.send(Ev::Conn(pv, connect.is_some())).unwrap()
    }

    fn done(&self, pv: &'static str) -> impl FnOnce(PvEvent<'_>) + Send + 'static {
        let tx = self.tx.clone();
        move |ev| tx.send(event(pv, ev)).unwrap()
    }

    fn monitor(&self, pv: &'static str) -> impl Fn(PvEvent<'_>) + Send + Sync + 'static {
        let tx = self.tx.clone();
        move |ev| tx.send(event(pv, ev)).unwrap()
    }

    async fn next(&mut self, what: &str) -> Ev {
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, self.rx.recv())
            .await
            .unwrap_or_else(|_| panic!("{what}"))
            .unwrap()
    }

    /// The next completion, its value and message.
    async fn done_value(&mut self, what: &str) -> (Option<Vec<f64>>, String) {
        match self.next(what).await {
            Ev::Done { value, message, .. } => (value, message),
            other => panic!("{what}: {other:?}"),
        }
    }
}

fn create(sys: &PvSystem, name: &str, events: &Events, tag: &'static str) -> PvVar {
    PvVar::create(sys, name, events.conn(tag)).expect("pvVarCreate")
}

const NORMAL: &str = "Normal successful completion";

/// Run `db_text` through iocInit with the `ca` link set installed, then hand
/// the database to `body`. The IOC state is the process's, as C's `iocState`
/// is: the test runs in a process of its own.
async fn with_ioc<F, Fut>(db_text: &str, body: F)
where
    F: FnOnce(Arc<PvDatabase>) -> Fut + Send + 'static,
    Fut: std::future::Future<Output = ()> + Send + 'static,
{
    with_ioc_after(db_text, |_| {}, body).await;
}

/// [`with_ioc`], with `ahead` called by the startup script, ahead of iocInit.
async fn with_ioc_after<F, Fut>(
    db_text: &str,
    ahead: impl Fn(&Arc<PvDatabase>) + Send + Sync + 'static,
    body: F,
) where
    F: FnOnce(Arc<PvDatabase>) -> Fut + Send + 'static,
    Fut: std::future::Future<Output = ()> + Send + 'static,
{
    let dir = tempfile::tempdir().expect("temp dir");
    let db_path = dir.path().join("seq.db");
    std::fs::write(&db_path, db_text).expect("write db");
    let stcmd_path = dir.path().join("st.cmd");
    std::fs::write(
        &stcmd_path,
        format!("dbLoadRecords(\"{}\")\nahead\n", db_path.display()),
    )
    .expect("write st.cmd");
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let outcome = IocApplication::new()
        .startup_script(stcmd_path.to_str().unwrap())
        .register_startup_command(CommandDef::new(
            "ahead",
            vec![],
            "",
            move |_: &[ArgValue], ctx: &CommandContext| {
                ahead(ctx.db());
                Ok(CommandOutcome::Continue)
            },
        ))
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        // C's `-S`: no prompt, so a test's stdin EOF cannot end the IOC
        // under the body.
        .before_ioc_init(|| IocInitDecision::run(false))
        .run_outcome(move |config| async move {
            body(config.db.clone()).await;
            Ok(())
        })
        .await
        .expect("IOC run");
    assert_eq!(outcome, RunOutcome::Served);
}

/// A pv created ahead of iocInit, as by `seq` in the startup script, connects
/// to another IOC's name.
#[epics_macros_rs::epics_test]
async fn a_pv_created_ahead_of_ioc_init_connects_to_another_ioc() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search);
    let Some([port]) = held else {
        return;
    };
    let other = Arc::new(PvDatabase::new());
    let value = EpicsValue::Double(4.0);
    other.add_pv("OTHER:X", value).await.unwrap();
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    let _serving = RsrvServing::start(other.clone(), sockets, None, None)
        .await
        .expect("the other IOC's CA server");

    let mut events = Events::new();
    let (conn, monitor) = (events.tx.clone(), events.tx.clone());
    let made = Arc::new(std::sync::Mutex::new(None));
    let keep = made.clone();
    let ahead = move |db: &Arc<PvDatabase>| {
        let sys = PvSystem::create(db);
        let conn = conn.clone();
        let connect = move |up: Option<u32>| conn.send(Ev::Conn("x", up.is_some())).unwrap();
        let x = PvVar::create(&sys, "OTHER:X", connect).expect("pvVarCreate");
        let monitor = monitor.clone();
        let event = move |ev: PvEvent<'_>| monitor.send(event("x", ev)).unwrap();
        assert_eq!(x.monitor_on(PvType::Double, 1, event), PvStat::Ok);
        *keep.lock().unwrap() = Some((sys, x));
    };
    let body = move |_| async move {
        assert_eq!(events.next("the connection").await, Ev::Conn("x", true));
        let (value, _) = events.done_value("the monitor's first event").await;
        assert_eq!(value, Some(vec![4.0]));
        made.lock().unwrap().take();
    };
    with_ioc_after("", ahead, body).await;
}

/// Served names: connect, get, a put the next get sees, a put callback that
/// completes with the processing it started, monitors, and requests libca
/// refuses before queueing.
#[epics_macros_rs::epics_test]
async fn a_served_name_is_an_in_process_channel() {
    if own_process::rerun_on_loopback() {
        return;
    }
    with_ioc(
        "record(ao, \"SEQ:AO\") { field(VAL, \"2\") field(DRVH, \"9\") }\n\
         record(calcout, \"SEQ:CO\") { field(CALC, \"A\") field(ODLY, \"0.4\") }\n\
         record(waveform, \"SEQ:WF\") { field(FTVL, \"DOUBLE\") field(NELM, \"10\") }\n",
        |db| async move {
            let sys = PvSystem::create(&db);
            assert_eq!(sys.attach(), PvStat::Ok);
            assert_eq!(sys.flush(), PvStat::Ok);
            let mut events = Events::new();

            let ao = create(&sys, "SEQ:AO", &events, "ao");
            assert!(ao.in_process(), "connected in the create");
            assert_eq!(ao.name(), "SEQ:AO");
            assert_eq!(ao.count(), 1);

            assert_eq!(
                ao.get_callback(PvType::TimeDouble, 1, events.done("ao")),
                PvStat::Ok
            );
            assert_eq!(
                events.next("ao get").await,
                Ev::Done {
                    pv: "ao",
                    evt: PvEventType::Get,
                    count: 1,
                    value: Some(vec![2.0]),
                    message: NORMAL.into(),
                }
            );
            assert_eq!(ao.message().as_deref(), Some(NORMAL));

            // A put is applied before a get made after it is answered.
            assert_eq!(
                ao.put_no_block(PvType::Double, 1, EpicsValue::Double(4.0)),
                PvStat::Ok
            );
            ao.get_callback(PvType::TimeDouble, 1, events.done("ao"));
            assert_eq!(
                events.done_value("get after put").await,
                (Some(vec![4.0]), NORMAL.into())
            );

            // `nciu::read`'s ECA_BADCOUNT: refused at once, nothing queued.
            let (tx, mut rx) = tokio::sync::oneshot::channel::<()>();
            let refused = ao.get_callback(PvType::TimeDouble, 2, move |_| {
                let _ = tx.send(());
            });
            assert_eq!(refused, PvStat::Error);
            assert_eq!(
                ao.message().as_deref(),
                Some("Invalid element count requested")
            );
            assert!(
                matches!(
                    rx.try_recv(),
                    Err(tokio::sync::oneshot::error::TryRecvError::Closed)
                ),
                "the refused get's callback was dropped uncalled"
            );

            // The first event is the value; a put is seen.
            assert_eq!(
                ao.monitor_on(PvType::TimeDouble, 1, events.monitor("ao")),
                PvStat::Ok
            );
            assert_eq!(
                events.next("first event").await,
                Ev::Done {
                    pv: "ao",
                    evt: PvEventType::Monitor,
                    count: 1,
                    value: Some(vec![4.0]),
                    message: NORMAL.into(),
                }
            );
            ao.put_no_block(PvType::Double, 1, EpicsValue::Double(5.0));
            assert_eq!(
                events.done_value("monitored put").await,
                (Some(vec![5.0]), NORMAL.into())
            );
            assert_eq!(ao.monitor_off(), PvStat::Ok);
            assert_eq!(ao.destroy(), PvStat::Ok);

            // A put callback completes when the processing it started does.
            let co = create(&sys, "SEQ:CO.A", &events, "co");
            assert!(co.in_process(), "connected in the create");
            let started = Instant::now();
            co.put_callback(
                PvType::Double,
                1,
                EpicsValue::Double(1.0),
                events.done("co"),
            );
            match events.next("put callback").await {
                Ev::Done {
                    pv: "co",
                    evt: PvEventType::Put,
                    value: None,
                    message,
                    ..
                } => assert_eq!(message, NORMAL),
                other => panic!("put callback: {other:?}"),
            }
            assert!(
                started.elapsed() >= Duration::from_millis(350),
                "completed after {:?}, ahead of the ODLY",
                started.elapsed()
            );

            // An array: the count is the server's; a request moves `count`.
            let wf = create(&sys, "SEQ:WF", &events, "wf");
            assert!(wf.in_process(), "connected in the create");
            assert_eq!(wf.count(), 10);
            wf.put_no_block(
                PvType::Double,
                3,
                EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0, 4.0].into()),
            );
            wf.get_callback(PvType::TimeDouble, 3, events.done("wf"));
            match events.next("array get").await {
                Ev::Done { count, value, .. } => {
                    assert_eq!(count, 3);
                    assert_eq!(value, Some(vec![1.0, 2.0, 3.0]));
                }
                other => panic!("array get: {other:?}"),
            }
        },
    )
    .await;
}

/// `dbChannelIO::initiateConnect` connects an in-process channel inside
/// `ca_create_channel`.
#[epics_macros_rs::epics_test]
async fn an_in_process_channel_is_connected_when_created() {
    if own_process::rerun_on_loopback() {
        return;
    }
    with_ioc("record(ao, \"SEQ:AO\") {}\n", |db| async move {
        let sys = PvSystem::create(&db);
        let mut events = Events::new();
        let ao = create(&sys, "SEQ:AO", &events, "ao");
        assert_eq!(ao.count(), 1);
        assert_eq!(
            ao.put_no_block(PvType::Double, 1, EpicsValue::Double(3.0)),
            PvStat::Ok
        );
        assert_eq!(ao.message(), None, "not refused as disconnected");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(50)).await;
        assert!(events.rx.try_recv().is_err(), "no connection handler call");
    })
    .await;
}

/// An in-process request runs on the caller's thread, as `dbContext`'s
/// does: a put has processed the record (`dbPutField`) when it returns, and
/// the callback of a get has run. A put's callback comes from callback band
/// Low (`dbNotifyCompletion`).
#[epics_macros_rs::epics_test]
async fn an_in_process_request_is_made_in_the_caller() {
    if own_process::rerun_on_loopback() {
        return;
    }
    with_ioc(
        "record(ao, \"SEQ:AO\") { field(VAL, \"9.95\") field(DRVH, \"226\") field(DRVL, \"-229\") }\n",
        |db| async move {
            let sys = PvSystem::create(&db);
            let mut events = Events::new();
            let ao = create(&sys, "SEQ:AO", &events, "ao");
            assert!(ao.in_process(), "connected in the create");
            let drvh = create(&sys, "SEQ:AO.DRVH", &events, "drvh");
            assert!(drvh.in_process(), "connected in the create");

            // DRVH is pp(TRUE): the put processes the record, which clamps
            // VAL to it.
            assert_eq!(
                drvh.put_no_block(PvType::Double, 1, EpicsValue::Double(0.0)),
                PvStat::Ok
            );
            assert_eq!(db.get_pv("SEQ:AO").unwrap(), EpicsValue::Double(0.0));

            assert_eq!(
                ao.get_callback(PvType::TimeDouble, 1, events.done("ao")),
                PvStat::Ok
            );
            assert_eq!(
                events.rx.try_recv().ok(),
                Some(Ev::Done {
                    pv: "ao",
                    evt: PvEventType::Get,
                    count: 1,
                    value: Some(vec![0.0]),
                    message: NORMAL.into(),
                })
            );

            assert_eq!(
                drvh.put_callback(
                    PvType::Double,
                    1,
                    EpicsValue::Double(-1.0),
                    events.done("drvh")
                ),
                PvStat::Ok
            );
            assert_eq!(db.get_pv("SEQ:AO").unwrap(), EpicsValue::Double(-1.0));
            assert_eq!(
                events.next("the put's callback").await,
                Ev::Done {
                    pv: "drvh",
                    evt: PvEventType::Put,
                    count: 1,
                    value: None,
                    message: NORMAL.into(),
                }
            );
        },
    )
    .await;
}

/// A put sends the variable's bits as its put type: an unsigned short
/// 0xffff is DBR_SHORT -1, and a char of either sign is the byte
/// `dbChannel_put` stores as DBR_UCHAR.
#[epics_macros_rs::epics_test]
async fn a_put_sends_the_variables_bits_as_its_put_type() {
    if own_process::rerun_on_loopback() {
        return;
    }
    with_ioc(
        "record(ao, \"SEQ:AO\") {}\n\
         record(waveform, \"SEQ:WF\") { field(FTVL, \"SHORT\") field(NELM, \"4\") }\n",
        |db| async move {
            let sys = PvSystem::create(&db);
            let mut events = Events::new();
            let ao = create(&sys, "SEQ:AO", &events, "ao");
            assert!(ao.in_process(), "connected in the create");
            for (ty, value, want) in [
                (PvType::Short, EpicsValue::UShort(0xffff), -1.0),
                (PvType::Long, EpicsValue::ULong(0xffff_ffff), -1.0),
                (PvType::Char, EpicsValue::UChar(0xff), 255.0),
                (PvType::Char, EpicsValue::Char(0xff), 255.0),
            ] {
                let what = format!("{value:?} as {ty:?}");
                assert_eq!(ao.put_no_block(ty, 1, value.clone()), PvStat::Ok);
                ao.get_callback(PvType::TimeDouble, 1, events.done("ao"));
                assert_eq!(
                    events.done_value(&what).await,
                    (Some(vec![want]), NORMAL.into()),
                    "{what}"
                );
                ao.put_no_block(PvType::Double, 1, EpicsValue::Double(0.0));
                ao.put_callback(ty, 1, value, events.done("ao"));
                assert_eq!(events.done_value(&what).await, (None, NORMAL.into()));
                ao.get_callback(PvType::TimeDouble, 1, events.done("ao"));
                assert_eq!(
                    events.done_value(&what).await,
                    (Some(vec![want]), NORMAL.into()),
                    "put callback {what}"
                );
            }

            let wf = create(&sys, "SEQ:WF", &events, "wf");
            assert!(wf.in_process(), "connected in the create");
            wf.put_no_block(
                PvType::Short,
                2,
                EpicsValue::UShortArray(vec![0xffff, 0x8000, 1].into()),
            );
            wf.get_callback(PvType::TimeDouble, 2, events.done("wf"));
            assert_eq!(
                events.done_value("array").await,
                (Some(vec![-1.0, -32768.0]), NORMAL.into())
            );
        },
    )
    .await;
}

/// A put reaches the record under the variable's type, as
/// `ca_array_put(typeToCA(type), ...)` sends it, over the network or into the
/// program's own IOC: the IOC looks up a state name and refuses text that is
/// no number.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_put_leaves_the_conversion_to_the_ioc() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        vec![("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))]
    }) else {
        return;
    };
    let records = |prefix: &str| {
        [
            r#"record(bo, "$P:bo") { field(ZNAM, "Open") field(ONAM, "Closed") }"#,
            r#"record(mbbo, "$P:mbbo") { field(ONST, "one") field(TWST, "two") }"#,
            r#"record(ai, "$P:ai") { field(VAL, "7") field(UDF, "0") }"#,
            r#"record(longin, "$P:longin") { field(VAL, "7") field(UDF, "0") }"#,
            r#"record(waveform, "$P:charwf") { field(FTVL, "CHAR") field(NELM, "8") }"#,
        ]
        .join("\n")
        .replace("$P", prefix)
    };
    let server = epics_ca_rs::server::CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(&records("SEQNET"), &Default::default())
        .expect("db")
        .build()
        .await
        .expect("CA server");
    let served = server.database().clone();
    let serving = tokio::spawn(async move { server.run().await });

    let text = |s: &str| EpicsValue::String(s.into());
    let puts = [
        (
            "bo",
            PvType::String,
            text("Closed"),
            Some(EpicsValue::Enum(1)),
        ),
        (
            "mbbo",
            PvType::String,
            text("two"),
            Some(EpicsValue::Enum(2)),
        ),
        ("ai", PvType::String, text("abc"), None),
        (
            "ai",
            PvType::Char,
            EpicsValue::Char(200),
            Some(EpicsValue::Double(200.0)),
        ),
        (
            "longin",
            PvType::String,
            text("1.5e3"),
            Some(EpicsValue::Long(1)),
        ),
        (
            "charwf",
            PvType::String,
            text("12"),
            Some(EpicsValue::CharArray(vec![12].into())),
        ),
    ];
    with_ioc(&records("SEQ"), move |db| async move {
        let sys = PvSystem::create(&db);
        let mut events = Events::new();
        for (ioc, prefix, local) in [(&served, "SEQNET", false), (&db, "SEQ", true)] {
            for (record, ty, value, want) in puts.clone() {
                let name = format!("{prefix}:{record}");
                let start = ioc.get_pv(&name).expect("served");
                let var = create(&sys, &name, &events, record);
                assert_eq!(var.in_process(), local, "{name}");
                if !local {
                    assert_eq!(events.next("connect").await, Ev::Conn(record, true));
                }
                for callback in [false, true] {
                    let what = format!("{name} {value:?} callback={callback}");
                    ioc.put_pv(&name, start.clone()).await.expect("start");
                    if callback {
                        var.put_callback(ty, 1, value.clone(), events.done(record));
                        let (_, message) = events.done_value(&what).await;
                        assert_eq!(message == NORMAL, want.is_some(), "{what}: {message}");
                    } else {
                        var.put_no_block(ty, 1, value.clone());
                        // The circuit answers a get after the put ahead of it.
                        var.get_callback(PvType::TimeDouble, 1, events.done(record));
                        events.next(&what).await;
                    }
                    assert_eq!(
                        ioc.get_pv(&name).expect("served"),
                        want.clone().unwrap_or(start.clone()),
                        "{what}"
                    );
                }
                assert_eq!(var.destroy(), PvStat::Ok);
            }
        }
    })
    .await;
    serving.abort();
}

/// An unserved name goes to the network client. A disconnect completes the
/// put callback in flight with `ECA_DISCONN` before the connection handler
/// hears of it, and a request made while disconnected is refused.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_disconnect_fails_what_is_in_flight_then_tells_the_handler() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        vec![("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))]
    }) else {
        return;
    };
    use epics_base_rs::server::records::ai::AiRecord;
    use epics_ca_rs::server::CaServer;

    const DISCONN: &str = "Virtual circuit disconnect";

    // The server runs on a runtime of its own, so dropping that runtime
    // closes its circuits: the disconnect the channels must report.
    let (bound_tx, bound_rx) = std::sync::mpsc::channel();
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
                .record("SEQNET:AI", AiRecord::new(3.0))
                .db_string(
                    "record(calcout, \"SEQNET:CO\") { field(CALC, \"A\") field(ODLY, \"300\") }\n",
                    &Default::default(),
                )
                .expect("db")
                .build()
                .await
                .expect("CA server");
            tokio::spawn(async move { server.run().await });
            bound_tx.send(()).unwrap();
            let _ = stop_rx.await;
        });
        rt.shutdown_timeout(Duration::from_secs(1));
    });
    bound_rx.recv().expect("the server is bound");
    with_ioc("record(ao, \"SEQ:LOCAL\") {}\n", move |db| async move {
        let sys = PvSystem::create(&db);
        let mut events = Events::new();
        let ai = create(&sys, "SEQNET:AI", &events, "ai");
        assert_eq!(events.next("ai connect").await, Ev::Conn("ai", true));
        assert!(!ai.in_process());
        assert_eq!(ai.count(), 1);
        ai.get_callback(PvType::TimeDouble, 1, events.done("ai"));
        assert_eq!(
            events.done_value("network get").await,
            (Some(vec![3.0]), NORMAL.into())
        );
        ai.put_callback(
            PvType::Double,
            1,
            EpicsValue::Double(6.0),
            events.done("ai"),
        );
        assert_eq!(
            events.done_value("network put callback").await,
            (None, NORMAL.into())
        );
        ai.get_callback(PvType::TimeDouble, 1, events.done("ai"));
        assert_eq!(
            events.done_value("get after put").await,
            (Some(vec![6.0]), NORMAL.into())
        );

        let co = create(&sys, "SEQNET:CO.A", &events, "co");
        assert_eq!(events.next("co connect").await, Ev::Conn("co", true));
        co.put_callback(
            PvType::Double,
            1,
            EpicsValue::Double(1.0),
            events.done("co"),
        );

        stop_tx.send(()).unwrap();
        let mut seen = Vec::new();
        while !seen.contains(&Ev::Conn("co", false)) || !seen.contains(&Ev::Conn("ai", false)) {
            seen.push(events.next("the disconnect was not reported").await);
        }
        let co_seen: Vec<_> = seen
            .iter()
            .filter(|e| matches!(e, Ev::Conn("co", _) | Ev::Done { pv: "co", .. }))
            .cloned()
            .collect();
        assert_eq!(
            co_seen,
            [
                Ev::Done {
                    pv: "co",
                    evt: PvEventType::Put,
                    count: 1,
                    value: None,
                    message: DISCONN.into(),
                },
                Ev::Conn("co", false),
            ]
        );

        let (tx, mut rx) = tokio::sync::oneshot::channel::<()>();
        assert_eq!(
            ai.get_callback(PvType::TimeDouble, 1, move |_| {
                let _ = tx.send(());
            }),
            PvStat::Disconn
        );
        assert_eq!(ai.message().as_deref(), Some(DISCONN));
        assert!(matches!(
            rx.try_recv(),
            Err(tokio::sync::oneshot::error::TryRecvError::Closed)
        ));
        assert_eq!(ai.count(), 0, "ca_element_count of a disconnected channel");
        assert_eq!(ai.destroy(), PvStat::Ok);
        assert_eq!(co.destroy(), PvStat::Ok);
    })
    .await;
    serving.join().unwrap();
}
