//! A group's monitor holds its members' records while a GET and a PUT find
//! them by name, so the group's channels end when a member's name goes, and
//! are served again once it finds a record. A PUT that fails by it is told so, or
//! its client would send it again to the members that stay.
#![cfg(feature = "qsrv")]
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::Subroutine;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::calc::CalcRecord;
use epics_base_rs::server::records::sub_record::SubRecord;
use epics_bridge_rs::qsrv::{BridgeProvider, QsrvMount, QsrvPvStore};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server_native::{CompositeSource, PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const GROUP: &str = r#"{"G": {
    "a": {"+channel": "A.VAL", "+trigger": "*"},
    "m": {"+channel": "M.VAL", "+trigger": "*", "+putorder": 0}
}}"#;

async fn add(db: &PvDatabase, name: &str, val: f64) {
    db.add_record(name, Box::new(AoRecord::new(val)))
        .await
        .expect("record");
}

fn member(v: &PvField, name: &str) -> f64 {
    let leaf = [name, "value"].iter().try_fold(v, |at, name| match at {
        PvField::Structure(s) => s.get_field(name),
        _ => None,
    });
    match leaf {
        Some(PvField::Scalar(ScalarValue::Double(x))) => *x,
        other => panic!("{name}: {other:?}"),
    }
}

/// `db` with the one group of `config`.
async fn serve(db: &Arc<PvDatabase>, config: &str) -> (PvaServer, PvaClient) {
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(config).expect("group");
    assert_eq!(provider.process_groups().await, 1);
    let store = QsrvPvStore::new(Reactor::current().expect("inside the runtime"), provider);
    let composite = CompositeSource::new();
    QsrvMount {
        store: Arc::new(store),
    }
    .install_channel_sources(db, &composite)
    .expect("sources");
    let server = PvaServer::start(composite, PvaServerConfig::isolated()).expect("server");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    (server, client)
}

/// `M` finds a record at 1, goes, and finds another at 2: at once, or with
/// `gap` once the monitor is told.
async fn member_moves(alias: bool, gap: bool) {
    let what = format!("alias={alias} gap={gap}");
    let db = Arc::new(PvDatabase::new());
    add(&db, "A", 0.0).await;
    if alias {
        add(&db, "R", 1.0).await;
        add(&db, "S", 2.0).await;
        db.add_alias("M", "R").await.expect("alias");
    } else {
        add(&db, "M", 1.0).await;
    }
    let (_server, client) = serve(&db, GROUP).await;

    let (tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor = client.pvmonitor_events(
        "G",
        None,
        MonitorEventMask {
            mask_connected: true,
            mask_disconnected: false,
        },
        move |event| {
            let _ = tx.send(match event {
                MonitorEvent::Data { value, .. } => Ok(member(&value, "m")),
                other => Err(format!("{other:?}")),
            });
        },
    );
    let ops = async {
        assert_eq!(seen.recv().await, Some(Ok(1.0)), "{what}");
        assert!(db.remove_record("M").await);
        let second = async || match alias {
            true => db.add_alias("M", "S").await.expect("alias"),
            false => add(&db, "M", 2.0).await,
        };
        if !gap {
            second().await;
        }
        let end = Some(Err("Disconnected".into()));
        assert_eq!(seen.recv().await, end, "{what}");
        if gap {
            second().await;
        }
        assert_eq!(seen.recv().await, Some(Ok(2.0)), "{what}");
        let got = client.pvget("G").await.expect("GET");
        assert_eq!(member(&got, "m"), 2.0, "{what}");
        let put = client.pvput_field("G", "m.value", "3").await;
        put.unwrap_or_else(|e| panic!("{what}: PUT: {e}"));
        assert_eq!(seen.recv().await, Some(Ok(3.0)), "{what}");
    };
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("{what}: the monitor ended: {end:?}"),
            () = ops => {}
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{what}: nothing more came"));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_member_s_alias_moves_to_another_record() {
    for gap in [false, true] {
        member_moves(true, gap).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_member_s_record_is_deleted_and_loaded_again() {
    for gap in [false, true] {
        member_moves(false, gap).await;
    }
}

/// A PUT processes `N`, where it waits for the test, and then writes.
const HELD_PUT: &str = r#"{"G": {
    "+atomic": false,
    "n": {"+type": "proc", "+channel": "N.VAL"},
    "b": {"+channel": "B.VAL", "+putorder": 1},
    "m": {"+channel": "M.VAL", "+putorder": 2}
}}"#;

/// `M` goes while the PUT holds in `N`, with `all` every member, and is loaded
/// again: `M` alone only once the PUT is answered.
async fn put_while_members_go(all: bool) {
    let runs = Arc::new(AtomicU32::new(0));
    let (let_go, held) = std::sync::mpsc::channel::<()>();
    let (ran, held) = (runs.clone(), std::sync::Mutex::new(held));
    let holds = Subroutine::Plain(Box::new(move |_| {
        ran.fetch_add(1, Ordering::SeqCst);
        // Held until the test drops `let_go`.
        let _ = held.lock().expect("one caller").recv();
        Ok(0)
    }));
    let db = Arc::new(PvDatabase::new());
    let mut n = SubRecord::default();
    n.snam = "holds".into();
    db.add_record("N", Box::new(n)).await.expect("record");
    db.get_record("N").expect("N").write().subroutine = Some(Arc::new(holds));
    add(&db, "B", 0.0).await;
    add(&db, "M", 1.0).await;
    let (_server, client) = serve(&db, HELD_PUT).await;
    let ran = || runs.load(Ordering::SeqCst);
    let remove = |name: &'static str| {
        let db = db.clone();
        tokio::spawn(async move { db.remove_record(name).await })
    };

    let put = client.pvput_field("G", "m.value", "5");
    let end = async {
        while ran() == 0 {
            tokio::task::yield_now().await;
        }
        // A removal ends the channels, and then waits for `N`.
        let mut removals = Vec::new();
        let now: &[_] = if all { &["M", "B"] } else { &["M"] };
        for &name in now {
            removals.push(remove(name));
            while db.get_record(name).is_some() {
                tokio::task::yield_now().await;
            }
        }
        drop(let_go);
        if all {
            removals.push(remove("N"));
        }
        for removal in removals {
            assert!(removal.await.expect("removal"));
        }
        if all {
            let n = Box::new(CalcRecord::new("VAL+1"));
            db.add_record("N", n).await.expect("record");
            add(&db, "B", 0.0).await;
            add(&db, "M", 1.0).await;
        }
    };
    let both = async { tokio::join!(put, end) };
    let (put, ()) = tokio::time::timeout(FACT_BUDGET, both)
        .await
        .unwrap_or_else(|_| panic!("all={all}: no answer"));
    // It finds no `M`, or the next one if that is loaded by then.
    match put {
        Err(PvaError::Timeout) => panic!("all={all}: not answered"),
        Err(_) => {}
        Ok(()) => assert!(all, "a PUT to no record"),
    }
    if !all {
        add(&db, "M", 1.0).await;
    }
    assert_eq!(ran(), 1, "all={all}: the PUT ran again");
    let get = |pv| db.get_pv(pv).expect("field").to_f64();
    if all {
        assert_eq!(get("N.VAL"), Some(0.0), "the PUT ran again");
    }

    let put = client.pvput_field("G", "m.value", "7").await;
    put.unwrap_or_else(|e| panic!("all={all}: PUT after: {e}"));
    assert_eq!(get("M.VAL"), Some(7.0), "all={all}");
    if all {
        assert_eq!(get("N.VAL"), Some(1.0));
    } else {
        assert_eq!(ran(), 2);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 6)]
async fn a_put_that_a_missing_member_fails_is_told_so() {
    put_while_members_go(false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 6)]
async fn a_put_that_no_member_outlives_runs_once() {
    put_while_members_go(true).await;
}
