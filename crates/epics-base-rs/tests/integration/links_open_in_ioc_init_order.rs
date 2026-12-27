//! iocInit's CA links are created in the order `iterateRecords(doResolveLinks)`
//! adds them (`iocInit.c:483-507`, `:534-558`): by record type, then record,
//! then field, as the one `dbCaTask` services their `CA_CONNECT`
//! (`dbCa.c:1140-1158`). A search that then reaches the server in two datagrams
//! connects a record's `OUT` before the `DOL ... CP` whose first event writes
//! through it.

use crate::calink_ioc;

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::{CaLinkInit, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// Channels never answered, `opened` in the order they were asked for. The
/// opens named in `held` never return.
#[derive(Default)]
struct Opens {
    opened: parking_lot::Mutex<Vec<String>>,
    held: &'static [&'static str],
}

impl Opens {
    fn names(&self) -> Vec<String> {
        self.opened.lock().clone()
    }
}

#[async_trait::async_trait]
impl LinkSet for Opens {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
        let name = String::from_utf8(link.name.to_vec()).unwrap();
        let held = self.held.contains(&name.as_str());
        self.opened.lock().push(name);
        if held {
            std::future::pending::<()>().await;
        }
    }
}

fn longout(n: usize) -> String {
    format!(
        r#"record(longout, "L{n}") {{
    field(OMSL, "closed_loop") field(DOL, "R{n}:DOL CP") field(OUT, "R{n}:OUT CA")
}}
"#
    )
}

fn longout_opens(n: usize) -> [String; 2] {
    [format!("R{n}:OUT"), format!("R{n}:DOL")]
}

/// The database at `dbCaRun`'s door, its links staged as `init_links` does.
async fn staged(lset: &Arc<Opens>, records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.register_link_set("ca", lset.clone()).await;
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db
}

async fn assert_opened(lset: &Opens, want: &[String]) {
    calink_ioc::until("every link is asked for", || {
        lset.opened.lock().len() >= want.len()
    })
    .await;
    assert_eq!(lset.names(), want);
}

async fn open_by_type_record_and_field() {
    let lset = Arc::new(Opens::default());
    let mut records: String = (0..300).map(longout).collect();
    records += r#"record(ai, "LAST") { field(INP, "R:AI CA") }"#;
    let db = staged(&lset, &records).await;
    db.process_cp_links_on_connect().await;

    let want: Vec<_> = std::iter::once("R:AI".to_string())
        .chain((0..300).flat_map(longout_opens))
        .collect();
    assert_opened(&lset, &want).await;
}

#[epics_macros_rs::epics_test]
async fn links_open_by_record_type_then_record_then_field() {
    open_by_type_record_and_field().await;
}

/// The opens waiting at `dbCaRun` are woken together, on as many threads as
/// the runtime has.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 8)]
async fn links_open_in_order_on_many_threads() {
    open_by_type_record_and_field().await;
}

/// Boundary — an open that never returns keeps its place and nothing else:
/// not `dbCaRun`, the links after it, a read of its own link, or a link set
/// at run time.
#[epics_macros_rs::epics_test]
async fn an_open_that_never_returns_holds_up_nothing() {
    let lset = Arc::new(Opens {
        held: &["R0:OUT", "R2:DOL"],
        ..Default::default()
    });
    let records: String = (0..4).map(longout).collect();
    let db = staged(&lset, &records).await;
    epics_base_rs::runtime::task::timeout(
        fact_budget::FACT_BUDGET,
        db.process_cp_links_on_connect(),
    )
    .await
    .expect("dbCaRun waits for no network link");
    let mut want: Vec<_> = (0..4).flat_map(longout_opens).collect();
    assert_opened(&lset, &want).await;

    epics_base_rs::runtime::task::timeout(
        fact_budget::FACT_BUDGET,
        db.put_record_field_from_ca("L2", "PROC", EpicsValue::Long(1)),
    )
    .await
    .expect("a cycle waits for no open")
    .unwrap();

    for (field, link) in [("OUT", "NEW:OUT CA"), ("DOL", "NEW:DOL CP")] {
        db.put_record_field_from_ca("L2", field, EpicsValue::String(link.into()))
            .await
            .unwrap();
    }
    want.extend(["NEW:OUT".to_string(), "NEW:DOL".to_string()]);
    assert_opened(&lset, &want).await;
}

/// Boundary — a link removed while it waits its turn is not opened, and
/// passes the turn on.
#[epics_macros_rs::epics_test]
async fn a_link_removed_before_its_turn_is_passed_over() {
    let lset = Arc::new(Opens::default());
    let records: String = (0..3).map(longout).collect();
    let db = staged(&lset, &records).await;
    // not-a-wait: gives the link work owner time to make the opens tasks that
    // wait for `dbCaRun`; sooner, the removal finds them queued instead.
    epics_base_rs::runtime::task::sleep(Duration::from_millis(100)).await;
    db.put_record_field_from_ca("L1", "OUT", EpicsValue::String("NEW:OUT CA".into()))
        .await
        .unwrap();
    db.process_cp_links_on_connect().await;

    let want = ["R0:OUT", "R0:DOL", "R1:DOL", "R2:OUT", "R2:DOL", "NEW:OUT"].map(String::from);
    assert_opened(&lset, &want).await;
}

/// Boundary — links to this IOC's own records keep the same order among
/// themselves, past a network link whose open never returns: the `ao`, last
/// in the file, has the first event.
#[epics_macros_rs::epics_test]
async fn a_link_this_ioc_serves_keeps_its_place() {
    let lset = Arc::new(Opens {
        held: &["R:HELD"],
        ..Default::default()
    });
    let db = staged(
        &lset,
        r#"
record(ai, "S1") { field(VAL, "1") }
record(ai, "S2") { field(VAL, "2") }
record(ai, "S3") { field(VAL, "3") }
record(calc, "LOG") { field(CALC, "VAL*10+A") }
record(calc, "HELD") { field(INPA, "R:HELD CP") field(CALC, "A") }
record(calcout, "C1") { field(INPA, "S1 CP") field(CALC, "A") field(OUT, "LOG.A PP") }
record(calcout, "C2") { field(INPA, "S2 CP") field(CALC, "A") field(OUT, "LOG.A PP") }
record(ao, "O") { field(OMSL, "closed_loop") field(DOL, "S3 CP") field(OUT, "LOG.A PP") }
"#,
    )
    .await;
    db.process_cp_links_on_connect().await;
    let log = || db.get_pv("LOG").unwrap().to_f64().unwrap();
    calink_ioc::until("three holders process", || log() >= 100.0).await;
    assert_eq!(log(), 312.0);
}
