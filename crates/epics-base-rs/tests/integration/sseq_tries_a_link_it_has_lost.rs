//! A step whose link resolved once and is down now reads and puts all the
//! same, and the read or put fails by itself: C asks for the type only while
//! it is unknown (sseqRecord.c:640, :708). A refused put-callback aborts the
//! sequence (:722-726), a failed `dbPutLink` or `dbGetLink` raises
//! LINK/INVALID and the sequence goes on. A link that never resolved is
//! skipped in silence (`default: break`).

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::database::{
    LinkDbfType, LinkMetadata, LinkPutOp, LinkRef, LinkSet, ProcStack, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::EpicsValue;

const LINK_ALARM: f64 = 14.0;
const NO_ALARM: f64 = 0.0;
const DBF_UNKNOWN: f64 = -1.0;
const DBF_STRING: f64 = 0.0;
const DBF_DOUBLE: f64 = 10.0;

/// CA channels by name, each up or down. A put to `HOLD` is answered once
/// that channel drops, as the CA client answers it.
#[derive(Default)]
struct Ca {
    up: Mutex<HashSet<String>>,
    strings: AtomicBool,
    puts: Mutex<Vec<(String, EpicsValue)>>,
}

fn name(link: LinkRef<'_>) -> String {
    String::from_utf8(link.name.to_vec()).unwrap()
}

impl Ca {
    fn set(&self, name: &str, up: bool) {
        let mut set = self.up.lock().unwrap();
        if up {
            set.insert(name.into());
        } else {
            set.remove(name);
        }
    }

    fn is_up(&self, name: &str) -> bool {
        self.up.lock().unwrap().contains(name)
    }
}

#[async_trait::async_trait]
impl LinkSet for Ca {
    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        self.is_up(&name(link))
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.is_connected(link).then_some(EpicsValue::Double(9.0))
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
    fn link_metadata(&self, link: LinkRef<'_>) -> Option<LinkMetadata> {
        let dbf = if self.strings.load(Ordering::Relaxed) {
            LinkDbfType::String
        } else {
            LinkDbfType::Double
        };
        self.is_connected(link).then(|| LinkMetadata {
            dbf_type: Some(dbf),
            element_count: Some(1),
            ..LinkMetadata::default()
        })
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        value: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        let name = name(link);
        self.puts.lock().unwrap().push((name.clone(), value));
        while name == "HOLD" && self.is_up(&name) {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        }
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    ca: Arc<Ca>,
}

/// One sseq per entry of `steps`, its step 1 as the entry says with `X` and
/// `E` the record's own channels, and its step 2 a plain put of 6 to `E`.
async fn rig(steps: &[(&str, &str)], up: &[&str]) -> Rig {
    let ca = Arc::new(Ca::default());
    for name in up {
        ca.set(name, true);
    }
    let mut records = String::new();
    for (rec, step1) in steps {
        ca.set(&format!("{rec}:E"), true);
        records += &format!(
            r#"record(sseq, "{rec}") {{ field(DO1, "5") {} field(DO2, "6") field(LNK2, "{rec}:E CA") }}
"#,
            step1.replace('$', rec)
        );
    }
    let lset = ca.clone();
    let ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_link_type("ca", move |db| async move {
            db.register_link_set("ca", lset).await;
            Vec::new()
        })
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    Rig { db, ca }
}

async fn until(what: &str, fact: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !fact() {
        assert!(std::time::Instant::now() < deadline, "never saw {what}");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

impl Rig {
    fn read(&self, pv: &str) -> f64 {
        self.db.get_pv(pv).unwrap().to_f64().unwrap()
    }

    async fn settled(&self, pv: &str, want: f64) {
        until(&format!("{pv} = {want}"), || self.read(pv) == want).await;
    }

    fn set_trio(&self, up: bool) {
        for name in TRIO_UP {
            self.ca.set(name, up);
        }
    }

    async fn types_settled(&self, want: f64) {
        for pv in ["W.LT1", "N.LT1", "D.DT1"] {
            self.settled(pv, want).await;
        }
    }

    async fn put_field(&self, rec: &str, field: &str, value: EpicsValue) {
        self.db
            .put_record_field_from_ca(rec, field, value)
            .await
            .unwrap();
    }

    async fn start(&self, rec: &str) {
        self.db
            .process_record_with_links(rec, &mut ProcStack::new())
            .await
            .or_else(epics_base_rs::error::CaError::unless_process_status)
            .unwrap();
    }

    /// `rec`'s STAT once its sequence is over, and the puts it made.
    async fn finished(&self, rec: &str) -> Seen {
        self.settled(&format!("{rec}.BUSY"), 0.0).await;
        // The puts are queued by now, not yet at the link set.
        self.db.sync_external_link_puts().await;
        let puts = std::mem::take(&mut *self.ca.puts.lock().unwrap());
        (self.read(&format!("{rec}.STAT")), puts)
    }

    async fn run(&self, rec: &str) -> Seen {
        self.start(rec).await;
        self.finished(rec).await
    }

    async fn trio_runs(&self, want: [Seen; 3]) {
        for ((rec, _), want) in TRIO.into_iter().zip(want) {
            assert_eq!(self.run(rec).await, want, "{rec}");
        }
    }
}

type Seen = (f64, Vec<(String, EpicsValue)>);

fn put(name: &str, value: f64) -> (String, EpicsValue) {
    (name.into(), EpicsValue::Double(value))
}

/// The link under test as a waiting LNK, a plain LNK and a DOL.
const TRIO: [(&str, &str); 3] = [
    ("W", r#"field(LNK1, "$:X CA") field(WAIT1, "Wait")"#),
    ("N", r#"field(LNK1, "$:X CA")"#),
    ("D", r#"field(DOL1, "$:X CA") field(LNK1, "$:E CA")"#),
];
const TRIO_UP: [&str; 3] = ["W:X", "N:X", "D:X"];

/// The trio with a link each that never connects: it keeps `checkLinks`
/// running, and a pass resets every type of the record (sseqRecord.c:881,
/// :940).
async fn trio_beside_a_dead_link() -> Rig {
    let steps = TRIO.map(|(rec, step1)| (rec, format!(r#"{step1} field(LNK9, "NOBODY CA")"#)));
    let steps = steps.each_ref().map(|(rec, step1)| (*rec, step1.as_str()));
    rig(&steps, &TRIO_UP).await
}

fn tried_and_failed() -> [Seen; 3] {
    [
        (NO_ALARM, vec![]),
        (LINK_ALARM, vec![put("N:E", 6.0)]),
        (LINK_ALARM, vec![put("D:E", 5.0), put("D:E", 6.0)]),
    ]
}

fn skipped() -> [Seen; 3] {
    [
        (NO_ALARM, vec![put("W:E", 6.0)]),
        (NO_ALARM, vec![put("N:E", 6.0)]),
        (NO_ALARM, vec![put("D:E", 5.0), put("D:E", 6.0)]),
    ]
}

fn done() -> [Seen; 3] {
    [
        (NO_ALARM, vec![put("W:X", 5.0), put("W:E", 6.0)]),
        (NO_ALARM, vec![put("N:X", 5.0), put("N:E", 6.0)]),
        (NO_ALARM, vec![put("D:E", 9.0), put("D:E", 6.0)]),
    ]
}

#[epics_macros_rs::epics_test]
async fn a_link_that_never_resolved_is_skipped() {
    let rig = rig(&TRIO, &[]).await;
    rig.trio_runs(skipped()).await;
}

/// No step has used the link yet: only `checkLinks` saw its type.
#[epics_macros_rs::epics_test]
async fn a_link_lost_before_its_first_step_is_tried() {
    let rig = rig(&TRIO, &TRIO_UP).await;
    rig.types_settled(DBF_DOUBLE).await;
    rig.set_trio(false);
    rig.trio_runs(tried_and_failed()).await;
}

#[epics_macros_rs::epics_test]
async fn a_lost_link_is_tried_after_check_links_reset_its_type() {
    let rig = trio_beside_a_dead_link().await;
    rig.types_settled(DBF_DOUBLE).await;
    rig.set_trio(false);
    rig.types_settled(DBF_UNKNOWN).await;
    rig.trio_runs(tried_and_failed()).await;
}

/// Only a step saw the type: the sequence runs before the first `checkLinks`.
#[epics_macros_rs::epics_test]
async fn a_link_only_a_step_resolved_is_tried_once_lost() {
    let rig = rig(&TRIO, &TRIO_UP).await;
    rig.trio_runs(done()).await;
    rig.set_trio(false);
    let mut want = tried_and_failed();
    // Step 1 keeps the value the last read left.
    want[2].1[0] = put("D:E", 9.0);
    rig.trio_runs(want).await;
}

/// The put in flight is answered by the drop and the sequence goes on; the
/// next sequence is refused.
#[epics_macros_rs::epics_test]
async fn a_link_lost_while_its_step_waits_is_refused_next_time() {
    let hold = r#"field(LNK1, "HOLD CA") field(WAIT1, "Wait")"#;
    let rig = rig(&[("S", hold)], &["HOLD"]).await;
    rig.start("S").await;
    until("the put", || !rig.ca.puts.lock().unwrap().is_empty()).await;
    rig.ca.set("HOLD", false);
    assert_eq!(
        rig.finished("S").await,
        (NO_ALARM, vec![put("HOLD", 5.0), put("S:E", 6.0)])
    );
    assert_eq!(rig.run("S").await, (NO_ALARM, vec![]));
}

/// A later step's link drops while an earlier step waits.
#[epics_macros_rs::epics_test]
async fn a_link_lost_while_an_earlier_step_waits_is_tried() {
    let hold =
        r#"field(LNK1, "HOLD CA") field(WAIT1, "Wait") field(DO3, "7") field(LNK3, "$:X CA")"#;
    let rig = rig(&[("S", hold)], &["HOLD", "S:X"]).await;
    rig.settled("S.LT3", DBF_DOUBLE).await;
    rig.start("S").await;
    until("the put", || !rig.ca.puts.lock().unwrap().is_empty()).await;
    rig.ca.set("S:X", false);
    rig.ca.set("HOLD", false);
    assert_eq!(
        rig.finished("S").await,
        (LINK_ALARM, vec![put("HOLD", 5.0), put("S:E", 6.0)])
    );
}

#[epics_macros_rs::epics_test]
async fn a_link_back_before_its_step_is_used() {
    let rig = trio_beside_a_dead_link().await;
    rig.types_settled(DBF_DOUBLE).await;
    rig.set_trio(false);
    rig.types_settled(DBF_UNKNOWN).await;
    rig.set_trio(true);
    rig.trio_runs(done()).await;
}

/// A new link is of no known type, whatever the old one was.
#[epics_macros_rs::epics_test]
async fn a_link_put_to_a_dead_pv_after_a_live_one_is_skipped() {
    let rig = rig(&TRIO, &TRIO_UP).await;
    rig.types_settled(DBF_DOUBLE).await;
    rig.trio_runs(done()).await;
    for (rec, field) in [("W", "LNK1"), ("N", "LNK1"), ("D", "DOL1")] {
        rig.put_field(rec, field, EpicsValue::String("NOBODY CA".into()))
            .await;
    }
    rig.put_field("D", "DO1", EpicsValue::Double(5.0)).await;
    rig.trio_runs(skipped()).await;
}

/// A channel that came back as another type is put to as that type.
#[epics_macros_rs::epics_test]
async fn a_live_links_type_replaces_the_old_one() {
    let rig = rig(&TRIO[1..2], &["N:X"]).await;
    rig.settled("N.LT1", DBF_DOUBLE).await;
    rig.ca.strings.store(true, Ordering::Relaxed);
    let (stat, puts) = rig.run("N").await;
    assert_eq!(stat, NO_ALARM);
    assert_eq!(puts[0], ("N:X".into(), EpicsValue::String("5".into())));
    assert_eq!(rig.read("N.LT1"), DBF_STRING);
    rig.ca.set("N:X", false);
    assert_eq!(rig.run("N").await.0, LINK_ALARM);
}
