//! ODLY and an OUT put with a callback are two waits of one cycle: the pass
//! the delay ends runs `execOutput`, which starts the put
//! (`calcoutRecord.c:294-300`), and the pass its callback ends puts nothing.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{
    LinkPutOp, LinkRef, LinkSet, ProcStack, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::EpicsValue;

const CA: &str = "R:X CA";
const PVA: &str = r#"{pva:"R:X"}"#;

/// Takes a put at once and answers it on a permit, with an error when `down`.
struct Remote {
    puts: Arc<Mutex<Vec<(f64, LinkPutOp)>>>,
    admission: PutAdmission,
    answer: Arc<tokio::sync::Semaphore>,
    down: bool,
}

#[epics_base_rs::async_trait]
impl LinkSet for Remote {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.admission == PutAdmission::Connected
    }
    fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
        self.admission
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        _: LinkRef<'_>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> Result<(), String> {
        self.puts
            .lock()
            .unwrap()
            .push((value.to_f64().unwrap(), op));
        self.answer.acquire().await.unwrap().forget();
        if self.down {
            return Err("disconnected".into());
        }
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    puts: Arc<Mutex<Vec<(f64, LinkPutOp)>>>,
    answer: Arc<tokio::sync::Semaphore>,
}

/// Record `C` of `rtype` puts VAL, 1 after its first cycle, to `out`; `F`
/// counts the cycles it finishes and `E` its output events.
async fn rig(rtype: &str, fields: &str, out: &str, admission: PutAdmission, down: bool) -> Rig {
    let out = out.replace('"', "\\\"");
    let db = format!(
        r#"record({rtype},"C"){{field(CALC,"VAL+1") field(OUT,"{out}") field(OEVT,"7")
             field(FLNK,"F") {fields}}}
           record(calc,"F"){{field(CALC,"VAL+1")}}
           record(calc,"E"){{field(CALC,"VAL+1") field(SCAN,"Event") field(EVNT,"7")}}
           record(calc,"T"){{field(CALC,"VAL+1")}}"#
    );
    let puts = Arc::new(Mutex::new(Vec::new()));
    let answer = Arc::new(tokio::sync::Semaphore::new(0));
    let lset = Arc::new(Remote {
        puts: puts.clone(),
        admission,
        answer: answer.clone(),
        down,
    });
    let pva = lset.clone();
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_link_type("pva", |db| async move {
            db.register_link_set("pva", pva).await;
            Vec::new()
        })
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    epics_base_rs::runtime::task::background_init();
    db.register_link_set("ca", lset).await;
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    db.scan_control().run();
    Rig { db, puts, answer }
}

impl Rig {
    async fn process(&self) {
        self.db
            .process_record_with_links("C", &mut ProcStack::new())
            .await
            .unwrap();
    }
    /// Ends the delay, too long to end by itself.
    async fn expire(&self) {
        self.db
            .process_record_continuation("C", &mut ProcStack::new())
            .await
            .unwrap();
    }
    fn busy(&self) -> bool {
        self.db.get_record("C").unwrap().read().is_processing()
    }
    fn number(&self, pv: &str) -> f64 {
        self.db.get_pv(pv).unwrap().to_f64().unwrap()
    }
    fn puts(&self) -> Vec<(f64, LinkPutOp)> {
        self.puts.lock().unwrap().clone()
    }
    async fn until(&self, what: &str, holds: impl Fn(&Self) -> bool) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !holds(self) {
            assert!(std::time::Instant::now() < deadline, "never {what}");
            epics_base_rs::runtime::task::yield_now().await;
        }
    }
}

/// `C`, processed by a put callback, waits its delay and then its put; each
/// wait holds a process that comes during it, and the callback is answered
/// after the second.
async fn waits_twice(rtype: &str, fields: &str, out: &str) {
    let what = format!("{rtype} to {out}");
    let r = rig(
        rtype,
        &format!(r#"field(ODLY,"100") {fields}"#),
        out,
        PutAdmission::Connected,
        false,
    )
    .await;
    let mut answered =
        r.db.put_record_field_from_ca("C", "PROC", EpicsValue::Char(1))
            .await
            .unwrap()
            .into_handle()
            .expect("C waits");
    r.process().await;
    r.db.sync_external_link_puts().await;
    assert!(r.busy(), "{what}: the delay");
    assert_eq!(r.puts(), [], "{what}: nothing before the delay ends");

    r.expire().await;
    r.until("put", |r| !r.puts().is_empty()).await;
    r.until("posted OEVT", |r| r.number("E") == 1.0).await;
    r.process().await;
    assert!(r.busy(), "{what}: the put is out");
    assert_eq!(r.number("F"), 0.0, "{what}: FLNK waits for the put");
    assert!(answered.try_recv().is_err(), "{what}: answered early");

    r.answer.add_permits(8);
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, answered)
        .await
        .expect("answered")
        .unwrap();
    r.db.sync_external_link_puts().await;
    assert!(!r.busy(), "{what}: done");
    assert_eq!(r.puts(), [(1.0, LinkPutOp::Async)], "{what}: put once");
    assert_eq!((r.number("F"), r.number("E")), (1.0, 1.0), "{what}");
}

#[epics_macros_rs::epics_test]
async fn a_calcout_puts_when_its_delay_ends_and_waits_for_the_put() {
    let soft = r#"field(DTYP,"Async Soft Channel")"#;
    waits_twice("calcout", soft, CA).await;
    waits_twice("calcout", soft, PVA).await;
}

#[epics_macros_rs::epics_test]
async fn wait_puts_when_the_delay_ends_and_waits_for_the_put() {
    for rtype in ["scalcout", "acalcout"] {
        waits_twice(rtype, r#"field(WAIT,"Wait")"#, CA).await;
    }
}

/// The delay's own timer, and a second cycle after the first.
#[epics_macros_rs::epics_test]
async fn every_delayed_cycle_puts_once() {
    for (rtype, wait) in [
        ("calcout", r#"field(DTYP,"Async Soft Channel")"#),
        ("scalcout", r#"field(WAIT,"Wait")"#),
        ("acalcout", r#"field(WAIT,"Wait")"#),
    ] {
        let fields = format!(r#"field(ODLY,"0.02") {wait}"#);
        let r = rig(rtype, &fields, CA, PutAdmission::Connected, false).await;
        r.answer.add_permits(8);
        for cycle in [1.0, 2.0] {
            r.process().await;
            r.until("done", |r| r.number("F") == cycle && !r.busy())
                .await;
        }
        let once = |v| (v, LinkPutOp::Async);
        assert_eq!(r.puts(), [once(1.0), once(2.0)], "{rtype}");
    }
}

/// A DB link has no `putAsync`, and only a `CA_LINK` waits for WAIT
/// (`devsCalcoutSoft.c:78`): the pass the delay ends finishes the cycle.
#[epics_macros_rs::epics_test]
async fn an_out_without_a_callback_ends_the_cycle_with_the_delay() {
    let soft = r#"field(ODLY,"100") field(DTYP,"Async Soft Channel")"#;
    let wait = r#"field(ODLY,"100") field(WAIT,"Wait")"#;
    for (rtype, fields, out) in [
        ("calcout", soft, "T.A PP"),
        ("scalcout", wait, "T.A PP"),
        ("acalcout", wait, "T.A PP"),
        ("scalcout", wait, PVA),
        ("acalcout", wait, PVA),
    ] {
        let r = rig(rtype, fields, out, PutAdmission::Connected, false).await;
        r.process().await;
        assert_eq!((r.busy(), r.number("T")), (true, 0.0), "{rtype} {out}");
        r.expire().await;
        assert_eq!((r.busy(), r.number("F")), (false, 1.0), "{rtype} {out}");
        if out == PVA {
            r.until("put", |r| !r.puts().is_empty()).await;
            assert_eq!(r.puts(), [(1.0, LinkPutOp::Plain)], "{rtype} {out}");
        } else {
            assert_eq!((r.number("T.A"), r.number("T")), (1.0, 1.0), "{rtype}");
        }
    }
}

/// A put the link refuses alarms the pass that made it and holds nothing;
/// one its server never answers ends the cycle, and is not made again.
#[epics_macros_rs::epics_test]
async fn a_put_that_fails_does_not_hold_the_record() {
    for (rtype, wait) in [
        ("calcout", r#"field(DTYP,"Async Soft Channel")"#),
        ("scalcout", r#"field(WAIT,"Wait")"#),
        ("acalcout", r#"field(WAIT,"Wait")"#),
    ] {
        let fields = format!(r#"field(ODLY,"100") {wait}"#);
        let r = rig(rtype, &fields, CA, PutAdmission::Refused, false).await;
        r.process().await;
        r.expire().await;
        assert!(!r.busy(), "{rtype}: refused");
        assert_eq!(
            (r.number("C.STAT"), r.number("C.SEVR"), r.number("F")),
            (14.0, 3.0, 1.0),
            "{rtype}: LINK/INVALID, and FLNK"
        );
        assert_eq!(r.puts(), [], "{rtype}");

        let r = rig(rtype, &fields, CA, PutAdmission::Connected, true).await;
        r.process().await;
        r.expire().await;
        r.until("put", |r| !r.puts().is_empty()).await;
        assert!(r.busy(), "{rtype}: the put is out");
        r.answer.add_permits(8);
        r.until("done", |r| r.number("F") == 1.0 && !r.busy()).await;
        r.db.sync_external_link_puts().await;
        assert_eq!(r.puts(), [(1.0, LinkPutOp::Async)], "{rtype}");
    }
}

/// `execOutput` decides IVOA ahead of the put, WAIT or not
/// (`sCalcoutRecord.c:780-803`).
#[epics_macros_rs::epics_test]
async fn wait_puts_what_ivoa_leaves() {
    let invalid = r#"field(WAIT,"Wait") field(HIHI,"0.5") field(HHSV,"INVALID")
                     field(DOPT,"Use OCAL") field(OCAL,"VAL")"#;
    for rtype in ["scalcout", "acalcout"] {
        let set = format!(r#"{invalid} field(IVOA,"Set output to IVOV") field(IVOV,"77")"#);
        let r = rig(rtype, &set, CA, PutAdmission::Connected, false).await;
        r.process().await;
        r.until("put", |r| !r.puts().is_empty()).await;
        assert_eq!(r.puts(), [(77.0, LinkPutOp::Async)], "{rtype}");
        assert!(r.busy(), "{rtype}");

        let none = format!(r#"{invalid} field(IVOA,"Don't drive outputs")"#);
        let r = rig(rtype, &none, CA, PutAdmission::Connected, false).await;
        r.process().await;
        r.db.sync_external_link_puts().await;
        assert_eq!((r.puts().len(), r.busy()), (0, false), "{rtype}");
        assert_eq!(r.number("F"), 1.0, "{rtype}");
    }
}

/// The client's cancel takes its answer and nothing of the cycle.
#[epics_macros_rs::epics_test]
async fn a_cancelled_put_callback_leaves_the_cycle_its_put() {
    let fields = r#"field(ODLY,"100") field(DTYP,"Async Soft Channel")"#;
    let r = rig("calcout", fields, CA, PutAdmission::Connected, false).await;
    let answered =
        r.db.put_record_field_from_ca("C", "PROC", EpicsValue::Char(1))
            .await
            .unwrap()
            .into_handle()
            .expect("C waits");
    drop(answered);
    r.db.cancel_unanswerable_notify("C");
    assert!(r.busy(), "the delay goes on");
    r.expire().await;
    r.until("put", |r| !r.puts().is_empty()).await;
    assert!(r.busy(), "the put is out");
    r.answer.add_permits(8);
    r.until("done", |r| r.number("F") == 1.0 && !r.busy()).await;
    assert_eq!(r.puts(), [(1.0, LinkPutOp::Async)]);
}
