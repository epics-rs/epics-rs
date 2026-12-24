//! C decides the end of a scaler's cycle (`scalerRecord.c:471-481`: TIME, the
//! alarms, `monitor()`, VAL, the forward link) after the COUT and COUTP puts
//! (`:457`, `:463`), and the autocount restart (`:484-541`) after the forward
//! link. So a count restarted from COUT forwards nothing, TIME and VAL's event
//! are of this cycle, and a forward-link target reads the scaler IDLE.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use scaler_rs::MAX_SCALER_CHANNELS;
use scaler_rs::device_support::scaler_asyn::{ScalerAsynDeviceSupport, ScalerDriver};
use scaler_rs::records::scaler::ScalerRecord;

/// `scalerSupport.dbd`'s `device(scaler,INST_IO,devScalerAsyn,"Asyn Scaler")`.
static ASYN_SCALER: DevSup = DevSup {
    name: "devScalerAsyn",
    choice: "Asyn Scaler",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(7, &[2, 4, 5, 6], false),
};

/// One second of the default 1e7 Hz clock on channel 1.
struct OneSecond;

impl ScalerDriver for OneSecond {
    fn reset(&mut self) -> epics_base_rs::error::CaResult<()> {
        Ok(())
    }
    fn read(
        &mut self,
        counts: &mut [u32; MAX_SCALER_CHANNELS],
    ) -> epics_base_rs::error::CaResult<()> {
        counts[0] = 10_000_000;
        Ok(())
    }
    fn write_preset(&mut self, _: usize, preset: u32) -> epics_base_rs::error::CaResult<u32> {
        Ok(preset)
    }
    fn arm(&mut self, _: bool) -> epics_base_rs::error::CaResult<()> {
        Ok(())
    }
    fn register_done_interrupt(
        &mut self,
        _user: scaler_rs::device_support::scaler_asyn::DoneInterrupt,
    ) {
    }
    fn num_channels(&self) -> usize {
        1
    }
}

/// `SC` with `fields`, a counting forward-link target `SF`, and `others`.
async fn boot(fields: &str, others: &str) -> Arc<PvDatabase> {
    let db = format!(
        r#"
record(scaler, "SC") {{
    field(DTYP, "Asyn Scaler")
    field(OUT,  "@asyn(scalerPortD 0 0)")
    field(FREQ, "10000000")
    field(TP,   "1")
    field(FLNK, "SF")
    {fields}
}}
record(calc, "SF") {{
    field(CALC, "A+1")
    field(INPA, "SF")
    field(INPB, "SC.SS")
}}
{others}
"#
    );
    let (name, factory) = scaler_rs::scaler_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_device_support("scaler", &ASYN_SCALER, || {
            Box::new(ScalerAsynDeviceSupport::new(Box::new(OneSecond)))
        })
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

async fn process(db: &PvDatabase) {
    db.process_record_with_links("SC", &mut ProcStack::new())
        .await
        .unwrap();
}

async fn put_cnt(db: &PvDatabase, cnt: i16) {
    db.put_record_field_from_ca("SC", "CNT", EpicsValue::Short(cnt))
        .await
        .unwrap();
}

/// The hardware reports the count done and its interrupt processes the record.
async fn complete(db: &PvDatabase) {
    {
        let cell = db.get_record("SC").unwrap();
        let mut inst = cell.write();
        inst.record
            .as_any_mut()
            .and_then(|a| a.downcast_mut::<ScalerRecord>())
            .unwrap()
            .set_done();
    }
    process(db).await;
}

fn get(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

const RESTART: &str = r#"
record(calcout, "R") {
    field(CALC, "A=0")
    field(OOPT, "When Non-zero")
    field(OUT,  "SC.CNT")
}
"#;

/// R writes CNT = 1 back while the COUT put of the completion cycle is on the
/// stack: `:475` finds `us` out of IDLE, so VAL stays and SF does not process.
#[epics_base_rs::epics_test]
async fn a_count_restarted_from_cout_forwards_nothing() {
    let db = boot(r#"field(COUT, "R.A PP")"#, RESTART).await;
    put_cnt(&db, 1).await;
    complete(&db).await;
    assert_eq!(get(&db, "SF"), 0.0, "the count goes on");
    assert_eq!(get(&db, "SC.VAL"), 0.0, "and VAL is not its T yet");
    assert_eq!(get(&db, "SC.CNT"), 1.0);
}

/// Without the restart the same cycle forwards and copies T.
#[epics_base_rs::epics_test]
async fn a_count_left_done_forwards_and_copies_t() {
    let db = boot("", "").await;
    put_cnt(&db, 1).await;
    assert_eq!(get(&db, "SF"), 0.0, "counting");
    complete(&db).await;
    assert_eq!(get(&db, "SF"), 1.0);
    assert_eq!(get(&db, "SC.VAL"), 1.0);
}

/// `:480` before `:484`: SF, processed by the forward link of the cycle that
/// restarts the autocount, reads SS IDLE; the restart follows it.
#[epics_base_rs::epics_test]
async fn a_forward_link_target_reads_the_scaler_before_its_autocount_starts() {
    let db = boot(r#"field(CONT, "1")"#, "").await;
    process(&db).await;
    assert_eq!(get(&db, "SF"), 1.0);
    assert_eq!(get(&db, "SF.B"), 0.0, "SS as SF read it");
    assert_eq!(get(&db, "SC.SS"), 2.0, "COUNTING since");
}

/// `:472` after `:463`: TIME taken through TSEL is the one COUTP's target got
/// from this cycle, and VAL's event carries it.
#[epics_base_rs::epics_test]
async fn the_completion_cycle_is_stamped_after_its_outputs() {
    let db = boot(
        r#"field(COUTP, "TP.A PP") field(TSEL, "TP.TIME")"#,
        r#"record(calc, "TP") { field(CALC, "A") }"#,
    )
    .await;
    put_cnt(&db, 1).await;
    let mut val = {
        let cell = db.get_record("SC").unwrap();
        let mut inst = cell.write();
        inst.add_subscriber("VAL", 1, DbFieldType::Double, EventMask::VALUE.bits())
            .unwrap()
    };
    complete(&db).await;
    let time = |name: &str| db.get_record(name).unwrap().read().common.time;
    assert_eq!(time("SC"), time("TP"));
    let event = val.try_recv().expect("VAL is posted on completion");
    assert_eq!(event.time(), time("SC"));
}
