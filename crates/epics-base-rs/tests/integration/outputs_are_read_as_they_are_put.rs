//! A record with several output links puts each value as it stands when its
//! link is driven: C hands `&prec->field` to every `dbPutLink`
//! (`transformRecord.c:606-612`, `dfanoutRecord.c:301-343`,
//! `aSubRecord.c:234-240`, `seqRecord.c:256-275`), so what the chain of one
//! output puts back into the record is what the next output sends. The
//! expected numbers were read from a C IOC running the same records.

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    AlarmSeverity, CommonFields, FieldDesc, ProcessOutcome, Record,
};
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

type Db = Arc<PvDatabase>;

async fn ioc(db: &str) -> Db {
    let db = IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    db.ioc_init().await;
    db
}

async fn put(db: &Db, record: &str, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify(record, field, value)
        .await
        .unwrap();
}

fn vals<const N: usize>(db: &Db, pvs: [&str; N]) -> [f64; N] {
    pvs.map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

/// Until the sequence `record` started has run.
async fn done(db: &Db, record: &str) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while db.get_record(record).unwrap().read().is_processing() {
        assert!(
            std::time::Instant::now() < deadline,
            "{record} never finished its chain"
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_transform_output_puts_what_the_output_before_it_left() {
    let db = ioc(r#"
record(transform, "T") { field(OUTA, "TA.A PP") field(OUTB, "TB") }
record(calcout, "TA") { field(CALC, "A+10") field(OUT, "T.B") }
record(ao, "TB") {}
"#)
    .await;
    put(&db, "T", "A", EpicsValue::Double(1.0)).await;
    assert_eq!(vals(&db, ["TA.A", "T.B", "TB"]), [1.0, 11.0, 11.0]);
}

#[epics_macros_rs::epics_test]
async fn a_dfanout_output_puts_what_the_output_before_it_left() {
    let db = ioc(r#"
record(dfanout, "D") { field(OUTA, "DA.A PP") field(OUTB, "DB") }
record(calcout, "DA") { field(CALC, "A+10") field(OUT, "D.VAL") }
record(ao, "DB") {}
"#)
    .await;
    put(&db, "D", "VAL", EpicsValue::Double(1.0)).await;
    assert_eq!(vals(&db, ["DA.A", "D.VAL", "DB"]), [1.0, 11.0, 11.0]);
}

#[epics_macros_rs::epics_test]
async fn an_asub_output_puts_what_the_output_before_it_left() {
    let db = ioc(r#"
record(aSub, "S") {
    field(FTVA, "DOUBLE") field(FTVB, "DOUBLE")
    field(OUTA, "SA.A PP") field(OUTB, "SB")
}
record(calcout, "SA") { field(CALC, "A+7") field(OUT, "S.VALB") }
record(ao, "SB") {}
"#)
    .await;
    db.process_record("S").await.unwrap();
    assert_eq!(vals(&db, ["S.VALB", "SB"]), [7.0, 7.0]);
}

/// Records loaded with no output wired: what is wired later is put, and what
/// is blanked again is not.
#[epics_macros_rs::epics_test]
async fn an_output_wired_while_the_ioc_runs_is_put_until_it_is_cleared() {
    let db = ioc(r#"
record(transform, "T") {}
record(aSub, "S") { field(FTVU, "DOUBLE") }
record(ao, "TB") {}
record(ao, "SB") {}
"#)
    .await;
    let link = |text: &str| EpicsValue::String(text.into());
    let cycle = async |value: f64| {
        put(&db, "T", "B", EpicsValue::Double(value)).await;
        put(&db, "S", "VALU", EpicsValue::Double(value)).await;
        db.process_record("T").await.unwrap();
        db.process_record("S").await.unwrap();
        vals(&db, ["TB", "SB"])
    };
    assert_eq!(cycle(1.0).await, [0.0, 0.0]);
    put(&db, "T", "OUTB", link("TB")).await;
    put(&db, "S", "OUTU", link("SB")).await;
    assert_eq!(cycle(2.0).await, [2.0, 2.0]);
    put(&db, "T", "OUTB", link(" ")).await;
    put(&db, "S", "OUTU", link("")).await;
    assert_eq!(cycle(3.0).await, [2.0, 2.0]);
}

/// The first group's chain moves the second group's DO2, and takes back the
/// hour its DLY2 asked for.
#[epics_macros_rs::epics_test]
async fn a_seq_group_runs_with_what_the_group_before_it_left() {
    let db = ioc(r#"
record(seq, "Q") {
    field(DLY1, "0") field(DO1, "1") field(LNK1, "QA.A PP")
    field(DLY2, "3600") field(DO2, "2") field(LNK2, "QB")
}
record(calcout, "QA") { field(CALC, "A+10") field(OUT, "Q.DO2") field(FLNK, "QD") }
record(ao, "QD") { field(VAL, "0") field(OUT, "Q.DLY2") }
record(ao, "QB") {}
"#)
    .await;
    db.process_record("Q").await.unwrap();
    done(&db, "Q").await;
    assert_eq!(vals(&db, ["Q.DO2", "QB", "Q.DLY2"]), [11.0, 11.0, 0.0]);
}

/// A negative zero read over a zero is stored, and sent with its sign.
#[epics_macros_rs::epics_test]
async fn a_seq_group_sends_the_zero_it_read() {
    let db = ioc(r#"
record(seq, "Z") { field(DLY1, "0") field(DOL1, "ZI") field(DO1, "0") field(LNK1, "ZO.A PP") }
record(ao, "ZI") { field(VAL, "-0.0") }
record(calc, "ZO") { field(CALC, "A") }
"#)
    .await;
    db.process_record("Z").await.unwrap();
    done(&db, "Z").await;
    assert!(vals(&db, ["ZO.A"])[0].is_sign_negative());
}

/// A client's put to LNKn and DOn while the group waits out its delay.
#[epics_macros_rs::epics_test]
async fn a_seq_group_takes_the_link_and_value_put_during_its_delay() {
    let db = ioc(r#"
record(seq, "R") { field(DLY1, "1") field(DO1, "4") field(LNK1, "R1") }
record(ao, "R1") {}
record(ao, "R2") {}
"#)
    .await;
    // Again only when the puts lost the race against the delay.
    for round in 1.. {
        put(&db, "R", "LNK1", EpicsValue::String("R1".into())).await;
        put(&db, "R", "DO1", EpicsValue::Double(4.0)).await;
        db.process_record("R").await.unwrap();
        put(&db, "R", "LNK1", EpicsValue::String("R2".into())).await;
        put(&db, "R", "DO1", EpicsValue::Double(5.0)).await;
        let in_time = db.get_record("R").unwrap().read().is_processing();
        done(&db, "R").await;
        if in_time {
            assert_eq!(vals(&db, ["R1", "R2"]), [0.0, 5.0]);
            return;
        }
        assert!(round < 10, "the puts never beat a 1 s delay");
        put(&db, "R1", "VAL", EpicsValue::Double(0.0)).await;
        put(&db, "R2", "VAL", EpicsValue::Double(0.0)).await;
    }
}

/// A type whose outputs are all link pairs, INVALID on every cycle, with
/// IVOA at "Set output to IVOV".
#[derive(Default)]
struct HeldAtIvov {
    val: f64,
}

static HELD_AT_IVOV: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc::new("IVOA", DbFieldType::Short, false),
    FieldDesc::new("IVOV", DbFieldType::Double, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUTA", DbFieldType::String, false)
    },
];

impl Record for HeldAtIvov {
    fn record_type(&self) -> &'static str {
        "held_at_ivov_test"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.val = 1.0;
        Ok(ProcessOutcome::complete())
    }
    fn check_alarms(&mut self, common: &mut CommonFields) {
        common.nsev = AlarmSeverity::Invalid;
    }
    fn declares_multi_output_links(&self) -> bool {
        true
    }
    fn multi_output_links(&self) -> &[(&'static str, &'static str)] {
        &[("OUTA", "VAL")]
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            "IVOA" => Some(EpicsValue::Short(2)),
            "IVOV" => Some(EpicsValue::Double(7.0)),
            "OUTA" => Some(EpicsValue::String("".into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if name == "VAL" {
            self.val = value.to_f64().unwrap();
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        HELD_AT_IVOV
    }
}

#[epics_macros_rs::epics_test]
async fn an_invalid_cycle_stores_ivov_with_no_output_wired() {
    let db = PvDatabase::new();
    db.add_record("H", Box::new(HeldAtIvov::default()))
        .await
        .unwrap();
    db.process_record_with_links("H", &mut ProcStack::new())
        .await
        .unwrap();
    assert_eq!(db.get_pv("H").unwrap(), EpicsValue::Double(7.0));
}
