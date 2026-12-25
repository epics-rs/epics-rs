//! A soft port's inputs are read on every scaler read, as C's `dbGetField`
//! reads them: whatever field type one names, and whether or not its change
//! was posted.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset};
use epics_base_rs::server::records::longout::LongoutRecord;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;
use scaler_rs::MAX_SCALER_CHANNELS;
use scaler_rs::device_support::soft_port::SoftScalerPorts;

const DB: &str = r#"
record(waveform, "IN1") { field(FTVL, "LONG") field(NELM, "1") }
record(stringin, "IN2") {}
record(ai, "IN3") {}
record(longout, "IN4") { field(MDEL, "10") }
"#;

async fn port() -> (Arc<SoftScalerPorts>, Arc<PvDatabase>) {
    let ports = Arc::new(SoftScalerPorts::default());
    ports.configure("P", 4, "IN%d").unwrap();
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    ports.connect(&db);
    (ports, db)
}

/// What a read of the port counts on channel `ch`.
fn count(ports: &SoftScalerPorts, ch: usize) -> u32 {
    let driver = ports.device_support("P").unwrap().driver();
    let mut counts = [0u32; MAX_SCALER_CHANNELS];
    driver.lock().unwrap().read(&mut counts).unwrap();
    counts[ch]
}

async fn put(db: &PvDatabase, record: &str, value: EpicsValue) {
    db.put_record_field_from_ca(record, "VAL", value)
        .await
        .unwrap();
}

// RTEMS-EXEC-MODEL-ALLOW(12): checked, not waived — ran and passed on the exec
// backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p scaler-rs
// --test integration soft_port_inputs::`). No CA server is built; the reactor
// comes from `#[tokio::test]`, which the backend does not remove.
#[tokio::test(flavor = "multi_thread")]
async fn a_one_element_waveform_input_updates_its_count() {
    let (ports, db) = port().await;
    put(&db, "IN1", EpicsValue::LongArray(vec![7].into())).await;
    assert_eq!(count(&ports, 0), 7);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_stringin_input_updates_its_count() {
    let (ports, db) = port().await;
    put(&db, "IN2", EpicsValue::String("12".into())).await;
    assert_eq!(count(&ports, 1), 12);
    // C's `dbGetField` fails the conversion and leaves `counts[i]`.
    put(&db, "IN2", EpicsValue::String("none".into())).await;
    assert_eq!(count(&ports, 1), 12);
}

#[tokio::test(flavor = "multi_thread")]
async fn an_ai_input_updates_its_count() {
    let (ports, db) = port().await;
    put(&db, "IN3", EpicsValue::Double(5.0)).await;
    assert_eq!(count(&ports, 2), 5);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_change_inside_mdel_is_counted() {
    let (ports, db) = port().await;
    for v in [30, 35] {
        put(&db, "IN4", EpicsValue::Long(v)).await;
        assert_eq!(count(&ports, 3), v as u32);
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn an_input_replaced_between_two_reads_is_read_anew() {
    let (ports, db) = port().await;
    put(&db, "IN3", EpicsValue::Double(5.0)).await;
    let driver = ports.device_support("P").unwrap().driver();
    let mut counts = [0u32; MAX_SCALER_CHANNELS];
    let mut read = || {
        driver.lock().unwrap().read(&mut counts).unwrap();
        counts[2]
    };
    assert_eq!(read(), 5);
    db.remove_record("IN3").await;
    // C's `dbGetField` that fails leaves `counts[i]`.
    assert_eq!(read(), 5);
    db.add_record("IN3", Box::new(LongoutRecord::new(8)))
        .await
        .unwrap();
    assert_eq!(read(), 8);
}

static ASYN_SCALER: DevSup = DevSup {
    name: "devScalerAsyn",
    choice: "Asyn Scaler",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(7, &[2, 4, 5, 6], false),
};

/// Scaler `SC` on port `P`, whose inputs are `template`'s.
async fn scaler(template: &str, chans: usize) -> Arc<PvDatabase> {
    let ports = Arc::new(SoftScalerPorts::default());
    ports.configure("P", chans, template).unwrap();
    let (name, factory) = scaler_rs::scaler_record_factory();
    let dsets = Arc::clone(&ports);
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_device_support("scaler", &ASYN_SCALER, move || {
            Box::new(dsets.device_support("P").expect("P is configured"))
        })
        .db_string(
            r#"
record(longout, "IN1") { }
record(longout, "IN2") { field(VAL, "5") }
record(calc, "BACK1") { field(INPA, "SC.S1") field(CALC, "A") }
record(calc, "BACK2") { field(INPA, "SC.S2 PP") field(CALC, "A") }
record(scaler, "SC") {
    field(DTYP, "Asyn Scaler")
    field(OUT,  "@asyn(P 0 0)")
    field(COUT, "IN1")
    field(FREQ, "1")
    field(TP,   "5")
}
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    ports.connect(&db);
    db
}

async fn put_field(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify(record, field, value)
        .await
        .unwrap();
}

/// The scaler reads its inputs under its own hold, which is theirs: no order
/// of the two exists that another thread could reverse.
#[tokio::test(flavor = "multi_thread")]
async fn a_scaler_shares_a_lock_set_with_its_inputs() {
    let db = scaler("IN%d", 2).await;
    let set = |record: &str| db.lock_set_of(record).unwrap().id;
    assert_eq!(set("SC"), set("IN2"));
}

/// C's arm writes the zeros before `process()` goes on: `COUT` finds its
/// target cleared, and what it writes there is counted.
#[tokio::test(flavor = "multi_thread")]
async fn the_arms_zeros_precede_its_cout() {
    let db = scaler("IN%d", 2).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    let inputs = ["IN1", "IN2"].map(|name| db.get_pv(name).unwrap());
    assert_eq!(inputs, [EpicsValue::Long(1), EpicsValue::Long(0)]);
    put_field(&db, "SC", "PROC", EpicsValue::Char(1)).await;
    assert_eq!(db.get_pv("SC.S1").unwrap(), EpicsValue::ULong(1));
}

/// The zero counts although it posts nothing (IN2 at 5, MDEL 10).
#[tokio::test(flavor = "multi_thread")]
async fn an_arm_whose_zero_posts_nothing_counts_zero() {
    let db = scaler("IN%d", 2).await;
    put_field(&db, "IN2", "MDEL", EpicsValue::Double(10.0)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    assert_eq!(db.get_pv("SC.S2").unwrap(), EpicsValue::ULong(0));
}

/// C reads the inputs back once the zeros are written: one that refuses its
/// zero counts what it holds.
#[tokio::test(flavor = "multi_thread")]
async fn an_input_that_keeps_its_count_shows_it_after_a_stop() {
    let db = scaler("IN%d", 2).await;
    put_field(&db, "IN2", "DISP", EpicsValue::Char(1)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(0)).await;
    let shown = ["SC.S1", "SC.S2"].map(|name| db.get_pv(name).unwrap());
    assert_eq!(shown, [EpicsValue::ULong(0), EpicsValue::ULong(5)]);
}

/// C `scalerArm(0)` writes the zeros too, and so does the arm that
/// autocount makes after the record's forward link.
#[tokio::test(flavor = "multi_thread")]
async fn a_disarm_and_an_autocount_arm_zero_the_inputs() {
    let db = scaler("IN%d", 2).await;
    // No periodic read of the arm lands after the autocount one.
    put_field(&db, "SC", "RATE", EpicsValue::Float(0.0)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    put_field(&db, "IN2", "VAL", EpicsValue::Long(9)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(0)).await;
    assert_eq!(db.get_pv("IN2").unwrap(), EpicsValue::Long(0));

    put_field(&db, "IN2", "VAL", EpicsValue::Long(9)).await;
    put_field(&db, "SC", "CONT", EpicsValue::Short(1)).await;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while db.get_pv("IN2").unwrap() != EpicsValue::Long(0) {
        assert!(
            std::time::Instant::now() < deadline,
            "autocount never armed"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(db.get_pv("SC.S2").unwrap(), EpicsValue::ULong(9));
}

/// A field of the scaler itself resolves as an input and counts what it
/// already held: `process()`, which has the record borrowed, reads it nowhere.
#[tokio::test(flavor = "multi_thread")]
async fn a_scaler_that_counts_itself_processes() {
    let db = scaler("SC.S%d", 8).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    put_field(&db, "SC", "PROC", EpicsValue::Char(1)).await;
    assert_eq!(db.get_pv("SC.S1").unwrap(), EpicsValue::ULong(0));
    assert_eq!(db.get_pv("SC.CNT").unwrap(), EpicsValue::Short(1));
}

/// An input whose link leads back to the scaler is read as any other, by
/// `process()`, the display refresh and the autocount: C's `dbGet` takes the
/// value alone, and never asks the link's target for its metadata.
#[tokio::test(flavor = "multi_thread")]
async fn an_input_linked_to_the_scaler_is_counted() {
    let db = scaler("BACK%d.A", 2).await;
    let shown = || ["SC.S1", "SC.S2"].map(|name| db.get_pv(name).unwrap());
    // A `dbPut` leaves the calc unprocessed, so its link keeps the value.
    let count = async |counts: [u32; 2]| {
        for (name, n) in ["BACK1.A", "BACK2.A"].into_iter().zip(counts) {
            db.put_pv(name, EpicsValue::Double(n.into())).await.unwrap();
        }
    };
    let refreshed = async |counts: [u32; 2]| {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while shown() != counts.map(EpicsValue::ULong) {
            let now = std::time::Instant::now();
            assert!(now < deadline, "{:?}, not {counts:?}", shown());
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    };
    // No count here reaches its preset.
    put_field(&db, "SC", "TP", EpicsValue::Double(1000.0)).await;
    put_field(&db, "SC", "TP1", EpicsValue::Double(1000.0)).await;
    put_field(&db, "SC", "RATE", EpicsValue::Float(0.0)).await;
    put_field(&db, "SC", "CNT", EpicsValue::Short(1)).await;
    count([7, 3]).await;
    put_field(&db, "SC", "PROC", EpicsValue::Char(1)).await;
    assert_eq!(shown(), [7, 3].map(EpicsValue::ULong));

    put_field(&db, "SC", "RATE", EpicsValue::Float(60.0)).await;
    put_field(&db, "SC", "PROC", EpicsValue::Char(1)).await;
    count([8, 4]).await;
    refreshed([8, 4]).await;

    put_field(&db, "SC", "CNT", EpicsValue::Short(0)).await;
    put_field(&db, "SC", "RAT1", EpicsValue::Float(60.0)).await;
    put_field(&db, "SC", "CONT", EpicsValue::Short(1)).await;
    count([9, 5]).await;
    refreshed([9, 5]).await;
    assert_eq!(db.get_pv("SC.CNT").unwrap(), EpicsValue::Short(0));
}
