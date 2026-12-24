//! A soft port's inputs are read on every scaler read, as C's `dbGetField`
//! reads them: whatever field type one names, and whether or not its change
//! was posted.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset};
use epics_base_rs::types::EpicsValue;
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

// RTEMS-EXEC-MODEL-ALLOW(5): checked, not waived — ran and passed on the exec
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

/// C's arm writes 0 to each input and the next read takes the input live,
/// posted (a longout at 5 with MDEL 10 is not) or not.
#[tokio::test(flavor = "multi_thread")]
async fn an_arm_whose_zero_posts_nothing_counts_zero() {
    let (ports, db) = port().await;
    put(&db, "IN4", EpicsValue::Long(5)).await;
    let driver = ports.device_support("P").unwrap().driver();
    driver.lock().unwrap().arm(true).unwrap();
    assert_eq!(count(&ports, 3), 0);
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
record(longout, "IN1") { field(MDEL, "10") }
record(scaler, "SC") {
    field(DTYP, "Asyn Scaler")
    field(OUT,  "@asyn(P 0 0)")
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
    let db = scaler("IN%d", 1).await;
    let set = |record: &str| db.lock_set_of(record).unwrap().id;
    assert_eq!(set("SC"), set("IN1"));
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
