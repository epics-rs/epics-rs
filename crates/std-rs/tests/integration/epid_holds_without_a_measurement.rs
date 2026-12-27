//! A pass whose INP read fails or gives a NaN leaves I, OVAL and OUTL as they
//! are and raises an alarm; the next pass with a number goes on from there.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::device_support::DeviceSupport;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::{CALC_ALARM, LINK_ALARM};
use epics_base_rs::server::record::{CommonFields, Record};
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use std_rs::EpidRecord;
use std_rs::device_support::epid_fast::{EpidFastDeviceSupport, EpidFastPvt};

use crate::common::serve;

const DSETS: &[&str] = &["Soft Channel", "Async Soft Channel"];

async fn epid(dtyp: &str, fields: &str) -> (Arc<PvDatabase>, ScanOwner) {
    std_rs::register_std_dbd();
    let records = format!(
        r#"
record(ao, "CV") {{ field(VAL, "1") }}
record(ao, "T") {{ field(VAL, "7") }}
record(epid, "PID") {{
    field(DTYP, "{dtyp}") field(STPL, "5") field(INP, "CV") field(OUTL, "T PP")
    field(KP, "2") field(KI, "1") field(DRVH, "1e9") field(DRVL, "-1e9")
    field(FBON, "1") {fields}
}}
"#
    );
    serve(
        IocBuilder::new()
            .register_record_type("epid", || Box::new(EpidRecord::default()))
            .db_string(&records, &HashMap::new())
            .unwrap(),
    )
    .await
}

async fn put(db: &Arc<PvDatabase>, pv: &str, value: f64) {
    db.put_pv(pv, EpicsValue::Double(value)).await.unwrap();
}

async fn process(db: &Arc<PvDatabase>) {
    db.put_record_field_from_ca("PID", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
}

fn get<const N: usize>(db: &Arc<PvDatabase>, pvs: [&str; N]) -> [f64; N] {
    pvs.map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

const LOOP: [&str; 4] = ["PID.I", "PID.OVAL", "PID.ERR", "T"];
const ALARM: [&str; 2] = ["PID.STAT", "PID.SEVR"];

/// INP and CV while there is no measurement, and the alarm that raises.
const GAPS: [(&str, f64, u16); 2] = [("GONE CA", 1.0, LINK_ALARM), ("CV", f64::NAN, CALC_ALARM)];

async fn input(db: &Arc<PvDatabase>, inp: &str, cv: f64) {
    db.put_record_field_from_ca("PID", "INP", EpicsValue::String(inp.into()))
        .await
        .unwrap();
    put(db, "CV", cv).await;
}

#[epics_base_rs::epics_test]
async fn a_pass_without_a_measurement_holds_the_loop_and_the_next_number_goes_on() {
    for dtyp in DSETS {
        for kd in ["0", "3"] {
            for (inp, cv, stat) in GAPS {
                let case = format!("{dtyp} KD {kd} INP {inp}");
                let (db, _scan) = epid(dtyp, &format!(r#"field(KD, "{kd}")"#)).await;
                process(&db).await;
                assert_eq!(get(&db, LOOP), [7.0, 15.0, 4.0, 15.0], "{case}");
                process(&db).await;
                let before = get(&db, LOOP);

                input(&db, inp, cv).await;
                for _ in 0..2 {
                    process(&db).await;
                    assert_eq!(get(&db, LOOP), before, "{case}");
                    assert_eq!(get(&db, ALARM), [stat as f64, 3.0], "{case}");
                }

                input(&db, "CV", 1.0).await;
                process(&db).await;
                let [i, oval, err, out] = get(&db, LOOP);
                assert!(i > before[0] && i.is_finite(), "{case}: I {i}");
                assert_eq!([oval, err, out], [i + 8.0, 4.0, oval], "{case}");
                assert_eq!(get(&db, ALARM), [0.0, 0.0], "{case}");
            }
        }
    }
}

#[epics_base_rs::epics_test]
async fn feedback_turned_off_and_on_starts_from_outl_whatever_was_measured_between() {
    for dtyp in DSETS {
        for (inp, cv, _) in GAPS {
            let (db, _scan) = epid(dtyp, "").await;
            process(&db).await;
            input(&db, inp, cv).await;
            put(&db, "PID.FBON", 0.0).await;
            process(&db).await;
            put(&db, "T", 20.0).await;
            put(&db, "PID.FBON", 1.0).await;
            input(&db, "CV", 1.0).await;
            process(&db).await;
            assert_eq!(get(&db, LOOP), [20.0, 28.0, 4.0, 28.0], "{dtyp} INP {inp}");
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_nan_in_outl_is_no_start_for_i() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, r#"field(I, "2")"#).await;
        put(&db, "T", f64::NAN).await;
        process(&db).await;
        assert_eq!(get(&db, LOOP), [2.0, 10.0, 4.0, 10.0], "{dtyp}");
    }
}

#[epics_base_rs::epics_test]
async fn an_infinite_error_leaves_no_nan_behind() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, "").await;
        process(&db).await;
        put(&db, "CV", f64::INFINITY).await;
        process(&db).await;
        assert_eq!(get(&db, ["T"]), [-1e9], "{dtyp}");
        put(&db, "CV", 1.0).await;
        process(&db).await;
        assert_eq!(get(&db, ALARM), [0.0, 0.0], "{dtyp}");
        assert_eq!(get(&db, ["PID.ERR"]), [4.0], "{dtyp}");
    }
}

fn fast(pvt: &mut EpidFastPvt) -> Arc<Mutex<Vec<f64>>> {
    let written = Arc::new(Mutex::new(Vec::new()));
    let sink = written.clone();
    pvt.output_writer = Some(Arc::new(Mutex::new(move |v| sink.lock().unwrap().push(v))));
    pvt.callback_interval = 0.5;
    (pvt.kp, pvt.ki) = (2.0, 1.0);
    (pvt.drvl, pvt.drvh) = (-1e9, 1e9);
    pvt.val = 5.0;
    (pvt.fbon, pvt.fbop) = (true, true);
    written
}

#[test]
fn a_nan_sample_writes_nothing_and_the_next_one_goes_on() {
    let mut pvt = EpidFastPvt::default();
    let written = fast(&mut pvt);
    pvt.do_pid(1.0);
    pvt.do_pid(f64::NAN);
    assert!(pvt.held && pvt.cval.is_nan());
    assert_eq!([pvt.i, pvt.oval, pvt.err], [4.0, 12.0, 4.0]);
    pvt.do_pid(1.0);
    assert!(!pvt.held);
    assert_eq!([pvt.i, pvt.oval], [8.0, 16.0]);
    assert_eq!(*written.lock().unwrap(), [12.0, 16.0]);
}

#[test]
fn feedback_off_and_on_during_nan_samples_starts_from_the_output() {
    let mut pvt = EpidFastPvt::default();
    let written = fast(&mut pvt);
    pvt.output_reader = Some(Arc::new(Mutex::new(|| Some(30.0))));
    pvt.do_pid(1.0);
    for fbon in [false, true] {
        pvt.fbon = fbon;
        pvt.do_pid(f64::NAN);
    }
    pvt.do_pid(1.0);
    assert_eq!([pvt.i, pvt.oval], [30.0, 38.0]);
    assert_eq!(*written.lock().unwrap(), [12.0, 38.0]);
}

#[test]
fn the_fast_d_term_counts_the_held_samples_in() {
    let mut pvt = EpidFastPvt::default();
    fast(&mut pvt);
    pvt.kd = 3.0;
    for (sample, d) in [(1.0, 48.0), (f64::NAN, 48.0), (0.0, 6.0), (-1.0, 12.0)] {
        pvt.do_pid(sample);
        assert_eq!(pvt.d, d, "{sample}");
    }
}

#[test]
fn an_infinite_sample_leaves_no_nan_in_the_fast_loop() {
    let mut pvt = EpidFastPvt::default();
    let written = fast(&mut pvt);
    pvt.do_pid(f64::INFINITY);
    assert_eq!(*written.lock().unwrap(), [-1e9]);
    pvt.do_pid(1.0);
    assert!(!pvt.held && pvt.oval.is_finite());
}

#[test]
fn the_fast_record_has_the_alarm_while_the_loop_is_held() {
    let mut dev = EpidFastDeviceSupport::new();
    let mut rec = EpidRecord::default();
    for (sample, stat) in [(1.0, 0), (f64::NAN, CALC_ALARM), (1.0, 0)] {
        dev.pvt().lock().unwrap().do_pid(sample);
        dev.read(&mut rec).unwrap();
        let mut common = CommonFields::default();
        rec.before_outputs(&mut common);
        assert_eq!(common.nsta, stat, "{sample}");
    }
}
