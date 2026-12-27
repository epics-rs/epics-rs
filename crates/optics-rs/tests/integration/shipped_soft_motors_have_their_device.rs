//! The databases motor, optics and std ship with a motor of DTYP "Soft
//! Channel" load, and each of these motors has the device: only devMotorSoft
//! refuses GET_INFO, which returns STUP to OFF.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::DevSup;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::EpicsValue;
use motor_rs::devices::{device_support_factory, devices, model1_device, register_model1_device};

/// A database below `crates/`, its macros but P, and its soft motors.
type Shipped = (
    &'static str,
    &'static [(&'static str, &'static str)],
    &'static [&'static str],
);

const SHIPPED: [Shipped; 13] = [
    ("motor-rs/db/softMotorTest.db", &[], &["theta"]),
    (
        "motor-rs/db/pseudoMotor.db",
        &[
            ("M", "m"),
            ("DESC", "pseudo"),
            ("DINP", "0:Done.VAL"),
            ("DIR", "Pos"),
            ("VELO", "1"),
            ("VBAS", "0"),
            ("ACCL", "1"),
            ("BDST", "0"),
            ("BVEL", "1"),
            ("BACC", "1"),
            ("OUT", "0:Position.VAL PP"),
            ("RDBL", "0:FeedBack.VAL"),
            ("STOO", "0:Done.VAL"),
            ("MRES", "0.01"),
            ("RRES", "1"),
            ("PREC", "3"),
            ("EGU", "mm"),
            ("DHLM", "10"),
            ("DLLM", "-10"),
        ],
        &["m"],
    ),
    (
        "motor-rs/db/TransPos.db",
        &[("SOFT", "m"), ("HARD", "h"), ("FCALC", "A"), ("RCALC", "A")],
        &["m"],
    ),
    ("motor-rs/db/SoftMotorEx.db", &[], &["rotary"]),
    (
        "optics-rs/db/MLLH_soft.vdb",
        &[("Q", "q"), ("mX", "x"), ("mZI", "zi"), ("mZO", "zo")],
        &["qth", "qx", "qz"],
    ),
    (
        "optics-rs/db/MLLV_soft.vdb",
        &[
            ("Q", "q"),
            ("mX", "x"),
            ("mYD", "yd"),
            ("mYU", "yu"),
            ("mZ", "z"),
            ("mRZ", "rz"),
        ],
        &["qchi", "qth", "qx", "qy", "qz"],
    ),
    (
        "optics-rs/db/table_soft.vdb",
        &[
            ("Q", "q"),
            ("T", "t"),
            ("GEOM", "SRI"),
            ("M0X", "m0x"),
            ("M0Y", "m0y"),
            ("M1Y", "m1y"),
            ("M2X", "m2x"),
            ("M2Y", "m2y"),
            ("M2Z", "m2z"),
        ],
        &["q:ax", "q:ay", "q:az", "q:x", "q:y", "q:z"],
    ),
    (
        "optics-rs/db/2slit_soft.vdb",
        &[("SLIT", "s"), ("mXp", "p"), ("mXn", "n")],
        &["scenter", "ssize", "sxn", "sxp"],
    ),
    (
        "optics-rs/db/kohzuSeq_soft.db",
        &[
            ("MONO", "m"),
            ("M_THETA", "th"),
            ("M_Y", "y"),
            ("M_Z", "z"),
            ("yOffHi", "50"),
            ("yOffLo", "-50"),
        ],
        &["mE", "mLambda", "mTheta"],
    ),
    (
        "optics-rs/db/CoarseFineMotor.db",
        &[("PM", "c"), ("CM", "cm"), ("FM", "fm")],
        &["MOT"],
    ),
    (
        "optics-rs/db/flexCombinedMotion.db",
        &[
            ("M", "m"),
            ("C", "cap"),
            ("DESC", "combined"),
            ("HLM", "10"),
            ("LLM", "-10"),
            ("HOME", "0"),
        ],
        &["m"],
    ),
    ("std-rs/db/softMotorTf.db", &[("SM", "m")], &["m"]),
    ("std-rs/db/softMotor.db", &[("SM", "m")], &["m"]),
];

#[epics_base_rs::epics_test]
async fn the_shipped_soft_motors_have_their_device() {
    // SoftMotorEx.db's motor behind the soft one.
    static OMS: DevSup = model1_device("devOmsVme58", "OMS VME58");
    register_model1_device(&OMS);
    let (motor, motor_factory) = motor_rs::motor_record_factory();
    let (table, table_factory) = optics_rs::table_record_factory();
    let mut builder = IocBuilder::new()
        .register_record_type(motor, motor_factory)
        .register_record_type(table, table_factory)
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .register_dynamic_device_support(&devices(), device_support_factory());
    let mut motors = Vec::new();
    for (i, (file, macros, soft)) in SHIPPED.iter().enumerate() {
        let prefix = format!("{i}:");
        // softMotorTest.db and SoftMotorEx.db put the colon behind `user` themselves.
        let macros: HashMap<String, String> = macros
            .iter()
            .copied()
            .chain([
                ("P", prefix.as_str()),
                ("user", prefix.trim_end_matches(':')),
            ])
            .map(|(k, v)| (k.to_owned(), v.to_owned()))
            .collect();
        let path = format!("{}/../{file}", env!("CARGO_MANIFEST_DIR"));
        builder = builder
            .db_file(&path, &macros)
            .unwrap_or_else(|e| panic!("{file}: {e}"));
        motors.extend(soft.iter().map(|name| format!("{prefix}{name}")));
    }
    let db = builder.build().await.unwrap().0;
    for motor in &motors {
        db.put_record_field_from_ca_no_notify(motor, "STUP", EpicsValue::Short(1))
            .await
            .unwrap();
        assert_eq!(
            db.get_pv(format!("{motor}.STUP")).unwrap(),
            EpicsValue::Short(0),
            "{motor}"
        );
    }
}
