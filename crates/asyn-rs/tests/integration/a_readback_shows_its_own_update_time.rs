//! An output with `asyn:READBACK`: the event that brings a driver's value
//! carries that update's time wherever the record has the driver's time at
//! all, never the update's before it.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::ParamSetValue;
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::{EpicsValue, WallTime};
use fact_budget::FACT_BUDGET;

/// `asynPortDriver`'s own writes: store the value and call it back.
struct Setpoints(PortDriverBase);

impl PortDriver for Setpoints {
    fn base(&self) -> &PortDriverBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0
    }
    fn write_float64_array(&mut self, user: &AsynUser, data: &[f64]) -> AsynResult<()> {
        self.0.do_callbacks_array(
            user.reason,
            user.addr,
            ParamValue::Float64Array(data.into()),
        )
    }
}

/// Whose time a record shows after a readback, by its `TSE` and `TSEL`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Shows {
    Driver,
    Now,
    Source,
}
use Shows::{Driver, Now, Source};

/// `TSE`/`TSEL` and what is shown by a dset that stores no time in its pass
/// (C's scalar outputs, `asyn:FIFO` 0) or whose record stamps behind it (lso,
/// waveform, busy), and by one that stores a ring entry's over the stamp
/// (devAsynOctet.c:796, devAsynXXXArray.cpp:327).
const STAMPS: [(&str, &str, Shows, Shows); 6] = [
    ("DEV", r#"field(TSE, "-2")"#, Driver, Driver),
    ("NOW", "", Now, Driver),
    ("BEST", r#"field(TSE, "-1")"#, Now, Driver),
    ("LINK", r#"field(TSEL, "TSE:DEV")"#, Driver, Driver),
    ("LINKNOW", r#"field(TSEL, "TSE:NOW")"#, Now, Driver),
    ("TIME", r#"field(TSEL, "SRC.TIME")"#, Source, Driver),
];

/// Record type, `DTYP`, parameter, further fields, and whether the dset's
/// time stands over the record's stamp.
const OUTPUTS: [(&str, &str, &str, &str, bool); 15] = [
    ("ao", "asynInt32", "I32", "", false),
    ("ao", "asynFloat64", "F64", "", false),
    ("bo", "asynInt32", "BIT", "", false),
    ("longout", "asynInt32", "I32", "", false),
    ("mbbo", "asynInt32", "I32", "", false),
    ("mbbo", "asynUInt32Digital", "U32", "", false),
    ("int64out", "asynInt64", "I64", "", false),
    ("stringout", "asynOctetWrite", "TEXT", "", true),
    (
        "stringout",
        "asynOctetWrite",
        "TEXT",
        r#"info(asyn:FIFO, "0")"#,
        false,
    ),
    (
        "lso",
        "asynOctetWrite",
        "TEXT",
        r#"field(SIZV, "16")"#,
        false,
    ),
    (
        "aao",
        "asynFloat64ArrayOut",
        "ARR",
        r#"field(FTVL, "DOUBLE") field(NELM, "4")"#,
        false,
    ),
    (
        "aao",
        "asynFloat64ArrayOut",
        "ARR",
        r#"field(FTVL, "DOUBLE") field(NELM, "4") info(asyn:FIFO, "4")"#,
        true,
    ),
    (
        "waveform",
        "asynOctetWrite",
        "TEXT",
        r#"field(FTVL, "CHAR") field(NELM, "16")"#,
        false,
    ),
    (
        "waveform",
        "asynFloat64ArrayOut",
        "ARR",
        r#"field(FTVL, "DOUBLE") field(NELM, "4")"#,
        false,
    ),
    ("busy", "asynInt32", "BIT", "", false),
];

const PARAMS: [(&str, ParamType); 7] = [
    ("I32", ParamType::Int32),
    ("F64", ParamType::Float64),
    ("I64", ParamType::Int64),
    ("U32", ParamType::UInt32Digital),
    ("TEXT", ParamType::Octet),
    ("ARR", ParamType::Float64Array),
    ("BIT", ParamType::Int32),
];

/// `n` as each parameter's value, its last bit as `BIT`'s.
fn update(n: u8) -> Vec<ParamSetValue> {
    let value = |reason, value| ParamSetValue::Value {
        reason,
        addr: 0,
        value,
    };
    vec![
        value(0, ParamValue::Int32(n.into())),
        value(1, ParamValue::Float64(n.into())),
        value(2, ParamValue::Int64(n.into())),
        ParamSetValue::UInt32Digital {
            reason: 3,
            addr: 0,
            value: n.into(),
            mask: 0xff,
            interrupt_mask: 0,
        },
        value(4, ParamValue::Octet(n.to_string().as_bytes().into())),
        ParamSetValue::Array {
            reason: 5,
            addr: 0,
            value: ParamValue::Float64Array([f64::from(n)].into()),
        },
        value(6, ParamValue::Int32((n & 1).into())),
    ]
}

/// The number [`update`] made `value` of.
fn number(value: &EpicsValue) -> f64 {
    match value {
        EpicsValue::CharArray(bytes) => {
            let text = bytes.split(|&b| b == 0).next().unwrap_or_default();
            String::from_utf8_lossy(text).parse().unwrap_or(-1.0)
        }
        EpicsValue::DoubleArray(values) => values.first().copied().unwrap_or(-1.0),
        EpicsValue::String(text) => text.to_string().parse().unwrap_or(-1.0),
        other => other.to_f64().unwrap_or(-1.0),
    }
}

const SOURCE_TIME: WallTime = WallTime::from_unix(900_000_000, 0);

fn driver_time(n: u8) -> WallTime {
    WallTime::from_unix(1_000_000_000 + u64::from(n), 0)
}

/// The time of the first event, which carries `value`.
async fn first_event(events: &mut DbSubscription, value: f64) -> WallTime {
    let event = events.recv_snapshot().await.unwrap().unwrap();
    assert_eq!(number(&event.value), value);
    event.timestamp
}

/// `TIME` of the record once it holds `value` and is done with it. No event
/// tells here: an unread one of a string, an array or an mbbo shows the live
/// value beside its own older time, as C's by-reference log does.
async fn time_with(db: &PvDatabase, name: &str, value: f64) -> WallTime {
    let rec = db.get_record(name).unwrap();
    loop {
        {
            let rec = rec.read();
            if !rec.is_processing() && rec.record.val().is_some_and(|v| number(&v) == value) {
                return rec.common.time;
            }
        }
        sleep(Duration::from_millis(1)).await;
    }
}

async fn shows_its_own_time(port_name: &str, can_block: bool) {
    let db = Arc::new(PvDatabase::new());
    let every = InterfaceMask::DRV_USER
        .or(InterfaceMask::INT32)
        .or(InterfaceMask::INT64)
        .or(InterfaceMask::UINT32_DIGITAL)
        .or(InterfaceMask::FLOAT64)
        .or(InterfaceMask::OCTET)
        .or(InterfaceMask::FLOAT64_ARRAY);
    let flags = PortFlags {
        can_block,
        ..PortFlags::default()
    };
    let mut base = PortDriverBase::new(port_name, 1, flags, every, every);
    for (param, kind) in PARAMS {
        base.create_param(param, kind).unwrap();
    }
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Setpoints(base), RuntimeConfig::default()).unwrap();
    let port = runtime.port_handle();
    asyn_rs::registry::register_port(port_name, port.clone(), db.scan_control().interrupt_gate())
        .unwrap();

    let mut records = String::from(
        r#"record(ai, "SRC") {}
           record(longin, "TSE:DEV") { field(VAL, "-2") }
           record(longin, "TSE:NOW") { field(VAL, "0") }
        "#,
    );
    let mut cases = Vec::new();
    for (i, (rtype, dtyp, param, more, stands)) in OUTPUTS.into_iter().enumerate() {
        let (link, addr) = match (rtype, dtyp) {
            ("waveform", _) => ("INP", "@asyn"),
            (_, "asynUInt32Digital") => ("OUT", "@asynMask"),
            _ => ("OUT", "@asyn"),
        };
        let mask = if addr == "@asynMask" { ",0xff" } else { "" };
        for (stamp, fields, plain, stored) in STAMPS {
            let name = format!("{rtype}:{dtyp}:{i}:{stamp}");
            records += &format!(
                "record({rtype}, \"{name}\") {{ field(DTYP, \"{dtyp}\") {more} {fields} \
                 field({link}, \"{addr}({port_name},0{mask}){param}\") \
                 info(asyn:READBACK, \"1\") }}\n"
            );
            cases.push((name, param, if stands { stored } else { plain }));
        }
    }
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .with_database(db)
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.get_record("SRC").unwrap().write().common.time = SOURCE_TIME;
    db.ioc_init().await;
    db.scan_control().run();

    let mut events = Vec::new();
    for (name, ..) in &cases {
        events.push(DbSubscription::subscribe(&db, name).await.unwrap());
    }
    // The first value the records ever have.
    let before = post(port, 1).await;
    let mut times = Vec::new();
    for events in &mut events {
        let time = timeout(FACT_BUDGET, first_event(events, 1.0)).await;
        times.push(time.expect("the first value is posted"));
    }
    judge(&cases, &times, 1, before);

    // One behind a put, and one straight behind another.
    for (name, ..) in &cases {
        put(&db, name, 2).await;
    }
    for updates in [&[3][..], &[5, 6]] {
        let mut before = WallTime::now();
        for &n in updates {
            before = post(port, n).await;
        }
        let n = updates[updates.len() - 1];
        let mut times = Vec::new();
        for (name, param, _) in &cases {
            let value = if *param == "BIT" { n & 1 } else { n };
            let time = timeout(FACT_BUDGET, time_with(&db, name, value.into())).await;
            times.push(time.unwrap_or_else(|_| panic!("{name} never holds {value}")));
        }
        judge(&cases, &times, n, before);
    }
}

/// Calls the update `n` back with its own time; when that began.
async fn post(port: &PortHandle, n: u8) -> WallTime {
    let before = WallTime::now();
    port.set_time_stamp_params_and_notify(0, driver_time(n).into(), update(n))
        .await
        .unwrap();
    before
}

fn judge(cases: &[(String, &str, Shows)], times: &[WallTime], n: u8, before: WallTime) {
    let wrong: Vec<_> = cases
        .iter()
        .zip(times)
        .filter(|((.., shows), time)| match shows {
            Driver => **time != driver_time(n),
            Now => **time < before,
            Source => **time != SOURCE_TIME,
        })
        .map(|((name, _, shows), time)| format!("{name}: {time:?}, not {shows:?}'s"))
        .collect();
    assert!(wrong.is_empty(), "update {n}: {wrong:#?}");
}

async fn put(db: &PvDatabase, name: &str, n: u8) {
    let text = n.to_string();
    let value = match name.split(':').next().unwrap() {
        "waveform" if name.contains("Octet") => EpicsValue::CharArray(text.into_bytes().into()),
        "aao" | "waveform" => EpicsValue::DoubleArray(vec![n.into()].into()),
        "bo" | "busy" => EpicsValue::Enum(0),
        "mbbo" => EpicsValue::Enum(n.into()),
        "stringout" | "lso" => EpicsValue::String(text.into()),
        _ => EpicsValue::Double(n.into()),
    };
    let done = db.put_record_field_notify(name, "VAL", value).await;
    if let Some(done) = done.unwrap().into_handle() {
        timeout(FACT_BUDGET, done)
            .await
            .expect("a put with completion ends")
            .unwrap();
    }
}

#[epics_base_rs::epics_test]
async fn on_a_port_that_cannot_block() {
    shows_its_own_time("RBTIME", false).await;
}

#[epics_base_rs::epics_test]
async fn on_a_blocking_port() {
    shows_its_own_time("RBTIMECB", true).await;
}
