//! `streamReload` replaces a record's protocol and nothing else in the
//! record. C's runs the dset's `init_record` again (StreamEpics.cc:193), and
//! with it `mask <<= shft` (devmbboStream.c:166, devmbbiStream.c:117,
//! devmbboDirectStream.c:107, devmbbiDirectStream.c:68), the zeroed `bptr`
//! of devaaiStream.c:301 and `sevr = 0` of devmbboDirectStream.c:113.

use crate::common;

use std::collections::HashMap;
use std::sync::Weak;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::FieldDeclaration;
use epics_base_rs::types::EpicsValue;
use parking_lot::Mutex;
use stream_rs::bus::{self, Client, ReadInput, StreamBusInterface, StreamIoStatus};
use stream_rs::epics::stream_reload;

/// How the bus takes a lock request.
#[derive(Clone, Copy, PartialEq)]
enum Lock {
    Granted,
    Refused,
    /// Taken and never answered: the record stays busy.
    Held,
}

static LOCK: Mutex<Lock> = Mutex::new(Lock::Granted);
/// What the last `out` wrote.
static WRITTEN: Mutex<Vec<u8>> = Mutex::new(Vec::new());
/// What an `in` reads.
static ANSWER: Mutex<Vec<u8>> = Mutex::new(Vec::new());

/// Answers each request inline, as a synchronous asyn port does.
struct TestBus {
    client: Weak<dyn Client>,
}

impl TestBus {
    fn answer(&self, f: impl FnOnce(&dyn Client)) -> bool {
        if let Some(client) = self.client.upgrade() {
            f(&*client);
        }
        true
    }
}

impl StreamBusInterface for TestBus {
    fn lock_request(&self, _: u64) -> bool {
        let lock = *LOCK.lock();
        match lock {
            Lock::Granted => self.answer(|c| c.lock_callback(StreamIoStatus::StreamIoSuccess)),
            Lock::Refused => false,
            Lock::Held => true,
        }
    }
    fn unlock(&self) -> bool {
        true
    }
    fn write_request(&self, output: &[u8], _: u64) -> bool {
        *WRITTEN.lock() = output.to_vec();
        self.answer(|c| c.write_callback(StreamIoStatus::StreamIoSuccess))
    }
    fn read_request(&self, _: u64, _: u64, _: isize, _: bool) -> bool {
        self.answer(|c| {
            let input = ANSWER.lock().clone();
            c.read_callback(StreamIoStatus::StreamIoEnd, ReadInput::Bytes(&input));
        })
    }
}

fn test_bus(
    client: Weak<dyn Client>,
    busname: &str,
    _: i32,
    _: &str,
) -> Option<Box<dyn StreamBusInterface>> {
    (busname == "B").then(|| Box::new(TestBus { client }) as _)
}

/// The states' raw values 1..3 make mbbi and mbbo convert by RVAL.
const STATES: &str = "field(NOBT, \"4\") field(ONVL, \"1\") field(TWVL, \"2\") field(THVL, \"3\")";
const BITS: &str = "field(NOBT, \"4\")";
const LONGS: &str = "field(FTVL, \"LONG\") field(NELM, \"3\")";

/// A record of every type `stream_rs::dev` binds: its link field, protocol,
/// fields and a value for its output.
const RECORDS: [(&str, &str, &str, &str, Option<&str>); 21] = [
    ("ai", "INP", "readD", "", None),
    ("ao", "OUT", "writeD", "", Some("3")),
    ("bi", "INP", "readL", "", None),
    ("bo", "OUT", "writeL", "", Some("1")),
    ("calcout", "OUT", "writeD", "field(CALC, \"7\")", None),
    ("scalcout", "OUT", "writeD", "field(CALC, \"7\")", None),
    ("int64in", "INP", "readL", "", None),
    ("int64out", "OUT", "writeL", "", Some("3")),
    ("longin", "INP", "readL", "", None),
    ("longout", "OUT", "writeL", "", Some("3")),
    ("lsi", "INP", "readS", "field(SIZV, \"40\")", None),
    ("lso", "OUT", "writeS", "field(SIZV, \"40\")", Some("three")),
    ("mbbi", "INP", "readL", STATES, None),
    ("mbbiDirect", "INP", "readL", BITS, None),
    ("mbbo", "OUT", "writeL", STATES, Some("3")),
    ("mbboDirect", "OUT", "writeL", BITS, Some("3")),
    ("stringin", "INP", "readS", "", None),
    ("stringout", "OUT", "writeS", "", Some("three")),
    ("waveform", "INP", "readL", LONGS, None),
    ("aai", "INP", "readL", LONGS, None),
    ("aao", "OUT", "writeL", LONGS, None),
];

const PROTOCOLS: &str = "Separator = \" \";\n\
     readL { out \"?\"; in \"%d\"; }\n\
     readD { out \"?\"; in \"%f\"; }\n\
     readS { out \"?\"; in \"%s\"; }\n\
     writeL { out \"%d\"; }\n\
     writeD { out \"%g\"; }\n\
     writeS { out \"%s\"; }\n";

/// Every field of `record` a client can read.
fn state(db: &PvDatabase, record: &str) -> Vec<(&'static str, EpicsValue)> {
    let own = db.get_record(record).unwrap().read().record.field_list();
    let common = [
        "SEVR", "STAT", "NSEV", "NSTA", "AMSG", "UDF", "PACT", "ACKS",
    ];
    own.iter()
        .map(|f| f.name)
        .chain(common)
        .filter_map(|f| Some((f, db.get_pv(format!("{record}.{f}")).ok()?)))
        .collect()
}

fn number(db: &PvDatabase, record: &str, field: &str) -> f64 {
    db.get_pv(format!("{record}.{field}"))
        .unwrap()
        .to_f64()
        .unwrap()
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    // a failed cycle is an error to its put
    let _ = db
        .put_record_field_from_ca_no_notify(record, field, value)
        .await;
}

async fn process(db: &PvDatabase, record: &str) {
    put(db, record, "PROC", EpicsValue::Long(1)).await;
}

/// `streamReload` of `record`, `times` over.
fn reload(record: &str, times: usize) {
    for _ in 0..times {
        assert_eq!(stream_reload(Some(record), &mut Vec::new()), 0);
    }
}

async fn run() {
    common::setup();
    bus::register_stream_bus_interface("Test", test_bus);
    let dir = tempfile::tempdir().unwrap();
    let proto = dir.path().join("k.proto");
    std::fs::write(&proto, PROTOCOLS).unwrap();
    // SAFETY: set before any of the test's threads reads it.
    unsafe { own_process::set_in_own_process("STREAM_PROTOCOL_PATH", dir.path()) };

    let mut db_text = String::new();
    let mut records = Vec::new();
    for (rtyp, link, protocol, fields, out) in RECORDS {
        for shft in [0, 4] {
            let mut fields = fields.to_string();
            if rtyp.starts_with("mbb") {
                fields += &format!(" field(SHFT, \"{shft}\")");
            } else if shft != 0 {
                continue;
            }
            let name = format!("{rtyp}:{shft}");
            db_text += &format!(
                "record({rtyp}, \"{name}\") {{ field(DTYP, \"stream\") \
                 field({link}, \"@k.proto {protocol} B\") {fields} }}\n"
            );
            records.push((name, rtyp, shft, out));
        }
    }
    // a record whose first load fails is initialized all the same
    for (rtyp, link, protocol) in [("mbbi", "INP", "readL"), ("mbbo", "OUT", "writeL")] {
        db_text += &format!(
            "record({rtyp}, \"{rtyp}:late\") {{ field(DTYP, \"stream\") \
             field({link}, \"@late.proto {protocol} B\") {STATES} field(SHFT, \"4\") }}\n"
        );
    }
    let ioc = stream_rs::dev::register(IocBuilder::new())
        .register_record_type("scalcout", || {
            Box::new(epics_base_rs::server::records::scalcout::ScalcoutRecord::default())
        })
        .db_string(&db_text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);

    // Works as after iocInit: VAL 3 goes out, and comes in, at SHFT.
    let works = async |name: &str, rtyp: &str, shft: i32, out: Option<&str>, case: &str| {
        let raw = if rtyp.starts_with("mbb") {
            3 << shft
        } else {
            3
        };
        let input = match rtyp {
            "bi" => "1".to_string(),
            "lsi" | "stringin" => "three".to_string(),
            "waveform" | "aai" => "1 2 3".to_string(),
            _ => raw.to_string(),
        };
        *ANSWER.lock() = input.into_bytes();
        match (out, rtyp) {
            (Some(value), _) => {
                let val = match value.parse() {
                    Ok(number) => EpicsValue::Long(number),
                    Err(_) => EpicsValue::String(value.into()),
                };
                put(&db, name, "VAL", val).await;
                let sent = match rtyp {
                    "bo" | "lso" | "stringout" => value.to_string(),
                    _ => raw.to_string(),
                };
                let written = String::from_utf8(WRITTEN.lock().clone()).unwrap();
                assert_eq!(written, sent, "{name} {case}");
            }
            (None, "aao") => {
                let longs = EpicsValue::LongArray(vec![1, 2, 3].into());
                put(&db, name, "VAL", longs).await;
                assert_eq!(WRITTEN.lock().as_slice(), b"1 2 3", "{name} {case}");
            }
            (None, _) => process(&db, name).await,
        }
        if rtyp.starts_with("mbb") {
            assert_eq!(number(&db, name, "VAL"), 3.0, "{name} {case}");
        }
        assert_eq!(number(&db, name, "SEVR"), 0.0, "{name} {case}");
    };

    for (name, rtyp, shft, out) in &records {
        let (shft, out) = (*shft, *out);
        works(name, rtyp, shft, out, "at start").await;
        for times in [1, 3] {
            let before = state(&db, name);
            reload(name, times);
            assert_eq!(state(&db, name), before, "{name}, {times} reloads");
            works(name, rtyp, shft, out, "reloaded").await;
        }

        // in alarm
        *LOCK.lock() = Lock::Refused;
        process(&db, name).await;
        *LOCK.lock() = Lock::Granted;
        let before = state(&db, name);
        assert_ne!(number(&db, name, "SEVR"), 0.0, "{name}");
        reload(name, 1);
        assert_eq!(state(&db, name), before, "{name}, reloaded in alarm");

        // the reload fails
        std::fs::write(&proto, "readL {\n").unwrap();
        reload(name, 1);
        std::fs::write(&proto, PROTOCOLS).unwrap();
        assert_eq!(state(&db, name), before, "{name}, a failed reload");
        reload(name, 1);
        works(name, rtyp, shft, out, "reloaded after a failure").await;

        // busy: the reload ends the cycle, and the next one works
        *LOCK.lock() = Lock::Held;
        process(&db, name).await;
        assert_eq!(number(&db, name, "PACT"), 1.0, "{name}");
        reload(name, 1);
        *LOCK.lock() = Lock::Granted;
        works(name, rtyp, shft, out, "reloaded while busy").await;
    }

    std::fs::write(dir.path().join("late.proto"), PROTOCOLS).unwrap();
    for (rtyp, out) in [("mbbi", None), ("mbbo", Some("3"))] {
        let name = format!("{rtyp}:late");
        reload(&name, 1);
        works(&name, rtyp, 4, out, "loaded by its reload").await;
    }
}

#[test]
fn a_reload_replaces_the_protocol_and_nothing_else_in_the_record() {
    if common::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(run());
}
