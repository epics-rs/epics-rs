//! `readData` and `writeData` of the array records index C's `bptr`, NELM
//! elements whatever the last put left (devwaveformStream.c:46-126, :265-271,
//! devaaiStream.c, devaaoStream.c). A put that meets a value still held
//! elsewhere, as an unsent monitor event does, leaves VAL as short as itself.

use crate::common;

use std::collections::HashMap;
use std::sync::Weak;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue, PvString};
use parking_lot::Mutex;
use stream_rs::bus::{self, Client, ReadInput, StreamBusInterface, StreamIoStatus};

/// What the bus answers every `in`.
static ANSWER: Mutex<String> = Mutex::new(String::new());
/// What the last `out` wrote.
static WRITTEN: Mutex<Vec<u8>> = Mutex::new(Vec::new());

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
        self.answer(|c| c.lock_callback(StreamIoStatus::StreamIoSuccess))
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
            c.read_callback(
                StreamIoStatus::StreamIoEnd,
                ReadInput::Bytes(input.as_bytes()),
            );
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

const RECORDS: [(&str, &str); 3] = [("waveform", "INP"), ("aai", "INP"), ("aao", "OUT")];
const NUMBERS: [&str; 11] = [
    "CHAR", "UCHAR", "SHORT", "USHORT", "LONG", "ULONG", "INT64", "UINT64", "FLOAT", "DOUBLE",
    "ENUM",
];
const NELM: [usize; 2] = [1, 4];
const PROTOCOLS: &str = "Separator = \" \";\n\
     readL { in \"%d\"; }\n\
     readD { in \"%f\"; }\n\
     readS { in \"%s\"; }\n\
     writeL { out \"%d\"; }\n\
     writeD { out \"%g\"; }\n\
     writeS { out \"%s\"; }\n";

/// The formats C's switches have a case for with a record of `ftvl`.
fn formats(access: &str, ftvl: &str) -> &'static [char] {
    match (access, ftvl) {
        (_, "STRING") => &['S'],
        ("read", "FLOAT" | "DOUBLE") => &['L', 'D'],
        (_, "FLOAT" | "DOUBLE") => &['D'],
        ("read", "CHAR" | "UCHAR") => &['L', 'S'],
        ("read", _) => &['L'],
        (_, "CHAR" | "UCHAR") => &['L', 'D', 'S'],
        _ => &['L', 'D'],
    }
}

fn numbers(n: usize) -> EpicsValue {
    EpicsValue::DoubleArray((1..=n).map(|i| i as f64).collect::<Vec<_>>().into())
}

fn strings(n: usize) -> EpicsValue {
    EpicsValue::StringArray(
        (1..=n)
            .map(|i| PvString::from(format!("s{i}")))
            .collect::<Vec<_>>()
            .into(),
    )
}

fn text(n: usize) -> EpicsValue {
    EpicsValue::CharArray(b"abcd"[..n].to_vec().into())
}

/// `n` elements for `ftvl` through `format`, and what a device exchanges
/// for them.
fn elements(ftvl: &str, format: char, n: usize) -> (EpicsValue, String) {
    let join = |prefix: &str| {
        (1..=n)
            .map(|i| format!("{prefix}{i}"))
            .collect::<Vec<_>>()
            .join(" ")
    };
    match (ftvl, format) {
        ("STRING", _) => (strings(n), join("s")),
        (_, 'S') => (text(n), "abcd"[..n].to_string()),
        _ => (numbers(n), join("")),
    }
}

/// `VAL`, in the type `like` has.
fn val(db: &PvDatabase, record: &str, like: &EpicsValue) -> EpicsValue {
    let got = db.get_pv(record).unwrap();
    match like {
        EpicsValue::DoubleArray(_) => got.convert_to(DbFieldType::Double),
        EpicsValue::CharArray(_) => got.convert_to(DbFieldType::Char),
        _ => got,
    }
}

/// Put `value` to VAL, which processes the record, while `held` keeps the
/// value from before.
async fn put(db: &PvDatabase, record: &str, value: EpicsValue, held: bool) {
    let before = held.then(|| {
        db.get_record(record)
            .unwrap()
            .read()
            .record
            .get_field("VAL")
    });
    db.put_record_field_from_ca_no_notify(record, "VAL", value)
        .await
        .unwrap();
    drop(before);
}

async fn run() {
    common::setup();
    bus::register_stream_bus_interface("Test", test_bus);
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("a.proto"), PROTOCOLS).unwrap();
    // SAFETY: set before any of the test's threads reads it.
    unsafe { own_process::set_in_own_process("STREAM_PROTOCOL_PATH", dir.path()) };

    let mut cases = Vec::new();
    let mut db_text = String::new();
    for (record, link) in RECORDS {
        for ftvl in NUMBERS.into_iter().chain(["STRING"]) {
            for access in ["read", "write"] {
                for &format in formats(access, ftvl) {
                    for nelm in NELM {
                        let name = format!("{record}:{ftvl}:{access}{format}:{nelm}");
                        db_text += &format!(
                            "record({record}, \"{name}\") {{ field(DTYP, \"stream\") \
                             field({link}, \"@a.proto {access}{format} B\") \
                             field(FTVL, \"{ftvl}\") field(NELM, \"{nelm}\") }}\n"
                        );
                        cases.push((name, ftvl, format, nelm, access));
                    }
                }
            }
        }
    }
    let ioc = stream_rs::dev::register(IocBuilder::new())
        .db_string(&db_text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);

    for (name, ftvl, format, nelm, access) in cases {
        for n in [0, 1, nelm - 1, nelm] {
            for held in [false, true] {
                let case = format!("{name}, a put of {n}, held {held}");
                let (value, sent) = elements(ftvl, format, n);
                // `%s` in or out of a full CHAR VAL: its last byte is the 0
                let terminated = |mut text: Vec<u8>| {
                    text[nelm - 1] = 0;
                    EpicsValue::CharArray(text.into())
                };
                let chars = format == 'S' && ftvl != "STRING";
                if access == "read" {
                    let (mut want, answer) = elements(ftvl, format, nelm);
                    *ANSWER.lock() = answer;
                    if let (true, EpicsValue::CharArray(text)) = (chars, &want) {
                        want = terminated(text.to_vec());
                    }
                    put(&db, &name, value, held).await;
                    assert_eq!(val(&db, &name, &want), want, "{case}");
                    continue;
                }
                WRITTEN.lock().clear();
                put(&db, &name, value.clone(), held).await;
                let written = String::from_utf8(WRITTEN.lock().clone()).unwrap();
                let (mut want, mut want_written) = (value, sent);
                if let (true, EpicsValue::CharArray(text)) = (chars && n == nelm, &want) {
                    want = terminated(text.to_vec());
                    want_written.pop();
                }
                assert_eq!(written, want_written, "{case}");
                assert_eq!(val(&db, &name, &want), want, "{case}");
            }
        }
    }
}

#[test]
fn a_stream_record_reads_and_writes_after_a_short_put() {
    if common::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(run());
}
