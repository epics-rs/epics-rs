//! A put to a record that sends no `value` leaves the record's as it is, for
//! every kind of value; the put's options decide whether the record
//! processes.
#![cfg(feature = "client")]

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};
use fact_budget::FACT_BUDGET;
use futures_util::future::join_all;

use crate::a_pv_s_end_ends_its_channels::Driver;

/// A channel, its record and the one field the client sends.
pub(crate) const CASES: &[(&str, &str, &str)] = &[
    ("AO", "AO", "alarm.severity"),
    ("WF", "WF", "alarm.severity"),
    ("WS", "WS", "alarm.severity"),
    ("BO", "BO", "alarm.severity"),
    ("BC", "BC", "value.choices"),
    ("SO", "SO", "alarm.severity"),
    ("SL.VAL$", "SL", "alarm.severity"),
    ("LS.VAL$", "LS", "alarm.severity"),
];

/// `record._options`: `process`, `block`, and whether the record processes
/// without a value. A blocking put waits for the record and does not
/// process it (`dbNotify.c:233-252`); `process=false` takes the wait back.
pub(crate) const OPTIONS: &[(Option<&str>, bool, bool)] = &[
    (None, false, true),
    (Some("passive"), false, true),
    (Some("true"), false, true),
    (Some("false"), false, false),
    (None, true, false),
    (Some("passive"), true, false),
    (Some("true"), true, false),
    (Some("false"), true, false),
];

pub(crate) async fn records() -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
            record(ao, "AO") { field(VAL, "5") }
            record(waveform, "WF") { field(FTVL, "DOUBLE") field(NELM, "4") }
            record(waveform, "WS") { field(FTVL, "STRING") field(NELM, "4") }
            record(bo, "BO") { field(VAL, "1") field(ZNAM, "OFF") field(ONAM, "ON") }
            record(bo, "BC") { field(VAL, "1") field(ZNAM, "OFF") field(ONAM, "ON") }
            record(stringout, "SO") { field(VAL, "text") }
            record(stringout, "SL") { field(VAL, "text") info(Q:form, "String") }
            record(lso, "LS") { field(SIZV, "40") }
            "#,
            &Default::default(),
        )
        .expect("records")
        .build()
        .await
        .expect("IOC");
    let texts = ["a", "b"].map(Into::into).to_vec();
    for (name, value) in [
        ("WF", EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into())),
        ("WS", EpicsValue::StringArray(texts.into())),
        ("LS", EpicsValue::String("long text".into())),
    ] {
        db.put_pv(name, value).await.expect("value");
    }
    db
}

pub(crate) fn held(db: &PvDatabase, record: &str) -> EpicsValue {
    let record = db.get_record(record).expect("record");
    let value = record.read().resolve_field("VAL");
    value.expect("VAL")
}

/// A record that never processed has the EPICS epoch in `TIME`.
pub(crate) fn has_processed(db: &PvDatabase, record: &str) -> bool {
    let record = db.get_record(record).expect("record");
    let time = record.read().common.time;
    time.unix_secs() > 700_000_000
}

fn request(process: Option<&str>, block: bool) -> PvField {
    let mut options = PvStructure::new("");
    if let Some(process) = process {
        let process = ScalarValue::String(process.into());
        options.set("process", PvField::Scalar(process));
    }
    options.set("block", PvField::Scalar(ScalarValue::Boolean(block)));
    let mut record = PvStructure::new("");
    record.set("_options", PvField::Structure(options));
    let mut request = PvStructure::new("");
    request.set("field", PvField::Structure(PvStructure::new("")));
    request.set("record", PvField::Structure(record));
    PvField::Structure(request)
}

#[epics_macros_rs::epics_test]
async fn a_value_nobody_sent_is_not_written() {
    join_all(
        OPTIONS
            .iter()
            .map(|&(process, block, processes)| async move {
                let db = records().await;
                let server = Driver::Blocking.serve(&db);
                let client = PvaClient::builder()
                    .server_addr(server.addr)
                    .timeout(FACT_BUDGET)
                    .build();
                for (channel, record, sent) in CASES {
                    let case = format!("{channel} sent {sent}, process {process:?}, block {block}");
                    let before = held(&db, record);
                    let request = request(process, block);
                    let mut session = client
                        .pvput_open(channel, Some(&request))
                        .await
                        .expect(&case);
                    let desc = session.introspection().clone();
                    let value = default_value_for(&desc);

                    let mut marks = BitSet::new();
                    marks.set(desc.bit_for_path(sent).expect(&case));
                    session.put(&value, &marks).await.expect(&case);
                    assert_eq!(held(&db, record), before, "{case}");
                    assert_eq!(has_processed(&db, record), processes, "{case}");

                    let leaf = ["value.index", "value"];
                    let mut marks = BitSet::new();
                    marks.set(leaf.iter().find_map(|p| desc.bit_for_path(p)).expect(&case));
                    session.put(&value, &marks).await.expect(&case);
                    assert_ne!(
                        held(&db, record),
                        before,
                        "a default the client sent: {case}"
                    );
                }
            }),
    )
    .await;
}
