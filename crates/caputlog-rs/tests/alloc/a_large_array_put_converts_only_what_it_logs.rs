//! C's `dbGetField` copies at most `caPutLogMaxArraySize` elements of a put
//! field into the log entry (`caPutLogAs.c:146-149`, `:166-168`): logging a
//! put on a million-element waveform takes no block near the field's size.

use std::sync::{Arc, Mutex};

use caputlog_rs::listener::PutLogAs;
use epics_base_rs::server::access_security::{
    TrapWriteChannel, TrapWriteMeta, parse_acf, put_with_trap,
};
use epics_base_rs::server::database::channel_io::channel_create;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const ELEMENTS: usize = 1_000_000;

#[epics_base_rs::epics_test]
async fn a_million_element_put_takes_no_block_near_the_fields_size() {
    let (db, _) = IocBuilder::new()
        .db_string(
            &format!(r#"record(waveform, "CPL:BIG") {{ field(NELM, "{ELEMENTS}") field(FTVL, "DOUBLE") }}"#),
            &Default::default(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.put_record_field_from_ca_no_notify(
        "CPL:BIG",
        "VAL",
        EpicsValue::DoubleArray(vec![1.5; ELEMENTS].into()),
    )
    .await
    .expect("put");
    db.acf().store(Some(Arc::new(
        parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
    )));
    let seen = Arc::new(Mutex::new(Vec::with_capacity(1)));
    let sink = Arc::clone(&seen);
    let pa = PutLogAs::default();
    pa.init(&db, move |d| sink.lock().unwrap().push(d), || {});
    let channel = channel_create(&db, b"CPL:BIG", None)
        .await
        .ok()
        .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
    let opened = || channel.clone();
    let meta = TrapWriteMeta {
        pv_name: b"CPL:BIG",
        user: b"u",
        host: "h",
        peer: "h",
        dbr_type: 0,
        channel: &opened,
    };

    let window = alloc_count::thread::open();
    put_with_trap(true, meta, EpicsValue::Double(2.0), |_| async {
        Ok::<_, ()>(())
    })
    .await
    .unwrap();
    let counts = window.close();

    let seen = seen.lock().unwrap();
    let [d] = &seen[..] else {
        panic!("{} entries", seen.len())
    };
    assert_eq!((d.old_log_size, d.new_log_size), (50, 50));
    assert!(
        counts.largest < 64 * 1024,
        "the put's log took a block of {} bytes",
        counts.largest
    );
}
