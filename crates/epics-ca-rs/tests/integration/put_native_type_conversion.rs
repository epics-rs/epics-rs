//! Regression tests: the native-typed put family (`put`,
//! `put_with_timeout`, `put_nowait`) must CONVERT the caller's value to
//! the channel's native type before encoding the payload.
//!
//! Those functions stamp `snap.native_type` on the frame header, so the
//! payload bytes must be the native encoding. Pre-fix they encoded the
//! caller's variant verbatim: `put(&EpicsValue::Long(1))` on an ENUM
//! field (`bi`) shipped a DBR_ENUM header over a 4-byte big-endian i32,
//! and the server — decoding strictly against the header type — read
//! the first two bytes (`0x0000`) as the enum index. `Long(1)` landed
//! as 0 with a successful completion callback; every write of 0 "worked"
//! by accident, which is what hid the defect.
//!
//! C has no such seam: `ca_array_put(type, ...)` takes the caller's
//! DBR type and buffer together, and the SERVER converts to the field
//! type. The Rust native-typed API's equivalent obligation is client-
//! side conversion through `CaChannel::native_put`.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::time::{Duration, Instant};

use epics_base_rs::server::records::bi::BiRecord;
use epics_base_rs::types::DBR_TIME_STRING;
use epics_ca_rs::EpicsValue;
use epics_ca_rs::client::CaClient;

use epics_ca_rs::server::CaServer;

/// Bring up a server holding one `bi` record (native ENUM, VAL=0),
/// returning a connected client channel.
async fn server_with_bi(port: u16, pv: &'static str) -> (CaClient, epics_ca_rs::client::CaChannel) {
    let mut rec = BiRecord::new(0);
    rec.znam = "Off".into();
    rec.onam = "On".into();
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .record(pv, rec)
        .build()
        .await
        .expect("build CA server");
    let _h = tokio::spawn(async move { server.run().await });

    let client = CaClient::new().await.expect("client");
    let ch = client.create_channel(pv);
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");
    (client, ch)
}

/// Native readback as a plain integer, whatever ENUM carrier comes back.
async fn read_index(ch: &epics_ca_rs::client::CaChannel) -> i64 {
    let (_t, v) = ch
        .get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("readback");
    match v {
        EpicsValue::Enum(i) => i as i64,
        EpicsValue::EnumWithChoices { index, .. } => index as i64,
        other => panic!("unexpected readback variant: {other:?}"),
    }
}

/// Owner path: a variant already matching the native type is encoded
/// verbatim — conversion is the identity.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn matching_enum_put_lands_index() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (_client, ch) = server_with_bi(port, "PNC:BI:ENUM").await;
    ch.put_with_timeout(&EpicsValue::Enum(1), fact_budget::FACT_BUDGET)
        .await
        .expect("put");
    assert_eq!(read_index(&ch).await, 1);
}

/// Formerly-corrupted path: `Long(1)` on the ENUM-native `bi` must land
/// as index 1. Pre-fix the DBR_ENUM header over Long bytes decoded to 0.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn long_put_on_enum_native_converts() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (_client, ch) = server_with_bi(port, "PNC:BI:LONG").await;
    ch.put_with_timeout(&EpicsValue::Long(1), fact_budget::FACT_BUDGET)
        .await
        .expect("put");
    assert_eq!(read_index(&ch).await, 1);
}

/// Float source takes the `putDoubleEnum` wrapping-cast lane of
/// `convert_to` rather than the integer view — same header/payload
/// invariant, different coercion path.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn double_put_on_enum_native_converts() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (_client, ch) = server_with_bi(port, "PNC:BI:DBL").await;
    ch.put_with_timeout(&EpicsValue::Double(1.0), fact_budget::FACT_BUDGET)
        .await
        .expect("put");
    assert_eq!(read_index(&ch).await, 1);
}

/// Fire-and-forget lane: `put_nowait` shares the encoding seam but has
/// no completion callback, so poll the readback.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn nowait_long_put_on_enum_native_converts() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (_client, ch) = server_with_bi(port, "PNC:BI:NOWAIT").await;
    ch.put_nowait(&EpicsValue::Long(1)).await.expect("put");

    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        if read_index(&ch).await == 1 {
            break;
        }
        assert!(Instant::now() < deadline, "put_nowait value never landed");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// `EpicsValue` puts under test, one per public native-typed put path, each
/// returning once the server has answered or the client has refused.
async fn put_on(
    path: &str,
    ch: &epics_ca_rs::client::CaChannel,
    value: &EpicsValue,
) -> epics_ca_rs::CaResult<()> {
    let bound = fact_budget::FACT_BUDGET;
    match path {
        "put_with_timeout" => ch.put_with_timeout(value, bound).await,
        "put_callback" => ch.put_callback(value)?.await,
        "put_with_completion" => ch.put_with_completion(value).await?.await,
        "put_nowait" => ch.put_nowait(value).await,
        "put_no_callback" => ch.put_no_callback(value),
        "SyncGroup::put" => {
            let mut group = epics_ca_rs::client::SyncGroup::new();
            group.put(ch, value.clone()).await;
            group.block(bound).await.puts.remove(0)
        }
        other => unreachable!("{other}"),
    }
}

const PUT_PATHS: [&str; 6] = [
    "put_with_timeout",
    "put_callback",
    "put_with_completion",
    "put_nowait",
    "put_no_callback",
    "SyncGroup::put",
];

async fn client_of_db(port: u16, db: &str) -> CaClient {
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(db, &Default::default())
        .expect("load db")
        .build()
        .await
        .expect("build CA server");
    tokio::spawn(async move { server.run().await });
    CaClient::new().await.expect("client")
}

async fn connected(client: &CaClient, pv: &str) -> epics_ca_rs::client::CaChannel {
    let ch = client.create_channel(pv);
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");
    ch
}

async fn read(ch: &epics_ca_rs::client::CaChannel) -> EpicsValue {
    ch.get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("readback")
        .1
}

type Raised = epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<()>;

/// One message for each exception `client` raises from here on.
fn exceptions_of(client: &CaClient) -> Raised {
    let (raised_tx, raised) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    client.set_exception_handler(move |_| {
        let _ = raised_tx.send(());
    });
    raised
}

/// Puts `value` on `path` and sees the server refuse it: in the completion,
/// or by an exception where the path has none.
async fn refused_by_server(
    path: &str,
    ch: &epics_ca_rs::client::CaChannel,
    value: &EpicsValue,
    raised: &mut Raised,
) {
    let answer = put_on(path, ch, value).await;
    if matches!(path, "put_nowait" | "put_no_callback") {
        assert!(answer.is_ok(), "{path} {value:?}: {answer:?}");
        tokio::time::timeout(fact_budget::FACT_BUDGET, raised.recv())
            .await
            .unwrap_or_else(|_| panic!("{path} {value:?} raised no exception"));
    } else {
        let by_server = match &answer {
            Err(epics_ca_rs::CaError::WriteFailed(_)) => true,
            // What the client makes of it for a number given as text.
            Err(epics_ca_rs::CaError::InvalidValue(said)) => said.contains("has no state"),
            _ => false,
        };
        assert!(by_server, "{path} {value:?}: {answer:?}");
    }
}

/// A string that is no number of the channel's type wrote 0 and reported
/// success.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_string_that_is_no_number_is_refused_on_every_put_path() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(ao, "PNC:AO") { field(VAL, "5.5") field(PINI, "YES") }
           record(waveform, "PNC:WF") { field(FTVL, "LONG") field(NELM, "4") }"#,
    )
    .await;
    let ao = connected(&client, "PNC:AO").await;
    let wf = connected(&client, "PNC:WF").await;
    let strings =
        |texts: &[&str]| EpicsValue::StringArray(texts.iter().map(|&t| t.into()).collect());
    let bound = fact_budget::FACT_BUDGET;
    wf.put_with_timeout(&EpicsValue::LongArray(vec![7, 8].into()), bound)
        .await
        .expect("seed");

    for path in PUT_PATHS {
        let refused = put_on(path, &ao, &EpicsValue::String("abc".into())).await;
        assert!(
            matches!(refused, Err(epics_ca_rs::CaError::InvalidValue(_))),
            "{path}: {refused:?}"
        );
        assert_eq!(read(&ao).await, EpicsValue::Double(5.5), "{path}");

        for value in [
            strings(&["1", "x"]),
            strings(&["1", ""]),
            EpicsValue::String("".into()),
        ] {
            let refused = put_on(path, &wf, &value).await;
            assert!(
                matches!(refused, Err(epics_ca_rs::CaError::InvalidValue(_))),
                "{path} {value:?}: {refused:?}"
            );
        }
        assert_eq!(
            read(&wf).await,
            EpicsValue::LongArray(vec![7, 8, 0, 0].into()),
            "{path}"
        );
    }

    // The value is read on the circuit that carried the put, so after it.
    for (i, path) in PUT_PATHS.into_iter().enumerate() {
        put_on(path, &ao, &EpicsValue::String(format!("{i}.25").into()))
            .await
            .expect(path);
        assert_eq!(
            read(&ao).await,
            EpicsValue::Double(i as f64 + 0.25),
            "{path}"
        );
        let text = format!("{}", 0x10 + i);
        put_on(path, &wf, &strings(&[&text, "0x10"]))
            .await
            .expect(path);
        assert_eq!(
            read(&wf).await,
            EpicsValue::LongArray(vec![0x10 + i as i32, 16, 0, 0].into()),
            "{path}"
        );
    }
}

/// `cvt_st_*` stores 0 for the empty string, `putString*` refuses it, and
/// `dbPut` picks the row from the field: one string or an array of one alike.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_empty_string_is_0_on_a_scalar_and_refused_on_an_array() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(ai, "PNC:AI") { field(PREC, "3") }
           record(longin, "PNC:LI") {}
           record(int64in, "PNC:I64") {}
           record(waveform, "PNC:ONE") { field(FTVL, "LONG") field(NELM, "1") }"#,
    )
    .await;
    let mut raised = exceptions_of(&client);
    let empties = [
        EpicsValue::String("".into()),
        EpicsValue::StringArray(vec!["".into()].into()),
    ];

    for pv in ["PNC:AI", "PNC:LI", "PNC:I64", "PNC:AI.PREC", "PNC:AI.DISP"] {
        let ch = connected(&client, pv).await;
        for path in PUT_PATHS {
            for empty in &empties {
                put_on(path, &ch, &EpicsValue::Long(1)).await.expect(path);
                assert_eq!(read(&ch).await.to_f64(), Some(1.0), "{pv} {path}");
                put_on(path, &ch, empty)
                    .await
                    .unwrap_or_else(|e| panic!("{pv} {path} {empty:?}: {e}"));
                assert_eq!(read(&ch).await.to_f64(), Some(0.0), "{pv} {path} {empty:?}");
            }
        }
    }

    let one = connected(&client, "PNC:ONE").await;
    for path in PUT_PATHS {
        put_on(path, &one, &EpicsValue::String("5".into()))
            .await
            .expect(path);
        for empty in &empties {
            refused_by_server(path, &one, empty, &mut raised).await;
            assert_eq!(read(&one).await.to_f64(), Some(5.0), "{path} {empty:?}");
        }
    }
}

/// The stored value as text, which no digit of an INT64 is lost from.
async fn read_text(ch: &epics_ca_rs::client::CaChannel) -> String {
    let value = ch
        .get_with_dbr_type(DBR_TIME_STRING, 1, fact_budget::FACT_BUDGET)
        .await
        .expect("readback")
        .value;
    match value {
        EpicsValue::String(s) => s.to_string(),
        other => panic!("{other:?}"),
    }
}

/// An integer field reads digits alone, so "1.5e3" sent as text stored 1. The
/// CA type does not name the field's: an INT64 field is a DOUBLE channel, and a
/// USHORT one a LONG channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_string_put_to_one_element_stores_the_number_it_spells() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(ai, "PNC:AI") {}
           record(longin, "PNC:LI") {}
           record(int64in, "PNC:I64") {}
           record(mbbiDirect, "PNC:MD") {}
           record(waveform, "PNC:F1") { field(FTVL, "FLOAT") field(NELM, "1") }
           record(waveform, "PNC:ONE") { field(FTVL, "SHORT") field(NELM, "1") }"#,
    )
    .await;
    let mut raised = exceptions_of(&client);
    let string = |text: &str| EpicsValue::String(text.into());

    // Read whole as digits and as a double; as a double only; by a base prefix
    // only; and more digits than the 39 bytes a DBR_STRING takes.
    let long = format!("7.{}1", "0".repeat(40));
    let whole = [
        ("5", "5"),
        (" 7 ", "7"),
        ("1.5", "1"),
        ("1.5 mm", "1"),
        ("1.5e3", "1500"),
        (".5", "0"),
        (".5e1", "5"),
        ("0x10", "16"),
        ("0b101", "5"),
        ("010", "10"),
        ("09", "9"),
        (long.as_str(), "7"),
    ];
    for pv in ["PNC:LI", "PNC:I64", "PNC:MD.SHFT", "PNC:AI.PREC", "PNC:ONE"] {
        let ch = connected(&client, pv).await;
        for path in PUT_PATHS {
            for (put, stored) in whole {
                put_on(path, &ch, &string(put))
                    .await
                    .unwrap_or_else(|e| panic!("{pv} {path} {put}: {e}"));
                assert_eq!(read_text(&ch).await, stored, "{pv} {path} {put}");
            }
        }
    }

    let float = connected(&client, "PNC:F1").await;
    let ai = connected(&client, "PNC:AI").await;
    let int64 = connected(&client, "PNC:I64").await;
    let shift = connected(&client, "PNC:MD.SHFT").await;
    for path in PUT_PATHS {
        for (put, stored) in [
            ("1.5e3", 1500.0),
            ("1.5 mm", 1.5),
            ("0x10", 16.0),
            ("\u{b}-5", -5.0),
            ("1e-310", 1e-310),
            ("inf", f64::INFINITY),
        ] {
            put_on(path, &ai, &string(put)).await.expect(path);
            assert_eq!(read(&ai).await, EpicsValue::Double(stored), "{path} {put}");
        }

        put_on(path, &float, &string("3.4028235e38"))
            .await
            .expect(path);
        assert_eq!(read(&float).await.to_f64(), Some(f32::MAX.into()), "{path}");

        // The double reading rounds it, the field's own does not.
        let digits = "9007199254740993";
        let zeros = format!("{digits}.{}", "0".repeat(40));
        for (put, stored) in [
            ("0x1p60", "1152921504606846976"),
            (digits, digits),
            ("0x20000000000001", digits),
            ("9007199254740993.5", digits),
            (zeros.as_str(), digits),
        ] {
            put_on(path, &int64, &EpicsValue::Long(1))
                .await
                .expect(path);
            put_on(path, &int64, &string(put)).await.expect(path);
            assert_eq!(read_text(&int64).await, stored, "{path} {put}");
        }

        // The channel's type carries it, the field does not.
        for (ch, put) in [
            (&int64, "nan"),
            (&int64, "1e19"),
            (&shift, "70000"),
            (&shift, "7e4"),
            (&shift, "0x11170"),
        ] {
            refused_by_server(path, ch, &string(put), &mut raised).await;
        }

        // Neither reading has a number the channel carries.
        let wide = format!("0b1{}", "0".repeat(64));
        for (ch, put) in [
            (&ai, "abc"),
            (&ai, "1e999"),
            (&ai, wide.as_str()),
            (&shift, "3000000000"),
        ] {
            let refused = put_on(path, ch, &string(put)).await;
            assert!(
                matches!(refused, Err(epics_ca_rs::CaError::InvalidValue(_))),
                "{path} {put}: {refused:?}"
            );
        }
        assert_eq!(read_text(&int64).await, digits, "{path}");
    }
}

/// A channel of several elements is an array, whose strings go as numbers of
/// its type where every field of that type stores them.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn strings_put_to_an_array_store_the_numbers_they_spell() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let types = [
        "CHAR", "UCHAR", "SHORT", "LONG", "ENUM", "INT64", "FLOAT", "DOUBLE",
    ];
    let mut db: String = types
        .map(|t| {
            format!(r#"record(waveform, "PNC:{t}") {{ field(FTVL, "{t}") field(NELM, "3") }}"#)
        })
        .concat();
    db += r#"record(waveform, "PNC:MANY") { field(FTVL, "DOUBLE") field(NELM, "1000") }"#;
    let client = client_of_db(port, &db).await;
    let strings =
        |texts: &[&str]| EpicsValue::StringArray(texts.iter().map(|&t| t.into()).collect());

    for ftvl in types {
        let ch = connected(&client, &format!("PNC:{ftvl}")).await;
        let (large, stored) = match ftvl {
            "CHAR" => ("1.2e2", 120.0),
            "UCHAR" => ("2e2", 200.0),
            _ => ("1.5e3", 1500.0),
        };
        for path in PUT_PATHS {
            put_on(path, &ch, &strings(&[large, "0x10", "09"]))
                .await
                .unwrap_or_else(|e| panic!("{ftvl} {path}: {e}"));
            let held: Vec<f64> = match read(&ch).await {
                EpicsValue::CharArray(v) | EpicsValue::UCharArray(v) => {
                    v.iter().map(|&n| n.into()).collect()
                }
                EpicsValue::ShortArray(v) => v.iter().map(|&n| n.into()).collect(),
                EpicsValue::LongArray(v) => v.iter().map(|&n| n.into()).collect(),
                EpicsValue::EnumArray(v) => v.iter().map(|&n| n.into()).collect(),
                EpicsValue::FloatArray(v) => v.iter().map(|&n| n.into()).collect(),
                EpicsValue::DoubleArray(v) => v.to_vec(),
                other => panic!("{ftvl} {path}: {other:?}"),
            };
            assert_eq!(held, [stored, 16.0, 9.0], "{ftvl} {path}");

            for refused in ["", "abc", "1e999"] {
                let answer = put_on(path, &ch, &strings(&["1", refused])).await;
                assert!(
                    matches!(answer, Err(epics_ca_rs::CaError::InvalidValue(_))),
                    "{ftvl} {path} {refused:?}: {answer:?}"
                );
            }
        }
    }

    for (pv, put) in [
        ("PNC:SHORT", "70000"),
        ("PNC:FLOAT", "1e39"),
        ("PNC:FLOAT", "1e-40"),
    ] {
        let ch = connected(&client, pv).await;
        let refused = put_on("put_with_timeout", &ch, &strings(&[put])).await;
        assert!(
            matches!(refused, Err(epics_ca_rs::CaError::InvalidValue(_))),
            "{pv} {put}: {refused:?}"
        );
    }

    let many = connected(&client, "PNC:MANY").await;
    let long = format!("7.{}", "0".repeat(40));
    put_on(
        "put_with_timeout",
        &many,
        &strings(&vec![long.as_str(); 1000]),
    )
    .await
    .expect("no limit but the channel's own size");
    assert_eq!(
        read(&many).await,
        EpicsValue::DoubleArray(vec![7.0; 1000].into())
    );
}

/// The server resolves a string that is no number, or one it reads as it is
/// meant, whether or not the client ever read the labels: a label first, so
/// a label that is a number names its own state, then a state number. A
/// string that is neither fails
/// the put; one with no completion raises the server's exception.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_string_put_to_an_enum_channel_is_resolved_by_the_server() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(bo, "PNC:BO") { field(ZNAM, "Off") field(ONAM, "On") }
           record(mbbo, "PNC:GAIN") { field(ZRST, "2") field(ONST, "1") field(TWST, "0") }"#,
    )
    .await;
    let mut raised = exceptions_of(&client);
    let bo = connected(&client, "PNC:BO").await;
    let gain = connected(&client, "PNC:GAIN").await;
    let string = |text: &str| EpicsValue::String(text.into());
    let strings = |text: &str| EpicsValue::StringArray(vec![text.into()].into());

    for path in PUT_PATHS {
        for (text, index) in [("On", 1), ("Off", 0), ("1", 1), ("0", 0)] {
            put_on(path, &bo, &string(text)).await.expect(path);
            assert_eq!(read_index(&bo).await, index, "{path} {text:?}");
        }
        put_on(path, &bo, &strings("On")).await.expect(path);
        assert_eq!(read_index(&bo).await, 1, "{path}");

        for (text, index) in [("2", 0), ("0", 2)] {
            put_on(path, &gain, &string(text)).await.expect(path);
            assert_eq!(read_index(&gain).await, index, "{path} {text:?}");
        }

        for text in ["Offf", "7"] {
            refused_by_server(path, &bo, &string(text), &mut raised).await;
            assert_eq!(read_index(&bo).await, 1, "{path} {text:?}");
        }
    }
}

/// Whatever its spelling, a number that is no state string stores the state
/// of that number, as caput does. The IOC reads "010" as 8 and "1.2e1" as 1,
/// and refuses "1.0" on a bo, a bi and a menu.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_number_put_to_an_enum_channel_stores_the_state_it_spells() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let states: String = [
        "ZR", "ON", "TW", "TH", "FR", "FV", "SX", "SV", "EI", "NI", "TE", "EL", "TV", "TT", "FT",
        "FF",
    ]
    .iter()
    .map(|state| format!("field({state}ST, \"S{state}\") "))
    .collect();
    let client = client_of_db(
        port,
        &format!(
            r#"record(bo, "PNC:BO") {{ field(ZNAM, "Off") field(ONAM, "On") }}
               record(bi, "PNC:BI") {{ field(ZNAM, "Off") field(ONAM, "On") }}
               record(mbbo, "PNC:MBBO") {{ {states} }}
               record(mbbi, "PNC:MBBI") {{ {states} }}
               record(mbbo, "PNC:ODD") {{
                   field(ZRST, "1.0") field(ONST, "0.5") field(TWST, "010") field(THST, "x")
               }}
               record(ai, "PNC:AI") {{}}"#
        ),
    )
    .await;
    let mut raised = exceptions_of(&client);

    const TWO: &[(&str, u16)] = &[
        ("1.0", 1),
        ("01", 1),
        ("1e0", 1),
        ("0x1", 1),
        ("+1", 1),
        (" 1.0", 1),
        ("00", 0),
        ("0.5", 0),
        ("-0.5", 0),
        ("1.5e-3", 0),
    ];
    const TEN: &[(&str, u16)] = &[
        ("1.0", 1),
        ("5.0", 5),
        ("08", 8),
        ("09", 9),
        ("1.5e-3", 0),
        ("0x5", 5),
        ("5e0", 5),
        ("5 ", 5),
        ("5 mm", 5),
    ];
    const SCAN: &[(&str, u16)] = &[("2 second", 5)];
    const SIXTEEN: &[(&str, u16)] = &[
        ("010", 10),
        ("012", 12),
        ("1e1", 10),
        ("1.0e1", 10),
        ("1.2e1", 12),
        ("0xf", 15),
    ];
    // Three of its states are such numbers.
    const ODD: &[(&str, u16)] = &[
        ("1.0", 0),
        ("0.5", 1),
        ("010", 2),
        ("1e0", 1),
        ("0.50", 0),
        ("03", 3),
    ];
    for (pv, rows) in [
        ("PNC:BO", vec![TWO]),
        ("PNC:BI", vec![TWO]),
        ("PNC:MBBO", vec![TWO, TEN, SIXTEEN]),
        ("PNC:MBBI", vec![TWO, TEN, SIXTEEN]),
        ("PNC:AI.SCAN", vec![TWO, TEN, SCAN]),
        ("PNC:ODD", vec![ODD]),
    ] {
        let ch = connected(&client, pv).await;
        for path in PUT_PATHS {
            for &(text, index) in rows.iter().copied().flatten() {
                let other = EpicsValue::Enum(u16::from(index == 0));
                put_on(path, &ch, &other).await.expect(path);
                put_on(path, &ch, &EpicsValue::String(text.into()))
                    .await
                    .expect(path);
                assert_eq!(
                    read_index(&ch).await,
                    i64::from(index),
                    "{pv} {path} {text:?}"
                );
            }
            // A number of no state is the server's to refuse, one of no
            // index the client's.
            let stored = read_index(&ch).await;
            for text in ["0x10", "1.6e1", "16 mm"] {
                refused_by_server(path, &ch, &EpicsValue::String(text.into()), &mut raised).await;
            }
            for text in ["-1.0", "0x10000"] {
                let refused = put_on(path, &ch, &EpicsValue::String(text.into())).await;
                if path == "put_no_callback" {
                    refused.expect(path);
                    raised.recv().await.expect("an exception");
                } else {
                    let said = refused.expect_err(path).to_string();
                    assert!(said.contains(pv) && said.contains(text), "{said}");
                }
            }
            assert_eq!(read_index(&ch).await, stored, "{pv} {path}");
        }
    }
}

/// An mbbo with its values alone and a waveform have no state for a number to
/// be past. A plain decimal goes out as a string, which such an mbbo refuses.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_number_put_to_an_enum_channel_of_no_states_is_stored() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(mbbo, "PNC:VALUES") { field(ONVL, "1") }
           record(waveform, "PNC:WF") { field(FTVL, "ENUM") field(NELM, "1") }"#,
    )
    .await;
    let mut raised = exceptions_of(&client);
    let string = |text: &str| EpicsValue::String(text.into());
    for pv in ["PNC:VALUES", "PNC:WF"] {
        let ch = connected(&client, pv).await;
        for path in PUT_PATHS {
            for (value, stored) in [
                (string("5.0"), 5),
                (string("010"), 10),
                (string("0x5"), 5),
                (string("7 mm"), 7),
                (EpicsValue::Enum(5), 5),
                (EpicsValue::Long(4), 4),
            ] {
                put_on(path, &ch, &value).await.expect(path);
                assert_eq!(read_index(&ch).await, stored, "{pv} {path} {value:?}");
            }
            if pv == "PNC:VALUES" {
                refused_by_server(path, &ch, &string("5"), &mut raised).await;
                assert_eq!(read_index(&ch).await, 4, "{path}");
            }
        }
    }
}

/// A put that waits for the channel's states is accepted like any other: a
/// shutdown sends it.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_shutdown_sends_a_put_that_waits_for_its_states() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let watcher = client_of_db(
        port,
        r#"record(mbbo, "PNC:MBBO") { field(ZRST, "a") field(ONST, "b") field(TWST, "c") }"#,
    )
    .await;
    let seen = connected(&watcher, "PNC:MBBO").await;
    for (path, text, index) in [("put_callback", "1.0", 1), ("put_no_callback", "2.0", 2)] {
        let client = CaClient::new().await.expect("client");
        let ch = connected(&client, "PNC:MBBO").await;
        let value = EpicsValue::String(text.into());
        match path {
            "put_callback" => drop(ch.put_callback(&value).expect(path)),
            _ => ch.put_no_callback(&value).expect(path),
        }
        client.shutdown().await;
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while read_index(&seen).await != index {
            assert!(Instant::now() < deadline, "{path}: not stored");
        }
    }
}

/// A string on a CHAR channel of several elements is a long string's text,
/// digits included.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_string_put_to_a_char_channel_is_its_text() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let client = client_of_db(
        port,
        r#"record(waveform, "PNC:TEXT") { field(FTVL, "CHAR") field(NELM, "8") }"#,
    )
    .await;
    let ch = connected(&client, "PNC:TEXT").await;
    for text in ["abc", "12"] {
        ch.put_with_timeout(&EpicsValue::String(text.into()), fact_budget::FACT_BUDGET)
            .await
            .expect("put");
        let bytes = match read(&ch).await {
            EpicsValue::CharArray(b) | EpicsValue::UCharArray(b) => b.to_vec(),
            other => panic!("{other:?}"),
        };
        assert_eq!(bytes[..text.len()], *text.as_bytes());
        assert!(bytes[text.len()..].iter().all(|&b| b == 0), "{bytes:?}");
    }
}
