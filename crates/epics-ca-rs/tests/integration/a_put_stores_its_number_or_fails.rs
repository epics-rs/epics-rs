//! A native-typed put stores the number it is given or fails, on a scalar and
//! an array, but for a number that the CA type carries and the field does not
//! hold, which the server casts, and an integer that a double rounds, both as
//! from any libca client ([`CAST`]). As text the one is refused and the other
//! stored whole, but in an array of more texts than a server of 16 KiB takes,
//! which goes as numbers unless one of them rounds an integer ([`MANY`]). The
//! CA type does not name the field's, and `putDoubleInt64` has no more than a
//! double's digits.
//!
//! [`check`] and [`check_many`] run against the C softIoc too, in
//! `interop_rust_client_c_ioc`.

#![cfg(feature = "client-core")]

use epics_base_rs::error::CaOp;
use epics_base_rs::error::eca::{ECA_PUTFAIL, ECA_TOLARGE};
use epics_base_rs::types::DBR_TIME_STRING;
use epics_ca_rs::EpicsValue;
use epics_ca_rs::client::{CaChannel, CaClient};

/// A number and what a field stores of it; `None` is a put that fails.
type Limit = (&'static str, Option<&'static str>);

/// The limits of each field type and one past them. An unsigned field takes
/// "-n" as `strtoul` does.
const LIMITS: &[(&str, &[Limit])] = &[
    (
        "CHAR",
        &[
            ("-129", None),
            ("-128", Some("-128")),
            ("127", Some("127")),
            ("128", None),
            ("255", None),
        ],
    ),
    (
        "UCHAR",
        &[
            ("-256", None),
            ("-255", Some("1")),
            ("-1", Some("255")),
            ("200", Some("200")),
            ("255", Some("255")),
            ("256", None),
        ],
    ),
    (
        "SHORT",
        &[
            ("-32769", None),
            ("-32768", Some("-32768")),
            ("32767", Some("32767")),
            ("32768", None),
        ],
    ),
    (
        "USHORT",
        &[
            ("-65536", None),
            ("-65535", Some("1")),
            ("-1", Some("65535")),
            ("65535", Some("65535")),
            ("65536", None),
            ("70000", None),
        ],
    ),
    (
        "LONG",
        &[
            ("-2147483649", None),
            ("-2147483648", Some("-2147483648")),
            ("70000", Some("70000")),
            ("2147483647", Some("2147483647")),
            ("2147483648", None),
        ],
    ),
    (
        "ULONG",
        &[
            ("-4294967296", None),
            ("-4294967295", Some("1")),
            ("-1", Some("4294967295")),
            ("4294967295", Some("4294967295")),
            ("4294967296", None),
        ],
    ),
    (
        "INT64",
        &[
            ("-9223372036854775809", None),
            ("-9223372036854775808", Some("-9223372036854775808")),
            ("-9007199254740993", Some("-9007199254740993")),
            ("9007199254740992", Some("9007199254740992")),
            ("9007199254740993", Some("9007199254740993")),
            ("9223372036854775807", Some("9223372036854775807")),
            ("9223372036854775808", None),
        ],
    ),
    (
        "UINT64",
        &[
            ("-18446744073709551616", None),
            ("-1", Some("18446744073709551615")),
            ("9007199254740993", Some("9007199254740993")),
            ("18446744073709551615", Some("18446744073709551615")),
            ("18446744073709551616", None),
        ],
    ),
    (
        "FLOAT",
        &[
            ("-3.5e38", None),
            ("-3.4028234e38", Some("-3.4028235e38")),
            ("-1e-40", Some("-1e-40")),
            ("16777216", Some("16777216.0")),
            ("3.4028234e38", Some("3.4028235e38")),
            ("3.5e38", None),
        ],
    ),
    (
        "DOUBLE",
        &[
            ("-1.7976931348623157e308", Some("-1.7976931348623157e308")),
            ("9007199254740993", Some("9007199254740992.0")),
            ("123456789012.25", Some("123456789012.25")),
            ("1.7976931348623157e308", Some("1.7976931348623157e308")),
        ],
    ),
    (
        "ENUM",
        &[
            ("-65536", None),
            ("-1", Some("65535")),
            ("65535", Some("65535")),
            ("65536", None),
        ],
    ),
    (
        "STRING",
        &[
            ("9007199254740993", Some("9007199254740993")),
            ("18446744073709551615", Some("18446744073709551615")),
        ],
    ),
];

/// What a field stores of a number of [`LIMITS`] that it or the CA type does
/// not hold, given as a number: `putCharChar`, `putLongUshort`,
/// `putDoubleUlong` and on, of the nearest double.
const CAST: &[(&str, &str, &str)] = &[
    ("CHAR", "-129", "127"),
    ("CHAR", "128", "-128"),
    ("CHAR", "255", "-1"),
    ("USHORT", "-65536", "0"),
    ("USHORT", "65536", "0"),
    ("USHORT", "70000", "4464"),
    ("ULONG", "-4294967296", "0"),
    ("ULONG", "4294967296", "0"),
    ("INT64", "-9007199254740993", "-9007199254740992"),
    ("INT64", "9007199254740993", "9007199254740992"),
    ("INT64", "9223372036854775807", "-9223372036854775808"),
    ("INT64", "9223372036854775808", "-9223372036854775808"),
    ("UINT64", "-18446744073709551616", "9223372036854775808"),
    ("UINT64", "9007199254740993", "9007199254740992"),
    ("UINT64", "18446744073709551615", "0"),
    ("UINT64", "18446744073709551616", "0"),
];

/// So many texts, and what a field stores of them at a server of any length and
/// at one of 16 KiB.
type Many = (
    &'static str,
    usize,
    &'static str,
    Option<&'static str>,
    Option<&'static str>,
);

const MANY: &[Many] = &[
    ("UCHAR", 410, "-255", Some("1"), Some("1")),
    ("UCHAR", 410, "200", Some("200"), Some("200")),
    ("USHORT", 409, "70000", None, None),
    ("USHORT", 410, "70000", Some("4464"), Some("4464")),
    ("LONG", 409, "70000", Some("70000"), Some("70000")),
    ("LONG", 1000, "-70000", Some("-70000"), Some("-70000")),
    (
        "DOUBLE",
        1000,
        "123456789012.25",
        Some("123456789012.25"),
        Some("123456789012.25"),
    ),
    (
        "INT64",
        409,
        "9007199254740993",
        Some("9007199254740993"),
        Some("9007199254740993"),
    ),
    (
        "INT64",
        1000,
        "9007199254740992",
        Some("9007199254740992"),
        Some("9007199254740992"),
    ),
    (
        "INT64",
        1000,
        "9007199254740993",
        Some("9007199254740993"),
        None,
    ),
    (
        "INT64",
        1000,
        "-9007199254740993.5",
        Some("-9007199254740993"),
        None,
    ),
];

/// One record of each type and length, and one with room for [`MANY`].
pub fn db() -> String {
    let mut db: String = LIMITS
        .iter()
        .flat_map(|(ftvl, _)| [1, 3].map(|nelm| (ftvl, nelm)))
        .map(|(ftvl, nelm)| {
            format!(
                "record(waveform, \"NUM:{ftvl}{nelm}\") {{ field(FTVL, \"{ftvl}\") field(NELM, \"{nelm}\") }}\n"
            )
        })
        .collect();
    for ftvl in ["UCHAR", "USHORT", "LONG", "INT64", "DOUBLE"] {
        db += &format!(
            "record(waveform, \"NUM:{ftvl}:MANY\") {{ field(FTVL, \"{ftvl}\") field(NELM, \"1000\") field(PREC, \"2\") }}\n"
        );
    }
    db
}

async fn channel(client: &CaClient, pv: &str) -> CaChannel {
    let ch = client.create_channel(pv);
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");
    ch
}

/// `text` as text, as the narrowest integer and as a double, where it is one.
fn forms(text: &str) -> Vec<(&'static str, EpicsValue)> {
    let mut forms = vec![("text", EpicsValue::String(text.into()))];
    let integer = if let Ok(n) = text.parse() {
        Some(EpicsValue::Long(n))
    } else if let Ok(n) = text.parse() {
        Some(EpicsValue::Int64(n))
    } else {
        text.parse().ok().map(EpicsValue::UInt64)
    };
    forms.extend(integer.map(|n| ("integer", n)));
    let double: f64 = text.parse().unwrap();
    if text.parse::<i128>().is_ok_and(|n| double as i128 != n) {
        return forms;
    }
    forms.push(("double", EpicsValue::Double(double)));
    forms
}

/// `value` between a 1 and a 2.
fn amid(value: EpicsValue) -> EpicsValue {
    match value {
        EpicsValue::String(s) => EpicsValue::StringArray(vec!["1".into(), s, "2".into()].into()),
        EpicsValue::Long(n) => EpicsValue::LongArray(vec![1, n, 2].into()),
        EpicsValue::Int64(n) => EpicsValue::Int64Array(vec![1, n, 2].into()),
        EpicsValue::UInt64(n) => EpicsValue::UInt64Array(vec![1, n, 2].into()),
        EpicsValue::Double(n) => EpicsValue::DoubleArray(vec![1.0, n, 2.0].into()),
        other => panic!("{other:?}"),
    }
}

/// Every digit of what the field holds: a string of an integer or string field.
async fn held(ch: &CaChannel, ftvl: &str) -> Vec<String> {
    let bound = fact_budget::FACT_BUDGET;
    let value = if matches!(ftvl, "FLOAT" | "DOUBLE" | "ENUM") {
        ch.get_with_timeout(bound).await.expect("readback").1
    } else {
        ch.get_with_dbr_type(DBR_TIME_STRING, 0, bound)
            .await
            .expect("readback")
            .value
    };
    match value {
        EpicsValue::String(s) => vec![s.to_string()],
        EpicsValue::StringArray(a) => a.iter().map(|s| s.to_string()).collect(),
        EpicsValue::Float(v) => vec![format!("{v:?}")],
        EpicsValue::FloatArray(a) => a.iter().map(|v| format!("{v:?}")).collect(),
        EpicsValue::Double(v) => vec![format!("{v:?}")],
        EpicsValue::DoubleArray(a) => a.iter().map(|v| format!("{v:?}")).collect(),
        EpicsValue::Enum(n) => vec![n.to_string()],
        EpicsValue::EnumArray(a) => a.iter().map(|n| n.to_string()).collect(),
        other => panic!("{other:?}"),
    }
}

/// Puts every number of [`LIMITS`] in each form to the records of [`db`].
pub async fn check(client: &CaClient) {
    let bound = fact_budget::FACT_BUDGET;
    let mut wrong = Vec::new();
    for &(ftvl, limits) in LIMITS {
        for nelm in [1, 3] {
            let ch = channel(client, &format!("NUM:{ftvl}{nelm}")).await;
            for &(text, stored) in limits {
                let cast = CAST.iter().find(|c| (c.0, c.1) == (ftvl, text));
                for (form, value) in forms(text) {
                    let stored = match cast {
                        Some(cast) if form != "text" => Some(cast.2),
                        _ => stored,
                    };
                    // One text is a state's to an ENUM, and this has none.
                    if (ftvl, nelm, form) == ("ENUM", 1, "text") {
                        continue;
                    }
                    let (seed, value) = if nelm == 1 {
                        (EpicsValue::Long(7), value)
                    } else {
                        (EpicsValue::LongArray(vec![7; 3].into()), amid(value))
                    };
                    ch.put_with_timeout(&seed, bound).await.expect("seed");
                    let answer = ch.put_with_timeout(&value, bound).await;
                    let got = match &answer {
                        Ok(()) => Some(held(&ch, ftvl).await.swap_remove(nelm / 2)),
                        Err(_) => None,
                    };
                    if got.as_deref() != stored {
                        wrong.push(format!(
                            "{ftvl}[{nelm}] {form} {text}: {got:?} {answer:?}, want {stored:?}"
                        ));
                    }
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));

    // A server refuses 1e-310 as text, and 2^32 is no number of every field.
    let ch = channel(client, "NUM:DOUBLE3").await;
    let texts = ["1e-310", "4294967296", "3"].map(|s| s.into()).to_vec();
    let texts = EpicsValue::StringArray(texts.into());
    ch.put_with_timeout(&texts, bound).await.expect("put");
    let numbers = ["1e-310", "4294967296.0", "3.0"];
    assert_eq!(held(&ch, "DOUBLE").await, numbers);
    // What the empty text is, only the field knows: an array has no number.
    for ftvl in ["CHAR", "USHORT", "LONG", "INT64", "FLOAT", "DOUBLE"] {
        let ch = channel(client, &format!("NUM:{ftvl}1")).await;
        let empty = EpicsValue::String("".into());
        let refused = ch.put_with_timeout(&empty, bound).await;
        assert!(refused.is_err(), "{ftvl} stored \"\"");
    }
}

/// Puts every array of [`MANY`] to the records of [`db`] at a server of 16 KiB
/// or, unless `limited`, of any length.
pub async fn check_many(client: &CaClient, limited: bool) {
    let bound = fact_budget::FACT_BUDGET;
    let mut wrong = Vec::new();
    for &(ftvl, count, text, stored, at_16_kib) in MANY {
        let ch = channel(client, &format!("NUM:{ftvl}:MANY")).await;
        let texts = EpicsValue::StringArray(vec![text.into(); count].into());
        let answer = ch.put_with_timeout(&texts, bound).await;
        let got = match &answer {
            Ok(()) => {
                let first = ch.get_with_dbr_type(DBR_TIME_STRING, 1, bound).await;
                match first.expect("readback").value {
                    EpicsValue::String(s) => Ok(s.to_string()),
                    other => panic!("{other:?}"),
                }
            }
            Err(e) => Err(e.to_eca_status(CaOp::Write)),
        };
        let want = match if limited { at_16_kib } else { stored } {
            Some(stored) => Ok(stored.to_string()),
            None if limited && stored.is_some() => Err(ECA_TOLARGE),
            None => Err(ECA_PUTFAIL),
        };
        if got != want {
            wrong.push(format!(
                "{ftvl} {count} of {text}: {got:?} {answer:?}, want {want:?}"
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A server of [`db`] and a client of it, in a process of its own.
#[cfg(tokio_backend)]
async fn client_of_a_server(vars: &[(&'static str, &str)]) -> Option<CaClient> {
    let [port] = named_port::rerun_holding_ports([named_port::HeldPort::udp], |ports| {
        let mut all = own_process::ca_search(ports);
        all.extend(vars.iter().map(|&(key, value)| (key, value.to_string())));
        all
    })?;
    let server = epics_ca_rs::server::CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(&db(), &Default::default())
        .expect("load db")
        .build()
        .await
        .expect("build CA server");
    tokio::spawn(async move { server.run().await });
    Some(CaClient::new().await.expect("client"))
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_channel_type_at_its_limits() {
    if let Some(client) = client_of_a_server(&[]).await {
        check(&client).await;
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn many_texts_to_a_server_of_any_length() {
    if let Some(client) = client_of_a_server(&[]).await {
        check_many(&client, false).await;
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn many_texts_to_a_server_of_16_kib() {
    if let Some(client) = client_of_a_server(&[("EPICS_CA_AUTO_ARRAY_BYTES", "NO")]).await {
        check_many(&client, true).await;
    }
}
