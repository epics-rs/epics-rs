//! A server may answer a later exec of one GET op with only the fields that
//! changed since the earlier one, or with fewer fields set. A GET that
//! re-execs a kept op reads what a GET on its own op would.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering::SeqCst};

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    BitSet, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::encode::{encode_pv_field_with_bitset, encode_type_desc};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const NAME: &str = "D:PV";

const VALUE: usize = 1;
const ALARM: usize = 2;
const MESSAGE: usize = 4;

fn desc() -> FieldDesc {
    let string = || FieldDesc::Scalar(ScalarType::String);
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![
                        ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("message".into(), string()),
                    ]
                    .into(),
                },
            ),
            ("units".into(), string()),
        ]
        .into(),
    }
}

fn read(value: f64, severity: i32, message: &str) -> PvField {
    let string = |s: &str| PvField::Scalar(ScalarValue::String(s.into()));
    let mut alarm = PvStructure::new("alarm_t");
    alarm.fields.push((
        "severity".into(),
        PvField::Scalar(ScalarValue::Int(severity)),
    ));
    alarm.fields.push(("message".into(), string(message)));
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(value))));
    s.fields.push(("alarm".into(), PvField::Structure(alarm)));
    s.fields.push(("units".into(), string("")));
    PvField::Structure(s)
}

/// What a server sends in reply to an op's exec.
#[derive(Clone, Copy, Debug)]
enum Server {
    /// pvDatabase `ChannelGetLocal::get`: the whole structure to an op's
    /// first exec, then what changed since the op's last one.
    Database,
    /// QSRV1's `PDBSingleGet::get`: the whole structure to every exec.
    Whole,
    /// `Whole` before the fifth GET, `Database` from then on.
    TurnsPartial,
    /// Marks the fields it sets in an op's first reply, and the whole
    /// structure in its later ones.
    TurnsWhole,
    /// `Database`, its first reply marking the fields it sets.
    Changes,
    /// A pvxs `onGet` that sets the alarm on every other GET.
    SetsSome,
    /// The value to every exec, and the alarm, set from the second GET on,
    /// to an op that has not sent it.
    AddsAlarm,
    /// `Database` with a filter on every field that never passes a change.
    Filters,
}

/// The record a server holds at its `get`th GET: it changes at the fourth.
fn record(get: usize) -> (f64, i32, &'static str) {
    if get < 4 {
        (42.5, 2, "HIHI")
    } else {
        (7.0, 2, "LOLO")
    }
}

/// The marks and value `server` answers its `get`th GET with, on an op that
/// read the record last at `before`.
fn reply(server: Server, get: usize, before: Option<usize>) -> (Vec<usize>, PvField) {
    let (value, severity, message) = record(get);
    let changed = before.is_some_and(|before| record(before) != record(get));
    match (server, before) {
        (Server::SetsSome, _) if get.is_multiple_of(2) => (vec![VALUE], read(value, 0, "")),
        (Server::Database | Server::TurnsPartial | Server::Filters, None)
        | (Server::Whole, _)
        | (Server::TurnsWhole, Some(_)) => (vec![0], read(value, severity, message)),
        (Server::TurnsPartial, _) if get < 5 => (vec![0], read(value, severity, message)),
        (Server::Changes | Server::TurnsWhole, None) | (Server::SetsSome, _) => {
            (vec![VALUE, ALARM], read(value, severity, message))
        }
        (Server::AddsAlarm, _) if get == 1 || before.is_some_and(|before| before > 1) => {
            (vec![VALUE], read(value, 0, ""))
        }
        (Server::AddsAlarm, _) => (vec![VALUE, ALARM], read(value, severity, message)),
        (Server::Filters, Some(_)) => (vec![], read(0.0, 0, "")),
        (_, Some(_)) if changed => (vec![VALUE, MESSAGE], read(value, 0, message)),
        (_, Some(_)) => (vec![], read(0.0, 0, "")),
    }
}

/// What the `get`th GET reads, whichever op it goes out on.
fn expected(server: Server, get: usize) -> PvField {
    let (value, severity, message) = record(get);
    match server {
        Server::SetsSome if get.is_multiple_of(2) => read(value, 0, ""),
        Server::AddsAlarm if get == 1 => read(value, 0, ""),
        _ => read(value, severity, message),
    }
}

fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
}

async fn serve_conn(mut sock: tokio::net::TcpStream, served: Arc<Served>) {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
    if sock.write_all(&hello).await.is_err() {
        return;
    }

    let mut ops: HashMap<u32, Option<usize>> = HashMap::new();
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let Ok(got) = sock.read(&mut chunk).await else {
            return;
        };
        if got == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..got]);
        while buf.len() >= 8 {
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            let reply = if cmd == Command::ConnectionValidation.code() {
                app_frame(Command::ConnectionValidated.code(), vec![0xFF])
            } else if cmd == Command::CreateChannel.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(7, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    served.inits.fetch_add(1, SeqCst);
                    ops.insert(ioid, None);
                    encode_type_desc(&desc(), ORDER, &mut p);
                } else {
                    let get = served.get.load(SeqCst);
                    served.execs.fetch_add(1, SeqCst);
                    let before = ops.get_mut(&ioid).expect("an open op").replace(get);
                    let (marks, value) = reply(served.server, get, before);
                    let mut changed = BitSet::new();
                    marks.iter().for_each(|&bit| changed.set(bit));
                    changed.write_into(ORDER, &mut p);
                    encode_pv_field_with_bitset(&value, &desc(), &changed, 0, ORDER, &mut p)
                        .unwrap();
                }
                app_frame(Command::Get.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

struct Served {
    server: Server,
    /// The client's GET under way, counted from 1.
    get: AtomicUsize,
    inits: AtomicUsize,
    execs: AtomicUsize,
}

async fn serve(server: Server) -> (PvaClient, Arc<Served>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let served = Arc::new(Served {
        server,
        get: AtomicUsize::new(0),
        inits: AtomicUsize::new(0),
        execs: AtomicUsize::new(0),
    });
    let accepted = served.clone();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, accepted.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, served)
}

const SERVERS: [Server; 7] = [
    Server::Database,
    Server::Whole,
    Server::TurnsPartial,
    Server::TurnsWhole,
    Server::Changes,
    Server::SetsSome,
    Server::AddsAlarm,
];

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_pvget_reads_what_its_own_op_would() {
    for server in SERVERS {
        let (client, served) = serve(server).await;
        for get in 1..=6 {
            served.get.store(get, SeqCst);
            let got = client.pvget_marked(NAME).await.expect("GET");
            assert_eq!(got.value, expected(server, get), "{server:?} GET {get}");
            let alarm = got.marked.is_none_or(|m| m.get(ALARM));
            let sent = expected(server, get) == {
                let (value, severity, message) = record(get);
                read(value, severity, message)
            };
            assert_eq!(alarm, sent, "{server:?} GET {get}: the alarm's mark");
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_pvget_many_reads_what_its_own_op_would() {
    for server in SERVERS {
        let (client, served) = serve(server).await;
        for get in 1..=6 {
            served.get.store(get, SeqCst);
            let got = client.pvget_many(&[NAME]).await.remove(0).expect("GET");
            assert_eq!(got, expected(server, get), "{server:?} GET {get}");
        }
    }
}

/// A pvRequest may have the server process its record on each exec.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_get_the_kept_op_can_answer_costs_one_exec() {
    for server in [Server::Database, Server::Whole, Server::TurnsWhole] {
        let (client, served) = serve(server).await;
        for get in 1..=6 {
            served.get.store(get, SeqCst);
            if get.is_multiple_of(2) {
                client.pvget_many(&[NAME]).await.remove(0).expect("GET");
            } else {
                client.pvget(NAME).await.expect("GET");
            }
            assert_eq!(served.execs.load(SeqCst), get, "{server:?}");
        }
        assert_eq!(served.inits.load(SeqCst), 1, "{server:?}");
    }
}

fn request<const N: usize>(members: [(&str, PvField); N]) -> PvField {
    let mut s = PvStructure::new("");
    s.fields
        .extend(members.map(|(name, member)| (name.into(), member)));
    PvField::Structure(s)
}

/// A request's field tree is its `field` structure, or all of it without one.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_get_with_a_field_option_reads_past_the_filter() {
    let parsed = |text| PvRequestExpr::parse(text).expect(text).to_pv_field();
    let string = |s: &str| PvField::Scalar(ScalarValue::String(s.into()));
    let options = || request([("ignore", string("true"))]);
    let ignored = || request([("_options", options())]);
    let all = || request([]);
    for (name, pv_request) in [
        ("a field's", parsed("field(value[deadband=abs:100.0])")),
        (
            "a member's",
            parsed("field(value,alarm.message[ignore=true])"),
        ),
        (
            "the field tree's own",
            request([(
                "field",
                request([("_options", options()), ("value", all())]),
            )]),
        ),
        (
            "an unwrapped request's own",
            request([("_options", options()), ("value", all())]),
        ),
        (
            "an unwrapped field's, named record",
            request([("record", ignored()), ("value", all())]),
        ),
        (
            "an unwrapped field's, beside a string named field",
            request([("field", string("")), ("value", ignored())]),
        ),
    ] {
        let (client, served) = serve(Server::Filters).await;
        for get in 1..=6 {
            served.get.store(get, SeqCst);
            let (_, got) = client
                .pvget_pv_field_with_request_value(NAME, &pv_request)
                .await
                .expect("GET");
            assert_eq!(got, expected(Server::Filters, get), "{name} GET {get}");
        }
        assert_eq!(served.execs.load(SeqCst), 6, "{name}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_get_with_a_record_option_keeps_its_op() {
    let (client, served) = serve(Server::Database).await;
    let expr = PvRequestExpr::parse("record[process=true]field(value,alarm)").expect("request");
    for get in 1..=6 {
        served.get.store(get, SeqCst);
        let got = client.pvget_with_request(NAME, &expr).await.expect("GET");
        assert_eq!(got, expected(Server::Database, get), "GET {get}");
    }
    assert_eq!(served.inits.load(SeqCst), 1);
}
