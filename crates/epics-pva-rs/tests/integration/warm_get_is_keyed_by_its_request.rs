//! A GET re-execs a kept op only when the op was opened with the GET's own
//! INIT pvRequest, whatever that request is, and a channel keeps one op per
//! request, up to four.
//!
//! The scripted server answers every exec with the number of the op it ran
//! on, counting from 1 in INIT order, so the value a GET returns names the
//! op that served it.

// RTEMS-EXEC-MODEL-ALLOW(3): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::collections::HashMap;
use std::sync::Arc;

use parking_lot::Mutex;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const NAME: &str = "K:PV";

fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
}

fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

/// The ops the server opened, in INIT order: op `n` is `requests[n - 1]`.
#[derive(Default)]
struct Ops {
    by_ioid: HashMap<u32, usize>,
    requests: Vec<Vec<u8>>,
    destroyed: Vec<usize>,
}

async fn serve_conn(mut sock: tokio::net::TcpStream, ops: Arc<Mutex<Ops>>) {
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
            } else if cmd == Command::DestroyRequest.code() {
                let mut ops = ops.lock();
                if let Some(n) = ops.by_ioid.remove(&u32_at(&payload, 4)) {
                    ops.destroyed.push(n);
                }
                continue;
            } else if cmd == Command::Get.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                let mut ops = ops.lock();
                if subcmd & 0x08 != 0 {
                    ops.requests.push(payload[9..].to_vec());
                    let n = ops.requests.len();
                    ops.by_ioid.insert(ioid, n);
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                } else {
                    let n = ops.by_ioid[&ioid];
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&(n as f64).to_le_bytes());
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

async fn server() -> (PvaClient, Arc<Mutex<Ops>>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let ops = Arc::new(Mutex::new(Ops::default()));
    let served = ops.clone();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, served.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, ops)
}

fn op_of(value: &PvField) -> usize {
    let PvField::Structure(s) = value else {
        panic!("not a structure: {value:?}");
    };
    match s.get_value() {
        Some(ScalarValue::Double(n)) => *n as usize,
        other => panic!("no double value: {other:?}"),
    }
}

async fn get_with(client: &PvaClient, text: &str) -> usize {
    let request = PvRequestExpr::parse(text).unwrap().to_pv_field();
    let read = client
        .pvget_pv_field_with_request_value_marked(NAME, &request)
        .await
        .unwrap_or_else(|e| panic!("GET with {text}: {e:?}"));
    op_of(&read.value)
}

async fn pvget(client: &PvaClient) -> usize {
    op_of(&client.pvget(NAME).await.expect("pvget"))
}

async fn within_budget<T>(what: &str, run: impl std::future::Future<Output = T>) -> T {
    tokio::time::timeout(FACT_BUDGET, run)
        .await
        .unwrap_or_else(|_| panic!("{what} did not finish"))
}

/// Default and field GETs alternating on one channel each re-exec their own
/// op after their first GET: neither evicts the other.
#[tokio::test]
async fn alternating_default_and_field_gets_each_re_exec_their_own_op() {
    let (client, ops) = server().await;
    let field = "field(value)";
    let got = within_budget("the GETs", async {
        let mut got = Vec::new();
        for _ in 0..3 {
            got.push(pvget(&client).await);
            got.push(get_with(&client, field).await);
        }
        let mut many = client.pvget_many(&[NAME]).await;
        got.push(op_of(&many.remove(0).expect("pvget_many")));
        got
    })
    .await;
    assert_eq!(
        got,
        [1, 2, 1, 2, 1, 2, 1],
        "each request should re-exec the op it opened, pvget_many the default one"
    );
    let ops = ops.lock();
    assert_eq!(ops.requests.len(), 2, "INITs: {:?}", ops.requests);
    assert_ne!(ops.requests[0], ops.requests[1]);
    assert!(ops.destroyed.is_empty(), "destroyed: {:?}", ops.destroyed);
}

/// Past four requests the least recently used op is destroyed, and its
/// request runs cold on a new one.
#[tokio::test]
async fn past_the_bound_the_least_recently_used_op_is_destroyed() {
    let (client, ops) = server().await;
    let requests = [
        "field(value)",
        "field(alarm)",
        "field(timeStamp)",
        "field(value,alarm)",
        "field(value,timeStamp)",
    ];
    let got = within_budget("the GETs", async {
        let mut got = Vec::new();
        for r in requests {
            got.push(get_with(&client, r).await);
        }
        got.push(get_with(&client, requests[1]).await);
        got.push(get_with(&client, requests[0]).await);
        // An op is evicted after the GET that displaced it; one more GET on
        // the circuit lands behind the DESTROY.
        got.push(get_with(&client, requests[0]).await);
        got
    })
    .await;
    assert_eq!(got, [1, 2, 3, 4, 5, 2, 6, 6]);
    assert_eq!(
        ops.lock().destroyed,
        [1, 3],
        "the fifth op should evict the first, and the sixth the least recently used"
    );
}

/// A GET whose request's op another GET has taken runs cold on its own op;
/// one of the two stays kept, the other is destroyed.
#[tokio::test]
async fn a_concurrent_get_with_the_same_request_runs_cold() {
    let (client, ops) = server().await;
    let field = "field(value)";
    within_budget("the first GET", get_with(&client, field)).await;
    let (a, b) = within_budget("the concurrent GETs", async {
        tokio::join!(get_with(&client, field), get_with(&client, field))
    })
    .await;
    let mut both = [a, b];
    both.sort_unstable();
    assert_eq!(
        both,
        [1, 2],
        "one GET re-execs the kept op, the other opens one"
    );
    // The op not kept is destroyed after both GETs; the next GET on the
    // circuit lands behind its DESTROY.
    let last = within_budget("the last GET", get_with(&client, field)).await;
    let ops = ops.lock();
    assert_eq!(ops.destroyed.len(), 1, "destroyed: {:?}", ops.destroyed);
    assert_eq!(
        last,
        3 - ops.destroyed[0],
        "the next GET should re-exec the op that stayed"
    );
    assert_eq!(ops.requests.len(), 2);
}
