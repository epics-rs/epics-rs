//! The memory a message can make its receiver take, over a socket.

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
#[cfg(tokio_backend)]
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc::{UnboundedReceiver, UnboundedSender, unbounded_channel};
use epics_base_rs::runtime::task::timeout;
use fact_budget::FACT_BUDGET;

use crate::client_native::context::PvaClient;
use crate::decode::{decode_connection_validation_request, try_parse_frame};
use crate::error::PvaError;
use crate::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use crate::test_alloc::{ProcessPeak, peak_bytes};
#[cfg(tokio_backend)]
use crate::{
    pvdata::{FieldDesc, encode::default_value_for},
    server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource},
};

const ORDER: ByteOrder = ByteOrder::Little;

/// The silence limit of the side that reads. It runs on while the reader works
/// through one message, so it is longer than the test waits for an answer.
const SILENCE: Duration = FACT_BUDGET.saturating_mul(2);

/// How the peer answered a message.
#[derive(Debug, PartialEq)]
enum Outcome {
    Took,
    ResetTheCircuit,
}

#[derive(Debug, Clone, Copy)]
enum Op {
    Get,
    Put,
    Monitor,
    Rpc,
}

fn frame(cmd: Command, payload: &[u8]) -> Vec<u8> {
    frame_from(true, cmd, payload)
}

fn frame_from(server: bool, cmd: Command, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(server, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}

/// A structure of `members`, each a name and its encoded type.
fn structure(members: &[(&str, Vec<u8>)]) -> Vec<u8> {
    let mut f = vec![0x80, 0];
    encode_size_into(members.len() as u32, ORDER, &mut f);
    for (name, ty) in members {
        encode_string_into(name, ORDER, &mut f);
        f.extend_from_slice(ty);
    }
    f
}

fn define(slot: u8, ty: Vec<u8>) -> Vec<u8> {
    [vec![0xFD, slot, 0], ty].concat()
}

/// The slot of an array of a structure of 11111 empty structures.
const WIDE: u8 = 5;

/// The slot of an array of an empty structure whose id is 2 KiB long.
const NAMED: u8 = 6;

/// `{structure[] rows, any[] value, structure[] names}`, whose `rows` binds
/// [`WIDE`] and `names` [`NAMED`].
fn pv_type() -> Vec<u8> {
    let mut wide = define(0, structure(&[]));
    for slot in 1..5 {
        let again = vec![0xFE, slot - 1, 0];
        let mut members = vec![("0", wide)];
        members.extend(["1", "2", "3", "4", "5", "6", "7", "8", "9"].map(|n| (n, again.clone())));
        wide = define(slot, structure(&members));
    }
    let rows = define(WIDE, [vec![0x88], wide].concat());
    let mut named = vec![0x88, 0x80];
    encode_string_into(&"i".repeat(2 << 10), ORDER, &mut named);
    named.push(0);
    let names = define(NAMED, named);
    structure(&[("rows", rows), ("value", vec![0x8A]), ("names", names)])
}

/// `n` elements for `value`, each an empty array of `slot`'s type, after one
/// that is a string of `padding` bytes.
fn elements(slot: u8, n: usize, padding: usize) -> Vec<u8> {
    let mut f = Vec::new();
    encode_size_into(n as u32 + 1, ORDER, &mut f);
    f.extend_from_slice(&[0x01, 0x60]);
    encode_string_into(&"p".repeat(padding), ORDER, &mut f);
    for _ in 0..n {
        f.extend_from_slice(&[0x01, 0xFE, slot, 0, 0]);
    }
    f
}

/// Elements that take more memory than a server gives a message: types spelled
/// out, and nulls.
fn over_the_ceiling() -> [Vec<u8>; 2] {
    let mut nulls = Vec::new();
    encode_size_into(3 << 20, ORDER, &mut nulls);
    nulls.resize(nulls.len() + (3 << 20), 0);
    [elements(NAMED, 125_000, 2 << 20), nulls]
}

/// The reply to the operation request `payload`, `None` when it wants none.
fn op_reply(op: Op, payload: &[u8], value: &[u8]) -> Option<(Vec<u8>, bool)> {
    let subcmd = payload[8];
    let mut p = payload[4..8].to_vec();
    p.push(subcmd);
    if subcmd & 0x08 != 0 {
        Status::ok().write_into(ORDER, &mut p);
        if !matches!(op, Op::Rpc) {
            p.extend_from_slice(&pv_type());
        }
        return Some((p, false));
    }
    match op {
        Op::Get => Status::ok().write_into(ORDER, &mut p),
        Op::Put if subcmd & 0x40 != 0 => Status::ok().write_into(ORDER, &mut p),
        Op::Monitor if subcmd & 0x44 == 0x44 => p[4] = 0,
        Op::Rpc => {
            Status::ok().write_into(ORDER, &mut p);
            p.extend_from_slice(&pv_type());
            p.push(0);
            p.extend_from_slice(value);
            p.push(0);
            return Some((p, true));
        }
        _ => return None,
    }
    // A bitset of one byte marking `value`, bit 2.
    p.extend_from_slice(&[1, 1 << 2]);
    p.extend_from_slice(value);
    if matches!(op, Op::Monitor) {
        p.push(0);
    }
    Some((p, true))
}

fn serve(mut sock: TcpStream, op: Op, value: Vec<u8>, seen: UnboundedSender<Outcome>) {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend(frame(Command::ConnectionValidation, &p));
    sock.write_all(&hello).unwrap();

    let mut answered = false;
    let mut header = [0u8; 8];
    while sock.read_exact(&mut header).is_ok() {
        if header[2] & 1 != 0 {
            continue;
        }
        let mut payload = vec![0; u32_at(&header, 4) as usize];
        if sock.read_exact(&mut payload).is_err() {
            break;
        }
        let reply = match Command::from_code(header[3]) {
            Some(Command::ConnectionValidation) => frame(Command::ConnectionValidated, &[0xFF]),
            Some(Command::CreateChannel) => {
                let mut p = payload[2..6].to_vec();
                p.put_u32(42, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                frame(Command::CreateChannel, &p)
            }
            Some(cmd @ (Command::Get | Command::Put | Command::Monitor | Command::Rpc)) => {
                let Some((p, last)) = op_reply(op, &payload, &value) else {
                    continue;
                };
                answered |= last;
                frame(cmd, &p)
            }
            Some(Command::Echo) => frame(Command::Echo, &payload),
            _ => continue,
        };
        if sock.write_all(&reply).is_err() {
            break;
        }
    }
    if answered {
        let _ = seen.send(Outcome::ResetTheCircuit);
    }
}

/// A server that answers `op` with `value` on the one circuit it accepts.
fn server(op: Op, value: Vec<u8>) -> (SocketAddr, UnboundedReceiver<Outcome>) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let (tx, seen) = unbounded_channel();
    std::thread::spawn(move || {
        let (sock, _) = listener.accept().unwrap();
        drop(listener);
        serve(sock, op, value, tx);
    });
    (addr, seen)
}

/// What the client does with the reply, and the most memory it took.
async fn reply(op: Op, value: Vec<u8>) -> (Outcome, usize) {
    let (addr, mut seen) = server(op, value);
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .tcp_timeout(SILENCE)
        .build();
    let peak = ProcessPeak::start();
    let (took, mut taken) = unbounded_channel();
    let run = async {
        let done = match op {
            Op::Get => client.pvget("PV").await.map(drop),
            Op::Rpc => client.pvrpc_null("PV").await.map(drop),
            Op::Put => {
                client
                    .pvput_build("PV", |_| {
                        let _ = took.send(());
                        Err("only the readback matters".into())
                    })
                    .await
                    .ok();
                Ok(())
            }
            Op::Monitor => {
                let took = took.clone();
                let handle = client
                    .pvmonitor_handle(
                        "PV",
                        move |_, _| {
                            let _ = took.send(());
                        },
                        |_| {},
                    )
                    .await
                    .unwrap();
                taken.recv().await.unwrap();
                drop(handle);
                Ok(())
            }
        };
        if matches!(done, Err(PvaError::Disconnected)) {
            // An RPC is not sent again; `serve` tells of the reset.
            std::future::pending::<()>().await;
        }
        done.expect("the reply is the operation's answer");
        Outcome::Took
    };
    let outcome = timeout(FACT_BUDGET, async {
        tokio::select! {
            outcome = run => outcome,
            outcome = seen.recv() => outcome.unwrap(),
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{op:?}: neither a value nor a reset"));
    (outcome, peak.bytes())
}

/// A reply is held to the memory its bytes on the wire allow, through every
/// pass the client makes over it.
async fn a_reply_takes_what_its_length_allows(op: Op) {
    let (outcome, _) = reply(op, elements(WIDE, 1, 0)).await;
    assert_eq!(outcome, Outcome::Took, "{op:?}: one reference");

    // 256 bytes for each received and 1 MiB, in each of two passes.
    for (n, padding, most) in [(17, 0, 4 << 20), (250, 64 << 10, 40 << 20)] {
        let (outcome, peak) = reply(op, elements(WIDE, n, padding)).await;
        println!("{op:?}: {n} references, {outcome:?}, peak {peak}");
        assert!(peak < most, "{op:?}: {n} references took {peak} bytes");
        assert_eq!(outcome, Outcome::ResetTheCircuit, "{op:?}: {n} references");
    }
}

#[epics_macros_rs::epics_test]
async fn a_get_reply_takes_what_its_length_allows() {
    a_reply_takes_what_its_length_allows(Op::Get).await;
}

#[epics_macros_rs::epics_test]
async fn a_put_readback_takes_what_its_length_allows() {
    a_reply_takes_what_its_length_allows(Op::Put).await;
}

#[epics_macros_rs::epics_test]
async fn a_monitor_update_takes_what_its_length_allows() {
    a_reply_takes_what_its_length_allows(Op::Monitor).await;
}

#[epics_macros_rs::epics_test]
async fn an_rpc_reply_takes_what_its_length_allows() {
    a_reply_takes_what_its_length_allows(Op::Rpc).await;
}

/// A client takes what a server refuses for its size alone.
async fn a_reply_may_pass_the_servers_ceiling(op: Op) {
    for value in over_the_ceiling() {
        let (outcome, peak) = reply(op, value).await;
        println!("{op:?}: {outcome:?}, peak {peak}");
        assert_eq!(outcome, Outcome::Took, "{op:?}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_get_reply_may_pass_the_servers_ceiling() {
    a_reply_may_pass_the_servers_ceiling(Op::Get).await;
}

#[epics_macros_rs::epics_test]
async fn a_put_readback_may_pass_the_servers_ceiling() {
    a_reply_may_pass_the_servers_ceiling(Op::Put).await;
}

#[epics_macros_rs::epics_test]
async fn a_monitor_update_may_pass_the_servers_ceiling() {
    a_reply_may_pass_the_servers_ceiling(Op::Monitor).await;
}

#[epics_macros_rs::epics_test]
async fn an_rpc_reply_may_pass_the_servers_ceiling() {
    a_reply_may_pass_the_servers_ceiling(Op::Rpc).await;
}

/// A message a client sends with a value in it.
#[cfg(tokio_backend)]
#[derive(Debug, Clone, Copy)]
enum Sent {
    Login,
    PvRequest,
    Put,
    RpcArgument,
}

/// The next `cmd` message, `None` once the server has closed the circuit.
#[cfg(tokio_backend)]
fn next_of(sock: &mut TcpStream, cmd: Command) -> Option<Vec<u8>> {
    let mut header = [0u8; 8];
    loop {
        sock.read_exact(&mut header).ok()?;
        if header[2] & 1 != 0 {
            continue;
        }
        let mut payload = vec![0; u32_at(&header, 4) as usize];
        sock.read_exact(&mut payload).ok()?;
        if header[3] == cmd.code() {
            return Some(payload);
        }
    }
}

/// `value` as `value` of a [`pv_type`], sent with its type.
#[cfg(tokio_backend)]
fn typed(value: &[u8]) -> Vec<u8> {
    [&pv_type()[..], &[0], value, &[0]].concat()
}

/// What a server does with `message` when `body` is what it carries.
#[cfg(tokio_backend)]
fn send(addr: SocketAddr, message: Sent, body: &[u8]) -> Outcome {
    const INIT: u8 = 0x08;
    let mut sock = TcpStream::connect(addr).unwrap();
    sock.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    next_of(&mut sock, Command::ConnectionValidation).unwrap();
    let mut ask = |cmd: Command, p: &[u8], reply: Command| {
        // The server may close before it has read all of a message.
        let _ = sock.write_all(&frame_from(false, cmd, p));
        next_of(&mut sock, reply)
    };
    let outcome = |reply: Option<Vec<u8>>| match reply {
        Some(_) => Outcome::Took,
        None => Outcome::ResetTheCircuit,
    };

    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    p.put_u16(0, ORDER);
    let login = matches!(message, Sent::Login);
    encode_string_into(if login { "ca" } else { "anonymous" }, ORDER, &mut p);
    if login {
        p.extend_from_slice(body);
    }
    let validated = ask(
        Command::ConnectionValidation,
        &p,
        Command::ConnectionValidated,
    );
    if login {
        return outcome(validated);
    }

    let mut p = Vec::new();
    p.put_u16(1, ORDER);
    p.put_u32(1, ORDER);
    encode_string_into("PV", ORDER, &mut p);
    let created = ask(Command::CreateChannel, &p, Command::CreateChannel).unwrap();
    let op = |subcmd: u8, body: &[u8]| {
        let mut p = created[4..8].to_vec();
        p.put_u32(7, ORDER);
        p.push(subcmd);
        p.extend_from_slice(body);
        p
    };
    let cmd = match message {
        Sent::PvRequest | Sent::Put => Command::Put,
        Sent::RpcArgument => Command::Rpc,
        Sent::Login => unreachable!(),
    };
    if matches!(message, Sent::PvRequest) {
        return outcome(ask(cmd, &op(INIT, body), cmd));
    }
    ask(cmd, &op(INIT, &typed(&[0])), cmd).expect("INIT");
    outcome(ask(cmd, &op(0, body), cmd))
}

/// What a server does with `message` for each of `bodies`.
#[cfg(tokio_backend)]
async fn sent(message: Sent, bodies: Vec<Vec<u8>>) -> Vec<Outcome> {
    let pv = SharedPV::new();
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".into(), FieldDesc::VariantArray)].into(),
    };
    pv.open(desc.clone(), default_value_for(&desc)).unwrap();
    pv.on_put(|_, _| Ok(()));
    pv.on_rpc(|_, desc, value| Ok((desc, value)));
    let source = Arc::new(SharedSource::new());
    source.add("PV", pv);
    let config = PvaServerConfig {
        idle_timeout: SILENCE,
        ..PvaServerConfig::isolated()
    };
    let server = PvaServer::start(source, config).unwrap();
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_addr().port()));
    let send_all = move || bodies.iter().map(|b| send(addr, message, b)).collect();
    tokio::task::spawn_blocking(send_all).await.unwrap()
}

/// A server holds a message to its ceiling, whichever of its readers the value
/// comes through.
#[cfg(tokio_backend)]
async fn a_message_may_not_pass_the_servers_ceiling(message: Sent) {
    let [types, nulls] = over_the_ceiling();
    let bodies = [elements(WIDE, 100, 2 << 20), types, nulls].map(|value| match message {
        // The elements' type is one the PUT's pvRequest has defined.
        Sent::Put => [&[1, 1 << 1], &value[..]].concat(),
        _ => typed(&value),
    });
    assert_eq!(
        sent(message, bodies.into()).await,
        [
            Outcome::Took,
            Outcome::ResetTheCircuit,
            Outcome::ResetTheCircuit
        ],
        "{message:?}"
    );
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn a_login_may_not_pass_the_servers_ceiling() {
    a_message_may_not_pass_the_servers_ceiling(Sent::Login).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn a_put_may_not_pass_the_servers_ceiling() {
    a_message_may_not_pass_the_servers_ceiling(Sent::Put).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn an_rpc_argument_may_not_pass_the_servers_ceiling() {
    a_message_may_not_pass_the_servers_ceiling(Sent::RpcArgument).await;
}

/// A type and its value draw on one allowance: `n` empty structures of a long
/// id, which the type and the value each hold again for every one of them.
#[cfg(tokio_backend)]
async fn a_type_and_its_value_share_an_allowance(message: Sent) {
    let body = |n: usize| {
        let mut long = vec![0x80];
        encode_string_into(&"i".repeat(4000), ORDER, &mut long);
        long.push(0);
        // The RPC's INIT has bound the slots of `pv_type`.
        let mut members = vec![("m", define(7, long))];
        members.resize(n, ("m", vec![0xFE, 7, 0]));
        structure(&members)
    };
    // 4000 bytes n times over in each, of 2 MiB and 1280 bytes for each of n.
    assert_eq!(
        sent(message, vec![body(200), body(500)]).await,
        [Outcome::Took, Outcome::ResetTheCircuit],
        "{message:?}"
    );
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn a_logins_type_and_value_share_an_allowance() {
    a_type_and_its_value_share_an_allowance(Sent::Login).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn a_pv_requests_type_and_value_share_an_allowance() {
    a_type_and_its_value_share_an_allowance(Sent::PvRequest).await;
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn an_rpc_arguments_type_and_value_share_an_allowance() {
    a_type_and_its_value_share_an_allowance(Sent::RpcArgument).await;
}

/// A server announcing more authentication methods than its message holds.
#[test]
fn auth_methods_take_room_as_they_arrive() {
    let mut p = vec![0; 6];
    encode_size_into(i32::MAX as u32, ORDER, &mut p);
    encode_string_into(&"m".repeat(1 << 20), ORDER, &mut p);
    let wire = frame(Command::ConnectionValidation, &p);
    let (frame, _) = try_parse_frame(&wire).unwrap().unwrap();
    let (decoded, peak) = peak_bytes(|| decode_connection_validation_request(&frame).is_ok());
    assert!(!decoded);
    assert!(peak < 8 << 20, "refused after taking {peak} bytes");
}

/// A SEARCH announcing more names than its datagram holds takes memory for
/// those that came.
#[test]
fn a_search_takes_room_as_its_names_arrive() {
    let mut p = Vec::new();
    p.put_u32(1, ORDER);
    p.extend_from_slice(&[0; 4 + 16]);
    p.put_u16(5076, ORDER);
    p.push(0);
    p.put_u16(u16::MAX, ORDER);
    p.put_u32(1, ORDER);
    encode_string_into(&"n".repeat(60_000), ORDER, &mut p);
    let datagram = frame_from(false, Command::Search, &p);
    let (parsed, peak) =
        peak_bytes(|| crate::server_native::search::parse_search_request(&datagram).is_some());
    assert!(!parsed, "it ends before its second name");
    assert!(peak < 4 * datagram.len(), "took {peak} bytes");
}
