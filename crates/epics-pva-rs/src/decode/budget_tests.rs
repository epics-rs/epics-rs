//! The memory a server's reply can make the client take, over a socket.

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};

use epics_base_rs::runtime::task::timeout;
use fact_budget::FACT_BUDGET;
use tokio::sync::mpsc::{UnboundedReceiver, UnboundedSender, unbounded_channel};

use crate::client_native::context::PvaClient;
use crate::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use crate::test_alloc::ProcessPeak;

const ORDER: ByteOrder = ByteOrder::Little;

/// How the client answered the scripted reply.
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
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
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

/// `{structure[] rows, any[] value}`, whose `rows` binds slot 5 to an array
/// of a structure of 11111 empty structures.
fn pv_type() -> Vec<u8> {
    let mut wide = define(0, structure(&[]));
    for slot in 1..5 {
        let again = vec![0xFE, slot - 1, 0];
        let mut members = vec![("0", wide)];
        members.extend(["1", "2", "3", "4", "5", "6", "7", "8", "9"].map(|n| (n, again.clone())));
        wide = define(slot, structure(&members));
    }
    let rows = define(5, [vec![0x88], wide].concat());
    structure(&[("rows", rows), ("value", vec![0x8A])])
}

/// `n` elements for `value`, each an empty array of slot 5's type, after one
/// that is a string of `padding` bytes.
fn elements(n: usize, padding: usize) -> Vec<u8> {
    let mut f = Vec::new();
    encode_size_into(n as u32 + 1, ORDER, &mut f);
    f.extend_from_slice(&[0x01, 0x60]);
    encode_string_into(&"p".repeat(padding), ORDER, &mut f);
    for _ in 0..n {
        f.extend_from_slice(&[0x01, 0xFE, 5, 0, 0]);
    }
    f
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
    let (outcome, _) = reply(op, elements(1, 0)).await;
    assert_eq!(outcome, Outcome::Took, "{op:?}: one reference");

    // 256 bytes for each received and 1 MiB, in each of two passes.
    for (n, padding, most) in [(17, 0, 4 << 20), (250, 64 << 10, 40 << 20)] {
        let (outcome, peak) = reply(op, elements(n, padding)).await;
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
