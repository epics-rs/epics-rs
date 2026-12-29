//! A PUT's value and an RPC's argument go to a connection at most once. A
//! channel lost before that has the op run again on the next one, as a GET's
//! or GET_FIELD's is at any point; one lost after it is the op's answer,
//! since the server may have executed it.
//!
//! pvxs sends an `autoExec` PUT or RPC again whenever its channel is lost
//! (`GPROp::disconnected`, `clientget.cpp:380-404`), so one whose reply was
//! lost runs twice.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;

use futures_util::FutureExt;
use futures_util::future::join_all;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::{CommandError, PutError, PutLeaf, PutOp};
use epics_pva_rs::error::{PvaError, PvaResult};
use epics_pva_rs::proto::{BitSet, Command, Status, WriteExt};
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use fact_budget::FACT_BUDGET;

use crate::an_unanswered_op_is_destroyed::{
    ORDER, PV, Poke, Rig, SID, Seen, app_frame, marked_value, nt_value,
};
use crate::frames_crossing_an_ops_end::{ok_with_type, op_reply};

const SENT_AND_LOST: &str = "channel disconnected after the command was sent; \
                             it is not known whether it was executed";

type Call<'a> = Pin<Box<dyn Future<Output = PvaResult<()>> + Send + 'a>>;

struct Kind {
    what: &'static str,
    cmd: Command,
    /// Its first exec reads the present value.
    reads_first: bool,
    /// Its last exec can change something on the server.
    is_command: bool,
    call: fn(&PvaClient) -> Call<'_>,
}

const KINDS: [Kind; 4] = [
    Kind {
        what: "PUT",
        cmd: Command::Put,
        reads_first: false,
        is_command: true,
        call: |client| Box::pin(client.pvput(PV, "1")),
    },
    Kind {
        what: "PUT with fetch",
        cmd: Command::Put,
        reads_first: true,
        is_command: true,
        call: |client| Box::pin(client.pvput_build(PV, |_| Ok(()))),
    },
    Kind {
        what: "RPC",
        cmd: Command::Rpc,
        reads_first: false,
        is_command: true,
        call: |client| Box::pin(async { client.pvrpc_null(PV).await.map(drop) }),
    },
    Kind {
        what: "GET",
        cmd: Command::Get,
        reads_first: false,
        is_command: false,
        call: |client| Box::pin(async { client.pvget(PV).await.map(drop) }),
    },
];

/// Where the op stands when it loses its circuit, or its channel alone.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Lost {
    CircuitBeforeInitReply,
    CircuitBeforeReadback,
    CircuitBeforeCommand,
    CircuitBeforeReply,
    ChannelBeforeReply,
}

fn ok() -> Vec<u8> {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    body
}

fn destroy_channel() -> Poke {
    let mut p = Vec::new();
    p.put_u32(SID, ORDER);
    p.put_u32(1, ORDER);
    Poke::Send(app_frame(Command::DestroyChannel, p))
}

struct Run<'a> {
    kind: &'a Kind,
    at: String,
    rig: Rig,
    call: Call<'a>,
}

impl Run<'_> {
    /// The next frame of the op, which is polled meanwhile.
    async fn next(&mut self) -> Seen {
        loop {
            let seen = tokio::select! {
                seen = self.rig.next(&self.at) => seen,
                ended = &mut self.call => panic!("{} ended early: {ended:?}", self.at),
            };
            if seen != Seen::Circuit {
                return seen;
            }
        }
    }

    async fn asked(&mut self) -> u32 {
        match self.next().await {
            Seen::Init { cmd, ioid } if cmd == self.kind.cmd.code() => ioid,
            other => panic!("{}: expected its INIT: {other:?}", self.at),
        }
    }

    fn opens(&self, ioid: u32) {
        let body = match self.kind.cmd {
            Command::Rpc => ok(),
            _ => ok_with_type(),
        };
        self.rig.poke(op_reply(self.kind.cmd, ioid, 0x08, &body));
    }

    async fn exec(&mut self, ioid: u32) {
        assert_eq!(self.next().await, Seen::Exec { ioid }, "{}", self.at);
    }

    fn reads(&self, ioid: u32, subcmd: u8) {
        let mut body = ok();
        body.extend_from_slice(&marked_value(1.0));
        self.rig.poke(op_reply(self.kind.cmd, ioid, subcmd, &body));
    }

    fn answers(&self, ioid: u32) {
        match self.kind.cmd {
            Command::Get => self.reads(ioid, 0x00),
            cmd => {
                let mut body = ok();
                if cmd == Command::Rpc {
                    body.push(0xFF); // the NULL type: an empty reply
                }
                self.rig.poke(op_reply(cmd, ioid, 0x00, &body));
            }
        }
    }

    /// Runs the op until it is `lost`: whether its command went out.
    async fn lose(&mut self, lost: Lost) -> bool {
        let ioid = self.asked().await;
        if lost == Lost::CircuitBeforeInitReply {
            self.rig.lose_circuit().await;
            return false;
        }
        self.opens(ioid);
        if self.kind.reads_first {
            self.exec(ioid).await;
            if lost == Lost::CircuitBeforeReadback {
                self.rig.lose_circuit().await;
                return false;
            }
            self.reads(ioid, 0x40);
        }
        if lost == Lost::CircuitBeforeCommand {
            // Nothing polls the op, so it finds its last reply on a circuit
            // that is gone.
            let seen = self.rig.until_quiet(&self.at).await;
            assert_eq!(seen, [], "{}", self.at);
            self.rig.lose_circuit().await;
            return false;
        }
        self.exec(ioid).await;
        match lost {
            Lost::ChannelBeforeReply => self.rig.poke(destroy_channel()),
            _ => self.rig.lose_circuit().await,
        }
        self.kind.is_command
    }

    /// Serves the op to its end.
    async fn served(&mut self) {
        let ioid = self.asked().await;
        self.opens(ioid);
        if self.kind.reads_first {
            self.exec(ioid).await;
            self.reads(ioid, 0x40);
        }
        self.exec(ioid).await;
        self.answers(ioid);
    }

    async fn ended(&mut self) -> PvaResult<()> {
        tokio::time::timeout(FACT_BUDGET, &mut self.call)
            .await
            .unwrap_or_else(|_| panic!("{}: the op never ended", self.at))
    }
}

async fn lose_and_end(kind: &Kind, lost: Lost) {
    let rig = Rig::start().await;
    let client = rig.client.clone();
    let mut run = Run {
        kind,
        at: format!("{} {lost:?}", kind.what),
        rig,
        call: (kind.call)(&client),
    };
    if run.lose(lost).await {
        let ended = run.ended().await;
        assert!(
            matches!(ended, Err(PvaError::Disconnected)),
            "{}: {ended:?}",
            run.at
        );
        // The next op's INIT is the server's next frame.
        let mut info = Box::pin(client.pvinfo(PV));
        tokio::select! {
            _ = run.rig.opened(&run.at, Command::GetField) => {}
            info = &mut info => panic!("{}: unanswered: {info:?}", run.at),
        }
    } else {
        run.served().await;
        let ended = run.ended().await;
        ended.unwrap_or_else(|e| panic!("{}: {e:?}", run.at));
    }
}

async fn each_kind_lost(lost: Lost) {
    join_all(KINDS.iter().map(|kind| lose_and_end(kind, lost))).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_op_lost_before_its_command_runs_again() {
    let readback = KINDS.iter().filter(|kind| kind.reads_first);
    tokio::join!(
        each_kind_lost(Lost::CircuitBeforeInitReply),
        join_all(readback.map(|kind| lose_and_end(kind, Lost::CircuitBeforeReadback))),
        each_kind_lost(Lost::CircuitBeforeCommand),
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_command_whose_reply_is_lost_with_its_circuit_is_not_sent_again() {
    each_kind_lost(Lost::CircuitBeforeReply).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_command_whose_reply_is_lost_with_its_channel_is_not_sent_again() {
    each_kind_lost(Lost::ChannelBeforeReply).await;
}

/// The ways a [`PutOp`] sends its DATA.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Sends {
    Value,
    Fields,
    FieldsOntoPresent,
}

/// Opens a PUT the server answers the INIT of, and the readback.
async fn begun(rig: &mut Rig, at: &str, sends: Sends) -> (PutOp, u32) {
    let fetch = sends == Sends::FieldsOntoPresent;
    let client = rig.client.clone();
    let mut op = Box::pin(client.pvput_begin(PV, None, fetch));
    let ioid = tokio::select! {
        ioid = rig.opened(at, Command::Put) => ioid,
        op = &mut op => panic!("{at}: opened before its INIT: {op:?}"),
    };
    rig.poke(op_reply(Command::Put, ioid, 0x08, &ok_with_type()));
    if fetch {
        tokio::select! {
            seen = rig.next(at) => assert_eq!(seen, Seen::Exec { ioid }, "{at}"),
            op = &mut op => panic!("{at}: opened before its readback: {op:?}"),
        }
        let mut body = ok();
        body.extend_from_slice(&marked_value(1.0));
        rig.poke(op_reply(Command::Put, ioid, 0x40, &body));
    }
    let op = tokio::time::timeout(FACT_BUDGET, op)
        .await
        .unwrap_or_else(|_| panic!("{at}: the answered PUT did not open"));
    (op.unwrap_or_else(|e| panic!("{at}: {e:?}")), ioid)
}

fn fields() -> [(String, PutLeaf); 1] {
    let value = PvField::Scalar(ScalarValue::Double(2.0));
    [("value".to_string(), PutLeaf::Typed(value))]
}

/// A caller that repeats a two-phase put itself can tell from the call that
/// failed whether the put went out.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_two_phase_put_fails_in_its_send_or_was_sent() {
    for sends in [Sends::Value, Sends::Fields, Sends::FieldsOntoPresent] {
        let send = async |op: PutOp| match sends {
            Sends::Value => {
                let mut changed = BitSet::new();
                changed.set(1);
                op.send(&nt_value(2.0), &changed).await
            }
            Sends::Fields => op.send_fields_typed(&fields()).await,
            Sends::FieldsOntoPresent => op.send_fields_onto_present(&fields()).await,
        };
        let at = format!("{sends:?}");
        let mut rig = Rig::start().await;

        let (stale, _) = begun(&mut rig, &at, sends).await;
        rig.lose_circuit().await;
        let refused = send(stale).await;
        assert!(
            matches!(refused, Err(PvaError::Disconnected)),
            "{at}: {refused:?}"
        );

        // Its INIT is the next frame, so nothing of the refused one was sent.
        let (op, ioid) = begun(&mut rig, &at, sends).await;
        let sent = send(op).await.unwrap_or_else(|e| panic!("{at}: {e:?}"));
        assert_eq!(rig.next(&at).await, Seen::Exec { ioid }, "{at}");
        rig.lose_circuit().await;
        let lost = tokio::time::timeout(FACT_BUDGET, sent.wait())
            .await
            .unwrap_or_else(|_| panic!("{at}: the put never ended"));
        assert!(
            matches!(lost, Err(PvaError::Disconnected)),
            "{at}: {lost:?}"
        );
    }
}

/// A send on a circuit that goes down at the same time is refused only if its
/// frame did not go out.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_send_did_not_go_out() {
    for round in 0..100 {
        let at = format!("round {round}");
        let mut rig = Rig::start().await;
        let (op, ioid) = begun(&mut rig, &at, Sends::Fields).await;
        let both = Arc::new(std::sync::Barrier::new(2));
        let closer = std::thread::spawn({
            let (client, both) = (rig.client.clone(), both.clone());
            move || {
                both.wait();
                client.close();
            }
        });
        both.wait();
        (0..round * 50).for_each(|_| std::hint::spin_loop());
        let sent = op.send_fields_typed(&fields()).now_or_never();
        let sent = sent.expect("a send waits for something");
        closer.join().unwrap();

        // Served once the client's circuit has been read to its end.
        let _next = tokio::net::TcpStream::connect(rig.addr).await.unwrap();
        let mut went_out = false;
        loop {
            match rig.next(&at).await {
                Seen::Circuit => break,
                seen => went_out |= seen == Seen::Exec { ioid },
            }
        }
        assert!(sent.is_ok() || !went_out, "{at}: {sent:?}, but it went out");
    }
}

#[test]
fn a_lost_command_says_that_it_was_sent() {
    let lost = || PvaError::Disconnected;
    assert_eq!(CommandError::Sent(lost()).to_string(), SENT_AND_LOST);
    assert_eq!(PutError::Sent(lost()).to_string(), SENT_AND_LOST);
    let unsent = lost().to_string();
    assert_eq!(CommandError::NotSent(lost()).to_string(), unsent);
    assert_eq!(PutError::NotSent(lost()).to_string(), unsent);
    let refused = || PvaError::Protocol("no".into());
    let text = refused().to_string();
    assert_eq!(CommandError::Sent(refused()).to_string(), text);
}
