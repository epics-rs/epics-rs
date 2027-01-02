//! `pvput_begin_told` tells its caller in the circuit's reader that the last
//! reply the value is built from is there, so of several puts in the order the
//! server answered them, and takes that back unless the value is sent.
//!
//! pvxs asks for a put's readback and sends its DATA where it reads the reply
//! before (`clientget.cpp:514-543`).

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::pin::Pin;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::PutOp;
use epics_pva_rs::error::PvaResult;
use epics_pva_rs::proto::{BitSet, Command, Status};
use epics_pva_rs::pvdata::encode::encode_type_desc;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

use crate::an_unanswered_op_is_destroyed::{
    ORDER, PV, Poke, Rig, SID, Seen, marked_value, nt_value,
};
use crate::frames_crossing_an_ops_end::{ok_with_type, op_reply};

type Begun<'a> = Pin<Box<dyn Future<Output = PvaResult<PutOp>> + Send + 'a>>;

/// What the puts told, with the index of each.
#[derive(Clone, Default)]
struct Heard(Arc<Mutex<Vec<(usize, bool)>>>);

impl Heard {
    fn begin<'a>(&self, client: &'a PvaClient, index: usize, fetch: bool) -> Begun<'a> {
        let heard = self.0.clone();
        let told = Arc::new(move |on| heard.lock().push((index, on)));
        Box::pin(client.pvput_begin_told(PV, None, fetch, told))
    }

    fn take(&self) -> Vec<(usize, bool)> {
        std::mem::take(&mut self.0.lock())
    }
}

async fn opened(rig: &mut Rig, what: &str, put: &mut Begun<'_>) -> u32 {
    tokio::select! {
        ioid = rig.opened(what, Command::Put) => ioid,
        end = put => panic!("{what}: ended before its INIT was answered: {:?}", end.err()),
    }
}

fn ok() -> Vec<u8> {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    body
}

fn refused() -> Vec<u8> {
    let mut body = Vec::new();
    Status::error("not now").write_into(ORDER, &mut body);
    body
}

fn init_reply(ioid: u32) -> Poke {
    op_reply(Command::Put, ioid, 0x08, &ok_with_type())
}

fn readback_reply(ioid: u32) -> Poke {
    let mut body = ok();
    body.extend_from_slice(&marked_value(0.0));
    op_reply(Command::Put, ioid, 0x40, &body)
}

/// Answers up to the last reply before the DATA, with nobody polled.
async fn answer(rig: &mut Rig, what: &str, ioid: u32, fetch: bool) {
    rig.poke(init_reply(ioid));
    if fetch {
        assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
        rig.poke(readback_reply(ioid));
    }
    rig.assert_quiet(what).await;
}

async fn ends(what: &str, put: Begun<'_>) -> PvaResult<PutOp> {
    (tokio::time::timeout(FACT_BUDGET, put).await).unwrap_or_else(|_| panic!("{what}: no end"))
}

fn value_bit() -> BitSet {
    let mut changed = BitSet::new();
    changed.set(1);
    changed
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn it_tells_in_the_order_of_the_replies_with_nobody_polled() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let heard = Heard::default();
    for fetch in [false, true] {
        let what = format!("with a readback: {fetch}");
        let [mut one, mut two] = [0, 1].map(|index| heard.begin(&client, index, fetch));
        let first = opened(&mut rig, &what, &mut one).await;
        let second = opened(&mut rig, &what, &mut two).await;
        rig.poke(init_reply(second));
        rig.poke(init_reply(first));
        if fetch {
            let asked = rig.until_quiet(&what).await;
            let in_order = [second, first].map(|ioid| Seen::Exec { ioid });
            assert_eq!(asked, in_order, "{what}");
            assert_eq!(heard.take(), [], "{what}: before the readback");
            rig.poke(readback_reply(first));
            rig.poke(readback_reply(second));
        }
        rig.assert_quiet(&what).await;
        let in_order = if fetch { [0, 1] } else { [1, 0] };
        assert_eq!(heard.take(), in_order.map(|index| (index, true)), "{what}");

        for (put, ioid) in [(two, second), (one, first)] {
            let mut op = ends(&what, put).await.expect(&what);
            assert_eq!(op.take_present().is_some(), fetch, "{what}");
            let sent = op.send(&nt_value(1.0), &value_bit()).await.expect(&what);
            assert_eq!(rig.next(&what).await, Seen::Exec { ioid }, "{what}");
            rig.poke(op_reply(Command::Put, ioid, 0x00, &ok()));
            sent.wait().await.expect(&what);
            let sid = SID;
            assert_eq!(rig.next(&what).await, Seen::Destroy { sid, ioid }, "{what}");
        }
        assert_eq!(heard.take(), [], "{what}: behind the DATA");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn it_takes_it_back_within_an_end_without_the_value_sent() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let heard = Heard::default();
    for fetch in [false, true] {
        for end in [
            "unanswered",
            "refused",
            "readback refused",
            "unpolled",
            "dropped",
            "misfit",
        ] {
            if end == "readback refused" && !fetch {
                continue;
            }
            let what = format!("{end}, with a readback: {fetch}");
            let mut put = heard.begin(&client, 0, fetch);
            let ioid = opened(&mut rig, &what, &mut put).await;
            match end {
                "unanswered" => {
                    drop(put);
                    rig.poke(init_reply(ioid));
                }
                "refused" => {
                    rig.poke(op_reply(Command::Put, ioid, 0x08, &refused()));
                    assert!(ends(&what, put).await.is_err(), "{what}");
                }
                "readback refused" => {
                    rig.poke(init_reply(ioid));
                    rig.poke(op_reply(Command::Put, ioid, 0x40, &refused()));
                    assert!(ends(&what, put).await.is_err(), "{what}");
                }
                _ => {
                    answer(&mut rig, &what, ioid, fetch).await;
                    assert_eq!(heard.take(), [(0, true)], "{what}");
                    match end {
                        "unpolled" => drop(put),
                        "dropped" => drop(ends(&what, put).await.expect(&what)),
                        _ => {
                            let op = ends(&what, put).await.expect(&what);
                            let misfit = PvField::Scalar(ScalarValue::Double(1.0));
                            let sent = op.send(&misfit, &value_bit()).await;
                            assert!(sent.is_err(), "{what}");
                        }
                    }
                    assert_eq!(heard.take(), [(0, false)], "{what}");
                }
            }
            let seen = rig.until_quiet(&what).await;
            let destroyed = seen.contains(&Seen::Destroy { sid: SID, ioid });
            assert!(destroyed, "{what}: {seen:?}");
            assert_eq!(heard.take(), [], "{what}: behind its end");
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_lost_circuit_takes_it_back_while_the_value_is_unsent() {
    for (fetch, lost) in [false, true].into_iter().flat_map(|fetch| {
        ["unanswered", "misread", "unpolled", "begun", "sent"].map(|lost| (fetch, lost))
    }) {
        let what = format!("{lost}, with a readback: {fetch}");
        let mut rig = Rig::start().await;
        let client = rig.client.clone();
        let heard = Heard::default();
        let mut put = heard.begin(&client, 0, fetch);
        let mut ioid = opened(&mut rig, &what, &mut put).await;
        if lost == "unanswered" {
            if fetch {
                rig.poke(init_reply(ioid));
                assert_eq!(rig.next(&what).await, Seen::Exec { ioid }, "{what}");
            }
            rig.lose_circuit().await;
            assert_eq!(heard.take(), [], "{what}");
            ioid = opened(&mut rig, &what, &mut put).await;
        }
        if lost == "misread" {
            // Nothing behind the status of the last reply.
            let mut last = 0x08;
            if fetch {
                rig.poke(init_reply(ioid));
                assert_eq!(rig.next(&what).await, Seen::Exec { ioid }, "{what}");
                last = 0x40;
            }
            rig.poke(op_reply(Command::Put, ioid, last, &ok()));
            ioid = opened(&mut rig, &what, &mut put).await;
            assert_eq!(heard.take(), [(0, true), (0, false)], "{what}");
        }
        answer(&mut rig, &what, ioid, fetch).await;
        assert_eq!(heard.take(), [(0, true)], "{what}");
        if lost == "unpolled" {
            rig.lose_circuit().await;
            assert_eq!(heard.take(), [(0, false)], "{what}");
        }
        let op = ends(&what, put).await.expect(&what);
        if lost == "begun" {
            rig.lose_circuit().await;
            assert_eq!(heard.take(), [(0, false)], "{what}");
        }
        let sent = op.send(&nt_value(1.0), &value_bit()).await;
        if matches!(lost, "unpolled" | "begun") {
            assert!(sent.is_err(), "{what}");
        } else {
            assert_eq!(rig.next(&what).await, Seen::Exec { ioid }, "{what}");
            rig.lose_circuit().await;
            assert!(sent.expect(&what).wait().await.is_err(), "{what}");
        }
        assert_eq!(heard.take(), [], "{what}: behind its end");
    }
}

/// The reader asks for the readback while the put's owner ends it: the end
/// comes a microsecond later each round, so it meets the reader in some.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn nothing_is_asked_behind_its_destroy() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let heard = Heard::default();
    let what = "dropped at its INIT reply";
    for late in (0..300).map(Duration::from_micros) {
        let mut put = heard.begin(&client, 0, true);
        let ioid = opened(&mut rig, what, &mut put).await;
        rig.poke(init_reply(ioid));
        let answered = Instant::now();
        while answered.elapsed() < late {
            std::hint::spin_loop();
        }
        drop(put);
        let seen = rig.until_quiet(what).await;
        let destroyed = Seen::Destroy { sid: SID, ioid };
        assert_eq!(seen.last(), Some(&destroyed), "{seen:?}");
        assert!(
            seen.len() == 1 || seen[..] == [Seen::Exec { ioid }, destroyed],
            "{seen:?}"
        );
    }
    assert_eq!(heard.take(), []);
}

/// The reader asks for 1,000 readbacks and tells of each while the server
/// takes nothing from a circuit that is full.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_full_circuit_does_not_hold_the_reader() {
    const PUTS: usize = 1000;
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let text = FieldDesc::Structure {
        struct_id: "".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::String))].into(),
    };
    let what = "the put that fills the circuit";
    let mut large: Begun<'_> = Box::pin(client.pvput_begin(PV, None, false));
    let filling = opened(&mut rig, what, &mut large).await;
    let mut body = ok();
    encode_type_desc(&text, ORDER, &mut body);
    rig.poke(op_reply(Command::Put, filling, 0x08, &body));
    let large = ends(what, large).await.expect(what);

    let (tell, mut heard) = mpsc::unbounded_channel();
    let mut ioids = Vec::new();
    let mut puts = Vec::new();
    for index in 0..PUTS {
        let tell = tell.clone();
        let told = Arc::new(move |on| {
            let _ = tell.send((index, on));
        });
        let mut put: Begun<'_> = Box::pin(client.pvput_begin_told(PV, None, true, told));
        ioids.push(opened(&mut rig, "one of many", &mut put).await);
        puts.push(put);
    }

    rig.poke(Poke::Read(false));
    let mut value = PvStructure::new("");
    value.set(
        "value",
        PvField::Scalar(ScalarValue::String("x".repeat(32 << 20).into())),
    );
    let sent = large.send(&PvField::Structure(value), &value_bit()).await;
    let _sent = sent.expect(what);
    for &ioid in &ioids {
        rig.poke(init_reply(ioid));
    }
    for &ioid in &ioids {
        rig.poke(readback_reply(ioid));
    }
    for index in 0..PUTS {
        let told = tokio::time::timeout(FACT_BUDGET, heard.recv()).await;
        assert_eq!(told.expect("the reader waits"), Some((index, true)));
    }

    rig.poke(Poke::Read(true));
    for ioid in [filling].into_iter().chain(ioids) {
        assert_eq!(rig.next("read on").await, Seen::Exec { ioid });
    }
    for put in puts {
        ends("read on", put).await.expect("one of many");
    }
}
