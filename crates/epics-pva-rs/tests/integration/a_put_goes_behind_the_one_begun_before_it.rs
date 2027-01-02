//! The one-call puts of one task, and those of `start_put`, send their DATA in
//! the order they began in, however their INITs are answered and whichever is
//! polled first.
//!
//! pvxs sends a put's DATA where it reads the INIT reply, so its puts to one PV
//! go in the order of `exec()` (`clientget.cpp:514-543`).

// RTEMS-EXEC-MODEL-ALLOW(12): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::pin::{Pin, pin};
use std::sync::{Arc, Barrier};
use std::time::Duration;

use futures_util::FutureExt;

use epics_base_rs::runtime::task::Reactor;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::{PvaError, PvaResult};
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::proto::{BitSet, Command, Status};
use epics_pva_rs::pvdata::{ScalarType, encode::default_value_for};
use epics_pva_rs::server_native::{SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

use crate::a_pv_s_end_ends_its_channels::{Driver, Serving};
use crate::an_unanswered_op_is_destroyed::{ORDER, PV, Poke, Rig, Seen, marked_value, nt_value};
use crate::frames_crossing_an_ops_end::{ok_with_type, op_reply};

type Put<'a> = Pin<Box<dyn Future<Output = PvaResult<()>> + Send + 'a>>;

/// [`PvaClient::pvput`], or with `readback` [`PvaClient::pvput_build`].
fn put(client: &PvaClient, readback: bool) -> Put<'_> {
    if readback {
        Box::pin(client.pvput_build(PV, |value| {
            *value = nt_value(1.0);
            Ok(())
        }))
    } else {
        Box::pin(client.pvput(PV, "1"))
    }
}

fn init_reply(ioid: u32) -> Poke {
    op_reply(Command::Put, ioid, 0x08, &ok_with_type())
}

fn readback_reply(ioid: u32) -> Poke {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    body.extend_from_slice(&marked_value(0.0));
    op_reply(Command::Put, ioid, 0x40, &body)
}

fn done(ioid: u32) -> Poke {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    op_reply(Command::Put, ioid, 0x00, &body)
}

/// Runs `put` until the server has its INIT.
async fn opened(rig: &mut Rig, what: &str, put: &mut Put<'_>) -> u32 {
    tokio::select! {
        ioid = rig.opened(what, Command::Put) => ioid,
        end = put => panic!("{what}: ended before its INIT was answered: {end:?}"),
    }
}

/// Answers the INITs, and returns once the client has read the replies.
async fn answer(rig: &mut Rig, what: &str, ioids: &[u32]) {
    for &ioid in ioids {
        rig.poke(init_reply(ioid));
    }
    rig.assert_quiet(what).await;
}

/// Asserts that one poll sends the next frame of `put`.
async fn goes(rig: &mut Rig, what: &str, put: &mut Put<'_>, ioid: u32) {
    let end = put.as_mut().now_or_never();
    assert!(end.is_none(), "{what}: {end:?}");
    assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
}

/// Asserts that a poll sends nothing. Once per wait: a second poll could come
/// after the limit.
async fn waits(rig: &mut Rig, what: &str, put: &mut Put<'_>) {
    let end = put.as_mut().now_or_never();
    assert!(end.is_none(), "{what}: {end:?}");
    rig.assert_quiet(what).await;
}

/// Answers `put`, whose DATA was the last frame the client sent for it.
async fn ends(rig: &mut Rig, what: &str, put: Put<'_>, ioid: u32) {
    rig.poke(done(ioid));
    let end = tokio::time::timeout(FACT_BUDGET, put).await;
    end.expect("the put was never answered").expect(what);
    sent_no_more(rig, what).await;
}

fn passed(end: &PvaResult<()>) -> bool {
    matches!(end, Err(PvaError::Protocol(why)) if why.contains("a later put"))
}

async fn sent_no_more(rig: &mut Rig, what: &str) {
    let more = rig.until_quiet(what).await;
    let exec = more.iter().any(|seen| matches!(seen, Seen::Exec { .. }));
    assert!(!exec, "{what}: {more:?}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_one_polled_last_goes_first() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    for readbacks in [[false, false], [true, true], [true, false], [false, true]] {
        let what = format!("with a readback: {readbacks:?}");
        let [mut one, mut two] = readbacks.map(|readback| put(&client, readback));
        let first = opened(&mut rig, &what, &mut one).await;
        let second = opened(&mut rig, &what, &mut two).await;
        answer(&mut rig, &what, &[first, second]).await;
        if readbacks[1] {
            goes(&mut rig, &what, &mut two, second).await;
            rig.poke(readback_reply(second));
            rig.assert_quiet(&what).await;
        }
        if readbacks[0] {
            goes(&mut rig, &what, &mut one, first).await;
            waits(&mut rig, &what, &mut two).await;
            rig.poke(readback_reply(first));
            rig.assert_quiet(&what).await;
        } else {
            waits(&mut rig, &what, &mut two).await;
        }
        goes(&mut rig, &what, &mut one, first).await;
        goes(&mut rig, &what, &mut two, second).await;
        ends(&mut rig, &what, two, second).await;
        ends(&mut rig, &what, one, first).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn one_that_ends_unsent_holds_nobody_back() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    for what in ["dropped", "its builder fails", "its INIT is refused"] {
        let mut one: Put<'_> = Box::pin(client.pvput_build(PV, |_| Err("no value".into())));
        let mut two = put(&client, false);
        let first = opened(&mut rig, what, &mut one).await;
        let second = opened(&mut rig, what, &mut two).await;
        answer(&mut rig, what, &[second]).await;
        if what == "its builder fails" {
            answer(&mut rig, what, &[first]).await;
            goes(&mut rig, what, &mut one, first).await;
        }
        waits(&mut rig, what, &mut two).await;
        match what {
            "its builder fails" => {
                rig.poke(readback_reply(first));
            }
            "its INIT is refused" => {
                let mut body = Vec::new();
                Status::error("not now").write_into(ORDER, &mut body);
                rig.poke(op_reply(Command::Put, first, 0x08, &body));
            }
            _ => {}
        }
        if what == "dropped" {
            drop(one);
        } else {
            let end = tokio::time::timeout(FACT_BUDGET, one).await;
            assert!(matches!(end, Ok(Err(_))), "{what}: {end:?}");
        }
        sent_no_more(&mut rig, what).await;
        goes(&mut rig, what, &mut two, second).await;
        ends(&mut rig, what, two, second).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn they_keep_their_order_on_the_next_circuit() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let what = "before the loss";
    let [mut one, mut two] = [(); 2].map(|()| put(&client, false));
    let first = opened(&mut rig, what, &mut one).await;
    let second = opened(&mut rig, what, &mut two).await;
    answer(&mut rig, what, &[first, second]).await;
    waits(&mut rig, what, &mut two).await;
    rig.lose_circuit().await;

    let what = "after the loss";
    let first = opened(&mut rig, what, &mut one).await;
    // At its limit it finds its circuit gone.
    let second = opened(&mut rig, what, &mut two).await;
    answer(&mut rig, what, &[first, second]).await;
    waits(&mut rig, what, &mut two).await;
    goes(&mut rig, what, &mut one, first).await;
    goes(&mut rig, what, &mut two, second).await;
    ends(&mut rig, what, one, first).await;
    ends(&mut rig, what, two, second).await;
}

/// It waited out its limit for a put that nobody polls.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_passed_put_fails_and_sends_nothing() {
    for circuit_lost in [false, true] {
        let what = format!("circuit lost: {circuit_lost}");
        let mut rig = Rig::start().await;
        let client = rig.client.clone();
        let [mut one, mut two] = [(); 2].map(|()| put(&client, false));
        let mut first = opened(&mut rig, &what, &mut one).await;
        let second = opened(&mut rig, &what, &mut two).await;
        answer(&mut rig, &what, &[second]).await;
        let seen = tokio::select! {
            seen = rig.next(&what) => seen,
            end = &mut two => panic!("{what}: {end:?}"),
        };
        assert_eq!(seen, Seen::Exec { ioid: second }, "{what}");
        ends(&mut rig, &what, two, second).await;

        if circuit_lost {
            rig.lose_circuit().await;
            first = opened(&mut rig, &what, &mut one).await;
        }
        rig.poke(init_reply(first));
        let end = tokio::time::timeout(FACT_BUDGET, one).await;
        let end = end.expect("the passed put never ended");
        assert!(passed(&end), "{what}: {end:?}");
        sent_no_more(&mut rig, &what).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_to_another_pv_does_not_wait() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let what = "two PVs";
    let mut one = put(&client, false);
    let mut other: Put<'_> = Box::pin(client.pvput("UNANSWERED:OTHER", "1"));
    let first = opened(&mut rig, what, &mut one).await;
    let second = opened(&mut rig, what, &mut other).await;
    answer(&mut rig, what, &[first, second]).await;
    goes(&mut rig, what, &mut other, second).await;
    goes(&mut rig, what, &mut one, first).await;
    ends(&mut rig, what, other, second).await;
    ends(&mut rig, what, one, first).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_in_steps_goes_when_it_is_sent() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let what = "two puts in steps";
    let mut ops = Vec::new();
    for _ in 0..2 {
        let mut begun = pin!(client.pvput_begin(PV, None, false));
        let ioid = tokio::select! {
            ioid = rig.opened(what, Command::Put) => ioid,
            _ = &mut begun => panic!("{what}: begun before its INIT was answered"),
        };
        rig.poke(init_reply(ioid));
        ops.push((ioid, begun.await.expect(what)));
    }
    let mut value = BitSet::new();
    value.set(1);
    for (ioid, op) in ops.into_iter().rev() {
        let sent = op.send(&nt_value(1.0), &value).await.expect(what);
        assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
        rig.poke(done(ioid));
        sent.wait().await.expect(what);
        sent_no_more(&mut rig, what).await;
    }
}

/// The first one's INIT stays unanswered until the second one is done, so a
/// wait would have let it pass, and the first one fail.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_of_another_task_does_not_wait() {
    let mut rig = Rig::start().await;
    let reactor = Reactor::current().expect("inside the test runtime");
    for what in ["two spawned puts", "a spawned one and a start_put"] {
        let client = rig.client.clone();
        let one = reactor.spawn(async move { client.pvput(PV, "1").await });
        let first = rig.opened(what, Command::Put).await;
        let client = rig.client.clone();
        let two = if what == "two spawned puts" {
            reactor.spawn(async move { client.pvput(PV, "2").await })
        } else {
            let mut two = client.start_put(&reactor, PV, "2");
            reactor.spawn(async move { two.wait(Some(FACT_BUDGET)).await })
        };
        let second = rig.opened(what, Command::Put).await;
        for (ioid, put) in [(second, two), (first, one)] {
            rig.poke(init_reply(ioid));
            assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
            rig.poke(done(ioid));
            put.await.expect("the put's task").expect(what);
            sent_no_more(&mut rig, what).await;
        }
    }
}

/// The newer one's caller gives up while the thread that runs both is held,
/// before and after it may go ahead.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn only_a_put_that_was_sent_strikes_out_an_older_one() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    for held in [600, 1_100].map(Duration::from_millis) {
        let what = format!("held for {held:?}");
        let mut one = put(&client, false);
        let mut two = put(&client, false);
        let first = opened(&mut rig, &what, &mut one).await;
        let second = opened(&mut rig, &what, &mut two).await;
        answer(&mut rig, &what, &[first, second]).await;
        waits(&mut rig, &what, &mut two).await;
        // not-a-wait: over before the thread is free again, which is the case.
        let mut two = Box::pin(tokio::time::timeout(Duration::from_millis(500), two));
        assert!(two.as_mut().now_or_never().is_none(), "{what}");
        // not-a-wait: the held thread is the case.
        std::thread::sleep(held);
        let end = two.as_mut().now_or_never();
        assert!(matches!(end, Some(Err(_))), "{what}: {end:?}");
        drop(two);
        let two_went = Seen::Exec { ioid: second };
        if rig.until_quiet(&what).await.contains(&two_went) {
            let end = one.as_mut().now_or_never();
            assert!(end.as_ref().is_some_and(passed), "{what}: {end:?}");
        } else {
            goes(&mut rig, &what, &mut one, first).await;
            ends(&mut rig, &what, one, first).await;
        }
    }
}

/// What was put to each PV, in the order the server took it.
type Given = Arc<Mutex<Vec<f64>>>;

fn serve(names: &[String]) -> (Serving, Vec<Given>) {
    let source = SharedSource::new();
    let desc = NTScalar::new(ScalarType::Double).build();
    let given = names.iter().map(|name| {
        let (pv, given) = (SharedPV::build_mailbox(), Given::default());
        pv.open(desc.clone(), default_value_for(&desc)).unwrap();
        pv.on_put({
            let given = given.clone();
            move |_, value| {
                let value = value.get_as("value").map_err(|e| e.to_string())?;
                given.lock().push(value);
                Ok(())
            }
        });
        source.add(name.as_str(), pv);
        given
    });
    let given = given.collect();
    (Driver::ALL[0].serve_source(Arc::new(source)), given)
}

/// Asserts that the puts of 1, 2 and so on went in that order, but for those
/// passed while the machine stood still.
fn went_in_order(what: &str, ends: &[PvaResult<()>], given: &Given) {
    let went = (1..).zip(ends).filter(|(_, end)| !passed(end));
    let went: Vec<_> = went.map(|(value, _)| f64::from(value)).collect();
    assert_eq!(*given.lock(), went, "{what}: {ends:?}");
    assert!(matches!(ends.last(), Some(Ok(()))), "{what}: {ends:?}");
}

/// No put waits for the name's channel before it has its place.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_first_puts_to_a_name_go_in_the_order_they_began_in() {
    let names: Vec<_> = (0..60).map(|n| format!("FIRST:{n}")).collect();
    let (server, given) = serve(&names);
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    let reactor = Reactor::current().expect("inside the test runtime");
    for (n, (name, given)) in names.iter().zip(&given).enumerate() {
        let start = |value| client.start_put(&reactor, name, value);
        let ends = if n % 2 == 0 {
            let [mut one, mut two] = ["1", "2"].map(start);
            [one.wait(None).await, two.wait(None).await]
        } else {
            let (mut one, two) = (start("1"), client.pvput(name, "2"));
            tokio::join!(one.wait(None), two).into()
        };
        went_in_order(name, &ends, given);
    }
}

/// The three wait for the client's search, which another task starts, and
/// `join!` polls another one first each time.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn joined_first_puts_to_a_name_go_in_the_order_they_began_in() {
    let names: Vec<_> = (0..40).map(|n| format!("JOINED:{n}")).collect();
    let (server, given) = serve(&names);
    for (name, given) in names.iter().zip(&given) {
        let client = PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(Vec::new())
            .name_servers(vec![server.addr])
            .timeout(FACT_BUDGET)
            .build();
        let both = Arc::new(Barrier::new(2));
        let search = tokio::spawn({
            let (client, both, other) = (client.clone(), both.clone(), names[0].clone());
            async move {
                both.wait();
                client.pvget(&other).await
            }
        });
        both.wait();
        let ends = tokio::join!(
            client.pvput(name, "1"),
            client.pvput(name, "2"),
            client.pvput(name, "3"),
        );
        let (one, two, three) = ends;
        went_in_order(name, &[one, two, three], given);
        search.await.unwrap().expect("the other task's read");
    }
}

/// The first one's task makes the channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_start_put_follows_the_first_one_to_a_name() {
    let mut rig = Rig::start().await;
    let reactor = Reactor::current().expect("inside the test runtime");
    let what = "the first two start_puts";
    let mut one = rig.client.start_put(&reactor, PV, "1");
    let first = rig.opened(what, Command::Put).await;
    let mut two = rig.client.start_put(&reactor, PV, "2");
    let second = rig.opened(what, Command::Put).await;
    rig.poke(init_reply(second));
    assert_eq!(rig.next(what).await, Seen::Exec { ioid: second });
    rig.poke(done(second));
    two.wait(Some(FACT_BUDGET)).await.expect(what);
    rig.poke(init_reply(first));
    let end = one.wait(Some(FACT_BUDGET)).await;
    assert!(passed(&end), "{end:?}");
    sent_no_more(&mut rig, what).await;
}

/// Which put a DATA is of is told by which one its reply ends.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn start_puts_go_in_the_order_of_the_calls() {
    let mut rig = Rig::start().await;
    let reactor = Reactor::current().expect("inside the test runtime");
    let client = rig.client.clone();
    let mut alone = put(&client, false);
    let ioid = opened(&mut rig, "alone", &mut alone).await;
    answer(&mut rig, "alone", &[ioid]).await;
    goes(&mut rig, "alone", &mut alone, ioid).await;
    ends(&mut rig, "alone", alone, ioid).await;

    let mut kept = 0;
    for _round in 0..100 {
        let what = format!("pair {kept}");
        let (mut one, mut two) = match kept % 3 {
            0 => (
                client.start_put(&reactor, PV, "1"),
                client.start_put(&reactor, PV, "2"),
            ),
            1 => {
                let (client, reactor) = (client.clone(), reactor.clone());
                let calls = async move {
                    (
                        client.start_put(&reactor, PV, "1"),
                        client.start_put(&reactor, PV, "2"),
                    )
                };
                tokio::spawn(calls).await.unwrap()
            }
            _ => std::thread::scope(|s| {
                let (client, reactor) = (&client, &reactor);
                let call = |value| s.spawn(move || client.start_put(reactor, PV, value)).join();
                (call("1").unwrap(), call("2").unwrap())
            }),
        };
        let mut ioids = [0; 2];
        for ioid in &mut ioids {
            *ioid = rig.opened(&what, Command::Put).await;
        }
        if kept % 2 == 1 {
            ioids.reverse();
        }
        // In one write, which wakes the two tasks together.
        let replies = ioids.map(|ioid| match init_reply(ioid) {
            Poke::Send(frame) => frame,
            Poke::Read(_) | Poke::CloseCircuit => unreachable!(),
        });
        rig.poke(Poke::Send(replies.concat()));

        let (first, next) = (rig.next(&what).await, rig.next(&what).await);
        let Seen::Exec { ioid: first } = first else {
            panic!("{what}: {first:?}");
        };
        rig.poke(done(first));
        if let Seen::Exec { ioid: second } = next {
            tokio::select! {
                end = one.wait(None) => end.expect(&what),
                _ = two.wait(None) => panic!("{what}: the second one's DATA went first"),
            }
            rig.poke(done(second));
            two.wait(Some(FACT_BUDGET)).await.expect(&what);
            kept += 1;
        } else {
            // The machine stood still for the limit.
            two.wait(Some(FACT_BUDGET)).await.expect(&what);
            let end = one.wait(Some(FACT_BUDGET)).await;
            assert!(passed(&end), "{what}: {next:?}, {end:?}");
        }
        sent_no_more(&mut rig, &what).await;
        if kept == 12 {
            return;
        }
    }
    panic!("{kept} pairs of 100 in time");
}
