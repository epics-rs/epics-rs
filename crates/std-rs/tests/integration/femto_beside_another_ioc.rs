//! femto with some of its records in another IOC, on either backend.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::Duration;

use epics_base_rs::runtime::log::errlog_add_listener;
use epics_base_rs::runtime::task::{self, Instant, Reactor, deadline_from_now, sleep};
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::calink_link_set_install;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use epics_seq_rs::{SeqThreadId, seq, seq_current_state, seq_gather_stats};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;
use named_port::ca_relay::CaRelay;
use std_rs::snl::femto::femto;

const INDEX: &str = "T:gainidx";
const BITS: [&str; 4] = ["T:b0", "T:b1", "T:b2", "T:bx"];
const GAIN: &str = "record(ao, \"T:gain\") {}\n";

/// The port of the other IOC in the re-run the calling test works in.
fn rerun() -> Option<u16> {
    named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search)
        .map(|[port]| port)
}

/// The ports of a way to the other IOC that can be cut, of that IOC and of the
/// one it is replaced with.
fn rerun_with_a_way() -> Option<[u16; 3]> {
    named_port::rerun_holding_ports(
        [HeldPort::tcp, HeldPort::tcp_and_udp, HeldPort::tcp_and_udp],
        |[way, ..]| own_process::ca_name_servers([way]),
    )
}

/// The record of the index at `idx`.
fn index(idx: u16) -> String {
    format!("record(mbbo, \"{INDEX}\") {{ field(VAL, \"{idx}\") }}\n")
}

/// The records of the four bits at the pattern of `idx`, and the count of the
/// puts to them.
fn bits(idx: i32) -> String {
    let bit = |(n, name)| {
        format!(
            "record(longout, \"{name}\") {{ field(VAL, \"{}\") field(FLNK, \"T:puts\") }}\n",
            idx >> n & 1
        )
    };
    let puts = "record(calc, \"T:puts\") { field(INPA, \"T:puts\") field(CALC, \"A+1\") }\n";
    BITS.iter().enumerate().map(bit).collect::<String>() + puts
}

/// The same without the count, so that each bit has a lock of its own.
fn single(idx: i32) -> String {
    bits(idx).replace("field(FLNK, \"T:puts\")", "")
}

/// `records`, whose fields begin with `VAL`, under the rules of [`allow`].
fn guarded(records: &str) -> String {
    records.replace("field(VAL", "field(ASG, \"femto\") field(VAL")
}

/// Whether others can read and write the guarded records of `db`.
fn allow(db: &PvDatabase, access: bool) {
    let rule = if access { "{ RULE(1, WRITE) }" } else { "" };
    let policy = format!("ASG(DEFAULT) {{ RULE(1, WRITE) }} ASG(femto) {rule}");
    db.acf().store(Some(Arc::new(parse_acf(&policy).unwrap())));
}

async fn load(records: &str) -> Arc<PvDatabase> {
    let reactor = Reactor::current().unwrap();
    let (db, _) = IocBuilder::new()
        .register_link_type("ca", move |db| calink_link_set_install(db, reactor))
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.mark_pini_done();
    db
}

async fn serve(port: u16, db: &Arc<PvDatabase>) -> RsrvServing {
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    RsrvServing::start(db.clone(), sockets, None, None)
        .await
        .expect("the other IOC's CA server")
}

/// femto on `here`, with `noise` as its fourth bit.
fn run(here: &Arc<PvDatabase>, noise: &str) -> SeqThreadId {
    run_with(here, &format!("G1=T:b0,G2=T:b1,G3=T:b2,NO={noise}"))
}

fn run_with(here: &Arc<PvDatabase>, bits: &str) -> SeqThreadId {
    seq(&femto, &format!("P=T:,H=,F=,{bits}"), 0, here).expect("femto starts")
}

/// femto's own IOC: `records` and the one of its messages.
async fn start(records: &str) -> (Arc<PvDatabase>, SeqThreadId) {
    let here = load(&format!("record(mbbo, \"T:debug\") {{}}\n{records}")).await;
    let task = run(&here, "T:bx");
    (here, task)
}

/// [`start`] with what is behind `relay` out of reach until femto idles: a start
/// that finds the bits puts all four, as in C.
async fn start_before_the_bits(
    relay: &CaRelay,
    server: u16,
    records: &str,
) -> (Arc<PvDatabase>, SeqThreadId) {
    relay.cut();
    let (here, task) = start(records).await;
    eventually("the start", || seq_current_state(task) == Some("idle")).await;
    relay.mend(server);
    (here, task)
}

fn number(db: &PvDatabase, name: &str) -> f64 {
    db.get_pv(name).unwrap().to_f64().unwrap()
}

/// An operator's put of the index.
async fn ask(db: &PvDatabase, idx: u16) {
    db.put_record_field_from_ca_no_notify(INDEX, "VAL", EpicsValue::Enum(idx))
        .await
        .unwrap();
}

/// The bits changed by somebody else than femto.
async fn turn(db: &PvDatabase, idx: i32) {
    for (n, name) in BITS.iter().enumerate() {
        let value = EpicsValue::Long(idx >> n & 1);
        db.put_record_field_from_ca_no_notify(name, "VAL", value)
            .await
            .unwrap();
    }
}

/// One field changed by somebody else than femto.
fn by_hand(db: &PvDatabase, record: &str, field: &str, value: i32) {
    let value = EpicsValue::Long(value);
    let held = db.lock_for_put(record, field, &value);
    db.put_record_field_from_ca_no_notify_already_locked(held, value)
        .unwrap();
}

/// The index the bits stand at.
fn bits_of(db: &PvDatabase) -> i32 {
    let bit = |(n, name): (usize, &&str)| (number(db, name) as i32) << n;
    BITS.iter().enumerate().map(bit).sum()
}

async fn eventually(what: &str, mut probe: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !probe() {
        assert!(Instant::now() < deadline, "not in time: {what}");
        sleep(Duration::from_millis(10)).await;
    }
}

/// A record locked until this is released, so that a get or a put of it
/// waits. Its holder can change it meanwhile.
struct Held(
    mpsc::Sender<(&'static str, i32)>,
    std::thread::JoinHandle<()>,
);

impl Held {
    fn of(db: &Arc<PvDatabase>, record: &'static str) -> Held {
        let db = db.clone();
        let (lock, is_locked) = mpsc::channel();
        let (put, puts) = mpsc::channel();
        let holder = std::thread::spawn(move || {
            let _held = db.lock_record(record);
            lock.send(()).unwrap();
            for (field, value) in puts {
                by_hand(&db, record, field, value);
            }
        });
        is_locked.recv().unwrap();
        Held(put, holder)
    }

    fn put(&self, field: &'static str, value: i32) {
        self.0.send((field, value)).unwrap();
    }

    fn release(self) {
        drop(self.0);
        self.1.join().unwrap();
    }
}

/// Runs `body` where a record that is held blocks only the thread that waits
/// for it.
fn on_threads(body: impl Future<Output = ()>) {
    #[cfg(tokio_backend)]
    {
        let runtime = task::ioc_runtime_builder()
            .worker_threads(8)
            .build()
            .unwrap();
        // The worker that waits for a held record may be the one that ran the
        // timers. A spawn from outside wakes another, which runs them on.
        let handle = runtime.handle().clone();
        let (ended, has_ended) = mpsc::channel::<()>();
        std::thread::spawn(move || {
            let tick = Duration::from_millis(50);
            while has_ended.recv_timeout(tick) == Err(mpsc::RecvTimeoutError::Timeout) {
                handle.spawn(async {});
            }
        });
        let _ended = ended;
        runtime.block_on(body);
    }
    #[cfg(not(tokio_backend))]
    task::test_block_on(body);
}

/// C reads the record once for a request it has heard of, and drops the
/// request when that read is not answered within its 10 s.
#[test]
fn a_request_whose_record_answers_late_is_served() {
    let Some(port) = rerun() else {
        return;
    };
    on_threads(async {
        let there = load(&index(3)).await;
        let _serving = serve(port, &there).await;
        let (here, task) = start(&(bits(8) + GAIN)).await;
        eventually("femto at index 8", || {
            (number(&there, INDEX), number(&here, "T:gain")) == (8.0, 1e3)
                && seq_current_state(task) == Some("idle")
        })
        .await;
        // not-a-wait: past the first event of the index, which asks for what stands
        sleep(Duration::from_secs(1)).await;

        let serving = Held::of(&here, "T:gain");
        ask(&there, 3).await;
        eventually("the bits at 3", || bits_of(&here) == 3).await;
        ask(&there, 5).await;
        // not-a-wait: the event is on its way while femto waits for its put of gain
        sleep(Duration::from_secs(1)).await;
        let index = Held::of(&there, INDEX);
        serving.release();
        // not-a-wait: longer than a get of the program waits
        sleep(Duration::from_secs(12)).await;
        index.release();
        eventually("the bits at 5", || bits_of(&here) == 5).await;
        eventually("gain at 5", || number(&here, "T:gain") == 1e10).await;
        assert_eq!(number(&there, INDEX), 5.0);
    });
}

/// What stands in gainidx beside bits that have just come, at a start or after
/// a loss, is no request: the index follows them and nothing is driven, as in C.
#[test]
fn the_index_follows_bits_that_have_just_come() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&(index(3) + &bits(10))).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start_before_the_bits(&relay, server, GAIN).await;
        let shows = |db: &PvDatabase, idx: f64, gain: f64| {
            number(db, INDEX) == idx && number(&here, "T:gain") == gain
        };
        eventually("index 10", || shows(&there, 10.0, 1e5)).await;
        // absence-window: a put that a late event of the index would bring
        sleep(Duration::from_secs(1)).await;
        assert_eq!((bits_of(&there), number(&there, "T:puts")), (10, 0.0));

        relay.cut();
        turn(&there, 5).await;
        ask(&there, 12).await;
        let puts = number(&there, "T:puts");
        relay.mend(server);
        eventually("index 5", || shows(&there, 5.0, 1e10)).await;
        assert_eq!((bits_of(&there), number(&there, "T:puts")), (5, puts));
        ask(&there, 12).await;
        eventually("the bits at 12", || bits_of(&there) == 12).await;
        eventually("gain at 12", || number(&here, "T:gain") == 1e7).await;

        relay.cut();
        let there = load(&(index(9) + &bits(2))).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("index 2", || shows(&there, 2.0, 1e7)).await;
        // absence-window: as above
        sleep(Duration::from_secs(1)).await;
        assert_eq!((bits_of(&there), number(&there, "T:puts")), (2, 0.0));
    });
}

/// Bits that could not be read are not four bits that are off, for which
/// index 8 is driven.
#[test]
fn nothing_is_shown_or_driven_until_the_bits_come() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(5)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        relay.cut();
        let (here, _) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        // absence-window: what a start without the bits would show
        sleep(Duration::from_secs(2)).await;
        assert_eq!(shown(), (3.0, 0.0));
        ask(&here, 7).await;
        // absence-window: what an index that is none would drive
        sleep(Duration::from_secs(1)).await;
        assert_eq!(shown(), (7.0, 0.0));
        relay.mend(server);
        eventually("index 5", || shown() == (5.0, 1e10)).await;
        // absence-window: a put that a late event of the index would bring
        sleep(Duration::from_secs(1)).await;
        assert_eq!((bits_of(&there), number(&there, "T:puts")), (5, 0.0));
    });
}

/// One put while the bits are away waits for them.
#[test]
fn a_request_made_before_the_bits_come_is_served() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(5)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        relay.cut();
        let (here, task) = start(&(index(3) + GAIN)).await;
        let lost = || {
            let stats = seq_gather_stats();
            stats.n_chans - stats.n_conn == 4 && seq_current_state(task) == Some("idle")
        };
        eventually("all but the bits", lost).await;
        // not-a-wait: past the program's first look at the index
        sleep(Duration::from_secs(1)).await;
        ask(&here, 12).await;
        relay.mend(server);
        eventually("the bits at 12", || bits_of(&there) == 12).await;
        eventually("gain at 12", || number(&here, "T:gain") == 1e7).await;
        assert_eq!(number(&here, INDEX), 12.0);
        // As in C, a bit that is there already is put as well.
        eventually("four puts", || number(&there, "T:puts") == 4.0).await;

        relay.cut();
        eventually("the loss", lost).await;
        ask(&here, 9).await;
        relay.mend(server);
        eventually("the bits at 9", || bits_of(&there) == 9).await;
        eventually("gain at 9", || number(&here, "T:gain") == 1e4).await;
        assert_eq!(number(&here, INDEX), 9.0);
        eventually("four more", || number(&there, "T:puts") == 8.0).await;

        relay.cut();
        ask(&here, 12).await;
        relay.mend(server);
        eventually("the bits at 12 again", || bits_of(&there) == 12).await;
        eventually("gain at 12", || number(&here, "T:gain") == 1e7).await;
        assert_eq!(number(&here, INDEX), 12.0);
    });
}

/// The index put here while it was away is put at its return; one put there is
/// a request, but not what its IOC starts with.
#[test]
fn an_index_that_was_away_is_told_the_bits() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let away = index(8) + GAIN;
        let there = load(&away).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start(&bits(8)).await;
        let shows = |db: &PvDatabase, idx: f64, gain: f64| {
            number(db, INDEX) == idx && number(db, "T:gain") == gain
        };
        eventually("index 8", || shows(&there, 8.0, 1e3)).await;
        // not-a-wait: past the first event of the index
        sleep(Duration::from_secs(1)).await;

        relay.cut();
        turn(&here, 5).await;
        relay.mend(server);
        eventually("index 5", || shows(&there, 5.0, 1e10)).await;
        assert_eq!(bits_of(&here), 5);

        relay.cut();
        ask(&there, 3).await;
        relay.mend(server);
        eventually("the bits at 3", || bits_of(&here) == 3).await;
        eventually("gain at 3", || shows(&there, 3.0, 1e8)).await;

        relay.cut();
        let there = load(&(index(0) + GAIN)).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("index 3", || shows(&there, 3.0, 1e8)).await;
        assert_eq!(bits_of(&here), 3);
    });
}

/// A bit that somebody else changes while the start waits for a record stays.
#[test]
fn a_bit_changed_during_the_start_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let records = format!(
            "record(mbbo, \"T:debug\") {{}}\n{}{}{GAIN}",
            index(8),
            bits(8)
        );
        let here = load(&records).await;
        let gain = Held::of(&here, "T:gain");
        run(&here, "T:bx");
        eventually("the start's index", || number(&here, INDEX) == 8.0).await;
        // not-a-wait: femto waits for its put of gain
        sleep(Duration::from_secs(1)).await;
        turn(&here, 5).await;
        // not-a-wait: the events are on their way
        sleep(Duration::from_secs(1)).await;
        gain.release();
        eventually("gain at 5", || number(&here, "T:gain") == 1e10).await;
        assert_eq!((bits_of(&here), number(&here, INDEX)), (5, 5.0));
    });
}

/// A bit that no IOC has holds no request back.
#[test]
fn a_request_is_served_beside_a_bit_that_never_comes() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let records = format!(
            "record(mbbo, \"T:debug\") {{}}\n{}{}{GAIN}",
            index(3),
            bits(2)
        );
        let here = load(&records).await;
        run(&here, "T:nowhere");
        ask(&here, 5).await;
        eventually("gain", || number(&here, "T:gain") != 0.0).await;
        ask(&here, 6).await;
        eventually("the bits at 6", || bits_of(&here) == 6).await;
        eventually("gain at 6", || number(&here, "T:gain") == 1e11).await;
        assert_eq!(number(&here, INDEX), 6.0);
    });
}

/// Bits that did not take a request are shown as they are.
#[test]
fn a_bit_that_refuses_a_request_is_shown() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let (here, _) = start(&(index(2) + &bits(2) + GAIN)).await;
        eventually("gain at 2", || number(&here, "T:gain") == 1e7).await;
        let refuses = EpicsValue::Short(1);
        here.put_pv("T:b2.DISP", refuses).await.unwrap();
        ask(&here, 5).await;
        eventually("gain at 1", || number(&here, "T:gain") == 1e6).await;
        assert_eq!((bits_of(&here), number(&here, INDEX)), (1, 1.0));
    });
}

/// So is a bit that could not be read either, once it can. Until then no gain is
/// shown.
#[test]
fn a_bit_that_refused_a_request_is_shown_when_it_can_be_read() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let bits = bits(4);
        let (bit, others) = bits.split_once('\n').unwrap();
        let there = load(&format!("{}\n{others}", guarded(bit))).await;
        allow(&there, true);
        let _serving = serve(server, &there).await;
        let _relay = CaRelay::start(way, server);
        let (here, task) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 4", || {
            shown() == (4.0, 1e9) && seq_current_state(task) == Some("idle")
        })
        .await;
        // The bit that refuses is put first.
        let puts = number(&there, "T:puts");
        let others_put = |requests| number(&there, "T:puts") == puts + 3.0 * requests;

        allow(&there, false);
        // not-a-wait: femto hears of it
        sleep(Duration::from_secs(1)).await;
        ask(&here, 5).await;
        eventually("5 refused", || others_put(1.0)).await;
        allow(&there, true);
        eventually("index 4 again", || shown() == (4.0, 1e9)).await;

        allow(&there, false);
        ask(&here, 3).await;
        eventually("the bits at 2", || bits_of(&there) == 2).await;
        ask(&here, 4).await;
        eventually("the bits at 4", || bits_of(&there) == 4).await;
        ask(&here, 5).await;
        eventually("5 refused again", || others_put(4.0)).await;
        there
            .put_record_field_from_ca_no_notify("T:bx", "VAL", EpicsValue::Long(1))
            .await
            .unwrap();
        // absence-window: of the gain of 13, bit 0 as it was asked for
        sleep(Duration::from_secs(1)).await;
        assert_eq!(number(&here, "T:gain"), 1e9);
        allow(&there, true);
        eventually("index 12", || shown() == (12.0, 1e7)).await;
        ask(&here, 5).await;
        eventually("the bits at 5", || bits_of(&there) == 5).await;
        eventually("index 5", || shown() == (5.0, 1e10)).await;
    });
}

/// A bit that refuses is asked for again when it has an event, and not for the
/// others that femto has read beside it.
#[test]
fn a_bit_that_refuses_is_left_alone() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let bits = bits(4);
        let (first, others) = bits.split_once('\n').unwrap();
        let (bit, others) = others.split_once('\n').unwrap();
        let there = load(&format!("{first}\n{}\n{others}", guarded(bit))).await;
        allow(&there, true);
        let _serving = serve(server, &there).await;
        let _relay = CaRelay::start(way, server);
        let (here, _) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 4", || shown() == (4.0, 1e9)).await;

        allow(&there, false);
        // not-a-wait: femto hears of it
        sleep(Duration::from_secs(1)).await;
        ask(&here, 5).await;
        eventually("the bits at 5", || bits_of(&there) == 5).await;
        // not-a-wait: past the events of the bits put
        sleep(Duration::from_secs(1)).await;
        let refusals = Arc::new(AtomicUsize::new(0));
        let count = refusals.clone();
        errlog_add_listener(move |line| {
            if line.contains("T:b1") {
                count.fetch_add(1, Ordering::Relaxed);
            }
        });
        // absence-window: a get of the bit
        sleep(Duration::from_secs(1)).await;
        assert_eq!(refusals.load(Ordering::Relaxed), 0);
        allow(&there, true);
        eventually("index 5", || shown() == (5.0, 1e10)).await;
    });
}

/// A request that bits have yet to take is served when they come before they
/// can be read.
#[test]
fn a_request_waits_until_the_bits_can_be_read() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&guarded(&bits(4))).await;
        allow(&there, true);
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 4", || shown() == (4.0, 1e9)).await;

        relay.cut();
        allow(&there, false);
        ask(&here, 5).await;
        eventually("gain at 5", || shown() == (5.0, 1e10)).await;
        relay.mend(server);
        // not-a-wait: the bits come and refuse to be read
        sleep(Duration::from_secs(5)).await;
        allow(&there, true);
        eventually("the bits at 5", || bits_of(&there) == 5).await;
        eventually("index 5", || shown() == (5.0, 1e10)).await;
    });
}

/// An index that could not be read follows the bits when it can, and what
/// stood there first is no request.
#[test]
fn an_index_that_was_refused_is_told_the_bits() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&guarded(&index(3))).await;
        allow(&there, false);
        let _serving = serve(server, &there).await;
        let _relay = CaRelay::start(way, server);
        let (here, _) = start(&(bits(2) + GAIN)).await;
        for (idx, gain) in [(2, 1e7), (3, 1e8)] {
            turn(&here, idx).await;
            eventually("gain", || number(&here, "T:gain") == gain).await;
            // not-a-wait: the index comes and refuses what femto asks of it
            sleep(Duration::from_secs(3)).await;
            allow(&there, true);
            let told = || number(&there, INDEX) == f64::from(idx);
            eventually(&format!("index {idx}"), told).await;
            assert_eq!(bits_of(&here), idx);
            allow(&there, false);
            // not-a-wait: the change of rights is on its way
            sleep(Duration::from_secs(1)).await;
        }
    });
}

/// A bit without a name is off, and the others are served.
#[test]
fn a_bit_without_a_name_holds_nothing_back() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(2)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=T:bx");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 2", || shown() == (2.0, 1e7)).await;
        relay.cut();
        ask(&here, 9).await;
        relay.mend(server);
        eventually("the bits at 9", || bits_of(&there) == 9).await;
        eventually("index 9", || shown() == (9.0, 1e4)).await;
    });
}

/// An invalid request takes none away that the bits have yet to take.
#[test]
fn a_request_outlives_an_invalid_one_behind_it() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(5)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 5", || shown() == (5.0, 1e10)).await;
        relay.cut();
        ask(&here, 12).await;
        eventually("gain at 12", || shown() == (12.0, 1e7)).await;
        ask(&here, 7).await;
        eventually("7 refused", || shown() == (12.0, 1e7)).await;
        relay.mend(server);
        eventually("the bits at 12", || bits_of(&there) == 12).await;
        eventually("index 12", || shown() == (12.0, 1e7)).await;
    });
}

/// A request that half the bits have taken is served behind a loss of the index
/// and of the bits.
#[test]
fn a_request_half_taken_before_a_loss_is_served_after_it() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        // The puts of the first bit are counted.
        let count = "record(longout, \"T:b0\") { field(FLNK, \"T:puts\") }\n";
        let bits = single(10) + count;
        let there = load(&(index(3) + &bits)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start_before_the_bits(&relay, server, GAIN).await;
        let gain = |value: f64| number(&here, "T:gain") == value;
        eventually("index 10", || number(&there, INDEX) == 10.0).await;
        // not-a-wait: past the first events of the bits
        sleep(Duration::from_secs(1)).await;

        let bit = Held::of(&there, "T:b1");
        ask(&there, 5).await;
        eventually("the first bit", || number(&there, "T:b0") == 1.0).await;
        // not-a-wait: femto waits for its put of the second bit
        sleep(Duration::from_secs(1)).await;
        relay.cut();
        bit.release();
        eventually("gain after the cut", || gain(1e10)).await;
        relay.mend(server);
        eventually("the bits at 5", || bits_of(&there) == 5).await;
        assert_eq!(number(&there, INDEX), 5.0);
        // Not again behind the loss.
        assert_eq!(number(&there, "T:puts"), 1.0);
    });
}

/// So is one whose put was given up after 10 s without an answer.
#[test]
fn a_request_no_bit_answers_is_served_after_a_loss() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(1)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        let task = run_with(&here, "G1=T:b0,G2=,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 1", || {
            shown() == (1.0, 1e6) && seq_current_state(task) == Some("idle")
        })
        .await;

        let bit = Held::of(&there, "T:b0");
        ask(&here, 0).await;
        let puts = || seq_current_state(task) == Some("putBits");
        eventually("the put", puts).await;
        eventually("the put given up", || !puts()).await;
        relay.cut();
        bit.release();
        let there = load(&bits(1)).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("the bit at 0", || number(&there, "T:b0") == 0.0).await;
        eventually("index 0", || shown() == (0.0, 1e5)).await;
    });
}

/// A request the program has heard is shown though a bit comes just then and
/// is silent.
#[test]
fn a_request_heard_as_a_silent_bit_comes_is_shown() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(1)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 1", || shown() == (1.0, 1e6)).await;

        let away = || {
            let stats = seq_gather_stats();
            stats.n_chans - stats.n_conn
        };
        relay.cut();
        eventually("the loss", || away() == 2).await;
        let serving = Held::of(&here, "T:gain");
        ask(&here, 2).await;
        // not-a-wait: femto waits for its put of gain
        sleep(Duration::from_secs(1)).await;
        ask(&here, 3).await;
        let index = Held::of(&here, INDEX);
        serving.release();
        relay.mend(server);
        eventually("the bits connected", || away() == 0).await;
        let bit = Held::of(&there, "T:b0");
        index.release();
        eventually("index 3", || shown() == (3.0, 1e8)).await;
        bit.release();
        eventually("the bits at 3", || bits_of(&there) == 3).await;
        assert_eq!(shown(), (3.0, 1e8));
    });
}

/// A bit that has the request and answers after more than 10 s is not put
/// again.
#[test]
fn a_bit_that_answers_late_is_put_once() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let slow = "record(calcout, \"T:slow\") {}\n";
        let bits = bits(1).replace("field(CALC", "field(FLNK, \"T:slow\") field(CALC");
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&(records + &bits + slow)).await;
        let task = run_with(&here, "G1=T:b0,G2=,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 1", || shown() == (1.0, 1e6)).await;
        let puts = || seq_current_state(task) == Some("putBits");
        let served = |count| number(&here, "T:puts") == count && !puts();
        eventually("the put of the start", || served(1.0)).await;

        let delay = EpicsValue::Double(12.0);
        here.put_pv("T:slow.ODLY", delay).await.unwrap();
        ask(&here, 0).await;
        eventually("the put", puts).await;
        eventually("the put given up", || !puts()).await;
        eventually("index 0", || shown() == (0.0, 1e5)).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!(number(&here, "T:puts"), 2.0);
    });
}

/// A request does not wait for a bit that does not answer the one before it.
#[test]
fn a_request_replaces_one_no_bit_answers() {
    let Some(port) = rerun() else {
        return;
    };
    on_threads(async {
        let there = load("record(longout, \"T:b1\") { field(VAL, \"1\") }\n").await;
        let _serving = serve(port, &there).await;
        // Index 1 would be shown as well before T:b1 has come.
        let others = bits(2).replace("T:b1", "T:unused");
        let (here, task) = start(&(index(3) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 2", || {
            shown() == (2.0, 1e7) && seq_current_state(task) == Some("idle")
        })
        .await;
        let bit = Held::of(&there, "T:b1");
        ask(&here, 1).await;
        eventually("the first bit", || number(&here, "T:b0") == 1.0).await;
        ask(&here, 0).await;
        eventually("the first bit again", || {
            let state = seq_current_state(task);
            let again = number(&here, "T:b0") == 0.0;
            assert!(again || state != Some("meet"), "the bits first");
            again
        })
        .await;
        bit.release();
        eventually("index 0", || {
            shown() == (0.0, 1e5) && number(&there, "T:b1") == 0.0
        })
        .await;
    });
}

/// A bit that took its part of such a request and is changed by somebody else
/// stays.
#[test]
fn a_bit_changed_behind_a_put_no_bit_answers_stays() {
    let Some(port) = rerun() else {
        return;
    };
    on_threads(async {
        let there = load("record(longout, \"T:b1\") { field(VAL, \"1\") }\n").await;
        let _serving = serve(port, &there).await;
        // Index 1 would be shown as well before T:b1 has come.
        let others = bits(2).replace("T:b1", "T:unused");
        let (here, task) = start(&(index(3) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 2", || {
            shown() == (2.0, 1e7) && seq_current_state(task) == Some("idle")
        })
        .await;
        let bit = Held::of(&there, "T:b1");
        ask(&here, 1).await;
        eventually("the first bit", || number(&here, "T:b0") == 1.0).await;
        let off = EpicsValue::Long(0);
        here.put_record_field_from_ca_no_notify("T:b0", "VAL", off)
            .await
            .unwrap();
        let puts = || seq_current_state(task) == Some("putBits");
        eventually("the put given up", || !puts()).await;
        bit.release();
        eventually("index 0", || shown() == (0.0, 1e5)).await;
        // absence-window: a put of the request given up
        sleep(Duration::from_secs(1)).await;
        assert_eq!(number(&here, "T:b0"), 0.0);
    });
}

/// So is one the program has heard, whether its record did not answer or the
/// program had yet to look.
#[test]
fn a_request_heard_before_a_loss_is_served_after_it() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&(index(3) + &bits(10))).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start_before_the_bits(&relay, server, GAIN).await;
        eventually("index 10", || number(&there, INDEX) == 10.0).await;

        for (before, idx, looks) in [(12, 3, true), (9, 2, false)] {
            // not-a-wait: past the events of what went before
            sleep(Duration::from_secs(1)).await;
            let serving = Held::of(&here, "T:gain");
            ask(&there, before).await;
            eventually("the bits before", || bits_of(&there) == i32::from(before)).await;
            ask(&there, idx).await;
            // not-a-wait: the event is on its way while femto waits for its put of gain
            sleep(Duration::from_secs(1)).await;
            if looks {
                let index = Held::of(&there, INDEX);
                serving.release();
                // not-a-wait: femto waits for the index
                sleep(Duration::from_secs(1)).await;
                relay.cut();
                index.release();
            } else {
                relay.cut();
                // not-a-wait: the channels are down before femto looks
                sleep(Duration::from_secs(1)).await;
                serving.release();
            }
            // not-a-wait: femto has seen the loss
            sleep(Duration::from_secs(1)).await;
            relay.mend(server);
            let served = || bits_of(&there) == i32::from(idx);
            eventually(&format!("the bits at {idx}"), served).await;
            assert_eq!(number(&there, INDEX), f64::from(idx));
        }
    });
}

/// A bit changed by somebody else is newer than the request it had taken its
/// part of, and which another bit has yet to take.
#[test]
fn a_bit_changed_behind_half_a_request_stays() {
    a_bit_is_changed_behind_half_a_request(1);
}

/// A request made again is the one it repeats for a bit that took its part.
#[test]
fn a_bit_changed_behind_half_a_repeated_request_stays() {
    a_bit_is_changed_behind_half_a_request(2);
}

fn a_bit_is_changed_behind_half_a_request(asked: usize) {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load("record(longout, \"T:bx\") {}\n").await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let others = bits(2).replace("T:bx", "T:unused");
        let (here, _) = start(&(index(2) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 2", || shown() == (2.0, 1e7)).await;
        relay.cut();
        for _ in 0..asked {
            ask(&here, 12).await;
            eventually("the third bit", || number(&here, "T:b2") == 1.0).await;
            // not-a-wait: past the events of the bits put
            sleep(Duration::from_secs(1)).await;
        }
        let on = EpicsValue::Long(1);
        here.put_record_field_from_ca_no_notify("T:b0", "VAL", on)
            .await
            .unwrap();
        eventually("the change", || number(&here, INDEX) != 12.0).await;
        relay.mend(server);
        let missing = || {
            let stats = seq_gather_stats();
            stats.n_chans - stats.n_conn
        };
        eventually("the last bit", || missing() == 0).await;
        eventually("index 5", || shown() == (5.0, 1e10)).await;
        // absence-window: a put of the request given up
        sleep(Duration::from_secs(1)).await;
        let bits = ["T:b0", "T:b1", "T:b2"].map(|bit| number(&here, bit));
        assert_eq!((bits, number(&there, "T:bx")), ([1.0, 0.0, 1.0], 0.0));
    });
}

/// The puts of `T:b1` end `T:slow.ODLY` later, and are counted then.
const SLOW: &str = r#"
record(longout, "T:b1") { field(FLNK, "T:slow") }
record(calcout, "T:slow") { field(FLNK, "T:ended") }
record(calc, "T:ended") { field(INPA, "T:ended") field(CALC, "A+1") }
"#;

/// Index 2, then a request for 0 whose put of `T:b1` ends after `end` seconds.
async fn a_late_end(end: f64) -> (Arc<PvDatabase>, SeqThreadId) {
    let records = index(3) + &bits(2) + SLOW + GAIN;
    let (here, task) = start(&records).await;
    eventually("the start", || {
        number(&here, "T:ended") == 1.0 && seq_current_state(task) == Some("idle")
    })
    .await;
    assert_eq!((bits_of(&here), number(&here, INDEX)), (2, 2.0));
    let end = EpicsValue::Double(end);
    here.put_pv("T:slow.ODLY", end).await.unwrap();
    (here, task)
}

/// A bit that took its part of a request stays as somebody else changes it,
/// though its put is answered later than femto waits for that.
async fn a_bit_changed_before_the_end(change: impl AsyncFnOnce(&PvDatabase)) {
    let (here, _) = a_late_end(12.0).await;
    change(&here).await;
    eventually("the end", || number(&here, "T:ended") == 2.0).await;
    let shown = || (number(&here, INDEX), number(&here, "T:gain"));
    eventually("index 2 again", || shown() == (2.0, 1e7)).await;
    // absence-window: a second put
    sleep(Duration::from_secs(1)).await;
    assert_eq!((bits_of(&here), shown()), (2, (2.0, 1e7)));
}

#[test]
fn a_bit_changed_before_its_put_is_answered_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(a_bit_changed_before_the_end(async |here| {
        ask(here, 0).await;
        eventually("the bit", || number(here, "T:b1") == 0.0).await;
        // not-a-wait: past the event of the bit
        sleep(Duration::from_secs(1)).await;
        by_hand(here, "T:b1", "VAL", 1);
    }));
}

#[test]
fn a_bit_changed_after_its_request_was_repeated_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(a_bit_changed_before_the_end(async |here| {
        ask(here, 0).await;
        eventually("the bit", || number(here, "T:b1") == 0.0).await;
        ask(here, 0).await;
        // not-a-wait: past the event of the bit
        sleep(Duration::from_secs(1)).await;
        by_hand(here, "T:b1", "VAL", 1);
    }));
}

/// The same when the change overtakes the put's own event, so that the program
/// never sees the value it put.
#[test]
fn a_bit_never_seen_at_its_part_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(a_bit_changed_before_the_end(async |here| {
        by_hand(here, "T:b1", "MDEL", 10);
        ask(here, 0).await;
        eventually("the bit", || number(here, "T:b1") == 0.0).await;
        by_hand(here, "T:b1", "MDEL", -1);
        by_hand(here, "T:b1", "VAL", 1);
    }));
}

/// The same request made behind such a change is a new one.
#[test]
fn a_request_made_again_behind_a_change_is_served() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let (here, _) = a_late_end(14.0).await;
        by_hand(&here, "T:b1", "MDEL", 10);
        ask(&here, 0).await;
        eventually("the bit", || number(&here, "T:b1") == 0.0).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        by_hand(&here, "T:b1", "MDEL", -1);
        by_hand(&here, "T:b1", "VAL", 1);
        eventually("index 2 again", || shown() == (2.0, 1e7)).await;
        ask(&here, 0).await;
        eventually("the bits at 0", || bits_of(&here) == 0).await;
        eventually("index 0", || shown() == (0.0, 1e5)).await;
    });
}

/// The 10 s of a bit that does not answer do not begin anew at an event of
/// another.
#[test]
fn a_silent_bit_is_left_beside_one_with_events() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let (here, _) = a_late_end(90.0).await;
        by_hand(&here, "T:bx", "MDEL", -1);
        let mut last = Instant::now();
        ask(&here, 0).await;
        eventually("gain at 0", || {
            if last.elapsed() > Duration::from_secs(1) {
                by_hand(&here, "T:bx", "VAL", 0);
                last = Instant::now();
            }
            number(&here, "T:gain") == 1e5
        })
        .await;
        assert_eq!((bits_of(&here), number(&here, "T:ended")), (0, 1.0));
    });
}

/// A request made while a bit has yet to answer an older one reaches the bit
/// when it has.
#[test]
fn a_request_waits_for_the_end_of_an_older_put() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let (here, task) = a_late_end(14.0).await;
        ask(&here, 0).await;
        let puts = || seq_current_state(task) == Some("putBits");
        eventually("the put", puts).await;
        eventually("the put no longer waited for", || !puts()).await;
        ask(&here, 2).await;
        eventually("the bits at 2", || bits_of(&here) == 2).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 2", || shown() == (2.0, 1e7)).await;
    });
}

/// The put still out asks what the newest request does, though not what the one
/// between did.
#[test]
fn a_bit_changed_after_its_request_was_taken_back_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        // With a bit away the others are not read behind the put.
        let others = bits(2).replace("T:bx", "T:unused");
        let slow = SLOW.replace("T:slow\") {", "T:slow\") { field(ODLY, \"20\")");
        let (here, task) = start(&(index(3) + &others + &slow + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        let idle = || seq_current_state(task) == Some("idle");
        eventually("index 2", || shown() == (2.0, 1e7) && idle()).await;

        ask(&here, 0).await;
        eventually("the first request", || shown() == (0.0, 1e5) && idle()).await;
        for asked in [2, 1] {
            let puts = number(&here, "T:puts") + 2.0;
            ask(&here, asked).await;
            eventually("the other bits", || number(&here, "T:puts") == puts).await;
        }
        by_hand(&here, "T:b1", "VAL", 1);
        assert_eq!(number(&here, "T:ended"), 0.0);
        eventually("the end", || number(&here, "T:ended") == 1.0).await;
        eventually("index 3", || shown() == (3.0, 1e8)).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!((number(&here, "T:b1"), shown()), (1.0, (3.0, 1e8)));
    });
}

/// A bit without a time stamp is no sign of an IOC started again while its
/// circuit stands.
#[test]
fn a_bit_without_a_time_stamp_changed_behind_half_a_request_stays() {
    let Some(_) = rerun() else {
        return;
    };
    on_threads(async {
        let others = bits(0)
            .replace("T:bx", "T:unused")
            .replace("field(VAL", "field(TSE, \"-2\") field(VAL");
        let (here, task) = start(&(index(3) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 0", || shown() == (0.0, 1e5)).await;
        ask(&here, 9).await;
        eventually("index 9", || {
            shown() == (9.0, 1e4) && seq_current_state(task) == Some("idle")
        })
        .await;
        by_hand(&here, "T:b0", "VAL", 0);
        eventually("the change", || number(&here, INDEX) != 9.0).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!((number(&here, "T:b0"), shown()), (0.0, (0.0, 1e5)));
    });
}

/// It reaches it beside a bit that is silent.
#[test]
fn a_bit_that_is_free_again_is_put_beside_a_silent_one() {
    let Some(server) = rerun() else {
        return;
    };
    on_threads(async {
        let there = load(&single(1)).await;
        let _serving = serve(server, &there).await;
        let bit = "record(longout, \"T:b1\") { field(VAL, \"1\") }";
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(5));
        let here = load(&(records + bit + SLOW)).await;
        let task = run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 3", || {
            shown() == (3.0, 1e8) && seq_current_state(task) == Some("idle")
        })
        .await;
        let slow = EpicsValue::Double(12.0);
        here.put_pv("T:slow.ODLY", slow).await.unwrap();

        let silent = Held::of(&there, "T:b0");
        ask(&here, 0).await;
        eventually("the bit", || number(&here, "T:b1") == 0.0).await;
        ask(&here, 2).await;
        eventually("the bit again", || number(&here, "T:b1") == 1.0).await;
        silent.release();
        eventually("the silent bit", || number(&there, "T:b0") == 0.0).await;
        eventually("index 2", || shown() == (2.0, 1e7)).await;
    });
}

/// A bit that showed its part has it, though its put is not answered before a
/// loss.
#[test]
fn a_bit_that_showed_its_part_before_a_loss_is_not_put_again() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let bit = "record(longout, \"T:b1\") { field(VAL, \"1\") }";
        let there = load(&(bit.to_owned() + SLOW)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        // Index 3 is none the bits are at.
        let others = bits(2).replace("T:b1", "T:unused");
        let (here, task) = start(&(index(3) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 2", || {
            shown() == (2.0, 1e7) && seq_current_state(task) == Some("idle")
        })
        .await;
        let slow = EpicsValue::Double(1e3);
        there.put_pv("T:slow.ODLY", slow).await.unwrap();

        ask(&here, 0).await;
        eventually("the bit", || number(&there, "T:b1") == 0.0).await;
        // not-a-wait: past the event of the bit
        sleep(Duration::from_secs(1)).await;
        relay.cut();
        eventually("gain after the cut", || shown() == (0.0, 1e5)).await;
        by_hand(&there, "T:b1", "VAL", 1);
        relay.mend(server);
        eventually("index 2 again", || shown() == (2.0, 1e7)).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!(number(&there, "T:b1"), 1.0);
    });
}

/// The same when it shows its part while a get of it fails.
#[test]
fn a_bit_that_showed_its_part_behind_a_failed_get_is_not_put_again() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let slow = SLOW.replace("T:b1", "T:b0");
        let there = load(&(slow + "record(longout, \"T:b1\") { field(VAL, \"1\") }")).await;
        // The first put of a record ends its UDF alarm, an event whatever MDEL.
        by_hand(&there, "T:b0", "VAL", 0);
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let here = load(&format!(
            "record(mbbo, \"T:debug\") {{}}\n{}{GAIN}",
            index(3)
        ))
        .await;
        let task = run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 2", || {
            shown() == (2.0, 1e7) && seq_current_state(task) == Some("idle")
        })
        .await;
        there
            .put_pv("T:slow.ODLY", EpicsValue::Double(1e3))
            .await
            .unwrap();
        by_hand(&there, "T:b0", "MDEL", 10);

        let next = Held::of(&there, "T:b1");
        ask(&here, 1).await;
        eventually("the bit", || number(&there, "T:b0") == 1.0).await;
        // T:b1 holds the circuit, so the get of T:b0 has no answer in its 10 s.
        eventually("the puts", || shown() == (1.0, 1e6)).await;
        eventually("the get", || seq_current_state(task) == Some("meet")).await;
        by_hand(&there, "T:b0", "MDEL", -1);
        by_hand(&there, "T:b0", "VAL", 1);
        // not-a-wait: the event reaches femto while it waits for the get
        sleep(Duration::from_secs(3)).await;
        relay.cut();
        eventually("its end", || seq_current_state(task) == Some("idle")).await;
        by_hand(&there, "T:b0", "VAL", 0);
        next.release();
        relay.mend(server);
        let bits = || number(&there, "T:b0") + 2.0 * number(&there, "T:b1");
        eventually("the bits shown", || number(&here, INDEX) == bits()).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!(number(&there, "T:b0"), 0.0);
    });
}

/// A get that fails tells nothing of the bit, and the request stays owed.
#[test]
fn a_bit_that_cannot_be_read_is_no_change() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let far = |bx: &str| single(2).replace("T:bx", bx);
        let there = load(&far("T:unused")).await;
        by_hand(&there, "T:b0", "MDEL", -1);
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        let task = run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=T:bx");
        let state = |name| seq_current_state(task) == Some(name);
        let linked = || {
            let stats = seq_gather_stats();
            stats.n_chans - stats.n_conn == 1 && state("idle")
        };
        eventually("all but one", linked).await;
        // not-a-wait: past the first events of the bits
        sleep(Duration::from_secs(1)).await;

        let bit = Held::of(&there, "T:b0");
        let next = Held::of(&there, "T:b1");
        ask(&here, 11).await;
        eventually("the put", || state("putBits")).await;
        // not-a-wait: femto's put waits for the record
        sleep(Duration::from_secs(1)).await;
        bit.put("VAL", 0);
        // The put itself brings no event, so the older one stays the last.
        bit.put("MDEL", 10);
        bit.release();
        // T:b1 holds the circuit, so the get of T:b0 has no answer in its 10 s.
        eventually("the get", || state("updateGain")).await;
        eventually("its end", || !state("updateGain")).await;
        relay.cut();
        next.release();

        let there = load(&far("T:bx")).await;
        by_hand(&there, "T:b0", "VAL", 1);
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("the bit that was away", || number(&there, "T:bx") == 1.0).await;
        eventually("index 11", || number(&here, INDEX) == 11.0).await;
    });
}

/// A bit that shows its part of a request made again has it, though the put
/// was the first one's.
#[test]
fn a_bit_that_showed_a_request_made_again_is_not_put_again() {
    let Some(server) = rerun() else {
        return;
    };
    on_threads(async {
        let bit = "record(longout, \"T:b0\") { field(VAL, \"1\") }";
        let there = load(&(bit.to_owned() + &SLOW.replace("T:b1", "T:b0"))).await;
        let _serving = serve(server, &there).await;
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        let task = run_with(&here, "G1=T:b0,G2=,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 1", || {
            shown() == (1.0, 1e6) && seq_current_state(task) == Some("idle")
        })
        .await;
        let slow = EpicsValue::Double(12.0);
        there.put_pv("T:slow.ODLY", slow).await.unwrap();

        let bit = Held::of(&there, "T:b0");
        for (idx, gain) in [(0, 1e5), (1, 1e6), (0, 1e5)] {
            ask(&here, idx).await;
            eventually("the request", || shown() == (idx.into(), gain)).await;
        }
        bit.release();
        eventually("the bit", || number(&there, "T:b0") == 0.0).await;
        // not-a-wait: past the event of the bit
        sleep(Duration::from_secs(1)).await;
        by_hand(&there, "T:b0", "VAL", 1);
        eventually("the end", || number(&there, "T:ended") == 2.0).await;
        eventually("index 1 again", || shown() == (1.0, 1e6)).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!((number(&there, "T:b0"), shown()), (1.0, (1.0, 1e6)));
    });
}

/// Nor is one that shows its part after a loss, while the other bit is waited
/// for.
#[test]
fn a_bit_that_showed_its_part_before_its_second_put_is_not_put_again() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&single(1)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        let task = run_with(&here, "G1=T:b0,G2=T:b1,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 1", || {
            shown() == (1.0, 1e6) && seq_current_state(task) == Some("idle")
        })
        .await;
        // Index 1 is shown without T:b1 too.
        by_hand(&there, "T:b1", "VAL", 1);
        eventually("the second bit", || shown() == (3.0, 1e8)).await;
        by_hand(&there, "T:b1", "VAL", 0);
        eventually("index 1 again", || shown() == (1.0, 1e6)).await;

        let bit = Held::of(&there, "T:b1");
        ask(&here, 2).await;
        eventually("both puts", || shown() == (2.0, 1e7)).await;
        relay.cut();
        bit.release();
        let slow = SLOW
            .replace("T:b1", "T:b0")
            .replace("T:slow\") {", "T:slow\") { field(ODLY, \"12\")");
        let there = load(&(single(1) + &slow)).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("the first bit", || number(&there, "T:b0") == 0.0).await;
        by_hand(&there, "T:b1", "VAL", 1);
        // not-a-wait: past the event of the bit
        sleep(Duration::from_secs(1)).await;
        by_hand(&there, "T:b1", "VAL", 0);
        eventually("the end", || number(&there, "T:ended") == 1.0).await;
        eventually("index 0", || shown() == (0.0, 1e5)).await;
        // absence-window: a second put
        sleep(Duration::from_secs(1)).await;
        assert_eq!((number(&there, "T:b1"), shown()), (0.0, (0.0, 1e5)));
    });
}

/// A bit whose IOC has been started again has yet to take its part, and nobody
/// has changed it.
#[test]
fn a_request_half_taken_is_served_when_the_ioc_of_the_bits_starts_again() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&single(10)).await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let (here, _) = start(&(index(3) + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("index 10", || shown() == (10.0, 1e5)).await;
        // not-a-wait: past the first events of the bits
        sleep(Duration::from_secs(1)).await;

        let bit = Held::of(&there, "T:b1");
        ask(&here, 5).await;
        eventually("the first bit", || number(&there, "T:b0") == 1.0).await;
        // not-a-wait: femto waits for its put of the second bit
        sleep(Duration::from_secs(1)).await;
        relay.cut();
        bit.release();
        let there = load(&single(10)).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("the bits at 5", || bits_of(&there) == 5).await;
        eventually("index 5", || shown() == (5.0, 1e10)).await;
    });
}

/// An event that was on its way when a bit was put tells nothing of the put.
#[test]
fn an_event_older_than_a_put_that_is_lost_is_no_answer() {
    let Some([way, server, replaced]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load(&bits(1)).await;
        by_hand(&there, "T:b0", "MDEL", -1);
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let records = format!("record(mbbo, \"T:debug\") {{}}\n{}{GAIN}", index(3));
        let here = load(&records).await;
        let task = run_with(&here, "G1=T:b0,G2=,G3=,NO=");
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        eventually("femto at index 1", || {
            shown() == (1.0, 1e6) && seq_current_state(task) == Some("idle")
        })
        .await;

        let bit = Held::of(&there, "T:b0");
        ask(&here, 0).await;
        let puts = || seq_current_state(task) == Some("putBits");
        eventually("the put", puts).await;
        bit.put("VAL", 1);
        // not-a-wait: the event reaches femto, whose put waits for the record
        sleep(Duration::from_secs(1)).await;
        relay.cut();
        eventually("gain after the cut", || shown() == (0.0, 1e5)).await;
        // absence-window: that event taken for the bit
        sleep(Duration::from_secs(1)).await;
        assert_eq!(shown(), (0.0, 1e5));
        let there = load(&bits(1)).await;
        let _serving = serve(replaced, &there).await;
        relay.mend(replaced);
        eventually("the bit at 0", || number(&there, "T:b0") == 0.0).await;
        eventually("index 0", || shown() == (0.0, 1e5)).await;
        bit.release();
    });
}

/// Nor that the bit was changed after it.
#[test]
fn an_event_older_than_a_put_that_is_answered_is_no_change() {
    let Some([way, server, _]) = rerun_with_a_way() else {
        return;
    };
    on_threads(async {
        let there = load("record(longout, \"T:bx\") { field(VAL, 1) }\n").await;
        let _serving = serve(server, &there).await;
        let relay = CaRelay::start(way, server);
        let others = bits(2).replace("T:bx", "T:unused");
        let (here, task) = start(&(index(3) + &others + GAIN)).await;
        let shown = || (number(&here, INDEX), number(&here, "T:gain"));
        // Not shown before T:bx has been read.
        eventually("index 10", || shown() == (10.0, 1e5)).await;
        relay.cut();
        // A femto that still reads T:b0 would wait for its record below.
        let lost = || {
            let stats = seq_gather_stats();
            stats.n_chans - stats.n_conn == 1 && seq_current_state(task) == Some("idle")
        };
        eventually("the loss", lost).await;
        by_hand(&here, "T:b0", "MDEL", -1);

        let bit = Held::of(&here, "T:b0");
        ask(&here, 1).await;
        let puts = || seq_current_state(task) == Some("putBits");
        eventually("the put", puts).await;
        // not-a-wait: femto's put waits for the record
        sleep(Duration::from_secs(1)).await;
        bit.put("VAL", 0);
        // The put itself brings no event, so the older one stays the last.
        bit.put("MDEL", 10);
        bit.release();
        eventually("gain of index 1", || shown() == (1.0, 1e6)).await;
        // not-a-wait: past the events of the bits put
        sleep(Duration::from_secs(1)).await;
        relay.mend(server);
        eventually("the bit that was away", || number(&there, "T:bx") == 0.0).await;
        assert_eq!((number(&here, "T:b0"), shown()), (1.0, (1.0, 1e6)));
    });
}
