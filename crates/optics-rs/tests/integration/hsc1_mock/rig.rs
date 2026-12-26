#![allow(dead_code)]

//! An HSC-1 program started on its shipped template, as the C oracle IOC
//! starts it: a `drvAsynIPPort` (`noProcessEos` 0) to the [`Hsc1`] mock, an
//! asyn record `T:asyn` on it, the template with `P=T:,HSC=hsc1:`, then
//! `seq <prog> "name=hsc1,P=T:,HSC=hsc1:,S=T:asyn"`.

use std::collections::HashMap;
use std::fmt::Debug;
use std::io::Read;
use std::net::{TcpListener, TcpStream};
use std::panic::Location;
use std::pin::pin;
use std::process::Output;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::drivers::ip_port::DrvAsynIPPort;
use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interpose::{OctetInterpose, OctetNext, OctetReadResult};
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::port::PortDriver;
use asyn_rs::registry::open_owner;
use asyn_rs::runtime::PortRuntimeHandle;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::{EpicsValue, WallTime};
use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_seq_rs::{ProgramVars, SeqProgram, SeqThreadId, seq, seq_current_state, seq_stop};
use fact_budget::FACT_BUDGET;
use own_process::Running;

use super::hsc1_mock::{Hsc1, MISSED_REPLY};

const DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/");

/// This process is a child of [`rerun`].
static REPEATED: AtomicBool = AtomicBool::new(false);

/// The posts of `errMsg` while the mock answers every command, in a child of
/// [`rerun`].
static ERRORS: Mutex<Option<DbSubscription>> = Mutex::new(None);

/// [`own_process::rerun_with_env`] for a test on a [`Rig`]. The asyn record
/// waits 0.25 s for a reply, which a starved machine overruns; a child that
/// waits or fails after its program said it missed one is run again.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun() -> bool {
    child_output().is_some()
}

/// [`rerun`] for a test that reads what its child printed.
#[must_use = "the test returns when this is some: its body already ran in the child"]
pub fn child_output() -> Option<Output> {
    if is_child() {
        return None;
    }
    let start = || own_process::Child::of_this_test().spawn();
    Some(passed(start(), start))
}

/// [`rerun`] for a table: a child for each of `cases`, all at the same time.
/// The child's case, and none in the parent once they all passed.
#[must_use = "the test returns when this is none: its body already ran in the children"]
pub fn case_of<T: Debug>(cases: &[T]) -> Option<&T> {
    const CASE: &str = "HSC1_CASE";
    if is_child() {
        let case: usize = std::env::var(CASE).unwrap().parse().unwrap();
        epics_base_rs::stderr_println!("{:?}", cases[case]);
        return Some(&cases[case]);
    }
    all_passed(CASE, (0..cases.len()).map(|case| case.to_string()));
    None
}

/// Runs a child of this test for each of `values`, in its variable `key`. All
/// are read while they run: a child stands still at its next line once its
/// pipe is full, and a user's many pipes are of 8 KiB each.
fn all_passed(key: &str, values: impl IntoIterator<Item = String>) {
    let test = std::thread::current().name().unwrap().to_owned();
    let start = |value: &str| {
        let mut child = own_process::Child::new(&test);
        child.command().env(key, value);
        child.spawn()
    };
    std::thread::scope(|s| {
        for value in values {
            s.spawn(move || passed(start(&value), || start(&value)));
        }
    });
}

fn is_child() -> bool {
    let child = own_process::is_child();
    REPEATED.store(child, Ordering::Relaxed);
    child
}

/// The output of `child`, or of the one `again` starts after it missed a
/// reply.
fn passed(mut child: Running, again: impl Fn() -> Running) -> Output {
    let start = Instant::now();
    loop {
        let out = child.wait_with_output();
        if out.status.code() == Some(MISSED_REPLY) && start.elapsed() < FACT_BUDGET {
            child = again();
            continue;
        }
        assert!(
            out.status.success(),
            "the child: {}\n{}{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        return out;
    }
}

pub struct Rig {
    pub db: Arc<PvDatabase>,
    pub hsc: Hsc1,
    task: SeqThreadId,
    _scan: ScanOwner,
    _port: PortRuntimeHandle,
}

impl Rig {
    /// A missed reply is the test's own from here on.
    pub fn expect_missed_reply(&mut self) {
        exit_if_reply_missed();
        *ERRORS.lock().unwrap() = None;
    }

    /// Stop answering.
    pub fn silence(&mut self) {
        self.expect_missed_reply();
        self.hsc.set_silent(true);
    }

    /// Undo [`Self::expect_missed_reply`].
    pub async fn expect_replies(&mut self) {
        // The same message again would not be posted.
        put(&self.db, "T:hsc1:errMsg", "").await;
        watch_errors(&self.db).await;
    }

    /// Undo [`Self::silence`].
    pub async fn answer(&mut self) {
        self.expect_replies().await;
        self.hsc.set_silent(false);
    }

    /// Keep the program in the state that puts to `pv` until the sender is
    /// dropped: a short state may be over before a test sees it.
    #[must_use = "the program goes on when this is dropped"]
    pub fn hold(&self, pv: &str) -> mpsc::Sender<()> {
        self.hold_record(format!("T:hsc1:{pv}"))
    }

    /// Keep the program in front of its next command until the sender is
    /// dropped.
    #[must_use = "the program goes on when this is dropped"]
    pub fn hold_port(&self) -> mpsc::Sender<()> {
        self.hold_record("T:asyn".to_string())
    }

    fn hold_record(&self, pv: String) -> mpsc::Sender<()> {
        let db = self.db.clone();
        let (release, released) = mpsc::channel();
        let (lock, locked) = mpsc::channel();
        std::thread::spawn(move || {
            let _held = db.lock_record(pv);
            lock.send(()).unwrap();
            released.recv().unwrap_err();
        });
        locked.recv().unwrap();
        release
    }

    /// Start the program anew, held at its first use of the record `pv`, the
    /// connect of a channel included, until the sender is dropped.
    #[must_use = "the program goes on when this is dropped"]
    pub fn start_again<V: ProgramVars>(
        &mut self,
        prog: &'static SeqProgram<V>,
        pv: &str,
    ) -> mpsc::Sender<()> {
        seq_stop(self.task);
        let held = self.hold_record(pv.to_string());
        self.task = run(prog, &self.db);
        held
    }

    /// The program's state.
    pub fn state(&self) -> Option<&'static str> {
        seq_current_state(self.task)
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        seq_stop(self.task);
        if std::thread::panicking() {
            exit_if_reply_missed();
        }
    }
}

async fn watch_errors(db: &PvDatabase) {
    if REPEATED.load(Ordering::Relaxed) {
        let errors = DbSubscription::subscribe(db, "T:hsc1:errMsg")
            .await
            .unwrap();
        *ERRORS.lock().unwrap() = Some(errors);
    }
}

/// For a loop that does more than wait: [`eventually`] and [`posted_at`] do
/// this themselves.
pub fn exit_if_reply_missed() {
    let mut errors = ERRORS.lock().unwrap();
    while let Some(Ok(post)) = errors.as_mut().map(|e| e.try_recv_event()) {
        // The other faults of `error` 18 end in "not read".
        if let Some(EpicsValue::String(msg)) = post.value().as_value()
            && msg.to_string().starts_with("communications error")
        {
            std::process::exit(MISSED_REPLY);
        }
    }
}

/// Run the child again if the start missed a reply that the test needs.
#[track_caller]
pub fn run_again_if(missed: bool) {
    if missed {
        let repeated = REPEATED.load(Ordering::Relaxed);
        assert!(repeated, "a reply was missed, and only a child runs again");
        epics_base_rs::stderr_println!("runs again: {}", Location::caller());
        std::process::exit(MISSED_REPLY);
    }
}

/// The port as [`Hsc1::record_behind`] slows it. It counts the texts read.
struct Slowed(Hsc1);

impl OctetInterpose for Slowed {
    fn read(
        &mut self,
        user: &AsynUser,
        buf: &mut [u8],
        next: &mut dyn OctetNext,
    ) -> OctetReadResult {
        self.0.read_begins();
        let read = next.read(user, buf);
        self.0.read_ended(read.nbytes_transferred > 0);
        read
    }

    fn write(
        &mut self,
        user: &mut AsynUser,
        data: &[u8],
        next: &mut dyn OctetNext,
    ) -> AsynResult<usize> {
        if self.0.refuses(data) {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "refused by the test".into(),
            });
        }
        let hsc = &self.0;
        hsc.write_behind(data, || hsc.answered(data, || next.write(user, data)))
    }

    fn flush(&mut self, user: &mut AsynUser, next: &mut dyn OctetNext) -> AsynResult<()> {
        next.flush(user)
    }
}

fn run<V: ProgramVars>(prog: &'static SeqProgram<V>, db: &Arc<PvDatabase>) -> SeqThreadId {
    seq(prog, "name=hsc1,P=T:,HSC=hsc1:,S=T:asyn", 0, db).expect("program starts")
}

/// `prog` on `template` against modules `ids`. `setup` runs on the mock
/// before the port connects; `pre` are the `dbpf`s between `iocInit` and
/// `seq`.
pub async fn start<V: ProgramVars>(
    prog: &'static SeqProgram<V>,
    template: &str,
    ids: &[&str],
    setup: impl FnOnce(&Hsc1),
    pre: &[(&str, &str)],
) -> Rig {
    start_at_site(prog, template, "", ids, setup, pre).await
}

/// [`start`] with a site's own records beside the template.
pub async fn start_at_site<V: ProgramVars>(
    prog: &'static SeqProgram<V>,
    template: &str,
    site: &str,
    ids: &[&str],
    setup: impl FnOnce(&Hsc1),
    pre: &[(&str, &str)],
) -> Rig {
    static PORTS: AtomicUsize = AtomicUsize::new(0);
    let port = format!("HSC{}", PORTS.fetch_add(1, Ordering::Relaxed));
    let hsc = Hsc1::start(ids);
    setup(&hsc);
    let mut driver = DrvAsynIPPort::new_configured(&port, &hsc.host_info(), false, false).unwrap();
    let slowed = Box::new(Slowed(hsc.clone()));
    driver.base_mut().interpose_octet.install(-1, slowed);
    let rt = PortManager::global()
        .register_port(claim_port_driver(&port).unwrap(), driver, &open_owner())
        .unwrap();

    let macros: HashMap<String, String> = [("P", "T:"), ("HSC", "hsc1:")]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect();
    let (db, _) = IocBuilder::new()
        .register_record_type("asyn", || Box::new(AsynRecord::default()))
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .db_string(
            &format!(
                "record(asyn, \"T:asyn\") {{\n  field(PORT, \"{port}\")\n  field(ADDR, \"0\")\n}}\n"
            ),
            &HashMap::new(),
        )
        .unwrap()
        .db_file(&format!("{DB}{template}"), &macros)
        .unwrap()
        .db_string(site, &HashMap::new())
        .unwrap()
        .build_served()
        .await
        .unwrap();
    db.ioc_init().await;
    let scan = ScanOwner::start(db.clone());
    for (pv, v) in pre {
        put(&db, pv, v).await;
    }
    if !hsc.is_off() {
        watch_errors(&db).await;
    }
    let task = run(prog, &db);
    Rig {
        db,
        hsc,
        task,
        _scan: scan,
        _port: rt,
    }
}

/// `dbpf pv v`: a CA client's put, which processes the record.
pub async fn put(db: &PvDatabase, pv: &str, v: &str) {
    let (rec, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    db.put_record_field_from_ca_no_notify(rec, field, EpicsValue::String(v.into()))
        .await
        .unwrap();
}

/// `T:hsc1:<pv>` as a number.
pub fn v(rig: &Rig, pv: &str) -> f64 {
    let pv = format!("T:hsc1:{pv}");
    rig.db.get_pv(&pv).unwrap().to_f64().unwrap()
}

/// `T:hsc1:<pv>` as a string.
pub fn s(rig: &Rig, pv: &str) -> String {
    match rig.db.get_pv(format!("T:hsc1:{pv}")).unwrap() {
        EpicsValue::String(s) => s.to_string(),
        v => format!("{v:?}"),
    }
}

pub async fn put_hsc(rig: &Rig, pv: &str, value: &str) {
    put(&rig.db, &format!("T:hsc1:{pv}"), value).await;
}

/// Poll `probe`: the program runs on its own threads, so every check is of a
/// value arriving. After a missed reply it may never arrive: the child ends,
/// to be run again.
pub async fn eventually(mut probe: impl FnMut() -> bool) -> bool {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !probe() {
        exit_if_reply_missed();
        if Instant::now() >= deadline {
            return false;
        }
        task::sleep(Duration::from_millis(1)).await;
    }
    true
}

/// Wait until the axis's targets are loaded from init's readbacks, the
/// `gap` (width, height) last. The axis's blades must not both be at the
/// origin.
pub async fn loaded(rig: &Rig, gap: &str) {
    let rb = format!("{gap}RB");
    let pair = || (v(rig, gap), v(rig, &rb));
    assert!(
        eventually(|| {
            let (g, rb) = pair();
            rb != 0.0 && g == rb
        })
        .await,
        "{gap}, {rb} {:?}",
        pair()
    );
}

/// Wait until every pv in `want` reads its value: the program puts what a
/// reply says at no fixed time after the command.
pub async fn settled(rig: &Rig, want: &[(&str, f64)]) {
    let got = || {
        want.iter()
            .map(|&(pv, _)| (pv, v(rig, pv)))
            .collect::<Vec<_>>()
    };
    assert!(eventually(|| got() == want).await, "{:?}", got());
}

/// Wait until errMsg reads `msg`.
pub async fn said(rig: &Rig, msg: &str) {
    assert!(
        eventually(|| s(rig, "errMsg") == msg).await,
        "errMsg {:?}",
        s(rig, "errMsg")
    );
}

/// Wait until `value` is among the posts, of a value the program may change
/// again before a poll can see it. Returns the record's time of it.
pub async fn posted(posts: &mut DbSubscription, value: f64) -> WallTime {
    let mut at = None;
    let seen = || {
        at = std::iter::from_fn(|| posts.try_recv_event().ok())
            .find(|post| post.value().as_value().and_then(|v| v.to_f64()) == Some(value))
            .map(|post| post.time());
        at.is_some()
    };
    assert!(eventually(seen).await, "no post of {value}");
    at.unwrap()
}

/// Do `order` and wait until these records show these values. None may show its
/// own before the record in front of it does.
pub async fn shown_in_turn(rig: &Rig, order: impl AsyncFnOnce(), shown: &[(&str, f64)]) {
    let mut posts = Vec::new();
    for (name, _) in shown {
        let name = format!("T:hsc1:{name}");
        posts.push(DbSubscription::subscribe(&rig.db, &name).await.unwrap());
    }
    order().await;
    let mut times = Vec::new();
    for (posts, (_, value)) in posts.iter_mut().zip(shown) {
        times.push(posted(posts, *value).await);
    }
    assert!(times.is_sorted(), "{shown:?} at {times:?}");
}

/// Wait for the post of `value` itself, for a test that acts at that moment: a
/// poll of [`eventually`] comes up to 1 ms late.
pub async fn posted_at(posts: &mut DbSubscription, value: f64) -> Instant {
    let deadline = deadline_from_now(FACT_BUDGET);
    let mut post = pin!(async { while posts.recv_f64().await != Some(value) {} });
    loop {
        let piece = task::timeout(Duration::from_millis(100), &mut post);
        if piece.await.is_ok() {
            return Instant::now();
        }
        exit_if_reply_missed();
        assert!(Instant::now() < deadline, "no post of {value}");
    }
}

/// Give what must not follow the time to show. What must follow is waited for
/// by [`eventually`], [`settled`] or [`said`]: a starved program can need
/// longer than this.
pub async fn quiet() {
    task::sleep(Duration::from_millis(1500)).await;
}

/// Each of the two ends once both have written more than a pipe holds.
#[test]
fn each_child_is_read_while_the_other_runs() {
    const BOTH_WROTE: &str = "HSC1_BOTH_WROTE";
    if is_child() {
        for _ in 0..4096 {
            epics_base_rs::stderr_println!("{:127}", "");
        }
        let port: u16 = std::env::var(BOTH_WROTE).unwrap().parse().unwrap();
        let mut both = TcpStream::connect(("127.0.0.1", port)).unwrap();
        both.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        assert_eq!(both.read(&mut [0]).unwrap(), 0);
        return;
    }
    let children = TcpListener::bind(("127.0.0.1", 0)).unwrap();
    let port = children.local_addr().unwrap().port().to_string();
    std::thread::spawn(move || [children.accept().unwrap(), children.accept().unwrap()]);
    all_passed(BOTH_WROTE, [port.clone(), port]);
}
