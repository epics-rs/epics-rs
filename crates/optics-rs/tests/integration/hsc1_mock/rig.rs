#![allow(dead_code)]

//! An HSC-1 program started on its shipped template, as the C oracle IOC
//! starts it: a `drvAsynIPPort` (`noProcessEos` 0) to the [`Hsc1`] mock, an
//! asyn record `T:asyn` on it, the template with `P=T:,HSC=hsc1:`, then
//! `seq <prog> "name=hsc1,P=T:,HSC=hsc1:,S=T:asyn"`.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::drivers::ip_port::DrvAsynIPPort;
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::registry::open_owner;
use asyn_rs::runtime::PortRuntimeHandle;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_seq_rs::{ProgramVars, SeqProgram, SeqThreadId, seq, seq_current_state, seq_stop};
use fact_budget::FACT_BUDGET;

use super::hsc1_mock::Hsc1;

const DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/");

/// The exit status of a child whose run [`rerun`] repeats.
const MISSED_REPLY: i32 = 75;

/// [`own_process::rerun_with_env`] for a test on a [`Rig`]. Both programs
/// give a reply 0.6 s or less, as in C, which a starved machine overruns; a
/// child that fails after its program said it missed one is run again.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun() -> bool {
    if own_process::is_child() {
        return false;
    }
    let start = Instant::now();
    loop {
        let out = own_process::Child::of_this_test().output();
        if out.status.code() == Some(MISSED_REPLY) && start.elapsed() < FACT_BUDGET {
            continue;
        }
        assert!(
            out.status.success(),
            "the child: {}\n{}{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        return true;
    }
}

pub struct Rig {
    pub db: Arc<PvDatabase>,
    pub hsc: Hsc1,
    task: SeqThreadId,
    /// The posts of `error` while the mock answers every command.
    errors: Option<DbSubscription>,
    _scan: ScanOwner,
    _port: PortRuntimeHandle,
}

impl Rig {
    /// Stop answering: a missed reply is the test's own from here on.
    pub fn silence(&mut self) {
        self.exit_if_reply_missed();
        self.errors = None;
        self.hsc.set_silent(true);
    }

    /// Undo [`Self::silence`].
    pub async fn answer(&mut self) {
        self.errors = Some(errors(&self.db).await);
        self.hsc.set_silent(false);
    }

    /// The program's state.
    pub fn state(&self) -> Option<&'static str> {
        seq_current_state(self.task)
    }

    fn exit_if_reply_missed(&mut self) {
        while let Some(Ok(post)) = self.errors.as_mut().map(|e| e.try_recv_event()) {
            if post.value().as_value().and_then(|v| v.to_f64()) == Some(18.0) {
                std::process::exit(MISSED_REPLY);
            }
        }
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        seq_stop(self.task);
        if std::thread::panicking() {
            self.exit_if_reply_missed();
        }
    }
}

async fn errors(db: &PvDatabase) -> DbSubscription {
    DbSubscription::subscribe(db, "T:hsc1:error").await.unwrap()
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
    let driver = DrvAsynIPPort::new_configured(&port, &hsc.host_info(), false, false).unwrap();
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
    let errors = errors(&db).await;
    let task = seq(prog, "name=hsc1,P=T:,HSC=hsc1:,S=T:asyn", 0, &db).expect("program starts");
    Rig {
        db,
        hsc,
        task,
        errors: Some(errors),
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
/// value arriving.
pub async fn eventually(mut probe: impl FnMut() -> bool) -> bool {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !probe() {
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
/// again before a poll can see it.
pub async fn posted(posts: &mut DbSubscription, value: f64) {
    let mut seen = || {
        std::iter::from_fn(|| posts.try_recv_event().ok())
            .any(|post| post.value().as_value().and_then(|v| v.to_f64()) == Some(value))
    };
    assert!(eventually(&mut seen).await, "no post of {value}");
}

/// Give what must not follow the time to show. What must follow is waited for
/// by [`eventually`], [`settled`] or [`said`]: a starved program can need
/// longer than this.
pub async fn quiet() {
    task::sleep(Duration::from_millis(1500)).await;
}
