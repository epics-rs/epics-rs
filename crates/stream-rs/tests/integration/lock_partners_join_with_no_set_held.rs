//! A stream record's `%(record.FIELD)` targets join its lock set by a
//! relink that takes their sets, so it runs with no set held: re-initialising
//! the record while another thread takes the target's set and then the
//! record's, in id order as `dbScanLockMany` does, does not deadlock. The
//! re-initialisations are a `streamReload` (against `lock_records` and
//! against a CA link put) and the first init of a record created after
//! `iocInit`.

#![allow(clippy::disallowed_macros, reason = "tests may keep eprintln!")]

use crate::redirect;

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc;

use epics_base_rs::runtime::task::test_block_on;
use epics_base_rs::server::database::{PvDatabase, RecordLoad};
use epics_base_rs::server::db_loader::{apply_fields, create_record, parse_db};
use epics_base_rs::types::EpicsValue;
use redirect::{db_path, ioc};

/// A deadlocked relink keeps the record's set, and the test's next read of
/// it waits for it: abort the run instead of hanging it, past the fact
/// budget so a slow run still fails with its own message, and short of
/// nextest's kill at twice it.
struct Watchdog(mpsc::Sender<()>);

impl Watchdog {
    fn arm(what: &'static str) -> Self {
        let (ended, end) = mpsc::channel();
        let bound = fact_budget::FACT_BUDGET * 3 / 2;
        std::thread::spawn(move || {
            if end.recv_timeout(bound) == Err(mpsc::RecvTimeoutError::Timeout) {
                eprintln!("{what}: still running after {bound:?}, deadlocked");
                std::process::abort();
            }
        });
        Self(ended)
    }
}

impl Drop for Watchdog {
    fn drop(&mut self) {
        let _ = self.0.send(());
    }
}

/// Protocol `p` reads `inputs`; `q` only writes.
fn protocol(file: &Path, inputs: &str) {
    let text =
        format!("Terminator = LF;\np {{ out \"Z1\"; in \"{inputs}\"; }}\nq {{ out \"Z0\"; }}\n");
    std::fs::write(file, text).unwrap();
}

fn id(db: &PvDatabase, record: &str) -> u64 {
    db.lock_set_of(record).unwrap().id
}

fn reload(record: &str) {
    let mut out = Vec::new();
    assert_eq!(stream_rs::epics::stream_reload(Some(record), &mut out), 0);
    assert_eq!(
        String::from_utf8(out).unwrap(),
        format!("{record}: Protocol reloaded\n")
    );
}

/// A thread taking turns against the test's loop until stopped, returned
/// once its first turn has begun: the stop then comes after that turn
/// under any schedule, so the thread takes at least one.
struct Contender {
    stop: Arc<AtomicBool>,
    thread: std::thread::JoinHandle<()>,
}

/// What a [`Contender`]'s thread asks before each turn.
struct Turns {
    stop: Arc<AtomicBool>,
    begun: Option<std::sync::mpsc::Sender<()>>,
}

impl Turns {
    /// Whether to take another turn; the first tells the test it began.
    fn next(&mut self) -> bool {
        if self.stop.load(Ordering::Acquire) {
            return false;
        }
        if let Some(begun) = self.begun.take() {
            begun.send(()).unwrap();
        }
        true
    }
}

impl Contender {
    fn spawn(turns: impl FnOnce(&mut Turns) + Send + 'static) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let (begun, first) = std::sync::mpsc::channel();
        let thread = std::thread::spawn({
            let stop = stop.clone();
            move || {
                turns(&mut Turns {
                    stop,
                    begun: Some(begun),
                })
            }
        });
        first
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the contending thread never began a turn");
        Self { stop, thread }
    }

    /// Stop it once the turn it is in ends.
    fn stop(self) {
        self.stop.store(true, Ordering::Release);
        self.thread.join().unwrap()
    }
}

/// Takes `[first, second]` in id order, over and over, until stopped.
fn lock_many(
    db: Arc<PvDatabase>,
    first: &'static str,
    second: impl Fn() -> String + Send + 'static,
) -> Contender {
    Contender::spawn(move |turns| {
        while turns.next() {
            drop(db.lock_records([first.to_string(), second()]));
        }
    })
}

#[test]
fn a_reload_against_lock_records_of_a_lower_target() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "%d");
    let _watchdog = Watchdog::arm("reload against lock_records");
    test_block_on(async {
        let db = ioc(&format!(
            r#"
record(ai, "t0") {{ field(DTYP, "stream") field(INP, "@{0} q R") }}
record(ai, "sx") {{ field(DTYP, "stream") field(INP, "@{0} p R") }}
"#,
            db_path(&file)
        ))
        .await;
        assert!(id(&db, "t0") < id(&db, "sx"));
        let locker = lock_many(db.clone(), "t0", || "sx".to_string());
        for round in 0..200 {
            protocol(&file, if round % 2 == 0 { "%(t0.VAL)d" } else { "%d" });
            reload("sx");
        }
        locker.stop();
    });
}

/// `t0.FLNK = sx` takes both sets up front, as `dbPutFieldLink` does.
#[test]
fn a_reload_against_a_link_put_naming_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "%d");
    let _watchdog = Watchdog::arm("reload against a link put");
    test_block_on(async {
        let db = ioc(&format!(
            r#"
record(ai, "t0") {{ field(DTYP, "stream") field(INP, "@{0} q R") }}
record(ai, "sx") {{ field(DTYP, "stream") field(INP, "@{0} p R") }}
"#,
            db_path(&file)
        ))
        .await;
        assert!(id(&db, "t0") < id(&db, "sx"));
        let putter = Contender::spawn({
            let db = db.clone();
            move |turns| {
                let put = |text: &str| {
                    let db = db.clone();
                    let text = text.to_string();
                    async move {
                        db.put_record_field_from_ca_no_notify(
                            "t0",
                            "FLNK",
                            EpicsValue::String(text.into()),
                        )
                        .await
                        .unwrap();
                    }
                };
                test_block_on(async {
                    while turns.next() {
                        put("sx").await;
                        put("").await;
                    }
                });
            }
        });
        for round in 0..400 {
            protocol(&file, if round % 2 == 0 { "%(t0.VAL)d" } else { "%d" });
            reload("sx");
        }
        putter.stop();
    });
}

/// A record created after `iocInit` runs its first init then, its set
/// minted after every set `iocInit` built.
#[test]
fn a_record_created_after_ioc_init_against_lock_records() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const CREATES: usize = 200;
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    protocol(&file, "%(t0.VAL)d");
    let _watchdog = Watchdog::arm("create against lock_records");
    test_block_on(async {
        let db = ioc(&format!(
            "record(ai, \"t0\") {{ field(DTYP, \"stream\") field(INP, \"@{} q R\") }}\n",
            db_path(&file)
        ))
        .await;
        let creating = Arc::new(AtomicUsize::new(0));
        let locker = {
            let creating = creating.clone();
            lock_many(db.clone(), "t0", move || {
                format!("sx{}", creating.load(Ordering::Acquire))
            })
        };
        for n in 0..CREATES {
            creating.store(n, Ordering::Release);
            let text = format!(
                "record(ai, \"sx{n}\") {{ field(DTYP, \"stream\") field(INP, \"@{} p R\") }}",
                db_path(&file)
            );
            for def in parse_db(&text, &HashMap::new()).unwrap() {
                let mut record = create_record(&def.record_type).unwrap();
                let mut common = Vec::new();
                apply_fields(&mut record, &def.fields, &mut common).unwrap();
                db.add_loaded_record(&def.name, record, RecordLoad::from_common_fields(common))
                    .await
                    .unwrap();
            }
        }
        locker.stop();
        for n in 0..CREATES {
            assert_eq!(id(&db, &format!("sx{n}")), id(&db, "t0"), "sx{n}");
        }
    });
}
