//! Puts through CA links to records of the IOC itself are applied in the
//! order staged, each with the synchronous part of its target's processing:
//! C's `dbCaTask` calls `ca_array_put` itself, and a local channel's
//! `dbChannel_put` returns from the target's `dbProcess` (`dbCa.c:1161-1163`,
//! `dbAccess.c:1245-1279`).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::SeqCst};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{CallbackPriority, sleep, spawn_background, timeout};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

/// An IOC of `records`; `seen` runs as a sub record with this SNAM processes,
/// given the record's name.
async fn ioc_of(
    records: &str,
    seen: impl Fn(&PvDatabase, &str) + Send + Sync + 'static,
) -> Arc<PvDatabase> {
    own_process::assert_alone("an IOC");
    let ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_context_subroutine(
            "seen",
            Box::new(move |_, context| {
                let db = context.db().expect("the database");
                seen(&db, &context.name().to_string());
                Ok(0)
            }),
        )
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

/// `P<n>` puts to `T<n>`, which are the records of `targets`.
fn pairs(targets: &[&str]) -> String {
    let pair = |(n, target): (usize, &&str)| {
        format!("record(ao, \"P{n}\") {{ field(OUT, \"T{n}.PROC CA\") }}\n{target}\n")
    };
    targets.iter().enumerate().map(pair).collect()
}

async fn process(db: &PvDatabase, names: impl IntoIterator<Item = impl AsRef<str>>) {
    for name in names {
        db.process_record(name.as_ref()).await.unwrap();
    }
}

async fn puts_done(db: &PvDatabase) {
    timeout(FACT_BUDGET, db.sync_external_link_puts())
        .await
        .expect("the puts staged are done");
}

fn number(db: &PvDatabase, name: &str) -> f64 {
    db.get_pv(name).unwrap().to_f64().unwrap()
}

/// On a runtime with several threads to put from; the hosted build's test
/// runtime has one.
fn on_the_runtime_of_an_ioc(test: impl Future<Output = ()>) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    #[cfg(tokio_backend)]
    epics_base_rs::runtime::task::ioc_runtime_builder()
        .build()
        .expect("the runtime")
        .block_on(test);
    #[cfg(not(tokio_backend))]
    epics_base_rs::runtime::task::test_block_on(test);
}

/// The first target is the slowest.
#[test]
fn each_target_processes_before_the_next_is_put() {
    on_the_runtime_of_an_ioc(async {
        let targets: Vec<_> = (0..40)
            .map(|n| format!("record(sub, \"T{n}\") {{ field(SNAM, \"seen\") }}"))
            .collect();
        let targets: Vec<_> = targets.iter().map(String::as_str).collect();
        let order = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(&pairs(&targets), {
            let order = order.clone();
            move |_, name| {
                if name == "T0" {
                    // not-a-wait: the time this target processes for
                    std::thread::sleep(Duration::from_millis(50));
                }
                order.lock().unwrap().push(name.to_string());
            }
        })
        .await;
        process(&db, (0..40).map(|n| format!("P{n}"))).await;
        puts_done(&db).await;
        let made: Vec<_> = (0..40).map(|n| format!("T{n}")).collect();
        assert_eq!(*order.lock().unwrap(), made);
    });
}

/// A target that waits for its device holds no turn while it does.
#[test]
fn an_asynchronous_target_holds_up_no_put() {
    on_the_runtime_of_an_ioc(async {
        let targets = [
            r#"record(calcout, "T0") { field(ODLY, "1") }"#,
            r#"record(sub, "T1") { field(SNAM, "seen") }"#,
        ];
        let waited = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(&pairs(&targets), {
            let waited = waited.clone();
            move |db, _| waited.lock().unwrap().push(number(db, "T0.PACT"))
        })
        .await;
        process(&db, ["P0", "P1"]).await;
        puts_done(&db).await;
        assert_eq!(*waited.lock().unwrap(), [1.0], "T0 waits as T1 is put");
    });
}

/// `N` puts to `T`, whose processing puts to `U` and processes `N` again.
#[test]
fn a_target_that_puts_through_links_waits_for_none_of_its_puts() {
    on_the_runtime_of_an_ioc(async {
        let records = r#"
record(calcout, "N") { field(CALC, "VAL<3?VAL+1:VAL") field(OOPT, "On Change") field(OUT, "T CA") }
record(ao, "T") { field(OUT, "U CA") field(FLNK, "N") }
record(ao, "U") { field(FLNK, "S") }
record(sub, "S") { field(SNAM, "seen") }
"#;
        let put = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(records, {
            let put = put.clone();
            move |db, _| put.lock().unwrap().push(number(db, "U"))
        })
        .await;
        process(&db, ["N"]).await;
        puts_done(&db).await;
        assert_eq!(number(&db, "T"), 3.0);
        assert_eq!(*put.lock().unwrap(), [1.0, 2.0, 3.0]);
    });
}

/// `C` waits for its put callback, whose target is 0.5 s busy. Meanwhile `C`
/// is itself the target of a put and of `W`'s put callback.
#[test]
fn a_target_that_waits_for_a_put_callback_of_the_line_holds_up_no_put() {
    on_the_runtime_of_an_ioc(async {
        let records = r#"
record(sseq, "C") { field(DO1, "1") field(LNK1, "T CA") field(WAIT1, "Wait") }
record(ao, "T") { field(FLNK, "D") }
record(calcout, "D") { field(ODLY, "0.5") }
record(ao, "P") { field(OUT, "C.PROC CA") }
record(sseq, "W") { field(DO1, "1") field(LNK1, "C.PROC CA") field(WAIT1, "Wait") }
record(ao, "Q") { field(OUT, "S.PROC CA") }
record(sub, "S") { field(SNAM, "seen") }
"#;
        let busy = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(records, {
            let busy = busy.clone();
            move |db, _| {
                let of = |name| number(db, name);
                busy.lock().unwrap().push([of("C.BUSY"), of("W.BUSY")]);
            }
        })
        .await;
        process(&db, ["C", "P", "W", "Q"]).await;
        puts_done(&db).await;
        assert_eq!(*busy.lock().unwrap(), [[1.0, 1.0]], "S is put meanwhile");
        let deadline = deadline_from_now(FACT_BUDGET);
        while number(&db, "C.BUSY") + number(&db, "W.BUSY") > 0.0 {
            assert!(Instant::now() < deadline, "C and W stay busy");
            sleep(Duration::from_millis(5)).await;
        }
    });
}

/// `T0` is deleted before its put; `T2`, and `P4` which puts to `T4`, as the
/// put waits for a target that already processes.
#[test]
fn a_put_whose_target_or_link_is_deleted_lets_the_next_go() {
    on_the_runtime_of_an_ioc(async {
        let targets: Vec<_> = (0..6)
            .map(|n| format!("record(sub, \"T{n}\") {{ field(SNAM, \"seen\") }}"))
            .collect();
        let targets: Vec<_> = targets.iter().map(String::as_str).collect();
        let seen = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(&pairs(&targets), {
            let seen = seen.clone();
            move |_, name| {
                seen.lock().unwrap().push(name.to_string());
                if ["T2", "T4"].contains(&name) {
                    // not-a-wait: the time these targets process for
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        })
        .await;
        let is_seen = async |name: &str| {
            let deadline = deadline_from_now(FACT_BUDGET);
            while !seen.lock().unwrap().iter().any(|seen| seen == name) {
                assert!(Instant::now() < deadline, "{name} does not process");
                sleep(Duration::from_millis(1)).await;
            }
        };
        assert!(db.remove_record("T0").await);
        process(&db, ["P0", "P1"]).await;
        is_seen("T1").await;
        for (busy, puts, deleted, next) in [
            ("T2", ["P2", "P3"], "T2", "T3"),
            ("T4", ["P4", "P5"], "P4", "T5"),
        ] {
            let own = db.clone();
            let processes = spawn_background(CallbackPriority::High, async move {
                process(&own, [busy]).await
            });
            is_seen(busy).await;
            process(&db, puts).await;
            // not-a-wait: pacing, so the first put waits for its target
            sleep(Duration::from_millis(20)).await;
            assert!(db.remove_record(deleted).await);
            is_seen(next).await;
            processes.await.unwrap();
        }
        puts_done(&db).await;
    });
}

/// `T0` panics as it processes for the first time.
#[test]
fn a_link_whose_target_panicked_puts_again() {
    on_the_runtime_of_an_ioc(async {
        let targets = [
            r#"record(sub, "T0") { field(SNAM, "seen") }"#,
            r#"record(sub, "T1") { field(SNAM, "seen") }"#,
        ];
        let seen = Arc::new(Mutex::new(Vec::new()));
        let db = ioc_of(&pairs(&targets), {
            let seen = seen.clone();
            move |_, name| {
                let first = {
                    let mut seen = seen.lock().unwrap();
                    seen.push(name.to_string());
                    seen.len() == 1
                };
                assert!(!first, "the panic this test asks for");
            }
        })
        .await;
        process(&db, ["P0", "P1"]).await;
        puts_done(&db).await;
        process(&db, ["P0"]).await;
        puts_done(&db).await;
        assert_eq!(*seen.lock().unwrap(), ["T0", "T1", "T0"]);
    });
}

/// `H` panics once as a change of `S` processes it.
#[test]
fn a_cp_holder_that_panics_stops_no_link() {
    on_the_runtime_of_an_ioc(async {
        let records = r#"
record(ao, "S") {}
record(sub, "H") { field(INPA, "S CP") field(SNAM, "seen") }
record(ao, "P") { field(OUT, "T.PROC CA") }
record(sub, "T") { field(SNAM, "seen") }
"#;
        let passes = Arc::new([0, 0].map(AtomicUsize::new));
        let panics = Arc::new(AtomicBool::new(false));
        let db = ioc_of(records, {
            let (passes, panics) = (passes.clone(), panics.clone());
            move |_, name| {
                passes[usize::from(name == "T")].fetch_add(1, SeqCst);
                assert!(!panics.swap(false, SeqCst), "the panic this test asks for");
            }
        })
        .await;
        let passes_of = |name: &str| passes[usize::from(name == "T")].load(SeqCst);
        let passes_again = async |name: &str, before: usize| {
            let deadline = deadline_from_now(FACT_BUDGET);
            while passes_of(name) == before {
                assert!(Instant::now() < deadline, "{name} is not processed");
                sleep(Duration::from_millis(5)).await;
            }
        };
        for (value, panicking) in [(1.0, false), (2.0, true), (3.0, false)] {
            let before = passes_of("H");
            panics.store(panicking, SeqCst);
            db.put_pv("S", EpicsValue::Double(value)).await.unwrap();
            process(&db, ["S"]).await;
            passes_again("H", before).await;
            let before = passes_of("T");
            process(&db, ["P"]).await;
            passes_again("T", before).await;
        }
    });
}
