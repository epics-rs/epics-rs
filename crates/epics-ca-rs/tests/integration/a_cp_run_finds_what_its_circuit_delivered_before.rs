//! What a circuit delivers before a CP link's event is in the other links'
//! caches when that event's record runs: libca calls dbCa's
//! `connectionCallback`, `accessRightsCallback` and `eventCallback` on the
//! circuit's thread in the order it reads, each stores into its `caLink`,
//! and only `dbCaTask` processes the record (`dbCa.c:817`, `:958-962`,
//! `:1014`). The server here writes both in one segment.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::calink::install_calink_resolver;
use fact_budget::FACT_BUDGET;

use raw_ca::scripted::Server;

/// The calc's inputs; the last is its CP one.
const INPUTS: &str = "ABCDEFGHIJKL";
const CP: &str = "L";
const ROUNDS: u32 = 50;

/// The CP value sent behind a channel's reconnect.
const RECONNECTED: f64 = 1003.0;
const INVALID: f64 = 3.0;

/// Behind each reconnect it sends the CP event [`RECONNECTED`], in one
/// segment. The client gives up no circuit that is stalled.
fn server() -> Option<Arc<Server>> {
    Server::start_with(&[("EPICS_CA_CONN_TMO", "600")], Some((CP, RECONNECTED)))
}

/// Runs `body` on an IOC's runtime: on the one thread of `epics_test` the
/// links' work runs in the order it was queued, whoever queued it.
fn on_ioc_threads(body: impl Future<Output = ()>) {
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(body);
}

/// An IOC of `records` with CA links, past iocInit. The subroutine `log`
/// calls `ran` with its record's inputs A to L and U.
async fn ioc(records: &str, ran: impl Fn(Run) + Send + Sync + 'static) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_context_subroutine(
            "log",
            Box::new(move |rec, _| {
                let field = |f: &str| rec.get_field(f).and_then(|v| v.to_f64()).expect("a number");
                ran(Run {
                    inputs: INPUTS.chars().map(|i| field(&i.to_string())).collect(),
                    severity: field("U"),
                });
                Ok(0)
            }),
        )
        .db_string(records, &HashMap::new())
        .expect("records")
        .build()
        .await
        .expect("an IOC");
    install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    db
}

/// One processing of the calc: the inputs it holds after its link reads and
/// the severity they left.
#[derive(Debug)]
struct Run {
    inputs: Vec<f64>,
    severity: f64,
}

/// The calc `CALC`, plain on every input but its CP one, and the log its FLNK
/// runs.
fn holder() -> String {
    let links: String = INPUTS
        .chars()
        .map(|i| {
            let mode = if CP.contains(i) { "CP" } else { "CA" };
            format!("field(INP{i}, \"{i} {mode}\") ")
        })
        .collect();
    let logged: String = INPUTS
        .chars()
        .map(|i| format!("field(INP{i}, \"CALC.{i}\") "))
        .collect();
    format!(
        "record(calc, \"CALC\") {{ {links} field(CALC, \"A\") field(FLNK, \"LOG\") }}\n\
         record(aSub, \"LOG\") {{ {logged} field(INPU, \"CALC.SEVR\") field(SNAM, \"log\") }}\n"
    )
}

#[test]
fn a_cp_run_finds_what_its_circuit_delivered_before() {
    on_ioc_threads(async {
        let Some(server) = server() else {
            return;
        };
        let (tx, mut runs) = mpsc::unbounded_channel();
        let _db = ioc(&holder(), move |run| {
            let _ = tx.send(run);
        })
        .await;
        // Waits for a run of the CP event `value` that is as `expected`. One
        // still owed to an earlier event may read its links while this
        // event's segment comes in; the run of this event follows it.
        let mut run_of = async |value: f64, expected: &dyn Fn(&Run) -> bool| {
            let mut last = None;
            let seen = timeout(FACT_BUDGET, async {
                loop {
                    let run = runs.recv().await.expect("the log");
                    if run.inputs.last() == Some(&value) {
                        if expected(&run) {
                            return;
                        }
                        last = Some(run);
                    }
                }
            });
            if seen.await.is_err() {
                panic!("the last run of the CP event {value}: {last:?}");
            }
        };

        for round in 1..=ROUNDS {
            let value = f64::from(round);
            {
                let circuit = server.monitored(INPUTS).await;
                circuit.segment(INPUTS.chars().map(|i| circuit.event(&i.to_string(), value)));
            }
            let whole = |run: &Run| run.severity == 0.0 && run.inputs == [value; INPUTS.len()];
            run_of(value, &whole).await;
        }

        for (what, value, severity) in [
            ("no rights", 1000.0, INVALID),
            ("rights again", 1001.0, 0.0),
            ("a disconnect", 1002.0, INVALID),
        ] {
            // Until its run is seen: the event behind B's reconnect would
            // take the place of the disconnect's.
            let _reconnect = server.stall('B');
            {
                let circuit = server.monitored(INPUTS).await;
                let change = match what {
                    "no rights" => circuit.rights("A", 0),
                    "rights again" => circuit.rights("A", 3),
                    _ => circuit.disconnect("B"),
                };
                circuit.segment([change, circuit.event(CP, value)]);
            }
            run_of(value, &|run| run.severity == severity).await;
        }

        // A connect empties the link (`usedelements = 0`, `dbCa.c:907`): the
        // read fails until the connection's first event.
        run_of(RECONNECTED, &|run| run.severity == INVALID).await;
        let value = RECONNECTED + 1.0;
        {
            let circuit = server.monitored(INPUTS).await;
            circuit.segment([circuit.event("B", value), circuit.event(CP, value)]);
        }
        run_of(value, &|run| run.inputs[1] == value && run.severity == 0.0).await;
    });
}

/// A record stuck on dbCaLink holds neither the circuit nor the caches of
/// the other links.
#[test]
fn a_stuck_cp_run_leaves_the_circuits_links_current() {
    on_ioc_threads(async {
        let Some(server) = server() else {
            return;
        };
        let (running, mut started) = mpsc::unbounded_channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let released = Mutex::new(released);
        let db = ioc(
            "record(aSub, \"STUCK\") { field(INPA, \"A CP\") field(SNAM, \"log\") }\n\
         record(ai, \"READER\") { field(INP, \"B CA\") }\n",
            move |_| {
                let _ = running.send(());
                let _ = released.lock().unwrap().recv();
            },
        )
        .await;
        timeout(FACT_BUDGET, started.recv())
            .await
            .expect("STUCK never ran");

        for value in 1..=ROUNDS {
            let value = f64::from(value);
            {
                let circuit = server.monitored("AB").await;
                circuit.segment([circuit.event("A", value), circuit.event("B", value)]);
            }
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            loop {
                // Fails until its link has a value.
                let _ = db.process_record("READER").await;
                let read = db.get_pv("READER").expect("READER").to_f64();
                if read == Some(value) {
                    break;
                }
                assert!(
                    std::time::Instant::now() < deadline,
                    "READER holds {read:?}, not {value}"
                );
                epics_base_rs::runtime::task::yield_now().await;
            }
        }
        assert!(started.try_recv().is_err(), "STUCK ran again while stuck");
        drop(release);
    });
}
