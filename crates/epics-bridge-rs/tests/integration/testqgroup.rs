//! Group-PV (NTTable / multi-record) parity tests, mirroring pvxs
//! `test/testqgroup.cpp::testTable`.
//!
//! Loads a JSON group config containing two member records, exercises
//! [`GroupChannel`] get/put, and verifies the atomic semantics that
//! pvxs's qsrv promises.
//!
//! `qsrv-core` and not `qsrv`: this file reaches only `epics_bridge_rs::qsrv`,
//! which is what `qsrv-core` selects, and never the `PvaClient` that `qsrv`
//! additionally restores. Naming the wider feature would gate the file out of
//! the target's own selection for no reason.
#![cfg(feature = "qsrv-core")]

// RTEMS-EXEC-MODEL-ALLOW(44): checked - these run and pass in the exec-backend
// suite.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::longin::LonginRecord;
use epics_base_rs::types::EpicsValue;

use epics_bridge_rs::qsrv::{
    BridgeProvider, Channel, ProcessMode, PutOptions, group::GroupChannel,
};
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};

// members need `+putorder` to be writable. pvxs's
// `MappingInfo::putOrder` default is `i64::MIN` → silently
// not-putable (fieldconfig.h:37 / groupsource.cpp:555). The
// PUT tests below explicitly opt members in.
const GROUP_JSON: &str = r#"{
    "TEST:grp": {
        "+id": "epics:nt/NTGroup:1.0",
        "+atomic": true,
        "level": { "+channel": "TEST:level.VAL", "+type": "plain", "+putorder": 0 },
        "count": { "+channel": "TEST:count.VAL", "+type": "plain", "+putorder": 1 }
    }
}"#;

const GROUP_JSON_NONATOMIC: &str = r#"{
    "TEST:grp_na": {
        "+atomic": false,
        "level": { "+channel": "TEST:level_na.VAL", "+type": "plain", "+putorder": 0 },
        "count": { "+channel": "TEST:count_na.VAL", "+type": "plain", "+putorder": 1 }
    }
}"#;

// members WITHOUT `+putorder` are not putable, so a PUT that
// supplies their fields writes nothing. pvxs returns "No fields changed".
const GROUP_JSON_READONLY: &str = r#"{
    "TEST:grp_ro": {
        "+atomic": false,
        "level": { "+channel": "TEST:level.VAL", "+type": "plain" },
        "count": { "+channel": "TEST:count.VAL", "+type": "plain" }
    }
}"#;

// explicit cross-named `+trigger` graph — `level`
// triggers only `count`, `count` triggers only `level`. Neither is a
// self-trigger and neither is `"*"`, so the group is NOT pure
// self-trigger and a member event must mark only its named target.
const GROUP_JSON_NAMED_TRIGGER: &str = r#"{
    "TEST:grp_trig": {
        "+atomic": false,
        "level": { "+channel": "TEST:level.VAL", "+type": "plain", "+putorder": 0, "+trigger": "count" },
        "count": { "+channel": "TEST:count.VAL", "+type": "plain", "+putorder": 1, "+trigger": "level" }
    }
}"#;

// An *all-const* (channel-less) group: every member is `+type:const`, so
// no member has a backing DB channel and `GroupMonitor::start()` spawns
// zero member tasks. pvxs `groupsource.cpp:241-298` posts the single
// initial value and then leaves the subscription OPEN until the client
// cancels ("maybe post initial here in pathological case with no +channel
// (eg. all const)").
const GROUP_JSON_ALLCONST: &str = r#"{
    "TEST:allconst": {
        "+id": "epics:nt/NTScalar:1.0",
        "value": { "+type": "const", "+const": 42 },
        "label": { "+type": "const", "+const": "static" }
    }
}"#;

fn empty_request() -> PvStructure {
    PvStructure::new("epics:nt/NTRequest:1.0")
}

/// MONITOR START as the PVA server issues it, pvxs `onStartSubscription`:
/// start, enable every member subscription, and take the post their seeds
/// make, so what follows is deltas.
async fn start_seeded(mon: &mut epics_bridge_rs::qsrv::group::GroupMonitor, db: &PvDatabase) {
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    mon.start().await.expect("start");
    for h in mon.activation_handles() {
        h.enable(db).await;
    }
    tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("the seeds post")
        .expect("the seed post");
}

/// A group monitor's first update: START (`onStartSubscription`) and the
/// post its member seeds make; there is no read seed beside it.
async fn first_update(
    mut seed: epics_pva_rs::server_native::source::SubscriptionSeed<
        epics_pva_rs::server_native::MonitorUpdate,
    >,
) -> epics_pva_rs::server_native::MonitorUpdate {
    assert!(
        seed.initial.is_none(),
        "a group with members has no read seed"
    );
    seed.on_start
        .as_ref()
        .expect("a group monitor has a START gate")
        .set_active(true)
        .await;
    tokio::time::timeout(fact_budget::FACT_BUDGET, seed.updates.recv())
        .await
        .expect("the seeds post")
        .expect("the seed post")
}

async fn make_db() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_record("TEST:level", Box::new(AiRecord::new(1.5)))
        .await
        .unwrap();
    db.add_record("TEST:count", Box::new(LonginRecord::new(7)))
        .await
        .unwrap();
    db
}

async fn make_db_na() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_record("TEST:level_na", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();
    db.add_record("TEST:count_na", Box::new(LonginRecord::new(0)))
        .await
        .unwrap();
    db
}

fn extract_double(s: &PvStructure, field: &str) -> Option<f64> {
    let f = s.fields.iter().find(|(n, _)| n == field).map(|(_, v)| v)?;
    if let PvField::Scalar(ScalarValue::Double(v)) = f {
        Some(*v)
    } else {
        None
    }
}

fn extract_long(s: &PvStructure, field: &str) -> Option<i64> {
    let f = s.fields.iter().find(|(n, _)| n == field).map(|(_, v)| v)?;
    match f {
        PvField::Scalar(ScalarValue::Long(v)) => Some(*v),
        PvField::Scalar(ScalarValue::Int(v)) => Some(*v as i64),
        _ => None,
    }
}

/// pvxs `testTable` parity for atomic groups: GET returns a struct
/// with both members populated from their backing records.
#[tokio::test]
async fn group_get_returns_all_members() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    let ch = GroupChannel::new(db, def);
    let result = ch.get(&empty_request()).await.expect("get");

    assert_eq!(extract_double(&result, "level"), Some(1.5));
    assert_eq!(extract_long(&result, "count"), Some(7));
}

/// pvxs `testTable` PUT path: an atomic put updates both members,
/// and a subsequent GET reads back the new values.
#[tokio::test]
async fn group_atomic_put_updates_all_members() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    let ch = GroupChannel::new(db, def);

    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(42.0))));
    put.fields
        .push(("count".into(), PvField::Scalar(ScalarValue::Long(13))));
    ch.put(&put).await.expect("put");

    let result = ch.get(&empty_request()).await.expect("get-after-put");
    assert_eq!(extract_double(&result, "level"), Some(42.0));
    assert_eq!(extract_long(&result, "count"), Some(13));
}

/// pvxs `testTable` non-atomic path: same end state but the put
/// loop is sequential rather than locker-guarded.
#[tokio::test]
async fn group_nonatomic_put_updates_all_members() {
    let db = make_db_na().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_NONATOMIC)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:grp_na")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    let mut put = PvStructure::new("structure");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(2.5))));
    put.fields
        .push(("count".into(), PvField::Scalar(ScalarValue::Long(99))));
    ch.put(&put).await.expect("put");

    let result = ch.get(&empty_request()).await.expect("get");
    assert!(matches!(
        extract_double(&result, "level"),
        Some(v) if (v - 2.5).abs() < 1e-9
    ));
    assert_eq!(extract_long(&result, "count"), Some(99));
}

/// a PUT that supplies a member field which is not putable
/// (no `+putorder`) writes nothing and must return a "No fields changed"
/// error, matching pvxs `groupsource.cpp:656-659`. An empty PUT (no
/// member field supplied) stays a silent no-op.
#[tokio::test]
async fn br_r60_put_with_no_writable_field_errors() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_READONLY)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:grp_ro")
        .cloned()
        .expect("grp_ro registered");
    let ch = GroupChannel::new(db, def);

    // Client supplies `level`, but no member is putable → nothing writes.
    let mut put = PvStructure::new("structure");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(42.0))));
    let err = ch
        .put(&put)
        .await
        .expect_err("PUT writing nothing must error");
    assert!(
        format!("{err}").contains("No fields changed"),
        "expected 'No fields changed', got: {err}"
    );

    // Empty PUT (no member field supplied) → silent no-op.
    let empty = PvStructure::new("structure");
    ch.put(&empty).await.expect("empty PUT is a silent no-op");
}

/// C-parity for the group PUT preparation pass: pvxs runs
/// `IOCSource::doPreProcessing` over every channeled member
/// (`groupsource.cpp:597-609`) BEFORE any marked/putable filtering and
/// in every process mode, throwing `S_db_putDisabled` when a member's
/// backing record is DISP-disabled. A DISP=1 member therefore rejects
/// the whole group PUT even when the client did not mark it — the prep
/// pass iterates `group.fields`, not just the changed ones.
///
/// Regression: the `Force`/`Inhibit` group routes call `put_pv`, which
/// (as the internal `dbPut` analogue) does not itself gate DISP, so a
/// forced group PUT to a DISP=1 member wrote through the interlock.
#[tokio::test]
async fn group_put_rejected_when_unmarked_member_is_disp_disabled() {
    for mode in [
        ProcessMode::Passive,
        ProcessMode::Force,
        ProcessMode::Inhibit,
    ] {
        let db = make_db().await;
        let provider = Arc::new(BridgeProvider::new(db.clone()));
        provider.load_group_config(GROUP_JSON).expect("load");
        let def = provider
            .groups()
            .get("TEST:grp")
            .cloned()
            .expect("grp registered");

        // DISP=1 on the `count` member's backing record. The PUT below
        // marks only `level`, leaving `count` unmarked — the prep pass
        // must still reject the whole operation.
        db.put_pv("TEST:count.DISP", EpicsValue::Char(1))
            .await
            .expect("set DISP");

        let ch = GroupChannel::new(db.clone(), def);

        let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
        put.fields
            .push(("level".into(), PvField::Scalar(ScalarValue::Double(42.0))));
        let opts = PutOptions {
            process: mode,
            block: false,
        };
        let err = ch
            .put_with_options(&put, opts, None, &Default::default())
            .await
            .expect_err("DISP=1 member must reject the whole group PUT");
        let msg = format!("{err}").to_ascii_lowercase();
        assert!(
            msg.contains("disp") || msg.contains("disabled"),
            "{mode:?}: expected a DISP rejection, got: {err}"
        );

        // The whole PUT is rejected in the prep pass, before any member
        // write — the marked `level` member must be untouched.
        let result = ch.get(&empty_request()).await.expect("get");
        assert_eq!(
            extract_double(&result, "level"),
            Some(1.5),
            "{mode:?}: level must be untouched after a rejected PUT"
        );
    }
}

/// a `DBE_LOG`-only post against a backing record (archive
/// deadband fires without a value change) reaches the group monitor,
/// matching pvxs `groupsource.cpp:432-434` which subscribes group value
/// events with `DBE_VALUE | DBE_ALARM | DBE_ARCHIVE`.
///
/// Regression: the prior Rust mask was `VALUE|ALARM` only, so log
/// posts dropped silently on group monitors and archiver-like
/// clients tracking a group PV missed samples.
///
/// What the delivered event carries is decided downstream, and the two
/// outcomes are the boundaries pinned here. pvxs refreshes a *triggered*
/// target with `Value | Alarm` unconditionally, but the *self*-triggered
/// field with `pDbFieldLog->mask & UpdateType::Everything`
/// (`groupsource.cpp:328-338`) — and `Everything` excludes DBE_ARCHIVE, so
/// a LOG-only post assigns nothing on itself. `subscriptionPost` then sees
/// an unmarked value and returns without posting (`if(empty && !first)`,
/// `groupsource.cpp:266-275`).
#[tokio::test]
async fn group_monitor_subscribes_archive_log_events() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    use std::time::Duration;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    provider
        .load_group_config(GROUP_JSON_NAMED_TRIGGER)
        .expect("load trigger group");

    // `level` triggers `count`: the LOG post carries no self leaves, but the
    // triggered target refreshes with Value|Alarm, so the group posts with
    // `count` marked. If the bridge had subscribed only with VALUE|ALARM the
    // event would never arrive and this poll would time out.
    let def = provider
        .groups()
        .get("TEST:grp_trig")
        .cloned()
        .expect("grp_trig registered");
    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;
    {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::LOG);
    }
    let snap = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("LOG event must reach the group monitor")
        .expect("snapshot delivered");
    assert_eq!(
        snap.marked,
        Some(vec!["count".to_string()]),
        "a DBE_ARCHIVE post refreshes the triggered target with Value|Alarm; \
         the self field contributes nothing"
    );
    assert!(
        !snap.value.fields.is_empty(),
        "the posted value is the full group structure, got {snap:?}"
    );
    mon.stop().await;

    // Self-trigger boundary: the same LOG-only post on the DEFAULT group
    // (`level` triggers only itself) assigns nothing at all, so pvxs posts
    // nothing — poll must stay parked.
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");
    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;
    {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::LOG);
    }
    // absence-window: an ARCHIVE-only self-trigger event posts nothing.
    let quiet = tokio::time::timeout(Duration::from_millis(200), mon.poll()).await;
    assert!(
        quiet.is_err(),
        "an ARCHIVE-only self-trigger event marks nothing — pvxs's \
         subscriptionPost returns on `empty && !first`"
    );
    mon.stop().await;
}

/// An all-const (channel-less) group monitor must treat "no member event
/// sources" as *quiet but open*, not as a closed stream. pvxs keeps such a
/// subscription open after the initial post (`groupsource.cpp:241-298`),
/// whereas the pre-fix Rust `GroupMonitor::poll()` returned `None` the
/// instant its member-event channel closed — and the native PVA server
/// turns that `None` into a premature MONITOR FINISH (`subcmd 0x10`).
///
/// After the keepalive-sender fix, `poll()` parks indefinitely (no member
/// ever posts), so a bounded `poll()` must TIME OUT rather than resolve to
/// `None`.
///
/// FAIL-proof: removing `self.event_tx = Some(tx)` in `GroupMonitor::start`
/// makes the fan-in channel close as soon as `start()` returns, so `poll()`
/// resolves to `None` immediately and `timeout(...)` is `Ok(None)` — the
/// `is_err()` assertion fails.
#[tokio::test]
async fn allconst_group_monitor_poll_parks_instead_of_finishing() {
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    use std::time::Duration;

    // No DB records needed — every member is `+const`.
    let db = Arc::new(PvDatabase::new());
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_ALLCONST)
        .expect("all-const group must load");
    let def = provider
        .groups()
        .get("TEST:allconst")
        .cloned()
        .expect("all-const group registered");

    let mut mon = GroupMonitor::new(db.clone(), def);
    mon.start().await.expect("start");

    // poll() must PARK (the wire layer already sent the one initial frame);
    // there is no member event source, so it must NOT resolve to None.
    // absence-window: poll() parks rather than resolving.
    let polled = tokio::time::timeout(Duration::from_millis(500), mon.poll()).await;
    assert!(
        polled.is_err(),
        "all-const group poll() must park (quiet but open), not resolve to {polled:?} — \
         a resolved None becomes a premature MONITOR FINISH"
    );

    mon.stop().await;
}

/// End-to-end through the native-PVA `ChannelSource` adapter: an all-const
/// group's MONITOR stream must stay OPEN and quiet after the initial frame
/// (no FINISH), and must tear down promptly when the client cancels (the
/// downstream receiver is dropped).
///
/// Pre-fix, `subscribe` opened the group monitor, `poll()` returned `None`
/// at once, and the forward task dropped its sender — closing the receiver
/// (the wire-level FINISH). After the keepalive fix the stream stays open;
/// after the forward-task `tokio::select!` on `tx.closed()` it still tears
/// down on cancel instead of leaking the parked monitor (and its
/// `Arc<PvDatabase>` clones) forever.
///
/// FAIL-proof (open half): reverting the keepalive closes the receiver, so
/// the first `recv()` resolves to `None` within 500 ms and the `is_err()`
/// assertion fails. FAIL-proof (teardown half): reverting the forward-task
/// `tokio::select!` leaves `poll()` parked forever for an all-const group,
/// so the monitor — and its `Arc<PvDatabase>` clones — never drop after the
/// receiver is dropped, and the strong count never returns to baseline.
#[tokio::test]
async fn allconst_group_subscribe_stays_open_then_tears_down_on_cancel() {
    use epics_bridge_rs::qsrv::QsrvPvStore;
    use epics_pva_rs::server_native::ChannelSource;
    use std::time::Duration;

    let db = Arc::new(PvDatabase::new());
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_ALLCONST)
        .expect("all-const group must load");
    let store = QsrvPvStore::new(
        epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
        provider,
    );

    // Baseline strong count after the provider/store exist but before the
    // monitor opens. The forward task's `GroupMonitor`/`GroupChannel` add
    // `Arc<PvDatabase>` clones on top of this; teardown must release them.
    let baseline = Arc::strong_count(&db);

    let mut rx = ChannelSource::subscribe(&store, b"TEST:allconst")
        .await
        .expect("subscribe opens the all-const group monitor");

    // Open half: the stream stays quiet (the wire layer owns the single
    // initial frame) and OPEN — no FINISH/close. A pre-fix close would make
    // recv() resolve to None within the window.
    // absence-window: the stream neither posts nor closes.
    let recv = tokio::time::timeout(Duration::from_millis(500), rx.recv()).await;
    assert!(
        recv.is_err(),
        "all-const group monitor stream must stay open and quiet (parked), got {recv:?}"
    );

    // Teardown half: dropping the downstream receiver (client cancel) must
    // tear the forward task + monitor down, releasing the `Arc<PvDatabase>`
    // clones the GroupMonitor/GroupChannel hold, so the strong count returns
    // to baseline. A parked poll() with no `tx.closed()` select would leak
    // it forever.
    drop(rx);
    let mut returned = false;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if Arc::strong_count(&db) == baseline {
            returned = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        returned,
        "dropping the receiver must tear down the parked all-const monitor; \
         db strong-count {} did not return to baseline {baseline}",
        Arc::strong_count(&db)
    );
}

/// a group GET / MONITOR value carries
/// `record._options.queueSize` and `record._options.atomic` at
/// its root. pvxs `groupsource.cpp:404-405` stamps these into every
/// posted value; strict pvRequest clients and archiver appliances
/// depend on the branch being present.
#[tokio::test]
async fn group_get_carries_record_options_queue_size_and_atomic() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    let ch = GroupChannel::new(db, def);
    let result = ch.get(&empty_request()).await.expect("get");

    let record = result
        .fields
        .iter()
        .find(|(n, _)| n == "record")
        .map(|(_, v)| v)
        .expect("record sub-structure must be present");
    let record_struct = match record {
        PvField::Structure(s) => s,
        other => panic!("expected record to be structure, got {other:?}"),
    };
    let options = record_struct
        .fields
        .iter()
        .find(|(n, _)| n == "_options")
        .map(|(_, v)| v)
        .expect("record._options must be present");
    let options_struct = match options {
        PvField::Structure(s) => s,
        other => panic!("expected _options to be structure, got {other:?}"),
    };
    // queueSize: a GET has no monitor subscription queue, so pvxs leaves
    // the value-template default 0 — `groupsource.cpp:480-485` stamps only
    // `atomic`, and `test/testqgroup.cpp:60-66` shows GET reports
    // `record._options.queueSize int32_t = 0`. The negotiated depth is a
    // monitor-only concern (see br_r33_group_monitor_stamps_negotiated_queue_size).
    let qs = options_struct
        .fields
        .iter()
        .find(|(n, _)| n == "queueSize")
        .map(|(_, v)| v)
        .expect("queueSize must be present");
    match qs {
        PvField::Scalar(ScalarValue::Int(n)) => {
            assert_eq!(
                *n, 0,
                "GET must report the template-default queueSize 0, got {n}"
            )
        }
        other => panic!("expected int queueSize, got {other:?}"),
    }
    // atomic: the group default is atomic=true (GROUP_JSON).
    let atomic = options_struct
        .fields
        .iter()
        .find(|(n, _)| n == "atomic")
        .map(|(_, v)| v)
        .expect("atomic must be present");
    match atomic {
        PvField::Scalar(ScalarValue::Boolean(b)) => {
            assert!(*b, "atomic must reflect group default")
        }
        other => panic!("expected bool atomic, got {other:?}"),
    }
}

/// R10-33 — a group monitor stamps the queue limit the SERVER negotiated,
/// and NEVER re-reads the client's `record._options.queueSize`.
///
/// pvxs `GroupSource::onSubscribe` asks the subscription control what depth
/// it actually got — `subscriptionControl->stats(stats)` then
/// `currentValue["record._options.queueSize"] = stats.limitQueue`
/// (groupsource.cpp:401-404) — where `stats.limitQueue` is the server's
/// `MonitorOp::limit` (servermon.cpp:313). It parses no option itself; the
/// ONE reader of `queueSize` is the server's INIT negotiation
/// (servermon.cpp:533-543), whose result reaches the source as
/// `MonitorOptions::queue_size`.
///
/// The port had a SECOND reader in `qsrv::group::negotiated_queue_size` — a
/// decimal-only i32 parser that disagreed with the server's own
/// `Value::as<uint32>` on every shape the latter accepts (hex/octal strings,
/// reals). Both halves below fail against it.
#[tokio::test]
async fn br_r10_33_group_monitor_stamps_the_servers_negotiated_queue_size() {
    use epics_bridge_rs::qsrv::QsrvPvStore;
    use epics_pva_rs::server_native::MonitorOptions;
    use epics_pva_rs::server_native::source::{AccessGate, ChannelContext, ChannelSource};

    /// The pvRequest a client sent, carrying its own `queueSize` claim.
    fn ctx_requesting(queue_size: PvField) -> ChannelContext {
        let mut opts = PvStructure::new("");
        opts.fields.push(("queueSize".into(), queue_size));
        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(opts)));
        let mut req = PvStructure::new("epics:nt/NTRequest:1.0");
        req.fields
            .push(("record".into(), PvField::Structure(record)));
        ChannelContext {
            peer: "127.0.0.1:5075".parse().unwrap(),
            creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
                account: "alice".into(),
                method: "anonymous".into(),
                host: "host1".into(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: Some(PvField::Structure(req).into()),
            log: Default::default(),
        }
    }

    /// `record._options.queueSize` stamped on the monitor's seed value.
    async fn stamped_queue_size(ctx: ChannelContext, opts: MonitorOptions) -> i32 {
        let db = make_db().await;
        let provider = Arc::new(BridgeProvider::new(db.clone()));
        provider.load_group_config(GROUP_JSON).expect("load");
        let store = QsrvPvStore::new(
            epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
            provider,
        );
        let checked = AccessGate::open()
            .check("TEST:grp", "host1", "alice", "anonymous", "")
            .await;
        let seed = store
            .subscribe_seeded(checked, ctx, opts)
            .await
            .expect("group monitor opens")
            .expect("group monitor subscribes");
        let initial = match first_update(seed).await.value.into_owned() {
            PvField::Structure(s) => s,
            other => panic!("group seed must be a structure: {other:?}"),
        };
        let record = match find_field(&initial, "record") {
            Some(PvField::Structure(s)) => s.clone(),
            other => panic!("record sub-structure missing: {other:?}"),
        };
        let options = match record
            .fields
            .iter()
            .find(|(n, _)| n == "_options")
            .map(|(_, v)| v)
        {
            Some(PvField::Structure(s)) => s.clone(),
            other => panic!("record._options missing: {other:?}"),
        };
        match options
            .fields
            .iter()
            .find(|(n, _)| n == "queueSize")
            .map(|(_, v)| v)
        {
            Some(PvField::Scalar(ScalarValue::Int(n))) => *n,
            other => panic!("queueSize missing: {other:?}"),
        }
    }

    // The server negotiated 32 (its `Value::as<uint32>` reads the string
    // "0x20" BASE 0, as `stoull(s,&idx,0)` does). The source stamps THAT —
    // it does not re-parse "0x20", which the deleted decimal-only parser
    // refused outright.
    let stamped = stamped_queue_size(
        ctx_requesting(PvField::Scalar(ScalarValue::String("0x20".into()))),
        MonitorOptions {
            queue_size: 32,
            ..MonitorOptions::default()
        },
    )
    .await;
    assert_eq!(
        stamped, 32,
        "the monitor must stamp the server's negotiated limit (stats.limitQueue)"
    );

    // Negative control: the client's `queueSize` is NOT an input to the
    // source. With the SAME pvRequest claiming 99 but a server limit of 4
    // (e.g. the request was refused as `< 2`, or never reached this source),
    // the stamp is 4. The old parser answered 99.
    let stamped = stamped_queue_size(
        ctx_requesting(PvField::Scalar(ScalarValue::Int(99))),
        MonitorOptions {
            queue_size: 4,
            ..MonitorOptions::default()
        },
    )
    .await;
    assert_eq!(
        stamped, 4,
        "the source must report the negotiated limit, never the client's request"
    );
}

/// a group MONITOR stamps `record._options.atomic = true`
/// unconditionally, regardless of the group's `+atomic:false`
/// default, while a GET on the same group reports the actual
/// operation atomicity (`false`). pvxs `groupsource.cpp:401-405`
/// (GroupSource::onSubscribe) always sets the monitor value's atomic
/// flag true — a monitor delivers one consistent snapshot, so it
/// reports itself atomic — whereas `groupsource.cpp:480-485`
/// (the static `onGet`, the GET path) stamps the per-operation
/// atomicity. Before the fix both paths reported the group default,
/// so a `+atomic:false` group's monitor wrongly advertised `false`.
#[tokio::test]
async fn group_monitor_stamps_atomic_true_while_get_reports_operation_atomicity() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;

    // Extract `record._options.atomic` from a posted/returned value.
    fn atomic_of(s: &PvStructure) -> bool {
        let record = match s.fields.iter().find(|(n, _)| n == "record").map(|(_, v)| v) {
            Some(PvField::Structure(r)) => r,
            other => panic!("record sub-structure missing: {other:?}"),
        };
        let options = match record
            .fields
            .iter()
            .find(|(n, _)| n == "_options")
            .map(|(_, v)| v)
        {
            Some(PvField::Structure(o)) => o,
            other => panic!("record._options missing: {other:?}"),
        };
        match options
            .fields
            .iter()
            .find(|(n, _)| n == "atomic")
            .map(|(_, v)| v)
        {
            Some(PvField::Scalar(ScalarValue::Boolean(b))) => *b,
            other => panic!("record._options.atomic missing: {other:?}"),
        }
    }

    // GET path: a `+atomic:false` group reports the operation
    // atomicity, which defaults to the group default (false).
    let db = make_db_na().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_NONATOMIC)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:grp_na")
        .cloned()
        .expect("grp_na registered");
    assert!(!def.atomic, "fixture must be a non-atomic group");

    let ch = GroupChannel::new(db.clone(), def.clone());
    let get_result = ch.get(&empty_request()).await.expect("get");
    assert!(
        !atomic_of(&get_result),
        "GET on a +atomic:false group must report operation atomicity (false)"
    );

    // MONITOR path: the same group's monitor snapshot reports
    // atomic = true unconditionally.
    let mut mon = GroupMonitor::new(db.clone(), def);
    mon.start().await.expect("start");
    for rec_name in ["TEST:level_na", "TEST:count_na"] {
        let rec = db.get_record(rec_name).expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }
    let snap = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("first monitor delta")
        .expect("snapshot");
    mon.stop().await;
    assert!(
        atomic_of(&snap.value),
        "group MONITOR must stamp record._options.atomic = true even for a +atomic:false group"
    );
}

/// a per-member ACF denial fails the group PUT even when the
/// group PV itself is writable. Mirrors pvxs's per-field
/// SecurityClient gating (groupsource.cpp:217-224,564-566) — "any
/// member denied → operation rejected".
#[tokio::test]
async fn group_put_member_acf_denial_rejects_entire_put() {
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl};

    /// Deny writes to a specific record (matching by full PV name as
    /// stored on the GroupMember.channel — `record.FIELD`).
    struct DenySpecific(String);
    #[async_trait::async_trait]
    impl AccessControl for DenySpecific {
        async fn can_write(&self, channel: &[u8], _: &[u8], _: &str) -> bool {
            channel != self.0.as_bytes()
        }
    }

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    // Deny writes to the `count` member's backing record. The group
    // PV itself remains writable.
    let access = AccessContext::anonymous(Arc::new(DenySpecific("TEST:count.VAL".into())));
    let ch = GroupChannel::new(db.clone(), def).with_access(access);

    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(42.0))));
    put.fields
        .push(("count".into(), PvField::Scalar(ScalarValue::Long(13))));
    let result = ch.put(&put).await;
    let err = result.expect_err("group PUT must be rejected");
    let msg = format!("{err}");
    // pvxs's `doFieldPreProcessing` throws the bare contract text
    // (iocsource.cpp:385); the denied member channel is a server-log detail,
    // never part of the Status.message the client receives.
    assert_eq!(
        msg, "put rejected: Put not permitted",
        "member ACF denial must carry pvxs's contract text and no member identity"
    );

    // Verify the allowed member's record was NOT pre-emptively
    // mutated either — pvxs rejects the whole operation before any
    // member apply runs.
    let level = {
        let rec = db.get_record("TEST:level").unwrap();
        let inst = rec.read();
        inst.snapshot_for_field("VAL").map(|s| s.value)
    };
    assert!(
        matches!(level, Some(epics_base_rs::types::EpicsValue::Double(v)) if (v - 1.5).abs() < 1e-9),
        "allowed member must remain at seed value 1.5 after rejected group PUT, got {level:?}"
    );
}

/// a group root meta member `""` flattens its meta sub-fields
/// (`alarm`, `timeStamp`) into the group root, matching pvxs
/// (test/ntenum.db:6, test/testqgroup.cpp:168). The earlier path
/// silently no-oped on the empty member-path, dropping root meta.
#[tokio::test]
async fn group_root_meta_member_flattens_into_root() {
    const ROOT_META_JSON: &str = r#"{
        "TEST:rootmeta": {
            "+id": "epics:nt/NTEnum:1.0",
            "": { "+channel": "TEST:val.VAL", "+type": "meta" },
            "value": { "+channel": "TEST:val.VAL", "+type": "plain" }
        }
    }"#;

    let db = Arc::new(PvDatabase::new());
    db.add_record("TEST:val", Box::new(AiRecord::new(7.5)))
        .await
        .unwrap();

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(ROOT_META_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:rootmeta")
        .cloned()
        .expect("registered");

    let ch = GroupChannel::new(db, def);
    let result = ch.get(&empty_request()).await.expect("get");

    let names: Vec<&str> = result.fields.iter().map(|(n, _)| n.as_str()).collect();
    assert!(
        names.contains(&"value"),
        "root must carry the non-meta member; got {names:?}"
    );
    assert!(
        names.contains(&"alarm"),
        "root meta must flatten `alarm` onto group root; got {names:?}"
    );
    assert!(
        names.contains(&"timeStamp"),
        "root meta must flatten `timeStamp` onto group root; got {names:?}"
    );
    // Root must NOT carry an empty-name sub-structure (the previous
    // silent no-op path would have produced no meta at all; the
    // accidental-merge path would risk creating a `""` child).
    assert!(
        !names.contains(&""),
        "root must not carry an empty-name sub-field; got {names:?}"
    );
}

/// an explicit named `+trigger` graph marks only the
/// named target field on a member event — not the source field, and
/// not the whole group. `level` triggers `count` and vice versa, so a
/// `level` post marks exactly `["count"]` and a `count` post marks
/// exactly `["level"]`. Before the fix every trigger kind re-read the
/// full group and emitted a full request mask, making named triggers
/// behave like `+trigger:"*"`.
#[tokio::test]
async fn br_fr12_named_trigger_marks_only_target() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_NAMED_TRIGGER)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:grp_trig")
        .cloned()
        .expect("grp_trig registered");
    assert!(
        !def.is_pure_self_trigger(),
        "a named-trigger group must not be classified pure self-trigger"
    );

    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;

    // The monitor is purely delta-driven: the wire layer owns the full
    // initial frame, so poll() carries only fresh member deltas with
    // their resolved marked set (no priming snapshot precedes them).

    // A `level` post triggers only `count`.
    {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }
    let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("level event wakes poll")
        .expect("snapshot");
    assert_eq!(
        ev.marked,
        Some(vec!["count".to_string()]),
        "a `level` post must mark only its named trigger target `count`, \
         not itself and not the whole group"
    );

    // A `count` post triggers only `level`.
    {
        let rec = db.get_record("TEST:count").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }
    let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("count event wakes poll")
        .expect("snapshot");
    assert_eq!(
        ev.marked,
        Some(vec!["level".to_string()]),
        "a `count` post must mark only its named trigger target `level`"
    );

    mon.stop().await;
}

/// R14-32 — a pure self-trigger group (the DEFAULT `+trigger` shape) marks
/// its self member like any other trigger target. pvxs seeds
/// `field.triggers` with the field itself
/// (`groupconfigprocessor.cpp:317-339`) and runs the identical
/// `IOCSource::get` mark loop, so there is no derive/diff special case: a
/// `level` post marks `level` (a `+type:plain` member IS its value node)
/// and nothing else.
#[tokio::test]
async fn r14_32_pure_self_trigger_marks_the_self_member() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");
    assert!(
        def.is_pure_self_trigger(),
        "the default-trigger group must be pure self-trigger"
    );

    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;

    // Delta-driven monitor: a single `level` post yields one delta carrying
    // the self member's leaves — assigned-not-changed, so it is a pure
    // function of the DBE mask and the mapping, never of what the snapshot
    // diff happened to see move.
    {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }
    let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("level event wakes poll")
        .expect("snapshot");
    assert_eq!(
        ev.marked,
        Some(vec!["level".to_string()]),
        "a self-triggered `level` post marks `level` and nothing else"
    );

    mon.stop().await;
}

/// a group monitor must forward an active member's
/// update without waiting for a quiet member to change after start.
/// `TEST:grp` has two Plain members (`level`, `count`); only `level`
/// posts, `count` stays quiet. The old per-member priming gate withheld
/// every delta until BOTH members posted their initial events, so
/// `level`'s update was discarded indefinitely. pvxs primes each field
/// from sampled values at start (db_post_single_event,
/// `groupsource.cpp:289-298`), so a quiet member never blocks an active
/// one. The 500ms timeout is the guard: before the fix poll() never
/// returned because `count`'s priming flag stayed unset.
#[tokio::test]
async fn br113_quiet_member_does_not_block_active_member_update() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;

    // Only `level` changes after start; `count` never posts.
    {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }
    let ev = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("active member's update must flow without waiting for the quiet member")
        .expect("snapshot");
    // The delta carries the full group structure read fresh; `count`'s
    // current value is included even though it never posted.
    assert!(
        !ev.value.fields.is_empty(),
        "active-member delta must carry the full group structure, got {ev:?}"
    );

    mon.stop().await;
}

/// Guard: dbLoadGroup → processGroups → groups() exposes the parsed
/// definition with the expected member roster.
#[tokio::test]
async fn group_config_parses_and_finalizes() {
    let db = make_db().await;
    let provider = BridgeProvider::new(db);
    provider.load_group_config(GROUP_JSON).expect("load");
    let n = provider.process_groups().await;
    assert_eq!(n, 1);
    let groups = provider.groups();
    let def = groups.get("TEST:grp").expect("registered");
    assert!(def.atomic);
    assert_eq!(def.struct_id.as_deref(), Some("epics:nt/NTGroup:1.0"));
    assert_eq!(def.members.len(), 2);
    let names: Vec<&str> = def.members.iter().map(|m| m.field_name.as_str()).collect();
    assert!(names.contains(&"level"));
    assert!(names.contains(&"count"));
}

const GROUP_JSON_STRUCT_MEMBER: &str = r#"{
    "TEST:sgrp": {
        "+id": "epics:nt/NTGroup:1.0",
        "+atomic": true,
        "value": { "+channel": "TEST:level.VAL", "+type": "plain" },
        "meta":  { "+type": "structure", "+id": "alpha/v1" }
    }
}"#;

const GROUP_JSON_STRUCT_MEMBER_NA: &str = r#"{
    "TEST:sgrp_na": {
        "+atomic": false,
        "value": { "+channel": "TEST:level.VAL", "+type": "plain" },
        "meta":  { "+type": "structure", "+id": "alpha/v1" }
    }
}"#;

fn find_field<'a>(s: &'a PvStructure, name: &str) -> Option<&'a PvField> {
    s.fields.iter().find(|(n, _)| n == name).map(|(_, v)| v)
}

/// A `+type:"structure"` member must appear in the GET value as an
/// empty structure carrying its `+id`, matching the advertised
/// descriptor. pvxs adds the empty `Struct(id)` to the value template
/// (groupconfigprocessor.cpp:922-931) and clones it into every GET /
/// MONITOR snapshot (groupsource.cpp:484, :398-399).
#[tokio::test]
async fn structure_member_appears_in_atomic_group_value_and_descriptor() {
    use epics_pva_rs::pvdata::FieldDesc;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_STRUCT_MEMBER)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:sgrp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    // GET value carries the empty structure branch with the member +id.
    let result = ch.get(&empty_request()).await.expect("get");
    match find_field(&result, "meta") {
        Some(PvField::Structure(s)) => {
            assert!(s.fields.is_empty(), "structure member value must be empty");
            assert_eq!(
                s.struct_id, "alpha/v1",
                "value struct id must carry member +id"
            );
        }
        other => panic!("group value must contain empty `meta` structure, got {other:?}"),
    }
    // The backed member is still present.
    assert_eq!(extract_double(&result, "value"), Some(1.5));

    // Descriptor advertises the same empty structure with the +id.
    let desc = ch.get_field().await.expect("get_field");
    let fields = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    match fields.iter().find(|(n, _)| n == "meta").map(|(_, d)| d) {
        Some(FieldDesc::Structure { struct_id, fields }) => {
            assert_eq!(struct_id, "alpha/v1");
            assert!(fields.is_empty(), "structure descriptor must be empty");
        }
        other => panic!("descriptor must contain empty `meta` structure with +id, got {other:?}"),
    }
}

/// Same as above for a non-atomic group, exercising the non-atomic
/// read loop which also skipped Structure members before the fix.
#[tokio::test]
async fn structure_member_appears_in_nonatomic_group_value() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(GROUP_JSON_STRUCT_MEMBER_NA)
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:sgrp_na")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    let result = ch.get(&empty_request()).await.expect("get");
    match find_field(&result, "meta") {
        Some(PvField::Structure(s)) => {
            assert!(s.fields.is_empty());
            assert_eq!(s.struct_id, "alpha/v1");
        }
        other => {
            panic!("non-atomic group value must contain empty `meta` structure, got {other:?}")
        }
    }
    assert_eq!(extract_double(&result, "value"), Some(1.5));
}

/// GET_FIELD / CREATE_CHANNEL must advertise the built-in
/// `record._options` branch (queueSize int, atomic boolean) that GET
/// and MONITOR values carry, matching pvxs `group.valueTemplate`
/// (groupconfigprocessor.cpp:499-524).
#[tokio::test]
async fn group_descriptor_advertises_record_options() {
    use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    let desc = ch.get_field().await.expect("get_field");
    let root = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    let opts = match root.iter().find(|(n, _)| n == "record").map(|(_, d)| d) {
        Some(FieldDesc::Structure { fields, .. }) => {
            fields.iter().find(|(n, _)| n == "_options").map(|(_, d)| d)
        }
        other => panic!("descriptor must contain a `record` structure, got {other:?}"),
    };
    match opts {
        Some(FieldDesc::Structure { fields, .. }) => {
            assert!(
                matches!(
                    fields
                        .iter()
                        .find(|(n, _)| n == "queueSize")
                        .map(|(_, d)| d),
                    Some(FieldDesc::Scalar(ScalarType::Int))
                ),
                "record._options.queueSize must be advertised as int"
            );
            assert!(
                matches!(
                    fields.iter().find(|(n, _)| n == "atomic").map(|(_, d)| d),
                    Some(FieldDesc::Scalar(ScalarType::Boolean))
                ),
                "record._options.atomic must be advertised as boolean"
            );
        }
        other => panic!("descriptor must contain `record._options`, got {other:?}"),
    }

    // The GET value conforms: it carries the same record._options branch.
    let val = ch.get(&empty_request()).await.expect("get");
    assert!(
        matches!(find_field(&val, "record"), Some(PvField::Structure(_))),
        "GET value must carry the record._options branch the descriptor advertises"
    );
}

/// a `+type:"any"` group member is advertised as a PVA `any`
/// slot (FieldDesc::Variant), its GET value is a Variant wrapping the
/// concrete scalar/array payload (tagged with that payload's descriptor),
/// and a PUT of a Variant payload is dereferenced and written. pvxs builds
/// the descriptor with `Member(TypeCode::Any,…)`
/// (groupconfigprocessor.cpp:904-911), fills the slot via
/// `anyType.cloneEmpty()` + `node.from(value)` (iocsource.cpp:335-349),
/// and dereferences `node["->"]` on PUT (iocsource.cpp:583-585). Before
/// the fix the member was advertised/served as a fixed scalar and a
/// Variant PUT was rejected by `pv_field_to_epics`.
#[tokio::test]
async fn br76_any_member_is_variant_descriptor_value_and_put() {
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::{DbFieldType, EpicsValue};
    use epics_pva_rs::pvdata::{FieldDesc, ScalarType, VariantValue};

    let db = Arc::new(PvDatabase::new());
    db.add_record("B76:sc", Box::new(AiRecord::new(2.5)))
        .await
        .unwrap();
    db.add_record(
        "B76:wf",
        Box::new(WaveformRecord::new(8, DbFieldType::Double)),
    )
    .await
    .unwrap();
    db.put_pv(
        "B76:wf",
        EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into()),
    )
    .await
    .unwrap();

    let json = r#"{
        "B76:grp": {
            "+atomic": true,
            "sc": { "+channel": "B76:sc.VAL", "+type": "any", "+putorder": 0 },
            "wf": { "+channel": "B76:wf.VAL", "+type": "any", "+putorder": 1 }
        }
    }"#;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(json).expect("load");
    let def = provider
        .groups()
        .get("B76:grp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db.clone(), def);

    // Descriptor: both `any` members advertise FieldDesc::Variant.
    let desc = ch.get_field().await.expect("get_field");
    let root = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    for name in ["sc", "wf"] {
        let d = root.iter().find(|(n, _)| n == name).map(|(_, d)| d);
        assert!(
            matches!(d, Some(FieldDesc::Variant)),
            "`+type:any` member `{name}` must advertise FieldDesc::Variant, got {d:?}"
        );
    }

    // GET value: each member is a Variant carrying the concrete payload
    // descriptor (scalar double / double array), not a bare scalar.
    let val = ch.get(&empty_request()).await.expect("get");
    match find_field(&val, "sc") {
        Some(PvField::Variant(v)) => {
            assert_eq!(
                v.desc,
                Some(FieldDesc::Scalar(ScalarType::Double)),
                "scalar any payload must tag the concrete scalar descriptor"
            );
            assert!(
                matches!(&v.value, PvField::Scalar(ScalarValue::Double(d)) if (*d - 2.5).abs() < 1e-9),
                "scalar any value must carry the record value, got {:?}",
                v.value
            );
        }
        other => panic!("scalar any member must be a Variant, got {other:?}"),
    }
    match find_field(&val, "wf") {
        Some(PvField::Variant(v)) => {
            assert_eq!(
                v.desc,
                Some(FieldDesc::ScalarArray(ScalarType::Double)),
                "array any payload must tag the concrete array descriptor"
            );
            assert!(
                matches!(
                    &v.value,
                    PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_)
                ),
                "array any value must carry the array payload, got {:?}",
                v.value
            );
        }
        other => panic!("array any member must be a Variant, got {other:?}"),
    }

    // PUT: a Variant payload for the scalar member is dereferenced and written.
    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields.push((
        "sc".into(),
        PvField::Variant(Box::new(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: PvField::Scalar(ScalarValue::Double(7.25)),
        })),
    ));
    ch.put(&put).await.expect("variant put accepted");

    let after = ch.get(&empty_request()).await.expect("get-after-put");
    match find_field(&after, "sc") {
        Some(PvField::Variant(v)) => assert!(
            matches!(&v.value, PvField::Scalar(ScalarValue::Double(d)) if (*d - 7.25).abs() < 1e-9),
            "variant PUT must update the backing record, got {:?}",
            v.value
        ),
        other => panic!("scalar any member must be a Variant after put, got {other:?}"),
    }
}

/// A group member whose field path uses `[N]` index notation
/// (`a[0].x`) must build a PVA `StructureArray`, not a plain nested
/// structure. pvxs wraps each indexed path component in `StructA(...)`
/// when assembling the group type (groupconfigprocessor.cpp:1005-1037)
/// and lands the runtime value in element `[N]` of that structure array
/// (groupsource.cpp:414-425). Before the fix the value/descriptor
/// builders ignored `comp.index` and produced a plain `Structure`, so
/// the `[N]` notation in the config was silently dropped.
///
/// Homogeneous case: `a[0].x` and `a[1].x` share one element schema.
#[tokio::test]
async fn br52_indexed_member_builds_homogeneous_structure_array() {
    use epics_pva_rs::pvdata::FieldDesc;

    let db = Arc::new(PvDatabase::new());
    db.add_record("B52:r0", Box::new(AiRecord::new(10.0)))
        .await
        .unwrap();
    db.add_record("B52:r1", Box::new(AiRecord::new(20.0)))
        .await
        .unwrap();

    let json = r#"{
        "B52:grp": {
            "+atomic": true,
            "a[0].x": { "+channel": "B52:r0.VAL", "+type": "plain" },
            "a[1].x": { "+channel": "B52:r1.VAL", "+type": "plain" }
        }
    }"#;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(json).expect("load");
    let def = provider
        .groups()
        .get("B52:grp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    // Descriptor: `a` is a StructureArray whose element carries `x`.
    let desc = ch.get_field().await.expect("get_field");
    let root = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    match root.iter().find(|(n, _)| n == "a").map(|(_, d)| d) {
        Some(FieldDesc::StructureArray { fields, .. }) => {
            assert_eq!(
                fields.len(),
                1,
                "homogeneous element schema must hold exactly the shared `x` field"
            );
            assert_eq!(fields[0].0, "x");
        }
        other => panic!("`a[N].x` must advertise a StructureArray descriptor, got {other:?}"),
    }

    // Value: `a` is a StructureArray with element [0].x=10, [1].x=20.
    let val = ch.get(&empty_request()).await.expect("get");
    match find_field(&val, "a") {
        Some(PvField::StructureArray(items)) => {
            assert_eq!(items.len(), 2, "two indexed members → two array elements");
            assert_eq!(
                extract_double(items[0].as_ref().expect("a[0]"), "x"),
                Some(10.0)
            );
            assert_eq!(
                extract_double(items[1].as_ref().expect("a[1]"), "x"),
                Some(20.0)
            );
        }
        other => panic!("`a[N].x` value must be a StructureArray, got {other:?}"),
    }
}

/// Heterogeneous case: `a[0].x` and `a[1].y` differ in their leaf
/// field. The element descriptor is the union of both leaves (`x`,
/// `y`); each value element carries only its own field, and the wire
/// encoder fills the absent sibling with a default
/// (encode.rs `encode_pv_field`). This confirms the StructureArray
/// builder accumulates a shared element schema across indices.
#[tokio::test]
async fn br52_indexed_member_builds_heterogeneous_structure_array() {
    use epics_pva_rs::pvdata::FieldDesc;

    let db = Arc::new(PvDatabase::new());
    db.add_record("B52:hx", Box::new(AiRecord::new(3.0)))
        .await
        .unwrap();
    db.add_record("B52:hy", Box::new(AiRecord::new(4.0)))
        .await
        .unwrap();

    let json = r#"{
        "B52:hgrp": {
            "+atomic": true,
            "a[0].x": { "+channel": "B52:hx.VAL", "+type": "plain" },
            "a[1].y": { "+channel": "B52:hy.VAL", "+type": "plain" }
        }
    }"#;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(json).expect("load");
    let def = provider
        .groups()
        .get("B52:hgrp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    // Descriptor element schema is the union {x, y}.
    let desc = ch.get_field().await.expect("get_field");
    let root = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    match root.iter().find(|(n, _)| n == "a").map(|(_, d)| d) {
        Some(FieldDesc::StructureArray { fields, .. }) => {
            let names: Vec<&str> = fields.iter().map(|(n, _)| n.as_str()).collect();
            assert!(
                names.contains(&"x") && names.contains(&"y"),
                "heterogeneous element schema must union both leaves, got {names:?}"
            );
        }
        other => panic!("`a[N]` must advertise a StructureArray descriptor, got {other:?}"),
    }

    // Each value element carries only its own configured leaf.
    let val = ch.get(&empty_request()).await.expect("get");
    match find_field(&val, "a") {
        Some(PvField::StructureArray(items)) => {
            assert_eq!(items.len(), 2);
            assert_eq!(
                extract_double(items[0].as_ref().expect("a[0]"), "x"),
                Some(3.0)
            );
            assert_eq!(
                extract_double(items[1].as_ref().expect("a[1]"), "y"),
                Some(4.0)
            );
        }
        other => panic!("`a[N]` value must be a StructureArray, got {other:?}"),
    }
}

/// A client STOP on a group monitor disables every
/// member `DbSubscription` it opened — pvxs `groupsource.cpp` `onStart`
/// toggles each member `dbChannel` via `db_event_disable`/`enable`. While
/// stopped, a post on any member is not delivered; RESUME restores
/// delivery on the same handles.
#[tokio::test]
async fn group_monitor_stop_disables_member_subscriptions() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    use std::time::Duration;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");

    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;
    let handles = mon.activation_handles();
    assert!(
        !handles.is_empty(),
        "a started group monitor must expose its member subscription gate handles"
    );

    async fn post(db: &Arc<PvDatabase>) {
        let rec = db.get_record("TEST:level").expect("rec exists");
        rec.write().notify_field("VAL", EventMask::VALUE);
    }

    // Active (post-START): a member post wakes the group poll.
    post(&db).await;
    tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("event must be delivered while the group monitor is active")
        .expect("snapshot");

    // STOP: disable every member subscription. A member post is NOT
    // delivered.
    for h in &handles {
        h.set_active(false).await;
    }
    post(&db).await;
    // absence-window: a stopped group monitor delivers no event.
    let stopped = tokio::time::timeout(Duration::from_millis(300), mon.poll()).await;
    assert!(
        stopped.is_err(),
        "no event may be delivered while the group monitor is stopped"
    );

    // RESUME: re-enable. A member post is delivered again.
    for h in &handles {
        h.set_active(true).await;
    }
    post(&db).await;
    tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
        .await
        .expect("event must be delivered after the group monitor resumes")
        .expect("snapshot");

    mon.stop().await;
}

/// A trapped group PUT fires one asTrapWrite Before/After pair per
/// backing member write — pvxs builds one `SecurityLogger` per group
/// field (ioc/groupsource.cpp:594-602), not one for the outer group PV.
#[tokio::test]
async fn trapped_group_put_emits_per_member_astrapwrite() {
    use std::sync::Mutex;

    use epics_base_rs::server::access_security::{
        TrapWriteMessage, TrapWriteOp, register_trap_write_listener,
    };
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    /// Grant every write with the `TRAPWRITE` flag set.
    struct TrapAll;
    #[async_trait::async_trait]
    impl AccessControl for TrapAll {
        async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("grp registered");
    let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
        Arc::new(TrapAll),
        "op".into(),
        "h1".into(),
    ));

    // Capture (op, pv, status) for both member channels AND the group PV
    // name, so a stray emission on the outer group PV would be observed.
    let sink: Arc<Mutex<Vec<(TrapWriteOp, String, Option<String>)>>> =
        Arc::new(Mutex::new(Vec::new()));
    let cap = sink.clone();
    let _handle = register_trap_write_listener(Arc::new(move |msg: &TrapWriteMessage<'_>| {
        if matches!(
            msg.pv_name,
            b"TEST:level.VAL" | b"TEST:count.VAL" | b"TEST:grp"
        ) {
            cap.lock().unwrap().push((
                msg.op,
                String::from_utf8_lossy(msg.pv_name).into_owned(),
                msg.status.map(|s| s.to_string()),
            ));
        }
    }));

    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(42.0))));
    put.fields
        .push(("count".into(), PvField::Scalar(ScalarValue::Long(13))));
    ch.put(&put).await.expect("trapped group put");

    let events = sink.lock().unwrap().clone();
    assert_eq!(
        events.len(),
        4,
        "two members × (Before + After), none for the group PV: {events:?}"
    );
    assert!(
        events.iter().all(|(_, pv, _)| pv != "TEST:grp"),
        "the outer group PV must not emit asTrapWrite — only backing members do: {events:?}"
    );
    for member in ["TEST:level.VAL", "TEST:count.VAL"] {
        let pairs: Vec<_> = events.iter().filter(|(_, pv, _)| pv == member).collect();
        assert_eq!(
            pairs.len(),
            2,
            "{member}: one Before + one After: {pairs:?}"
        );
        assert_eq!(pairs[0].0, TrapWriteOp::BeforeWrite);
        assert_eq!(pairs[0].2, None);
        assert_eq!(pairs[1].0, TrapWriteOp::AfterWrite);
        assert_eq!(pairs[1].2, Some("ok".to_string()));
    }
}

/// pvxs's member `SecurityLogger` gets the member's `dbChannel`, which
/// `Channel(def.channel)` named as the `+channel` spells it
/// (`ioc/groupsource.cpp:594-602`). Every member's is made before the lock
/// and any write, and every one ends after all the puts and the unlock, so a
/// put-logger reads each field before and after the whole group put, a
/// member the put does not write included.
#[tokio::test]
async fn trapped_group_put_hands_the_listener_each_member_channel() {
    use std::sync::Mutex;

    use epics_base_rs::server::access_security::{
        TrapWriteMessage, TrapWriteOp, register_trap_write_listener,
    };
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    struct TrapAll;
    #[async_trait::async_trait]
    impl AccessControl for TrapAll {
        async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let seen = Arc::new(Mutex::new(Vec::new()));
    let sink = seen.clone();
    let _handle = register_trap_write_listener(Arc::new(move |msg: &TrapWriteMessage<'_>| {
        if msg.pv_name.starts_with(b"TR:G") {
            let read = msg.channel.and_then(|c| c.read()).map(|s| s.value);
            sink.lock()
                .unwrap()
                .push((msg.op, msg.pv_name.to_vec(), read));
        }
    }));

    for atomic in [true, false] {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ao, "TR:GAO") {}
                   record(stringout, "TR:GSO") { field(VAL, "old") }
                   record(longout, "TR:GLO") { field(VAL, "3") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let json = format!(
            r#"{{ "TEST:grpch": {{
                "+atomic": {atomic},
                "num": {{ "+channel": "TR:GAO", "+type": "plain", "+putorder": 0 }},
                "txt": {{ "+channel": "TR:GSO.VAL$", "+type": "plain", "+putorder": 1 }},
                "idle": {{ "+channel": "TR:GLO", "+type": "plain", "+putorder": 2 }}
            }} }}"#
        );
        let provider = Arc::new(BridgeProvider::new(db.clone()));
        provider.load_group_config(&json).expect("load");
        let def = provider
            .groups()
            .get("TEST:grpch")
            .cloned()
            .expect("grp registered");
        let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
            Arc::new(TrapAll),
            "op".into(),
            "h1".into(),
        ));
        let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
        put.fields
            .push(("num".into(), PvField::Scalar(ScalarValue::Double(7.5))));
        put.fields.push((
            "txt".into(),
            PvField::Scalar(ScalarValue::String("new".into())),
        ));
        ch.put(&put).await.expect("trapped group put");

        assert_eq!(
            std::mem::take(&mut *seen.lock().unwrap()),
            vec![
                (
                    TrapWriteOp::BeforeWrite,
                    b"TR:GAO".to_vec(),
                    Some(EpicsValue::Double(0.0))
                ),
                (
                    TrapWriteOp::BeforeWrite,
                    b"TR:GSO.VAL$".to_vec(),
                    Some(EpicsValue::String("old".into()))
                ),
                (
                    TrapWriteOp::BeforeWrite,
                    b"TR:GLO".to_vec(),
                    Some(EpicsValue::Long(3))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    b"TR:GAO".to_vec(),
                    Some(EpicsValue::Double(7.5))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    b"TR:GSO.VAL$".to_vec(),
                    Some(EpicsValue::String("new".into()))
                ),
                (
                    TrapWriteOp::AfterWrite,
                    b"TR:GLO".to_vec(),
                    Some(EpicsValue::Long(3))
                ),
            ],
            "atomic={atomic}"
        );
    }
}

/// pvxs's member `SecurityLogger` logs `dbChannelFinalFieldType` for every
/// member (`ioc/securitylogger.h:46-58`), a member the put does not write
/// included, in the numbering every other put-log producer uses.
#[tokio::test]
async fn trapped_group_put_logs_every_members_field_type() {
    use std::sync::Mutex;

    use epics_base_rs::server::access_security::{TrapWriteMessage, register_trap_write_listener};
    use epics_base_rs::types::DbFieldType;
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    struct TrapAll;
    #[async_trait::async_trait]
    impl AccessControl for TrapAll {
        async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let seen = Arc::new(Mutex::new(Vec::new()));
    let sink = seen.clone();
    let _handle = register_trap_write_listener(Arc::new(move |msg: &TrapWriteMessage<'_>| {
        if msg.pv_name.starts_with(b"TR:FT") {
            sink.lock()
                .unwrap()
                .push((msg.pv_name.to_vec(), msg.dbr_type));
        }
    }));
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(ao, "TR:FTAO") {}
               record(ai, "TR:FTAI") {}"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{ "TEST:grpft": {
                "num": { "+channel": "TR:FTAO", "+type": "plain", "+putorder": 0 },
                "idle": { "+channel": "TR:FTAI", "+type": "plain", "+putorder": 1 }
            } }"#,
        )
        .expect("load");
    let def = provider.groups().get("TEST:grpft").cloned().expect("grp");
    let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
        Arc::new(TrapAll),
        "op".into(),
        "h1".into(),
    ));
    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("num".into(), PvField::Scalar(ScalarValue::Double(1.5))));
    ch.put(&put).await.expect("trapped group put");

    let double = DbFieldType::Double as u16;
    assert_eq!(
        *seen.lock().unwrap(),
        vec![
            (b"TR:FTAO".to_vec(), double),
            (b"TR:FTAI".to_vec(), double),
            (b"TR:FTAO".to_vec(), double),
            (b"TR:FTAI".to_vec(), double),
        ]
    );
}

/// pvxs's prep pass opens each member's `SecurityLogger` right after that
/// member's `doPreProcessing`, in put order (`ioc/groupsource.cpp:597-602`,
/// `ioc/iocsource.cpp:370-379`): a disabled member refuses the put after the
/// members before it opened their brackets, which close as the put unwinds.
#[tokio::test]
async fn a_disabled_group_member_refuses_the_put_after_the_brackets_before_it() {
    use std::sync::Mutex;

    use epics_base_rs::server::access_security::{
        TrapWriteMessage, TrapWriteOp, register_trap_write_listener,
    };
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    struct TrapAll;
    #[async_trait::async_trait]
    impl AccessControl for TrapAll {
        async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let seen = Arc::new(Mutex::new(Vec::new()));
    let sink = seen.clone();
    let _handle = register_trap_write_listener(Arc::new(move |msg: &TrapWriteMessage<'_>| {
        if msg.pv_name.starts_with(b"TR:DP") {
            sink.lock().unwrap().push((
                msg.op,
                msg.pv_name.to_vec(),
                msg.status.map(str::to_owned),
            ));
        }
    }));
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(ao, "TR:DPA") {}
               record(ao, "TR:DPB") { field(DISP, "1") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{ "TEST:grpdp": {
                "b": { "+channel": "TR:DPB", "+type": "plain", "+putorder": 1 },
                "a": { "+channel": "TR:DPA", "+type": "plain", "+putorder": 0 }
            } }"#,
        )
        .expect("load");
    let def = provider.groups().get("TEST:grpdp").cloned().expect("grp");
    let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
        Arc::new(TrapAll),
        "op".into(),
        "h1".into(),
    ));
    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("a".into(), PvField::Scalar(ScalarValue::Double(1.5))));
    let refused = ch
        .put(&put)
        .await
        .expect_err("a disabled member refuses the put");
    assert!(refused.to_string().contains("Disabled"), "{refused}");

    assert_eq!(
        *seen.lock().unwrap(),
        vec![
            (TrapWriteOp::BeforeWrite, b"TR:DPA".to_vec(), None),
            (
                TrapWriteOp::AfterWrite,
                b"TR:DPA".to_vec(),
                Some("cancel".to_owned())
            ),
        ]
    );
}

/// With no put-log listener there is no trap to open, so a group put asks
/// for no member's grant beyond the ones its write checks need.
#[tokio::test]
async fn an_unlogged_group_put_resolves_only_the_grants_it_checks() {
    use std::sync::Mutex;

    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    struct Counting(Arc<Mutex<Vec<Vec<u8>>>>);
    #[async_trait::async_trait]
    impl AccessControl for Counting {
        async fn write_grant(&self, channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            self.0.lock().unwrap().push(channel.to_vec());
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(ao, "TR:AGA") {}
               record(ao, "TR:AGB") {}"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{ "TEST:grpag": {
                "a": { "+channel": "TR:AGA", "+type": "plain", "+putorder": 0 },
                "b": { "+channel": "TR:AGB", "+type": "plain", "+putorder": 1 }
            } }"#,
        )
        .expect("load");
    let def = provider.groups().get("TEST:grpag").cloned().expect("grp");
    let asked = Arc::new(Mutex::new(Vec::new()));
    let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
        Arc::new(Counting(asked.clone())),
        "op".into(),
        "h1".into(),
    ));
    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields
        .push(("a".into(), PvField::Scalar(ScalarValue::Double(1.5))));
    ch.put(&put).await.expect("group put");

    assert_eq!(*asked.lock().unwrap(), vec![b"TR:AGA".to_vec()]);
}

/// A group member on a long string, its `+channel` without `$`, is the
/// channel pvxs re-views as `DBF_CHAR[SIZV]` (`ioc/channel.cpp:58-65`), and
/// the member's `SecurityLogger` hands the listeners that channel. The put
/// goes through that channel as `putLongString`; one at SIZV 41 is not
/// re-viewed and takes `putScalar`'s 39-char `DBR_STRING`
/// (`iocsource.cpp:502-508`).
#[tokio::test]
async fn trapped_group_put_on_a_long_string_member_hands_its_char_address() {
    use std::sync::Mutex;

    use epics_base_rs::server::access_security::{
        TrapWriteMessage, TrapWriteOp, register_trap_write_listener,
    };
    use epics_bridge_rs::qsrv::{AccessContext, AccessControl, ClientCreds, WriteGrant};

    struct TrapAll;
    #[async_trait::async_trait]
    impl AccessControl for TrapAll {
        async fn write_grant(&self, _channel: &[u8], _creds: &ClientCreds) -> WriteGrant {
            WriteGrant {
                allowed: true,
                rule_was_trap: true,
            }
        }
    }

    let seen = Arc::new(Mutex::new(Vec::new()));
    let sink = seen.clone();
    let _handle = register_trap_write_listener(Arc::new(move |msg: &TrapWriteMessage<'_>| {
        if msg.pv_name == b"TR:GLS" {
            let addr = msg
                .channel
                .and_then(|c| c.dbaddr())
                .map(|a| (a.field_type, a.no_elements, a.char_view));
            sink.lock().unwrap().push((msg.op, addr));
        }
    }));
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(lso, "TR:GLS") { field(SIZV, "64") }
               record(lso, "TR:GSS") { field(SIZV, "41") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{ "TEST:grpls2": {
                "txt": { "+channel": "TR:GLS", "+type": "plain", "+putorder": 0 },
                "short": { "+channel": "TR:GSS", "+type": "plain", "+putorder": 1 }
            } }"#,
        )
        .expect("load");
    let def = provider
        .groups()
        .get("TEST:grpls2")
        .cloned()
        .expect("grp registered");
    let ch = GroupChannel::new(db.clone(), def).with_access(AccessContext::with_identity(
        Arc::new(TrapAll),
        "op".into(),
        "h1".into(),
    ));
    let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
    put.fields.push((
        "txt".into(),
        PvField::Scalar(ScalarValue::String("x".repeat(50).into())),
    ));
    put.fields.push((
        "short".into(),
        PvField::Scalar(ScalarValue::String("y".repeat(50).into())),
    ));
    ch.put(&put).await.expect("trapped group put");
    let text = |pv: &str| match db.get_pv(pv).unwrap() {
        EpicsValue::CharArray(b) => {
            String::from_utf8(b.split(|&c| c == 0).next().unwrap().to_vec()).unwrap()
        }
        other => panic!("{pv}: {other:?}"),
    };
    assert_eq!(
        (text("TR:GLS"), text("TR:GSS")),
        ("x".repeat(50), "y".repeat(39))
    );
    let chars = Some((epics_base_rs::types::DbfCode::Char, 64, true));
    assert_eq!(
        *seen.lock().unwrap(),
        vec![
            (TrapWriteOp::BeforeWrite, chars),
            (TrapWriteOp::AfterWrite, chars)
        ]
    );
}

/// R17-31 (group surface): the long-string NT choice is made by the shared
/// owner (`pvif::nt_type_for_channel`), so a `Q:form,"String"` `DBF_CHAR`
/// waveform member of a Q:group serves an `NTScalar<string>` — the same
/// view the single-record channel serves, since pvxs builds group member
/// types from the same `getChannelValueType`
/// (groupconfigprocessor.cpp:867-974). Pre-fix the member was an
/// `NTScalarArray<byte>`.
#[tokio::test]
async fn r17_31_group_scalar_member_serves_long_string() {
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::DbFieldType;

    const JSON: &str = r#"{
        "TEST:grpls": {
            "msg": { "+channel": "TEST:lstrwf.VAL", "+type": "scalar", "+putorder": 0 }
        }
    }"#;

    let db = Arc::new(PvDatabase::new());
    db.add_record(
        "TEST:lstrwf",
        Box::new(WaveformRecord::new(40, DbFieldType::Char)),
    )
    .await
    .unwrap();
    {
        let rec = db.get_record("TEST:lstrwf").expect("record");
        rec.write().set_info("Q:form", "String");
    }
    db.put_pv(
        "TEST:lstrwf",
        EpicsValue::CharArray(b"hi\0".to_vec().into()),
    )
    .await
    .expect("seed");

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grpls")
        .cloned()
        .expect("grp registered");
    let ch = GroupChannel::new(db.clone(), def);

    let got = ch.get(&empty_request()).await.expect("get");
    let msg = got
        .fields
        .iter()
        .find(|(n, _)| n == "msg")
        .map(|(_, v)| v)
        .expect("msg member");
    let value = match msg {
        PvField::Structure(s) => s.get_field("value").cloned(),
        other => panic!("expected an NTScalar member structure, got {other:?}"),
    };
    match value {
        Some(PvField::Scalar(ScalarValue::String(s))) => assert_eq!(s, "hi"),
        other => panic!("long-string member must serve a scalar string, got {other:?}"),
    }
}

/// R18-26: a `+type:"plain"` long-string member's DESCRIPTOR and VALUE must
/// be the same type.
///
/// pvxs builds the plain leaf from `getChannelValueType`
/// (`addMembersForPlainType`, groupconfigprocessor.cpp:886-895), which is
/// `TypeCode::String` for a `DBR_CHAR` array with `format()=="String"`
/// (iocsource.cpp:635-636), and `getArrayValue` fills that same leaf by
/// collapsing the buffer at the NUL (:132-137). The port derived the two
/// independently: `52fe221b` taught the NT owner about long strings but the
/// plain arm's local `match nt_type` had no `LongString` case, so it fell to
/// `_ => Scalar(Byte)` while the read path still served `ScalarArray(bytes)` —
/// a descriptor a client cannot decode the value against.
#[tokio::test]
async fn r18_26_plain_long_string_member_descriptor_matches_value() {
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::DbFieldType;
    use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

    const JSON: &str = r#"{
        "TEST:grpplls": {
            "msg": { "+channel": "TEST:plls.VAL", "+type": "plain" }
        }
    }"#;

    let db = Arc::new(PvDatabase::new());
    db.add_record(
        "TEST:plls",
        Box::new(WaveformRecord::new(40, DbFieldType::Char)),
    )
    .await
    .unwrap();
    {
        let rec = db.get_record("TEST:plls").expect("record");
        rec.write().set_info("Q:form", "String");
    }
    db.put_pv("TEST:plls", EpicsValue::CharArray(b"hi\0".to_vec().into()))
        .await
        .expect("seed");

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grpplls")
        .cloned()
        .expect("grp registered");
    let ch = GroupChannel::new(db.clone(), def);

    // Descriptor: the bare leaf is a scalar string, not a byte scalar.
    let desc = ch.get_field().await.expect("get_field");
    let fields = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    let msg_desc = fields
        .iter()
        .find(|(n, _)| n == "msg")
        .map(|(_, d)| d)
        .expect("msg descriptor");
    assert_eq!(
        msg_desc,
        &FieldDesc::Scalar(ScalarType::String),
        "a plain long-string member's leaf is TypeCode::String"
    );

    // Value: the same type the descriptor advertises, NUL-collapsed.
    let got = ch.get(&empty_request()).await.expect("get");
    match find_field(&got, "msg") {
        Some(PvField::Scalar(ScalarValue::String(s))) => assert_eq!(s, "hi"),
        other => panic!("plain long-string member must serve a scalar string, got {other:?}"),
    }
}

/// A `+type:"plain"` CHAR waveform WITHOUT `info(Q:form,"String")` stays a
/// byte array on both surfaces — the tag is what selects the long-string view
/// (pvxs `getChannelValueType` requires `format()=="String"`), so the paired
/// leaf must not collapse every char array.
#[tokio::test]
async fn r18_26_plain_char_waveform_without_qform_stays_a_byte_array() {
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::DbFieldType;
    use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

    const JSON: &str = r#"{
        "TEST:grpplraw": {
            "raw": { "+channel": "TEST:plraw.VAL", "+type": "plain" }
        }
    }"#;

    let db = Arc::new(PvDatabase::new());
    db.add_record(
        "TEST:plraw",
        Box::new(WaveformRecord::new(40, DbFieldType::Char)),
    )
    .await
    .unwrap();
    db.put_pv("TEST:plraw", EpicsValue::CharArray(vec![1, 0, 3].into()))
        .await
        .expect("seed");

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grpplraw")
        .cloned()
        .expect("grp registered");
    let ch = GroupChannel::new(db.clone(), def);

    let desc = ch.get_field().await.expect("get_field");
    let fields = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    assert_eq!(
        fields.iter().find(|(n, _)| n == "raw").map(|(_, d)| d),
        Some(&FieldDesc::ScalarArray(ScalarType::Byte)),
        "no Q:form tag ⟹ the plain leaf is still a byte array"
    );

    let got = ch.get(&empty_request()).await.expect("get");
    match find_field(&got, "raw") {
        Some(PvField::ScalarArrayTyped(a)) => {
            assert_eq!(a.len(), 3, "the NUL is a value, not a stop")
        }
        other => panic!("expected a byte array, got {other:?}"),
    }
}

/// Build the NTScalar wrapper a real client sends for a `+type:"scalar"`
/// member — the group type advertises the wrapper, so a PUT carries
/// `member.value`, never a bare leaf (pvxs `IOCSource::put` reads
/// `node["value"]`, iocsource.cpp:590-593).
fn nt_scalar_put(value: PvField) -> PvField {
    let mut st = PvStructure::new("epics:nt/NTScalar:1.0");
    st.fields.push(("value".into(), value));
    PvField::Structure(st)
}

/// The NTEnum wrapper: the writable leaf is `value.index`
/// (`IOCSource::put`: `if(value.type()==TypeCode::Struct) value = value["index"]`).
fn nt_enum_put(index: i32) -> PvField {
    let mut inner = PvStructure::new("enum_t");
    inner
        .fields
        .push(("index".into(), PvField::Scalar(ScalarValue::Int(index))));
    let mut st = PvStructure::new("epics:nt/NTEnum:1.0");
    st.fields.push(("value".into(), PvField::Structure(inner)));
    PvField::Structure(st)
}

/// R17-35: a `+type:"scalar"` member is advertised as an NTScalar/NTEnum
/// STRUCTURE, so the client PUTs that wrapper. `convert_member_value` must
/// de-reference the wrapper's `value` leaf (and, for NTEnum, `value.index`)
/// exactly as pvxs `IOCSource::put` does before converting to the backing
/// DBF (iocsource.cpp:576-610). Pre-fix the wrapper itself reached
/// `pv_field_to_epics`, which cannot convert a Structure — so EVERY
/// scalar-mapped member PUT was rejected with "value is not convertible to
/// backing field", numeric and string alike.
///
/// Both group paths (atomic and non-atomic) go through the same converter;
/// run the case on both so neither can regress alone.
#[tokio::test]
async fn r17_35_group_scalar_member_put_derefs_the_nt_wrapper() {
    use epics_base_rs::server::records::ao::AoRecord;
    use epics_base_rs::server::records::mbbo::MbboRecord;
    use epics_base_rs::server::records::stringout::StringoutRecord;

    for atomic in [true, false] {
        let json = format!(
            r#"{{
                "TEST:grpsc": {{
                    "+atomic": {atomic},
                    "num": {{ "+channel": "TEST:sc_ao.VAL",  "+type": "scalar", "+putorder": 0 }},
                    "txt": {{ "+channel": "TEST:sc_so.VAL",  "+type": "scalar", "+putorder": 1 }},
                    "sel": {{ "+channel": "TEST:sc_mb.VAL",  "+type": "scalar", "+putorder": 2 }}
                }}
            }}"#
        );

        let db = Arc::new(PvDatabase::new());
        db.add_record("TEST:sc_ao", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("TEST:sc_so", Box::new(StringoutRecord::new("")))
            .await
            .unwrap();
        // The state table is what MAKES this an enum member: C's `cvt_dbaddr`
        // (mbboRecord.c:300-312) degenerates a stateless mbbo's VAL to
        // DBF_USHORT, and pvxs would then advertise it as an NTScalar long, not
        // an NTEnum — there would be no `value.index` to deref. Two states, so
        // the member under test is the one the test is named for.
        let mut mb = MbboRecord::new(0);
        mb.zrst = "zero".into();
        mb.onst = "one".into();
        db.add_record("TEST:sc_mb", Box::new(mb)).await.unwrap();

        let provider = Arc::new(BridgeProvider::new(db.clone()));
        provider.load_group_config(&json).expect("load");
        let def = provider
            .groups()
            .get("TEST:grpsc")
            .cloned()
            .expect("grp registered");
        let ch = GroupChannel::new(db.clone(), def);

        let mut put = PvStructure::new("structure");
        put.fields.push((
            "num".into(),
            nt_scalar_put(PvField::Scalar(ScalarValue::Double(2.5))),
        ));
        put.fields.push((
            "txt".into(),
            nt_scalar_put(PvField::Scalar(ScalarValue::String("hello".into()))),
        ));
        put.fields.push(("sel".into(), nt_enum_put(1)));
        ch.put(&put)
            .await
            .unwrap_or_else(|e| panic!("atomic={atomic}: scalar-member PUT rejected: {e}"));

        assert_eq!(
            db.get_pv("TEST:sc_ao.VAL").unwrap(),
            EpicsValue::Double(2.5),
            "atomic={atomic}: numeric scalar member must write the value leaf"
        );
        assert_eq!(
            db.get_pv("TEST:sc_so.VAL").unwrap(),
            EpicsValue::String("hello".into()),
            "atomic={atomic}: string scalar member must write the value leaf"
        );
        assert_eq!(
            db.get_pv("TEST:sc_mb.VAL").unwrap(),
            EpicsValue::Enum(1),
            "atomic={atomic}: enum scalar member must write value.index"
        );
    }
}

/// R17-35, `+type:"plain"` arm: a plain member's node IS the leaf (pvxs
/// `IOCSource::put`: `case Plain: value = node;`), so the de-reference
/// above must NOT be applied to it. Guards the fix against over-unwrapping
/// — a bare scalar for a plain member still writes.
#[tokio::test]
async fn r17_35_plain_member_put_is_not_unwrapped() {
    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider.groups().get("TEST:grp").cloned().expect("grp");
    let ch = GroupChannel::new(db.clone(), def);

    let mut put = PvStructure::new("structure");
    put.fields
        .push(("level".into(), PvField::Scalar(ScalarValue::Double(7.5))));
    ch.put(&put).await.expect("plain member PUT");

    assert_eq!(
        db.get_pv("TEST:level.VAL").unwrap(),
        EpicsValue::Double(7.5)
    );
}

/// R17-35 + R17-31 (group PUT half): with the wrapper de-referenced, a
/// string PUT to a `Q:form,"String"` `DBF_CHAR` waveform member reaches the
/// long-string path — pvxs `putLongString`: `dbPut(DBR_CHAR, str,
/// strlen+1)` (iocsource.cpp:603-604), i.e. the NUL-terminated char image,
/// not a parse of the string as one integer. This case was unreachable
/// while every scalar-member PUT was rejected, which is why R17-31 could
/// only cover the group GET.
#[tokio::test]
async fn r17_35_group_long_string_member_put_writes_char_image() {
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::DbFieldType;

    const JSON: &str = r#"{
        "TEST:grpls": {
            "msg": { "+channel": "TEST:lstrwf.VAL", "+type": "scalar", "+putorder": 0 }
        }
    }"#;

    let db = Arc::new(PvDatabase::new());
    db.add_record(
        "TEST:lstrwf",
        Box::new(WaveformRecord::new(40, DbFieldType::Char)),
    )
    .await
    .unwrap();
    {
        let rec = db.get_record("TEST:lstrwf").expect("record");
        rec.write().set_info("Q:form", "String");
    }

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(JSON).expect("load");
    let def = provider.groups().get("TEST:grpls").cloned().expect("grp");
    let ch = GroupChannel::new(db.clone(), def);

    let mut put = PvStructure::new("structure");
    put.fields.push((
        "msg".into(),
        nt_scalar_put(PvField::Scalar(ScalarValue::String("hello".into()))),
    ));
    ch.put(&put).await.expect("long-string member PUT");

    assert_eq!(
        db.get_pv("TEST:lstrwf.VAL").unwrap(),
        EpicsValue::CharArray(b"hello\0".to_vec().into()),
        "long-string member PUT must write the NUL-terminated char image"
    );

    // …and the member reads back through the same long-string view.
    let got = ch.get(&empty_request()).await.expect("get");
    let msg = got
        .fields
        .iter()
        .find(|(n, _)| n == "msg")
        .map(|(_, v)| v)
        .expect("msg member");
    match msg {
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(ScalarValue::String(s))) => assert_eq!(s, "hello"),
            other => panic!("expected a scalar string, got {other:?}"),
        },
        other => panic!("expected an NTScalar member structure, got {other:?}"),
    }
}

/// Delivery-keeps-up regression for the doc §9.14 starvation defect
/// (host-scale stand-in — the measured starvation itself is target-only):
/// a subscribed 20-member group flooding value posts must not stall an
/// unrelated single-record monitor's delivery. Pre-fix, the group monitor
/// spawned ~2 forwarder tasks per member onto the shared callback pool, so
/// the flood put O(members) task wakes per tick between the scalar
/// monitor's events (16.9 s stalls on target); with the shared drain the
/// group costs O(1) wakes per tick, and both monitors — the group created
/// through the provider so it rides the provider's shared pump, the scalar
/// on `qsrvSingle` as served — keep delivering with bounded latency while
/// the flood runs.
#[tokio::test]
async fn group_flood_does_not_stall_scalar_monitor_delivery() {
    use epics_base_rs::server::recgbl::EventMask;
    use epics_bridge_rs::qsrv::AnyChannel;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    use epics_pva_rs::server_native::source::ChannelSource;
    use std::sync::atomic::{AtomicBool, Ordering};

    let db = Arc::new(PvDatabase::new());
    let mut members = String::new();
    for i in 0..20 {
        let rec = format!("TEST:fm{i:02}");
        db.add_record(&rec, Box::new(AiRecord::new(f64::from(i))))
            .await
            .unwrap();
        if i > 0 {
            members.push(',');
        }
        members.push_str(&format!(
            r#""f{i:02}": {{"+type": "plain", "+channel": "{rec}.VAL"}}"#
        ));
    }
    db.add_record("TEST:flood_scalar", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(&format!(r#"{{ "TEST:floodgrp": {{ {members} }} }}"#))
        .expect("20-member group loads");

    // The group monitor through the provider, so it registers with the
    // provider's shared GroupPump — the as-deployed wiring.
    let group_ch = match provider
        .create_channel_for(b"TEST:floodgrp", "u", "h")
        .await
        .expect("group channel")
    {
        AnyChannel::Group(ch) => ch,
        other => panic!("expected a group channel, got {:?}", other.channel_name()),
    };
    let mut group_mon = group_ch.create_monitor().await.expect("group monitor");
    group_mon.start().await.expect("group monitor starts");

    let mut scalar_mon = epics_pva_rs::server::PvDatabaseSource::new(db.clone())
        .subscribe(b"TEST:flood_scalar")
        .await
        .expect("scalar monitor");

    // Flood every group member from a concurrent task until told to stop,
    // yielding per round so the current-thread runtime interleaves it with
    // the drain, the monitors and the assertions below.
    let stop = Arc::new(AtomicBool::new(false));
    let flood = {
        let db = db.clone();
        let stop = stop.clone();
        tokio::spawn(async move {
            let mut rounds: u32 = 0;
            while !stop.load(Ordering::Relaxed) {
                for i in 0..20 {
                    let rec = db
                        .get_record(format!("TEST:fm{i:02}"))
                        .expect("member record");
                    rec.write()
                        .notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
                }
                rounds += 1;
                tokio::task::yield_now().await;
            }
            rounds
        })
    };

    // While the flood runs: every scalar post must be delivered within a
    // bounded window, five times in a row.
    for round in 0..5 {
        {
            let rec = db.get_record("TEST:flood_scalar").expect("scalar record");
            rec.write()
                .notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
        }
        tokio::time::timeout(fact_budget::FACT_BUDGET, scalar_mon.recv())
            .await
            .unwrap_or_else(|_| {
                panic!("scalar delivery stalled under the group flood (round {round})")
            })
            .expect("scalar update");
    }

    // The flooded group's own stream flows too (coalesced, not wedged).
    tokio::time::timeout(fact_budget::FACT_BUDGET, group_mon.poll())
        .await
        .expect("group delivery keeps up under its own flood")
        .expect("assembled group update");

    stop.store(true, Ordering::Relaxed);
    let rounds = flood.await.expect("flood task");
    assert!(rounds > 0, "the flood actually ran");

    group_mon.stop().await;
}

/// pvxs pushes the built-in `record` Struct onto `groupMembersToAdd`
/// BEFORE `addTemplatesForDefinedFields` and appends the vector in that
/// order (`groupconfigprocessor.cpp:502-519`), so `record` is member 0 of
/// every group: `record._options.queueSize` is bit 3, `atomic` is bit 4,
/// and the user members follow. The port appended `record` after the
/// member loop, which moved every user member's bit index and changed the
/// FIELD_DESC bytes emitted for the same group definition.
#[tokio::test]
async fn group_carries_the_record_branch_as_member_zero() {
    use epics_pva_rs::pvdata::FieldDesc;
    use epics_pva_rs::pvdata::encode::marked_changed_bitset;

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let def = provider
        .groups()
        .get("TEST:grp")
        .cloned()
        .expect("registered");
    let ch = GroupChannel::new(db, def);

    let desc = ch.get_field().await.expect("get_field");
    let root = match &desc {
        FieldDesc::Structure { fields, .. } => fields,
        other => panic!("group descriptor must be a structure, got {other:?}"),
    };
    assert_eq!(
        root.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(),
        vec!["record", "level", "count"],
        "pvxs orders the built-in `record` branch ahead of the members"
    );

    let bit = |path: &str| {
        marked_changed_bitset(&desc, &[path.to_string()])
            .iter()
            .collect::<Vec<_>>()
    };
    assert_eq!(bit("record._options.queueSize"), vec![3]);
    assert_eq!(bit("record._options.atomic"), vec![4]);
    assert_eq!(bit("level"), vec![5]);
    assert_eq!(bit("count"), vec![6]);

    // The GET value is composed by a different function; it must place the
    // branch identically or the descriptor and the payload disagree.
    let value = ch.get(&empty_request()).await.expect("get");
    assert_eq!(
        value
            .fields
            .iter()
            .map(|(n, _)| n.as_str())
            .collect::<Vec<_>>(),
        vec!["record", "level", "count"],
    );
}

/// A group MONITOR seed must MARK `record._options.queueSize`, not merely
/// carry its value: pvxs assigns it into `currentValue` in `onSubscribe`
/// (`groupsource.cpp:401-405`), and `subscriptionPost` posts the clone
/// with the marks still set and only then `unmark()`s (`:279-281`), so the
/// first update encodes the negotiated depth. `read_marks` builds its path
/// list from the group's members, and `queueSize` is in none of them.
#[tokio::test]
async fn group_monitor_seed_marks_the_negotiated_queue_size() {
    use epics_bridge_rs::qsrv::QsrvPvStore;
    use epics_pva_rs::server_native::MonitorOptions;
    use epics_pva_rs::server_native::source::{AccessGate, ChannelContext, ChannelSource};

    let db = make_db().await;
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP_JSON).expect("load");
    let store = QsrvPvStore::new(
        epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
        provider,
    );
    let checked = AccessGate::open()
        .check("TEST:grp", "host1", "alice", "anonymous", "")
        .await;
    let ctx = ChannelContext {
        peer: "127.0.0.1:5075".parse().unwrap(),
        creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
            account: "alice".into(),
            method: "anonymous".into(),
            host: "host1".into(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: None,
        log: Default::default(),
    };
    let seed = store
        .subscribe_seeded(checked, ctx, MonitorOptions::default())
        .await
        .expect("group monitor opens")
        .expect("group monitor subscribes");
    let marked = first_update(seed)
        .await
        .marked
        .expect("a group seed frames by what it assigned")
        .into_vec();
    for path in ["record._options.queueSize", "record._options.atomic"] {
        assert!(
            marked.iter().any(|p| p == path),
            "{path} must be marked on the seed, got {marked:?}"
        );
    }
}

/// A group named by one record's info(Q:group) alone, with the relative
/// `"+channel":"VAL"` pvxs prefixes with the record name. softIocPVX 1.5.3
/// creates it, and after `pvxput LZ:O world` serves `txt.value string =
/// "world"`. The port refused it with "Invalid PV: VAL".
#[tokio::test]
async fn a_single_info_group_fragment_resolves_its_relative_channel() {
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(lso, "LZ:O") {
                field(SIZV, "64")
                info(Q:group, {"LZ:G":{"txt":{"+channel":"VAL"}}})
            }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = BridgeProvider::new(db.clone());
    let json = db
        .get_record("LZ:O")
        .unwrap()
        .read()
        .get_info("Q:group")
        .map(str::to_string)
        .unwrap();
    provider.load_info_group(b"LZ:O", &json).expect("load");
    assert_eq!(provider.process_groups().await, 1);

    db.put_pv("LZ:O", EpicsValue::String("world".into()))
        .await
        .unwrap();
    let def = provider.groups().get("LZ:G").cloned().expect("LZ:G");
    let got = GroupChannel::new(db, def)
        .get(&empty_request())
        .await
        .expect("get");
    let Some(PvField::Structure(txt)) = got.get_field("txt") else {
        panic!("no txt in {got:?}");
    };
    assert_eq!(
        txt.get_field("value"),
        Some(&PvField::Scalar(ScalarValue::String("world".into())))
    );
}

/// `$` text members, against `softIocPVX` 1.5.3 over
/// `record(lso,"LZ:F"){field(SIZV,"64") info(Q:form,"String")}` and
/// `record(calcout,"LZ:C"){field(INPA,"LZ:J")}`. `GZ` (`LZ:F.VAL$` as a
/// plain `fp` and a scalar `fs`) answers `pvxget GZ` after `pvxput LZ:F
/// world` with `fp string = "world"`, `fs.value string = "world"`, and
/// `pvxmonitor GZ` over `pvxput LZ:F again` posts `fp = "again"`, then
/// `fs.value = "again"` with `fs.timeStamp`. A group on `LZ:C.INPA$` prints
/// `Error Group not created: Link fields not allowed in this context`.
#[tokio::test]
async fn a_dollar_text_member_serves_what_softiocpvx_serves() {
    use epics_bridge_rs::qsrv::channel::BridgeChannel;
    use epics_bridge_rs::qsrv::group::GroupMonitor;
    use epics_bridge_rs::qsrv::provider::PvaMonitor;
    use std::time::Duration;

    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"
            record(lso, "LZ:F") { field(SIZV, "64") info(Q:form, "String") }
            record(lsi, "LZ:J") { field(SIZV, "64") }
            record(calcout, "LZ:C") { field(INPA, "LZ:J") }
            "#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{
                "GZ": {
                    "fp": { "+channel": "LZ:F.VAL$", "+type": "plain" },
                    "fs": { "+channel": "LZ:F.VAL$" }
                },
                "GL": { "lp": { "+channel": "LZ:C.INPA$", "+type": "plain" } }
            }"#,
        )
        .expect("load");
    assert_eq!(provider.process_groups().await, 1, "GL is not created");

    let writer = BridgeChannel::new(db.clone(), b"LZ:F").await.expect("LZ:F");
    let put = |t: &'static str| {
        let writer = &writer;
        async move {
            let mut put = PvStructure::new("epics:nt/NTScalar:1.0");
            put.fields.push((
                "value".into(),
                PvField::Scalar(ScalarValue::String(t.into())),
            ));
            writer.put(&put).await.expect("put");
        }
    };
    let text = |t: &str| PvField::Scalar(ScalarValue::String(t.into()));
    let member = |s: &PvStructure, path: &str| -> PvField {
        let (head, tail) = path.split_once('.').unwrap_or((path, ""));
        let field = s.get_field(head).cloned().expect(head);
        match (field, tail) {
            (field, "") => field,
            (PvField::Structure(inner), tail) => inner.get_field(tail).cloned().expect(tail),
            (other, _) => panic!("{path}: {other:?}"),
        }
    };

    put("world").await;
    let def = provider.groups().get("GZ").cloned().expect("GZ");
    let got = GroupChannel::new(db.clone(), def.clone())
        .get(&empty_request())
        .await
        .expect("get");
    assert_eq!(member(&got, "fp"), text("world"));
    assert_eq!(member(&got, "fs.value"), text("world"));

    let mut mon = GroupMonitor::new(db.clone(), def);
    start_seeded(&mut mon, &db).await;
    put("again").await;
    let want = ["fp", "fs.timeStamp", "fs.value"];
    let mut posted: Vec<(String, PvField)> = Vec::new();
    let deadline = tokio::time::Instant::from_std(epics_base_rs::runtime::time::deadline_from_now(
        fact_budget::FACT_BUDGET,
    ));
    while !want.iter().all(|w| posted.iter().any(|(p, _)| p == w)) {
        let ev = tokio::time::timeout_at(deadline, mon.poll())
            .await
            .unwrap_or_else(|_| panic!("the put posted {posted:?}, not all of {want:?}"))
            .expect("the monitor stays open");
        for path in ev.marked.clone().unwrap_or_default() {
            posted.push((path.clone(), member(&ev.value, &path)));
        }
    }
    // absence-window: a further post of the put lands within 300 ms.
    while let Ok(Some(ev)) = tokio::time::timeout(Duration::from_millis(300), mon.poll()).await {
        for path in ev.marked.clone().unwrap_or_default() {
            posted.push((path.clone(), member(&ev.value, &path)));
        }
    }
    mon.stop().await;
    posted.sort_by(|a, b| a.0.cmp(&b.0));
    let paths: Vec<&str> = posted.iter().map(|(p, _)| p.as_str()).collect();
    assert_eq!(paths, ["fp", "fs.timeStamp", "fs.value"]);
    assert_eq!(posted[0].1, text("again"));
    assert_eq!(posted[2].1, text("again"));
}

/// A `$` member with an `arr` slice reads as a single-record one does:
/// `softIocPVX` 1.5.3 over `record(stringin,"FS"){field(VAL,"hello")}` and
/// this group answers `pvxget FG` with `t.value` and `p` both
/// `int8_t[] = {3}[101, 108, 0]`.
#[tokio::test]
async fn a_dollar_arr_member_serves_what_softiocpvx_serves() {
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"record(stringin, "FS") { field(VAL, "hello") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{"FG":{
                "t":{"+channel":"FS.VAL${\"arr\":{\"s\":1,\"e\":3}}"},
                "p":{"+channel":"FS.VAL${\"arr\":{\"s\":1,\"e\":3}}","+type":"plain"}
            }}"#,
        )
        .expect("load");
    assert_eq!(provider.process_groups().await, 1);
    let def = provider.groups().get("FG").cloned().expect("FG");
    let got = GroupChannel::new(db.clone(), def)
        .get(&empty_request())
        .await
        .expect("get");
    let want = epics_bridge_rs::convert::epics_to_pv_field(&EpicsValue::CharArray(
        b"el\0".to_vec().into(),
    ));
    let Some(PvField::Structure(t)) = got.get_field("t") else {
        panic!("{got:?}");
    };
    assert_eq!(t.get_field("value"), Some(&want));
    assert_eq!(got.get_field("p"), Some(&want));
}

/// An NT scalar member on a link-backed field (`CALC.A`) serves the units
/// and precision of its link's target, as the field's own channel does, in
/// an atomic and a non-atomic group, beside meta and plain members of the
/// same record, whose reads serve no link-backed metadata.
#[tokio::test]
async fn a_link_backed_member_serves_its_link_target_s_metadata() {
    use epics_bridge_rs::qsrv::channel::BridgeChannel;

    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"
            record(ai, "LB:src") { field(EGU, "mm") field(PREC, "3") }
            record(calc, "LB:c") { field(INPA, "LB:src") field(CALC, "A") field(EGU, "V") }
            "#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let display = |s: &PvStructure, member: &str| match find_field(s, member) {
        Some(PvField::Structure(m)) => match find_field(m, "display") {
            Some(PvField::Structure(d)) => format!("{:?}", d),
            other => panic!("{member} carries no display: {other:?}"),
        },
        other => panic!("no member {member}: {other:?}"),
    };
    let single = BridgeChannel::new(db.clone(), b"LB:c.A")
        .await
        .expect("LB:c.A")
        .get(&empty_request())
        .await
        .expect("single get");
    let Some(PvField::Structure(want)) = find_field(&single, "display").cloned() else {
        panic!("LB:c.A carries no display");
    };
    assert!(format!("{want:?}").contains("\"mm\""), "{want:?}");

    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{
                "LB:G":  { "+atomic": true,
                           "a": { "+channel": "LB:c.A" },
                           "m": { "+channel": "LB:c", "+type": "meta" },
                           "v": { "+channel": "LB:c.VAL", "+type": "plain" } },
                "LB:GN": { "+atomic": false,
                           "a": { "+channel": "LB:c.A" },
                           "m": { "+channel": "LB:c", "+type": "meta" },
                           "v": { "+channel": "LB:c.VAL", "+type": "plain" } }
            }"#,
        )
        .expect("load");
    assert_eq!(provider.process_groups().await, 2);
    for name in ["LB:G", "LB:GN"] {
        let def = provider.groups().get(name).cloned().expect("registered");
        let got = GroupChannel::new(db.clone(), def)
            .get(&empty_request())
            .await
            .expect("group get");
        assert_eq!(display(&got, "a"), format!("{want:?}"), "{name}");
    }
}

/// A link-backed member whose record is missing at the channel's first read
/// serves its link target's metadata once the record is there, in an atomic
/// and a non-atomic group.
#[tokio::test]
async fn a_link_backed_member_added_after_the_first_read_serves_its_metadata() {
    use epics_base_rs::server::records::calc::CalcRecord;

    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(
            r#"
            record(ai, "LA:src") { field(EGU, "mm") field(PREC, "3") }
            record(calc, "LA:c") { field(INPA, "LA:src") field(CALC, "A") }
            "#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{
                "LA:G":  { "+atomic": true,  "a": { "+channel": "LA:c.A" } },
                "LA:GN": { "+atomic": false, "a": { "+channel": "LA:c.A" } }
            }"#,
        )
        .expect("load");
    assert_eq!(provider.process_groups().await, 2);
    let groups: Vec<(&str, GroupChannel)> = ["LA:G", "LA:GN"]
        .into_iter()
        .map(|name| {
            let def = provider.groups().get(name).cloned().expect("registered");
            (name, GroupChannel::new(db.clone(), def))
        })
        .collect();

    assert!(db.remove_record("LA:c").await);
    for (_, group) in &groups {
        let _ = group.get(&empty_request()).await;
    }
    db.add_record("LA:c", Box::new(CalcRecord::new("A")))
        .await
        .unwrap();
    db.put_record_field_from_ca("LA:c", "INPA", EpicsValue::String("LA:src".into()))
        .await
        .unwrap();

    for (name, group) in &groups {
        let got = group.get(&empty_request()).await.expect("group get");
        let Some(PvField::Structure(a)) = find_field(&got, "a") else {
            panic!("{name}: no member a");
        };
        let Some(PvField::Structure(display)) = find_field(a, "display") else {
            panic!("{name}: a carries no display");
        };
        assert!(
            format!("{display:?}").contains("\"mm\""),
            "{name}: {display:?}"
        );
    }
}
