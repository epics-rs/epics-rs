//! The server-wide QSRV group drain — the port of pvxs's single
//! `"qsrvGroup"` event pump (`ioc/groupsource.cpp:72-96`).
//!
//! # Why one drain
//!
//! Upstream starts ONE `db_start_events(.., "qsrvGroup", ..)` thread per
//! `GroupSource`; every member subscription of every group is a callback on
//! that thread, which locks the trigger set, refreshes the group's
//! `currentValue` and posts the coalesced update
//! (`groupsource.cpp:307-353`). The pre-drain Rust shape instead spawned
//! ~2 forwarder tasks per member onto the shared Medium-band callback pool;
//! a 20-member group at a 10 Hz posting rate put ~400 task wakes/second on
//! the band every other PV's monitor delivery uses, collapsing group
//! delivery to ~0.35 Hz and stalling an unrelated scalar monitor for up to
//! 16.9 s on the RTEMS target. Here every member subscription of every
//! group attaches to the pump's one `event_user`
//! ([`DbEventSource`]), whose one drain thread assembles the atomic
//! snapshot and posts the group update into the subscription's update ring.
//! A scan pass over many members wakes that thread once while it is busy.
//!
//! # Why the drain is a dedicated thread, not a pool task
//!
//! Upstream's pump IS a thread — `db_start_events` creates it — and the
//! first landing of this module learned why the hard way. It spawned the
//! drain with `runtime::task::spawn`, which on the exec backend is a task
//! on the Medium callback band: one cooperative worker, released only when
//! a task's poll RETURNS, and the drain's poll returned only when every
//! member queue was empty. On the target the `.1 second` scans (EPICS 66,
//! above cbMedium's 64) refilled the member queues faster than the drain
//! emptied them, so that poll never returned: the band's only worker never
//! ran another Medium task (all per-PV monitor forwarding dead) and never
//! slept (SCHED_FIFO 64 busy on a single core — every thread below it
//! starved, protocol echo included). One group subscription wedged the
//! whole server, permanently. A dedicated thread removes the failure class:
//! the drain parks on its own stack, occupies no shared worker, and runs
//! BELOW the connection threads so even a saturated drain cannot preempt
//! protocol traffic — see [`QSRV_GROUP_PUMP_PRIORITY`].
//!
//! # Invariant
//!
//! * MUST: only the drain consumes member subscription events and posts
//!   group monitor updates; a member event MUST NOT spawn or wake a
//!   per-member pool task.
//! * MUST: the drain exists exactly while a member subscription does
//!   (each [`DbAttachment`] holds it), so no group subscription means no
//!   drain thread.
//! * MUST: a group subscription's update ring stays open while its
//!   [`GroupMonitor`] holds the [`GroupDelivery`], so a quiet group parks
//!   instead of ending (pvxs keeps an all-const subscription open until
//!   the client cancels, `groupsource.cpp:241-298`).
//!
//! # Update ring (per subscription, C monitor semantics)
//!
//! The drain posts assembled updates into the subscription's
//! [`MonitorRing`](epics_pva_rs::server_native::MonitorRing), bounded by
//! the negotiated `queueSize`: while room remains distinct updates append;
//! once full two neighbours that mark no leaf in common become one, or else the
//! newest joins the tail, value newest-wins and marked leaf sets unioned
//! (pvxs's monitor FIFO squash). A post never blocks, so one slow subscriber
//! cannot stall the drain for other groups.

// RTEMS-EXEC-MODEL-ALLOW(11): checked - these run and pass in the exec-backend
// suite.

use std::collections::BTreeSet;
use std::sync::Arc;

use epics_base_rs::runtime::task::{StackSizeClass, ThreadPriority};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::char_view::DollarView;
use epics_base_rs::server::database::db_access::{DbAttachment, DbEventSource, EventDelivery};
use epics_base_rs::server::database::filters::FilterChain;
use epics_base_rs::server::pv::{MonitorEvent, SubscribeRefused};
use epics_base_rs::server::recgbl::EventMask as DbeMask;
use epics_base_rs::server::snapshot::PropertySupport;
use epics_pva_rs::pvdata::PvField;
use epics_pva_rs::server_native::{MonitorOutbox, MonitorUpdate, PostValue};

use super::group::{EventMarks, GroupChannel, GroupMonitor, KeptValue, MemberEventKind, WHOLE};
use super::group_config::GroupPvDef;
use super::pvif::FieldMapping;
use crate::error::BridgeError;

/// The EPICS priority of the `qsrvGroup` drain thread — deliberately ONE
/// BELOW the PVA connection threads, where pvxs puts its pump one ABOVE.
///
/// pvxs starts the pump with `db_start_events(.., "qsrvGroup", ..,
/// epicsThreadPriorityCAServerLow - 1)` (`ioc/groupsource.cpp:96`) = 19 on
/// the ladder this workspace already copied its PVA numbers from: the
/// blocking driver's connection threads sit at `CAServerLow - 2` = 18
/// (`PVA_SERVER_PRIORITY`, `server_native/blocking.rs`) and its UDP search
/// responder at `CAServerLow - 4` = 16. Taking upstream's 19 literally
/// would put the drain ABOVE the connection threads, and the §9.15
/// regression measured exactly what a drain above the protocol threads
/// does to a single-core SCHED_FIFO target when it saturates: echo
/// unanswered, fresh clients timing out, delivery dead server-wide. Per
/// event this drain also does strictly more work than upstream's pump
/// callback budgeted for that slot (a full atomic `read_group` of every
/// member). So the deviation: 17 keeps the pump above the SEARCH responder
/// (preserving pvxs's drain > search ordering — a discovery storm must not
/// starve group delivery) but below established connections, so a
/// saturated drain degrades group update latency (member queues coalesce,
/// newest-wins) instead of protocol liveness.
const QSRV_GROUP_PUMP_PRIORITY: ThreadPriority = ThreadPriority::Custom(17);

/// One group subscription's state on the drain: what every member event
/// of that subscription needs to assemble and post the group.
pub(crate) struct GroupDelivery {
    def: GroupPvDef,
    group_channel: GroupChannel,
    updates: MonitorOutbox<MonitorUpdate>,
    /// Touched by the drain alone once the members are enabled.
    unposted: parking_lot::Mutex<Unposted>,
}

/// pvxs's `currentValue` of the subscription (`groupsource.cpp:243-280`).
///
/// MUST: a leaf is marked only together with the value it was read with, and
/// a post reads no record. Marks filled from the live records at the post
/// would run ahead of events that still wait in their queues.
struct Unposted {
    /// C `hadValueEvent` / `hadPropertyEvent` per member, a member with no
    /// such subscription starting seen (`fieldsubscriptionctx.h:51-54`);
    /// `None` once all are, C `eventsPrimed`: nothing is posted before.
    unprimed: Option<Vec<[bool; 2]>>,
    kept: KeptValue,
    /// The leaves assigned since the last post. At first what `onSubscribe`
    /// assigns before any event: the two `record._options` leaves and each
    /// member's assigned leaves (`:401-424`).
    marked: BTreeSet<String>,
}

impl Unposted {
    fn saw(&mut self, member_index: usize, kind: MemberEventKind) {
        let Some(seen) = &mut self.unprimed else {
            return;
        };
        if let Some(seen) = seen.get_mut(member_index) {
            seen[kind as usize] = true;
        }
        if seen.iter().all(|s| s[0] && s[1]) {
            self.unprimed = None;
        }
    }
}

impl GroupDelivery {
    /// Reads the group once, so it is made before the first member is
    /// subscribed: every later change comes by an event.
    pub(crate) fn new(
        def: GroupPvDef,
        group_channel: GroupChannel,
        updates: MonitorOutbox<MonitorUpdate>,
    ) -> Self {
        let mut marked = BTreeSet::from([
            "record._options.queueSize".to_string(),
            "record._options.atomic".to_string(),
        ]);
        let (kept, unread) = group_channel.read_kept();
        let seen: Vec<_> = def
            .channels
            .iter()
            .enumerate()
            .map(|(idx, m)| {
                let value = m.has_channel();
                let assigned = value || m.def.mapping == FieldMapping::Const;
                if assigned && kept.support(idx).is_some() {
                    marked.extend(super::pvif::assigned_leaf_paths(
                        &m.def.field_name,
                        m.def.mapping,
                        m.is_value_field(),
                    ));
                }
                let property =
                    value && matches!(m.def.mapping, FieldMapping::Scalar | FieldMapping::Meta);
                [!value, !property]
            })
            .collect();
        let PvField::Structure(seed) = &**kept.value() else {
            unreachable!("a group's value is a structure");
        };
        let marked = super::pvif::narrow_enum_value_leaves(marked.into_iter().collect(), seed);
        let delivery = Self {
            def,
            group_channel,
            updates,
            unposted: parking_lot::Mutex::new(Unposted {
                unprimed: Some(seen),
                kept,
                marked: marked.into_iter().collect(),
            }),
        };
        for (idx, e) in &unread {
            delivery.unread(*idx, e);
        }
        delivery
    }

    /// A member subscription that was not made, so the first post does not
    /// wait for it.
    pub(crate) fn not_subscribed(&self, member_index: usize, kind: MemberEventKind) {
        self.unposted.lock().saw(member_index, kind);
    }

    /// Assign what a member event brings and post the marked leaves, pvxs
    /// `subscriptionValueCallback` / `subscriptionPost`
    /// (`groupsource.cpp:250-353`). `log` serves the event's own member.
    fn refresh(
        &self,
        member_index: usize,
        kind: MemberEventKind,
        mut targets: Vec<(usize, DbeMask)>,
        log: Option<&MonitorEvent>,
    ) {
        let channels = &self.def.channels;
        {
            let unposted = self.unposted.lock();
            targets.retain_mut(|(idx, change)| {
                let props = unposted.kept.support(*idx).unwrap_or_else(|| {
                    *change = WHOLE;
                    PropertySupport::NONE
                });
                let mapping = channels[*idx].def.mapping;
                !super::pvif::change_leaves(mapping, *change, props).is_empty()
            });
        }
        let read = self.group_channel.read_targets(member_index, &targets, log);
        let mut marks = EventMarks::default();
        let mut unposted = self.unposted.lock();
        let unposted = &mut *unposted;
        unposted.saw(member_index, kind);
        for ((idx, change), read) in targets.into_iter().zip(read) {
            match read {
                Ok(read) => {
                    let (updates, group) = (&self.updates, &self.group_channel);
                    (unposted.kept).take(updates, group, idx, read, change, &mut marks);
                }
                Err(e) => {
                    unposted.kept.missed(idx);
                    self.unread(idx, &e);
                }
            }
        }
        if unposted.unprimed.is_some() {
            unposted.marked.extend(marks.paths);
            return;
        }
        if marks.paths.is_empty() && unposted.marked.is_empty() {
            return;
        }
        let value = if unposted.marked.is_empty() {
            PostValue::Shared(unposted.kept.share(&marks))
        } else {
            unposted.marked.extend(marks.paths);
            marks.paths = std::mem::take(&mut unposted.marked).into_iter().collect();
            // The first is complete, and stays so: the ring cuts down only what
            // shares the kept value.
            PostValue::Owned(PvField::clone(unposted.kept.value()))
        };
        // A consumer gone mid-teardown refuses the post; its monitor's drop
        // detaches the members.
        self.updates.post(
            MonitorUpdate {
                value,
                marked: Some(marks.paths.into()),
                type_changed: false,
                rights_changed: false,
                overrun: Vec::new(),
            },
            false,
        );
    }

    fn unread(&self, idx: usize, error: &BridgeError) {
        tracing::warn!(
            group = %self.def.name,
            member = %self.def.channels[idx].def.field_name,
            error = %error,
            "qsrv group drain: member read failed; it keeps its last value"
        );
    }
}

/// One member subscription's delivery: its group subscription, which
/// member it belongs to and whether it is the value or property channel.
pub(crate) struct MemberDelivery {
    pub(crate) group: Arc<GroupDelivery>,
    pub(crate) member_index: usize,
    pub(crate) kind: MemberEventKind,
}

impl EventDelivery for MemberDelivery {
    /// One member event, end to end, on the drain, as pvxs runs it on its
    /// `qsrvGroup` thread per callback (`groupsource.cpp:307-385`).
    async fn deliver(&self, event: MonitorEvent) {
        let group = &*self.group;
        // A value event serves its own member from the log; a property
        // event reads only metadata (`:338-340`, `:375-377`).
        let (targets, log) = match self.kind {
            MemberEventKind::Value => (
                GroupMonitor::value_event_targets(&group.def, self.member_index, event.mask()),
                Some(&event),
            ),
            MemberEventKind::Property => (
                GroupMonitor::property_event_targets(self.member_index),
                None,
            ),
        };
        group.refresh(self.member_index, self.kind, targets, log);
    }
}

/// The server-wide group drain. One per `BridgeProvider` (== one per
/// served IOC database — C's one `GroupSource` per server); every member
/// subscription of every group attaches here.
pub(crate) struct GroupPump {
    source: DbEventSource<MemberDelivery>,
}

impl GroupPump {
    pub(crate) fn new() -> Arc<Self> {
        // `Big` stack, not upstream's event-task `Medium` (`dbEvent.c:1117`):
        // the drain runs each `read_group` + NT-assembly state machine on
        // this stack, the same audited future the `Big`-stacked connection
        // threads run for a group GET.
        Arc::new(Self {
            source: DbEventSource::new("qsrvGroup", QSRV_GROUP_PUMP_PRIORITY, StackSizeClass::Big),
        })
    }

    /// Attach one member subscription to the drain.
    pub(crate) fn attach(
        &self,
        db: &PvDatabase,
        pv_name: &[u8],
        mask: u16,
        filters: &FilterChain,
        dollar: Option<DollarView>,
        delivery: MemberDelivery,
    ) -> Result<DbAttachment, SubscribeRefused> {
        self.source
            .attach(db, pv_name, mask, Some(filters), dollar, delivery)
    }

    /// True while the drain thread is alive.
    #[cfg(test)]
    pub(crate) fn has_live_drain(&self) -> bool {
        self.source.live_drains() > 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use std::time::Duration;

    use epics_base_rs::server::recgbl::EventMask;
    use epics_base_rs::server::records::ai::AiRecord;
    use epics_base_rs::types::EpicsValue;
    use epics_pva_rs::pvdata::{FieldDesc, PvStructure};
    use epics_pva_rs::server_native::MonitorRing;

    use crate::qsrv::group_config::parse_group_config;
    use crate::qsrv::provider::{Channel, PvaMonitor};

    async fn wait_drain_stopped(pump: &Arc<GroupPump>) {
        for _ in 0..500 {
            if !pump.has_live_drain() {
                return;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        panic!("the drain did not terminate after the last member detached");
    }

    async fn one_member_group(name: &str, rec: &str) -> (Arc<PvDatabase>, GroupPvDef) {
        let db = Arc::new(PvDatabase::new());
        db.add_record(rec, Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let cfg =
            format!(r#"{{ "{name}": {{ "v": {{"+type": "plain", "+channel": "{rec}.VAL"}} }} }}"#);
        let mut defs = parse_group_config(&cfg).unwrap();
        (db, defs.pop().unwrap())
    }

    fn post_value(db: &PvDatabase, rec: &str) {
        let rec = db.get_record(rec).expect("record exists");
        rec.write()
            .notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
    }

    /// A value event serves its own member from its log, as pvxs reads the
    /// triggering member through `pDbFieldLog` (`groupsource.cpp:338-340`):
    /// a write made after the post and before the drain reads stays out of it.
    #[tokio::test]
    async fn a_value_event_serves_its_member_from_its_log() {
        use epics_pva_rs::pvdata::ScalarValue;

        let (db, def) = one_member_group("TL:GRP", "TL:a").await;
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        {
            let rec = db.get_record("TL:a").unwrap();
            let mut held = rec.write();
            held.record
                .put_field("VAL", EpicsValue::Double(5.0))
                .unwrap();
            held.notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
            held.record
                .put_field("VAL", EpicsValue::Double(6.0))
                .unwrap();
        }
        let polled = tokio::time::timeout(Duration::from_secs(2), mon.poll())
            .await
            .expect("the post is delivered")
            .expect("update");
        let v = polled.value.fields.iter().find(|(name, _)| name == "v");
        assert_eq!(
            v.map(|(_, f)| f),
            Some(&PvField::Scalar(ScalarValue::Double(5.0)))
        );
        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// An array member's posts share one waiting entry, read at delivery: the
    /// member's alarm is that of the value beside it. The one drain waits for
    /// another group's record, so both posts are in the entry when it reads.
    #[tokio::test]
    async fn a_waiting_array_member_has_the_alarm_of_its_value() {
        use epics_base_rs::server::recgbl::alarm_status::HIHI_ALARM;
        use epics_base_rs::server::record::AlarmSeverity;
        use epics_base_rs::server::records::waveform::WaveformRecord;
        use epics_base_rs::types::DbFieldType;
        use epics_pva_rs::pvdata::ScalarValue;

        let (db, before) = one_member_group("TW:FIRST", "TW:a").await;
        let wave = WaveformRecord::new(4, DbFieldType::Double);
        db.add_record("TW:w", Box::new(wave)).await.unwrap();
        let cfg = r#"{ "TW:GRP": {
            "w": {"+type": "scalar", "+channel": "TW:w.VAL"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let pump = GroupPump::new();
        let mut first = GroupMonitor::new(db.clone(), before).with_pump(pump.clone());
        first.start().await.expect("start");
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        {
            let held = db.get_record("TW:a").unwrap();
            let mut held = held.write();
            held.notify_field("VAL", EventMask::VALUE);
            let wave = db.get_record("TW:w").unwrap();
            wave.write().notify_field("VAL", EventMask::PROPERTY);
            for (value, stat, sevr) in [
                (9.0, HIHI_ALARM, AlarmSeverity::Major),
                (2.0, 0, AlarmSeverity::NoAlarm),
            ] {
                let mut wave = wave.write();
                (wave.common.stat, wave.common.sevr) = (stat, sevr);
                let value = EpicsValue::DoubleArray(vec![value].into());
                wave.record.put_field("VAL", value).unwrap();
                wave.notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
            }
        }
        let polled = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
            .await
            .expect("the posts are delivered")
            .expect("update");
        let Some(PvField::Structure(w)) = polled.value.get_field("w") else {
            panic!("no NTScalarArray in {:?}", polled.value);
        };
        let Some(PvField::ScalarArrayTyped(value)) = w.get_field("value") else {
            panic!("no array in {w:?}");
        };
        assert_eq!(value.get(0), Some(ScalarValue::Double(2.0)));
        let Some(PvField::Structure(alarm)) = w.get_field("alarm") else {
            panic!("no alarm in {w:?}");
        };
        assert_eq!(
            alarm.get_field("severity"),
            Some(&PvField::Scalar(ScalarValue::Int(0)))
        );
        first.stop().await;
        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// Boundary zero subscribers: nothing attaches, so no drain thread
    /// exists — before, during and after member records post. Starting one
    /// subscription spawns the drain; stopping it detaches the last member
    /// and ends the drain.
    #[tokio::test]
    async fn zero_group_subscriptions_run_no_drain() {
        let (db, def) = one_member_group("T0:GRP", "T0:a").await;
        let pump = GroupPump::new();
        assert!(!pump.has_live_drain(), "no drain before any subscription");

        post_value(&db, "T0:a");
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert!(
            !pump.has_live_drain(),
            "member posts without a subscription must start no drain work"
        );

        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        assert!(
            pump.has_live_drain(),
            "the first attachment spawns the drain"
        );

        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// Three below the workers, as `qsrvSingle`.
    #[epics_base_rs::epics_test]
    async fn the_drain_runs_below_the_workers() {
        use epics_base_rs::runtime::task::{WORKER_BAND, thread_by_name, timeout, yield_now};

        let (db, def) = one_member_group("TB:GRP", "TB:a").await;
        let mut mon = GroupMonitor::new(db, def).with_pump(GroupPump::new());
        mon.start().await.expect("start");
        // The thread lists itself once it runs.
        let drain = timeout(fact_budget::FACT_BUDGET, async {
            loop {
                if let Some(drain) = thread_by_name("qsrvGroup") {
                    break drain;
                }
                yield_now().await;
            }
        })
        .await
        .expect("the drain runs");
        assert_eq!(drain.epics_priority(), WORKER_BAND.value() - 3);
        mon.stop().await;
    }

    /// Boundary cross-group fairness: two groups share the one drain; group
    /// A's subscriber never polls while A floods, and group B's delivery
    /// must still proceed — the update ring coalesces instead of blocking,
    /// so a slow subscriber cannot stall the drain for a sibling group.
    #[tokio::test]
    async fn two_groups_share_one_drain_slow_consumer_does_not_block_the_other() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("TF:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("TF:b", Box::new(AiRecord::new(2.0)))
            .await
            .unwrap();
        let cfg = r#"{
            "TF:GA": { "v": {"+type": "plain", "+channel": "TF:a.VAL"} },
            "TF:GB": { "v": {"+type": "plain", "+channel": "TF:b.VAL"} }
        }"#;
        let defs = parse_group_config(cfg).unwrap();
        let def_a = defs.iter().find(|d| d.name == "TF:GA").unwrap().clone();
        let def_b = defs.iter().find(|d| d.name == "TF:GB").unwrap().clone();

        let pump = GroupPump::new();
        let mut mon_a = GroupMonitor::new(db.clone(), def_a).with_pump(pump.clone());
        let mut mon_b = GroupMonitor::new(db.clone(), def_b).with_pump(pump.clone());
        mon_a.start().await.expect("start A");
        mon_b.start().await.expect("start B");

        // Flood A without ever polling its monitor. The short sleeps let
        // the drain assemble per event rather than EvQue-coalescing the
        // whole burst, so A's update ring genuinely overflows into
        // replace-in-place while its consumer stays stalled.
        for _ in 0..12 {
            post_value(&db, "TF:a");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }

        // B must deliver regardless of A's backlog.
        post_value(&db, "TF:b");
        let polled = tokio::time::timeout(Duration::from_secs(2), mon_b.poll())
            .await
            .expect("B's delivery must not be blocked by A's stalled subscriber")
            .expect("B receives an assembled update");
        assert!(!polled.value.fields.is_empty());

        // A's backlog is intact (coalesced, not lost or torn down).
        let polled_a = tokio::time::timeout(Duration::from_secs(2), mon_a.poll())
            .await
            .expect("A still delivers after the flood")
            .expect("A's update stream is alive");
        assert!(!polled_a.value.fields.is_empty());

        mon_a.stop().await;
        assert!(
            pump.has_live_drain(),
            "the drain survives while B is still subscribed"
        );
        mon_b.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// Boundary last-unsubscribe-while-drain-mid-cycle: tear the only
    /// subscription down while a posted burst is still draining. The last
    /// member's detach ends the drain, and a fresh subscription afterwards
    /// restarts it cleanly
    /// (resubscribe-after-teardown boundary).
    #[tokio::test]
    async fn last_unsubscribe_mid_burst_terminates_the_drain() {
        let (db, def) = one_member_group("TM:GRP", "TM:a").await;
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def.clone()).with_pump(pump.clone());
        mon.start().await.expect("start");

        // Burst, then stop immediately — the drain is mid-cycle on the
        // backlog (or about to be) when the members detach.
        for _ in 0..8 {
            post_value(&db, "TM:a");
        }
        mon.stop().await;
        wait_drain_stopped(&pump).await;

        // Resubscribe-after-teardown restarts cleanly on the same pump.
        let mut mon2 = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon2.start().await.expect("restart");
        assert!(pump.has_live_drain(), "re-attaching spawns a new drain");
        post_value(&db, "TM:a");
        let polled = tokio::time::timeout(Duration::from_secs(2), mon2.poll())
            .await
            .expect("the restarted drain delivers")
            .expect("update after resubscribe");
        assert!(!polled.value.fields.is_empty());
        mon2.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// Boundary event-arriving-during-teardown, consumer side first: the
    /// update ring's reader drops BEFORE the monitor, and a member event
    /// lands in that window. The drain's post is refused and nothing else
    /// happens; the monitor's teardown then detaches the member and ends
    /// the drain.
    #[tokio::test]
    async fn event_after_the_reader_drops_is_refused_and_teardown_ends_the_drain() {
        let (db, def) = one_member_group("TT:GRP", "TT:a").await;
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        assert!(pump.has_live_drain());

        drop(mon.take_updates().expect("the ring before it is taken"));
        post_value(&db, "TT:a");
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert!(pump.has_live_drain(), "the member keeps the drain");

        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// The §9.15 fatal-regression test — group delivery MUST NOT depend on
    /// the shared callback pool's Medium band.
    ///
    /// The first pump landing spawned its drain with
    /// `runtime::task::spawn`, which on the exec backend is a task on the
    /// Medium callback band: ONE cooperative worker, released only when a
    /// task's poll RETURNS — and the drain's poll returned only when every
    /// member queue was empty. On
    /// the target the `.1 second` scans (EPICS 66, above cbMedium's 64)
    /// refilled the member queues faster than the drain emptied them, so the
    /// poll never returned, the band's only worker never ran another Medium
    /// task or slept again, and every thread below 64 starved: one group
    /// subscription wedged ALL monitor delivery server-wide, killed protocol
    /// echo and timed out fresh clients, permanently (measured, §9.15). The
    /// same class was caught independently on the host: a name-server dial
    /// occupying cbMedium for its 40 s connect timeout froze delivery
    /// server-wide.
    ///
    /// So: occupy the Medium band's only worker for the WHOLE test, and
    /// require the drain to deliver anyway. On the band-task shape this
    /// fails deterministically (the pump task is queued behind the pin and
    /// can never run); on the dedicated-thread shape (pvxs's `qsrvGroup`
    /// thread, `db_start_events` at `groupsource.cpp:96`) it passes without
    /// the band ever becoming free. Exec backend only: the tokio backend has
    /// no callback-band executor to pin.
    #[cfg(exec_backend)]
    #[tokio::test]
    async fn drain_delivers_while_the_medium_band_worker_is_occupied() {
        // C `callbackInit`: no build arms the bands for a bare database.
        epics_base_rs::runtime::task::background_init();
        // Pin the Medium band's ONLY worker (DEFAULT_THREADS_PER_PRIORITY
        // = 1): the closure holds it until released, so nothing spawned onto
        // the band can run for the duration of the test.
        let (pinned_tx, pinned_rx) = std::sync::mpsc::channel::<()>();
        let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
        let pin = epics_base_rs::runtime::task::spawn_blocking_background(
            epics_base_rs::runtime::task::CallbackPriority::Medium,
            move |_| {
                let _ = pinned_tx.send(());
                let _ = release_rx.recv_timeout(Duration::from_secs(60));
            },
        );
        pinned_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("the pin closure reached the band worker");

        let (db, def) = one_member_group("TP:GRP", "TP:a").await;
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        post_value(&db, "TP:a");

        let polled = tokio::time::timeout(Duration::from_secs(3), mon.poll()).await;
        // Release the band before asserting, so a failure does not leave the
        // worker wedged for the rest of the process.
        let _ = release_tx.send(());
        let polled = polled
            .expect(
                "group delivery must not depend on the shared Medium callback band \
                 (§9.15: the band-task pump wedged the whole target)",
            )
            .expect("assembled update");
        assert!(!polled.value.fields.is_empty());

        mon.stop().await;
        wait_drain_stopped(&pump).await;
        drop(pin);
    }

    /// Delivery-keeps-up regression (host-scale stand-in for the on-target
    /// §9.14 rerun): a 20-member group posting fast, with a live group
    /// subscriber, must keep delivering assembled updates promptly — every
    /// member tick is O(1) woken tasks through the shared drain, and the
    /// update stream never wedges under the flood.
    #[tokio::test]
    async fn twenty_member_flood_keeps_delivering() {
        let db = Arc::new(PvDatabase::new());
        let mut members = String::new();
        for i in 0..20 {
            let rec = format!("TB:m{i:02}");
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
        let cfg = format!(r#"{{ "TB:BIG": {{ {members} }} }}"#);
        let mut defs = parse_group_config(&cfg).unwrap();
        let def = defs.pop().unwrap();

        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");

        // Flood: 5 rounds over all 20 members, polling in between.
        for _ in 0..5 {
            for i in 0..20 {
                post_value(&db, &format!("TB:m{i:02}"));
            }
            let polled = tokio::time::timeout(Duration::from_secs(2), mon.poll())
                .await
                .expect("delivery keeps up under a 20-member flood")
                .expect("assembled update");
            assert!(
                polled.value.get_field("f00").is_some() && polled.value.get_field("f19").is_some(),
                "the drained update is the complete assembled group"
            );
        }

        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    /// What the policy says of a read just now.
    enum Door {
        Open,
        Shut,
        Asks,
    }

    #[async_trait::async_trait]
    impl crate::qsrv::provider::AccessControl for parking_lot::Mutex<Door> {
        async fn can_read(&self, _channel: &[u8], _user: &[u8], _host: &str) -> bool {
            let may = match *self.lock() {
                Door::Open => Some(true),
                Door::Shut => Some(false),
                Door::Asks => None,
            };
            match may {
                Some(may) => may,
                None => std::future::pending().await,
            }
        }
    }

    /// The right at the hand-over decides, not the one at the post.
    #[tokio::test]
    async fn poll_hands_on_what_may_be_read_when_it_is_taken() {
        use crate::qsrv::provider::AccessContext;
        use epics_pva_rs::pvdata::ScalarValue;
        use std::task::{Context, Waker};

        let (db, def) = one_member_group("TR:G", "TR:a").await;
        let door = Arc::new(parking_lot::Mutex::new(Door::Open));
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def)
            .with_access(AccessContext::anonymous(door.clone()))
            .with_pump(pump.clone());
        let post = async |v| {
            db.put_record_field_from_ca("TR:a", "VAL", EpicsValue::Double(v))
                .await
                .unwrap();
            db.events_delivered().await;
        };
        let next = async |mon: &mut GroupMonitor| {
            let polled = tokio::time::timeout(fact_budget::FACT_BUDGET, mon.poll())
                .await
                .expect("an update or the end")?;
            match polled.value.get_field("v") {
                Some(PvField::Scalar(ScalarValue::Double(v))) => Some(*v),
                other => panic!("{other:?}"),
            }
        };
        mon.start().await.expect("start");

        *door.lock() = Door::Shut;
        post(2.0).await;
        *door.lock() = Door::Open;
        assert_eq!(next(&mut mon).await, Some(2.0));

        post(3.0).await;
        *door.lock() = Door::Asks;
        assert!(
            std::pin::pin!(mon.poll())
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        *door.lock() = Door::Open;
        assert_eq!(next(&mut mon).await, Some(3.0));

        post(4.0).await;
        *door.lock() = Door::Shut;
        assert_eq!(next(&mut mon).await, None);
        wait_drain_stopped(&pump).await;
        assert!(mon.start().await.is_err());
        *door.lock() = Door::Open;
        assert_eq!(next(&mut mon).await, None);
        mon.start().await.expect("start again");
        post(5.0).await;
        assert_eq!(next(&mut mon).await, Some(5.0));

        mon.stop().await;
        wait_drain_stopped(&pump).await;
    }

    async fn deliver_value(group: &Arc<GroupDelivery>, member_index: usize) {
        deliver_log(group, member_index, 1.0).await
    }

    async fn deliver_log(group: &Arc<GroupDelivery>, member_index: usize, value: f64) {
        deliver_logged(group, member_index, EpicsValue::Double(value)).await
    }

    async fn deliver_logged(group: &Arc<GroupDelivery>, member_index: usize, value: EpicsValue) {
        let mask = EventMask::VALUE | EventMask::ALARM;
        deliver_event(group, member_index, MemberEventKind::Value, value, mask).await
    }

    async fn deliver_event(
        group: &Arc<GroupDelivery>,
        member_index: usize,
        kind: MemberEventKind,
        value: EpicsValue,
        mask: EventMask,
    ) {
        use epics_base_rs::server::snapshot::Snapshot;

        let log = Snapshot::new(value, 0, 0, std::time::SystemTime::now());
        let member = MemberDelivery {
            group: group.clone(),
            member_index,
            kind,
        };
        member.deliver(MonitorEvent::post_log(&log, 0, mask)).await
    }

    /// A member that cannot be read holds back no other: each event posts
    /// what it brought, at once, and one that brought nothing posts nothing.
    #[epics_base_rs::epics_test]
    async fn a_member_that_cannot_be_read_holds_back_no_other() {
        let db = Arc::new(PvDatabase::new());
        let add = async |rec| {
            db.add_record(rec, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap()
        };
        add("TK:a").await;
        let cfg = r#"{ "TK:G": {
            "a": {"+channel": "TK:a.VAL", "+type": "plain"},
            "b": {"+channel": "TK:b.VAL", "+type": "plain"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let (updates, mut ring) = epics_pva_rs::server_native::MonitorRing::bounded(4);
        let group = Arc::new(GroupDelivery::new(
            def.clone(),
            GroupChannel::new(db.clone(), def),
            updates,
        ));
        let marks = |update: Option<MonitorUpdate>| {
            let mut marks = update?.marked.expect("a marked update").into_vec();
            marks.retain(|m| m == "a" || m == "b");
            Some(marks.join(" "))
        };

        deliver_value(&group, 0).await;
        deliver_value(&group, 1).await;
        assert_eq!(marks(ring.try_recv().ok()).as_deref(), Some("a"));
        add("TK:b").await;
        deliver_value(&group, 0).await;
        assert_eq!(marks(ring.try_recv().ok()).as_deref(), Some("a"));
        deliver_value(&group, 1).await;
        assert_eq!(marks(ring.try_recv().ok()).as_deref(), Some("b"));

        assert!(db.remove_record("TK:b").await);
        deliver_value(&group, 0).await;
        assert_eq!(marks(ring.try_recv().ok()).as_deref(), Some("a"));
        deliver_value(&group, 1).await;
        assert_eq!(marks(ring.try_recv().ok()), None);
        add("TK:b").await;
        deliver_value(&group, 1).await;
        assert_eq!(marks(ring.try_recv().ok()).as_deref(), Some("b"));
    }

    /// The delivery of the group of `cfg` and its monitor's ring of `limit`
    /// updates.
    async fn delivery(
        db: &Arc<PvDatabase>,
        cfg: &str,
        limit: usize,
    ) -> (Arc<GroupDelivery>, MonitorRing<MonitorUpdate>) {
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let channel = GroupChannel::new(db.clone(), def.clone());
        let (updates, ring) = MonitorRing::bounded(limit);
        let group = GroupDelivery::new(def, channel, updates);
        (Arc::new(group), ring)
    }

    /// A group of the records `{prefix}:a`, which has `trigger`, and
    /// `{prefix}:b`, 1 each.
    async fn two_members(
        prefix: &str,
        trigger: Option<&str>,
        limit: usize,
    ) -> (
        Arc<PvDatabase>,
        Arc<GroupDelivery>,
        MonitorRing<MonitorUpdate>,
    ) {
        let db = Arc::new(PvDatabase::new());
        for m in ["a", "b"] {
            db.add_record(&format!("{prefix}:{m}"), Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let trigger = trigger.map(|t| format!(r#", "+trigger": "{t}""#));
        let cfg = format!(
            r#"{{ "{prefix}:G": {{
                "a": {{"+channel": "{prefix}:a.VAL", "+type": "plain"{}}},
                "b": {{"+channel": "{prefix}:b.VAL", "+type": "plain"}}
            }} }}"#,
            trigger.unwrap_or_default()
        );
        let (group, ring) = delivery(&db, &cfg, limit).await;
        (db, group, ring)
    }

    /// What the next update tells of `a` and `b`, a member it does not mark as
    /// `None`.
    fn told(ring: &mut MonitorRing<MonitorUpdate>) -> [Option<f64>; 2] {
        told_by(ring.try_recv().expect("an update waits"))
    }

    fn told_by(update: MonitorUpdate) -> [Option<f64>; 2] {
        use epics_pva_rs::pvdata::ScalarValue;

        let PvField::Structure(value) = &*update.value else {
            panic!("a group's value is a structure");
        };
        let marks = update.marked.expect("a marked update").into_vec();
        ["a", "b"].map(|m| {
            marks.iter().any(|x| x == m).then(|| {
                match value.fields.iter().find(|(name, _)| name == m) {
                    Some((_, PvField::Scalar(ScalarValue::Double(v)))) => *v,
                    other => panic!("{m} is {other:?}"),
                }
            })
        })
    }

    /// Two posts joined in a full outbox tell of each member what its own last
    /// event brought, as pvxs assigns the marked fields into the tail
    /// (`servermon.cpp:285`): the record's value of now would run ahead of the
    /// member's events that still wait, and the client would see it step back.
    #[epics_base_rs::epics_test]
    async fn joined_posts_tell_no_member_ahead_of_its_waiting_events() {
        let (db, group, mut ring) = two_members("TJ", None, 1).await;
        deliver_log(&group, 0, 1.0).await;
        deliver_log(&group, 1, 1.0).await;
        assert_eq!(told(&mut ring), [Some(1.0), Some(1.0)]);

        set_value(&db, "TJ:a", 9.0);
        deliver_log(&group, 0, 2.0).await;
        deliver_log(&group, 1, 5.0).await;
        assert_eq!(told(&mut ring), [Some(2.0), Some(5.0)]);
        deliver_log(&group, 0, 3.0).await;
        assert_eq!(told(&mut ring), [Some(3.0), None]);
    }

    fn set_value(db: &PvDatabase, rec: &str, value: f64) {
        put(db, rec, "VAL", EpicsValue::Double(value));
    }

    async fn primed_two_members(
        prefix: &str,
        limit: usize,
    ) -> (
        Arc<PvDatabase>,
        Arc<GroupDelivery>,
        MonitorRing<MonitorUpdate>,
    ) {
        let (db, group, mut ring) = two_members(prefix, None, limit).await;
        prime(&group, &mut ring).await;
        (db, group, ring)
    }

    /// The first value event of each member, 1, and the post they make.
    async fn prime(group: &Arc<GroupDelivery>, ring: &mut MonitorRing<MonitorUpdate>) {
        for idx in 0..group.def.channels.len() {
            deliver_log(group, idx, 1.0).await;
        }
        ring.try_recv().expect("the first post");
    }

    async fn deliver_property(group: &Arc<GroupDelivery>, member_index: usize) {
        let value = EpicsValue::Double(0.0);
        let kind = MemberEventKind::Property;
        deliver_event(group, member_index, kind, value, EventMask::PROPERTY).await
    }

    /// What an update's value holds at `path`, marked or not.
    fn held(update: &MonitorUpdate, path: &str) -> Option<f64> {
        use crate::qsrv::group::get_nested_field;
        use epics_pva_rs::pvdata::ScalarValue;

        let PvField::Structure(value) = &*update.value else {
            panic!("a group's value is a structure");
        };
        match get_nested_field(value, path).as_deref() {
            Some(PvField::Scalar(ScalarValue::Double(v))) => Some(*v),
            _ => None,
        }
    }

    /// The own value of a member goes out although one it triggers cannot be
    /// read, with the one event it has.
    #[epics_base_rs::epics_test]
    async fn a_quiet_member_is_told_although_its_target_cannot_be_read() {
        let (db, group, mut ring) = two_members("QM", Some("*"), 4).await;
        prime(&group, &mut ring).await;
        while ring.try_recv().is_ok() {}
        assert!(db.remove_record("QM:b").await);

        put(&db, "QM:a", "VAL", EpicsValue::Double(5.0));
        deliver_log(&group, 0, 5.0).await;
        let update = ring.try_recv().expect("the event posts");
        assert_eq!(held(&update, "b"), Some(1.0), "b keeps its last value");
        assert_eq!(told_by(update), [Some(5.0), None]);
        assert!(ring.try_recv().is_err());
    }

    /// A member whose record comes after the start is told whole at the first
    /// event that refreshes it, with the leaves no event brings and beside the
    /// members inside it, and from then on by what an event brings.
    #[epics_base_rs::epics_test]
    async fn a_member_whose_record_comes_late_is_told_whole() {
        use crate::qsrv::group::get_nested_field;
        use epics_base_rs::server::records::bi::BiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("ML:b", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let cfg = r#"{ "ML:G": {
            "a": {"+channel": "ML:a.VAL"},
            "a.k": {"+type": "const", "+const": 7},
            "b": {"+channel": "ML:b.VAL", "+type": "plain", "+trigger": "*"},
            "e": {"+channel": "ML:e.VAL"}
        } }"#;
        let (group, mut ring) = delivery(&db, cfg, 4).await;
        for member in [0, 3] {
            group.not_subscribed(member, MemberEventKind::Value);
            group.not_subscribed(member, MemberEventKind::Property);
        }
        deliver_log(&group, 2, 2.0).await;
        let first = ring.try_recv().unwrap().marked.unwrap().into_vec();
        assert!(!first.contains(&"a.value".to_string()), "{first:?}");

        db.add_record("ML:a", Box::new(AiRecord::new(7.0)))
            .await
            .unwrap();
        put(&db, "ML:a", "HOPR", EpicsValue::Double(80.0));
        db.add_record("ML:e", Box::new(BiRecord::new(1)))
            .await
            .unwrap();
        deliver_log(&group, 2, 3.0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(held(&update, "a.value"), Some(7.0));
        assert_eq!(held(&update, "a.display.limitHigh"), Some(80.0));
        let PvField::Structure(value) = &*update.value else {
            panic!("a group's value is a structure");
        };
        for kept in ["a.k", "e.value.choices"] {
            assert!(get_nested_field(value, kept).is_some(), "{kept}");
        }
        let marks = update.marked.unwrap().into_vec();
        for leaf in [
            "a.value",
            "a.display.limitHigh",
            "a.display.form.index",
            "e.value.index",
            "e.value.choices",
        ] {
            assert!(marks.contains(&leaf.to_string()), "{leaf}: {marks:?}");
        }

        deliver_log(&group, 2, 4.0).await;
        let marks = ring.try_recv().unwrap().marked.unwrap().into_vec();
        assert!(!marks.contains(&"a.display.form.index".to_string()));
        assert!(marks.contains(&"a.value".to_string()), "{marks:?}");

        put(&db, "ML:a", "HOPR", EpicsValue::Double(90.0));
        deliver_property(&group, 0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(held(&update, "a.display.limitHigh"), Some(90.0));
        let marks = update.marked.unwrap().into_vec();
        assert!(marks.contains(&"a.display.limitHigh".to_string()));
    }

    /// A member whose last read failed is told whole by the next event of its
    /// own, whichever that is: what the failed one had to tell is in it.
    #[epics_base_rs::epics_test]
    async fn a_failed_read_is_made_good_by_the_next_event() {
        let db = Arc::new(PvDatabase::new());
        let cfg = r#"{ "MG:G": {
            "a": {"+channel": "MG:a.VAL", "+trigger": ""},
            "b": {"+channel": "MG:b.VAL", "+trigger": "b"}
        } }"#;
        let limit = |update: &MonitorUpdate, leaf: &str| {
            let marked = update.marked.clone().unwrap().into_vec();
            assert!(marked.contains(&leaf.to_string()), "{leaf}: {marked:?}");
            held(update, leaf)
        };
        let add = async |rec: &str, high: f64| {
            let record = Box::new(AiRecord::new(7.0));
            db.add_record(rec, record).await.unwrap();
            put(&db, rec, "HOPR", EpicsValue::Double(high));
        };
        add("MG:b", 70.0).await;
        let (group, mut ring) = delivery(&db, cfg, 4).await;
        for member in 0..2 {
            deliver_log(&group, member, 1.0).await;
            deliver_property(&group, member).await;
        }
        while ring.try_recv().is_ok() {}

        add("MG:a", 80.0).await;
        deliver_property(&group, 0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(limit(&update, "a.value"), Some(7.0));
        assert_eq!(limit(&update, "a.display.limitHigh"), Some(80.0));

        assert!(db.remove_record("MG:b").await);
        deliver_property(&group, 1).await;
        assert!(ring.try_recv().is_err());
        add("MG:b", 90.0).await;
        deliver_log(&group, 1, 2.0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(limit(&update, "b.value"), Some(2.0));
        assert_eq!(limit(&update, "b.display.limitHigh"), Some(90.0));
    }

    /// What an event brings joins the members inside it and turns no node into
    /// one of another kind, so every update fits the type told at the start.
    #[epics_base_rs::epics_test]
    async fn an_event_leaves_every_node_as_the_type_has_it() {
        use crate::qsrv::group::get_nested_field;
        use epics_pva_rs::proto::ByteOrder;
        use epics_pva_rs::pvdata::ScalarValue;
        use epics_pva_rs::pvdata::encode::{decode_pv_field, encode_pv_field};

        let db = Arc::new(PvDatabase::new());
        db.add_record("KN:r", Box::new(AiRecord::new(3.0)))
            .await
            .unwrap();
        let plain = r#"{"+channel": "KN:r.VAL", "+type": "plain"}"#;
        let cfg = format!(
            r#"{{ "KN:G": {{
            "a": {plain}, "a.k": {plain},
            "d": {{"+channel": "KN:r.VAL"}}, "d.display": {plain},
            "m": {{"+channel": "KN:r.VAL", "+type": "meta"}}, "m.alarm.k": {plain},
            "s": {{"+channel": "KN:r.VAL"}}, "s.timeStamp.k": {plain}, "s.value.k": {plain},
            "x": {{"+channel": "KN:r.VAL"}}, "x[0].k": {plain}, "x[1].k": {plain},
            "y": {{"+channel": "KN:r.VAL", "+putorder": 1}}, "y[0].k": {plain}
        }} }}"#
        );
        let def = parse_group_config(&cfg).unwrap().pop().unwrap();
        let desc = GroupChannel::new(db.clone(), def.clone())
            .get_field()
            .await
            .unwrap();
        let (group, ring) = delivery(&db, &cfg, 4).await;
        let mut ring = ring.whole();
        for (idx, member) in def.channels.iter().chain(def.channels.iter()).enumerate() {
            let (name, idx) = (&member.def.field_name, idx % def.channels.len());
            deliver_property(&group, idx).await;
            deliver_logged(&group, idx, EpicsValue::Double(3.0)).await;
            while let Ok(update) = ring.try_recv() {
                let mut wire = Vec::new();
                encode_pv_field(&update.value, &desc, ByteOrder::Little, &mut wire)
                    .unwrap_or_else(|e| panic!("after {name}: {e}"));
                let mut wire = std::io::Cursor::new(&wire[..]);
                let told = decode_pv_field(&desc, &mut wire, ByteOrder::Little).unwrap();
                let PvField::Structure(told) = &told else {
                    panic!("a group's value is a structure");
                };
                for leaf in [
                    "a.k",
                    "d.display",
                    "d.value",
                    "m.alarm.k",
                    "s.timeStamp.k",
                    "s.value.k",
                    "x[0].k",
                    "x[1].k",
                    "y.value",
                ] {
                    assert!(
                        matches!(
                            get_nested_field(told, leaf).as_deref(),
                            Some(PvField::Scalar(ScalarValue::Double(3.0)))
                        ),
                        "{leaf} after {name}"
                    );
                }
            }
        }
    }

    /// So does every update that has been let go of, sent as the server sends
    /// it: each leaf it marks is the group's at the event it was posted for.
    #[epics_base_rs::epics_test]
    async fn an_update_let_go_of_is_told_as_the_group_was_at_its_event() {
        use epics_pva_rs::proto::{BitSet, ByteOrder};
        use epics_pva_rs::pvdata::encode::{
            decode_pv_field_with_bitset, encode_pv_field_with_bitset, marked_wire_changed_bitset,
        };

        const ORDER: ByteOrder = ByteOrder::Little;
        let db = Arc::new(PvDatabase::new());
        for rec in ["LN:r", "LN:q"] {
            db.add_record(rec, Box::new(AiRecord::new(3.0)))
                .await
                .unwrap();
        }
        let plain = r#""+channel": "LN:r.VAL", "+type": "plain""#;
        let cfg = format!(
            r#"{{ "LN:G": {{
            "": {{"+channel": "LN:q.VAL", "+type": "meta"}},
            "all": {{"+channel": "LN:q.VAL", "+trigger": "*"}},
            "a": {{{plain}}}, "a.k": {{{plain}, "+trigger": "a,a.k"}},
            "d": {{"+channel": "LN:r.VAL"}}, "d.display": {{{plain}}},
            "in.it": {{"+id": "in_t", "+type": "structure"}}, "in.it.k": {{{plain}}},
            "s": {{"+channel": "LN:r.VAL", "+trigger": "s,in.it.k"}}, "s.timeStamp.k": {{{plain}}},
            "u": {{"+channel": "LN:r.VAL", "+type": "any", "+trigger": "u,x"}},
            "x": {{"+channel": "LN:r.VAL"}}, "x[0].k": {{{plain}}}, "x[1].k": {{{plain}}},
            "y": {{"+channel": "LN:r.VAL", "+putorder": 1}}, "y[0].k": {{{plain}}},
            {}
        }} }}"#,
            (0..20)
                .map(|n| format!(r#""z{n}": {{"+channel": "LN:q.VAL"}}"#))
                .collect::<Vec<_>>()
                .join(", ")
        );
        let def = parse_group_config(&cfg).unwrap().pop().unwrap();
        let desc = GroupChannel::new(db.clone(), def.clone())
            .get_field()
            .await
            .unwrap();
        let mut every = BitSet::new();
        (0..desc.total_bits()).for_each(|bit| every.set(bit));
        let frame = |value: &PvField, marked: &BitSet| {
            let mut wire = Vec::new();
            encode_pv_field_with_bitset(value, &desc, marked, 0, ORDER, &mut wire).unwrap();
            wire
        };

        let (group, mut ring) = delivery(&db, &cfg, 100).await;
        let members = def.channels.len();
        for idx in 0..members {
            deliver_property(&group, idx).await;
            deliver_logged(&group, idx, EpicsValue::Double(1.0)).await;
        }
        let primed = std::iter::from_fn(|| ring.try_recv().ok()).last();
        let primed = primed.expect("the first post");
        let kept = || group.unposted.lock().kept.value().clone();
        assert_eq!(frame(&primed.value, &every), frame(&kept(), &every));

        let mut told = vec![kept()];
        for (idx, n) in (0..members).chain(0..members).zip(2..) {
            let n = f64::from(n);
            for rec in ["LN:r", "LN:q"] {
                set_value(&db, rec, 100.0 + n);
                put(&db, rec, "HOPR", EpicsValue::Double(200.0 + n));
            }
            deliver_property(&group, idx).await;
            told.push(kept());
            deliver_logged(&group, idx, EpicsValue::Double(n)).await;
            told.push(kept());
        }
        // An event that marks nothing posts nothing and leaves the group; any
        // other has to write a copy, for `told` holds the last.
        told.dedup_by(|later, group| Arc::ptr_eq(later, group));
        told.remove(0);
        let (mut parts, mut kinds) = (0, std::collections::BTreeSet::new());
        for (value, at) in told.iter().zip(0..) {
            let update = ring.try_recv().unwrap_or_else(|_| panic!("update {at}"));
            let marks = update.marked.clone().expect("marks").into_vec();
            let marked = marked_wire_changed_bitset(&desc, &marks, &every);
            let wire = frame(&update.value, &marked);
            assert_eq!(wire, frame(value, &marked), "update {at}: {marks:?}");
            let mut wire = std::io::Cursor::new(&wire[..]);
            decode_pv_field_with_bitset(&desc, &marked, 0, &mut wire, ORDER)
                .unwrap_or_else(|e| panic!("update {at}: {e}"));
            assert_eq!(wire.position(), wire.get_ref().len() as u64, "update {at}");
            parts += usize::from(matches!(update.value, PostValue::Owned(_)));
            kinds.extend(marks);
        }
        assert!(ring.try_recv().is_err());
        assert_eq!(parts, told.len() - 1, "all but the newest were let go of");
        for kind in [
            "alarm",
            "d.display",
            "in.it.k",
            "s.timeStamp",
            "u",
            "x",
            "y.value",
        ] {
            assert!(kinds.contains(kind), "nothing marked {kind}: {kinds:?}");
        }
    }

    /// Pseudo-random numbers of a fixed seed.
    struct Dice(u64);

    impl Dice {
        fn below(&mut self, sides: usize) -> usize {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut roll = self.0;
            roll = (roll ^ (roll >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            roll = (roll ^ (roll >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            ((roll ^ (roll >> 31)) % sides as u64) as usize
        }

        fn one_of<'a, T: ?Sized>(&mut self, of: &[&'a T]) -> &'a T {
            of[self.below(of.len())]
        }
    }

    /// A group of two to eight members, many of them inside, over or beside
    /// another, member `n` of record `{prefix}:n`.
    fn any_group(dice: &mut Dice, prefix: &str) -> (String, Vec<String>) {
        const NAMES: [&str; 8] = [
            "a",
            "b",
            "k",
            "value",
            "alarm",
            "timeStamp",
            "display",
            "record",
        ];
        let mut paths: Vec<String> = Vec::new();
        if dice.below(5) == 0 {
            paths.push(String::new());
        }
        let count = 2 + dice.below(7);
        while paths.len() < count {
            let mut path = match paths.is_empty() || dice.below(3) == 0 {
                true => String::new(),
                false => paths[dice.below(paths.len())].clone(),
            };
            let depth = path.split('.').filter(|name| !name.is_empty()).count();
            for _ in 0..1 + dice.below(3usize.saturating_sub(depth).max(1)) {
                let index = dice.one_of(&["", "", "", "", "[0]", "[1]"]);
                let dot = if path.is_empty() { "" } else { "." };
                path = format!("{path}{dot}{}{index}", dice.one_of(&NAMES));
            }
            if path.split('.').count() <= 3 && !paths.contains(&path) {
                paths.push(path);
            }
        }
        let mut members = Vec::new();
        for (n, path) in paths.iter().enumerate() {
            let mut keys = match path.is_empty() {
                true => vec![r#""+type": "meta""#.to_string()],
                false => vec![format!(
                    r#""+type": "{}""#,
                    dice.one_of(&[
                        "scalar",
                        "scalar",
                        "plain",
                        "plain",
                        "meta",
                        "any",
                        "const",
                        "structure",
                    ])
                )],
            };
            match &keys[0][9..] {
                r#""const""# => keys.push(r#""+const": 7"#.into()),
                r#""structure""# => keys.push(r#""+id": "some/id""#.into()),
                _ => keys.push(format!(r#""+channel": "{prefix}:{n}.VAL""#)),
            }
            if dice.below(2) == 0 {
                keys.push(format!(r#""+putorder": {}"#, dice.below(4) as i32 - 1));
            }
            match dice.below(5) {
                0 => {}
                1 => keys.push(r#""+trigger": """#.into()),
                2 => keys.push(r#""+trigger": "*""#.into()),
                _ => {
                    let targets: Vec<_> = (0..1 + dice.below(3))
                        .map(|_| &paths[dice.below(paths.len())][..])
                        .collect();
                    keys.push(format!(r#""+trigger": "{}""#, targets.join(",")));
                }
            }
            members.push(format!(r#""{path}": {{{}}}"#, keys.join(", ")));
        }
        let cfg = format!(r#"{{ "{prefix}:G": {{ {} }} }}"#, members.join(", "));
        let records = (0..paths.len()).map(|n| format!("{prefix}:{n}")).collect();
        (cfg, records)
    }

    /// What of `rec` an event of `change` brings a member, taken over from
    /// `live` to `told`.
    fn bring(live: &PvDatabase, told: &PvDatabase, rec: &str, change: EventMask) {
        let Some(live) = live.get_record(rec) else {
            return;
        };
        let live = live.read();
        let told = told.get_record(rec).unwrap();
        let mut told = told.write();
        if change.intersects(EventMask::VALUE) {
            let value = live.record.get_field("VAL").unwrap();
            told.record.put_field("VAL", value).unwrap();
        }
        if change.intersects(EventMask::VALUE | EventMask::ALARM) {
            told.common.time = live.common.time;
            told.common.sevr = live.common.sevr;
            told.common.stat = live.common.stat;
        }
        if let Some(limit) = live.record.get_field("HOPR")
            && change.intersects(EventMask::PROPERTY)
        {
            told.record.put_field("HOPR", limit).unwrap();
        }
    }

    /// The rule of [`KeptValue`] against what it stands for: a GET of the whole
    /// group from records that hold what the events have told so far. Groups
    /// of any shape, events of any kind, records that come late or go for a
    /// while.
    #[epics_base_rs::epics_test]
    async fn the_kept_value_is_a_fresh_read_of_what_the_events_told() {
        use epics_base_rs::server::record::AlarmSeverity;
        use epics_base_rs::server::records::bi::BiRecord;
        use epics_base_rs::server::records::stringin::StringinRecord;
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_pva_rs::proto::ByteOrder;
        use epics_pva_rs::pvdata::encode as wire;

        async fn add(db: &PvDatabase, rec: &str, kind: usize) {
            match kind {
                0 | 1 => db.add_record(rec, Box::new(AiRecord::new(1.0))).await,
                2 => db.add_record(rec, Box::new(BiRecord::new(1))).await,
                _ => db.add_record(rec, Box::new(StringinRecord::new("1"))).await,
            }
            .unwrap();
        }

        let (mut groups, mut updates, mut unserved) = (0, 0, 0);
        for seed in 0..GROUPS {
            let dice = &mut Dice(seed);
            let (cfg, records) = any_group(dice, "KV");
            let Some(def) = parse_group_config(&cfg).ok().and_then(|mut g| g.pop()) else {
                continue;
            };
            let kinds: Vec<_> = records.iter().map(|_| dice.below(4)).collect();
            let (live, told) = (Arc::new(PvDatabase::new()), Arc::new(PvDatabase::new()));
            let late: Vec<_> = records.iter().map(|_| dice.below(12) == 0).collect();
            let away: Vec<_> = records.iter().map(|_| dice.below(12) == 0).collect();
            for (at, rec) in records.iter().enumerate() {
                add(&told, rec, kinds[at]).await;
                if !late[at] {
                    add(&live, rec, kinds[at]).await;
                    bring(&live, &told, rec, WHOLE);
                }
            }
            let whole = GroupChannel::new(told.clone(), def.clone());
            let desc = whole.get_field().await.unwrap();
            let encoded = |value: &PvField| {
                let mut out = Vec::new();
                wire::encode_pv_field(value, &desc, ByteOrder::Little, &mut out).map(|()| out)
            };
            let (group, mut ring) = delivery(&live, &cfg, 4).await;
            let mut client = None;
            let mut ever = members_read(&group);
            groups += 1;
            for step in 0..40 {
                if step == 10 {
                    for (at, rec) in records.iter().enumerate().filter(|(at, _)| late[*at]) {
                        add(&live, rec, kinds[at]).await;
                    }
                }
                for (at, rec) in records.iter().enumerate().filter(|(at, _)| away[*at]) {
                    match step {
                        20 => assert!(live.remove_record(rec).await),
                        28 => add(&live, rec, kinds[at]).await,
                        _ => {}
                    }
                }
                let n = def.channels.len();
                // Every member's first events, then any.
                let (source, kind) = match step {
                    _ if step < 2 * n => (step / 2, step % 2),
                    _ => (dice.below(n), dice.below(4)),
                };
                let kind = match kind {
                    0 => MemberEventKind::Property,
                    _ => MemberEventKind::Value,
                };
                let member = &def.channels[source];
                if !member.has_channel() {
                    continue;
                }
                let rec = std::str::from_utf8(member.record.as_bytes()).unwrap();
                let mask = *dice.one_of(&[
                    &(EventMask::VALUE | EventMask::ALARM),
                    &EventMask::VALUE,
                    &EventMask::ALARM,
                ]);
                let mut log = Snapshot::new(EpicsValue::Double(0.0), 0, 0, step_time(step));
                if let Some(cell) = live.get_record(rec) {
                    let mut cell = cell.write();
                    log.value = match cell.record.get_field("VAL").unwrap() {
                        EpicsValue::Double(_) => EpicsValue::Double(step as f64),
                        EpicsValue::Enum(_) => EpicsValue::Enum(step as u16 % 2),
                        _ => EpicsValue::String(step.to_string().as_str().into()),
                    };
                    cell.record.put_field("VAL", log.value.clone()).unwrap();
                    if cell.record.get_field("HOPR").is_some() {
                        let limit = EpicsValue::Double(100.0 + step as f64);
                        cell.record.put_field("HOPR", limit).unwrap();
                    }
                    cell.common.time = step_time(step).into();
                    let severe = dice.below(2) as u16;
                    cell.common.sevr =
                        [AlarmSeverity::NoAlarm, AlarmSeverity::Major][severe as usize];
                    cell.common.stat = 3 * severe;
                    log.alarm.severity = cell.common.sevr as u16;
                    log.alarm.status = cell.common.stat;
                }

                let targets = match kind {
                    MemberEventKind::Value => GroupMonitor::value_event_targets(&def, source, mask),
                    MemberEventKind::Property => GroupMonitor::property_event_targets(source),
                };
                let was_read = members_read(&group);
                let event = MonitorEvent::post_log(&log, 0, mask);
                let member = MemberDelivery {
                    group: group.clone(),
                    member_index: source,
                    kind,
                };
                member.deliver(event).await;
                let at = format!("seed {seed} step {step}, member {source}, {cfg}");
                for (target, change) in targets {
                    let member = &def.channels[target];
                    if !member.has_channel() {
                        continue;
                    }
                    let rec = std::str::from_utf8(member.record.as_bytes()).unwrap();
                    let change = if was_read[target] { change } else { WHOLE };
                    if members_read(&group)[target] {
                        ever[target] = true;
                        bring(&live, &told, rec, change);
                    } else {
                        assert!(live.get_record(rec).is_none(), "{target} not read, {at}");
                    }
                }

                let kept = encoded(&kept_value(&group));
                let fresh = encoded(&fresh_read(&told, &def, &ever).await);
                let (Ok(kept), Ok(fresh)) = (&kept, &fresh) else {
                    assert_eq!(kept.is_err(), fresh.is_err(), "{kept:?} {fresh:?} {at}");
                    while ring.try_recv().is_ok() {}
                    client = None;
                    unserved += (step == 39) as u64;
                    continue;
                };
                let shown = |bytes: &[u8]| {
                    let mut bytes = std::io::Cursor::new(bytes);
                    wire::decode_pv_field(&desc, &mut bytes, ByteOrder::Little).unwrap()
                };
                let fresh = format!("{:?}", shown(fresh));
                // An unread variant hides from the type what others put in it.
                let mut members = def.channels.iter().zip(&ever);
                let hides = members.any(|(m, read)| !*read && m.def.mapping == FieldMapping::Any);
                if !hides {
                    assert_eq!(format!("{:?}", shown(kept)), fresh, "kept, {at}");
                }
                if ever.iter().all(|read| *read) {
                    assert_eq!(lacks(&desc, &[&kept_value(&group)]), None, "{at}");
                }
                while let Ok(update) = ring.try_recv() {
                    updates += 1;
                    let marks = update.marked.unwrap().into_vec();
                    let bits = wire::marked_changed_bitset(&desc, &marks);
                    let order = ByteOrder::Little;
                    let mut out = Vec::new();
                    wire::encode_pv_field_with_bitset(
                        &update.value,
                        &desc,
                        &bits,
                        0,
                        order,
                        &mut out,
                    )
                    .unwrap_or_else(|e| panic!("update: {e}: {at}"));
                    let client = client.get_or_insert_with(|| shown(kept));
                    let mut bytes = std::io::Cursor::new(&out[..]);
                    let cache = &mut Default::default();
                    wire::decode_pv_field_with_bitset_into(
                        client, &desc, &bits, 0, &mut bytes, order, cache,
                    )
                    .unwrap();
                }
                if let Some(client) = &client
                    && !hides
                {
                    assert_eq!(format!("{client:?}"), fresh, "client, {at}");
                }
            }
        }
        assert!(
            groups > GROUPS / 2 && unserved < groups / 10 && updates > 10 * groups,
            "{groups} groups, {unserved} not served, {updates} updates"
        );
    }

    const GROUPS: u64 = 1000;

    /// A node that `desc` tells of and none of `values` holds.
    fn lacks(desc: &FieldDesc, values: &[&PvField]) -> Option<String> {
        if values.is_empty() {
            return Some(String::new());
        }
        let nodes = values.iter().flat_map(|value| match value {
            PvField::Structure(node) => vec![node],
            PvField::StructureArray(nodes) => nodes.iter().flatten().collect(),
            _ => Vec::new(),
        });
        let nodes: Vec<_> = nodes.collect();
        let (FieldDesc::Structure { fields, .. } | FieldDesc::StructureArray { fields, .. }) = desc
        else {
            return None;
        };
        fields.iter().find_map(|(name, desc)| {
            let held: Vec<_> = nodes.iter().filter_map(|n| n.get_field(name)).collect();
            lacks(desc, &held).map(|lacking| format!("{name}.{lacking}"))
        })
    }

    fn step_time(step: usize) -> std::time::SystemTime {
        std::time::UNIX_EPOCH + Duration::from_secs(1_700_000_000 + step as u64)
    }

    /// A GET of the group of those members that were read.
    async fn fresh_read(db: &Arc<PvDatabase>, def: &GroupPvDef, read: &[bool]) -> PvField {
        let mut def = def.clone();
        let mut read = read.iter();
        def.members.retain(|_| *read.next().unwrap());
        def.finalize();
        let channel = GroupChannel::new(db.clone(), def);
        PvField::Structure(channel.get(&PvStructure::new("")).await.unwrap())
    }

    fn kept_value(group: &GroupDelivery) -> Arc<PvField> {
        group.unposted.lock().kept.value().clone()
    }

    /// Per member whether its record was read, or needs none.
    fn members_read(group: &GroupDelivery) -> Vec<bool> {
        let kept = &group.unposted.lock().kept;
        (0..group.def.channels.len())
            .map(|idx| kept.support(idx).is_some())
            .collect()
    }

    /// An enum member is told by its index, and holds its choices.
    #[epics_base_rs::epics_test]
    async fn an_enum_member_is_told_by_its_index() {
        use crate::qsrv::group::get_nested_field;
        use epics_pva_rs::pvdata::ScalarValue;

        let update = enum_event("e").await;
        let PvField::Structure(value) = &*update.value else {
            panic!("a group's value is a structure");
        };
        assert!(matches!(
            get_nested_field(value, "e.value.index").as_deref(),
            Some(PvField::Scalar(ScalarValue::Int(1)))
        ));
        assert!(get_nested_field(value, "e.value.choices").is_some());
        let marks = update.marked.expect("a marked update").into_vec();
        assert!(marks.contains(&"e.value.index".to_string()), "{marks:?}");
        assert!(!marks.contains(&"e.value".to_string()), "{marks:?}");
    }

    /// One in an array is told by the array, also one named `value`.
    #[epics_base_rs::epics_test]
    async fn an_enum_member_in_an_array_is_told_by_the_array() {
        for (member, array) in [("value[0]", "value"), ("x.value[0]", "x.value")] {
            let update = enum_event(member).await;
            assert_eq!(update.marked.unwrap().into_vec(), [array]);
        }
    }

    /// What a change of a `bi` record posts to a group with that `member` alone.
    async fn enum_event(member: &str) -> MonitorUpdate {
        use epics_base_rs::server::records::bi::BiRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("EN:e", Box::new(BiRecord::new(0)))
            .await
            .unwrap();
        put(&db, "EN:e", "ZNAM", EpicsValue::String("off".into()));
        put(&db, "EN:e", "ONAM", EpicsValue::String("on".into()));
        let cfg = format!(r#"{{ "EN:G": {{ "{member}": {{"+channel": "EN:e.VAL"}} }} }}"#);
        let (group, mut ring) = delivery(&db, &cfg, 4).await;
        deliver_property(&group, 0).await;
        deliver_logged(&group, 0, EpicsValue::Enum(0)).await;
        ring.try_recv().expect("the first post");

        deliver_logged(&group, 0, EpicsValue::Enum(1)).await;
        ring.try_recv().expect("the event posts")
    }

    fn put(db: &PvDatabase, rec: &str, field: &str, value: EpicsValue) {
        let rec = db.get_record(rec).expect("record exists");
        rec.write().record.put_field(field, value).unwrap();
    }

    /// The first post tells of a member what its events brought while the
    /// others' first ones were awaited, as pvxs keeps it in `currentValue`
    /// (`groupsource.cpp:243-280`), not the record's value of now.
    #[epics_base_rs::epics_test]
    async fn the_first_post_tells_no_member_ahead_of_its_waiting_events() {
        let (db, group, mut ring) = two_members("TF", None, 4).await;
        set_value(&db, "TF:a", 9.0);
        deliver_log(&group, 0, 2.0).await;
        deliver_log(&group, 1, 5.0).await;
        assert_eq!(told(&mut ring), [Some(2.0), Some(5.0)]);
        deliver_log(&group, 0, 3.0).await;
        assert_eq!(told(&mut ring), [Some(3.0), None]);
    }

    /// Of a member its event does not refresh, a post holds what that member's
    /// own last event left, not its record's value of now.
    #[epics_base_rs::epics_test]
    async fn a_post_holds_each_member_as_its_last_event_left_it() {
        let (db, group, mut ring) = primed_two_members("TH", 4).await;
        deliver_log(&group, 0, 2.0).await;
        set_value(&db, "TH:a", 9.0);
        deliver_log(&group, 1, 5.0).await;
        ring.try_recv().unwrap();
        let update = ring.try_recv().unwrap();
        assert_eq!(held(&update, "a"), Some(2.0));
        assert_eq!(held(&update, "b"), Some(5.0));
    }

    /// In every order of writes, deliveries and reads by a slow client, the
    /// client sees each member only at values its events brought, in their
    /// order, and at the last one in the end.
    #[epics_base_rs::epics_test]
    async fn no_order_of_events_and_reads_takes_a_member_ahead_or_back() {
        const STEPS: u32 = 6;
        for limit in [1, 2] {
            let (db, group, mut ring) = primed_two_members("TO", limit).await;
            let (mut at, mut seen) = (1.0, [1.0; 2]);
            for order in 0..5usize.pow(STEPS) {
                let mut waiting = [const { std::collections::VecDeque::new() }; 2];
                let mut brought = seen;
                let steps = (0..STEPS).map(|n| order / 5usize.pow(n) % 5);
                // Then all that waits is delivered and read.
                for step in steps.chain([2; 6]).chain([3; 6]).chain([4; 2]) {
                    match step {
                        0 | 1 => {
                            at += 1.0;
                            set_value(&db, ["TO:a", "TO:b"][step], at);
                            waiting[step].push_back(at);
                        }
                        2 | 3 => {
                            if let Some(v) = waiting[step - 2].pop_front() {
                                deliver_log(&group, step - 2, v).await;
                                brought[step - 2] = v;
                            }
                        }
                        _ => {
                            let Ok(update) = ring.try_recv() else {
                                continue;
                            };
                            for (m, v) in told_by(update).into_iter().enumerate() {
                                let v = v.unwrap_or(seen[m]);
                                assert!(
                                    seen[m] <= v && v <= brought[m],
                                    "order {order}, member {m}: {v} after {seen:?}, events up to {brought:?}"
                                );
                                seen[m] = v;
                            }
                        }
                    }
                }
                assert_eq!(seen, brought, "order {order}");
            }
        }
    }

    /// An update is written into the value the posts share; only while a
    /// queued one holds it is it copied, and that one stays as it was.
    #[epics_base_rs::epics_test]
    async fn an_update_copies_the_group_only_while_a_post_is_queued() {
        fn shared(update: &MonitorUpdate) -> *const PvField {
            match &update.value {
                PostValue::Shared(value) => Arc::as_ptr(value),
                PostValue::Owned(_) => panic!("a group's post shares its value"),
            }
        }

        let (_db, group, ring) = primed_two_members("TA", 4).await;
        let mut ring = ring.whole();
        deliver_log(&group, 0, 2.0).await;
        let first = shared(&ring.try_recv().unwrap());
        deliver_log(&group, 0, 3.0).await;
        assert_eq!(shared(&ring.try_recv().unwrap()), first);

        deliver_log(&group, 0, 4.0).await;
        deliver_log(&group, 0, 5.0).await;
        let queued = ring.try_recv().unwrap();
        let next = ring.try_recv().unwrap();
        assert_ne!(shared(&queued), shared(&next));
        assert_eq!(
            (held(&queued, "a"), held(&next, "a")),
            (Some(4.0), Some(5.0))
        );
    }

    /// The ring of a reader of marked leaves lets go of the group: the event
    /// writes where it is, and what is queued keeps its marked leaves. An
    /// update already taken stays as it was, and only for it is the group
    /// copied.
    #[epics_base_rs::epics_test]
    async fn a_queued_update_is_let_go_of_and_a_taken_one_is_not_touched() {
        let kept = |group: &GroupDelivery| Arc::as_ptr(group.unposted.lock().kept.value());

        let (_db, group, mut ring) = primed_two_members("TG", 4).await;
        let at = kept(&group);
        deliver_log(&group, 0, 2.0).await;
        deliver_log(&group, 1, 3.0).await;
        assert_eq!(kept(&group), at, "the group was copied for a queued update");
        let queued = ring.try_recv().unwrap();
        assert_eq!([held(&queued, "a"), held(&queued, "b")], [Some(2.0), None]);
        assert_eq!(told_by(queued), [Some(2.0), None]);

        let taken = ring.try_recv().unwrap();
        deliver_log(&group, 0, 4.0).await;
        assert_ne!(kept(&group), at, "the group of a taken update was written");
        let next = ring.try_recv().unwrap();
        for (update, a, marked) in [
            (taken, 2.0, [None, Some(3.0)]),
            (next, 4.0, [Some(4.0), None]),
        ] {
            assert!(matches!(update.value, PostValue::Shared(_)));
            assert_eq!(
                [held(&update, "a"), held(&update, "b")],
                [Some(a), Some(3.0)]
            );
            assert_eq!(told_by(update), marked);
        }
    }

    /// `poll` hands on the whole group, however many updates are queued.
    #[epics_base_rs::epics_test]
    async fn poll_hands_on_the_whole_group_with_more_updates_queued() {
        use epics_pva_rs::pvdata::ScalarValue;

        let db = Arc::new(PvDatabase::new());
        for rec in ["PW:a", "PW:b"] {
            db.add_record(rec, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let cfg = r#"{ "PW:G": {
            "a": {"+channel": "PW:a.VAL", "+type": "plain"},
            "b": {"+channel": "PW:b.VAL", "+type": "plain"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(GroupPump::new());
        mon.start().await.expect("start");
        db.events_delivered().await;
        for (rec, v) in [
            ("PW:a", 2.0),
            ("PW:b", 3.0),
            ("PW:a", 4.0),
            ("PW:b", 5.0),
            ("PW:a", 6.0),
        ] {
            db.put_record_field_from_ca(rec, "VAL", EpicsValue::Double(v))
                .await
                .unwrap();
            db.events_delivered().await;
        }
        for whole in [[2.0, 3.0], [4.0, 3.0], [4.0, 5.0], [6.0, 5.0]] {
            let polled =
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, mon.poll())
                    .await
                    .expect("an update")
                    .expect("the monitor runs");
            for (member, v) in ["a", "b"].into_iter().zip(whole) {
                let member = polled.value.get_field(member);
                let v = PvField::Scalar(ScalarValue::Double(v));
                assert_eq!(member, Some(&v), "of {whole:?}");
            }
        }
        mon.stop().await;
    }

    /// A member another one triggers is read from its record at that event and
    /// marked (`groupsource.cpp:331-343`).
    #[epics_base_rs::epics_test]
    async fn a_trigger_reads_its_target_from_the_record() {
        for trigger in ["*", "a,b"] {
            let (db, group, mut ring) = two_members("TT", Some(trigger), 4).await;
            prime(&group, &mut ring).await;
            set_value(&db, "TT:a", 9.0);
            set_value(&db, "TT:b", 7.0);
            deliver_log(&group, 0, 2.0).await;
            assert_eq!(told(&mut ring), [Some(2.0), Some(7.0)], "{trigger}");
        }
    }

    /// An event takes no lock of a record it does not refresh, as pvxs locks
    /// `field.lock` alone (`groupsource.cpp:326`).
    #[epics_base_rs::epics_test]
    async fn an_event_waits_for_no_record_it_does_not_refresh() {
        use std::sync::mpsc;

        let (db, group, mut ring) = primed_two_members("TL", 4).await;
        let (locked, is_locked) = mpsc::channel();
        let (release, released) = mpsc::channel::<()>();
        let holder = std::thread::spawn(move || {
            let rec = db.get_record("TL:b").unwrap();
            let _b = rec.write();
            locked.send(()).unwrap();
            released.recv_timeout(fact_budget::FACT_BUDGET).is_ok()
        });
        is_locked.recv().unwrap();
        // One that brings the member nothing, and one that brings its value.
        let (kind, value) = (MemberEventKind::Value, EpicsValue::Double(1.5));
        deliver_event(&group, 0, kind, value, EventMask::LOG).await;
        deliver_log(&group, 0, 2.0).await;
        let _ = release.send(());
        assert!(holder.join().unwrap(), "an event waited for b's record");
        assert_eq!(told(&mut ring), [Some(2.0), None]);
    }

    /// A property event brings the member's metadata and not the value its
    /// record has by then (`groupsource.cpp:371-378`).
    #[epics_base_rs::epics_test]
    async fn a_property_event_brings_no_value() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("TP:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let cfg = r#"{ "TP:G": { "a": {"+channel": "TP:a.VAL", "+type": "scalar"} } }"#;
        let (group, mut ring) = delivery(&db, cfg, 4).await;
        deliver_log(&group, 0, 2.0).await;
        assert!(ring.try_recv().is_err(), "a post before the property event");
        deliver_property(&group, 0).await;
        assert_eq!(held(&ring.try_recv().unwrap(), "a.value"), Some(2.0));

        set_value(&db, "TP:a", 9.0);
        put(&db, "TP:a", "HOPR", EpicsValue::Double(80.0));
        deliver_property(&group, 0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(held(&update, "a.value"), Some(2.0));
        assert_eq!(held(&update, "a.display.limitHigh"), Some(80.0));
        let marks = update.marked.unwrap().into_vec();
        assert!(
            marks.iter().any(|m| m == "a.display.limitHigh"),
            "{marks:?}"
        );
        assert!(!marks.iter().any(|m| m == "a.value"), "{marks:?}");
    }

    /// A START after a STOP brings each member to its record: what the kept
    /// value missed in between is not told as current.
    #[epics_base_rs::epics_test]
    async fn a_start_after_a_stop_tells_what_changed_in_between() {
        let db = Arc::new(PvDatabase::new());
        for rec in ["SS:a", "SS:b"] {
            let record = Box::new(AiRecord::new(1.0));
            db.add_record(rec, record).await.unwrap();
        }
        let cfg = r#"{ "SS:G": {
            "a": {"+channel": "SS:a.VAL", "+type": "plain"},
            "b": {"+channel": "SS:b.VAL", "+type": "plain"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("start");
        let mut ring = mon.take_updates().expect("the ring");
        let mut next = async || {
            let update =
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, ring.recv())
                    .await
                    .expect("an update of the group")
                    .expect("ring open");
            ["a", "b"].map(|m| held(&update, m))
        };
        for h in mon.activation_handles() {
            h.enable(&db).await;
        }
        assert_eq!(next().await, [Some(1.0); 2]);

        for h in mon.activation_handles() {
            h.set_active(false).await;
        }
        set_value(&db, "SS:a", 2.0);
        set_value(&db, "SS:b", 3.0);
        for h in mon.activation_handles() {
            h.enable(&db).await;
        }
        assert_eq!(next().await, [Some(2.0), Some(1.0)]);
        assert_eq!(next().await, [Some(2.0), Some(3.0)]);
    }

    /// What a client that keeps only marked leaves holds of a group of `v`, a
    /// scalar, `p`, a plain and `m`, a meta member.
    #[derive(Debug, Default)]
    struct Holds {
        v: Option<f64>,
        v_alarm: Option<(i32, String)>,
        p: Option<f64>,
        m_alarm: Option<(i32, String)>,
        /// The marks of the last update.
        marks: Vec<String>,
    }

    impl Holds {
        fn take(&mut self, update: MonitorUpdate) {
            use crate::qsrv::group::get_nested_field;
            use epics_pva_rs::pvdata::ScalarValue;

            let PvField::Structure(value) = &*update.value else {
                panic!("a group's value is a structure");
            };
            let alarm = |member: &str| {
                let leaf = |name| get_nested_field(value, &format!("{member}.alarm.{name}"));
                let severity = match leaf("severity").as_deref() {
                    Some(PvField::Scalar(ScalarValue::Int(s))) => *s,
                    other => panic!("no severity: {other:?}"),
                };
                let message = match leaf("message").as_deref() {
                    Some(PvField::Scalar(ScalarValue::String(m))) => m.to_string(),
                    other => panic!("no message: {other:?}"),
                };
                Some((severity, message))
            };
            self.marks = update.marked.clone().expect("marks").into_vec();
            for mark in &self.marks {
                match &mark[..] {
                    "v.value" => self.v = held(&update, "v.value"),
                    "v.alarm" => self.v_alarm = alarm("v"),
                    "p" => self.p = held(&update, "p"),
                    "m.alarm" => self.m_alarm = alarm("m"),
                    _ => {}
                }
            }
        }

        /// Take updates until `v` and `p` are `value`.
        async fn to(&mut self, ring: &mut MonitorRing<MonitorUpdate>, value: f64) {
            while (self.v, self.p) != (Some(value), Some(value)) {
                let next = ring.recv();
                let update = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, next)
                    .await
                    .unwrap_or_else(|_| panic!("{value} never came: {self:?}"))
                    .expect("ring open");
                self.take(update);
            }
        }

        fn severity(&self) -> i32 {
            self.v_alarm.as_ref().expect("an alarm was marked").0
        }
    }

    /// A started group of a field of record `{prefix}:x` that is not its
    /// value, 50 and above it MAJOR.
    async fn group_of_a_field(prefix: &str, atomic: bool) -> (Arc<PvDatabase>, GroupMonitor) {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                &format!(
                    r#"record(ai, "{prefix}:x") {{ field(HIHI, "50") field(HHSV, "MAJOR") }}"#
                ),
                &Default::default(),
            )
            .expect("the record")
            .build()
            .await
            .expect("the database");
        let cfg = format!(
            r#"{{ "{prefix}:G": {{ "+atomic": {atomic},
                "v": {{"+channel": "{prefix}:x.HIHI", "+type": "scalar"}},
                "p": {{"+channel": "{prefix}:x.HIHI", "+type": "plain"}},
                "m": {{"+channel": "{prefix}:x.VAL", "+type": "meta"}}
            }} }}"#
        );
        let def = parse_group_config(&cfg).unwrap().pop().unwrap();
        let mut mon = GroupMonitor::new(db.clone(), def);
        mon.start().await.expect("start");
        (db, mon)
    }

    async fn put_from_ca(db: &PvDatabase, prefix: &str, field: &str, v: f64) {
        db.put_record_field_from_ca_no_notify(&format!("{prefix}:x"), field, EpicsValue::Double(v))
            .await
            .expect("put");
    }

    /// A field's post carries the record's alarm and no DBE_ALARM: the alarm is
    /// marked when it is not the one the member told last, and only then.
    #[epics_base_rs::epics_test]
    async fn a_member_of_a_field_tells_the_alarm_its_post_carries() {
        for (prefix, atomic) in [("FA", true), ("FN", false)] {
            let (db, mut mon) = group_of_a_field(prefix, atomic).await;
            let mut ring = mon.take_updates().expect("the ring");
            for h in mon.activation_handles() {
                h.enable(&db).await;
            }
            let mut holds = Holds::default();
            holds.to(&mut ring, 50.0).await;
            assert_eq!(holds.severity(), 3, "{prefix}: INVALID at the connect");

            put_from_ca(&db, prefix, "VAL", 1.0).await;
            put_from_ca(&db, prefix, "HIHI", 70.0).await;
            holds.to(&mut ring, 70.0).await;
            assert_eq!(holds.severity(), 0, "{prefix}: processed since");

            put_from_ca(&db, prefix, "VAL", 100.0).await;
            put_from_ca(&db, prefix, "HIHI", 71.0).await;
            holds.to(&mut ring, 71.0).await;
            assert_eq!(holds.severity(), 2, "{prefix}: MAJOR since");

            put_from_ca(&db, prefix, "HIHI", 72.0).await;
            let mut marks = Vec::new();
            while (holds.v, holds.p) != (Some(72.0), Some(72.0)) {
                holds.take(ring.recv().await.expect("ring open"));
                marks.append(&mut holds.marks);
            }
            assert!(
                !marks.iter().any(|m| m.contains("alarm")),
                "{prefix}: an alarm told already is not told again: {marks:?}"
            );
            let m_alarm = holds.m_alarm.expect("marked at the connect");
            assert_eq!(m_alarm.0, 2, "{prefix}: a meta member hears alarms itself");
        }
    }

    /// The same where the alarm changes while the monitor is stopped.
    #[epics_base_rs::epics_test]
    async fn a_member_stopped_over_an_alarm_tells_it_when_started() {
        let (db, mut mon) = group_of_a_field("FS", true).await;
        let mut ring = mon.take_updates().expect("the ring");
        for h in mon.activation_handles() {
            h.enable(&db).await;
        }
        let mut holds = Holds::default();
        holds.to(&mut ring, 50.0).await;
        for h in mon.activation_handles() {
            h.set_active(false).await;
        }
        put_from_ca(&db, "FS", "VAL", 100.0).await;
        put_from_ca(&db, "FS", "HIHI", 71.0).await;
        for h in mon.activation_handles() {
            h.enable(&db).await;
        }
        holds.to(&mut ring, 71.0).await;
        assert_eq!(holds.severity(), 2);
        put_from_ca(&db, "FS", "VAL", 1.0).await;
        put_from_ca(&db, "FS", "HIHI", 72.0).await;
        holds.to(&mut ring, 72.0).await;
        assert_eq!(holds.severity(), 0);
    }

    /// A change of the message alone is a change of the alarm.
    #[epics_base_rs::epics_test]
    async fn a_member_tells_a_message_that_changed_alone() {
        use epics_base_rs::server::snapshot::Snapshot;

        let db = Arc::new(PvDatabase::new());
        db.add_record("FM:x", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let cfg = r#"{ "FM:G": { "v": {"+channel": "FM:x.VAL", "+type": "scalar"} } }"#;
        let (group, mut ring) = delivery(&db, cfg, 4).await;
        deliver_property(&group, 0).await;
        prime(&group, &mut ring).await;
        for (said, marked) in [("low", true), ("low", false), ("lower", true)] {
            let mut log =
                Snapshot::new(EpicsValue::Double(1.0), 5, 2, std::time::SystemTime::now());
            log.alarm.amsg = said.into();
            let member = MemberDelivery {
                group: group.clone(),
                member_index: 0,
                kind: MemberEventKind::Value,
            };
            let event = MonitorEvent::post_log(&log, 0, EventMask::VALUE);
            member.deliver(event).await;
            let marks = ring.try_recv().expect("a post").marked.expect("marks");
            let marks = marks.into_vec();
            assert_eq!(
                marks.iter().any(|m| m == "v.alarm"),
                marked,
                "{said}: {marks:?}"
            );
        }
    }

    /// Nor does a property or an alarm event while the first post is awaited:
    /// the value marked by then keeps what it was read with.
    #[epics_base_rs::epics_test]
    async fn an_event_without_a_value_takes_no_marked_one_ahead() {
        let db = Arc::new(PvDatabase::new());
        for rec in ["NV:a", "NV:b"] {
            db.add_record(rec, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let cfg = r#"{ "NV:G": {
            "a": {"+channel": "NV:a.VAL", "+type": "scalar"},
            "b": {"+channel": "NV:b.VAL", "+type": "scalar"}
        } }"#;
        let (group, mut ring) = delivery(&db, cfg, 8).await;
        deliver_log(&group, 0, 1.0).await;
        set_value(&db, "NV:a", 5.0);
        deliver_property(&group, 0).await;
        let (value, live) = (MemberEventKind::Value, EpicsValue::Double(5.0));
        deliver_event(&group, 0, value, live, EventMask::ALARM).await;
        deliver_log(&group, 1, 1.0).await;
        assert!(ring.try_recv().is_err(), "a post before b is complete");
        deliver_property(&group, 1).await;

        for told in [1.0, 2.0, 3.0, 4.0, 5.0] {
            if told > 1.0 {
                deliver_log(&group, 0, told).await;
            }
            let update = ring.try_recv().expect("a post");
            assert_eq!(held(&update, "a.value"), Some(told));
            let marks = update.marked.unwrap().into_vec();
            assert!(marks.iter().any(|m| m == "a.value"), "{marks:?}");
        }
    }

    /// Two members in elements of one array are written each into its own.
    #[epics_base_rs::epics_test]
    async fn an_event_writes_its_own_element_of_an_array() {
        let db = Arc::new(PvDatabase::new());
        for rec in ["TE:a", "TE:b"] {
            db.add_record(rec, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let cfg = r#"{ "TE:G": {
            "x[0].v": {"+channel": "TE:a.VAL", "+type": "plain"},
            "x[1].v": {"+channel": "TE:b.VAL", "+type": "plain"}
        } }"#;
        let (group, mut ring) = delivery(&db, cfg, 4).await;
        prime(&group, &mut ring).await;
        set_value(&db, "TE:a", 9.0);
        deliver_log(&group, 1, 5.0).await;
        let update = ring.try_recv().unwrap();
        assert_eq!(held(&update, "x[0].v"), Some(1.0));
        assert_eq!(held(&update, "x[1].v"), Some(5.0));
        assert_eq!(update.marked.unwrap().into_vec(), ["x"]);
    }

    /// An array is marked and kept once, however many of its elements an event
    /// writes, and a member is not taken for one whose name begins alike.
    #[epics_base_rs::epics_test]
    async fn members_in_one_array_mark_it_once() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("TO:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let of = |name: &str| format!(r#""{name}": {{"+channel": "TO:a.VAL", "+type": "plain"}}"#);
        let mut members = vec![
            of("member1"),
            of("member10"),
            r#""x[1]": {"+channel": "TO:a.VAL", "+type": "meta"}"#.into(),
            r#""x[10].v": {"+channel": "TO:a.VAL", "+type": "plain",
                "+trigger": "member1,member10,x[1],x[1].v,x[2].v,x[10].v"}"#
                .into(),
        ];
        members.extend((0..10).map(|n| of(&format!("x[{n}].v"))));
        members.extend((0..120).map(|n| of(&format!("other{n}"))));
        let cfg = format!(r#"{{ "TO:G": {{ {} }} }}"#, members.join(", "));
        let (group, mut ring) = delivery(&db, &cfg, 4).await;
        let mut channels = group.def.channels.iter();
        let tenth = channels.position(|m| m.def.field_name == "x[10].v");
        for idx in 0..group.def.channels.len() {
            deliver_property(&group, idx).await;
        }
        prime(&group, &mut ring).await;
        while ring.try_recv().is_ok() {}
        for n in [5.0, 6.0] {
            set_value(&db, "TO:a", 10.0 * n);
            deliver_log(&group, tenth.unwrap(), n).await;
        }
        for (n, alone) in [(5.0, true), (6.0, false)] {
            let update = ring.try_recv().unwrap();
            assert_eq!(matches!(update.value, PostValue::Owned(_)), alone);
            assert_eq!(held(&update, "x[10].v"), Some(n));
            for name in ["member1", "member10", "x[1].v", "x[2].v"] {
                assert_eq!(held(&update, name), Some(10.0 * n), "{name}");
            }
            assert_eq!(held(&update, "x[3].v"), Some(1.0));
            assert_eq!(held(&update, "other0"), (!alone).then_some(1.0));
            assert_eq!(
                update.marked.unwrap().into_vec(),
                ["member1", "member10", "x"]
            );
        }
    }

    /// A queued update is let go of only where a copy of what it marks costs
    /// less than one of the whole group: six each for four plain members,
    /// against one each for the group, its members and the four of `record`.
    #[epics_base_rs::epics_test]
    async fn an_update_that_marks_much_of_its_group_stays_whole() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("TM:a", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        for (members, alone) in [(22, false), (23, true)] {
            let member = |n| {
                let on = if n == 0 { "m0,m1,m2,m3" } else { "" };
                format!(
                    r#""m{n}": {{"+channel": "TM:a.VAL", "+type": "plain", "+trigger": "{on}"}}"#
                )
            };
            let members: Vec<_> = (0..members).map(member).collect();
            let cfg = format!(r#"{{ "TM:G": {{ {} }} }}"#, members.join(", "));
            let (group, mut ring) = delivery(&db, &cfg, 4).await;
            set_value(&db, "TM:a", 1.0);
            prime(&group, &mut ring).await;
            for n in [5.0, 6.0] {
                set_value(&db, "TM:a", 10.0 * n);
                deliver_log(&group, 0, n).await;
            }
            let first = ring.try_recv().unwrap();
            assert_eq!(matches!(first.value, PostValue::Owned(_)), alone);
            let m = |n: usize| held(&first, &format!("m{n}"));
            assert_eq!([m(0), m(1), m(3)], [Some(5.0), Some(50.0), Some(50.0)]);
            assert_eq!(m(4), (!alone).then_some(1.0));
            assert_eq!(held(&ring.try_recv().unwrap(), "m3"), Some(60.0));
        }
    }

    /// Until every member has delivered, the marks of the others' posts wait
    /// as pvxs keeps them, a bit per field of the one `currentValue`
    /// (`groupsource.cpp:243-280`), so what waits is bounded by the group.
    #[tokio::test]
    async fn a_member_that_never_delivers_lets_no_marks_pile_up() {
        let db = Arc::new(PvDatabase::new());
        for rec in ["TW:a", "TW:b", "TW:late"] {
            db.add_record(rec, Box::new(AiRecord::new(1.0)))
                .await
                .unwrap();
        }
        let cfg = r#"{ "TW:G": {
            "a": {"+channel": "TW:a.VAL", "+type": "plain", "+trigger": "a,b"},
            "b": {"+channel": "TW:b.VAL", "+type": "plain", "+trigger": "*"},
            "late": {"+channel": "TW:late.VAL", "+type": "plain"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let (updates, mut ring) = MonitorRing::bounded(4);
        let group = Arc::new(GroupDelivery::new(
            def.clone(),
            GroupChannel::new(db.clone(), def),
            updates,
        ));
        deliver_value(&group, 0).await;
        deliver_value(&group, 1).await;
        let waiting = group.unposted.lock().marked.len();
        for post in 0..10_000 {
            deliver_value(&group, post % 2).await;
        }
        assert_eq!(group.unposted.lock().marked.len(), waiting);

        deliver_value(&group, 2).await;
        let mut marks = ring.recv().await.unwrap().marked.unwrap().into_vec();
        marks.sort_unstable();
        assert_eq!(
            marks,
            [
                "a",
                "b",
                "late",
                "record._options.atomic",
                "record._options.queueSize"
            ]
        );
        assert!(group.unposted.lock().marked.is_empty());
    }

    /// softIocPVX 1.5.3's first update of `G` (`pvxmonitor -F delta G`, the
    /// same with any `record[DBE=..]`) on `A` (ai, VAL 1.5, EGU mm, PREC 2)
    /// and `B` (longin, VAL 3), the group below: `m` and `p` trigger nothing,
    /// so no event marks them, and `a`'s value leaves come from `b`'s trigger.
    const SEEDED_G: &str = "a.alarm.message a.alarm.severity a.alarm.status \
        a.control.limitHigh a.control.limitLow a.display.description \
        a.display.form.choices a.display.form.index a.display.limitHigh \
        a.display.limitLow a.display.precision a.display.units \
        a.timeStamp.nanoseconds a.timeStamp.secondsPastEpoch a.timeStamp.userTag \
        a.value a.valueAlarm.highAlarmLimit a.valueAlarm.highWarningLimit \
        a.valueAlarm.lowAlarmLimit a.valueAlarm.lowWarningLimit b.alarm.message \
        b.alarm.severity b.alarm.status b.control.limitHigh b.control.limitLow \
        b.display.description b.display.form.choices b.display.form.index \
        b.display.limitHigh b.display.limitLow b.display.units \
        b.timeStamp.nanoseconds b.timeStamp.secondsPastEpoch b.timeStamp.userTag \
        b.value b.valueAlarm.highAlarmLimit b.valueAlarm.highWarningLimit \
        b.valueAlarm.lowAlarmLimit b.valueAlarm.lowWarningLimit \
        record._options.atomic record._options.queueSize";

    /// START enables every member subscription, and the first post waits
    /// for all of them and marks what their events assign
    /// (`groupsource.cpp:256-297`).
    #[tokio::test]
    async fn the_first_group_update_marks_what_its_member_seeds_assign_as_softiocpvx() {
        use epics_base_rs::server::records::longin::LonginRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("A", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();
        db.add_record("B", Box::new(LonginRecord::new(3)))
            .await
            .unwrap();
        for (field, v) in [
            ("EGU", EpicsValue::String("mm".into())),
            ("PREC", EpicsValue::Short(2)),
        ] {
            db.get_record("A")
                .unwrap()
                .write()
                .record
                .put_field(field, v)
                .unwrap();
        }
        let cfg = r#"{ "G": {
            "a": {"+channel": "A.VAL"},
            "m": {"+channel": "A.VAL", "+type": "meta"},
            "p": {"+channel": "A.VAL", "+type": "plain"},
            "b": {"+channel": "B.VAL", "+trigger": "a,b"}
        } }"#;
        let def = parse_group_config(cfg).unwrap().pop().unwrap();
        let pump = GroupPump::new();
        let mut mon = GroupMonitor::new(db.clone(), def).with_pump(pump.clone());
        mon.start().await.expect("start");
        let mut ring = mon.take_updates().expect("the ring");
        for h in mon.activation_handles() {
            h.enable(&db).await;
        }
        let first = tokio::time::timeout(Duration::from_secs(2), ring.recv())
            .await
            .expect("the first update")
            .expect("ring open");
        // A marked structure is every leaf under it on the wire.
        fn leaves(at: &PvField, path: String, out: &mut Vec<String>) {
            match at {
                PvField::Structure(s) => {
                    for (name, f) in &s.fields {
                        leaves(f, format!("{path}.{name}"), out);
                    }
                }
                _ => out.push(path),
            }
        }
        let PvField::Structure(root) = &*first.value else {
            panic!("a group is a structure");
        };
        let mut marked = Vec::new();
        for path in first.marked.expect("a marked update").into_vec() {
            let mut at = root
                .get_field(path.split('.').next().unwrap())
                .expect("marked");
            for name in path.split('.').skip(1) {
                let PvField::Structure(s) = at else {
                    panic!("{path}")
                };
                at = s.get_field(name).expect("marked");
            }
            leaves(at, path, &mut marked);
        }
        marked.sort_unstable();
        let want: Vec<&str> = SEEDED_G.split_whitespace().collect();
        assert_eq!(marked, want);
        assert!(
            tokio::time::timeout(Duration::from_millis(200), ring.recv())
                .await
                .is_err(),
            "the seeds post once"
        );
        drop(mon);
        wait_drain_stopped(&pump).await;
    }
}
