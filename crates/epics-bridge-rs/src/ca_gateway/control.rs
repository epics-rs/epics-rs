//! Internal command/control PVs.
//!
//! C ca-gateway publishes a set of writable "flag" PVs under the stats
//! prefix that let operators trigger command-file execution, reports,
//! an access/pvlist reload, and shutdown by `caput`-ing a positive value
//! — the cross-platform alternative to Unix SIGUSR1. The control PVs are
//! `statCommandFlag`, `statReport1Flag`, `statReport2Flag`,
//! `statReport3Flag`, `statNewAsFlag`, `statQuitFlag`, and
//! `statQuitServerFlag` (`gateServer.h:136-147`), published as
//! `<prefix>:<name>` by `initStats()` (`gateServer.cc:1877-2102`).
//!
//! A client write to one of these PVs invokes `gateStat::write()` →
//! `serv->processStat(type, val)` (`gateStat.cc:253-265`), which maps a
//! positive write to the matching control flag (`gateServer.cc:1838-1875`);
//! the main loop then executes the corresponding command and resets the
//! PV value to zero (`gateServer.cc:336-379`).
//!
//! This module mirrors that flag model exactly: each flag PV carries a
//! [`WriteHook`] that, on a positive write, RAISES a shared boolean flag in
//! [`ControlFlags`] (it does not enqueue a discrete command) and wakes the
//! single control owner. The owner (`spawn_control_owner`) drains the
//! raised flags once per pass in C's fixed main-loop order — `commandFlag`,
//! `report1Flag`, `report2Flag`, `report3Flag`, `newAsFlag`, `quitFlag`,
//! `quitServerFlag` (`gateServer.cc:336-379`) — dispatching each through the
//! same `CommandHandler` the SIGUSR1 path uses and resetting each consumed
//! flag PV back to zero. Multiple positive writes to one flag before a pass
//! therefore collapse to a single action, and a burst of different flags
//! runs in main-loop order, not client write order.

// RTEMS-EXEC-MODEL-ALLOW(3): checked - these run and pass in the exec-backend
// suite.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::error::DbStatus;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::{PvWrite, WriteContext, WriteForward, WriteHook, forward_at_once};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use tokio::sync::Notify;

#[cfg(tokio_backend)]
use super::command::CommandHandler;
use super::command::GatewayCommand;
use super::stats::{OwnPvInfo, publish_own_pv};

/// The control action a flag PV triggers when written with a positive
/// value. Mirrors C `gateServer::processStat`'s flag fan-out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlTrigger {
    /// `commandFlag` → execute the configured command file (like SIGUSR1).
    CommandFile,
    /// `report1Flag` → full state report.
    Report1,
    /// `report2Flag` → summary report.
    Report2,
    /// `report3Flag` → access-security report.
    Report3,
    /// `newAsFlag` → reload access security + pvlist (C `newAs`).
    NewAs,
    /// `quitFlag` → graceful gateway shutdown; a supervisor starts the next.
    Quit,
    /// `quitServerFlag` → graceful gateway shutdown, the supervisor's too.
    QuitServer,
}

/// How a gateway that ran without an error ended, for its supervisor
/// (`GatewayServer::run_to_end`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunEnd {
    /// This gateway ended, by `quitFlag` or of itself: C's parent forks the
    /// next one.
    Quit,
    /// `quitServerFlag`, SIGTERM, SIGINT or a `ShutdownHandle` asked for the
    /// end: no gateway follows.
    QuitServer,
}

/// Shared control-flag state, owned by the single control task.
///
/// C ca-gateway does not enqueue a discrete command per write: a `caput` of
/// a positive value to a control PV raises a boolean server flag
/// (`gateStat::write` → `processStat`, `gateStat.cc:253-265` /
/// `gateServer.cc:1838-1875`). The gateway main loop later consumes those
/// booleans once per pass in a FIXED order — `commandFlag`, `report1Flag`,
/// `report2Flag`, `report3Flag`, `newAsFlag`, `quitFlag`, `quitServerFlag`
/// (`gateServer.cc:336-379`) — resetting each PV after its action. This
/// type is the Rust analogue: one [`AtomicBool`] per flag plus a [`Notify`]
/// to wake the owner. Because a write only sets a bool, repeated writes
/// before a pass collapse to one action, and the owner's fixed drain order
/// — not client write order — sequences a burst of different flags.
pub struct ControlFlags {
    /// Stats prefix with separator already applied; control PV names are
    /// `<prefix><suffix>` (the owner derives reset targets from this).
    prefix: String,
    command: AtomicBool,
    report1: AtomicBool,
    report2: AtomicBool,
    report3: AtomicBool,
    new_as: AtomicBool,
    pub(super) quit: AtomicBool,
    quit_server: AtomicBool,
    /// Whether the end the owner asked for is `quitServerFlag`'s.
    ends_server: AtomicBool,
    /// Wakes the owner when any flag is raised. A `notify_one` permit is
    /// retained if the owner is not currently waiting, so no raise that
    /// lands mid-drain is lost — the owner re-drains on the next pass.
    wake: Notify,
    /// Tells a reload the owner waits for that a quit was put.
    quit_put: Notify,
}

impl ControlFlags {
    fn new(prefix: String) -> Self {
        Self {
            prefix,
            command: AtomicBool::new(false),
            report1: AtomicBool::new(false),
            report2: AtomicBool::new(false),
            report3: AtomicBool::new(false),
            new_as: AtomicBool::new(false),
            quit: AtomicBool::new(false),
            quit_server: AtomicBool::new(false),
            ends_server: AtomicBool::new(false),
            wake: Notify::new(),
            quit_put: Notify::new(),
        }
    }

    /// Select the flag cell for a trigger.
    fn cell(&self, trigger: ControlTrigger) -> &AtomicBool {
        match trigger {
            ControlTrigger::CommandFile => &self.command,
            ControlTrigger::Report1 => &self.report1,
            ControlTrigger::Report2 => &self.report2,
            ControlTrigger::Report3 => &self.report3,
            ControlTrigger::NewAs => &self.new_as,
            ControlTrigger::Quit => &self.quit,
            ControlTrigger::QuitServer => &self.quit_server,
        }
    }

    /// Raise the flag for `trigger` and wake the owner. Called from the
    /// control PV write hook on a positive write. Idempotent within a pass:
    /// a second raise before the owner consumes the flag collapses to one
    /// action (C `setStat`/main-loop semantics).
    fn raise(&self, trigger: ControlTrigger) {
        self.cell(trigger).store(true, Ordering::Relaxed);
        self.wake.notify_one();
        if matches!(trigger, ControlTrigger::Quit | ControlTrigger::QuitServer) {
            self.quit_put.notify_waiters();
        }
    }

    /// Returns once a quit is put, or at once with one the owner has yet to
    /// take.
    #[cfg(tokio_backend)]
    pub(super) async fn quit_put(&self) {
        let put = self.quit_put.notified();
        if !self.quit.load(Ordering::Relaxed) && !self.quit_server.load(Ordering::Relaxed) {
            put.await;
        }
    }

    /// What the owner's shutdown signal asks for, once it was given.
    pub(super) fn run_end(&self) -> RunEnd {
        if self.ends_server.load(Ordering::Acquire) {
            RunEnd::QuitServer
        } else {
            RunEnd::Quit
        }
    }

    /// The full PV name for a control flag suffix under this prefix.
    fn pv_name(&self, suffix: &str) -> String {
        format!("{}{suffix}", self.prefix)
    }
}

/// Flag PV suffix, description and trigger. The suffixes match C's stat PV base
/// names (`gateServer.h:136-147`); published as `<prefix><suffix>`.
const CONTROL_FLAGS: &[(&str, &str, ControlTrigger)] = &[
    ("commandFlag", "Command Flag", ControlTrigger::CommandFile),
    ("report1Flag", "Report 1 Flag", ControlTrigger::Report1),
    ("report2Flag", "Report 2 Flag", ControlTrigger::Report2),
    ("report3Flag", "Report 3 Flag", ControlTrigger::Report3),
    ("newAsFlag", "New AS Flag", ControlTrigger::NewAs),
    ("quitFlag", "Quit Flag", ControlTrigger::Quit),
    (
        "quitServerFlag",
        "Quit Server Flag",
        ControlTrigger::QuitServer,
    ),
];

/// The number `value` puts to a flag PV, by the rule a scalar put to a
/// DBF_DOUBLE field has (`c_parse::put_string`). C's gdd reads a string as hex
/// where it is no decimal, so that "abc" raises a flag there.
fn put_number(value: &EpicsValue) -> Option<f64> {
    match value.head(1).get_convert(DbFieldType::Double).ok()? {
        EpicsValue::Double(number) => Some(number),
        EpicsValue::DoubleArray(numbers) => numbers.first().copied(),
        _ => None,
    }
}

/// Build the [`WriteHook`] for one control flag PV: on a positive write,
/// RAISE the trigger's shared flag and wake the owner. Reads/zero-writes
/// (including the owner's own reset to 0) are inert, so a reset never
/// re-raises.
fn control_write_hook(trigger: ControlTrigger, flags: Arc<ControlFlags>) -> WriteHook {
    Arc::new(move |write: PvWrite, _ctx: WriteContext| {
        let flags = flags.clone();
        Box::pin(async move {
            let number = match &write {
                PvWrite::Value(value) => put_number(value).ok_or(DbStatus::CAS_NO_CONVERT)?,
                PvWrite::AlarmAck(..) => 0.0,
            };
            // `gateStat::write` completes at once (S_casApp_success). An
            // alarm acknowledgement is no value to it: `smartCopy` refuses the
            // ack gdd (gddAppTable.cc:532-538), so the stat is processed again
            // with the value it holds, which a flag PV here holds at zero.
            let raise: WriteForward = forward_at_once(move |done| {
                if number > 0.0 {
                    flags.raise(trigger);
                }
                if let Some(done) = done {
                    done.succeed();
                }
                Ok(())
            });
            Ok::<_, DbStatus>(raise)
        })
    })
}

/// Publish the C-compatible control flag PVs under `prefix`, each wired to
/// raise its shared flag on a positive write. No-op when `prefix` is empty
/// (stats disabled). Returns the shared [`ControlFlags`] the owner task
/// drains (and the hooks raise into).
///
/// They carry no access check of their own: a gateway's clients reach them
/// through served PVs, which have it (`UpstreamManager::serve_own`).
pub async fn publish_control_pvs(db: &PvDatabase, prefix: &str) -> Option<Arc<ControlFlags>> {
    if prefix.is_empty() {
        return None;
    }
    let flags = Arc::new(ControlFlags::new(prefix.to_string()));
    for (suffix, desc, trigger) in CONTROL_FLAGS {
        let hook = control_write_hook(*trigger, flags.clone());
        // C ca-gateway creates the control flag PVs (statCommandFlag /
        // statReport1..3Flag / statNewAsFlag / statQuitFlag /
        // statQuitServerFlag) as plain `gateStat` (gateServer.cc:1768),
        // whose `bestExternalType()` is DBR_DOUBLE (gateStat.cc:27
        // `#define STAT_DOUBLE` → aitEnumFloat64, gateStat.cc:235-242) —
        // NOT the write-disabled string `gateStatDesc`. Register as Double
        // so the native type seen at CREATE_CHANNEL matches C (same
        // contract stats.rs:246-250 enforces for the gateStat aliases).
        publish_own_pv(
            db,
            &format!("{prefix}{suffix}"),
            EpicsValue::Double(0.0),
            OwnPvInfo::count(desc),
            hook,
        );
    }
    Some(flags)
}

#[cfg(tokio_backend)]
/// Spawn the single control owner that drains the raised flags and
/// dispatches each through `handler` — the same `CommandHandler` the
/// SIGUSR1 path uses.
///
/// On each wake the owner drains the flags ONCE in C's fixed main-loop
/// order — `commandFlag`, `report1Flag`, `report2Flag`, `report3Flag`,
/// `newAsFlag`, then `quitFlag`/`quitServerFlag` (`gateServer.cc:336-379`).
/// Each `swap(false)` consumes-and-collapses the flag (duplicate writes
/// that arrived before this pass become one action), and after each action
/// the flag PV is reset to zero. `quit`/`quitServer` are checked LAST, so a
/// quit raised in the same pass as a report never pre-empts it; once consumed
/// it fires `shutdown` and the owner exits. A reload is given up for a quit,
/// one put in the same pass too: its lookups may take a name service any time,
/// and the gateway ends. Of the two put in one pass `quitServerFlag` counts, so
/// no gateway is started that was asked to stay away.
pub fn spawn_control_owner(
    reactor: &epics_base_rs::runtime::task::Reactor,
    flags: Arc<ControlFlags>,
    handler: CommandHandler,
    db: Arc<PvDatabase>,
    command_path: Option<std::path::PathBuf>,
    shutdown: Arc<Notify>,
) -> epics_base_rs::runtime::task::TaskHandle<()> {
    let handler = handler.until_quit(flags.clone());
    reactor.spawn(async move {
        loop {
            flags.wake.notified().await;

            // commandFlag → run the command file (which itself collapses to
            // C's four R1/R2/AS/R3 flags in fixed order, see command.rs).
            if flags.command.swap(false, Ordering::Relaxed) {
                run_command_file(&handler, &command_path).await;
                reset_flag_pv(&db, &flags.pv_name("commandFlag")).await;
            }
            if flags.report1.swap(false, Ordering::Relaxed) {
                dispatch_logged(&handler, GatewayCommand::ReportFull).await;
                reset_flag_pv(&db, &flags.pv_name("report1Flag")).await;
            }
            if flags.report2.swap(false, Ordering::Relaxed) {
                dispatch_logged(&handler, GatewayCommand::ReportSummary).await;
                reset_flag_pv(&db, &flags.pv_name("report2Flag")).await;
            }
            if flags.report3.swap(false, Ordering::Relaxed) {
                dispatch_logged(&handler, GatewayCommand::ReportAccess).await;
                reset_flag_pv(&db, &flags.pv_name("report3Flag")).await;
            }
            if flags.new_as.swap(false, Ordering::Relaxed) {
                dispatch_logged(&handler, GatewayCommand::ReloadAccess).await;
                reset_flag_pv(&db, &flags.pv_name("newAsFlag")).await;
            }

            // quit / quitServer come last in the C loop. Consume both flags
            // and reset their PVs before signaling shutdown, so they never
            // skip the report/reload flags handled above in the same pass.
            let quit = flags.quit.swap(false, Ordering::Relaxed);
            let quit_server = flags.quit_server.swap(false, Ordering::Relaxed);
            if quit {
                reset_flag_pv(&db, &flags.pv_name("quitFlag")).await;
            }
            if quit_server {
                reset_flag_pv(&db, &flags.pv_name("quitServerFlag")).await;
            }
            if quit || quit_server {
                tracing::info!(
                    quit,
                    quit_server,
                    "ca-gateway-rs: shutdown requested via control PV"
                );
                flags.ends_server.store(quit_server, Ordering::Release);
                // The run loop performs the actual teardown.
                shutdown.notify_one();
                return;
            }
        }
    })
}

#[cfg(tokio_backend)]
/// Run the configured command file (the `commandFlag` action), logging its
/// output. A missing command-file path is a warned no-op, matching the
/// previous behaviour.
async fn run_command_file(handler: &CommandHandler, command_path: &Option<std::path::PathBuf>) {
    match command_path {
        Some(path) => match handler.process_file(path).await {
            Ok(out) if !out.is_empty() => {
                tracing::info!(output = %out.trim_end(), "ca-gateway-rs: commandFlag output");
            }
            Ok(_) => {}
            Err(e) => {
                tracing::warn!(error = %e, "ca-gateway-rs: commandFlag file error");
            }
        },
        None => {
            tracing::warn!("ca-gateway-rs: commandFlag written but no command file configured");
        }
    }
}

/// Reset a consumed control flag PV to zero. `Double(0.0)` matches the
/// DBR_DOUBLE native type the flag was registered with (gateStat parity);
/// the write hook treats a zero write as inert, so the reset never
/// re-raises the flag.
async fn reset_flag_pv(db: &Arc<PvDatabase>, pv: &str) {
    if let Err(e) = db.put_pv_and_post(pv, EpicsValue::Double(0.0)).await {
        tracing::debug!(pv = %pv, error = %e, "ca-gateway-rs: control flag reset failed");
    }
}

#[cfg(tokio_backend)]
async fn dispatch_logged(handler: &CommandHandler, cmd: GatewayCommand) {
    match handler.dispatch(cmd).await {
        Ok(out) if !out.is_empty() => {
            tracing::info!(output = %out.trim_end(), "ca-gateway-rs: control report output");
        }
        Ok(_) => {}
        Err(e) => tracing::warn!(error = %e, "ca-gateway-rs: control command error"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ca_gateway::access::{AccessConfig, AccessSlot};
    use crate::ca_gateway::cache::PvCache;
    use crate::ca_gateway::pvlist::PvList;
    use crate::ca_gateway::stats::Stats;
    use arc_swap::ArcSwap;
    use epics_base_rs::error::CaError;
    use epics_base_rs::server::pv::ProcessVariable;
    use tokio::sync::RwLock;

    /// Invoke a control PV's installed write hook directly, the way the
    /// CA server's write path would (without a network round-trip).
    async fn fire(pv: &Arc<ProcessVariable>, v: EpicsValue) -> Result<(), CaError> {
        let hook = pv.write_hook().expect("control PV has a write hook");
        hook(PvWrite::Value(v), WriteContext::default())
            .await
            .map_err(CaError::ProcessStatus)?(None)
        .await
    }

    /// A put to any flag PV raises its flag where it reads as a number above
    /// zero, whatever type the client puts, the string of a plain `caput`
    /// among them; one with no number to read is refused as a value that does
    /// not convert, for which a plain put is answered ECA_NOCONVERT.
    #[tokio::test]
    async fn a_put_raises_its_flag_by_the_number_it_reads_as() {
        use EpicsValue::*;
        let db = PvDatabase::new();
        let flags = publish_control_pvs(&db, "gw:").await.unwrap();
        let raised = [
            String("1".into()),
            String(" 0.5".into()),
            Short(2),
            UShort(40_000),
            Long(1),
            ULong(3_000_000_000),
            Int64(1),
            UInt64(1),
            Char(1),
            UChar(200),
            Enum(1),
            Float(0.5),
            Double(0.5),
            DoubleArray(vec![1.0, 0.0].into()),
            CharArray(vec![1, 0].into()),
            StringArray(vec!["1".into(), "on".into()].into()),
        ];
        let inert = [
            String("0".into()),
            String("-1".into()),
            String("".into()),
            UShort(0),
            Long(-1),
            Double(0.0),
            Double(f64::NAN),
            DoubleArray(vec![0.0, 1.0].into()),
        ];
        let refused = [
            String("on".into()),
            String("abc".into()),
            String(" ".into()),
            DoubleArray(vec![].into()),
        ];
        for (suffix, _, trigger) in CONTROL_FLAGS {
            let pv = db.find_pv(format!("gw:{suffix}")).unwrap();
            for (values, want) in [
                (&raised[..], (None, true)),
                (&inert[..], (None, false)),
                (&refused[..], (Some(DbStatus::CAS_NO_CONVERT), false)),
            ] {
                for value in values {
                    let refusal = match fire(&pv, value.clone()).await {
                        Ok(()) => None,
                        Err(CaError::ProcessStatus(status)) => Some(status),
                        Err(e) => panic!("{suffix} {value:?}: {e}"),
                    };
                    let raised = flags.cell(*trigger).swap(false, Ordering::Relaxed);
                    assert_eq!((refusal, raised), want, "{suffix} {value:?}");
                }
            }
        }
    }

    /// Every control flag PV is registered as DBR_DOUBLE, matching C
    /// ca-gateway which creates them as `gateStat` (gateServer.cc:1768 →
    /// STAT_DOUBLE/aitEnumFloat64). Mirrors
    /// `compat_alias_stats_are_double_native_type` (stats.rs). A downstream
    /// caget/dbpr must see DBR_DOUBLE, not the pre-fix DBR_LONG.
    #[tokio::test]
    async fn control_flags_are_double_native_type() {
        let db = PvDatabase::new();
        publish_control_pvs(&db, "gw:")
            .await
            .expect("non-empty prefix publishes control PVs");
        for (suffix, ..) in CONTROL_FLAGS {
            let name = format!("gw:{suffix}");
            assert!(
                matches!(db.get_pv(&name), Ok(EpicsValue::Double(v)) if v == 0.0),
                "control flag {name} must register as DBR_DOUBLE (gateStat parity)"
            );
        }
    }

    /// publishing registers every control flag PV under the prefix, and a
    /// positive write RAISES exactly that flag in the shared `ControlFlags`
    /// (the hook→flag path). A zero write raises nothing.
    #[tokio::test]
    async fn control_pv_positive_write_raises_flag() {
        let db = PvDatabase::new();
        let flags = publish_control_pvs(&db, "gw:")
            .await
            .expect("non-empty prefix publishes control PVs");

        // Every flag PV is registered and readable (initial 0).
        for (suffix, ..) in CONTROL_FLAGS {
            let name = format!("gw:{suffix}");
            assert!(
                db.find_pv(&name).is_some(),
                "control PV {name} must be registered"
            );
        }

        let pv = db.find_pv("gw:newAsFlag").unwrap();
        // A zero write is inert (so the owner's reset never re-raises).
        fire(&pv, EpicsValue::Double(0.0)).await.unwrap();
        assert!(
            !flags.new_as.load(Ordering::Relaxed),
            "a zero/reset write must not raise the flag"
        );
        // A positive write raises exactly the newAs flag.
        fire(&pv, EpicsValue::Long(1)).await.unwrap();
        assert!(
            flags.new_as.load(Ordering::Relaxed),
            "positive write raises newAs"
        );
        assert!(
            !flags.report2.load(Ordering::Relaxed),
            "a write to newAsFlag must not raise an unrelated flag"
        );
    }

    #[cfg(tokio_backend)]
    /// the owner dispatches a Report flag through the shared CommandHandler
    /// and resets the raising flag PV back to zero (DBR_DOUBLE 0.0).
    #[tokio::test]
    async fn owner_dispatches_and_resets_flag() {
        let db = Arc::new(PvDatabase::new());
        let flags = publish_control_pvs(&db, "gw:").await.unwrap();

        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        let handler = CommandHandler::new(cache, pvlist, access, None, None);
        let shutdown = Arc::new(Notify::new());
        let owner = spawn_control_owner(
            &crate::test_reactor(),
            flags.clone(),
            handler,
            db.clone(),
            None,
            shutdown,
        );

        // Drive report2Flag positive via its write hook.
        let pv = db.find_pv("gw:report2Flag").unwrap();
        fire(&pv, EpicsValue::Long(1)).await.unwrap();

        // The owner resets the flag back to 0 after handling. The flag is
        // a DBR_DOUBLE gateStat PV, so the reset value is Double(0.0).
        let mut reset = false;
        for _ in 0..50 {
            if matches!(
                db.get_pv("gw:report2Flag"),
                Ok(EpicsValue::Double(v)) if v == 0.0
            ) {
                reset = true;
                break;
            }
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        assert!(reset, "owner must reset the flag PV to zero after handling");
        owner.abort();
    }

    #[cfg(tokio_backend)]
    /// A quit flag fires the shutdown Notify and stops the owner; the
    /// supervisor ends too only when `quitServerFlag` is among those put.
    #[tokio::test]
    async fn quit_trigger_signals_shutdown() {
        for (put, end) in [
            (vec!["gw:quitFlag"], RunEnd::Quit),
            (vec!["gw:quitServerFlag"], RunEnd::QuitServer),
            (vec!["gw:quitServerFlag", "gw:quitFlag"], RunEnd::QuitServer),
        ] {
            let db = Arc::new(PvDatabase::new());
            let flags = publish_control_pvs(&db, "gw:").await.unwrap();
            for name in &put {
                let pv = db.find_pv(name).unwrap();
                fire(&pv, EpicsValue::Long(1)).await.unwrap();
            }

            let cache = Arc::new(RwLock::new(PvCache::new()));
            let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
            let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
            let handler = CommandHandler::new(cache, pvlist, access, None, None);
            let shutdown = Arc::new(Notify::new());
            let owner = spawn_control_owner(
                &crate::test_reactor(),
                flags.clone(),
                handler,
                db.clone(),
                None,
                shutdown.clone(),
            );

            tokio::time::timeout(fact_budget::FACT_BUDGET, shutdown.notified())
                .await
                .unwrap_or_else(|_| panic!("{put:?} must fire the shutdown Notify"));
            assert_eq!(flags.run_end(), end, "{put:?}");
            tokio::time::timeout(fact_budget::FACT_BUDGET, owner)
                .await
                .unwrap_or_else(|_| panic!("{put:?} must end the owner"))
                .unwrap();
        }
    }

    #[cfg(tokio_backend)]
    /// Build a report-file-backed CommandHandler so dispatched reports are
    /// observable (each R1/R2/R3 appends a section, R2 = SIGUSR2 shortcut).
    fn report_handler(report_path: std::path::PathBuf) -> CommandHandler {
        let cache = Arc::new(RwLock::new(PvCache::new()));
        let pvlist = Arc::new(ArcSwap::from_pointee(PvList::new()));
        let access = Arc::new(AccessSlot::new(AccessConfig::allow_all()));
        CommandHandler::new(cache, pvlist, access, None, None)
            .with_stats(Arc::new(Stats::new("gw".to_string())))
            .with_report_path(Some(report_path))
    }

    /// Poll the report file until `needle` appears (bounded), then return
    /// the full body.
    async fn wait_for_report(path: &std::path::Path, needle: &str) -> String {
        for _ in 0..200 {
            if let Ok(body) = std::fs::read_to_string(path) {
                if body.contains(needle) {
                    return body;
                }
            }
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        std::fs::read_to_string(path).unwrap_or_default()
    }

    #[cfg(tokio_backend)]
    /// Multiple positive writes to one flag before the owner's pass collapse
    /// to ONE action — C sets a boolean and consumes it once per main-loop
    /// pass (gateServer.cc:347-351). Three report2Flag raises must produce a
    /// single R2 report section, not three.
    #[tokio::test]
    async fn control_owner_collapses_duplicate_writes() {
        let pid = std::process::id();
        let report_path = std::env::temp_dir().join(format!("ca_gw_ctl_collapse_{pid}.report"));
        let _ = std::fs::remove_file(&report_path);

        let db = Arc::new(PvDatabase::new());
        let flags = publish_control_pvs(&db, "gw:").await.unwrap();
        // Raise report2 three times BEFORE the owner runs: the notify
        // permits coalesce and the flag stays a single bool, so the owner
        // drains it exactly once.
        flags.raise(ControlTrigger::Report2);
        flags.raise(ControlTrigger::Report2);
        flags.raise(ControlTrigger::Report2);

        let shutdown = Arc::new(Notify::new());
        let owner = spawn_control_owner(
            &crate::test_reactor(),
            flags.clone(),
            report_handler(report_path.clone()),
            db.clone(),
            None,
            shutdown,
        );

        let body = wait_for_report(&report_path, "R2 (process variable report)").await;
        // Settle: any erroneous second pass would have to wake again, but no
        // further raise happened (the reset write is inert), so the count is
        // stable. A short extra wait guards against an in-flight second pass.
        tokio::time::sleep(std::time::Duration::from_millis(50)).await;
        let body = std::fs::read_to_string(&report_path).unwrap_or(body);
        let count = body.matches("R2 (process variable report)").count();
        assert_eq!(
            count, 1,
            "three report2Flag writes must collapse to one report: {count} sections"
        );

        owner.abort();
        let _ = std::fs::remove_file(&report_path);
    }

    #[cfg(tokio_backend)]
    /// A burst of different flags runs in C's FIXED main-loop order, not
    /// client write order: report1/2/3 raised in reverse order still append
    /// R1, then R2, then R3 (gateServer.cc:342-356).
    #[tokio::test]
    async fn control_owner_runs_flags_in_fixed_c_order() {
        let pid = std::process::id();
        let report_path = std::env::temp_dir().join(format!("ca_gw_ctl_order_{pid}.report"));
        let _ = std::fs::remove_file(&report_path);

        let db = Arc::new(PvDatabase::new());
        let flags = publish_control_pvs(&db, "gw:").await.unwrap();
        // Raise in reverse C order to prove ordering is by the owner, not by
        // write order.
        flags.raise(ControlTrigger::Report3);
        flags.raise(ControlTrigger::Report2);
        flags.raise(ControlTrigger::Report1);

        let shutdown = Arc::new(Notify::new());
        let owner = spawn_control_owner(
            &crate::test_reactor(),
            flags.clone(),
            report_handler(report_path.clone()),
            db.clone(),
            None,
            shutdown,
        );

        // R3 is dispatched last; once it is present all three are.
        let body = wait_for_report(&report_path, "R3 (access security report)").await;
        let r1 = body.find("R1 (PV report)").expect("R1 present");
        let r2 = body
            .find("R2 (process variable report)")
            .expect("R2 present");
        let r3 = body
            .find("R3 (access security report)")
            .expect("R3 present");
        assert!(
            r1 < r2 && r2 < r3,
            "fixed C order R1<R2<R3 — got R1={r1} R2={r2} R3={r3}"
        );

        owner.abort();
        let _ = std::fs::remove_file(&report_path);
    }

    #[cfg(tokio_backend)]
    /// A quit raised in the same pass as a report does NOT skip the earlier
    /// flag: C checks quitFlag/quitServerFlag last in the loop
    /// (gateServer.cc:363-378), so the report still runs before shutdown.
    #[tokio::test]
    async fn control_owner_quit_does_not_skip_earlier_flags() {
        let pid = std::process::id();
        let report_path = std::env::temp_dir().join(format!("ca_gw_ctl_quit_{pid}.report"));
        let _ = std::fs::remove_file(&report_path);

        let db = Arc::new(PvDatabase::new());
        let flags = publish_control_pvs(&db, "gw:").await.unwrap();
        // Quit raised together with (even "before", by C order) report2.
        flags.raise(ControlTrigger::Quit);
        flags.raise(ControlTrigger::Report2);

        let shutdown = Arc::new(Notify::new());
        let owner = spawn_control_owner(
            &crate::test_reactor(),
            flags.clone(),
            report_handler(report_path.clone()),
            db.clone(),
            None,
            shutdown.clone(),
        );

        // The report ran despite the quit in the same pass.
        let body = wait_for_report(&report_path, "R2 (process variable report)").await;
        assert!(
            body.contains("R2 (process variable report)"),
            "report2 must run before quit in the same pass"
        );
        // And the quit still fired shutdown after the earlier flag.
        let notified = tokio::time::timeout(std::time::Duration::from_secs(2), shutdown.notified())
            .await
            .is_ok();
        assert!(notified, "quit must still fire shutdown after the report");

        let _ = tokio::time::timeout(std::time::Duration::from_secs(2), owner).await;
        let _ = std::fs::remove_file(&report_path);
    }

    /// A quit waits for no reload that a name service holds, whether it looks
    /// up an access file's hosts or a pvlist's, or waits for the reload of a
    /// signal that does, and whether the quit is put with it or later. What is
    /// given up is given up whole: no new pvlist under the old access rules.
    #[cfg(tokio_backend)]
    #[test]
    fn a_quit_waits_for_no_held_reload() {
        use epics_base_rs::server::access_security::AS_OFFLOAD;
        let dir = tempfile::tempdir().unwrap();
        let (acf, pvlist) = (dir.path().join("gw.access"), dir.path().join("gw.pvlist"));
        let commands = dir.path().join("gw.command");
        std::fs::write(&acf, "ASG(DEFAULT) { RULE(1,READ) }").unwrap();
        std::fs::write(&commands, "AS\n").unwrap();
        for held in ["access file", "pvlist", "signal's reload"] {
            // The host of a DENY FROM is what a pvlist's reload waits for.
            let deny = if held == "pvlist" {
                "OLD DENY FROM 192.0.2.1\n"
            } else {
                ""
            };
            std::fs::write(&pvlist, format!(".* ALLOW\n{deny}")).unwrap();
            for trigger in [ControlTrigger::NewAs, ControlTrigger::CommandFile] {
                for together in [true, false] {
                    // One blocking thread, so a held one holds the read of a
                    // pvlist and its host lookups.
                    let runtime = tokio::runtime::Builder::new_current_thread()
                        .enable_all()
                        .max_blocking_threads(1)
                        .build()
                        .unwrap();
                    let (release, wait) = std::sync::mpsc::channel::<()>();
                    let wait = Arc::new(std::sync::Mutex::new(wait));
                    let hold = move || {
                        let _ = wait.lock().unwrap().recv();
                    };
                    runtime.block_on(async {
                        if held == "pvlist" {
                            tokio::task::spawn_blocking(hold);
                        } else {
                            for _ in 0..4 {
                                AS_OFFLOAD.spawn(hold.clone()).unwrap();
                            }
                        }
                        let db = Arc::new(PvDatabase::new());
                        let flags = publish_control_pvs(&db, "gw:").await.unwrap();
                        let served = Arc::new(ArcSwap::from_pointee(PvList::new()));
                        let handler = CommandHandler::new(
                            Arc::new(RwLock::new(PvCache::new())),
                            served.clone(),
                            Arc::new(AccessSlot::new(AccessConfig::allow_all())),
                            Some(pvlist.clone()),
                            Some(acf.clone()),
                        );
                        let by_signal = handler.clone();
                        let mut by_signal =
                            std::pin::pin!(by_signal.dispatch(GatewayCommand::ReloadAccess));
                        if held == "signal's reload" {
                            assert!(futures_util::poll!(&mut by_signal).is_pending());
                        }
                        let shutdown = Arc::new(Notify::new());
                        let _owner = spawn_control_owner(
                            &crate::test_reactor(),
                            flags.clone(),
                            handler,
                            db,
                            Some(commands.clone()),
                            shutdown.clone(),
                        );
                        flags.raise(trigger);
                        while !together && flags.cell(trigger).load(Ordering::Relaxed) {
                            tokio::task::yield_now().await;
                        }
                        flags.raise(ControlTrigger::Quit);
                        tokio::time::timeout(fact_budget::FACT_BUDGET, shutdown.notified())
                            .await
                            .unwrap_or_else(|_| {
                                panic!("{held}, {trigger:?}, together {together}: no stop")
                            });
                        assert!(
                            served.load().entries().is_empty(),
                            "{held}, {trigger:?}, together {together}: half a reload"
                        );
                    });
                    drop(release);
                }
            }
        }
    }
}
