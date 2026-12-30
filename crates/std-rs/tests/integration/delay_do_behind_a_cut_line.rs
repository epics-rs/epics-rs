//! `delayDo.st` beside records in another IOC, over a line that is cut: what
//! is told again is no activity, and an action that is due is done once.

use crate::common::serve;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::EPICS_TIME_EVENT_DEVICE_TIME;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use epics_seq_rs::{
    ProgramVars, SeqProgram, SeqThreadId, seq, seq_current_state, seq_gather_stats,
};
use raw_ca::line::{self, Line};
use seq_validate::delay_do_held as held;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, SystemTime};
use std_rs::snl::delay_do::delayDo;

const DELAY: Duration = Duration::from_millis(150);

struct Far {
    ioc: Arc<PvDatabase>,
    line: Line,
    /// Its runs before the case.
    ran: f64,
    tid: SeqThreadId,
    _serving: Serving,
    client: Arc<PvDatabase>,
    _scans: [ScanOwner; 2],
}

#[cfg(tokio_backend)]
type Serving = tokio::task::JoinHandle<()>;

#[cfg(tokio_backend)]
async fn serve_ca(db: &Arc<PvDatabase>, port: u16) -> Serving {
    let server = epics_ca_rs::server::CaServerBuilder::serving(db.clone(), None, None)
        .port(port)
        .tcp_port(port)
        .build()
        .await
        .unwrap();
    tokio::spawn(async move {
        let _ = server.run().await;
    })
}

#[cfg(exec_backend)]
type Serving = epics_ca_rs::server::blocking_serving::BlockingCaServing;

#[cfg(exec_backend)]
async fn serve_ca(db: &Arc<PvDatabase>, port: u16) -> Serving {
    Serving::start(port, port, db.clone(), Default::default()).unwrap()
}

impl Far {
    /// The program idle after one activity, or in standby from its start.
    /// `doSeq` takes `runs_for`, and counts its runs.
    async fn start(ports: [u16; 2], standby: f64, runs_for: &str) -> Self {
        Self::start_of(&delayDo, ports, standby, runs_for).await
    }

    async fn start_held(ports: [u16; 2]) -> Self {
        held::delayDoRegistrar();
        Self::start_of(&held::delayDo, ports, 0.0, "0").await
    }

    async fn start_of(
        program: &'static SeqProgram<impl ProgramVars>,
        ports: [u16; 2],
        standby: f64,
        runs_for: &str,
    ) -> Self {
        let template = std::fs::read_to_string(format!("{}/delayDo.db", std_rs::STD_DB_DIR));
        let count = r#"record(calc, "T:dd:runs") { field(CALC, "VAL+1") field(VAL, "0") }
            record(sseq, "T:dd:slow") {
                field(DLY1, "3") field(STR1, "1") field(LNK1, "T:dd:slow.DESC") }"#;
        let delay = DELAY.as_secs_f64().to_string();
        let macros = [
            ("P", "T:"),
            ("R", "dd"),
            ("D_DLY1", runs_for),
            ("D_STR1", "1"),
            ("D_LNK1", "T:dd:runs.PROC"),
            ("DELAY", &delay),
            ("A_CALC", "A"),
            ("SB_CALC", "A"),
        ];
        let macros = macros.map(|(name, value)| (name.to_owned(), value.to_owned()));
        let records = IocBuilder::new()
            .register_record_type("sseq", || Box::new(SseqRecord::default()))
            .db_string(
                &format!("{}\n{count}\n", template.unwrap()),
                &HashMap::from(macros),
            )
            .unwrap();
        let (ioc, scan) = serve(records).await;
        let reactor = task::Reactor::current().unwrap();
        let heard = r#"record(calc, "C:active") {
            field(INPA, "T:dd:activeCalc CP") field(CALC, "A") field(VAL, "-1") }"#;
        let client = IocBuilder::new()
            .register_link_type("ca", move |db| {
                epics_ca_rs::calink::calink_link_set_install(db, reactor)
            })
            .db_string(heard, &HashMap::new())
            .unwrap();
        let line = Line::lay(ports);
        let _serving = serve_ca(&ioc, ports[1]).await;
        let (client, running) = serve(client).await;
        put(&ioc, "standbyCalc", standby).await;
        let mut far = Self {
            ran: 0.0,
            tid: seq(program, "P=T:,R=dd", 0, &client).expect("delayDo starts"),
            ioc,
            line,
            _serving,
            client,
            _scans: [scan, running],
        };
        if standby == 0.0 {
            far.shows("idle").await;
            far.ends_idle_after(0.0).await;
            far.ran = far.runs();
        } else {
            far.shows("standby").await;
        }
        far
    }

    async fn until(&self, what: &str, fact: impl Fn(&Self) -> bool) {
        let deadline = task::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact(self) {
            assert!(
                task::Instant::now() < deadline,
                "never: {what}; state {}, in {:?}, {} runs",
                self.state(),
                seq_current_state(self.tid),
                self.runs()
            );
            task::sleep(Duration::from_millis(1)).await;
        }
    }

    fn state(&self) -> String {
        match self.ioc.get_pv("T:dd:state").unwrap() {
            EpicsValue::String(s) => s.to_string(),
            other => panic!("not a string: {other:?}"),
        }
    }

    async fn shows(&self, state: &str) {
        self.until(state, |far| far.state() == state).await;
    }

    fn runs(&self) -> f64 {
        self.ioc.get_pv("T:dd:runs").unwrap().to_f64().unwrap() - self.ran
    }

    fn running(&self) -> bool {
        self.ioc.get_pv("T:dd:doSeq.PACT").unwrap().to_f64() == Some(1.0)
    }

    async fn put(&self, leaf: &str, value: f64) {
        put(&self.ioc, leaf, value).await;
    }

    /// A link beside the program has heard that `activeCalc` is `value`.
    async fn active_heard(&self, value: f64) {
        self.put("activeCalc", value).await;
        self.until("activeCalc heard", |far| {
            far.client.get_pv("C:active").unwrap().to_f64() == Some(value)
        })
        .await;
    }

    /// The program has a circuit of its own: `active_heard` is no proof.
    async fn active_in_the_program(&self) {
        self.put("activeCalc", 1.0).await;
        // not-a-wait: the program must hear of it.
        task::sleep(Duration::from_millis(500)).await;
    }

    async fn active_and_over(&self) {
        self.put("activeCalc", 1.0).await;
        self.shows("active").await;
        self.put("activeCalc", 0.0).await;
    }

    /// The line is cut and `activeLine` has seen it: a loss that ends sooner
    /// is none to the program, and `active` told again is activity.
    async fn lost(&self) {
        let watches = task::thread_by_name("delayDo_1").expect("activeLine runs");
        self.until("the line cut", |far| far.line.is_cut()).await;
        self.until("the loss seen", |_| {
            lost_channels() > 1 && seq_current_state(SeqThreadId(watches.id())) != Some("there")
        })
        .await;
    }

    /// The line is cut, `meanwhile` happens, and all channels are back.
    async fn cut(&self, meanwhile: impl AsyncFnOnce(&Self)) {
        self.line.cut();
        self.back(meanwhile).await;
    }

    /// The same once the line is cut by itself.
    async fn back(&self, meanwhile: impl AsyncFnOnce(&Self)) {
        self.lost().await;
        meanwhile(self).await;
        self.line.mend();
        self.until("the channels back", |_| lost_channels() == 0)
            .await;
    }

    /// `doSeq` has run `runs` times and the program is idle: the next activity
    /// makes it one more, and not two.
    async fn ends_idle_after(&self, runs: f64) {
        self.until("doSeq run", |far| far.runs() >= runs).await;
        self.shows("idle").await;
        // It outlasts "action" when it takes over 10 s.
        self.until("doSeq over", |far| !far.running()).await;
        assert_eq!(self.runs(), runs);
        self.active_and_over().await;
        self.until("doSeq run again", |far| far.runs() > runs).await;
        self.shows("idle").await;
        self.until("doSeq over again", |far| !far.running()).await;
        assert_eq!(self.runs(), runs + 1.0);
    }
}

/// A calc by its input: a put to its value leaves its time stamp.
async fn put(ioc: &Arc<PvDatabase>, leaf: &str, value: f64) {
    let field = if leaf.ends_with("Calc") { "A" } else { "VAL" };
    ioc.put_record_field_from_ca(&format!("T:dd:{leaf}"), field, EpicsValue::Double(value))
        .await
        .unwrap();
}

fn lost_channels() -> usize {
    let now = seq_gather_stats();
    (now.n_chans - now.n_conn) as usize
}

/// C defect: `active` told again was activity.
#[epics_base_rs::epics_test]
async fn a_cut_in_standby_is_no_activity() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.cut(async |_| ()).await;
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_standby_that_ends_in_the_cut_is_no_activity() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.cut(async |far| far.put("standbyCalc", 0.0).await).await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_standby_outlasts_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.active_in_the_program().await;
    far.active_heard(0.0).await;
    far.cut(async |_| ()).await;
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_that_begins_as_standby_ends_in_the_cut_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.line.late("T:dd:activeCalc", Duration::from_millis(50));
    far.cut(async |far| {
        far.put("standbyCalc", 0.0).await;
        far.put("activeCalc", 1.0).await;
    })
    .await;
    far.shows("active").await;
    assert_eq!(far.runs(), 0.0);
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_that_ends_in_the_cut_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("activeCalc", 1.0).await;
    far.shows("active").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.cut(async |far| {
        far.put("activeCalc", 0.0).await;
        far.put("standbyCalc", 0.0).await;
    })
    .await;
    far.ends_idle_after(1.0).await;
}

/// As in C: what is told first counts.
#[epics_base_rs::epics_test]
async fn a_start_in_standby_is_activity() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 1.0, "0").await;
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

/// The delay ends while the line is cut.
async fn due_in_the_cut(far: &Far, meanwhile: impl AsyncFnOnce(&Far)) {
    far.active_and_over().await;
    far.shows("waiting").await;
    far.cut(async |far| {
        // not-a-wait: the program's delay is over in the cut.
        task::sleep(2 * DELAY).await;
        assert_eq!(far.runs(), 0.0);
        meanwhile(far).await;
    })
    .await;
}

#[epics_base_rs::epics_test]
async fn an_action_due_in_the_cut_is_done_behind_it() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    due_in_the_cut(&far, async |_| ()).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_standby_in_the_cut_holds_the_action() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.late("T:dd:standbyCalc", Duration::from_millis(50));
    due_in_the_cut(&far, async |far| far.put("standbyCalc", 1.0).await).await;
    far.shows("standby").await;
    assert_eq!(far.runs(), 0.0);
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_disable_in_the_cut_drops_the_action() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.late("T:dd:enable.VAL", Duration::from_millis(50));
    due_in_the_cut(&far, async |far| far.put("enable", 0.0).await).await;
    far.shows("disable").await;
    far.put("enable", 1.0).await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_the_cut_puts_the_action_off() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start_held(ports).await;
    due_in_the_cut(&far, async |far| {
        far.put("activeCalc", 1.0).await;
        hold_until_told(far, "owed ? 0. : delayPeriod").await;
    })
    .await;
    far.shows("active").await;
    assert_eq!(far.runs(), 0.0);
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_put_lost_with_the_line_is_made_up() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.cut_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.back(async |far| assert_eq!(far.runs(), 0.0)).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_disable_behind_a_lost_put_drops_it() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.cut_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.back(async |far| far.put("enable", 0.0).await).await;
    far.shows("disable").await;
    far.put("enable", 1.0).await;
    far.ends_idle_after(0.0).await;
}

/// The put gets no answer in the sequencer's 10 s, and then the line is cut.
#[epics_base_rs::epics_test]
async fn a_put_on_a_silent_line_is_made_up() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.silent_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.until("the put sent", |far| {
        seq_current_state(far.tid) == Some("action")
    })
    .await;
    far.until("the put given up", |far| {
        seq_current_state(far.tid) != Some("action")
    })
    .await;
    far.cut(async |far| assert_eq!(far.runs(), 0.0)).await;
    far.ends_idle_after(1.0).await;
}

/// `doSeq` still runs when the line is back.
#[epics_base_rs::epics_test]
async fn a_put_whose_answer_is_lost_is_not_put_again() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "3").await;
    far.active_and_over().await;
    far.until("doSeq runs", Far::running).await;
    far.cut(async |_| ()).await;
    assert!(far.running(), "the line was back too late");
    far.ends_idle_after(1.0).await;
}

/// `doSeq` has run by then.
#[epics_base_rs::epics_test]
async fn a_put_done_in_the_cut_is_not_put_again() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0.5").await;
    far.active_and_over().await;
    far.until("doSeq runs", Far::running).await;
    far.cut(async |far| far.until("doSeq over", |far| !far.running()).await)
        .await;
    far.ends_idle_after(1.0).await;
}

/// In a cut: the program is at the look on the line with `text` as `told` is
/// set.
async fn hold_until_told(far: &Far, text: &str) {
    far.until("told clear", |_| !held::is_told()).await;
    held::hold_at(text);
}

async fn active_in_the_program(far: &Far, value: f64) {
    far.put("activeCalc", value).await;
    far.until("activeCalc heard", |_| f64::from(held::active()) == value)
        .await;
}

#[epics_base_rs::epics_test]
async fn activity_told_as_standby_is_left_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start_held(ports).await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    active_in_the_program(&far, 1.0).await;
    active_in_the_program(&far, 0.0).await;
    held::hold_at("(efTest(active_mon) || resumeWaiting)");
    far.put("standbyCalc", 0.0).await;
    far.until("held", |_| held::is_held()).await;
    active_in_the_program(&far, 1.0).await;
    held::let_go();
    far.shows("active").await;
    assert_eq!(far.runs(), 0.0);
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_wait_goes_on_as_standby_is_left_in_the_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start_held(ports).await;
    due_in_the_cut(&far, async |far| far.put("standbyCalc", 1.0).await).await;
    far.shows("standby").await;
    far.until("told set", |_| held::is_told()).await;
    far.line.late("T:dd:activeCalc", Duration::from_millis(50));
    far.cut(async |far| {
        far.put("standbyCalc", 0.0).await;
        hold_until_told(far, "! efTest(active_mon) )").await;
    })
    .await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_as_the_wait_ends_puts_the_action_off() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start_held(ports).await;
    held::hold_at("owed ? 0. : delayPeriod");
    far.active_and_over().await;
    far.until("held", |_| held::is_held()).await;
    active_in_the_program(&far, 1.0).await;
    held::let_go();
    far.shows("active").await;
    assert_eq!(far.runs(), 0.0);
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

impl Far {
    /// `last` comes back two seconds behind the others.
    async fn back_but(&self, last: &str) {
        self.line.late(last, Duration::from_secs(2));
        self.line.cut();
        self.lost().await;
        self.line.mend();
        self.until("all back but one", |_| lost_channels() <= 1)
            .await;
    }

    async fn active_without(&self, last: &str) {
        self.back_but(last).await;
        self.put("activeCalc", 1.0).await;
        // not-a-wait: how long the activity lasts; the program must hear of it.
        task::sleep(Duration::from_millis(500)).await;
    }
}

#[epics_base_rs::epics_test]
async fn activity_over_before_all_are_back_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.active_without("T:dd:debug.VAL").await;
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_heard_between_two_cuts_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.active_without("T:dd:debug.VAL").await;
    far.cut(async |far| far.put("activeCalc", 0.0).await).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn two_cuts_in_standby_are_no_activity() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.put("standbyCalc", 1.0).await;
    far.shows("standby").await;
    far.back_but("T:dd:debug.VAL").await;
    // not-a-wait: how long the line holds.
    task::sleep(Duration::from_millis(100)).await;
    far.line.late("T:dd:activeCalc", Duration::from_millis(100));
    far.cut(async |_| ()).await;
    far.put("standbyCalc", 0.0).await;
    far.shows("idle").await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn the_state_put_while_its_channel_is_missing_is_shown() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.active_without("T:dd:state").await;
    far.shows("active").await;
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_before_the_put_is_accounted_for_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "1").await;
    far.active_and_over().await;
    far.until("doSeq runs", Far::running).await;
    far.active_without("T:dd:doSeq.PACT").await;
    far.until("doSeq done", |far| !far.running()).await;
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(2.0).await;
}

impl Far {
    async fn in_a_run_of(seconds: &str, ports: [u16; 2]) -> Self {
        let far = Self::start(ports, 0.0, seconds).await;
        far.active_and_over().await;
        far.until("doSeq runs", Self::running).await;
        far
    }

    async fn active_and_over_in_the_run(&self) {
        for value in [1.0, 0.0] {
            self.put("activeCalc", value).await;
            // not-a-wait: how long the activity lasts; the program must hear of it.
            task::sleep(Duration::from_millis(500)).await;
        }
        assert!(self.running(), "the activity outlasted doSeq");
    }
}

#[epics_base_rs::epics_test]
async fn activity_inside_a_run_is_none() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("3", ports).await;
    far.active_and_over_in_the_run().await;
    far.ends_idle_after(1.0).await;
}

/// The sequencer gives the put up after 10 s.
#[epics_base_rs::epics_test]
async fn activity_inside_a_run_that_outlasts_its_put_is_none() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("12", ports).await;
    far.active_and_over_in_the_run().await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_inside_a_run_is_none_with_one_missing() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.back_but("T:dd:debug.VAL").await;
    far.active_and_over_in_the_run().await;
    far.ends_idle_after(1.0).await;
}

/// The record processes once more behind the run, so its time stamp is past it.
#[epics_base_rs::epics_test]
async fn activity_inside_a_run_is_none_behind_a_cut_past_its_end() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_and_over_in_the_run().await;
    far.cut(async |far| {
        far.until("doSeq done", |far| !far.running()).await;
        far.put("activeCalc", 0.0).await;
    })
    .await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_cut_in_a_run_and_over_in_it_is_none() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_in_the_program().await;
    far.cut(async |far| {
        far.put("activeCalc", 0.0).await;
        far.until("doSeq done", |far| !far.running()).await;
    })
    .await;
    far.ends_idle_after(1.0).await;
}

/// The program has long given up asking after the run.
#[epics_base_rs::epics_test]
async fn activity_over_behind_a_long_run_is_followed_when_active_is_back_last() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("14", ports).await;
    far.active_in_the_program().await;
    far.line.late("T:dd:activeCalc", Duration::from_secs(17));
    far.line.cut();
    far.lost().await;
    far.line.mend();
    far.until("doSeq done", |far| !far.running()).await;
    assert_eq!(lost_channels(), 1, "activeCalc was back too soon");
    far.put("activeCalc", 0.0).await;
    far.ends_idle_after(2.0).await;
}

/// A run that began now, and what happens so many ms into it. The sequencer
/// gives its put up after 10 s; C looks at `active` then, or as the run ends.
struct Run {
    far: Far,
    began: task::Instant,
}

impl Run {
    async fn of(seconds: &str, ports: [u16; 2]) -> Self {
        let far = Far::in_a_run_of(seconds, ports).await;
        let began = task::Instant::now();
        Self { far, began }
    }

    async fn at(&self, ms: u64) {
        let left = Duration::from_millis(ms).saturating_sub(self.began.elapsed());
        // not-a-wait: a moment in the run.
        task::sleep(left).await;
    }

    async fn active(&self, from: u64, to: u64) {
        self.at(from).await;
        self.far.put("activeCalc", 1.0).await;
        // not-a-wait: how long the activity lasts, from a late start too.
        task::sleep(Duration::from_millis(to - from)).await;
        self.far.put("activeCalc", 0.0).await;
    }

    /// The same, and whether its end was heard inside the ten seconds: on a
    /// machine too late for that C looks at an activity that still stands.
    #[must_use]
    async fn active_in_time(&self, from: u64, to: u64) -> bool {
        self.active(from, to).await;
        self.far.active_heard(0.0).await;
        let over = self.began.elapsed();
        let in_time = over <= Duration::from_millis(9_990);
        if !in_time {
            println!("SKIPPED: the activity's end was heard {over:?} into the run");
        }
        in_time
    }

    async fn cut(&self, from: u64, to: u64) {
        self.at(from).await;
        self.far.cut(async |_| self.at(to).await).await;
    }

    /// Active from 8 s on, and over at `over` in a cut that ends at 10.5 s.
    async fn over_in_a_cut(&self, over: u64) {
        self.at(8_000).await;
        self.far.active_in_the_program().await;
        self.far
            .cut(async |far| {
                self.at(over).await;
                far.put("activeCalc", 0.0).await;
                self.at(10_500).await;
            })
            .await;
    }
}

#[epics_base_rs::epics_test]
async fn activity_over_as_the_put_is_given_up_is_none() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    if !run.active_in_time(5_000, 9_950).await {
        return;
    }
    run.far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_once_the_put_is_given_up_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    run.active(5_000, 10_050).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_behind_the_put_and_ahead_of_the_run_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    run.active(5_000, 10_150).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_between_the_puts_end_and_the_runs_is_followed_behind_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    run.cut(1_350, 6_350).await;
    run.active(10_350, 10_850).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_in_a_cut_past_the_puts_end_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    run.over_in_a_cut(10_250).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_in_a_cut_in_the_last_of_a_run_just_over_ten_seconds_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("10.5", ports).await;
    run.over_in_a_cut(10_250).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_in_the_last_of_a_run_just_over_ten_seconds_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("10.5", ports).await;
    run.cut(1_350, 6_350).await;
    run.active(8_000, 10_250).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_behind_a_run_just_under_ten_seconds_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("9.5", ports).await;
    run.over_in_a_cut(9_750).await;
    run.far.ends_idle_after(2.0).await;
}

impl Far {
    async fn active_in_a_standby_in_the_run(&self) {
        self.put("standbyCalc", 1.0).await;
        self.active_and_over_in_the_run().await;
    }

    /// Whatever is left of the activity comes with the end of the standby.
    async fn ends_standby_after(&self, runs: f64) {
        self.shows("standby").await;
        self.put("standbyCalc", 0.0).await;
        self.ends_idle_after(runs).await;
    }
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_from_a_run_on_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("3", ports).await;
    far.active_in_a_standby_in_the_run().await;
    far.ends_standby_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_from_a_run_that_outlasts_its_put_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("12.5", ports).await;
    far.active_in_a_standby_in_the_run().await;
    far.until("doSeq done", |far| !far.running()).await;
    far.ends_standby_after(2.0).await;
}

/// The standby's record processes once more behind the run, as active's above.
#[epics_base_rs::epics_test]
async fn activity_in_a_standby_from_a_run_on_is_followed_behind_a_cut_past_its_end() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_in_a_standby_in_the_run().await;
    far.cut(async |far| {
        far.until("doSeq done", |far| !far.running()).await;
        far.put("standbyCalc", 1.0).await;
    })
    .await;
    far.ends_standby_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_outlasts_the_run_in_a_cut_is_followed() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_in_a_standby_in_the_run().await;
    far.cut(async |far| {
        far.until("doSeq done", |far| !far.running()).await;
        far.put("standbyCalc", 0.0).await;
    })
    .await;
    far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_ends_in_the_run_in_a_cut_is_none_when_standby_is_back_last() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_in_a_standby_in_the_run().await;
    far.line.late("T:dd:standbyCalc", Duration::from_secs(3));
    far.cut(async |far| {
        far.put("standbyCalc", 0.0).await;
        far.until("doSeq done", |far| !far.running()).await;
    })
    .await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_begins_in_the_run_in_a_cut_is_followed_when_standby_is_back_last()
 {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_and_over_in_the_run().await;
    far.line.late("T:dd:standbyCalc", Duration::from_secs(3));
    far.cut(async |far| {
        far.put("standbyCalc", 1.0).await;
        far.until("doSeq done", |far| !far.running()).await;
    })
    .await;
    far.ends_standby_after(2.0).await;
}

/// Its end is told before the program has asked after the run again.
#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_ends_right_behind_the_run_is_followed_behind_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.cut(async |_| {}).await;
    far.active_in_a_standby_in_the_run().await;
    far.until("doSeq done", |far| !far.running()).await;
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(2.0).await;
}

impl Far {
    /// The read under way before it, if held, goes on.
    async fn holds_a_read_of(&self, leaf: &str) {
        self.line.hold_a_read_of(&format!("T:dd:{leaf}"));
        self.until("a read held", |far| far.line.is_holding()).await;
    }

    /// The program is held as it asks after the standby, once doSeq was seen to run.
    async fn held_behind_a_look_at_the_run(ports: [u16; 2]) -> Self {
        let far = Self::in_a_run_of("5", ports).await;
        far.cut(async |_| {}).await;
        far.active_in_a_standby_in_the_run().await;
        far.holds_a_read_of("doSeq.PACT").await;
        far.holds_a_read_of("standbyCalc").await;
        far
    }

    async fn standby_ends_with_the_run_in_the_read(&self) {
        assert!(self.running(), "the read was held behind the run");
        self.until("doSeq done", |far| !far.running()).await;
        self.put("standbyCalc", 0.0).await;
        self.line.let_go();
    }
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_ends_ahead_of_a_look_at_the_run_is_followed_behind_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::held_behind_a_look_at_the_run(ports).await;
    far.holds_a_read_of("standbyCalc").await;
    far.standby_ends_with_the_run_in_the_read().await;
    far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_ends_behind_a_look_at_the_run_is_followed_behind_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::held_behind_a_look_at_the_run(ports).await;
    far.standby_ends_with_the_run_in_the_read().await;
    far.ends_idle_after(2.0).await;
}

/// The program hears that `doSeq` is over ahead of the standby that began in its run.
#[epics_base_rs::epics_test]
async fn activity_in_a_standby_told_behind_the_run_it_began_in_is_followed_behind_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.cut(async |_| {}).await;
    far.active_and_over_in_the_run().await;
    far.holds_a_read_of("doSeq.PACT").await;
    far.line.overtake_events_of("T:dd:standbyCalc");
    far.put("standbyCalc", 1.0).await;
    assert!(far.running(), "the standby began behind the run");
    far.until("doSeq done", |far| !far.running()).await;
    far.line.let_go();
    far.ends_standby_after(2.0).await;
}

/// `doSeq` is put a second late, and so given up as late.
async fn on_a_slow_line(ports: [u16; 2]) -> Run {
    let far = Far::start(ports, 0.0, "12.5").await;
    far.line.hold_a_read_of("T:dd:doSeq.PACT");
    far.active_and_over().await;
    far.shows("action").await;
    let began = task::Instant::now();
    far.until("a read held", |far| far.line.is_holding()).await;
    let run = Run { far, began };
    run.at(1_000).await;
    run.far.line.let_go();
    run
}

#[epics_base_rs::epics_test]
async fn activity_over_behind_ten_seconds_is_followed_on_a_slow_line() {
    let Some(ports) = line::rerun() else { return };
    let run = on_a_slow_line(ports).await;
    run.active(5_000, 10_500).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_inside_ten_seconds_is_none_in_a_standby_behind_them_on_a_slow_line() {
    let Some(ports) = line::rerun() else { return };
    let run = on_a_slow_line(ports).await;
    run.active(5_000, 5_500).await;
    run.at(10_500).await;
    run.far.put("standbyCalc", 1.0).await;
    run.far.until("doSeq done", |far| !far.running()).await;
    run.far.ends_standby_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_in_a_standby_that_ends_behind_ten_seconds_is_followed_on_a_slow_line() {
    let Some(ports) = line::rerun() else { return };
    let run = on_a_slow_line(ports).await;
    run.at(2_000).await;
    run.far.active_in_a_standby_in_the_run().await;
    run.at(10_500).await;
    run.far.put("standbyCalc", 0.0).await;
    run.far.ends_idle_after(2.0).await;
}

impl Far {
    /// `delay` gives the case its time before the action.
    async fn waits_a_second(&self) {
        self.put("delay", 1.0).await;
        self.active_and_over().await;
        self.shows("waiting").await;
    }

    async fn chain_behind_state(&self, record: &str) {
        self.ioc
            .put_record_field_from_ca("T:dd:state", "FLNK", EpicsValue::String(record.into()))
            .await
            .unwrap();
    }

    async fn runs_now(self) -> Run {
        self.until("doSeq runs", Self::running).await;
        let began = task::Instant::now();
        Run { far: self, began }
    }
}

/// The answer to "action", and so the put of `doSeq`, waits for the chain.
#[epics_base_rs::epics_test]
async fn activity_inside_ten_seconds_is_none_with_a_slow_chain_behind_state() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "12.5").await;
    far.waits_a_second().await;
    far.chain_behind_state("T:dd:slow").await;
    let run = far.runs_now().await;
    run.far.chain_behind_state("").await;
    if !run.active_in_time(5_000, 9_000).await {
        return;
    }
    run.far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_over_behind_ten_seconds_is_followed_with_a_slow_put_of_state() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "12.5").await;
    far.waits_a_second().await;
    far.line.hold_a_put_of("T:dd:state");
    far.until("a put held", |far| far.line.is_holding()).await;
    // not-a-wait: how long the put is on its way.
    task::sleep(Duration::from_secs(3)).await;
    far.line.let_go();
    let run = far.runs_now().await;
    run.over_in_a_cut(10_250).await;
    run.far.ends_idle_after(2.0).await;
}

const HOUR: Duration = Duration::from_secs(3600);

impl Far {
    /// `state` has the time stamp `at` until the records' clock is set.
    fn stamps_state(&self, at: SystemTime) {
        let state = self.ioc.get_record("T:dd:state").unwrap();
        let common = &mut state.write().common;
        common.set_tse(EPICS_TIME_EVENT_DEVICE_TIME);
        common.time = at.into();
    }

    fn sets_the_clock(&self) {
        let state = self.ioc.get_record("T:dd:state").unwrap();
        state.write().common.set_tse(0);
    }
}

#[epics_base_rs::epics_test]
async fn activity_over_behind_ten_seconds_is_followed_with_the_records_clock_set_back() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "12.5").await;
    far.stamps_state(SystemTime::now() + HOUR);
    far.put("activeCalc", 1.0).await;
    far.shows("active").await;
    far.sets_the_clock();
    far.put("activeCalc", 0.0).await;
    let run = far.runs_now().await;
    run.over_in_a_cut(10_250).await;
    run.far.ends_idle_after(2.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_inside_ten_seconds_is_none_with_the_records_clock_set_forward() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "12.5").await;
    far.stamps_state(SystemTime::now() - HOUR);
    far.waits_a_second().await;
    far.sets_the_clock();
    let run = far.runs_now().await;
    if !run.active_in_time(5_000, 9_000).await {
        return;
    }
    run.far.ends_idle_after(1.0).await;
}

/// "action" is told again, and put again only once all are back.
#[epics_base_rs::epics_test]
async fn activity_inside_ten_seconds_is_none_with_one_missing_beyond_them() {
    let Some(ports) = line::rerun() else { return };
    let run = Run::of("12.5", ports).await;
    run.at(2_000).await;
    run.far.line.late("T:dd:debug.VAL", Duration::from_secs(9));
    run.far.line.cut();
    run.far.lost().await;
    run.far.line.mend();
    if !run.active_in_time(5_000, 9_000).await {
        return;
    }
    run.at(10_500).await;
    assert_eq!(lost_channels(), 1, "debug was back too soon");
    run.far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn activity_inside_a_run_is_none_in_a_standby_that_begins_behind_it_in_a_cut() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("5", ports).await;
    far.active_and_over_in_the_run().await;
    far.cut(async |far| {
        far.until("doSeq done", |far| !far.running()).await;
        far.put("standbyCalc", 1.0).await;
    })
    .await;
    far.ends_standby_after(1.0).await;
}

impl Far {
    async fn in_a_long_wait(ports: [u16; 2]) -> Self {
        let far = Self::start(ports, 0.0, "0").await;
        far.waits_a_second().await;
        far
    }

    /// Behind the cut `missing` alone is not back for three seconds, and
    /// `leaf` is put to `value`, which brings the program to `state`.
    async fn heard_without(&self, missing: &str, leaf: &str, value: f64, state: &str) {
        self.lost().await;
        self.line
            .late(&format!("T:dd:{missing}"), Duration::from_secs(3));
        self.line.mend();
        self.until("all back but one", |_| lost_channels() <= 1)
            .await;
        self.put(leaf, value).await;
        self.until(state, |far| seq_current_state(far.tid) == Some(state))
            .await;
        assert_eq!(lost_channels(), 1, "{missing} was back too soon");
    }

    async fn disabled_without(&self, missing: &str) {
        self.heard_without(missing, "enable", 0.0, "disable").await;
        self.put("enable", 1.0).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_disable_in_the_wait_drops_the_action_without_active() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_long_wait(ports).await;
    far.line.cut();
    far.disabled_without("activeCalc").await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_disable_ahead_of_the_put_drops_the_action_without_active() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_long_wait(ports).await;
    far.line.cut_at_a_put_of("T:dd:state");
    far.disabled_without("activeCalc").await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_disable_behind_a_lost_put_drops_the_action_without_active() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.cut_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.disabled_without("activeCalc").await;
    far.ends_idle_after(0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_disable_behind_a_put_that_ran_is_no_second_run() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_run_of("1", ports).await;
    far.line.cut();
    far.until("doSeq done", |far| !far.running()).await;
    far.disabled_without("activeCalc").await;
    far.ends_idle_after(1.0).await;
}

/// Whether it was lost is not known yet.
#[epics_base_rs::epics_test]
async fn a_disable_behind_a_lost_put_drops_the_action_without_do_seq() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.cut_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.disabled_without("doSeq.PACT").await;
    far.ends_idle_after(0.0).await;
}

/// It is told while the program still puts `state`, as the last thing before
/// `doSeq`: as in C that runs all the same.
#[epics_base_rs::epics_test]
async fn a_disable_as_the_action_begins_comes_behind_it() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::in_a_long_wait(ports).await;
    far.chain_behind_state("T:dd:slow").await;
    far.shows("action").await;
    far.put("enable", 0.0).await;
    far.shows("disable").await;
    assert_eq!(far.runs(), 1.0);
    far.put("enable", 1.0).await;
    far.ends_idle_after(1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_standby_behind_a_lost_put_holds_the_action_without_active() {
    let Some(ports) = line::rerun() else { return };
    let far = Far::start(ports, 0.0, "0").await;
    far.line.cut_at_a_put_of("T:dd:doSeq.PROC");
    far.active_and_over().await;
    far.heard_without("activeCalc", "standbyCalc", 1.0, "standby")
        .await;
    far.put("standbyCalc", 0.0).await;
    far.ends_idle_after(1.0).await;
}
