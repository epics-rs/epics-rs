//! `delayDo.st` beside records in another IOC, over a line that is cut: what
//! is told again is no activity, and an action that is due is done once.

use crate::common::serve;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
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
use std::time::Duration;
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
        let count = r#"record(calc, "T:dd:runs") { field(CALC, "VAL+1") field(VAL, "0") }"#;
        let delay = DELAY.as_secs_f64().to_string();
        let macros = [
            ("P", "T:"),
            ("R", "dd"),
            ("D_DLY1", runs_for),
            ("D_STR1", "1"),
            ("D_LNK1", "T:dd:runs.PROC"),
            ("DELAY", &delay),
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

    /// The program has heard all that `activeCalc` was before it was `value`.
    async fn active_heard(&self, value: f64) {
        self.put("activeCalc", value).await;
        self.until("activeCalc heard", |far| {
            far.client.get_pv("C:active").unwrap().to_f64() == Some(value)
        })
        .await;
    }

    async fn active_and_over(&self) {
        self.put("activeCalc", 1.0).await;
        self.shows("active").await;
        self.put("activeCalc", 0.0).await;
    }

    /// The line is cut, `meanwhile` happens, and all channels are back.
    async fn cut(&self, meanwhile: impl AsyncFnOnce(&Self)) {
        self.line.cut();
        self.back(meanwhile).await;
    }

    /// The same once the line is cut by itself.
    async fn back(&self, meanwhile: impl AsyncFnOnce(&Self)) {
        self.until("the line cut", |far| far.line.is_cut()).await;
        self.until("the channels lost", |_| lost_channels() > 0)
            .await;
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
        self.active_and_over().await;
        self.until("doSeq run again", |far| far.runs() > runs).await;
        self.shows("idle").await;
        assert_eq!(self.runs(), runs + 1.0);
    }
}

async fn put(ioc: &Arc<PvDatabase>, leaf: &str, value: f64) {
    ioc.put_record_field_from_ca(&format!("T:dd:{leaf}"), "VAL", EpicsValue::Double(value))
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
    far.active_heard(1.0).await;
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
