//! A link lost in a running scan holds the point at hand, which is taken anew
//! once it is back.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{ECA_DISCONN, ECA_GETFAIL};
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush};
use raw_ca::scripted::{Server, Stall};

use super::a_records_links_are_called_in_their_circuits_order::{
    Ioc, PV_OK, with_ioc, with_started,
};

/// How long a scan of [`with_limit`] waits for a link.
const LIMIT: Duration = Duration::from_secs(7);

fn with_limit(records: &str, body: impl AsyncFnOnce(&Ioc)) {
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        body(&Ioc::new(server, records).await).await;
    });
}

/// What scan `S` logs of its links from here on.
struct Logged(Arc<Mutex<Vec<String>>>);

impl Logged {
    fn new() -> Self {
        let logged = Arc::new(Mutex::new(Vec::new()));
        let lines = logged.clone();
        errlog_add_listener(move |message| {
            let links = message
                .lines()
                .filter(|line| line.starts_with("S: ") && !line.contains("notifyCallback"));
            lines.lock().unwrap().extend(links.map(str::to_string));
        });
        Self(logged)
    }

    fn take(&self) -> Vec<String> {
        errlog_flush();
        std::mem::take(&mut *self.0.lock().unwrap())
    }
}

/// A scan of three points with a link of each kind; its `LOST` ones are on
/// the circuit that stalls.
const SCAN: &str = r#"
    record(sscan, "S") {
      field(MPTS, "10") field(NPTS, "3") field(FLNK, "RUNS")
      field(P1PV, "A") field(P1SP, "1") field(P1EP, "3") field(R1PV, "R")
      field(D01PV, "D") field(T1PV, "T")
    }
    record(calc, "RUNS") { field(CALC, "VAL+1") }
"#;
const LINKS: [(&str, &str, &str); 4] = [
    ("A", "S.P1NV", "P1PV"),
    ("R", "S.R1NV", "R1PV"),
    ("D", "S.D01NV", "D01PV"),
    ("T", "S.T1NV", "T1PV"),
];

/// What a point does, one after the other.
#[derive(Clone, Copy, Debug, PartialEq)]
enum At {
    Move,
    Trigger,
    Read,
}

impl Ioc {
    async fn connected(&self) {
        self.answers("A", 0.0).await;
        self.are_there().await;
    }

    async fn are_there(&self) {
        for (_, nv, _) in LINKS {
            self.until(nv, |nv| nv == PV_OK).await;
        }
    }

    async fn starts(&self) -> f64 {
        let runs = self.get("RUNS");
        self.put("S", "EXSC").await;
        runs + 1.0
    }

    /// The scan does its point up to `at`, which is not answered.
    async fn point_up_to(&self, at: At) {
        drop(self.server.written("A").await);
        if at == At::Move {
            return;
        }
        self.moves("A").await;
        drop(self.server.written("T").await);
        if at == At::Trigger {
            return;
        }
        self.moves("T").await;
        drop(self.server.read("RD").await);
    }

    async fn move_and_trigger(&self, trigger: &str) {
        self.moves("A").await;
        self.moves(trigger).await;
    }

    /// A point of the scan, which reads `value` and ten times that.
    async fn point(&self, value: f64) {
        self.point_up_to(At::Read).await;
        self.answers("R", value).await;
        self.answers("D", 10.0 * value).await;
    }

    /// `name` is back; its server tells its value as it does to a new client.
    async fn finds(&self, name: &str, nv: &str) {
        let back = Instant::now();
        self.until(nv, |nv| nv == PV_OK).await;
        if !"ARD".contains(&name.to_uppercase()) {
            return;
        }
        {
            let circuit = self.server.reconnected(name).await;
            circuit.segment([circuit.event(name, 1.0)]);
        }
        // The link asks once more behind the answer to its control get. A
        // circuit still marked unresponsive refuses that get, and the link
        // goes without after the limit.
        if back.elapsed() < LIMIT {
            self.answers(name, 1.0).await;
        }
    }

    async fn loses(&self, name: &str, nv: &str) -> Stall<'_> {
        let circuit = match name.chars().next() {
            Some(alone) if alone.is_ascii_lowercase() => alone,
            _ => 'A',
        };
        let stall = self.server.stall(circuit);
        {
            let circuit = self.server.made(circuit, 1).await;
            circuit.segment([circuit.disconnect(name)]);
        }
        self.until(nv, |nv| nv != PV_OK).await;
        stall
    }

    fn array(&self, field: &str) -> Vec<f64> {
        let count = self.get("S.CPT") as usize;
        match self.db.get_pv(field).expect("a field") {
            EpicsValue::DoubleArray(values) => values[..count].to_vec(),
            EpicsValue::FloatArray(values) => {
                values[..count].iter().copied().map(f64::from).collect()
            }
            value => panic!("no array: {value:?}"),
        }
    }
}

/// Whatever link is lost, wherever in the point.
#[test]
fn a_point_that_lost_a_link_is_taken_anew() {
    with_ioc(SCAN, async |ioc| {
        let logged = Logged::new();
        ioc.connected().await;
        for (at, (name, nv, field)) in [At::Move, At::Trigger, At::Read]
            .into_iter()
            .flat_map(|at| LINKS.map(|link| (at, link)))
        {
            let runs = ioc.starts().await;
            ioc.point(1.0).await;
            ioc.point_up_to(at).await;
            let stall = ioc.loses(name, nv).await;
            match at {
                At::Move if name != "A" => ioc.moves("A").await,
                At::Trigger if name != "T" => ioc.moves("T").await,
                At::Read if name == "R" => ioc.answers("D", 77.0).await,
                At::Read if name == "D" => ioc.answers("R", 77.0).await,
                At::Read => {
                    ioc.answers("R", 77.0).await;
                    ioc.answers("D", 77.0).await;
                }
                _ => {}
            }
            ioc.says("S", &format!("Waiting for {field} to connect"))
                .await;
            assert_eq!((ioc.get("S.CPT"), ioc.get("S.BUSY")), (1.0, 1.0));
            drop(stall);
            ioc.finds(name, nv).await;
            ioc.point(2.0).await;
            ioc.point(3.0).await;
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(ioc.message("S"), "SCAN Complete");
            assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (3.0, 0.0));
            assert_eq!(ioc.array("S.P1RA"), [1.0, 2.0, 3.0]);
            assert_eq!(ioc.array("S.D01DA"), [10.0, 20.0, 30.0]);
            let mut anew = format!("S: {field} back: point 2 of 3 is taken anew");
            if at != At::Move {
                anew += ", its detectors triggered once more";
            }
            assert_eq!(logged.take(), [anew]);
        }
    });
}

/// A scan of two points with an output of each kind.
const OUTPUTS: &str = r#"
    record(sscan, "S") {
      field(MPTS, "10") field(NPTS, "2") field(FLNK, "RUNS") field(PASM, "START POS")
      field(P1PV, "A") field(P1SP, "1") field(P1EP, "2") field(D01PV, "D")
      field(T1PV, "T") field(BSPV, "B") field(ASPV, "E") field(A1PV, "C")
    }
    record(calc, "RUNS") { field(CALC, "VAL+1") }
"#;

/// What it asks of its links, one after the other.
const STEPS: &str = "BATDATDCAE";

/// An output lost in a scan of [`OUTPUTS`].
struct Lost {
    name: char,
    field: &'static str,
    /// Lost before this step is answered.
    at: usize,
    /// The step the scan goes on with once the link is back.
    again: usize,
    points: f64,
    ends: &'static str,
    /// What the scan still puts when the link is not back.
    after: &'static str,
}

#[rustfmt::skip]
const LOST: [Lost; 12] = [
    lost('B', "BSPV", 0, 0, 0.0, "Scan ended at the start: BSPV lost", "CAE"),
    lost('A', "P1PV", 0, 1, 0.0, "Scan ended at the start: P1PV lost", "CE"),
    lost('A', "P1PV", 4, 4, 1.0, "Scan ended at point 2: P1PV lost", "CE"),
    lost('A', "P1PV", 5, 4, 1.0, "Scan ended at point 2: P1PV lost", "CE"),
    lost('T', "T1PV", 4, 4, 1.0, "Scan ended at point 2: T1PV lost", "CAE"),
    lost('T', "T1PV", 5, 4, 1.0, "Scan ended at point 2: T1PV lost", "CAE"),
    lost('C', "A1PV", 6, 7, 2.0, "Array trigger A1PV lost", "AE"),
    lost('C', "A1PV", 7, 7, 2.0, "Array trigger A1PV lost", "AE"),
    lost('A', "P1PV", 7, 8, 2.0, "Scan ended at the retrace: P1PV lost", "E"),
    lost('A', "P1PV", 8, 8, 2.0, "Scan ended at the retrace: P1PV lost", "E"),
    lost('E', "ASPV", 8, 9, 2.0, "SCAN Complete", ""),
    lost('E', "ASPV", 9, 9, 2.0, "SCAN Complete", ""),
];

const fn lost(
    name: char,
    field: &'static str,
    at: usize,
    again: usize,
    points: f64,
    ends: &'static str,
    after: &'static str,
) -> Lost {
    Lost {
        name,
        field,
        at,
        again,
        points,
        ends,
        after,
    }
}

/// A scan of [`OUTPUTS`] on its way to losing `lost`, which is `name` there.
struct Losing<'a> {
    ioc: &'a Ioc,
    lost: &'a Lost,
    name: char,
}

impl Losing<'_> {
    async fn connected(&self) {
        self.ioc.answers(&self.named('A'), 0.0).await;
        for nv in ["P1NV", "D01NV", "T1NV", "BSNV", "ASNV", "A1NV"] {
            self.ioc.until(&format!("S.{nv}"), |nv| nv == PV_OK).await;
        }
    }

    fn named(&self, step: char) -> String {
        let is_lost = step == self.lost.name;
        String::from(if is_lost { self.name } else { step })
    }

    async fn serves(&self, steps: &str) {
        for step in steps.chars() {
            let name = self.named(step);
            match step {
                'D' => self.ioc.answers(&name, 1.0).await,
                _ => self.ioc.moves(&name).await,
            }
        }
    }

    fn nv(&self) -> String {
        format!("S.{}", self.lost.field.replace("PV", "NV"))
    }

    /// The scan is in its wait for the link.
    async fn lost(&self) -> (f64, Stall<'_>) {
        let Self { ioc, lost, .. } = self;
        let runs = ioc.starts().await;
        self.serves(&STEPS[..lost.at]).await;
        let step = STEPS[lost.at..].chars().next().expect("a step");
        let name = self.named(step);
        if step == 'D' {
            drop(ioc.server.read(&name).await);
        } else {
            drop(ioc.server.written(&name).await);
        }
        let stall = ioc.server.stall(self.name);
        {
            let mut circuit = ioc.server.made(self.name, 1).await;
            let gone = String::from(self.name);
            circuit.segment([circuit.disconnect(&gone)]);
            if step == lost.name {
                circuit.written(&gone, ECA_DISCONN);
            }
        }
        ioc.until(&self.nv(), |nv| nv != PV_OK).await;
        if step != lost.name {
            self.serves(&String::from(step)).await;
        }
        ioc.says("S", &format!("Waiting for {} to connect", lost.field))
            .await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.BUSY")), (lost.points, 1.0));
        (runs, stall)
    }

    async fn is_put(&self, name: char, within: Duration) -> bool {
        let name = self.named(name);
        timeout(within, self.ioc.server.written(&name))
            .await
            .is_ok()
    }

    /// Answers what the scan still puts until it has ended.
    async fn ends(&self, runs: f64) -> String {
        let mut puts = String::new();
        while self.ioc.get("RUNS") != runs {
            for name in "BATCE".chars() {
                if self.is_put(name, Duration::from_millis(5)).await {
                    self.serves(&String::from(name)).await;
                    puts.push(name);
                }
            }
        }
        puts
    }

    /// Nothing is put to the link, now that it is back.
    async fn has_ended(&self, runs: f64) {
        // absence-window: a put too many shows nothing else to wait for.
        assert!(
            !self
                .is_put(self.lost.name, Duration::from_millis(300))
                .await
        );
        assert_eq!(self.ioc.get("RUNS"), runs);
    }
}

/// A scan whose link is back in time, one aborted in its wait and one whose
/// link is not back.
fn a_scan_that_lost_an_output(case: usize) {
    let lost = &LOST[case];
    let name = lost.name.to_ascii_lowercase();
    let records = OUTPUTS.replace(
        &format!("{:?}", lost.name.to_string()),
        &format!("{:?}", name.to_string()),
    );
    with_limit(&records, async |ioc| {
        let losing = Losing { ioc, lost, name };
        losing.connected().await;
        let (runs, stall) = losing.lost().await;
        // not-a-wait: how long the link stays away
        sleep(LIMIT - Duration::from_millis(2500)).await;
        drop(stall);
        ioc.finds(&String::from(name), &losing.nv()).await;
        losing.serves(&STEPS[lost.again..]).await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(ioc.message("S"), "SCAN Complete");
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (2.0, 0.0));

        let (runs, stall) = losing.lost().await;
        let waits = Instant::now();
        ioc.write("S", "EXSC", EpicsValue::Short(0)).await;
        let after = losing.ends(runs).await;
        assert!(waits.elapsed() < Duration::from_secs(2));
        // Behind the points an abort leaves out what is left to do.
        assert_eq!(
            after,
            if lost.at < 8 && lost.name != 'A' || lost.at < 7 {
                lost.after
            } else {
                ""
            }
        );
        assert_eq!(ioc.get("S.ALRT"), 0.0);
        drop(stall);
        ioc.finds(&String::from(name), &losing.nv()).await;
        losing.has_ended(runs).await;

        let logged = Logged::new();
        let waits = Instant::now();
        let (runs, stall) = losing.lost().await;
        let after = losing.ends(runs).await;
        assert!(waits.elapsed() > LIMIT);
        assert_eq!((&*ioc.message("S"), &*after), (lost.ends, lost.after));
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (lost.points, 1.0));
        assert_eq!(["S.EXSC", "S.BUSY"].map(|field| ioc.get(field)), [0.0; 2]);
        let what = match (lost.name, lost.points) {
            ('E', _) => "the after-scan put is left out",
            ('C', _) => "the array read goes on without it",
            (_, 0.0) => "the scan ends at the start",
            (_, 1.0) => "the scan ends at point 2 of 2",
            _ => "the scan ends at the retrace",
        };
        let given_up = format!("S: {} not back after 7 s: {what}", lost.field);
        assert_eq!(logged.take(), [given_up]);
        drop(stall);
        ioc.until(&losing.nv(), |nv| nv == PV_OK).await;
        losing.has_ended(runs).await;
    });
}

macro_rules! lost_outputs {
    ($($test:ident: $case:literal,)*) => {$(
        #[test]
        fn $test() {
            a_scan_that_lost_an_output($case);
        }
    )*};
}

lost_outputs! {
    a_before_scan_put_is_cut: 0,
    a_positioner_is_lost_in_the_before_scan_put: 1,
    a_positioner_is_lost_while_it_moves: 2,
    a_positioner_is_lost_while_it_stands: 3,
    a_trigger_is_lost_before_its_put: 4,
    a_trigger_is_lost_in_the_exposure: 5,
    an_array_trigger_is_lost_before_its_put: 6,
    an_array_trigger_is_lost_in_its_put: 7,
    a_positioner_is_lost_before_the_retrace: 8,
    a_positioner_is_lost_in_the_retrace: 9,
    an_after_scan_link_is_lost_before_its_put: 10,
    an_after_scan_link_is_lost_in_its_put: 11,
}

/// [`SCAN`] of four points. Link `name` has a lower-case name, that of the
/// second circuit: the client ends one that does not answer.
fn alone(name: &str) -> String {
    SCAN.replace('3', "4")
        .replace(&format!("{name:?}"), &format!("{:?}", name.to_lowercase()))
}

/// A detector or readback that is not back in time is gone without, and once
/// it is back, the next loss of it is waited for.
fn an_input_is_not_back(name: &str, positions: [f64; 4], counts: [f64; 4]) {
    let (_, nv, field) = LINKS
        .into_iter()
        .find(|link| link.0 == name)
        .expect("a link");
    let lost = &*name.to_lowercase();
    let [r, d] = ["R", "D"].map(|n| if n == name { lost } else { n });
    let left = if name == "R" { d } else { r };
    let reads = async |ioc: &Ioc, value: f64| {
        ioc.answers(r, value).await;
        ioc.answers(d, 10.0 * value).await;
    };
    with_limit(&alone(name), async |ioc| {
        ioc.connected().await;
        for alarm in [0.0, 1.0] {
            let runs = ioc.starts().await;
            ioc.moves("A").await;
            assert_eq!(ioc.get("S.ALRT"), 0.0, "after {alarm}");
            ioc.moves("T").await;
            reads(ioc, 5.0).await;

            ioc.move_and_trigger("T").await;
            drop(ioc.server.read(r).await);
            drop(ioc.server.read(d).await);
            let waits = Instant::now();
            let stall = ioc.loses(lost, nv).await;
            ioc.answers(left, 50.0).await;
            ioc.says("S", &format!("Waiting for {field} to connect"))
                .await;
            drop(ioc.server.written("A").await);
            assert!(waits.elapsed() >= LIMIT);
            assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (2.0, 1.0));
            assert_eq!(ioc.message("S"), "Scanning ...");

            ioc.move_and_trigger("T").await;
            ioc.answers(left, 50.0).await;
            drop(ioc.server.written("A").await);
            drop(stall);
            ioc.finds(lost, nv).await;

            ioc.move_and_trigger("T").await;
            drop(ioc.server.read(d).await);
            let stall = ioc.loses(lost, nv).await;
            ioc.answers(left, 77.0).await;
            ioc.says("S", &format!("Waiting for {field} to connect"))
                .await;
            drop(stall);
            ioc.finds(lost, nv).await;
            ioc.move_and_trigger("T").await;
            reads(ioc, 8.0).await;
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(ioc.message("S"), "SCAN Complete");
            assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (4.0, 1.0));
            assert_eq!(ioc.array("S.P1RA"), positions);
            assert_eq!(ioc.array("S.D01DA"), counts);
        }
    });
}

#[test]
fn a_detector_that_is_not_back_is_gone_without() {
    an_input_is_not_back("D", [5.0, 50.0, 50.0, 8.0], [50.0, 0.0, 0.0, 80.0]);
}

#[test]
fn a_readback_that_is_not_back_is_gone_without() {
    an_input_is_not_back("R", [5.0, 2.0, 3.0, 8.0], [50.0, 50.0, 50.0, 80.0]);
}

/// A link that comes and goes does not hold a point for good.
#[test]
fn a_point_is_taken_anew_three_times() {
    with_ioc(SCAN, async |ioc| {
        ioc.connected().await;
        for (name, nv, field) in LINKS {
            let runs = ioc.starts().await;
            ioc.point(1.0).await;
            for _ in 0..4 {
                ioc.point_up_to(At::Read).await;
                let stall = ioc.loses(name, nv).await;
                for other in ["R", "D"].into_iter().filter(|other| *other != name) {
                    ioc.answers(other, 77.0).await;
                }
                ioc.says("S", &format!("Waiting for {field} to connect"))
                    .await;
                drop(stall);
                ioc.finds(name, nv).await;
            }
            if let "A" | "T" = name {
                ioc.until("RUNS", |n| n == runs).await;
                let ended = format!("Scan ended at point 2: {field} lost");
                assert_eq!((ioc.message("S"), ioc.get("S.CPT")), (ended, 1.0));
            } else {
                ioc.point(3.0).await;
                ioc.until("RUNS", |n| n == runs).await;
                assert_eq!(
                    (&*ioc.message("S"), ioc.get("S.CPT")),
                    ("SCAN Complete", 3.0)
                );
                // Not what the link read before the last loss.
                let (position, count) = if name == "R" {
                    (2.0, 77.0)
                } else {
                    (77.0, 0.0)
                };
                assert_eq!(ioc.array("S.P1RA"), [1.0, position, 3.0]);
                assert_eq!(ioc.array("S.D01DA"), [10.0, count, 30.0]);
            }
            assert_eq!(ioc.get("S.ALRT"), 1.0);
        }
    });
}

/// A motor on its way to its limit refuses a put that is one digit further. At
/// 0, where a record started anew stands, one that acts on a change alone needs
/// the digit; it points to the other places of the scan.
#[test]
fn a_positioner_is_put_again_to_the_place_itself() {
    let records = SCAN.replace("field(P1PV", r#"field(PASM, "START POS") field(P1PV"#);
    with_ioc(&records, async |ioc| {
        ioc.connected().await;
        let to_0 = [
            (0.0, 10.0),
            (0.0, -10.0),
            (10.0, 0.0),
            (-10.0, 0.0),
            (5.0, -5.0),
        ];
        let to_limit = [(113.0, 120.0), (-113.0, -120.0), (2.0, 2.0)];
        for (sp, ep) in to_limit.into_iter().chain(to_0) {
            ioc.write("S", "P1SP", EpicsValue::Double(sp)).await;
            ioc.write("S", "P1EP", EpicsValue::Double(ep)).await;
            let runs = ioc.starts().await;
            for place in [sp, (sp + ep) / 2.0, ep, sp] {
                for _ in 0..3 {
                    drop(ioc.server.written("A").await);
                    drop(ioc.loses("A", "S.P1NV").await);
                    ioc.finds("A", "S.P1NV").await;
                    drop(ioc.server.written("A").await);
                    let put = ioc.get("S.P1DV");
                    if place == 0.0 {
                        let inside = put.clamp(sp.min(ep), sp.max(ep));
                        assert!(put != 0.0 && put == inside, "{sp} to {ep}: {put}");
                        assert!(put.abs() < 1e-14, "{sp} to {ep}: {put}");
                    } else {
                        assert_eq!(put, place, "{sp} to {ep}");
                    }
                }
                if ioc.get("S.FAZE") < 8.0 {
                    ioc.point(place).await;
                } else {
                    ioc.moves("A").await;
                }
            }
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(ioc.message("S"), "SCAN Complete");
        }
    });
}

/// What the start took anew does not count for the first point.
#[test]
fn each_step_is_taken_anew_three_times() {
    let records = SCAN.replace("field(D01PV", r#"field(BSPV, "B") field(D01PV"#);
    with_ioc(&records, async |ioc| {
        ioc.connected().await;
        let runs = ioc.starts().await;
        for _ in 0..3 {
            drop(ioc.server.written("B").await);
            let stall = ioc.loses("B", "S.BSNV").await;
            ioc.says("S", "Waiting for BSPV to connect").await;
            drop(stall);
            ioc.finds("B", "S.BSNV").await;
        }
        ioc.moves("B").await;
        ioc.point_up_to(At::Read).await;
        let stall = ioc.loses("D", "S.D01NV").await;
        ioc.answers("R", 77.0).await;
        ioc.says("S", "Waiting for D01PV to connect").await;
        drop(stall);
        ioc.finds("D", "S.D01NV").await;
        for value in [1.0, 2.0, 3.0] {
            ioc.point(value).await;
        }
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(ioc.array("S.D01DA"), [10.0, 20.0, 30.0]);
        assert_eq!(ioc.get("S.ALRT"), 0.0);
    });
}

/// The IOC of an array that was lost behind its trigger may have started anew
/// since, without what that trigger brought.
#[test]
fn an_array_lost_behind_its_trigger_is_triggered_once_more() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(D01PV, "d") field(A1PV, "C") field(ACQT, "1D ARRAY")
          field(FLNK, "RUNS")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    with_started(Server::start(None), async |server| {
        server.array("d", 2);
        let ioc = Ioc::new(server, RECORDS).await;
        for nv in ["S.D01NV", "S.A1NV"] {
            ioc.until(nv, |nv| nv == PV_OK).await;
        }
        for asked in [false, true] {
            let runs = ioc.starts().await;
            ioc.answers("d", 1.0).await;
            drop(ioc.server.written("C").await);
            if asked {
                ioc.moves("C").await;
                drop(ioc.server.read("d").await);
            }
            let stall = ioc.loses("d", "S.D01NV").await;
            if !asked {
                ioc.moves("C").await;
            }
            ioc.says("S", "Waiting for D01PV to connect").await;
            drop(stall);
            ioc.finds("d", "S.D01NV").await;
            ioc.moves("C").await;
            ioc.answers("d", 5.0).await;
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(ioc.array("S.D01DA"), [5.0; 2], "asked: {asked}");
            assert_eq!(ioc.get("S.ALRT"), 0.0);
        }
    });
}

/// A scan at work takes no other points, wherever a link holds it.
#[test]
fn a_scan_held_for_a_link_keeps_its_points() {
    with_ioc(SCAN, async |ioc| {
        ioc.connected().await;
        for (at, faze) in [(At::Move, 5.0), (At::Trigger, 7.0), (At::Read, 15.0)] {
            let runs = ioc.starts().await;
            ioc.point_up_to(at).await;
            let (name, nv, pv) = LINKS[match at {
                At::Move => 0,
                At::Trigger => 3,
                At::Read => 2,
            }];
            let stall = ioc.loses(name, nv).await;
            if at == At::Read {
                ioc.answers("R", 77.0).await;
            }
            ioc.says("S", &format!("Waiting for {pv} to connect")).await;
            assert_eq!(ioc.get("S.FAZE"), faze);
            for (field, value) in [
                ("NPTS", 2.0),
                ("P1SI", 0.5),
                ("P1EP", 9.0),
                ("P1SM", 1.0),
                ("P1DV", 9.0),
            ] {
                let field = format!("S.{field}");
                let before = ioc.get(&field);
                let put = ioc.db.put_pv(&field, EpicsValue::Double(value)).await;
                assert!(put.is_err(), "{field} at FAZE {faze}");
                assert_eq!(ioc.get(&field), before);
            }
            for (field, value) in [("AWCT", 0.0), ("AWAIT", 0.0), ("ATIME", 0.5), ("CMND", 0.0)] {
                ioc.write("S", field, EpicsValue::Double(value)).await;
                assert_eq!(ioc.get(&format!("S.{field}")), value);
            }
            drop(stall);
            ioc.finds(name, nv).await;
            for value in [1.0, 2.0, 3.0] {
                ioc.point(value).await;
            }
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(ioc.get("S.CPT"), 3.0);
            assert_eq!(ioc.array("S.P1RA"), [1.0, 2.0, 3.0]);
        }
    });
}

/// A client may prepare the next scan once the last point is in, as in C, but
/// not while the scan is on its way back.
#[test]
fn a_scan_takes_new_points_between_its_last_one_and_its_way_back() {
    let records = SCAN.replace(
        "field(P1PV",
        r#"field(PASM, "START POS") field(AWAIT, "1") field(P1PV"#,
    );
    with_ioc(&records, async |ioc| {
        let puts = async |value: f64| {
            for field in ["NPTS", "P1SP", "P1EP"] {
                let field = format!("S.{field}");
                let before = ioc.get(&field);
                let put = ioc.db.put_pv(&field, EpicsValue::Double(value)).await;
                let is = if put.is_ok() { value } else { before };
                assert_eq!(ioc.get(&field), is, "{field}");
                assert_eq!(put.is_ok(), ioc.get("S.DSTATE") == 5.0, "{field}");
            }
        };
        ioc.connected().await;
        let runs = ioc.starts().await;
        ioc.point(1.0).await;
        ioc.point(2.0).await;
        ioc.point_up_to(At::Read).await;
        puts(4.0).await;
        ioc.answers("R", 3.0).await;
        ioc.answers("D", 30.0).await;
        ioc.until("S.DSTATE", |state| state == 5.0).await;
        puts(5.0).await;
        ioc.write("S", "AWAIT", EpicsValue::Short(0)).await;
        drop(ioc.server.written("A").await);
        puts(6.0).await;
        ioc.moves("A").await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.NPTS")), (3.0, 5.0));
        assert_eq!(ioc.array("S.P1RA"), [1.0, 2.0, 3.0]);
        assert_eq!(ioc.array("S.D01DA"), [10.0, 20.0, 30.0]);
    });
}

/// The `WAIT` of a client that works on a point's trigger is not taken for
/// the end of its work on the next one. A trigger that was cut off may have
/// reached no client, and is not waited for.
#[test]
fn a_client_at_work_ends_that_before_its_point_is_taken_anew() {
    let records = SCAN.replace("field(D01PV", r#"field(AWCT, "1") field(D01PV"#);
    with_ioc(&records, async |ioc| {
        let client_ends = async || {
            ioc.until("S.WTNG", |waits| waits == 1.0).await;
            assert_eq!(ioc.get("S.WCNT"), 1.0);
            ioc.write("S", "WAIT", EpicsValue::Short(0)).await;
        };
        ioc.connected().await;
        let runs = ioc.starts().await;

        ioc.point_up_to(At::Trigger).await;
        let stall = ioc.loses("D", "S.D01NV").await;
        ioc.moves("T").await;
        ioc.says("S", "Waiting for D01PV to connect").await;
        drop(stall);
        ioc.finds("D", "S.D01NV").await;
        ioc.says("S", "Waiting for client").await;
        client_ends().await;

        ioc.point_up_to(At::Trigger).await;
        let stall = ioc.loses("T", "S.T1NV").await;
        ioc.says("S", "Waiting for T1PV to connect").await;
        drop(stall);
        ioc.finds("T", "S.T1NV").await;

        for value in [1.0, 2.0, 3.0] {
            ioc.move_and_trigger("T").await;
            client_ends().await;
            ioc.answers("R", value).await;
            ioc.answers("D", 10.0 * value).await;
        }
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(ioc.message("S"), "SCAN Complete");
        assert_eq!(ioc.array("S.D01DA"), [10.0, 20.0, 30.0]);
    });
}

/// A pause ends the wait, which has its whole time again behind it.
#[test]
fn a_pause_stops_the_wait_for_a_link() {
    with_limit(&alone("D"), async |ioc| {
        const PART: Duration = Duration::from_secs(4);
        let pause = async |on| ioc.write("S", "PAUS", EpicsValue::Enum(on)).await;
        let lost = async || {
            ioc.move_and_trigger("T").await;
            drop(ioc.server.read("d").await);
            let stall = ioc.loses("d", "S.D01NV").await;
            ioc.answers("R", 77.0).await;
            ioc.says("S", "Waiting for D01PV to connect").await;
            stall
        };
        ioc.connected().await;
        let runs = ioc.starts().await;
        let stall = lost().await;
        pause(1).await;
        ioc.says("S", "Scan pause asserted").await;
        drop(stall);
        ioc.finds("d", "S.D01NV").await;
        assert_eq!(ioc.message("S"), "Scan pause asserted");
        pause(0).await;
        for _ in 0..3 {
            ioc.move_and_trigger("T").await;
            ioc.answers("R", 1.0).await;
            ioc.answers("d", 10.0).await;
        }
        let _stall = lost().await;
        // not-a-wait: how long the scan waits ahead of the pause
        sleep(PART).await;
        pause(1).await;
        ioc.says("S", "Scan pause asserted").await;
        pause(0).await;
        ioc.says("S", "Waiting for D01PV to connect").await;
        // absence-window: the scan goes on without the link
        sleep(PART).await;
        assert_eq!(ioc.message("S"), "Waiting for D01PV to connect");
        ioc.write("S", "EXSC", EpicsValue::Short(0)).await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (3.0, 0.0));
        assert_eq!(ioc.array("S.D01DA"), [10.0; 3]);
    });
}

/// A flying motor does not wait: its scan goes on without a lost link at
/// once, and ends with a trigger it has put.
fn a_flying_scan_lost(name: &str) {
    let (_, nv, field) = LINKS
        .into_iter()
        .find(|link| link.0 == name)
        .expect("a link");
    let lost = &*name.to_lowercase();
    let [t, r, d] = ["T", "R", "D"].map(|n| if n == name { lost } else { n });
    let records = alone(name).replace("field(P1PV", r#"field(P1SM, "FLY") field(P1PV"#);
    with_ioc(&records, async |ioc| {
        let logged = Logged::new();
        ioc.answers(if name == "A" { "a" } else { "A" }, 0.0).await;
        ioc.are_there().await;
        let reads = async |left: &[&str]| {
            for name in left {
                ioc.answers(name, 7.0).await;
            }
        };
        let runs = ioc.starts().await;
        ioc.moves(if name == "A" { "a" } else { "A" }).await;
        ioc.moves(t).await;
        reads(&[r, d]).await;
        drop(ioc.server.written(t).await);
        let stall = ioc.loses(lost, nv).await;
        assert_eq!(ioc.get("S.ALRT"), 1.0);
        if name == "T" {
            ioc.until("RUNS", |n| n == runs).await;
            let ended = format!("Scan ended at point 2: {field} lost");
            assert_eq!((ioc.message("S"), ioc.get("S.CPT")), (ended, 1.0));
        } else {
            let left: Vec<&str> = [r, d].into_iter().filter(|n| *n != lost).collect();
            for _ in 0..3 {
                ioc.moves(t).await;
                reads(&left).await;
            }
            ioc.until("RUNS", |n| n == runs).await;
            assert_eq!(
                (&*ioc.message("S"), ioc.get("S.CPT")),
                ("SCAN Complete", 4.0)
            );
        }
        assert_eq!(ioc.get("S.ALRT"), 1.0);
        let what = match name {
            "T" => "the scan ends at point 2 of 4",
            "A" => "point 2 of 4 goes on",
            _ => "point 2 of 4 goes on without it",
        };
        assert_eq!(logged.take(), [format!("S: {field} lost: {what}")]);
        drop(stall);
    });
}

macro_rules! lost_in_flight {
    ($($test:ident: $name:literal,)*) => {$(
        #[test]
        fn $test() {
            a_flying_scan_lost($name);
        }
    )*};
}

lost_in_flight! {
    a_flying_scan_goes_on_without_its_positioner: "A",
    a_flying_scan_goes_on_without_its_readback: "R",
    a_flying_scan_goes_on_without_its_detector: "D",
    a_flying_scan_ends_with_its_trigger: "T",
}

/// A flying scan loses output `name`, which no put is out to, `at` point
/// `point` of three. If the next put to it is due before it is `back`, the
/// scan ends there.
fn a_flying_scan_lost_between(name: &str, acqt: &str, point: usize, at: At, back: bool) {
    let (nv, field, put_at) = match name {
        "A" => ("S.P1NV", "P1PV", At::Trigger),
        "B" => ("S.P2NV", "P2PV", At::Move),
        _ => ("S.T1NV", "T1PV", At::Trigger),
    };
    let lost = &*name.to_lowercase();
    let [a, b, t] = ["A", "B", "T"].map(|n| if n == name { lost } else { n });
    let points = if acqt == "SCALAR" { 3 } else { 1 };
    let steps = (1..=points).flat_map(|n| [At::Move, At::Trigger, At::Read].map(|at| (n, at)));
    let due = steps
        .clone()
        .skip_while(|step| *step != (point, at))
        .skip(1)
        .find(|step| step.1 == put_at && (name != "A" || step.0 == 1));
    let ends = due.filter(|_| !back);
    with_ioc(&flying(acqt, name), async |ioc| {
        let logged = Logged::new();
        ioc.answers(a, 0.0).await;
        ioc.answers(b, 0.0).await;
        ioc.are_there().await;
        let runs = ioc.starts().await;
        let mut stall = None;
        for step in steps {
            if ends == Some(step) {
                break;
            }
            if step == (1, At::Move) {
                ioc.moves(a).await;
            }
            match step.1 {
                At::Move => drop(ioc.server.written(b).await),
                At::Trigger => drop(ioc.server.written(t).await),
                At::Read => drop(ioc.server.read("RD").await),
            }
            if step == (point, at) {
                stall = Some(ioc.loses(lost, nv).await);
                if back {
                    stall = None;
                    ioc.finds(lost, nv).await;
                }
            }
            match step.1 {
                At::Move => ioc.moves(b).await,
                At::Trigger => ioc.moves(t).await,
                At::Read => ioc.answers("RD", 7.0).await,
            }
        }
        ioc.until("RUNS", |n| n == runs).await;
        let mut lines = vec![format!("S: {field} lost: point {point} of 3 goes on")];
        let (message, taken) = match ends {
            Some((n, _)) => {
                let end = format!("S: {field} away at its put: the scan ends at point {n} of 3");
                lines.push(end);
                (format!("Scan ended at point {n}: {field} lost"), n - 1)
            }
            None => ("SCAN Complete".into(), 3),
        };
        // An array scan that is cut short shows all its points, as in C.
        let taken = if acqt == "SCALAR" { taken } else { 3 };
        assert_eq!(
            (ioc.message("S"), ioc.get("S.CPT")),
            (message, taken as f64)
        );
        assert_eq!((ioc.get("S.ALRT"), logged.take()), (1.0, lines));
        if ends.is_some() {
            drop(stall);
            ioc.until(nv, |nv| nv == PV_OK).await;
            // absence-window: a put too many shows nothing else to wait for.
            let put = timeout(Duration::from_millis(300), ioc.server.written(lost));
            assert!(put.await.is_err());
        }
    });
}

/// [`SCAN`] with `A` flying, a positioner `B` that steps, and `name` on a
/// circuit of its own.
fn flying(acqt: &str, name: &str) -> String {
    let flies = format!(
        r#"field(ACQT, "{acqt}") field(P1SM, "FLY") field(P2PV, "B") field(P2SP, "1")
           field(P2EP, "3") field(P1PV"#
    );
    SCAN.replace("field(P1PV", &flies)
        .replace(&format!("{name:?}"), &format!("{:?}", name.to_lowercase()))
}

macro_rules! lost_between {
    ($($test:ident: $name:literal, $acqt:literal, $point:literal, $at:ident, $back:literal;)*) => {$(
        #[test]
        fn $test() {
            a_flying_scan_lost_between($name, $acqt, $point, At::$at, $back);
        }
    )*};
}

lost_between! {
    a_flying_scan_ends_at_the_put_of_its_trigger: "T", "SCALAR", 2, Read, false;
    a_flying_scan_ends_at_the_put_of_a_trigger_lost_in_the_move: "T", "SCALAR", 3, Move, false;
    a_flying_scan_triggers_once_its_trigger_is_back: "T", "SCALAR", 2, Read, true;
    a_flying_scan_triggers_a_trigger_back_in_the_move: "T", "SCALAR", 3, Move, true;
    a_flying_scan_goes_on_behind_its_last_trigger: "T", "SCALAR", 3, Read, false;
    a_flying_scan_ends_at_the_put_of_its_step_positioner: "B", "SCALAR", 2, Read, false;
    a_flying_scan_steps_once_its_positioner_is_back: "B", "SCALAR", 2, Read, true;
    a_flying_scan_goes_on_behind_its_last_step: "B", "SCALAR", 3, Read, false;
    a_flying_scan_ends_at_the_take_off_of_its_positioner: "A", "SCALAR", 1, Move, false;
    a_flying_scan_takes_off_once_its_positioner_is_back: "A", "SCALAR", 1, Move, true;
    an_array_scan_ends_at_the_put_of_its_trigger: "T", "1D ARRAY", 1, Move, false;
    an_array_scan_triggers_once_its_trigger_is_back: "T", "1D ARRAY", 1, Move, true;
    an_array_scan_goes_on_behind_its_trigger: "T", "1D ARRAY", 1, Read, false;
}

/// A trigger lost while the scan waits behind its put for what it started:
/// the detectors may stand on the IOC that went.
fn a_flying_scan_lost_its_trigger_behind_the_put(acqt: &str, waits: &str) {
    let waits = format!("{waits} field(P1PV");
    let records = flying(acqt, "T").replace("field(P1PV", &waits);
    with_ioc(&records, async |ioc| {
        let logged = Logged::new();
        ioc.answers("A", 0.0).await;
        ioc.answers("B", 0.0).await;
        ioc.are_there().await;
        let runs = ioc.starts().await;
        ioc.moves("A").await;
        ioc.moves("B").await;
        ioc.moves("t").await;
        let stall = ioc.loses("t", "S.T1NV").await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(ioc.message("S"), "Scan ended at point 1: T1PV lost");
        assert_eq!(ioc.get("S.ALRT"), 1.0);
        assert_eq!(
            logged.take(),
            ["S: T1PV lost: the scan ends at point 1 of 3"]
        );
        drop(stall);
    });
}

macro_rules! lost_in_the_exposure {
    ($($test:ident: $acqt:literal, $waits:literal;)*) => {$(
        #[test]
        fn $test() {
            a_flying_scan_lost_its_trigger_behind_the_put($acqt, $waits);
        }
    )*};
}

lost_in_the_exposure! {
    a_flying_scan_ends_with_its_trigger_in_the_detector_delay:
        "SCALAR", r#"field(DDLY, "1000")"#;
    a_flying_scan_ends_with_its_trigger_at_a_clients_work:
        "SCALAR", r#"field(AWCT, "1")"#;
    an_array_scan_ends_with_its_trigger_in_the_detector_delay:
        "1D ARRAY", r#"field(DDLY, "1000")"#;
    an_array_scan_ends_with_its_trigger_at_a_clients_work:
        "1D ARRAY", r#"field(AWCT, "1")"#;
}

/// An after-scan link that went with the link that ended the scan is not
/// waited for, but told.
#[test]
fn a_scan_that_ended_says_that_its_after_scan_put_is_left_out() {
    let records = alone("T")
        .replace("field(P1PV", r#"field(P1SM, "FLY") field(P1PV"#)
        .replace("field(D01PV", r#"field(ASPV, "e") field(D01PV"#);
    with_ioc(&records, async |ioc| {
        let logged = Logged::new();
        ioc.connected().await;
        ioc.until("S.ASNV", |nv| nv == PV_OK).await;
        let runs = ioc.starts().await;
        ioc.moves("A").await;
        drop(ioc.server.written("t").await);
        let stall = ioc.server.stall('t');
        {
            let circuit = ioc.server.made('t', 1).await;
            circuit.segment([circuit.disconnect("e"), circuit.disconnect("t")]);
        }
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(ioc.message("S"), "Scan ended at point 1: T1PV lost");
        assert_eq!(
            logged.take(),
            [
                "S: T1PV lost: the scan ends at point 1 of 4",
                "S: ASPV lost: the after-scan put is left out",
            ]
        );
        drop(stall);
    });
}

impl Ioc {
    /// Refuses each get of `D` until the scan puts its next step to `next`.
    async fn refuses_till(&self, next: &str) -> Duration {
        let waits = Instant::now();
        let part = Duration::from_millis(50);
        while timeout(part, self.server.written(next)).await.is_err() {
            let refused = async {
                let mut circuit = self.server.read("D").await;
                let refusal = circuit.refused("D", ECA_GETFAIL);
                circuit.segment([refusal]);
            };
            let _ = timeout(part, refused).await;
        }
        waits.elapsed()
    }
}

const GIVES_NO_VALUE: &str = "S: D01PV gives no value: point 2 of 4 goes on without it";

/// A detector whose server refuses its value is waited for as long as one
/// that is lost, and once; a pause ends that wait too.
#[test]
fn a_detector_that_gives_no_value_is_gone_without() {
    with_limit(&SCAN.replace('3', "4"), async |ioc| {
        let logged = Logged::new();
        ioc.connected().await;
        let runs = ioc.starts().await;
        ioc.point(1.0).await;
        ioc.move_and_trigger("T").await;
        ioc.answers("R", 5.0).await;
        let pause = async {
            // not-a-wait: how long the scan waits ahead of the pause
            sleep(Duration::from_secs(4)).await;
            ioc.write("S", "PAUS", EpicsValue::Enum(1)).await;
            ioc.write("S", "PAUS", EpicsValue::Enum(0)).await;
        };
        let (waited, ()) = tokio::join!(ioc.refuses_till("A"), pause);
        assert!(waited >= LIMIT + Duration::from_secs(4));
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (2.0, 1.0));
        ioc.move_and_trigger("T").await;
        ioc.answers("R", 5.0).await;
        assert!(ioc.refuses_till("A").await < LIMIT);
        ioc.point(4.0).await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(
            (&*ioc.message("S"), ioc.get("S.ALRT")),
            ("SCAN Complete", 1.0)
        );
        assert_eq!(ioc.array("S.D01DA"), [10.0, 0.0, 0.0, 40.0]);
        let lines = logged.take();
        assert_eq!(
            lines.iter().filter(|line| *line == GIVES_NO_VALUE).count(),
            1
        );
    });
}

/// A detector that may not be read any more is waited for as long.
#[test]
fn a_detector_that_may_not_be_read_is_gone_without() {
    with_limit(&SCAN.replace('3', "4"), async |ioc| {
        let logged = Logged::new();
        let rights = async |bits| {
            let circuit = ioc.server.monitored("D").await;
            circuit.segment([circuit.rights("D", bits)]);
        };
        ioc.connected().await;
        let runs = ioc.starts().await;
        ioc.point(1.0).await;
        ioc.point_up_to(At::Trigger).await;
        rights(2).await;
        ioc.until("S.D01NV", |nv| nv != PV_OK).await;
        let waits = Instant::now();
        ioc.moves("T").await;
        ioc.answers("R", 5.0).await;
        ioc.move_and_trigger("T").await;
        assert!(waits.elapsed() >= LIMIT);
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.ALRT")), (2.0, 1.0));
        let waits = Instant::now();
        ioc.answers("R", 5.0).await;
        drop(ioc.server.written("A").await);
        assert!(waits.elapsed() < LIMIT);
        rights(3).await;
        ioc.until("S.D01NV", |nv| nv == PV_OK).await;
        // The link asks once more, to tell the value it may read again.
        ioc.answers("D", 1.0).await;
        ioc.point(4.0).await;
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(
            (&*ioc.message("S"), ioc.get("S.ALRT")),
            ("SCAN Complete", 1.0)
        );
        assert_eq!(ioc.array("S.D01DA"), [10.0, 0.0, 0.0, 40.0]);
        let lines = logged.take();
        assert_eq!(
            lines.iter().filter(|line| *line == GIVES_NO_VALUE).count(),
            1
        );
    });
}

/// A start waits as long for the right to read where its motor stands as for a
/// lost link. It ends as without the position: a relative scan is refused and
/// an absolute one does not go back.
#[test]
fn a_position_that_may_not_be_read_holds_a_start_no_longer_than_a_lost_link() {
    const RECORDS: &str = r#"
        record(sscan, "R") {
          field(MPTS, "10") field(NPTS, "1") field(BSPV, "b") field(PASM, "PRIOR POS")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "1")
        }
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(BSPV, "c") field(PASM, "PRIOR POS")
          field(P1PV, "B") field(P1SP, "1") field(P1EP, "1") field(FLNK, "RUNS")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    with_limit(RECORDS, async |ioc| {
        for nv in ["R.P1NV", "R.BSNV", "S.P1NV", "S.BSNV"] {
            ioc.until(nv, |nv| nv == PV_OK).await;
        }
        ioc.answers("AB", 500.0).await;
        for scan in ["R", "S"] {
            ioc.until(&format!("{scan}.P1CV"), |v| v == 500.0).await;
            ioc.put(scan, "EXSC").await;
        }
        drop(ioc.server.written("b").await);
        drop(ioc.server.written("c").await);
        {
            let circuit = ioc.server.monitored("AB").await;
            circuit.segment(["A", "B"].map(|name| circuit.rights(name, 2)));
        }
        for scan in ["R", "S"] {
            ioc.until(&format!("{scan}.P1NV"), |nv| nv != PV_OK).await;
        }
        let held = Instant::now();
        ioc.moves("b").await;
        ioc.moves("c").await;
        for scan in ["R", "S"] {
            ioc.says(scan, "Waiting for P1's position").await;
        }
        ioc.moves("B").await;
        assert!(held.elapsed() > LIMIT - Duration::from_secs(1));
        ioc.until("RUNS", |runs| runs == 1.0).await;
        ioc.says("R", "P1's position is not known").await;
        for (field, relative, absolute) in
            [("ALRT", 1.0, 1.0), ("BUSY", 1.0, 0.0), ("CPT", 0.0, 1.0)]
        {
            let of = |scan: &str| ioc.get(&format!("{scan}.{field}"));
            assert_eq!((of("R"), of("S")), (relative, absolute), "{field}");
        }
    });
}

/// A flying motor does not wait for a refused value.
#[test]
fn a_flying_scan_waits_for_no_value() {
    let records = SCAN
        .replace('3', "4")
        .replace("field(P1PV", r#"field(P1SM, "FLY") field(P1PV"#);
    with_ioc(&records, async |ioc| {
        let logged = Logged::new();
        ioc.connected().await;
        let runs = ioc.starts().await;
        ioc.moves("A").await;
        for point in 1..=4 {
            ioc.moves("T").await;
            ioc.answers("R", 1.0).await;
            if point == 2 {
                assert!(ioc.refuses_till("T").await < Duration::from_secs(1));
                assert_eq!(ioc.get("S.ALRT"), 1.0);
            } else {
                ioc.answers("D", 10.0).await;
            }
        }
        ioc.until("RUNS", |n| n == runs).await;
        assert_eq!(
            (&*ioc.message("S"), ioc.get("S.ALRT")),
            ("SCAN Complete", 1.0)
        );
        assert_eq!(ioc.array("S.D01DA"), [10.0, 0.0, 10.0, 10.0]);
        let lines = logged.take();
        assert_eq!(
            lines.iter().filter(|line| *line == GIVES_NO_VALUE).count(),
            1
        );
    });
}

/// A scan of two rows, each a scan of two points.
const ROWS: &str = r#"
    record(sscan, "S") {
      field(MPTS, "10") field(NPTS, "2") field(FLNK, "RUNS")
      field(P1PV, "A") field(P1SP, "1") field(P1EP, "2") field(D01PV, "D") field(T1PV, "t")
    }
    record(calc, "RUNS") { field(CALC, "VAL+1") }
    record(sscan, "O") {
      field(MPTS, "10") field(NPTS, "2") field(FLNK, "OUTS")
      field(P1PV, "Y") field(P1SP, "1") field(P1EP, "2") field(T1PV, "S.EXSC")
    }
    record(calc, "OUTS") { field(CALC, "VAL+1") }
"#;

/// The row whose scan a lost trigger ended is short; the next one starts when
/// the trigger is back, and an abort of both scans ends them there.
#[test]
fn the_rows_behind_a_scan_that_ended_wait_for_its_link() {
    with_limit(ROWS, async |ioc| {
        for name in ["A", "Y"] {
            ioc.answers(name, 0.0).await;
        }
        for nv in ["S.P1NV", "S.D01NV", "S.T1NV", "O.P1NV", "O.T1NV"] {
            ioc.until(nv, |nv| nv == PV_OK).await;
        }
        let point = async |value: f64| {
            ioc.move_and_trigger("t").await;
            ioc.answers("D", value).await;
        };
        for aborted in [false, true] {
            let (rows, outs) = (ioc.get("RUNS"), ioc.get("OUTS"));
            ioc.put("O", "EXSC").await;
            ioc.moves("Y").await;
            point(1.0).await;
            ioc.moves("A").await;
            drop(ioc.server.written("t").await);
            let stall = ioc.server.stall('t');
            {
                let mut circuit = ioc.server.made('t', 1).await;
                circuit.segment([circuit.disconnect("t")]);
                circuit.written("t", ECA_DISCONN);
            }
            ioc.until("RUNS", |n| n == rows + 1.0).await;
            assert_eq!(ioc.message("S"), "Scan ended at point 2: T1PV lost");
            assert_eq!(ioc.get("S.CPT"), 1.0);
            ioc.moves("Y").await;
            ioc.says("S", "Waiting for PV's to connect").await;
            // absence-window: the outer scan goes on
            sleep(LIMIT + Duration::from_secs(1)).await;
            assert_eq!(ioc.message("S"), "Waiting for PV's to connect");
            assert_eq!((ioc.get("O.CPT"), ioc.get("O.BUSY")), (1.0, 1.0));
            if aborted {
                let abort = async |scan| ioc.write(scan, "EXSC", EpicsValue::Short(0)).await;
                abort("O").await;
                ioc.until("O.XSC", |xsc| xsc == 0.0).await;
                assert_eq!((ioc.get("O.BUSY"), ioc.get("OUTS")), (1.0, outs));
                abort("O").await;
                ioc.until("OUTS", |n| n == outs + 1.0).await;
                assert_eq!((ioc.get("O.BUSY"), ioc.get("O.CPT")), (0.0, 1.0));
                abort("S").await;
                drop(stall);
                ioc.until("S.T1NV", |nv| nv == PV_OK).await;
                // absence-window: a put too many shows nothing else to wait for.
                let put = timeout(Duration::from_millis(300), ioc.server.written("A"));
                assert!(put.await.is_err());
            } else {
                drop(stall);
                point(1.0).await;
                point(2.0).await;
                ioc.until("OUTS", |n| n == outs + 1.0).await;
                assert_eq!(ioc.get("RUNS"), rows + 2.0);
                assert_eq!((ioc.get("O.CPT"), ioc.get("S.CPT")), (2.0, 2.0));
            }
        }
    });
}
