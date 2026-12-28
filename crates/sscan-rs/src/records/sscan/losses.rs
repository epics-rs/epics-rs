//! A link lost in a running scan. The step at hand waits for it, up to
//! [`silence_limit`] and once per outage, and is then taken anew; C goes on
//! without the link and stores 0 (`sscanRecord.c:1184-1192`).

use std::time::Instant;

use super::scan::nudge;
use super::*;
use crate::rec_dyn_link::silence_limit;

/// How often one step is taken anew.
const MAX_RETAKES: u8 = 3;

/// A link the scan used and lost, until the step that needs it has looked.
#[derive(Clone)]
pub(crate) struct Loss {
    pv: usize,
    /// Its disconnect was told. A put of it fails ahead of that.
    told: bool,
    /// It failed a put the scan waited for: what that had started may have
    /// stopped anywhere.
    cut: bool,
    /// Since when the scan waits for it.
    since: Option<Instant>,
}

/// Whether the scan ends when output `pv` does not come back.
fn ends_scan(pv: usize) -> bool {
    !matches!(link_type(pv), LinkType::Readback | LinkType::Detector) && pv != AS_OUT
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Step {
    Start,
    Point,
    Arrays,
    Return,
    AfterScan,
}

fn pv_field(pv: usize) -> String {
    match link_type(pv) {
        LinkType::PositionerIn => format!("P{}PV", pv + 1),
        _ => format!("{}PV", link_name(pv)),
    }
}

impl SscanRecord {
    /// A scan starts: from here on its lost links are waited for.
    pub(crate) fn watch_links(&mut self) {
        self.losses = Some(Vec::new());
        self.retaken = None;
        self.ended = None;
    }

    /// The disconnect of a link of `pv` was told; whether `pv` is in use is
    /// still what it was before that.
    pub(crate) fn link_lost(&mut self, pv: usize) {
        let used = self.in_use(pv);
        let Some(losses) = &mut self.losses else {
            return;
        };
        match losses.iter_mut().find(|l| l.pv == pv) {
            Some(l) => {
                l.told = true;
                if used {
                    l.since = None;
                }
            }
            None if used => losses.push(Loss {
                pv,
                told: true,
                cut: false,
                since: None,
            }),
            None => {}
        }
        if used && self.point_runs_on() && self.point_uses(pv) {
            // The detectors it triggered are still at work.
            if link_type(pv) == LinkType::Trigger && self.faze == faze::READ_DETCTRS {
                self.end_on_the_run(pv, "lost");
                self.clear_waits();
                self.scan_once();
                return;
            }
            self.set_alrt(1);
            let what = if ends_scan(pv) {
                format!("{} goes on", self.step_name())
            } else {
                self.goes_on_without()
            };
            self.log_loss(&[pv], "lost", &what);
        }
    }

    /// Whether the scan ends at the puts it is about to make: a point that
    /// runs on waits for none of their links.
    pub(crate) fn ends_at_its_puts(&mut self) -> bool {
        if !self.point_runs_on() {
            return false;
        }
        let away = (0..self.val_pos)
            .chain(T1_OUT..T1_OUT + self.val_trig)
            .find(|&pv| self.puts_now(pv) && self.is_away(pv));
        if let Some(pv) = away {
            self.end_on_the_run(pv, "away at its put");
            self.scan_once();
        }
        away.is_some()
    }

    fn end_on_the_run(&mut self, pv: usize, why: &str) {
        self.set_alrt(1);
        self.log_loss(&[pv], why, &self.ends_there());
        self.end_without(pv);
    }

    /// A put the scan waited for on link `li` failed with its connection.
    /// `false` when the scan looks after no link any more.
    pub(crate) fn put_cut(&mut self, li: usize) -> bool {
        let pv = li % NUM_PVS;
        let runs_on = self.point_runs_on();
        let Some(losses) = &mut self.losses else {
            return false;
        };
        if runs_on {
            self.end_on_the_run(pv, "lost");
            return true;
        }
        match losses.iter_mut().find(|l| l.pv == pv) {
            Some(l) => l.cut = true,
            None => losses.push(Loss {
                pv,
                told: false,
                cut: true,
                since: None,
            }),
        }
        true
    }

    pub(crate) fn is_lost(&self, pv: usize) -> bool {
        self.losses.iter().flatten().any(|l| l.pv == pv)
    }

    fn is_back(&self, l: &Loss) -> bool {
        l.told && self.in_use(l.pv)
    }

    fn step(&self) -> Option<Step> {
        match self.dstate {
            dstate::TRIG_ARRAY_READ..=dstate::ARRAY_GET_CALLBACK_WAIT => Some(Step::Arrays),
            dstate::SAVE_DATA_WAIT => None,
            _ => self.stage(),
        }
    }

    /// The step `FAZE` alone tells.
    fn stage(&self) -> Option<Step> {
        match self.faze {
            faze::INIT_SCAN | faze::BEFORE_SCAN | faze::BEFORE_SCAN_WAIT => Some(Step::Start),
            faze::MOVE_MOTORS
            | faze::CHECK_MOTORS
            | faze::TRIG_DETCTRS
            | faze::READ_DETCTRS
            | faze::RECORD_SCALAR_DATA => Some(Step::Point),
            faze::RETRACE_MOVE | faze::RETRACE_WAIT => Some(Step::Return),
            faze::AFTER_SCAN_DO | faze::AFTER_SCAN_WAIT => Some(Step::AfterScan),
            _ => None,
        }
    }

    /// Whether the scan is at its points, or on the way back from them.
    pub(crate) fn takes_points(&self) -> bool {
        matches!(self.stage(), Some(Step::Point | Step::Return))
    }

    fn step_name(&self) -> String {
        match self.step() {
            Some(Step::Point) => format!("point {} of {}", self.cpt + 1, self.npts),
            Some(Step::Arrays) => "the array read".into(),
            Some(Step::Return) => "the retrace".into(),
            Some(Step::AfterScan) => "the after-scan put".into(),
            _ => "the start".into(),
        }
    }

    /// Whether the scan is in a point that cannot be taken anew: its motor
    /// flies, or it is the whole scan.
    fn point_runs_on(&self) -> bool {
        self.step() == Some(Step::Point) && (self.have_fly || self.acqt == ACQT_1D_ARRAY)
    }

    /// Whether `doPuts` puts `pv`, of a point's outputs, in the stage at
    /// hand. A flying motor goes to its start first, then off with the
    /// triggers.
    fn puts_now(&self, pv: usize) -> bool {
        let moves = self.faze == faze::MOVE_MOTORS;
        match link_type(pv) {
            LinkType::PositionerIn if self.fly_mode(pv) => self.cpt == 0,
            LinkType::PositionerIn => moves,
            _ => !moves,
        }
    }

    /// Whether the link that puts `pv` is gone, told or not.
    fn is_away(&self, pv: usize) -> bool {
        let li = if pv < NUM_POS { P1_OUT + pv } else { pv };
        if self.in_use(pv) {
            self.links[li].connection_status() != 0
        } else {
            self.is_lost(pv) && self.nv[pv] != NO_PV
        }
    }

    /// Whether a point takes something from `pv`. An array is read at the
    /// scan's end, over what the points stored.
    fn point_uses(&self, pv: usize) -> bool {
        match link_type(pv) {
            LinkType::PositionerIn => pv < self.val_pos,
            LinkType::Readback => self.lpvt[pv].nelem <= 1,
            LinkType::Detector => self.acq[pv - D1_IN] && self.lpvt[pv].nelem <= 1,
            LinkType::Trigger => true,
            _ => false,
        }
    }

    fn needs(&self, l: &Loss) -> bool {
        let array = self.lpvt[l.pv].nelem > 1;
        match (self.step(), link_type(l.pv)) {
            (None, _) => false,
            (Some(Step::Start), _) => {
                l.pv != AS_OUT && (l.pv != BS_OUT || l.cut || self.faze != faze::BEFORE_SCAN_WAIT)
            }
            (Some(Step::Point), _) => !self.point_runs_on() && self.point_uses(l.pv),
            (Some(Step::Arrays), LinkType::Readback) => array,
            (Some(Step::Arrays), LinkType::Detector) => array && self.acq[l.pv - D1_IN],
            (Some(Step::Arrays), LinkType::ReadArrayTrig) => {
                l.cut || self.dstate == dstate::TRIG_ARRAY_READ
            }
            (Some(Step::Return), LinkType::PositionerIn) => {
                l.pv < self.val_pos && (l.cut || self.faze == faze::RETRACE_MOVE)
            }
            (Some(Step::AfterScan), _) => {
                l.pv == AS_OUT && (l.cut || self.faze == faze::AFTER_SCAN_DO)
            }
            _ => false,
        }
    }

    /// Whether the step at hand has lost a link since the scan last looked.
    pub(crate) fn misses_link(&self) -> bool {
        self.losses.iter().flatten().any(|l| self.needs(l))
    }

    /// The one gate past a lost link: `true` while the step at hand waits
    /// for it, or when that has ended the scan. Once all are back, the scan
    /// stands where that step starts.
    pub(crate) fn held_by_links(&mut self) -> bool {
        if !self.misses_link() || self.any_callbacks() {
            return false;
        }
        if self.paus != 0 {
            self.set_smsg("Scan is paused ...");
            return true;
        }
        if self.awaits_links() {
            return true;
        }
        let fired = self.step() == Some(Step::Point)
            && self.val_trig != 0
            && self.faze > faze::TRIG_DETCTRS;
        // The `WAIT` of a client at work would be counted for the next
        // trigger. One that was cut off may have reached no client.
        let mut losses = self.losses.iter().flatten();
        if fired
            && !losses.any(|l| l.cut && link_type(l.pv) == LinkType::Trigger)
            && self.awaits_client()
        {
            return true;
        }
        let back = self.take_losses(|_, _| true);
        let cut = back.iter().any(|l| l.cut);
        let pvs: Vec<usize> = back.iter().map(|l| l.pv).collect();
        let step = self.step_name();
        let Some((faze, dstate)) = self.step_start(cut) else {
            if back.iter().any(|l| l.since.is_some()) {
                self.log_loss(&pvs, "back", &format!("{step} goes on"));
                self.say_scanning();
            }
            return false;
        };
        let at = (self.step(), self.cpt);
        let times = self.retaken.filter(|r| r.0 == at).map_or(0, |r| r.1);
        if times == MAX_RETAKES {
            for &pv in pvs.iter().filter(|pv| INPUTS.contains(pv)) {
                self.lpvt[pv].given_up = true;
            }
            return self.give_up(&pvs, &format!("lost after {MAX_RETAKES} fresh starts"));
        }
        self.retaken = Some((at, times + 1));
        let anew = if fired {
            "is taken anew, its detectors triggered once more"
        } else {
            "is taken anew"
        };
        self.log_loss(&pvs, "back", &format!("{step} {anew}"));
        if self.dstate != dstate {
            self.set_dstate(dstate);
        }
        if self.faze != faze {
            self.set_faze(faze);
        }
        if dstate == dstate::UNPACKED {
            self.settling = None;
            self.puts_due = true;
            // Some positioners act only on a change. The return move sees to
            // it itself.
            if at.0 == Some(Step::Point) {
                for &pv in pvs.iter().filter(|pv| **pv < NUM_POS) {
                    let old = self.pos[pv].dv;
                    nudge(&mut self.pos[pv].dv, old);
                }
            }
            // The trigger sets it from `AWCT` again.
            if self.awct != 0 && self.wcnt != 0 {
                self.wcnt = 0;
                self.post(WCNT);
            }
        }
        self.say_scanning();
        false
    }

    /// Where the step at hand starts, as `FAZE` and `DSTATE`; `None` when
    /// it has done nothing yet.
    fn step_start(&self, cut: bool) -> Option<(u16, u16)> {
        let (faze, dstate) = (self.faze, self.dstate);
        match self.step()? {
            Step::Point => (faze != faze::MOVE_MOTORS).then_some((faze::MOVE_MOTORS, dstate)),
            Step::Arrays => (cut || dstate != dstate::TRIG_ARRAY_READ)
                .then_some((faze, dstate::TRIG_ARRAY_READ)),
            _ if !cut => None,
            Step::Start => Some((faze::BEFORE_SCAN, dstate)),
            Step::Return => Some((faze::RETRACE_MOVE, dstate)),
            Step::AfterScan => Some((faze::AFTER_SCAN_DO, dstate)),
        }
    }

    /// The losses the step at hand needs and `which` picks, no longer
    /// waited for.
    fn take_losses(&mut self, which: impl Fn(&Self, &Loss) -> bool) -> Vec<Loss> {
        let all = self.losses.take().unwrap_or_default();
        let (taken, kept) = all
            .into_iter()
            .partition(|l| self.needs(l) && which(self, l));
        self.losses = Some(kept);
        taken
    }

    /// Whether the scan waits for a lost link; a wait that a pause broke off
    /// starts from its beginning.
    pub(crate) fn awaits_links(&mut self) -> bool {
        let begins = self.timer != Some(Timer::Link);
        let now = Instant::now();
        let mut losses = self.losses.take().unwrap_or_default();
        let (mut first, mut left) = (NUM_PVS, silence_limit());
        for l in &mut losses {
            if !self.needs(l) || self.is_back(l) {
                continue;
            }
            if begins {
                l.since = None;
            }
            let waited = now - *l.since.get_or_insert(now);
            first = first.min(l.pv);
            left = left.min(silence_limit().saturating_sub(waited));
        }
        self.losses = Some(losses);
        if first == NUM_PVS {
            return false;
        }
        self.set_smsg(&format!("Waiting for {} to connect", pv_field(first)));
        self.request_delay(Timer::Link, left.as_secs_f32());
        true
    }

    /// The timer of the wait for a lost link ran out.
    pub(crate) fn link_wait_over(&mut self) {
        let limit = silence_limit();
        let over = self.take_losses(|s, l| {
            !s.is_back(l) && l.since.is_some_and(|since| since.elapsed() >= limit)
        });
        let over: Vec<usize> = over.iter().map(|l| l.pv).collect();
        let why = format!("not back after {} s", limit.as_secs());
        if (!over.is_empty() && self.give_up(&over, &why)) || self.awaits_links() {
            return;
        }
        self.cancel_delay();
        self.scan_once();
    }

    /// The step at hand goes on without `lost`, or the scan ends: `true`.
    fn give_up(&mut self, lost: &[usize], why: &str) -> bool {
        self.set_alrt(1);
        let ends = lost.iter().copied().find(|&pv| ends_scan(pv));
        let what = match (ends, self.step()) {
            // Every point is taken by then.
            (_, Some(Step::Arrays)) => self.goes_on_without(),
            (Some(_), _) => self.ends_there(),
            (None, Some(Step::AfterScan)) => format!("{} is left out", self.step_name()),
            _ => self.goes_on_without(),
        };
        self.log_loss(lost, why, &what);
        if let Some(pv) = ends {
            self.end_without(pv);
            self.cancel_delay();
        } else {
            self.say_scanning();
        }
        self.put_is_over();
        if ends.is_some() {
            self.scan_once();
        }
        ends.is_some()
    }

    /// The scan ends as at any put that fails, but `SMSG` keeps the reason.
    fn end_without(&mut self, pv: usize) {
        let pv = pv_field(pv);
        let ended = match self.step() {
            Some(Step::Point) => format!("Scan ended at point {}: {pv} lost", self.cpt + 1),
            Some(Step::Arrays) => format!("Array trigger {pv} lost"),
            _ => format!("Scan ended at {}: {pv} lost", self.step_name()),
        };
        self.put_failed(&ended);
        self.ended.get_or_insert(ended);
    }

    /// Whether the scan goes on without the value of input `li`, whose get
    /// was refused, and is refused `since` then: as after a loss, but the
    /// point stands, and only a flying motor does not.
    pub(crate) fn goes_without(&mut self, li: usize, since: Instant) -> bool {
        let limit = silence_limit();
        let flies = self.have_fly && self.step() == Some(Step::Point);
        if !self.lpvt[li].given_up && !flies && since.elapsed() < limit {
            return false;
        }
        if !std::mem::replace(&mut self.lpvt[li].given_up, true) || self.alrt == 0 {
            self.log_loss(&[li], "gives no value", &self.goes_on_without());
        }
        self.set_alrt(1);
        true
    }

    /// The refused gets are waited for from now on: a pause is over.
    pub(crate) fn refusals_begin(&mut self) {
        for li in INPUTS {
            if let UserGet::Refused { since, .. } = &mut self.lpvt[li].get {
                *since = Instant::now();
            }
        }
    }

    /// Whether the scan has what input `li` reads.
    pub(crate) fn gives_value(&self, li: usize) -> bool {
        self.in_use(li) && !self.lpvt[li].given_up
    }

    /// The after-scan put is over without its link: said here when the scan
    /// was not waiting for it.
    pub(crate) fn after_scan_left_out(&self) {
        if self.losses.is_none() && self.nv[AS_OUT] != NO_PV {
            self.log_loss(&[AS_OUT], "lost", "the after-scan put is left out");
        }
    }

    fn log_loss(&self, pvs: &[usize], why: &str, what: &str) {
        let names: Vec<String> = pvs.iter().map(|&pv| pv_field(pv)).collect();
        self.errlog(&format!(
            "{}: {} {why}: {what}",
            self.name,
            names.join(", ")
        ));
    }

    fn goes_on_without(&self) -> String {
        format!("{} goes on without it", self.step_name())
    }

    fn ends_there(&self) -> String {
        format!("the scan ends at {}", self.step_name())
    }

    fn say_scanning(&mut self) {
        self.set_smsg(if self.faze == faze::BEFORE_SCAN {
            "Before Scan FLNK ..."
        } else {
            "Scanning ..."
        });
    }
}
