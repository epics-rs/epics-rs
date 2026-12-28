//! `process()` and the scan state machine: `initScan`, `contScan`,
//! `endScan`, `readArrays`, `packData`, `afterScan`, `doPuts` and
//! `checkMonitors` (`sscanRecord.c:932-1257`, `:2153-2276`, `:3188-4535`).

use std::time::Instant;

use epics_base_rs::server::record::EventMask;
use epics_base_rs::types::WallTime;

use super::*;
use crate::rec_dyn_link::NOTIFY_IN_PROGRESS;

/// `p_dv *= (1 + DBL_EPSILON)` when a move would not change the drive
/// value: some positioners only move on a change.
fn nudge(dv: &mut f64, old: f64) {
    if *dv == old {
        *dv *= 1.0 + f64::EPSILON;
    }
}

/// The step between two of a positioner's places, to divide by: never under
/// 1e-6. The last bits that [`nudge`] adds to a standing drive, and that an
/// encoder makes of them, are no direction.
fn stride(driven: &[f64], places: &[f64], from: usize, to: usize) -> f64 {
    let d = places[to] - places[from];
    if d.abs() >= 1.0e-6 || d.is_nan() {
        return d;
    }
    let size = [driven[from], driven[to], places[from], places[to]]
        .into_iter()
        .fold(0.0, |size: f64, at| size.max(at.abs()));
    if d < -4.0 * f64::EPSILON * size {
        -1.0e-6
    } else {
        1.0e-6
    }
}

fn secs_since(t: Option<Instant>, now: Instant) -> f64 {
    t.map_or(f64::INFINITY, |t| now.duration_since(t).as_secs_f64())
}

/// Where a positioner was at each point of a scan. A readback need not have the
/// drive's zero, sign or scale, so a point it did not see lies on the line of
/// the two it saw that were driven next to it. Outside all it saw the line is
/// that of the two driven farthest apart, which noise tilts the least, and goes
/// on for no more than their distance: from there the place goes as the drive.
fn places(driven: &[f64], seen: &[Option<f64>]) -> Vec<f64> {
    let read = driven.iter().zip(seen);
    let mut read: Vec<(f64, f64)> = read
        .filter_map(|(at, seen)| Some((*at, (*seen)?)))
        .filter(|(at, seen)| at.is_finite() && seen.is_finite())
        .collect();
    read.sort_by(|(a, _), (b, _)| a.total_cmp(b));
    let (Some(&low), Some(&high)) = (read.first(), read.last()) else {
        return driven.to_vec();
    };
    let unseen = |at: f64| {
        let next = read.partition_point(|(a, _)| *a < at);
        if let (Some(prev), Some((b, to))) = (next.checked_sub(1), read.get(next)) {
            let (a, from) = read[prev];
            return from + (to - from) * ((at - a) / (b - a));
        }
        let (near, saw) = if next == 0 { low } else { high };
        let way = at - near;
        let span = high.0 - low.0;
        if span == 0.0 {
            return saw + way;
        }
        let known = way.abs().min(span).copysign(way) / span;
        saw + way + (high.1 - low.1 - span) * known
    };
    driven
        .iter()
        .zip(seen)
        .map(|(at, seen)| seen.unwrap_or_else(|| unseen(*at)))
        .collect()
}

impl SscanRecord {
    pub(crate) fn any_callbacks(&self) -> bool {
        self.num_pos_cb != 0
            || self.num_trig_cb != 0
            || self.num_aread_cb != 0
            || self.gets_waiting() != 0
    }

    /// The gets the scan waits for (C `numGetCallbacks`).
    pub(crate) fn gets_waiting(&self) -> usize {
        self.lpvt[INPUTS]
            .iter()
            .filter(|l| l.get.is_waited_for())
            .count()
    }

    /// `PAUS` holds a running scan. One that was aborted, or that waits for
    /// its last arrays, goes on to its end.
    pub(crate) fn held(&self) -> bool {
        self.paus != 0 && self.xsc != 0 && self.dstate != dstate::ARRAY_GET_CALLBACK_WAIT
    }

    /// A running scan goes on from `RDLY`, `PDLY` and `DDLY` only when the
    /// timer ends them: C's goes on with any pass, and reads the point early.
    fn timed(&self) -> bool {
        self.timer.is_some() && self.busy != 0 && self.xsc != 0
    }

    fn zero_callbacks(&mut self) {
        self.num_pos_cb = 0;
        self.num_trig_cb = 0;
        self.num_aread_cb = 0;
        for li in INPUTS {
            let get = match self.lpvt[li].get {
                UserGet::None | UserGet::Refused { asked: false, .. } | UserGet::Answered(_) => {
                    UserGet::None
                }
                UserGet::Out(_)
                | UserGet::Again(_)
                | UserGet::Refused { asked: true, .. }
                | UserGet::Abandoned => UserGet::Abandoned,
            };
            self.set_get(li, get);
        }
    }

    pub(crate) fn clear_waits(&mut self) {
        self.puts_due = false;
        self.settling = None;
        self.cancel_delay();
        if self.wait != 0 {
            self.wait = 0;
            self.post(WAIT);
        }
        if self.wcnt != 0 {
            self.wcnt = 0;
            self.post(WCNT);
        }
        if self.wtng != 0 {
            self.wtng = 0;
            self.post(WTNG);
        }
    }

    fn cb_counts(&self) -> String {
        format!(
            "{}_{}_{}_{:02}",
            self.num_pos_cb,
            self.num_trig_cb,
            self.num_aread_cb,
            self.gets_waiting()
        )
    }

    /// `recDynLinkGet(.., &v, &nRequest=1, ..)`: `None` leaves C's target
    /// untouched.
    pub(crate) fn link_get1(&mut self, li: usize) -> Option<f64> {
        self.links[li].get(1).and_then(|v| v.first().copied())
    }

    /// Read-back or detector `li`'s value: `dbGet(.., ty, ..)` for a local
    /// PV, else `recDynLinkGet`. `None` leaves C's target untouched.
    fn input_get1(&mut self, own: OwnFrame<'_>, li: usize, ty: DbFieldType) -> Option<f64> {
        if self.lpvt[li].local.is_some() {
            let value = self.db_get_value(own, li, ty, 1)?;
            return value.first_element().unwrap_or(value).to_f64();
        }
        self.link_get1(li)
    }

    /// [`Self::input_get1`] of up to `n` elements, a remote PV's from the
    /// answer to the scan's get of its array. The caller zero-fills past what
    /// a get read, all of it after a failed one. C ignores the status and
    /// leaves the rest of its buffer as it was, which a non-add read keeps
    /// from two scans before and an add read sums from the previous detector
    /// (CBUG-AB5, sscanRecord.c:3777-3806).
    fn input_get(&mut self, own: OwnFrame<'_>, li: usize, ty: DbFieldType, n: usize) -> Vec<f64> {
        if self.lpvt[li].local.is_none() {
            return match self.lpvt[li].get {
                UserGet::Answered(asked) => self.links[li].get(asked.min(n)),
                _ => None,
            }
            .map(<[f64]>::to_vec)
            .unwrap_or_default();
        }
        match self.db_get_value(own, li, ty, n) {
            Some(EpicsValue::DoubleArray(v)) => v.iter().copied().collect(),
            Some(EpicsValue::FloatArray(v)) => v.iter().map(|x| f64::from(*x)).collect(),
            Some(v) => v.to_f64().into_iter().collect(),
            None => Vec::new(),
        }
    }

    /// The fly-or-array test C repeats: `p_sm == FLY || acqt == 1D_ARRAY`.
    pub(crate) fn fly_mode(&self, i: usize) -> bool {
        self.pos[i].sm == SM_FLY || self.acqt == ACQT_1D_ARRAY
    }

    /// C `process()`. `true` when it reaches the `recGblFwdLink` /
    /// `recGblResetAlarms` tail; `false` for each early `return`.
    pub(crate) fn process_pass(&mut self, own: OwnFrame<'_>) -> bool {
        self.clamp_npts();

        if self.kill != 0 {
            self.clear_waits();
            if self.num_pos_cb != 0 {
                self.set_smsg("NOTE: positioner still active");
            } else if self.num_trig_cb != 0 {
                self.set_smsg("NOTE: detector still active");
            } else if self.num_aread_cb != 0 {
                self.set_smsg("NOTE: array-read still active");
            } else if self.gets_waiting() != 0 {
                self.set_smsg("NOTE: outstanding getCallback(s)");
            }
            self.set_alrt(0);
            if self.dstate <= dstate::PACKED {
                if self.await_ != 0 && !self.user_set_await {
                    self.await_ = 0;
                    self.post(AWAIT);
                }
                if self.dstate == dstate::SAVE_DATA_WAIT && self.kill > 2 {
                    self.set_dstate(dstate::PACKED);
                    self.await_ = 0;
                    self.post(AWAIT);
                    self.set_smsg("Abandoning unsaved scan data");
                    self.errlog(&format!(
                        "{}:process(): Abandoning unsaved scan data",
                        self.name
                    ));
                }
                self.pack_data(own);
                self.check_monitors();
            }
            self.zero_callbacks();
            if self.dstate == dstate::SAVE_DATA_WAIT {
                return false;
            }
            self.busy = 0;
            self.post(BUSY);
            self.set_faze(faze::IDLE);
            self.fire_fwd = true;
            self.losses = None;
            self.pxsc = self.xsc as u8;
            self.kill = 0;
            return true;
        }

        if self.held() {
            self.set_smsg("Scan is paused ...");
            return false;
        }
        if self.xsc != 0 && self.wtng != 0 {
            self.set_smsg("waiting for client ...");
            return false;
        }
        if self.timed() {
            return false;
        }

        if self.scan_by_search {
            self.scan_by_search = false;
            if self.faze != faze::SCAN_PENDING {
                self.errlog(&format!(
                    "{}:process: Ignoring redundant scanBySearchCallback",
                    self.name
                ));
                return false;
            }
        }

        if self.faze == faze::SCAN_PENDING {
            if self.xsc == 0 || !self.links_up() || self.awaits_position() {
                return false;
            }
            self.set_alrt(0);
            self.watch_links();
        }

        if self.busy != 0 && self.xsc != 0 && self.any_callbacks() {
            if self.paus != 0 {
                self.set_smsg("Scan is paused");
            } else {
                self.set_smsg(&format!(
                    "Already busy! PTAG_CBs={}; CB=0x{:x}",
                    self.cb_counts(),
                    self.called_by
                ));
            }
            return false;
        }

        if self.pxsc == 0 && self.xsc == 1 {
            // Brand new scan.
            if self.busy != 0 {
                // C writes this message and does not post it.
                self.smsg = msg(&format!(
                    "Still busy! PTAG_CBs={}; CB=0x{:x}",
                    self.cb_counts(),
                    self.called_by
                ));
                return false;
            }
            // `recGblGetTimeStamp`: TIME marks the scan's start.
            self.stamp = true;
            self.set_dstate(dstate::UNPACKED);
            self.data = 0;
            self.post_log(DATA);
            self.clear_waits();
            self.zero_callbacks();
            for q in &mut self.pos {
                q.start = None;
            }
            self.cpt = 0;
            self.scan_err = 0;
            self.set_faze(faze::INIT_SCAN);
            self.busy = 1;
            self.post(BUSY);
            if !self.held_by_links() {
                self.init_scan();
            }
        } else if self.pxsc == 1 && self.xsc == 0 {
            // Operator abort.
            self.drop_refused();
            if self.any_callbacks() {
                if self.dstate < dstate::PACKED {
                    self.pack_data(own);
                    self.check_monitors();
                }
                self.set_smsg("Abort: waiting for callback(s)");
                return false;
            }
            if self.smsg.as_bytes().is_empty() {
                self.set_smsg("Scan aborted by operator");
            }
            self.clear_waits();
            if self.ended.is_none() {
                self.errlog(&format!("{}:process: Scan aborted by operator", self.name));
            }
            self.end_scan(own);
        } else if self.busy != 0 && self.held_by_links() {
            // Not the tail: an abort is seen by `pxsc`.
            self.check_monitors();
            return false;
        } else if self.xsc == 1 && matches!(self.faze, faze::INIT_SCAN | faze::BEFORE_SCAN_WAIT) {
            self.init_scan();
        } else if self.xsc == 1 {
            if self.bad_output {
                self.set_alrt(1);
                self.set_smsg("Lost connection to Control PV");
                self.exsc = 0;
                self.post(EXSC);
                self.xsc = 0;
                self.post(XSC);
                self.errlog(&format!(
                    "{}:process: Lost connection to Control PV",
                    self.name
                ));
                self.end_scan(own);
            } else if self.dstate != dstate::UNPACKED {
                self.end_scan(own);
            } else {
                self.cont_scan(own);
            }
        } else if self.busy != 0
            // A scan its limits refused stays UNPACKED and busy until killed.
            && (dstate::TRIG_ARRAY_READ..dstate::PACKED).contains(&self.dstate)
        {
            self.end_scan(own);
            if self.dstate < dstate::PACKED {
                self.set_smsg("waiting for packData");
                return false;
            }
        } else if self.busy != 0 {
            match self.faze {
                faze::RETRACE_MOVE => self.request_do_puts(),
                faze::RETRACE_WAIT => return false,
                faze::AFTER_SCAN_DO => self.after_scan(),
                faze::AFTER_SCAN_WAIT | faze::SCAN_DONE => self.set_faze(faze::SCAN_DONE),
                _ => self.errlog(&format!(
                    "{}:process: How did I get here? (faze='{}', dstate='{}', calledBy = {})",
                    self.name,
                    faze_name(self.faze),
                    dstate_name(self.dstate),
                    called_by_name(self.called_by)
                )),
            }
        }
        self.check_monitors();

        if self.busy != 0 && self.faze == faze::SCAN_DONE && self.dstate == dstate::POSTED {
            self.busy = 0;
            self.post(BUSY);
            self.set_faze(faze::IDLE);
            let ended = self.ended.take();
            self.set_smsg(ended.as_deref().unwrap_or("SCAN Complete"));
            self.losses = None;
            self.fire_fwd = true;
        }
        self.pxsc = self.xsc as u8;
        true
    }

    /// C `initScan`.
    pub(crate) fn init_scan(&mut self) {
        if self.awaits_position() {
            return;
        }
        let ok = Self::in_use;
        self.val_pos = (0..NUM_POS)
            .rev()
            .find(|&i| ok(self, i))
            .map_or(0, |i| i + 1);
        self.val_rdbk = (0..NUM_POS)
            .rev()
            .find(|&i| ok(self, R1_IN + i))
            .map_or(0, |i| i + 1);
        self.val_det = 0;
        for i in 0..NUM_DET {
            self.acq[i] = ok(self, D1_IN + i);
            if self.acq[i] {
                self.val_det = i + 1;
            }
        }
        self.val_trig = (0..NUM_TRGS)
            .rev()
            .find(|&i| ok(self, T1_OUT + i))
            .map_or(0, |i| i + 1);
        self.val_atrig = usize::from(ok(self, A1_OUT));

        if !self.check_scan_limits() {
            self.losses = None;
            self.xsc = 0;
            self.post(XSC);
            self.exsc = 0;
            self.post(EXSC);
            self.post(SMSG);
            self.post(ALRT);
            return;
        }

        if self.acqt == ACQT_1D_ARRAY {
            // Now: a client can put the next scan's while the arrays come in.
            for (i, q) in self.pos.iter().enumerate() {
                for (j, driven) in self.driven[i].iter_mut().enumerate() {
                    let at = match q.sm {
                        SM_TABLE => self.pa[i][j],
                        _ => q.sp + j as f64 * q.si,
                    };
                    *driven = q.driven_to(at).unwrap_or(at);
                }
            }
        }

        self.have_fly = false;
        self.flying = false;
        for i in 0..self.val_pos {
            if !self.in_use(i) {
                continue;
            }
            let q = &mut self.pos[i];
            let first = if q.sm == SM_TABLE {
                self.pa[i][0]
            } else {
                q.sp
            };
            q.at = q.driven_to(first).unwrap_or(q.dv);
            q.dv = q.at;
            if let Some(start) = q.start {
                nudge(&mut q.dv, start);
            }
            self.post(pf(i, p::DV));
            if self.fly_mode(i) {
                self.have_fly = true;
            }
        }

        if self.in_use(BS_OUT) && self.faze == faze::INIT_SCAN {
            self.set_faze(faze::BEFORE_SCAN);
            self.set_smsg("Before Scan FLNK ...");
        } else {
            self.set_faze(faze::MOVE_MOTORS);
            self.set_smsg("Scanning ...");
        }
        self.request_do_puts();
    }

    /// C `contScan`.
    fn cont_scan(&mut self, own: OwnFrame<'_>) {
        // A pause may have held them.
        if self.puts_due {
            self.request_do_puts();
            return;
        }
        if let Some(after) = self.settling {
            self.settle(after, self.called_by);
            return;
        }
        let mut stage = self.faze;
        if stage == faze::CHECK_MOTORS {
            let checked =
                |s: &Self, i: usize| s.pos[i].r_dl != 0.0 && s.in_use(R1_IN + i) && s.in_use(i);
            let unread =
                |s: &Self, i: usize| s.is_remote_input(R1_IN + i) && !s.is_current(R1_IN + i);
            let mut asked = false;
            for i in 0..NUM_POS {
                if checked(self, i) && unread(self, i) && !self.lpvt[R1_IN + i].given_up {
                    self.ask(R1_IN + i, 1);
                    asked = true;
                }
            }
            if asked && self.gets_waiting() != 0 {
                return;
            }
            for i in 0..NUM_POS {
                if !checked(self, i) || unread(self, i) {
                    continue;
                }
                if let Some(v) = self.input_get1(own, R1_IN + i, DbFieldType::Double) {
                    self.pos[i].r_cv = v;
                }
                let q = &self.pos[i];
                let err = (q.dv - q.r_cv).abs();
                let reason = if q.r_dl > 0.0 && err > q.r_dl {
                    "delta"
                } else if q.r_dl < 0.0
                    && q.sm != SM_TABLE
                    && err > (q.si * nint(q.r_dl) as f64).abs()
                {
                    "stepsize"
                } else {
                    continue;
                };
                self.set_smsg(&format!("SCAN Aborted: P{} Error > {reason}", i + 1));
                self.scan_err = 1;
                self.errlog(&format!(
                    "{}: P{} Error > {reason}.  Ending scan.",
                    self.name,
                    i + 1
                ));
                self.end_scan(own);
                return;
            }

            if self.have_fly && !self.flying {
                for i in 0..self.val_pos {
                    if self.in_use(i) && self.fly_mode(i) {
                        let npts = self.npts.max(1) as usize;
                        let q = &mut self.pos[i];
                        let old = q.dv;
                        let end = if q.sm == SM_TABLE {
                            self.pa[i][npts - 1]
                        } else {
                            q.ep
                        };
                        q.dv = q.driven_to(end).unwrap_or(old);
                        nudge(&mut q.dv, old);
                    }
                }
            }

            if self.val_trig != 0 || (self.have_fly && self.cpt == 0) {
                self.set_faze(faze::TRIG_DETCTRS);
                self.request_do_puts();
                return;
            }
            self.set_faze(faze::READ_DETCTRS);
            stage = faze::READ_DETCTRS;
        }
        if stage == faze::READ_DETCTRS {
            for li in INPUTS {
                if self.is_remote_input(li) {
                    self.ask(li, 1);
                }
            }
            self.set_faze(faze::RECORD_SCALAR_DATA);
            if self.gets_waiting() != 0 {
                return;
            }
            stage = faze::RECORD_SCALAR_DATA;
        }
        if stage == faze::RECORD_SCALAR_DATA {
            self.record_scalar_data(own);
        }
    }

    /// Whether the scan reads `li` by a get-callback. A local PV is read by
    /// `dbGet` when its data are recorded.
    fn is_remote_input(&self, li: usize) -> bool {
        self.in_use(li)
            && self.lpvt[li].local.is_none()
            && li
                .checked_sub(D1_IN)
                .is_none_or(|i| self.acq[i] && self.det_buf[i].is_some())
    }

    /// Get `n` elements of input `li`, once an earlier get is answered: the
    /// link keeps one answer, of the size last asked for.
    fn ask(&mut self, li: usize, n: usize) {
        match self.lpvt[li].get {
            UserGet::None | UserGet::Refused { asked: false, .. } | UserGet::Answered(_) => {
                self.send_get(li, n, UserGet::Out(n));
            }
            UserGet::Out(_)
            | UserGet::Again(_)
            | UserGet::Refused { asked: true, .. }
            | UserGet::Abandoned => {
                self.set_get(li, UserGet::Again(n));
            }
        }
    }

    /// `recDynLinkGetCallback(.., userGetCallback)`. C ignores the status, so
    /// a get that was never queued is waited for and never answered.
    pub(crate) fn send_get(&mut self, li: usize, n: usize, sent: UserGet) {
        let mut count = n;
        let queued = self.links[li].get_callback(&mut count, Cb::UserGet) == 0;
        self.set_get(li, if queued { sent } else { UserGet::None });
    }

    /// `contScan`'s `sscanFAZE_RECORD_SCALAR_DATA` case.
    fn record_scalar_data(&mut self, own: OwnFrame<'_>) {
        let cpt = self.cpt.max(0) as usize;
        let fill = self.fill();
        for i in 0..NUM_POS {
            let mut seen = None;
            if self.gives_value(R1_IN + i) {
                seen = self.input_get1(own, R1_IN + i, DbFieldType::Double);
                if let Some(v) = seen {
                    self.pos[i].r_cv = v;
                }
            } else if self.lpvt[R1_IN + i].ts {
                let elapsed = WallTime::now().since_unix_epoch().as_secs_f64()
                    - self.time.since_unix_epoch().as_secs_f64();
                self.pos[i].r_cv = elapsed;
            } else if self.in_use(i) {
                let q = &self.pos[i];
                self.pos[i].r_cv = if !self.fly_mode(i) || !self.flying {
                    q.dv
                } else if q.sm != SM_TABLE {
                    // C reads `pFill[cpt - 1]`, before the buffer on the
                    // first point (`flying` is already set when it is
                    // recorded); the first point is the start position.
                    match cpt.checked_sub(1) {
                        Some(prev) => self.pos_buf[i][fill][prev] + q.si,
                        None => q.driven_to(q.sp).unwrap_or(q.dv),
                    }
                } else {
                    self.pa[i][cpt]
                };
            } else {
                self.pos[i].r_cv = f64::from(self.cpt);
            }
            if let Some(slot) = self.pos_buf[i][fill].get_mut(cpt) {
                *slot = self.pos[i].r_cv;
            }
            let q = &self.pos[i];
            let driven = match cpt.checked_sub(1) {
                _ if !self.fly_mode(i) || !self.flying => q.dv,
                Some(prev) => self.driven[i][prev] + q.si,
                None => q.driven_to(q.sp).unwrap_or(q.dv),
            };
            if self.acqt != ACQT_1D_ARRAY
                && let Some(slot) = self.driven[i].get_mut(cpt)
            {
                *slot = driven;
                self.seen[i][cpt] = seen;
            }
        }

        let add = self.prev_num_pts > self.cpt
            && (self.acqm == ACQM_ADD || (self.acqm == ACQM_ACC && self.prev_acqm == ACQM_ACC));
        for i in 0..self.val_det {
            if !self.acq[i] || self.det_buf[i].is_none() {
                continue;
            }
            let reading = if self.gives_value(D1_IN + i) {
                self.input_get1(own, D1_IN + i, DbFieldType::Float)
                    .map_or(self.det[i].reading, |v| v as f32)
            } else {
                0.0
            };
            self.det[i].reading = reading;
            let mut cv = reading;
            let valid = self.valid;
            let buf = self.det_buf[i].as_mut().expect("checked above");
            if add {
                cv += buf[valid][cpt];
            }
            if let Some(slot) = buf[fill].get_mut(cpt) {
                *slot = cv;
            }
            self.det[i].cv = cv;
        }

        if self.copyto != 0 && self.atime >= 0.1 {
            self.copy_last_point(self.cpt, i64::from(self.copyto));
        }
        self.udf_clear = true;
        if self.acqt == ACQT_1D_ARRAY {
            self.cpt = self.npts;
        } else {
            self.cpt += 1;
        }

        if self.cpt < self.npts {
            let cpt = self.cpt as usize;
            for i in 0..self.val_pos {
                if !self.in_use(i) || self.pos[i].sm == SM_FLY || self.acqt == ACQT_1D_ARRAY {
                    continue;
                }
                let q = &mut self.pos[i];
                let old = q.dv;
                q.at = if q.sm == SM_LINEAR {
                    q.stepped(q.at, 1.0, self.npts)
                } else {
                    q.driven_to(self.pa[i][cpt]).unwrap_or(q.at)
                };
                q.dv = q.at;
                nudge(&mut q.dv, old);
            }
            self.set_faze(faze::MOVE_MOTORS);
            self.request_do_puts();
        } else {
            self.end_scan(own);
            self.scan_err = 0;
        }
    }

    /// What takes positioner `i` to `place` once more after an outage: the
    /// place itself, as a digit further may be past a limit. A record of an
    /// IOC started anew is at 0, and one that acts only on a change needs a
    /// digit to go there, towards the far end of the scan.
    pub(super) fn put_again(&self, i: usize, place: f64) -> f64 {
        if place != 0.0 {
            return place;
        }
        let last = self.npts.max(1) as usize - 1;
        let ends = [0, last].map(|j| self.planned_position(i, j).unwrap_or(0.0));
        let far = if ends[0].abs() > ends[1].abs() {
            ends[0]
        } else {
            ends[1]
        };
        far * f64::EPSILON
    }

    /// C `endScan`.
    pub(crate) fn end_scan(&mut self, own: OwnFrame<'_>) {
        if self.dstate < dstate::PACKED {
            self.pack_data(own);
        }
        if self.dstate < dstate::PACKED {
            return;
        }
        self.xsc = 0;
        self.last_scan_end = Instant::now();
        if self.pasm != 0 && self.val_pos != 0 {
            self.set_faze(faze::RETRACE_MOVE);
            self.request_do_puts();
        } else {
            self.after_scan();
        }
    }

    /// The wait for the scan's arrays (C `readArrays`, first half): asks for
    /// them once the array-read trigger is done, and is `true` when the last
    /// answer is in. C counts a get when the queueing FAILED (`if (status)
    /// numGetCallbacks++`), so it reads the arrays before their answers.
    fn arrays_in(&mut self) -> bool {
        match self.dstate {
            dstate::UNPACKED if self.val_atrig != 0 => {
                self.set_dstate(dstate::TRIG_ARRAY_READ);
                self.request_do_puts();
                return false;
            }
            dstate::TRIG_ARRAY_READ => {
                self.request_do_puts();
                return false;
            }
            dstate::ARRAY_READ_WAIT if self.num_aread_cb != 0 => return false,
            dstate::ARRAY_GET_CALLBACK_WAIT => {}
            _ => {
                if self.losses.as_ref().is_some_and(|l| !l.is_empty()) {
                    self.dstate = dstate::ARRAY_READ_WAIT;
                    if self.held_by_links() {
                        return false;
                    }
                }
                self.forget_answers();
                let npts = self.npts.max(0) as usize;
                for li in INPUTS {
                    if self.lpvt[li].nelem > 1 && self.is_remote_input(li) {
                        self.ask(li, npts);
                    }
                }
                self.dstate = dstate::ARRAY_GET_CALLBACK_WAIT;
            }
        }
        !self.lpvt[INPUTS]
            .iter()
            .any(|l| l.nelem > 1 && l.get.is_waited_for())
    }

    /// No answer from before the arrays are asked for is an array, be it to a
    /// point's get or to an earlier one of the arrays.
    fn forget_answers(&mut self) {
        for li in INPUTS {
            if matches!(self.lpvt[li].get, UserGet::Answered(_)) {
                self.set_get(li, UserGet::None);
            }
        }
    }

    /// C `readArrays`, second half.
    fn record_arrays(&mut self, own: OwnFrame<'_>) {
        let npts = self.npts.max(0) as usize;
        let fill = self.fill();
        for i in 0..NUM_POS {
            let li = R1_IN + i;
            let (sp, si) = (self.pos[i].sp, self.pos[i].si);
            let mut seen = Vec::new();
            if self.lpvt[li].nelem > 1 {
                if self.gives_value(li) {
                    seen = self.input_get(own, li, DbFieldType::Double, npts);
                    let n = seen.len();
                    let buf = &mut self.pos_buf[i][fill];
                    buf[..n].copy_from_slice(&seen);
                    buf[n..npts].fill(0.0);
                } else {
                    for (j, x) in self.pos_buf[i][fill][..npts].iter_mut().enumerate() {
                        *x = sp + j as f64 * si;
                    }
                }
            } else if self.acqt == ACQT_1D_ARRAY {
                for (j, x) in self.pos_buf[i][fill][..npts].iter_mut().enumerate() {
                    *x = sp + j as f64 * si;
                }
            } else {
                continue;
            }
            for (j, place) in self.seen[i][..npts].iter_mut().enumerate() {
                *place = seen.get(j).copied();
            }
        }

        let add = self.acqm == ACQM_ADD || (self.acqm == ACQM_ACC && self.prev_acqm == ACQM_ACC);
        let valid = self.valid;
        for i in 0..self.val_det {
            let li = D1_IN + i;
            if !self.acq[i] || self.det_buf[i].is_none() || self.lpvt[li].nelem <= 1 {
                continue;
            }
            // C reads into `dataBuffer` when adding to the previous scan.
            let mut read = if add {
                std::mem::take(&mut self.data_buffer)
            } else {
                self.det_buf[i].as_ref().expect("checked")[fill][..npts].to_vec()
            };
            if self.gives_value(li) {
                let v = self.input_get(own, li, DbFieldType::Float, npts);
                for (dst, src) in read.iter_mut().zip(&v) {
                    *dst = *src as f32;
                }
                read[v.len()..npts].fill(0.0);
            } else {
                read[..npts].fill(0.0);
            }
            let buf = self.det_buf[i].as_mut().expect("checked");
            if add {
                for j in 0..npts {
                    buf[fill][j] = read[j] + buf[valid][j];
                }
                self.data_buffer = read;
            } else {
                buf[fill][..npts].copy_from_slice(&read);
            }
        }

        self.udf_clear = true;
        if self.acqt == ACQT_1D_ARRAY {
            self.cpt = self.npts;
        }
    }

    /// C `copyLastPoint`: repeat point `pn` to `copy_to` (-1: MPTS).
    pub(crate) fn copy_last_point(&mut self, pn: i32, copy_to: i64) {
        let mpts = i64::from(self.mpts);
        let copy_to = if copy_to == -1 {
            mpts
        } else {
            copy_to.min(mpts)
        }
        .max(0) as usize;
        let pn = pn.max(0) as usize;
        let fill = self.fill();
        for i in 0..self.val_det {
            if !self.acq[i] {
                continue;
            }
            if let Some(buf) = self.det_buf[i].as_mut() {
                let b = &mut buf[fill];
                if pn < b.len() {
                    let v = b[pn];
                    for x in b.iter_mut().take(copy_to).skip(pn + 1) {
                        *x = v;
                    }
                }
            }
        }
        let mut i = 0;
        while i == 0 || i < self.val_pos {
            let b = &mut self.pos_buf[i][fill];
            if pn < b.len() {
                let v = b[pn];
                for x in b.iter_mut().take(copy_to).skip(pn + 1) {
                    *x = v;
                }
            }
            i += 1;
        }
    }

    /// C `packData`.
    pub(crate) fn pack_data(&mut self, own: OwnFrame<'_>) {
        if self.dstate == dstate::PACKED {
            return;
        }
        if self.dstate < dstate::SAVE_DATA_WAIT {
            if self.kill == 0 && !self.arrays_in() {
                return;
            }
            if self.dstate == dstate::UNPACKED {
                self.forget_answers();
            }
            // A killed scan takes no array whose trigger is not done.
            if self.dstate == dstate::ARRAY_GET_CALLBACK_WAIT
                || (self.dstate == dstate::UNPACKED && self.val_atrig == 0)
            {
                self.record_arrays(own);
            }
            if self.await_ != 0 {
                self.set_dstate(dstate::SAVE_DATA_WAIT);
                return;
            }
        } else if self.await_ != 0 {
            return;
        }

        self.set_dstate(dstate::PACKED);
        self.copy_last_point(self.cpt - 1, -1);

        let mut move_to_ref = false;
        if self.pasm >= pasm::PEAK {
            let pos_ok = (0..NUM_POS).any(|i| self.in_use(i));
            // Only a put of REFD is clamped (special); a loaded REFD outside
            // 1..=NUM_DET indexes `acqDet` out of bounds in C (C defect, not copied).
            let refd = (self.refd.clamp(1, NUM_DET as i16) - 1) as usize;
            move_to_ref = pos_ok && self.cpt > 1 && self.acq[refd];
            if !move_to_ref {
                self.set_smsg(&format!("Can't move to {} ", pasm_name(self.pasm)));
                self.set_alrt(1);
            }
        }
        if move_to_ref {
            self.move_to_ref();
        }

        self.valid = 1 - self.valid;
        self.prev_acqm = self.acqm;
        self.prev_num_pts = self.cpt;
    }

    /// `packData`'s after-scan search for a feature of the reference
    /// detector's data (`sscanRecord.c:3940-4090`).
    fn move_to_ref(&mut self) {
        let cpt = self.cpt.max(0) as usize;
        let fill = self.fill();
        let refd = (self.refd.clamp(1, NUM_DET as i16) - 1) as usize;
        // The caller's `pos_ok && acq[refd]` (C `moveToRef`, sscanRecord.c:3930):
        // a detector is in use only after its connect allocated its buffers.
        let first = (0..NUM_POS)
            .find(|&i| self.in_use(i))
            .expect("move_to_ref runs with a valid positioner");
        let ref_buf = self.det_buf[refd]
            .as_ref()
            .expect("an acquired detector has buffers");
        // C smooths in `nullArray`/`nullArray2` and zeroes them after; the
        // port uses its own scratch so the null array stays zero.
        let mut pf: Vec<f32> = ref_buf[fill][..cpt].to_vec();
        let smooth = knob(&SSCAN_FIT_SMOOTH);
        if smooth != 0 {
            for _ in 0..=smooth {
                let prev = pf.clone();
                for i in 1..cpt.saturating_sub(1) {
                    pf[i] = prev[i - 1] / 4.0 + prev[i] / 2.0 + prev[i + 1] / 4.0;
                }
            }
        }
        let test_fit = knob(&SSCAN_TEST_FIT) != 0;
        if test_fit {
            self.test_fit_write(1, &pf);
        }

        let places: [Vec<f64>; NUM_POS] =
            std::array::from_fn(|i| places(&self.driven[i][..cpt], &self.seen[i][..cpt]));
        let mut found = false;
        let mut ddata = pf;
        match self.pasm {
            pasm::RISING_EDGE | pasm::FALLING_EDGE | pasm::PEAK | pasm::VALLEY => {
                if matches!(self.pasm, pasm::RISING_EDGE | pasm::FALLING_EDGE) {
                    let pbuf = &places[first];
                    let mut deriv = ddata.clone();
                    let mut i = 1;
                    while i + 1 < cpt {
                        let d = stride(&self.driven[first], pbuf, i - 1, i + 1);
                        deriv[i] = (f64::from(ddata[i + 1] - ddata[i - 1]) / d) as f32;
                        i += 1;
                    }
                    deriv[i] = deriv[i - 1];
                    deriv[0] = deriv[1];
                    ddata = deriv;
                    if test_fit {
                        self.test_fit_write(2, &ddata);
                    }
                }
                let mut ave_diff = 0.0f64;
                let (mut high, mut low) = (f64::NEG_INFINITY, f64::INFINITY);
                let (mut hi_ix, mut lo_ix) = (0usize, 0usize);
                for i in 1..cpt {
                    let a = f64::from(ddata[i]);
                    ave_diff += f64::from(ddata[i] - ddata[i - 1]).abs();
                    if a > high {
                        high = a;
                        hi_ix = i;
                    }
                    if a < low {
                        low = a;
                        lo_ix = i;
                    }
                }
                ave_diff /= (cpt as f64 - 1.0).max(1.0);
                let mut mark = None;
                if high - low > 2.0 * ave_diff {
                    mark = Some(if matches!(self.pasm, pasm::PEAK | pasm::RISING_EDGE) {
                        hi_ix
                    } else {
                        lo_ix
                    });
                }
                found = mark.is_some_and(|m| m < cpt);
                for i in 0..self.val_pos {
                    // A positioner without a PV is moved nowhere: its DV
                    // shows its axis.
                    let places = if self.nv[i] == NO_PV {
                        &self.pos_buf[i][fill]
                    } else {
                        &places[i]
                    };
                    let q = &mut self.pos[i];
                    q.dv = match mark {
                        Some(m) if found => places[m],
                        _ => q.start.unwrap_or(q.dv),
                    };
                }
            }
            pasm::COM => {
                // C nests two loops over `i` here, so after the first valid
                // positioner the outer loop has run off its end and `pPos`
                // is advanced past the positioner whose readbacks it used;
                // each valid positioner gets its own centre of mass instead.
                for (j, pbuf) in places.iter().enumerate() {
                    if !self.in_use(j) {
                        continue;
                    }
                    let (mut sum1, mut sum2) = (0.0f64, 0.0f64);
                    for i in 1..cpt {
                        let d = stride(&self.driven[j], pbuf, i - 1, i);
                        let y = f64::from((ddata[i] + ddata[i - 1]) / 2.0);
                        sum1 += ((pbuf[i] + pbuf[i - 1]) / 2.0) * y * d;
                        sum2 += y * d;
                    }
                    let q = &mut self.pos[j];
                    if sum2.abs() > 1.0e-6 {
                        found = true;
                        q.dv = sum1 / sum2;
                    } else {
                        q.dv = q.start.unwrap_or(q.dv);
                    }
                }
            }
            _ => {}
        }

        if found {
            self.set_smsg(&format!("{} found.", pasm_name(self.pasm)));
        } else {
            self.set_smsg(&format!("{} NOT found.", pasm_name(self.pasm)));
            self.set_alrt(1);
        }
    }

    /// `sscan_test_fit`: copy the fit's working data into detector `i`'s
    /// fill buffer and post both of its buffers.
    fn test_fit_write(&mut self, i: usize, data: &[f32]) {
        let fill = self.fill();
        if let Some(buf) = self.det_buf[i].as_mut() {
            let n = data.len().min(buf[fill].len());
            buf[fill][..n].copy_from_slice(&data[..n]);
        }
        self.post(df(i, d::DA));
        self.post(df(i, d::CA));
    }

    /// C `afterScan`.
    pub(crate) fn after_scan(&mut self) {
        if self.in_use(AS_OUT) || self.is_lost(AS_OUT) {
            self.set_faze(faze::AFTER_SCAN_DO);
            self.request_do_puts();
        } else {
            self.after_scan_left_out();
            self.set_faze(faze::SCAN_DONE);
        }
    }

    /// `recDynLinkPutCallback(&caLinkStruct[li], &value, 1, notifyCallback)`.
    fn put_callback(&mut self, li: usize, value: f64) -> i64 {
        self.links[li].put_callback(value, Cb::Notify)
    }

    /// The point's moves or triggers have completed. A pause leaves their
    /// wait due, and the scan comes back here for it; C's goes on at once
    /// (sscanRecord.c:1506-1535).
    pub(crate) fn settle(&mut self, after: After, called_by: u16) {
        self.settling = Some(after);
        if self.held() {
            self.set_smsg("Scan paused by operator");
            return;
        }
        self.called_by = called_by;
        if self.misses_link() {
            self.scan_once();
            return;
        }
        match (self.own_delay(after), after) {
            (Some(secs), _) => self.request_delay(Timer::Settle, secs),
            (None, After::Moves) => {
                self.settling = None;
                self.scan_once();
            }
            (None, After::Triggers) => self.wait_for_client(),
        }
    }

    pub(crate) fn own_delay(&self, after: After) -> Option<f32> {
        match after {
            After::Moves if self.pdly == 0.0 => None,
            After::Moves => Some(self.pdly),
            After::Triggers if self.ddly < 0.001 => None,
            After::Triggers => Some(self.ddly),
        }
    }

    /// The last of a point's waits.
    pub(crate) fn wait_for_client(&mut self) {
        if self.misses_link() {
            self.scan_once();
            return;
        }
        self.settling = None;
        if !self.awaits_client() {
            self.scan_once();
        }
    }

    pub(crate) fn awaits_client(&mut self) -> bool {
        if self.wcnt == 0 {
            return false;
        }
        self.wtng = 1;
        self.post(WTNG);
        self.set_smsg("Waiting for client");
        true
    }

    /// C `doPuts`: the writes of each scan step, run as a callback.
    pub(crate) fn do_puts(&mut self) {
        if !self.puts_due {
            return;
        }
        let arrays = self.dstate == dstate::TRIG_ARRAY_READ;
        if self.paus != 0 && (self.held() || !arrays) {
            self.set_smsg("Scan paused by operator");
            return;
        }
        if self.timed() || self.held_by_links() {
            return;
        }
        self.puts_due = false;
        if arrays {
            self.set_dstate(dstate::ARRAY_READ_WAIT);
            if self.in_use(A1_OUT) {
                self.num_aread_cb += 1;
                let status = self.put_callback(A1_OUT, f64::from(self.cd[A1_OUT - T1_OUT]));
                // C decrements once for any failure and again for
                // NOTIFY_IN_PROGRESS, leaving the count one short.
                if status != 0 {
                    self.num_aread_cb -= 1;
                }
                if status == NOTIFY_IN_PROGRESS {
                    self.set_alrt(NOTIFY_IN_PROGRESS as u8);
                    self.set_smsg("Array-read trigger 1 is busy");
                }
            }
            // C hangs without a trigger (sscanRecord.c:4166-4212).
            if self.num_aread_cb == 0 {
                self.scan_once();
            }
            return;
        }
        // The points are over: what an aborted scan had requested is not put.
        if (dstate::ARRAY_READ_WAIT..dstate::PACKED).contains(&self.dstate) {
            return;
        }

        let mut stage = self.faze;
        if stage == faze::BEFORE_SCAN {
            if self.in_use(BS_OUT) {
                let bscd = f64::from(self.cd[BS_OUT - T1_OUT]);
                if self.bswait == LINKWAIT_YES {
                    self.set_faze(faze::BEFORE_SCAN_WAIT);
                    self.num_pos_cb += 1;
                    let status = self.put_callback(BS_OUT, bscd);
                    if status != 0 {
                        self.num_pos_cb -= 1;
                        if status == NOTIFY_IN_PROGRESS {
                            self.set_alrt(NOTIFY_IN_PROGRESS as u8);
                            self.set_smsg("Before-scan link is busy");
                        }
                    }
                } else {
                    self.links[BS_OUT].put(bscd);
                }
            }
            if self.num_pos_cb != 0 {
                return;
            }
            self.faze = faze::MOVE_MOTORS;
            stage = faze::MOVE_MOTORS;
        }

        if stage == faze::MOVE_MOTORS {
            if self.ends_at_its_puts() {
                return;
            }
            self.num_pos_cb = 1;
            for i in 0..self.val_pos {
                let not_fly = !self.fly_mode(i);
                if self.in_use(i) && (not_fly || self.cpt == 0) {
                    self.num_pos_cb += 1;
                    self.faze = faze::CHECK_MOTORS;
                    let status = self.put_callback(P1_OUT + i, self.pos[i].dv);
                    if status != 0 {
                        self.num_pos_cb -= 1;
                        if status == NOTIFY_IN_PROGRESS {
                            self.set_alrt(NOTIFY_IN_PROGRESS as u8);
                            self.set_smsg(&format!("Positioner {i} is already busy"));
                        }
                    }
                }
            }
            self.num_pos_cb -= 1;
            if self.num_pos_cb > 0 {
                self.post(FAZE);
                return;
            }
            stage = faze::TRIG_DETCTRS;
        }

        match stage {
            faze::TRIG_DETCTRS => self.trig_detectors(),
            faze::RETRACE_MOVE => {
                self.num_pos_cb = 1;
                if self.pasm != 0 {
                    let again = matches!(self.retaken, Some(((Some(Step::Return), _), _)));
                    for i in 0..self.val_pos {
                        if !self.in_use(i) {
                            continue;
                        }
                        let q = &mut self.pos[i];
                        let old = q.dv;
                        let back = match self.pasm {
                            pasm::START => q.driven_to(if q.sm == SM_TABLE {
                                self.pa[i][0]
                            } else {
                                q.sp
                            }),
                            // `packData` has set `p_dv` already.
                            pasm::PEAK
                            | pasm::VALLEY
                            | pasm::RISING_EDGE
                            | pasm::FALLING_EDGE
                            | pasm::COM => Some(old),
                            _ => q.start,
                        };
                        let Some(back) = back else {
                            self.say_start_unknown(i);
                            continue;
                        };
                        q.dv = back;
                        nudge(&mut q.dv, old);
                        if again {
                            self.pos[i].dv = self.put_again(i, back);
                        }
                        self.set_faze(faze::RETRACE_WAIT);
                        self.num_pos_cb += 1;
                        if self.put_callback(P1_OUT + i, self.pos[i].dv) != 0 {
                            self.num_pos_cb -= 1;
                            self.set_alrt(1);
                            self.set_smsg(&format!("Can't retrace positioner {i}"));
                        }
                    }
                }
                self.num_pos_cb -= 1;
                if self.num_pos_cb > 0 {
                    return;
                }
                self.set_faze(faze::AFTER_SCAN_DO);
                if !self.held_by_links() {
                    self.after_scan_do();
                }
            }
            faze::AFTER_SCAN_DO => self.after_scan_do(),
            faze::IDLE | faze::PREVIEW => {}
            faze::SCAN_PENDING => self.errlog(&format!(
                "{}:doPuts:SCAN_PENDING -- we shouldn't be here.",
                self.name
            )),
            _ => self.errlog(&format!(
                "{}:doPuts:default -- we shouldn't be here.",
                self.name
            )),
        }
    }

    /// `doPuts`' `sscanFAZE_TRIG_DETCTRS` case.
    fn trig_detectors(&mut self) {
        self.set_faze(faze::READ_DETCTRS);
        if self.ends_at_its_puts() {
            return;
        }
        if self.awct != 0 {
            self.wcnt = self.awct;
            self.post(WCNT);
        }
        for i in 0..self.val_pos {
            if self.in_use(i) && self.fly_mode(i) && self.cpt == 0 {
                self.links[P1_OUT + i].put(self.pos[i].dv);
                self.flying = true;
            }
        }
        if self.val_trig == 0 {
            self.called_by = called_by::DO_PUTS;
            if self.ddly == 0.0 {
                self.scan_once();
            } else {
                self.settling = Some(After::Triggers);
                self.request_delay(Timer::Settle, self.ddly);
            }
            return;
        }
        self.num_trig_cb = 1;
        for i in 0..NUM_TRGS {
            if !self.in_use(T1_OUT + i) {
                continue;
            }
            self.num_trig_cb += 1;
            if self.put_callback(T1_OUT + i, f64::from(self.cd[i])) != 0 {
                self.num_trig_cb -= 1;
                self.set_alrt(NOTIFY_IN_PROGRESS as u8);
                self.set_smsg(&format!("Detector {} is busy", i + 1));
            }
        }
        self.num_trig_cb -= 1;
        if self.num_trig_cb > 0 {
            return;
        }
        self.settle(After::Triggers, called_by::DO_PUTS_TRIG);
    }

    /// `doPuts`' `sscanFAZE_AFTER_SCAN_DO` case.
    fn after_scan_do(&mut self) {
        if self.dstate < dstate::SAVE_DATA_WAIT {
            return;
        }
        let mut n = 0;
        if self.in_use(AS_OUT) {
            let ascd = f64::from(self.cd[AS_OUT - T1_OUT]);
            if self.aswait == LINKWAIT_YES {
                self.set_faze(faze::AFTER_SCAN_WAIT);
                self.num_pos_cb += 1;
                if self.put_callback(AS_OUT, ascd) != 0 {
                    self.num_pos_cb -= 1;
                    self.set_alrt(1);
                    self.set_smsg("Can't fire After-scan link");
                } else {
                    n += 1;
                }
            } else {
                self.links[AS_OUT].put(ascd);
            }
        } else {
            self.after_scan_left_out();
        }
        if n == 0 {
            self.faze = faze::SCAN_DONE;
            self.called_by = called_by::DO_PUTS;
            self.scan_once();
        }
    }

    /// C `checkMonitors`.
    pub(crate) fn check_monitors(&mut self) {
        if self.dstate == dstate::POSTED {
            return;
        }
        let now = Instant::now();
        let abort_edge = self.pxsc == 1 && self.xsc == 0;
        if secs_since(self.tolp, now) > MIN_MON || abort_edge {
            self.tolp = Some(now);
            for i in 0..NUM_DET {
                if (self.det[i].lv - self.det[i].cv).abs() > 0.0 {
                    self.post(df(i, d::CV));
                    self.det[i].lv = self.det[i].cv;
                }
            }
            for i in 0..NUM_POS {
                if (self.pos[i].lv - self.pos[i].dv).abs() > 0.0 {
                    self.post(pf(i, p::DV));
                    self.pos[i].lv = self.pos[i].dv;
                }
                if (self.pos[i].r_lv - self.pos[i].r_cv).abs() > 0.0 {
                    self.post(pf(i, p::R_CV));
                    self.pos[i].r_lv = self.pos[i].r_cv;
                }
            }
        }

        if self.pcpt != self.cpt {
            self.post(CPT);
            self.pcpt = self.cpt;
            if self.cpt != 0 {
                self.post(VAL);
            }
        }

        let end_of_scan = self.dstate == dstate::PACKED;
        if !end_of_scan
            && self.atime >= 0.1
            && (secs_since(self.tlap, now) > f64::from(self.atime) || abort_edge)
        {
            self.tlap = Some(now);
            self.post_arrays(EventMask::VALUE);
        }

        if end_of_scan {
            self.set_dstate(dstate::POSTED);
            self.post_arrays(EventMask::VALUE | EventMask::LOG);
            if self.scan_err != 0 {
                self.set_alrt(self.scan_err);
            }
            if i32::from(self.xsc) != i32::from(self.pxsc) {
                self.post(XSC);
            }
            if self.exsc != self.xsc {
                self.exsc = self.xsc;
                self.post(EXSC);
            }
            self.bcpt = self.cpt;
            self.post(BCPT);
            self.data = 1;
            self.post_log(DATA);
            if self.aawait == NOYES_YES {
                self.await_ = 1;
                self.post(AWAIT);
            }
        }
    }

    /// C's posts of both buffers of every positioner and acquired detector,
    /// then of `nullArray`.
    pub(crate) fn post_arrays(&mut self, mask: EventMask) {
        for i in 0..NUM_POS {
            self.post_pos_buffers(i, mask);
        }
        for i in 0..NUM_DET {
            if self.acq[i] {
                self.post_mask(df(i, d::DA), mask);
                self.post_mask(df(i, d::CA), mask);
            }
        }
        self.post_null_served(mask);
    }

    /// C's post of positioner `i`'s buffers. C addresses `PnRA` at `pBufA`
    /// but `PnCA` at `p_ca`, which it never sets, so no post reaches `PnCA`
    /// (CBUG-AB4, sscanRecord.c:822, :1880); both are posted here.
    pub(crate) fn post_pos_buffers(&mut self, i: usize, mask: EventMask) {
        self.post_mask(pf(i, p::RA), mask);
        self.post_mask(pf(i, p::CA), mask);
    }

    /// C's post of `nullArray`. It reaches a detector's `DnnDA`/`DnnCA` only
    /// while their `dbAddr` is `nullArray`, i.e. the detector has no buffers
    /// (`cvt_dbaddr` sets `d_da`, sscanRecord.c:840-844, :1857); D01-D04
    /// always have theirs, acquired or not.
    pub(crate) fn post_null_served(&mut self, mask: EventMask) {
        for i in 0..NUM_DET {
            if self.det_buf[i].is_none() {
                self.post_mask(df(i, d::DA), mask);
                self.post_mask(df(i, d::CA), mask);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The drive of a scan that goes from `first` to the `next` place.
    fn drive(first: f64, next: impl Fn(f64) -> f64) -> Vec<f64> {
        let driven = std::iter::successors(Some(first), |&old| {
            let mut dv = next(old);
            nudge(&mut dv, old);
            Some(dv)
        });
        driven.take(200).collect()
    }

    #[test]
    fn a_step_has_the_direction_of_its_drive_and_a_standing_drive_none() {
        let encoders: [fn(f64) -> f64; 5] = [
            |at| at,
            |at| -at,
            |at| at + 5.0,
            |at| at - 5.0,
            |at| at / 3.0,
        ];
        for at in [-1000.0, -5.0, -1.9, -1e-9, 0.0, 1e-9, 1.1, 5.0, 1000.0] {
            for driven in [drive(at, |old| old + 0.0), drive(at, |_| at)] {
                for encoder in encoders {
                    let places: Vec<f64> = driven.iter().map(|&at| encoder(at)).collect();
                    for i in 1..199 {
                        for from in [i - 1, i] {
                            let step = stride(&driven, &places, from, i + 1);
                            assert_eq!(step, 1.0e-6, "at {at}, {places:?}");
                        }
                    }
                }
            }
        }
        for from in [-1000.0, 0.0, 1000.0] {
            for (step, floor) in [(1.0e-7, 1.0e-6), (-1.0e-7, -1.0e-6), (-1.0e-11, -1.0e-6)] {
                let driven = drive(from, |old| old + step);
                for i in 1..driven.len() {
                    assert_eq!(
                        stride(&driven, &driven, i - 1, i),
                        floor,
                        "{from} by {step}"
                    );
                }
            }
        }
        for step in [-1.0e-6, 1.0e-6, -0.5, 0.5] {
            assert_eq!(stride(&[0.0; 2], &[0.0, step], 0, 1), step);
        }
    }

    /// Every reading, and that of the points `unread` taken away.
    fn placed(driven: &[f64], unread: &[usize], reads: impl Fn(usize) -> f64) -> Vec<f64> {
        let seen: Vec<Option<f64>> = (0..driven.len())
            .map(|j| (!unread.contains(&j)).then(|| reads(j)))
            .collect();
        let places = places(driven, &seen);
        for (place, seen) in places.iter().zip(&seen) {
            assert_eq!(seen.unwrap_or(*place), *place);
        }
        places
    }

    #[track_caller]
    fn near(place: f64, right: f64, by: f64) {
        assert!((place - right).abs() <= by, "{place}, not {right}");
    }

    const UNEVEN: [f64; 13] = [
        0.0, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0,
    ];

    #[test]
    fn an_unread_point_is_where_its_drive_puts_it() {
        let turning: Vec<f64> = (-6i32..=6).map(|j| f64::from(12 - 2 * j.abs())).collect();
        let linear: Vec<f64> = (0..13).map(|j| 100.0 - 0.5 * f64::from(j)).collect();
        let unread = [&[0][..], &[6], &[12], &[5, 6, 7], &[0, 1, 11, 12]];
        let as_the_drive: [fn(f64) -> f64; 2] = [|at| at, |at| at - 4.0];
        let on_its_own: [fn(f64) -> f64; 2] = [|at| 1.01 * at, |at| 300.0 - 3.0 * at];
        for (tables, encoders) in [
            (vec![&UNEVEN[..], &turning, &linear], as_the_drive),
            (vec![&turning, &linear], on_its_own),
        ] {
            for (driven, unread) in tables.iter().flat_map(|t| unread.map(|u| (t, u))) {
                for encoder in encoders {
                    let places = placed(driven, unread, |j| encoder(driven[j]));
                    for (place, at) in places.iter().zip(*driven) {
                        near(*place, encoder(*at), 1e-9);
                    }
                }
            }
        }
    }

    /// Two readings close together say nothing of the scale far away, and a
    /// point between two lies between them.
    #[test]
    fn an_encoders_noise_does_not_grow_with_the_way() {
        let noise = |j: usize| if j.is_multiple_of(2) { 0.001 } else { -0.001 };
        for driven in [
            [0.0, 0.001, 0.002, 1000.0, 2000.0],
            [0.0, 1000.0, 1000.001, 1000.002, 2000.0],
            [2000.0, 1000.0, 0.002, 0.001, 0.0],
        ] {
            for unread in [&[0][..], &[1], &[2], &[3], &[4], &[0, 1], &[3, 4], &[0, 4]] {
                let places = placed(&driven, unread, |j| driven[j] + noise(j));
                for (place, at) in places.iter().zip(driven) {
                    near(*place, at, 0.0031);
                }
            }
        }
        let steps: Vec<f64> = (0..101).map(|j| 10.0 + 0.01 * f64::from(j)).collect();
        let lost: Vec<usize> = (2..101).collect();
        for reads in [[10.0, 10.0], [9.998, 10.015]] {
            let places = placed(&steps, &lost, |j| reads[j]);
            for (place, at) in places.iter().zip(&steps) {
                near(*place, *at, 0.021);
            }
        }
    }

    #[test]
    fn readings_at_one_drive_give_the_zero_alone() {
        let driven = [5.0, 6.0, 5.0, 8.0];
        assert_eq!(placed(&driven, &[1, 2, 3], |_| 7.0), [7.0, 8.0, 7.0, 10.0]);
        let twice = placed(&driven, &[1, 3], |j| 7.0 + 0.001 * j as f64);
        near(twice[1], 8.0, 0.002);
        near(twice[3], 10.0, 0.002);
        assert_eq!(placed(&driven, &[0, 1, 2, 3], |_| 7.0), driven);
        // A client can put this to a table.
        for unread in [0, 2] {
            let places = placed(&[0.0, f64::NAN, 2.0], &[unread], |j| j as f64);
            assert_eq!(places[unread], unread as f64);
        }
        let seen = [Some(f64::NAN), Some(1.0), None];
        assert_eq!(places(&[0.0, 1.0, 2.0], &seen)[2], 2.0);
    }
}
