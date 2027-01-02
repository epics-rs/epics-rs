use super::*;

impl MotorRecord {
    /// The pass for a drive field the caller has stored itself.
    pub fn plan_motion(&mut self, src: CommandSource) -> ProcessEffects {
        self.note_raw_write(src);
        self.serve_put(src)
    }

    /// The pass a put to `src` starts.
    fn serve_put(&mut self, src: CommandSource) -> ProcessEffects {
        self.last_write = Some(src);
        self.recompute_lvio_during_motion();
        let mut effects = ProcessEffects::default();
        self.do_work(&mut effects, ProcReason::NothingDone);
        effects
    }

    /// C do_work (1804-2563), the only starter of a move, home or jog. Every
    /// section goes by the state of its own fields, whatever put or callback
    /// brought the pass; `last_write` only says which of two held jog
    /// buttons came last.
    pub(super) fn do_work(&mut self, effects: &mut ProcessEffects, reason: ProcReason) {
        let written = self.last_write.take();
        let others = self.moved_by_others();
        let res_reanchor = self.take_resolution();
        let stopped = self.stop_or_mode_change(effects);
        if res_reanchor {
            self.dispatch_res_reanchor(effects);
        }
        self.load_place(effects);
        if stopped || res_reanchor {
            return;
        }
        self.choose_restored();
        let owed = match self.internal.sent.phase {
            Phase::Stopping => !self.closed_loop_dol_collection(),
            phase => phase == Phase::Left,
        };
        if owed && self.at_rest() {
            self.refresh_readback();
            if !self.target_waits() || self.loads_position() {
                self.beside_position(Self::settle_place);
            }
        }
        // C 1994-2198: a closed loop with a DOL link reads neither the
        // buttons nor the relative and raw fields; they keep what was put.
        if self.closed_loop_dol_collection() {
            if self.dol_read == DolRead::Ahead {
                self.dol_read = DolRead::Due { reason, others };
                return;
            }
        } else {
            if self.button_sections(written, effects) {
                return;
            }
        }
        self.finish_do_work(effects, reason, others);
    }

    /// Whether DMOV is 0 for no order: others move the axis
    /// (devSoft.cc:241-244), or the status after a limit switch's end is still
    /// to come (1367-1378). C 2241 takes that for an order and sends the axis
    /// back to its last target.
    fn moved_by_others(&self) -> bool {
        let (mip, phase) = (self.stat.mip, self.internal.sent.phase);
        let goes_on = matches!(phase, Phase::Running | Phase::Paused | Phase::GivenUp);
        // What `end_short` leaves of a move by others at a Pause.
        let paused = mip == MipFlags::STOP && phase == Phase::Short;
        // PP alone may be left of a motion whose last status answered STUP.
        let moves = self.reports_motion(self.stat.msta);
        let at_limit = matches!(phase, Phase::Stopping | Phase::Barred);
        self.stat.dmov == 0
            && self.internal.pp != 0
            && (moves || at_limit)
            && (mip.is_empty() && !goes_on || paused)
    }

    /// do_work past its collection of the drive fields (2204-2546).
    fn finish_do_work(&mut self, effects: &mut ProcessEffects, reason: ProcReason, others: bool) {
        // C 2237: Stop and Pause end the pass after the collection, so what
        // it folded waits in VAL and DVAL for Go or Move.
        if self.collect() {
            return;
        }
        if !self.can_accept_command() {
            self.keep_waiting();
            return;
        }
        let waits = self.target_waits();
        if others && !waits {
            return;
        }
        if self.internal.sent.is_over() && !waits {
            self.leave_standing();
            // C's stop under way does not get to its GET_INFO either, whose
            // answer would pass for the end of the stop.
            if self.stat.dmov == 0 {
                return;
            }
        } else if self.stat.dmov == 0 || waits {
            // C 2241. A put to a drive field has dropped DMOV (2591-2620), so a
            // put of the same value moves again.
            self.plan_absolute_move(effects);
            return;
        }
        self.chain_end(effects, reason);
    }

    /// C 1999-2005: DOL into VAL, and UDF by the read's status.
    pub(super) fn take_dol(&mut self, read: LinkRead) {
        let DolRead::Due { reason, others } = std::mem::take(&mut self.dol_read) else {
            return;
        };
        let Some(mut effects) = self.opened.take() else {
            return;
        };
        let failed = read == LinkRead::Failed;
        self.internal.dol_udf = Some(failed);
        // #231: the VAL put's refusal, for the VAL a source gives.
        if let LinkRead::Value(value) = read
            && let Some(value) = value.to_f64()
            && field_access::check_loadpos(self, "VAL").is_ok()
        {
            self.collect_dol(value);
        }
        if failed && !self.loads_position() {
            self.leave_at_failed_dol(&mut effects, others);
        } else {
            self.finish_do_work(&mut effects, reason, others);
        }
        self.use_dol_up();
        self.opened = Some(effects);
    }

    /// SET mode uses up a value that is still a target, or it would start
    /// the axis once SET is 0. Under a Stop or a Pause only a position does,
    /// which waits for its end. A value used up is the last target too once SET
    /// is 0, but no order again before the axis was sent there.
    fn use_dol_up(&mut self) {
        let loads = self.loads_position();
        let refused = matches!(self.internal.dol, Some(dol) if dol.order == DolOrder::Refused);
        let last = !loads && !refused && self.dol_is_last_target();
        let sent = last && self.internal.sent.to == self.internal.ldvl;
        let up = !last
            && self.in_set_mode()
            && self.internal.sent.phase != Phase::Running
            && (loads || self.can_accept_command());
        if let Some(dol) = &mut self.internal.dol {
            if up {
                dol.order = DolOrder::UsedUp;
            } else if sent {
                dol.order = dol.order.min(DolOrder::GivenUp);
            }
        }
    }

    /// A value the port refused is no target: VAL and LVAL are the last one's,
    /// in the frame a DIR put may have left since. A DVAL put goes ahead of the
    /// value DOL gave before (2204). In SET mode, or beside a position, the value
    /// read last is no order again; C loads it where the axis was stopped short
    /// of it (2257).
    fn collect_dol(&mut self, value: f64) {
        let seen = self.internal.dol_seen;
        if self.load_admissible(self.dial_of(Drive::Dol, value)) {
            self.internal.dol_seen = Some(value);
        }
        let refused = self.internal.dol_refused.filter(|&v| v == value);
        let value = if refused.is_some() {
            let last = coordinate::dial_to_user(self.internal.ldvl, self.conv.dir, self.pos.off);
            self.internal.set_lval(last);
            last
        } else {
            value
        };
        // LVAL is the VAL of the last target's DVAL, which rounding may keep
        // apart from the value that gave it.
        let last = self.internal.lval;
        let for_positions = self.in_set_mode() || self.loads_position();
        let order = match self.internal.dol {
            Some(dol) if dol.value == value => dol.order,
            _ => DolOrder::Open,
        };
        // C has loaded it in SET mode (2257), over the place an operator had just
        // named.
        let used_up = order == DolOrder::UsedUp && !for_positions;
        let new = if for_positions {
            let settled = self.settled();
            refused.is_none() && value != seen.unwrap_or(last) && !(settled && value == last)
        } else {
            let dial = self.dial_of(Drive::Dol, value);
            let last = if self.target_given_by(&[Drive::Dol]) {
                self.internal.asked.dial() == Some(dial)
            } else {
                value == last || dial == self.internal.ldvl
            };
            self.refused_value_is_due(order) || !(last || used_up)
        };
        let waits = if new { self.leave_other_kind() } else { None };
        let val = if new || !(for_positions || used_up) {
            value
        } else {
            self.internal.lval
        };
        // A put DOL replaces has been seen by a client.
        if val != self.pos.val {
            self.mark(m::VAL);
        }
        self.pos.val = val;
        self.internal.dol_refused = refused;
        let slows = self.internal.sent.phase == Phase::Stopping
            && self.internal.pp != 0
            && !self.motion_ended();
        self.internal.dol = Some(DolGave {
            value,
            order: if slows {
                order.max(DolOrder::GivenUp)
            } else {
                order
            },
        });
        if new {
            self.note(Drive::Dol, value, waits);
        } else if used_up
            && self.stat.dmov != 0
            && self.at_rest()
            && !self.target_waits()
            && self.dial_of(Drive::Dol, value) != self.internal.ldvl
        {
            self.keep_dol_target();
        }
    }

    /// DOL alone gives VAL and RVAL in a closed loop: a target one of them gave
    /// before the loop was closed ends.
    pub(super) fn end_open_loop_target(&mut self) {
        if self.closed_loop_dol_collection() && self.target_given_by(&[Drive::Val, Drive::Rval]) {
            self.internal.asked.end();
            self.set_last_target(self.internal.ldvl);
        }
    }

    /// C returns ERROR here (2004), with DMOV 0 for good where the pass was
    /// to send a retry or to answer a put. The retry needs no DOL, and the
    /// put has nothing to move to.
    fn leave_at_failed_dol(&mut self, effects: &mut ProcessEffects, others: bool) {
        if self.stat.mip.is_empty() {
            if !others {
                self.leave_standing();
            }
        } else if self.stat.mip == MipFlags::RETRY && self.can_accept_command() {
            self.plan_absolute_move(effects);
        }
    }

    /// Plan an absolute move to current DVAL: C do_work's move block,
    /// dispatching only at `mip == MIP_DONE || mip == MIP_RETRY`.
    pub(crate) fn plan_absolute_move(&mut self, effects: &mut ProcessEffects) {
        let loads = self.loads_position();
        if !loads && self.in_set_mode() {
            self.stay_in_set_mode();
            return;
        }
        // A target load_admissible refuses is one C dispatches to sit moving
        // (the oracle on motorSim, for NaN, ±Inf and -1e300). It is refused
        // like a refused move (2434-2452), before the SET test.
        if !self.load_admissible(self.pos.dval) {
            self.refuse_move(effects);
            return;
        }
        // SPMG Move sends an axis on from wherever it is on its way.
        let sent = self.internal.sent;
        if self.stat.mip.is_empty() && self.pos.dval != sent.to {
            self.internal.sent.rest();
        }
        // C move-block entry (2248-2255): DIFF and RDIF are recomputed
        // from the requested target before anything else — they post
        // even when the pass is then suppressed (too_small) or refused
        // (LVIO). The collection updates `pos.dval` but never
        // refreshes them; only the poll does.
        if self.pos.dval != self.internal.ldvl {
            self.mark(m::DVAL);
        }
        let diff = self.pos.dval - self.pos.drbv;
        if self.pos.diff != diff {
            self.pos.diff = diff;
            self.mark(m::DIFF);
        }
        self.pos.rdif = if self.conv.mres != 0.0 {
            coordinate::to_long((self.pos.diff / self.conv.mres).round())
        } else {
            0
        };
        self.mark(m::RDIF);
        // C 2257-2263 loads the position of a moving axis too.
        if loads {
            if self.at_rest() {
                self.load_pos(effects);
            } else {
                self.beside_position(Self::leave_paused_target);
            }
            return;
        }
        // The retries are counted for each target. C counts on for a newer one,
        // scales it by RMOD, and drops it under RMOD_I (2358-2384), whose own
        // retries carry DELAY_REQ.
        let counted = self.retry.rcnt;
        if self.stat.mip == MipFlags::RETRY && self.target_waits() && counted != 1 {
            self.retry.rcnt = 1;
            self.mark(m::RCNT);
        }
        self.derive_from_dval();
        // C too_small (2309-2348). C asks it of an axis that passes by too, and
        // saves a target the motion then leaves behind, and ahead of what an
        // encoder reads after a load.
        let mip = self.stat.mip;
        let ended = mip.is_empty() || mip == MipFlags::RETRY;
        let loading = self.internal.in_flight == InFlight::Load;
        let passes = self.internal.place_hangs_on_a_load()
            || loading && self.conv.ueip != 0 && self.target_waits()
            || sent.phase == Phase::Running
            || !self.stands() && (self.target_waits() || !sent.is_rested());
        if !passes && self.too_close(self.pos.dval, mip.contains(MipFlags::RETRY)) {
            // C 2334-2343: a pending non-move — the put's special()
            // blink, or a paused-RETRY resume whose error drifted
            // under RDBD — completes on this pass, put-notify included.
            if ended && self.stat.dmov == 0 {
                if !self.stat.mip.is_empty() {
                    self.stat.mip = MipFlags::empty();
                    self.mark(m::MIP);
                }
                self.leave_standing();
            }
            if let Some(dol) = &mut self.internal.dol {
                dol.order = dol.order.max(DolOrder::Open);
            }
            // C 2345-2347: update the previous-target registers so the
            // suppressed divergence is not re-detected on every later
            // pass (move-block gate, overtaken-target replay).
            self.save_lasts();
            if self.stands() && !self.readback_fails() {
                self.internal.sent.leave();
            }
            return;
        }

        // C 2352-2357: the retry counter resets only when this dispatch is
        // NOT a retry — and BEFORE the LVIO check, so a refused fresh move
        // still zeroes it. A Go resume of a paused move re-enters here
        // with mip = MIP_RETRY (maybeRetry armed it at the pause stop),
        // and C preserves rcnt so repeated Pause/Go cycles count against
        // RTRY.
        //
        // C 2280-2281: the relative legs measure from DRBV. A RETRY
        // dispatch RMOD-scales both — arithmetic (rtry-rcnt+1)/rtry
        // (2358-2368) or geometric 1/2^(rcnt-1) (2370-2383) — and each
        // scaled leg is floored at one raw step (the ±1 clamps). RMOD_I
        // dispatches nothing and skips LVIO (2384), so a target put during
        // its settle stays parked; RMOD_D scales nothing and has no floor.
        // The clamp works in signed-MRES steps like C.
        let mut relpos = self.pos.dval - self.pos.drbv;
        let mut relbpos =
            Self::compute_backlash_pretarget(self.pos.dval, self.retry.bdst) - self.pos.drbv;
        if !self.stat.mip.contains(MipFlags::RETRY) {
            if self.retry.rcnt != 0 {
                self.mark(m::RCNT);
            }
            self.retry.rcnt = 0;
        } else {
            let factor = match self.retry.rmod {
                RetryMode::ARITHMETIC => {
                    let rtry = f64::from(self.retry.rtry);
                    Some((rtry - f64::from(self.retry.rcnt) + 1.0) / rtry)
                }
                RetryMode::GEOMETRIC => Some(1.0 / 2.0_f64.powi(i32::from(self.retry.rcnt) - 1)),
                RetryMode::IN_POSITION if self.stat.mip != MipFlags::RETRY => return,
                RetryMode::IN_POSITION | RetryMode::DEFAULT => None,
                RetryMode(v) => {
                    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
                        " filename=\"../motorRecord.cc\" line number=2389 Invalid RMOD field value: = {v}"
                    ));
                    None
                }
            };
            if let Some(factor) = factor {
                let mres = self.conv.mres;
                let scale_and_floor = |egu: f64| {
                    let steps = egu * factor / mres;
                    let steps = if steps.abs() < 1.0 {
                        if steps > 0.0 { 1.0 } else { -1.0 }
                    } else {
                        steps
                    };
                    steps * mres
                };
                relpos = scale_and_floor(relpos);
                relbpos = scale_and_floor(relbpos);
            }
        }

        // C 2391-2395.
        let preferred = self.is_preferred_direction(self.pos.dval, self.leg_from());
        // After the too_small suppression: a request whose error is already
        // inside the deadband completes quietly even when the target sits
        // past a limit. C 2418: nor does a move start on a readback link in
        // error.
        if !self.soft_limits_admit(preferred) || self.readback_fails() {
            if self.stat.mip == MipFlags::RETRY {
                self.retry.rcnt = counted;
            }
            self.internal.sent = sent;
            self.refuse_move(effects);
            return;
        }

        // C 2455: under any other motion (a home, a jog, an external
        // move) the target stays parked in VAL/DVAL with the lasts
        // untouched, and that motion's completion dispatches it.
        if loading || !(self.stat.mip.is_empty() || self.stat.mip == MipFlags::RETRY) {
            self.keep_waiting();
            // C sends no move ahead of the answer to a load (3802, 1405); what a
            // Pause held is taken up behind it.
            if self.stat.mip.is_empty() && !self.target_waits() {
                self.stat.mip = MipFlags::RETRY;
                self.mark(m::MIP);
            }
            return;
        }

        // C dispatch case selection (do_work 2479-2524):
        //   Case 1 (2479-2489): backlash disabled (|BDST| < |MRES|), or
        //     preferred direction with BVEL == VELO and BACC == ACCL —
        //     one leg at slew speed, FRAC applied.
        //   Case 2 (2491-2514): preferred direction, already within one
        //     backlash of the target — one leg at backlash speed, FRAC.
        //   Case 3 (2515-2524): everything else — two legs through the
        //     pretarget (dval - bdst), final approach from postprocess
        //     (pp = TRUE). A preferred move outside the range with
        //     BVEL != VELO takes this path too: the final BDST stretch
        //     is always traversed at backlash speed.
        // C compares BVEL/VELO and BACC/ACCL with exact == (2480-2481).
        let same_vel = self.vel.bvel == self.vel.velo && self.vel.bacc == self.vel.accl;
        let use_rel = self.use_relative_moves();

        let within_range = if use_rel {
            // C 2492: relbpos in (signed-MRES) steps against one step —
            // the RMOD-scaled value, since C scales before the dispatch.
            let relbpos_steps = relbpos / self.conv.mres;
            (self.retry.bdst >= 0.0 && relbpos_steps <= 1.0)
                || (self.retry.bdst < 0.0 && relbpos_steps >= 1.0)
        } else {
            // C 2282/2493: |newpos - currpos| <= rbdst1, with
            // rbdst1 = 1 + |bdst|/|mres| steps — in EGU:
            // |dval - currpos| <= |mres| + |bdst|.
            let range = self.conv.mres.abs() + self.retry.bdst.abs();
            [self.place(), self.internal.sent.to]
                .iter()
                .all(|from| (self.pos.dval - from).abs() <= range)
        };
        let single_leg_slew =
            self.retry.bdst.abs() < self.conv.mres.abs() || (preferred && same_vel);
        let single_leg_bvel = !single_leg_slew && preferred && within_range;
        // Case 3: the two-leg correction through the pretarget.
        let backlash = !single_leg_slew && !single_leg_bvel;

        // Compute move target: pretarget if backlash, otherwise dval
        let move_target = if backlash {
            Self::compute_backlash_pretarget(self.pos.dval, self.retry.bdst)
        } else {
            self.pos.dval
        };

        // DMOV pulse: set false before starting
        self.set_dmov(false);
        // MISS is not cleared at dispatch: C touches it only inside
        // maybeRetry (1072 set, 1092 clear), so a latched miss stays
        // visible through the next move until its evaluation lands
        // close enough.

        self.stat.cdir = i16::from(self.raw_error_forward());

        // Set MIP. C 2461 is `mip |= MIP_MOVE` behind the
        // `mip == MIP_DONE || mip == MIP_RETRY` gate (2455): the RETRY
        // bit survives into the in-flight move, keeping the dispatch
        // marked as a retry (the AJF readback-link retry-count fix).
        let is_retry = self.stat.mip.contains(MipFlags::RETRY);
        self.stat.mip = MipFlags::MOVE;
        self.mark(m::MIP);
        if is_retry {
            self.stat.mip.insert(MipFlags::RETRY);
            self.mark(m::MIP);
        }
        self.internal.backlash_pending = backlash;
        // C 2523: a move that will need a backlash correction arms pp
        // ("do backlash from postprocess()"). Collaterally, a Pause that
        // interrupts such a move syncs at its stop completion instead of
        // arming the paused-resume state — matching C. C only ever arms it, so
        // the move Go sends while a STOP still slows the axis inherits the
        // STOP's and is lost at the next Pause; that defect is not copied.
        self.internal.pp = i16::from(backlash);

        let frac = f64::from(self.retry.frac);
        // The absolute FRAC dispatch (2488/2513): position = currpos +
        // frac * (newpos - currpos). The relative legs (relpos/relbpos,
        // 2280-2281) measure from DRBV.
        let place = self.place();
        self.internal.sent = Sent::running(self.pos.dval);
        if (self.pos.dval != self.internal.ldvl || self.dol_is_last_target())
            && let Some(dol) = &mut self.internal.dol
        {
            dol.order = DolOrder::Open;
        }

        // C parity (motorRecord.cc:2469-2471, in do_work's move dispatch —
        // load_pos latches the same three at 3776-3780, but on the LOAD_POS
        // path, not this one): ldvl/lval/lrvl reflect
        // the target being dispatched.
        self.save_lasts();

        let (rel_distance, abs_position, velocity, acceleration) = if backlash {
            // Case 3 (C 2515-2524): first leg to the pretarget at slew
            // speed, no FRAC; the final approach runs from postprocess.
            // The relative leg is the (RMOD-scaled) relbpos.
            (relbpos, move_target, self.vel.velo, self.move_accel_egu())
        } else if single_leg_slew {
            // Case 1 (C 2479-2489): one leg at slew speed; FRAC scales
            // the (RMOD-scaled) relpos (2487-2488).
            (
                relpos * frac,
                place + frac * (self.pos.dval - place),
                self.vel.velo,
                self.move_accel_egu(),
            )
        } else {
            // Case 2 (C 2491-2514): one leg at backlash speed, FRAC.
            (
                relpos * frac,
                place + frac * (self.pos.dval - place),
                self.vel.bvel,
                self.backlash_accel_egu(),
            )
        };
        self.emit_move(
            effects,
            use_rel,
            rel_distance,
            abs_position,
            velocity,
            acceleration,
        );
    }

    /// C do_work's top block (1854-1934): STOP, and SPMG against LSPG.
    /// Returns whether it ended the pass.
    #[inline(always)]
    fn stop_or_mode_change(&mut self, effects: &mut ProcessEffects) -> bool {
        self.stop_or_mode_put() && self.take_stop_or_mode(effects)
    }

    #[inline(always)]
    pub(super) fn stop_or_mode_put(&self) -> bool {
        self.ctrl.stop != 0 || self.ctrl.spmg != self.internal.lspg
    }

    pub(super) fn stop_asked(&self) -> bool {
        let spmg = self.ctrl.spmg;
        self.ctrl.stop != 0 || spmg == SpmgMode::STOP && spmg != self.internal.lspg
    }

    #[inline(never)]
    fn take_stop_or_mode(&mut self, effects: &mut ProcessEffects) -> bool {
        // A C defect not copied: with an SPMG change beside it C leaves STOP
        // at 1 (1858-1865), and the next pass stops the axis again.
        let before = std::mem::replace(&mut self.internal.lspg, self.ctrl.spmg);
        let stop = std::mem::take(&mut self.ctrl.stop) != 0;
        if stop {
            self.mark(m::STOP);
        }
        // Go and Move take back what a stop under way would drop at its end.
        if !stop && self.can_accept_command() && self.internal.sent.phase == Phase::Stopping {
            self.internal.pp = i16::from(self.internal.queued_motion.is_some());
        }
        match self.ctrl.spmg {
            mode if stop || mode == SpmgMode::STOP => {
                let held = matches!(before, SpmgMode::STOP | SpmgMode::PAUSE);
                self.stop_axis(held, effects);
                true
            }
            SpmgMode::PAUSE => {
                // A position on its way is no motion: C moves to it on Go.
                if self.stat.mip.contains(MipFlags::LOAD_P) {
                    effects.commands.push(MotorCommand::stop_axis());
                    return true;
                }
                self.send_stop(End::Pause, effects);
                // C 1899-1911. pp stays as it is: the drive fields keep the
                // target Go resumes. A home is given up with every button,
                // a plain jog keeps its own and resumes on Go.
                if self.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
                    self.clear_buttons();
                }
                self.internal.queued_motion = None;
                if !self.stat.mip.contains(MipFlags::DELAY_REQ) {
                    self.stat.mip = MipFlags::STOP;
                    self.mark(m::MIP);
                }
                true
            }
            SpmgMode::GO => {
                // C 1913-1926. C arms the held jog in a closed loop too,
                // where nothing starts it and its MIP_JOG_REQ refuses every
                // DOL move; that defect is not copied.
                if !self.closed_loop_dol_collection()
                    && ((self.ctrl.jogf != 0 && self.limits.hls == 0)
                        || (self.ctrl.jogr != 0 && self.limits.lls == 0))
                {
                    self.end_dwell();
                    self.stat.mip = MipFlags::JOG_REQ;
                    self.internal.queued_motion = None;
                    self.mark(m::MIP);
                } else if self.stat.mip == MipFlags::STOP {
                    self.stat.mip = MipFlags::empty();
                    self.mark(m::MIP);
                }
                false
            }
            // Move and any ordinal past it (C 1927-1933).
            _ => {
                self.retry.rcnt = 0;
                self.mark(m::RCNT);
                // What runs keeps its own end where no move takes over: in SET
                // mode, ahead of a position, and a jog still at the target.
                let target = self.internal.asked.dial().unwrap_or(self.pos.dval);
                let jogs = self.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR);
                let takes_over = !(self.in_set_mode()
                    || self.loads_position()
                    || jogs && self.too_close(target, false));
                if !takes_over && !self.at_rest() {
                    return false;
                }
                // What a refused put leaves running keeps its last leg.
                self.internal.backlash_pending |= self.stat.mip.contains(MipFlags::JOG_BL1);
                self.end_dwell();
                // C moves to a position it has only just sent.
                self.stat.mip &= MipFlags::LOAD_P;
                self.internal.queued_motion = None;
                self.mark(m::MIP);
                false
            }
        }
    }

    /// STOP and SPMG Stop give up every target and every motion still to come;
    /// DMOV waits for the axis to rest. C leaves a stop under way, a retry, a
    /// queued home and whatever waits for Go as they are (1874-1888, 1895-1896),
    /// and they start after the STOP.
    pub(super) fn stop_axis(&mut self, held: bool, effects: &mut ProcessEffects) {
        let mip = self.stat.mip;
        // The limit check may ask for the stop of a leg this very pass started.
        let sent = effects.commands.iter().map(MotorCommand::in_flight).max();
        let rests = self.at_rest() && sent.unwrap_or_default() == InFlight::Nothing;
        let ctrl = &self.ctrl;
        // One put in a closed loop would be folded once the loop is open.
        let relatives = self.relatives_put();
        let waits = relatives
            || self.internal.asked.is_some()
            || [ctrl.jogf, ctrl.jogr, ctrl.homf, ctrl.homr] != [0; 4];
        if rests && !waits && self.stat.dmov != 0 && (mip.is_empty() || mip == MipFlags::STOP) {
            // "Just in case" (C 1870): a servo may still be settling. VAL stays
            // where the last move left it, and Go does not try it again.
            if !self.internal.sent.is_over() && self.misses_target() {
                self.internal.sent.phase = if self.internal.sent.ended_short() {
                    Phase::Dropped
                } else {
                    Phase::Missed
                };
            }
            if let Some(dol) = &mut self.internal.dol
                && dol.order == DolOrder::Refused
            {
                dol.order = DolOrder::GivenUp;
            }
            // The Go this pass brought too ends an idle Pause.
            if self.can_accept_command() && !mip.is_empty() {
                self.stat.mip = MipFlags::empty();
                self.mark(m::MIP);
            }
            effects.commands.push(MotorCommand::stop_axis());
            return;
        }
        self.send_stop(End::Stop, effects);
        // C 1902-1907: "When we wait for DLY, keep it. Otherwise the record may
        // lock up."
        self.stat.mip &= MipFlags::DELAY_REQ;
        let ended = rests && self.stat.mip.is_empty();
        if !ended && self.stat.mip.is_empty() {
            self.stat.mip = MipFlags::STOP;
        }
        self.mark(m::MIP);
        if relatives {
            self.drop_relatives();
        }
        self.internal.queued_motion = None;
        self.internal.backlash_pending = false;
        self.clear_buttons();
        let moves = self.stat.movn != 0;
        if !moves && !self.closed_loop_dol_collection() {
            self.read_place();
        }
        let end = |rec: &mut Self| {
            rec.internal.asked.end();
            rec.stand_down();
        };
        // What waits for Go is given up, a position too, as in C.
        if rests || held {
            end(self);
        } else {
            self.beside_position(end);
        }
        // As in C, the end of the stop drops what is put until then only where
        // MOVN is 1 now.
        self.internal.pp = i16::from(moves || self.stat.mip.contains(MipFlags::DELAY_REQ));
        if ended {
            self.finalize_motion();
        } else {
            self.set_dmov(false);
        }
    }

    /// The one place that says what a target given up for good leaves behind,
    /// at the STOP or the limit switch and again where that motion ends: the
    /// record has no target until the next order. While DOL drives it, VAL,
    /// DVAL, RVAL and their lasts are the value DOL gave last if the limits
    /// admit it, else the last target, for any other would let DOL start the
    /// axis; otherwise they are the place where the axis comes to rest.
    pub(super) fn stand_down(&mut self) {
        let phase = self.internal.sent.phase;
        if !self.internal.sent.is_over() {
            // The axis rests at its last target.
        } else if self.closed_loop_dol_collection() && phase != Phase::Left {
            let (val, dval, last) = (self.pos.val, self.pos.dval, self.internal.ldvl);
            self.pos.dval = last;
            if let Some(DolGave {
                value,
                order: DolOrder::GivenUp | DolOrder::UsedUp,
            }) = self.internal.dol
            {
                self.pos.val = value;
                self.pos.dval = self.dial_of(Drive::Dol, value);
                if !self.target_admissible() {
                    self.pos.dval = last;
                }
            }
            self.save_target();
            // A DVAL no move was sent to has not been posted yet.
            if (val, dval, last) != (self.pos.val, self.pos.dval, self.pos.dval) {
                self.mark(m::VAL | m::DVAL);
                self.derive_diff();
            }
        } else {
            self.take_place();
        }
    }

    /// With the dwell of a stopped motion goes its last readback, which would
    /// take the place of what is put from here on.
    pub(super) fn end_dwell(&mut self) {
        if self.settles() {
            self.internal.pp = 0;
            self.end_put_again();
        }
    }

    pub(super) fn settles(&self) -> bool {
        let dwell = MipFlags::DELAY_REQ | MipFlags::DELAY_ACK;
        self.stat.mip.intersects(dwell)
    }

    /// Ends a pass that sends nothing and leaves no MIP: DMOV is 1 only at rest.
    /// A load is waited for as one, unless a paused target is to go on behind it;
    /// a stop whose MIP Go or Move took runs out as one, any other motion as an
    /// external one.
    pub(super) fn leave_standing(&mut self) {
        if !self.stat.mip.is_empty() || self.stat.dmov != 0 {
            return;
        }
        if self.at_rest() {
            self.set_dmov(true);
            return;
        }
        let phase = self.internal.sent.phase;
        if phase == Phase::Running || self.internal.sent.is_rested() {
            self.stat.mip = MipFlags::EXTERNAL;
        } else {
            self.stat.mip = MipFlags::STOP;
        }
        self.mark(m::MIP);
    }

    /// Start the jog latent_jog_request found, or refuse it at a soft limit
    /// (C 2084-2145). Returns whether it took the pass: a refused one leaves it
    /// to a target that waits, which C goes to in any later pass, behind DMOV 1.
    fn start_jog(&mut self, forward: bool, effects: &mut ProcessEffects) -> bool {
        // C: 9e5b5432 PR #99 — refuse a jog command that would push past a
        // soft limit further. Without this the record stays in MIP=JOG_REQ
        // and the button must be released manually. The opposite direction
        // (back inside the soft window) is still allowed.
        if self.jog_violates_soft_limit(forward) {
            // C 2094-2104: BOTH buttons release on refusal ("prevent
            // record from locking up in mip = JOG_REQ"), not just the
            // pressed one.
            if self.ctrl.jogf != 0 {
                self.ctrl.jogf = 0;
                self.mark(m::JOGF);
            }
            if self.ctrl.jogr != 0 {
                self.ctrl.jogr = 0;
                self.mark(m::JOGR);
            }
            // C 2091-2104 clears only the buttons and leaves a parked
            // MIP_JOG_REQ in mip (its arming lives in special(), blind to
            // internal clears). Here the request is dropped with its
            // button: JOG_REQ set means a latched, undispatched request.
            // C never marked the request, so its drop posts nothing.
            self.stat.mip.remove(MipFlags::JOG_REQ);
            self.limits.lvio = 1;
            self.mark(m::LVIO);
            // Go put JOG_REQ over the MIP of a stop under way, whose end goes on
            // to the paused target.
            if !self.at_rest() {
                self.leave_standing();
            }
            return !self.target_waits();
        }

        // C 2106-2115: the dispatch consumes MIP_JOG_REQ wholesale (mip =
        // MIP_JOGF/JOGR) and, while the axis still moves, ORs in MIP_STOP
        // and only stops it. Nothing re-fires the jog at the stop
        // completion (postProcess re-fires only a home). The gate is
        // MOVN alone, as in start_home.
        if self.stat.movn != 0 {
            self.send_stop(End::Button, effects);
            self.stat.mip = if forward {
                MipFlags::JOGF
            } else {
                MipFlags::JOGR
            } | MipFlags::STOP;
            self.mark(m::MIP);
            // C 2110: pp = TRUE — the stop completion post-processes
            // (VAL/DVAL <- readback).
            self.internal.pp = 1;
            self.internal.backlash_pending = false;
            return true;
        }

        self.set_dmov(false);
        // C 2125: pp = TRUE at jog dispatch — a pause that interrupts the
        // jog post-processes (syncs) at its stop completion.
        self.internal.pp = 1;

        if forward {
            self.stat.mip = MipFlags::JOGF;
            self.mark(m::MIP);
        } else {
            self.stat.mip = MipFlags::JOGR;
            self.mark(m::MIP);
        }
        self.emit_jog(forward, effects);
        true
    }

    /// Dispatch the jog velocity command — the single owner of the
    /// `MoveVelocity` emission and its direction bookkeeping. The jog
    /// button is USER-frame (JOGF = jog toward growing user
    /// coordinate); the device command is DIAL-frame, so the button
    /// direction must fold through DIR: C `motorRecord.cc:2119`
    /// commands the raw velocity `jogv = (jvel * dir) / mres`, whose
    /// dial equivalent is `±jvel * dir`. CDIR stays RAW-frame
    /// (C 2126-2137: jogf, inverted once for MRES<0 and once for
    /// DIR=Neg).
    pub(super) fn emit_jog(&mut self, forward: bool, effects: &mut ProcessEffects) {
        self.internal.sent.leave();
        // Remember jog direction for backlash (MIP flags get cleared by stop_jog)
        self.internal.jog_was_forward = forward;
        let dial_forward = forward == (self.conv.dir == MotorDir::POS);
        self.stat.cdir = i16::from(self.raw_forward(if dial_forward { 1.0 } else { -1.0 }));
        let jog = MotorCommand::MoveVelocity {
            min_velocity: self.raw_rate(self.effective_vbas()),
            velocity: self.raw_position(if dial_forward {
                self.vel.jvel
            } else {
                -self.vel.jvel
            }),
            acceleration: self.raw_rate(self.jog_accel_egu()),
        };
        effects.commands.extend(jog.after_speeds(SpeedWrites::JOG));
    }

    /// Stop jogging.
    fn stop_jog(&mut self, effects: &mut ProcessEffects) {
        self.send_stop(End::Button, effects);
        // C 2152: pp = TRUE — "When stopped, process() will correct
        // backlash" (and sync the drive fields via postProcess).
        self.internal.pp = 1;
        // A jog started while the axis moved (mip = JOGF|STOP) takes the
        // same branch: STOP_AXIS is sent again on top of the in-flight
        // stop, whose completion takes the JOG_STOP backlash (postProcess
        // 909-979).
        // C 2153-2154: mip |= MIP_JOG_STOP; mip &= ~(MIP_JOGF | MIP_JOGR).
        // With the JOG bits gone, the deceleration is no longer "a jog"
        // to the enter_do_work LVIO recompute (1467 gates on MIP_JOG,
        // which excludes JOG_STOP) — the latch is preserved while
        // stopping. The jog direction survives in jog_was_forward. C marks
        // neither write; MIP posts at the stop completion.
        self.stat.mip.insert(MipFlags::JOG_STOP);
        self.stat.mip.remove(MipFlags::JOGF | MipFlags::JOGR);
    }

    /// Whether the limit switch in the (user-direction-adjusted) home
    /// direction blocks a home command. C's home-section entry gate and
    /// start check (motorRecord.cc:2013-2014): HOMF blocked by HLS when
    /// DIR=Pos, by LLS when DIR=Neg; HOMR mirrored.
    fn home_blocked_by_limit(&self, forward: bool) -> bool {
        if forward == (self.conv.dir == MotorDir::POS) {
            self.limits.hls != 0
        } else {
            self.limits.lls != 0
        }
    }

    /// C home-section entry gate (motorRecord.cc:2013-2014): a latched
    /// button for a direction not already homing and not blocked by its
    /// limit switch. Returns the home direction, forward winning when
    /// both buttons are latched.
    fn latent_home_request(&self) -> Option<bool> {
        let homf_ready = self.ctrl.homf != 0
            && !self.stat.mip.contains(MipFlags::HOMF)
            && !self.home_blocked_by_limit(true);
        let homr_ready = self.ctrl.homr != 0
            && !self.stat.mip.contains(MipFlags::HOMR)
            && !self.home_blocked_by_limit(false);
        if homf_ready || homr_ready {
            Some(homf_ready)
        } else {
            None
        }
    }

    /// C jog-start gate (2081-2082): an armed MIP_JOG_REQ, no jog in flight,
    /// and a held button whose limit switch is clear. C defect: with both
    /// buttons held, 2106 jogs forward whichever was written. The written
    /// one comes first here (epics-modules/motor #170).
    fn latent_jog_request(&self, written: Option<CommandSource>) -> Option<bool> {
        if self.stat.mip.intersects(Self::MIP_JOG) || !self.stat.mip.contains(MipFlags::JOG_REQ) {
            return None;
        }
        let first = written != Some(CommandSource::Jogr);
        [first, !first].into_iter().find(|&forward| {
            if forward {
                self.ctrl.jogf != 0 && self.limits.hls == 0
            } else {
                self.ctrl.jogr != 0 && self.limits.lls == 0
            }
        })
    }

    /// C do_work's home, jog-start and jog-stop sections (2010-2161).
    /// Returns whether one of them took the pass.
    #[inline(always)]
    fn button_sections(
        &mut self,
        written: Option<CommandSource>,
        effects: &mut ProcessEffects,
    ) -> bool {
        if let Some(forward) = self.latent_home_request() {
            if self.can_accept_command() {
                self.start_home(forward, effects);
            } else {
                // C 2016-2021: under Stop and Pause the button waits for Go.
                self.set_dmov(false);
            }
            return true;
        }
        if self.can_accept_command()
            && let Some(forward) = self.latent_jog_request(written)
        {
            let (other, bit) = if forward {
                (&mut self.ctrl.jogr, m::JOGR)
            } else {
                (&mut self.ctrl.jogf, m::JOGF)
            };
            if std::mem::take(other) != 0 {
                self.mark(bit);
            }
            return self.start_jog(forward, effects);
        }
        self.jog_stop_section(effects)
    }

    /// C `MIP_JOG` (motorRecord.cc:293): a jog or its backlash in flight.
    const MIP_JOG: MipFlags = MipFlags::JOGF
        .union(MipFlags::JOGR)
        .union(MipFlags::JOG_BL1)
        .union(MipFlags::JOG_BL2);

    /// C do_work jog-stop section (2148-2161): a jog in MIP (active, or
    /// queued behind a stop) with no MIP_JOG_REQ stops, and a pass during
    /// the jog stop or its backlash returns. Returns true when the pass is
    /// consumed.
    fn jog_stop_section(&mut self, effects: &mut ProcessEffects) -> bool {
        let mip = self.stat.mip;
        if !mip.contains(MipFlags::JOG_REQ) && mip.intersects(MipFlags::JOGF | MipFlags::JOGR) {
            self.stop_jog(effects);
            return true;
        }
        let legs = mip.intersects(MipFlags::JOG_BL1 | MipFlags::JOG_BL2);
        if legs {
            self.name_the_place();
        }
        legs || mip.contains(MipFlags::JOG_STOP)
    }

    /// C do_work's chain end, on a pass its move block (2241) did not
    /// take: the SYNC arm (2540-2544), the latch's only consumer, then the
    /// implicit GET_INFO (2546-2560).
    #[inline(always)]
    pub(super) fn chain_end(&mut self, effects: &mut ProcessEffects, reason: ProcReason) {
        if self.apply_latent_sync() {
            return;
        }
        // A put/scan pass that dispatched nothing refreshes the device
        // status. The next fresh status acknowledges the BUSY STUP and
        // closes the cycle.
        if reason == ProcReason::NothingDone && self.stat.stup == 0 && self.request_get_info() {
            effects.commands.push(MotorCommand::Poll);
        }
    }

    /// A home or a jog put in a motion sends only the STOP it needs first
    /// (HOMF|STOP, JOGF|STOP). Without that STOP the put is as refused as one
    /// at rest, and what is left is a STOP put.
    pub(super) fn drop_button_behind_stop(&mut self) {
        const BUTTONS: MipFlags = MipFlags::HOMF
            .union(MipFlags::HOMR)
            .union(MipFlags::JOGF)
            .union(MipFlags::JOGR);
        if self.stat.mip.contains(MipFlags::STOP) && self.stat.mip.intersects(BUTTONS) {
            self.stat.mip.remove(BUTTONS);
            self.internal.queued_motion = None;
            self.clear_buttons();
        }
    }

    /// Start homing.
    fn start_home(&mut self, forward: bool, effects: &mut ProcessEffects) {
        // C: if motor is moving, stop first then queue home for after stop.
        // C 2023-2033: mip = MIP_HOMF/HOMR wholesale, then the movn branch
        // ORs in MIP_STOP — a queued home reads back as HOMF|STOP. The
        // replay discriminator stays internal.queued_motion (see
        // start_jog). The gate is MOVN alone (2026), so it also stops an
        // external move, whose MIP is only MIP_EXTERNAL (1319).
        if self.stat.movn != 0 {
            self.send_stop(End::Button, effects);
            self.stat.mip = if forward {
                MipFlags::HOMF
            } else {
                MipFlags::HOMR
            } | MipFlags::STOP;
            self.mark(m::MIP);
            // C 2025: pp = TRUE — the stop completion post-processes
            // (VAL/DVAL <- readback) before the queued home re-fires.
            self.internal.pp = 1;
            self.internal.queued_motion = Some(QueuedMotion::Home { forward });
            self.internal.backlash_pending = false;
            return;
        }

        self.end_dwell();
        self.internal.sent.leave();
        self.set_dmov(false);
        // C 2069: the home dispatch resets the retry counter.
        self.retry.rcnt = 0;
        self.mark(m::RCNT);
        // C 2025: pp = TRUE at home dispatch (set for both the queued and
        // the direct branch before the movn test).
        self.internal.pp = 1;

        // C does NOT clear the button at dispatch: HOMF/HOMR read back 1
        // for the whole home and clear at completion (postProcess
        // 893-906) or on a stop/pause (clear_buttons, 1893/1899-1900).
        // Every caller enters through latent_home_request (the C
        // 2013-2014 gate: button latched, direction not already homing,
        // limit switch clear), so a latched button cannot re-dispatch.
        if forward {
            self.stat.mip = MipFlags::HOMF;
            self.mark(m::MIP);
        } else {
            self.stat.mip = MipFlags::HOMR;
            self.mark(m::MIP);
        }

        // C: home direction is inverted when MRES is negative
        // if ((MIP_HOMF && mres>0) || (MIP_HOMR && mres<0)) => HOME_FOR else HOME_REV
        let hw_forward = self.raw_forward(if forward { 1.0 } else { -1.0 });

        // CDIR for homing: C accounts for MRES sign
        self.stat.cdir = i16::from(hw_forward);

        let home = MotorCommand::Home {
            forward: hw_forward,
            min_velocity: self.raw_rate(self.effective_vbas()),
            velocity: self.raw_rate(self.vel.hvel),
            acceleration: self.raw_rate(self.home_accel_egu()),
        };
        effects
            .commands
            .extend(home.after_speeds(SpeedWrites::MOVE));
    }

    /// C tweak collection (motorRecord.cc:2167-2181): fold the latched
    /// tweak button(s) into VAL — `val += twv * (twf ? 1 : -1)`, TWF wins
    /// when both are latched — and release BOTH buttons.
    fn fold_tweak(&mut self) {
        let forward = self.ctrl.twf != 0;
        self.release_tweaks();

        // No hard-limit gate here: C's fold (motorRecord.cc:2167-2181) is
        // unconditional — `val += twv * dir` runs on the latched button with no
        // hls/lls test, exactly like a direct VAL write. Limits are the move
        // block's business further down (and the driver's, which holds the axis
        // at the switch). Gating the fold made a tweak strictly more restrictive
        // than the VAL write it is shorthand for, and silently ate the button:
        // with the user-direction switch active but the soft target legal, C
        // folds VAL and dispatches.
        let delta = if forward {
            self.ctrl.twv
        } else {
            -self.ctrl.twv
        };
        // #231: LOAD_POS blocked — refuse the Frozen-leg redefinition the
        // fold would make (C load_pos sends LOAD_POS unconditionally,
        // 3812), like the VAL put refusal.
        if field_access::check_loadpos(self, "VAL").is_ok() {
            self.ask_beside(delta);
        }
    }

    fn release_tweaks(&mut self) {
        if std::mem::take(&mut self.ctrl.twf) != 0 {
            self.internal.put_posted |= m::POST_TWF;
        }
        if std::mem::take(&mut self.ctrl.twr) != 0 {
            self.internal.put_posted |= m::POST_TWR;
        }
    }

    /// Helper to emit either MoveRelative or MoveAbsolute.
    fn emit_move(
        &self,
        effects: &mut ProcessEffects,
        use_rel: bool,
        rel_distance: f64,
        abs_position: f64,
        velocity: f64,
        acceleration: f64,
    ) {
        let mres = self.sent_in().mres;
        let min_velocity = self.effective_vbas() / mres.abs();
        let velocity = velocity / mres.abs();
        let acceleration = acceleration / mres.abs();
        let leg = if use_rel {
            MotorCommand::MoveRelative {
                distance: rel_distance / mres,
                min_velocity,
                velocity,
                acceleration,
            }
        } else {
            MotorCommand::MoveAbsolute {
                position: abs_position / mres,
                min_velocity,
                velocity,
                acceleration,
            }
        };
        let commands = leg.after_speeds(SpeedWrites::MOVE);
        if effects.commands.is_empty() {
            effects.commands = commands;
        } else {
            effects.commands.extend(commands);
        }
    }

    /// The admission every move and position load passes: the move block
    /// and its SET-mode load_pos, the resolution re-anchor, and init's
    /// position restore. DVAL needs a step count, NINT(dval / mres) inside
    /// the epicsInt32 RVAL it lands in.
    ///
    /// A C defect not copied: NINT (motor.h:88) casts to long unchecked and
    /// RVAL truncates it, so C moves to or loads a target with none. On
    /// motorSim, an MRES of 1e-9 at DVAL 10 sends LOAD_POS 1e10, wraps RVAL
    /// to 1410065408 and reads RRBV -2147483648; at 1e-300 the record then
    /// dispatches no move until MRES is put back.
    pub(crate) fn load_admissible(&self, dval: f64) -> bool {
        if self.conv.mres == 0.0 {
            return dval.is_finite();
        }
        let steps = (dval / self.conv.mres).round();
        (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&steps)
    }

    /// A dial position or distance in the driver's units, C's raw steps
    /// (`dval / mres`).
    pub(crate) fn raw_position(&self, dial: f64) -> f64 {
        dial / self.sent_in().mres
    }

    /// A speed or acceleration in the driver's units, C's steps/s and
    /// steps/s² (`velo / fabs(mres)`).
    pub(crate) fn raw_rate(&self, egu: f64) -> f64 {
        egu / self.sent_in().mres.abs()
    }

    /// set_dial_highlimit / set_dial_lowlimit's write (motorRecord.cc:
    /// 4236-4328): `dial / mres`, to the raw register that dial limit is
    /// under the MRES sign; false when the device refused it.
    pub(crate) fn send_dial_limit(&mut self, high: bool, dial: f64) -> bool {
        let mres = self.sent_in().mres;
        let position = dial / mres;
        let other = mres != self.conv.mres;
        if let Some(counts) = &mut self.internal.other_counts {
            counts.limits |= other;
        }
        self.send_special(vec![if high != (mres < 0.0) {
            MotorCommand::SetHighLimit { position }
        } else {
            MotorCommand::SetLowLimit { position }
        }])
    }

    /// [`VelocityFields::effective_vbas`] at this driver's support.
    pub(crate) fn effective_vbas(&self) -> f64 {
        self.vel.effective_vbas(self.stat.vbas_unsupported)
    }

    /// Acceleration sent to the driver for a normal move, in EGU/sec².
    /// Mirrors C `accEGUfromVelo`: `vmax = fabs(velo)`, `vmin = vbas`; when
    /// ACCU=Accs the EGU/sec² value ACCS is used directly, otherwise
    /// `(vmax - vmin) / accl`, or `vmax / accl` when `vmax <= vmin`
    /// (C: `b201e40e`, PR #75).
    ///
    /// A result `<= 0` is C's skipped SET_ACCEL (motorRecord.cc:940, :2529);
    /// the poller turns it into the axis's stored acceleration.
    pub(crate) fn move_accel_egu(&self) -> f64 {
        let accl = self.accl_divisor();
        let vmax = self.vel.velo.abs();
        let vmin = self.effective_vbas();
        if self.vel.accu == AccsUsed::ACCS {
            self.vel.accs
        } else if vmax > vmin {
            (vmax - vmin) / accl
        } else {
            vmax / accl
        }
    }

    /// Acceleration for a backlash move, EGU/sec². Uses BVEL/BACC; `<= 0`
    /// is C's skipped SET_ACCEL (:956, :1005), as in `move_accel_egu`. BACC
    /// is never 0 here: init and its special() floor it.
    pub(crate) fn backlash_accel_egu(&self) -> f64 {
        let span = self.vel.bvel - self.effective_vbas();
        if span > 0.0 {
            span / self.vel.bacc
        } else {
            self.vel.bvel / self.vel.bacc
        }
    }

    /// Acceleration for a home, EGU/sec². C derives it from HVEL, not
    /// VELO — both the direct dispatch (motorRecord.cc:2046-2048) and the
    /// queued-home re-fire (859-862) compute
    /// `(hvel - vbase) > 0 ? (hvel - vbase) / accl : hvel / accl`; `<= 0`
    /// is C's skipped SET_ACCEL (:874, :2054), as in `move_accel_egu`.
    pub(crate) fn home_accel_egu(&self) -> f64 {
        let accl = self.accl_divisor();
        let span = self.vel.hvel - self.effective_vbas();
        if span > 0.0 {
            span / accl
        } else {
            self.vel.hvel / accl
        }
    }

    /// The ACCL a move's or home's rate divides by. C divides by it raw
    /// (motorRecord.cc:492-494, 862, 2048), so a negative ACCL gives the
    /// negative rate that skips SET_ACCEL. An ACCL of 0, derived from ACCS
    /// at a VELO of 0 (503), is C's divide by zero; 0.1 stands in for it.
    fn accl_divisor(&self) -> f64 {
        if self.vel.accl == 0.0 {
            0.1
        } else {
            self.vel.accl
        }
    }

    /// The one sender of a stop, before MIP names it.
    pub(super) fn send_stop(&mut self, end: End, effects: &mut ProcessEffects) {
        self.end_short(end);
        effects.commands.push(MotorCommand::stop_axis());
    }

    /// Whoever ends a motion short of its target ends it here, before MIP
    /// changes: the target waits for the axis to go on, or it is given up.
    pub(super) fn end_short(&mut self, end: End) {
        let pursued = self.pursues_target();
        let others = self.moved_by_others();
        let driven = self.closed_loop_dol_collection();
        let sent = &mut self.internal.sent;
        match end {
            End::WrongWay | End::Pause | End::Button => {
                let paused = matches!(end, End::Pause);
                let held = if paused {
                    Phase::Paused
                } else {
                    Phase::GivenUp
                };
                let running = pursued || sent.phase == Phase::Running;
                if running || paused && sent.phase == Phase::Refused {
                    sent.phase = held;
                } else if paused && others && sent.phase == Phase::Rested {
                    sent.phase = Phase::Short;
                }
            }
            End::Stop | End::LimitSwitch => {
                let stopped =
                    matches!(sent.phase, Phase::Stopping | Phase::Dropped | Phase::Missed);
                sent.phase = match end {
                    End::LimitSwitch if driven && !stopped => Phase::Barred,
                    _ => Phase::Stopping,
                };
                if let Some(dol) = &mut self.internal.dol
                    && sent.phase == Phase::Stopping
                {
                    dol.order = dol.order.max(DolOrder::GivenUp);
                }
                self.internal.asked.admit(None);
            }
        }
    }

    /// Where the axis is to every rule that asks C's `currpos` (2268): at the
    /// target it is on its way to, came within RDBD of, or is to try again; at
    /// the position being loaded; else where it rests, on the scale its moves
    /// are sent in.
    fn place(&self) -> f64 {
        let Sent { to, phase } = self.internal.sent;
        let retried = self.stat.mip.contains(MipFlags::RETRY) && self.pos.dval == to;
        if phase == Phase::Running || retried {
            to
        } else if let Some(load) = self.internal.loads.last() {
            load.to
        } else {
            self.stands_at()
        }
    }

    /// Where the next leg begins: at DRBV, which a load on its way will change.
    fn leg_from(&self) -> f64 {
        if self.internal.in_flight == InFlight::Load {
            self.readback_place()
        } else {
            self.pos.drbv
        }
    }

    /// DRBV, but the place loaded until the load is answered, and from there to the
    /// next motion where a driver with one counter for motor and encoder is: DRBV
    /// is another place until ERES is what MRES is.
    pub(super) fn readback_place(&self) -> f64 {
        self.counted_from_load().unwrap_or(self.pos.drbv)
    }

    fn counted_from_load(&self) -> Option<f64> {
        if self.conv.ueip == 0 {
            return None;
        }
        if let Some(sent) = self.internal.load_sent {
            return Some(sent.place);
        }
        let mres = self.internal.motor_counter?;
        Some(coordinate::raw_to_dial(self.pos.rep, mres))
    }

    fn stands_at(&self) -> f64 {
        let to = self.internal.sent.to;
        let axis = if self.use_relative_moves() {
            self.readback_place()
        } else {
            coordinate::raw_to_dial(self.pos.rmp, self.counted_in().mres)
        };
        if (axis - to).abs() < self.retry.rdbd {
            to
        } else {
            axis
        }
    }

    /// C 2313-2330: under RDBD for a retry, else under one motor step or inside
    /// the open SPDB window around DRBV. After a load both the place loaded and
    /// DRBV are to be there: it takes the next resolution to tell which is right.
    pub(super) fn too_close(&self, dval: f64, retry: bool) -> bool {
        let close = |place| self.close_to(place, dval, retry);
        close(self.readback_place()) && close(self.leg_from())
    }

    fn close_to(&self, drbv: f64, dval: f64, retry: bool) -> bool {
        let mres = self.conv.mres;
        if mres == 0.0 {
            return false;
        }
        // Both counts fit i64, their distance may not.
        let steps = ((dval / mres).round() as i64).abs_diff((drbv / mres).round() as i64);
        let (rdbd, spdb) = (self.retry.rdbd, self.retry.spdb);
        if retry {
            steps < (rdbd / mres.abs()).round() as u64
        } else {
            steps < 1 || spdb > 0.0 && dval - spdb < drbv && dval + spdb > drbv
        }
    }

    /// C's LVIO evaluation of a move to DVAL (2397-2416). The
    /// moving-toward-valid exception (2403-2405) is its own arm, granted on
    /// DVAL whether or not the move is preferred. Preferred checks DVAL;
    /// non-preferred checks the backlash pretarget, and DVAL where the axis
    /// is to go past a limit to it.
    fn soft_limits_admit(&mut self, preferred: bool) -> bool {
        let lvio = i16::from(!self.within_soft_limits(preferred));
        if self.limits.lvio != lvio {
            self.limits.lvio = lvio;
            self.mark(m::LVIO);
        }
        lvio == 0
    }

    fn within_soft_limits(&self, preferred: bool) -> bool {
        let (dval, place) = (self.pos.dval, self.place());
        let (high, low) = (self.limits.dhlm, self.limits.dllm);
        if high == low && low == 0.0 {
            true
        } else if low > high {
            false
        } else if (dval > high && dval < place) || (dval < low && dval > place) {
            true
        } else {
            let outside = |at: f64| at > high || at < low;
            let first = if preferred {
                dval
            } else {
                Self::compute_backlash_pretarget(dval, self.retry.bdst)
            };
            !(outside(first) || dval != place && outside(dval))
        }
    }

    /// Record a target that waits, if a move to it is admitted.
    fn keep_waiting(&mut self) {
        if self.target_waits()
            && !self.loads_position()
            && self.target_admissible()
            && !self.readback_fails()
        {
            self.internal.asked.admit(Some(self.pos.dval));
        }
    }

    /// The one way a DVAL no move was started for becomes the last target:
    /// admitted as a move to it would be, where C saves any (1030, 1067).
    /// Returns whether a target was adopted; no drive field is new to do_work
    /// either way.
    pub(super) fn settle_target(&mut self) -> bool {
        if !self.target_waits() || self.loads_position() {
            return false;
        }
        let adopted = self.pos.dval != self.internal.ldvl && self.move_admitted();
        if adopted {
            // The readback a stop owes the drive fields is not for this one.
            self.internal.sent.leave();
        }
        self.set_last_target(if adopted {
            self.pos.dval
        } else {
            self.internal.ldvl
        });
        adopted
    }

    /// What is left of a motion ends at the target put meanwhile, one too close
    /// to go to included, if a move there is admitted, else where it was sent
    /// to. C goes to any (815-1033). SET mode admits none, so there a motion
    /// that goes to no target leaves the one shown.
    pub(super) fn retarget_motion(&mut self) {
        let sent = self.internal.sent.to;
        let to_target = MipFlags::ON_TARGET | MipFlags::JOG_STOP;
        let stays = self.in_set_mode() && !self.stat.mip.intersects(to_target);
        if (stays || self.pos.dval == sent) && !self.target_waits() {
            return;
        }
        if self.pos.dval == sent || !self.move_admitted() {
            self.pos.dval = sent;
        }
        self.internal.sent.to = self.pos.dval;
        self.set_last_target(self.pos.dval);
    }

    /// Whether a target is put that do_work has not served.
    pub(super) fn target_waits(&self) -> bool {
        self.internal.asked.is_some()
    }

    /// What the end of a motion asks before it stores the lasts. RLV and the
    /// tweaks alone count from where the motion leaves VAL, so they stay for
    /// do_work.
    pub(super) fn newer_target(&mut self) -> bool {
        self.collect_put();
        if self.target_waits() {
            self.fold_relatives();
            self.collect_put();
        }
        self.target_waits()
    }

    fn relatives_put(&self) -> bool {
        self.ctrl.twf != 0 || self.ctrl.twr != 0 || self.pos.rlv != self.internal.lrlv
    }

    fn relatives_wait(&self) -> bool {
        self.relatives_put() && !self.closed_loop_dol_collection()
    }

    fn fold_relatives(&mut self) {
        if !self.relatives_wait() {
            return;
        }
        if self.ctrl.twf != 0 || self.ctrl.twr != 0 {
            self.fold_tweak();
        }
        if self.pos.rlv != self.internal.lrlv {
            self.fold_rlv();
        }
    }

    /// The lasts at the end of a motion.
    pub(super) fn save_target(&mut self) {
        self.restate_target();
        self.save_lasts();
    }

    /// A closed loop serves no VAL or RVAL put, so what one left there is not
    /// the target's. RVAL is what was sent for the last target: FRAC keeps a
    /// last leg's short of DVAL (C 967, 1016).
    pub(super) fn restate_target(&mut self) {
        self.show_target(self.target_rval());
    }

    fn target_rval(&self) -> i32 {
        if self.pos.dval == self.internal.ldvl {
            self.internal.lrvl
        } else {
            self.steps_of(self.pos.dval).unwrap_or(self.pos.rval)
        }
    }

    pub(super) fn move_admitted(&mut self) -> bool {
        let preferred = self.is_preferred_direction(self.pos.dval, self.leg_from());
        !self.loads_position()
            && !self.in_set_mode()
            && self.load_admissible(self.pos.dval)
            && self.soft_limits_admit(preferred)
            && !self.readback_fails()
    }

    /// Whether the limits admit DVAL, with LVIO left as it is.
    fn target_admissible(&self) -> bool {
        let preferred = self.is_preferred_direction(self.pos.dval, self.leg_from());
        self.load_admissible(self.pos.dval)
            && (self.loads_position() || self.within_soft_limits(preferred))
    }

    /// Whether do_work is to take the target that waits.
    fn target_admitted(&mut self) -> bool {
        if self.loads_position() {
            self.load_admissible(self.pos.dval)
        } else {
            self.move_admitted()
        }
    }

    pub(super) fn loads_position(&self) -> bool {
        self.internal.asked.is_position()
    }

    fn target_given_by(&self, fields: &[Drive]) -> bool {
        matches!(self.internal.asked.get(), Some(Order::Target { from, .. }) if fields.contains(&from))
    }

    /// Where the axis moves to no target.
    pub(super) fn in_set_mode(&self) -> bool {
        self.conv.set != 0 && self.conv.igset == 0
    }

    /// A target, a paused one or a retry met in SET mode is given up once
    /// nothing is under way that may still end after SET is 0 again, and at once
    /// while DOL drives the record.
    fn stay_in_set_mode(&mut self) {
        let ended = self.stat.mip.is_empty() || self.stat.mip == MipFlags::RETRY;
        if ended || self.closed_loop_dol_collection() {
            self.give_up_in_set_mode();
        }
        if ended {
            self.refuse_move_restore_lasts();
        }
    }

    /// In a closed loop the target stays, and only the next value, which names
    /// the place, takes that.
    pub(super) fn give_up_in_set_mode(&mut self) {
        if !self.closed_loop_dol_collection() {
            self.leave_paused_target();
            return;
        }
        let sent = self.internal.sent;
        let waits = self.target_waits() && sent.phase != Phase::Running;
        if waits || sent.ended_short() {
            self.keep_dol_target();
        }
    }

    fn keep_dol_target(&mut self) {
        self.internal.asked.end();
        let sent = self.internal.sent;
        if !sent.is_over() || sent.phase == Phase::Left {
            self.internal.sent.phase = Phase::Refused;
        }
        if let Some(dol) = &mut self.internal.dol {
            dol.order = dol.order.max(DolOrder::GivenUp);
        }
        self.stand_down();
        if self.stat.dmov != 0 {
            self.internal.sent.end_refusal();
        }
    }

    fn leave_paused_target(&mut self) {
        if self.internal.sent.ended_short() {
            self.take_place();
        }
    }

    pub(super) fn readback_fails(&self) -> bool {
        self.conv.urip == 1 && self.conv.rdbl_error
    }

    /// VAL and RVAL come from `dval`, not from LVAL and LRVL as in C (2434-
    /// 2442): a DIR put leaves those in the frame before it.
    fn set_last_target(&mut self, dval: f64) {
        self.pos.dval = dval;
        self.save_target();
        self.mark(m::VAL | m::DVAL | m::RVAL);
    }

    /// The place of a target that is refused is the one the axis is going to,
    /// never one it has given up: where a stop ended that motion, the last
    /// target the limits admitted since. C goes back to LDVL.
    /// Returns whether the axis is to go to it.
    fn take_back_target(&mut self) -> bool {
        let refused = self.pos.dval;
        if self.in_set_mode() {
            self.give_up_in_set_mode();
        }
        let goes_on = match self.internal.sent.phase {
            Phase::Running => true,
            Phase::Rested | Phase::Short => !self.stat.mip.is_empty(),
            _ => false,
        };
        let held = self.internal.sent.is_held();
        let next = self.internal.asked.admitted();
        let next = next.or(held.then_some(self.internal.ldvl));
        let next = next.filter(|&next| !goes_on && next != refused);
        self.set_last_target(self.internal.ldvl);
        self.internal.asked.admit(next);
        if let Some(next) = next.filter(|&next| next != self.pos.dval) {
            self.pos.dval = next;
            self.derive_from_dval();
            let order = self.target_put(next, Drive::Dval, self.internal.asked.get());
            self.internal.asked.put(order);
        }
        next.is_some() || goes_on && self.pos.dval != refused
    }

    /// Whether a target that waits is to end the motion.
    pub(super) fn newer_target_admitted(&mut self) -> bool {
        while self.newer_target() {
            // Stop and Pause leave it waiting whether admitted or not.
            if !self.can_accept_command() || self.target_admitted() {
                return true;
            }
            self.take_back_target();
        }
        false
    }

    /// C's refusal of a move (2434-2452, the `lvio || rtnstat == FALSE` gate).
    /// C ends a retry and a paused motion there too, short of the VAL it shows;
    /// here the axis goes on to it.
    fn refuse_move(&mut self, effects: &mut ProcessEffects) {
        if self.loads_position() {
            self.refuse_move_restore_lasts();
            return;
        }
        let (mip, lvio) = (self.stat.mip, self.limits.lvio);
        if lvio == 0 && self.readback_fails() && self.internal.sent.phase != Phase::Running {
            // The link refuses the pass and not the target, which stays, as in C.
            let next = self.internal.asked.admitted();
            self.refuse_move_restore_lasts();
            if self.at_rest() {
                self.internal.sent.end_pause();
            } else {
                self.internal.asked.admit(next);
            }
            return;
        }
        // Whoever put it: a limit that refuses this number refuses it for DOL too.
        let another = self.pos.dval != self.internal.ldvl;
        let goes = self.take_back_target();
        if self.internal.sent.phase == Phase::Running {
            // SPMG Move took MIP from a motion no stop was sent to, and C ends
            // that one here, and a retry: neither gets a last leg past a limit
            // set since. With DMOV 1 a SET-mode VAL ended what is under way.
            if mip.is_empty() && self.stat.dmov == 0 {
                self.stat.mip = MipFlags::MOVE;
                self.mark(m::MIP);
            }
            if mip != MipFlags::MOVE {
                self.internal.backlash_pending &= self.within_soft_limits(true);
            }
            return;
        }
        if !goes {
            let sent = self.internal.sent;
            // The last target stays, or DOL's value would be new beside it.
            let stays = self.closed_loop_dol_collection() && sent.phase != Phase::Left;
            let retried = mip.contains(MipFlags::RETRY);
            if sent.is_held() {
                self.internal.sent.phase = match sent.phase {
                    _ if !stays => Phase::Dropped,
                    _ if self.at_rest() => Phase::Short,
                    // The retry after an NTM stop asks the limits itself, unless
                    // Go, Move or the refusal of a retry ends that MIP.
                    Phase::GivenUp if mip.contains(MipFlags::STOP) && !retried => Phase::GivenUp,
                    _ => Phase::Refused,
                };
            }
            if let Some(dol) = &mut self.internal.dol
                && (dol.order == DolOrder::Refused && !another
                    || sent.is_held() && dol.order == DolOrder::GivenUp)
            {
                dol.order = DolOrder::Open;
            }
            if !(stays || sent.is_rested()) {
                self.take_place();
            }
            self.refuse_move_restore_lasts();
            return;
        }
        if !(mip.is_empty() || mip == MipFlags::RETRY) {
            return;
        }
        self.plan_absolute_move(effects);
        if lvio != 0 && self.limits.lvio == 0 {
            self.limits.lvio = lvio;
            self.mark(m::LVIO);
        }
    }

    /// The refusal of a position load, or of a target in SET mode: the drive
    /// fields roll back to the last target, an armed retry collapses to DONE,
    /// and a pending completion (DMOV still low with nothing left in flight)
    /// finishes with DMOV = TRUE.
    pub(crate) fn refuse_move_restore_lasts(&mut self) {
        self.set_last_target(self.internal.ldvl);
        if self.stat.mip.contains(MipFlags::RETRY) {
            self.stat.mip = MipFlags::empty();
            self.mark(m::MIP);
        }
        self.leave_standing();
    }

    /// C postProcess floors a backlash-leg velocity that does not exceed
    /// VBAS to one raw step/s above it (936-937, 953-954, 1002-1003):
    /// raw `vel = vbase + 1` is `vbas + |mres|` in EGU. The move-block
    /// dispatch (2240-2539) has no such clamp — postProcess legs only.
    pub(crate) fn backlash_leg_velocity(&self, vel: f64) -> f64 {
        let vbas = self.effective_vbas();
        if vel <= vbas {
            vbas + self.conv.mres.abs()
        } else {
            vel
        }
    }

    /// Acceleration for a jog, EGU/sec². JAR is already an EGU/sec² rate;
    /// fall back to the normal move acceleration when JAR is unset.
    pub(crate) fn jog_accel_egu(&self) -> f64 {
        if self.vel.jar > 0.0 {
            self.vel.jar
        } else {
            self.move_accel_egu()
        }
    }

    /// C load_pos (motorRecord.cc:3771-3817): calc and load a new raw
    /// position into the controller WITHOUT moving it. The drive triplet
    /// re-anchors (ldvl/lval/lrvl), the FOFF branch keeps either the
    /// user value (Variable: offset recomputed + limits retranslated)
    /// or the offset (Frozen: VAL retranslated), MIP becomes LOAD_P
    /// wholesale and DMOV pulses low (3802-3808). LOAD_POS is followed
    /// by GET_INFO, and the status callback completes
    /// the cycle (process 1405-1409: MIP_LOAD_P -> MIP_DONE, DMOV ->
    /// TRUE, no DLY and no retry evaluation).
    pub(crate) fn load_pos(&mut self, effects: &mut ProcessEffects) {
        let Some(position) = self.internal.asked.position() else {
            return;
        };
        let val = self.val_of(position);
        let Position { dial, frozen, .. } = position;
        // C 3782-3800: a frozen offset keeps OFF, a variable one VAL.
        let new_off = if frozen {
            self.pos.off
        } else if let Some(off) = coordinate::calc_offset(val, dial, self.conv.dir) {
            off
        } else {
            // A C defect not copied: C 3796-3798 stores a Variable offset that
            // is not finite. The redefinition is refused like a refused move
            // (2434-2452).
            self.refuse_move_restore_lasts();
            return;
        };
        let loaded = self.internal.loads.last().map(|load| load.to);
        let dval = loaded.unwrap_or(self.internal.ldvl);
        let sent = loaded.unwrap_or(self.internal.sent.to);
        let off = self.pos.off;
        let dol = self
            .closed_loop_dol_collection()
            .then_some(self.internal.dol_seen)
            .flatten();
        self.internal.asked.end();
        self.pos.dval = dial;
        self.internal.ldvl = dial;
        self.internal.sent = Sent::rested(dial);
        if frozen || val != self.pos.val {
            self.mark(m::VAL);
        }
        self.pos.val = val;
        self.internal.set_lval(val);
        if self.conv.mres != 0.0 {
            self.set_rval(coordinate::to_long(
                (self.pos.dval / self.conv.mres).round(),
            ));
        }
        self.internal.lrvl = self.pos.rval;
        if !frozen {
            self.pos.off = new_off;
            self.mark(m::OFF);
            self.set_userlimits();
        }
        // C load_pos (motorRecord.cc:3771-3817) marks M_RVAL/M_VAL/M_OFF/
        // M_MIP/M_DMOV but never recomputes or MARKs RBV: the readback is
        // left in the pre-LOAD_POS frame until the GET_INFO callback re-runs
        // process_motor_info (3717), which re-derives RBV from the fresh
        // DRBV and the new OFF. Recomputing RBV here would post it in the
        // new frame one poll early while DRBV is still the old readback.
        self.stat.mip = MipFlags::LOAD_P;
        self.mark(m::MIP);
        self.set_dmov(false);
        self.load_resolution(effects);
        let position = self.send_load(self.pos.dval, effects);
        if self.device_state.is_some() {
            self.internal.loads.push(PositionLoad {
                position,
                to: self.pos.dval,
                dval,
                sent,
                off,
                dol,
                sent_for: dol,
            });
        }
    }

    /// A pass sends one load: a position takes the place of the one the axis
    /// stands at. With both sent, a controller that refuses the first and takes
    /// the second would have it in counts of another resolution.
    fn send_load(&mut self, place: f64, effects: &mut ProcessEffects) -> f64 {
        let sent = LoadSent {
            place,
            mres: self.sent_in().mres,
            rep: self.pos.rep,
        };
        self.internal.load_sent = Some(sent);
        let position = sent.position();
        let load = |c: &MotorCommand| matches!(c, MotorCommand::SetPosition { .. });
        if let Some(place) = effects.commands.iter().position(load) {
            effects.commands.drain(place..=place + 1);
        }
        // C sends GET_INFO after LOAD_POS (motorRecord.cc:3814-3816).
        effects
            .commands
            .extend([MotorCommand::SetPosition { position }, MotorCommand::Poll]);
        position
    }

    /// A put that turns the axis (`dir`) or gives its place another user value
    /// (`val`) does so for the place a refused load goes back to as well.
    pub(super) fn reframe_loads(&mut self, dir: MotorDir, val: Option<f64>) {
        for load in &mut self.internal.loads {
            let user = coordinate::dial_to_user(load.dval, self.conv.dir, load.off);
            load.off = val.unwrap_or(user) - dir.sign() * load.dval;
            load.dol = val.or(load.dol);
        }
    }

    /// The controller never got the positions of `refused`: OFF and the drive
    /// fields are what they were, and a target written since, in a frame that
    /// never was, is given up. A position is not. C keeps the new OFF, and
    /// every later move goes to the wrong dial position. Returns whether there
    /// was one to undo: the load of the place changes nothing.
    pub(super) fn undo_loads(&mut self, refused: &[MotorCommand]) -> bool {
        let refused = refused.iter().rev().filter_map(|command| match command {
            MotorCommand::SetPosition { position } => Some(*position),
            _ => None,
        });
        // One the controller has got since is where it stands.
        let sent = self.internal.loads.iter().rev().map(|load| load.position);
        let count = sent.zip(refused).take_while(|(a, b)| a == b).count();
        if count == 0 {
            return false;
        }
        self.name_the_place();
        let keep = self.internal.loads.len() - count;
        let undone = self.internal.loads.split_off(keep);
        if let (Some(load), Some(newest)) = (undone.first(), undone.last()) {
            if self.pos.off != load.off {
                self.pos.off = load.off;
                self.mark(m::OFF);
            }
            let val = self.pos.val;
            let asked = self.internal.asked.get();
            self.beside_position(|rec| rec.set_last_target(load.dval));
            match asked {
                // DOL is read again.
                Some(Order::Target {
                    from: Drive::Dol, ..
                }) => {}
                Some(Order::Target {
                    mut dial,
                    from,
                    at_rest,
                    held,
                    again,
                }) => {
                    if from == Drive::Val {
                        self.pos.val = val;
                        dial = self.dial_of(from, val);
                    }
                    self.internal.asked.put(Order::Target {
                        dial,
                        from,
                        at_rest,
                        held,
                        again: if dial == self.internal.ldvl {
                            again
                        } else {
                            Again::No
                        },
                    });
                }
                Some(Order::Position(Position {
                    val: Some(val),
                    frozen: true,
                    ..
                })) => {
                    self.pos.dval = self.dial_of(Drive::Val, val);
                    self.internal.asked.put(Order::Position(Position {
                        dial: self.pos.dval,
                        val: Some(val),
                        frozen: true,
                    }));
                }
                _ => {}
            }
            self.internal.sent = Sent::rested(load.sent);
            self.internal.dol_refused = newest.dol;
            if self.internal.dol.map(|dol| dol.value) == newest.sent_for {
                self.internal.dol = None;
            }
        }
        self.set_userlimits();
        self.pos.rbv = coordinate::dial_to_user(self.pos.drbv, self.conv.dir, self.pos.off);
        self.mark(m::RBV);
        self.internal.pp = 1;
        true
    }

    /// C do_work resolution block (motorRecord.cc:1937-1991): a runtime
    /// MRES/ERES/UEIP change re-anchors the record. USE mode loads the
    /// controller position, in `load_place`; SET mode re-reads the controller
    /// (1981-1987) and owes the drive values the place at the new resolution.
    /// Runs ungated by stop_or_pause — a steady SPMG Stop/Pause does not
    /// suppress it in C.
    ///
    /// With an encoder present the ratio goes down ahead of the position
    /// (SET_ENC_RATIO, 1946-1980).
    pub(crate) fn dispatch_res_reanchor(&mut self, effects: &mut ProcessEffects) {
        if self.conv.set != 0 && self.conv.igset == 0 {
            self.take_counts(effects);
            return;
        }
        if self
            .internal
            .other_counts
            .is_some_and(|c| c.loading.is_some())
        {
            self.await_load();
            effects.commands.push(MotorCommand::Poll);
        }
    }

    /// Whether a new resolution was put since the last pass. Taken ahead of
    /// all else in a pass, the callback block's too: left to a later one, it
    /// would end that one (C 1991).
    pub(super) fn take_resolution(&mut self) -> bool {
        let put = std::mem::take(&mut self.internal.res_reanchor);
        if put {
            self.defend_resolution();
            self.count_rval();
        }
        put
    }

    /// C 1950-1959: defend the ratio math against MRES ~ 0 and an unset ERES;
    /// 1972-1973: make sure the retry deadband is achievable.
    fn defend_resolution(&mut self) {
        if self.stat.msta.contains(MstaFlags::ENCODER_PRESENT) {
            if self.conv.mres.abs() < 1e-9 {
                self.conv.mres = 1.0;
            }
            if self.conv.eres == 0.0 {
                self.conv.eres = self.conv.mres;
            }
        }
        self.enforce_min_retry_deadband();
    }

    fn send_encoder_ratio(&self, effects: &mut ProcessEffects) {
        if !self.stat.msta.contains(MstaFlags::ENCODER_PRESENT) {
            return;
        }
        // C 1961-1964: the ratio as encoder pulses over motor pulses
        // of one scaled count, divided in devMotorAsyn build_trans.
        let (mres, eres) = (self.conv.mres, self.conv.eres);
        let mut m = 10_000_000.0_f64;
        while m > 1.0 && ((m / eres).abs() > 1e6 || (m / mres).abs() > 1e6) {
            m /= 10.0;
        }
        effects.commands.push(MotorCommand::SetEncoderRatio {
            pulses: [m / eres, m / mres],
        });
    }

    /// What waits was meant in the counts SET mode gives another worth. C drops
    /// it with the place it then takes for the target (1981-1987, 827-849), but
    /// for a VAL it goes on to (1384) and for what a motion leaves to its end;
    /// a disabled record's with the load SET then no longer holds up (1989).
    pub(super) fn end_target_of_old_counts(&mut self) {
        let Some(Order::Target { from, held, .. }) = self.internal.asked.get() else {
            return;
        };
        let mip = self.stat.mip;
        let by_val = matches!(from, Drive::Val | Drive::Dol);
        let kept = if mip.intersects(MipFlags::STOP | MipFlags::JOG_STOP) {
            false
        } else if !self.stands() {
            true
        } else if self.internal.in_flight == InFlight::Load {
            by_val
        } else if self.internal.disabled {
            false
        } else {
            by_val || !held || mip.contains(MipFlags::DELAY_REQ)
        };
        if self.end_recalibrated(kept) {
            self.leave_for_place();
        }
    }

    /// C goes on from what it holds with a new OFF or DIR: DVAL for a VAL no
    /// pass has seen, as on a disabled record (2786-2793), and LDVL at the end
    /// of a motion (2206-2226). At rest it goes to the target but with a frozen
    /// offset, where it loads it (2257-2263), and so for what a Pause holds. The
    /// axis ends where it was going, or where a stop leaves it.
    pub(super) fn end_target_of_old_frame(&mut self) {
        let Some(Order::Target { from, dial, .. }) = self.internal.asked.get() else {
            return;
        };
        let kept = if self.internal.disabled {
            !matches!(from, Drive::Val | Drive::Dol) || self.pos.dval == dial
        } else {
            !self.can_accept_command() || self.stands() && !self.conv.foff.is_frozen()
        };
        if self.end_recalibrated(kept) {
            if self.stat.mip.contains(MipFlags::STOP) {
                self.leave_for_place();
            } else {
                self.set_last_target(self.internal.ldvl);
            }
        }
    }

    /// The one end of a target by a recalibration, in SET mode and open loop.
    fn end_recalibrated(&mut self, kept: bool) -> bool {
        let ends = !kept && self.in_set_mode() && self.links.omsl != 1;
        if ends {
            self.internal.asked.end();
        }
        ends
    }

    /// The controller's counts are right, whatever they are worth now.
    fn take_counts(&mut self, effects: &mut ProcessEffects) {
        self.send_encoder_ratio(effects);
        self.count_as_shown();
        self.refresh_readback();
        // C 1983 by way of postProcess (827-849): as at the end of a stop, but
        // not of one a Pause sent, which would drop what is put behind it.
        // A move ends with its settle delay: the retry test is still to come.
        let goes_on = self.stat.mip.intersects(MipFlags::ON_TARGET)
            && (self.settles() || self.timing.dly > 0.0 || !self.motion_is_over());
        if self.links.omsl != 1 {
            // As plan_absolute_move, which this pass does not get to.
            let meets_set = self.in_set_mode() && !self.loads_position();
            if meets_set && self.target_waits() && self.can_accept_command() {
                self.stay_in_set_mode();
            }
            if !goes_on {
                self.leave_for_place();
            }
        }
        effects.commands.push(MotorCommand::Poll);
    }

    /// A position goes to the controller, in the record's resolution.
    fn load_resolution(&mut self, effects: &mut ProcessEffects) {
        if let Some(counts) = self.internal.other_counts {
            self.send_encoder_ratio(effects);
            let loading = Some(Loading {
                taken: self.resolution(),
                refused: counts.now,
            });
            self.internal.other_counts = Some(OtherCounts { loading, ..counts });
        }
    }

    /// The controller comes to count in the record's resolution once the axis
    /// is at rest: its position is loaded as the place it stands at. C loads
    /// DVAL and at once (1988-1989), also when that is a target the axis has
    /// not reached. Whether the pass is to wait: DMOV is 0 until the load, this
    /// one or one on its way, is answered.
    pub(super) fn load_place(&mut self, effects: &mut ProcessEffects) -> bool {
        let Some(counts) = &self.internal.other_counts else {
            return false;
        };
        let unread = self.use_relative_moves() && self.readback_fails();
        if counts.loading.is_some() {
            return true;
        }
        let refused = self.internal.load_refused();
        let down = self.stat.msta.contains(MstaFlags::COMM_ERR) || self.comm_alarm_refuses();
        if refused || !self.at_rest() || unread || down {
            return false;
        }
        let place = self.stands_at();
        if !self.load_admissible(place) {
            self.take_counts(effects);
            return true;
        }
        self.load_resolution(effects);
        // C load_pos posts these unchanged too (3791, 3803).
        self.mark(if self.conv.foff.is_frozen() {
            m::VAL
        } else {
            m::OFF
        });
        self.await_load();
        self.send_load(place, effects);
        true
    }

    /// DMOV is 0 until the load is answered.
    fn await_load(&mut self) {
        if self.stat.dmov != 0 {
            if self.stat.mip.is_empty() || self.stat.mip == MipFlags::STOP {
                self.stat.mip = MipFlags::LOAD_P;
                self.mark(m::MIP);
            }
            self.set_dmov(false);
        }
    }

    /// C set_userlimits (motorRecord.cc:4334-4348): translate the dial
    /// limits to user limits through DIR/OFF. Single owner — called
    /// wherever OFF or the dial pair changes (offset redefinition, DIR
    /// flip, limit writes, MRES rescale, load_pos Variable leg).
    pub(crate) fn set_userlimits(&mut self) {
        let (hlm, llm) = coordinate::dial_limits_to_user(
            self.limits.dhlm,
            self.limits.dllm,
            self.conv.dir,
            self.pos.off,
        );
        self.limits.hlm = hlm;
        self.limits.llm = llm;
        self.mark(m::HLM | m::LLM);
    }

    /// A put of `value` to `field`, ahead of its store. The number the field
    /// shows already is a put like any other: whether what is under way serves
    /// it is for [`Self::collect_put`] to say.
    pub(super) fn ask(&mut self, field: Drive, value: f64) {
        if !self.closed_loop_dol_collection() {
            self.drop_relatives();
        }
        let waits = self.leave_other_kind();
        self.note(field, value, waits);
    }

    /// The one way a value comes to wait for do_work, in the place of what
    /// `waits` ([`Self::leave_other_kind`]).
    fn note(&mut self, field: Drive, value: f64, waits: Option<Order>) {
        let dial = self.dial_of(field, value);
        let frozen = self.conv.foff.is_frozen();
        let by_val = matches!(field, Drive::Val | Drive::Dol);
        let position = match waits {
            Some(Order::Position(position)) => Some(position),
            _ => None,
        };
        let order = if !self.in_set_mode() {
            self.target_put(dial, field, waits)
        } else if by_val && !frozen && !(self.settled() && value == self.internal.lval) {
            Order::Name {
                val: value,
                waits: position,
            }
        } else {
            let val = if by_val {
                Some(value)
            } else {
                position
                    .filter(|p| !p.frozen && !frozen)
                    .and_then(|p| p.val)
            };
            Order::Position(Position { dial, val, frozen })
        };
        self.internal.asked.put(order);
    }

    fn target_put(&self, dial: f64, from: Drive, waits: Option<Order>) -> Order {
        let goes = match self.internal.sent.phase {
            Phase::Running => true,
            Phase::GivenUp if self.stat.mip.contains(MipFlags::STOP) => true,
            _ => self.settles(),
        };
        let again = match waits {
            None => Again::OnTheWay,
            Some(Order::Target { again, .. }) => again,
            Some(_) => Again::No,
        };
        let again = match again {
            _ if dial != self.internal.ldvl => Again::No,
            Again::OnTheWay if !goes || !self.can_accept_command() => Again::AtRest,
            again => again,
        };
        Order::Target {
            dial,
            from,
            at_rest: self.motion_ended(),
            held: !self.can_accept_command(),
            again,
        }
    }

    /// Whether what is put now is an order the end of the last motion leaves. A
    /// STUP answer may show MOVN 0 with that end still to come; a load is sent
    /// only behind it.
    fn motion_ended(&self) -> bool {
        let runs = Self::MIP_JOG | MipFlags::JOG_STOP | MipFlags::STOP;
        self.stands()
            && (self.internal.in_flight == InFlight::Load || !self.stat.mip.intersects(runs))
    }

    fn val_of(&self, position: Position) -> f64 {
        let Position { dial, val, frozen } = position;
        val.unwrap_or(if frozen {
            coordinate::dial_to_user(dial, self.conv.dir, self.pos.off)
        } else {
            self.pos.val
        })
    }

    fn nothing_waits(&self) -> bool {
        self.internal.asked.is_none() && self.internal.asked.admitted().is_none()
    }

    /// At rest at the last target, with nothing waiting.
    fn settled(&self) -> bool {
        self.at_rest() && self.nothing_waits() && self.internal.sent.phase == Phase::Rested
    }

    /// A value that is DVAL's in its own field is no other dial value, though it
    /// may not convert back to the same one.
    fn dial_of(&self, field: Drive, value: f64) -> f64 {
        let (dir, off) = (self.conv.dir, self.pos.off);
        match field {
            Drive::Dval => value,
            Drive::Val | Drive::Dol => {
                if value == coordinate::dial_to_user(self.pos.dval, dir, off) {
                    self.pos.dval
                } else {
                    coordinate::user_to_dial(value, dir, off)
                }
            }
            Drive::Rval => {
                let steps = coordinate::to_long(value);
                if steps == self.target_rval() {
                    self.pos.dval
                } else {
                    coordinate::raw_to_dial(steps, self.conv.mres)
                }
            }
        }
    }

    /// What a stop, the end of a motion or a refusal stores is not for a
    /// position that waits for the axis to rest: C has loaded it by then (2257).
    pub(super) fn beside_position<T>(&mut self, store: impl FnOnce(&mut Self) -> T) -> T {
        if self.loads_position() {
            self.collect_put();
        }
        let Some(waits) = self.internal.asked.position() else {
            return store(self);
        };
        let position = self.internal.asked.set_aside();
        self.pos.dval = self.internal.ldvl;
        let stored = store(self);
        self.internal.asked = position;
        self.pos.dval = waits.dial;
        self.pos.val = self.val_of(waits);
        stored
    }

    /// An OFF or DIR put is newer than the VAL a position was put with.
    pub(super) fn reframe_position(&mut self) {
        if let Some(position) = self.internal.asked.position() {
            self.internal.asked.put(Order::Position(Position {
                val: (!position.frozen).then_some(self.pos.val),
                ..position
            }));
        }
    }

    /// Ahead of the store of a put: a position counts from where the axis is,
    /// not from a target that waits, nor a target from a position. Returns what
    /// waited, ended here or not.
    fn leave_other_kind(&mut self) -> Option<Order> {
        self.name_the_place();
        let waits = self.internal.asked.get();
        if self.target_waits() && self.loads_position() != self.in_set_mode() {
            self.set_last_target(self.internal.ldvl);
        }
        waits
    }

    /// A restore has changed `field`. Which field gives the target is asked
    /// only by the pass, as OMSL may come later in the file; so a target or a
    /// position that waits in DVAL is kept for a closed loop.
    pub(super) fn ask_restored(&mut self, field: fn(&mut Restored) -> &mut bool) {
        let mut changed = match self.internal.asked.get() {
            Some(Order::Restored(changed)) => changed,
            _ => Restored {
                dval: !self.target_given_by(&[Drive::Val, Drive::Rval, Drive::Dol])
                    && self.internal.asked.dial() == Some(self.pos.dval),
                ..Restored::default()
            },
        };
        *field(&mut changed) = true;
        self.internal.asked.put(Order::Restored(changed));
        self.restored_in();
    }

    /// SET and FOFF may come later in the file than the drive fields too.
    pub(super) fn restored_in(&mut self) {
        if let Some(Order::Restored(changed)) = self.internal.asked.get() {
            self.internal.asked.put(Order::Restored(Restored {
                set: self.in_set_mode(),
                frozen: self.conv.foff.is_frozen(),
                ..changed
            }));
        }
    }

    /// C's order: RVAL goes into DVAL, and VAL ahead of both (2196-2204). A
    /// closed loop reads DVAL alone.
    fn choose_restored(&mut self) {
        if let Some(Order::Restored(changed)) = self.internal.asked.get() {
            self.internal.asked.end();
            self.choose(changed);
        }
    }

    fn choose(&mut self, changed: Restored) {
        let Restored {
            val,
            dval,
            rval,
            set,
            frozen,
        } = changed;
        let led = self.closed_loop_dol_collection();
        if led && !dval {
            self.set_last_target(self.internal.ldvl);
            return;
        }
        if rval && !led {
            self.pos.dval = self.dial_of(Drive::Rval, f64::from(self.pos.rval));
        }
        let by_val = val && !led;
        let dial = if by_val {
            self.dial_of(Drive::Val, self.pos.val)
        } else {
            self.pos.dval
        };
        let from = if by_val { Drive::Val } else { Drive::Dval };
        self.internal.asked.put(if !set {
            self.target_put(dial, from, self.internal.asked.get())
        } else if by_val && !frozen {
            Order::Name {
                val: self.pos.val,
                waits: (dval || rval).then_some(Position {
                    dial: self.pos.dval,
                    val: None,
                    frozen,
                }),
            }
        } else {
            Order::Position(Position {
                dial,
                val: by_val.then_some(self.pos.val),
                frozen,
            })
        });
    }

    /// The relative puts no pass has served yet.
    fn drop_relatives(&mut self) {
        self.release_tweaks();
        if self.pos.rlv != self.internal.lrlv {
            self.consume_rlv();
        }
    }

    /// C's question (2196-2204), for a field no put has stored.
    fn note_raw_write(&mut self, src: CommandSource) {
        use CommandSource::{Dval, Rval, Set, Spmg, Val};
        let waits = self.internal.asked.get();
        if waits.is_none() && matches!(src, Val | Set) && self.pos.val != self.internal.lval {
            self.note(Drive::Val, self.pos.val, waits);
        } else if waits.is_none()
            && matches!(src, Rval | Set)
            && self.pos.rval != self.internal.lrvl
        {
            self.note(Drive::Rval, f64::from(self.pos.rval), waits);
        } else if matches!(waits, None | Some(Order::Target { .. }))
            && matches!(src, Val | Dval | Set | Spmg)
            && self.pos.dval != self.internal.ldvl
            && Some(self.pos.dval) != self.internal.asked.dial()
        {
            self.note(Drive::Dval, self.pos.dval, waits);
        }
    }

    /// C do_work's collection of the drive fields (2163-2235). Whether VAL
    /// named the place and that was all, which ends the pass ahead of the Stop
    /// and Pause return.
    fn collect(&mut self) -> bool {
        self.fold_relatives();
        self.mark_val_collected();
        if !self.target_waits() {
            return false;
        }
        let named = matches!(self.internal.asked.get(), Some(Order::Name { .. }));
        self.collect_put();
        if !named || self.loads_position() {
            return false;
        }
        // C 2206-2226, with DMOV 1 for a motion under way too.
        self.mark(m::MIP | m::DMOV);
        if self.motion_is_over() {
            self.end_dwell();
            self.internal.sent.rest();
            self.stat.mip = MipFlags::empty();
            self.set_dmov(true);
        }
        true
    }

    /// What waits is shown in DVAL. It is served by the command under way that
    /// answers for it: a move to that target, the load of that position, a home
    /// for the target the record stood at.
    pub(super) fn collect_put(&mut self) {
        self.choose_restored();
        self.name_the_place();
        let Some(dial) = self.internal.asked.dial().filter(|_| self.target_waits()) else {
            return;
        };
        if !self.show_put(dial) {
            return;
        }
        let mip = self.stat.mip;
        let served = if let Some(position) = self.internal.asked.position() {
            let val = self.val_of(position);
            let raw = self.raw_position(dial);
            let last = self.internal.loads.last();
            let same = mip.contains(MipFlags::LOAD_P)
                && last.is_some_and(|load| load.position == raw)
                && (position.frozen
                    || coordinate::calc_offset(val, dial, self.conv.dir) == Some(self.pos.off));
            if same {
                self.pos.val = val;
                self.internal.set_lval(val);
                self.set_rval(self.target_rval());
            }
            same
        } else {
            self.restate_target();
            // It has been shown at rest since that move went out: only the next
            // status tells whether it is on its way.
            let ended = self.internal.sent.phase == Phase::Running && self.stands();
            let homes = mip.intersects(MipFlags::HOMF | MipFlags::HOMR);
            match self.internal.asked.get() {
                Some(Order::Target { again, .. }) if homes && again != Again::No => true,
                Some(Order::Target { at_rest: true, .. }) if ended => false,
                _ => self.internal.sent == Sent::running(dial),
            }
        };
        if served {
            self.internal.asked.end();
        }
    }

    /// Whether it is the last one.
    fn show_put(&mut self, dial: f64) -> bool {
        let back = dial == self.internal.ldvl;
        if self.pos.dval != dial {
            self.pos.dval = dial;
            if back {
                self.mark(m::VAL | m::DVAL);
            }
        }
        back
    }

    fn serve_target(&mut self, dial: f64) {
        self.show_put(dial);
        self.restate_target();
        self.internal.asked.end();
    }

    /// A target put again while the axis stood is served by the move that a
    /// status now shows under way.
    pub(super) fn show_running(&mut self) {
        if matches!(
            self.internal.asked.get(),
            Some(Order::Target { at_rest: true, .. })
        ) {
            self.collect_put();
        }
    }

    /// A motion that ends, wherever it does, takes its target with it, put again
    /// in the settle delay: the DMOV 1 that comes answers that put too.
    pub(super) fn end_put_again(&mut self) -> bool {
        let Sent { to, phase } = self.internal.sent;
        let ended = matches!(phase, Phase::Rested | Phase::Paused | Phase::GivenUp);
        let again = matches!(
            self.internal.asked.get(),
            Some(Order::Target { again: Again::OnTheWay, dial, .. }) if dial == to
        );
        if ended && again {
            self.serve_target(to);
        }
        ended && again
    }

    /// The end of a motion. The target it was sent to, put again ahead of that,
    /// is no new one.
    pub(super) fn end_running(&mut self) {
        let last = self.internal.ldvl;
        let ahead = matches!(
            self.internal.asked.get(),
            Some(Order::Target { at_rest: false, .. })
        );
        if ahead && self.internal.sent == Sent::running(last) {
            self.fold_relatives();
            if self.internal.asked.dial() == Some(last) {
                self.serve_target(last);
            }
        }
        let slowed_down = self.internal.sent.phase == Phase::Refused && !self.settles();
        if slowed_down && !self.closed_loop_dol_collection() {
            self.internal.sent.phase = Phase::Left;
        }
        self.internal.sent.rest();
    }

    /// VAL put in SET mode with a variable offset (2206-2227): it names the
    /// position that waits, else the target the axis is going to or the position
    /// being loaded, else where the axis is. The dial value stays, and nothing
    /// goes to the controller. C takes DVAL for the place, which a target given
    /// up may still stand in.
    fn name_the_place(&mut self) {
        if let Some(Order::Name { val, waits }) = self.internal.asked.get() {
            self.internal.asked.end();
            self.name_place(val, waits);
        }
    }

    fn name_place(&mut self, val: f64, waits: Option<Position>) {
        if let Some(position) = waits {
            self.internal.asked.put(Order::Position(position));
        } else {
            if matches!(
                self.internal.sent.phase,
                Phase::Refused | Phase::Dropped | Phase::Barred
            ) {
                self.take_place();
            }
            self.leave_paused_target();
            if self.at_rest() {
                self.settle_place();
            }
        }
        let place = match waits {
            Some(position) => position.dial,
            None => {
                let Sent { to, phase } = self.internal.sent;
                let goes_on =
                    phase == Phase::Running || phase == Phase::Rested && self.leg_to_come();
                if goes_on || !self.at_rest() {
                    let place = match self.internal.loads.last() {
                        _ if goes_on => to,
                        Some(load) => load.to,
                        None if self.stat.movn == 0 => self.stands_at(),
                        None => self.pos.drbv,
                    };
                    self.set_last_target(place);
                }
                // The place it slows down to is not taken, or DOL's value would
                // be an order to go back.
                if self.closed_loop_dol_collection()
                    && !self.at_rest()
                    && self.internal.sent.phase == Phase::Left
                {
                    self.internal.sent.phase = Phase::Refused;
                }
                self.pos.dval
            }
        };
        // A C defect not copied: C 2215 stores the offset unchecked, so
        // a NaN or infinite VAL, RLV, TWV or DOL makes OFF, RBV and the
        // user limits non-finite, and every later VAL a NaN DVAL (the
        // oracle on motorSim). The redefinition is refused like a
        // refused move (2434-2452).
        let Some(off) = coordinate::calc_offset(val, place, self.conv.dir) else {
            self.beside_position(Self::refuse_move_restore_lasts);
            return;
        };
        self.pos.val = val;
        self.set_rval(self.target_rval());
        self.pos.off = off;
        self.reframe_loads(self.conv.dir, Some(val));
        self.set_userlimits();
        self.pos.rbv = coordinate::dial_to_user(self.pos.drbv, self.conv.dir, self.pos.off);
        self.internal.set_lval(val);
        if let Some(position) = waits {
            self.internal.asked.put(Order::Position(Position {
                val: Some(val),
                frozen: false,
                ..position
            }));
        }
        self.mark(m::VAL | m::OFF | m::RBV);
    }

    fn fold_rlv(&mut self) {
        // #231: LOAD_POS blocked — refuse the Frozen-leg
        // redefinition the fold would make; consume the RLV.
        if field_access::check_loadpos(self, "VAL").is_ok() {
            self.ask_beside(self.pos.rlv);
        }
        self.consume_rlv();
    }

    fn consume_rlv(&mut self) {
        self.pos.rlv = 0.0;
        self.mark(m::RLV);
        self.internal.lrlv = self.pos.rlv;
    }

    /// A relative put counts from the target put last.
    fn ask_beside(&mut self, delta: f64) {
        let shown = self.pos.val;
        self.leave_other_kind();
        self.collect_put();
        if let Some(position) = self.internal.asked.position() {
            self.pos.val = self.val_of(position);
        } else if self.target_given_by(&[Drive::Dval, Drive::Rval]) {
            self.pos.val = coordinate::dial_to_user(self.pos.dval, self.conv.dir, self.pos.off);
        }
        let val = self.pos.val + delta;
        if val != self.pos.val || self.internal.asked.is_some() {
            self.note(Drive::Val, val, self.internal.asked.get());
        }
        self.pos.val = val;
        // LVAL may be the same.
        if val != shown {
            self.mark(m::VAL);
        }
    }

    /// C 2294-2305: the collection does not know which field moved DVAL, so
    /// VAL and RVAL are re-derived from it. What a client saw of a target that
    /// was replaced is marked too.
    fn derive_from_dval(&mut self) {
        self.show_target(self.steps_of(self.pos.dval).unwrap_or(self.pos.rval));
    }

    /// As `collect_dol` asks it, but a LVAL a DIR put left in the old frame is
    /// not the last target's.
    pub(super) fn dol_is_last_target(&self) -> bool {
        self.internal.dol.is_some_and(|dol| {
            let (dial, last) = (self.dial_of(Drive::Dol, dol.value), self.internal.ldvl);
            let half_step = self.conv.mres.abs() / 2.0;
            dial == last || dol.value == self.internal.lval && (dial - last).abs() <= half_step
        })
    }

    /// DOL's value at `order` is one to serve now: the record is done, nobody
    /// else's target stands in it, and a command would reach the device.
    fn refused_value_is_due(&self, order: DolOrder) -> bool {
        order == DolOrder::Refused
            && self.stat.dmov != 0
            && !self.target_waits()
            && !self.internal.away
    }

    fn steps_of(&self, dial: f64) -> Option<i32> {
        let mres = self.conv.mres;
        (mres != 0.0).then(|| coordinate::to_long((dial / mres).round()))
    }

    /// RVAL and LRVL in steps of the present MRES. A restored RVAL counts in them
    /// already.
    fn count_rval(&mut self) {
        let dial = self.internal.asked.dial().unwrap_or(self.pos.dval);
        let (Some(rval), Some(lrvl)) = (self.steps_of(dial), self.steps_of(self.internal.ldvl))
        else {
            return;
        };
        let restored = self.internal.asked.get();
        if !matches!(restored, Some(Order::Restored(Restored { rval: true, .. }))) {
            self.set_rval(rval);
        }
        self.internal.lrvl = lrvl;
    }

    fn show_target(&mut self, rval: i32) {
        let val = coordinate::dial_to_user(self.pos.dval, self.conv.dir, self.pos.off);
        if val != self.pos.val || val != self.internal.lval {
            self.mark(m::VAL);
        }
        self.pos.val = val;
        if rval != self.internal.lrvl {
            self.mark(m::RVAL);
        }
        self.set_rval(rval);
    }

    pub(super) fn set_rval(&mut self, rval: i32) {
        if rval != self.pos.rval {
            self.mark(m::RVAL);
        }
        self.pos.rval = rval;
    }

    /// A target nothing was sent for, in whichever field, does not start by
    /// itself later. Returns whether it is the last target now.
    pub(super) fn give_up_waiting_target(&mut self) -> bool {
        self.collect();
        self.settle_target()
    }

    /// C: use_rel = rtry != 0 && rmod != InPosition && (ueip || urip)
    pub(crate) fn use_relative_moves(&self) -> bool {
        self.retry.rtry != 0
            && self.retry.rmod != RetryMode::IN_POSITION
            && (self.conv.ueip != 0 || self.conv.urip != 0)
    }

    /// Check if move is in the preferred direction (same as BDST sign).
    /// C: when use_rel=false, compares dval vs currpos (previous target).
    ///    when use_rel=true, compares diff (dval - drbv) vs 0.
    fn is_preferred_direction(&self, dval: f64, drbv: f64) -> bool {
        // C preferred_dir (motorRecord.cc:2391-2395):
        //   ((use_rel == false) && ((dval > ldvl) == (bdst > 0))) ||
        //   ((use_rel == true)  && ((diff > 0)    == (bdst > 0)))
        // Strict comparisons, no equality slack: a retry (dval == ldvl)
        // with BDST > 0 is NON-preferred, which is what makes C retries
        // re-run the backlash correction.
        //
        // The backlash is taken up only where both the axis and the target it
        // was sent to lie behind DVAL: on a first leg, or given up on the way
        // back, it came from the other side.
        let up = self.retry.bdst > 0.0;
        if self.use_relative_moves() {
            (dval - drbv > 0.0) == up
        } else {
            [self.place(), self.internal.sent.to]
                .iter()
                .all(|&from| (dval > from) == up)
        }
    }

    /// C `enforceMinRetryDeadband` (motorRecord.cc:557): RDBD must be at
    /// least |MRES|. C calls this at init, every do_work pass, and on RDBD/
    /// MRES change. Without it RDBD stays at its 0.0 default and retry never
    /// fires (and MISS never latches), since retry is gated on RDBD > 0.
    pub(crate) fn enforce_min_retry_deadband(&mut self) {
        let min_rdbd = self.conv.mres.abs();
        if self.retry.rdbd < min_rdbd {
            self.retry.rdbd = min_rdbd;
            self.internal.put_posted |= m::POST_RDBD;
        }
    }

    /// Whether do_work reaches its sections and move block: no pending
    /// stop for its top block (1854-1907) and no Stop/Pause (2237).
    pub fn can_accept_command(&self) -> bool {
        self.ctrl.stop == 0 && !matches!(self.ctrl.spmg, SpmgMode::STOP | SpmgMode::PAUSE)
    }

    /// C clear_buttons (motorRecord.cc:4386-4408): release all four
    /// latched motion buttons (JOGF/JOGR/HOMF/HOMR).
    pub(crate) fn clear_buttons(&mut self) {
        let mut released = 0;
        for (button, bit) in [
            (&mut self.ctrl.jogf, m::JOGF),
            (&mut self.ctrl.jogr, m::JOGR),
            (&mut self.ctrl.homf, m::HOMF),
            (&mut self.ctrl.homr, m::HOMR),
        ] {
            if std::mem::take(button) != 0 {
                released |= bit;
            }
        }
        self.mark(released);
    }

    /// C SYNC apply (motorRecord.cc:2540-2544): `else if (sync != 0 &&
    /// mip == MIP_DONE)` at the end of the do_work dispatch chain — the
    /// latched SYNC consumes only on a pass that dispatched nothing, with
    /// the record idle and done. SPMG Stop/Pause never reaches the chain
    /// end (the stop_or_pause return at 2237 precedes it), so the latch
    /// survives a pause and applies on Go. Returns true when it applied.
    fn apply_latent_sync(&mut self) -> bool {
        if self.internal.sync == 0 {
            return false;
        }
        std::hint::cold_path();
        if !self.stat.mip.is_empty() || self.stat.dmov == 0 || !self.can_accept_command() {
            return false;
        }
        self.internal.sync = 0;
        self.internal.put_posted |= m::POST_SYNC;
        self.sync_target_position();
        true
    }

    /// Whether a velocity jog in the requested direction would push past a
    /// soft limit in user coordinates. C: `9e5b5432` PR #99.
    fn jog_violates_soft_limit(&self, forward: bool) -> bool {
        // C 2085-2086: soft limits disabled when DHLM == DLLM == 0.0 —
        // the DIAL pair, like the move-block gate (a nonzero OFF leaves
        // the user pair offset, so HLM == LLM == 0.0 is the wrong test).
        if self.limits.dhlm == self.limits.dllm && self.limits.dllm == 0.0 {
            return false;
        }
        // C 2089: inverted limits always refuse.
        if self.limits.dllm > self.limits.dhlm {
            return true;
        }
        // C 2087-2088: USER frame, strict compare, one JVEL of margin —
        // a jog must have room to decelerate before the limit.
        if forward {
            self.pos.val > self.limits.hlm - self.vel.jvel
        } else {
            self.pos.val < self.limits.llm + self.vel.jvel
        }
    }

    /// Process the motor record (called by EPICS record support).
    pub fn do_process(&mut self) -> ProcessEffects {
        let taken = match self.pending_event.take() {
            Some(event) => self.take_event(event),
            None => Taken::Nothing,
        };
        self.process_event(taken)
    }

    pub(super) fn process_event(&mut self, taken: Taken) -> ProcessEffects {
        // C: do_work calls enforceMinRetryDeadband every pass.
        self.enforce_min_retry_deadband();

        // STUP protocol. C do_work top (1817-1830): STUP=ON transitions to
        // BUSY and fires GET_INFO, then *continues* the pass — it does not
        // early-return — so a user write or device update arriving in the
        // same cycle is not dropped. The data callback returns BUSY to OFF
        // (process_exit 1498-1502, `after_outputs`).
        let stup_fired = self.stat.stup == 1 && self.request_get_info();
        let mut effects = self.do_process_inner(taken);
        let asks = |c: &MotorCommand| matches!(c, MotorCommand::Poll);
        let begins = |c: &MotorCommand| c.in_flight() == InFlight::Motion;
        if effects.commands.iter().any(asks) && effects.commands.iter().any(begins) {
            // Read ahead of the motion, a status at rest would end it.
            effects.commands.retain(|c| !asks(c));
        }
        if stup_fired {
            // Sent before the rest of the pass, as C's do_work top does.
            effects.commands.insert(0, MotorCommand::Poll);
        }
        effects
    }

    /// Whether `build_trans` would queue a GET_INFO: it returns ERROR with
    /// no device or no card (devESP300.cc:182-184), or, devMotorAsyn's, with
    /// the record in COMM_ALARM (devMotorAsyn.c:530-532).
    fn can_get_info(&self) -> bool {
        self.port.as_ref().is_none_or(|port| port.builds())
            && self.device_state.is_some()
            && !self.comm_alarm_refuses()
    }

    fn comm_alarm_refuses(&self) -> bool {
        self.internal.comm_alarm
            && self
                .device_state
                .as_ref()
                .is_some_and(|state| !state.lock().is_ok_and(|ds| !ds.refuses_in_comm_alarm()))
    }

    /// C's STUP GET_INFO, both sites (1821-1830, 2550-2559): STUP goes BUSY
    /// and is marked; a `build_trans` refusal returns it to OFF under the
    /// mark, so monitor() posts the OFF (3630), and no BUSY is left for a
    /// callback that never comes to clear. Returns whether it was sent.
    fn request_get_info(&mut self) -> bool {
        let sent = self.can_get_info();
        self.stat.stup = if sent { 2 } else { 0 };
        self.mark(m::STUP);
        sent
    }

    fn do_process_inner(&mut self, taken: Taken) -> ProcessEffects {
        // C process() 1276-1293: what update_values read, or a settle
        // delay's ACK, makes this a CALLBACK_DATA pass whether or not a
        // put processed the record; a put that rode it gets do_work at the
        // callback block's exit (callback_do_work).
        match taken {
            Taken::Put(cmd_src) => self.serve_put(cmd_src),
            Taken::Status { awaited } => {
                self.process_motor_info_fields(false);
                // C 1345: the callback acknowledging a BUSY STUP skips
                // the motor-stopped branch — it is the GET_INFO
                // response, not a motion completion. The moving branch
                // already ran via process_motor_info (poll-time NTM
                // lives in check_completion's still-moving path, which
                // C also runs: the gate only covers the stopped case),
                // and the next poll evaluates completion. An awaited answer
                // is that poll.
                let ended = self.end_answered();
                let answered = self.internal.stup_ack && self.stat.movn == 0 && !awaited;
                if ended || answered {
                    let mut effects = ProcessEffects::default();
                    self.recompute_lvio_during_motion();
                    self.callback_do_work(&mut effects);
                    return effects;
                }
                self.check_completion()
            }
            Taken::DelayExpired { with_status } => {
                // The callback block reads the status before the delay's ACK
                // (C 1299, 1416).
                if with_status {
                    self.process_motor_info_fields(false);
                    if self.end_answered() {
                        let mut effects = ProcessEffects::default();
                        self.recompute_lvio_during_motion();
                        self.callback_do_work(&mut effects);
                        return effects;
                    }
                }
                // C callbackFunc (motorRecord.cc:460-480): only a still-armed
                // DELAY_REQ turns into ACK, plus the GET_INFO-equivalent
                // status refresh.
                let mut effects = ProcessEffects::default();
                // Unmarked: MIP posts when the GET_INFO pass ends the wait
                // (1429-1430).
                if self.stat.mip.contains(MipFlags::DELAY_REQ) {
                    self.stat.mip.remove(MipFlags::DELAY_REQ);
                    self.stat.mip.insert(MipFlags::DELAY_ACK);
                    effects.commands.push(MotorCommand::Poll);
                    // C 1416-1426: the ACK pass leaves through process_exit;
                    // a put that rode it waits for the next pass.
                    effects.process_exit = true;
                }
                effects
            }
            Taken::Nothing if self.stat.mip.contains(MipFlags::DELAY_ACK) => {
                // A DELAY_ACK enters the callback block on any pass (C
                // 1280), so the pass after the ACK pass ends the wait
                // whatever processed the record.
                self.check_completion()
            }
            Taken::Nothing => {
                let mut effects = ProcessEffects::default();
                self.recompute_lvio_during_motion();
                self.do_work(&mut effects, ProcReason::NothingDone);
                effects
            }
        }
    }

    /// do_work at a callback-block exit, behind C's gate (1487-1492). A put
    /// the gate holds back runs on the callback's own NOTHING_DONE pass.
    pub(super) fn callback_do_work(&mut self, effects: &mut ProcessEffects) {
        // C's terms reordered: they are pure, and dmov alone settles an
        // idle callback.
        if self.stat.dmov != 0
            || self.ctrl.stop != 0
            || matches!(self.ctrl.spmg, SpmgMode::STOP | SpmgMode::PAUSE)
            || self.stat.mip.contains(MipFlags::RETRY)
        {
            self.do_work(effects, ProcReason::CallbackData);
        }
    }
}
