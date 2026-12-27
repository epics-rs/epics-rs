use super::*;

/// How a callback pass leaves C process()'s stopped block (1345-1457).
#[derive(Clone, Copy, PartialEq, Eq)]
enum BlockExit {
    /// `goto process_exit` (1379, 1454): do_work does not run.
    ProcessExit,
    /// Into do_work, through its gate (1487-1492).
    DoWork,
}

impl MotorRecord {
    /// Check if motion has completed and handle post-motion pipeline.
    pub fn check_completion(&mut self) -> ProcessEffects {
        let mut effects = ProcessEffects::default();
        // C enter_do_work (1463-1492): past the callback block, LVIO, then
        // do_work behind its gate. A stop flagged on this callback (RDBL
        // 3687-3697, LVIO 1475-1484) and a put that rode it stay latent past
        // process_exit.
        if self.callback_pass(&mut effects) == BlockExit::ProcessExit {
            effects.process_exit = true;
            return effects;
        }
        self.recompute_lvio_during_motion();
        self.callback_do_work(&mut effects);
        effects
    }

    fn callback_pass(&mut self, effects: &mut ProcessEffects) -> BlockExit {
        // C `do_work` (motorRecord.cc:1973) calls `enforceMinRetryDeadband`
        // before any retry evaluation, so C's `maybeRetry`
        // (`fabs(diff) >= rdbd`, line 1049) always compares against an
        // RDBD that is at least |MRES|. The retry comparison here is
        // therefore boundary-inclusive with NO `rdbd > 0` guard — but
        // that is only correct when RDBD has actually been enforced.
        // Enforce it here so the completion-time retry evaluation sees a
        // C-faithful RDBD even when this is reached without an
        // intervening field-write pass.
        self.enforce_min_retry_deadband();
        if self.take_resolution() {
            self.dispatch_res_reanchor(effects);
        }

        // C process (1301/1345) branches the callback on MOVN, not on
        // the raw RA_DONE bit — and process_motor_info (3741-3748)
        // computes movn = 0 for ls_active and RA_PROBLEM too, so an
        // axis stopped by its limit switch or a driver fault completes
        // instead of waiting forever for a DONE that never comes.
        if self.stat.movn != 0 {
            // C movn block (1327-1342): poll-time NTM. The axis moving
            // OPPOSITE to the commanded direction (raw-frame rounded
            // sign vs CDIR, both refreshed by process_motor_info) beyond
            // ntmf*(|bdst|+rdbd) while a move/retry is in flight stops
            // it — "We're going in the wrong direction. Readback
            // problem?". pp = FALSE (1341): the stop completion skips
            // post_process, so maybeRetry re-evaluates against the intact
            // target and re-dispatches. Runs before the LVIO recompute,
            // like C's movn block preceding enter_do_work.
            if self.timing.ntm == 1
                && self.raw_error_forward() != (self.stat.cdir != 0)
                && self.pos.diff.abs()
                    > self.timing.ntmf as f64 * (self.retry.bdst.abs() + self.retry.rdbd)
                && self.stat.mip.intersects(MipFlags::MOVE | MipFlags::RETRY)
                && !self.stat.mip.contains(MipFlags::STOP)
            {
                self.report_ntm_stop();
                self.send_stop(End::WrongWay, effects);
                self.stat.mip.insert(MipFlags::STOP);
                self.mark(m::MIP);
                self.internal.pp = 0;
                self.internal.backlash_pending = false;
            }
            self.show_running();
            return BlockExit::DoWork;
        }
        self.end_running();
        if self.load_place(effects) {
            // A STOP waits for no answer.
            return if self.stop_asked() {
                BlockExit::DoWork
            } else {
                BlockExit::ProcessExit
            };
        }

        // C 1357-1364 (9c8a8e8c, PR #56): the controller stopped a jog on
        // its own (internal limit, fault, host stop). The latched button
        // must not start it again.
        if self.stat.mip == MipFlags::JOGF || self.stat.mip == MipFlags::JOGR {
            self.stat.mip = MipFlags::empty();
            self.mark(m::MIP);
            self.clear_buttons();
            self.internal.pp = 1;
        }
        if self.ls_error_update(effects) {
            return BlockExit::ProcessExit;
        }
        // A STOP beside the end of a leg is served before the next one, or a
        // home queued behind it, starts; C starts that and stops it.
        if self.stop_asked()
            && (self.internal.backlash_pending
                || self.internal.queued_motion.is_some()
                || self
                    .stat
                    .mip
                    .intersects(MipFlags::JOG_STOP | MipFlags::JOG_BL1))
        {
            return BlockExit::DoWork;
        }
        // C 1382-1402. C jumps to do_work with pp still TRUE on a replay, so
        // the replayed move's end runs postProcess: an extra backlash leg, or
        // no maybeRetry. That defect is not copied.
        let goes_on = std::mem::take(&mut self.internal.pp) != 0
            && (self.replay_overtaken_target() || self.post_process(effects));
        if self.internal.sent.phase == Phase::Stopping && !self.newer_target() {
            self.stand_down();
        }
        if goes_on {
            return BlockExit::DoWork;
        }
        self.retry_test(effects)
    }

    /// The end of every stop: what drives the record now, and not at the STOP,
    /// says what the last target is until the next order, one that waits
    /// already included. Returns whether the motion was over before: what is
    /// left of it here is a place, a target like any other.
    pub(super) fn end_stop(&mut self) -> bool {
        let over = self.internal.sent.is_over();
        if self.internal.sent.phase != Phase::Stopping {
            return over;
        }
        let driven = self.closed_loop_dol_collection();
        if !driven {
            self.internal.sent.phase = Phase::Left;
        }
        if !self.newer_target() || self.loads_position() {
            self.beside_position(Self::stand_down);
        }
        if driven {
            self.internal.sent.phase = Phase::Dropped;
        }
        over
    }

    /// C postProcess (815-1033), the one end of a commanded motion whatever
    /// its kind and whatever OMSL: the drive fields follow the readback where
    /// C syncs them, the next leg starts, and what the drive fields hold then
    /// is no longer new to do_work. Returns whether a leg started.
    fn post_process(&mut self, effects: &mut ProcessEffects) -> bool {
        let homes = MipFlags::HOMF | MipFlags::HOMR;
        if self.stat.mip.intersects(homes) {
            return self.store_end(effects);
        }
        let waits = self.internal.asked.get();
        if !matches!(waits, Some(Order::Target { at_rest: true, .. })) {
            return self.beside_position(|rec| rec.store_end(effects));
        }
        // An order since the axis stands, which the end of its last motion does
        // not take away.
        let asked = self.internal.asked.set_aside();
        let (val, dval, rval) = (self.pos.val, self.pos.dval, self.pos.rval);
        self.pos.dval = self.internal.ldvl;
        let leg = self.store_end(effects);
        self.internal.asked = asked;
        (self.pos.val, self.pos.dval) = (val, dval);
        self.set_rval(rval);
        leg
    }

    fn store_end(&mut self, effects: &mut ProcessEffects) -> bool {
        if !self.stat.mip.intersects(MipFlags::ON_TARGET) {
            self.take_readback();
        }
        if !self.internal.sent.is_over() {
            self.retarget_motion();
        }
        self.restate_target();
        let leg = self.start_next_leg(effects);
        self.save_lasts();
        self.stat.mip.remove(MipFlags::STOP);
        self.mark(m::MIP);
        leg
    }

    /// The drive fields follow the axis where a motion ends; in a closed loop
    /// only `stand_down` moves them.
    pub(super) fn take_readback(&mut self) {
        self.internal.sent.end_pause();
        if self.links.omsl != 1 {
            self.take_place();
        } else if self.in_set_mode() && self.closed_loop_dol_collection() && self.target_waits() {
            // Without one, a leg that ended under a Pause is Go's to take up.
            self.give_up_in_set_mode();
        }
        self.stand_down();
    }

    fn start_next_leg(&mut self, effects: &mut ProcessEffects) -> bool {
        let mip = self.stat.mip;
        if mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
            // A home queued behind the motion that just stopped (856-891).
            // Only `queued_motion` says so: a home that a plain STOP halted
            // is not started again.
            if let Some(QueuedMotion::Home { forward }) = self.internal.queued_motion.take() {
                self.start_queued_home(forward, effects);
                return true;
            }
            // C 893-906. No ATHM write: only the poll owns it (3755-3762).
            if std::mem::take(&mut self.ctrl.homf) != 0 {
                self.mark(m::HOMF);
            }
            if std::mem::take(&mut self.ctrl.homr) != 0 {
                self.mark(m::HOMR);
            }
            self.stat.mip.remove(MipFlags::HOMF | MipFlags::HOMR);
        } else if mip.contains(MipFlags::JOG_STOP) {
            if self.needs_jog_backlash() {
                self.start_jog_backlash(effects);
                return true;
            }
            self.stat.mip.remove(MipFlags::JOG_STOP);
        } else if self.leg_to_come() {
            // C 978 drops MIP_MOVE here, and with it the retry of a move
            // whose pp an earlier motion armed. Not copied: MOVE stays for
            // retry_test.
            if mip.contains(MipFlags::MOVE) {
                self.start_backlash_final(effects);
            } else {
                self.start_jog_backlash_final(effects);
            }
            return true;
        }
        false
    }

    /// The end of the leg that ran starts the last one.
    pub(super) fn leg_to_come(&self) -> bool {
        let mip = self.stat.mip;
        let comes = mip.contains(MipFlags::JOG_BL1)
            || mip.contains(MipFlags::MOVE) && self.internal.backlash_pending;
        comes && !self.limit_stopped()
    }

    pub(super) fn motion_is_over(&self) -> bool {
        self.at_rest() && !self.leg_to_come()
    }

    fn start_queued_home(&mut self, forward: bool, effects: &mut ProcessEffects) {
        self.internal.sent.leave();
        self.internal.pp = 1;
        // C 869, like the direct dispatch (2069).
        self.retry.rcnt = 0;
        self.mark(m::RCNT);
        let hw_forward = self.raw_forward(if forward { 1.0 } else { -1.0 });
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

    /// Finalize motion: DMOV=true. MIP is the caller's: C sets it
    /// per site (maybeRetry 1055/1063/1088, the stop during a retry 1879).
    // Inlined into retry_test, it costs every callback pass a saved register.
    #[inline(never)]
    pub(crate) fn finalize_motion(&mut self) {
        self.set_dmov(true);
        self.set_movn(false);
        // RCNT is NOT zeroed at completion: C resets it only at dispatch
        // sites — a non-retry move (2352-2356), home (2069, 869), and a
        // Move-resume (1931). After a give-up it stays at rtry+1 (the
        // ++rcnt of the exhausted maybeRetry pass) until the next move.
        // pp is not touched: only a completion's pp pass consumes it.
        self.internal.backlash_pending = false;
        self.internal.queued_motion = None;
        self.internal.refusal_stands = false;
        // No blanket button clear here: C clears the buttons only at
        // specific sites — the stop/pause pass while moving (1893/1900),
        // a controller that stops a jog on its own (1357-1364, 9c8a8e8c),
        // home completion (postProcess 893-906), and limit/LVIO handling.
        // A jog button latched through SPMG=Pause must survive its stop
        // completion so Go can resume the jog (C 1916-1918).
        // The lasts are left alone, as C's maybeRetry close-enough branch
        // does (1084-1102): a write parked during the motion, or one a put
        // riding this pass has not collected yet, is still new to do_work.
        // No SPMG Move->Pause restore here: C performs it only in
        // maybeRetry's close-enough branch (1096-1101) — see
        // restore_spmg_move_to_pause(). A completion that reached this
        // point through that branch has already restored.
    }

    /// C maybeRetry close-enough restore (motorRecord.cc:1097-1101): a
    /// motion initiated by the SPMG "Move" one-shot reverts to Pause
    /// when the target is reached. Only that maybeRetry branch
    /// restores — the give-up/MISS branch leaves SPMG=Move (C keeps the
    /// restore commented out at 1062), the rtry==0-far branch (1054)
    /// does too, and completions that never reach maybeRetry (home,
    /// jog, commanded stop with pp, LOAD_POS, limit collapse at
    /// 1405-1408) never restore.
    fn restore_spmg_move_to_pause(&mut self) {
        if self.ctrl.spmg == SpmgMode::MOVE {
            self.ctrl.spmg = SpmgMode::PAUSE;
            self.mark(m::SPMG);
            // Keep the latent-SPMG tracker in step: the restore is not
            // a user transition and must not replay through the
            // Go/Stop machinery.
            self.internal.lspg = SpmgMode::PAUSE;
        }
    }

    /// C overtaken-target replay (motorRecord.cc:1384-1399): a completion
    /// with pp armed holds a target put behind the move block's 2455 gate.
    /// The motion ends as MIP_DONE and this pass's do_work takes the target,
    /// which under Stop or Pause keeps it parked (2237), instead of
    /// postProcess syncing it away. C asks VAL alone, so it stores a DVAL or
    /// RVAL put on this very pass as done (1030-1032).
    /// A commanded stop drops the target instead (1385-1386), and a target that
    /// is not admitted leaves the axis its next leg and its retries; C ends there.
    fn replay_overtaken_target(&mut self) -> bool {
        if self
            .stat
            .mip
            .intersects(MipFlags::STOP | MipFlags::JOG_STOP)
            || !self.newer_target_admitted()
        {
            return false;
        }
        // Where C's too_small would leave out the leg and the retries.
        if self.can_accept_command()
            && self.stat.mip.intersects(MipFlags::TARGETED)
            && !self.loads_position()
            && self.too_close(self.pos.dval, false)
        {
            self.save_target();
            if std::mem::take(&mut self.retry.rcnt) != 0 {
                self.mark(m::RCNT);
            }
            return false;
        }
        // C 1388-1393: a home written over a target would start again.
        if self.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
            self.clear_buttons();
        }
        self.leave_for_newer_target();
        self.stat.mip = MipFlags::empty();
        self.mark(m::MIP);
        self.internal.backlash_pending = false;
        self.set_dmov(true);
        true
    }

    /// C enter_do_work LVIO re-evaluation (motorRecord.cc:1463-1483).
    /// Disabled limits (DHLM == DLLM == 0) clear it; an active jog checks
    /// the live readback against the soft limits widened by one second of
    /// jog travel (RBV > HLM - JVEL / RBV < LLM + JVEL) or an inverted
    /// dial pair; a home search disables the check; every other state
    /// preserves the latched value. A rising violation outside SET mode
    /// (`!set && !igset`, 1478) sets stop = 1 and releases
    /// the buttons (1480-1482). C runs it once per pass, so only the pass
    /// entries call it, each right before do_work.
    pub(super) fn recompute_lvio_during_motion(&mut self) {
        let old_lvio = self.limits.lvio;
        if self.limits.dhlm == self.limits.dllm && self.limits.dllm == 0.0 {
            self.limits.lvio = 0;
        } else if self
            .stat
            .mip
            .intersects(MipFlags::JOGF | MipFlags::JOGR | MipFlags::JOG_BL1 | MipFlags::JOG_BL2)
        {
            self.limits.lvio = i16::from(
                (self.ctrl.jogf != 0 && self.pos.rbv > self.limits.hlm - self.vel.jvel)
                    || (self.ctrl.jogr != 0 && self.pos.rbv < self.limits.llm + self.vel.jvel)
                    || (self.limits.dllm > self.limits.dhlm),
            );
        } else if self.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
            self.limits.lvio = 0;
        }
        if self.limits.lvio != old_lvio {
            self.mark(m::LVIO);
        }
        let rising =
            self.limits.lvio != 0 && old_lvio == 0 && self.conv.set == 0 && self.conv.igset == 0;
        if rising {
            self.ctrl.stop = 1;
            self.mark(m::STOP);
            self.clear_buttons();
        }
    }

    /// A retry counted as it was asked for, which a Pause keeps until Go, and a
    /// load on its way then until the answer.
    fn retry_held(&self) -> bool {
        self.stat.mip == MipFlags::RETRY
            && (self.internal.sent.phase == Phase::Paused || !self.can_accept_command())
    }

    /// C process() retry test (motorRecord.cc:1405-1456), the single owner
    /// of a stopped callback's choice between DONE, maybeRetry and the DLY
    /// watchdog. Every stopped callback that dispatches no new leg calls it
    /// after its pp block, with MIP as postProcess leaves it. ProcessExit
    /// says it left the DLY watchdog in flight.
    fn retry_test(&mut self, effects: &mut ProcessEffects) -> BlockExit {
        // C 1351-1356 set DMOV TRUE and mark it only when it was FALSE;
        // that mark is the watchdog's arming edge (1441).
        let dmov_edge = self.stat.dmov == 0;
        let mip = self.stat.mip;
        if self.limit_stopped() || mip == MipFlags::LOAD_P {
            self.stat.mip = MipFlags::empty();
            self.mark(m::MIP);
        } else if !dmov_edge && mip.contains(MipFlags::STOP) {
            // A stop sent to an axis at rest ends no motion, so there is no
            // position error to correct. C corrects one where DLY is 0, and Go
            // after an idle Pause moves an axis that has drifted. Under DLY the
            // Pause's MIP_STOP waits for Go, as in C.
            if self.timing.dly <= 0.0 {
                self.stat.mip = MipFlags::empty();
                self.mark(m::MIP);
            }
        } else if mip.contains(MipFlags::DELAY_ACK) || self.timing.dly <= 0.0 || self.retry_held() {
            // The ACK-without-REQ pass (1416-1426) is the DelayExpired
            // pass. 1427 tests `mip != MIP_DONE` before dropping the
            // DELAY bits, so every post-delay pass runs maybeRetry.
            if !mip.is_empty() {
                self.stat
                    .mip
                    .remove(MipFlags::DELAY_REQ | MipFlags::DELAY_ACK);
                self.mark(m::MIP);
                self.evaluate_position_error(effects);
                return BlockExit::DoWork;
            }
        } else if dmov_edge {
            if !mip.contains(MipFlags::DELAY_REQ) {
                self.stat.mip.insert(MipFlags::DELAY_REQ);
                self.mark(m::MIP);
                effects.schedule_delay = Some(epics_base_rs::runtime::time::duration_from_secs(
                    self.timing.dly,
                ));
            }
            return BlockExit::ProcessExit;
        }
        if dmov_edge {
            self.finalize_motion();
        } else {
            self.end_stop();
        }
        BlockExit::DoWork
    }

    /// C "Do another update after LS error" (motorRecord.cc:1367-1380): a
    /// motion that stopped on the limit switch in its commanded direction
    /// ends as MIP_DONE with DMOV left FALSE and unposted, pp armed and a
    /// GET_INFO sent. Its callback's pp pass adopts the limit readback, or
    /// replays a target written meanwhile. A jog the controller stopped is
    /// MIP_DONE before this (1357-1364) and never takes it. Whatever the
    /// motion was, nothing of it re-fires: no retry, no backlash leg, no
    /// queued home or jog.
    fn ls_error_update(&mut self, effects: &mut ProcessEffects) -> bool {
        if self.stat.mip.is_empty() || !self.limit_stopped() {
            return false;
        }
        self.end_dwell();
        self.stat.mip = MipFlags::empty();
        self.mark(m::MIP);
        self.end_short(End::LimitSwitch);
        self.internal.pp = 1;
        self.internal.backlash_pending = false;
        self.internal.queued_motion = None;
        effects.commands.push(MotorCommand::Poll);
        true
    }

    /// C 1368: `(rhls && cdir) || (rlls && !cdir)` — the axis rests on the
    /// limit switch in its commanded direction.
    fn limit_stopped(&self) -> bool {
        let forward = self.stat.cdir != 0;
        (self.limits.rhls != 0 && forward) || (self.limits.rlls != 0 && !forward)
    }

    /// The C `maybeRetry` port (motorRecord.cc:1042-1104), run only by
    /// [`Self::retry_test`].
    fn evaluate_position_error(&mut self, effects: &mut ProcessEffects) {
        // C's DIFF does not know a newer target put on this very pass yet.
        let known = self.pos.dval;
        let newer = self.newer_target_admitted() && !self.end_put_again();
        let mut over = self.end_stop();
        if newer {
            self.leave_for_newer_target();
            over = !self.can_accept_command() && self.internal.sent.is_over();
        } else {
            self.settle_place();
        }
        let target = if newer { known } else { self.pos.dval };
        let diff = (target - self.readback_place()).abs();

        // C `maybeRetry` (motorRecord.cc:1049): the retry comparison is
        // `fabs(pmr->diff) >= pmr->rdbd` — inclusive of the boundary.
        // At `diff == rdbd` C retries; an earlier Rust version used `>`
        // and finalized instead. Retry is gated only on `rtry != 0`
        // (`rcnt < rtry` here); C `maybeRetry` has NO `rdbd > 0`
        // condition — RDBD is kept >= |MRES| by `enforceMinRetryDeadband`,
        // and when RDBD is 0 `fabs(diff) >= 0` is trivially true.
        // A jog request that waits ends no motion: with DMOV 1 none is retried.
        // Nor is a target of DOL's that is given up, whatever has moved the axis.
        let kept = matches!(self.internal.dol, Some(dol) if dol.order != DolOrder::Open);
        let stood = self.internal.sent.phase == Phase::Short && (self.stat.dmov != 0 || kept);
        let over = over || stood && !newer;
        let settled = diff < self.retry.rdbd;
        if !over && !settled && self.retry.rtry != 0 {
            let counted = (1..=self.retry.rtry).contains(&self.retry.rcnt);
            if self.retry_held() && !newer && counted {
                return;
            }
            // C gives up a target put on the last retry with it (1066-1068).
            if !newer && self.retry.rcnt >= self.retry.rtry {
                // C 1059-1073: too many retries — give up and latch MISS
                // (1072). The give-up pass still counts (`++rcnt > rtry`),
                // so RCNT reads rtry+1 until the next dispatch resets it.
                // The retry branches below never touch miss.
                self.retry.rcnt += 1;
                self.mark(m::RCNT);
                self.save_target();
                self.internal.sent.leave();
                self.mark_missed_target();
                self.finalize_motion();
                // C maybeRetry give-up (motorRecord.cc:1063-1065):
                // `mip = MIP_DONE` then re-arm `MIP_JOG_REQ` from the held
                // jogf/jogr field — unlike the close-enough/rtry==0 branches
                // (1055/1088 `mip &= MIP_JOG_REQ`), which only PRESERVE an
                // already-set bit and during a positional move read 0 because
                // special() arms MIP_JOG_REQ only at mip==MIP_DONE (3042-3053).
                self.stat.mip = if (self.ctrl.jogf != 0 && self.limits.hls == 0)
                    || (self.ctrl.jogr != 0 && self.limits.lls == 0)
                {
                    MipFlags::JOG_REQ
                } else {
                    MipFlags::empty()
                };
                self.mark(m::MIP);
                return;
            }
            // C 1077-1078: DMOV FALSE, unposted, on both retry kinds, so
            // the move block enters on !dmov (2241) and its too_small
            // restore (2334) applies.
            self.stat.dmov = 0;
            // C 1077-1082 only arm the retry: do_work's move block enters on
            // !dmov (2241), passes its MIP_RETRY gate (2455) and keeps the
            // RETRY bit (2461).
            self.retry.rcnt = if newer { 1 } else { self.retry.rcnt + 1 };
            self.stat.mip = MipFlags::RETRY;
            let paused = self.internal.sent.phase == Phase::Paused;
            if self.retry.rmod == RetryMode::IN_POSITION && !newer && !paused {
                // C 1432-1438 re-arms the settle watchdog unconditionally
                // (dly == 0 fires it at once). The move block still runs the
                // SET test and too_small, then returns at the RMOD chain
                // (2384) without a move.
                self.stat.mip.insert(MipFlags::DELAY_REQ);
                effects.schedule_delay = Some(epics_base_rs::runtime::time::duration_from_secs(
                    self.timing.dly,
                ));
            }
            self.mark(m::RCNT | m::MIP);
        } else {
            // Close enough or RTRY disabled. C maybeRetry: the
            // close-enough else-branch clears MISS
            // (1090-1094) and restores SPMG Move->Pause (1096-1101); the
            // rtry==0 branch (1054-1056) leaves both untouched —
            // retry-disabled never latches a miss.
            if settled {
                if std::mem::take(&mut self.retry.miss) != 0 {
                    self.mark(m::MISS);
                }
                // Where a stop reached no target, Move still has its one to make.
                let stopped = self.stat.mip == MipFlags::STOP;
                if !stopped || !newer && self.closed_loop_dol_collection() {
                    self.restore_spmg_move_to_pause();
                }
            }
            if !newer {
                // With RTRY 0 Go does not resume the target a Pause held.
                self.internal.asked.admit(None);
                self.internal.sent.end_pause();
            }
            // C 1055/1088: a jog request parked under Pause or the
            // closed-loop collection bypass outlives the completion.
            self.stat.mip &= MipFlags::JOG_REQ;
            self.mark(m::MIP);
            // The lasts stay: a target parked during the motion is this
            // pass's do_work's (1489).
            self.finalize_motion();
        }
    }

    /// Compute the backlash pre-target position.
    /// The pre-target overshoots past dval so the final approach comes from the BDST direction.
    pub(crate) fn compute_backlash_pretarget(dval: f64, bdst: f64) -> f64 {
        dval - bdst
    }

    /// C 911: a stopped jog is corrected whenever |BDST| >= |MRES|.
    fn needs_jog_backlash(&self) -> bool {
        self.retry.bdst != 0.0 && self.retry.bdst.abs() >= self.conv.mres.abs()
    }

    /// Start backlash final approach (move from pretarget to dval).
    fn start_backlash_final(&mut self, effects: &mut ProcessEffects) {
        self.internal.backlash_pending = false;
        // C 975: the final leg arms pp, so its completion replays a
        // target parked during it and a Pause syncs like a commanded stop.
        self.internal.pp = 1;
        self.internal.sent = Sent::running(self.pos.dval);
        self.stat.mip = MipFlags::MOVE_BL;
        self.mark(m::MIP);
        let frac = f64::from(self.retry.frac);
        if self.use_relative_moves() {
            // C relative: relpos = (dval - drbv) * frac / mres
            let rel_distance = (self.pos.dval - self.pos.drbv) * frac;
            // C 973: CDIR follows the (frac-scaled) raw-unit stroke.
            self.stat.cdir = i16::from(self.raw_forward(rel_distance));
            effects.commands.extend(
                MotorCommand::MoveRelative {
                    distance: self.raw_position(rel_distance),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.bvel)),
                    acceleration: self.raw_rate(self.backlash_accel_egu()),
                }
                .after_speeds(SpeedWrites::BACKLASH),
            );
        } else {
            // C absolute: position = pretarget + frac * (dval - pretarget)
            // = (dval - bdst) + frac * bdst = dval - bdst*(1-frac)
            let pretarget = Self::compute_backlash_pretarget(self.pos.dval, self.retry.bdst);
            let position = pretarget + frac * (self.pos.dval - pretarget);
            // C 967: the FRAC-scaled commanded raw position is posted to
            // RVAL; 973 derives CDIR from the unscaled raw error.
            self.set_rval(coordinate::to_long((position / self.conv.mres).round()));
            self.stat.cdir = i16::from(self.raw_forward(self.pos.dval - self.pos.drbv));
            effects.commands.extend(
                MotorCommand::MoveAbsolute {
                    position: self.raw_position(position),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.bvel)),
                    acceleration: self.raw_rate(self.backlash_accel_egu()),
                }
                .after_speeds(SpeedWrites::BACKLASH),
            );
        }
    }

    /// Start jog backlash correction (phase 1: move to pretarget at slew velocity).
    /// C has two phases: BL1 moves to (dval - bdst) at slew vel, BL2 moves to dval at backlash vel.
    fn start_jog_backlash(&mut self, effects: &mut ProcessEffects) {
        // In a closed loop post_process left DVAL at the DOL target, and the
        // backlash is taken out around that, as in C (827, 909-947).
        self.internal.pp = 1;
        let pretarget = self.pos.dval - self.retry.bdst;
        self.internal.sent = Sent::running(self.pos.dval);
        self.stat.mip = MipFlags::JOG_BL1;
        self.mark(m::MIP);
        // CDIR is the sign of the stroke this leg actually commands, in raw
        // units — the same rule every other leg here follows.
        //
        // DEVIATION from C, deliberate — CBUG-B13. C 973 keys CDIR on
        // `relpos = pmr->diff / pmr->mres`, but the JOG_STOP path reaches it
        // through the "sync drive to readback" block at C 827-845, whose MIP
        // predicate forgets to exclude MIP_JOG_STOP and so sets `pmr->diff = 0`
        // first. `(0 < 0.0)` is false, so C publishes cdir = 1 (forward)
        // unconditionally — regardless of which way the take-out leg it
        // dispatches at C 943/945 (toward `dval - bdst`) actually runs. The
        // sibling arms are self-consistent: MIP_MOVE is excluded from that sync
        // so its relpos is live, and the fractional-retry arm re-derives relpos
        // at C 960. Only JOG_STOP keys CDIR on the value it just zeroed.
        self.stat.cdir = i16::from(self.raw_forward(pretarget - self.pos.drbv));
        if self.use_relative_moves() {
            effects.commands.extend(
                MotorCommand::MoveRelative {
                    distance: self.raw_position(pretarget - self.pos.drbv),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.velo)),
                    acceleration: self.raw_rate(self.move_accel_egu()),
                }
                .after_speeds(SpeedWrites::MOVE),
            );
        } else {
            effects.commands.extend(
                MotorCommand::MoveAbsolute {
                    position: self.raw_position(pretarget),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.velo)),
                    acceleration: self.raw_rate(self.move_accel_egu()),
                }
                .after_speeds(SpeedWrites::MOVE),
            );
        }
    }

    /// Start jog backlash phase 2 (final approach at backlash velocity).
    fn start_jog_backlash_final(&mut self, effects: &mut ProcessEffects) {
        let frac = f64::from(self.retry.frac);
        self.internal.pp = 1;
        self.internal.sent = Sent::running(self.pos.dval);
        self.stat.mip = MipFlags::JOG_BL2;
        self.mark(m::MIP);
        let pretarget = Self::compute_backlash_pretarget(self.pos.dval, self.retry.bdst);
        if self.use_relative_moves() {
            // C MIP_JOG_BL1 (motorRecord.cc:1009): the relative final leg
            // is `(relpos - relbpos) * frac` — with relpos = dval - drbv
            // and relbpos = (dval - bdst) - drbv that difference is
            // exactly BDST, independent of where the takeout leg actually
            // stopped. The remaining-error form (dval - drbv) * frac is
            // the MOVE_BL formula (960), not the jog one.
            let rel_distance = self.retry.bdst * frac;
            // C 1020: CDIR follows the scaled raw-unit stroke.
            self.stat.cdir = i16::from(self.raw_forward(rel_distance));
            effects.commands.extend(
                MotorCommand::MoveRelative {
                    distance: self.raw_position(rel_distance),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.bvel)),
                    acceleration: self.raw_rate(self.backlash_accel_egu()),
                }
                .after_speeds(SpeedWrites::BACKLASH),
            );
        } else {
            let position = pretarget + frac * (self.pos.dval - pretarget);
            // C 1016: the FRAC-scaled commanded raw position is posted to
            // RVAL; 1020 derives CDIR from the unscaled raw error.
            self.set_rval(coordinate::to_long((position / self.conv.mres).round()));
            self.stat.cdir = i16::from(self.raw_forward(self.pos.dval - self.pos.drbv));
            effects.commands.extend(
                MotorCommand::MoveAbsolute {
                    position: self.raw_position(position),
                    min_velocity: self.raw_rate(self.effective_vbas()),
                    velocity: self.raw_rate(self.backlash_leg_velocity(self.vel.bvel)),
                    acceleration: self.raw_rate(self.backlash_accel_egu()),
                }
                .after_speeds(SpeedWrites::BACKLASH),
            );
        }
    }
}
