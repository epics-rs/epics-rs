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

        // C 1367-1380 precedes the pp test, the retry test and the delay
        // handling of every stopped callback.
        if self.stat.movn == 0 && self.ls_error_update(effects) {
            return BlockExit::ProcessExit;
        }

        // C process (1301/1345) branches the callback on MOVN, not on
        // the raw RA_DONE bit — and process_motor_info (3741-3748)
        // computes movn = 0 for ls_active and RA_PROBLEM too, so an
        // axis stopped by its limit switch or a driver fault completes
        // instead of waiting forever for a DONE that never comes.
        let driver_done = self.stat.movn == 0;

        if !driver_done {
            // C movn block (1327-1342): poll-time NTM. The axis moving
            // OPPOSITE to the commanded direction (raw-frame rounded
            // sign vs CDIR, both refreshed by process_motor_info) beyond
            // ntmf*(|bdst|+rdbd) while a move/retry is in flight stops
            // it — "We're going in the wrong direction. Readback
            // problem?". pp = FALSE (1341): the stop completion skips
            // postProcess, so maybeRetry re-evaluates against the intact
            // target and re-dispatches. Runs before the LVIO recompute,
            // like C's movn block preceding enter_do_work.
            if self.timing.ntm == 1
                && (self.pos.rdif >= 0) != (self.stat.cdir != 0)
                && self.pos.diff.abs()
                    > self.timing.ntmf as f64 * (self.retry.bdst.abs() + self.retry.rdbd)
                && self.stat.mip.intersects(MipFlags::MOVE | MipFlags::RETRY)
                && !self.stat.mip.contains(MipFlags::STOP)
            {
                self.report_ntm_stop();
                self.stat.mip.insert(MipFlags::STOP);
                self.mark(m::MIP);
                self.internal.pp = 0;
                effects.commands.push(MotorCommand::stop_axis());
            }
            return BlockExit::DoWork;
        }

        // A record waiting out DLY ran its pp block before the delay
        // armed: its stopped callbacks go straight to the retry test,
        // which owns the watchdog and the post-delay maybeRetry. A Pause
        // or stop during the wait keeps MIP (1902-1907), so this precedes
        // the MIP_STOP branch.
        if self
            .stat
            .mip
            .intersects(MipFlags::DELAY_REQ | MipFlags::DELAY_ACK)
        {
            return self.retry_test(effects);
        }

        if self.stat.mip.contains(MipFlags::STOP) {
            // Resume a home queued behind this motion (C postProcess
            // 856-891). Only an explicit queued request
            // (internal.queued_motion) is replayed — an active home that a
            // plain STOP just halted is NOT (the stop path replaces MIP
            // wholesale and clears the buttons, C motorRecord.cc:1893/1905).
            // The queue parked MIP as HOMF/HOMR|STOP (2028), so dropping
            // STOP leaves the direction bit, like C's `mip &= ~MIP_STOP`
            // (866). A home re-fires regardless of its button (856-891
            // keys on MIP alone).
            if let Some(queued) = self.internal.queued_motion.take() {
                self.stat.mip.remove(MipFlags::STOP);
                self.mark(m::MIP);
                // C: the queued request armed pp=TRUE (2025), so this
                // stop completion runs postProcess first — VAL/DVAL/RVAL
                // sync to the rest position (827-849) — and only then
                // re-fires the request (859-890). A target written while
                // the stop was in flight is dropped here, like C's replay
                // gate refusing `mip & MIP_STOP` (1385). The re-fired
                // motion starts with pp armed again (887), so a pause
                // interrupting it syncs at its own stop completion.
                self.postprocess_sync();
                self.internal.pp = 1;
                match queued {
                    QueuedMotion::Home { forward } => {
                        // C 869: the postProcess home re-fire resets the
                        // retry counter, like the direct dispatch (2069).
                        self.retry.rcnt = 0;
                        self.mark(m::RCNT);
                        let hw_forward = if self.conv.mres >= 0.0 {
                            forward
                        } else {
                            !forward
                        };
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
                }
                return BlockExit::DoWork;
            }
            // Plain stop. C discriminates by pp (motorRecord.cc:1382-1402):
            // a commanded stop (or interrupted jog/home/backlash, all of
            // which armed pp) runs postProcess — VAL/DVAL/RVAL <- readback
            // and MIP_STOP cleared (827-849, 1027-1032).
            let pp = std::mem::take(&mut self.internal.pp) != 0;
            if pp && self.stat.mip.contains(MipFlags::JOG_STOP) {
                // A queued jog released while its stop was in flight
                // (mip = STOP|JOG_STOP, C 2153-2154).
                return self.postprocess_jog_stop(effects);
            }
            if pp {
                self.postprocess_sync();
                // C postProcess 1030. A jog started while the axis moved
                // (mip = JOGF|STOP, C 2108-2115) keeps JOGF, so maybeRetry
                // runs and its close-enough clears mip (1088): the JOG_REQ
                // 2106 consumed starts nothing.
                self.stat.mip.remove(MipFlags::STOP);
                self.mark(m::MIP);
            }
            // pp FALSE — a Pause, or an NTM stop (C 1341) — skips
            // postProcess: maybeRetry runs against DVAL with the lasts
            // untouched, and under Pause its do_work returns at 2237, so a
            // retry or a write parked during the stop waits for Go.
            return self.retry_test(effects);
        }

        if self.internal.refused
            && !self.stat.mip.contains(MipFlags::JOG_STOP)
            && (!self.stat.mip.is_empty() || self.stat.dmov == 0)
        {
            self.end_refused();
            return BlockExit::DoWork;
        }

        // C postProcess (815-1033) picks its branch from MIP; so does this
        // pass. MIP is the only record of what the axis was doing: a retry
        // that dispatched nothing leaves it DONE whatever the last leg was.
        const MOTION: MipFlags = MipFlags::MOVE
            .union(MipFlags::MOVE_BL)
            .union(MipFlags::JOGF)
            .union(MipFlags::JOGR)
            .union(MipFlags::JOG_STOP)
            .union(MipFlags::JOG_BL1)
            .union(MipFlags::JOG_BL2)
            .union(MipFlags::HOMF)
            .union(MipFlags::HOMR);
        let mip = self.stat.mip;
        if mip.intersects(MOTION) {
            if mip.contains(MipFlags::MOVE) {
                if !self.internal.backlash_pending {
                    return self.retry_test(effects);
                }
                // C: the backlash move armed pp (2523), so a target parked
                // during the first leg is replayed (1384-1398).
                if std::mem::take(&mut self.internal.pp) != 0 && self.replay_overtaken_target() {
                    return BlockExit::DoWork;
                }
                self.start_backlash_final(effects);
                return BlockExit::DoWork;
            }
            if mip.contains(MipFlags::MOVE_BL) {
                // The final leg armed pp too (C 975).
                if std::mem::take(&mut self.internal.pp) != 0 && self.replay_overtaken_target() {
                    return BlockExit::DoWork;
                }
                return self.retry_test(effects);
            }
            if mip == MipFlags::JOGF || mip == MipFlags::JOGR {
                // C 1357-1364 (9c8a8e8c, PR #56): the driver reported done
                // while the record still thinks it is jogging (no commanded
                // stop — that would have set MIP_JOG_STOP or MIP_STOP). The
                // controller stopped on its own (internal limit, fault, host
                // stop): clear_buttons() so the latched button does not
                // re-fire the jog on the next pass.
                //
                // The jog dispatch armed pp (C 2125); 1363 re-arms it for
                // this pp pass (1382).
                self.internal.pp = 0;
                self.clear_buttons();
                // C 1357-1364 collapses the sudden stop to MIP_DONE, so the
                // replay gate (1385) passes — a VAL written during the jog
                // re-fires now. A commanded stop (MIP_JOG_STOP) is excluded:
                // the write is dropped by its sync, like C postProcess.
                self.stat.mip = MipFlags::empty();
                self.mark(m::MIP);
                if self.replay_overtaken_target() {
                    return BlockExit::DoWork;
                }
                // C: with mip collapsed to MIP_DONE, postProcess matches
                // none of its re-fire branches — the backlash correction
                // needs MIP_JOG_STOP or MIP_MOVE (909) — so a controller
                // self-stop syncs WITHOUT a jog backlash move.
                self.postprocess_sync();
                return self.retry_test(effects);
            }
            if mip.contains(MipFlags::JOG_STOP) {
                return self.postprocess_jog_stop(effects);
            }
            if mip.contains(MipFlags::JOG_BL1) {
                // C 980-1025: BL1 complete -> start BL2 (final approach).
                self.start_jog_backlash_final(effects);
                return BlockExit::DoWork;
            }
            if mip.contains(MipFlags::JOG_BL2) {
                // C: MIP_JOG_BL2 passes the replay gate (1385) — a VAL
                // written during the jog backlash re-fires here.
                if self.replay_overtaken_target() {
                    return BlockExit::DoWork;
                }
                // BL2 complete: postProcess keeps the drive fields
                // (827-829) and saves them as the lasts (1027-1029); mip is
                // not DONE, so maybeRetry runs against `dval - drbv`
                // (1427-1430).
                self.internal.pp = 0;
                self.internal.lval = self.pos.val;
                self.internal.ldvl = self.pos.dval;
                self.internal.lrvl = self.pos.rval;
                return self.retry_test(effects);
            }
            if mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
                // The home dispatch armed pp (C 2025); this is its pp pass
                // (1382).
                self.internal.pp = 0;
                // No ATHM write here: C never sets it outside the poll —
                // process_motor_info owns it as pure home-switch readback
                // (3755-3762).
                // C postProcess home-done (893-906): clear the HOMF/HOMR
                // buttons at home completion. The dispatch leaves the
                // button latched (it reads back 1 for the whole home), so
                // this is the lifecycle owner for the done path; stops and
                // pauses clear via clear_buttons (1893/1899-1900).
                if std::mem::take(&mut self.ctrl.homf) != 0 {
                    self.mark(m::HOMF);
                }
                if std::mem::take(&mut self.ctrl.homr) != 0 {
                    self.mark(m::HOMR);
                }
                // C 1384-1398: a VAL written while homing was parked by the
                // move block's 2455 gate — replay it instead of syncing it
                // away. The button clear above doubles as C's VAL-HOMF-VAL
                // infinite-home-loop guard (1388-1393).
                if self.replay_overtaken_target() {
                    return BlockExit::DoWork;
                }
                // Sync positions after homing; postProcess drops the
                // direction bit, leaving MIP_DONE (896-905).
                self.postprocess_sync();
                self.stat.mip.remove(MipFlags::HOMF | MipFlags::HOMR);
                self.mark(m::MIP);
                return self.retry_test(effects);
            }
            // A jog bit with others beside it is not C 1357's sudden jog
            // stop: it takes the pp pass below.
        }

        // Every branch here is C's stopped callback (1345), keyed on
        // MOVN alone, which the early return above already tested: a
        // driver reporting MOVING on its limit switch has movn = 0
        // (3741-3748) and no RA_DONE.
        //
        // C process (1382-1402): a done status callback with pp armed
        // and no motion runs postProcess, whose first block re-syncs
        // the drive values from the readback (827-849). It completes
        // the SET-mode resolution re-anchor (do_work 1981-1987: pp =
        // TRUE + GET_INFO), the LS-error update (1367-1380) and an
        // external move (1316-1321).
        if std::mem::take(&mut self.internal.pp) != 0 {
            // C 1384-1398 jumps to do_work with pp still TRUE, so the
            // replayed move's completion runs postProcess: an extra
            // backlash leg, or no maybeRetry. That C defect is not
            // copied.
            //
            // C 1384-1399: a target written before the pp pass is
            // replayed, not synced away.
            if self.replay_overtaken_target() {
                return BlockExit::DoWork;
            }
            self.postprocess_sync();
        }
        // The retry test also collapses MIP_LOAD_P after a LOAD_POS
        // (1405-1409): no DLY, no maybeRetry, no drive-triplet resync
        // (load_pos synced the lasts at dispatch).
        self.retry_test(effects)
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
    /// with pp armed and `val != lval` holds a position parked behind the
    /// move block's 2455 gate. The motion ends as MIP_DONE and this pass's
    /// do_work takes the target, which under Stop or Pause keeps it parked
    /// (2237), instead of postProcess syncing it away.
    /// Commanded stops (`MIP_STOP`, `MIP_JOG_STOP`, 1385-1386) never call it.
    fn replay_overtaken_target(&mut self) -> bool {
        if self.pos.val == self.internal.lval {
            return false;
        }
        // C 1388-1393: a home written over a target would start again.
        if self.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
            self.clear_buttons();
        }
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
        } else if mip.contains(MipFlags::DELAY_ACK) || self.timing.dly <= 0.0 {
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
        // Nothing more runs: DMOV is TRUE from 1351, and a MIP left
        // without that edge (an idle Pause's MIP_STOP under DLY) stays.
        if dmov_edge {
            self.finalize_motion();
        }
        BlockExit::DoWork
    }

    /// The port's queue refused the leg MIP names, so the axis is not going
    /// to make it: the motion ends where the axis rests, with no retry and no
    /// further leg. A move keeps its target, as at maybeRetry's give-up
    /// (motorRecord.cc:1059-1073); anything else takes the readback, as in
    /// postProcess (827-849). The buttons are released, or a held jog would
    /// start again by itself. A target written meanwhile is do_work's.
    fn end_refused(&mut self) {
        const TARGETED: MipFlags = MipFlags::MOVE
            .union(MipFlags::MOVE_BL)
            .union(MipFlags::RETRY)
            .union(MipFlags::JOG_BL1)
            .union(MipFlags::JOG_BL2);
        if self.stat.mip.intersects(TARGETED) {
            if (self.pos.dval - self.pos.drbv).abs() >= self.retry.rdbd {
                self.retry.miss = 1;
                self.mark(m::MISS);
            }
        } else if self.pos.val == self.internal.lval {
            self.postprocess_sync();
        }
        self.internal.pp = 0;
        self.clear_buttons();
        self.stat.mip = MipFlags::empty();
        self.mark(m::MIP);
        self.finalize_motion();
    }

    /// C "Do another update after LS error" (motorRecord.cc:1367-1380): a
    /// motion that stopped on the limit switch in its commanded direction
    /// ends as MIP_DONE with DMOV left FALSE and unposted, pp armed and a
    /// GET_INFO sent. Its callback's pp pass (the Idle arm) adopts the limit
    /// readback, or replays a target written meanwhile. C's sudden jog stop
    /// collapses MIP to DONE first (1357-1364), so a plain jog never takes
    /// it. Whatever the motion was, nothing of it re-fires: no retry, no
    /// backlash leg, no queued home or jog.
    fn ls_error_update(&mut self, effects: &mut ProcessEffects) -> bool {
        let mip = self.stat.mip;
        if mip.is_empty() || mip == MipFlags::JOGF || mip == MipFlags::JOGR || !self.limit_stopped()
        {
            return false;
        }
        self.stat.mip = MipFlags::empty();
        self.mark(m::MIP);
        self.internal.pp = 1;
        self.internal.backlash_pending = false;
        self.internal.queued_motion = None;
        effects.commands.push(MotorCommand::Poll);
        true
    }

    /// C 1368: `(rhls && cdir) || (rlls && !cdir)` — the axis rests on the
    /// limit switch in its commanded direction.
    fn limit_stopped(&self) -> bool {
        let same_polarity = (self.conv.dir == MotorDir::POS) == (self.conv.mres >= 0.0);
        let user_cdir = (self.stat.cdir != 0) == same_polarity;
        (self.limits.hls != 0 && user_cdir) || (self.limits.lls != 0 && !user_cdir)
    }

    /// The C `maybeRetry` port (motorRecord.cc:1042-1104), run only by
    /// [`Self::retry_test`].
    fn evaluate_position_error(&mut self, effects: &mut ProcessEffects) {
        let diff = (self.pos.dval - self.pos.drbv).abs();

        // C `maybeRetry` (motorRecord.cc:1049): the retry comparison is
        // `fabs(pmr->diff) >= pmr->rdbd` — inclusive of the boundary.
        // At `diff == rdbd` C retries; an earlier Rust version used `>`
        // and finalized instead. Retry is gated only on `rtry != 0`
        // (`rcnt < rtry` here); C `maybeRetry` has NO `rdbd > 0`
        // condition — RDBD is kept >= |MRES| by `enforceMinRetryDeadband`,
        // and when RDBD is 0 `fabs(diff) >= 0` is trivially true.
        if diff >= self.retry.rdbd && self.retry.rtry != 0 {
            if self.retry.rcnt >= self.retry.rtry {
                // C 1059-1073: too many retries — give up and latch MISS
                // (1072). The give-up pass still counts (`++rcnt > rtry`),
                // so RCNT reads rtry+1 until the next dispatch resets it.
                // The retry branches below never touch miss.
                self.retry.rcnt += 1;
                self.mark(m::RCNT);
                self.retry.miss = 1;
                self.mark(m::MISS);
                self.finalize_motion();
                // C 1067-1069.
                self.internal.lval = self.pos.val;
                self.internal.ldvl = self.pos.dval;
                self.internal.lrvl = self.pos.rval;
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
            self.retry.rcnt += 1;
            self.stat.mip = MipFlags::RETRY;
            if self.retry.rmod == RetryMode::IN_POSITION {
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
            if diff < self.retry.rdbd {
                if std::mem::take(&mut self.retry.miss) != 0 {
                    self.mark(m::MISS);
                }
                self.restore_spmg_move_to_pause();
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

    /// Check if jog backlash is needed.
    /// C: jog backlash is performed unconditionally when |BDST| >= |MRES|.
    /// C postProcess (815-1032) on a commanded jog stop: sync VAL<-RBV,
    /// DVAL<-DRBV first so the backlash base is the jog-end position,
    /// then the MIP_JOG_STOP branch (909-979) corrects when |BDST| >=
    /// |MRES|; otherwise MIP_STOP clears (1030) and the motion ends.
    fn postprocess_jog_stop(&mut self, effects: &mut ProcessEffects) -> BlockExit {
        self.internal.pp = 0;
        self.postprocess_sync();
        if self.needs_jog_backlash() {
            self.start_jog_backlash(effects);
            BlockExit::DoWork
        } else {
            // C postProcess 977-978, 1030.
            self.stat.mip.remove(MipFlags::JOG_STOP | MipFlags::STOP);
            self.mark(m::MIP);
            self.retry_test(effects)
        }
    }

    fn needs_jog_backlash(&self) -> bool {
        self.retry.bdst != 0.0 && self.retry.bdst.abs() >= self.conv.mres.abs()
    }

    /// Start backlash final approach (move from pretarget to dval).
    fn start_backlash_final(&mut self, effects: &mut ProcessEffects) {
        self.internal.backlash_pending = false;
        // C 975: the final leg arms pp, so its completion replays a
        // target parked during it and a Pause syncs like a commanded stop.
        self.internal.pp = 1;
        self.stat.mip = MipFlags::MOVE_BL;
        self.mark(m::MIP);
        let frac = f64::from(self.retry.frac);
        if self.use_relative_moves() {
            // C relative: relpos = (dval - drbv) * frac / mres
            let rel_distance = (self.pos.dval - self.pos.drbv) * frac;
            // C 973: CDIR follows the (frac-scaled) raw-unit stroke.
            self.stat.cdir = i16::from(rel_distance / self.conv.mres >= 0.0);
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
            self.pos.rval = coordinate::to_long((position / self.conv.mres).round());
            self.stat.cdir = i16::from((self.pos.dval - self.pos.drbv) / self.conv.mres >= 0.0);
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
        // dval was synced to drbv by postprocess_sync() above when OMSL
        // is supervisory; under closed loop C 827 skips that sync and
        // the backlash base keeps the DOL target — C verbatim (the
        // MIP_JOG_STOP branch at 909-947 runs after the gated entry).
        // Phase 1 (BL1): move to backlash pretarget (dval - bdst) at slew velocity
        let pretarget = self.pos.dval - self.retry.bdst;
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
        self.stat.cdir = i16::from((pretarget - self.pos.drbv) / self.conv.mres >= 0.0);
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
            self.stat.cdir = i16::from(rel_distance / self.conv.mres >= 0.0);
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
            self.pos.rval = coordinate::to_long((position / self.conv.mres).round());
            self.stat.cdir = i16::from((self.pos.dval - self.pos.drbv) / self.conv.mres >= 0.0);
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
