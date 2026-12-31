use super::*;
use epics_libcom_rs::cfmt::CFloat;

fn is_load(command: &MotorCommand) -> bool {
    matches!(command, MotorCommand::SetPosition { .. })
}

/// What a pass works on. A status is in the record already.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Taken {
    Nothing,
    Put(CommandSource),
    /// `awaited`: a load's answer, that of a delay's own GET_INFO, or for a
    /// motion that is not over a poll that reached the controller.
    Status {
        awaited: bool,
    },
    DelayExpired {
        with_status: bool,
    },
}

impl MotorRecord {
    /// C `update_values`'s line (devMotorAsyn.c:445-447), which every
    /// process prints.
    fn trace_update_values(&self, need_update: bool) {
        let trace = self.trace();
        trace.print(
            asyn_rs::trace::TraceMask::IO_DEVICE,
            trace.update_status_reason(),
            format_args!(
                "{} devMotorAsyn::update_values, needUpdate={}\n",
                trace.record(),
                i32::from(need_update)
            ),
        );
    }

    /// C `update_values` (motorRecord.cc:1276): every pass, a put's
    /// included, takes what the device left for the record — a status
    /// with `needUpdate`, the settle delay's expiry, a model-1 driver's
    /// `mr->cdir` — so the callback's own later pass reads nothing new.
    pub(super) fn determine_event(&mut self) -> Taken {
        let state = self.device_state.as_ref();
        let Some(mut ds) = state.and_then(|state| state.lock().ok()) else {
            return Taken::Nothing;
        };
        let update = ds.update_values();
        let refused = update.as_ref().and_then(|_| ds.take_refused());
        let (cdir, delay_id) = (ds.driver_cdir.take(), ds.expired_delay_id.take());
        drop(ds);
        self.internal.refused = refused;
        self.unload_refused();
        if let Some(cdir) = cdir {
            self.stat.cdir = i16::from(cdir);
        }
        self.trace_update_values(update.is_some());

        // The GET_INFO response has arrived. STUP itself stays BUSY until
        // process_exit (`after_outputs`).
        self.internal.stup_ack = update.is_some() && self.stat.stup == 2;
        self.internal.polled = update.is_some();
        // C process_reason == CALLBACK_DATA, whatever the record is doing.
        let status = update.map(|status| self.take_status(&status));
        if delay_id.is_some() {
            let with_status = status.is_some();
            return Taken::DelayExpired { with_status };
        }
        status.unwrap_or(Taken::Nothing)
    }

    pub(super) fn take_status(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
    ) -> Taken {
        let awaited = self.internal.in_flight == InFlight::Load
            || self.stat.mip.contains(MipFlags::DELAY_ACK);
        let owed = self.owes_motion();
        self.store_status(status);
        let read = !self.internal.away && !status.readbacks.bailed;
        let awaited = awaited || owed && read;
        Taken::Status { awaited }
    }

    /// A motion is not over, and no command waits for its first status: only
    /// another status can send or end it.
    pub(super) fn owes_motion(&self) -> bool {
        let answered = self.internal.in_flight == InFlight::Nothing;
        self.stat.dmov == 0 && answered
    }

    /// The settle delay the record waits out: the last one asked for, until
    /// whatever takes MIP over.
    pub(super) fn settling(&self) -> Option<u64> {
        let waits = self.stat.mip.contains(MipFlags::DELAY_REQ);
        waits.then(|| self.next_delay_id.wrapping_sub(1))
    }

    /// Convert ProcessEffects to DeviceActions for the shared mailbox.
    pub(crate) fn effects_to_actions(&mut self, effects: &mut ProcessEffects) -> DeviceActions {
        let commands = std::mem::take(&mut effects.commands);
        let commands = if commands.is_empty() {
            commands
        } else {
            self.send(commands, effects)
        };
        let schedule_delay = effects.schedule_delay.map(|dur| {
            let id = self.next_delay_id;
            self.next_delay_id += 1;
            DelayRequest { id, duration: dur }
        });
        DeviceActions {
            commands,
            force_poll: effects.request_poll,
            schedule_delay,
        }
    }

    /// What the port takes of a pass's `commands`.
    fn send(
        &mut self,
        commands: Vec<MotorCommand>,
        effects: &mut ProcessEffects,
    ) -> Vec<MotorCommand> {
        let load = commands.iter().any(is_load);
        let acts = commands.iter().any(MotorCommand::acts_on_axis);
        let new = commands.iter().map(MotorCommand::in_flight).max();
        let refused = match self.transaction(commands, true) {
            Ok(built) => {
                self.internal.in_flight = self.internal.in_flight.max(new.unwrap_or_default());
                if new == Some(InFlight::Motion) {
                    self.internal.asked.motion_sent();
                    self.internal.load_sent = None;
                    self.internal.motor_counter = None;
                }
                if acts {
                    self.internal.refusal_stands = false;
                }
                return built;
            }
            Err((BuildError::CommAlarm, refused)) if !load => {
                let owed = new == Some(InFlight::Motion)
                    || self.misses_target() && self.retry.rcnt < self.retry.rtry;
                let again = owed && self.pursues_target() && self.dol_is_last_target();
                if let Some(dol) = self.internal.dol.as_mut().filter(|_| again) {
                    dol.order = DolOrder::Refused;
                }
                if self.internal.away {
                    return Vec::new();
                }
                refused
            }
            Err((_, refused)) => refused,
        };
        let known = self.internal.refused.get_or_insert_default();
        known.extend_from_slice(&refused);
        self.unload_refused();
        if self.end_refused(&refused) {
            if self.give_up_waiting_target() {
                self.mark_missed_target();
            }
        } else if self.at_rest() && load {
            // Of the place: what waited for its answer goes on.
            let rest = self.check_completion();
            effects.request_poll |= rest.request_poll;
            effects.schedule_delay = rest.schedule_delay.or(effects.schedule_delay);
            effects.process_exit = rest.process_exit;
            if !rest.commands.is_empty() {
                return self.send(rest.commands, effects);
            }
        }
        Vec::new()
    }

    /// `end_refused` for what the port refused since the last pass.
    pub(super) fn end_answered(&mut self) -> bool {
        let refused = self.internal.refused.as_ref().filter(|r| !r.is_empty());
        refused.cloned().is_some_and(|r| self.end_refused(&r))
    }

    /// The device refused `commands`, so no callback of theirs will end
    /// what they were to begin. C leaves such a record with DMOV FALSE for
    /// good. Whether the record is done here: an axis in motion ends it by
    /// coming to rest.
    pub(super) fn end_refused(&mut self, commands: &[MotorCommand]) -> bool {
        let refused = |test: fn(&MotorCommand) -> bool| commands.iter().any(test);
        let asked = refused(|c| matches!(c, MotorCommand::Poll));
        if asked && self.stat.stup == 2 {
            self.stat.stup = 0;
            self.mark(m::STUP);
        }
        let undone = self.undo_loads(commands);
        let place = !undone && refused(is_load);
        if refused(|c| matches!(c, MotorCommand::Stop { .. })) {
            self.drop_button_behind_stop();
        }
        // The update after a limit switch leaves the stop to post-process, the
        // one after DLY its ACK.
        let mip = self.stat.mip;
        let waits = asked
            && !place
            && self.stat.dmov == 0
            && (mip.is_empty() && self.internal.pp != 0 || mip.contains(MipFlags::DELAY_ACK));
        let begun = refused(|c| c.in_flight() == InFlight::Motion);
        let ends = self.at_rest() && (waits || undone || begun);
        if ends {
            self.end_where_the_axis_rests();
        }
        // After the end, which clears it.
        if refused(MotorCommand::acts_on_axis) {
            self.internal.refusal_stands = true;
        }
        ends
    }

    /// A move keeps its target, as where maybeRetry gives up (motorRecord.cc:
    /// 1059-1073); anything else takes the readback, as in postProcess
    /// (827-849). A held button would start again by itself.
    fn end_where_the_axis_rests(&mut self) {
        let pursued = self.pursues_target();
        self.internal.sent.end_pause();
        if pursued {
            if self.internal.sent.phase == Phase::Running {
                self.internal.sent.phase = Phase::Short;
            }
            self.mark_missed_target();
        } else if !self.newer_target() {
            self.take_readback();
        }
        self.internal.pp = 0;
        self.clear_buttons();
        self.stat.mip = MipFlags::empty();
        self.mark(m::MIP);
        self.finalize_motion();
    }

    /// The last target: DVAL may hold one put behind it.
    pub(super) fn mark_missed_target(&mut self) {
        if self.misses_target() {
            self.retry.miss = 1;
            self.mark(m::MISS);
        }
    }

    /// Whether legs or retries are still to bring the axis to its target.
    pub(super) fn pursues_target(&self) -> bool {
        self.stat.mip.intersects(MipFlags::TARGETED) && !self.internal.sent.is_over()
    }

    pub(super) fn misses_target(&self) -> bool {
        (self.internal.ldvl - self.readback_place()).abs() >= self.retry.rdbd
    }

    pub(super) fn leave_for_newer_target(&mut self) {
        if self.internal.sent.phase == Phase::Rested && self.misses_target() {
            self.internal.sent.phase = Phase::Short;
        }
    }

    /// Update readback positions from driver status. The runtime poll path
    /// uses this (`initcall = false`).
    ///
    /// C `process_motor_info(pmr, initcall)` (motorRecord.cc:3652+) takes the
    /// init flag explicitly; the URIP RDBL scaling is gated `else if
    /// (urip==Yes && initcall==false)` (3682), so the init readback seeds RRBV
    /// from the motor position rather than the external link. The init paths
    /// (`initial_readback`, `init_readback`) therefore call
    /// `process_motor_info_initcall(.., true)`.
    pub fn process_motor_info(&mut self, status: &asyn_rs::interfaces::motor::MotorStatus) {
        self.process_motor_info_initcall(status, false);
    }

    /// `process_motor_info` with C's explicit `initcall`. `initcall = true`
    /// suppresses the URIP RDBL readback scaling (the init readback adopts the
    /// motor position, not the external readback link).
    pub(crate) fn process_motor_info_initcall(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
        initcall: bool,
    ) {
        self.store_status(status);
        self.process_motor_info_fields(initcall);
    }

    /// The controller counts in the record's resolution, or does so after the
    /// load on its way: what is there keeps its number of counts. MRES
    /// keeps the raw limits, a limit sent before that does not.
    pub(super) fn count_as_shown(&mut self) {
        let Some(counts) = self.internal.other_counts else {
            return;
        };
        let shown = self.resolution();
        let after = counts.loading.unwrap_or(Loading {
            taken: counts.now,
            refused: counts.now,
        });
        let taken = shown.mres / after.taken.mres;
        let refused = shown.mres / after.refused.mres;
        self.internal.sent.recount(taken);
        // Of counts worth something else now RBV alone tells the place.
        self.internal.load_sent.take_if(|_| shown != after.taken);
        self.internal
            .motor_counter
            .take_if(|_| shown != after.refused);
        for load in &mut self.internal.loads {
            load.to *= taken;
            load.dval *= refused;
            load.sent *= refused;
        }
        self.internal.other_counts = counts.loading.map(|_| OtherCounts {
            now: Resolution {
                mres: counts.now.mres * taken,
                eres: counts.now.eres * (shown.eres / after.taken.eres),
            },
            loading: Some(Loading {
                taken: shown,
                refused: shown,
            }),
            limits: false,
        });
        if counts.limits {
            self.set_dial_limit(true);
            self.set_dial_limit(false);
        }
    }

    /// The load on its way was taken, or refused by the port.
    fn end_loading(&mut self, taken: bool) {
        let shown = self.resolution();
        let Some(counts) = &mut self.internal.other_counts else {
            return;
        };
        if let Some(loading) = counts.loading.take() {
            if taken {
                counts.now = loading.taken;
            } else {
                let recount = loading.refused.mres / counts.now.mres;
                self.internal.sent.recount(recount);
                counts.now = loading.refused;
            }
            if counts.now == shown {
                self.count_as_shown();
            }
        }
    }

    fn unload_refused(&mut self) {
        if self.internal.load_refused() {
            self.end_loading(false);
            let refused = &self.internal.refused;
            self.internal.load_sent.take_if(|sent| {
                let position = sent.position();
                let load = MotorCommand::SetPosition { position };
                refused.iter().flatten().any(|c| *c == load)
            });
        }
    }

    /// devMotorAsyn `update_values`' copy of the driver status into RMP,
    /// REP, MSTA and RVEL (devMotorAsyn.c:449-476), and what MSTA says of
    /// UEIP.
    fn store_status(&mut self, status: &asyn_rs::interfaces::motor::MotorStatus) {
        self.end_loading(true);
        // `(epicsInt32)floor(x + 0.5)`, half toward +inf and INT_MIN out of
        // range (x86) — not NINT, which the other raw conversions in this
        // file (rdif, rval, URIP rrbv) use.
        let rmp = epics_base_rs::types::c_cast::f64_to_i32((status.position() + 0.5).floor());
        if self.pos.rmp != rmp {
            self.pos.rmp = rmp;
            self.internal.put_posted |= m::POST_RMP;
        }
        let rep =
            epics_base_rs::types::c_cast::f64_to_i32((status.encoder_position() + 0.5).floor());
        if self.pos.rep != rep {
            self.pos.rep = rep;
            self.internal.put_posted |= m::POST_REP;
        }
        let msta = MstaFlags::from_status(status);
        // C process() 1277-1278, right after update_values.
        if msta != self.stat.msta {
            self.mark(m::MSTA);
        }
        self.stat.msta = msta;
        let contact = !msta.contains(MstaFlags::COMM_ERR);
        self.internal.away = !contact;
        if let Some(sent) = self.internal.load_sent.take_if(|_| contact) {
            // One of its own reads what it did or the place at ERES, to a count.
            let off = |count: f64| (f64::from(rep) - count).abs();
            let own = off(f64::from(sent.rep)) + 1.0;
            let own = own.min(off(sent.place / self.encoder_resolution()));
            self.internal.motor_counter = (off(sent.position()) < own).then_some(sent.mres);
        }
        self.stat.vbas_unsupported = !status.vbas_supported;
        // C devMotorAsyn.c:469-474.
        let rvel = epics_base_rs::types::c_cast::f64_to_i32(status.velocity().floor());
        if self.stat.rvel != rvel {
            self.stat.rvel = rvel;
            self.internal.put_posted |= m::POST_RVEL;
        }
        self.demote_ueip();
    }

    /// C 3671-3675: UEIP=Yes is demoted to No on any poll where the
    /// driver reports no encoder. This — not the put handler — is
    /// what vets a .db-loaded UEIP=Yes: dbLoadRecords writes field()
    /// values raw, and the first poll performs the encoder check.
    /// C posts the change without MARKing M_UEIP, so no re-anchor.
    fn demote_ueip(&mut self) {
        if self.conv.ueip == 1 && !self.stat.msta.contains(MstaFlags::ENCODER_PRESENT) {
            self.conv.ueip = 0;
            self.internal.put_posted |= m::UEIP_POSTED;
        }
    }

    /// C `process_motor_info` (motorRecord.cc:3652-3768), which reads the
    /// record alone: RMP, REP and MSTA as update_values last left them.
    pub(crate) fn process_motor_info_fields(&mut self, initcall: bool) {
        // Up to here they say what MOVN and DRBV do not yet.
        self.internal.in_flight = InFlight::Nothing;
        if self.internal.refused.as_ref().is_some_and(Vec::is_empty) {
            self.internal.loads.clear();
        }
        let msta = self.stat.msta;
        let (old_rrbv, old_drbv, old_rbv) = (self.pos.rrbv, self.pos.drbv, self.pos.rbv);
        let (old_tdir, old_movn) = (self.stat.tdir, self.stat.movn);
        let (old_hls, old_lls, old_athm) = (self.limits.hls, self.limits.lls, self.stat.athm);

        // C 3682: the RDBL read is skipped on the init call. A failed one
        // (3687-3697) flags the stop ahead of process()'s external-move
        // marking; the stop is consumed where the pass reaches do_work
        // (check_completion).
        if !self.derive_readback(self.conv.ueip == 1, self.conv.urip == 1 && !initcall)
            && !self.stat.mip.is_empty()
        {
            self.clear_buttons();
            // At rest there is nothing to stop, and a STOP would give up the
            // position that waits for it.
            if self.reports_motion(msta) || !self.loads_position() {
                self.ctrl.stop = 1;
                self.mark(m::STOP);
            }
        }

        // RBV from DRBV
        self.pos.rbv = coordinate::dial_to_user(self.pos.drbv, self.conv.dir, self.pos.off);
        // C 3711-3719.
        if self.pos.rrbv != old_rrbv {
            self.mark(m::RRBV);
        }
        if self.pos.drbv != old_drbv {
            self.mark(m::DRBV);
        }
        if self.pos.rbv != old_rbv {
            self.mark(m::RBV);
        }

        self.derive_diff();

        // MOVN: C uses RAW limit switches (rhls/rlls) with RAW cdir
        // Must compute ls_active BEFORE mapping limits to user coordinates
        let high_limit = msta.contains(MstaFlags::PLUS_LS);
        let low_limit = msta.contains(MstaFlags::MINUS_LS);
        let problem = msta.contains(MstaFlags::PROBLEM);
        let ls_active = self.limit_struck(msta);
        self.stat.movn = i16::from(self.reports_motion(msta));
        if self.stat.movn != old_movn {
            self.mark(m::MOVN);
        }
        // C 3744-3747: a struck limit in the commanded direction or a
        // driver problem releases every latched motion button, so the
        // stopped axis is not re-commanded on the next pass.
        if ls_active || problem {
            self.clear_buttons();
        }

        // C: ea063f5f (2008) — when the driver is moving but the record had no
        // pending motion, this is an externally initiated move (someone called
        // the controller directly, or another record drove the same axis).
        // C runs this in process() only, never at init_record.
        if !initcall && self.stat.movn != 0 && self.stat.dmov != 0 {
            std::hint::cold_path();
            if !self.stat.mip.contains(MipFlags::EXTERNAL) {
                self.stat.dmov = 0;
                self.stat.mip |= MipFlags::EXTERNAL;
                // C process 1316-1321: pp makes the stopped callback
                // post-process the move like any other.
                self.internal.pp = 1;
                self.mark(m::DMOV | m::MIP);
            }
        }

        // Raw limit switch readbacks (C 3727-3728), then the user-mapped
        // pair derives from them by DIR/MRES polarity (C 3733-3734:
        // hls = ((dir == Pos) == (mres >= 0)) ? rhls : rlls).
        self.limits.rhls = i16::from(high_limit);
        self.limits.rlls = i16::from(low_limit);
        if self.same_polarity() {
            self.limits.hls = self.limits.rhls;
            self.limits.lls = self.limits.rlls;
        } else {
            self.limits.hls = self.limits.rlls;
            self.limits.lls = self.limits.rhls;
        }
        if self.limits.hls != old_hls {
            self.mark(m::HLS);
        }
        if self.limits.lls != old_lls {
            self.mark(m::LLS);
        }

        // C: tdir = msta.RA_DIRECTION (from driver on every poll)
        self.stat.tdir = i16::from(msta.contains(MstaFlags::DIRECTION));
        if self.stat.tdir != old_tdir {
            self.mark(m::TDIR);
        }

        // C 3755-3762: ATHM tracks the motor's home switch — or the
        // encoder's home signal when UEIP=Yes — on every poll. It is
        // pure switch readback, not a "has homed" latch (that is MSTA
        // bit 14, RA_HOMED).
        self.stat.athm = i16::from(if self.conv.ueip != 0 {
            msta.contains(MstaFlags::EA_HOME)
        } else {
            msta.contains(MstaFlags::HOME_LS)
        });
        if self.stat.athm != old_athm {
            self.mark(m::ATHM);
        }

        if initcall {
            // C init_record 721-724, right after its process_motor_info(true):
            // DMOV starts done and MOVN clear whatever the driver reports; a
            // moving axis is picked up as external on the next pass.
            self.stat.dmov = 1;
            self.stat.movn = 0;
            self.mark(m::DMOV | m::MOVN);
        }
    }

    fn limit_struck(&self, msta: MstaFlags) -> bool {
        msta.contains(if self.stat.cdir != 0 {
            MstaFlags::PLUS_LS
        } else {
            MstaFlags::MINUS_LS
        })
    }

    /// C's MOVN for a status (3741-3748).
    pub(super) fn reports_motion(&self, msta: MstaFlags) -> bool {
        !(self.limit_struck(msta) || msta.intersects(MstaFlags::DONE | MstaFlags::PROBLEM))
    }

    /// DIFF and RDIF from DVAL and DRBV (C 3764-3767, init_record
    /// 727-730), marked whether or not they moved.
    pub(super) fn derive_diff(&mut self) {
        self.pos.diff = self.pos.dval - self.pos.drbv;
        // C: rdif = NINT(diff / mres) -- raw step difference
        self.pos.rdif = if self.conv.mres != 0.0 {
            coordinate::to_long((self.pos.diff / self.conv.mres).round())
        } else {
            0
        };
        self.mark(m::DIFF | m::RDIF);
    }

    /// MOVN is 0 too between a command and the first status after it.
    pub(super) fn at_rest(&self) -> bool {
        self.stat.movn == 0 && self.internal.in_flight == InFlight::Nothing
    }

    /// The same beside a load on its way.
    pub(super) fn stands(&self) -> bool {
        self.stat.movn == 0 && self.internal.in_flight != InFlight::Motion
    }

    pub(super) fn resolution(&self) -> Resolution {
        Resolution {
            mres: self.conv.mres,
            eres: self.conv.eres,
        }
    }

    /// The resolution of RMP and REP.
    pub(super) fn counted_in(&self) -> Resolution {
        let other = self.internal.other_counts.as_ref();
        other.map_or_else(|| self.resolution(), |c| c.now)
    }

    /// MRES where there is no usable ERES.
    pub(super) fn encoder_resolution(&self) -> f64 {
        let Resolution { mres, eres } = self.counted_in();
        if eres.is_finite() && eres != 0.0 {
            eres
        } else {
            mres
        }
    }

    /// Whether the user's high limit switch is the controller's.
    pub(crate) fn same_polarity(&self) -> bool {
        (self.conv.dir == MotorDir::POS) == (self.counted_in().mres >= 0.0)
    }

    /// CDIR of a dial stroke.
    pub(super) fn raw_forward(&self, stroke: f64) -> bool {
        stroke / self.sent_in().mres >= 0.0
    }

    /// CDIR of the whole steps left (C 2526, 1331): less than half a step
    /// down is forward.
    pub(super) fn raw_error_forward(&self) -> bool {
        self.pos.rdif == 0 || self.raw_forward(self.pos.diff)
    }

    /// The resolution the controller counts in when a command gets to it.
    pub(super) fn sent_in(&self) -> Resolution {
        let other = self.internal.other_counts.as_ref();
        other.map_or_else(
            || self.resolution(),
            |c| c.loading.map_or(c.now, |loading| loading.taken),
        )
    }

    /// Nothing is gone to any more: the targets take the place of the axis.
    pub(super) fn take_place(&mut self) {
        self.internal.asked.admit(None);
        self.leave_for_place();
        self.settle_place();
    }

    /// What a stop under way leaves behind is for `end_stop` to say.
    pub(super) fn leave_for_place(&mut self) {
        if self.internal.sent.phase != Phase::Stopping {
            self.internal.sent.phase = Phase::Left;
        }
    }

    /// The only way a readback becomes a target after init: never that of a
    /// moving axis, nor one that cannot be read. A command whose first status is
    /// still to come may move the axis yet, so there it stays owed, as it does in
    /// a settle delay, which has nothing to retry then, and it ends no stop.
    pub(super) fn settle_place(&mut self) {
        let phase = self.internal.sent.phase;
        if matches!(phase, Phase::Stopping | Phase::Left)
            && self.stat.movn == 0
            && !self.readback_fails()
        {
            self.sync_positions();
            if phase == Phase::Stopping || !self.at_rest() || self.settles() {
                self.internal.sent.phase = phase;
            }
            self.mark(m::DIFF | m::RDIF);
        }
    }

    /// Between the callbacks, which derive it themselves.
    pub(super) fn refresh_readback(&mut self) {
        if self.derive_readback(self.conv.ueip != 0, self.conv.urip != 0) {
            self.pos.rbv = coordinate::dial_to_user(self.pos.drbv, self.conv.dir, self.pos.off);
            self.mark(m::RRBV | m::DRBV | m::RBV);
        }
    }

    /// Sync all positions from readback.
    pub fn sync_positions(&mut self) {
        self.sync_targets();
        self.pos.diff = 0.0;
        self.pos.rdif = 0;
    }

    /// C's readback chain (process_motor_info 3676-3709, syncTargetPosition
    /// 4423-4445): REP at ERES under `encoder`, the RDBL read at RRES/MRES
    /// under `urip`, else RMP at MRES. The callers test UEIP and URIP as
    /// their C site does: `== Yes` in process_motor_info, truth in
    /// syncTargetPosition. False when the RDBL read failed, which leaves
    /// RRBV and DRBV as they were.
    pub(crate) fn derive_readback(&mut self, encoder: bool, urip: bool) -> bool {
        let urip = urip && !encoder;
        if urip && self.conv.rdbl_error {
            return false;
        }
        let mres = self.counted_in().mres;
        self.pos.rrbv = if encoder { self.pos.rep } else { self.pos.rmp };
        if let Some(rdbl_value) = self.conv.rdbl_value.filter(|_| urip) {
            self.pos.rrbv = coordinate::to_long(((rdbl_value * self.conv.rres) / mres).round());
        }
        let resolution = if encoder {
            self.encoder_resolution()
        } else {
            mres
        };
        self.pos.drbv = coordinate::raw_to_dial(self.pos.rrbv, resolution);
        true
    }

    /// The drive values and their lasts take the readback (C 4451-4456).
    pub(crate) fn sync_targets(&mut self) {
        self.pos.dval = self.pos.drbv;
        self.pos.val = self.pos.rbv;
        // C 712/843/4455: the synced RVAL is the raw MOTOR command
        // equivalent of the dial value — NINT(dval/mres) — never RRBV,
        // which is encoder counts under UEIP=Yes (or the RDBL scaling
        // under URIP) and differs whenever ERES != MRES.
        self.pos.rval = coordinate::to_long((self.pos.dval / self.conv.mres).round());
        self.save_lasts();
        self.internal.sent = Sent::rested(self.pos.dval);
        self.mark(m::VAL | m::DVAL | m::RVAL);
    }

    /// What the drive fields hold is no longer new to do_work.
    pub(crate) fn save_lasts(&mut self) {
        self.internal.asked.end();
        self.internal.set_lval(self.pos.val);
        self.internal.ldvl = self.pos.dval;
        self.internal.lrvl = self.pos.rval;
    }

    /// C `init_record`'s device half (motorRecord.cc:645-733 with
    /// devMotorAsyn.c `init_controller`), run from the device init and never
    /// on a process pass: C processes a record only from its callbacks, and
    /// a record on a missing axis never gets one. The commands it returns
    /// are init_controller's writes, which have not run: the readback is
    /// `status`, and a position load among them stands in for it.
    pub fn initial_readback(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
    ) -> ProcessEffects {
        let (commands, loaded) = self.init_controller(status);
        self.init_readback(status, loaded);
        ProcessEffects {
            commands,
            ..ProcessEffects::default()
        }
    }

    /// C `init_record` up to motorRecord's `update_values` (motorRecord.cc:
    /// 645-690): the dset's init on the status `readGenericPointer` read,
    /// devMotorAsyn's `init_controller` (devMotorAsyn.c:166-239). Its writes,
    /// and the autosaved DVAL the position load among them restores.
    ///
    /// On entry `self.pos.dval` holds the autosave-restored target (or 0 if
    /// none). C: `devMotorAsyn.c::init_controller` consults RSTM to decide
    /// whether to push that value back into the driver instead of adopting
    /// the driver's current readback.
    pub(crate) fn init_controller(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
    ) -> (Vec<MotorCommand>, Option<f64>) {
        let mut commands = Vec::new();
        // No put precedes init_record in C: a pass-0 restore is a plain
        // field write, not a move.
        self.last_write = None;
        self.finish_init();

        let autosaved_dval = self.pos.dval;
        let autosaved_rval = self.pos.rval;

        // devMotorSim has no init_controller (devMotorSim.c init_record):
        // no ratio download and no position restore.
        let init_controller = !self.trace().is_motor_interface();

        // C init_controller (devMotorAsyn.c:183-198) downloads the encoder
        // ratio before anything else, parked write or not.
        let ratio = if self.conv.eres == 0.0 {
            1.0
        } else {
            self.conv.mres / self.conv.eres
        };
        if init_controller {
            commands.push(MotorCommand::InitEncoderRatio { ratio });
        }

        let restore = init_controller
            && self.restores_position(status.position(), autosaved_dval, autosaved_rval);
        if restore {
            // Tell the driver to redefine its current position to the
            // autosaved DVAL.
            commands.push(MotorCommand::InitPosition {
                position: self.raw_position(autosaved_dval),
            });
        } else {
            let rdbd = self.retry.rdbd.abs().max(self.conv.mres.abs());
            self.trace().print(
                asyn_rs::trace::TraceMask::FLOW,
                self.trace().status_reason(),
                format_args!(
                    "devMotorAsyn::init_controller, {} setting of position not required, position={:.6}, mres={:.6}, dval={:.6}, rdbd={:.6}",
                    self.trace().record(),
                    CFloat(status.position()),
                    CFloat(self.conv.mres),
                    CFloat(autosaved_dval),
                    CFloat(rdbd),
                ),
            );
        }
        (commands, restore.then_some(autosaved_dval))
    }

    /// C `motor_init_record_com`'s programming (motordevCom.cc:270-347),
    /// decided before init_record's `process_motor_info` from the status
    /// its `get_axis_info` read: None when it programs nothing, else what
    /// it sends, each its own transaction, ahead of the round's GET_INFO.
    pub(crate) fn init_record_com(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
    ) -> Option<Vec<MotorCommand>> {
        // No put precedes init_record in C: a pass-0 restore is a plain
        // field write, not a move.
        self.last_write = None;
        self.finish_init();

        let mut commands = Vec::new();
        if !self.links.init.is_empty() {
            commands.push(MotorCommand::Primitive {
                init: self.links.init.clone(),
            });
        }
        // C sends the encoder and motor pulses per unit, whose ratio this
        // is, only for an encoder in use, defending the division in the
        // record's own fields.
        if status.has_encoder && self.conv.ueip != 0 {
            if self.conv.mres.abs() < 1e-9 {
                self.conv.mres = 1.0;
            }
            if self.conv.eres.abs() < 1e-9 {
                self.conv.eres = self.conv.mres;
            }
            commands.push(MotorCommand::InitEncoderRatio {
                ratio: (self.conv.mres / self.conv.eres).abs(),
            });
        }
        if self.restores_position(status.position(), self.pos.dval, self.pos.rval) {
            commands.push(MotorCommand::InitPosition {
                position: self.raw_position(self.pos.dval),
            });
        }
        if status.gain_support {
            let gains = [
                (PidGainKind::Proportional, self.pid.pcof),
                (PidGainKind::Integral, self.pid.icof),
                (PidGainKind::Derivative, self.pid.dcof),
            ];
            commands.extend(
                gains
                    .into_iter()
                    .filter(|&(_, gain)| gain > 0.0)
                    .map(|(kind, gain)| MotorCommand::SetPidGain { kind, gain }),
            );
        }
        (status.gain_support || !commands.is_empty()).then_some(commands)
    }

    /// The RSTM switch (motordevCom.cc:291-311, devMotorAsyn.c:199-220) on
    /// the motor's raw position: whether init pushes the autosaved DVAL
    /// into the driver.
    fn restores_position(
        &self,
        motor_position: f64,
        autosaved_dval: f64,
        autosaved_rval: i32,
    ) -> bool {
        // rdbd = max(|RDBD|, |MRES|); dval_non_zero_pos_near_zero is true when
        // the autosaved DVAL is meaningful but the driver currently sits near
        // zero (i.e. the controller lost its position across the IOC restart).
        //
        // C compares `fabs(status.position * mres)` — the motor position,
        // not DRBV, which follows the encoder when UEIP=Yes. `use_rel` reads
        // UEIP before process_motor_info overrides it for a missing encoder.
        let rdbd = self.retry.rdbd.abs().max(self.conv.mres.abs());
        let motor_dial = motor_position * self.conv.mres;
        let dval_non_zero_pos_near_zero =
            autosaved_dval.abs() > rdbd && self.conv.mres != 0.0 && motor_dial.abs() < rdbd;
        let restore = self
            .conv
            .rstm
            .should_restore(self.use_relative_moves(), dval_non_zero_pos_near_zero);

        // epics-modules/motor #231 — if LOAD_POS is blocked for this axis
        // (absolute encoder), never push a SetPosition; adopt driver readback.
        //
        // epics-modules/motor #196 — guard against an MRES change since the
        // autosave was written. If both DVAL and RVAL were autosaved, they
        // must satisfy DVAL ≈ RVAL * MRES under the *current* MRES. A mismatch
        // means MRES changed; restoring would place the axis at the wrong
        // position, so skip the restore and adopt the driver readback instead.
        // C init_controller has no such check, so nothing to print.
        //
        // A C defect not copied: init_controller (devMotorAsyn.c:199-223)
        // and motor_init_record_com (motordevCom.cc:291-311) write a NaN
        // DVAL as the controller position under Always or a Conditional
        // use_rel, an infinite one under NearZero too, and under Always one
        // with no epicsInt32 step count (DVAL 10 at MRES 1e-9 loads 1e10);
        // motorSim then reads -2147483648 everywhere. A DVAL load_admissible
        // refuses is restored under no RSTM; the readback is taken.
        restore
            && self.load_admissible(autosaved_dval)
            && !self.conv.loadpos_blocked
            && (autosaved_rval == 0
                || (autosaved_rval as f64 * self.conv.mres - autosaved_dval).abs() <= rdbd)
    }

    /// C `init_record` from `update_values` on (motorRecord.cc:690-733):
    /// `process_motor_info(pmr, true)` on `status`, the readback the init
    /// writes left, then VAL/DVAL/RVAL from it unless closed-loop OMSL.
    /// `loaded` is the DVAL of a position load that has not run, which the
    /// readback does not show yet.
    pub(crate) fn init_readback(
        &mut self,
        status: &asyn_rs::interfaces::motor::MotorStatus,
        loaded: Option<f64>,
    ) {
        // C init_record runs `process_motor_info(pmr, true)` — the init call
        // skips URIP RDBL scaling and seeds the readback from motor position.
        self.process_motor_info_initcall(status, true);
        self.init_drive_values(loaded);
    }

    /// C init_record's half after devMotorAsyn's `bad:` arm returns 0
    /// (devMotorAsyn.c:432-434): update_values copies nothing, so
    /// process_motor_info(true) reads the record's own RMP, REP and MSTA,
    /// and the drive values take that readback.
    pub(crate) fn init_without_device(&mut self) {
        self.finish_init();
        self.demote_ueip();
        self.process_motor_info_fields(true);
        self.init_drive_values(None);
    }

    /// C init_record after process_motor_info(true) (706-714, 727-733):
    /// the drive values take the readback, or the `loaded` DVAL, unless
    /// closed-loop OMSL keeps the DOL's; DIFF and the lasts follow.
    fn init_drive_values(&mut self, loaded: Option<f64>) {
        // C init_record loads a CONSTANT DOL into VAL (677-681) and then
        // adopts the readback into VAL/DVAL/RVAL unless closed-loop OMSL
        // (706-714), where the drive values stay the DOL's.
        if self.links.omsl != 1 {
            if let Some(dval) = loaded {
                self.pos.dval = dval;
                self.pos.val = coordinate::dial_to_user(dval, self.conv.dir, self.pos.off);
                if let Ok(rval) = coordinate::dial_to_raw(dval, self.conv.mres) {
                    self.pos.rval = rval;
                }
            } else {
                self.sync_positions();
            }
        } else {
            self.seed_val_from_dol();
            // A C defect not copied: closed loop keeps a loaded NaN or
            // infinite VAL or DVAL (706-714); each takes the readback, the
            // autosaved DVAL after a restore as above.
            let readback = loaded.unwrap_or(self.pos.drbv);
            if !self.pos.val.is_finite() {
                self.pos.val = coordinate::dial_to_user(readback, self.conv.dir, self.pos.off);
                self.mark(m::VAL);
            }
            if !self.pos.dval.is_finite() {
                self.pos.dval = readback;
                self.mark(m::DVAL);
            }
        }
        self.derive_diff();
        self.save_lasts();
        self.internal.sent = Sent::rested(self.pos.dval);
        self.internal.other_counts = loaded.map(|_| OtherCounts {
            limits: false,
            now: self.resolution(),
            loading: Some(Loading {
                taken: self.resolution(),
                refused: self.resolution(),
            }),
        });
    }
}
