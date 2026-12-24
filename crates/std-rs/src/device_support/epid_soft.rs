use std::time::Instant;

use epics_base_rs::error::{CaResult, DbStatus};
use epics_base_rs::server::device_support::{DeviceReadOutcome, DeviceSupport, DeviceUdf};
use epics_base_rs::server::record::Record;

use crate::records::epid::{Course, EpidRecord};

/// `do_pid`'s `return(1)` for a pass inside MDT (`devEpidSoft.c:125`).
const SUB_MDT: DbStatus = match DbStatus::new(1) {
    Some(s) => s,
    None => unreachable!(),
};

/// Soft Channel device support for the epid record.
///
/// Implements the PID and MaxMin feedback algorithms.
/// Ported from `devEpidSoft.c`.
///
/// PID algorithm:
/// ```text
/// E(n) = Setpoint - ControlledValue
/// P(n) = KP * E(n)
/// I(n) = I(n-1) + KP * KI * E(n) * dT  (with anti-windup)
/// D(n) = KP * KD * (E(n) - E(n-1)) / dT
/// Output = P + I + D
/// ```
pub struct EpidSoftDeviceSupport;

impl Default for EpidSoftDeviceSupport {
    fn default() -> Self {
        Self::new()
    }
}

impl EpidSoftDeviceSupport {
    pub fn new() -> Self {
        Self
    }

    /// Execute the PID algorithm on the epid record.
    /// This is the core computation, equivalent to `do_pid()` in devEpidSoft.c.
    pub fn do_pid(epid: &mut EpidRecord) {
        // OUTL-write ownership: clear at entry so every early return
        // below (CONSTANT INP, sub-MDT) leaves the framework OUTL write
        // suppressed. C performs the OUTL `dbPutLink` only at the very
        // end of `do_pid` and only when `fbon` (`devEpidSoft.c:220`); a
        // sub-MDT (`:125`) or CONSTANT-INP (`:110-112`) return happens
        // before that line. `epid.set_outl_write(...)` at the success
        // path re-enables it per `fbon`.
        epid.set_outl_write(false);
        epid.pid_status = Ok(());
        let ct = epid.pid_now.take().unwrap_or_else(Instant::now);
        // C `devEpidSoft.c:110-112`:
        //   if (pepid->inp.type == CONSTANT) { /* nothing to control */
        //       if (recGblSetSevr(pepid,SOFT_ALARM,INVALID_ALARM)) return(0);
        //   }
        // A CONSTANT `INP` link is a literal value, not a PV to read —
        // there is nothing to feed back on, so PID is skipped and the
        // record is flagged SOFT/INVALID. The `before_outputs` hook
        // raises the severity from this flag. C's CONSTANT includes
        // an empty INP (`dbStaticLib.c:2346-2349`).
        if epics_base_rs::server::record::parse_link_v2(&epid.inp).is_constant_type() {
            epid.inp_constant = true;
            epid.hold(ct);
            return;
        }
        epid.inp_constant = false;
        // The input stage's TRIG put and INP read, which C makes here.
        match epid.course.take() {
            Some(Course::TrigFailed(status)) => {
                epid.link_failed = true;
                epid.pid_status = Err(status);
                epid.hold(ct);
                return;
            }
            Some(Course::InpFailed) => {
                epid.link_failed = true;
                epid.hold(ct);
                return;
            }
            _ => {}
        }

        // Previous controlled value, maintained by
        // `EpidRecord::update_monitors()`.
        // The MaxMin sign-detection in `fmod==1` needs the value from the
        // *previous* cycle, not the current CVAL. Reading `epid.cval` for
        // both would make `e = cval - pcval` identically 0.0. This matches
        // the in-tree fast path `epid_fast.rs` which uses `pcval = self.cval`
        // captured before `self.cval = cval`.
        let pcval = epid.pcval;
        let setp = epid.val;
        let cval = epid.cval;

        // Compute delta time
        let Some(dt) = epid.dt_at(ct) else {
            // No other pass may follow before the input is a number again.
            if epid.fmod == 0 && (setp - cval).is_nan() {
                epid.calc_failed = true;
                epid.hold(ct);
            }
            epid.pid_status = Err(SUB_MDT);
            return;
        };

        let kp = epid.kp;
        let ki = epid.ki;
        let kd = epid.kd;
        let ep = epid.err;
        let mut oval = epid.oval;
        let mut p = epid.p;
        let mut i = epid.i;
        let mut d = epid.d;
        // C `devEpidSoft.c:98` declares `double e = 0.;` at function scope.
        // `devEpidSoft.c:208` writes `pepid->err = e;` *unconditionally*,
        // regardless of feedback mode. So ERR must always be assigned:
        //   - PID mode      → e = setp - cval (devEpidSoft.c:139)
        //   - MaxMin, FB on after the OFF->ON edge → e = cval - pcval
        //     (devEpidSoft.c:186)
        //   - MaxMin bumpless edge / MaxMin FB off / invalid mode → e = 0.0
        //     (the initial value from devEpidSoft.c:98 is never overwritten)
        let mut e = 0.0_f64;

        match epid.fmod {
            0 => {
                // PID mode
                e = setp - cval;
                let de = e - ep;
                p = kp * e;

                // Integral term with sanity checks
                let di = kp * ki * e * dt;
                if epid.fbon != 0 {
                    if epid.fbop == 0 {
                        // Feedback just transitioned OFF -> ON (bumpless
                        // turn-on). C `devEpidSoft.c:153-158`:
                        //   if (pepid->outl.type != CONSTANT) {
                        //       if (dbGetLink(&pepid->outl,DBR_DOUBLE,&i,..))
                        //           recGblSetSevr(...,LINK_ALARM,INVALID);
                        //   }
                        // — the integral term is seeded from the OUTL
                        // output link's *actual current value* so the loop
                        // turns on without a bump. `outl_seed` is `None` for a
                        // CONSTANT/empty OUTL (nothing was read), and then `i`
                        // keeps its prior value — C's `outl.type != CONSTANT`
                        // guard. (`i` was loaded from `epid.i` above.)
                        if let Some(seed) = epid.outl_seed {
                            i = seed;
                        }
                    } else {
                        // Anti-windup: only accumulate integral if output not saturated,
                        // or if the integral change would move away from saturation.
                        if (oval > epid.drvl && oval < epid.drvh)
                            || (oval >= epid.drvh && di < 0.0)
                            || (oval <= epid.drvl && di > 0.0)
                        {
                            i += di;
                            if i < epid.drvl {
                                i = epid.drvl;
                            }
                            if i > epid.drvh {
                                i = epid.drvh;
                            }
                        }
                    }
                }
                // If KI is zero, zero the integral term
                if ki == 0.0 {
                    i = 0.0;
                }
                // Derivative term
                let de_dt = epid
                    .ct
                    .map_or(0.0, |at| ct.duration_since(at).as_secs_f64());
                d = if de_dt > 0.0 && kp * kd != 0.0 {
                    kp * kd * (de / de_dt)
                } else {
                    0.0
                };
                oval = p + i + d;
            }
            1 => {
                // MaxMin mode
                if epid.fbon != 0 {
                    if epid.fbop == 0 {
                        // Feedback just transitioned OFF -> ON (bumpless
                        // turn-on). C `devEpidSoft.c:178-184` /
                        // `devEpidSoftCallback.c:214-220`:
                        //   if (pepid->outl.type != CONSTANT) {
                        //       if (dbGetLink(&pepid->outl,DBR_DOUBLE,
                        //                     &oval,..))
                        //           recGblSetSevr(...,LINK_ALARM,INVALID);
                        //   }
                        // — the output is seeded from the OUTL output link's
                        // *actual current value*. `outl_seed` is `None` for a
                        // CONSTANT/empty OUTL (nothing was read), and then OVAL keeps its
                        // prior value — C's `outl.type != CONSTANT` guard.
                        oval = epid.outl_seed.unwrap_or(epid.oval);
                    } else {
                        e = cval - pcval;
                        let sign = if d > 0.0 { 1.0 } else { -1.0 };
                        let sign = if (kp > 0.0 && e < 0.0) || (kp < 0.0 && e > 0.0) {
                            -sign
                        } else {
                            sign
                        };
                        d = kp * sign;
                        oval = epid.oval + d;
                    }
                }
            }
            _ => {
                tracing::warn!("Invalid feedback mode {} in epid record", epid.fmod);
            }
        }

        // C carries a NaN on in I and OVAL, and no later pass gets it out.
        if e.is_nan() || oval.is_nan() {
            epid.calc_failed = true;
            epid.hold(ct);
            return;
        }

        // Clamp output to drive limits
        if oval > epid.drvh {
            oval = epid.drvh;
        }
        if oval < epid.drvl {
            oval = epid.drvl;
        }

        // Update record fields — C `devEpidSoft.c:206-209`.
        epid.computed(ct, dt);
        // C `devEpidSoft.c:208` writes ERR unconditionally for every mode.
        epid.err = e;
        epid.cval = cval;

        // Apply output deadband
        if epid.odel == 0.0 || (epid.oval - oval).abs() > epid.odel {
            epid.oval = oval;
        }

        epid.p = p;
        epid.i = i;
        epid.d = d;
        epid.fbop = epid.fbon;

        // C `devEpidSoft.c:218-224` / `devEpidSoftCallback.c:254-258`:
        //   if (pepid->fbon && (pepid->outl.type != CONSTANT))
        //       dbPutLink(&pepid->outl, DBR_DOUBLE, &pepid->oval, 1);
        // The OUTL write is reached only here (after the early returns)
        // and only with feedback ON. The framework performs the actual
        // `dbPutLink` via `multi_output_links`; gate it on `fbon`. The
        // `outl.type != CONSTANT` half is the framework's no-op on a
        // constant/empty OUTL link.
        epid.set_outl_write(epid.fbon != 0);
    }
}

impl DeviceSupport for EpidSoftDeviceSupport {
    fn dtyp(&self) -> &str {
        "Epid Soft"
    }

    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        let epid = record
            .as_any_mut()
            .and_then(|a| a.downcast_mut::<EpidRecord>())
            .expect("EpidSoftDeviceSupport requires an EpidRecord");

        Self::do_pid(epid);
        // C `devEpidSoft.c::read_epid` never touches `pepid->udf` on any of
        // its return paths (`:85`, `:111-115`, `:225`) — the only clears are
        // `epidRecord.c:163` at init and `:193` on a successful closed-loop
        // STPL fetch. `Untouched` says exactly that, and epid keeps the
        // framework's default re-derive, so the observable is unchanged.
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }

    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Input::{Constant, InpFailed, Number, TrigFailed};
    use epics_base_rs::runtime::time::{deadline_after, duration_from_secs};

    #[derive(Clone, Copy, Debug)]
    enum Input {
        Number(f64),
        InpFailed,
        TrigFailed,
        Constant,
    }

    const NAN: Input = Number(f64::NAN);

    struct Loop {
        rec: EpidRecord,
        start: Instant,
    }

    impl Loop {
        /// Feedback on, setpoint 5, KP 2, KI 1, KD 3.
        fn new(fmod: i16) -> Self {
            let mut rec = EpidRecord::default();
            (rec.fmod, rec.fbon, rec.fbop) = (fmod, 1, 1);
            (rec.drvl, rec.drvh) = (-1e9, 1e9);
            (rec.val, rec.kp, rec.ki, rec.kd) = (5.0, 2.0, 1.0, 3.0);
            Self {
                rec,
                start: Instant::now(),
            }
        }

        fn pass(&mut self, second: f64, input: Input) {
            let rec = &mut self.rec;
            rec.inp = "SENSOR".into();
            rec.course = Some(Course::Run);
            match input {
                Number(cval) => rec.cval = cval,
                InpFailed => rec.course = Some(Course::InpFailed),
                TrigFailed => rec.course = Some(Course::TrigFailed(SUB_MDT)),
                Constant => rec.inp = "3".into(),
            }
            rec.pid_now = Some(deadline_after(self.start, duration_from_secs(second)));
            EpidSoftDeviceSupport::do_pid(rec);
            rec.update_monitors();
        }

        /// Passes with CVAL 1, whose DI is 8 per second.
        fn run(&mut self, seconds: &[f64]) {
            for &second in seconds {
                self.pass(second, Number(1.0));
            }
        }

        fn dt_i(&self) -> [f64; 2] {
            [self.rec.dt, self.rec.i]
        }
    }

    #[test]
    fn after_a_gap_i_takes_one_interval_and_d_the_time_between_its_errors() {
        for [first, last] in [
            [InpFailed, InpFailed],
            [NAN, NAN],
            [InpFailed, NAN],
            [NAN, InpFailed],
            [TrigFailed, TrigFailed],
            [Constant, Constant],
        ] {
            let mut pid = Loop::new(0);
            pid.run(&[0.0, 1.0]);
            pid.pass(2.0, first);
            pid.pass(601.0, last);
            assert_eq!(pid.dt_i(), [1.0, 8.0], "{first:?}, {last:?}");
            pid.pass(602.0, Number(0.0));
            assert_eq!(pid.dt_i(), [1.0, 18.0], "{first:?}, {last:?}");
            assert_eq!(pid.rec.d, 6.0 * (1.0 / 601.0), "{first:?}, {last:?}");
            pid.run(&[603.0]);
            assert_eq!(pid.dt_i(), [1.0, 26.0], "{first:?}, {last:?}");
        }
    }

    #[test]
    fn i_takes_the_time_up_to_the_first_pass_without_a_measurement() {
        let cases: [(f64, &[f64], &[f64], f64); 8] = [
            (0.0, &[0.0, 1.0], &[2.0], 1.0),
            (0.0, &[0.0, 1.0], &[1.5], 0.5),
            (0.0, &[0.0, 1.0], &[2.0, 200.0, 400.0], 1.0),
            (0.0, &[0.0, 1.0, 1.25], &[2.0], 0.75),
            (0.0, &[0.0], &[1.0], 1.0),
            (1.0, &[0.0, 1.0], &[1.5], 1.0),
            (1.0, &[0.0, 1.0], &[3.0], 2.0),
            // CA notices a dead host after EPICS_CA_CONN_TMO.
            (0.0, &[0.0, 1.0], &[46.0], 45.0),
        ];
        for held in [InpFailed, NAN] {
            for (mdt, before, gone, dt) in cases {
                let mut pid = Loop::new(0);
                pid.rec.mdt = mdt;
                pid.run(before);
                let i = pid.rec.i + 8.0 * dt;
                for &second in gone {
                    pid.pass(second, held);
                    assert!(pid.rec.link_failed || pid.rec.calc_failed, "{held:?}");
                }
                pid.run(&[602.0]);
                assert_eq!(pid.dt_i(), [dt, i], "{held:?}, {before:?}, {gone:?}");
            }
        }
    }

    #[test]
    fn i_moves_when_no_two_good_passes_ever_follow_each_other() {
        for held in [InpFailed, NAN] {
            for (mdt, every, gone, dt) in [
                (0.0, 2.0, 1.0, 1.0),
                (0.0, 1.0, 0.75, 0.75),
                (1.5, 2.0, 1.0, 1.5),
                (10.25, 11.0, 0.5, 10.25),
            ] {
                let mut pid = Loop::new(0);
                pid.rec.mdt = mdt;
                pid.run(&[0.0]);
                for k in 1..=3 {
                    let back = every * f64::from(k);
                    pid.pass(back - every + gone, held);
                    pid.run(&[back]);
                    let i = 8.0 * dt * f64::from(k);
                    assert_eq!(pid.dt_i(), [dt, i], "{held:?}, MDT {mdt}, {gone}");
                }
            }
        }
    }

    #[test]
    fn a_gap_before_the_first_pid_pass_is_no_interval() {
        for held in [InpFailed, NAN] {
            for (gone, back) in [(&[0.0][..], 0.5), (&[0.0, 300.0], 602.0)] {
                let mut pid = Loop::new(0);
                pid.rec.mdt = 1.0;
                for &second in gone {
                    pid.pass(second, held);
                }
                pid.run(&[back]);
                assert_eq!([pid.rec.dt, pid.rec.i, pid.rec.d], [0.0; 3], "{held:?}");
                assert_eq!(pid.rec.p, 8.0, "{held:?}");
                pid.run(&[back + 2.0]);
                assert_eq!(pid.dt_i(), [2.0, 16.0], "{held:?}");
            }
        }
    }

    #[test]
    fn a_gap_shorter_than_mdt_takes_nothing_from_i() {
        for held in [InpFailed, NAN] {
            let mut pid = Loop::new(0);
            pid.rec.mdt = 10.0;
            pid.run(&[0.0, 10.0]);
            pid.pass(10.5, held);
            pid.run(&[11.0, 19.5]);
            assert_eq!(pid.dt_i(), [10.0, 80.0], "{held:?}");
            pid.run(&[20.0]);
            assert_eq!(pid.dt_i(), [10.0, 160.0], "{held:?}");
        }
    }

    /// `devEpidSoft.c:121-125`: a record nobody processed integrates it all.
    #[test]
    fn a_time_without_passes_is_the_interval_of_the_next() {
        let mut pid = Loop::new(0);
        pid.run(&[0.0, 1.0, 601.0]);
        assert_eq!(pid.dt_i(), [600.0, 4808.0]);
        pid.pass(602.0, InpFailed);
        pid.run(&[603.0]);
        assert_eq!(pid.dt_i(), [1.0, 4816.0]);
    }

    #[test]
    fn mdt_counts_from_the_last_pid_pass_whatever_was_held_since() {
        for held in [InpFailed, NAN] {
            let mut pid = Loop::new(0);
            pid.rec.mdt = 1.0;
            pid.run(&[0.0, 1.0]);
            pid.pass(1.75, held);
            pid.run(&[1.875]);
            assert_eq!(pid.rec.pid_status, Err(SUB_MDT), "{held:?}");
            assert_eq!(pid.dt_i(), [1.0, 8.0], "{held:?}");
            pid.run(&[2.0]);
            assert_eq!(pid.dt_i(), [1.0, 16.0], "{held:?}");
            pid.pass(3.5, held);
            pid.run(&[3.75]);
            assert_eq!(pid.dt_i(), [1.5, 28.0], "{held:?}");
        }
    }

    #[test]
    fn max_min_goes_on_from_the_last_value_that_was_a_number() {
        for held in [InpFailed, NAN] {
            let mut pid = Loop::new(1);
            pid.rec.d = 2.0;
            pid.pass(0.0, Number(10.0));
            pid.pass(1.0, held);
            assert_eq!(pid.rec.oval, 2.0, "{held:?}");
            pid.pass(600.0, Number(11.0));
            assert_eq!([pid.rec.err, pid.rec.oval], [1.0, 4.0], "{held:?}");
            pid.pass(601.0, held);
            pid.pass(602.0, Number(9.0));
            assert_eq!([pid.rec.err, pid.rec.oval], [-2.0, 2.0], "{held:?}");
        }
    }
}
