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
            return;
        }
        epid.inp_constant = false;
        // The input stage's TRIG put and INP read, which C makes here.
        match epid.course.take() {
            Some(Course::TrigFailed(status)) => {
                epid.link_failed = true;
                epid.pid_status = Err(status);
                return;
            }
            Some(Course::InpFailed) => {
                epid.link_failed = true;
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
        let ct = epid.pid_now.take().unwrap_or_else(Instant::now);
        let Some(dt) = epid.dt_at(ct) else {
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
                    .err_at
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
        epid.ct = Some(ct);
        epid.err_at = Some(ct);
        epid.dt = dt;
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
    use epics_base_rs::runtime::time::deadline_after;
    use std::time::Duration;

    fn passes(rec: &mut EpidRecord, samples: &[(u64, f64)]) {
        let start = Instant::now();
        for &(second, cval) in samples {
            rec.cval = cval;
            rec.pid_now = Some(deadline_after(start, Duration::from_secs(second)));
            EpidSoftDeviceSupport::do_pid(rec);
            rec.update_monitors();
        }
    }

    fn feedback_on(fmod: i16) -> EpidRecord {
        let mut rec = EpidRecord::default();
        rec.inp = "SENSOR".into();
        (rec.fmod, rec.fbon, rec.fbop) = (fmod, 1, 1);
        (rec.drvl, rec.drvh) = (-1e9, 1e9);
        (rec.val, rec.kp, rec.ki, rec.kd) = (5.0, 2.0, 1.0, 3.0);
        rec
    }

    #[test]
    fn after_held_passes_i_takes_one_interval_and_d_the_time_between_its_errors() {
        let mut rec = feedback_on(0);
        passes(
            &mut rec,
            &[
                (0, 1.0),
                (1, 1.0),
                (2, f64::NAN),
                (601, f64::NAN),
                (602, 0.0),
            ],
        );
        assert_eq!([rec.dt, rec.i, rec.d], [1.0, 18.0, 6.0 * (1.0 / 601.0)]);
    }

    #[test]
    fn a_held_first_pass_leaves_no_error_to_differentiate() {
        let mut rec = feedback_on(0);
        passes(&mut rec, &[(0, f64::NAN), (1, 1.0)]);
        assert_eq!([rec.dt, rec.i, rec.d], [1.0, 8.0, 0.0]);
    }

    #[test]
    fn max_min_compares_with_the_last_value_that_was_a_number() {
        let mut rec = feedback_on(1);
        rec.d = 2.0;
        passes(&mut rec, &[(0, 10.0), (1, f64::NAN)]);
        assert_eq!(rec.oval, 2.0);
        passes(&mut rec, &[(2, 11.0)]);
        assert_eq!([rec.err, rec.oval], [1.0, 4.0]);
        passes(&mut rec, &[(3, f64::NAN), (4, 9.0)]);
        assert_eq!([rec.err, rec.oval], [-2.0, 2.0]);
    }
}
