use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::recgbl::{rec_gbl_get_alarm_double, rec_gbl_get_graphic_double};
use epics_base_rs::types::{DbFieldType, EpicsValue, PvString};

use crate::asked::Drive;
use crate::coordinate;
use crate::fields::*;
use crate::flags::*;

use super::MotorRecord;
use super::dbd_generated::MOTOR_FIELDS;
use super::velocity::{FiniteVelocity, VelocityChange};

/// The motorRecord version this port tracks (C `#define VERSION 7.4`,
/// stamped into VERS at init_record:608; SPC_NOMOD).
pub(crate) const MOTOR_RECORD_VERSION: f32 = 7.4;

pub(crate) fn motor_get_field(rec: &MotorRecord, name: &str) -> Option<EpicsValue> {
    match name {
        // Position
        "VAL" => Some(EpicsValue::Double(rec.pos.val)),
        "RBV" => Some(EpicsValue::Double(rec.pos.rbv)),
        "RLV" => Some(EpicsValue::Double(rec.pos.rlv)),
        "OFF" => Some(EpicsValue::Double(rec.pos.off)),
        "DIFF" => Some(EpicsValue::Double(rec.pos.diff)),
        "RDIF" => Some(EpicsValue::Long(rec.pos.rdif)),
        "DVAL" => Some(EpicsValue::Double(rec.pos.dval)),
        "DRBV" => Some(EpicsValue::Double(rec.pos.drbv)),
        "RVAL" => Some(EpicsValue::Long(rec.pos.rval)),
        "RRBV" => Some(EpicsValue::Long(rec.pos.rrbv)),
        "RMP" => Some(EpicsValue::Long(rec.pos.rmp)),
        "REP" => Some(EpicsValue::Long(rec.pos.rep)),
        // Conversion
        "DIR" => Some(EpicsValue::Short(rec.conv.dir.0)),
        "FOFF" => Some(EpicsValue::Short(rec.conv.foff.0)),
        "FOF" => Some(EpicsValue::Short(rec.conv.fof)),
        "VOF" => Some(EpicsValue::Short(rec.conv.vof)),
        "SET" => Some(EpicsValue::Short(rec.conv.set)),
        "SSET" => Some(EpicsValue::Short(rec.conv.sset)),
        "SUSE" => Some(EpicsValue::Short(rec.conv.suse)),
        "IGSET" => Some(EpicsValue::Short(rec.conv.igset)),
        "MRES" => Some(EpicsValue::Double(rec.conv.mres)),
        "ERES" => Some(EpicsValue::Double(rec.conv.eres)),
        "SREV" => Some(EpicsValue::Long(rec.conv.srev)),
        "UREV" => Some(EpicsValue::Double(rec.conv.urev)),
        "UEIP" => Some(EpicsValue::Short(rec.conv.ueip)),
        "URIP" => Some(EpicsValue::Short(rec.conv.urip)),
        "RRES" => Some(EpicsValue::Double(rec.conv.rres)),
        "RDBL_VAL" => Some(EpicsValue::Double(rec.conv.rdbl_value.unwrap_or(0.0))),
        "RSTM" => Some(EpicsValue::Short(rec.conv.rstm.0)),
        "LOADPOS_BLOCK" => Some(EpicsValue::Short(if rec.conv.loadpos_blocked {
            1
        } else {
            0
        })),
        // Velocity
        "VELO" => Some(EpicsValue::Double(rec.vel.velo)),
        "VBAS" => Some(EpicsValue::Double(rec.vel.vbas)),
        "VMAX" => Some(EpicsValue::Double(rec.vel.vmax)),
        "S" => Some(EpicsValue::Double(rec.vel.s)),
        "SBAS" => Some(EpicsValue::Double(rec.vel.sbas)),
        "SMAX" => Some(EpicsValue::Double(rec.vel.smax)),
        "ACCL" => Some(EpicsValue::Double(rec.vel.accl)),
        "ACCS" => Some(EpicsValue::Double(rec.vel.accs)),
        "ACCU" => Some(EpicsValue::Short(rec.vel.accu.0)),
        "BVEL" => Some(EpicsValue::Double(rec.vel.bvel)),
        "BACC" => Some(EpicsValue::Double(rec.vel.bacc)),
        "HVEL" => Some(EpicsValue::Double(rec.vel.hvel)),
        "JVEL" => Some(EpicsValue::Double(rec.vel.jvel)),
        "JAR" => Some(EpicsValue::Double(rec.vel.jar)),
        "SBAK" => Some(EpicsValue::Double(rec.vel.sbak)),
        // Retry
        "BDST" => Some(EpicsValue::Double(rec.retry.bdst)),
        "FRAC" => Some(EpicsValue::Float(rec.retry.frac)),
        "RDBD" => Some(EpicsValue::Double(rec.retry.rdbd)),
        "SPDB" => Some(EpicsValue::Double(rec.retry.spdb)),
        "RTRY" => Some(EpicsValue::Short(rec.retry.rtry)),
        "RMOD" => Some(EpicsValue::Short(rec.retry.rmod.0)),
        "RCNT" => Some(EpicsValue::Short(rec.retry.rcnt)),
        "MISS" => Some(EpicsValue::Short(rec.retry.miss)),
        // Limits
        "HLM" => Some(EpicsValue::Double(rec.limits.hlm)),
        "LLM" => Some(EpicsValue::Double(rec.limits.llm)),
        "DHLM" => Some(EpicsValue::Double(rec.limits.dhlm)),
        "DLLM" => Some(EpicsValue::Double(rec.limits.dllm)),
        "RHLM" => Some(EpicsValue::Double(rec.limits.rhlm)),
        "RLLM" => Some(EpicsValue::Double(rec.limits.rllm)),
        "LVIO" => Some(EpicsValue::Short(rec.limits.lvio)),
        "HLS" => Some(EpicsValue::Short(rec.limits.hls)),
        "LLS" => Some(EpicsValue::Short(rec.limits.lls)),
        "RHLS" => Some(EpicsValue::Short(rec.limits.rhls)),
        "RLLS" => Some(EpicsValue::Short(rec.limits.rlls)),
        "VERS" => Some(EpicsValue::Float(rec.internal.vers)),
        "HLSV" => Some(EpicsValue::Short(rec.limits.hlsv)),
        // Control
        "SPMG" => Some(EpicsValue::Short(rec.ctrl.spmg.0)),
        // C `pmr->lspg`, the SPMG the record last acted on
        // (motorRecord.cc:725 init, :1859 sync). Same menu as SPMG, so
        // same served form; the declared DBF_MENU makes it a DBR_ENUM.
        "LSPG" => Some(EpicsValue::Short(rec.internal.lspg.0)),
        "STOP" => Some(EpicsValue::Short(rec.ctrl.stop)),
        "HOMF" => Some(EpicsValue::Short(rec.ctrl.homf)),
        "HOMR" => Some(EpicsValue::Short(rec.ctrl.homr)),
        "JOGF" => Some(EpicsValue::Short(rec.ctrl.jogf)),
        "JOGR" => Some(EpicsValue::Short(rec.ctrl.jogr)),
        "TWF" => Some(EpicsValue::Short(rec.ctrl.twf)),
        "TWR" => Some(EpicsValue::Short(rec.ctrl.twr)),
        "TWV" => Some(EpicsValue::Double(rec.ctrl.twv)),
        "CNEN" => Some(EpicsValue::Short(rec.ctrl.cnen)),
        // Status
        "DMOV" => Some(EpicsValue::Short(rec.stat.dmov)),
        "MOVN" => Some(EpicsValue::Short(rec.stat.movn)),
        "MSTA" => Some(EpicsValue::ULong(rec.stat.msta.bits())),
        "MIP" => Some(EpicsValue::UShort(rec.stat.mip.bits())),
        "CDIR" => Some(EpicsValue::Short(rec.stat.cdir)),
        "TDIR" => Some(EpicsValue::Short(rec.stat.tdir)),
        "ATHM" => Some(EpicsValue::Short(rec.stat.athm)),
        "STUP" => Some(EpicsValue::Short(rec.stat.stup)),
        "RVEL" => Some(EpicsValue::Long(rec.stat.rvel)),
        // PID
        "PCOF" => Some(EpicsValue::Double(rec.pid.pcof)),
        "ICOF" => Some(EpicsValue::Double(rec.pid.icof)),
        "DCOF" => Some(EpicsValue::Double(rec.pid.dcof)),
        // Display
        "EGU" => Some(EpicsValue::String(rec.disp.egu.clone())),
        "PREC" => Some(EpicsValue::Short(rec.disp.prec)),
        "ADEL" => Some(EpicsValue::Double(rec.disp.adel)),
        "MDEL" => Some(EpicsValue::Double(rec.disp.mdel)),
        // SYNC is a write-only trigger; readback always 0.
        "SYNC" => Some(EpicsValue::Short(rec.internal.sync)),
        // Timing
        "DLY" => Some(EpicsValue::Double(rec.timing.dly)),
        "NTM" => Some(EpicsValue::Short(rec.timing.ntm)),
        "NTMF" => Some(EpicsValue::UShort(rec.timing.ntmf)),
        // Public C motorRecord.dbd link / menu / string surface.
        "OUT" => Some(EpicsValue::String(rec.links.out.clone())),
        // `motorRecord.cc:653-670` — derived from OUT at init by
        // `motor_derive_card`, SPC_NOMOD so no client can write it.
        "CARD" => Some(EpicsValue::Short(rec.links.card)),
        "RDBL" => Some(EpicsValue::String(rec.links.rdbl.clone())),
        "DOL" => Some(EpicsValue::String(rec.links.dol.clone())),
        "RLNK" => Some(EpicsValue::String(rec.links.rlnk.clone())),
        "STOO" => Some(EpicsValue::String(rec.links.stoo.clone())),
        "DINP" => Some(EpicsValue::String(rec.links.dinp.clone())),
        "LOCK" => Some(EpicsValue::Short(rec.links.lock)),
        "RINP" => Some(EpicsValue::String(rec.links.rinp.clone())),
        "INIT" => Some(EpicsValue::String(rec.links.init.clone())),
        "PREM" => Some(EpicsValue::String(rec.links.prem.clone())),
        "POST" => Some(EpicsValue::String(PvString::from_bytes(
            rec.links.post.get(),
        ))),
        "OMSL" => Some(EpicsValue::Short(rec.links.omsl)),
        // Alarm-limit / operator-range surface.
        "HIHI" => Some(EpicsValue::Double(rec.alarm.hihi)),
        "HIGH" => Some(EpicsValue::Double(rec.alarm.high)),
        "LOW" => Some(EpicsValue::Double(rec.alarm.low)),
        "LOLO" => Some(EpicsValue::Double(rec.alarm.lolo)),
        "HHSV" => Some(EpicsValue::Short(rec.alarm.hhsv)),
        "LLSV" => Some(EpicsValue::Short(rec.alarm.llsv)),
        "HOPR" => Some(EpicsValue::Double(rec.disp.hopr)),
        "LOPR" => Some(EpicsValue::Double(rec.disp.lopr)),
        // Last-value / monitor-map surface (SPC_NOMOD, read-only). LRVL mirrors
        // RVAL; MMAP/NMAP appear as DBF_LONG over CA.
        "LVAL" => Some(EpicsValue::Double(rec.internal.lval)),
        "LDVL" => Some(EpicsValue::Double(rec.internal.ldvl)),
        "LRVL" => Some(EpicsValue::Long(rec.internal.lrvl)),
        "LRLV" => Some(EpicsValue::Double(rec.internal.lrlv)),
        "ALST" => Some(EpicsValue::Double(rec.disp.alst)),
        "MLST" => Some(EpicsValue::Double(rec.disp.mlst)),
        "MMAP" => Some(EpicsValue::ULong(rec.internal.mmap)),
        "NMAP" => Some(EpicsValue::ULong(rec.internal.nmap)),
        // C `pmr->pp` — post-process armed for the motion in flight
        // (15 write sites, motorRecord.cc:825..2523).
        "PP" => Some(EpicsValue::Short(rec.internal.pp)),
        _ => None,
    }
}

pub(crate) fn motor_put_field(
    rec: &mut MotorRecord,
    name: &str,
    value: EpicsValue,
) -> CaResult<()> {
    // C special() runs only on a database put: a dbLoadRecords field() is a
    // raw struct write, and init_record reconciles what it loaded.
    if !rec.internal.init_invariants_synced {
        return motor_load_field(rec, name, value);
    }
    check_loadpos(rec, name)?;
    if let Some(why) = no_setting(name, &value) {
        return Err(refused(name, why));
    }
    match name {
        // Position writes store the field raw, like C's special() (2595-2607,
        // a DMOV blink only); the do_work collection (2187-2235) and the
        // move block (2300-2305) derive the rest. A put that the jog-stop
        // section consumes therefore never cascades.
        "VAL" => {
            let v = match value {
                EpicsValue::Double(v) => v,
                _ => return Err(CaError::TypeMismatch(name.into())),
            };
            // DOL is read into VAL, and its value stands.
            if rec.closed_loop_dol_collection() {
                return Ok(());
            }
            rec.ask(Drive::Val, v);
            if rec.conv.set != 0 && rec.conv.igset == 0 && rec.conv.foff.is_frozen() {
                rec.pos.val = v;
                rec.last_write = Some(CommandSource::Set);
            } else {
                rec.pos.val = v;
                rec.last_write = Some(CommandSource::Val);
            }
            Ok(())
        }
        "DVAL" => {
            let v = match value {
                EpicsValue::Double(v) => v,
                _ => return Err(CaError::TypeMismatch(name.into())),
            };
            rec.ask(Drive::Dval, v);
            if rec.conv.set != 0 && rec.conv.igset == 0 {
                rec.pos.dval = v;
                rec.last_write = Some(CommandSource::Set);
            } else {
                rec.pos.dval = v;
                rec.last_write = Some(CommandSource::Dval);
            }
            Ok(())
        }
        "RVAL" => {
            let v = as_long(value, name)?;
            if rec.closed_loop_dol_collection() {
                return Ok(());
            }
            rec.ask(Drive::Rval, f64::from(v));
            if rec.conv.set != 0 && rec.conv.igset == 0 {
                rec.pos.rval = v;
                rec.last_write = Some(CommandSource::Set);
            } else {
                rec.pos.rval = v;
                rec.last_write = Some(CommandSource::Rval);
            }
            Ok(())
        }
        "RLV" => {
            let v = match value {
                EpicsValue::Double(v) => v,
                _ => return Err(CaError::TypeMismatch(name.into())),
            };
            rec.pos.rlv = v;
            rec.last_write = Some(CommandSource::Rlv);
            Ok(())
        }
        "OFF" => {
            match value {
                EpicsValue::Double(v) => {
                    // Rust guard, not C: special OFF (2786-2793) accepts a
                    // NaN or infinite put and VAL, RBV and the user limits
                    // follow it; an offset that is not finite is refused.
                    if !v.is_finite() {
                        return Err(refused(name, "offset is not finite"));
                    }
                    rec.end_target_of_old_frame();
                    rec.collect_put();
                    for load in &mut rec.internal.loads {
                        load.off = v;
                        if v != rec.pos.off {
                            load.dol = None;
                        }
                    }
                    rec.pos.off = v;
                    // Recalculate user coords from dial
                    rec.pos.val = coordinate::dial_to_user(rec.pos.dval, rec.conv.dir, rec.pos.off);
                    rec.pos.rbv = coordinate::dial_to_user(rec.pos.drbv, rec.conv.dir, rec.pos.off);
                    // C: also update LVAL so offset change doesn't trigger false retarget
                    rec.internal.set_lval(coordinate::dial_to_user(
                        rec.internal.ldvl,
                        rec.conv.dir,
                        rec.pos.off,
                    ));
                    // C special OFF (2786-2793).
                    rec.mark(m::VAL | m::RBV);
                    rec.reframe_position();
                    rec.set_userlimits();
                    Ok(())
                }
                _ => Err(CaError::TypeMismatch(name.into())),
            }
        }
        // Conversion
        "DIR" => {
            match value {
                EpicsValue::Short(v) => {
                    let dir = MotorDir(v);
                    rec.end_target_of_old_frame();
                    rec.collect_put();
                    // C: branch on FOFF
                    if rec.conv.foff.is_frozen() {
                        // FOFF=Frozen: recalculate VAL from DVAL
                        rec.pos.val = coordinate::dial_to_user(rec.pos.dval, dir, rec.pos.off);
                        rec.mark(m::VAL);
                    } else {
                        // FOFF=Variable: recalculate OFF to preserve VAL.
                        // A C defect not copied: C 2777 derives it from
                        // the VAL or DVAL a Pause or a disabled record
                        // holds unprocessed, so a NaN one leaves OFF, RBV
                        // and the user limits NaN. The DIR put is refused
                        // like a non-finite OFF put.
                        let Some(off) = coordinate::calc_offset(rec.pos.val, rec.pos.dval, dir)
                        else {
                            return Err(refused(name, "offset is not finite"));
                        };
                        rec.pos.off = off;
                        rec.reframe_loads(dir, None);
                        rec.mark(m::OFF);
                    }
                    rec.conv.dir = dir;
                    rec.reframe_position();
                    // C special DIR (2769-2783).
                    rec.pos.rbv = coordinate::dial_to_user(rec.pos.drbv, rec.conv.dir, rec.pos.off);
                    rec.mark(m::RBV);
                    rec.set_userlimits();
                    Ok(())
                }
                _ => Err(CaError::TypeMismatch(name.into())),
            }
        }
        // C special (motorRecord.cc:2975-2984): FOF/VOF are momentary
        // command fields — ANY write (including 0) forces FOFF to
        // Frozen/Variable; the written value is only stored for reads.
        // special() never runs during dbLoadRecords, so a load-time
        // field() write stores the value raw without forcing FOFF.
        "FOF" => match value {
            EpicsValue::Short(v) => {
                rec.conv.fof = v;
                rec.conv.foff = FreezeOffset::FROZEN;
                rec.queue_put_post("FOFF", EpicsValue::Short(rec.conv.foff.0));
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "VOF" => match value {
            EpicsValue::Short(v) => {
                rec.conv.vof = v;
                rec.conv.foff = FreezeOffset::VARIABLE;
                rec.queue_put_post("FOFF", EpicsValue::Short(rec.conv.foff.0));
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // C special (motorRecord.cc:2963-2972): SSET/SUSE are momentary
        // command fields — ANY write forces SET to Set/Use mode.
        // special() never runs during dbLoadRecords, so a load-time
        // field() write stores the value raw without forcing SET.
        "SSET" => match value {
            EpicsValue::Short(v) => {
                rec.conv.sset = v;
                rec.conv.set = 1;
                rec.queue_put_post("SET", EpicsValue::Short(rec.conv.set));
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "SUSE" => match value {
            EpicsValue::Short(v) => {
                rec.conv.suse = v;
                rec.conv.set = 0;
                rec.queue_put_post("SET", EpicsValue::Short(rec.conv.set));
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MRES" => match value {
            EpicsValue::Double(v) => {
                // C special MRES (2837-2842): make UREV agree.
                let urev = v * rec.conv.srev as f64;
                let Some(rescale) = rescale(rec, v, urev) else {
                    return Err(refused(name, NO_STEP));
                };
                if rec.conv.urev != urev {
                    rec.mark(m::UREV);
                }
                // C special MRES (2835): MARK(M_MRES) unconditionally —
                // the pp(TRUE) process pass re-anchors (do_work 1936).
                ask_reanchor(rec);
                apply_mres_cascade(rec, rescale);
                rec.mark(m::MRES);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ERES" => match value {
            EpicsValue::Double(v) => {
                // A C defect not copied: special ERES (2927-2930) applies
                // a NaN or infinite put, which the encoder readback and
                // ratio then carry. The put is refused, as for MRES.
                if !v.is_finite() {
                    return Err(refused(name, "not finite"));
                }
                // C special ERES (2927-2929): don't allow ERES = 0.
                // C special ERES (2930): MARK(M_ERES) unconditionally.
                ask_reanchor(rec);
                rec.conv.eres = if v == 0.0 { rec.conv.mres } else { v };
                rec.mark(m::ERES);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // A C defect not copied: RRES has no special() at all, so C stores
        // a NaN or infinite put, and NINT then reads RRBV and DRBV as 0
        // whatever RDBL holds (3701, 4437). The put is refused, as for MRES.
        "RRES" => match value {
            EpicsValue::Double(v) if !v.is_finite() => Err(refused(name, "not finite")),
            _ => motor_store_field(rec, name, value),
        },
        "SREV" => match value {
            EpicsValue::Long(v) => {
                // C special SREV (2914-2918): a non-positive put is
                // clamped to 200, not rejected.
                let clamped = v <= 0;
                let v = if clamped { 200 } else { v };
                // C special SREV (2919-2923): make MRES agree — and
                // nothing else. Unlike the MRES/UREV cases, SREV breaks
                // straight out: no velcheckB velocity re-derive, no
                // dial-limit rescale (UREV is unchanged, so the EGU
                // speeds already agree).
                let mres = rec.conv.urev / v as f64;
                if !has_step(mres, rec.conv.urev) {
                    return Err(refused(name, NO_STEP));
                }
                if clamped {
                    rec.mark(m::SREV);
                }
                rec.conv.srev = v;
                // C special SREV (2919-2922): MARK(M_MRES) only when
                // MRES actually changed.
                if mres != rec.conv.mres {
                    ask_reanchor(rec);
                    rec.mark(m::MRES);
                }
                rec.conv.mres = mres;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "UREV" => match value {
            EpicsValue::Double(v) => {
                // C special UREV (2849-2853): make MRES agree.
                let Some(rescale) = rescale(rec, v / rec.conv.srev as f64, v) else {
                    return Err(refused(name, NO_STEP));
                };
                // C special UREV (2848-2853): MARK(M_MRES) only when
                // MRES actually changed.
                if rescale.mres != rec.conv.mres {
                    ask_reanchor(rec);
                    rec.mark(m::MRES);
                }
                apply_mres_cascade(rec, rescale);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "UEIP" => match value {
            EpicsValue::Short(v) => {
                // C special UEIP (2934-2950) runs only on runtime puts —
                // dbLoadRecords writes field() values raw, so a template's
                // UEIP=Yes survives load (MSTA is still empty) until the
                // first poll's encoder check (process_motor_info 3671-3675).
                if v == 1 {
                    // C: if UEIP=Yes and encoder present, set URIP=No
                    // If no encoder present, override UEIP back to No
                    if rec.stat.msta.contains(MstaFlags::ENCODER_PRESENT) {
                        if rec.conv.urip == 1 {
                            rec.conv.urip = 0;
                            rec.queue_put_post("URIP", EpicsValue::Short(rec.conv.urip));
                        }
                    } else {
                        // No encoder available, cannot use UEIP.
                        // C special UEIP (2947-2948): only this override
                        // path MARKs M_UEIP — a plain UEIP change never
                        // fires the do_work re-anchor.
                        rec.conv.ueip = 0;
                        ask_reanchor(rec);
                        rec.mark(m::UEIP);
                        return Ok(());
                    }
                }
                rec.conv.ueip = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "URIP" => match value {
            EpicsValue::Short(v) => {
                // C: if URIP=Yes and UEIP=Yes, set UEIP=No.
                // C special URIP (2955-2959): MARK(M_UEIP) only when UEIP
                // was actually forced off. Runtime-only — at .db load both
                // may land Yes (raw field() writes); the first poll
                // resolves precedence (UEIP is checked first at 3676,
                // unless the encoder check demotes it).
                if v == 1 && rec.conv.ueip == 1 {
                    rec.conv.ueip = 0;
                    ask_reanchor(rec);
                    rec.mark(m::UEIP);
                }
                rec.conv.urip = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Velocity -- C: cross-calculate EGU/s <-> rev/s pairs. The clamps
        // and cross-calcs are C special() — runtime only. During
        // dbLoadRecords each field() lands raw (C writes the struct
        // directly); `motor_sync_speed_at_init` reconciles them once all
        // fields are applied.
        "VELO" => put_velocity(rec, name, value, VelocityChange::velo),
        "VBAS" => put_velocity(rec, name, value, VelocityChange::vbas),
        "VMAX" => put_velocity(rec, name, value, VelocityChange::vmax),
        "S" => put_velocity(rec, name, value, VelocityChange::s),
        "SBAS" => put_velocity(rec, name, value, VelocityChange::sbas),
        "SMAX" => put_velocity(rec, name, value, VelocityChange::smax),
        "ACCL" => put_velocity(rec, name, value, VelocityChange::accl),
        "ACCS" => put_velocity(rec, name, value, VelocityChange::accs),
        "BVEL" => put_velocity(rec, name, value, VelocityChange::bvel),
        "BACC" => put_velocity(rec, name, value, VelocityChange::bacc),
        "HVEL" => put_velocity(rec, name, value, VelocityChange::hvel),
        "JVEL" => {
            // C motorRecord.cc:3059-3072: a JVEL write landing on an active
            // jog retunes it in place. Direction comes from the JOGR field,
            // not the MIP bit (3064), folded to the dial frame as emit_jog
            // does.
            put_velocity(rec, name, value, VelocityChange::jvel)?;
            if rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR) {
                let forward = rec.ctrl.jogr == 0;
                let dial_forward = forward == (rec.conv.dir == MotorDir::POS);
                let jog = MotorCommand::JogVelocity {
                    min_velocity: rec.raw_rate(rec.effective_vbas()),
                    velocity: rec.raw_position(if dial_forward {
                        rec.vel.jvel
                    } else {
                        -rec.vel.jvel
                    }),
                    acceleration: rec.raw_rate(rec.jog_accel_egu()),
                };
                rec.send_special(jog.after_speeds(SpeedWrites::JOG_RETUNE));
            }
            Ok(())
        }
        "JAR" => put_velocity(rec, name, value, VelocityChange::jar),
        "SBAK" => put_velocity(rec, name, value, VelocityChange::sbak),
        // Retry
        "BDST" => match value {
            EpicsValue::Double(v) => {
                rec.retry.bdst = v;
                // C special BDST (2987-2989): "New backlash distance.
                // Make sure retry deadband is achievable." Runtime only,
                // same load/init split as RDBD.
                rec.enforce_min_retry_deadband();
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "FRAC" => match value {
            EpicsValue::Float(v) => {
                // C: FRAC clamped to [0.1, 1.5]
                rec.retry.frac = v.clamp(0.1, 1.5);
                Ok(())
            }
            EpicsValue::Double(v) => {
                rec.retry.frac = (v as f32).clamp(0.1, 1.5);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RDBD" => match value {
            EpicsValue::Double(v) => {
                rec.retry.rdbd = v;
                // C special RDBD (2764-2766): enforceMinRetryDeadband —
                // RDBD must be >= |MRES|. Runtime only: during load the
                // value lands raw (C field() is a raw struct write) and
                // init_record enforces once against the final MRES
                // (C 642) — enforcing mid-load would clamp against
                // whatever MRES happens to hold at that point in the .db.
                rec.enforce_min_retry_deadband();
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Limits
        "HLM" => match value {
            EpicsValue::Double(v) => {
                rec.limits.hlm = v;
                // C set_user_highlimit (motorRecord.cc:4076-4147): a user
                // high-limit write moves exactly ONE dial limit — DHLM
                // when DIR=Pos, DLLM when DIR=Neg — plus the raw register
                // selected by `dir_positive ^ (mres < 0)` (4098-4107).
                // The pair is never re-ordered: writing HLM below LLM
                // leaves an inverted dial pair, which latches LVIO below
                // and blocks every move until corrected. A device that
                // refuses the limit (4112-4121) moves neither, and HLM
                // goes back to that dial limit as the device left it.
                let dial = coordinate::user_to_dial(v, rec.conv.dir, rec.pos.off);
                if rec.conv.dir == MotorDir::POS {
                    if forward_limit(rec, DialLimit::High, dial) {
                        rec.limits.dhlm = dial;
                        update_raw_from_dial_high(rec, dial);
                    } else {
                        rec.limits.hlm =
                            coordinate::dial_to_user(rec.limits.dhlm, rec.conv.dir, rec.pos.off);
                    }
                    rec.mark(m::DHLM);
                } else {
                    if forward_limit(rec, DialLimit::Low, dial) {
                        rec.limits.dllm = dial;
                        update_raw_from_dial_low(rec, dial);
                    } else {
                        rec.limits.hlm =
                            coordinate::dial_to_user(rec.limits.dllm, rec.conv.dir, rec.pos.off);
                    }
                    rec.mark(m::DLLM);
                }
                rec.mark(m::HLM);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LLM" => match value {
            EpicsValue::Double(v) => {
                rec.limits.llm = v;
                // C set_user_lowlimit (motorRecord.cc:4155-4225): mirror
                // of HLM — DLLM when DIR=Pos, DHLM when DIR=Neg.
                let dial = coordinate::user_to_dial(v, rec.conv.dir, rec.pos.off);
                if rec.conv.dir == MotorDir::POS {
                    if forward_limit(rec, DialLimit::Low, dial) {
                        rec.limits.dllm = dial;
                        update_raw_from_dial_low(rec, dial);
                    } else {
                        rec.limits.llm =
                            coordinate::dial_to_user(rec.limits.dllm, rec.conv.dir, rec.pos.off);
                    }
                    rec.mark(m::DLLM);
                } else {
                    if forward_limit(rec, DialLimit::High, dial) {
                        rec.limits.dhlm = dial;
                        update_raw_from_dial_high(rec, dial);
                    } else {
                        rec.limits.llm =
                            coordinate::dial_to_user(rec.limits.dhlm, rec.conv.dir, rec.pos.off);
                    }
                    rec.mark(m::DHLM);
                }
                rec.mark(m::LLM);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DHLM" => match value {
            EpicsValue::Double(v) => {
                rec.limits.dhlm = v;
                // C special() runs set_dial_highlimit (2806); a
                // dbLoadRecords field() is a raw write.
                rec.set_dial_limit(true);
                rec.mark(m::DHLM);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DLLM" => match value {
            EpicsValue::Double(v) => {
                rec.limits.dllm = v;
                // C special() runs set_dial_lowlimit (2811).
                rec.set_dial_limit(false);
                rec.mark(m::DLLM);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Control
        "SPMG" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.spmg = SpmgMode(v);
                rec.last_write = Some(CommandSource::Spmg);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "STOP" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.stop = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Stop);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HOMF" => match value {
            EpicsValue::Short(v) => {
                // C special() (motorRecord.cc:2610-2614): a HOMF/HOMR put
                // while a home is in flight (mip & MIP_HOME) returns
                // ERROR — the button is not written and the record does
                // not process.
                if rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
                    return Err(CaError::InvalidValue("HOMF: home in progress".into()));
                }
                // C writes the field value: a 0-write un-latches a parked
                // button (e.g. one blocked at its limit switch) without
                // triggering a dispatch pass.
                rec.ctrl.homf = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Homf);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HOMR" => match value {
            EpicsValue::Short(v) => {
                // C special() (motorRecord.cc:2610-2614), same veto as
                // HOMF.
                if rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR) {
                    return Err(CaError::InvalidValue("HOMR: home in progress".into()));
                }
                // C writes the field value, like HOMF above.
                rec.ctrl.homr = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Homr);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "JOGF" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.jogf = v;
                // C special() motorRecordJOGF (3042-3047): a release
                // clears a parked MIP_JOG_REQ; a press arms it only on an
                // idle record (mip == MIP_DONE) away from the limit
                // switch. The armed request parks across Stop/Pause until
                // the jog dispatch consumes MIP wholesale (2106). C marks
                // none of it.
                if v == 0 {
                    rec.stat.mip.remove(MipFlags::JOG_REQ);
                } else if rec.stat.mip.is_empty() && rec.limits.hls == 0 {
                    rec.stat.mip.insert(MipFlags::JOG_REQ);
                }
                rec.last_write = Some(CommandSource::Jogf);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "JOGR" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.jogr = v;
                // C special() motorRecordJOGR (3049-3054), mirror of JOGF
                // with the low limit switch.
                if v == 0 {
                    rec.stat.mip.remove(MipFlags::JOG_REQ);
                } else if rec.stat.mip.is_empty() && rec.limits.lls == 0 {
                    rec.stat.mip.insert(MipFlags::JOG_REQ);
                }
                rec.last_write = Some(CommandSource::Jogr);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "TWF" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.twf = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Twf);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "TWR" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.twr = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Twr);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "CNEN" => match value {
            EpicsValue::Short(v) => {
                rec.ctrl.cnen = v;
                // C special() CNEN (3029-3040): the torque command goes
                // out when the put lands, whatever the pass then does.
                if rec.stat.msta.contains(MstaFlags::GAIN_SUPPORT) {
                    rec.send_special(vec![MotorCommand::SetClosedLoop {
                        enable: rec.ctrl.cnen != 0,
                    }]);
                }
                rec.last_write = Some(CommandSource::Cnen);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Status (read-only handled by validate_put)
        // C motorSTUP menu: OFF=0, ON=1, BUSY=2.
        "STUP" => match value {
            EpicsValue::Short(v) => {
                // C special() before-write (2615-2617): a STUP put while
                // the previous request is still in flight (stup != OFF)
                // returns ERROR — the field is not written.
                if rec.stat.stup != 0 {
                    return Err(CaError::InvalidValue(
                        "STUP: status update in progress".into(),
                    ));
                }
                // C special() after-write (3084-3090): any value other
                // than ON is forced back to OFF, posted and answered with
                // ERROR.
                if v != 1 {
                    rec.stat.stup = 0;
                    rec.internal.put_posted |= m::PUT_STUP;
                    return Err(refused(name, "only On can be put"));
                }
                rec.stat.stup = 1;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // PID
        // C special pidcof (3003-3026): with GAIN_SUPPORT the gain is
        // clamped to 0.0 <= gain <= 1.0 and forwarded as SET_PGAIN/
        // SET_IGAIN/SET_DGAIN; without it the write is a raw store (no
        // clamp, no command).
        "PCOF" => match value {
            EpicsValue::Double(v) => {
                rec.pid.pcof = if rec.stat.msta.contains(MstaFlags::GAIN_SUPPORT) {
                    let gain = v.clamp(0.0, 1.0);
                    queue_pid_gain_forward(rec, PidGainKind::Proportional, gain);
                    gain
                } else {
                    v
                };
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ICOF" => match value {
            EpicsValue::Double(v) => {
                rec.pid.icof = if rec.stat.msta.contains(MstaFlags::GAIN_SUPPORT) {
                    let gain = v.clamp(0.0, 1.0);
                    queue_pid_gain_forward(rec, PidGainKind::Integral, gain);
                    gain
                } else {
                    v
                };
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DCOF" => match value {
            EpicsValue::Double(v) => {
                rec.pid.dcof = if rec.stat.msta.contains(MstaFlags::GAIN_SUPPORT) {
                    let gain = v.clamp(0.0, 1.0);
                    queue_pid_gain_forward(rec, PidGainKind::Derivative, gain);
                    gain
                } else {
                    v
                };
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "NTMF" => match value {
            EpicsValue::UShort(v) => {
                // C motorRecord.cc:3093-3100: integer compare, minimum 2,
                // which is stored, posted and answered with ERROR.
                // The DBF_USHORT field already truncated any fractional CA
                // put before special() runs.
                if v < 2 {
                    rec.timing.ntmf = 2;
                    rec.queue_put_post("NTMF", EpicsValue::UShort(2));
                    return Err(refused(name, "less than 2"));
                }
                rec.timing.ntmf = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Sync — write-only trigger. C: `82c26005` (2010-04). Only fires on
        // non-zero put; the readback chain and VAL/DVAL/RVAL are reseeded
        // in sync_target_position().
        "SYNC" => match value {
            EpicsValue::Short(v) => {
                // C `pmr->sync` is the field value itself — it holds the
                // request across a busy/paused pass (the apply is
                // idle-gated, motorRecord.cc:2540-2544) and a last_write
                // overtaken by a later put.
                rec.internal.sync = v;
                if v != 0 {
                    rec.last_write = Some(CommandSource::Sync);
                }
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        _ => motor_store_field(rec, name, value),
    }
}

/// C's `dbPutString`, a `field()` of the load and autosave's restore in both
/// passes: the raw write, with no special() after init either. init_record
/// judges what came before it.
pub(super) fn motor_load_field(
    rec: &mut MotorRecord,
    name: &str,
    value: EpicsValue,
) -> CaResult<()> {
    if rec.internal.init_invariants_synced {
        let limit = matches!(name, "HLM" | "LLM" | "DHLM" | "DLLM");
        if !limit && let Some(why) = no_loaded_setting(name, &value) {
            return Err(refused(name, why));
        }
        // Before init the sync judges a speed with the ceiling above it.
        if SPEEDS.contains(&name) && matches!(value, EpicsValue::Double(v) if !v.is_finite()) {
            return Err(refused(name, "not finite"));
        }
    }
    let (val, dval, rval) = (rec.pos.val, rec.pos.dval, rec.pos.rval);
    motor_store_field(rec, name, value)?;
    match name {
        "VAL" if rec.pos.val != val => rec.ask_restored(|changed| &mut changed.val),
        "DVAL" if rec.pos.dval != dval => rec.ask_restored(|changed| &mut changed.dval),
        "RVAL" if rec.pos.rval != rval => rec.ask_restored(|changed| &mut changed.rval),
        "SET" | "IGSET" | "FOFF" => rec.restored_in(),
        _ => {}
    }
    if rec.internal.init_invariants_synced {
        open_nan_limits(rec);
    } else {
        // was_position_restored reads the source, and the init readback drops
        // it before any pass.
        rec.last_write = match name {
            "VAL" => Some(CommandSource::Val),
            "DVAL" => Some(CommandSource::Dval),
            "RVAL" => Some(CommandSource::Rval),
            "RLV" => Some(CommandSource::Rlv),
            _ => rec.last_write,
        };
    }
    Ok(())
}

/// A raw field write: the whole of a load, and the put of every field with
/// no special() case at runtime.
fn motor_store_field(rec: &mut MotorRecord, name: &str, value: EpicsValue) -> CaResult<()> {
    match name {
        "VAL" => as_f64(value, name).map(|v| rec.pos.val = v),
        "DVAL" => as_f64(value, name).map(|v| rec.pos.dval = v),
        "RVAL" => as_long(value, name).map(|v| rec.pos.rval = v),
        "RLV" => as_f64(value, name).map(|v| rec.pos.rlv = v),
        "OFF" => as_f64(value, name).map(|v| rec.pos.off = v),
        "DIR" => as_i16(value, name).map(|v| rec.conv.dir = MotorDir(v)),
        "FOF" => as_i16(value, name).map(|v| rec.conv.fof = v),
        "VOF" => as_i16(value, name).map(|v| rec.conv.vof = v),
        "SSET" => as_i16(value, name).map(|v| rec.conv.sset = v),
        "SUSE" => as_i16(value, name).map(|v| rec.conv.suse = v),
        "MRES" => as_f64(value, name).map(|v| rec.conv.mres = v),
        "ERES" => as_f64(value, name).map(|v| rec.conv.eres = v),
        "SREV" => match value {
            EpicsValue::Long(v) => {
                rec.conv.srev = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "UREV" => as_f64(value, name).map(|v| rec.conv.urev = v),
        "UEIP" => as_i16(value, name).map(|v| rec.conv.ueip = v),
        "URIP" => as_i16(value, name).map(|v| rec.conv.urip = v),
        "VELO" => as_f64(value, name).map(|v| rec.vel.velo = v),
        "VBAS" => as_f64(value, name).map(|v| rec.vel.vbas = v),
        "VMAX" => as_f64(value, name).map(|v| rec.vel.vmax = v),
        "S" => as_f64(value, name).map(|v| rec.vel.s = v),
        "SBAS" => as_f64(value, name).map(|v| rec.vel.sbas = v),
        "SMAX" => as_f64(value, name).map(|v| rec.vel.smax = v),
        "ACCL" => as_f64(value, name).map(|v| rec.vel.accl = v),
        "ACCS" => as_f64(value, name).map(|v| rec.vel.accs = v),
        "BVEL" => as_f64(value, name).map(|v| rec.vel.bvel = v),
        "BACC" => as_f64(value, name).map(|v| rec.vel.bacc = v),
        "HVEL" => as_f64(value, name).map(|v| rec.vel.hvel = v),
        "JVEL" => as_f64(value, name).map(|v| rec.vel.jvel = v),
        "JAR" => as_f64(value, name).map(|v| rec.vel.jar = v),
        "SBAK" => as_f64(value, name).map(|v| rec.vel.sbak = v),
        "BDST" => as_f64(value, name).map(|v| rec.retry.bdst = v),
        "FRAC" => match value {
            EpicsValue::Float(v) => {
                rec.retry.frac = v;
                Ok(())
            }
            EpicsValue::Double(v) => {
                rec.retry.frac = v as f32;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RDBD" => as_f64(value, name).map(|v| rec.retry.rdbd = v),
        "HLM" => as_f64(value, name).map(|v| rec.limits.hlm = v),
        "LLM" => as_f64(value, name).map(|v| rec.limits.llm = v),
        "DHLM" => as_f64(value, name).map(|v| rec.limits.dhlm = v),
        "DLLM" => as_f64(value, name).map(|v| rec.limits.dllm = v),
        "SPMG" => as_i16(value, name).map(|v| rec.ctrl.spmg = SpmgMode(v)),
        "STOP" => as_i16(value, name).map(|v| rec.ctrl.stop = v),
        "HOMF" => as_i16(value, name).map(|v| rec.ctrl.homf = v),
        "HOMR" => as_i16(value, name).map(|v| rec.ctrl.homr = v),
        "JOGF" => as_i16(value, name).map(|v| rec.ctrl.jogf = v),
        "JOGR" => as_i16(value, name).map(|v| rec.ctrl.jogr = v),
        "TWF" => as_i16(value, name).map(|v| rec.ctrl.twf = v),
        "TWR" => as_i16(value, name).map(|v| rec.ctrl.twr = v),
        "CNEN" => as_i16(value, name).map(|v| rec.ctrl.cnen = v),
        "STUP" => as_i16(value, name).map(|v| rec.stat.stup = v),
        "PCOF" => as_f64(value, name).map(|v| rec.pid.pcof = v),
        "ICOF" => as_f64(value, name).map(|v| rec.pid.icof = v),
        "DCOF" => as_f64(value, name).map(|v| rec.pid.dcof = v),
        "NTMF" => match value {
            EpicsValue::UShort(v) => {
                rec.timing.ntmf = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "SYNC" => as_i16(value, name).map(|v| rec.internal.sync = v),
        "FOFF" => match value {
            EpicsValue::Short(v) => {
                rec.conv.foff = FreezeOffset(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "SET" => match value {
            EpicsValue::Short(v) => {
                rec.conv.set = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "IGSET" => match value {
            EpicsValue::Short(v) => {
                rec.conv.igset = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RRES" => match value {
            EpicsValue::Double(v) => {
                rec.conv.rres = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RDBL_VAL" => match value {
            EpicsValue::Double(v) => {
                rec.conv.rdbl_value = Some(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RSTM" => match value {
            EpicsValue::Short(v) => {
                rec.conv.rstm = RestoreMode(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LOADPOS_BLOCK" => match value {
            EpicsValue::Short(v) => {
                rec.conv.loadpos_blocked = v != 0;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ACCU" => match value {
            EpicsValue::Short(v) => {
                // C: 63bfe5d0 — ACCU is autosave/CA-writable; does not recompute.
                rec.vel.accu = AccsUsed(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "SPDB" => match value {
            EpicsValue::Double(v) => {
                rec.retry.spdb = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RTRY" => match value {
            EpicsValue::Short(v) => {
                rec.retry.rtry = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RMOD" => match value {
            EpicsValue::Short(v) => {
                rec.retry.rmod = RetryMode(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RHLM" => match value {
            EpicsValue::Double(v) => {
                // C dbd (2e89b552): SPC_NOMOD — a database field() load
                // is a raw struct write; the raw-wins rule at init
                // (motor_sync_limits_at_init) derives the dial pair.
                // Runtime CA writes never reach here (read_only).
                rec.limits.rhlm = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RLLM" => match value {
            EpicsValue::Double(v) => {
                rec.limits.rllm = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HLSV" => match value {
            EpicsValue::Short(v) => {
                rec.limits.hlsv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "TWV" => match value {
            EpicsValue::Double(v) => {
                rec.ctrl.twv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Display
        "EGU" => match value {
            EpicsValue::String(v) => {
                rec.disp.egu = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "PREC" => match value {
            EpicsValue::Short(v) => {
                rec.disp.prec = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ADEL" => match value {
            EpicsValue::Double(v) => {
                rec.disp.adel = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MDEL" => match value {
            EpicsValue::Double(v) => {
                rec.disp.mdel = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // MLST/ALST are SPC_NOMOD toward CA (read_only in FIELDS), but
        // the framework's deadband owner updates them through
        // `put_field` after a monitor/archive trigger — C monitor()
        // 3485-3501: `mlst = rbv` / `alst = rbv` track the last POSTED
        // readback. Without these arms the update was silently
        // swallowed and the anchor stayed 0.0 forever: with the
        // default MDEL=0 every process pass with RBV != 0 fired the
        // VAL monitor/archive triggers, and a nonzero MDEL anchored
        // the deadband at zero instead of at the last posted RBV.
        "MLST" => match value {
            EpicsValue::Double(v) => {
                rec.disp.mlst = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ALST" => match value {
            EpicsValue::Double(v) => {
                rec.disp.alst = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Timing
        "DLY" => match value {
            EpicsValue::Double(v) => {
                rec.timing.dly = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "NTM" => match value {
            EpicsValue::Short(v) => {
                rec.timing.ntm = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Public C motorRecord.dbd link / string surface. The link string is
        // stored verbatim (the DBF_INLINK/DBF_OUTLINK specification); behavioral
        // link processing (closed-loop DOL drive, RDBL readback, RLNK firing) is
        // not wired here.
        "OUT" => put_link_string(value, &mut rec.links.out, name),
        "RDBL" => put_link_string(value, &mut rec.links.rdbl, name),
        "DOL" => put_link_string(value, &mut rec.links.dol, name),
        "RLNK" => put_link_string(value, &mut rec.links.rlnk, name),
        "STOO" => put_link_string(value, &mut rec.links.stoo, name),
        "DINP" => put_link_string(value, &mut rec.links.dinp, name),
        "LOCK" => as_i16(value, name).map(|v| rec.links.lock = v),
        "RINP" => put_link_string(value, &mut rec.links.rinp, name),
        // Read only by a model-1 device at init (motordevCom.cc:310).
        "INIT" => put_link_string(value, &mut rec.links.init, name),
        "PREM" => put_link_string(value, &mut rec.links.prem, name),
        "POST" => match value {
            EpicsValue::String(v) => {
                rec.links.post.set(v.as_bytes());
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // menuOmsl: 0 = supervisory, 1 = closed_loop.
        "OMSL" => match value {
            EpicsValue::Short(v) => {
                rec.links.omsl = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // Alarm-limit / operator-range surface.
        "HIHI" => match value {
            EpicsValue::Double(v) => {
                rec.alarm.hihi = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HIGH" => match value {
            EpicsValue::Double(v) => {
                rec.alarm.high = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LOW" => match value {
            EpicsValue::Double(v) => {
                rec.alarm.low = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LOLO" => match value {
            EpicsValue::Double(v) => {
                rec.alarm.lolo = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // menuAlarmSevr: 0 = NO_ALARM, 1 = MINOR, 2 = MAJOR, 3 = INVALID.
        "HHSV" => match value {
            EpicsValue::Short(v) => {
                rec.alarm.hhsv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LLSV" => match value {
            EpicsValue::Short(v) => {
                rec.alarm.llsv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HOPR" => match value {
            EpicsValue::Double(v) => {
                rec.disp.hopr = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LOPR" => match value {
            EpicsValue::Double(v) => {
                rec.disp.lopr = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        // SPC_NOMOD: stored here, refused to a client by the database gate.
        "VERS" => match value {
            EpicsValue::Float(v) => {
                rec.internal.vers = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "CARD" => match value {
            EpicsValue::Short(v) => {
                rec.links.card = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "HLS" => match value {
            EpicsValue::Short(v) => {
                rec.limits.hls = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LLS" => match value {
            EpicsValue::Short(v) => {
                rec.limits.lls = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RHLS" => match value {
            EpicsValue::Short(v) => {
                rec.limits.rhls = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RLLS" => match value {
            EpicsValue::Short(v) => {
                rec.limits.rlls = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LVIO" => match value {
            EpicsValue::Short(v) => {
                rec.limits.lvio = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RCNT" => match value {
            EpicsValue::Short(v) => {
                rec.retry.rcnt = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MISS" => match value {
            EpicsValue::Short(v) => {
                rec.retry.miss = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LSPG" => match value {
            EpicsValue::Short(v) => {
                rec.internal.lspg = SpmgMode(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LVAL" => match value {
            EpicsValue::Double(v) => {
                rec.internal.set_lval(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LDVL" => match value {
            EpicsValue::Double(v) => {
                rec.internal.ldvl = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LRVL" => match value {
            EpicsValue::Long(v) => {
                rec.internal.lrvl = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "LRLV" => match value {
            EpicsValue::Double(v) => {
                rec.internal.lrlv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "PP" => match value {
            EpicsValue::Short(v) => {
                rec.internal.pp = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RBV" => match value {
            EpicsValue::Double(v) => {
                rec.pos.rbv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DRBV" => match value {
            EpicsValue::Double(v) => {
                rec.pos.drbv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DIFF" => match value {
            EpicsValue::Double(v) => {
                rec.pos.diff = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RDIF" => match value {
            EpicsValue::Long(v) => {
                rec.pos.rdif = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RRBV" => match value {
            EpicsValue::Long(v) => {
                rec.pos.rrbv = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RMP" => match value {
            EpicsValue::Long(v) => {
                rec.pos.rmp = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "REP" => match value {
            EpicsValue::Long(v) => {
                rec.pos.rep = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "CDIR" => match value {
            EpicsValue::Short(v) => {
                rec.stat.cdir = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "DMOV" => match value {
            EpicsValue::Short(v) => {
                rec.stat.dmov = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MOVN" => match value {
            EpicsValue::Short(v) => {
                rec.stat.movn = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "TDIR" => match value {
            EpicsValue::Short(v) => {
                rec.stat.tdir = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "ATHM" => match value {
            EpicsValue::Short(v) => {
                rec.stat.athm = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "RVEL" => match value {
            EpicsValue::Long(v) => {
                rec.stat.rvel = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MSTA" => match value {
            EpicsValue::ULong(v) => {
                rec.stat.msta = MstaFlags::from_bits_retain(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MIP" => match value {
            EpicsValue::UShort(v) => {
                rec.stat.mip = MipFlags::from_bits_retain(v);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "MMAP" => match value {
            EpicsValue::ULong(v) => {
                rec.internal.mmap = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        "NMAP" => match value {
            EpicsValue::ULong(v) => {
                rec.internal.nmap = v;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        _ => Err(CaError::FieldNotFound(name.into())),
    }
}

fn as_f64(value: EpicsValue, name: &str) -> CaResult<f64> {
    match value {
        EpicsValue::Double(v) => Ok(v),
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

fn as_i16(value: EpicsValue, name: &str) -> CaResult<i16> {
    match value {
        EpicsValue::Short(v) => Ok(v),
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

/// RVAL is DBF_LONG (motorRecord.dbd): any scalar number takes the C put
/// conversion to epicsInt32.
fn as_long(value: EpicsValue, name: &str) -> CaResult<i32> {
    match value {
        EpicsValue::Long(v) => Ok(v),
        v @ (EpicsValue::Double(_)
        | EpicsValue::Float(_)
        | EpicsValue::Short(_)
        | EpicsValue::UShort(_)
        | EpicsValue::Char(_)
        | EpicsValue::Int64(_)
        | EpicsValue::UInt64(_)
        | EpicsValue::ULong(_)
        | EpicsValue::Enum(_)) => match v.convert_to(DbFieldType::Long) {
            EpicsValue::Long(v) => Ok(v),
            _ => Err(CaError::TypeMismatch(name.into())),
        },
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

/// Store a DBF_INLINK/DBF_OUTLINK specification string verbatim, mirroring how
/// C `dbPutString` records the link before `recGblInitConstantLink`/resolution.
fn put_link_string(value: EpicsValue, slot: &mut PvString, name: &str) -> CaResult<()> {
    match value {
        EpicsValue::String(v) => {
            *slot = v;
            Ok(())
        }
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

/// A runtime velocity-field put: `special` on a copy of the velocity
/// fields, stored only when every one it leaves is finite; a put that is
/// not is refused, as for MRES.
fn put_velocity(
    rec: &mut MotorRecord,
    name: &str,
    value: EpicsValue,
    special: fn(&mut VelocityChange, f64),
) -> CaResult<()> {
    let EpicsValue::Double(v) = value else {
        return Err(CaError::TypeMismatch(name.into()));
    };
    let mut change = VelocityChange::new(rec, rec.vel.clone(), rec.conv.urev);
    special(&mut change, v);
    let Some(finite) = change.admit() else {
        return Err(refused(name, "leaves a speed that is not finite"));
    };
    finite.commit(rec);
    Ok(())
}

/// A runtime put a Rust guard refuses where C stores it: nothing is
/// stored and the client sees the failure, as a special() pass-0 refusal.
pub(super) fn refused(name: &str, why: &str) -> CaError {
    CaError::InvalidValue(format!("{name}: {why}"))
}

/// Why `value` is no setting for the field. A C defect not copied: special()
/// stores a NaN limit, deadband or gain, and every comparison against it is
/// false, which switches the check off; a backlash or settling time that is
/// not finite never ends. An infinite limit is an open one.
fn no_setting(name: &str, value: &EpicsValue) -> Option<&'static str> {
    let v = match *value {
        EpicsValue::Double(v) => v,
        EpicsValue::Float(v) => v.into(),
        _ => return None,
    };
    if v.is_finite() {
        return None;
    }
    match name {
        "HLM" | "LLM" | "DHLM" | "DLLM" | "RHLM" | "RLLM" | "RDBD" | "SPDB" | "FRAC" | "PCOF"
        | "ICOF" | "DCOF"
            if v.is_nan() =>
        {
            Some("not a number")
        }
        "BDST" | "DLY" => Some("not finite"),
        _ => None,
    }
}

/// [`no_setting`] of a loaded or restored value, which no special() judges:
/// the offset and the resolutions too, whose puts have rules of their own.
fn no_loaded_setting(name: &str, value: &EpicsValue) -> Option<&'static str> {
    match (name, value) {
        ("OFF" | "MRES" | "UREV" | "ERES" | "RRES", EpicsValue::Double(v)) if !v.is_finite() => {
            Some("not finite")
        }
        _ => no_setting(name, value),
    }
}

/// Before init_record derives anything: a loaded value that is no setting
/// takes the field's default. A dial limit, and the raw one it may come from,
/// is [`motor_sync_limits_at_init`]'s to judge.
pub(super) fn motor_drop_loaded_non_settings(rec: &mut MotorRecord) {
    let dropped: Vec<_> = super::dbd_generated::MOTOR_FIELDS
        .iter()
        .map(|field| field.name)
        .filter(|name| !matches!(*name, "DHLM" | "DLLM" | "RHLM" | "RLLM"))
        .filter(|name| {
            motor_get_field(rec, name).is_some_and(|v| no_loaded_setting(name, &v).is_some())
        })
        .collect();
    if dropped.is_empty() {
        return;
    }
    let defaults = MotorRecord::new();
    for name in &dropped {
        let default = motor_get_field(&defaults, name).expect("a declared field");
        motor_store_field(rec, name, default).expect("the field's own type");
    }
    report_defaults(rec, &dropped, "loaded as NaN or infinite");
}

fn report_defaults(rec: &MotorRecord, fields: &[&str], why: &str) {
    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
        "{}: motor init_record: {} {why}, default taken\n",
        rec.trace().record(),
        fields.join(", "),
    ));
}

/// C keeps a loaded NaN limit, and no comparison finds a target past it: that
/// side is open.
fn open_nan_limits(rec: &mut MotorRecord) {
    let l = &mut rec.limits;
    let mut opened = Vec::new();
    for (name, limit, open) in [
        ("HLM", &mut l.hlm, f64::INFINITY),
        ("LLM", &mut l.llm, f64::NEG_INFINITY),
        ("DHLM", &mut l.dhlm, f64::INFINITY),
        ("DLLM", &mut l.dllm, f64::NEG_INFINITY),
    ] {
        if limit.is_nan() {
            *limit = open;
            opened.push(name);
        }
    }
    if !opened.is_empty() {
        epics_base_rs::runtime::log::errlog_vprintf(format_args!(
            "{}: motor: {} NaN as loaded, taken as open\n",
            rec.trace().record(),
            opened.join(", "),
        ));
    }
}

const NO_STEP: &str = "leaves no motor step, or a speed or limit that is not finite";

/// The #231 LOAD_POS block: a SET-mode redefinition that needs the
/// controller LOAD_POS (C load_pos sends it unconditionally, 3812) is
/// refused. FOFF=Variable VAL only moves OFF, and RVAL under a closed-loop
/// DB DOL is never read (1994). special() pass 0 refuses it first, so a
/// database put neither blinks DMOV nor stores.
pub(super) fn check_loadpos(rec: &MotorRecord, field: &str) -> CaResult<()> {
    let redefines = match field {
        "VAL" => rec.conv.foff.is_frozen(),
        "DVAL" => true,
        "RVAL" => !rec.closed_loop_dol_collection(),
        _ => false,
    };
    if redefines && rec.conv.loadpos_blocked && rec.conv.set != 0 && rec.conv.igset == 0 {
        return Err(refused(field, "LOAD_POS is blocked"));
    }
    Ok(())
}

/// Whether a runtime MRES, UREV or SREV put leaves the record a step:
/// MRES finite and nonzero, UREV finite. The Rust division sites (raw
/// conversions, RDBD-in-steps) need one, so a put without one is refused.
/// Rust guard, not C: special() (2834-2853, 2913-2924) stores a zero MRES
/// and lets the record degenerate. A C defect not copied: it stores a NaN
/// or infinite factor, or a UREV that overflows, and the speeds, limits
/// and readback go non-finite (load_pos then writes the NaN as the
/// position); and a UREV too small for SREV, or an SREV too large for
/// UREV, underflows MRES to 0.
fn has_step(mres: f64, urev: f64) -> bool {
    mres != 0.0 && mres.is_finite() && urev.is_finite()
}

/// The resolution an MRES or UREV put stores and the speeds and dial
/// limits it derives (C velcheckB, motorRecord.cc:2855-2909), built only
/// by [`rescale`].
struct Rescale {
    mres: f64,
    urev: f64,
    speeds: FiniteVelocity,
    dhlm: f64,
    dllm: f64,
}

/// The rescale of an MRES or UREV put to `mres` and `urev`, or None when
/// it leaves no step, a speed that is not finite, or a dial or user limit
/// that is not finite where the present dial limit is: an open limit stays
/// open. A C defect not copied: velcheckB stores |UREV|·S and RHLM·MRES
/// unchecked, so on motorSim (VELO 1, DHLM 100 at MRES 0.001) UREV 1e308
/// makes VELO and DHLM infinite, MRES 1e305 DHLM, and MRES 1e303 at OFF
/// 1e308 HLM, after which a VAL put of 1 drives DVAL to -1e308.
fn rescale(rec: &MotorRecord, mres: f64, urev: f64) -> Option<Rescale> {
    if !has_step(mres, urev) {
        return None;
    }
    let mut speeds = VelocityChange::new(rec, rec.vel.clone(), urev);
    speeds.rescale();
    let speeds = speeds.admit()?;
    // C special MRES (2877-2906): the raw pair is the invariant —
    // recompute dial from raw. MRES < 0 crosses the assignment with
    // the SIGNED resolution (dhlm = rllm * mres, dllm = rhlm * mres,
    // "MRES < 0 swaps DHLM DLLM"), leaving the raw registers
    // untouched. Raw is always populated here: init seeds it and
    // every runtime dial/user limit put maintains it.
    let (low, high) = if rec.conv.mres > 0.0 {
        (rec.limits.dllm, rec.limits.dhlm)
    } else {
        (rec.limits.dhlm, rec.limits.dllm)
    };
    let limits = [(rec.limits.rllm, low), (rec.limits.rhlm, high)].map(|(raw, present)| {
        // A dial limit restored over an open one left the raw limit open.
        let raw = if raw.is_infinite() {
            present / rec.conv.mres
        } else {
            raw
        };
        let dial = raw * mres;
        let user = coordinate::dial_to_user(dial, rec.conv.dir, rec.pos.off);
        (user.is_finite() || present.is_infinite()).then_some(dial)
    });
    let [Some(low), Some(high)] = limits else {
        return None;
    };
    let (dhlm, dllm) = if mres > 0.0 { (high, low) } else { (low, high) };
    Some(Rescale {
        mres,
        urev,
        speeds,
        dhlm,
        dllm,
    })
}

fn ask_reanchor(rec: &mut MotorRecord) {
    let now = rec.resolution();
    rec.internal.other_counts.get_or_insert(OtherCounts {
        now,
        loading: None,
        limits: false,
    });
    rec.internal.res_reanchor = true;
    rec.end_target_of_old_counts();
}

/// Store an MRES or UREV put's [`Rescale`]: the resolution, then the
/// velocity and limit cascade.
///
/// C: `2e89b552` (PR #193) — raw limits (RHLM/RLLM in motor steps) are the
/// invariant across MRES changes. Dial and user limits are recomputed.
/// `fd808eb2` (PR #206) — when MRES < 0, the high/low pair must be ordered
/// so DHLM >= DLLM.
/// C velcheckB (motorRecord.cc:2855-2909) — the runtime tail of a
/// resolution change. Callers (the MRES/UREV runtime put branches)
/// own the load gate: during `dbLoadRecords` the resolution handlers
/// store raw and never reach here; `motor_sync_resolution_at_init` /
/// `motor_sync_speed_at_init` / `motor_sync_limits_at_init` reconcile
/// once loading completes (C check_speed_and_resolution /
/// set_dial_highlimit / set_dial_lowlimit).
fn apply_mres_cascade(rec: &mut MotorRecord, rescale: Rescale) {
    rec.conv.mres = rescale.mres;
    rec.conv.urev = rescale.urev;
    rescale.speeds.commit(rec);
    // C 2877-2909: posted from special(), not marked. A negative MRES swaps
    // the pair and posts the user limits once more.
    let high = ("DHLM", rec.limits.dhlm, rescale.dhlm);
    let low = ("DLLM", rec.limits.dllm, rescale.dllm);
    rec.limits.dhlm = rescale.dhlm;
    rec.limits.dllm = rescale.dllm;
    rec.set_userlimits();
    let (dial, user_posts) = if rescale.mres > 0.0 {
        ([low, high], 1)
    } else {
        ([high, low], 2)
    };
    for (field, old, new) in dial {
        if new != old {
            rec.queue_put_post(field, EpicsValue::Double(new));
        }
    }
    for _ in 0..user_posts {
        rec.queue_put_post("HLM", EpicsValue::Double(rec.limits.hlm));
        rec.queue_put_post("LLM", EpicsValue::Double(rec.limits.llm));
    }
}

/// Reconcile the SREV/UREV/MRES resolution triple at IOC init — the head
/// of C `check_speed_and_resolution` (motorRecord.cc:3905-3927), run once
/// after `dbLoadRecords` has applied every `field()` as a raw struct
/// write. A nonzero loaded UREV wins over a loaded MRES; SREV is clamped
/// sane first so both derivations divide by the final value.
pub(crate) fn motor_sync_resolution_at_init(rec: &mut MotorRecord) {
    // C 3905-3909: SREV (steps/revolution) must be sane.
    if rec.conv.srev <= 0 {
        rec.conv.srev = 200;
        rec.mark(m::SREV);
    }
    // C 3912-3916: UREV (EGU/revolution) <--> MRES (EGU/step).
    if rec.conv.urev != 0.0 {
        rec.conv.mres = rec.conv.urev / rec.conv.srev as f64;
        rec.mark(m::MRES);
    }
    // A C defect not copied: an MRES whose UREV (3922-3927) overflows is
    // kept; it takes its default.
    if !(rec.conv.mres * rec.conv.srev as f64).is_finite() {
        rec.conv.mres = 0.0;
    }
    // C 3917-3921: MRES must end up nonzero.
    if rec.conv.mres == 0.0 {
        rec.conv.mres = 1.0;
        rec.mark(m::MRES);
    }
    // C 3922-3927: keep the triple consistent at the final MRES.
    if rec.conv.urev != rec.conv.mres * rec.conv.srev as f64 {
        rec.conv.urev = rec.conv.mres * rec.conv.srev as f64;
        rec.mark(m::UREV);
    }
}

/// Reconcile the rev↔EGU speed pairs at IOC init — the speed half of C
/// `check_speed_and_resolution` (motorRecord.cc:3895), which C
/// `init_record` runs once after `dbLoadRecords` has applied every
/// `field()` as a raw struct write.
///
/// The cross-calcs in `put_field` stay inert during load, so each loaded
/// field still holds exactly its `field()` value here. A nonzero rev-unit
/// field (S/SBAS/SMAX/SBAK) therefore means the .db specified it and, as in
/// C, it wins over its EGU partner (motorRecord.cc:3930-3966, 4020-4029);
/// otherwise the EGU value is authoritative and the rev value is derived at
/// the final UREV. Without this split, `field(VELO,…)` applied before
/// `field(MRES,…)` derives S against the default UREV and the MRES cascade
/// then rewrites VELO from that stale S — a `motor.template` load scaled
/// every VELO by final-UREV/default-UREV (0.2× for the default template).
///
/// Must run after [`motor_sync_resolution_at_init`] — the rev↔EGU pairs
/// divide by the final UREV (C runs both inside the same
/// check_speed_and_resolution call, resolution first).
pub(crate) fn motor_sync_speed_at_init(rec: &mut MotorRecord) {
    if let Some(finite) = synced_speeds(rec) {
        finite.load(rec);
        return;
    }
    // A loaded speed the sync cannot keep finite is left at its default, as
    // a refused put leaves it as it was; the others keep their load. The
    // defaults sync finite at any UREV motor_sync_resolution_at_init leaves.
    let loaded = SPEEDS.map(|name| motor_get_field(rec, name).expect("a declared field"));
    rec.vel = VelocityFields {
        accu: rec.vel.accu,
        ..VelocityFields::default()
    };
    let mut dropped = Vec::new();
    for (name, value) in SPEEDS.into_iter().zip(loaded) {
        let kept = rec.vel.clone();
        motor_store_field(rec, name, value).expect("the field's own type");
        if synced_speeds(rec).is_none() {
            rec.vel = kept;
            dropped.push(name);
        }
    }
    synced_speeds(rec)
        .expect("each step synced finite")
        .load(rec);
    report_defaults(rec, &dropped, "would leave a speed NaN or infinite");
}

/// The speeds and accelerations, a ceiling ahead of what it clamps and a
/// speed ahead of the acceleration derived from it.
const SPEEDS: [&str; 14] = [
    "SMAX", "VMAX", "SBAS", "VBAS", "S", "VELO", "ACCL", "ACCS", "SBAK", "BVEL", "BACC", "HVEL",
    "JVEL", "JAR",
];

fn synced_speeds(rec: &MotorRecord) -> Option<FiniteVelocity> {
    let mut change = VelocityChange::new(rec, rec.vel.clone(), rec.conv.urev);
    change.sync_at_init();
    change.admit()
}

/// C `motorRecord.cc:653-670` — CARD is a function of the OUT link's TYPE:
///
/// ```c
/// switch (pmr->out.type) {
///   case (VME_IO):   pmr->card = pmr->out.value.vmeio.card; break;
///   case (CONSTANT): case (PV_LINK):
///   case (DB_LINK):  case (CA_LINK):  pmr->card = -1; break;
///   case (INST_IO):  pmr->card = 0; break;
///   default: recGblRecordError(S_db_badField, ...); return(ERROR);
/// }
/// ```
///
/// The port served the `INST_IO` answer to every motor, so a soft motor
/// (`OUT` unset, i.e. C's CONSTANT) reported card 0 — a real controller
/// address — instead of C's -1.
///
/// Two places where this is C's shape and not an invention of ours:
///
/// - The card number comes from the LINK, parsed by `dbParseLink`
///   (`dbStaticLib.c:2301-2327`) and stored by `dbSetLinkHW` (`:2463`):
///   `#C%i S%i` with the two ID letters spelling exactly `CS`. A `#` link
///   whose letters are anything else is another hardware type in C
///   (`CAMAC_IO`, `AB_IO`, …) and lands in the `default:` arm, which is what
///   the catch-all below answers; a `#` link whose letters name no bus at all
///   is C's `goto fail` and never becomes a link, so it arrives here as the
///   unset CONSTANT and gets -1 as well.
/// - C runs the switch only under `if (pdset->base.init_record)`
///   (`motorRecord.cc:645`) and forces -1 when that dset init fails (`:650`).
///   Qualified because the bullet above ends on `dbStaticLib.c`, where those
///   two numbers land in `dbCopyEntry`/`dbCopyEntryContents`. Here the dset
///   init runs after this pass, so the switch runs unconditionally and a
///   failed dset init overwrites it ([`motor_failed_dset_init`]).
pub(crate) fn motor_derive_card(rec: &mut MotorRecord) {
    use epics_base_rs::server::record::{HwLink, ParsedLink, parse_link_v2};

    rec.links.card = match parse_link_v2(&rec.links.out) {
        ParsedLink::Hw(HwLink::InstIo { .. }) => 0,
        // C reads `out.value.vmeio.card`, the number the parse stored — not
        // the text, which the store no longer keeps.
        ParsedLink::Hw(HwLink::VmeIo { card, .. }) => card,
        // CONSTANT (which is what an unset OUT is), PV_LINK, DB_LINK,
        // CA_LINK — and the JSON/pva forms, which C reaches as JSON_LINK
        // resolving to one of those — plus every other hardware bus, C's
        // `default:` arm.
        _ => -1,
    };
}

/// A dset `init_record` that returned a status (`motorRecord.cc:648-651`):
/// `pmr->card = -1`. `readback` is `motor_init_record_com`'s reset for a
/// refused card or signal (motordevCom.cc:250-256): MSTA is RA_PROBLEM alone
/// and the raw positions are 0.
pub(crate) fn motor_failed_dset_init(rec: &mut MotorRecord, readback: bool) {
    if readback {
        rec.stat.msta = MstaFlags::PROBLEM;
        rec.pos.rmp = 0;
        rec.pos.rep = 0;
    }
    rec.links.card = -1;
}

/// `check_speed_and_resolution`'s limit half (motorRecord.cc:3968-4017),
/// the load-time counterpart of [`apply_mres_cascade`]: the raw-wins rule —
/// a NONZERO raw limit loaded from the database rescales its dial partner;
/// a zero raw is seeded from the dial value. Under MRES < 0 the pairs cross
/// (raw low <-> dial high) and scale by |MRES|. init_record's later
/// set_dial_highlimit/lowlimit (717-718) belong to the device init that
/// reaches them ([`MotorRecord::set_dial_limit`]).
///
/// Must run after all `field()` values are applied (the dial put handlers
/// leave the raw pair untouched until init).
pub(crate) fn motor_sync_limits_at_init(rec: &mut MotorRecord) {
    let mres = rec.conv.mres;
    if mres == 0.0 {
        return;
    }
    let crossed = mres < 0.0;
    let mres = mres.abs();
    let (raw_of_low, raw_of_high) = if crossed {
        (rec.limits.rhlm, rec.limits.rllm)
    } else {
        (rec.limits.rllm, rec.limits.rhlm)
    };
    if raw_of_low != 0.0 {
        rec.limits.dllm = raw_of_low * mres;
        rec.mark(m::DLLM);
    }
    if raw_of_high != 0.0 {
        rec.limits.dhlm = raw_of_high * mres;
        rec.mark(m::DHLM);
    }
    open_nan_limits(rec);
    let (low, high) = (rec.limits.dllm / mres, rec.limits.dhlm / mres);
    let (rllm, rhlm) = if crossed { (high, low) } else { (low, high) };
    if rec.limits.rllm != rllm {
        rec.limits.rllm = rllm;
        rec.mark(m::RLLM);
    }
    if rec.limits.rhlm != rhlm {
        rec.limits.rhlm = rhlm;
        rec.mark(m::RHLM);
    }
}

/// Which side of the soft-travel-limit pair a put landed on, in the
/// dial frame (after the DIR fold for user-limit puts).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DialLimit {
    High,
    Low,
}

/// Send the driver forward for a soft-limit put (C set_dial_highlimit
/// 4236-4277 / set_dial_lowlimit 4287-4328 send SET_HIGH/LOW_LIMIT from
/// special() before the pp pass runs do_work); false when the device
/// refused it.
fn forward_limit(rec: &mut MotorRecord, side: DialLimit, dial: f64) -> bool {
    rec.send_dial_limit(side == DialLimit::High, dial)
}

/// Send the driver forward for a PID-coefficient put (C special pidcof,
/// motorRecord.cc 3003-3026: build_trans SET_PGAIN/SET_IGAIN/SET_DGAIN
/// at put time). Callers gate on GAIN_SUPPORT and clamp to 0.0–1.0
/// first, matching C's order (gate 3003, clamp 3005-3014, send 3017).
fn queue_pid_gain_forward(rec: &mut MotorRecord, kind: PidGainKind, gain: f64) {
    rec.send_special(vec![MotorCommand::SetPidGain { kind, gain }]);
}

/// C set_dial_highlimit (motorRecord.cc:4243-4275, fd808eb2 PR #206):
/// the raw image of a dial HIGH limit is `dhlm / mres` with the SIGNED
/// resolution; under MRES < 0 it addresses the LOW raw register
/// (SET_LOW_LIMIT -> RLLM).
pub(super) fn update_raw_from_dial_high(rec: &mut MotorRecord, dial: f64) {
    if rec.conv.mres == 0.0 {
        return;
    }
    let tmp_raw = dial / rec.conv.mres;
    if rec.conv.mres < 0.0 {
        rec.limits.rllm = tmp_raw;
        rec.mark(m::RLLM);
    } else {
        rec.limits.rhlm = tmp_raw;
        rec.mark(m::RHLM);
    }
}

/// C set_dial_lowlimit (motorRecord.cc:4294-4326): mirror — under
/// MRES < 0 the dial LOW limit addresses the HIGH raw register.
pub(super) fn update_raw_from_dial_low(rec: &mut MotorRecord, dial: f64) {
    if rec.conv.mres == 0.0 {
        return;
    }
    let tmp_raw = dial / rec.conv.mres;
    if rec.conv.mres < 0.0 {
        rec.limits.rhlm = tmp_raw;
        rec.mark(m::RHLM);
    } else {
        rec.limits.rllm = tmp_raw;
        rec.mark(m::RLLM);
    }
}

/// Per-field RSET metadata (C motorRecord.cc): get_units (3156-3208),
/// get_precision (3313-3337), get_graphic_double (3213-3258),
/// get_control_double (3263-3308), get_alarm_double (3344-3361).
/// The graphic and control switches are identical in C, so one
/// `limits_for` serves both.
pub(crate) fn metadata_override(
    rec: &MotorRecord,
    field: &str,
) -> epics_base_rs::server::record::FieldMetadataOverride {
    let limits = limits_for(rec, field);
    epics_base_rs::server::record::FieldMetadataOverride {
        units: units_for(rec, field),
        precision: precision_for(rec, field),
        disp_limits: limits,
        ctrl_limits: limits,
        alarm_limits: Some(alarm_limits_for(rec, field)),
    }
}

/// The bound C's `get_units` puts on every answer: `siz = dbr_units_size - 1`
/// (`motorRecord.cc:3159`), and `dbr_units_size` is `sizeof(struct dbr_units)`
/// = `DB_UNITS_SIZE` = 16 (`dbAccessDefs.h:108`, `:164`), so 15 bytes plus the
/// NUL C writes at `s[siz]`.
const MOTOR_UNITS_MAX: usize = 15;

/// C get_units (motorRecord.cc:3156-3208): velocity-class fields
/// decorate EGU; acceleration/speed fields carry fixed unit strings; the
/// default arm is the bare EGU. Byte-level concat — EGU is not guaranteed
/// UTF-8.
///
/// C truncates ONCE, after the switch and on every arm alike
/// (`s[siz] = '\0'`, :3205 — `:3204` is the switch's closing brace), so the
/// bound belongs to the funnel and not to
/// the decorating arms: `EGU` is a `size(16)` field, so an EGU of 15 bytes
/// plus `/sec` overflows by four and the default arm can overflow too as
/// soon as anything writes an over-long EGU.
fn units_for(rec: &MotorRecord, field: &str) -> Option<epics_base_rs::types::PvString> {
    use epics_base_rs::types::PvString;
    let decorate = |suffix: &[u8]| [rec.disp.egu.as_bytes(), suffix].concat();
    let s: Vec<u8> = match field {
        "VELO" | "VMAX" | "BVEL" | "VBAS" | "JVEL" | "HVEL" => decorate(b"/sec"),
        "JAR" => decorate(b"/s/s"),
        "ACCL" | "BACC" => b"sec".to_vec(),
        "S" | "SBAS" | "SBAK" => b"rev/sec".to_vec(),
        "SREV" => b"steps/rev".to_vec(),
        "UREV" => decorate(b"/rev"),
        _ => rec.disp.egu.as_bytes().to_vec(),
    };
    Some(PvString::from_bytes(&s[..s.len().min(MOTOR_UNITS_MAX)]))
}

/// C get_precision (motorRecord.cc:3313-3337): raw readbacks and the
/// encoder/motor pulse counts are integers (0), VERS is stamped with
/// 2 digits; every other field seeds PREC and runs recGblGetPrec
/// (recGbl.c:119-144) — integer DBF types force 0, float/double clamp
/// an out-of-range PREC to 15, string fields keep PREC untouched
/// (`None` keeps the record-level PREC).
fn precision_for(rec: &MotorRecord, field: &str) -> Option<i16> {
    match field {
        "RRBV" | "RMP" | "REP" => Some(0),
        "VERS" => Some(2),
        _ => match MOTOR_FIELDS.iter().find(|f| f.name == field)?.dbf_type {
            DbFieldType::Short
            | DbFieldType::Long
            | DbFieldType::Int64
            | DbFieldType::Char
            | DbFieldType::UChar
            | DbFieldType::Enum
            | DbFieldType::UShort
            | DbFieldType::ULong
            | DbFieldType::UInt64 => Some(0),
            DbFieldType::Float | DbFieldType::Double => {
                if (0..=15).contains(&rec.disp.prec) {
                    None
                } else {
                    Some(15)
                }
            }
            DbFieldType::String => None,
        },
    }
}

/// C get_graphic_double (motorRecord.cc:3213-3258) and
/// get_control_double (3263-3308) — identical switches: positions get
/// the matching limit pair, the raw pair divides the dial limits by
/// the SIGNED resolution (crossed under MRES < 0, C 3235-3244), VELO
/// ranges over VMAX/VBAS, and unlisted fields fall back to
/// recGblGetGraphicDouble's type range.
///
/// That fallback is NOT motor's to define: it is `recGbl.c`'s
/// `getMaxRangeValues` table, shared by every record type in C. This used
/// to be a second copy of those constants here, and it had drifted —
/// `DBF_CHAR` was mapped to 255/0, where C's `CHAR_MAX`/`CHAR_MIN`
/// (recGbl.c:376-379) give 127/-128. Delegate to the one owner
/// ([`rec_gbl_get_graphic_double`]) so the constants cannot drift again.
fn limits_for(rec: &MotorRecord, field: &str) -> Option<(f64, f64)> {
    match field {
        "VAL" | "RBV" => Some((rec.limits.hlm, rec.limits.llm)),
        "DVAL" | "DRBV" => Some((rec.limits.dhlm, rec.limits.dllm)),
        "RVAL" | "RRBV" => {
            if rec.conv.mres >= 0.0 {
                Some((
                    rec.limits.dhlm / rec.conv.mres,
                    rec.limits.dllm / rec.conv.mres,
                ))
            } else {
                Some((
                    rec.limits.dllm / rec.conv.mres,
                    rec.limits.dhlm / rec.conv.mres,
                ))
            }
        }
        "VELO" => Some((rec.vel.vmax, rec.vel.vbas)),
        _ => {
            let desc = MOTOR_FIELDS.iter().find(|f| f.name == field)?;
            // C's own discriminator: `pdbFldDes->field_type`, the `.dbd`
            // declaration (recGbl.c:151/:169). It already says both things
            // this used to spell out — DBF_MENU/DBF_DEVICE have no case in
            // the switch, and a runtime-typed field declares DBF_NOACCESS,
            // which C never sees retyped here.
            rec_gbl_get_graphic_double(desc.declared_dbf)
        }
    }
}

/// C get_alarm_double (motorRecord.cc:3344-3361): VAL/DVAL serve
/// HIHI/HIGH/LOW/LOLO unconditionally (no severity gate); every other
/// field gets recGblGetAlarmDouble's "no alarm limits" NaNs
/// (recGbl.c:155-162).
fn alarm_limits_for(rec: &MotorRecord, field: &str) -> (f64, f64, f64, f64) {
    if field == "VAL" || field == "DVAL" {
        (
            rec.alarm.hihi,
            rec.alarm.high,
            rec.alarm.low,
            rec.alarm.lolo,
        )
    } else {
        rec_gbl_get_alarm_double()
    }
}
