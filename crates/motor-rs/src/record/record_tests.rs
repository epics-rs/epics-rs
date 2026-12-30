use super::MONITOR_POSTS_NAMED;
use crate::MotorRecord;
use crate::flags::*;
use epics_base_rs::server::record::EventMask;
use epics_base_rs::server::record::FieldDeclaration;
use epics_base_rs::server::record::LinkRead;
use epics_base_rs::server::record::LinkType;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::EpicsValue;

/// The port `rec`'s special() puts send through from now on.
/// Whether the pass sent a GET_INFO.
fn sends_get_info(effects: &ProcessEffects) -> bool {
    effects.commands.contains(&MotorCommand::Poll)
}

fn capture(
    rec: &mut MotorRecord,
) -> epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<crate::poll_loop::ToAxis> {
    let (port, rx) = crate::device_support::CommandPort::capture();
    rec.set_command_port(port);
    rx
}

/// What the port sent since the last read.
fn sent(
    rx: &mut epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<crate::poll_loop::ToAxis>,
) -> Vec<MotorCommand> {
    let mut commands = Vec::new();
    while let Ok(crate::poll_loop::ToAxis::Batch(batch)) = rx.try_recv() {
        commands.extend(batch.commands);
    }
    commands
}

/// Anchor a mailbox-wired record with a first idle status pulse (Startup
/// pass). C's init_record precedes any dbProcess pass, so tests that drive
/// put/scan passes must run them against an anchored record — an unanchored
/// mailbox-wired record parks its signals until the anchor
/// (do_process_inner's anchor-first gate).
fn anchor(rec: &mut MotorRecord, state: &crate::device_state::SharedDeviceState) {
    use crate::device_state::StampedStatus;
    use asyn_rs::interfaces::motor::MotorStatus;
    state.lock().unwrap().latest_status = Some(StampedStatus {
        seq: 1,
        status: MotorStatus {
            done: true,
            ..MotorStatus::default()
        },
    });
    rec.process().unwrap();
}

#[test]
fn test_default_values() {
    let rec = MotorRecord::new();
    assert_eq!(rec.pos.val, 0.0);
    assert!(rec.stat.dmov != 0);
    assert!(rec.stat.movn == 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert_eq!(rec.ctrl.spmg, SpmgMode::GO);
    // C dbd: MRES has no initial(); init sets 1.0.
    assert_eq!(rec.conv.mres, 0.0);
    // C dbd: VELO has no initial() (0.0, like JVEL/HVEL); ACCL carries
    // initial("0.2").
    assert_eq!(rec.vel().velo, 0.0);
    assert_eq!(rec.vel().accl, 0.2);
    assert_eq!(rec.retry.rtry, 10);
    // C dbd LVIO initial("1"); init_record clears it before the
    // initial-readback check (motorRecord.cc:734-743).
    assert!(rec.limits.lvio != 0);
}

#[test]
fn test_record_type() {
    let rec = MotorRecord::new();
    assert_eq!(rec.record_type(), "motor");
}

#[test]
fn test_field_roundtrip_double() {
    let mut rec = MotorRecord::new();
    rec.put_field("VAL", EpicsValue::Double(42.0)).unwrap();
    assert_eq!(rec.get_field("VAL"), Some(EpicsValue::Double(42.0)));
}

#[test]
fn test_field_roundtrip_short() {
    let mut rec = MotorRecord::new();
    rec.put_field("PREC", EpicsValue::Short(3)).unwrap();
    assert_eq!(rec.get_field("PREC"), Some(EpicsValue::Short(3)));
}

/// The DBF_SHORT buttons are C shorts that dbPut stores as written; the
/// record only tests them non-zero.
#[test]
fn a_put_short_button_reads_back_the_value() {
    for field in [
        "STOP", "HOMF", "HOMR", "JOGF", "JOGR", "TWF", "TWR", "SYNC", "IGSET",
    ] {
        for synced in [false, true] {
            let mut rec = MotorRecord::new();
            if synced {
                rec.init_record(1).unwrap();
            }
            rec.put_field(field, EpicsValue::Short(3)).unwrap();
            assert_eq!(
                rec.get_field(field),
                Some(EpicsValue::Short(3)),
                "{field} synced={synced}"
            );
        }
    }
}

/// MMAP and NMAP are C DBF_ULONGs: a loaded word keeps the bits no
/// `mmap_field` / `nmap_field` names (motorRecord.cc:335-392).
#[test]
fn a_loaded_mark_word_keeps_all_32_bits() {
    let mut rec = MotorRecord::new();
    for field in ["MMAP", "NMAP"] {
        rec.load_field(field, EpicsValue::ULong(u32::MAX)).unwrap();
        assert_eq!(
            rec.get_field(field),
            Some(EpicsValue::ULong(u32::MAX)),
            "{field}"
        );
    }
}

#[test]
fn test_field_roundtrip_string() {
    let mut rec = MotorRecord::new();
    rec.put_field("EGU", EpicsValue::String("mm".into()))
        .unwrap();
    assert_eq!(rec.get_field("EGU"), Some(EpicsValue::String("mm".into())));
}

#[test]
fn test_val_cascades_to_dval_rval() {
    // C special() stores VAL raw; the do_work collection (2204-2235) and
    // the move block (2300-2305) cascade it.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(rec.pos.dval, 0.0, "the put stores VAL only");
    rec.plan_motion(CommandSource::Val);
    assert_eq!(rec.pos.dval, 10.0);
    assert_eq!(rec.pos.rval, 1000);
}

#[test]
fn test_dval_cascades_to_val_rval() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("DVAL", EpicsValue::Double(5.0)).unwrap();
    assert_eq!(rec.pos.val, 0.0, "the put stores DVAL only");
    rec.plan_motion(CommandSource::Dval);
    assert_eq!(rec.pos.val, 5.0);
    assert_eq!(rec.pos.rval, 500);
}

#[test]
fn test_rval_cascades_to_val_dval() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("RVAL", EpicsValue::Long(1000)).unwrap();
    assert_eq!(rec.pos.dval, 0.0, "the put stores RVAL only");
    rec.plan_motion(CommandSource::Rval);
    assert_eq!(rec.pos.dval, 10.0);
    assert_eq!(rec.pos.val, 10.0);
}

#[test]
fn test_type_mismatch() {
    let mut rec = MotorRecord::new();
    let result = rec.put_field("VAL", EpicsValue::String("bad".into()));
    assert!(result.is_err());
}

#[test]
fn test_unknown_field() {
    let mut rec = MotorRecord::new();
    let result = rec.put_field("NONEXIST", EpicsValue::Double(0.0));
    assert!(result.is_err());
}

#[test]
fn test_hlm_cascades_to_dhlm() {
    let mut rec = MotorRecord::new();
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    assert_eq!(rec.limits.dhlm, 100.0);
    assert_eq!(rec.limits.dllm, -100.0);
}

#[test]
fn test_dir_neg_limit_mapping() {
    let mut rec = MotorRecord::new();
    rec.conv.dir = MotorDir::NEG;
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    // DIR=Neg: user 100 -> dial -100, user -100 -> dial 100
    assert_eq!(rec.limits.dhlm, 100.0);
    assert_eq!(rec.limits.dllm, -100.0);
}

#[test]
fn test_spmg_blocks_commands() {
    let mut rec = MotorRecord::new();
    rec.ctrl.spmg = SpmgMode::STOP;
    assert!(!rec.can_accept_command());
    rec.ctrl.spmg = SpmgMode::PAUSE;
    assert!(!rec.can_accept_command());
    rec.ctrl.spmg = SpmgMode::GO;
    assert!(rec.can_accept_command());
    rec.ctrl.spmg = SpmgMode::MOVE;
    assert!(rec.can_accept_command());
}

#[test]
fn test_process_motor_info() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        moving: false,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(10001.0)
    };
    rec.process_motor_info(&status);
    assert_eq!(rec.pos.rmp, 10000);
    assert_eq!(rec.pos.drbv, 10.0);
    assert_eq!(rec.pos.rbv, 10.0);
    assert!(rec.stat.movn == 0);
    assert!(rec.stat.msta.contains(MstaFlags::DONE));
}

#[test]
fn test_limit_strike_completes_move_and_clears_buttons() {
    // C: a struck limit in the commanded direction zeroes MOVN
    // (3741-3743) and releases the latched buttons (3744-3747) even
    // while the driver still reports done=false/moving=true; the
    // process callback then takes the stopped branch (1301/1345)
    // instead of waiting for RA_DONE.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("JVEL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    assert!(
        rec.stat.cdir != 0,
        "forward jog commands positive direction"
    );

    let struck = asyn_rs::interfaces::motor::MotorStatus {
        high_limit: true,
        done: false,
        moving: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(9.0)
    };
    rec.process_motor_info(&struck);
    assert!(rec.stat.movn == 0, "ls_active zeroes MOVN");
    assert!(rec.ctrl.jogf == 0, "C 3744-3747: buttons released");

    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0, "the jog completes despite done=false");
}

#[test]
fn test_driver_problem_completes_and_clears_buttons() {
    // Same C gate, RA_PROBLEM leg: a driver fault mid-home stops the
    // record's bookkeeping and drops the latched button.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));

    let fault = asyn_rs::interfaces::motor::MotorStatus {
        problem: true,
        done: false,
        moving: true,
        ..Default::default()
    };
    rec.process_motor_info(&fault);
    assert!(rec.stat.movn == 0, "RA_PROBLEM zeroes MOVN");
    assert!(rec.ctrl.homf == 0, "C 3744-3747: button released");

    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0, "completion proceeds despite done=false");
}

#[test]
fn test_athm_tracks_home_switch_every_poll() {
    // C 3755-3762: ATHM is the home-switch state on every poll —
    // RA_HOME normally, EA_HOME when UEIP=Yes — and drops when the
    // axis leaves the switch.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    let on_switch = asyn_rs::interfaces::motor::MotorStatus {
        home: true,
        has_encoder: true,
        ..Default::default()
    };
    rec.process_motor_info(&on_switch);
    assert!(rec.stat.athm != 0, "RA_HOME drives ATHM under UEIP=No");

    let off_switch = asyn_rs::interfaces::motor::MotorStatus::default();
    rec.process_motor_info(&off_switch);
    assert!(rec.stat.athm == 0, "ATHM drops when the switch releases");

    // UEIP=Yes reads the encoder home signal instead.
    rec.conv.ueip = 1;
    rec.process_motor_info(&on_switch);
    assert!(rec.stat.athm == 0, "RA_HOME is ignored under UEIP=Yes");
    let encoder_home = asyn_rs::interfaces::motor::MotorStatus {
        encoder_home: true,
        has_encoder: true,
        ..Default::default()
    };
    rec.process_motor_info(&encoder_home);
    assert!(rec.stat.athm != 0, "EA_HOME drives ATHM under UEIP=Yes");
}

#[test]
fn test_process_motor_info_marks_diff_rdif() {
    // C process_motor_info (motorRecord.cc:3764-3767) MARKs M_DIFF/M_RDIF
    // on every CALLBACK_DATA pass, so monitor() (3522-3531) posts both
    // whether or not the following error moved. MMAP is C's mark word.
    let diff_rdif = (1 << 27) | (1 << 28);
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    let mmap = |rec: &MotorRecord| match rec.get_field("MMAP") {
        Some(EpicsValue::ULong(v)) => v,
        other => panic!("MMAP: {other:?}"),
    };
    assert_eq!(mmap(&rec) & diff_rdif, 0, "a fresh record has no mark");

    let status = asyn_rs::interfaces::motor::MotorStatus::default();
    rec.process_motor_info(&status);
    assert_eq!(
        mmap(&rec) & diff_rdif,
        diff_rdif,
        "a CALLBACK_DATA pass marks DIFF/RDIF"
    );
}

#[test]
fn test_sync_positions() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.pos.drbv = 5.0;
    rec.pos.rbv = 5.0;
    rec.pos.rrbv = 500;
    rec.sync_positions();
    assert_eq!(rec.pos.dval, 5.0);
    assert_eq!(rec.pos.val, 5.0);
    // C 843: rval = NINT(dval / mres)
    assert_eq!(rec.pos.rval, 500);
    assert_eq!(rec.pos.diff, 0.0);
}

#[test]
fn test_sync_positions_rval_is_motor_raw_not_rrbv() {
    // C 712/843/4455: the synced RVAL is NINT(dval/mres) — under
    // UEIP=Yes RRBV holds encoder counts (ERES scale), which must not
    // land in the raw MOTOR command field.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.eres = 0.002;
    rec.conv.ueip = 1;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&status);
    assert_eq!(rec.pos.rrbv, 5000, "encoder counts");

    rec.sync_positions();
    assert_eq!(rec.pos.dval, 10.0);
    assert_eq!(rec.pos.rval, 10000, "raw motor steps = dval/mres");
    assert_eq!(rec.internal.lrvl, 10000);
}

#[test]
fn test_soft_limit_rejects_move() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.limits.lvio = 0;
    rec.stat.msta = MstaFlags::DONE;

    // Try to move beyond limits
    rec.pos.dval = 200.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(rec.limits.lvio != 0);
    assert!(effects.commands.is_empty());
}

/// A DVAL/MRES rounding outside the epicsInt32 RVAL has no step count and
/// is refused like a refused move, as is a non-finite DVAL under MRES 0;
/// the widest counts either side are dispatched, from a DRBV of the other
/// sign.
#[test]
fn a_target_is_dispatched_only_with_an_i32_step_count() {
    const TOP: f64 = 2_147_483_648.0; // 2^31
    for (mres, dval, drbv, dispatched) in [
        (1.0, TOP, 0.0, false),
        (1.0, TOP - 0.5, 0.0, false),
        (1.0, -TOP - 1.0, 0.0, false),
        (0.5, TOP / 2.0, 0.0, false),
        (1e-9, 10.0, 0.0, false),
        (0.0, f64::INFINITY, 0.0, false),
        (1.0, TOP - 1.0, -2048.0, true),
        (1.0, -TOP, 2048.0, true),
        (0.5, (TOP - 1.0) / 2.0, 0.0, true),
    ] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = mres;
        rec.stat.msta = MstaFlags::DONE;
        rec.pos.drbv = drbv;
        rec.put_field("DVAL", EpicsValue::Double(dval)).unwrap();
        let effects = rec.plan_motion(CommandSource::Dval);
        let moved =
            (effects.commands.iter()).any(|c| matches!(c, MotorCommand::MoveAbsolute { .. }));
        assert_eq!(moved, dispatched, "DVAL {dval:e} at MRES {mres}");
        if !dispatched {
            assert_eq!(rec.pos.dval, 0.0, "DVAL {dval:e} rolled back");
            assert!(rec.stat.dmov != 0 && rec.stat.mip.is_empty());
        }
    }
}

#[test]
fn test_absolute_move_sets_dmov_false() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;

    let effects = rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.dmov == 0);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    // C 2527-2535: the speeds, then the move; GO's completion processes the
    // record and the driver wakes its poller, so no status refresh follows.
    assert!(!effects.request_poll);
    assert!(matches!(
        effects.commands[..],
        [
            MotorCommand::SetVelocity { .. },
            MotorCommand::SetVelBase { .. },
            ..,
            MotorCommand::MoveAbsolute { .. }
        ]
    ));
}

#[test]
fn test_stop_during_move() {
    let mut rec = MotorRecord::new();
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.stat.movn = 1;
    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.pos.rrbv = 2500;

    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(rec.stat.mip.contains(MipFlags::STOP));
    assert_eq!(effects.commands.len(), 1);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    // C parity: drive fields are NOT synced at stop-put time (C only sets
    // pp=TRUE while the axis decelerates, motorRecord.cc:1890-1894)...
    assert_eq!(rec.pos.val, 0.0);

    // ...the VAL<-RBV sync happens when the axis has actually stopped.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 25.0);
}

#[test]
fn test_jog_start_stop() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;

    // Start jog forward
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.dmov == 0);
    assert!(rec.stat.mip.contains(MipFlags::JOGF));
    // C 2140-2142: SET_VEL_BASE, SET_ACCEL, JOG.
    assert!(matches!(
        effects.commands[..],
        [
            MotorCommand::SetVelBase { .. },
            MotorCommand::SetAccel { .. },
            MotorCommand::MoveVelocity { velocity, .. }
        ] if velocity > 0.0
    ));

    // Stop jog
    rec.ctrl.jogf = 0;
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
}

#[test]
fn test_home_forward() {
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;

    rec.ctrl.homf = 1;
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.dmov == 0);
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    // C does not clear the button at dispatch: HOMF reads back 1 for
    // the whole home and clears at completion (postProcess 893-906).
    assert!(rec.ctrl.homf != 0);
    // C 2052-2055: SET_VELOCITY, SET_VEL_BASE and a SET_ACCEL if positive.
    assert!(matches!(
        effects.commands[..],
        [
            MotorCommand::SetVelocity { .. },
            MotorCommand::SetVelBase { .. },
            ..,
            MotorCommand::Home { forward: true, .. }
        ]
    ));
}

#[test]
fn test_set_mode_offset_redefinition_retranslates_user_limits() {
    // C set_userlimits at every offset redefinition: SET VAL collection
    // (motorRecord.cc:2220) and the load_pos Variable leg (3800) —
    // HLM/LLM re-derive from DHLM/DLLM through the new offset.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.internal.lval = 5.0;
    rec.internal.ldvl = 5.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    // DVAL redefinition (FOFF=Variable default): off = 5 - 0 = 5.
    rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Set);
    assert_eq!(rec.pos.off, 5.0);
    assert_eq!(rec.limits.hlm, 15.0, "HLM follows the new offset");
    assert_eq!(rec.limits.llm, -5.0, "LLM follows the new offset");

    // VAL redefinition: off = 7 - 0 = 7.
    rec.put_field("VAL", EpicsValue::Double(7.0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Val);
    assert_eq!(rec.pos.off, 7.0);
    assert_eq!(rec.limits.hlm, 17.0);
    assert_eq!(rec.limits.llm, -3.0);
}

#[test]
fn test_set_foff_variable_val_completes_without_command() {
    // C 2206-2227: SET + FOFF=Variable VAL acts directly — offset and
    // RBV retranslate, mip = MIP_DONE, dmov = TRUE, and the pass
    // returns before the move block: no LOAD_POS, no motion.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.stat.dmov = 0; // a stale low DMOV completes on the spot
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "no LOAD_POS, no motion");
    assert_eq!(rec.pos.off, 95.0);
    assert_eq!(rec.pos.dval, 5.0, "DVAL untouched");
    assert_eq!(rec.pos.rbv, 100.0, "RBV retranslated through new OFF");
    assert!(rec.stat.dmov != 0, "C 2225: dmov = TRUE");
    assert!(rec.stat.mip.is_empty(), "C 2223: mip = MIP_DONE");
}

/// C 2215 stores a NaN offset for a NaN VAL in SET + FOFF=Variable (the
/// oracle on motorSim: OFF, RBV, HLM and LLM read nan). The redefinition
/// is refused instead, for every input that folds into VAL.
#[test]
fn a_set_redefinition_to_a_non_finite_offset_is_refused() {
    for (input, bad) in [
        ("VAL", f64::NAN),
        ("VAL", f64::INFINITY),
        ("RLV", f64::NAN),
        ("TWV", f64::NAN),
    ] {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.conv.mres = 1.0;
        rec.stat.msta = MstaFlags::DONE;
        rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
        rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
        rec.pos.val = 5.0;
        rec.pos.dval = 5.0;
        rec.pos.drbv = 5.0;
        rec.internal.lval = 5.0;
        rec.internal.ldvl = 5.0;
        rec.internal.lrvl = 5;
        rec.pos.rval = 5;
        rec.put_field("SET", EpicsValue::Short(1)).unwrap();
        let src = match input {
            "TWV" => {
                rec.ctrl.twv = bad;
                rec.ctrl.twf = 1;
                CommandSource::Twf
            }
            "RLV" => {
                rec.put_field("RLV", EpicsValue::Double(bad)).unwrap();
                CommandSource::Rlv
            }
            _ => {
                rec.put_field("VAL", EpicsValue::Double(bad)).unwrap();
                CommandSource::Val
            }
        };
        let effects = rec.plan_motion(src);
        let case = format!("{input} {bad}");
        assert!(
            !(effects.commands.iter()).any(|c| matches!(
                c,
                MotorCommand::MoveAbsolute { .. } | MotorCommand::SetPosition { .. }
            )),
            "{case}: {:?}",
            effects.commands
        );
        assert_eq!(rec.pos.off, 0.0, "{case}: OFF kept");
        assert_eq!((rec.limits.hlm, rec.limits.llm), (10.0, -10.0), "{case}");
        assert_eq!(
            (rec.pos.val, rec.pos.dval),
            (5.0, 5.0),
            "{case}: rolled back"
        );
        assert_eq!(rec.internal.lval, 5.0, "{case}");
        assert!(rec.stat.dmov != 0 && rec.stat.mip.is_empty(), "{case}");
    }
}

/// Special OFF (2786-2791) takes a NaN or infinite offset in C, and VAL,
/// RBV and the user limits follow it; the put is refused instead.
#[test]
fn an_offset_put_that_is_not_finite_is_refused() {
    for bad in [f64::NAN, f64::NEG_INFINITY] {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.conv.mres = 1.0;
        rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
        rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
        rec.pos.dval = 5.0;
        rec.pos.drbv = 5.0;
        rec.put_field("OFF", EpicsValue::Double(1.0)).unwrap();
        assert_eq!((rec.pos.val, rec.pos.rbv), (6.0, 6.0));
        rec.put_field("OFF", EpicsValue::Double(bad)).unwrap_err();
        assert_eq!(rec.pos.off, 1.0, "OFF {bad}");
        assert_eq!((rec.pos.val, rec.pos.rbv), (6.0, 6.0), "OFF {bad}");
        assert_eq!((rec.limits.hlm, rec.limits.llm), (11.0, -9.0), "OFF {bad}");
        assert_eq!(rec.internal.lval, 1.0, "OFF {bad}");
    }
}

/// A record at DVAL 5 and OFF 1 (VAL 6, user limits 11/-9) holding a NaN
/// `field` unprocessed: stored, as a disabled record stores a put, or
/// collected under SPMG=Pause, which returns before the move block.
fn holding_a_nan(field: &str, paused: bool, foff: FreezeOffset) -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.mres = 1.0;
    rec.conv.foff = foff;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.pos.rmp = 5;
    rec.pos.rval = 5;
    rec.internal.ldvl = 5.0;
    rec.internal.lrvl = 5;
    rec.put_field("OFF", EpicsValue::Double(1.0)).unwrap();
    assert_eq!((rec.pos.val, rec.internal.lval), (6.0, 6.0));
    if paused {
        rec.put_field("SPMG", EpicsValue::Short(1)).unwrap();
        rec.do_process();
    }
    rec.put_field(field, EpicsValue::Double(f64::NAN)).unwrap();
    if paused {
        rec.do_process();
        assert!(
            rec.pos.dval.is_nan(),
            "the Pause holds the collected target"
        );
    }
    rec
}

/// Special DIR derives the FOFF=Variable offset from the VAL and DVAL the
/// record holds (C 2777), so a held NaN leaves OFF, RBV and the user limits
/// NaN in C. The DIR put is refused instead.
#[test]
fn a_dir_put_over_a_held_target_that_is_not_finite_is_refused() {
    for (field, paused) in [("VAL", false), ("DVAL", false), ("VAL", true)] {
        let mut rec = holding_a_nan(field, paused, FreezeOffset::VARIABLE);
        rec.put_field("DIR", EpicsValue::Short(1)).unwrap_err();
        let case = format!("{field} paused={paused}");
        assert_eq!(rec.conv.dir, MotorDir::POS, "{case}: DIR kept");
        assert_eq!((rec.pos.off, rec.pos.rbv), (1.0, 6.0), "{case}");
        assert_eq!((rec.limits.hlm, rec.limits.llm), (11.0, -9.0), "{case}");
    }
}

/// C's resolution block loads the held target with no step-count gate
/// (1988-1989): a NaN DVAL is loaded (3812), and under FOFF=Variable a NaN
/// VAL or DVAL becomes OFF (3796-3798). The place of the axis is loaded.
#[test]
fn a_resolution_change_loads_no_held_target_that_is_not_finite() {
    for foff in [FreezeOffset::VARIABLE, FreezeOffset::FROZEN] {
        for (field, paused) in [("VAL", false), ("DVAL", false), ("VAL", true)] {
            let mut rec = holding_a_nan(field, paused, foff);
            rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
            let effects = rec.do_process();
            let case = format!("{foff:?} {field} paused={paused}");
            assert!(
                effects
                    .commands
                    .contains(&MotorCommand::SetPosition { position: 10.0 }),
                "{case}: {:?}",
                effects.commands
            );
            assert_eq!(rec.pos.off, 1.0, "{case}");
            assert_eq!((rec.internal.lval, rec.internal.ldvl), (6.0, 5.0), "{case}");
            assert!(
                rec.limits.hlm.is_finite() && rec.limits.llm.is_finite(),
                "{case}"
            );
        }
    }
}

/// A finite VAL and DVAL can still differ past f64::MAX, an infinite
/// offset C load_pos stores (3796-3798). The SET redefinition is refused
/// like a refused move.
#[test]
fn a_set_load_to_an_offset_that_is_not_finite_is_refused() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1e300;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 1e308;
    rec.pos.off = 1e308;
    rec.internal.lval = 1e308;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(-1e308)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        !(effects.commands.iter()).any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "{:?}",
        effects.commands
    );
    assert_eq!(
        (rec.pos.val, rec.pos.dval, rec.pos.off),
        (1e308, 0.0, 1e308)
    );
    assert!(rec.stat.dmov != 0 && rec.stat.mip.is_empty());
}

#[test]
fn test_set_dval_load_pos_pulses_dmov_and_refreshes_status() {
    // C load_pos (motorRecord.cc:3771-3817): SET-mode DVAL re-anchors
    // the controller — LOAD_POS then GET_INFO, mip = MIP_LOAD_P, DMOV
    // pulses low; the status callback completes it (1405-1409).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    // The lasts track the established position (C: synced at the
    // dispatch that reached 5.0) — the redefinition below must differ
    // from them to pass the move-block entry gate (2241).
    rec.internal.lval = 5.0;
    rec.internal.ldvl = 5.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { position } if *position == 0.0)),
        "LOAD_POS dispatched at the redefined DVAL"
    );
    assert!(
        sends_get_info(&effects),
        "C: LOAD_POS is followed by GET_INFO"
    );
    assert_eq!(rec.stat.mip, MipFlags::LOAD_P);
    assert!(rec.stat.dmov == 0, "DMOV pulses low during the load");

    // GET_INFO callback: driver reports done at the new position.
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(0.0)
    };
    rec.process_motor_info(&status);
    let _ = rec.check_completion();
    assert!(rec.stat.mip.is_empty(), "C 1405-1409: LOAD_P -> DONE");
    assert!(
        rec.stat.dmov != 0,
        "DMOV returns TRUE on the status callback"
    );
}

#[test]
fn test_set_mode_tweak_redefinition_retranslates_user_limits() {
    // The tweak fold in SET mode runs the same VAL redefinition (C
    // 2167-2181 feeding 2204-2227) — limits follow the offset.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.val = 0.0;
    rec.pos.dval = 0.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.ctrl.twv = 2.0;

    rec.ctrl.twf = 1;
    rec.plan_motion(CommandSource::Twf);
    assert_eq!(rec.pos.off, 2.0, "tweak fold redefined the offset");
    assert_eq!(rec.limits.hlm, 12.0);
    assert_eq!(rec.limits.llm, -8.0);
}

#[test]
fn test_set_dval_under_pause_defers_load_pos_to_go() {
    // C 2237: stop_or_pause returns before the move block, so a
    // SET-mode DVAL written under Pause keeps its dval != ldvl signal
    // and the Go pass's set test (2257-2263) dispatches the load_pos.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.internal.ldvl = 5.0;
    rec.internal.lval = 5.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);

    rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects.commands.is_empty(),
        "C 2237: no LOAD_POS while paused"
    );
    assert!(
        !rec.stat.mip.contains(MipFlags::LOAD_P),
        "the redefinition stays pending, not in flight"
    );

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { position } if *position == 0.0)),
        "Go dispatches the deferred load_pos"
    );
    assert_eq!(rec.stat.mip, MipFlags::LOAD_P);
    assert!(rec.stat.dmov == 0, "DMOV pulses low during the load");
    assert!(
        sends_get_info(&effects),
        "C: LOAD_POS is followed by GET_INFO"
    );
}

#[test]
fn test_set_frozen_tweak_under_pause_defers_load_pos_to_go() {
    // The tweak fold is collected under stop_or_pause (C 2167-2181
    // precede the 2237 return) and propagates VAL -> DVAL, but the
    // load_pos dispatch belongs to the move block — it must wait for
    // the Go pass, not fire from the fold.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.foff = FreezeOffset::FROZEN;
    rec.internal.ldvl = 0.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.ctrl.twv = 2.0;

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(
        effects.commands.is_empty(),
        "paused fold collects, never dispatches"
    );
    assert_eq!(rec.pos.dval, 2.0, "fold propagated VAL -> DVAL");
    assert!(!rec.stat.mip.contains(MipFlags::LOAD_P));

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { position } if *position == 2.0)),
        "Go dispatches the deferred load_pos at the folded target"
    );
    assert_eq!(rec.stat.mip, MipFlags::LOAD_P);
}

#[test]
fn test_rlv_in_set_mode_redefines_offset_without_motion() {
    // C 2187-2193 fold + 2204-2227 collection: an RLV written in SET
    // mode (FOFF=Variable) redefines the offset like a direct VAL
    // write — DVAL untouched, no command, completes on the spot.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.put_field("RLV", EpicsValue::Double(2.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Rlv);
    assert!(effects.commands.is_empty(), "no motion, no LOAD_POS");
    assert_eq!(rec.pos.val, 7.0, "RLV folded into VAL");
    assert_eq!(rec.pos.rlv, 0.0, "RLV consumed by the fold");
    assert_eq!(rec.pos.dval, 5.0, "DVAL untouched");
    assert_eq!(rec.pos.off, 2.0, "offset adopts the redefinition");
    assert!(rec.stat.dmov != 0);
    assert!(rec.stat.mip.is_empty());
}

#[test]
fn test_sset_suse_fof_vof_momentary_commands() {
    // C special (motorRecord.cc:2963-2984): SSET/SUSE force SET to
    // Set/Use and FOF/VOF force FOFF to Frozen/Variable on ANY write —
    // the handler never looks at the written value, so a 0 write
    // triggers too.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("SSET", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.conv.set, 1, "any SSET write forces SET mode");
    rec.put_field("SUSE", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.conv.set, 0, "any SUSE write forces USE mode");

    rec.put_field("FOF", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.conv.foff, FreezeOffset::FROZEN, "FOF freezes FOFF");
    rec.put_field("VOF", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.conv.foff, FreezeOffset::VARIABLE, "VOF unfreezes FOFF");

    // The cells echo the last written value, like the C fields the
    // special() handler leaves untouched.
    rec.put_field("SSET", EpicsValue::Short(7)).unwrap();
    assert_eq!(rec.get_field("SSET"), Some(EpicsValue::Short(7)));
}

#[test]
fn test_runtime_mres_change_use_mode_reanchors_with_load_pos() {
    // C do_work (motorRecord.cc:1937-1991): the pp(TRUE) process pass
    // after a runtime MRES write re-anchors a USE-mode record via
    // load_pos — LOAD_POS at the current DVAL, MIP_LOAD_P, DMOV low,
    // GET_INFO.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    let effects = rec.do_process();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "USE-mode re-anchor dispatches LOAD_POS"
    );
    assert!(
        sends_get_info(&effects),
        "C: LOAD_POS is followed by GET_INFO"
    );
    assert_eq!(rec.stat.mip, MipFlags::LOAD_P);
    assert!(rec.stat.dmov == 0, "DMOV pulses low during the load");
    assert!(
        !rec.internal.res_reanchor,
        "the mark dies with its process pass"
    );
}

#[test]
fn test_runtime_mres_change_with_an_encoder_sends_the_ratio_first() {
    // C do_work 1946-1978: with EA_PRESENT, SET_ENC_RATIO precedes the
    // re-anchor's LOAD_POS; build_trans divides the pulse pair.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE | MstaFlags::ENCODER_PRESENT;
    rec.init_record(1).unwrap();
    rec.conv.eres = 0.001;

    rec.put_field("MRES", EpicsValue::Double(0.004)).unwrap();
    let effects = rec.do_process();
    assert!(
        matches!(
            effects.commands[..],
            [MotorCommand::SetEncoderRatio { pulses }, MotorCommand::SetPosition { .. }, MotorCommand::Poll]
                if pulses == [1_000.0 / 0.001, 1_000.0 / 0.004]
        ),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_runtime_mres_change_without_an_encoder_sends_no_ratio() {
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("MRES", EpicsValue::Double(0.004)).unwrap();
    let effects = rec.do_process();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetEncoderRatio { .. })),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_runtime_mres_change_set_mode_resyncs_drive_values() {
    // C do_work 1981-1987: in SET mode the resolution change sends GET_INFO,
    // no LOAD_POS. The drive values are then taken from the readback at the
    // new resolution, as postProcess does (827-849).
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();
    rec.pos.val = 5.0;
    rec.internal.lval = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    let effects = rec.do_process();
    assert!(
        effects.commands == [MotorCommand::Poll],
        "SET mode re-anchors without LOAD_POS"
    );
    assert!(sends_get_info(&effects), "C 1984-1986: GET_INFO");
    assert!(rec.stat.dmov != 0, "no motion: DMOV stays TRUE");

    // GET_INFO callback: the controller still reports 8 steps, now 4 EGU.
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(8.0)
    };
    rec.process_motor_info(&status);
    let _ = rec.check_completion();
    assert!(rec.internal.pp == 0, "postProcess consumed pp");
    assert_eq!(rec.pos.dval, 4.0, "DVAL re-synced from the readback");
    assert_eq!(rec.pos.val, rec.pos.rbv, "VAL re-synced from RBV");
}

/// C's resolution block loads DVAL with no step count at the new MRES
/// (1988-1989): on motorSim, MRES 1e-9 at DVAL 10 sends LOAD_POS 1e10 and
/// reads RRBV -2147483648, and 1e-300 leaves the record moving nowhere.
/// Nothing is loaded; the record takes the readback as SET mode does
/// (1981-1987).
#[test]
fn a_resolution_change_with_no_step_count_takes_the_readback() {
    for mres in [1e-9, 1e-300] {
        let mut rec = MotorRecord::new();
        rec.stat.msta = MstaFlags::DONE;
        rec.init_record(1).unwrap();
        rec.conv.mres = 0.001;
        (rec.pos.val, rec.pos.dval, rec.pos.rval) = (10.0, 10.0, 10_000);
        let i = &mut rec.internal;
        (i.lval, i.ldvl, i.lrvl) = (10.0, 10.0, 10_000);
        (rec.pos.rbv, rec.pos.drbv, rec.pos.rmp, rec.pos.rrbv) = (10.0, 10.0, 10_000, 10_000);

        rec.put_field("MRES", EpicsValue::Double(mres)).unwrap();
        let effects = rec.do_process();
        assert_eq!(effects.commands, [MotorCommand::Poll], "MRES {mres:e}");
        assert!(rec.stat.dmov != 0 && rec.stat.mip.is_empty());

        // GET_INFO callback: the controller still reports 10000 steps.
        let status = asyn_rs::interfaces::motor::MotorStatus {
            done: true,
            ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(10_000.0)
        };
        rec.process_motor_info(&status);
        let _ = rec.check_completion();
        let dial = 10_000.0 * mres;
        let drive = (dial, dial, 10_000);
        assert_eq!(
            (rec.pos.val, rec.pos.dval, rec.pos.rval),
            drive,
            "MRES {mres:e}"
        );
        let i = &rec.internal;
        assert_eq!((i.lval, i.ldvl, i.lrvl), drive, "MRES {mres:e}");
    }
}

#[test]
fn test_plain_ueip_change_does_not_reanchor() {
    // C special UEIP (2934-2950): a plain UEIP change never MARKs
    // M_UEIP — only the no-encoder override does — so the do_work
    // re-anchor must NOT fire. URIP forcing UEIP off (2955-2959) DOES
    // mark and re-anchors.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE | MstaFlags::ENCODER_PRESENT;
    rec.init_record(1).unwrap();

    rec.put_field("UEIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.ueip, 1);
    let effects = rec.do_process();
    assert!(
        effects.commands.is_empty(),
        "plain UEIP change: no LOAD_POS in C"
    );
    assert!(rec.stat.mip.is_empty());

    // URIP=Yes forces UEIP off — that override path marks M_UEIP.
    rec.put_field("URIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.ueip, 0);
    let effects = rec.do_process();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "UEIP forced off re-anchors via load_pos"
    );
    assert_eq!(rec.stat.mip, MipFlags::LOAD_P);
}

#[test]
fn test_db_loaded_ueip_survives_until_first_poll() {
    // C applies .db field() values as raw struct writes (special() never
    // runs during dbLoadRecords), so field(UEIP,"Yes") survives load even
    // though MSTA is still empty. The first poll performs the encoder
    // check (C 3671-3675) and demotes UEIP without MARKing M_UEIP.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;

    rec.put_field("UEIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(
        rec.conv.ueip, 1,
        "load-time UEIP=Yes stored raw, not vetoed"
    );

    let no_encoder = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(10.0)
    };
    rec.process_motor_info(&no_encoder);
    assert_eq!(rec.conv.ueip, 0, "first poll without encoder demotes UEIP");
    assert!(
        !rec.internal.res_reanchor,
        "C 3671-3675 posts the demotion without MARK — no re-anchor"
    );

    // After init, a runtime put repeats the C special() veto (2947-2948):
    // UEIP=Yes with no encoder is overridden back and MARKs M_UEIP.
    rec.init_record(1).unwrap();
    rec.put_field("UEIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.ueip, 0, "runtime no-encoder put is vetoed");
    assert!(rec.internal.res_reanchor, "the veto path MARKs M_UEIP");
}

#[test]
fn test_db_loaded_ueip_kept_when_encoder_present() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.eres = 0.002;

    rec.put_field("UEIP", EpicsValue::Short(1)).unwrap();
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&status);
    assert_eq!(rec.conv.ueip, 1, "encoder present: loaded UEIP=Yes is kept");
    assert_eq!(rec.pos.rrbv, 5000, "readback follows the encoder (REP)");
}

#[test]
fn test_db_loaded_urip_does_not_kill_ueip() {
    // C special URIP (2955-2959) is runtime-only: a .db loading both
    // UEIP=Yes and URIP=Yes stores both raw; the poll readback checks
    // UEIP first (C 3676), so UEIP wins while the encoder is present.
    let mut rec = MotorRecord::new();
    rec.put_field("UEIP", EpicsValue::Short(1)).unwrap();
    rec.put_field("URIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.ueip, 1, "load-time URIP write leaves UEIP alone");
    assert_eq!(rec.conv.urip, 1);

    // At runtime the special interplay applies: URIP=Yes forces UEIP=No.
    rec.init_record(1).unwrap();
    rec.put_field("URIP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.ueip, 0, "runtime URIP=Yes forces UEIP off");
}

#[test]
fn test_sset_fof_load_time_writes_store_raw() {
    // C special SSET/SUSE/FOF/VOF (2963-2984) never runs during
    // dbLoadRecords — a load-time write stores the short without
    // forcing SET/FOFF.
    let mut rec = MotorRecord::new();

    rec.put_field("SSET", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.set, 0, "load-time SSET does not force SET mode");
    assert_eq!(rec.get_field("SSET"), Some(EpicsValue::Short(1)));

    rec.put_field("FOF", EpicsValue::Short(1)).unwrap();
    assert_eq!(
        rec.conv.foff,
        FreezeOffset::VARIABLE,
        "load-time FOF does not force FOFF (dbd default Variable)"
    );
    assert_eq!(rec.get_field("FOF"), Some(EpicsValue::Short(1)));
}

#[test]
fn test_encoder_loss_demotes_ueip_on_poll() {
    // C overwrites pmr->msta wholesale each poll, so EA_PRESENT is pure
    // driver truth — an axis that stops reporting its encoder demotes
    // UEIP on the next poll (3671-3675). The record must not latch the
    // bit and keep the encoder path alive.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.eres = 0.002;
    rec.conv.ueip = 1;

    let with_encoder = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&with_encoder);
    assert_eq!(rec.conv.ueip, 1);
    assert!(rec.stat.msta.contains(MstaFlags::ENCODER_PRESENT));

    let lost_encoder = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: false,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&lost_encoder);
    assert_eq!(rec.conv.ueip, 0, "encoder loss demotes UEIP");
    assert!(
        !rec.stat.msta.contains(MstaFlags::ENCODER_PRESENT),
        "EA_PRESENT follows the driver, not a record-side latch"
    );
    assert_eq!(rec.pos.rrbv, 10000, "readback fell back to the motor path");
}

#[test]
fn a_new_resolution_beside_a_stop_loads_the_position() {
    // C returns at the STOP (1866-1911) and monitor() clears the mark: the
    // controller counts on in the old resolution, and RBV jumps.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.ctrl.stop = 1; // latent stop pulse rides the same pass
    let effects = rec.do_process();
    let load = MotorCommand::SetPosition { position: 0.0 };
    assert!(effects.commands.contains(&load), "{:?}", effects.commands);
    assert!(!rec.internal.res_reanchor);
}

#[test]
fn test_blocked_homf_stays_latched_and_zero_write_unlatches() {
    // C home gate (2013-2014): a HOMF blocked by its limit switch
    // simply fails the gate — the button stays latched (no clear, no
    // DMOV change). A HOMF=0 put writes the field and un-latches it.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.limits.hls = 1;

    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(effects.commands.is_empty(), "blocked home must not fire");
    assert!(
        rec.ctrl.homf != 0,
        "button stays latched like C's failed gate"
    );
    assert!(rec.stat.dmov != 0, "no DMOV drop outside the gate");
    assert!(rec.stat.mip.is_empty());

    rec.put_field("HOMF", EpicsValue::Short(0)).unwrap();
    assert!(rec.ctrl.homf == 0, "a 0-write un-latches the parked button");
}

#[test]
fn test_pause_during_active_home_clears_buttons() {
    // C 1899-1900: `if (mip & MIP_HOME) clear_buttons()` — the Pause
    // path cancels an ACTIVE home's latched button, not only a queued
    // one, so Go must not re-dispatch the home.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    assert!(rec.ctrl.homf != 0, "button reads 1 during the home");

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert!(rec.ctrl.homf == 0, "Pause cancels the active home's button");
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    // Axis stops; pp armed by the home dispatch syncs and finalizes.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion();

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "Go after Pause must not resume the canceled home"
    );
}

#[test]
fn test_homf_while_paused_drops_dmov_and_stays_latched() {
    // C home section under stop_or_pause (motorRecord.cc:2016-2021): a
    // home button latched while SPMG is Stop/Pause only drops DMOV —
    // no MIP change, no dispatch, button stays latched.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert!(rec.stat.dmov != 0);

    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.dmov == 0, "C 2018: dmov = FALSE");
    assert!(!rec.stat.mip.contains(MipFlags::HOMF), "no MIP change");
    assert!(rec.ctrl.homf != 0, "button stays latched for the Go pass");
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "no dispatch while paused"
    );
}

#[test]
fn test_paused_homf_dispatches_at_go() {
    // C: the Go pass falls through the top block into the home section
    // (2013-2076), which fires the still-latched button.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Homf);

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { forward: true, .. })),
        "Go dispatches the home latched while paused"
    );
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_paused_homf_wins_over_latched_jog_at_go() {
    // C do_work order: the home section (2010) precedes the jog
    // dispatch and overwrites MIP wholesale (2023) — with both a home
    // and a jog button latched, the Go pass homes.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Homf);
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { forward: true, .. })),
        "home wins the Go pass"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "latched jog does not dispatch on the same pass"
    );
}

#[test]
fn test_homf_homr_puts_rejected_while_home_in_flight() {
    // C special() (motorRecord.cc:2610-2614): a HOMF/HOMR put while
    // mip & MIP_HOME returns ERROR — button not written, no processing.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.stat.msta = MstaFlags::DONE;
    assert!(rec.put_field("HOMF", EpicsValue::Short(1)).is_ok());
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF));

    assert!(rec.put_field("HOMF", EpicsValue::Short(1)).is_err());
    assert!(rec.put_field("HOMR", EpicsValue::Short(1)).is_err());
    // HOMF reads 1 from its own dispatch latch (C 893-906); the vetoed
    // opposite-direction put must not latch.
    assert!(rec.ctrl.homf != 0, "button reads 1 during its own home");
    assert!(rec.ctrl.homr == 0, "vetoed put must not latch the button");
    // A vetoed 0-write must not un-latch it either.
    assert!(rec.put_field("HOMF", EpicsValue::Short(0)).is_err());
    assert!(rec.ctrl.homf != 0);
}

#[test]
fn test_homf_put_rejected_while_home_queued_behind_stop() {
    // A queued home reads back as MIP_HOMF|MIP_STOP (C 2023-2033),
    // which still intersects MIP_HOME — the 2610-2614 veto applies.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF | MipFlags::STOP));

    assert!(rec.put_field("HOMF", EpicsValue::Short(1)).is_err());
    assert!(rec.put_field("HOMR", EpicsValue::Short(1)).is_err());
}

#[test]
fn test_home_accel_derives_from_hvel_not_velo() {
    // C home dispatch (motorRecord.cc:2046-2048) computes the home
    // acceleration from HVEL, not VELO:
    // (hvel - vbase) > 0 ? (hvel - vbase) / accl : hvel / accl.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("HVEL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();

    rec.ctrl.homf = 1;
    let effects = rec.plan_motion(CommandSource::Homf);
    let accel = effects
        .commands
        .iter()
        .find_map(|c| match c {
            MotorCommand::Home { acceleration, .. } => Some(*acceleration),
            _ => None,
        })
        .expect("home command dispatched");
    assert_eq!(accel, (2.0 - 0.5) / 0.5, "HVEL-based, not VELO-based");
}

/// HVEL at or under VBAS gives C's `acc <= 0`, which skips SET_ACCEL
/// (motorRecord.cc:2054): the home carries it unchanged, not a fallback rate.
#[test]
fn test_home_at_zero_hvel_carries_no_acceleration() {
    for vbas in [0.0, 0.5] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.stat.msta = MstaFlags::DONE;
        rec.put_field("VBAS", EpicsValue::Double(vbas)).unwrap();
        rec.put_field("HVEL", EpicsValue::Double(0.0)).unwrap();
        rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();

        rec.ctrl.homf = 1;
        let effects = rec.plan_motion(CommandSource::Homf);
        let accel = effects
            .commands
            .iter()
            .find_map(|c| match c {
                MotorCommand::Home { acceleration, .. } => Some(*acceleration),
                _ => None,
            })
            .expect("home command dispatched");
        assert_eq!(accel, 0.0, "VBAS {vbas}");
    }
}

#[test]
fn test_queued_home_refire_accel_derives_from_hvel() {
    // The stop-completion re-fire (C 859-862) uses the same HVEL-based
    // acceleration as the direct dispatch.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("HVEL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.internal.queued_motion.is_some());

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    let accel = effects
        .commands
        .iter()
        .find_map(|c| match c {
            MotorCommand::Home { acceleration, .. } => Some(*acceleration),
            _ => None,
        })
        .expect("queued home re-fired at stop completion");
    assert_eq!(accel, (2.0 - 0.5) / 0.5, "HVEL-based, not VELO-based");
}

#[test]
fn test_tweak_forward() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.ctrl.twv = 5.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert_eq!(rec.pos.val, 15.0); // 10 + 5
    assert!(rec.ctrl.twf == 0); // pulse cleared
    assert!(!effects.commands.is_empty());
}

#[test]
fn test_tweak_folds_val_with_the_user_direction_hard_limit_active() {
    // C motorRecord.cc:2167-2181: the tweak fold is unconditional — `val += twv
    // * dir` with no hls/lls test — so a TWF struck against the active high
    // limit still lands in VAL (and DVAL), exactly like the direct VAL write it
    // is shorthand for. The port gated the fold on the hard limit and consumed
    // the button silently, leaving VAL at its old value.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.ctrl.twv = 5.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.limits.hls = 1; // + direction switch active; soft target still legal

    rec.ctrl.twf = 1;
    let _ = rec.plan_motion(CommandSource::Twf);

    assert_eq!(
        rec.pos.val, 15.0,
        "C folds VAL regardless of the limit switch"
    );
    assert_eq!(rec.pos.dval, 15.0, "the fold cascades VAL -> DVAL");
    assert!(rec.ctrl.twf == 0, "the button releases either way");

    // Reverse tweak away from the struck high limit is unaffected.
    rec.ctrl.twr = 1;
    let _ = rec.plan_motion(CommandSource::Twr);
    assert_eq!(rec.pos.val, 10.0);
}

#[test]
fn test_tweak_in_set_mode_redefines_coordinates_without_moving() {
    // C: a tweak that changes VAL in SET mode redefines coordinates (the
    // VAL-change path), it does not move the motor.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.set = 1; // SET mode
    rec.ctrl.twv = 5.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.off = 0.0;

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);

    assert_eq!(rec.pos.val, 15.0);
    // SET + FOFF=Variable: DVAL unchanged, OFF re-derived (15 - 1*10 = 5).
    assert_eq!(rec.pos.dval, 10.0);
    assert_eq!(rec.pos.off, 5.0);
    // C 2206-2227: the Variable-offset redefinition sends NOTHING — no
    // move and no LOAD_POS — and completes on the spot.
    assert!(
        effects.commands.is_empty(),
        "SET+FOFF=Variable tweak redefines without any controller command"
    );
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_tweak_blocked_when_loadpos_blocked_in_set_mode() {
    // The #231 LOAD_POS block applies only to the FOFF=Frozen leg,
    // whose redefinition needs the controller write (C load_pos sends
    // LOAD_POS unconditionally, 3812).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.set = 1;
    rec.conv.foff = FreezeOffset::FROZEN;
    rec.conv.loadpos_blocked = true;
    rec.ctrl.twv = 5.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.off = 0.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    // LOAD_POS blocked: tweak refused, VAL/DVAL/OFF unchanged.
    assert_eq!(rec.pos.val, 10.0);
    assert_eq!(rec.pos.dval, 10.0);
    assert_eq!(rec.pos.off, 0.0);
    assert!(effects.commands.is_empty());
}

#[test]
fn test_tweak_offset_only_escapes_loadpos_block_in_set_mode() {
    // C 2206-2227: the SET+FOFF=Variable tweak fold is an offset-only
    // redefinition — no controller command — so the #231 LOAD_POS
    // block must not refuse it.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.set = 1;
    rec.conv.loadpos_blocked = true;
    rec.ctrl.twv = 5.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.off = 0.0;

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert_eq!(rec.pos.val, 15.0, "fold lands in VAL");
    assert_eq!(rec.pos.dval, 10.0, "DVAL untouched (offset-only)");
    assert_eq!(rec.pos.off, 5.0, "OFF absorbs the redefinition");
    assert!(
        effects.commands.is_empty(),
        "no controller command from the offset-only redefinition"
    );
}

#[test]
fn test_field_list_coverage() {
    let rec = MotorRecord::new();
    let ungettable: Vec<&str> = rec
        .field_list()
        .iter()
        .filter(|fd| !fd.unreadable() && rec.get_field(fd.name).is_none())
        .map(|fd| fd.name)
        .collect();
    assert_eq!(ungettable, UNIMPLEMENTED);
}

/// The fields `motorRecord.dbd` declares that this port does not implement.
///
/// They were invisible while the declaration was a hand-written table: the hand
/// table simply omitted them, so "declared" and "implemented" were the same set
/// by construction and the gap could not be seen. The declaration is the `.dbd`
/// now, so the gap is a list — and it is a RATCHET: a new unimplemented field
/// has to be added here, and implementing one has to remove it.
///
/// What remains is the set `motorRecord.cc` never assigns at all:
/// `HSV`/`LSV` (declared but read by nothing in `motorRecord.cc` — `alarm_sub`
/// raises both limit alarms at `HLSV`, `:3379-3388`).
///
/// Being on this list is not the same as being unreachable. A client asking
/// this port for one of them gets an answer: `RecordInstance::resolve_field`
/// falls through to `declared_default`, which serves the `.dbd`
/// `initial(...)`, and a put lands in `declared_overrides` and reads back. For
/// a field the record genuinely never writes that IS C's value. That is also
/// why the list has to stay honest — `LSPG` and `PP` sat here while the record
/// was writing them all along, and the fallback answered `3` and `0` forever
/// with nothing to show anything was wrong.
/// `CARD` left this list when the OUT-link derivation landed
/// (`motorRecord.cc:653-670`); `card_is_derived_from_the_out_link.rs` is what
/// it turned into.
const UNIMPLEMENTED: &[&str] = &["HSV", "LSV"];

#[test]
fn test_dly_delays_finalization() {
    let mut rec = MotorRecord::new();
    rec.timing.dly = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.dmov = 0; // motion in progress
    rec.retry.rdbd = 0.0; // no retry

    let effects = rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::DELAY_REQ));
    assert!(effects.schedule_delay.is_some());
    assert!(rec.stat.dmov == 0); // still false during delay
}

#[test]
fn test_retry_on_position_error() {
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    // MRES smaller than RDBD so enforceMinRetryDeadband (run at the top
    // of check_completion, C parity with do_work) leaves RDBD untouched.
    rec.conv.mres = 0.001;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 3;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5; // error = 0.5 > rdbd

    let effects = rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    assert!(
        rec.stat.mip.contains(MipFlags::RETRY),
        "retry marked in MIP"
    );
    assert_eq!(rec.retry.rcnt, 1);
    assert!(!effects.commands.is_empty());
}

#[test]
fn test_miss_when_retries_exhausted() {
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    // MRES smaller than RDBD so enforceMinRetryDeadband is a no-op here.
    rec.conv.mres = 0.001;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 3;
    rec.retry.rcnt = 3; // exhausted
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5;

    let _effects = rec.check_completion();
    assert!(rec.retry.miss != 0);
    // Should finalize (or delay)
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn test_ls_stop_syncs_drive_values_to_readback() {
    // C motorRecord.cc:1368-1380 → postProcess (827-849): a positional
    // move halted by a hardware limit switch in the travel direction
    // forces pp=TRUE and re-arms GET_INFO, and the next callback adopts
    // the limit readback into VAL/DVAL/RVAL (DIFF/RDIF zeroed). Without
    // this sync the record advertises the unreached target forever.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.internal.lval = 10.0;
    rec.conv.mres = 1.0;
    rec.retry.rtry = 3; // retry would fire on a 1.0 error...
    // Commanded the +direction into the high limit; the switch is struck.
    rec.stat.cdir = 1;
    (rec.limits.hls, rec.limits.rhls) = (1, 1);
    // Target 10, but the axis stopped at the limit (9.0) one EGU short.
    rec.pos.dval = 10.0;
    rec.pos.val = 10.0;
    rec.pos.rval = 10;
    rec.pos.drbv = 9.0;
    rec.pos.rbv = 9.0;

    let mmap = |rec: &MotorRecord| match rec.get_field("MMAP") {
        Some(EpicsValue::ULong(v)) => v as u64,
        other => panic!("MMAP: {other:?}"),
    };
    let effects = rec.check_completion();
    assert_eq!(
        effects.commands,
        [MotorCommand::Poll],
        "C 1374: GET_INFO only"
    );
    assert!(rec.stat.mip.is_empty(), "C 1377: MIP_DONE, no retry");
    assert_ne!(mmap(&rec) & (1 << 26), 0, "C 1378: MIP posted");
    assert!(rec.stat.dmov == 0, "C 1371: DMOV stays FALSE");
    assert_eq!(mmap(&rec) & (1 << 4), 0, "C 1372: DMOV not posted");
    assert_eq!(rec.pos.val, 10.0, "the sync waits for the GET_INFO reply");

    // The GET_INFO reply: pp runs postProcess.
    let effects = rec.check_completion();
    assert!(effects.commands.is_empty(), "{:?}", effects.commands);
    assert!(rec.stat.dmov != 0, "LS-stop finalizes");
    assert_eq!(
        rec.pos.val, 9.0,
        "VAL adopts the limit readback (C postProcess)"
    );
    assert_eq!(rec.pos.dval, 9.0, "DVAL adopts the dial limit readback");
    assert_eq!(rec.pos.rval, 9, "RVAL = NINT(DVAL/MRES) at the limit");
    assert_eq!(rec.pos.diff, 0.0, "DIFF zeroed at the limit");
    assert_eq!(rec.pos.rdif, 0, "RDIF zeroed at the limit");
}

fn fires_rlnk(rec: &mut MotorRecord) -> bool {
    use epics_base_rs::server::record::ProcessAction;
    let outcome = rec.process().unwrap();
    outcome.actions.iter().any(|a| {
        matches!(
            a,
            ProcessAction::WriteDbLink {
                link_field: "RLNK",
                ..
            }
        )
    })
}

#[test]
fn test_dly_passes_through_process_exit_skip_the_rlnk_put() {
    // C goto process_exit (1425, 1454) jumps past dbPutLink(rlnk) at 1495.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.links.rlnk = "sink.PROC".into();
    rec.stat.msta = MstaFlags::DONE;
    rec.timing.dly = 0.5;
    rec.limits.dhlm = 100.0;
    rec.limits.hlm = 100.0;
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.set_event(MotorEvent::UserWrite(CommandSource::Val));
    assert!(fires_rlnk(&mut rec), "the move-start pass");
    assert!(rec.stat.dmov == 0);

    rec.set_event(MotorEvent::DeviceUpdate(status_at(10.0, false)));
    assert!(!fires_rlnk(&mut rec), "1454: the DLY-arming pass");
    assert!(rec.stat.mip.contains(MipFlags::DELAY_REQ));

    rec.set_event(MotorEvent::DelayExpired);
    assert!(!fires_rlnk(&mut rec), "1425: the delay-ACK pass");

    rec.set_event(MotorEvent::DeviceUpdate(status_at(10.0, false)));
    assert!(fires_rlnk(&mut rec), "1427: the GET_INFO reply");
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_ls_error_update_skips_the_rlnk_put() {
    // C 1367-1380 ends in goto process_exit, past the RLNK put at 1495.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.links.rlnk = "sink.PROC".into();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.stat.cdir = 1;
    rec.pos.dval = 10.0;
    rec.pos.val = 10.0;
    let at_limit = asyn_rs::interfaces::motor::MotorStatus {
        high_limit: true,
        ..status_at(9.0, false)
    };
    rec.set_event(MotorEvent::DeviceUpdate(at_limit.clone()));
    assert!(!fires_rlnk(&mut rec), "1379: the LS-error pass");
    assert!(rec.stat.mip.is_empty());

    rec.set_event(MotorEvent::DeviceUpdate(at_limit));
    assert!(fires_rlnk(&mut rec), "the GET_INFO reply reaches 1495");
}

#[test]
fn test_ls_stop_replays_a_target_written_before_the_get_info_reply() {
    // C 1384-1399: the LS-error pp pass replays `val != lval` through
    // do_work instead of letting postProcess sync it away.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.conv.mres = 1.0;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.cdir = 1;
    (rec.limits.hls, rec.limits.rhls) = (1, 1);
    rec.internal.lval = 10.0;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.0;
    rec.pos.rbv = 9.0;
    assert!(sends_get_info(&rec.check_completion()));

    rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_pause_onto_limit_switch_syncs_drive_values_to_readback() {
    // R64. C motorRecord.cc:1367-1380 fires on ANY motor-stopped callback
    // with `mip != MIP_DONE` and a struck raw limit in the raw commanded
    // direction — the test precedes the `pp` test (1382) and the retry gate
    // (1405), and `goto process_exit` means maybeRetry is never reached on
    // that pass. So a Pause is NOT exempt: it forces pp=TRUE + GET_INFO and
    // mip=MIP_DONE, and the next callback's postProcess (827-849) adopts the
    // limit readback into VAL/DVAL/RVAL. Driven end-to-end through the put
    // and poll API so the reachability of the path is what is asserted, not
    // a hand-set MIP.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = 3;

    // Idle at 0, no limit struck.
    let idle = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(0.0)
    };
    rec.process_motor_info(&idle);

    // Commanded +10; the axis runs toward the high limit.
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    assert!(rec.stat.cdir != 0, "the move commands the + direction");

    let in_flight = asyn_rs::interfaces::motor::MotorStatus {
        done: false,
        moving: true,
        direction: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(5.0)
    };
    rec.process_motor_info(&in_flight);

    // SPMG=Pause while it is running: mip = MIP_STOP with pp unset, so the
    // stop completion skips postProcess and falls into the inline maybeRetry.
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    // It coasts onto the high limit and rests at 9.0, one EGU short.
    let on_limit = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        moving: false,
        direction: true,
        high_limit: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(9.0)
    };
    rec.process_motor_info(&on_limit);
    assert!(rec.limits.hls != 0, "the poll carries the struck limit");
    assert!(rec.stat.movn == 0, "the axis has stopped");

    let effects = rec.check_completion();
    assert!(sends_get_info(&effects), "C 1374: GET_INFO");
    assert!(rec.stat.dmov == 0, "C 1371: DMOV stays FALSE");
    assert!(
        rec.stat.mip.is_empty(),
        "C 1377: the pause is not resumable"
    );

    // The GET_INFO reply: the armed pp runs postProcess.
    rec.process_motor_info(&on_limit);
    rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert_eq!(
        rec.pos.val, 9.0,
        "VAL adopts the limit readback: C treats a stop that ends on a \
         limit in the commanded direction as terminal, whatever pp was"
    );
    assert_eq!(rec.pos.dval, 9.0, "DVAL adopts the dial limit readback");
    assert_eq!(rec.pos.rval, 9, "RVAL = NINT(DVAL/MRES) at the limit");
    assert_eq!(rec.pos.diff, 0.0, "DIFF zeroed at the limit");
    assert_eq!(rec.pos.rdif, 0, "RDIF zeroed at the limit");
    assert!(
        !rec.stat.mip.contains(MipFlags::RETRY),
        "the limit suppresses the retry"
    );
}

#[test]
fn test_val_write_during_stop_deceleration_is_synced_away() {
    // C: the move block's 2455 gate refuses under MIP_STOP, and the
    // commanded stop's completion excludes MIP_STOP from the replay
    // (1384-1386), so postProcess syncs VAL to the readback (827-849).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;

    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);

    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.pos.rrbv = 2500;
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));

    rec.pos.dval = 80.0;
    rec.pos.val = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [], "no move while stopping");
    assert!(rec.stat.mip.contains(MipFlags::STOP));

    rec.pos.rbv = 30.0;
    rec.pos.drbv = 30.0;
    rec.pos.rrbv = 3000;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. }))
    );
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 30.0);
}

#[test]
fn test_val_write_during_ntm_stop_is_the_replanned_target() {
    // After an NTM stop (pp = FALSE, C 1341) the newest write parked by
    // the 2455 gate is the target dispatched at the stop completion.
    let mut rec = ntm_stopping(10, 0.0);

    rec.pos.dval = 30.0;
    rec.pos.val = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [], "no move while stopping");
    assert!(rec.stat.mip.contains(MipFlags::MOVE) && rec.internal.pp == 0);

    let effects = stop_done_at_26(&mut rec);
    assert!(
        effects.commands.iter().any(
            |c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == 3000.0)
        ),
        "{:?}",
        effects.commands
    );
}

fn moving_to_50(rtry: i16) -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = rtry;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let e = rec.plan_motion(CommandSource::Val);
    assert!(moves_to(&e, 5000.0));
    rec.process_motor_info(&status_at(2500.0, true));
    let _ = rec.check_completion();
    rec
}

fn status_at(position: f64, moving: bool) -> asyn_rs::interfaces::motor::MotorStatus {
    asyn_rs::interfaces::motor::MotorStatus {
        done: !moving,
        moving,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(position)
            .with_encoder_position(position)
    }
}

fn moves_to(effects: &ProcessEffects, raw: f64) -> bool {
    effects
        .commands
        .iter()
        .any(|c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == raw))
}

#[test]
fn test_pause_parked_write_dispatches_at_go() {
    // C: a VAL written while a Pause decelerates reaches DVAL with the
    // lasts untouched (do_work returns at 2237); maybeRetry leaves the
    // lasts alone, so Go's move block enters on dval != ldvl.
    for rtry in [0, 3] {
        let mut rec = moving_to_50(rtry);
        rec.ctrl.spmg = SpmgMode::PAUSE;
        let _ = rec.plan_motion(CommandSource::Spmg);
        rec.pos.val = 30.0;
        rec.pos.dval = 30.0;
        let e = rec.plan_motion(CommandSource::Val);
        assert!(!moves_to(&e, 3000.0), "rtry {rtry}: no move while paused");
        rec.process_motor_info(&status_at(2600.0, false));
        let e = rec.check_completion();
        assert!(!moves_to(&e, 3000.0), "rtry {rtry}: {:?}", e.commands);
        rec.ctrl.spmg = SpmgMode::GO;
        let e = rec.plan_motion(CommandSource::Spmg);
        assert!(moves_to(&e, 3000.0), "rtry {rtry}: Go {:?}", e.commands);
    }
}

#[test]
fn test_pause_completion_waits_out_dly_before_maybe_retry() {
    // C 1441-1449: the fresh DMOV edge requests DLY; maybeRetry runs on
    // the delayed pass.
    let mut rec = moving_to_50(3);
    rec.timing.dly = 0.5;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    let _ = rec.plan_motion(CommandSource::Spmg);
    rec.process_motor_info(&status_at(2600.0, false));
    let e = rec.check_completion();
    assert!(e.schedule_delay.is_some(), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 0, "maybeRetry waits for the delay");
    rec.stat.mip.remove(MipFlags::DELAY_REQ);
    rec.stat.mip.insert(MipFlags::DELAY_ACK);
    let e = rec.check_completion();
    assert_eq!(e.commands, [], "paused: the retry waits for Go");
    assert_eq!(rec.retry.rcnt, 1);
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
}

#[test]
fn test_val_parked_during_backlash_final_leg_replays_at_once() {
    // C postProcess arms pp with the final leg (975), so a VAL parked
    // during it is replayed at its completion (1384-1398): a fresh move in
    // the same pass, RCNT 0, no DLY.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.bdst = -1.0;
    rec.retry.rtry = 3;
    rec.timing.dly = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);
    rec.process_motor_info(&status_at(2500.0, true));
    let _ = rec.check_completion();
    rec.process_motor_info(&status_at(5100.0, false));
    let _ = rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::MOVE_BL));
    rec.process_motor_info(&status_at(5050.0, true));
    let _ = rec.check_completion();
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let e = rec.plan_motion(CommandSource::Val);
    assert!(!moves_to(&e, 3000.0), "parked during the leg");
    rec.process_motor_info(&status_at(5000.0, false));
    let e = rec.check_completion();
    assert!(e.schedule_delay.is_none(), "no DLY");
    // A fresh move to 30: its own first leg to DVAL - BDST.
    assert!(moves_to(&e, 3100.0), "{:?}", e.commands);
    assert_eq!(rec.retry.rcnt, 0);
    assert!(
        !rec.stat.mip.contains(MipFlags::RETRY),
        "{:?}",
        rec.stat.mip
    );
}

#[test]
fn test_home_write_at_the_readback_moves_after_home() {
    // C's too_small (2309-2347) takes it as reached, though the axis only
    // passes by, and goes to no such number after the home.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.process_motor_info(&status_at(2500.0, false));
    let _ = rec.check_completion();
    rec.pos.val = 25.0;
    rec.pos.dval = 25.0;
    let _ = rec.put_field("HOMF", EpicsValue::Short(1));
    let _ = rec.plan_motion(CommandSource::Homf);
    rec.process_motor_info(&status_at(2000.0, true));
    let _ = rec.check_completion();
    rec.pos.val = 20.0;
    rec.pos.dval = 20.0;
    let e = rec.plan_motion(CommandSource::Val);
    assert_eq!(e.commands, []);
    rec.process_motor_info(&status_at(0.0, false));
    let e = rec.check_completion();
    assert!(moves_to(&e, 2000.0), "{:?}", e.commands);
    assert_eq!(rec.pos.val, 20.0);
}

#[test]
fn test_val_put_during_a_home_is_refused_by_lvio() {
    // C 2398-2453: the move block's LVIO refusal restores VAL/DVAL from
    // the lasts on every put, homing or not.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.process_motor_info(&status_at(2500.0, false));
    let _ = rec.check_completion();
    rec.pos.val = 25.0;
    rec.pos.dval = 25.0;
    let _ = rec.put_field("HOMF", EpicsValue::Short(1));
    let _ = rec.plan_motion(CommandSource::Homf);
    rec.process_motor_info(&status_at(2000.0, true));
    let _ = rec.check_completion();
    rec.pos.val = 500.0;
    rec.pos.dval = 500.0;
    let e = rec.plan_motion(CommandSource::Val);
    assert_eq!(e.commands, []);
    assert!(rec.limits.lvio != 0);
    assert_eq!(rec.pos.val, rec.internal.lval);
}

#[test]
fn test_ntm_direction_put_stops_at_the_next_moving_callback() {
    // C takes the NTM stop in process()'s movn block (1327-1342), on the
    // callback after the put; the put itself only parks the target (2455).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.timing.ntm = 1;
    rec.timing.ntmf = 2;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);
    let moving_at = |position: f64| asyn_rs::interfaces::motor::MotorStatus {
        done: false,
        moving: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(position)
            .with_encoder_position(position)
    };
    rec.process_motor_info(&moving_at(2500.0));
    assert_eq!(rec.check_completion().commands, []);

    rec.pos.dval = -10.0;
    rec.pos.val = -10.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [], "the put only parks");
    assert!(!rec.stat.mip.contains(MipFlags::STOP));

    rec.process_motor_info(&moving_at(2510.0));
    let effects = rec.check_completion();
    assert!(
        matches!(effects.commands[..], [MotorCommand::Stop { .. }]),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.mip.contains(MipFlags::MOVE | MipFlags::STOP));
    assert!(rec.internal.pp == 0);
}

/// A move to 50 under way at 25, VAL rewritten to -10 and the NTM stop
/// done at 26. C 1341 leaves pp FALSE and MIP_MOVE set, so the stop
/// completion waits out DLY and runs maybeRetry (1405-1440) against the
/// new target, as any other move completion does.
fn ntm_stopped(rtry: i16, dly: f64) -> (MotorRecord, ProcessEffects) {
    let mut rec = ntm_stopping(rtry, dly);
    let effects = stop_done_at_26(&mut rec);
    (rec, effects)
}

fn ntm_stopping(rtry: i16, dly: f64) -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.timing.ntm = 1;
    rec.timing.ntmf = 2;
    rec.timing.dly = dly;
    rec.retry.rtry = rtry;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);

    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.pos.dval = -10.0;
    rec.pos.val = -10.0;
    let mut sent = rec.plan_motion(CommandSource::Val).commands;
    rec.pos.diff = rec.pos.dval - rec.pos.drbv;
    rec.pos.rdif = (rec.pos.diff / rec.conv.mres).round() as i32;
    sent.extend(rec.check_completion().commands);
    assert!(
        sent.iter().any(|c| matches!(c, MotorCommand::Stop { .. })),
        "{sent:?}"
    );
    rec
}

fn stop_done_at_26(rec: &mut MotorRecord) -> ProcessEffects {
    rec.pos.rbv = 26.0;
    rec.pos.drbv = 26.0;
    rec.pos.rrbv = 2600;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion()
}

fn dispatches_minus_10(effects: &ProcessEffects) -> bool {
    effects
        .commands
        .iter()
        .any(|c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == -1000.0))
}

#[test]
fn test_ntm_stop_completion_dispatches_as_a_retry() {
    let (rec, effects) = ntm_stopped(10, 0.0);
    assert!(dispatches_minus_10(&effects), "{:?}", effects.commands);
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 1);
}

#[test]
fn test_ntm_stop_completion_without_retry_dispatches_a_move() {
    let (rec, effects) = ntm_stopped(0, 0.0);
    assert!(dispatches_minus_10(&effects), "{:?}", effects.commands);
    assert!(
        !rec.stat.mip.contains(MipFlags::RETRY),
        "{:?}",
        rec.stat.mip
    );
    assert_eq!(rec.retry.rcnt, 0);
}

#[test]
fn test_stop_during_ntm_stop_ends_with_no_move() {
    // C 1874-1888 leaves MIP_MOVE and pp FALSE, so C's completion drives
    // back toward DVAL after the user's STOP — a C defect rs does not
    // copy: the STOP takes over as a commanded stop.
    let mut rec = ntm_stopping(10, 0.0);
    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(effects.commands[..], [MotorCommand::Stop { .. }]));
    let effects = stop_done_at_26(&mut rec);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 26.0, "synced to the stop position");
}

#[test]
fn test_stop_during_retry_with_a_parked_val_ends_with_no_move() {
    // C 1877-1883 drops only MIP; the next callback marks the still
    // moving axis EXTERNAL with pp (1316-1321) and the VAL parked during
    // the retry replays (1384-1398) — the same C defect, not copied.
    let mut rec = moving_to_50(3);
    rec.process_motor_info(&status_at(4900.0, false));
    let e = rec.check_completion();
    assert!(moves_to(&e, 5000.0), "retry {:?}", e.commands);
    assert!(rec.stat.mip.contains(MipFlags::RETRY));
    rec.process_motor_info(&status_at(4950.0, true));
    let _ = rec.check_completion();
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    assert_eq!(rec.plan_motion(CommandSource::Val).commands, []);
    rec.ctrl.stop = 1;
    let e = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(e.commands[..], [MotorCommand::Stop { .. }]));
    let mut sent = Vec::new();
    rec.process_motor_info(&status_at(4960.0, true));
    sent.extend(rec.check_completion().commands);
    rec.process_motor_info(&status_at(4970.0, false));
    sent.extend(rec.check_completion().commands);
    assert!(
        !sent
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{sent:?}"
    );
}

#[test]
fn test_stop_during_a_pause_deceleration_ends_with_no_move_at_go() {
    // C 1874-1888 leaves the Pause's MIP_STOP and pp FALSE, so C's
    // completion arms a retry (or keeps DVAL) and Go drives back toward
    // the target after the user's STOP — the same C defect, not copied.
    // Covers the STOP while moving and while the Pause waits out DLY.
    for (rtry, dly) in [(0, 0.0), (3, 0.0), (3, 0.5)] {
        let mut rec = moving_to_50(rtry);
        rec.timing.dly = dly;
        rec.ctrl.spmg = SpmgMode::PAUSE;
        let _ = rec.plan_motion(CommandSource::Spmg);
        let mut sent = Vec::new();
        if dly > 0.0 {
            rec.process_motor_info(&status_at(2600.0, false));
            let e = rec.check_completion();
            assert!(e.schedule_delay.is_some(), "{:?}", rec.stat.mip);
        }
        rec.ctrl.stop = 1;
        let e = rec.plan_motion(CommandSource::Stop);
        assert!(matches!(e.commands[..], [MotorCommand::Stop { .. }]));
        if dly > 0.0 {
            rec.stat.mip.remove(MipFlags::DELAY_REQ);
            rec.stat.mip.insert(MipFlags::DELAY_ACK);
        } else {
            rec.process_motor_info(&status_at(2600.0, false));
        }
        sent.extend(rec.check_completion().commands);
        rec.ctrl.spmg = SpmgMode::GO;
        sent.extend(rec.plan_motion(CommandSource::Spmg).commands);
        assert!(
            !sent
                .iter()
                .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
            "rtry {rtry} dly {dly}: {sent:?}"
        );
        assert_eq!(rec.pos.val, 26.0, "rtry {rtry} dly {dly}: synced");
    }
}

#[test]
fn test_ntm_stop_completion_waits_out_dly_before_the_retry() {
    let (mut rec, effects) = ntm_stopped(10, 0.5);
    assert_eq!(effects.commands, [], "DLY first");
    assert!(effects.schedule_delay.is_some());
    rec.stat.mip.remove(MipFlags::DELAY_REQ);
    rec.stat.mip.insert(MipFlags::DELAY_ACK);
    let effects = rec.check_completion();
    assert!(dispatches_minus_10(&effects), "{:?}", effects.commands);
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 1);
}

/// A move to 50 under way at 25 with VAL rewritten to 80: C's 2455 gate
/// parks it, and the completion dispatches it — through maybeRetry and
/// the same pass's do_work (1431, 1489), or through the pp replay after
/// a backlash first leg (1384-1398).
fn parked_during_move(rtry: i16, bdst: f64) -> (MotorRecord, ProcessEffects) {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = rtry;
    rec.retry.bdst = bdst;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(0.5)).unwrap();
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);

    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.pos.dval = 80.0;
    rec.pos.val = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [], "no move while one is in flight");
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    let at = 50.0 - bdst;
    rec.pos.rbv = at;
    rec.pos.drbv = at;
    rec.pos.rrbv = (at * 100.0) as i32;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    (rec, effects)
}

fn dispatches_80(effects: &ProcessEffects) -> bool {
    effects
        .commands
        .iter()
        .any(|c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == 8000.0))
}

#[test]
fn test_val_parked_during_move_dispatches_at_completion_without_retry() {
    let (rec, effects) = parked_during_move(0, 0.0);
    assert!(dispatches_80(&effects), "{:?}", effects.commands);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    assert_eq!(rec.internal.ldvl, 80.0);
}

#[test]
fn test_val_parked_during_move_dispatches_at_completion_as_a_retry() {
    let (rec, effects) = parked_during_move(10, 0.0);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.mip.contains(MipFlags::RETRY));
    assert_eq!(rec.retry.rcnt, 1);
}

/// A VAL put riding the callback pass that arms a retry: C maybeRetry
/// (1077-1082) only arms MIP_RETRY, and the same pass's do_work (1489)
/// collects the put, so its move block retries straight to the new DVAL.
#[test]
fn test_val_put_riding_a_retry_pass_retries_to_the_new_target() {
    let mut rec = moving_to_50(3);
    rec.init_record(1).unwrap();
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(4900.0, false)));
    let e = rec.do_process();
    assert!(moves_to(&e, 8000.0), "{:?}", e.commands);
    assert!(!moves_to(&e, 5000.0), "{:?}", e.commands);
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 1);
}

#[test]
fn test_sync_put_riding_a_retry_pass_still_retries() {
    // C's move block (2455) dispatches the armed retry before the SYNC arm
    // (2540), which needs MIP_DONE and leaves SYNC latched.
    let mut rec = moving_to_50(3);
    rec.init_record(1).unwrap();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(4900.0, false)));
    let e = rec.do_process();
    assert!(moves_to(&e, 5000.0), "{:?}", e.commands);
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 1);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
}

/// SYNC latched during a move, then a VAL put riding its completion pass:
/// C's move block (2241) takes the put ahead of the SYNC arm (2540-2544),
/// so the axis moves to the new target and the latch waits for that move.
#[test]
fn test_val_put_riding_a_completion_pass_moves_before_latched_sync() {
    let mut rec = moving_to_50(0);
    rec.init_record(1).unwrap();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(5000.0, false)));
    let e = rec.do_process();
    assert!(moves_to(&e, 8000.0), "{:?}", e.commands);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));

    rec.set_event(MotorEvent::DeviceUpdate(status_at(7990.0, false)));
    rec.do_process();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.pos.val, 79.9, "the move's completion applied the sync");
}

/// The SYNC arm (2540) needs mip == MIP_DONE; a SYNC put whose pass cannot
/// apply it falls to the chain's next arm (2546-2560) and sends GET_INFO,
/// the latch kept. The mip is synthetic: the arm order is under test.
#[test]
fn test_sync_put_that_cannot_apply_requests_get_info() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    let _state = live_axis(&mut rec);
    rec.stat.mip = MipFlags::LOAD_P;
    assert_eq!((rec.stat.dmov, rec.stat.stup), (1, 0));
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    let e = rec.do_process();
    assert_eq!(e.commands, [MotorCommand::Poll]);
    assert_eq!(rec.stat.stup, 2);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
}

#[test]
fn test_val_parked_during_backlash_leg_replays_at_its_end() {
    let (rec, effects) = parked_during_move(0, 1.0);
    // A fresh plan toward 80 (pretarget 79), not the final leg to 80.
    assert!(
        effects.commands.iter().any(
            |c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == 7900.0)
        ),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
}

#[test]
fn test_latent_stop_wins_over_same_pass_val_write() {
    // C do_work evaluates pmr->stop at the top of every put-processing
    // pass (motorRecord.cc 1854): a bare .STOP write (no process)
    // followed by a VAL write that does process must execute the stop,
    // not the move, even though last_write was overtaken by VAL.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.stat.msta = MstaFlags::DONE;

    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    let _ = rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // Bare .STOP write latches ctrl.stop without processing; the next
    // process pass is triggered by a VAL write.
    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.pos.rrbv = 2500;
    rec.pos.rmp = 2500;
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.ctrl.stop = 1;
    rec.pos.dval = 80.0;
    rec.pos.val = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    assert!(!effects.commands.iter().any(|c| matches!(
        c,
        MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
    )));
    assert!(rec.stat.mip.contains(MipFlags::STOP));
    assert!(rec.ctrl.stop == 0); // consumed by the stop, not left latent

    // The overtaken target is discarded by the stop-completion sync,
    // exactly as C's (val != lval) && !(mip & MIP_STOP) gate does.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 25.0);
}

#[test]
fn test_ueip_eres_readback() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.ueip = 1;
    rec.conv.eres = 0.002;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&status);
    // REP = encoder counts = 5000
    // RRBV = REP = 5000 (UEIP=true)
    // DRBV = 5000 * 0.002 = 10.0
    assert_eq!(rec.pos.rep, 5000);
    assert_eq!(rec.pos.rrbv, 5000);
    assert_eq!(rec.pos.drbv, 10.0);
}

#[test]
fn test_ueip_eres_nan_fallback_to_mres() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.ueip = 1;
    rec.conv.eres = f64::NAN;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(10000.0)
    };
    rec.process_motor_info(&status);
    // Should fall back to MRES for both REP and DRBV
    assert_eq!(rec.pos.rep, 10000);
    assert_eq!(rec.pos.drbv, 10.0);
}

#[test]
fn test_ueip_false_uses_motor_position() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.ueip = 0;
    rec.conv.eres = 0.002;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(10000.0)
    };
    rec.process_motor_info(&status);
    // UEIP=false: uses RMP path with MRES
    assert_eq!(rec.pos.rmp, 10000);
    assert_eq!(rec.pos.rrbv, 10000); // RMP, not REP
    assert_eq!(rec.pos.drbv, 10.0); // rrbv * mres
}

#[test]
fn test_rep_is_the_driver_encoder_count_even_under_ueip_no() {
    // C devMotorAsyn.c:459-464: REP is the driver's encoder count whether
    // or not the readback uses it — UEIP selects the RRBV source only.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.eres = 0.002;
    rec.conv.ueip = 0;
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(10000.0)
            .with_encoder_position(5000.0)
    };
    rec.process_motor_info(&status);
    assert_eq!(rec.pos.rep, 5000, "REP is the encoder count");
    assert_eq!(rec.pos.rrbv, 10000, "readback still follows the motor");
    assert_eq!(rec.pos.drbv, 10.0);
}

#[test]
fn test_stup_triggers_status_refresh() {
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.stat.stup = 1;
    let effects = rec.do_process();
    assert!(sends_get_info(&effects));
    // C do_work top (1817-1830): ON transitions to BUSY until the data
    // callback acknowledges (process_exit 1498-1502).
    assert_eq!(rec.stat.stup, 2, "STUP holds BUSY until the callback");
    assert!(effects.commands == [MotorCommand::Poll]);
}

#[test]
fn test_stup_without_driver_returns_to_off() {
    // C do_work 1824-1828: a device that cannot service GET_INFO
    // (WRITE_MSG returns ERROR, e.g. Soft Channel) drops STUP back to
    // OFF instead of holding BUSY. With no driver the BUSY->OFF
    // callback can never arrive, and a stuck BUSY would refuse every
    // later STUP put.
    let mut rec = MotorRecord::new();
    rec.stat.stup = 1;
    let effects = rec.do_process();
    assert!(!sends_get_info(&effects), "no consumer for the refresh");
    assert_eq!(rec.stat.stup, 0, "STUP returns to OFF, not stuck BUSY");
    // The field stays writable for a later request.
    rec.put_field("STUP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.stat.stup, 1);
}

#[test]
fn test_stup_does_not_drop_concurrent_user_write() {
    // C handles STUP at the top of do_work and continues the pass. A user
    // write (last_write) arriving in the same cycle must still be planned —
    // the STUP must not early-return and discard it.
    let mut rec = MotorRecord::new();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(&mut rec, &state);
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.stat.stup = 1;
    // VAL write in the same process cycle as the STUP request.
    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap();
    rec.set_event(MotorEvent::UserWrite(CommandSource::Val));
    let effects = rec.do_process();
    // STUP honoured…
    assert!(sends_get_info(&effects));
    assert_eq!(rec.stat.stup, 2, "BUSY until the callback");
    // …and the move command is still planned, not dropped.
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "concurrent VAL write must still produce a move"
    );
    // C sends the STUP GET_INFO at do_work's top, ahead of the move.
    assert_eq!(effects.commands[0], MotorCommand::Poll);
}

#[test]
fn test_stup_in_comm_alarm_returns_to_off() {
    // devMotorAsyn build_trans refuses every message while the record is
    // in COMM_ALARM (devMotorAsyn.c:530-532), so do_work's GET_INFO
    // returns ERROR and STUP drops back to OFF (motorRecord.cc:1827-1828).
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.internal.comm_alarm = true;
    rec.stat.stup = 1;
    let effects = rec.do_process();
    assert!(!sends_get_info(&effects));
    assert_eq!(rec.stat.stup, 0);
}

/// C's implicit GET_INFO (motorRecord.cc:2546-2560) marks STUP BUSY before
/// `build_trans` refuses it, so the OFF it returns to keeps the mark and
/// monitor() posts it (3630-3631).
#[test]
fn test_refused_implicit_get_info_marks_stup_off() {
    let stup_marked = |rec: &MotorRecord| match rec.get_field("NMAP") {
        Some(EpicsValue::ULong(nmap)) => nmap & (1 << 6) != 0,
        other => panic!("NMAP: {other:?}"),
    };
    let soft_channel = MotorRecord::new();
    let mut comm_alarm = MotorRecord::new();
    comm_alarm.set_device_state(crate::device_state::new_shared_state());
    comm_alarm.internal.comm_alarm = true;
    for (case, mut rec) in [("no device", soft_channel), ("COMM_ALARM", comm_alarm)] {
        let effects = rec.do_process();
        assert!(!sends_get_info(&effects), "{case}");
        assert_eq!(rec.stat.stup, 0, "{case}");
        assert!(stup_marked(&rec), "{case}: C 2551 MARK_AUX(M_STUP)");
    }
}

#[test]
fn test_model1_stup_in_comm_alarm_still_sends_get_info() {
    // motordevCom's build_trans has no COMM_ALARM check.
    let mut rec = MotorRecord::new();
    let state = crate::device_state::new_shared_state();
    state
        .lock()
        .unwrap()
        .set_dset(crate::device_state::MotorDset::MotordevCom);
    rec.set_device_state(state);
    rec.internal.comm_alarm = true;
    rec.stat.stup = 1;
    let effects = rec.do_process();
    assert!(sends_get_info(&effects));
    assert_eq!(rec.stat.stup, 2);
}

#[test]
fn test_stup_put_rejects_non_on_and_busy_retrigger() {
    // C special (3084-3090): a written value other than ON is forced
    // back to OFF and does not trigger the protocol; (2615-2617): a put
    // while the previous request is in flight is refused.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(&mut rec, &state);

    rec.put_field("STUP", EpicsValue::Short(2)).unwrap_err();
    assert_eq!(rec.stat.stup, 0, "BUSY write forced to OFF");
    // The next pass dispatches nothing, so C's implicit GET_INFO
    // (2546-2560) fires on it and STUP goes BUSY.
    let effects = rec.do_process();
    assert!(sends_get_info(&effects), "implicit GET_INFO");
    assert_eq!(rec.stat.stup, 2, "BUSY until the data callback");
    assert!(
        rec.put_field("STUP", EpicsValue::Short(1)).is_err(),
        "re-trigger while BUSY is refused"
    );

    // The data callback returns BUSY to OFF (C process_exit 1498-1502,
    // ported in after_outputs); the field is writable again.
    rec.stat.stup = 0;
    rec.put_field("STUP", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.stat.stup, 1);
}

#[test]
fn test_idle_status_pass_blocks_implicit_get_info() {
    // C 2546: the implicit GET_INFO arm gates on `proc_ind ==
    // NOTHING_DONE` — a CALLBACK_DATA pass firing it would request a
    // fresh status from every status, an unbounded poll loop.
    let mut rec = MotorRecord::new();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(&mut rec, &state);

    rec.set_event(MotorEvent::DeviceUpdate(
        asyn_rs::interfaces::motor::MotorStatus {
            done: true,
            ..asyn_rs::interfaces::motor::MotorStatus::default()
        },
    ));
    let effects = rec.do_process();
    assert!(
        !sends_get_info(&effects),
        "CALLBACK_DATA pass: no implicit GET_INFO"
    );
    assert_eq!(rec.stat.stup, 0);

    // The same no-op pass without the mark is a put/scan pass — the
    // chain end fires the refresh.
    let effects = rec.do_process();
    assert!(
        sends_get_info(&effects),
        "put/scan pass fires the implicit GET_INFO"
    );
    assert_eq!(rec.stat.stup, 2, "STUP holds BUSY until the callback");
}

#[test]
fn test_cnen_put_pass_fires_implicit_get_info() {
    // C: CNEN is special(SPC_MOD) + pp(TRUE) — special() owns the torque
    // send (3029-3040, GAIN_SUPPORT gated) and the pp pass runs the full
    // do_work, where nothing dispatches and the chain end fires the
    // implicit GET_INFO (2546-2560). The refresh comes from the pass,
    // not from gain support.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.set_device_state(crate::device_state::new_shared_state());
    let mut rx = capture(&mut rec);

    // Without GAIN_SUPPORT: no torque command, the refresh still fires.
    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    assert!(sent(&mut rx).is_empty());
    let effects = rec.plan_motion(CommandSource::Cnen);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "no torque send without GAIN_SUPPORT"
    );
    assert!(
        sends_get_info(&effects),
        "implicit GET_INFO fires on the CNEN put pass"
    );
    assert_eq!(rec.stat.stup, 2);

    // With GAIN_SUPPORT: the torque command plus the same refresh.
    rec.stat.stup = 0; // data callback acked the previous request
    rec.stat.msta.insert(MstaFlags::GAIN_SUPPORT);
    rec.put_field("CNEN", EpicsValue::Short(0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetClosedLoop { enable: false }]
    );
    let effects = rec.plan_motion(CommandSource::Cnen);
    assert!(sends_get_info(&effects));
    assert_eq!(rec.stat.stup, 2);
}

#[test]
fn test_spmg_noop_go_flip_fires_implicit_get_info() {
    // C: SPMG is pp(TRUE). A Pause pass returns inside the top block
    // (1899-1911) — consumed, no implicit GET_INFO. A Go written back
    // on an idle in-position axis collapses the bare MIP_STOP, fails
    // the move-block entry (2241: dval == ldvl && dmov) and falls to
    // the chain end — the implicit GET_INFO fires.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());

    rec.ctrl.spmg = SpmgMode::PAUSE;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "Pause sends the just-in-case stop"
    );
    assert!(
        !sends_get_info(&effects),
        "Pause pass is consumed in the top block"
    );
    assert_eq!(rec.stat.stup, 0);

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "nothing to resume"
    );
    assert!(
        sends_get_info(&effects),
        "no-op Go flip falls to the chain end"
    );
    assert_eq!(rec.stat.stup, 2);
}

#[test]
fn test_blocked_home_put_fires_implicit_get_info_button_stays() {
    // C: the home-section entry gate (2013-2014) fails for a direction
    // blocked by its limit switch — the pass falls through the section
    // to the chain end (implicit GET_INFO) and the button stays latched.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());

    rec.limits.hls = 1;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "blocked home dispatches nothing"
    );
    assert!(
        sends_get_info(&effects),
        "the unconsumed pass falls to the chain end"
    );
    assert!(rec.ctrl.homf != 0, "button stays latched");
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

#[test]
fn test_idle_jog_release_fires_implicit_get_info() {
    // C: a JOGF=0 release on an idle axis matches no jog branch (no
    // MIP_JOGF/JOGR, no queued jog) — the pass falls through to the
    // chain end (2546).
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());

    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands == [MotorCommand::Poll]);
    assert!(
        sends_get_info(&effects),
        "idle release falls to the chain end"
    );
    assert_eq!(rec.stat.stup, 2);
}

#[test]
fn test_hw_blocked_jog_fires_implicit_get_info_button_stays() {
    // C special (3042-3053): a hardware-blocked direction never arms
    // MIP_JOG_REQ, so the put pass skips the jog section and falls to
    // the chain end; the button stays latched for the latent collection.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());

    rec.limits.hls = 1;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "blocked jog dispatches nothing"
    );
    assert!(sends_get_info(&effects));
    assert!(rec.ctrl.jogf != 0, "button stays latched");
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn test_lvio_refused_jog_consumes_pass_no_get_info() {
    // C 2091-2104: the soft-limit jog refusal returns IN-SECTION — the
    // pass is consumed (buttons released, LVIO raised) and never
    // reaches the implicit GET_INFO arm.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.limits.dhlm = 10.0;
    rec.limits.dllm = -10.0;
    rec.limits.hlm = 10.0;
    rec.limits.llm = -10.0;
    rec.put_field("JVEL", EpicsValue::Double(5.0)).unwrap();
    rec.pos.val = 8.0; // 8.0 > HLM - JVEL = 5.0: forward jog violates

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands.is_empty());
    assert!(
        !sends_get_info(&effects),
        "in-section refusal consumes the pass"
    );
    assert!(rec.ctrl.jogf == 0, "refusal releases the buttons");
    assert!(rec.limits.lvio != 0);
    assert_eq!(rec.stat.stup, 0);
}

#[test]
fn test_go_resume_dispatch_consumes_pass_no_get_info() {
    // C: a Go pass the move block consumes (entry true, dispatch at
    // 2455) never reaches the chain end — no implicit GET_INFO.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    // Target parked while paused (stop_or_pause returns before the
    // move block).
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "Go resumes the parked move"
    );
    assert!(
        !sends_get_info(&effects),
        "consumed pass: no implicit GET_INFO"
    );
    assert_eq!(rec.stat.stup, 0);
}

#[test]
fn test_put_pass_reads_an_injected_device_update() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C update_values (motorRecord.cc:1276): the put's pass reads a
    // pending callback and runs its completion pipeline; the callback's
    // own later pass reads nothing.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(1).unwrap();
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.do_process();
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    let done = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(10.0)
            .with_encoder_position(10.0)
    };
    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    rec.set_event(MotorEvent::DeviceUpdate(done));
    rec.do_process(); // the put's pass
    assert!(rec.stat.dmov != 0);

    rec.do_process(); // the update's own pass
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_put_pass_reads_a_delay_expiry() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C callbackFunc (motorRecord.cc:470-477) sets MIP_DELAY_ACK for
    // whatever pass comes next: a put's pass takes the ACK and its
    // GET_INFO (1416-1426), and the pass after it ends the wait.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(1).unwrap();
    rec.timing.dly = 0.5;
    rec.pos.dval = 10.0;
    rec.plan_motion(CommandSource::Val);

    let done = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(10.0)
            .with_encoder_position(10.0)
    };
    rec.process_motor_info(&done);
    rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::DELAY_REQ));

    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    rec.set_event(MotorEvent::DelayExpired);
    let effects = rec.do_process(); // the put's pass
    assert!(rec.stat.mip.contains(MipFlags::DELAY_ACK));
    assert!(!rec.stat.mip.contains(MipFlags::DELAY_REQ));
    assert!(sends_get_info(&effects));

    rec.process_motor_info(&done);
    rec.do_process(); // the GET_INFO answer's pass
    assert!(rec.stat.dmov != 0);
    assert!(
        !rec.stat
            .mip
            .intersects(MipFlags::DELAY_REQ | MipFlags::DELAY_ACK)
    );
}

#[test]
fn test_closed_loop_button_put_fires_implicit_get_info() {
    // C 1994-2007: the closed-loop else bypasses only the collection
    // sections (2008-2198); the pass still falls through to the chain
    // end, so a button put that dispatched nothing fires the implicit
    // GET_INFO while the button stays latched for an OMSL flip.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "no jog under closed loop"
    );
    assert!(
        sends_get_info(&effects),
        "the bypassed pass still reaches the chain end"
    );
    assert!(rec.ctrl.jogf != 0, "button stays latched");
    assert_eq!(rec.stat.stup, 2);
}

#[test]
fn test_stup_busy_ack_ends_a_motion_its_poll_finds_over() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // Real C, VAL, at rest before any poll, then STUP: DMOV 1, MIP 0.
    let rows = [
        ("no command waits", InFlight::Nothing, false, false, true),
        (
            "read ahead of the motion",
            InFlight::Motion,
            false,
            false,
            false,
        ),
        (
            "a poll that failed quietly",
            InFlight::Nothing,
            true,
            false,
            false,
        ),
        ("the controller away", InFlight::Nothing, false, true, false),
    ];
    for (case, in_flight, bailed, away, ends) in rows {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
        rec.plan_motion(CommandSource::Val);
        assert!(rec.stat.mip.contains(MipFlags::MOVE));
        assert!(rec.stat.dmov == 0);

        let done = MotorStatus {
            done: true,
            ..MotorStatus::default()
                .with_position(10.0)
                .with_encoder_position(10.0)
        };
        let mut answer = done.clone();
        answer.readbacks.bailed = bailed;
        (answer.comms_error, answer.problem) = (away, away);
        rec.internal.in_flight = in_flight;
        // The ack pass, as determine_event marks it.
        rec.internal.stup_ack = true;
        rec.set_event(MotorEvent::DeviceUpdate(answer));
        rec.do_process();
        let _ = rec.after_outputs();
        assert_eq!(rec.stat.mip.contains(MipFlags::MOVE), !ends, "{case}");
        assert_eq!(rec.stat.dmov != 0, ends, "{case}");

        // The next ordinary poll finds it complete, or completes it.
        rec.set_event(MotorEvent::DeviceUpdate(done));
        rec.do_process();
        assert!(rec.stat.dmov != 0, "{case}");
    }
}

#[test]
fn test_stup_busy_ack_ends_an_external_move() {
    // C has two callbacks here: the poll's own, as the status changed, which
    // finds STUP BUSY (1345), and motorUpdateStatus_'s, which ends the move.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(2.0, true)));
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
    assert!(rec.stat.dmov == 0);

    rec.put_field("STUP", EpicsValue::Short(1)).unwrap();
    live_pass(&mut rec, &state, None);
    assert_eq!(rec.stat.stup, 2);
    live_pass(&mut rec, &state, Some(status_at(5.0, false)));
    assert_eq!(rec.stat.stup, 0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 5.0);
}

/// Drive `rec` from rest on a struck limit switch through a put of `target`
/// and the stopped callback that follows, as C does: the move block has no
/// hardware-limit gate, so the command goes out, the controller refuses or
/// stops at the switch, and the LS-error branch (motorRecord.cc:1367-1380)
/// hands postProcess (827-849) the readback. Returns the dispatch effects.
fn put_onto_struck_limit(
    rec: &mut MotorRecord,
    hls: bool,
    lls: bool,
    target: f64,
) -> ProcessEffects {
    use asyn_rs::interfaces::motor::MotorStatus;
    let on_limit = MotorStatus {
        done: true,
        high_limit: hls,
        low_limit: lls,
        ..MotorStatus::default().with_position(100.0)
    };
    rec.set_event(MotorEvent::DeviceUpdate(on_limit.clone()));
    rec.do_process();
    rec.put_field("VAL", EpicsValue::Double(target)).unwrap();
    let effects = rec.do_process();
    rec.set_event(MotorEvent::DeviceUpdate(on_limit.clone()));
    let ls = rec.do_process();
    assert!(sends_get_info(&ls), "C 1374: GET_INFO after the LS stop");
    assert!(rec.stat.dmov == 0, "C 1371: DMOV stays FALSE");
    rec.set_event(MotorEvent::DeviceUpdate(on_limit));
    rec.do_process();
    effects
}

#[test]
fn test_hls_positive_move_dispatches_then_adopts_readback() {
    // Oracle (C motorSim): VAL 160 at the +100 switch reads back VAL 100.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.limits.dhlm = 200.0;
    rec.limits.dllm = -200.0;
    let effects = put_onto_struck_limit(&mut rec, true, false, 160.0);
    assert!(!effects.commands.is_empty(), "C dispatches into the switch");
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 100.0, "VAL adopts the limit readback");
    assert_eq!(rec.pos.dval, 100.0);
}

#[test]
fn test_hls_allows_negative_move() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.limits.hls = 1;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = -10.0; // negative direction

    let effects = rec.plan_motion(CommandSource::Val);
    assert!(!effects.commands.is_empty());
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_lls_negative_move_dispatches_then_adopts_readback() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.limits.dhlm = 200.0;
    rec.limits.dllm = -200.0;
    let effects = put_onto_struck_limit(&mut rec, false, true, 50.0);
    assert!(!effects.commands.is_empty(), "C dispatches into the switch");
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 100.0, "VAL adopts the limit readback");
}

#[test]
fn test_lls_allows_positive_move() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.limits.lls = 1;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 10.0;

    let effects = rec.plan_motion(CommandSource::Val);
    assert!(!effects.commands.is_empty());
}

#[test]
fn test_both_limits_struck_moves_adopt_readback() {
    for target in [150.0, 50.0] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.limits.dhlm = 200.0;
        rec.limits.dllm = -200.0;
        let effects = put_onto_struck_limit(&mut rec, true, true, target);
        assert!(!effects.commands.is_empty());
        assert!(rec.stat.dmov != 0);
        assert_eq!(rec.pos.val, 100.0, "target {target} adopts the readback");
    }
}

#[test]
fn test_hls_blocks_forward_jog() {
    let mut rec = MotorRecord::new();
    rec.limits.hls = 1;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands.is_empty());
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_cnen_put_sends_torque_whatever_the_pass_returns() {
    // C special() CNEN (3029-3040) sends ENABLE/DISABL_TORQUE when the put
    // lands; the pass that follows may return at the latent-stop branch
    // (1874) and the command is already out.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    let mut rx = capture(&mut rec);
    rec.stat.msta = MstaFlags::DONE | MstaFlags::GAIN_SUPPORT;
    rec.ctrl.stop = 1;
    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Cnen);
    let mut all = sent(&mut rx);
    all.extend(effects.commands);
    assert_eq!(
        all.iter()
            .filter(|c| matches!(c, MotorCommand::SetClosedLoop { enable: true }))
            .count(),
        1,
        "{all:?}"
    );
}

#[test]
fn test_cnen_put_sends_enable_and_disable_with_gain_support() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    let mut rx = capture(&mut rec);
    rec.stat.msta = MstaFlags::GAIN_SUPPORT; // controller supports gain
    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetClosedLoop { enable: true }]
    );
    rec.put_field("CNEN", EpicsValue::Short(0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetClosedLoop { enable: false }]
    );
    // The pass does not repeat it.
    let effects = rec.plan_motion(CommandSource::Cnen);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetClosedLoop { .. }))
    );
}

#[test]
fn test_cnen_no_command_without_gain_support() {
    // C: case motorRecordCNEN drives the torque command only when MSTA
    // reports gain support. A driver without it gets nothing.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    assert!(!rec.stat.msta.contains(MstaFlags::GAIN_SUPPORT));
    rec.put_field("CNEN", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Cnen);
    assert!(
        !sent(&mut rx)
            .iter()
            .chain(&effects.commands)
            .any(|c| matches!(c, MotorCommand::SetClosedLoop { .. })),
        "no SetClosedLoop without GAIN_SUPPORT"
    );
}

#[test]
fn test_spmg_stop_defers_sync_and_dmov_to_completion() {
    // C top block (motorRecord.cc:1890-1906): SPMG=Stop while moving only
    // sets pp=TRUE and mip=MIP_STOP — the VAL<-RBV sync and DMOV happen
    // when the axis actually stops (postProcess), not at put time.
    let mut rec = MotorRecord::new();
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.stat.movn = 1;
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;
    rec.pos.rrbv = 2500;

    rec.ctrl.spmg = SpmgMode::STOP;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    // Not finalized at put time: still decelerating.
    assert!(rec.stat.dmov == 0);
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert_eq!(rec.pos.val, 50.0, "no eager VAL<-RBV sync mid-deceleration");

    // Axis comes to rest at 30 — completion syncs and finalizes.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.pos.rbv = 30.0;
    rec.pos.drbv = 30.0;
    rec.pos.rrbv = 3000;
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 30.0, "synced to the actual rest position");
    assert_eq!(rec.pos.dval, 30.0);
}

#[test]
fn test_stop_before_the_first_moving_status_waits_for_the_axis() {
    // C 1895-1896 takes the readback on the stop pass, and maybeRetry drives
    // the axis back there from where it has coasted to.
    for field in ["VAL", "JOGF", "HOMF"] {
        let mut rec = MotorRecord::new();
        rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
        rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
        let state = live_axis(&mut rec);
        live_pass(&mut rec, &state, Some(status_at(1.0, false)));
        let value = if field == "VAL" {
            EpicsValue::Double(50.0)
        } else {
            EpicsValue::Short(1)
        };
        rec.put_field(field, value).unwrap();
        assert!(!live_pass(&mut rec, &state, None).commands.is_empty());
        rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
        assert!(sends_stop(&live_pass(&mut rec, &state, None)));
        assert_eq!(
            (rec.stat.dmov, rec.stat.mip),
            (0, MipFlags::STOP),
            "{field}"
        );
        live_pass(&mut rec, &state, Some(status_at(3.0, true)));
        assert_eq!(rec.stat.dmov, 0, "{field}");
        let done = live_pass(&mut rec, &state, Some(status_at(7.0, false)));
        assert!(done.commands.is_empty(), "{field} {:?}", done.commands);
        assert_eq!(
            (rec.stat.dmov, rec.stat.mip),
            (1, MipFlags::empty()),
            "{field}"
        );
        assert_eq!((rec.pos.val, rec.pos.dval), (7.0, 7.0), "{field}");
        assert_eq!((rec.ctrl.jogf, rec.ctrl.homf), (0, 0), "{field}");
    }
}

#[test]
fn test_stop_during_the_settle_after_a_stop_syncs_targets() {
    // C postProcess clears MIP_STOP (1030) before DLY arms DELAY_REQ, so a
    // stop during the settle reaches syncTargetPosition (1896).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.timing.dly = 1.0;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.process_motor_info(&asyn_rs::interfaces::motor::MotorStatus {
        done: false,
        moving: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(20.0)
            .with_encoder_position(20.0)
    });
    rec.ctrl.stop = 1;
    rec.plan_motion(CommandSource::Stop);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    rec.process_motor_info(&asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(25.0)
            .with_encoder_position(25.0)
    });
    let effects = rec.check_completion();
    assert!(effects.schedule_delay.is_some());
    assert_eq!(rec.stat.mip, MipFlags::DELAY_REQ);

    // Something moved the readback while the record settles.
    rec.pos.drbv = 26.0;
    rec.pos.rbv = 26.0;
    rec.pos.rrbv = 2600;
    rec.pos.rmp = 2600;
    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(effects.commands[..], [MotorCommand::Stop { .. }]));
    assert_eq!(rec.pos.dval, 26.0);
    assert_eq!(rec.pos.val, 26.0);
    assert_eq!(
        rec.stat.mip,
        MipFlags::DELAY_REQ,
        "C keeps MIP under DELAY_REQ"
    );
}

#[test]
fn test_stop_on_a_parked_jog_request_syncs_targets() {
    // C 1896, which then leaves MIP_STOP on a standing axis.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.stat.mip = MipFlags::JOG_REQ;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.rbv = 12.0;
    rec.pos.drbv = 12.0;
    rec.pos.rrbv = 1200;
    rec.pos.rmp = 1200;

    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert_eq!(rec.pos.val, 12.0);
    assert_eq!(rec.pos.dval, 12.0);
}

#[test]
fn test_stop_of_a_retry_still_to_come_takes_the_readback() {
    // C 1874-1888 keeps the target the axis did not reach in VAL.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.1;
    rec.stat.mip = MipFlags::RETRY;
    rec.stat.dmov = 0;
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    rec.internal.ldvl = 50.0;
    rec.process_motor_info(&status_at(499.0, false));

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Stop);
    assert_eq!(effects.commands, [MotorCommand::stop_axis()]);
    assert_eq!((rec.stat.dmov, rec.stat.mip), (1, MipFlags::empty()));
    assert_eq!((rec.pos.val, rec.pos.dval), (rec.pos.rbv, rec.pos.drbv));
}

#[test]
fn test_spmg_stop_cancels_queued_motion_behind_in_flight_stop() {
    // C: SPMG=Stop while a stop is already in flight takes the early
    // return (1874-1888) BEFORE the button/MIP clears, so postProcess
    // homes after the user's stop. That C defect is not copied: the
    // stop drops the queued home and its button.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // HOMF while moving: stop first, queue the home.
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::STOP));
    assert!(rec.internal.queued_motion.is_some());

    // SPMG=Stop while that stop is still decelerating.
    rec.ctrl.spmg = SpmgMode::STOP;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    assert!(rec.internal.queued_motion.is_none());
    assert!(rec.ctrl.homf == 0);

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_spmg_pause_cancels_queued_home() {
    // C (1898-1906): Pause reaches `mip = MIP_STOP`, erasing
    // MIP_HOMF|MIP_STOP, and clear_buttons() drops the home buttons —
    // a Pause cancels a queued home and Go must NOT resume it.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.internal.queued_motion.is_some());

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert!(
        rec.internal.queued_motion.is_none(),
        "Pause cancels the queued home"
    );
    assert!(rec.ctrl.homf == 0, "home button dropped (C clear_buttons)");

    // Stop completes; Go must not fire a home.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let _ = rec.check_completion();
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "Go after Pause must not resume the canceled home"
    );
}

#[test]
fn test_spmg_pause_with_queued_home_clears_latched_jog_button() {
    // C 1899-1900: `if (mip & MIP_HOME) clear_buttons()` releases ALL
    // FOUR buttons (4386-4408) — a jog button latched while a home is
    // queued dies with the home, and Go resumes neither.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap(); // latched behind the queued home

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert!(rec.ctrl.homf == 0, "home button dropped (C clear_buttons)");
    assert!(
        rec.ctrl.jogf == 0,
        "C clear_buttons (1899-1900) drops the latched jog button too"
    );

    // Stop completes; Go resumes neither the home nor the jog.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let _ = rec.check_completion();
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::Home { .. } | MotorCommand::MoveVelocity { .. }
        )),
        "Go after Pause resumes nothing — every button was cleared"
    );
}

#[test]
fn test_val_during_home_clears_latched_jog_button() {
    // C 1388-1393 (0aaf02d7, PR #224): a VAL written during a home
    // calls clear_buttons() — ALL FOUR buttons — so a jog latched
    // behind the home cannot fire after the retarget replays.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap(); // latched during the home, not yet dispatched

    rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    let e = rec.check_completion();
    assert!(starts_a_move(&e), "{:?}", e.commands);
    assert!(
        rec.ctrl.homf == 0,
        "VAL during home releases the home button"
    );
    assert!(
        rec.ctrl.jogf == 0,
        "C clear_buttons (1392) drops the latched jog button too"
    );
}

#[test]
fn test_spmg_pause_then_go_resumes_queued_jog_from_button() {
    // C: Pause's `mip = MIP_STOP` erases MIP_JOG_REQ (queued jog), but
    // the still-latched jog BUTTON survives; Go re-arms the jog from the
    // button (motorRecord.cc:1916-1918).
    let mut rec = MotorRecord::new();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // JOGF while moving: latched, but special() arms MIP_JOG_REQ only
    // at MIP_DONE (3042-3046), so the press is inert.
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.internal.queued_motion.is_none());

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert!(
        rec.internal.queued_motion.is_none(),
        "Pause cancels the queued jog (C: MIP_JOG_REQ erased)"
    );
    assert!(rec.ctrl.jogf != 0, "jog button stays latched through Pause");

    // Stop completes while paused — no jog resume yet.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "no jog resume while paused"
    );
    assert!(
        rec.ctrl.jogf != 0,
        "jog button survives the pause-stop completion (C: no blanket \
         button clear at finalize)"
    );

    // Go resumes the jog from the latched button (C 1916-1918).
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
        )),
        "Go re-arms the jog from the still-latched button"
    );
}

#[test]
fn test_queued_home_button_clears_at_home_completion() {
    // A home queued behind a stop keeps its button latched until the
    // resumed home completes (C postProcess re-fire keeps it, the
    // home-done path at 893-906 clears it).
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.internal.queued_motion.is_some());
    assert!(rec.ctrl.homf != 0, "button stays latched while queued");

    // Stop completes → queued home fires.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. }))
    );
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));

    // Home completes → button cleared, no re-fire fuel left.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert!(rec.ctrl.homf == 0, "home button cleared at home completion");
}

#[test]
fn test_latent_homf_fires_on_move_block_pass() {
    // A bare HOMF put overtaken in last_write must still fire: C's home
    // section evaluates the latched button state on every do_work pass
    // (motorRecord.cc:2013-2014) BEFORE the val move block, and returns
    // — the position write is overtaken.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1; // bare put, never dispatched

    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { forward: true, .. })),
        "latent HOMF must fire the home"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "home wins over the same-pass VAL write (C section order)"
    );
    assert_eq!(rec.stat.mip, MipFlags::HOMF);
    assert!(
        rec.ctrl.homf != 0,
        "button reads 1 during the home (C 893-906)"
    );
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));
}

#[test]
fn test_latent_homf_during_move_stops_and_queues_home() {
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1; // bare put while moving
    rec.pos.val = 80.0;
    rec.pos.dval = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "stop first, home after (C home-section movn branch)"
    );
    assert!(matches!(
        rec.internal.queued_motion,
        Some(QueuedMotion::Home { forward: true })
    ));
    // C 2023/2028: mip = MIP_HOMF wholesale, then the movn branch ORs in
    // MIP_STOP — the queued home is visible in the readback.
    assert_eq!(rec.stat.mip, MipFlags::HOMF | MipFlags::STOP);
}

#[test]
fn test_latent_jogf_fires_on_move_block_pass() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap(); // bare put, never dispatched

    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
        )),
        "latent JOGF must start the jog (C jog section, 2079)"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "jog wins over the same-pass VAL write"
    );
    assert_eq!(rec.stat.mip, MipFlags::JOGF);
}

#[test]
fn test_latent_jog_release_stops_jog() {
    // A bare JOGF=0 put (button released) overtaken in last_write must
    // still stop the jog: C's jog-stop section (2148) fires on state.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));

    rec.ctrl.jogf = 0; // bare release
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "latent release must stop the jog"
    );
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));
}

/// C: a jog whose button is released with the opposite one latched only
/// stops (2148-2156), whatever is latched; the JOG_STOP completion
/// corrects backlash (909-979) and nothing reverses.
#[test]
fn test_latent_release_with_opposite_latched_only_stops() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // Bare puts: release JOGF, press JOGR.
    rec.ctrl.jogf = 0;
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "the release stops the forward jog"
    );
    assert_eq!(rec.stat.mip, MipFlags::JOG_STOP);
    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_latent_home_blocked_by_limit_falls_through_to_val() {
    // C's home gate includes the direction's limit switch (2013-2014):
    // with HLS active the HOMF clause fails and the pass falls through
    // to the move block — the VAL write must proceed.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.limits.hls = 1;

    rec.pos.val = -30.0;
    rec.pos.dval = -30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "blocked home direction must not fire"
    );
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "the VAL write proceeds like C's gate failing into the move block"
    );
}

#[test]
fn test_held_jog_button_does_not_refire_during_own_jog() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));

    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // C 2148-2156: a VAL write while the button is held stops the jog;
    // 2106 consumed MIP_JOG_REQ, so the held button does not start a
    // second jog when the stop completes.
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [MotorCommand::stop_axis()]);
    let effects = complete_stop_at(&mut rec, 12.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.dmov != 0);
    assert!(rec.ctrl.jogf != 0, "the button stays latched, inert");
}

#[test]
fn test_latent_home_wins_over_latent_jog() {
    // C section order: the home section (2010) runs before the jog
    // section (2081) — with both buttons latched, home fires.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();

    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "home outranks jog (C do_work order)"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. }))
    );
}

#[test]
fn test_latent_spmg_stop_halts_in_flight_motion() {
    // A bare SPMG=Stop put (dbPut, no process) overtaken in last_write
    // by a VAL write must still halt the axis on that pass — C compares
    // SPMG to LSPG by state at the top of every do_work pass
    // (motorRecord.cc:1854-1934) and returns, discarding the position
    // write.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // Bare SPMG=Stop, then a processed VAL write wins last_write.
    rec.ctrl.spmg = SpmgMode::STOP;
    rec.pos.val = 80.0;
    rec.pos.dval = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "latent SPMG=Stop must halt the in-flight motion"
    );
    assert!(
        !effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
        )),
        "the overtaken VAL write must not start a move"
    );
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert_eq!(rec.internal.lspg, SpmgMode::STOP, "LSPG synced like C 1858");
}

#[test]
fn test_latent_spmg_pause_halts_in_flight_motion() {
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.pos.val = 80.0;
    rec.pos.dval = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "latent SPMG=Pause must halt the in-flight motion"
    );
    assert!(!effects.commands.iter().any(|c| matches!(
        c,
        MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
    )));
    assert!(rec.stat.mip.contains(MipFlags::STOP));
    // Pause preserves the drive fields for a Go resume.
    assert_eq!(rec.pos.dval, 80.0);
}

#[test]
fn test_latent_spmg_go_resumes_without_double_plan() {
    // Paused with an unreached target; a bare SPMG=Go put overtaken by a
    // VAL write. The latent Go's resume already targets the freshest
    // DVAL, so the pass must emit exactly one move.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.conv.mres = 0.01;
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.pos.drbv = 25.0;
    rec.pos.rbv = 25.0;

    // Bare Go + processed VAL=80 in the same pass.
    rec.ctrl.spmg = SpmgMode::GO;
    rec.pos.val = 80.0;
    rec.pos.dval = 80.0;
    let effects = rec.plan_motion(CommandSource::Val);
    let moves: Vec<_> = effects
        .commands
        .iter()
        .filter(|c| {
            matches!(
                c,
                MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
            )
        })
        .collect();
    assert_eq!(moves.len(), 1, "exactly one move — no double plan");
    assert!(
        matches!(moves[0], MotorCommand::MoveAbsolute { position, .. } if (position - 8000.0).abs() < 1e-9),
        "the resume targets the freshest DVAL, got {:?}",
        moves[0]
    );
    assert_eq!(rec.internal.lspg, SpmgMode::GO);
}

#[test]
fn test_latent_spmg_go_without_resume_falls_through_to_src() {
    // A latent Stop→Go transition has nothing to resume (C only re-arms
    // from Pause); the pass falls through to normal dispatch like C's
    // Go branch falling through to the rest of do_work.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.conv.mres = 0.01;
    rec.internal.lspg = SpmgMode::STOP;
    rec.ctrl.spmg = SpmgMode::GO;
    rec.pos.val = 30.0;
    rec.pos.dval = 30.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "the VAL write dispatches normally after the consumed Go"
    );
    assert_eq!(rec.internal.lspg, SpmgMode::GO);
}

#[test]
fn test_latent_stop_consumes_latent_spmg_go() {
    // A latent stop pulse and a latent Pause→Go in the same pass: C
    // consumes both at once (1858: lspg <- spmg before the stop branch),
    // so the Go must not be replayed as a resume on a later pass.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.conv.mres = 0.01;
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.process_motor_info(&status_at(2500.0, false));
    rec.pos.val = 80.0;
    rec.pos.dval = 80.0;

    // Both bare: stop pulse + Go, then a TWF write processes the record.
    rec.ctrl.stop = 1;
    rec.ctrl.spmg = SpmgMode::GO;
    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "the latent stop wins the pass"
    );
    assert_eq!(rec.internal.lspg, SpmgMode::GO, "Go consumed with the stop");

    // A later pass dispatches normally: a replayed Go-resume would win
    // the pass (swallowing the tweak) and target the stale 80. The stop has
    // left VAL at the readback.
    rec.ctrl.twv = 5.0;
    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(
        rec.ctrl.twf == 0,
        "tweak dispatched, not swallowed by a replayed Go"
    );
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 3000.0).abs() < 1e-9
        )),
        "the tweak targets VAL+TWV=30; a replayed Go would have targeted 80"
    );
}

#[test]
fn test_stop_field_clears_latched_buttons_while_moving() {
    // C 1890-1894: the stop-while-moving branch calls clear_buttons() —
    // a latched jog/home button must not survive an explicit stop and
    // re-fire later.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // Buttons latched by bare puts that never processed the record.
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.ctrl.homr = 1;

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Stop);
    assert!(rec.ctrl.jogf == 0, "stop clears the latched jog button");
    assert!(rec.ctrl.homr == 0, "stop clears the latched home button");
    assert_eq!(rec.stat.mip, MipFlags::STOP);
}

// --- ACCS / ACCU (C: 36177f7b, 7b87f3b9, 63bfe5d0, 7291b556) ---

#[test]
fn test_accs_default_mirrors_accl() {
    let rec = MotorRecord::new();
    assert_eq!(rec.vel().accu, AccsUsed::ACCL);
    // C dbd: ACCS has no initial() — it loads 0.0 and derives from ACCL
    // at init ((velo=0.0 - vbas=0.0) / accl=0.2 == 0.0).
    assert!((rec.vel().accs - 0.0).abs() < 1e-12);
}

#[test]
fn test_unloaded_mres_is_marked_at_init() {
    // The dbd gives MRES no initial(), so C check_speed_and_resolution's
    // mres == 0 arm (motorRecord.cc:3917-3921) sets 1.0 and marks M_MRES,
    // which a record whose dset init fails keeps in MMAP.
    let mut rec = MotorRecord::default();
    assert_eq!(rec.get_field("MRES"), Some(EpicsValue::Double(0.0)));
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    assert_eq!(rec.conv.mres, 1.0);
    let Some(EpicsValue::ULong(mmap)) = rec.get_field("MMAP") else {
        panic!("MMAP");
    };
    let m_mres = 1 << 7;
    assert_ne!(mmap & m_mres, 0);
}

#[test]
fn test_put_accl_recalculates_accs_and_leaves_accu_untouched() {
    // C special() motorRecordACCL (motorRecord.cc:2735-2742): recompute ACCS
    // from ACCL but DO NOT change ACCU (63bfe5d0 made ACCU a user control).
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCS.0))
        .unwrap(); // start from Accs — must survive the put
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    assert_eq!(rec.vel().accu, AccsUsed::ACCS);
    assert!((rec.vel().accl - 2.0).abs() < 1e-12);
    // ACCS = (10 - 0) / 2 = 5
    assert!((rec.vel().accs - 5.0).abs() < 1e-12);
}

#[test]
fn test_put_accs_recalculates_accl_and_leaves_accu_untouched() {
    // C special() motorRecordACCS (motorRecord.cc:2745-2752): recompute ACCL
    // from ACCS but DO NOT change ACCU.
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCL.0))
        .unwrap(); // default master — must survive the put
    rec.put_field("ACCS", EpicsValue::Double(4.0)).unwrap();
    assert_eq!(rec.vel().accu, AccsUsed::ACCL);
    assert!((rec.vel().accs - 4.0).abs() < 1e-12);
    // ACCL = (10 - 0) / 4 = 2.5
    assert!((rec.vel().accl - 2.5).abs() < 1e-12);
}

#[test]
fn test_put_accs_nonpositive_derives_from_accl_not_literal() {
    // C special() motorRecordACCS (motorRecord.cc:2745-2748): a non-positive
    // ACCS is derived from ACCL via updateACCSfromACCL (accs = velo/accl), NOT
    // forced to a literal 1.0.
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCS", EpicsValue::Double(0.0)).unwrap();
    // accs <= 0 → accs = (10 - 0) / 2 = 5 (from ACCL), not 1.0
    assert!(
        (rec.vel().accs - 5.0).abs() < 1e-12,
        "ACCS={}",
        rec.vel().accs
    );
    // ACCL stays consistent: (10 - 0) / 5 = 2 (round-trip)
    assert!(
        (rec.vel().accl - 2.0).abs() < 1e-12,
        "ACCL={}",
        rec.vel().accl
    );
}

#[test]
fn test_put_velo_cascades_to_accs_when_accu_is_accl() {
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCL.0))
        .unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(20.0)).unwrap();
    // ACCS = (20 - 0) / 2 = 10
    assert!((rec.vel().accs - 10.0).abs() < 1e-12);
    // ACCL unchanged
    assert!((rec.vel().accl - 2.0).abs() < 1e-12);
}

#[test]
fn test_put_velo_cascades_to_accl_when_accu_is_accs() {
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCS.0))
        .unwrap();
    rec.put_field("ACCS", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(20.0)).unwrap();
    // ACCL = (20 - 0) / 5 = 4
    assert!((rec.vel().accl - 4.0).abs() < 1e-12);
    assert!((rec.vel().accs - 5.0).abs() < 1e-12);
}

#[test]
fn test_put_vbas_cascades_per_accu() {
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCL.0))
        .unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(2.0)).unwrap();
    // ACCS = (10 - 2) / 2 = 4
    assert!((rec.vel().accs - 4.0).abs() < 1e-12);
}

#[test]
fn test_put_accu_does_not_recompute() {
    let mut rec = MotorRecord::new();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCS", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.vel().accu, AccsUsed::ACCS);
    // No recompute on bare ACCU put — autosave path
    assert!((rec.vel().accl - 2.0).abs() < 1e-12);
    assert!((rec.vel().accs - 5.0).abs() < 1e-12);
}

// --- STOP is sent unconditionally (C: motorRecord.cc "just in case") ---

#[test]
fn test_stop_emits_command_even_when_record_idle() {
    // After an InPosition retry the record finalizes to Idle while the servo
    // may still be settling; a STOP must still reach the driver.
    let mut rec = MotorRecord::new();
    assert_eq!(rec.stat.dmov, 1);
    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "STOP must be forwarded even when the record is idle"
    );
}

#[test]
fn test_spmg_stop_emits_command_even_when_record_idle() {
    let mut rec = MotorRecord::new();
    rec.ctrl.spmg = SpmgMode::STOP;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
}

// --- DLY + STOP: DELAY wins (C: 38186d00 2017-03) ---

#[test]
fn test_stop_during_delaywait_emits_stop_but_keeps_waiting() {
    let mut rec = MotorRecord::new();
    rec.timing.dly = 1.0;
    rec.stat.dmov = 0;
    rec.stat.mip.insert(MipFlags::DELAY_REQ);

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Stop);

    // STOP is forwarded to the controller
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
    // DELAY wins: DMOV stays false until the timer expires
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_delaywait_finalizes_after_delay_expires() {
    // C 1441-1455: a poll landing during the DLY wait must NOT finalize —
    // only the watchdog expiry (DELAY_REQ -> DELAY_ACK) plus the status
    // refresh it requests drive the post-settle evaluation.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.timing.dly = 0.5;
    rec.stat.dmov = 0;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE | MipFlags::DELAY_REQ;
    // Poll tick mid-wait: stays waiting.
    rec.check_completion();
    assert!(
        rec.stat.mip.contains(MipFlags::DELAY_REQ),
        "poll must not truncate DLY"
    );
    assert!(rec.stat.dmov == 0);
    // Watchdog fires: REQ -> ACK, then the refreshed status lands and the
    // evaluation finalizes (diff == 0).
    rec.set_event(MotorEvent::DelayExpired);
    rec.do_process();
    assert!(rec.stat.mip.contains(MipFlags::DELAY_ACK));
    rec.check_completion();
    assert!(rec.stat.dmov != 0);
}

// --- RDBD validation / MRES==RDBD edge (C: cf984d50, 17168a52, 70063c0a) ---

#[test]
fn test_rdbd_forced_to_at_least_abs_mres() {
    // C special RDBD (2764-2766): a runtime RDBD put is clamped to
    // >= |MRES| on the spot. Runtime semantics — init first.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.5;
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("RDBD", EpicsValue::Double(0.1)).unwrap();
    assert_eq!(rec.retry.rdbd, 0.5); // forced up to |MRES|

    rec.put_field("RDBD", EpicsValue::Double(2.0)).unwrap();
    assert_eq!(rec.retry.rdbd, 2.0); // larger value kept

    // Negative MRES: |MRES| used
    rec.conv.mres = -0.3;
    rec.put_field("RDBD", EpicsValue::Double(0.0)).unwrap();
    assert_eq!(rec.retry.rdbd, 0.3);
}

#[test]
fn test_rdbd_load_order_independent_at_init() {
    // C: dbLoadRecords writes RDBD raw and the single enforcement runs
    // at init against the final MRES (642, after
    // check_speed_and_resolution). Regression: the load-time RDBD put
    // used to clamp against the default MRES of 1.0, so field(RDBD,0.05)
    // before field(MRES,0.01) booted with RDBD = 1.0.
    for rdbd_first in [true, false] {
        let mut rec = MotorRecord::new();
        if rdbd_first {
            rec.put_field("RDBD", EpicsValue::Double(0.05)).unwrap();
            rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
        } else {
            rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
            rec.put_field("RDBD", EpicsValue::Double(0.05)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();

        assert_eq!(
            rec.retry.rdbd, 0.05,
            "rdbd_first={rdbd_first}: loaded RDBD above |MRES| must survive init"
        );
    }
}

#[test]
fn test_rdbd_below_mres_raised_at_init() {
    // C 642: a loaded RDBD below |MRES| is raised to |MRES| at init.
    let mut rec = MotorRecord::new();
    rec.put_field("RDBD", EpicsValue::Double(0.005)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert_eq!(rec.retry.rdbd, 0.01);
}

#[test]
fn test_bdst_put_enforces_min_retry_deadband() {
    // C special BDST (2987-2989): a runtime BDST put re-runs
    // enforceMinRetryDeadband.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.5;
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.retry.rdbd = 0.1; // direct write below |MRES|
    rec.put_field("BDST", EpicsValue::Double(1.0)).unwrap();
    assert_eq!(rec.retry.rdbd, 0.5);
}

#[test]
fn the_pass_after_an_mres_put_raises_the_retry_deadband() {
    // C 1973, so RDBD is posted past the put's own posts.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.retry.rdbd = 0.0005; // below |mres| after the change below
    rec.put_field("MRES", EpicsValue::Double(0.002)).unwrap();
    assert_eq!(rec.retry.rdbd, 0.0005);
    rec.do_process();
    assert_eq!(rec.retry.rdbd, 0.002);
}

#[test]
fn test_do_process_enforces_min_retry_deadband() {
    // C: do_work calls enforceMinRetryDeadband every pass. A default RDBD of
    // 0.0 would disable retry entirely; do_process must floor it to |MRES|.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.retry.rdbd = 0.0;
    rec.do_process();
    assert_eq!(rec.retry.rdbd, 1.0);
}

#[test]
fn test_retry_when_diff_equals_rdbd() {
    // C maybeRetry 1049: `fabs(diff) >= rdbd`.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.retry.rdbd = 0.5;
    rec.retry.rtry = 3;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5;

    rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
    assert_eq!(rec.retry.rcnt, 1);
}

#[test]
fn test_retry_when_diff_exceeds_rdbd() {
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.retry.rdbd = 0.5;
    rec.retry.rtry = 3;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.0; // diff == 1.0 > rdbd

    rec.check_completion();
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    assert!(
        rec.stat.mip.contains(MipFlags::RETRY),
        "retry marked in MIP"
    );
    assert_eq!(rec.retry.rcnt, 1);
}

// --- raw fields are DBF_LONG (motorRecord.dbd), not 64-bit ---

#[test]
fn test_rval_put_takes_the_c_long_conversion() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.set = 1; // SET mode: RVAL write redefines, no move
    // dbPut DOUBLE->LONG is the x86 (epicsInt32) cast: overflow is INT_MIN.
    rec.put_field("RVAL", EpicsValue::Double(3.0e9)).unwrap();
    assert_eq!(rec.pos.rval, i32::MIN);
    // An integer request narrows by truncation, as putInt64Long does.
    rec.put_field("RVAL", EpicsValue::Int64(3_000_000_000))
        .unwrap();
    assert_eq!(rec.pos.rval, 3_000_000_000_u32 as i32);
    assert_eq!(rec.get_field("RVAL"), Some(EpicsValue::Long(rec.pos.rval)));
}

// devMotorAsyn.c:452/459/469 is a direct `(epicsInt32)floor(..)`: out of
// range is INT_MIN on x86, not a 64-bit truncation. One case per arm.
fn overflowed(
    mres: f64,
    eres: f64,
    status: asyn_rs::interfaces::motor::MotorStatus,
) -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = mres;
    rec.conv.eres = eres;
    rec.process_motor_info(&status);
    rec
}

#[test]
fn test_rmp_overflows_to_int_min() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let rec = overflowed(
        1.0,
        0.0,
        MotorStatus::default().with_position(5_000_000_000.0),
    );
    assert_eq!(rec.pos.rmp, i32::MIN);
    assert_eq!(rec.pos.rrbv, i32::MIN);
    assert!(matches!(
        rec.get_field("RMP"),
        Some(EpicsValue::Long(i32::MIN))
    ));
}

#[test]
fn test_rep_eres_arm_overflows_to_int_min() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let rec = overflowed(
        1.0,
        1.0,
        MotorStatus::default().with_encoder_position(5_000_000_000.0),
    );
    assert_eq!(rec.pos.rep, i32::MIN);
    assert!(matches!(
        rec.get_field("REP"),
        Some(EpicsValue::Long(i32::MIN))
    ));
}

#[test]
fn test_rep_mres_fallback_arm_overflows_to_int_min() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let rec = overflowed(
        1.0,
        0.0,
        MotorStatus::default().with_encoder_position(5_000_000_000.0),
    );
    assert_eq!(rec.pos.rep, i32::MIN);
}

#[test]
fn test_rvel_overflows_to_int_min() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let rec = overflowed(
        1.0,
        0.0,
        MotorStatus::default().with_velocity(-2_500_000_000.0),
    );
    assert_eq!(rec.stat.rvel, i32::MIN);
    assert!(matches!(
        rec.get_field("RVEL"),
        Some(EpicsValue::Long(i32::MIN))
    ));
}

#[test]
fn test_rval_put_accepts_legacy_long() {
    // Older 32-bit clients may still send Long; it must be accepted.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.set = 1;
    rec.put_field("RVAL", EpicsValue::Long(12345)).unwrap();
    assert_eq!(rec.pos.rval, 12345);
}

// --- RA_PROBLEM does not trigger record-level stop (C: 95c0a4ca PR #109) ---

#[test]
fn test_ra_problem_does_not_emit_stop_command() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    // Motion in progress
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // Driver reports a problem mid-motion
    let status = MotorStatus {
        problem: true,
        moving: true,
        done: false,
        ..MotorStatus::default().with_position(10.0)
    };
    rec.process_motor_info(&status);
    assert!(rec.stat.msta.contains(MstaFlags::PROBLEM));

    let effects = rec.check_completion();
    // Record must NOT issue its own Stop — that is the driver's responsibility.
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "RA_PROBLEM must not trigger a record-issued STOP"
    );
}

#[test]
fn test_ra_problem_completes_normally_when_driver_done() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);

    // Driver finished but flags a problem — record still finalizes, no STOP.
    let status = MotorStatus {
        problem: true,
        moving: false,
        done: true,
        ..MotorStatus::default().with_position(10.0)
    };
    rec.process_motor_info(&status);
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
}

// --- Acceleration wire model: EGU/sec² (C: accEGUfromVelo) ---

#[test]
fn test_move_accel_is_egu_per_sec_squared() {
    // VELO=10, VBAS=0, ACCL=2 → accel = (10-0)/2 = 5 EGU/s²
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    assert_eq!(accel, Some(5.0));
}

#[test]
fn test_move_accel_uses_accs_directly_when_accu_is_accs() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCS", EpicsValue::Double(7.0)).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(1)).unwrap(); // select ACCS as master
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    assert_eq!(accel, Some(7.0)); // ACCS used directly (already EGU/s²)
}

#[test]
fn test_move_accel_accu_accs_ignores_velo_vbas() {
    // C accEGUfromVelo: ACCU=Accs returns ACCS unconditionally — VELO/VBAS
    // do not enter the calculation.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("ACCS", EpicsValue::Double(4.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(99.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(50.0)).unwrap();
    // select ACCS as master (ACCS/VELO/VBAS puts do not change ACCU themselves)
    rec.put_field("ACCU", EpicsValue::Short(1)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(500.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    // ACCS is the master; the (VELO-VBAS)/ACCL path is not taken.
    assert_eq!(accel, Some(4.0));
}

#[test]
fn test_move_accel_velo_equals_vbas_fallback() {
    // VELO==VBAS: span==0 → fall back to VELO/ACCL (C: PR #75)
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VBAS", EpicsValue::Double(4.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(4.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    // VELO/ACCL = 4/2 = 2, not 0
    assert_eq!(accel, Some(2.0));
}

fn emitted_accel(effects: &crate::flags::ProcessEffects) -> Option<f64> {
    effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    })
}

#[test]
fn test_move_accel_zero_for_unconfigured_axis() {
    // VELO==VBAS==0 gives C's `accel <= 0`, which skips SET_ACCEL
    // (motorRecord.cc:2529); the poller moves on the stored acceleration.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let a = emitted_accel(&effects).expect("a move command must be emitted for a 50-unit move");
    assert_eq!(a, 0.0);
}

#[test]
fn test_accs_cascade_consistent_with_move_accel_under_vbas_unsupported() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // A VBAS-unsupported axis: the ACCS field value and the driver-bound
    // acceleration must agree (both treat VBAS as 0).
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.process_motor_info(&MotorStatus {
        done: true,
        vbas_supported: false,
        ..Default::default()
    });
    rec.put_field("VBAS", EpicsValue::Double(6.0)).unwrap(); // would skew accs if used raw
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCL.0))
        .unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    // apply_accu_cascade derived ACCS using effective VBAS (0): (10-0)/2 = 5
    assert!((rec.vel().accs - 5.0).abs() < 1e-12);
    // The driver-bound acceleration (ACCU=Accl path) must yield the same.
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(emitted_accel(&effects), Some(5.0));
}

#[test]
fn test_move_accel_vbas_unsupported_treats_vbas_as_zero() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // Driver advertises VBAS unsupported: accel math ignores VBAS.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.process_motor_info(&MotorStatus {
        done: true,
        vbas_supported: false,
        ..Default::default()
    });
    rec.put_field("VBAS", EpicsValue::Double(6.0)).unwrap(); // would skew accel
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        MotorCommand::MoveRelative { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    // VBAS treated as 0: (10-0)/2 = 5, not (10-6)/2 = 2
    assert_eq!(accel, Some(5.0));
}

// --- VBAS not supported (issue #76, unmerged PR #80/#81) ---

/// C never sets MSTA bit 15, so the flag stays off the field.
#[test]
fn test_vbas_unsupported_kept_off_msta() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    let status = MotorStatus {
        vbas_supported: false,
        ..Default::default()
    };
    rec.process_motor_info(&status);
    assert!(rec.stat.vbas_unsupported);
    assert_eq!(rec.stat.msta.bits() & 0x8000, 0);
}

#[test]
fn test_vbas_unsupported_clear_by_default() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    let status = MotorStatus::default(); // vbas_supported defaults to true
    rec.process_motor_info(&status);
    assert!(!rec.stat.vbas_unsupported);
}

// Position-compare output (PCO) tests were removed with the framework PCO
// surface: the C base-class PCO change (05b25c1d, motor PR #248) is an open,
// unmerged PR, so PCO is driver-private (see asyn-rs interfaces/motor.rs).

// --- RVEL raw velocity (C: motorRecord.dbd DBF_LONG, devMotorAsyn) ---

#[test]
fn test_rvel_is_floored_raw_velocity() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    let status = MotorStatus::default().with_velocity(3.7);
    rec.process_motor_info(&status);
    // C devMotorAsyn: rvel = floor(raw velocity); mres=1 → floor(3.7)
    assert_eq!(rec.get_field("RVEL"), Some(EpicsValue::Long(3)));
}

#[test]
fn test_rvel_is_the_floored_driver_velocity() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C devMotorAsyn.c:469-474 fills RVEL with the floored steps/s the
    // controller reports.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    let status = MotorStatus::default().with_velocity(2500.0);
    rec.process_motor_info(&status);
    assert_eq!(
        rec.get_field("RVEL"),
        Some(EpicsValue::Long(2500)),
        "steps/s pass through"
    );

    // Negative raw velocity keeps C's floor() semantics.
    let status = MotorStatus::default().with_velocity(-1.5);
    rec.process_motor_info(&status);
    assert_eq!(
        rec.get_field("RVEL"),
        Some(EpicsValue::Long(-2)),
        "floor(-1.5) = -2, matching C floor()"
    );
}

#[test]
fn test_rvel_is_independent_of_velo_setpoint() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap(); // setpoint
    let status = MotorStatus::default().with_velocity(7.0);
    rec.process_motor_info(&status);
    // VELO setpoint and RVEL raw velocity are separate values
    assert_eq!(rec.get_field("VELO"), Some(EpicsValue::Double(10.0)));
    assert_eq!(rec.get_field("RVEL"), Some(EpicsValue::Long(7)));
}

// --- ACCL safety when VELO==VBAS (C: b201e40e PR #75) ---

#[test]
fn test_accl_stays_positive_when_velo_equals_vbas() {
    // C: accEGUfromVelo(velo, vbas, accl) would emit 0 if velo==vbas.
    // motor-rs sends ACCL (sec) directly, so the floor enforced by the
    // ACCL put handler keeps the driver-bound value > 0.
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(5.0)).unwrap(); // VELO == VBAS
    // ACCL is whatever the user wrote (default 0.2); never derived to 0
    assert!(rec.vel().accl > 0.0);
    // Put ACCL=0 should be clamped to 0.1
    rec.put_field("ACCL", EpicsValue::Double(0.0)).unwrap();
    assert!(rec.vel().accl > 0.0);
    assert!((rec.vel().accl - 0.1).abs() < 1e-12);
}

#[test]
fn test_accu_cascade_recomputes_slave_with_full_velo_when_velo_equals_vbas() {
    // C updateACCL_ACCSfromVELO (motorRecord.cc:523-546): at velo <= vbas the
    // numerator is the full velo (not the span), and the slave is STILL
    // recomputed/posted — it is not left at its stale value.
    let mut rec = MotorRecord::new();
    // The accel cross-calcs are C special() — runtime semantics, so init first
    // (a load leaves ACCL/ACCS raw; see motor_sync_speed_at_init).
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("ACCU", EpicsValue::Short(AccsUsed::ACCL.0))
        .unwrap();
    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    // The VBAS raise clamps VELO up to 5 after its cascade, which leaves
    // the slave stale.
    rec.put_field("VBAS", EpicsValue::Double(5.0)).unwrap();
    assert_ne!(rec.vel().accs, 2.5);
    rec.put_field("VELO", EpicsValue::Double(5.0)).unwrap();
    // velo == vbas → numerator = velo = 5.0; ACCS = 5.0 / 2.0 = 2.5
    assert!(
        (rec.vel().accs - 2.5).abs() < 1e-12,
        "ACCS={}",
        rec.vel().accs
    );
}

// --- Home ignores soft limit error (C: dbcf4bc2 2011-10, 85511023 2013-06) ---

#[test]
fn test_home_proceeds_when_position_outside_soft_limits() {
    // C: home must not be blocked by soft-limit error; the home seek may
    // move the axis back inside the window.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    // Position outside soft window
    rec.pos.val = 15.0;
    rec.pos.dval = 15.0;
    rec.ctrl.homf = 1;
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "home command should still be emitted past soft limits"
    );
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));
}

#[test]
fn test_home_reverse_proceeds_below_low_soft_limit() {
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.val = -15.0;
    rec.pos.dval = -15.0;
    rec.ctrl.homr = 1;
    let effects = rec.plan_motion(CommandSource::Homr);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. }))
    );
}

// --- SPMG=Go resumes a latched jog button (C motorSPMG_Go) ---

#[test]
fn test_spmg_go_resumes_latched_jog() {
    let mut rec = MotorRecord::new();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    // Jog button latched while paused.
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
        )),
        "SPMG=Go must resume the latched forward jog"
    );
}

#[test]
fn test_spmg_go_without_jog_replans_to_dval() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.dval = 50.0;
    rec.pos.drbv = 0.0;
    rec.internal.lspg = SpmgMode::PAUSE;
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    // No jog latched → replan toward DVAL.
    assert!(effects.commands.iter().any(|c| matches!(
        c,
        MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
    )));
}

// --- JOGF + JOGR latched on an idle record: C 2106 jogs forward whichever
// was written (a C defect); the written button wins (epics-modules/motor
// #170) ---

#[test]
fn test_jogr_command_clears_latched_jogf() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    // Both buttons latched (the ambiguous state #170 addresses)
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    // Latest command is JOGR
    let effects = rec.plan_motion(CommandSource::Jogr);
    assert!(rec.ctrl.jogf == 0, "JOGR command must clear latched JOGF");
    // Reverse jog issued
    assert!(effects.commands.iter().any(|c| matches!(
        c,
        MotorCommand::MoveVelocity { velocity, .. } if *velocity < 0.0
    )));
}

#[test]
fn test_jogf_command_clears_latched_jogr() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(rec.ctrl.jogr == 0, "JOGF command must clear latched JOGR");
    assert!(effects.commands.iter().any(|c| matches!(
        c,
        MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
    )));
}

// --- LVIO jog rejection (C: 9e5b5432 PR #99) ---

#[test]
fn test_forward_jog_at_high_limit_is_rejected_and_clears_button() {
    // C 2087: refuse when val > hlm - jvel — one JVEL of decel margin.
    let mut rec = MotorRecord::new();
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = 9.5; // inside the limit but within the JVEL window
    rec.pos.dval = 9.5;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "forward jog inside the JVEL window should not emit MoveVelocity"
    );
    assert!(rec.ctrl.jogf == 0, "JOGF button cleared");
    assert!(rec.limits.lvio != 0);
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn test_reverse_jog_at_low_limit_is_rejected_and_clears_button() {
    // C 2088: refuse when val < llm + jvel.
    let mut rec = MotorRecord::new();
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = -9.5;
    rec.pos.dval = -9.5;
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogr);
    assert!(rec.ctrl.jogr == 0);
    assert!(rec.limits.lvio != 0);
}

#[test]
fn test_jog_soft_limit_uses_user_frame_with_dir_neg() {
    // C: d52fe5ee — jog soft-limit check is in user coordinates. With
    // DIR=Neg the user frame still has JOGF = user-positive, so a forward
    // jog at the user high limit is rejected regardless of DIR.
    let mut rec = MotorRecord::new();
    rec.conv.dir = MotorDir::NEG;
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = 10.0; // at user high limit
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(
        rec.ctrl.jogf == 0,
        "forward jog at user HLM rejected under DIR=Neg"
    );
    assert!(rec.limits.lvio != 0);
}

#[test]
fn test_reverse_jog_at_high_limit_is_allowed() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.val = 10.0; // at high limit
    rec.pos.dval = 10.0;
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogr);
    // Reverse jog back inside the window should proceed
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "reverse jog inside soft window should emit MoveVelocity"
    );
}

// --- Driver-initiated stop clears motion buttons (C: 9c8a8e8c PR #56) ---

#[test]
fn test_jog_finalize_clears_jog_button_when_driver_stops() {
    // MIP_JOGF, jogf still latched, driver reports done — record must
    // clear ctrl.jogf so the next process pass does not re-issue the jog.
    let mut rec = jogging();
    rec.retry.bdst = 0.0; // no jog backlash
    assert_eq!(rec.stat.mip, MipFlags::JOGF);

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion();

    assert_eq!(rec.stat.dmov, 1);
    assert!(
        rec.ctrl.jogf == 0,
        "JOGF button should clear on driver stop"
    );
}

#[test]
fn test_stop_field_during_active_jog_does_not_resume_jog() {
    // STOP field pressed while a jog is actively running: the axis must
    // finalize to Idle, NOT replay the jog. An active jog leaves MIP=JOGF;
    // the STOP replaces it with MIP_STOP (C 1905). The check_completion
    // STOP branch must only resume a *queued* request
    // (internal.queued_motion), which is absent here.
    let mut rec = jogging();
    rec.retry.bdst = 0.0;
    assert_eq!(rec.stat.mip, MipFlags::JOGF);

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Stop);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    // Driver reports done → check_completion must finalize, not re-jog.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert_eq!(rec.stat.dmov, 1, "must finalize, not resume jog");
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "STOP on an active jog must not re-issue MoveVelocity"
    );
}

#[test]
fn test_jog_started_while_moving_only_stops() {
    // C 2106-2116: a jog request reaching do_work while the axis still
    // moves sets mip = JOGF|STOP and sends STOP_AXIS. At the stop
    // completion postProcess re-fires only a home (856-891); maybeRetry's
    // close-enough clears mip (1088) and the consumed MIP_JOG_REQ (2106)
    // starts nothing. The axis rests with JOGF latched.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    // A move is in progress.
    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.movn = 1;

    // Jog queued behind a stop.
    let effects = queue_jog_behind_pause_stop(&mut rec);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );

    // The completion gate is MOVN (C 1301/1345), which the poll
    // recomputes from the status.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        effects.commands
    );
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert!(rec.stat.dmov != 0);
    assert!(rec.ctrl.jogf != 0, "JOGF stays latched");
}

#[test]
fn test_homing_finalize_clears_home_button() {
    let mut rec = MotorRecord::new();
    rec.ctrl.homf = 1;
    rec.stat.mip.insert(MipFlags::HOMF);
    rec.stat.dmov = 0;
    rec.internal.pp = 1;

    rec.stat.msta = MstaFlags::DONE;
    rec.check_completion();

    assert_eq!(rec.stat.dmov, 1);
    assert!(
        rec.ctrl.homf == 0,
        "HOMF button should clear on driver done"
    );
}

// --- VAL/HOMF endless loop fix (C: 0aaf02d7 2025-02 PR #224) ---

#[test]
fn test_val_write_clears_homf_during_homing() {
    let mut rec = MotorRecord::new();
    rec.ctrl.homf = 1;
    rec.stat.mip.insert(MipFlags::HOMF);

    rec.internal.pp = 1;
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.ctrl.homf != 0, "the home is still running");
    let e = rec.check_completion();

    assert!(rec.ctrl.homf == 0);
    assert!(rec.ctrl.homr == 0);
    assert!(starts_a_move(&e), "{:?}", e.commands);
}

#[test]
fn test_dval_write_clears_homr_during_reverse_homing() {
    let mut rec = MotorRecord::new();
    rec.ctrl.homr = 1;
    rec.stat.mip.insert(MipFlags::HOMR);

    rec.internal.pp = 1;
    rec.put_field("DVAL", EpicsValue::Double(5.0)).unwrap();
    rec.plan_motion(CommandSource::Dval);
    assert!(rec.ctrl.homr != 0, "the home is still running");
    let e = rec.check_completion();

    assert!(rec.ctrl.homr == 0);
    assert!(starts_a_move(&e), "{:?}", e.commands);
}

#[test]
fn test_val_write_does_not_clear_buttons_when_not_homing() {
    // If a regular move is in progress, VAL retarget shouldn't touch HOMF/HOMR.
    let mut rec = MotorRecord::new();
    rec.stat.mip.insert(MipFlags::MOVE);
    rec.ctrl.homf = 0;
    rec.ctrl.homr = 0;

    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    // Buttons stay at default; nothing surprising
    assert!(rec.ctrl.homf == 0);
    assert!(rec.ctrl.homr == 0);
}

#[test]
fn test_urip_skipped_at_init_readback_applied_on_poll() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // R41 / C process_motor_info(pmr, initcall): the URIP RDBL scaling is
    // gated `else if (urip==Yes && initcall==false)` (motorRecord.cc:3682),
    // so the init readback seeds RRBV/DRBV from the MOTOR position, not the
    // external readback link. Subsequent runtime polls (initcall=false) DO
    // apply the link. An earlier Rust gate on `self.initialized` never
    // skipped the init readback because `determine_event` flips it true
    // before dispatching Startup.
    let status = MotorStatus {
        // motor dial position
        done: true,
        moving: false,
        ..MotorStatus::default().with_position(3.0)
    };

    // Init readback: URIP suppressed, DRBV adopts the motor position (3.0).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rres = 1.0;
    rec.conv.rdbl_value = Some(7.0); // external link disagrees with the motor
    rec.initial_readback(&status);
    assert_eq!(rec.pos.rrbv, 3, "init readback adopts the motor position");
    assert_eq!(rec.pos.drbv, 3.0, "init DRBV from motor position, not RDBL");

    // A runtime poll on the same record DOES apply the URIP link (7.0).
    rec.process_motor_info(&status);
    assert_eq!(rec.pos.rrbv, 7, "runtime poll applies the URIP RDBL link");
    assert_eq!(rec.pos.drbv, 7.0, "runtime DRBV from the external link");
}

// --- URIP RDBL error (C: db5da2f0 2017-05, 7493d50b 2018-04) ---

#[test]
fn test_urip_rdbl_error_blocks_new_move() {
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.set_rdbl_error(true);
    rec.pos.val = 0.0;

    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    // No move commands emitted, motor stays Idle
    assert!(effects.commands.is_empty());
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn test_urip_rdbl_error_refuses_in_flight_retarget_without_stop() {
    // C move-block gate (2418-2453): a target write with the RDBL link
    // down is refused and rolled back to the lasts — the put pass
    // itself sends nothing. Halting the axis is owned by the poll-time
    // read failure (3687-3697), exercised below and in the
    // _on_the_next_callback test.
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.set_rdbl_error(false); // start healthy
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // RDBL link errors; a new target arrives.
    rec.set_rdbl_error(true);
    rec.put_field("VAL", EpicsValue::Double(20.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "refusal sends no command");
    assert_eq!(
        rec.pos.val, 10.0,
        "refused target rolls back to the in-flight target (C 2436)"
    );
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // The next poll pass stops the axis (C 3691-3697).
    rec.process_motor_info(&status_at(5.0, true));
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
}

#[test]
fn test_urip_rdbl_error_jog_and_home_dispatch_normally() {
    // C 7493d50b changelog: the refusal is "sans Home search or Jog" —
    // the home (2010) and jog (2078) sections run before the
    // move-block rtnstat gate (2418-2453), so both dispatch with the
    // readback link down.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.urip = 1;
    rec.set_rdbl_error(true);
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "jog dispatches with the RDBL link down"
    );

    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.set_rdbl_error(true);
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "home dispatches with the RDBL link down"
    );
}

#[test]
fn test_urip_rdbl_error_set_mode_write_escapes_refusal() {
    // C SET branches (2207, 2257-2262) return before the rtnstat gate:
    // a SET-mode redefinition proceeds with the RDBL link down and is
    // not rolled back.
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.set_rdbl_error(true);
    rec.conv.set = 1;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("DVAL", EpicsValue::Double(5.0)).unwrap();
    rec.plan_motion(CommandSource::Dval);
    assert_eq!(rec.pos.dval, 5.0, "SET-mode write not rolled back");
}

#[test]
fn test_urip_rdbl_error_stops_in_flight_on_the_next_callback() {
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // RDBL fails mid-motion: the next callback stops the axis.
    rec.set_rdbl_error(true);
    rec.process_motor_info(&status_at(5.0, true));
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
}

#[test]
fn test_urip_rdbl_error_stop_completes_without_a_retry() {
    // C 3695 sets stop = 1, which do_work's stop block consumes: pp
    // TRUE and mip = MIP_STOP wholesale (1890-1907). The completion's
    // postProcess leaves MIP_DONE, so the retry test runs no maybeRetry.
    // C takes the last good readback as the target, here VAL waits for the
    // next one.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rres = 1.0;
    rec.retry.rtry = 3;
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.conv.rdbl_value = Some(2.0);
    rec.process_motor_info(&status_at(2.0, true));
    rec.check_completion();
    rec.set_rdbl_error(true);
    rec.process_motor_info(&status_at(3.0, true));
    rec.check_completion();
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    rec.process_motor_info(&status_at(4.0, false));
    let effects = rec.check_completion();
    assert!(
        !effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
        )),
        "{:?}",
        effects.commands
    );
    assert!(rec.stat.mip.is_empty());
    assert_eq!(rec.pos.dval, 10.0);

    rec.set_rdbl_error(false);
    rec.conv.rdbl_value = Some(4.0);
    rec.process_motor_info(&status_at(4.0, false));
    assert_eq!(rec.check_completion().commands, []);
    assert_eq!(rec.pos.dval, 4.0);
}

#[test]
fn test_urip_rdbl_error_leaves_the_readback_untouched() {
    // C 3687-3697: a failed dbGetLink sets neither RRBV nor DRBV; RBV and
    // DIFF follow the kept DRBV (3717, 3764).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rres = 1.0;
    rec.initial_readback(&status_at(3.0, false));
    rec.set_rdbl_error(true);
    rec.process_motor_info(&status_at(5.0, false));
    assert_eq!((rec.pos.rrbv, rec.pos.drbv, rec.pos.rbv), (3, 3.0, 3.0));

    rec.set_rdbl_error(false);
    rec.conv.rdbl_value = Some(7.0);
    rec.process_motor_info(&status_at(5.0, false));
    assert_eq!((rec.pos.rrbv, rec.pos.drbv), (7, 7.0));
    rec.set_rdbl_error(true);
    rec.conv.mres = 0.5;
    rec.process_motor_info(&status_at(9.0, false));
    assert_eq!((rec.pos.rrbv, rec.pos.drbv), (7, 7.0));
}

#[test]
fn test_urip_scales_rdbl_by_an_unset_rres() {
    // C 3701: rrbv = NINT(rdbl * rres / mres), and the dbd gives RRES no
    // initial(), so an unset RRES reads back 0.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rdbl_value = Some(7.0);
    rec.process_motor_info(&status_at(5.0, false));
    assert_eq!((rec.pos.rrbv, rec.pos.drbv), (0, 0.0));
}

#[test]
fn test_urip_rdbl_error_does_not_affect_ueip_path() {
    // When URIP=No, RDBL error flag is irrelevant.
    let mut rec = MotorRecord::new();
    rec.conv.urip = 0;
    rec.set_rdbl_error(true);
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(!effects.commands.is_empty()); // move proceeds
}

#[test]
fn test_urip_rdbl_error_stop_clears_latched_buttons() {
    // C 3694-3695: the failed-RDBL stop runs clear_buttons() before
    // setting stop=1, releasing any held jog/home button so the halted
    // axis is not re-commanded on the next pass.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.urip = 1;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert_eq!(rec.stat.dmov, 0);

    rec.set_rdbl_error(true);
    rec.process_motor_info(&status_at(5.0, true));
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. }))
    );
    assert!(rec.ctrl.jogf == 0, "JOGF released by the error stop");
}

fn sends_stop(actions: &crate::device_state::DeviceActions) -> bool {
    actions
        .commands
        .iter()
        .any(|c| matches!(c, MotorCommand::Stop { .. }))
}

fn starts_a_move(effects: &ProcessEffects) -> bool {
    effects.commands.iter().any(|c| {
        matches!(
            c,
            MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
        )
    })
}

fn sends_move(actions: &crate::device_state::DeviceActions) -> bool {
    actions.commands.iter().any(|c| {
        matches!(
            c,
            MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
        )
    })
}

#[test]
fn test_urip_rdbl_error_stops_an_external_move() {
    // C process_motor_info (3687-3697) flags the stop on `mip != MIP_DONE`
    // before process() marks the move external (1316-1321): the first
    // moving callback only marks MIP_EXTERNAL, the second stops the axis
    // through do_work's stop block (1874-1907).
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    let state = live_axis(&mut rec);
    rec.set_rdbl_error(true);
    let first = live_pass(&mut rec, &state, Some(status_at(3.0, true)));
    assert!(!sends_stop(&first), "{:?}", first.commands);
    assert_eq!(rec.stat.mip, MipFlags::EXTERNAL);

    let second = live_pass(&mut rec, &state, Some(status_at(4.0, true)));
    assert!(sends_stop(&second), "{:?}", second.commands);
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert_eq!(rec.get_field("STOP"), Some(EpicsValue::Short(0)));
}

#[test]
fn test_urip_rdbl_error_on_an_idle_record_stops_nothing() {
    // C 3691: no stop at `mip == MIP_DONE`.
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    let state = live_axis(&mut rec);
    rec.set_rdbl_error(true);
    let pass = live_pass(&mut rec, &state, Some(status_at(3.0, false)));
    assert!(!sends_stop(&pass), "{:?}", pass.commands);
    assert_eq!(rec.get_field("STOP"), Some(EpicsValue::Short(0)));
}

#[test]
fn test_urip_rdbl_error_first_seen_at_the_stopped_callback_completes() {
    // C runs the stopped block before do_work: DMOV goes TRUE (1351) and
    // maybeRetry ends or arms the move (1427-1430), then do_work's stop
    // block (1874-1888) sends STOP_AXIS, and a MIP_RETRY becomes
    // MIP_DONE with DMOV TRUE. Nothing is re-dispatched.
    for (stop_at, rcnt) in [(10.0, 0), (4.0, 1)] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.conv.urip = 1;
        rec.conv.rres = 1.0;
        rec.retry.rtry = 3;
        let state = live_axis(&mut rec);
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
        live_pass(&mut rec, &state, None);
        rec.conv.rdbl_value = Some(5.0);
        live_pass(&mut rec, &state, Some(status_at(5.0, true)));
        rec.conv.rdbl_value = Some(stop_at);
        live_pass(&mut rec, &state, Some(status_at(stop_at, true)));

        rec.set_rdbl_error(true);
        let done = live_pass(&mut rec, &state, Some(status_at(stop_at, false)));
        assert!(sends_stop(&done), "at {stop_at}: {:?}", done.commands);
        assert!(!sends_move(&done), "at {stop_at}: {:?}", done.commands);
        assert!(rec.stat.dmov != 0, "at {stop_at}");
        assert!(rec.stat.mip.is_empty(), "at {stop_at}: {:?}", rec.stat.mip);
        assert_eq!(rec.retry.rcnt, rcnt, "at {stop_at}");
        assert_eq!(rec.get_field("STOP"), Some(EpicsValue::Short(0)));
    }
}

#[test]
fn test_urip_rdbl_error_at_the_stopped_callback_gives_up_a_parked_target() {
    // C sets STOP for the unread link (3695), and its next pass still moves to
    // the parked target (1384-1398, 1874-1888).
    let mut rec = MotorRecord::new();
    rec.conv.urip = 1;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(3.0, true)));
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    live_pass(&mut rec, &state, None);

    rec.set_rdbl_error(true);
    let done = live_pass(&mut rec, &state, Some(status_at(10.0, false)));
    assert!(sends_stop(&done), "{:?}", done.commands);
    assert!(!sends_move(&done), "{:?}", done.commands);
    assert!(rec.stat.dmov != 0);
    assert!(rec.stat.mip.is_empty(), "{:?}", rec.stat.mip);

    rec.set_rdbl_error(false);
    let replay = live_pass(&mut rec, &state, Some(status_at(10.0, false)));
    assert!(replay.commands.is_empty(), "{:?}", replay.commands);
    assert_eq!((rec.pos.val, rec.stat.dmov), (10.0, 1));
}

#[test]
fn test_urip_rdbl_error_at_the_dly_arming_callback_stops_after_the_delay() {
    // C 1441-1455 leaves the arming callback through process_exit, so the
    // stop flagged by its process_motor_info stays latent in STOP until
    // the post-delay callback reaches do_work.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rres = 1.0;
    rec.timing.dly = 0.5;
    let state = live_axis(&mut rec);
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    live_pass(&mut rec, &state, None);
    rec.conv.rdbl_value = Some(10.0);
    live_pass(&mut rec, &state, Some(status_at(10.0, true)));

    rec.set_rdbl_error(true);
    let armed = live_pass(&mut rec, &state, Some(status_at(10.0, false)));
    assert!(!sends_stop(&armed), "{:?}", armed.commands);
    let delay = armed.schedule_delay.expect("C 1441-1453: DLY armed");
    assert_eq!(rec.get_field("STOP"), Some(EpicsValue::Short(1)));

    state.lock().unwrap().expired_delay_id = Some(delay.id);
    live_pass(&mut rec, &state, None);
    let done = live_pass(&mut rec, &state, Some(status_at(10.0, false)));
    assert!(sends_stop(&done), "{:?}", done.commands);
    assert!(rec.stat.dmov != 0);
    assert!(rec.stat.mip.is_empty(), "{:?}", rec.stat.mip);
    assert_eq!(rec.get_field("STOP"), Some(EpicsValue::Short(0)));
}

/// C 3687-3698 goes by dbGetLink's status; an empty link succeeds with
/// nothing read.
#[test]
fn an_rdbl_read_sets_or_clears_rdbl_error() {
    use epics_base_rs::server::record::LinkRead;
    let mut rec = MotorRecord::new();
    for (read, error, value) in [
        (LinkRead::Value(EpicsValue::Double(3.0)), false, Some(3.0)),
        (LinkRead::Failed, true, Some(3.0)),
        (LinkRead::Succeeded, false, Some(3.0)),
    ] {
        let _ = rec.link_read_result("RDBL", read);
        assert_eq!(rec.conv.rdbl_error, error);
        assert_eq!(rec.conv.rdbl_value, value);
    }
}

// --- MIP_EXTERNAL (C: ea063f5f, 2008-04) ---

#[test]
fn test_external_move_detected_when_driver_moves_while_idle() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    // Record sits Idle, DMOV=true
    assert!(rec.stat.dmov != 0);

    let status = MotorStatus {
        moving: true,
        msta_moving: true,
        done: false,
        direction: true,
        high_limit: false,
        low_limit: false,
        home: false,
        encoder_home: false,
        homed: false,
        powered: true,
        problem: false,
        slip: false,
        slip_stall: false,
        comms_error: false,
        gain_support: true,
        has_encoder: false,
        vbas_supported: true,
        ..MotorStatus::default()
            .with_position(5.0)
            .with_encoder_position(5.0)
            .with_velocity(0.0)
    };
    rec.process_motor_info(&status);

    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
    assert!(rec.stat.dmov == 0);
}

fn encoder_status(
    motor: f64,
    encoder: f64,
    moving: bool,
) -> asyn_rs::interfaces::motor::MotorStatus {
    asyn_rs::interfaces::motor::MotorStatus {
        done: !moving,
        moving,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(motor)
            .with_encoder_position(encoder)
    }
}

/// A move whose retry is over RDBD but under it in whole steps, so the move
/// block ends the motion instead (C 2329-2343): the axis is then idle.
fn retried_under_rdbd_in_steps() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.conv.eres = 0.003;
    rec.conv.ueip = 1;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = 3;
    rec.retry.rdbd = 0.025;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.004;
    rec.pos.val = 50.004;
    let moves = |e: &ProcessEffects| {
        e.commands.iter().any(|c| {
            matches!(
                c,
                MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
            )
        })
    };
    assert!(moves(&rec.plan_motion(CommandSource::Val)));
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        2500.0, 8333.0, true,
    )));
    rec.do_process();
    // DRBV 49.977: 0.027 off, over RDBD, but 2 steps against RDBD's 3.
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4998.0, 16659.0, false,
    )));
    assert!(!moves(&rec.do_process()));
    assert_eq!(rec.retry.rcnt, 1);
    assert_eq!(rec.stat.dmov, 1);
    assert!(rec.stat.mip.is_empty());
    rec
}

#[test]
fn test_external_move_detected_after_a_retry_too_small_to_dispatch() {
    // C 1316-1321.
    let mut rec = retried_under_rdbd_in_steps();
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4990.0, 16630.0, true,
    )));
    rec.do_process();
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
    assert_eq!(rec.stat.dmov, 0);
}

#[test]
fn test_external_move_after_a_retry_too_small_to_dispatch_ends_where_it_stopped() {
    // C 1382-1402: the external move armed pp, so its stop syncs the drive
    // fields to the readback before maybeRetry, which then has no error.
    let mut rec = retried_under_rdbd_in_steps();
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4990.0, 16630.0, true,
    )));
    rec.do_process();
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4900.0, 16333.0, false,
    )));
    let e = rec.do_process();
    assert!(
        !e.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. }
        )),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.stat.dmov, 1);
    assert!(rec.stat.mip.is_empty());
    assert_eq!(rec.pos.dval, rec.pos.drbv);
}

#[test]
fn test_sync_applies_after_a_retry_too_small_to_dispatch() {
    // C 2540: SYNC needs only MIP_DONE.
    let mut rec = retried_under_rdbd_in_steps();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.pos.val, rec.pos.rbv);
}

#[test]
fn test_external_move_idempotent_on_repeat_poll() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    let status = MotorStatus {
        moving: true,
        msta_moving: true,
        done: false,
        direction: true,
        high_limit: false,
        low_limit: false,
        home: false,
        encoder_home: false,
        homed: false,
        powered: true,
        problem: false,
        slip: false,
        slip_stall: false,
        comms_error: false,
        gain_support: true,
        has_encoder: false,
        vbas_supported: true,
        ..MotorStatus::default()
            .with_position(5.0)
            .with_encoder_position(5.0)
            .with_velocity(0.0)
    };
    rec.process_motor_info(&status);
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
    // Second poll while still moving must not re-trigger external flagging
    // (the !mip.contains(EXTERNAL) guard makes it idempotent).
    rec.process_motor_info(&status);
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
}

#[test]
fn test_external_move_arms_pp() {
    // C process 1316-1321: the callback that finds a done record moving
    // marks MIP_EXTERNAL and arms pp in the same block.
    let mut rec = MotorRecord::new();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(3.0, true)));
    rec.do_process();
    assert_eq!(rec.stat.mip, MipFlags::EXTERNAL);
    assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(1)));
}

/// A mailbox-wired, anchored record: its passes read statuses and delay
/// expiries from the returned state, and its puts are database puts, as in
/// the IOC.
fn live_axis(rec: &mut MotorRecord) -> crate::device_state::SharedDeviceState {
    rec.init_record(1).unwrap();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(rec, &state);
    state
}

/// Post `status` (if any) to the mailbox, run the pass, and take what it sent.
fn live_pass(
    rec: &mut MotorRecord,
    state: &crate::device_state::SharedDeviceState,
    status: Option<asyn_rs::interfaces::motor::MotorStatus>,
) -> crate::device_state::DeviceActions {
    if let Some(status) = status {
        let mut ds = state.lock().unwrap();
        let seq = ds.latest_status.as_ref().map_or(1, |s| s.seq + 1);
        ds.latest_status = Some(crate::device_state::StampedStatus { seq, status });
    }
    rec.process().unwrap();
    let _ = rec.after_outputs();
    state
        .lock()
        .unwrap()
        .pending_actions
        .take()
        .unwrap_or_default()
}

#[test]
fn test_external_move_that_ends_normally_completes_through_pp() {
    // C 1382-1440: the stopped callback's pp pass runs postProcess
    // (VAL/DVAL/RVAL <- readback, pp FALSE). MIP_EXTERNAL survives it, so
    // the retry test waits out DLY and maybeRetry's close-enough branch
    // ends the move. A pass with no callback runs do_work only.
    for dly in [0.0, 0.5] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.timing.dly = dly;
        let state = live_axis(&mut rec);
        live_pass(&mut rec, &state, Some(status_at(3.0, true)));
        live_pass(&mut rec, &state, None);
        assert_eq!(rec.stat.mip, MipFlags::EXTERNAL, "dly {dly}");
        assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(1)), "dly {dly}");

        let done = live_pass(&mut rec, &state, Some(status_at(7.0, false)));
        assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(0)), "dly {dly}");
        assert_eq!(
            (rec.pos.val, rec.pos.dval, rec.pos.rval),
            (7.0, 7.0, 7),
            "dly {dly}"
        );
        if dly > 0.0 {
            let delay = done.schedule_delay.expect("C 1441-1455: DLY armed");
            assert!(rec.stat.dmov == 0, "DMOV waits out DLY");
            state.lock().unwrap().expired_delay_id = Some(delay.id);
            let ack = live_pass(&mut rec, &state, None);
            assert!(ack.commands.contains(&MotorCommand::Poll), "C 1416-1426");
            live_pass(&mut rec, &state, Some(status_at(7.0, false)));
        }
        assert!(rec.stat.dmov != 0, "dly {dly}");
        assert!(rec.stat.mip.is_empty(), "dly {dly}: {:?}", rec.stat.mip);
    }
}

#[test]
fn test_external_move_that_ends_on_a_limit_completes_through_pp() {
    // C 1367-1380: an external move stopped by the limit switch in CDIR
    // takes the LS-error update (pp TRUE, MIP_DONE, GET_INFO, DMOV held
    // FALSE); the GET_INFO callback's pp pass syncs to the limit without
    // waiting out DLY (1405-1409).
    for dly in [0.0, 0.5] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.timing.dly = dly;
        let state = live_axis(&mut rec);
        assert_eq!(rec.stat.cdir, 0);
        live_pass(&mut rec, &state, Some(status_at(-3.0, true)));
        assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(1)), "dly {dly}");
        let on_limit = asyn_rs::interfaces::motor::MotorStatus {
            low_limit: true,
            ..status_at(-9.0, true)
        };
        let ls = live_pass(&mut rec, &state, Some(on_limit.clone()));
        assert!(ls.commands.contains(&MotorCommand::Poll), "dly {dly}");
        assert!(rec.stat.dmov == 0, "dly {dly}");
        assert!(rec.stat.mip.is_empty(), "dly {dly}");
        assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(1)), "dly {dly}");

        let update = live_pass(&mut rec, &state, Some(on_limit));
        assert!(update.schedule_delay.is_none(), "dly {dly}");
        assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(0)), "dly {dly}");
        assert!(rec.stat.dmov != 0, "dly {dly}");
        assert_eq!((rec.pos.val, rec.pos.dval), (-9.0, -9.0), "dly {dly}");
    }
}

#[test]
fn test_move_replayed_from_the_external_pp_pass_completes_as_a_move() {
    // A VAL parked during the external move replays from its pp pass
    // (C 1384-1398) with pp consumed, so the replayed move completes like
    // any move: a short stop retries.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(3.0, true)));
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    assert_eq!(live_pass(&mut rec, &state, None).commands, []);

    let replay = live_pass(&mut rec, &state, Some(status_at(10.0, false)));
    assert!(
        replay
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == 50.0)),
        "{:?}",
        replay.commands
    );
    assert_eq!(rec.get_field("PP"), Some(EpicsValue::Short(0)));

    live_pass(&mut rec, &state, Some(status_at(20.0, true)));
    let retry = live_pass(&mut rec, &state, Some(status_at(40.0, false)));
    assert!(
        retry
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        retry.commands
    );
    assert!(rec.stat.mip.contains(MipFlags::RETRY), "{:?}", rec.stat.mip);
}

#[test]
fn test_home_during_an_external_move_stops_and_queues() {
    // C do_work 2023-2033 keys on MOVN: a home requested while an external
    // move runs stops the axis, and the stop's postProcess syncs and
    // re-fires the home (827-891).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(3.0, true)));
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let stop = live_pass(&mut rec, &state, None);
    assert!(
        matches!(stop.commands[..], [MotorCommand::Stop { .. }]),
        "{:?}",
        stop.commands
    );
    assert_eq!(rec.stat.mip, MipFlags::HOMF | MipFlags::STOP);

    let home = live_pass(&mut rec, &state, Some(status_at(5.0, false)));
    assert!(
        home.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { forward: true, .. })),
        "{:?}",
        home.commands
    );
    assert_eq!(rec.pos.val, 5.0);
}

#[test]
fn test_parked_jog_request_survives_the_pp_pass_maybe_retry() {
    // C 1405-1440 after a SET-mode re-anchor's postProcess: with a jog
    // parked under Pause, mip = MIP_JOG_REQ is not MIP_DONE, so DLY <= 0
    // runs maybeRetry, whose close-enough branch clears MISS and keeps the
    // request (`mip &= MIP_JOG_REQ`, 1088). DMOV was already TRUE, so with
    // DLY > 0 there is no M_DMOV edge and nothing runs.
    for dly in [0.0, 0.5] {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
        rec.put_field("RTRY", EpicsValue::Short(1)).unwrap();
        rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
        rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
        let state = live_axis(&mut rec);
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
        live_pass(&mut rec, &state, None);
        for _ in 0..2 {
            live_pass(&mut rec, &state, Some(status_at(5.0, true)));
            live_pass(&mut rec, &state, Some(status_at(5.0, false)));
        }
        assert_eq!(rec.retry.miss, 1, "dly {dly}: gave up short");

        // The idle Pause stop's maybeRetry gives up again (MISS stays).
        rec.put_field("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0))
            .unwrap();
        live_pass(&mut rec, &state, None);
        live_pass(&mut rec, &state, Some(status_at(5.0, false)));
        assert_eq!(rec.retry.miss, 1, "dly {dly}");
        rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
        assert_eq!(live_pass(&mut rec, &state, None).commands, []);
        assert_eq!(rec.stat.mip, MipFlags::JOG_REQ, "dly {dly}");
        rec.timing.dly = dly;

        rec.put_field("SET", EpicsValue::Short(1)).unwrap();
        live_pass(&mut rec, &state, None);
        rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
        let reanchor = live_pass(&mut rec, &state, None);
        assert!(reanchor.commands.contains(&MotorCommand::Poll), "dly {dly}");
        let pp = live_pass(&mut rec, &state, Some(status_at(5.0, false)));
        assert!(pp.schedule_delay.is_none(), "dly {dly}");
        assert_eq!(rec.pos.dval, 2.5, "dly {dly}");
        assert_eq!(rec.retry.miss, i16::from(dly > 0.0), "dly {dly}");
        assert_eq!(rec.stat.mip, MipFlags::JOG_REQ, "dly {dly}");
        assert!(rec.stat.dmov != 0, "dly {dly}");
    }
}

#[test]
fn test_parked_jog_request_retries_on_an_idle_status_pass() {
    // C 1410-1440 on a stopped callback without pp: mip = MIP_JOG_REQ is
    // not MIP_DONE, so DLY <= 0 runs maybeRetry against DVAL. A readback
    // that drifted past RDBD arms MIP_RETRY over the request with DMOV
    // FALSE (1077-1080); under Pause do_work returns (2237), and Go
    // re-arms the jog from its button (1913-1918).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("RTRY", EpicsValue::Short(3)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0))
        .unwrap();
    live_pass(&mut rec, &state, None);
    live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert_eq!(live_pass(&mut rec, &state, None).commands, []);
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);

    let drift = live_pass(&mut rec, &state, Some(status_at(5.0, false)));
    assert_eq!(drift.commands, []);
    assert_eq!(rec.stat.mip, MipFlags::RETRY);
    assert_eq!(rec.retry.rcnt, 1);
    assert!(rec.stat.dmov == 0);

    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::GO.0))
        .unwrap();
    let go = live_pass(&mut rec, &state, None);
    assert!(
        go.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        go.commands
    );
}

/// The source of a closed loop gives `value` to the pass about to run.
fn read_dol(rec: &mut MotorRecord, value: f64) {
    assert!(!rec.pre_process_actions().is_empty());
    rec.link_read_result("DOL", LinkRead::Value(EpicsValue::Double(value)));
}

/// An idle record with RTRY 0 and a jog request parked beside a parked
/// target: a status pass's maybeRetry keeps the request (1055).
fn jog_request_beside_parked_target(
    closed_loop: bool,
) -> (MotorRecord, crate::device_state::SharedDeviceState) {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("RTRY", EpicsValue::Short(0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    if closed_loop {
        rec.links.omsl = 1;
        rec.links.dol = "setpoint_src.VAL".into();
        rec.set_link_type("DOL", LinkType::Db);
    }
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    if !closed_loop {
        rec.put_field("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0))
            .unwrap();
        live_pass(&mut rec, &state, None);
        live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    }
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    live_pass(&mut rec, &state, None);
    if closed_loop {
        read_dol(&mut rec, 10.0);
    } else {
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    }
    assert_eq!(live_pass(&mut rec, &state, None).commands, []);
    if closed_loop {
        // The reply to the JOGF pass's GET_INFO (2546) skips the stopped
        // block (1345).
        assert_eq!(rec.stat.stup, 2);
        live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    }
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    assert_ne!(rec.pos.dval, rec.internal.ldvl);
    (rec, state)
}

#[test]
fn test_closed_loop_jog_request_keeps_the_parked_target_parked() {
    // The DOL collection is bypassed (1994) and maybeRetry keeps the
    // request (1055) and posts MIP (1103), so the move block's dispatch
    // gate (2455) refuses the target.
    let (mut rec, state) = jog_request_beside_parked_target(true);
    rec.internal.mmap = 0;
    let a = live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    assert!(
        !a.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        a.commands
    );
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    assert_ne!(rec.internal.mmap & crate::fields::m::MIP as u32, 0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.dval, 10.0);
}

/// A stopped callback with DMOV TRUE runs do_work on its own pass
/// (1487-1492), whose closed-loop bypass (1994-2008) leaves a held jog
/// request to no section: no status pass asks for another.
#[test]
fn test_closed_loop_held_jog_request_forces_no_poll() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    live_pass(&mut rec, &state, None);
    for pass in 0..3 {
        let a = live_pass(&mut rec, &state, Some(status_at(0.0, false)));
        assert!(!a.force_poll, "pass {pass}: {a:?}");
        assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    }
}

/// A home blocked by its limit switch fails the home section (2013) of
/// the do_work a done callback runs on its own pass (1487-1492), so the
/// LOAD_POS completion asks for no further pass.
#[test]
fn test_home_held_on_its_limit_forces_no_poll_at_a_completion() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    let on_limit = |position| asyn_rs::interfaces::motor::MotorStatus {
        high_limit: true,
        ..status_at(position, false)
    };
    live_pass(&mut rec, &state, Some(on_limit(0.0)));
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    live_pass(&mut rec, &state, None);
    live_pass(&mut rec, &state, Some(on_limit(0.0)));
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(5.0)).unwrap();
    let load = live_pass(&mut rec, &state, None);
    assert!(
        load.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "{:?}",
        load.commands
    );
    let done = live_pass(&mut rec, &state, Some(on_limit(5.0)));
    assert!(rec.stat.dmov != 0);
    assert!(rec.ctrl.homf != 0, "the home stays held");
    assert!(!done.force_poll, "{done:?}");
}

#[test]
fn test_go_riding_a_status_pass_starts_the_parked_jog() {
    // do_work's Go (1913-1918) re-arms the request and its jog section
    // (2081) takes the pass ahead of the parked target's move block.
    let (mut rec, state) = jog_request_beside_parked_target(false);
    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::GO.0))
        .unwrap();
    let go = live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    assert!(
        go.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. }))
            && !go
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        go.commands
    );
    assert!(rec.stat.mip.contains(MipFlags::JOGF), "{:?}", rec.stat.mip);
    assert_eq!(rec.pos.dval, 10.0);
}

#[test]
fn test_idle_pause_under_dly_keeps_mip_stop_until_go() {
    // C 1410-1456: an idle Pause's stop callback finds DMOV already TRUE,
    // so with DLY > 0 neither the watchdog (1441) nor maybeRetry (1431)
    // runs: MIP_STOP and a latched MISS stay, and JOGF does not arm
    // (special 3045 needs MIP_DONE). Go re-arms the jog from its button
    // (1913-1918).
    let mut rec = MotorRecord::new();
    rec.timing.dly = 0.5;
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = live_axis(&mut rec);
    rec.retry.miss = 1; // latched by an earlier give-up
    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::PAUSE.0))
        .unwrap();
    live_pass(&mut rec, &state, None);
    let stopped = live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    assert!(stopped.schedule_delay.is_none());
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert_eq!(rec.retry.miss, 1);

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert_eq!(live_pass(&mut rec, &state, None).commands, []);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::GO.0))
        .unwrap();
    let go = live_pass(&mut rec, &state, None);
    assert!(
        go.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        go.commands
    );
}

#[test]
fn test_external_move_in_progress_keeps_dmov_false_via_do_process() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    let moving = MotorStatus {
        moving: true,
        done: false,
        ..MotorStatus::default()
            .with_position(3.0)
            .with_encoder_position(3.0)
    };
    rec.process_motor_info(&moving);
    // Still moving — do_process must not clear EXTERNAL or finalize.
    rec.process_motor_info(&moving);
    let _ = rec.do_process();
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_stop_during_external_move_emits_stop() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    // External move flagged (MIP_EXTERNAL set).
    rec.process_motor_info(&MotorStatus {
        moving: true,
        done: false,
        ..MotorStatus::default().with_position(3.0)
    });
    assert!(rec.stat.mip.contains(MipFlags::EXTERNAL));

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "STOP during an external move must emit a Stop command"
    );
}

#[test]
fn test_spmg_stop_during_external_move_emits_stop() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.process_motor_info(&MotorStatus {
        moving: true,
        done: false,
        ..MotorStatus::default().with_position(3.0)
    });
    rec.ctrl.spmg = SpmgMode::STOP;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "SPMG=Stop during an external move must emit a Stop command"
    );
}

// --- SYNC PV (C: 82c26005, 2010-04) ---

#[test]
fn test_sync_pv_reseeds_val_dval_rval_from_readback() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.pos.rmp = 2500;
    // VAL/DVAL/RVAL diverge from readback
    rec.pos.val = 0.0;
    rec.pos.dval = 0.0;
    rec.pos.rval = 0;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);

    assert_eq!(rec.pos.val, 25.0);
    assert_eq!(rec.pos.dval, 25.0);
    // C syncTargetPosition (4455): rval = NINT(dval / mres)
    assert_eq!(rec.pos.rval, 2500);
}

#[test]
fn test_sync_rereads_rdbl() {
    // C syncTargetPosition (4423-4448) re-reads RDBL and derives RBV from
    // DIR/OFF, and leaves DIFF and RDIF to the next callback.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.conv.urip = 1;
    rec.conv.rres = 1.0;
    rec.conv.rdbl_value = Some(3.0);
    rec.pos.dval = 5.0;
    rec.internal.ldvl = 5.0;
    rec.process_motor_info(&status_at(3.0, false));
    assert_eq!((rec.pos.diff, rec.pos.rdif), (2.0, 2));

    rec.conv.rdbl_value = Some(7.0);
    rec.pos.off = 1.0;
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    assert_eq!((rec.pos.rrbv, rec.pos.drbv, rec.pos.rbv), (7, 7.0, 8.0));
    assert_eq!((rec.pos.val, rec.pos.dval, rec.pos.rval), (8.0, 7.0, 7));
    assert_eq!((rec.pos.diff, rec.pos.rdif), (0.0, 0));

    // C 4433-4434: a failed read keeps RRBV/DRBV.
    rec.set_rdbl_error(true);
    rec.conv.rdbl_value = Some(9.0);
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    assert_eq!((rec.pos.rrbv, rec.pos.dval), (7, 7.0));

    rec.set_rdbl_error(false);
    rec.process_motor_info(&status_at(3.0, false));
    rec.check_completion();
    assert_eq!((rec.pos.rrbv, rec.pos.dval), (9, 9.0));
}

#[test]
fn test_sync_pv_get_reflects_latch() {
    let mut rec = MotorRecord::new();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    // C pmr->sync is a real field: it reads 1 while the request is
    // latched (put happened, record not yet processed)...
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
    // ...and posts back to 0 once the idle-gated apply consumes it
    // (motorRecord.cc:2542-2544).
    rec.plan_motion(CommandSource::Sync);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
}

// --- Closed-loop OMSL collection gate (C do_work 1994-2198, postProcess 827) ---

#[test]
fn test_closed_loop_db_dol_suppresses_button_dispatch() {
    // C 1994-2008: with OMSL=closed_loop and a DB-link DOL, the whole
    // button/jog/tweak collection else (2008-2198) is bypassed — a
    // latched JOGF/HOMF never dispatches, and the button keeps its
    // value (C writes the field; the collection never reads it), so an
    // OMSL flip back to supervisory can still act on it.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands.is_empty(), "no jog under closed loop");
    assert_eq!(rec.stat.dmov, 1);
    assert!(rec.ctrl.jogf != 0, "button stays latched for an OMSL flip");

    rec.ctrl.jogf = 0;
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Homf);
    assert!(effects.commands.is_empty(), "no home under closed loop");
    assert_eq!(rec.stat.dmov, 1);
    assert!(rec.ctrl.homf != 0, "button stays latched");
}

#[test]
fn test_closed_loop_constant_dol_keeps_buttons_active() {
    // C 1994 requires dol.type == DB_LINK: a constant DOL under closed
    // loop leaves the collection block running.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.links.omsl = 1;
    rec.links.dol = "5.0".into(); // CONSTANT, not a DB link
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        !effects.commands.is_empty(),
        "constant DOL: jog still dispatches"
    );
}

#[test]
fn test_closed_loop_tweak_and_rlv_not_collected() {
    // C 2167-2197: the tweak fold and the RLV fold sit inside the
    // bypassed else — the writes land in the fields and stay inert.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.ctrl.twv = 1.0;

    rec.put_field("TWF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(effects.commands.is_empty(), "no tweak move");
    assert_eq!(rec.pos.val, 10.0, "no tweak fold under closed loop");
    assert!(rec.ctrl.twf != 0, "TWF stays latched");

    rec.put_field("RLV", EpicsValue::Double(2.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Rlv);
    assert!(effects.commands.is_empty(), "no relative move");
    assert_eq!(rec.pos.val, 10.0, "no RLV fold");
    assert_eq!(rec.pos.rlv, 2.0, "RLV stays latched");
}

#[test]
fn test_closed_loop_rval_put_is_raw_struct_write() {
    // C special() has no RVAL branch; the RVAL->DVAL propagation
    // (2196-2197) is inside the bypassed else — a closed-loop RVAL put
    // lands in the field and stays inert, in move and SET mode alike.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.conv.mres = 0.01;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.rval = 1000;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.internal.lrvl = 1000;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("RVAL", EpicsValue::Long(5000)).unwrap();
    assert_eq!(rec.pos.rval, 5000, "field takes the raw write");
    assert_eq!(rec.pos.dval, 10.0, "no RVAL->DVAL propagation");
    assert_eq!(rec.pos.val, 10.0);
    let effects = rec.plan_motion(CommandSource::Rval);
    assert!(effects.commands.is_empty(), "inert under closed loop");

    rec.conv.set = 1;
    rec.put_field("RVAL", EpicsValue::Long(7000)).unwrap();
    assert_eq!(rec.pos.rval, 7000);
    assert_eq!(rec.pos.dval, 10.0, "no SET redefinition under closed loop");
}

#[test]
fn test_closed_loop_latent_tweak_skipped_on_val_pass() {
    // A latched TWF must not ride a closed-loop VAL pass: the fold
    // (2167) is inside the bypassed else.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(0.0, false)));
    rec.ctrl.twv = 1.0;
    rec.ctrl.twf = 1; // latched before the DOL pass

    read_dol(&mut rec, 20.0);
    let actions = live_pass(&mut rec, &state, None);
    assert!(!actions.commands.is_empty(), "the DOL value still moves");
    assert_eq!(rec.pos.val, 20.0, "no +TWV fold");
    assert!(rec.ctrl.twf != 0, "button stays latched");
}

// --- Level-triggered latent collection (C do_work gate, 1487-1492) ---

#[test]
fn test_latent_jog_fires_on_no_event_pass_after_omsl_flip() {
    // C do_work runs on every put pass (1487-1492) and its jog section
    // (2081) acts on latched button STATE: a JOGF latched under the
    // closed-loop bypass dispatches on the first supervisory pass —
    // here the no-event process pass after the OMSL flip — without
    // JOGF being re-written.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.stat.dmov, 1, "bypassed under closed loop");
    assert!(rec.ctrl.jogf != 0, "button latched");

    rec.put_field("OMSL", EpicsValue::Short(0)).unwrap();
    rec.do_process();
    assert!(
        rec.stat.mip.contains(MipFlags::JOGF),
        "latched jog dispatches"
    );
    assert!(rec.stat.dmov == 0);
}

#[test]
fn test_latent_tweak_folds_and_moves_after_omsl_flip() {
    // C tweak section (2167-2181): a TWF latched under the closed-loop
    // bypass folds into VAL on the first supervisory do_work pass and
    // the move block dispatches the combined move.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.rval = 1000;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.internal.lrvl = 1000;
    rec.ctrl.twv = 1.0;

    rec.put_field("TWF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.pos.val, 10.0, "no fold under closed loop");
    assert!(rec.ctrl.twf != 0, "TWF latched");

    rec.put_field("OMSL", EpicsValue::Short(0)).unwrap();
    rec.do_process();
    assert_eq!(rec.pos.val, 11.0, "fold lands on the supervisory pass");
    assert!(rec.ctrl.twf == 0, "button consumed by the fold");
    assert!(rec.stat.mip.contains(MipFlags::MOVE), "move dispatched");
}

#[test]
fn test_limit_blocked_homf_fires_on_idle_poll_when_limit_clears() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C home-section gate (2013-2014): a HOMF blocked by the high-limit
    // switch stays latched; the section re-evaluates the STATE on every
    // do_work pass, so the done-record callback reporting the switch
    // released (the dmov arm of the 1487-1492 gate) dispatches the home.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.hls = 1;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.stat.dmov, 1, "blocked by HLS");
    assert!(rec.ctrl.homf != 0, "button stays latched");

    // The poll that reports the switch released.
    let cleared = MotorStatus {
        done: true,
        ..Default::default()
    };
    rec.set_event(MotorEvent::DeviceUpdate(cleared));
    rec.do_process();
    assert!(
        rec.stat.mip.contains(MipFlags::HOMF),
        "latched home dispatches"
    );
    assert!(rec.ctrl.homf != 0, "button reads back 1 for the whole home");
}

#[test]
fn test_stup_ack_pass_runs_latent_collection() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C 1345 + 1487-1492: the GET_INFO ack callback skips the
    // motor-stopped branch but still falls into do_work via the dmov
    // arm, so a home latched behind a limit switch dispatches on the
    // ack pass that reports the switch released.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.hls = 1;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert!(rec.ctrl.homf != 0, "blocked HOMF stays latched");
    assert_eq!(rec.stat.dmov, 1);

    let cleared = MotorStatus {
        done: true,
        ..Default::default()
    };
    rec.internal.stup_ack = true;
    rec.set_event(MotorEvent::DeviceUpdate(cleared));
    rec.do_process();
    assert!(
        rec.stat.mip.contains(MipFlags::HOMF),
        "ack pass dispatches the latched home"
    );
}

#[test]
fn test_stop_sync_skipped_while_dol_drives_the_record() {
    // C postProcess 829: the drive values belong to the DOL cascade.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.set_link_type("DOL", LinkType::Db);
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.stat.movn = 1;
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    rec.internal.lval = 50.0;
    rec.internal.ldvl = 50.0;
    rec.pos.rbv = 25.0;
    rec.pos.drbv = 25.0;

    rec.ctrl.spmg = SpmgMode::STOP;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.pos.rbv = 30.0;
    rec.pos.drbv = 30.0;
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 50.0, "closed loop keeps the DOL target");
    assert_eq!(rec.pos.dval, 50.0);
}

#[test]
fn test_sync_pv_resyncs_under_closed_loop() {
    // C syncTargetPosition (4445-4460) has NO OMSL gate — unlike the
    // postProcess resync, a SYNC=1 put reseeds the drive triplet even
    // under closed loop.
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.conv.mres = 0.01;
    rec.pos.drbv = 25.0;
    rec.pos.rbv = 25.0;
    rec.pos.rrbv = 2500;
    rec.pos.rmp = 2500;
    rec.pos.val = 0.0;
    rec.pos.dval = 0.0;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    assert_eq!(rec.pos.val, 25.0);
    assert_eq!(rec.pos.dval, 25.0);
    assert_eq!(rec.pos.rval, 2500);
}

// --- RSTM init integration (C: devMotorAsyn.c init_controller) ---

#[test]
fn test_rstm_never_always_syncs_to_driver() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::NEVER;
    rec.conv.mres = 1.0;
    rec.pos.dval = 7.0; // autosaved
    // The driver lost its position.
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    // Never restore → adopt driver readback (0), no InitPosition emitted
    assert_eq!(rec.pos.dval, 0.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

#[test]
fn test_init_writes_the_encoder_ratio_before_the_position_load() {
    // C init_controller (devMotorAsyn.c:183-231): eratio = mres/eres,
    // written ahead of the RSTM position load.
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 0.004;
    rec.conv.eres = 0.001;
    rec.pos.dval = 7.0;
    let effects = rec.initial_readback(&MotorStatus::default());
    assert!(
        matches!(
            effects.commands[..],
            [MotorCommand::InitEncoderRatio { ratio }, MotorCommand::InitPosition { .. }]
                if ratio == 0.004 / 0.001
        ),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_init_encoder_ratio_is_one_without_eres() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.004;
    rec.conv.eres = 0.0;
    let effects = rec.initial_readback(&MotorStatus::default());
    assert!(
        matches!(
            effects.commands[..],
            [MotorCommand::InitEncoderRatio { ratio: 1.0 }]
        ),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_rstm_always_restores_autosaved_dval() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 1.0;
    rec.pos.dval = 7.0; // autosaved
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    // Always → keep autosaved DVAL, push InitPosition(7.0)
    assert_eq!(rec.pos.dval, 7.0);
    assert!(effects.commands.iter().any(
        |c| matches!(c, MotorCommand::InitPosition { position, .. } if (*position - 7.0).abs() < 1e-9)
    ));
}

#[test]
fn test_closed_loop_constant_dol_seeds_val_after_the_restore() {
    // C init_record loads DOL into VAL (motorRecord.cc:677-681) after
    // init_controller's restore, and closed loop keeps it (706-714).
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "5".into();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 1.0;
    rec.pos.dval = 7.0; // autosaved
    let status = MotorStatus {
        done: true,
        ..Default::default()
    };
    rec.initial_readback(&status);
    assert_eq!((rec.pos.val, rec.pos.dval, rec.pos.rval), (5.0, 7.0, 0));
    let i = &rec.internal;
    assert_eq!((i.lval, i.ldvl, i.lrvl), (5.0, 7.0, 0));
}

#[test]
fn test_init_restore_adopts_drive_values_only_off_closed_loop() {
    // C init_record adopts VAL/DVAL/RVAL only off closed loop (706-714);
    // the restore itself is the controller's position.
    use asyn_rs::interfaces::motor::MotorStatus;
    for (omsl, drive) in [(0, (7.0, 7.0, 7)), (1, (2.0, 7.0, 0))] {
        let mut rec = MotorRecord::new();
        rec.links.omsl = omsl;
        rec.conv.rstm = RestoreMode::ALWAYS;
        rec.conv.mres = 1.0;
        rec.pos.val = 2.0; // autosaved
        rec.pos.dval = 7.0;
        let status = MotorStatus {
            done: true,
            ..Default::default()
        };
        let effects = rec.initial_readback(&status);
        assert!(
            effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
        );
        assert_eq!((rec.pos.val, rec.pos.dval, rec.pos.rval), drive, "{omsl}");
        let i = &rec.internal;
        assert_eq!((i.lval, i.ldvl, i.lrvl), drive, "{omsl}");
    }
}

#[test]
fn an_autosaved_dval_that_is_not_finite_is_not_restored() {
    // C init_controller (devMotorAsyn.c:199-223) writes this DVAL as the
    // controller position under each of these RSTM cases.
    use asyn_rs::interfaces::motor::MotorStatus;
    for (rstm, use_rel, dval, position) in [
        (RestoreMode::ALWAYS, false, f64::NAN, 3.0),
        (RestoreMode::ALWAYS, false, f64::NEG_INFINITY, 3.0),
        (RestoreMode::CONDITIONAL, true, f64::NAN, 3.0),
        (RestoreMode::NEAR_ZERO, false, f64::INFINITY, 0.0),
    ] {
        let mut rec = MotorRecord::new();
        rec.conv.rstm = rstm;
        rec.conv.mres = 1.0;
        rec.conv.ueip = i16::from(use_rel);
        rec.pos.dval = dval; // autosaved
        let status = MotorStatus {
            done: true,
            has_encoder: true,
            ..Default::default()
        }
        .with_position(position)
        .with_encoder_position(position);
        let effects = rec.initial_readback(&status);
        let case = format!("{rstm:?} {dval}");
        assert!(
            !effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::InitPosition { .. })),
            "{case}: {:?}",
            effects.commands
        );
        let drive = (position, position, position as i32);
        assert_eq!((rec.pos.val, rec.pos.dval, rec.pos.rval), drive, "{case}");
        let i = &rec.internal;
        assert_eq!((i.lval, i.ldvl, i.lrvl), drive, "{case}");
    }
}

#[test]
fn an_autosaved_dval_with_no_step_count_is_not_restored() {
    // C init_controller loads DVAL 10 at MRES 1e-9 as 1e10 steps; motorSim
    // then reads VAL, DVAL and RBV -2.147483648 and RVAL -2147483648.
    use asyn_rs::interfaces::motor::MotorStatus;
    for (mres, restored) in [(1e-8, true), (1e-9, false), (1e-300, false)] {
        let mut rec = MotorRecord::new();
        rec.conv.rstm = RestoreMode::ALWAYS;
        rec.conv.mres = mres;
        rec.pos.dval = 10.0; // autosaved
        let status = MotorStatus {
            done: true,
            ..Default::default()
        }
        .with_position(3.0);
        let effects = rec.initial_readback(&status);
        assert_eq!(
            effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::InitPosition { .. })),
            restored,
            "MRES {mres:e}: {:?}",
            effects.commands
        );
        let drive = if restored {
            (10.0, 10.0, 1_000_000_000)
        } else {
            (3.0 * mres, 3.0 * mres, 3)
        };
        assert_eq!(
            (rec.pos.val, rec.pos.dval, rec.pos.rval),
            drive,
            "MRES {mres:e}"
        );
        let i = &rec.internal;
        assert_eq!((i.lval, i.ldvl, i.lrvl), drive, "MRES {mres:e}");
    }
}

#[test]
fn a_closed_loop_load_that_is_not_finite_takes_the_readback() {
    // C init_record keeps the loaded closed-loop VAL and DVAL (706-714);
    // the readback is the autosaved DVAL once it is restored.
    use asyn_rs::interfaces::motor::MotorStatus;
    for (rstm, val, dval, drive, restored) in [
        (
            RestoreMode::NEVER,
            f64::NAN,
            f64::INFINITY,
            (3.0, 3.0),
            false,
        ),
        (RestoreMode::ALWAYS, f64::INFINITY, 7.0, (7.0, 7.0), true),
        (RestoreMode::ALWAYS, 2.0, f64::NAN, (2.0, 3.0), false),
    ] {
        let mut rec = MotorRecord::new();
        rec.links.omsl = 1;
        rec.conv.rstm = rstm;
        rec.conv.mres = 1.0;
        rec.pos.val = val; // autosaved
        rec.pos.dval = dval;
        let status = MotorStatus {
            done: true,
            ..Default::default()
        }
        .with_position(3.0);
        let effects = rec.initial_readback(&status);
        let case = format!("{rstm:?} {val} {dval}");
        assert_eq!(
            effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::InitPosition { .. })),
            restored,
            "{case}"
        );
        assert_eq!((rec.pos.val, rec.pos.dval), drive, "{case}");
        let i = &rec.internal;
        assert_eq!((i.lval, i.ldvl), drive, "{case}");
    }
}

#[test]
fn test_closed_loop_empty_array_dol_leaves_val() {
    // recGblInitConstantLink stores nothing for `[]`.
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.links.omsl = 1;
    rec.links.dol = "[]".into();
    rec.conv.mres = 1.0;
    rec.pos.val = 2.0;
    let status = MotorStatus {
        done: true,
        ..Default::default()
    };
    rec.initial_readback(&status);
    assert_eq!((rec.pos.val, rec.internal.lval), (2.0, 2.0));
}

#[test]
fn test_rstm_near_zero_restores_when_driver_near_zero() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::NEAR_ZERO;
    rec.conv.mres = 0.01;
    rec.retry.rdbd = 0.05;
    rec.pos.dval = 5.0; // autosaved, |dval| > rdbd
    // The driver is near zero.
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    assert_eq!(rec.pos.dval, 5.0);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

#[test]
fn test_rstm_near_zero_no_restore_when_driver_already_positioned() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::NEAR_ZERO;
    rec.conv.mres = 1.0;
    rec.retry.rdbd = 0.05;
    // Autosaved DVAL and driver position are deliberately different (5 vs 8)
    // so restore (dval stays 5) and sync (dval becomes 8) are distinguishable.
    rec.pos.dval = 5.0;
    // The driver is at 8.0, far from zero.
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(8.0)
            .with_encoder_position(8.0)
    };
    let effects = rec.initial_readback(&status);
    // Driver position is meaningful → no restore → adopt driver readback (8.0).
    assert_eq!(
        rec.pos.dval, 8.0,
        "should sync to driver position, not restore"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

#[test]
fn test_rstm_near_zero_uses_motor_position_not_encoder() {
    use asyn_rs::interfaces::motor::MotorStatus;
    // C compares the *motor* dial (status.position * MRES), not the encoder
    // dial. With UEIP=Yes and ERES != MRES, the encoder readback differs from
    // the motor position; the near-zero decision must follow the motor.
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::NEAR_ZERO;
    rec.conv.mres = 1.0;
    rec.conv.eres = 10.0; // encoder scale differs
    rec.conv.ueip = 1;
    rec.retry.rdbd = 0.05;
    rec.pos.dval = 5.0; // autosaved, meaningful
    // The motor is at zero, so a restore is expected; the encoder reads
    // non-zero.
    let status = MotorStatus {
        done: true,
        has_encoder: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(5.0)
    };
    let effects = rec.initial_readback(&status);
    // Motor position is near zero → restore the autosaved DVAL.
    assert_eq!(rec.pos.dval, 5.0);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

// --- LOAD_POS block (epics-modules/motor #231) ---

#[test]
fn test_loadpos_block_refuses_set_mode_redefinition() {
    // FOFF=Frozen: the VAL redefinition propagates to DVAL and needs
    // the controller LOAD_POS (C 3812) — refused under the block.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.mres = 0.01;
    rec.conv.set = 1;
    rec.conv.foff = FreezeOffset::FROZEN;
    rec.conv.loadpos_blocked = true;
    rec.pos.dval = 5.0;
    rec.pos.off = 0.0;
    rec.pos.val = 5.0;

    // SET-mode VAL write would normally redefine DVAL — must be refused,
    // in special() pass 0 before the DMOV blink, and by the store.
    rec.stat.dmov = 1;
    rec.special("VAL", false, &Default::default()).unwrap_err();
    assert_eq!(rec.stat.dmov, 1, "no DMOV blink for a refused put");
    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap_err();
    assert_eq!(rec.pos.val, 5.0); // not stored
    assert_eq!(rec.pos.dval, 5.0); // unchanged
    assert_eq!(rec.pos.off, 0.0); // unchanged — DVAL/OFF stay consistent
}

#[test]
fn test_loadpos_block_allows_offset_only_val_redefinition() {
    // FOFF=Variable: C 2206-2227 redefines VAL by adjusting OFF only —
    // no controller command — so the #231 block must not refuse it.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.conv.set = 1;
    rec.conv.loadpos_blocked = true;
    rec.pos.dval = 5.0;
    rec.pos.off = 0.0;

    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Val);
    assert_eq!(rec.pos.off, 95.0, "OFF absorbs the redefinition");
    assert_eq!(rec.pos.dval, 5.0, "DVAL untouched (offset-only)");
}

#[test]
fn test_loadpos_block_allows_normal_set_when_unblocked() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.conv.set = 1;
    rec.conv.loadpos_blocked = false;
    rec.pos.dval = 5.0;
    rec.put_field("VAL", EpicsValue::Double(100.0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Val);
    // Unblocked: SET mode redefines OFF (100 - 1*5 = 95)
    assert_eq!(rec.pos.off, 95.0);
}

#[test]
fn test_loadpos_block_skips_rstm_restore() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 1.0;
    rec.conv.loadpos_blocked = true;
    rec.pos.dval = 7.0;
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default().with_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    // LOAD_POS blocked → no InitPosition, driver readback adopted
    assert_eq!(rec.pos.dval, 0.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

#[test]
fn test_loadpos_block_field_roundtrip() {
    let mut rec = MotorRecord::new();
    rec.put_field("LOADPOS_BLOCK", EpicsValue::Short(1))
        .unwrap();
    assert_eq!(rec.get_field("LOADPOS_BLOCK"), Some(EpicsValue::Short(1)));
    assert!(rec.conv.loadpos_blocked);
}

// --- RSTM autosaved MRES mismatch interlock (epics-modules/motor #196) ---

#[test]
fn test_rstm_restore_skipped_on_mres_mismatch() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 0.02; // changed since autosave
    rec.retry.rdbd = 0.05;
    // Autosaved DVAL=5.0 and RVAL=500 were consistent at MRES=0.01
    // (500 * 0.01 = 5.0), but at the current MRES 500 * 0.02 = 10.0.
    rec.pos.dval = 5.0;
    rec.pos.rval = 500;
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    // Inconsistent autosave → restore skipped, driver readback adopted
    assert_eq!(rec.pos.dval, 0.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

#[test]
fn test_rstm_restore_proceeds_when_mres_consistent() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.rstm = RestoreMode::ALWAYS;
    rec.conv.mres = 0.01;
    rec.retry.rdbd = 0.05;
    // DVAL=5.0, RVAL=500 — consistent at MRES=0.01 (500 * 0.01 = 5.0)
    rec.pos.dval = 5.0;
    rec.pos.rval = 500;
    let status = MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(0.0)
            .with_encoder_position(0.0)
    };
    let effects = rec.initial_readback(&status);
    assert_eq!(rec.pos.dval, 5.0);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::InitPosition { .. }))
    );
}

// --- RHLM / RLLM (C: 2e89b552 PR #193, fd808eb2 PR #206) ---

#[test]
fn test_rhlm_rllm_loaded_raw_wins_at_init() {
    // C dbd: RHLM/RLLM are SPC_NOMOD — a put models the database
    // field() load (raw struct write, no cascade); the raw-wins rule
    // (check_speed_and_resolution 3968-3992) derives the dial pair at
    // init.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.put_field("RHLM", EpicsValue::Double(10_000.0)).unwrap();
    rec.put_field("RLLM", EpicsValue::Double(-10_000.0))
        .unwrap();
    assert_eq!(rec.get_field("RHLM"), Some(EpicsValue::Double(10_000.0)));
    assert_eq!(rec.get_field("RLLM"), Some(EpicsValue::Double(-10_000.0)));
    // No cascade at load time (C: special never runs during dbLoadRecords).
    assert_eq!(rec.limits.dhlm, 0.0);
    rec.init_record(1).unwrap();
    // Raw wins: dial derived as raw * mres.
    assert!((rec.limits.dhlm - 10.0).abs() < 1e-9);
    assert!((rec.limits.dllm + 10.0).abs() < 1e-9);
}

#[test]
fn test_mres_change_preserves_raw_limits() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("DHLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-100.0)).unwrap();
    // A load-time dial put leaves the raw pair at 0 (C: raw struct
    // write); init seeds it from the dial values.
    assert_eq!(rec.limits.rhlm, 0.0);
    assert_eq!(rec.limits.rllm, 0.0);

    // init_record establishes the limit invariant — only after this does a
    // runtime MRES change keep RHLM/RLLM invariant and rescale DHLM/DLLM.
    rec.init_record(1).unwrap();
    assert!((rec.limits.rhlm - 10_000.0).abs() < 1e-6);
    assert!((rec.limits.rllm + 10_000.0).abs() < 1e-6);

    // Change MRES: raw stays, dial rescales
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    assert!((rec.limits.rhlm - 10_000.0).abs() < 1e-6);
    assert!((rec.limits.rllm + 10_000.0).abs() < 1e-6);
    assert!((rec.limits.dhlm - 10.0).abs() < 1e-9);
    assert!((rec.limits.dllm + 10.0).abs() < 1e-9);
}

#[test]
fn test_negative_mres_swaps_dial_limit_pair() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("DHLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-100.0)).unwrap();
    rec.init_record(1).unwrap();
    // Now switch MRES to negative
    rec.put_field("MRES", EpicsValue::Double(-1.0)).unwrap();
    // C: fd808eb2 — dial pair must keep DHLM >= DLLM
    assert!(rec.limits.dhlm >= rec.limits.dllm);
}

#[test]
fn test_template_load_dhlm_before_mres_preserves_egu_limits() {
    // Reproduces the standard motor.template field order — field(DHLM),
    // field(DLLM) then field(MRES) — all applied through put_field by
    // dbLoadRecords::apply_fields, followed by init_record. The DHLM=100
    // engineering-unit limit must survive: it must NOT be rescaled to 0.1
    // by the MRES cascade running mid-load (regression: ophyd EpicsMotor
    // saw ctrl limits [-0.1, 0.1] and rejected every real scan).
    let mut rec = MotorRecord::new();
    rec.put_field("DHLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.limits.dhlm - 100.0).abs() < 1e-9,
        "DHLM={}",
        rec.limits.dhlm
    );
    assert!(
        (rec.limits.dllm + 100.0).abs() < 1e-9,
        "DLLM={}",
        rec.limits.dllm
    );
    // HLM/LLM follow at device init (717-718; integration
    // init_dial_limits_always_set_user_and_raw_limits). Raw limits derived
    // from the dial limits at the final MRES.
    assert!(
        (rec.limits.rhlm - 100_000.0).abs() < 1e-3,
        "RHLM={}",
        rec.limits.rhlm
    );
    assert!(
        (rec.limits.rllm + 100_000.0).abs() < 1e-3,
        "RLLM={}",
        rec.limits.rllm
    );
}

#[test]
fn test_rhlm_rllm_registry_read_only() {
    // C dbd (2e89b552): RHLM/RLLM carry special(SPC_NOMOD) — runtime CA
    // writes are refused at the server layer via FieldDesc.read_only.
    let rec = MotorRecord::new();
    let fields = rec.field_list();
    for name in ["RHLM", "RLLM"] {
        let f = fields
            .iter()
            .find(|f| f.name == name)
            .unwrap_or_else(|| panic!("{name} missing from field list"));
        assert!(f.read_only, "{name} must be SPC_NOMOD (read-only)");
    }
}

#[test]
fn test_init_negative_mres_loaded_rllm_drives_dhlm() {
    // C check_speed_and_resolution (3993-4017): under MRES < 0 a loaded
    // RLLM seeds DHLM through fabs(mres) and keeps its fabs sign. The
    // signed re-derivation of 717-718 belongs to the device init after it
    // (axis_from_out_link only_a_record_past_dset_init_resets_its_limits).
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(-0.001)).unwrap();
    rec.put_field("RLLM", EpicsValue::Double(50_000.0)).unwrap();
    rec.init_record(1).unwrap();
    assert!(
        (rec.limits.dhlm - 50.0).abs() < 1e-9,
        "DHLM={}",
        rec.limits.dhlm
    );
    assert_eq!(rec.limits.dllm, 0.0);
    assert!(
        (rec.limits.rllm - 50_000.0).abs() < 1e-6,
        "RLLM={}",
        rec.limits.rllm
    );
    assert!(rec.limits.rhlm.abs() < 1e-6, "RHLM={}", rec.limits.rhlm);
}

#[test]
fn test_runtime_negative_mres_crosses_dial_keeps_raw() {
    // C special MRES (2877-2906): the raw pair is the invariant across a
    // resolution change; MRES < 0 crosses the dial assignment with the
    // SIGNED resolution (dhlm = rllm * mres, dllm = rhlm * mres).
    let mut rec = MotorRecord::new();
    rec.put_field("DHLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.init_record(1).unwrap();
    assert!((rec.limits.rhlm - 100.0).abs() < 1e-9);
    assert!((rec.limits.rllm + 10.0).abs() < 1e-9);

    rec.put_field("MRES", EpicsValue::Double(-1.0)).unwrap();
    assert!(
        (rec.limits.dhlm - 10.0).abs() < 1e-9,
        "DHLM={}",
        rec.limits.dhlm
    );
    assert!(
        (rec.limits.dllm + 100.0).abs() < 1e-9,
        "DLLM={}",
        rec.limits.dllm
    );
    // Raw registers untouched by the cascade.
    assert!(
        (rec.limits.rhlm - 100.0).abs() < 1e-9,
        "RHLM={}",
        rec.limits.rhlm
    );
    assert!(
        (rec.limits.rllm + 10.0).abs() < 1e-9,
        "RLLM={}",
        rec.limits.rllm
    );
}

#[test]
fn test_runtime_dial_high_put_under_negative_mres_lands_in_rllm() {
    // C set_dial_highlimit (4243-4275, fd808eb2): dhlm / mres with the
    // SIGNED resolution addresses the LOW raw register under MRES < 0
    // (SET_LOW_LIMIT). set_user_highlimit (4076-4147) keys the same way
    // (dir_positive ^ (mres < 0)) — with DIR=Pos an HLM put writes the
    // dial HIGH limit and likewise lands in RLLM.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(-1.0)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.init_record(1).unwrap();
    // check_speed_and_resolution seeds it with fabs(mres).
    assert!(
        (rec.limits.rllm - 10.0).abs() < 1e-9,
        "RLLM={}",
        rec.limits.rllm
    );

    rec.put_field("DHLM", EpicsValue::Double(20.0)).unwrap();
    assert!((rec.limits.dhlm - 20.0).abs() < 1e-9);
    assert!(
        (rec.limits.rllm + 20.0).abs() < 1e-9,
        "RLLM={}",
        rec.limits.rllm
    );
    assert!(rec.limits.rhlm.abs() < 1e-6, "RHLM={}", rec.limits.rhlm);

    rec.put_field("HLM", EpicsValue::Double(30.0)).unwrap();
    assert!((rec.limits.dhlm - 30.0).abs() < 1e-9);
    assert!(
        (rec.limits.rllm + 30.0).abs() < 1e-9,
        "RLLM={}",
        rec.limits.rllm
    );
}

// --- Per-field metadata (C RSET get_units 3156-3208, get_precision
//     3313-3337, get_graphic_double 3213-3258, get_control_double
//     3263-3308, get_alarm_double 3344-3361) ---

#[test]
fn test_field_metadata_units() {
    let mut rec = MotorRecord::new();
    rec.put_field("EGU", EpicsValue::String("deg".into()))
        .unwrap();
    let units = |f: &str| rec.field_metadata_override(f).unwrap().units;
    for f in ["VELO", "VMAX", "BVEL", "VBAS", "JVEL", "HVEL"] {
        assert_eq!(units(f).unwrap(), "deg/sec", "{f}");
    }
    assert_eq!(units("JAR").unwrap(), "deg/s/s");
    assert_eq!(units("ACCL").unwrap(), "sec");
    assert_eq!(units("BACC").unwrap(), "sec");
    for f in ["S", "SBAS", "SBAK"] {
        assert_eq!(units(f).unwrap(), "rev/sec", "{f}");
    }
    assert_eq!(units("SREV").unwrap(), "steps/rev");
    assert_eq!(units("UREV").unwrap(), "deg/rev");
    // C default branch: the bare EGU, from the same switch and under the
    // same truncation (the default arm is motorRecord.cc:3201-3203; the
    // truncation `s[siz] = '\0'` that covers it is at :3205).
    assert_eq!(units("VAL").unwrap(), "deg");
    assert_eq!(units("RBV").unwrap(), "deg");
}

/// C bounds every `get_units` answer at `dbr_units_size - 1` = 15 bytes
/// (`motorRecord.cc:3159`, `:3205`), and it applies that bound after the
/// switch, so a decorated EGU is cut just like a bare one. `EGU` is
/// `size(16)`, so "12345678901234" + "/sec" is 18 bytes on the port and 15
/// on C.
#[test]
fn units_are_cut_at_the_c_dbr_units_bound() {
    let mut rec = MotorRecord::new();
    rec.put_field("EGU", EpicsValue::String("12345678901234".into()))
        .unwrap();
    let units = |f: &str| rec.field_metadata_override(f).unwrap().units.unwrap();
    assert_eq!(units("VELO"), "12345678901234/");
    assert_eq!(units("JAR"), "12345678901234/");
    assert_eq!(units("UREV"), "12345678901234/");
    // Undecorated arms are already inside the bound and must not move.
    assert_eq!(units("SREV"), "steps/rev");
    assert_eq!(units("VAL"), "12345678901234");
}

#[test]
fn test_field_metadata_precision() {
    let mut rec = MotorRecord::new();
    rec.put_field("PREC", EpicsValue::Short(4)).unwrap();
    let prec = |f: &str| rec.field_metadata_override(f).unwrap().precision;
    assert_eq!(prec("RRBV"), Some(0));
    assert_eq!(prec("RMP"), Some(0));
    assert_eq!(prec("REP"), Some(0));
    assert_eq!(prec("VERS"), Some(2));
    // Integer DBF types: recGblGetPrec forces 0 (recGbl.c:124-133).
    assert_eq!(prec("DMOV"), Some(0));
    assert_eq!(prec("RCNT"), Some(0));
    // Double field with in-range PREC keeps the record-level value.
    assert_eq!(prec("VAL"), None);
    // Out-of-range PREC clamps to 15 (recGbl.c:135-139).
    rec.put_field("PREC", EpicsValue::Short(99)).unwrap();
    assert_eq!(
        rec.field_metadata_override("VAL").unwrap().precision,
        Some(15)
    );
}

#[test]
fn test_field_metadata_graphic_control_limits() {
    let mut rec = MotorRecord::new();
    rec.put_field("DHLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-50.0)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VMAX", EpicsValue::Double(20.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.1)).unwrap();

    let lim = |f: &str| rec.field_metadata_override(f).unwrap().disp_limits;
    assert_eq!(lim("VAL"), Some((rec.limits.hlm, rec.limits.llm)));
    assert_eq!(lim("RBV"), lim("VAL"));
    assert_eq!(lim("DVAL"), Some((100.0, -50.0)));
    assert_eq!(lim("DRBV"), Some((100.0, -50.0)));
    // Raw pair: dial / mres with the SIGNED resolution (C 3235-3239).
    assert_eq!(lim("RVAL"), Some((200.0, -100.0)));
    assert_eq!(lim("RRBV"), Some((200.0, -100.0)));
    assert_eq!(lim("VELO"), Some((20.0, 0.1)));
    // Unlisted double field: recGblGetGraphicDouble type range.
    assert_eq!(lim("ACCL"), Some((1e300, -1e300)));
    // Control mirrors graphic — the C switches are identical.
    let ov = rec.field_metadata_override("VELO").unwrap();
    assert_eq!(ov.ctrl_limits, Some((20.0, 0.1)));
    let ov = rec.field_metadata_override("DVAL").unwrap();
    assert_eq!(ov.ctrl_limits, Some((100.0, -50.0)));
}

#[test]
fn test_field_metadata_raw_limits_cross_under_negative_mres() {
    let mut rec = MotorRecord::new();
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -50.0;
    rec.conv.mres = -0.5;
    // C 3240-3244: upper = dllm/mres, lower = dhlm/mres.
    let ov = rec.field_metadata_override("RVAL").unwrap();
    assert_eq!(ov.disp_limits, Some((100.0, -200.0)));
    assert_eq!(ov.ctrl_limits, Some((100.0, -200.0)));
}

#[test]
fn test_field_metadata_alarm_limits() {
    let mut rec = MotorRecord::new();
    rec.alarm.hihi = 90.0;
    rec.alarm.high = 80.0;
    rec.alarm.low = -80.0;
    rec.alarm.lolo = -90.0;
    let al = |f: &str| {
        rec.field_metadata_override(f)
            .unwrap()
            .alarm_limits
            .unwrap()
    };
    // C 3349-3355: VAL/DVAL serve the limits unconditionally.
    assert_eq!(al("VAL"), (90.0, 80.0, -80.0, -90.0));
    assert_eq!(al("DVAL"), (90.0, 80.0, -80.0, -90.0));
    // Every other field: recGblGetAlarmDouble NaNs (recGbl.c:155-162).
    let (hihi, high, low, lolo) = al("RBV");
    assert!(hihi.is_nan() && high.is_nan() && low.is_nan() && lolo.is_nan());
}

// --- Speed invariant at init (C check_speed_and_resolution, motorRecord.cc:3895) ---

#[test]
fn test_template_load_velo_before_mres_preserves_velo() {
    // Reproduces the standard motor.template field order — field(VELO),
    // field(ACCL) then field(MRES) — all applied through put_field by
    // dbLoadRecords::apply_fields, followed by init_record. VELO=50 must
    // survive: it must NOT be rewritten to UREV×S = 0.2×50 = 10 by the MRES
    // cascade consuming the S that the VELO put derived against the default
    // UREV (regression: every motor.template VELO came up scaled 0.2×).
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(50.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.2)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.vel().velo - 50.0).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
    // S derived from VELO at the final UREV = 0.001 × 200 = 0.2
    assert!((rec.vel().s - 250.0).abs() < 1e-9, "S={}", rec.vel().s);
    assert!(
        (rec.conv.urev - 0.2).abs() < 1e-12,
        "UREV={}",
        rec.conv.urev
    );
    // ACCU=Accl master: ACCS reconciled from the surviving VELO
    assert!(
        (rec.vel().accs - 250.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
}

#[test]
fn test_load_velo_clamped_to_vmax_at_init() {
    // C check_speed_and_resolution range_check: VELO is clamped into
    // [VBAS, VMAX] at init (max enforced only when nonzero).
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(50.0)).unwrap();
    rec.put_field("VMAX", EpicsValue::Double(20.0)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.vel().vmax - 20.0).abs() < 1e-9,
        "VMAX={}",
        rec.vel().vmax
    );
    assert!(
        (rec.vel().smax - 100.0).abs() < 1e-9,
        "SMAX={}",
        rec.vel().smax
    );
    assert!(
        (rec.vel().velo - 20.0).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
    assert!((rec.vel().s - 100.0).abs() < 1e-9, "S={}", rec.vel().s);
}

#[test]
fn test_load_s_specified_wins_over_velo_at_init() {
    // C: a nonzero S at init means the .db specified it — S wins and VELO
    // is derived (motorRecord.cc:3955-3958), even if VELO was also loaded.
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(50.0)).unwrap();
    rec.put_field("S", EpicsValue::Double(2.5)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!((rec.vel().s - 2.5).abs() < 1e-9, "S={}", rec.vel().s);
    assert!(
        (rec.vel().velo - 0.5).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
}

// --- ACCS/ACCL at init (C check_speed_and_resolution, motorRecord.cc:4034-4047)
//
// C keys the accel reconcile on the LOADED ACCS (`accs > 0.0`), not on ACCU.
// The boundaries are: ACCS loaded nonzero / ACCS zero / ACCL also zero, times
// the load order that decides what VELO is when the pair is reconciled.

#[test]
fn test_load_accs_wins_over_accl_at_init() {
    // C:4034 — a nonzero loaded ACCS is the master and ACCL is derived from it
    // (updateACCLfromACCS: accl = (velo - vbas) / accs = 10 / 5 = 2), whatever
    // ACCU says. VELO is loaded *after* ACCS, so a port that cross-calcs during
    // the load reconciles against the pre-VELO value and loses ACCS.
    let mut rec = MotorRecord::new();
    rec.put_field("ACCS", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.vel().accs - 5.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
    assert!(
        (rec.vel().accl - 2.0).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
}

#[test]
fn test_load_accu_accs_without_accs_derives_accs_from_accl_at_init() {
    // C:4038-4047 — ACCU is NOT the init key (63bfe5d0 made it a user/autosave
    // control). With no `field(ACCS,…)` the loaded ACCS is 0, so ACCL is the
    // master even when ACCU says Accs: accs = velo / accl = 10 / 0.2 = 50.
    let mut rec = MotorRecord::new();
    rec.put_field("ACCU", EpicsValue::Short(1)).unwrap(); // AccsUsed::ACCS
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.vel().accl - 0.2).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
    assert!(
        (rec.vel().accs - 50.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
}

#[test]
fn test_load_zero_accl_and_accs_floors_accl_at_init() {
    // C:4041-4045 — with ACCS zero and ACCL loaded as 0, ACCL is floored to 0.1
    // before ACCS is derived: accs = 10 / 0.1 = 100.
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.vel().accl - 0.1).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
    assert!(
        (rec.vel().accs - 100.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
}

#[test]
fn test_load_zero_bacc_floors_bacc_at_init() {
    // C:4048-4053 — a loaded BACC of 0 is floored to 0.1.
    let mut rec = MotorRecord::new();
    rec.put_field("BACC", EpicsValue::Double(0.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert_eq!(rec.vel().bacc, 0.1);
}

#[test]
fn test_negative_bacc_backlash_leg_skips_set_accel() {
    // C 2278: the backlash rate is (bvel - vbase) / BACC with no floor of its
    // own, and init floors only a BACC of 0, so a loaded negative BACC gives a
    // negative rate and the in-range backlash leg skips SET_ACCEL (2529).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("VELO", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("BACC", EpicsValue::Double(-0.5)).unwrap();
    rec.init_record(1).unwrap();
    rec.retry.bdst = 1.0;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("VAL", EpicsValue::Double(0.5)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(
        effects.commands,
        [
            MotorCommand::SetVelocity { velocity: 100.0 },
            MotorCommand::SetVelBase { velocity: 0.0 },
            MotorCommand::MoveAbsolute {
                position: 50.0,
                min_velocity: 0.0,
                velocity: 100.0,
                acceleration: -200.0,
            }
        ]
    );
}

#[test]
fn test_negative_accl_move_skips_set_accel() {
    // C accEGUfromVelo (motorRecord.cc:483-497) divides by the raw ACCL and
    // init floors only an ACCL of 0 (4041), so a loaded negative ACCL gives a
    // negative rate and the move skips SET_ACCEL (2529).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.put_field("VELO", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(-0.5)).unwrap();
    rec.init_record(1).unwrap();
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("VAL", EpicsValue::Double(0.5)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveAbsolute { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    assert_eq!(accel, Some(-400.0));
}

#[test]
fn test_negative_accl_home_skips_set_accel() {
    // C 2048: (hvel - vbase) / ACCL, raw, so a negative ACCL skips SET_ACCEL
    // (2054) as the move does.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("HVEL", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(-0.5)).unwrap();

    rec.ctrl.homf = 1;
    let effects = rec.plan_motion(CommandSource::Homf);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::Home { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    assert_eq!(accel, Some(-3.0));
}

#[test]
fn test_load_negative_accl_derives_accs_at_init() {
    // C 4041-4046: init floors only an ACCL of 0, and updateACCSfromACCL
    // (515) divides by the negative one it keeps: accs = 10 / -0.5.
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(-0.5)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert_eq!((rec.vel().accl, rec.vel().accs), (-0.5, -20.0));
}

#[test]
fn test_accl_zero_from_accs_stands_in_for_the_divide_by_zero() {
    // An ACCS put derives ACCL 0 from a VELO of 0 (C 503). C then divides
    // by zero (2048): rs homes at the 0.1 floor's rate until a VELO put
    // derives ACCL from the ACCS kept.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VELO", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCS", EpicsValue::Double(5.0)).unwrap();
    assert_eq!(rec.vel().accl, 0.0);

    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("HVEL", EpicsValue::Double(2.0)).unwrap();
    rec.ctrl.homf = 1;
    let effects = rec.plan_motion(CommandSource::Homf);
    let accel = effects.commands.iter().find_map(|c| match c {
        MotorCommand::Home { acceleration, .. } => Some(*acceleration),
        _ => None,
    });
    assert_eq!(accel, Some(20.0));

    rec.put_field("VELO", EpicsValue::Double(4.0)).unwrap();
    assert_eq!((rec.vel().accs, rec.vel().accl), (5.0, 0.8));
}

#[test]
fn test_runtime_accl_accs_puts_cross_calc_after_init() {
    // The load gate must not disarm C's special() cross-calc: after init an
    // ACCL put re-derives ACCS (motorRecord.cc:2735-2742) and an ACCS put
    // re-derives ACCL (:2745-2752), with the <= 0 floors intact.
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    rec.put_field("ACCL", EpicsValue::Double(2.0)).unwrap();
    assert!(
        (rec.vel().accs - 5.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
    rec.put_field("ACCS", EpicsValue::Double(4.0)).unwrap();
    assert!(
        (rec.vel().accl - 2.5).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
    // Non-positive ACCL floors to 0.1 and re-derives ACCS.
    rec.put_field("ACCL", EpicsValue::Double(-1.0)).unwrap();
    assert!(
        (rec.vel().accl - 0.1).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
    assert!(
        (rec.vel().accs - 100.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
    // Non-positive ACCS is sanitized from ACCL (accs = velo/accl), not to 1.0.
    rec.put_field("ACCS", EpicsValue::Double(0.0)).unwrap();
    assert!(
        (rec.vel().accs - 100.0).abs() < 1e-9,
        "ACCS={}",
        rec.vel().accs
    );
    assert!(
        (rec.vel().accl - 0.1).abs() < 1e-9,
        "ACCL={}",
        rec.vel().accl
    );
}

#[test]
fn test_runtime_velo_s_puts_cross_calc_after_init() {
    // After init the C special() semantics apply: a VELO put re-derives S
    // and an S put re-derives VELO at the current UREV.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    assert!((rec.vel().s - 50.0).abs() < 1e-9, "S={}", rec.vel().s);
    rec.put_field("S", EpicsValue::Double(100.0)).unwrap();
    assert!(
        (rec.vel().velo - 20.0).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
}

#[test]
fn test_runtime_mres_change_rederives_velo_from_s() {
    // C velcheckB (motorRecord.cc:2855-2875): a runtime resolution change
    // keeps the rev-unit speeds invariant and re-derives the EGU speeds.
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(50.0)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.001)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    assert!((rec.vel().s - 250.0).abs() < 1e-9, "S={}", rec.vel().s);

    rec.put_field("MRES", EpicsValue::Double(0.002)).unwrap();
    // UREV = 0.002 × 200 = 0.4; VELO = UREV × S = 0.4 × 250 = 100
    assert!(
        (rec.conv.urev - 0.4).abs() < 1e-12,
        "UREV={}",
        rec.conv.urev
    );
    assert!((rec.vel().s - 250.0).abs() < 1e-9, "S={}", rec.vel().s);
    assert!(
        (rec.vel().velo - 100.0).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
}

// --- Resolution triple at init (C check_speed_and_resolution, motorRecord.cc:3905-3927) ---

#[test]
fn test_resolution_triple_default_init() {
    // Nothing configured: C forces MRES = 1.0 (3917-3921) and makes UREV
    // agree, UREV = MRES × SREV = 200 (3922-3927).
    let mut rec = MotorRecord::new();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert_eq!(rec.conv.srev, 200);
    assert!(
        (rec.conv.mres - 1.0).abs() < 1e-12,
        "MRES={}",
        rec.conv.mres
    );
    assert!(
        (rec.conv.urev - 200.0).abs() < 1e-9,
        "UREV={}",
        rec.conv.urev
    );
}

#[test]
fn test_resolution_init_urev_wins_over_loaded_mres() {
    // C 3912-3916: a nonzero loaded UREV derives MRES — regardless of the
    // order the .db listed the two fields (raw struct writes at load).
    for mres_first in [true, false] {
        let mut rec = MotorRecord::new();
        if mres_first {
            rec.put_field("MRES", EpicsValue::Double(0.1)).unwrap();
            rec.put_field("UREV", EpicsValue::Double(36.0)).unwrap();
        } else {
            rec.put_field("UREV", EpicsValue::Double(36.0)).unwrap();
            rec.put_field("MRES", EpicsValue::Double(0.1)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();

        assert!(
            (rec.conv.mres - 0.18).abs() < 1e-12,
            "mres_first={mres_first} MRES={}",
            rec.conv.mres
        );
        assert!(
            (rec.conv.urev - 36.0).abs() < 1e-12,
            "mres_first={mres_first} UREV={}",
            rec.conv.urev
        );
    }
}

#[test]
fn test_resolution_init_loaded_mres_and_srev_any_order() {
    // No UREV in the .db: the loaded MRES survives at the loaded SREV and
    // UREV is derived (C 3922-3927). Regression: the load-time SREV put
    // used to re-derive MRES from the mid-load UREV, so field(MRES)
    // followed by field(SREV,400) came up with MRES = 0.5×200/400 = 0.25.
    for mres_first in [true, false] {
        let mut rec = MotorRecord::new();
        if mres_first {
            rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
            rec.put_field("SREV", EpicsValue::Long(400)).unwrap();
        } else {
            rec.put_field("SREV", EpicsValue::Long(400)).unwrap();
            rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();

        assert_eq!(rec.conv.srev, 400);
        assert!(
            (rec.conv.mres - 0.5).abs() < 1e-12,
            "mres_first={mres_first} MRES={}",
            rec.conv.mres
        );
        assert!(
            (rec.conv.urev - 200.0).abs() < 1e-9,
            "mres_first={mres_first} UREV={}",
            rec.conv.urev
        );
    }
}

#[test]
fn test_resolution_init_nonpositive_srev_clamped() {
    // C 3905-3909: a loaded SREV <= 0 lands raw and init clamps it to 200.
    let mut rec = MotorRecord::new();
    rec.put_field("SREV", EpicsValue::Long(-5)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert_eq!(rec.conv.srev, 200);
    assert!(
        (rec.conv.mres - 0.5).abs() < 1e-12,
        "MRES={}",
        rec.conv.mres
    );
}

#[test]
fn test_runtime_srev_put_recomputes_mres_only() {
    // C special SREV (2913-2924): make MRES agree and break — UREV, the
    // EGU velocities and the dial limits are all left alone (only the
    // MRES/UREV cases run velcheckB and the limit rescale).
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(8.0)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    assert!(
        (rec.conv.urev - 100.0).abs() < 1e-9,
        "UREV={}",
        rec.conv.urev
    );
    assert!(
        (rec.limits.rhlm - 20.0).abs() < 1e-9,
        "RHLM={}",
        rec.limits.rhlm
    );

    rec.put_field("SREV", EpicsValue::Long(400)).unwrap();
    assert_eq!(rec.conv.srev, 400);
    assert!(
        (rec.conv.mres - 0.25).abs() < 1e-12,
        "MRES={}",
        rec.conv.mres
    );
    // UREV unchanged (C leaves it; the triple stays consistent).
    assert!(
        (rec.conv.urev - 100.0).abs() < 1e-9,
        "UREV={}",
        rec.conv.urev
    );
    // No velcheckB: VELO/S untouched.
    assert!(
        (rec.vel().velo - 8.0).abs() < 1e-9,
        "VELO={}",
        rec.vel().velo
    );
    assert!((rec.vel().s - 0.08).abs() < 1e-9, "S={}", rec.vel().s);
    // No limit rescale: DHLM stays, raw register stays.
    assert!(
        (rec.limits.dhlm - 10.0).abs() < 1e-9,
        "DHLM={}",
        rec.limits.dhlm
    );
    assert!(
        (rec.limits.rhlm - 20.0).abs() < 1e-9,
        "RHLM={}",
        rec.limits.rhlm
    );
}

#[test]
fn test_runtime_srev_nonpositive_clamped_to_200() {
    // C special SREV (2914-2918): a non-positive runtime put is clamped
    // to 200 (the old handler rejected it and kept the previous SREV).
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("SREV", EpicsValue::Long(400)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    assert!(
        (rec.conv.urev - 200.0).abs() < 1e-9,
        "UREV={}",
        rec.conv.urev
    );

    rec.put_field("SREV", EpicsValue::Long(-3)).unwrap();
    assert_eq!(rec.conv.srev, 200);
    assert!(
        (rec.conv.mres - 1.0).abs() < 1e-12,
        "MRES={}",
        rec.conv.mres
    );
}

// --- Initial LVIO (C init_record, motorRecord.cc:734-743) ---

/// The device's init and the rest of C init_record after it.
fn init_device_half(rec: &mut MotorRecord, status: &asyn_rs::interfaces::motor::MotorStatus) {
    rec.initial_readback(status);
    rec.post_init_finalize_undef(&mut 1).unwrap();
}

/// A done driver status whose readback is `drbv`, a whole step at MRES
/// 0.5, for the
/// init tail, which reads DRBV after the readback (C 720-743).
fn readback_at(drbv: f64) -> asyn_rs::interfaces::motor::MotorStatus {
    asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(drbv / 0.5)
    }
}

#[test]
fn test_initial_lvio_clear_when_limits_disabled() {
    // C 734-737: LVIO is explicitly cleared at init and the violation
    // check is skipped when the dial pair is disabled (DHLM == DLLM ==
    // 0). Regression: the Rust default was lvio: true, so a
    // never-processed record served LVIO = 1.
    let mut rec = MotorRecord::new();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    init_device_half(&mut rec, &readback_at(5.0));
    assert!(rec.limits.lvio == 0);
}

#[test]
fn test_initial_lvio_set_when_drbv_outside_limits() {
    // C 738-743: an initial dial readback beyond DHLM + MRES raises
    // LVIO at init, before any processing.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    init_device_half(&mut rec, &readback_at(11.0));
    assert!(
        rec.limits.lvio != 0,
        "DRBV=11.0 > DHLM+MRES=10.5 must set LVIO"
    );
}

#[test]
fn test_initial_lvio_respects_mres_slop() {
    // C 738: the comparison allows one MRES of slop — a readback inside
    // DHLM + MRES does not violate.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    init_device_half(&mut rec, &readback_at(10.5));
    assert!(
        rec.limits.lvio == 0,
        "DRBV=10.5 <= DHLM+MRES=10.5 must not set LVIO"
    );
}

#[test]
fn test_initial_lvio_set_on_inverted_limits() {
    // C 739: DLLM > DHLM raises LVIO at init regardless of the readback.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(-5.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(0.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    init_device_half(&mut rec, &readback_at(-2.0));
    assert!(rec.limits.lvio != 0);
}

/// C init_record ends in MARK(M_MSTA); monitor() (745-747), whose MSTA
/// block sets CNEN from EA_POSITION on a GAIN_SUPPORT axis (3541-3548).
#[test]
fn test_init_monitor_derives_cnen_from_msta() {
    for powered in [true, false] {
        let mut rec = MotorRecord::new();
        rec.ctrl.cnen = i16::from(!powered);
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        init_device_half(
            &mut rec,
            &asyn_rs::interfaces::motor::MotorStatus {
                done: true,
                powered,
                gain_support: true,
                ..Default::default()
            },
        );
        assert_eq!(
            rec.get_field("CNEN"),
            Some(EpicsValue::Short(i16::from(powered)))
        );
    }
}

#[test]
fn test_eres_seeded_from_mres_at_init() {
    // C init_record 692-696: ERES == 0 is seeded from MRES once the
    // device init has returned —
    // whether the .db never set it or loaded an explicit 0, and
    // regardless of where MRES appeared in the load order. Regression:
    // the load-time ERES put mapped 0 -> the mid-load MRES (default
    // 1.0 when field(ERES) preceded field(MRES)).
    // Unset ERES.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.25)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.initial_readback(&asyn_rs::interfaces::motor::MotorStatus::default());
    assert_eq!(rec.conv.eres, 0.25);

    // Explicit zero ERES loaded before MRES.
    let mut rec = MotorRecord::new();
    rec.put_field("ERES", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.25)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.initial_readback(&asyn_rs::interfaces::motor::MotorStatus::default());
    assert_eq!(rec.conv.eres, 0.25);

    // A configured nonzero ERES survives.
    let mut rec = MotorRecord::new();
    rec.put_field("ERES", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("MRES", EpicsValue::Double(0.25)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.initial_readback(&asyn_rs::interfaces::motor::MotorStatus::default());
    assert_eq!(rec.conv.eres, 0.5);
}

#[test]
fn test_runtime_eres_zero_put_maps_to_mres() {
    // C special ERES (2927-2929): a runtime put of 0 maps to MRES.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.25)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("ERES", EpicsValue::Double(0.002)).unwrap();
    assert_eq!(rec.conv.eres, 0.002);
    rec.put_field("ERES", EpicsValue::Double(0.0)).unwrap();
    assert_eq!(rec.conv.eres, 0.25);
}

/// C special MRES (2834-2842) stores a runtime 0 and derives UREV and VELO
/// 0 from it. Rust keeps MRES nonzero (has_step), so the put is refused
/// and the client is told, not answered with success.
#[test]
fn a_runtime_mres_put_of_zero_fails_and_changes_nothing() {
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    let state = |r: &MotorRecord| {
        (
            r.conv.mres,
            r.conv.urev,
            r.vel().velo,
            r.internal.res_reanchor,
        )
    };
    let before = state(&rec);
    let err = rec.put_field("MRES", EpicsValue::Double(0.0)).unwrap_err();
    assert!(err.to_string().contains("MRES"), "{err}");
    assert_eq!(state(&rec), before);
}

#[test]
fn test_resolution_init_zero_mres_forced_to_one() {
    // C 3917-3921: an explicitly loaded MRES of 0 lands raw and init
    // forces 1.0.
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.0)).unwrap();
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();

    assert!(
        (rec.conv.mres - 1.0).abs() < 1e-12,
        "MRES={}",
        rec.conv.mres
    );
    assert!(
        (rec.conv.urev - 200.0).abs() < 1e-9,
        "UREV={}",
        rec.conv.urev
    );
}

#[test]
fn a_resolution_put_that_is_not_finite_is_refused() {
    // The C oracle on motorSim applies each: MRES nan leaves UREV, VELO,
    // VBAS, BVEL, the limits, RBV and DRBV NaN and RMP -2147483648; UREV
    // inf makes MRES inf; ERES keeps the NaN or inf; RRES keeps it, and
    // with URIP RRBV and DRBV read 0 whatever RDBL holds. An MRES of 1e307
    // makes UREV (MRES * SREV 200) inf.
    for (field, v) in [
        ("MRES", f64::NAN),
        ("MRES", f64::INFINITY),
        ("MRES", f64::NEG_INFINITY),
        ("MRES", 1e307),
        ("UREV", f64::NAN),
        ("UREV", f64::INFINITY),
        ("ERES", f64::NAN),
        ("ERES", f64::NEG_INFINITY),
        ("RRES", f64::NAN),
        ("RRES", f64::INFINITY),
        ("RRES", f64::NEG_INFINITY),
    ] {
        let mut rec = MotorRecord::new();
        for (f, load) in [
            ("MRES", 0.01),
            ("ERES", 0.01),
            ("RRES", 0.01),
            ("DHLM", 10.0),
            ("DLLM", -10.0),
        ] {
            rec.put_field(f, EpicsValue::Double(load)).unwrap();
        }
        rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        let state = |r: &MotorRecord| {
            let (c, v, l) = (&r.conv, r.vel(), &r.limits);
            (
                [c.mres, c.urev, c.eres, c.rres, v.velo, v.vbas, v.bvel],
                [l.dhlm, l.dllm, l.hlm, l.llm],
                r.internal.res_reanchor,
            )
        };
        let before = state(&rec);
        rec.put_field(field, EpicsValue::Double(v)).unwrap_err();
        assert_eq!(state(&rec), before, "{field} {v}");
    }
}

#[test]
fn a_resolution_put_whose_mres_underflows_is_refused() {
    // The C oracle on motorSim (a calcout link put, a binary double as a
    // CA client sends) applies each and leaves MRES 0: UREV 1e-322 at
    // SREV 200, and SREV 2147483647 at a UREV of 1e-315. The dial and user
    // limits go 0 and a VAL put then moves nothing.
    for (urev, field, v) in [
        (None, "UREV", EpicsValue::Double(1e-322)),
        (Some(1e-315), "SREV", EpicsValue::Long(i32::MAX)),
    ] {
        let mut rec = MotorRecord::new();
        for (f, load) in [("MRES", 0.01), ("DHLM", 10.0), ("DLLM", -10.0)] {
            rec.put_field(f, EpicsValue::Double(load)).unwrap();
        }
        rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        if let Some(urev) = urev {
            rec.put_field("UREV", EpicsValue::Double(urev)).unwrap();
            assert_ne!(rec.conv.mres, 0.0, "UREV {urev}");
        }
        let state = |r: &MotorRecord| {
            let (c, v, l) = (&r.conv, r.vel(), &r.limits);
            (
                (c.mres, c.urev, c.srev),
                [v.velo, v.vbas, v.bvel],
                [l.dhlm, l.dllm, l.hlm, l.llm],
                r.internal.res_reanchor,
            )
        };
        let before = state(&rec);
        rec.put_field(field, v.clone()).unwrap_err();
        assert_eq!(state(&rec), before, "{field} {v:?}");
    }
}

#[test]
fn a_resolution_put_that_overflows_a_speed_or_limit_is_refused() {
    // The C oracle on motorSim (VELO 1, DHLM 100, DLLM -100 at MRES 0.001)
    // applies each: UREV 1e308 makes VELO infinite, MRES 1e305 DHLM, and
    // MRES 1e303 at OFF 1e308 HLM. One case per value: the speeds (no
    // limits), the dial limits (VELO stays 1e308), the user limits.
    for (limit, off, field, v) in [
        (0.0, None, "UREV", 1e308),
        (100.0, None, "MRES", 1e305),
        (100.0, Some(1e308), "MRES", 1e303),
    ] {
        let mut rec = MotorRecord::new();
        for (f, load) in [("MRES", 0.001), ("DHLM", limit), ("DLLM", -limit)] {
            rec.put_field(f, EpicsValue::Double(load)).unwrap();
        }
        rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        if let Some(off) = off {
            rec.put_field("OFF", EpicsValue::Double(off)).unwrap();
            assert_eq!(rec.pos.off, off);
        }
        let state = |r: &MotorRecord| {
            let (c, v, l) = (&r.conv, r.vel(), &r.limits);
            (
                (c.mres, c.urev),
                [v.velo, v.vbas, v.bvel, v.vmax],
                [l.dhlm, l.dllm, l.hlm, l.llm],
                r.retry.rdbd,
                r.internal.res_reanchor,
            )
        };
        let before = state(&rec);
        rec.put_field(field, EpicsValue::Double(v)).unwrap_err();
        assert_eq!(state(&rec), before, "{field} {v}");
    }
}

/// A limit left open in the .db (DHLM inf, DLLM -inf) stays open under a
/// resolution put, as in C: raw inf times MRES. The other side of a mixed
/// pair follows MRES, and under MRES < 0 the open side swaps with its sign.
#[test]
fn a_resolution_put_keeps_an_open_limit_open() {
    let inf = f64::INFINITY;
    for (loaded, field, v, limits) in [
        ((inf, -inf), "MRES", 0.02, (inf, -inf)),
        ((inf, -inf), "UREV", 4.0, (inf, -inf)),
        ((inf, -inf), "MRES", -0.01, (inf, -inf)),
        ((50.0, -inf), "MRES", 0.02, (100.0, -inf)),
        ((50.0, -inf), "MRES", -0.01, (inf, -50.0)),
        ((inf, -50.0), "UREV", 4.0, (inf, -100.0)),
    ] {
        let mut rec = MotorRecord::new();
        for (f, load) in [("MRES", 0.01), ("DHLM", loaded.0), ("DLLM", loaded.1)] {
            rec.put_field(f, EpicsValue::Double(load)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        rec.set_dial_limit(true);
        rec.set_dial_limit(false);
        rec.put_field("OFF", EpicsValue::Double(1.0)).unwrap();
        rec.put_field(field, EpicsValue::Double(v)).unwrap();
        let l = &rec.limits;
        let case = format!("{loaded:?} {field} {v}");
        assert_eq!((l.dhlm, l.dllm), limits, "{case}");
        assert_eq!((l.hlm, l.llm), (limits.0 + 1.0, limits.1 + 1.0), "{case}");
    }
}

/// autosave's pass 1 stores DHLM or DLLM alone, over a limit its .db left open.
#[test]
fn a_limit_restored_over_an_open_one_follows_a_resolution_put() {
    const NAN: f64 = f64::NAN;
    const INF: f64 = f64::INFINITY;
    for mres in [0.01, -0.01] {
        for (field, loaded, restored, other) in [
            ("DHLM", NAN, 10.0, -50.0),
            ("DHLM", INF, 10.0, -50.0),
            ("DLLM", NAN, -10.0, 50.0),
            ("DLLM", -INF, -10.0, 50.0),
        ] {
            for (put, v, scale) in [
                ("MRES", 0.02, 2.0),
                ("MRES", -0.02, 2.0),
                ("UREV", 4.0, 2.0),
            ] {
                let high = field == "DHLM";
                let beside = if high { "DLLM" } else { "DHLM" };
                let mut rec = MotorRecord::new();
                for (f, load) in [("MRES", mres), (field, loaded), (beside, other)] {
                    rec.load_field(f, EpicsValue::Double(load)).unwrap();
                }
                rec.init_record(0).unwrap();
                rec.init_record(1).unwrap();
                rec.set_dial_limit(true);
                rec.set_dial_limit(false);
                rec.load_field(field, EpicsValue::Double(restored)).unwrap();
                let case = format!("MRES {mres} {field} {loaded}: {put} {v}");
                rec.put_field(put, EpicsValue::Double(v)).expect(&case);
                let (dhlm, dllm) = if high {
                    (restored, other)
                } else {
                    (other, restored)
                };
                let want = if (rec.conv.mres < 0.0) == (mres < 0.0) {
                    (dhlm * scale, dllm * scale)
                } else {
                    (-dllm * scale, -dhlm * scale)
                };
                let l = &rec.limits;
                assert!((l.dhlm - want.0).abs() < 1e-9, "{case}: {}", l.dhlm);
                assert!((l.dllm - want.1).abs() < 1e-9, "{case}: {}", l.dllm);
            }
        }
    }
}

/// An open limit does not excuse the other one: 50 at MRES 0.01 overflows at
/// 1e306, as in `a_resolution_put_that_overflows_a_speed_or_limit_is_refused`.
#[test]
fn a_resolution_put_that_overflows_the_closed_limit_is_refused() {
    let mut rec = MotorRecord::new();
    for (f, load) in [
        ("MRES", 0.01),
        ("DHLM", 5000.0),
        ("DLLM", f64::NEG_INFINITY),
    ] {
        rec.put_field(f, EpicsValue::Double(load)).unwrap();
    }
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("MRES", EpicsValue::Double(8e305))
        .unwrap_err();
    assert_eq!(rec.conv.mres, 0.01);
    assert_eq!(
        (rec.limits.dhlm, rec.limits.dllm),
        (5000.0, f64::NEG_INFINITY)
    );
}

/// A raw limit is infinite too where DHLM / MRES overflowed: that limit is
/// closed, and a put that would open it is refused.
#[test]
fn a_resolution_put_opens_no_limit_whose_raw_limit_overflowed() {
    for mres in [0.01, -0.01] {
        for (dhlm, dllm) in [(1e307, -50.0), (50.0, -1e307)] {
            for (field, v) in [("MRES", 0.02), ("MRES", -0.02), ("UREV", 4.0)] {
                let mut rec = MotorRecord::new();
                for (f, load) in [("MRES", mres), ("DHLM", dhlm), ("DLLM", dllm)] {
                    rec.put_field(f, EpicsValue::Double(load)).unwrap();
                }
                rec.init_record(0).unwrap();
                rec.init_record(1).unwrap();
                rec.set_dial_limit(true);
                rec.set_dial_limit(false);
                let case = format!("MRES {mres} DHLM {dhlm} DLLM {dllm}: {field} {v}");
                assert!(
                    rec.limits.rhlm.is_infinite() != rec.limits.rllm.is_infinite(),
                    "{case}"
                );
                rec.put_field(field, EpicsValue::Double(v)).unwrap_err();
                let l = &rec.limits;
                assert_eq!(
                    (rec.conv.mres, l.dhlm, l.dllm),
                    (mres, dhlm, dllm),
                    "{case}"
                );
            }
        }
    }
}

const SETTINGS: [&str; 14] = [
    "HLM", "LLM", "DHLM", "DLLM", "RHLM", "RLLM", "RDBD", "SPDB", "FRAC", "PCOF", "ICOF", "DCOF",
    "BDST", "DLY",
];

/// A record past init with every one of [`SETTINGS`] off its default.
fn settled_record() -> MotorRecord {
    let mut rec = MotorRecord::new();
    for (f, v) in [
        ("MRES", 0.01),
        ("DHLM", 10.0),
        ("DLLM", -10.0),
        ("RDBD", 0.5),
        ("SPDB", 0.25),
        ("FRAC", 0.5),
        ("PCOF", 0.5),
        ("ICOF", 0.5),
        ("DCOF", 0.5),
        ("BDST", 0.5),
        ("DLY", 0.5),
    ] {
        rec.put_field(f, EpicsValue::Double(v)).unwrap();
    }
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec.set_dial_limit(true);
    rec.set_dial_limit(false);
    rec
}

fn settings(rec: &MotorRecord) -> [f64; 14] {
    SETTINGS.map(|f| rec.get_field(f).unwrap().to_f64().unwrap())
}

/// The C oracle on motorSim stores each NaN and answers success.
#[test]
fn a_nan_limit_deadband_or_gain_is_refused_from_a_put_and_a_restore() {
    for field in SETTINGS {
        let mut rec = settled_record();
        let before = settings(&rec);
        let nan = EpicsValue::Double(f64::NAN);
        rec.put_field(field, nan.clone()).unwrap_err();
        if !["HLM", "LLM", "DHLM", "DLLM"].contains(&field) {
            rec.load_field(field, nan).unwrap_err();
        }
        assert_eq!(settings(&rec), before, "{field}");
    }
}

#[test]
fn an_infinite_setting_is_refused_only_where_it_never_ends() {
    for inf in [f64::INFINITY, f64::NEG_INFINITY] {
        for field in ["BDST", "DLY"] {
            let mut rec = settled_record();
            let before = settings(&rec);
            rec.put_field(field, EpicsValue::Double(inf)).unwrap_err();
            assert_eq!(settings(&rec), before, "{field} {inf}");
        }
        for (field, stored) in [
            ("HLM", inf),
            ("LLM", inf),
            ("DHLM", inf),
            ("DLLM", inf),
            ("FRAC", if inf > 0.0 { 1.5 } else { 0.1f32.into() }),
        ] {
            let mut rec = settled_record();
            rec.put_field(field, EpicsValue::Double(inf)).unwrap();
            let read = rec.get_field(field).unwrap().to_f64().unwrap();
            assert_eq!(read, stored, "{field} {inf}");
        }
    }
}

#[test]
fn a_loaded_setting_that_is_not_a_number_takes_its_default() {
    let loaded = |loads: &[(&str, f64)]| {
        let mut rec = MotorRecord::new();
        rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
        for &(f, v) in loads {
            rec.put_field(f, EpicsValue::Double(v)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        settings(&rec)
    };
    let unset = loaded(&[]);
    for field in SETTINGS {
        if ["DHLM", "DLLM", "RHLM", "RLLM"].contains(&field) {
            continue;
        }
        assert_eq!(loaded(&[(field, f64::NAN)]), unset, "{field}");
    }
    assert_eq!(loaded(&[("BDST", f64::INFINITY)]), unset);
    let (dhlm, dllm) = (2, 3);
    let open = loaded(&[
        ("DHLM", f64::INFINITY),
        ("DLLM", f64::NEG_INFINITY),
        ("RDBD", f64::NAN),
    ]);
    assert_eq!((open[dhlm], open[dllm]), (f64::INFINITY, f64::NEG_INFINITY));
}

/// The C oracle on motorSim: the limits it holds, its NaN read as open, and
/// the LVIO of VAL 5, -5, 40 and -40.
#[test]
fn a_dial_limit_loaded_as_nan_is_open() {
    const NAN: f64 = f64::NAN;
    const INF: f64 = f64::INFINITY;
    for (mres, loads, dhlm, dllm, lvio) in [
        (
            0.001,
            &[("DHLM", NAN), ("DLLM", -10.0)][..],
            INF,
            -10.0,
            [0, 0, 0, 1],
        ),
        (
            0.001,
            &[("DHLM", 10.0), ("DLLM", NAN)],
            10.0,
            -INF,
            [0, 0, 1, 0],
        ),
        (
            0.001,
            &[("DHLM", NAN), ("DLLM", NAN)],
            INF,
            -INF,
            [0, 0, 0, 0],
        ),
        (0.001, &[("DHLM", NAN)], INF, 0.0, [0, 1, 0, 1]),
        (0.001, &[("DLLM", NAN)], 0.0, -INF, [1, 0, 1, 0]),
        // A raw limit wins over the dial one, and crosses at MRES < 0.
        (
            0.001,
            &[("RHLM", NAN), ("DHLM", 3.0), ("DLLM", -10.0)],
            INF,
            -10.0,
            [0, 0, 0, 1],
        ),
        (
            0.001,
            &[("RLLM", NAN), ("DHLM", 10.0), ("DLLM", -3.0)],
            10.0,
            -INF,
            [0, 0, 1, 0],
        ),
        (
            -0.001,
            &[("RHLM", NAN), ("DHLM", 10.0), ("DLLM", -3.0)],
            10.0,
            -INF,
            [0, 0, 1, 0],
        ),
        (
            -0.001,
            &[("RLLM", NAN), ("DHLM", 3.0), ("DLLM", -10.0)],
            INF,
            -10.0,
            [0, 0, 0, 1],
        ),
        (
            0.001,
            &[("DHLM", NAN), ("RHLM", 4000.0), ("DLLM", -10.0)],
            4.0,
            -10.0,
            [1, 0, 1, 1],
        ),
    ] {
        let loaded = || {
            let mut rec = MotorRecord::new();
            for &(f, v) in [("MRES", mres)].iter().chain(loads) {
                rec.load_field(f, EpicsValue::Double(v)).unwrap();
            }
            rec.init_record(0).unwrap();
            rec.init_record(1).unwrap();
            rec.set_dial_limit(true);
            rec.set_dial_limit(false);
            rec
        };
        let l = loaded().limits;
        let case = format!("MRES {mres} {loads:?}");
        assert_eq!(
            [l.dhlm, l.dllm, l.hlm, l.llm],
            [dhlm, dllm, dhlm, dllm],
            "{case}"
        );
        let raw = if mres > 0.0 {
            (dhlm / mres, dllm / mres)
        } else {
            (dllm / mres, dhlm / mres)
        };
        assert_eq!((l.rhlm, l.rllm), raw, "{case}");
        let moves = [5.0, -5.0, 40.0, -40.0].map(|v| {
            let mut rec = loaded();
            rec.put_field("VAL", EpicsValue::Double(v)).unwrap();
            let sent = !rec.plan_motion(CommandSource::Val).commands.is_empty();
            assert_eq!(sent, rec.limits.lvio == 0, "{case} VAL {v}");
            rec.limits.lvio
        });
        assert_eq!(moves, lvio, "{case}");
    }
}

/// autosave's pass 1 writes the field alone (dbrestore.c:222-268).
#[test]
fn a_limit_restored_as_nan_after_init_is_open() {
    for (field, open, jog) in [
        ("HLM", f64::INFINITY, Some(("JOGF", 9.9))),
        ("LLM", f64::NEG_INFINITY, Some(("JOGR", -9.9))),
        ("DHLM", f64::INFINITY, None),
        ("DLLM", f64::NEG_INFINITY, None),
    ] {
        let restored = |v: f64| {
            let mut rec = settled_record();
            rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
            rec.limits.lvio = 0;
            rec.load_field(field, EpicsValue::Double(v)).unwrap();
            rec
        };
        let mut want = settings(&restored(0.0));
        want[SETTINGS.iter().position(|f| *f == field).unwrap()] = open;
        assert_eq!(settings(&restored(f64::NAN)), want, "{field}");
        let refused = |mut rec: MotorRecord| {
            if let Some((button, val)) = jog {
                (rec.pos.val, rec.pos.dval) = (val, val);
                rec.put_field(button, EpicsValue::Short(1)).unwrap();
                let source = [CommandSource::Jogf, CommandSource::Jogr];
                rec.plan_motion(source[usize::from(button == "JOGR")]);
            } else {
                let v = if field == "DHLM" { 40.0 } else { -40.0 };
                rec.put_field("VAL", EpicsValue::Double(v)).unwrap();
                rec.plan_motion(CommandSource::Val);
            }
            rec.limits.lvio != 0
        };
        assert!(refused(restored(10.0 * open.signum())), "{field} 10");
        assert!(!refused(restored(f64::NAN)), "{field} NaN");
    }
}

#[test]
fn a_loaded_resolution_that_is_not_finite_takes_its_default() {
    // The C oracle on motorSim keeps each load: MRES nan leaves UREV,
    // ERES, RBV, DRBV and DVAL NaN; UREV inf makes MRES and ERES inf and
    // the readback -nan; ERES nan and RRES inf stay. An MRES of 1e307
    // makes UREV (MRES * SREV 200) inf.
    use asyn_rs::interfaces::motor::MotorStatus;
    let cases = [
        (&[("MRES", f64::NAN)][..], [1.0, 200.0, 1.0, 0.0]),
        (&[("MRES", 1e307)], [1.0, 200.0, 1.0, 0.0]),
        (
            &[("MRES", 0.01), ("UREV", f64::INFINITY)],
            [0.01, 2.0, 0.01, 0.0],
        ),
        (
            &[("MRES", 0.01), ("UREV", f64::NAN)],
            [0.01, 2.0, 0.01, 0.0],
        ),
        (
            &[("MRES", 0.01), ("ERES", f64::NAN)],
            [0.01, 2.0, 0.01, 0.0],
        ),
        (
            &[("MRES", 0.01), ("RRES", f64::INFINITY)],
            [0.01, 2.0, 0.01, 0.0],
        ),
    ];
    for (loads, resolution) in cases {
        let mut rec = MotorRecord::new();
        for &(f, v) in loads {
            rec.put_field(f, EpicsValue::Double(v)).unwrap();
        }
        rec.init_record(0).unwrap();
        rec.init_record(1).unwrap();
        rec.initial_readback(&MotorStatus {
            done: true,
            ..MotorStatus::default().with_position(100.0)
        });
        let c = &rec.conv;
        assert_eq!([c.mres, c.urev, c.eres, c.rres], resolution, "{loads:?}");
        let drbv = 100.0 * resolution[0];
        let p = &rec.pos;
        assert_eq!([p.drbv, p.rbv, p.dval], [drbv; 3], "{loads:?}");
    }
}

const VELOCITY_FIELDS: [&str; 14] = [
    "VELO", "VBAS", "VMAX", "S", "SBAS", "SMAX", "ACCL", "ACCS", "BVEL", "BACC", "HVEL", "JVEL",
    "JAR", "SBAK",
];

fn velocity_state(r: &MotorRecord) -> ([f64; 14], AccsUsed, u64, usize) {
    let v = r.vel();
    (
        [
            v.velo, v.vbas, v.vmax, v.s, v.sbas, v.smax, v.accl, v.accs, v.bvel, v.bacc, v.hvel,
            v.jvel, v.jar, v.sbak,
        ],
        v.accu,
        r.internal.put_posted,
        r.internal.put_post_values.len(),
    )
}

fn velocity_record(mres: f64, vmax: f64) -> MotorRecord {
    let mut rec = MotorRecord::new();
    for (f, v) in [("MRES", mres), ("VMAX", vmax), ("VELO", 1.0)] {
        rec.put_field(f, EpicsValue::Double(v)).unwrap();
    }
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec
}

#[test]
fn a_velocity_put_that_is_not_finite_is_refused() {
    // C special() stores each and derives from it: a NaN, or an infinity
    // no VMAX ceiling clamps, lands in the field or its partner.
    for field in VELOCITY_FIELDS {
        for (vmax, v) in [(0.0, f64::NAN), (0.0, f64::INFINITY), (10.0, f64::NAN)] {
            let mut rec = velocity_record(0.01, vmax);
            let before = velocity_state(&rec);
            rec.put_field(field, EpicsValue::Double(v)).unwrap_err();
            assert_eq!(velocity_state(&rec), before, "{field} {v} VMAX {vmax}");
        }
    }
}

#[test]
fn a_velocity_put_that_a_clamp_makes_finite_applies() {
    // The gate is on what special() leaves, not on the value put.
    for (vmax, field, v, stored) in [
        (10.0, "VELO", f64::INFINITY, 10.0),
        (0.0, "VBAS", f64::NEG_INFINITY, 0.0),
        (0.0, "ACCL", f64::NEG_INFINITY, 0.1),
        (0.0, "BACC", f64::NEG_INFINITY, 0.1),
    ] {
        let mut rec = velocity_record(0.01, vmax);
        rec.put_field(field, EpicsValue::Double(v)).unwrap();
        assert_eq!(
            rec.get_field(field),
            Some(EpicsValue::Double(stored)),
            "{field} {v}"
        );
    }
}

#[test]
fn a_velocity_put_whose_derivation_overflows_is_refused() {
    // |UREV|·S (2704, and SBAS/SMAX/SBAK alike) at a UREV of 1e300, the
    // VELO/ACCL quotient (515, 503) at an ACCL or ACCS of 1e-320, and the
    // JAR fallback JVEL/0.1 (3074-3078) at a JVEL of 1e308.
    for (mres, jvel, field, v) in [
        (5e297, None, "S", 1e10),
        (5e297, None, "SBAS", 1e10),
        (5e297, None, "SMAX", 1e10),
        (5e297, None, "SBAK", 1e10),
        (0.01, None, "ACCL", 1e-320),
        (0.01, None, "ACCS", 1e-320),
        (0.01, Some(1e308), "JAR", -1.0),
    ] {
        let mut rec = velocity_record(mres, 0.0);
        if let Some(jvel) = jvel {
            rec.put_field("JVEL", EpicsValue::Double(jvel)).unwrap();
            assert_eq!(rec.vel().jvel, jvel);
        }
        let before = velocity_state(&rec);
        rec.put_field(field, EpicsValue::Double(v)).unwrap_err();
        assert_eq!(velocity_state(&rec), before, "{field} {v}");
    }
}

fn loaded_speeds(accu: i16, loads: &[(&str, f64)]) -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.put_field("ACCU", EpicsValue::Short(accu)).unwrap();
    for &(f, v) in loads {
        rec.put_field(f, EpicsValue::Double(v)).unwrap();
    }
    rec.init_record(0).unwrap();
    rec.init_record(1).unwrap();
    rec
}

fn speed(rec: &MotorRecord, field: &str) -> f64 {
    rec.get_field(field).unwrap().to_f64().unwrap()
}

#[test]
fn a_loaded_speed_that_is_not_finite_takes_its_default_and_no_other_does() {
    // check_speed_and_resolution keeps each: S 2 at UREV 1e308 makes VELO
    // infinite (3958), a NaN VELO stays, and ACCL 1e-320 makes ACCS
    // infinite (4046).
    let (nan, inf) = (f64::NAN, f64::INFINITY);
    for (loads, kept) in [
        (
            &[("UREV", 1e308), ("S", 2.0), ("HVEL", 3.0)][..],
            &[("S", 0.0), ("VELO", 0.0), ("ACCL", 0.2), ("HVEL", 3.0)][..],
        ),
        (
            &[("VMAX", 10.0), ("VELO", nan), ("ACCL", 0.3), ("JVEL", 3.0)],
            &[("VMAX", 10.0), ("VELO", 0.0), ("ACCL", 0.3), ("JVEL", 3.0)],
        ),
        (
            &[("VMAX", 10.0), ("VELO", inf)],
            &[("VMAX", 10.0), ("VELO", 10.0)],
        ),
        (
            &[("VMAX", inf), ("VELO", 5.0)],
            &[("VMAX", 0.0), ("VELO", 5.0)],
        ),
        (
            &[("VELO", 1.0), ("ACCL", 1e-320)],
            &[("VELO", 1.0), ("ACCL", 0.2), ("ACCS", 5.0)],
        ),
        (
            &[("VELO", 1.0), ("ACCL", 0.5), ("ACCS", 1e-320)],
            &[("VELO", 1.0), ("ACCL", 0.5), ("ACCS", 2.0)],
        ),
        (
            &[("VELO", 1.0), ("HVEL", nan), ("BACC", inf), ("JAR", nan)],
            &[("VELO", 1.0), ("HVEL", 0.0), ("BACC", 0.5), ("JAR", 5.0)],
        ),
    ] {
        for accu in [0, 1] {
            let rec = loaded_speeds(accu, loads);
            for &(f, v) in kept {
                assert_eq!(speed(&rec, f), v, "{loads:?} ACCU {accu}: {f}");
            }
            assert_eq!(rec.vel().accu, AccsUsed(accu), "{loads:?}");
        }
    }
}

#[test]
fn a_restored_speed_that_is_not_finite_is_refused() {
    for field in VELOCITY_FIELDS {
        for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut rec = velocity_record(0.01, 10.0);
            let before = velocity_state(&rec);
            rec.load_field(field, EpicsValue::Double(v)).unwrap_err();
            assert_eq!(velocity_state(&rec), before, "{field} {v}");
        }
    }
}

/// What special() posts itself for `put` ("FIELD value"), in its order.
fn special_posts(rec: &mut MotorRecord, field: &str, v: EpicsValue) -> Vec<(&'static str, f64)> {
    rec.put_field(field, v.clone()).unwrap();
    assert!(rec.take_cycle_posted_fields().is_empty(), "{field} {v:?}");
    std::mem::take(&mut rec.internal.put_post_values)
        .into_iter()
        .map(|post| {
            assert_eq!(
                post.mask,
                EventMask::VALUE | EventMask::LOG,
                "{field} {v:?}"
            );
            (post.field, post.value.to_f64().unwrap())
        })
        .collect()
}

/// special() posts SET, FOFF and URIP at every such put (2934-2984), moved or
/// not and whatever was written.
#[test]
fn a_put_that_sets_another_switch_posts_it_as_the_oracle_does() {
    let mut rec = settled_record();
    for (put, value, posts) in [
        ("SSET", 1, &[("SET", 1.0)][..]),
        ("SSET", 1, &[("SET", 1.0)]),
        ("SUSE", 1, &[("SET", 0.0)]),
        ("SUSE", 0, &[("SET", 0.0)]),
        ("SSET", 0, &[("SET", 1.0)]),
        ("FOF", 1, &[("FOFF", 1.0)]),
        ("FOF", 0, &[("FOFF", 1.0)]),
        ("VOF", 1, &[("FOFF", 0.0)]),
        ("VOF", 1, &[("FOFF", 0.0)]),
        ("SET", 1, &[]),
        ("SET", 0, &[]),
        ("FOFF", 1, &[]),
        ("FOFF", 0, &[]),
    ] {
        let got = special_posts(&mut rec, put, EpicsValue::Short(value));
        assert_eq!(got, posts, "{put} {value}");
    }
    rec.stat.msta |= MstaFlags::ENCODER_PRESENT;
    for (put, value, posts) in [
        ("URIP", 1, &[][..]),
        ("UEIP", 0, &[]),
        ("UEIP", 1, &[("URIP", 0.0)]),
        ("UEIP", 1, &[]),
    ] {
        let got = special_posts(&mut rec, put, EpicsValue::Short(value));
        assert_eq!(got, posts, "{put} {value}");
    }
}

/// The posts a camonitor on the motorSim record shows ahead of the put
/// field's own, each table one run of puts.
#[test]
fn a_speed_or_resolution_put_posts_what_it_derives_as_the_oracle_does() {
    type Puts = &'static [(&'static str, &'static str)];
    let runs: [(i16, f64, Puts); 3] = [
        (
            0,
            0.01,
            &[
                ("VELO 6", "ACCS 10, S 3"),
                ("VELO 6", ""),
                ("S 2", "VELO 4, ACCS 6"),
                ("ACCL 1", "ACCS 3"),
                ("ACCS 10", "ACCL 0.3"),
                ("VBAS 2", "SBAS 1, ACCS 6.66667"),
                ("SBAS 0.5", "VBAS 1, ACCS 10"),
                ("VMAX 8", "SMAX 4"),
                ("SMAX 5", "VMAX 10"),
                ("BVEL 5", "SBAK 2.5"),
                ("SBAK 1", "BVEL 2"),
                ("JVEL 7", ""),
                ("HVEL 2", ""),
                ("BACC 0.2", ""),
                ("JAR 5", ""),
                ("VELO 20", "VELO 10, ACCS 30, S 5"),
                ("S 0.1", "S 0.5, VELO 1, ACCS 3.33333"),
                ("ACCL 0", "ACCL 0.1, ACCS 10"),
                ("ACCS -2", "ACCS 10"),
                ("BVEL 20", "BVEL 10, SBAK 5"),
                ("SBAK 0.1", "SBAK 0.5, BVEL 1"),
                ("JVEL 20", "JVEL 10"),
                ("HVEL 0.1", "HVEL 1"),
                ("BACC 0", "BACC 0.1"),
                ("JAR 0", ""),
                (
                    "VBAS 7",
                    "SBAS 3.5, VELO 7, S 3.5, BVEL 7, SBAK 3.5, HVEL 7",
                ),
                (
                    "VBAS 12",
                    "SBAS 6, ACCS 70, VMAX 12, SMAX 6, VELO 12, S 6, BVEL 12, SBAK 6, JVEL 12, HVEL 12",
                ),
                ("VBAS -1", "VBAS 0, SBAS 0, ACCS 120"),
                ("SBAS 3.5", "VBAS 7, ACCS 50"),
                (
                    "SBAS 7",
                    "VBAS 14, ACCS 120, VMAX 14, SMAX 7, VELO 14, S 7, BVEL 14, SBAK 7, JVEL 14, HVEL 14",
                ),
                ("SBAS -1", "SBAS 0, VBAS 0, ACCS 140"),
                (
                    "VMAX 3",
                    "SMAX 1.5, VELO 3, S 1.5, BVEL 3, SBAK 1.5, JVEL 3, HVEL 3",
                ),
                ("VMAX -1", "VMAX 0, SMAX 0"),
                (
                    "SMAX 1",
                    "VMAX 2, VELO 2, S 1, BVEL 2, SBAK 1, JVEL 2, HVEL 2",
                ),
                ("SMAX -1", "SMAX 0, VMAX 0"),
            ],
        ),
        (
            1,
            0.01,
            &[
                ("VELO 6", "ACCL 0.625, S 3"),
                ("S 2", "VELO 4, ACCL 0.375"),
                ("VBAS 2", "SBAS 1, ACCL 0.25"),
                ("SBAS 0.5", "VBAS 1, ACCL 0.375"),
                ("ACCL 1", "ACCS 3"),
                ("ACCS 10", "ACCL 0.3"),
                ("VELO 20", "VELO 10, ACCL 0.9, S 5"),
                (
                    "VBAS 12",
                    "SBAS 6, ACCL 1, VMAX 12, SMAX 6, VELO 12, S 6, BVEL 12, SBAK 6, JVEL 12, HVEL 12",
                ),
            ],
        ),
        (
            0,
            -0.01,
            &[
                ("UREV 4", "BVEL 8, VMAX 20, DLLM -200, HLM 100, LLM -200"),
                ("MRES 0.02", "HLM 100, LLM -200"),
                (
                    "MRES 0.03",
                    "BVEL 12, VMAX 30, DLLM -300, DHLM 150, HLM 150, LLM -300",
                ),
                (
                    "MRES -0.03",
                    "DHLM 300, DLLM -150, HLM 300, LLM -150, HLM 300, LLM -150",
                ),
                (
                    "MRES -0.02",
                    "BVEL 8, VMAX 20, DHLM 200, DLLM -100, HLM 200, LLM -100, HLM 200, LLM -100",
                ),
                ("UREV 2", "BVEL 4, VMAX 10, DHLM 50, HLM 50, LLM -100"),
                ("VMAX 8", "SMAX 4"),
                (
                    "VMAX 0.5",
                    "SMAX 0.25, VELO 0.5, S 0.25, BVEL 0.5, SBAK 0.25, JVEL 0.5, HVEL 0.5",
                ),
            ],
        ),
    ];
    for (accu, mres, puts) in runs {
        let mut rec = loaded_speeds(
            accu,
            &[
                ("MRES", mres),
                ("VELO", 5.0),
                ("VMAX", 10.0),
                ("VBAS", 1.0),
                ("ACCL", 0.5),
                ("BVEL", 4.0),
                ("JVEL", 6.0),
                ("HVEL", 3.0),
                ("DHLM", 100.0),
                ("DLLM", -50.0),
            ],
        );
        for high in [true, false] {
            rec.set_dial_limit(high);
        }
        assert!(
            rec.internal.put_post_values.is_empty(),
            "init's speeds are not posted by the first put"
        );
        let _ = rec.take_cycle_posted_fields();
        for &(put, oracle) in puts {
            let (field, v) = put.split_once(' ').unwrap();
            let posts = special_posts(&mut rec, field, EpicsValue::Double(v.parse().unwrap()));
            let oracle: Vec<(&str, f64)> = oracle
                .split(", ")
                .filter_map(|post| post.split_once(' '))
                .map(|(field, v)| (field, v.parse().unwrap()))
                .collect();
            let same = |a: &(&str, f64), b: &(&str, f64)| {
                a.0 == b.0 && (a.1 - b.1).abs() <= 1e-5 * b.1.abs()
            };
            assert!(
                posts.len() == oracle.len() && posts.iter().zip(&oracle).all(|(a, b)| same(a, b)),
                "ACCU {accu} MRES {mres}: {put} posts {posts:?}, C {oracle:?}"
            );
        }
    }
}

/// Whatever is put, a speed, limit or resolution that changed is posted by
/// the put or marked for its pass, and nothing else is.
#[test]
fn every_field_a_speed_or_resolution_put_changes_is_posted_or_marked() {
    const LIMITS: [&str; 6] = ["MRES", "UREV", "HLM", "LLM", "DHLM", "DLLM"];
    let watched = || VELOCITY_FIELDS.into_iter().chain(LIMITS);
    let values = [-2.0, -0.5, 0.0, 0.1, 0.5, 1.0, 2.0, 3.5, 7.0, 12.0, 20.0];
    let mut seed = 1u64;
    let mut pick = |n: usize| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    for _ in 0..200 {
        let loads = [
            ("MRES", [0.01, -0.01][pick(2)]),
            ("VELO", 5.0),
            ("VMAX", [0.0, 10.0][pick(2)]),
            ("VBAS", [0.0, 1.0][pick(2)]),
            ("DHLM", 100.0),
            ("DLLM", -50.0),
        ];
        let mut rec = loaded_speeds(pick(2) as i16, &loads);
        for high in [true, false] {
            rec.set_dial_limit(high);
        }
        for _ in 0..20 {
            let (field, mut v) = (watched().nth(pick(16)).unwrap(), values[pick(11)]);
            if field == "MRES" {
                v *= 0.01;
            }
            let before: Vec<f64> = watched().map(|f| speed(&rec, f)).collect();
            (rec.internal.mmap, rec.internal.nmap) = (0, 0);
            if rec.put_field(field, EpicsValue::Double(v)).is_err() {
                assert!(rec.internal.put_post_values.is_empty(), "{field} {v}");
                continue;
            }
            let posted = std::mem::take(&mut rec.internal.put_post_values);
            let marks = u64::from(rec.internal.mmap) | u64::from(rec.internal.nmap) << 32;
            let marked = |f: &str| {
                let row = MONITOR_POSTS_NAMED.iter().position(|(name, _)| *name == f);
                row.is_some_and(|bit| marks & 1 << bit != 0)
            };
            for (f, old) in watched().zip(before) {
                let last = posted.iter().rfind(|post| post.field == f);
                let now = speed(&rec, f);
                let case = format!("{loads:?}: {field} {v}: {f} {old} -> {now}");
                if let Some(post) = last {
                    assert_eq!(post.value, EpicsValue::Double(now), "{case}");
                }
                if now != old {
                    assert!(last.is_some() || marked(f) || f == field, "{case}");
                } else if f != field && !["HLM", "LLM"].contains(&f) {
                    assert!(last.is_none(), "{case}");
                }
            }
        }
    }
}

/// C's JAR is VELO/ACCL, 0/0 here. Its first VELO put then makes ACCS
/// infinite at ACCU=Accl, and motorSim runs to -2147483648 steps.
#[test]
fn an_accs_loaded_without_a_velo_keeps_every_speed_and_stays_the_master() {
    for accu in [0, 1] {
        let mut rec = loaded_speeds(
            accu,
            &[
                ("MRES", 0.01),
                ("ACCS", 4.0),
                ("VMAX", 10.0),
                ("HVEL", 2.0),
                ("BVEL", 1.0),
            ],
        );
        for (f, v) in [
            ("VMAX", 10.0),
            ("SMAX", 5.0),
            ("HVEL", 2.0),
            ("BVEL", 1.0),
            ("VELO", 0.0),
            ("ACCS", 4.0),
            ("ACCL", 0.0),
            ("JAR", 4.0),
        ] {
            assert_eq!(speed(&rec, f), v, "ACCU {accu}: {f}");
        }
        rec.put_field("VELO", EpicsValue::Double(1000.0)).unwrap();
        for (f, v) in [("VELO", 10.0), ("ACCS", 4.0), ("ACCL", 2.5)] {
            assert_eq!(speed(&rec, f), v, "ACCU {accu} after the put: {f}");
        }
    }
}

// --- RSTM (C: 2906f3d8, PR #160) ---

#[test]
fn test_rstm_default_is_near_zero() {
    let rec = MotorRecord::new();
    assert_eq!(rec.conv.rstm, RestoreMode::NEAR_ZERO);
}

#[test]
fn test_rstm_roundtrip() {
    let mut rec = MotorRecord::new();
    rec.put_field("RSTM", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.conv.rstm, RestoreMode::ALWAYS);
    assert_eq!(rec.get_field("RSTM"), Some(EpicsValue::Short(1)));
    rec.put_field("RSTM", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.conv.rstm, RestoreMode::NEVER);
    rec.put_field("RSTM", EpicsValue::Short(3)).unwrap();
    assert_eq!(rec.conv.rstm, RestoreMode::CONDITIONAL);
}

#[test]
fn test_rstm_should_restore_dispatch() {
    // Never: never restore
    assert!(!RestoreMode::NEVER.should_restore(false, false));
    assert!(!RestoreMode::NEVER.should_restore(true, true));
    // Always: always restore
    assert!(RestoreMode::ALWAYS.should_restore(false, false));
    // NearZero: only when DVAL non-zero AND position near zero
    assert!(RestoreMode::NEAR_ZERO.should_restore(false, true));
    assert!(!RestoreMode::NEAR_ZERO.should_restore(true, false));
    // Conditional: use_rel OR DVAL-non-zero-near-zero
    assert!(RestoreMode::CONDITIONAL.should_restore(true, false));
    assert!(RestoreMode::CONDITIONAL.should_restore(false, true));
    assert!(!RestoreMode::CONDITIONAL.should_restore(false, false));
}

#[test]
fn test_accs_roundtrip_via_pv() {
    let mut rec = MotorRecord::new();
    rec.put_field("VELO", EpicsValue::Double(8.0)).unwrap();
    rec.put_field("VBAS", EpicsValue::Double(0.0)).unwrap();
    rec.put_field("ACCS", EpicsValue::Double(4.0)).unwrap();
    assert_eq!(rec.get_field("ACCS"), Some(EpicsValue::Double(4.0)));
    // ACCS put does not switch ACCU (R22 / 63bfe5d0); it stays the default Accl.
    assert_eq!(rec.get_field("ACCU"), Some(EpicsValue::Short(0)));
    // ACCU is an independent user/autosave control.
    rec.put_field("ACCU", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.get_field("ACCU"), Some(EpicsValue::Short(1)));
}

// --- MDEL/ADEL deadband target (C: monitor() gates on RBV) ---

#[test]
fn test_monitor_deadband_value_is_rbv_not_val() {
    // C monitor() (motorRecord.cc:3476-3506) deadbands the readback (RBV)
    // against MDEL/ADEL, not the VAL setpoint.
    let mut rec = MotorRecord::new();
    rec.disp.mdel = 1.0;
    rec.pos.rbv = 42.0;
    rec.pos.val = 10.0; // setpoint differs from readback
    rec.mark(crate::fields::m::RBV);
    let posts = rec.test_monitor(EventMask::NONE);
    assert_eq!(posts, [("RBV", EventMask::VALUE | EventMask::LOG)]);
    assert_eq!(rec.disp.mlst, 42.0);
    rec.pos.rbv = 42.5;
    rec.mark(crate::fields::m::RBV);
    assert_eq!(rec.test_monitor(EventMask::NONE), [("RBV", EventMask::LOG)]);
}

// --- Pause/Go resume semantics (C pp + maybeRetry, motorRecord.cc
// 1382-1402, 1042-1104, 2241) ---

/// Shared setup: move 0 → 50, axis reported moving.
fn paused_move_setup() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec
}

/// Drive the axis to a stop at `pos` and run the completion pass.
fn complete_stop_at(rec: &mut MotorRecord, pos: f64) -> ProcessEffects {
    rec.pos.drbv = pos;
    rec.pos.rbv = pos;
    rec.pos.rrbv = pos as i32;
    rec.pos.rmp = rec.pos.rrbv;
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion()
}

#[test]
fn test_pause_resume_targets_value_written_during_pause() {
    // C: a position write while paused is collected into VAL/DVAL but not
    // acted on (do_work returns at 2237 before the move block); the Go
    // pass move block then fires toward the freshest DVAL (2241).
    let mut rec = paused_move_setup();
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert_eq!(rec.stat.mip, MipFlags::RETRY, "paused resume armed");

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "no dispatch while paused");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 80.0).abs() < 1e-9
        )),
        "Go resumes toward the target written during the pause"
    );
}

#[test]
fn test_pause_stop_close_to_target_finalizes_without_resume() {
    // Boundary |dval - drbv| < RDBD: C maybeRetry close-enough path
    // (1084-1102) collapses to DONE — DMOV posts, nothing armed.
    let mut rec = paused_move_setup();
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    // RDBD is enforced to >= |MRES| = 1.0; 0.5 is inside the deadband.
    complete_stop_at(&mut rec, 49.5);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(effects.commands.is_empty(), "nothing to resume");
}

#[test]
fn test_pause_stop_with_rtry_zero_does_not_arm_resume() {
    // C maybeRetry RTRY==0 (1054-1056): clear MIP, no retry arming. The
    // drive fields keep the target (no postProcess ran) but Go finds
    // dval == ldvl with DMOV true and fires nothing.
    let mut rec = paused_move_setup();
    rec.retry.rtry = 0;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert_eq!(rec.pos.dval, 50.0, "C: target not synced away either");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(effects.commands.is_empty(), "RTRY=0 has no paused resume");
}

#[test]
fn test_pause_stop_retry_exhaustion_latches_miss() {
    // Boundary ++rcnt > rtry at the pause stop: C 1059-1074 gives up —
    // MIP_DONE, MISS latched, lasts adopt the unreached target.
    let mut rec = paused_move_setup();
    rec.retry.rtry = 2;
    rec.retry.rcnt = 2; // two paused stops already counted
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert!(rec.retry.miss != 0, "MISS latches on retry exhaustion");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.is_empty(),
        "exhausted retry does not resume"
    );
}

#[test]
fn test_stop_during_pause_defuses_resume() {
    // C top-block stop branch (1874-1888): a STOP pulse on the armed
    // MIP_RETRY collapses it to DONE with DMOV=TRUE — Go must not resume.
    let mut rec = paused_move_setup();
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert_eq!(rec.stat.mip, MipFlags::RETRY);

    rec.ctrl.stop = 1;
    let effects = rec.plan_motion(CommandSource::Stop);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.is_empty(),
        "STOP defused the paused resume"
    );
}

#[test]
fn test_target_written_under_spmg_stop_dispatches_on_go() {
    // C: a position write under SPMG=Stop is collected (2204-2235) but the
    // pass returns before the move block (2237); the Go pass fires it via
    // `dval != ldvl` (2241).
    let mut rec = paused_move_setup();
    rec.ctrl.spmg = SpmgMode::STOP;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.dval, 25.0, "commanded stop syncs (pp armed)");

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "no dispatch under SPMG=Stop");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 80.0).abs() < 1e-9
        )),
        "Go dispatches the target collected under SPMG=Stop"
    );
}

#[test]
fn test_same_target_put_during_the_go_move_sends_nothing() {
    // C: the Go dispatch sets mip = MIP_MOVE and ldvl = dval (2461-2469),
    // so a put of the same VAL during that move enters on !dmov (2241) and
    // finds no MIP_DONE/MIP_RETRY to dispatch from (2455).
    let mut rec = paused_move_setup();
    rec.ctrl.spmg = SpmgMode::STOP;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.ctrl.spmg = SpmgMode::GO;
    rec.plan_motion(CommandSource::Spmg);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        !effects.commands.iter().any(|c| c.is_move()),
        "the same target is no new move: {:?}",
        effects.commands
    );
}

#[test]
fn test_pause_during_active_jog_syncs_and_button_resumes_jog() {
    // C: the jog dispatch armed pp (2125), so the pause-stop completion
    // post-processes (sync) instead of arming a move resume; the
    // still-latched button resumes the JOG on Go (1916-1918).
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.dval, 25.0, "interrupted jog syncs at the stop");
    assert!(rec.ctrl.jogf != 0, "jog button survives the pause");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
        )),
        "Go resumes the jog, not a position move"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "no move-block resume after the jog sync"
    );
}

#[test]
fn test_pause_during_backlash_move_syncs_at_completion() {
    // C 2523: a move dispatched with a pending backlash correction arms pp
    // ("do backlash from postprocess()"), so a Pause syncs at the stop
    // completion instead of arming the paused resume.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.retry.bdst = -5.0; // forward move opposes BDST → backlash arming
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.internal.backlash_pending);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert_eq!(rec.pos.dval, 25.0, "backlash-armed move syncs on pause");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(effects.commands.is_empty());
}

#[test]
fn test_idle_pause_sends_stop_axis_and_converges() {
    // C 1899-1911: the Pause pass sends STOP_AXIS unconditionally and
    // sets mip = MIP_STOP even on an idle axis ("just in case" — e.g. a
    // servo still settling after an InPosition retry). With DLY > 0 its
    // stop callback finds DMOV already TRUE: no M_DMOV edge arms the
    // watchdog (1441) and maybeRetry needs DLY <= 0 (1414), so MIP_STOP
    // stays until Go collapses it (1921-1925).
    let mut rec = MotorRecord::new();
    rec.timing.dly = 1.0;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(matches!(effects.commands[0], MotorCommand::Stop { .. }));
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert!(rec.stat.dmov != 0);

    rec.stat.msta = MstaFlags::DONE;
    let effects = rec.check_completion();
    assert!(effects.commands.is_empty());
    assert!(
        effects.schedule_delay.is_none(),
        "idle pause must not arm DLY"
    );
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert!(rec.stat.dmov != 0);

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.is_empty(),
        "nothing to resume after idle pause"
    );
}

// --- too_small quiesce parity (C 2309-2348) ---

#[test]
fn test_sub_step_move_quiesces_lasts() {
    // C 2345-2347: the too-small suppress path updates the previous-target
    // registers so the divergence is not re-detected on later passes.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(0.4)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "sub-step move suppressed");
    assert_eq!(rec.internal.lval, 0.4);
    assert_eq!(rec.internal.ldvl, 0.4);
}

#[test]
fn test_spdb_window_quiesces_lasts() {
    // C 2317-2326: SPDB folds into the too_small decision (open window
    // around DRBV) and shares the same quiesce.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.conv.mres = 0.001;
    rec.retry.spdb = 2.0;
    rec.put_field("VAL", EpicsValue::Double(1.5)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "SPDB window suppressed");
    assert_eq!(rec.internal.ldvl, 1.5);
    assert_eq!(rec.internal.lval, 1.5);
}

#[test]
fn test_retry_resume_within_deadband_quiesces() {
    // C 2329-2342: a RETRY dispatch compares against RDBD in steps; the
    // paused resume completes without moving (mip -> DONE) when the axis
    // drifted inside the deadband during the pause.
    let mut rec = paused_move_setup();
    rec.retry.rdbd = 5.0;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    complete_stop_at(&mut rec, 25.0);
    assert_eq!(rec.stat.mip, MipFlags::RETRY);

    // Axis drifts into the retry deadband while paused.
    rec.pos.drbv = 47.0;
    rec.pos.rbv = 47.0;

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(effects.commands.is_empty(), "within RDBD: no resume move");
    assert_eq!(rec.stat.mip, MipFlags::empty());
    assert!(rec.stat.dmov != 0, "C 2336: DMOV restored on the Go pass");
    assert_eq!(rec.internal.ldvl, 50.0, "quiesced against the target");
}

// --- Overtaken-target replay (C 1384-1398) ---

#[test]
fn test_val_written_during_home_replays_at_completion() {
    // A VAL written while homing is parked by the move block's 2455
    // gate. C replays it at the home completion (1384-1398) instead of
    // syncing it away.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(effects.commands.is_empty(), "no dispatch while homing");

    let effects = complete_stop_at(&mut rec, 5.0);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 80.0).abs() < 1e-9
        )),
        "home completion replays the overtaken target"
    );
    assert_eq!(rec.pos.val, 80.0, "target not synced away");
    assert_eq!(rec.stat.mip, MipFlags::MOVE);
}

#[test]
fn test_home_without_write_syncs_at_completion() {
    // Boundary: val == lval at the home completion — no replay, the
    // normal post-home sync runs.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    let effects = complete_stop_at(&mut rec, 5.0);
    assert!(effects.commands.is_empty());
    assert_eq!(rec.pos.val, 5.0, "home completion syncs to readback");
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_val_written_during_jog_stops_it_and_is_dropped() {
    // C 2148-2156: the put stops the jog (MIP_JOG_STOP), and 1385-1386
    // exclude a jog stop from the replay, so the written VAL is synced
    // away at the stop completion.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(effects.commands, [MotorCommand::stop_axis()]);

    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        effects.commands
    );
    assert_eq!(rec.pos.val, 30.0);
}

#[test]
fn test_val_written_during_jog_dropped_on_commanded_stop() {
    // C 1385-1386: MIP_JOG_STOP is excluded from the replay — a release
    // of the jog button drops the mid-jog write via the postProcess sync.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    rec.plan_motion(CommandSource::Val);

    // Button released: commanded jog stop.
    rec.ctrl.jogf = 0;
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));

    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "commanded jog stop must not replay"
    );
    assert_eq!(rec.pos.val, 30.0, "write dropped by the completion sync");
}

#[test]
fn test_sub_step_replay_quiesces_without_loop() {
    // A replayed target within one motor step quiesces (commit: too_small
    // lasts update) — the next completion pass must not re-replay.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // Written target lands within one step of the home rest position.
    rec.put_field("VAL", EpicsValue::Double(5.4)).unwrap();
    rec.plan_motion(CommandSource::Val);

    let effects = complete_stop_at(&mut rec, 5.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "sub-step replay must quiesce, not dispatch"
    );
    assert_eq!(rec.internal.lval, 5.4, "lasts adopted the written target");
    assert_eq!(rec.stat.mip, MipFlags::empty());

    // Another completion pass: nothing left to replay.
    let effects = complete_stop_at(&mut rec, 5.0);
    assert!(effects.commands.is_empty(), "no replay loop");
}

/// The SYNC arm (2540) is the else of the move block: a replay that takes
/// the move block, even one too_small quiesces (2332-2348), leaves the
/// latch for the next do_work pass.
#[test]
fn test_sync_waits_out_a_sub_step_replay() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    rec.put_field("VAL", EpicsValue::Double(5.4)).unwrap();
    rec.do_process();

    complete_stop_at(&mut rec, 5.0);
    assert_eq!(rec.internal.lval, 5.4, "the replay took the move block");
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));

    complete_stop_at(&mut rec, 5.0);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.pos.val, 5.0);
}

/// A SYNC put riding the completion pass of `rec`, whose parked target 5.4
/// is within one step of the rest position 5.0: the pass's one do_work
/// takes the move block (2241), which too_small quiesces (2332-2348), so
/// the SYNC arm (2540) waits for the next pass.
fn sync_riding_a_sub_step_completion(mut rec: MotorRecord) {
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(5.0, false)));
    let e = rec.do_process();
    assert!(
        !e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.internal.lval, 5.4, "the move block took the target");
    assert_eq!(rec.stat.dmov, 1);

    rec.set_event(MotorEvent::DeviceUpdate(status_at(5.0, false)));
    rec.do_process();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.pos.val, 5.0);
}

/// The pp completion replays the target written during the home (1384-1398).
#[test]
fn test_sync_riding_a_sub_step_replay_waits_for_the_next_pass() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.put_field("VAL", EpicsValue::Double(5.4)).unwrap();
    rec.do_process();
    assert!(rec.stat.mip.contains(MipFlags::HOMF));
    sync_riding_a_sub_step_completion(rec);
}

/// maybeRetry's close-enough branch leaves the target written during the
/// move to do_work's move block (1084-1103, 1489).
#[test]
fn test_sync_riding_a_close_enough_pass_waits_for_the_next_pass() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
    rec.do_process();
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.put_field("VAL", EpicsValue::Double(5.4)).unwrap();
    rec.do_process();
    assert_eq!(rec.internal.ldvl, 5.0, "parked behind the move");
    sync_riding_a_sub_step_completion(rec);
}

/// A put pass during motion runs do_work (1487-1490), whose move block it
/// enters through `!dmov` (2241): RDIF is recomputed and marked (2255-2256)
/// before the dispatch gate (2455) refuses, so the SYNC latch waits (2540).
#[test]
fn test_sync_put_during_motion_enters_the_move_block() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.init_record(1).unwrap();
    rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
    rec.do_process();
    rec.set_event(MotorEvent::DeviceUpdate(status_at(2.0, true)));
    rec.do_process();
    assert_eq!(rec.stat.dmov, 0);
    rec.internal.mmap = 0;
    rec.internal.nmap = 0;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    let e = rec.do_process();
    assert!(e.commands.is_empty(), "{:?}", e.commands);
    assert_ne!(
        rec.internal.mmap & crate::fields::m::RDIF as u32,
        0,
        "RDIF marked"
    );
    assert_eq!(rec.pos.rdif, 3);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
}

#[test]
fn review_stup_ack_during_dly_wait_runs_no_do_work() {
    // C 1345 skips the stopped branch on the STUP ack, and the do_work gate
    // (1487-1489) admits only dmov or MIP_RETRY. In the DLY wait DMOV is
    // FALSE (1451-1453) and MIP is MOVE|DELAY_REQ, so a home latched behind
    // the switch does not start on the ack that reports the switch released.
    use asyn_rs::interfaces::motor::MotorStatus;
    let at = |position: f64, moving: bool, hls: bool| MotorStatus {
        high_limit: hls,
        ..status_at(position, moving)
    };
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.timing.dly = 0.5;
    rec.init_record(1).unwrap();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    state.lock().unwrap().latest_status = Some(crate::device_state::StampedStatus {
        seq: 1,
        status: at(10.0, false, true),
    });
    rec.process().unwrap();
    state.lock().unwrap().pending_actions.take();
    rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
    let go = live_pass(&mut rec, &state, None).commands;
    assert!(
        go.iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{go:?}"
    );
    live_pass(&mut rec, &state, Some(at(9.0, true, true)));
    rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
    let blocked = live_pass(&mut rec, &state, None).commands;
    assert!(
        !blocked
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. } | MotorCommand::Stop { .. })),
        "{blocked:?}"
    );
    live_pass(&mut rec, &state, Some(at(5.0, false, true)));
    assert!(
        rec.stat.mip.contains(MipFlags::DELAY_REQ),
        "{:?}",
        rec.stat.mip
    );
    assert_eq!(rec.stat.dmov, 0);
    rec.put_field("STUP", EpicsValue::Short(1)).unwrap();
    live_pass(&mut rec, &state, None);
    assert_eq!(rec.stat.stup, 2);
    let ack = live_pass(&mut rec, &state, Some(at(5.0, false, false))).commands;
    assert_eq!(rec.stat.stup, 0);
    assert!(
        !ack.iter().any(|c| matches!(c, MotorCommand::Home { .. })),
        "C sends nothing on this ack: {ack:?}"
    );
    assert!(
        rec.stat.mip.contains(MipFlags::DELAY_REQ),
        "{:?}",
        rec.stat.mip
    );
}

/// C 1874-1888: a stop during a retry returns from do_work before its
/// chain end, so a latched SYNC is not applied on that pass.
#[test]
fn test_stop_during_retry_leaves_a_latched_sync() {
    let mut rec = MotorRecord::new();
    rec.stat.mip = MipFlags::RETRY;
    rec.stat.dmov = 0;
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    rec.pos.rbv = 49.9;
    rec.pos.drbv = 49.9;
    rec.internal.sync = 1;

    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Stop);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.pos.val, rec.pos.rbv);
}

// --- LVIO re-evaluation during an active jog (C 1463-1484) ---

/// Start a forward jog from rest with HLM=100/LLM=-100, JVEL=1, then
/// report the axis moving.
fn jogging_record() -> MotorRecord {
    let mut rec = MotorRecord::new();
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.init_tail();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    // JVEL has no dbd initial (defaults 0.0 = "not configured"); set it
    // as a .db would — the LVIO jog window tests depend on JVEL=1.
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec
}

/// One in-flight poll: update the readbacks, keep MSTA=MOVING, run the
/// completion pipeline like a DeviceUpdate pass.
fn poll_moving_at(rec: &mut MotorRecord, pos: f64) -> ProcessEffects {
    rec.pos.rbv = pos;
    rec.pos.drbv = pos;
    rec.check_completion()
}

#[test]
fn test_jog_into_soft_limit_window_stops_axis() {
    // C 1467-1470: jogf && rbv > hlm - jvel raises LVIO from the live
    // readback; 1475-1484 stops the axis and releases the buttons.
    let mut rec = jogging_record();

    let effects = poll_moving_at(&mut rec, 50.0);
    assert!(rec.limits.lvio == 0, "well inside the window: no violation");
    assert!(effects.commands.is_empty());

    let effects = poll_moving_at(&mut rec, 99.5);
    assert!(rec.limits.lvio != 0, "rbv > hlm - jvel raises LVIO");
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "rising LVIO stops the axis"
    );
    assert!(
        rec.ctrl.jogf == 0,
        "buttons released (C clear_buttons, 1481)"
    );
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    // Next deceleration poll: MIP_STOP is outside the jog family, the
    // latched LVIO is preserved and no second stop fires.
    let effects = poll_moving_at(&mut rec, 99.8);
    assert!(rec.limits.lvio != 0);
    assert!(effects.commands.is_empty());

    // The jog dispatch armed pp: the stop completion syncs to rest.
    complete_stop_at(&mut rec, 99.9);
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 99.9, "post-stop sync to readback");
}

#[test]
fn test_jog_away_from_limit_does_not_stop() {
    // jogr near the HIGH limit: the reverse-jog window (rbv < llm + jvel)
    // is not violated, so the jog keeps running.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.pos.rbv = 95.0;
    rec.pos.drbv = 95.0;
    rec.pos.val = 95.0;
    rec.pos.dval = 95.0;
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogr);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    let effects = poll_moving_at(&mut rec, 99.5);
    assert!(rec.limits.lvio == 0);
    assert!(effects.commands.is_empty());
    assert!(rec.ctrl.jogr != 0, "jog keeps running");
}

/// HLM=100/LLM=-100 and JVEL=1 on an initialized record: a forward jog
/// violates once RBV passes 99 (C 1467-1470). MRES=0.01, so a status at
/// 9950 steps reads back 99.5.
fn jog_window_record() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec
}

fn status_pass(rec: &mut MotorRecord, pos: f64, moving: bool) -> ProcessEffects {
    rec.set_event(MotorEvent::DeviceUpdate(status_at(pos, moving)));
    rec.do_process()
}

/// A put processed on the same pass as a moving status: C evaluates LVIO
/// once (1463-1484), so the violation it raises is not re-evaluated
/// away by the released button.
#[test]
fn test_put_riding_a_moving_status_into_the_jog_window_keeps_lvio() {
    let mut rec = jog_window_record();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    status_pass(&mut rec, 5000.0, true);
    assert_eq!(rec.get_field("LVIO"), Some(EpicsValue::Short(0)));

    rec.put_field("SPMG", EpicsValue::Short(SpmgMode::GO.0))
        .unwrap();
    let e = status_pass(&mut rec, 9950.0, true);
    assert!(stops(&e), "{:?}", e.commands);
    assert_eq!(rec.get_field("LVIO"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.get_field("JOGF"), Some(EpicsValue::Short(0)));
}

/// C runs enter_do_work's LVIO on the stopped-status pass too, after
/// postProcess restarted the jog family (JOG_STOP -> JOG_BL1, 909-946):
/// JOGF pressed again during the deceleration and a readback that
/// overshot into the window stop the backlash and release the button.
#[test]
fn test_jog_backlash_restarted_inside_the_jog_window_is_stopped() {
    let mut rec = jog_window_record();
    rec.put_field("BDST", EpicsValue::Double(2.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    status_pass(&mut rec, 9850.0, true);
    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    assert!(stops(&rec.do_process()));
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();

    let e = status_pass(&mut rec, 9950.0, false);
    let backlash = e.commands.iter().position(|c| {
        matches!(c, MotorCommand::MoveAbsolute { position, .. } if (position - 9750.0).abs() < 1e-6)
    });
    let stop = e
        .commands
        .iter()
        .position(|c| matches!(c, MotorCommand::Stop { .. }));
    assert!(
        matches!((backlash, stop), (Some(b), Some(s)) if b < s),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.get_field("LVIO"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.get_field("JOGF"), Some(EpicsValue::Short(0)));
}

/// maybeRetry's give-up re-arms a held jog as MIP_JOG_REQ (1063-1065);
/// enter_do_work's LVIO (1463-1484) sees no jog bit before do_work
/// dispatches the jog (2081-2146, checked against VAL), so a readback
/// already in the jog window stops nothing on the give-up pass.
#[test]
fn test_retry_give_up_refires_a_held_jog_after_the_lvio_check() {
    let mut rec = jog_window_record();
    rec.put_field("RTRY", EpicsValue::Short(1)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(98.5)).unwrap();
    rec.do_process();
    status_pass(&mut rec, 9700.0, true);
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    let e = status_pass(&mut rec, 9920.0, false);
    assert!(moves_to(&e, 9850.0), "the one retry: {:?}", e.commands);
    status_pass(&mut rec, 9920.0, true);

    let e = status_pass(&mut rec, 9920.0, false);
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0)),
        "{:?}",
        e.commands
    );
    assert!(!stops(&e), "{:?}", e.commands);
    assert_eq!(rec.get_field("LVIO"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.get_field("JOGF"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.get_field("MISS"), Some(EpicsValue::Short(1)));
}

#[test]
fn test_home_search_disables_lvio_check() {
    // C 1471-1472: MIP_HOME forces lvio = false even when the readback
    // runs outside the soft limits.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.limits.lvio = 1; // latched from an earlier refusal

    let effects = poll_moving_at(&mut rec, 150.0);
    assert!(rec.limits.lvio == 0, "home search clears/disables LVIO");
    assert!(effects.commands.is_empty());
    // ctrl.homf is a pulse (cleared at dispatch); MIP_HOMF marks the
    // home in flight.
    assert!(rec.stat.mip.contains(MipFlags::HOMF), "home keeps running");
}

#[test]
fn test_jog_lvio_in_set_mode_does_not_stop() {
    // C 1478: the stop fires only when !set && !igset. LVIO itself is
    // still raised and posted.
    let mut rec = jogging_record();
    rec.conv.set = 1;

    let effects = poll_moving_at(&mut rec, 99.5);
    assert!(rec.limits.lvio != 0, "violation still recorded");
    assert!(effects.commands.is_empty(), "SET mode suppresses the stop");
    assert!(rec.ctrl.jogf != 0, "buttons untouched");
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
}

// --- Latent tweak collection (C 2167-2181) ---

#[test]
fn test_latent_tweak_folds_into_val_write() {
    // A bare TWF put latched the button but its last_write was overtaken
    // by a VAL write before the record processed. C folds the tweak into
    // the same pass's val processing (2167-2181 precede 2204): one
    // combined move toward written-VAL + TWV.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.twv = 5.0;
    rec.ctrl.twf = 1; // bare put, never dispatched

    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(rec.pos.val, 55.0, "tweak folded into the written target");
    assert!(rec.ctrl.twf == 0, "button consumed by the fold");
    let moves: Vec<f64> = effects
        .commands
        .iter()
        .filter_map(|c| match c {
            MotorCommand::MoveAbsolute { position, .. } => Some(*position),
            _ => None,
        })
        .collect();
    assert_eq!(moves.len(), 1, "one combined move, not two");
    assert!((moves[0] - 55.0).abs() < 1e-9);
}

#[test]
fn test_latent_tweak_twf_priority_when_both_latched() {
    // C 2169: `val += twv * (twf ? 1 : -1)` — TWF wins when both buttons
    // are latched, and BOTH are released (2171-2180).
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.ctrl.twv = 5.0;
    rec.ctrl.twf = 1;
    rec.ctrl.twr = 1;

    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert_eq!(rec.pos.val, 55.0, "forward fold (TWF priority)");
    assert!(rec.ctrl.twf == 0);
    assert!(rec.ctrl.twr == 0, "both buttons released");
}

#[test]
fn test_tweak_under_spmg_pause_collects_and_fires_on_go() {
    // C: the tweak fold (2167) is not gated by stop_or_pause — only the
    // move dispatch is (2237). A tweak pressed under SPMG=Pause lands in
    // VAL/DVAL and Go fires the move, like any write collected while
    // stopped.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.ctrl.twv = 5.0;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.internal.lspg = SpmgMode::PAUSE;

    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert_eq!(rec.pos.val, 15.0, "fold collected under Pause");
    assert!(rec.ctrl.twf == 0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "no dispatch while paused"
    );

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 15.0).abs() < 1e-9
        )),
        "Go fires the collected tweak"
    );
}

// --- Latent SYNC (C 2540-2544) ---

#[test]
fn test_sync_while_idle_applies_immediately() {
    // C: sync != 0 && mip == MIP_DONE at the chain end of an idle pass
    // — syncTargetPosition runs and the latch consumes.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.pos.rmp = 20;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    // Dispatched: an undispatched target would take the move block (2241).
    rec.internal.lval = 50.0;
    rec.internal.ldvl = 50.0;
    rec.pos.drbv = 20.0;
    rec.pos.rbv = 20.0;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
    rec.plan_motion(CommandSource::Sync);
    assert_eq!(rec.pos.val, 20.0, "target synced to readback");
    assert!(rec.internal.sync == 0, "latch consumed");
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
}

#[test]
fn test_sync_during_move_defers_to_completion() {
    // C: during the move mip != MIP_DONE — the latch survives the pass
    // (no mid-move target yank) and consumes at the completion pass
    // (do_work runs on dmov, 1489).
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    assert_eq!(rec.pos.val, 50.0, "no mid-move yank");
    assert!(rec.internal.sync != 0, "latch survives the busy pass");

    rec.retry.rdbd = 2.0;
    complete_stop_at(&mut rec, 49.0);
    assert!(rec.stat.dmov != 0);
    assert!(rec.internal.sync == 0, "latch consumed at completion");
    assert_eq!(rec.pos.val, 49.0, "completion applied the sync");
}

#[test]
fn test_latent_sync_overtaken_by_position_write() {
    // A bare SYNC put whose last_write was overtaken by a VAL write: the
    // move dispatches (C move block fires, sync else-if skipped) and the
    // latch consumes at that move's completion.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();

    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "the position write still dispatches"
    );
    assert!(rec.internal.sync != 0, "latch not lost to the overtake");
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.retry.rdbd = 2.0;
    complete_stop_at(&mut rec, 49.0);
    assert!(rec.internal.sync == 0, "latch consumed at completion");
    assert_eq!(rec.pos.val, 49.0);
}

#[test]
fn test_sync_under_pause_defers_until_go() {
    // C: SPMG Stop/Pause returns at 2237 before the sync else-if — the
    // latch survives the pause and applies on the Go pass.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.pos.rmp = 20;
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.pos.val = 50.0;
    rec.pos.dval = 50.0;
    rec.internal.lval = 50.0;
    rec.internal.ldvl = 50.0;
    rec.pos.drbv = 20.0;
    rec.pos.rbv = 20.0;
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.internal.lspg = SpmgMode::PAUSE;

    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Sync);
    assert_eq!(rec.pos.val, 50.0, "no apply under Pause");
    assert!(rec.internal.sync != 0);

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "nothing to resume (dval == ldvl, dmov)"
    );
    assert_eq!(rec.pos.val, 20.0, "Go pass applies the latched sync");
    assert!(rec.internal.sync == 0);
}

// --- Sudden jog stop: no backlash (C 1357-1364 + postProcess 909) ---

#[test]
fn test_sudden_jog_stop_skips_backlash() {
    // C: a controller self-stop collapses mip to MIP_DONE (1357-1364);
    // postProcess's backlash branch requires MIP_JOG_STOP or MIP_MOVE
    // (909) — so no correction fires, the record syncs and finishes.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.retry.bdst = 2.0;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    // Driver reports done with no commanded stop.
    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "no backlash correction on a controller self-stop"
    );
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.pos.val, 30.0, "synced at the rest position");
}

#[test]
fn test_commanded_jog_stop_still_corrects_backlash() {
    // Boundary: the commanded release (C MIP_JOG_STOP)
    // keeps the postProcess backlash correction (932-947).
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.retry.bdst = 2.0;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.jogf = 0;
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));

    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        rec.stat
            .mip
            .intersects(MipFlags::JOG_BL1 | MipFlags::JOG_BL2)
    );
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "commanded jog stop dispatches the backlash correction"
    );
}

// --- LVIO re-evaluation on the write pass (C 1463-1484 + pp(TRUE) limits) ---

#[test]
fn test_hlm_put_during_jog_stops_on_write_pass() {
    // HLM/LLM/DHLM/DLLM are pp(TRUE) in C: lowering a limit onto a
    // running jog processes the record, the enter_do_work re-evaluation
    // trips and the same pass stops the axis — no poll round-trip.
    let mut rec = jogging_record(); // HLM=100, LLM=-100, JVEL=1, jogging fwd
    rec.pos.rbv = 50.0;
    rec.pos.drbv = 50.0;

    // Lower HLM to 50.5: rbv > hlm - jvel immediately.
    rec.put_field("HLM", EpicsValue::Double(50.5)).unwrap();
    // The put sets no last_write — the framework's process pass lands in
    // the no-event arm.
    let _ = rec.do_process();
    assert!(rec.limits.lvio != 0, "write pass raised LVIO");
    assert_eq!(rec.stat.mip, MipFlags::STOP, "write pass stopped the axis");
    assert!(rec.ctrl.jogf == 0, "buttons released");
}

#[test]
fn test_lvio_recompute_runs_on_command_pass_during_jog() {
    // C runs the same re-evaluation before do_work on every
    // put-processing pass: a VAL write landing while the jog has run
    // into the limit window stops the axis instead of dispatching.
    let mut rec = jogging_record();
    rec.pos.rbv = 99.5; // already inside the violation window
    rec.pos.drbv = 99.5;

    rec.put_field("VAL", EpicsValue::Double(20.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(rec.limits.lvio != 0);
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Stop { .. })),
        "the pass stops instead of dispatching the write"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "no move dispatched on the stop pass"
    );
}

#[test]
fn test_hlm_put_while_idle_does_not_stop() {
    // Boundary: the same put while idle preserves the latch (mip empty
    // -> C else-branch) and sends nothing.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.pos.rbv = 50.0;
    rec.pos.drbv = 50.0;
    rec.put_field("HLM", EpicsValue::Double(50.5)).unwrap();
    let effects = rec.do_process();
    assert!(effects.commands.is_empty());
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

// === MIP_JOG_REQ lifecycle and queued/resumed MIP readback ===
// C special() 3042-3054 (arm/clear), do_work 2082 (park across
// stop_or_pause), 2106/2111 (wholesale consume, queued = JOGF|STOP),
// 2023/2028 (queued home = HOMF|STOP), postProcess 866 (the home
// re-fire keeps its direction bit), top block 1902-1925 (wholesale STOP /
// Go re-arm).

/// Settle an idle record into SPMG=Pause: the Pause transition parks
/// mip = MIP_STOP (C 1902-1907); the stop completion collapses it back
/// to DONE via maybeRetry's close-enough branch.
fn paused_idle_record() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert_eq!(rec.stat.mip, MipFlags::STOP);
    let _ = complete_stop_at(&mut rec, 0.0);
    assert_eq!(rec.stat.mip, MipFlags::empty(), "pause settles to DONE");
    rec
}

#[test]
fn test_jogf_put_while_paused_parks_jog_req() {
    // C special() 3045-3046: JOGF=1 on an idle record (mip == MIP_DONE,
    // !hls) arms MIP_JOG_REQ; the dispatch gate (2082) refuses while
    // stop_or_pause, so the request parks in the MIP readback.
    let mut rec = paused_idle_record();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ, "armed at the put");
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands.is_empty(), "no dispatch while paused");
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ, "request stays parked");

    // Go re-arms from the button and dispatches; the wholesale
    // `mip = MIP_JOGF` consumes the parked request (C 1913-1918 + 2106).
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { velocity, .. } if *velocity > 0.0
        )),
        "Go dispatches the parked jog"
    );
    assert_eq!(rec.stat.mip, MipFlags::JOGF, "JOG_REQ consumed at dispatch");
}

#[test]
fn test_jogf_release_clears_parked_jog_req() {
    // C special() 3043-3044: jogf == 0 clears a parked MIP_JOG_REQ.
    let mut rec = paused_idle_record();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    assert_eq!(rec.stat.mip, MipFlags::empty());

    // Go with nothing parked dispatches no jog.
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. }))
    );
}

#[test]
fn test_jogf_put_at_limit_switch_does_not_arm_jog_req() {
    // C special() 3045: `mip == MIP_DONE && !pmr->hls` — at the limit
    // switch the press latches the button but arms nothing.
    let mut rec = paused_idle_record();
    rec.limits.hls = 1;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert!(rec.ctrl.jogf != 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

#[test]
fn test_stop_drops_a_parked_jog_with_its_button() {
    // C keeps the button (1893 clears it on a moving axis only), and Go jogs.
    let mut rec = paused_idle_record();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Stop);
    assert_eq!((rec.stat.mip, rec.ctrl.jogf), (MipFlags::empty(), 0));
    rec.put_field("SPMG", EpicsValue::Short(3)).unwrap();
    assert_eq!(rec.plan_motion(CommandSource::Spmg).commands, []);
}

#[test]
fn test_jogf_release_while_idle_is_noop() {
    // C 2148 gate: stop-jogging requires MIP_JOGF/JOGR in mip. A release
    // on an idle record must not fabricate a deceleration.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(effects.commands.is_empty(), "no spurious stop command");
    assert_eq!(rec.stat.dmov, 1);
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

#[test]
fn test_queued_home_resumes_with_homf_mip() {
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert_eq!(
        rec.stat.mip,
        MipFlags::HOMF | MipFlags::STOP,
        "queued home readback (C 2023/2028)"
    );

    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { forward: true, .. }))
    );
    assert_eq!(rec.stat.mip, MipFlags::HOMF, "C 866 keeps the HOME bit");
}

#[test]
fn test_jogf_release_cancels_queued_jog() {
    // C 2148-2156 on a queued jog (mip = JOGF|STOP): the release pass
    // drops JOGF from MIP, so the request dies with the in-flight stop.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    queue_jog_behind_pause_stop(&mut rec);

    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    assert_eq!(rec.stat.mip, MipFlags::STOP | MipFlags::JOG_STOP);

    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "cancelled request must not resurrect at the stop completion"
    );
    assert!(rec.stat.dmov != 0);
}

#[test]
fn test_bare_release_kills_queued_jog_at_resume() {
    // A release that lands only in the button state (overtaken in
    // last_write, never processed as Jogf): C re-fires no jog at the stop
    // completion (postProcess re-fires only a home), held or not.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    queue_jog_behind_pause_stop(&mut rec);

    rec.ctrl.jogf = 0; // bare release, no process pass
    let effects = complete_stop_at(&mut rec, 30.0);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "released queued jog must not resurrect"
    );
    assert!(rec.stat.dmov != 0, "plain pp stop finalizes");
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

#[test]
fn test_go_with_jog_button_at_limit_switch_collapses_stop() {
    // C 1913-1925: at the limit switch the latched button does not
    // re-arm the jog; the bare MIP_STOP collapses to DONE instead of
    // leaving the record stuck in STOP.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap(); // latched during the pause
    rec.limits.hls = 1;
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "C 1916: jogf && !hls required to re-arm"
    );
    assert_eq!(rec.stat.mip, MipFlags::empty(), "STOP collapses to DONE");
}

#[test]
fn test_jog_direction_folds_dir_into_dial_command() {
    // C 2119: jogv = (jvel * dir) / mres — the commanded velocity sign
    // carries DIR, so a JOGF (user-forward) on a DIR=Neg axis must be
    // dial-negative. CDIR stays raw: jogf, inverted for DIR=Neg and
    // MRES<0 (C 2126-2137).
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("DIR", EpicsValue::Short(1)).unwrap(); // Neg
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    let dial_dir = effects.commands.iter().find_map(|c| match c {
        MotorCommand::MoveVelocity { velocity, .. } => Some(*velocity > 0.0),
        _ => None,
    });
    assert_eq!(
        dial_dir,
        Some(false),
        "JOGF with DIR=Neg commands dial-negative (C 2119 jvel*dir)"
    );
    assert!(
        rec.stat.cdir == 0,
        "CDIR raw-frame: jogf ^ DIR=Neg ^ MRES>0"
    );
}

#[test]
fn test_go_during_pause_deceleration_resumes_move() {
    // C 1854-1925: Pause mid-move stops the axis (wholesale MIP_STOP);
    // a Go written BEFORE the stop completes collapses MIP_STOP to DONE
    // on that same pass (C runs the top block ungated) and falls
    // through to the move block, which re-fires the unfinished move
    // (!dmov, C 2241/2455) — the new MOVE supersedes the decelerating
    // stop in the controller. The Go edge must not be dropped.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;

    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    assert_eq!(rec.stat.mip, MipFlags::STOP);

    // Go arrives while still decelerating (no completion poll yet).
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (*position - 50.0).abs() < 1e-9
        )),
        "Go during the pause deceleration must re-fire the move"
    );
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
}

#[test]
fn test_go_with_queued_home_defers_to_replay_not_move_dispatch() {
    // C 2455 dispatch gate: mip = HOMF|STOP (queued home) is neither
    // MIP_DONE nor MIP_RETRY, so a Go pass must NOT dispatch a move
    // over it; the queued home replays at stop completion (856-891).
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.ctrl.spmg = SpmgMode::MOVE; // so the later Go write is an edge
    rec.plan_motion(CommandSource::Spmg);
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert_eq!(rec.stat.mip, MipFlags::HOMF | MipFlags::STOP);

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "queued home keeps its replay path; Go must not dispatch a move"
    );
    assert_eq!(rec.stat.mip, MipFlags::HOMF | MipFlags::STOP);

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    let effects = rec.check_completion();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "queued home replays at stop completion"
    );
}

#[test]
fn test_spmg_move_during_deceleration_abandons_queued_jog_and_resumes() {
    // C 1927-1933: the Move arm assigns mip = MIP_DONE WHOLESALE with
    // rcnt = 0 — a queued jog loses its MIP direction bits (never
    // replayed) and the move block re-fires the unfinished target.
    let mut rec = MotorRecord::new();
    rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    queue_jog_behind_pause_stop(&mut rec);

    rec.ctrl.spmg = SpmgMode::MOVE;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "Move resumes the unfinished target"
    );
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    // Completion: the abandoned jog must not replay.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.pos.rbv = 50.0;
    rec.pos.drbv = 50.0;
    let effects = rec.check_completion();
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "queued jog was abandoned wholesale by the Move resume (C 1927-1933)"
    );
}

#[test]
fn test_spmg_move_restores_to_pause_on_close_enough() {
    // C maybeRetry close-enough (1096-1101): a motion initiated under
    // SPMG=Move reverts to Pause when the target is reached.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.ctrl.spmg = SpmgMode::MOVE;
    rec.internal.lspg = SpmgMode::MOVE; // settled, not a fresh edge
    rec.retry.rdbd = 0.1;
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.pos.rbv = 50.0;
    rec.pos.drbv = 50.0;
    rec.check_completion();
    assert_eq!(rec.ctrl.spmg, SpmgMode::PAUSE, "Move is a one-shot");
    assert_eq!(
        rec.internal.lspg,
        SpmgMode::PAUSE,
        "restore is not a user transition: the latent-SPMG tracker follows"
    );
}

#[test]
fn test_spmg_move_giveup_miss_keeps_move() {
    // C maybeRetry give-up (1059-1074): too many retries latches MISS
    // and collapses to DONE WITHOUT the Move->Pause restore — C keeps
    // that assignment commented out (1062). Only the close-enough
    // branch restores.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.ctrl.spmg = SpmgMode::MOVE;
    rec.internal.lspg = SpmgMode::MOVE;
    rec.retry.rtry = 1;
    rec.retry.rdbd = 0.1;
    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);

    // First completion far from target: arms the retry (rcnt 0 -> 1).
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.pos.rbv = 45.0;
    rec.pos.drbv = 45.0;
    rec.check_completion();
    assert_eq!(rec.retry.rcnt, 1);

    // Second completion still far: rcnt >= rtry — give up, MISS.
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion();
    assert!(rec.retry.miss != 0, "give-up latches MISS");
    assert_eq!(rec.stat.dmov, 1);
    assert_eq!(
        rec.ctrl.spmg,
        SpmgMode::MOVE,
        "give-up keeps SPMG=Move (C 1062 restore is commented out)"
    );
}

#[test]
fn test_spmg_move_home_completion_keeps_move() {
    // A home completion goes through postProcess (893-906) and never
    // reaches maybeRetry (process 1427 sees mip == MIP_DONE), so the
    // Move->Pause restore does not apply to it.
    let mut rec = MotorRecord::new();
    rec.ctrl.spmg = SpmgMode::MOVE;
    rec.internal.lspg = SpmgMode::MOVE;
    rec.ctrl.homf = 1;
    rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));

    rec.stat.msta = MstaFlags::DONE;
    rec.stat.movn = 0;
    rec.check_completion();
    assert_eq!(rec.stat.dmov, 1);
    assert_eq!(
        rec.ctrl.spmg,
        SpmgMode::MOVE,
        "home completion never reaches the maybeRetry restore"
    );
}

#[test]
fn test_rhls_rlls_raw_limit_readbacks() {
    // C 3727-3734: RHLS/RLLS hold the raw MSTA limit bits unmapped;
    // HLS/LLS derive from them by DIR/MRES polarity. Under inverted
    // polarity the user pair swaps while the raw pair does not.
    let mut rec = MotorRecord::new();
    rec.conv.mres = -1.0; // inverted polarity with DIR=Pos
    let status = asyn_rs::interfaces::motor::MotorStatus {
        high_limit: true,
        low_limit: false,
        done: true,
        ..Default::default()
    };
    rec.process_motor_info(&status);
    assert_eq!(rec.get_field("RHLS"), Some(EpicsValue::Short(1)));
    assert_eq!(rec.get_field("RLLS"), Some(EpicsValue::Short(0)));
    assert_eq!(
        rec.get_field("HLS"),
        Some(EpicsValue::Short(0)),
        "user high maps from raw LOW under inverted polarity"
    );
    assert_eq!(rec.get_field("LLS"), Some(EpicsValue::Short(1)));
}

#[test]
fn test_vers_reports_ported_record_version() {
    // C 196/608: init_record pass 0 stamps VERS with the motorRecord
    // VERSION (7.4), SPC_NOMOD.
    let mut rec = MotorRecord::new();
    rec.init_record(0).unwrap();
    assert_eq!(rec.get_field("VERS"), Some(EpicsValue::Float(7.4)));
}

#[test]
fn test_pid_gain_clamp_under_gain_support() {
    // C special pidcof (3003-3014): GAIN_SUPPORT clamps the PID gains
    // to [0,1] at write time.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.stat.msta = MstaFlags::GAIN_SUPPORT;
    rec.put_field("PCOF", EpicsValue::Double(1.5)).unwrap();
    rec.put_field("ICOF", EpicsValue::Double(-0.5)).unwrap();
    rec.put_field("DCOF", EpicsValue::Double(0.25)).unwrap();
    assert_eq!(rec.pid.pcof, 1.0);
    assert_eq!(rec.pid.icof, 0.0);
    assert_eq!(rec.pid.dcof, 0.25);
}

#[test]
fn test_pid_gain_raw_store_without_gain_support() {
    // C: the whole pidcof block is inside `if (GAIN_SUPPORT)` — a
    // controller without it stores the raw value, unclamped.
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("PCOF", EpicsValue::Double(1.5)).unwrap();
    assert_eq!(rec.pid.pcof, 1.5);
}

#[test]
fn test_pid_gain_put_forwards_driver_command() {
    // C special pidcof (3003-3026): with GAIN_SUPPORT each coefficient
    // put builds SET_PGAIN/SET_IGAIN/SET_DGAIN with the CLAMPED value
    // and sends it from special(), with no process.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    let mut rx = capture(&mut rec);
    rec.stat.msta = MstaFlags::DONE | MstaFlags::GAIN_SUPPORT;
    rec.put_field("PCOF", EpicsValue::Double(1.5)).unwrap();
    rec.put_field("ICOF", EpicsValue::Double(0.3)).unwrap();
    rec.put_field("DCOF", EpicsValue::Double(-0.5)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [
            MotorCommand::SetPidGain {
                kind: PidGainKind::Proportional,
                gain: 1.0,
            },
            MotorCommand::SetPidGain {
                kind: PidGainKind::Integral,
                gain: 0.3,
            },
            MotorCommand::SetPidGain {
                kind: PidGainKind::Derivative,
                gain: 0.0,
            },
        ],
        "put order preserved, values clamped before emission (C 3005-3017)"
    );
}

#[test]
fn test_pid_gain_put_no_forward_without_gain_support() {
    // C: no GAIN_SUPPORT — no build_trans, the put is a raw store.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("PCOF", EpicsValue::Double(0.5)).unwrap();
    assert_eq!(sent(&mut rx), [], "no SET_PGAIN without GAIN_SUPPORT");
}

#[test]
fn test_dial_limit_put_forwards_one_sided() {
    // C set_dial_highlimit (4236-4277) / set_dial_lowlimit (4287-4328):
    // a dial-limit put sends exactly ONE limit command, dial/MRES in
    // steps, on the register MRES's sign selects.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetHighLimit { position: 1000.0 }]
    );

    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetLowLimit { position: -1000.0 }]
    );

    // C 4246-4250: MRES<0 flips the dial high limit onto the low register.
    rec.conv.mres = -0.01;
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetLowLimit { position: -1000.0 }]
    );
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetHighLimit { position: 1000.0 }]
    );
}

#[test]
fn test_user_limit_put_folds_dir_into_forwarded_side() {
    // C set_user_highlimit (4076-4147): with DIR=Neg the user HIGH
    // limit lands on the dial LOW side, so the driver forward is the
    // LOW limit (C folds `dir_positive`); DIR=Pos forwards HIGH.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.init_record(1).unwrap();

    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetHighLimit { position: 1000.0 }]
    );

    rec.conv.dir = MotorDir::NEG;
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetLowLimit { position: -1000.0 }],
        "user high under DIR=Neg is the dial low limit"
    );
}

/// A model-1 device's build_trans on SET_HIGH/LOW_LIMIT: devEMC18011.cc
/// (394-398) refuses every limit; devMM4000.cc (316-336) refuses one
/// past the controller's own travel limit and resets the record's dial
/// limit to it.
struct LimitDevice {
    controller_high: Option<f64>,
}

impl crate::device_support::BuildTrans for LimitDevice {
    fn limit(&self, high: bool, raw: f64, _mres: f64) -> crate::device_support::LimitBuild {
        use crate::device_support::{DialLimitReset, LimitBuild};
        match self.controller_high {
            None => LimitBuild::Refused(None),
            Some(max) if high && raw > max => LimitBuild::Refused(Some(DialLimitReset::Dhlm(max))),
            Some(_) => LimitBuild::Built,
        }
    }
}

fn limit_device_record(
    controller_high: Option<f64>,
) -> (
    MotorRecord,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<crate::poll_loop::ToAxis>,
) {
    let mut rec = MotorRecord::new();
    let (port, rx) = crate::device_support::CommandPort::capture();
    rec.set_command_port(
        port.with_build_trans(std::sync::Arc::new(LimitDevice { controller_high })),
    );
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.limits.dhlm = 100.0;
    rec.limits.hlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.limits.llm = -100.0;
    rec.limits.rhlm = 100.0;
    rec.limits.rllm = -100.0;
    rec.init_record(1).unwrap();
    (rec, rx)
}

/// C set_user_highlimit (4112-4121): a refused limit sends nothing and
/// HLM goes back to the dial limit it would have replaced.
#[test]
fn test_refused_user_limit_restores_hlm() {
    let (mut rec, mut rx) = limit_device_record(None);
    rec.put_field("HLM", EpicsValue::Double(50.0)).unwrap();
    assert_eq!(sent(&mut rx), []);
    assert_eq!(
        (rec.limits.hlm, rec.limits.dhlm, rec.limits.rhlm),
        (100.0, 100.0, 100.0)
    );

    rec.conv.dir = MotorDir::NEG;
    rec.put_field("HLM", EpicsValue::Double(50.0)).unwrap();
    assert_eq!(sent(&mut rx), []);
    assert_eq!((rec.limits.hlm, rec.limits.dllm), (100.0, -100.0));
    rec.put_field("LLM", EpicsValue::Double(-50.0)).unwrap();
    assert_eq!((rec.limits.llm, rec.limits.dhlm), (-100.0, 100.0));
}

/// A limit the device reset is scaled from there, as every other one.
#[test]
fn a_resolution_put_scales_the_dial_limit_a_device_reset() {
    for sent in [90.0, f64::INFINITY] {
        for (put, dir) in [
            ("DHLM", MotorDir::POS),
            ("HLM", MotorDir::POS),
            ("LLM", MotorDir::NEG),
        ] {
            for (field, v) in [("MRES", 2.0), ("MRES", -2.0), ("UREV", 400.0)] {
                let at = format!("{put} {sent}, {field} {v}");
                let (mut rec, _) = limit_device_record(Some(80.0));
                rec.conv.dir = dir;
                let sent = if put == "LLM" { -sent } else { sent };
                rec.put_field(put, EpicsValue::Double(sent)).unwrap();
                assert_eq!((rec.limits.dhlm, rec.limits.rhlm), (80.0, 80.0), "{at}");
                rec.put_field(field, EpicsValue::Double(v)).unwrap();
                assert_eq!(rec.conv.mres, v.signum() * 2.0, "{at}");
                let dial = (rec.limits.dhlm, rec.limits.dllm);
                let expected = if v < 0.0 {
                    (200.0, -160.0)
                } else {
                    (160.0, -200.0)
                };
                assert_eq!(dial, expected, "{at}");
            }
        }
    }
}

/// devEMC18011 tests the selected motor (:233) before its limit refusal
/// (:394-398): a limit put while another motor is selected is OK with
/// nothing built, so HLM keeps the put.
#[test]
fn test_deferred_limit_is_not_refused() {
    struct DefersAll;
    impl crate::device_support::BuildTrans for DefersAll {
        fn limit(&self, _: bool, _: f64, _: f64) -> crate::device_support::LimitBuild {
            crate::device_support::LimitBuild::Refused(None)
        }
        fn defers(&self, _: &MotorCommand) -> bool {
            true
        }
    }
    let (mut rec, _) = limit_device_record(None);
    let (port, mut rx) = crate::device_support::CommandPort::capture();
    rec.set_command_port(port.with_build_trans(std::sync::Arc::new(DefersAll)));
    rec.put_field("HLM", EpicsValue::Double(50.0)).unwrap();
    assert_eq!(sent(&mut rx), [MotorCommand::Poll]);
    assert_eq!((rec.limits.hlm, rec.limits.dhlm), (50.0, 50.0));
}

/// devEMC18011.cc:233-240 decides deferral once per build_trans call: a
/// device whose answer changes between two asks (another motor selected
/// meanwhile) is asked once, and the deferred limit goes out as INFO.
#[test]
fn test_a_limit_is_asked_for_deferral_once() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    struct DefersFirst(AtomicUsize);
    impl crate::device_support::BuildTrans for DefersFirst {
        fn limit(&self, _: bool, _: f64, _: f64) -> crate::device_support::LimitBuild {
            crate::device_support::LimitBuild::Refused(None)
        }
        fn defers(&self, _: &MotorCommand) -> bool {
            self.0.fetch_add(1, Ordering::Relaxed) == 0
        }
    }
    let (mut rec, _) = limit_device_record(None);
    let device = std::sync::Arc::new(DefersFirst(AtomicUsize::new(0)));
    let (port, mut rx) = crate::device_support::CommandPort::capture();
    rec.set_command_port(port.with_build_trans(device.clone()));
    rec.put_field("HLM", EpicsValue::Double(50.0)).unwrap();
    let asked = device.0.load(Ordering::Relaxed);
    assert_eq!((asked, sent(&mut rx)), (1, vec![MotorCommand::Poll]));
}

/// A DHLM/DLLM put runs C special()'s set_dial_highlimit/lowlimit
/// (2806-2813); a dbLoadRecords field() is a raw write that runs neither,
/// so a load leaves HLM/LLM and the raw limits alone.
#[test]
fn test_a_loaded_dial_limit_moves_no_user_limit() {
    let mut rec = MotorRecord::new();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    assert_eq!(
        (
            rec.limits.hlm,
            rec.limits.llm,
            rec.limits.rhlm,
            rec.limits.rllm
        ),
        (0.0, 0.0, 0.0, 0.0)
    );
}

/// C set_user_highlimit: the device's reset of DHLM is what HLM follows.
#[test]
fn test_clamped_user_limit_follows_the_device_reset() {
    let (mut rec, mut rx) = limit_device_record(Some(80.0));
    rec.put_field("HLM", EpicsValue::Double(90.0)).unwrap();
    assert_eq!(sent(&mut rx), []);
    assert_eq!(
        (rec.limits.hlm, rec.limits.dhlm, rec.limits.rhlm),
        (80.0, 80.0, 80.0)
    );

    rec.put_field("HLM", EpicsValue::Double(70.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetHighLimit { position: 70.0 }]
    );
    assert_eq!(
        (rec.limits.hlm, rec.limits.dhlm, rec.limits.rhlm),
        (70.0, 70.0, 70.0)
    );
}

/// C set_dial_highlimit (4236-4277): a refusal only skips the send; HLM
/// and RHLM follow DHLM as the device left it (C's RHLM is the write's).
#[test]
fn test_clamped_dial_limit_follows_the_device_reset() {
    let (mut rec, mut rx) = limit_device_record(Some(80.0));
    rec.put_field("DHLM", EpicsValue::Double(90.0)).unwrap();
    assert_eq!(sent(&mut rx), []);
    assert_eq!(
        (rec.limits.hlm, rec.limits.dhlm, rec.limits.rhlm),
        (80.0, 80.0, 80.0)
    );

    let (mut rec, mut rx) = limit_device_record(None);
    rec.put_field("DLLM", EpicsValue::Double(-50.0)).unwrap();
    assert_eq!(sent(&mut rx), []);
    assert_eq!(
        (rec.limits.llm, rec.limits.dllm, rec.limits.rllm),
        (-50.0, -50.0, -50.0)
    );
}

#[test]
fn test_limit_put_during_load_does_not_forward() {
    // C: dbLoadRecords applies field() as raw struct writes — special()
    // never runs, so a loaded limit emits no driver command. The send
    // helper is init-gated like the raw-pair helpers.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    rec.conv.mres = 0.01;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [],
        "load-time limit put must not reach the driver"
    );
}

#[test]
fn test_frac_loads_raw_and_clamps_at_runtime() {
    // C clamps FRAC to [0.1, 1.5] in special() (motorRecord.cc:2816-2827),
    // which a dbLoadRecords field() never reaches.
    let mut rec = MotorRecord::new();
    rec.put_field("FRAC", EpicsValue::Float(2.0)).unwrap();
    assert_eq!(rec.retry.frac, 2.0);

    rec.init_record(1).unwrap();
    rec.put_field("FRAC", EpicsValue::Float(2.0)).unwrap();
    assert_eq!(rec.retry.frac, 1.5);
}

#[test]
fn test_special_sends_at_put_time_not_on_the_pass() {
    // C special() sends when the put lands, before any pass: a
    // coefficient put is on the wire before a later VAL put's pass, and
    // that pass does not repeat it.
    let mut rec = MotorRecord::new();
    let mut rx = capture(&mut rec);
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.limits.hlm = 100.0;
    rec.limits.llm = -100.0;
    rec.stat.msta = MstaFlags::DONE | MstaFlags::GAIN_SUPPORT;
    rec.init_record(1).unwrap();

    rec.put_field("PCOF", EpicsValue::Double(0.5)).unwrap();
    assert_eq!(
        sent(&mut rx),
        [MotorCommand::SetPidGain {
            kind: PidGainKind::Proportional,
            gain: 0.5,
        }]
    );
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    let effects = rec.do_process();
    assert!(
        matches!(
            effects.commands.as_slice(),
            [
                MotorCommand::SetVelocity { .. },
                MotorCommand::SetVelBase { .. },
                MotorCommand::MoveAbsolute { .. }
            ]
        ),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_mlst_alst_accept_put_field() {
    // C monitor() 3485-3501 anchors the MDEL/ADEL deadbands at the
    // last POSTED readback by writing MLST/ALST. The arms accept a
    // put_field write of both even though the fields stay SPC_NOMOD toward
    // CA. Pre-fix the write was FieldNotFound (silently swallowed).
    let mut rec = MotorRecord::new();
    rec.put_field("MLST", EpicsValue::Double(3.5)).unwrap();
    rec.put_field("ALST", EpicsValue::Double(4.5)).unwrap();
    assert_eq!(rec.get_field("MLST"), Some(EpicsValue::Double(3.5)));
    assert_eq!(rec.get_field("ALST"), Some(EpicsValue::Double(4.5)));
}

// C alarm_sub (motorRecord.cc:3367-3406) ported as the Record::check_alarms
// hook. One test per C arm/boundary.
mod alarm_sub {
    use super::*;
    use epics_base_rs::server::recgbl::alarm_status;
    use epics_base_rs::server::record::{AlarmSeverity, CommonFields};

    fn common() -> CommonFields {
        let mut common = CommonFields::default();
        common.udf = 0;
        common
    }

    // C 3372-3376: UDF raises UDF_ALARM/INVALID and short-circuits the
    // limit checks — even with a limit switch active.
    #[test]
    fn udf_short_circuits_all_other_alarms() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 2; // MAJOR
        rec.limits.hls = 1;
        let mut c = common();
        c.udf = 1;
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::UDF_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Invalid);
    }

    // C 3372 tests `udf == TRUE`: a byte of 2 or 255 is defined, so the
    // limit arm below it runs.
    #[test]
    fn udf_other_than_one_falls_through_to_the_limit_checks() {
        for udf in [2, 255] {
            let mut rec = MotorRecord::new();
            rec.limits.hlsv = 2; // MAJOR
            rec.limits.hls = 1;
            let mut c = common();
            c.udf = udf;
            rec.check_alarms(&mut c);
            assert_eq!(c.nsta, alarm_status::HIGH_ALARM, "udf {udf}");
            assert_eq!(c.nsev, AlarmSeverity::Major, "udf {udf}");
        }
    }

    // C 3379-3383: HLS at HLSV severity.
    #[test]
    fn hls_raises_high_alarm_at_hlsv() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 2; // MAJOR
        rec.limits.hls = 1;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::HIGH_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Major);
    }

    // C 3379: dval STRICTLY above DHLM trips the soft-limit arm; exactly
    // at the limit does not.
    #[test]
    fn dval_above_dhlm_raises_high_alarm_but_at_limit_does_not() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 1; // MINOR
        rec.limits.dhlm = 10.0;
        rec.limits.dllm = -10.0;
        rec.pos.dval = 10.0;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(
            c.nsta,
            alarm_status::NO_ALARM,
            "dval == dhlm must not alarm"
        );

        rec.pos.dval = 10.5;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::HIGH_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Minor);
    }

    // C 3384-3388: the LOW arm gates on (and raises at) HLSV too — the
    // motor record has no low-side severity field.
    #[test]
    fn lls_raises_low_alarm_at_hlsv() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 3; // INVALID
        rec.limits.lls = 1;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::LOW_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Invalid);
    }

    #[test]
    fn dval_below_dllm_raises_low_alarm() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 2;
        rec.limits.dhlm = 10.0;
        rec.limits.dllm = -10.0;
        rec.pos.dval = -10.5;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::LOW_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Major);
    }

    // C: `if (pmr->hlsv && ...)` — HLSV=NO_ALARM disables both limit arms.
    #[test]
    fn hlsv_no_alarm_gates_limit_alarms_off() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 0;
        rec.limits.hls = 1;
        rec.limits.lls = 1;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::NO_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::NoAlarm);
    }

    // C 3392-3398: CNTRL_COMM_ERR raises COMM/INVALID and CLEARS the MSTA
    // bit (one-shot until the driver re-reports).
    #[test]
    fn comm_err_raises_comm_invalid_and_clears_msta_bit() {
        let mut rec = MotorRecord::new();
        rec.stat.msta = MstaFlags::COMM_ERR | MstaFlags::DONE;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::COMM_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Invalid);
        assert!(
            !rec.stat.msta.contains(MstaFlags::COMM_ERR),
            "C clears msta.Bits.CNTRL_COMM_ERR after raising the alarm"
        );
        assert!(rec.stat.msta.contains(MstaFlags::DONE), "other bits kept");

        // Second pass without a driver re-report: no comm alarm.
        let mut c2 = common();
        rec.check_alarms(&mut c2);
        assert_eq!(c2.nsta, alarm_status::NO_ALARM);
    }

    // C 3400-3403: EA_SLIP_STALL or RA_PROBLEM → STATE/MAJOR.
    #[test]
    fn slip_stall_or_problem_raises_state_major() {
        for bit in [MstaFlags::SLIP_STALL, MstaFlags::PROBLEM] {
            let mut rec = MotorRecord::new();
            rec.stat.msta = bit;
            let mut c = common();
            rec.check_alarms(&mut c);
            assert_eq!(c.nsta, alarm_status::STATE_ALARM, "{bit:?}");
            assert_eq!(c.nsev, AlarmSeverity::Major, "{bit:?}");
        }
    }

    // C falls through from the comm check to the slip/stall check;
    // recGblSetSevr keeps the higher severity, so COMM/INVALID wins.
    #[test]
    fn comm_err_and_problem_accumulate_comm_invalid_wins() {
        let mut rec = MotorRecord::new();
        rec.stat.msta = MstaFlags::COMM_ERR | MstaFlags::PROBLEM;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::COMM_ALARM);
        assert_eq!(c.nsev, AlarmSeverity::Invalid);
    }

    // C 3379-3388: an active limit switch outranks a comm/state alarm —
    // the limit arms return early.
    #[test]
    fn limit_switch_arm_returns_before_msta_checks() {
        let mut rec = MotorRecord::new();
        rec.limits.hlsv = 2;
        rec.limits.hls = 1;
        rec.stat.msta = MstaFlags::COMM_ERR;
        let mut c = common();
        rec.check_alarms(&mut c);
        assert_eq!(c.nsta, alarm_status::HIGH_ALARM);
        assert!(
            rec.stat.msta.contains(MstaFlags::COMM_ERR),
            "early return must leave the comm bit for the next pass"
        );
    }
}

// C process_exit (motorRecord.cc:1509-1510, restored by c970afbf after
// the 0ef39053 transition-only experiment): FLNK fires on every process
// pass that exits with DMOV true. Two passes the old per-path
// suppression wrongly silenced — both leave DMOV at 1, so C fires FLNK.
mod flnk_dmov_gate {
    use super::*;

    // A VAL write swallowed by the SPDB window (steps >= 1, inside
    // SPDB) leaves DMOV at 1 the whole pass — C's too_small branch
    // returns OK without touching dmov (2329-2348) and process_exit
    // fires FLNK.
    #[test]
    fn spdb_suppressed_write_with_dmov_high_fires_flnk() {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        rec.retry.spdb = 5.0;
        assert!(rec.stat.dmov != 0);
        rec.put_field("VAL", EpicsValue::Double(2.0)).unwrap();
        rec.set_event(MotorEvent::UserWrite(CommandSource::Val));
        let _ = rec.process();
        assert!(
            rec.stat.dmov != 0,
            "SPDB-suppressed write must not drop DMOV"
        );
        assert!(
            rec.should_fire_forward_link(),
            "C fires FLNK on the too-small pass (dmov stayed 1)"
        );
    }

    // A jog refused at a soft limit (C 2087-2105) clears the button and
    // returns OK with DMOV untouched — FLNK fires on that pass.
    #[test]
    fn refused_jog_at_soft_limit_fires_flnk() {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.conv.mres = 1.0;
        rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
        rec.limits.hlm = 10.0;
        rec.limits.llm = -10.0;
        rec.limits.dhlm = 10.0;
        rec.limits.dllm = -10.0;
        rec.pos.val = 10.0; // at HLM: val >= hlm - refusal
        rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
        rec.set_event(MotorEvent::UserWrite(CommandSource::Jogf));
        let _ = rec.process();
        assert!(rec.ctrl.jogf == 0, "refused jog must release the button");
        assert!(rec.stat.dmov != 0, "refused jog never starts motion");
        assert!(
            rec.should_fire_forward_link(),
            "C fires FLNK on the refusal pass (dmov stayed 1)"
        );
    }
}

// C set_user_highlimit / set_user_lowlimit / set_dial_highlimit /
// set_dial_lowlimit (motorRecord.cc:4076-4328): every limit write moves
// exactly ONE field in the other frame — the pair is never re-ordered.
mod one_sided_limit_writes {
    use super::*;

    // Writing HLM below the existing LLM must NOT swap the dial pair:
    // DHLM alone moves and the inverted pair persists.
    #[test]
    fn hlm_below_llm_preserves_inverted_dial_pair() {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 1.0;
        // A runtime put: a load-time HLM/LLM is a raw write.
        rec.init_record(1).unwrap();
        rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
        rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();

        rec.put_field("HLM", EpicsValue::Double(-20.0)).unwrap();
        assert_eq!(rec.limits.dhlm, -20.0, "only DHLM moves");
        assert_eq!(rec.limits.dllm, -10.0, "DLLM must stay as written");
        assert!(rec.limits.dllm > rec.limits.dhlm, "inverted pair kept");
    }

    // DIR=Neg: an HLM write lands in DLLM only (C 4090-4092), an LLM
    // write in DHLM only (C 4169-4171).
    #[test]
    fn dir_neg_hlm_write_updates_dllm_only() {
        let mut rec = MotorRecord::new();
        rec.conv.dir = MotorDir::NEG;
        rec.pos.off = 5.0;
        rec.limits.dhlm = 77.0;
        // A runtime put: a load-time HLM/LLM is a raw write.
        rec.init_record(1).unwrap();
        rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
        assert_eq!(rec.limits.dllm, -95.0); // -(100 - 5)
        assert_eq!(rec.limits.dhlm, 77.0, "DHLM untouched");
    }

    // DIR=Neg: a DHLM write lands in LLM only (C 4261-4264), a DLLM
    // write in HLM only (C 4312-4315).
    #[test]
    fn dir_neg_dhlm_write_updates_llm_only() {
        let mut rec = MotorRecord::new();
        rec.conv.dir = MotorDir::NEG;
        rec.conv.mres = 1.0;
        rec.pos.off = 5.0;
        rec.limits.hlm = 33.0;
        rec.init_record(1).unwrap();
        rec.put_field("DHLM", EpicsValue::Double(50.0)).unwrap();
        assert_eq!(rec.limits.llm, -45.0); // -(50) + 5
        assert_eq!(rec.limits.hlm, 33.0, "HLM untouched");
    }
}

// =============================================================================
// Runtime velocity clamps — C special() range_check and the VBAS/VMAX
// coupling tail (motorRecord.cc:2627-2732, 3056-3082, 3106-3147)
// =============================================================================

mod velocity_clamps {
    use super::*;

    fn inited() -> MotorRecord {
        let mut rec = MotorRecord::new();
        rec.conv.urev = 1.0;
        rec.init_record(1).unwrap();
        rec
    }

    // C 2690: a VELO above VMAX is clamped down; S follows.
    #[test]
    fn velo_clamped_into_vbas_vmax_window() {
        let mut rec = inited();
        rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
        rec.put_field("VMAX", EpicsValue::Double(4.0)).unwrap();
        rec.put_field("VELO", EpicsValue::Double(9.0)).unwrap();
        assert_eq!(rec.vel().velo, 4.0);
        assert_eq!(rec.vel().s, 4.0);
        rec.put_field("VELO", EpicsValue::Double(0.1)).unwrap();
        assert_eq!(rec.vel().velo, 0.5);
    }

    // C 4363-4372: max == 0 means "no ceiling" — only the VBAS floor applies.
    #[test]
    fn vmax_zero_means_no_ceiling() {
        let mut rec = inited();
        rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
        rec.put_field("VELO", EpicsValue::Double(900.0)).unwrap();
        assert_eq!(rec.vel().velo, 900.0);
    }

    // C 2628-2632 / 2660-2664: VBAS and VMAX are forced non-negative.
    #[test]
    fn negative_vbas_and_vmax_forced_to_zero() {
        let mut rec = inited();
        rec.put_field("VBAS", EpicsValue::Double(-1.0)).unwrap();
        assert_eq!(rec.vel().vbas, 0.0);
        rec.put_field("VMAX", EpicsValue::Double(-2.0)).unwrap();
        assert_eq!(rec.vel().vmax, 0.0);
    }

    // C 3110-3117: VMAX dropped below VBAS drags VBAS (and SBAS) down,
    // then every dependent velocity re-clamps into the new window.
    #[test]
    fn vmax_below_vbas_drags_vbas_down_and_reclamps() {
        let mut rec = inited();
        rec.put_field("VBAS", EpicsValue::Double(2.0)).unwrap();
        rec.put_field("VMAX", EpicsValue::Double(10.0)).unwrap();
        rec.put_field("VELO", EpicsValue::Double(8.0)).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(8.0)).unwrap();
        rec.put_field("VMAX", EpicsValue::Double(1.0)).unwrap();
        assert_eq!(rec.vel().vbas, 1.0, "VBAS dragged down to VMAX");
        assert_eq!(rec.vel().sbas, 1.0, "SBAS follows VBAS");
        assert_eq!(rec.vel().velo, 1.0, "VELO re-clamped");
        assert_eq!(rec.vel().jvel, 1.0, "JVEL re-clamped");
    }

    // C 3121-3127: VBAS raised above VMAX drags VMAX (and SMAX) up.
    #[test]
    fn vbas_above_vmax_drags_vmax_up() {
        let mut rec = inited();
        rec.put_field("VMAX", EpicsValue::Double(3.0)).unwrap();
        rec.put_field("VBAS", EpicsValue::Double(5.0)).unwrap();
        assert_eq!(rec.vel().vmax, 5.0, "VMAX dragged up to VBAS");
        assert_eq!(rec.vel().smax, 5.0, "SMAX follows VMAX");
        assert_eq!(rec.vel().velo, 5.0, "VELO re-clamped up to the new floor");
    }

    // C 3128-3147 velcheckA: BVEL/JVEL/HVEL re-clamp on a VBAS write, and
    // SBAK follows the clamped BVEL.
    #[test]
    fn vbas_write_reclamps_bvel_jvel_hvel() {
        let mut rec = inited();
        rec.put_field("VMAX", EpicsValue::Double(10.0)).unwrap();
        rec.put_field("BVEL", EpicsValue::Double(0.2)).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(0.2)).unwrap();
        rec.put_field("HVEL", EpicsValue::Double(0.2)).unwrap();
        rec.put_field("VBAS", EpicsValue::Double(1.0)).unwrap();
        assert_eq!(rec.vel().bvel, 1.0);
        assert_eq!(rec.vel().sbak, 1.0);
        assert_eq!(rec.vel().jvel, 1.0);
        assert_eq!(rec.vel().hvel, 1.0);
    }

    // C 2702 / 2725: the rev-unit pair members clamp in rev units
    // ([SBAS, SMAX]) and their EGU partner follows.
    #[test]
    fn s_and_sbak_clamp_in_rev_units() {
        let mut rec = inited();
        rec.conv.urev = 2.0;
        rec.put_field("SMAX", EpicsValue::Double(3.0)).unwrap();
        rec.put_field("S", EpicsValue::Double(5.0)).unwrap();
        assert_eq!(rec.vel().s, 3.0);
        assert_eq!(rec.vel().velo, 6.0, "VELO = S * |UREV|");
        rec.put_field("SBAK", EpicsValue::Double(7.0)).unwrap();
        assert_eq!(rec.vel().sbak, 3.0);
        assert_eq!(rec.vel().bvel, 6.0, "BVEL = SBAK * |UREV|");
    }

    // The clamps are C special() semantics — runtime only. During
    // dbLoadRecords (pre-init) every field() must land raw.
    #[test]
    fn clamps_inert_before_init() {
        let mut rec = MotorRecord::new();
        rec.put_field("VBAS", EpicsValue::Double(-1.0)).unwrap();
        assert_eq!(rec.vel().vbas, -1.0, "raw during load");
        rec.put_field("VELO", EpicsValue::Double(900.0)).unwrap();
        assert_eq!(rec.vel().velo, 900.0, "raw during load");
    }
}

// =============================================================================
// Init-time JVEL/JAR/HVEL derivation — C check_speed_and_resolution
// (motorRecord.cc:4055-4067)
// =============================================================================

mod init_jog_home_velocity_defaults {
    use super::*;

    // C 4055-4056: an unconfigured JVEL (no dbd initial → 0) takes VELO.
    #[test]
    fn unconfigured_jvel_defaults_to_velo() {
        let mut rec = MotorRecord::new();
        rec.put_field("VELO", EpicsValue::Double(3.0)).unwrap();
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().jvel, 3.0);
    }

    // C 4057-4058: a configured JVEL is clamped into [VBAS, VMAX].
    #[test]
    fn configured_jvel_clamped_at_init() {
        let mut rec = MotorRecord::new();
        rec.put_field("VMAX", EpicsValue::Double(2.0)).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(9.0)).unwrap();
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().jvel, 2.0);
    }

    // C 4060-4061: an unconfigured JAR takes VELO/ACCL.
    #[test]
    fn unconfigured_jar_defaults_to_velo_over_accl() {
        let mut rec = MotorRecord::new();
        rec.put_field("VELO", EpicsValue::Double(4.0)).unwrap();
        rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().jar, 8.0);
    }

    // C 4064-4065: an unconfigured HVEL takes VBAS.
    #[test]
    fn unconfigured_hvel_defaults_to_vbas() {
        let mut rec = MotorRecord::new();
        rec.put_field("VBAS", EpicsValue::Double(0.7)).unwrap();
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().hvel, 0.7);
    }

    // C 4066-4067: a configured HVEL is clamped into [VBAS, VMAX].
    #[test]
    fn configured_hvel_clamped_at_init() {
        let mut rec = MotorRecord::new();
        rec.put_field("VBAS", EpicsValue::Double(0.5)).unwrap();
        rec.put_field("HVEL", EpicsValue::Double(0.1)).unwrap();
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().hvel, 0.5);
    }
}

// =============================================================================
// Live JVEL retune + runtime JAR fallback — C special() motorRecordJVEL /
// motorRecordJAR (motorRecord.cc:3056-3078)
// =============================================================================

mod jvel_live_retune {
    use super::*;

    fn jogging_after_init(forward: bool) -> MotorRecord {
        let mut rec = MotorRecord::new();
        rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
        rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
        rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
        rec.init_record(1).unwrap(); // JVEL <- VELO = 1.0
        if forward {
            rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
            rec.plan_motion(CommandSource::Jogf);
        } else {
            rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
            rec.plan_motion(CommandSource::Jogr);
        }
        assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
        rec.stat.msta = MstaFlags::MOVING;
        rec.stat.movn = 1;
        rec
    }

    // C 3059-3072: JVEL written mid-jog re-sends the jog command with
    // the new velocity, same direction.
    #[test]
    fn jvel_write_during_active_jog_sends_jog_velocity() {
        let mut rec = jogging_after_init(true);
        let mut rx = capture(&mut rec);
        rec.put_field("JVEL", EpicsValue::Double(2.5)).unwrap();
        let commands = sent(&mut rx);
        assert!(
            matches!(
                commands.as_slice(),
                [
                    MotorCommand::RecordFields(_),
                    MotorCommand::SetAccel { .. },
                    MotorCommand::MoveDirection { forward: true },
                    MotorCommand::JogVelocity { velocity, .. }
                ] if *velocity == 2.5
            ),
            "retune sends JOG_VELOCITY at the new JVEL: {commands:?}"
        );
    }

    // C 3064-3065: a reverse jog keeps its direction through the retune.
    #[test]
    fn jvel_retune_keeps_reverse_direction() {
        let mut rec = jogging_after_init(false);
        let mut rx = capture(&mut rec);
        rec.put_field("JVEL", EpicsValue::Double(2.5)).unwrap();
        let commands = sent(&mut rx);
        assert!(
            matches!(
                commands.as_slice(),
                [
                    MotorCommand::RecordFields(_),
                    MotorCommand::SetAccel { .. },
                    MotorCommand::MoveDirection { forward: false },
                    MotorCommand::JogVelocity { velocity, .. }
                ] if *velocity < 0.0
            ),
            "reverse jog retunes in the reverse direction: {commands:?}"
        );
    }

    // C 3064: the retune reads JOGR, not the MIP bit — a reverse jog
    // whose JOGR is already released retunes forward.
    #[test]
    fn jvel_retune_reads_jogr_not_the_mip_bit() {
        let mut rec = jogging_after_init(false);
        rec.ctrl.jogr = 0;
        assert!(rec.stat.mip.contains(MipFlags::JOGR));
        let mut rx = capture(&mut rec);
        rec.put_field("JVEL", EpicsValue::Double(2.5)).unwrap();
        let commands = sent(&mut rx);
        assert!(
            matches!(
                commands.as_slice(),
                [
                    MotorCommand::RecordFields(_),
                    MotorCommand::SetAccel { .. },
                    MotorCommand::MoveDirection { forward: false },
                    MotorCommand::JogVelocity { velocity, .. }
                ] if *velocity > 0.0
            ),
            "JOGR 0 retunes forward: {commands:?}"
        );
    }

    // C 3059: the retune is gated on an active MIP jog bit — a JVEL
    // write while idle emits nothing.
    #[test]
    fn jvel_write_when_idle_emits_nothing() {
        let mut rec = MotorRecord::new();
        let mut rx = capture(&mut rec);
        rec.init_record(1).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(2.5)).unwrap();
        assert_eq!(sent(&mut rx), [], "no jog active, no retune");
    }

    // A refused JVEL put leaves the jog at the JVEL it runs at.
    #[test]
    fn a_refused_jvel_write_during_a_jog_sends_nothing() {
        let mut rec = jogging_after_init(true);
        let mut rx = capture(&mut rec);
        rec.put_field("JVEL", EpicsValue::Double(f64::NAN))
            .unwrap_err();
        assert_eq!(rec.vel().jvel, 1.0);
        assert_eq!(sent(&mut rx), [], "no retune at a refused JVEL");
    }

    // C 3074-3078: a non-positive JAR put is replaced by JVEL / 0.1 at
    // runtime.
    #[test]
    fn nonpositive_jar_put_takes_jvel_over_tenth() {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.put_field("JVEL", EpicsValue::Double(2.0)).unwrap();
        rec.put_field("JAR", EpicsValue::Double(-1.0)).unwrap();
        assert_eq!(rec.vel().jar, 20.0);
        rec.put_field("JAR", EpicsValue::Double(0.0)).unwrap();
        assert_eq!(rec.vel().jar, 20.0);
    }

    // During load the JAR fallback must stay inert: field() lands raw and
    // init derives the unconfigured value from VELO/ACCL.
    #[test]
    fn jar_zero_raw_during_load_then_init_derives() {
        let mut rec = MotorRecord::new();
        rec.put_field("VELO", EpicsValue::Double(4.0)).unwrap();
        rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
        rec.put_field("JAR", EpicsValue::Double(0.0)).unwrap();
        assert_eq!(rec.vel().jar, 0.0, "raw during load");
        rec.init_record(1).unwrap();
        assert_eq!(rec.vel().jar, 8.0, "init derives VELO/ACCL");
    }
}

// =============================================================================
// DLY watchdog orphan guard — C callbackFunc (motorRecord.cc:460-480)
// =============================================================================

mod dly_orphan_guard {
    use super::*;

    // A DelayExpired that fires after the wait was rescinded (a new move
    // replaced MIP and dropped DELAY_REQ) must do nothing — C callbackFunc
    // ignores the orphaned watchdog.
    #[test]
    fn orphaned_delay_expiry_is_ignored() {
        let mut rec = MotorRecord::new();
        rec.put_field("HLM", EpicsValue::Double(100.0)).unwrap();
        rec.put_field("LLM", EpicsValue::Double(-100.0)).unwrap();
        // Mid-move state with no DELAY_REQ armed (the wait was rescinded).
        rec.stat.mip = MipFlags::MOVE;
        rec.stat.dmov = 0;
        rec.set_event(MotorEvent::DelayExpired);
        let effects = rec.do_process();
        assert!(
            !rec.stat.mip.contains(MipFlags::DELAY_ACK),
            "orphaned expiry must not set DELAY_ACK"
        );
        assert!(!sends_get_info(&effects), "no status refresh for an orphan");
        assert_eq!(rec.stat.mip, MipFlags::MOVE, "MIP untouched");
    }

    // A live DELAY_REQ converts to DELAY_ACK with a status refresh
    // (C 470-478 REQ->ACK + scanOnce; the refresh is the GET_INFO step).
    #[test]
    fn armed_delay_expiry_acks_and_refreshes() {
        let mut rec = MotorRecord::new();
        rec.stat.mip = MipFlags::MOVE | MipFlags::DELAY_REQ;
        rec.stat.dmov = 0;
        rec.set_event(MotorEvent::DelayExpired);
        let effects = rec.do_process();
        assert!(rec.stat.mip.contains(MipFlags::DELAY_ACK));
        assert!(!rec.stat.mip.contains(MipFlags::DELAY_REQ));
        assert!(sends_get_info(&effects));
    }
}

// =============================================================================
// Retry decision deferred past DLY — C process() 1410-1456: maybeRetry runs
// only after the delay watchdog fires and the fresh status lands
// =============================================================================

mod retry_after_dly_settle {
    use super::*;

    // A completion with position error and DLY > 0 must arm the delay
    // (no retry command on the completion pass); the retry dispatches
    // only after DELAY_ACK.
    #[test]
    fn retry_waits_for_dly_settle() {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 0.1;
        rec.retry.rtry = 3;
        rec.retry.rdbd = 0.5;
        rec.timing.dly = 0.2;
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
        rec.do_process();
        assert!(rec.stat.mip.contains(MipFlags::MOVE));

        // Driver stops 2.0 short of the target: completion pass.
        rec.stat.msta = MstaFlags::DONE;
        rec.stat.movn = 0;
        rec.pos.drbv = 8.0;
        rec.pos.rbv = 8.0;
        let effects = rec.check_completion();
        assert!(
            !effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
            "no retry before the DLY settle: {:?}",
            effects.commands
        );
        assert!(rec.stat.mip.contains(MipFlags::DELAY_REQ));
        assert!(effects.schedule_delay.is_some(), "delay armed");
        assert_eq!(rec.retry.rcnt, 0, "no retry counted yet");

        // Watchdog fires, refreshed status lands: NOW the retry dispatches.
        rec.set_event(MotorEvent::DelayExpired);
        let effects = rec.do_process();
        assert!(sends_get_info(&effects), "C GET_INFO before maybeRetry");
        let effects = rec.check_completion();
        assert!(
            effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
            "retry dispatches after the settle: {:?}",
            effects.commands
        );
        assert_eq!(rec.retry.rcnt, 1);
        assert!(rec.stat.mip.contains(MipFlags::RETRY));
    }

    fn dly_record() -> MotorRecord {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.conv.mres = 0.1;
        rec.retry.rtry = 3;
        rec.retry.rdbd = 0.5;
        rec.timing.dly = 0.2;
        rec.retry.miss = 1; // latched by an earlier give-up
        rec
    }

    /// C 1427 tests `mip != MIP_DONE` with the DELAY bits still set, so
    /// every post-delay pass runs maybeRetry, whatever completed: landing
    /// close enough clears MISS and ends a Move one-shot in Pause
    /// (1084-1102); a readback that drifted during DLY retries (1077).
    fn assert_post_delay_maybe_retry(rec: &mut MotorRecord, drift: bool) {
        assert!(rec.stat.mip.contains(MipFlags::DELAY_REQ));
        rec.ctrl.spmg = SpmgMode::MOVE;
        rec.internal.lspg = SpmgMode::MOVE;
        rec.set_event(MotorEvent::DelayExpired);
        let _ = rec.do_process();
        let at = rec.pos.dval + if drift { 2.0 } else { 0.0 };
        rec.pos.drbv = at;
        rec.pos.rbv = at;
        let effects = rec.check_completion();
        let retried = effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. }));
        assert_eq!(retried, drift, "{:?}", effects.commands);
        if drift {
            assert!(rec.stat.mip.contains(MipFlags::RETRY));
            assert_eq!(rec.retry.rcnt, 1);
            assert!(rec.retry.miss != 0, "the retry branch leaves MISS");
        } else {
            assert!(rec.stat.mip.is_empty());
            assert!(rec.stat.dmov != 0);
            assert!(rec.retry.miss == 0, "close enough clears MISS");
            assert_eq!(rec.ctrl.spmg, SpmgMode::PAUSE);
        }
    }

    #[test]
    fn home_completion_post_delay_runs_maybe_retry() {
        for drift in [false, true] {
            let mut rec = dly_record();
            rec.stat.msta = MstaFlags::DONE;
            rec.put_field("HOMF", EpicsValue::Short(1)).unwrap();
            rec.do_process();
            assert!(rec.stat.mip.intersects(MipFlags::HOMF | MipFlags::HOMR));

            rec.stat.movn = 0;
            let effects = rec.check_completion();
            assert!(effects.schedule_delay.is_some(), "delay armed");
            assert_post_delay_maybe_retry(&mut rec, drift);
        }
    }

    #[test]
    fn jog_stop_completion_post_delay_runs_maybe_retry() {
        for drift in [false, true] {
            let mut rec = dly_record();
            rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
            rec.stat.msta = MstaFlags::DONE;
            rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
            rec.do_process();
            assert!(rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
            rec.stat.msta = MstaFlags::MOVING;
            rec.stat.movn = 1;
            rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
            rec.do_process();
            assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));

            rec.stat.msta = MstaFlags::DONE;
            rec.stat.movn = 0;
            rec.pos.drbv = 3.0;
            rec.pos.rbv = 3.0;
            let effects = rec.check_completion();
            assert!(effects.schedule_delay.is_some(), "delay armed");
            assert_post_delay_maybe_retry(&mut rec, drift);
        }
    }

    /// A stop leaves no target to retry: the axis may still creep during DLY.
    #[test]
    fn stop_completion_post_delay_takes_the_place() {
        for at in [8.0, 10.0] {
            let mut rec = dly_record();
            rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
            rec.do_process();
            rec.stat.msta = MstaFlags::MOVING;
            rec.stat.movn = 1;
            rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
            rec.do_process();
            assert!(rec.stat.mip.contains(MipFlags::STOP));

            // Axis halts 2.0 short; pp syncs the drive fields, then DLY arms.
            rec.stat.msta = MstaFlags::DONE;
            rec.stat.movn = 0;
            rec.pos.drbv = 8.0;
            rec.pos.rbv = 8.0;
            let effects = rec.check_completion();
            assert!(effects.schedule_delay.is_some(), "delay armed");
            rec.set_event(MotorEvent::DelayExpired);
            let _ = rec.do_process();
            rec.pos.drbv = at;
            rec.pos.rbv = at;
            assert_eq!(rec.check_completion().commands, []);
            assert!(rec.stat.mip.is_empty());
            assert!(rec.stat.dmov != 0);
            assert_eq!((rec.pos.val, rec.pos.dval, rec.retry.rcnt), (at, at, 0));
        }
    }

    // C 1405-1409 collapses MIP_LOAD_P to DONE ahead of the watchdog, so a
    // LOAD_POS completion never reaches a post-delay pass.
    #[test]
    fn load_pos_completion_skips_the_delay() {
        let mut rec = MotorRecord::new();
        rec.timing.dly = 0.2;
        rec.retry.miss = 1;
        rec.stat.msta = MstaFlags::DONE;
        rec.pos.val = 5.0;
        rec.pos.dval = 5.0;
        rec.pos.drbv = 5.0;
        rec.internal.lval = 5.0;
        rec.internal.ldvl = 5.0;
        rec.put_field("SET", EpicsValue::Short(1)).unwrap();
        rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
        rec.plan_motion(CommandSource::Set);
        assert_eq!(rec.stat.mip, MipFlags::LOAD_P);

        rec.process_motor_info(&asyn_rs::interfaces::motor::MotorStatus {
            done: true,
            ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(0.0)
        });
        let effects = rec.check_completion();
        assert!(effects.schedule_delay.is_none());
        assert!(rec.stat.mip.is_empty());
        assert!(rec.stat.dmov != 0);
        assert!(rec.retry.miss != 0, "no maybeRetry");
    }

    // DLY == 0: the evaluation runs on the completion pass itself.
    #[test]
    fn dly_zero_evaluates_immediately() {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 0.1;
        rec.retry.rtry = 3;
        rec.retry.rdbd = 0.5;
        rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
        rec.do_process();
        rec.stat.msta = MstaFlags::DONE;
        rec.stat.movn = 0;
        rec.pos.drbv = 8.0;
        rec.pos.rbv = 8.0;
        let effects = rec.check_completion();
        assert!(
            effects
                .commands
                .iter()
                .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
            "immediate retry with DLY=0: {:?}",
            effects.commands
        );
        assert_eq!(rec.retry.rcnt, 1);
    }
}

// =============================================================================
// MISS semantics — C maybeRetry is the only writer (1072 set, 1092 clear):
// rtry==0 leaves miss untouched, LS-blocked/close-enough clear it, dispatch
// never touches it
// =============================================================================

mod miss_semantics {
    use super::*;

    fn completed_short(rec: &mut MotorRecord) {
        rec.stat.msta = MstaFlags::DONE;
        rec.stat.mip = MipFlags::MOVE;
        rec.conv.mres = 0.001;
        rec.retry.rdbd = 0.1;
        rec.pos.dval = 10.0;
        rec.internal.ldvl = 10.0; // the dispatched target
        rec.pos.drbv = 9.5; // diff = 0.5 >= rdbd
    }

    // C 1054-1056: rtry == 0 disables retry — mip collapses, miss untouched.
    #[test]
    fn rtry_zero_does_not_latch_miss() {
        let mut rec = MotorRecord::new();
        completed_short(&mut rec);
        rec.retry.rtry = 0;
        rec.check_completion();
        assert_eq!(rec.stat.dmov, 1);
        assert!(rec.retry.miss == 0, "rtry==0 must not latch MISS");
    }

    // C 1054-1056: untouched also means a previously latched miss survives.
    #[test]
    fn rtry_zero_preserves_latched_miss() {
        let mut rec = MotorRecord::new();
        completed_short(&mut rec);
        rec.retry.rtry = 0;
        rec.retry.miss = 1;
        rec.check_completion();
        assert!(
            rec.retry.miss != 0,
            "rtry==0 leaves a latched MISS in place"
        );
    }

    // C 1367-1380: a limit switch in the commanded direction ends the
    // motion ahead of maybeRetry, whose close-enough branch alone clears
    // MISS (1090-1092); postProcess on the next pass never touches it.
    #[test]
    fn ls_stop_leaves_latched_miss() {
        let mut rec = MotorRecord::new();
        completed_short(&mut rec);
        rec.stat.mip = MipFlags::MOVE;
        rec.internal.lval = rec.pos.val;
        rec.retry.rtry = 3;
        rec.retry.miss = 1;
        rec.stat.cdir = 1; // commanded toward high limit
        (rec.limits.hls, rec.limits.rhls) = (1, 1);
        rec.check_completion();
        rec.check_completion();
        assert_eq!(rec.stat.dmov, 1);
        assert!(rec.retry.miss != 0, "no maybeRetry pass clears MISS");
        assert_eq!(rec.retry.rcnt, 0, "no retry dispatched against the limit");
    }

    // C 1084-1094: landing close enough clears a latched miss.
    #[test]
    fn close_enough_clears_miss() {
        let mut rec = MotorRecord::new();
        completed_short(&mut rec);
        rec.pos.drbv = 9.99; // diff = 0.01 < rdbd
        rec.retry.rtry = 3;
        rec.retry.miss = 1;
        rec.check_completion();
        assert!(rec.retry.miss == 0, "close-enough evaluation clears MISS");
    }

    // Dispatch is not a miss writer: a latched miss stays visible through
    // the next move until its own evaluation lands.
    #[test]
    fn dispatch_preserves_latched_miss() {
        let mut rec = MotorRecord::new();
        rec.conv.mres = 0.001;
        rec.retry.miss = 1;
        rec.put_field("VAL", EpicsValue::Double(5.0)).unwrap();
        rec.do_process();
        assert!(rec.stat.mip.contains(MipFlags::MOVE));
        assert!(
            rec.retry.miss != 0,
            "dispatch must not clear MISS (C only writes it in maybeRetry)"
        );
    }

    // Retry branch does not touch miss: a latched miss survives a retry
    // dispatch and clears only when the retry lands close enough.
    #[test]
    fn retry_dispatch_preserves_latched_miss() {
        let mut rec = MotorRecord::new();
        completed_short(&mut rec);
        rec.retry.rtry = 3;
        rec.retry.miss = 1;
        rec.check_completion();
        assert!(rec.stat.mip.contains(MipFlags::MOVE));
        assert!(
            rec.stat.mip.contains(MipFlags::RETRY),
            "retry marked in MIP"
        );
        assert_eq!(rec.retry.rcnt, 1);
        assert!(
            rec.retry.miss != 0,
            "retry branch leaves MISS untouched (C 1077-1082)"
        );
    }
}

// --- C do_work ordering: too_small before LVIO; the toward-valid
// --- exception; RCNT reset ahead of the refusal (2309/2352/2397) ---

#[test]
fn test_sub_step_write_past_limit_completes_without_lvio() {
    // C checks too_small (2309-2348) BEFORE the LVIO evaluation (2397):
    // a request whose raw error is under one step completes quietly even
    // when the target sits past a soft limit.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.drbv = 10.0;
    rec.pos.rbv = 10.0;
    rec.stat.msta = MstaFlags::DONE;

    // 10.0004 is past DHLM but NINT(0.0004/0.001) rounds to 0 steps.
    rec.put_field("VAL", EpicsValue::Double(10.0004)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);

    assert!(
        rec.limits.lvio == 0,
        "too_small wins over LVIO (C ordering)"
    );
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "no move dispatched"
    );
    assert_eq!(rec.internal.ldvl, 10.0004, "suppressed target adopted");
}

#[test]
fn test_toward_valid_exception_applies_to_non_preferred_move() {
    // C 2403-2406: a target beyond a limit but closer to the valid range
    // than the last one is allowed — the arm precedes the preferred/non-preferred
    // split, so it is granted on DVAL even when the move would do a
    // backlash leg whose pretarget is also outside.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("BACC", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("DHLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("DLLM", EpicsValue::Double(-10.0)).unwrap();
    rec.retry.bdst = 1.0; // away from BDST's side: non-preferred
    rec.pos.drbv = 15.0;
    rec.pos.rbv = 15.0;
    rec.internal.sent = crate::fields::Sent::rested(15.0); // stranded above the (lowered) limit
    rec.pos.rmp = 15_000;
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("VAL", EpicsValue::Double(12.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);

    assert!(
        rec.limits.lvio == 0,
        "toward-valid move allowed (C 2403-2406)"
    );
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "move dispatched, got {:?}",
        effects.commands
    );
}

#[test]
fn test_lvio_refused_fresh_move_still_resets_rcnt() {
    // C resets the retry counter (2352-2357) BEFORE the LVIO refusal
    // (2434-2452): a refused fresh move zeroes a latched RCNT.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.pos.drbv = 0.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.retry.rcnt = 3; // latched from an exhausted retry cycle

    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);

    assert!(rec.limits.lvio != 0, "target past DHLM refused");
    assert_eq!(rec.retry.rcnt, 0, "RCNT reset precedes the refusal");
}

#[test]
fn test_lvio_refused_write_rolls_back_drive_fields() {
    // C 2434-2452: a refused request restores VAL/DVAL/RVAL from the
    // last dispatched target — the refused value does not stick.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("VAL", EpicsValue::Double(50.0)).unwrap();
    rec.plan_motion(CommandSource::Val);

    assert!(rec.limits.lvio != 0);
    assert_eq!(rec.pos.val, 0.0, "VAL rolled back to LVAL");
    assert_eq!(rec.pos.dval, 0.0, "DVAL rolled back to LDVL");
    assert_eq!(rec.pos.rval, 0, "RVAL rolled back to LRVL");
    assert!(rec.stat.dmov != 0, "no motion started");
}

#[test]
fn test_lvio_refused_retry_collapses_to_done() {
    // C 2442-2451: an armed retry refused by LVIO collapses to MIP_DONE
    // and completes with DMOV = TRUE instead of leaving the record
    // stuck mid-retry. The retry turns non-preferred (dval == ldvl with
    // BDST > 0), so the pretarget check refuses what the original
    // preferred dispatch allowed.
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.limits.dhlm = 10.0;
    rec.limits.dllm = -10.0;
    rec.limits.hlm = 10.0;
    rec.limits.llm = -10.0;
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("BACC", EpicsValue::Double(0.5)).unwrap();
    rec.retry.bdst = 1.0;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 5;
    rec.stat.msta = MstaFlags::DONE;
    // Stranded below the valid range: the move up to -9.5 is preferred,
    // so its LVIO pass checks DVAL only (C 2410) and dispatches the
    // two-leg correction through the out-of-range pretarget -10.5.
    rec.pos.drbv = -12.0;
    rec.pos.rbv = -12.0;
    rec.internal.ldvl = -12.0;
    rec.internal.sent = crate::fields::Sent::rested(-12.0);
    rec.pos.rmp = -12_000;
    rec.internal.lval = -12.0;

    rec.put_field("VAL", EpicsValue::Double(-9.5)).unwrap();
    rec.plan_motion(CommandSource::Val);
    assert!(rec.limits.lvio == 0, "preferred dispatch allowed");
    assert!(rec.internal.backlash_pending);

    // Both legs run; the final approach stops short by 0.2 (> RDBD).
    for stop_at in [-10.5, -9.7] {
        let status = asyn_rs::interfaces::motor::MotorStatus {
            done: true,
            moving: false,
            ..asyn_rs::interfaces::motor::MotorStatus::default()
                .with_position(stop_at)
                .with_encoder_position(stop_at)
        };
        rec.process_motor_info(&status);
        rec.check_completion();
    }

    assert!(rec.limits.lvio != 0, "retry pretarget past DLLM refused");
    assert!(
        !rec.stat.mip.contains(MipFlags::RETRY),
        "RETRY collapsed to DONE (C 2442-2446)"
    );
    assert!(rec.stat.mip.is_empty());
    assert!(rec.stat.dmov != 0, "refused retry completes (C 2447-2451)");
    assert_eq!(rec.retry.rcnt, 1, "the armed retry kept its count");
}

/// C 1489: MIP_RETRY admits every callback of a retry leg to do_work, whose
/// move block re-runs LVIO. An encoder retry picks its preferred direction
/// from DIFF's sign (2391-2395), so overshooting the target turns it
/// non-preferred, and a pretarget past DLLM is refused mid-leg (2433-2452). C
/// takes RETRY and DMOV back while the axis still runs; here its stop does.
#[test]
fn test_retry_leg_overshoot_is_refused_on_its_moving_callback() {
    let at = |egu: f64, moving: bool| asyn_rs::interfaces::motor::MotorStatus {
        has_encoder: true,
        ..status_at(egu / 0.001, moving)
    };
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.conv.eres = 0.001;
    rec.conv.ueip = 1;
    rec.limits.dhlm = 10.0;
    rec.limits.dllm = -10.0;
    rec.limits.hlm = 10.0;
    rec.limits.llm = -10.0;
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("BACC", EpicsValue::Double(0.5)).unwrap();
    rec.retry.bdst = 1.0;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 5;
    rec.process_motor_info(&at(-9.9, false));
    rec.internal.ldvl = -9.9;
    rec.internal.lval = -9.9;
    rec.internal.lrvl = -9900;

    rec.put_field("VAL", EpicsValue::Double(-9.5)).unwrap();
    rec.plan_motion(CommandSource::Val);
    rec.process_motor_info(&at(-9.7, false));
    rec.check_completion();
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::MOVE);

    rec.process_motor_info(&at(-9.35, true));
    rec.check_completion();
    assert!(rec.limits.lvio != 0, "pretarget -10.5 past DLLM");
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::MOVE);
    assert_eq!(rec.stat.dmov, 0);

    rec.process_motor_info(&at(-9.35, false));
    let e = rec.check_completion();
    assert_eq!(e.commands, []);
    assert!(rec.stat.mip.is_empty());
    assert_eq!(rec.stat.dmov, 1);
}

/// A move to -9.5 whose retry leg, after a stop at -9.7, LVIO refuses:
/// its backlash pretarget -10.5 lies below DLLM -10.
fn moving_to_a_refused_retry() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.limits.dhlm = 10.0;
    rec.limits.dllm = -10.0;
    rec.limits.hlm = 10.0;
    rec.limits.llm = -10.0;
    rec.put_field("VELO", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.5)).unwrap();
    rec.put_field("BVEL", EpicsValue::Double(5.0)).unwrap();
    rec.put_field("BACC", EpicsValue::Double(0.5)).unwrap();
    rec.retry.bdst = 1.0;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 5;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.drbv = -12.0;
    rec.pos.rbv = -12.0;
    rec.internal.ldvl = -12.0;
    rec.internal.sent = crate::fields::Sent::rested(-12.0);
    rec.pos.rmp = -12_000;
    rec.internal.lval = -12.0;
    rec.put_field("VAL", EpicsValue::Double(-9.5)).unwrap();
    rec.do_process();
    rec
}

/// A stop at `at` (EGU, MRES 0.001) and its callback pass.
fn stop_at(rec: &mut MotorRecord, at: f64) -> ProcessEffects {
    rec.process_motor_info(&status_at(at / 0.001, false));
    rec.check_completion()
}

/// C 2434-2452: a retry leg LVIO refuses returns from the move block, so
/// a latched SYNC waits for the next pass's chain end (2540-2544).
#[test]
fn test_sync_waits_out_a_refused_retry() {
    let mut rec = moving_to_a_refused_retry();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.do_process();

    stop_at(&mut rec, -10.5);
    stop_at(&mut rec, -9.7);
    assert!(rec.limits.lvio != 0, "the retry leg was refused");
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));

    stop_at(&mut rec, -9.7);
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert!((rec.pos.val + 9.7).abs() < 1e-9, "{}", rec.pos.val);
}

/// A home held at a move's completion starts before the latched SYNC
/// applies: the home section (2013-2076) precedes the SYNC arm (2540).
#[test]
fn test_sync_waits_for_a_home_held_across_completion() {
    let mut rec = moving_to_50(0);
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    rec.ctrl.homf = 1;
    rec.process_motor_info(&status_at(5000.0, false));
    let e = rec.check_completion();
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));
}

/// A stop's pp completion runs postProcess and then do_work (1384-1398,
/// 1487-1492), whose chain end applies a SYNC latched during the stop.
#[test]
fn test_pp_completion_applies_a_latched_sync() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    let _state = live_axis(&mut rec);
    rec.process_motor_info(&status_at(1000.0, true));
    rec.check_completion();
    rec.put_field("STOP", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    rec.put_field("SYNC", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(1)));

    rec.process_motor_info(&status_at(2000.0, false));
    rec.check_completion();
    assert_eq!(rec.get_field("SYNC"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.pos.val, 20.0);
}

/// A held home starts in place of a retry leg LVIO would refuse: the home
/// section (2013-2076) precedes the move block (2241).
#[test]
fn test_a_held_home_takes_the_pass_of_a_refused_retry_leg() {
    let mut rec = moving_to_a_refused_retry();
    stop_at(&mut rec, -10.5);
    rec.ctrl.homf = 1;
    let e = stop_at(&mut rec, -9.7);
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "{:?}",
        e.commands
    );
}

#[test]
fn test_jog_with_inverted_limits_is_rejected() {
    // C 2089: DLLM > DHLM refuses the jog in either direction.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.limits.dhlm = -5.0;
    rec.limits.dllm = 5.0;
    rec.limits.hlm = -5.0;
    rec.limits.llm = 5.0;
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = 0.0;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        !effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "inverted limits refuse the jog"
    );
    assert!(rec.limits.lvio != 0);
    assert!(rec.ctrl.jogf == 0);
}

#[test]
fn test_jog_limit_disable_gate_is_dial_frame() {
    // C 2085-2086: the disabled-limits gate tests DHLM == DLLM == 0.0 —
    // the DIAL pair. A nonzero OFF leaves the user pair offset from
    // zero, but the limits are still disabled.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.limits.dhlm = 0.0;
    rec.limits.dllm = 0.0;
    rec.pos.off = 3.0;
    rec.limits.hlm = 3.0;
    rec.limits.llm = 3.0;
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = 50.0;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "disabled dial limits allow the jog, got {:?}",
        effects.commands
    );
    assert!(rec.limits.lvio == 0);
}

#[test]
fn test_jog_refusal_clears_both_buttons() {
    // C 2094-2104: the refusal releases BOTH buttons, not just the
    // pressed one.
    let mut rec = MotorRecord::new();
    // A runtime put: a load-time HLM/LLM is a raw write.
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(10.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-10.0)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.pos.val = 9.5;
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap(); // both held (e.g. racing writes)
    rec.plan_motion(CommandSource::Jogf);
    assert!(rec.limits.lvio != 0);
    assert!(rec.ctrl.jogf == 0, "JOGF released");
    assert!(rec.ctrl.jogr == 0, "JOGR released too (C 2099-2103)");
}

#[tokio::test]
async fn test_alarm_cycle_fans_out_alarm_mask_to_monitored_fields() {
    // C `monitor()` (motorRecord.cc:3456-3646): on a cycle whose alarm
    // transition fired, every field in the posting list goes out even
    // when unmarked — `local_mask = monitor_mask | (MARKED(x) ?
    // DBE_VAL_LOG : 0)` is non-zero for unmarked fields once
    // `monitor_mask != 0` — up to the short circuit, below which a field
    // posts only when one there is marked.
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::recgbl::EventMask;
    use epics_base_rs::types::DbFieldType;

    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    let db = PvDatabase::new();
    db.add_record("M1", Box::new(rec)).await.unwrap();
    let cell = db.get_record("M1").unwrap();
    let every = (EventMask::VALUE | EventMask::LOG | EventMask::ALARM).bits();
    let (mut dmov_rx, mut drbv_rx) = {
        let mut instance = cell.write();
        // A record is born UDF/`STAT=UDF` (dbCommon.dbd `initial("UDF")`), and
        // clearing that on the first process IS an alarm transition. This test
        // is about a QUIESCENT cycle, so start from the already-processed
        // state: defined value, alarm committed at NO_ALARM.
        instance.common.udf = 0;
        instance.common.stat = epics_base_rs::server::recgbl::alarm_status::NO_ALARM;
        instance.common.sevr = epics_base_rs::server::record::AlarmSeverity::NoAlarm;
        (
            instance
                .add_subscriber("DMOV", 1, DbFieldType::Char, every)
                .expect("DMOV subscriber"),
            instance
                .add_subscriber("DRBV", 2, DbFieldType::Double, every)
                .expect("DRBV subscriber"),
        )
    };
    let mut process = async |set: &dyn Fn(&mut MotorRecord)| {
        while dmov_rx.try_recv().is_ok() {}
        while drbv_rx.try_recv().is_ok() {}
        {
            let mut instance = cell.write();
            let rec = instance
                .record
                .as_any_mut()
                .and_then(|a| a.downcast_mut::<MotorRecord>())
                .expect("motor record downcast");
            set(rec);
        }
        db.process_record("M1").await.unwrap();
        let mask = |rx: &mut epics_base_rs::server::event_queue::EventReader| {
            rx.try_recv().ok().map(|e| e.mask())
        };
        (mask(&mut dmov_rx), mask(&mut drbv_rx))
    };

    // Quiescent pass: no alarm transition, DMOV unchanged — no DMOV post.
    let (dmov, _) = process(&|_| {}).await;
    assert_eq!(dmov, None, "no alarm and no change: DMOV must not post");

    // Raise a motor alarm without touching DMOV: MSTA RA_PROBLEM drives
    // STATE_ALARM/MAJOR in the alarm hook (C `alarm_sub`,
    // motorRecord.cc:3400-3403). A STUP still BUSY fires no implicit
    // GET_INFO (2546), so nothing below the short circuit is marked.
    let (dmov, drbv) = process(&|rec| {
        rec.stat.msta.insert(MstaFlags::PROBLEM);
        rec.stat.stup = 2;
    })
    .await;
    assert_eq!(
        drbv,
        Some(EventMask::ALARM),
        "alarm cycle posts unchanged listed fields with DBE_ALARM alone"
    );
    // The short circuit (3552-3553): with nothing below it marked, the
    // fields under it do not post on the alarm.
    assert_eq!(dmov, None, "nothing marked below the short circuit");

    // Clearing the alarm with STUP OFF: the implicit GET_INFO a driverless
    // record refuses still marks STUP (2550-2557), so the group below the
    // short circuit posts the alarm too.
    let (dmov, _) = process(&|rec| {
        rec.stat.msta.remove(MstaFlags::PROBLEM);
        rec.stat.stup = 0;
    })
    .await;
    assert_eq!(dmov, Some(EventMask::ALARM), "STUP marked");
}

#[test]
fn test_same_value_unblinked_pass_after_miss_giveup_refuses_with_get_info() {
    // C do_work entry gates (motorRecord.cc:2204, 2241) refuse a pass
    // that arrives WITHOUT the special() pass-0 blink — the closed-loop
    // DOL collection (a bare dbGetLink into VAL, 1994, no special) and
    // housekeeping passes. After a retry give-up (maybeRetry 1059-1074
    // adopts the unreached target into lval/ldvl/lrvl with MISS
    // latched), a same-value unblinked delivery fails `val != lval` and
    // `dval != ldvl || !dmov` — no new move dispatches; the pass falls
    // to the chain end and fires the implicit GET_INFO (2546-2560).
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.conv.mres = 0.001;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 3;
    rec.retry.rcnt = 3; // exhausted
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5; // error 0.5 > rdbd -> give-up

    let _ = rec.check_completion();
    assert!(rec.retry.miss != 0, "give-up latches MISS");
    assert!(rec.stat.dmov != 0);
    assert_eq!(rec.internal.ldvl, 10.0, "lasts adopt the unreached target");

    // Same-value delivery with no blink (no dbPut ran).
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "C 2241: same-value unblinked pass does not re-dispatch the move"
    );
    assert!(
        rec.retry.miss != 0,
        "MISS stays latched (only maybeRetry clears it)"
    );
    assert!(rec.stat.dmov != 0, "no DMOV pulse on the refused pass");
    assert!(
        sends_get_info(&effects),
        "chain end fires the implicit GET_INFO"
    );
    assert_eq!(rec.stat.stup, 2, "STUP goes BUSY for the refresh");
}

#[test]
fn test_same_value_dbput_after_miss_giveup_redispatches() {
    // A database put is preceded by the special() pass-0 blink
    // (motorRecord.cc:2591-2620): DMOV drops before the record
    // processes, the entry gate (2241) passes via `!dmov`, the target
    // sits 500 steps out (not too_small), and the dispatch gate (2455,
    // `mip == MIP_DONE`) sends the move again — C retries a missed
    // target on an operator re-put of the same value. Anchored first:
    // in C a dbPut pass can only exist after init_record, and an
    // unanchored mailbox-wired record parks every pass
    // (do_process_inner's anchor-first gate), which would swallow the
    // re-dispatch this test asserts on.
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(&mut rec, &state);
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.conv.mres = 0.001;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 3;
    rec.retry.rcnt = 3; // exhausted
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5; // error 0.5 > rdbd -> give-up

    let _ = rec.check_completion();
    assert!(rec.retry.miss != 0, "give-up latches MISS");
    assert!(rec.stat.dmov != 0);

    // dbPut of the same VAL: framework order is special(pass 0), then
    // put_field, then the pp process pass.
    rec.special("VAL", false, &Default::default()).unwrap();
    assert!(rec.stat.dmov == 0, "pass-0 blink drops DMOV");
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    let effects = rec.do_process();
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "C 2455: blinked same-value re-put re-dispatches the missed move"
    );
    assert!(rec.stat.dmov == 0, "move in flight");
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
    assert!(
        rec.retry.miss != 0,
        "MISS stays latched until maybeRetry lands close enough"
    );
}

#[test]
fn test_new_target_after_miss_giveup_dispatches() {
    // The give-up only adopts the OLD target into the lasts — a fresh
    // target re-enters the move block via `dval != ldvl` (C 2241).
    let mut rec = MotorRecord::new();
    rec.stat.msta = MstaFlags::DONE;
    rec.stat.mip = MipFlags::MOVE;
    rec.stat.dmov = 0;
    rec.conv.mres = 0.001;
    rec.retry.rdbd = 0.1;
    rec.retry.rtry = 3;
    rec.retry.rcnt = 3; // exhausted
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 9.5;

    let _ = rec.check_completion();
    assert!(rec.retry.miss != 0);

    rec.pos.val = 11.0;
    rec.pos.dval = 11.0;
    let effects = rec.plan_motion(CommandSource::Val);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "a new target dispatches normally after the give-up"
    );
    assert!(rec.stat.dmov == 0);
    assert!(rec.stat.mip.contains(MipFlags::MOVE));
}

#[test]
fn test_same_value_set_redefinition_resends_load_pos_when_blinked() {
    // C: a dbPut to DVAL is preceded by the special() pass-0 blink
    // (2591-2620) even in SET mode, so a same-value redefinition re-put
    // re-enters the move block via `!dmov` (2241) and the set test
    // (2257-2263) routes it to load_pos again — the redefinition is a
    // command, not a value change, and C re-sends LOAD_POS for it.
    // Without the blink (no fresh drive write) the entry gate refuses
    // and the pass falls to the chain end instead.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.conv.mres = 1.0;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.val = 5.0;
    rec.pos.dval = 5.0;
    rec.pos.drbv = 5.0;
    rec.internal.lval = 5.0;
    rec.internal.ldvl = 5.0;
    rec.internal.init_invariants_synced = true;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();

    rec.special("DVAL", false, &Default::default()).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "first redefinition dispatches LOAD_POS"
    );
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(0.0)
    };
    rec.process_motor_info(&status);
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0, "LOAD_P cycle completed");

    // Same-value re-put, blinked like every dbPut.
    rec.special("DVAL", false, &Default::default()).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(0.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects
            .commands
            .iter()
            .any(|c| matches!(c, MotorCommand::SetPosition { .. })),
        "C re-sends LOAD_POS on a blinked same-value redefinition re-put"
    );

    // Unblinked same-value pass (no fresh drive write): entry gate
    // (2241) refuses — chain end, implicit GET_INFO.
    let status = asyn_rs::interfaces::motor::MotorStatus {
        done: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default().with_position(0.0)
    };
    rec.process_motor_info(&status);
    let _ = rec.check_completion();
    assert!(rec.stat.dmov != 0, "second LOAD_P cycle completed");
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "no LOAD_POS on an unblinked same-value pass"
    );
    assert!(
        sends_get_info(&effects),
        "chain end fires the implicit GET_INFO"
    );
}

#[test]
fn test_unblinked_zero_tweak_refuses_and_falls_to_chain_end() {
    // An UNBLINKED zero fold (TWV = 0, no dbPut ran): the fold leaves
    // VAL unchanged, the collection gate (2204) and the move-block
    // entry (2241) both refuse, and the pass ends at the chain end
    // (implicit GET_INFO, 2546-2560) — no move, no DMOV pulse.
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.mres = 0.001;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 10.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.ctrl.twv = 0.0;
    rec.ctrl.twf = 1;

    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(
        effects.commands == [MotorCommand::Poll],
        "zero fold dispatches nothing"
    );
    assert!(rec.stat.dmov != 0, "no DMOV pulse on the refused pass");
    assert!(
        sends_get_info(&effects),
        "chain end fires the implicit GET_INFO"
    );
}

/// C 2204: the SET Variable redefinition is the VAL collection's, gated
/// on `val != lval`, so an unblinked zero fold redefines nothing and the
/// pass ends at the chain end like a non-SET one.
#[test]
fn test_set_variable_zero_tweak_falls_to_chain_end() {
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.mres = 0.001;
    rec.conv.set = 1;
    rec.conv.foff = FreezeOffset::VARIABLE;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 10.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.ctrl.twv = 0.0;
    rec.ctrl.twf = 1;

    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(sends_get_info(&effects), "{:?}", effects.commands);
    assert!(rec.ctrl.twf == 0);
}

#[test]
fn test_blinked_zero_tweak_completes_on_its_pass() {
    // A dbPut to TWF is preceded by the special() pass-0 blink
    // (2591-2620, TWF is in the blink list), so even a zero fold
    // (TWV = 0) enters the move block via `!dmov` (2241); at position
    // the request is too_small, which restores DMOV=TRUE on the same
    // pass with no controller command (C 2334-2343).
    let mut rec = MotorRecord::new();
    rec.set_device_state(crate::device_state::new_shared_state());
    rec.stat.msta = MstaFlags::DONE;
    rec.conv.mres = 0.001;
    rec.pos.val = 10.0;
    rec.pos.dval = 10.0;
    rec.pos.drbv = 10.0;
    rec.internal.lval = 10.0;
    rec.internal.ldvl = 10.0;
    rec.ctrl.twv = 0.0;

    rec.special("TWF", false, &Default::default()).unwrap();
    assert!(rec.stat.dmov == 0, "pass-0 blink drops DMOV");
    rec.ctrl.twf = 1;
    let effects = rec.plan_motion(CommandSource::Twf);
    assert!(effects.commands.is_empty(), "zero fold sends no command");
    assert!(rec.stat.dmov != 0, "C 2336: DMOV restored on the put pass");
    assert!(rec.stat.movn == 0, "no motion, no MOVN");
    assert!(!effects.request_poll, "nothing left for a later pass");
}

#[test]
fn test_special_pass0_blinks_dmov_for_drive_fields_only() {
    // C special() pass-0 (motorRecord.cc:2591-2620): exactly the six
    // drive fields blink DMOV; nothing else does, and the after-put
    // pass (pass 1) never blinks.
    for f in ["VAL", "DVAL", "RVAL", "RLV", "TWF", "TWR"] {
        let mut rec = MotorRecord::new();
        assert!(rec.stat.dmov != 0);
        rec.special(f, false, &Default::default()).unwrap();
        assert!(rec.stat.dmov == 0, "pass-0 blink drops DMOV for {f}");
    }
    let mut rec = MotorRecord::new();
    rec.special("VAL", true, &Default::default()).unwrap();
    assert!(rec.stat.dmov != 0, "after-put special does not blink");
    for f in ["TWV", "SET", "SPMG", "STOP", "HOMF", "JOGF", "VELO"] {
        rec.special(f, false, &Default::default()).unwrap();
        assert!(rec.stat.dmov != 0, "{f} is not a drive field — no blink");
    }
}

#[test]
fn test_init_record_pass1_restores_dmov_after_load_time_blink() {
    // C init_record (721-723): dmov = TRUE, movn = FALSE no matter
    // what the load wrote — a load-time write to a drive field may
    // have run the pass-0 blink, and DMOV must still start done.
    let mut rec = MotorRecord::new();
    rec.special("VAL", false, &Default::default()).unwrap();
    rec.put_field("VAL", EpicsValue::Double(1.0)).unwrap();
    assert!(rec.stat.dmov == 0, "load-time blink left DMOV low");
    rec.init_record(1).unwrap();
    init_device_half(
        &mut rec,
        &asyn_rs::interfaces::motor::MotorStatus::default(),
    );
    assert!(rec.stat.dmov != 0, "init restores DMOV=1 (C 721)");
    assert!(rec.stat.movn == 0, "init clears MOVN (C 723)");
}

#[test]
fn test_blinked_put_onto_hw_limit_completes_with_readback_adopted() {
    // A blinked put whose leg runs into an active hardware limit switch:
    // C dispatches it, the axis stops at the switch, and the LS-error
    // completion (1367-1380 -> postProcess 827-849) adopts the readback
    // into VAL/DVAL; the pulse completes with DMOV=1 and no stale target
    // is left for a later SPMG pass to dispatch.
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.mres = 0.001;
    let on_limit = MotorStatus {
        done: true,
        high_limit: true,
        ..MotorStatus::default().with_position(0.0)
    };
    rec.set_event(MotorEvent::DeviceUpdate(on_limit.clone()));
    rec.do_process();

    rec.special("VAL", false, &Default::default()).unwrap();
    rec.put_field("VAL", EpicsValue::Double(10.0)).unwrap();
    let effects = rec.do_process();
    assert!(!effects.commands.is_empty(), "C dispatches into the switch");
    assert!(rec.stat.dmov == 0);

    rec.set_event(MotorEvent::DeviceUpdate(on_limit.clone()));
    let effects = rec.do_process();
    assert!(
        sends_get_info(&effects),
        "C 1374: GET_INFO after the LS stop"
    );
    assert!(rec.stat.dmov == 0, "C 1371: DMOV stays FALSE");
    rec.set_event(MotorEvent::DeviceUpdate(on_limit));
    rec.do_process();
    assert!(rec.stat.dmov != 0, "the GET_INFO reply completes the pulse");
    assert_eq!(rec.pos.val, 0.0, "VAL adopts the limit readback");
    assert_eq!(rec.internal.ldvl, rec.pos.dval, "lasts follow the sync");

    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert!(
        effects.commands.is_empty(),
        "no stale target dispatches after the sync"
    );
}

#[test]
fn every_field_default_is_the_dbd_initial() {
    // A field with no `initial()` starts at zero (motorRecord.dbd TWV, which
    // had defaulted to 1 here). VERS, LVIO and MRES are what init_record
    // sets them to (608, 734, 3917), which lands the same after init.
    let rec = MotorRecord::default();
    let mut wrong = Vec::new();
    for desc in rec.field_list() {
        if matches!(desc.name, "VERS" | "LVIO" | "MRES") {
            continue;
        }
        let Some(got) = rec.get_field(desc.name).and_then(|v| v.to_f64()) else {
            continue;
        };
        let want = match (desc.initial, desc.menu) {
            (None, _) => 0.0,
            (Some(i), Some(menu)) if i.parse::<f64>().is_err() => {
                menu.iter().position(|c| *c == i).expect("menu initial") as f64
            }
            (Some(i), _) => i.parse().expect("numeric initial"),
        };
        if got != want {
            wrong.push((desc.name, got, want));
        }
    }
    assert!(wrong.is_empty(), "(field, default, dbd initial): {wrong:?}");
}

/// motorRecord.cc build_trans arguments at a negative MRES, as C
/// motorSim receives them: positions dial/MRES, rates EGU/|MRES|
/// (do_work 2267-2283), jog jvel*dir/MRES (2119), LOAD_POS dval/MRES
/// (3771-3817); the readback is steps*MRES (process_motor_info 3717).
#[test]
fn test_driver_sees_raw_steps_at_negative_mres() {
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.conv.mres = -0.01;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("ACCL", EpicsValue::Double(0.2)).unwrap();
    rec.put_field("JVEL", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("JAR", EpicsValue::Double(5.0)).unwrap();
    rec.stat.msta = MstaFlags::DONE;

    rec.put_field("VAL", EpicsValue::Double(1.5)).unwrap();
    let effects = rec.plan_motion(CommandSource::Val);
    assert_eq!(
        effects.commands,
        [
            MotorCommand::SetVelocity { velocity: 100.0 },
            MotorCommand::SetVelBase { velocity: 0.0 },
            MotorCommand::SetAccel {
                acceleration: 500.0
            },
            MotorCommand::MoveAbsolute {
                position: -150.0,
                min_velocity: 0.0,
                velocity: 100.0,
                acceleration: 500.0,
            }
        ]
    );

    rec.process_motor_info(&MotorStatus {
        done: true,
        ..MotorStatus::default()
            .with_position(-150.0)
            .with_encoder_position(-150.0)
            .with_velocity(-37.5)
    });
    let _ = rec.check_completion();
    assert_eq!(rec.pos.rmp, -150);
    assert_eq!(rec.pos.rep, -150);
    assert_eq!(rec.pos.drbv, 1.5);
    assert_eq!(rec.get_field("RVEL"), Some(EpicsValue::Long(-38)));
    assert!(rec.stat.dmov != 0);

    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let effects = rec.plan_motion(CommandSource::Jogf);
    assert_eq!(
        effects.commands,
        [
            MotorCommand::SetVelBase { velocity: 0.0 },
            MotorCommand::SetAccel {
                acceleration: 500.0
            },
            MotorCommand::MoveVelocity {
                min_velocity: 0.0,
                velocity: -100.0,
                acceleration: 500.0,
            }
        ],
        "forward jog at MRES<0 runs the raw axis negative"
    );
    assert!(
        rec.stat.cdir == 0,
        "C 2135-2136: CDIR flips with the MRES sign"
    );

    let mut rec = MotorRecord::new();
    rec.conv.mres = -0.01;
    rec.stat.msta = MstaFlags::DONE;
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(4.0)).unwrap();
    let effects = rec.plan_motion(CommandSource::Set);
    assert!(
        effects
            .commands
            .contains(&MotorCommand::SetPosition { position: -400.0 }),
        "{:?}",
        effects.commands
    );
}

#[test]
fn test_ls_bits_on_the_first_poll_off_the_limit_do_not_end_the_move() {
    // XPS END_OF_RUN sets both limit bits and the first poll after a move
    // off the limit can still carry them. C 1367-1380 takes that poll as
    // the LS-error update: DMOV stays FALSE unposted, GET_INFO, MIP_DONE.
    // The axis then moves on (movn) with DMOV FALSE, and only the stop
    // ends it — no DMOV=1 and no VAL sync mid-move.
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.limits.dhlm = 200.0;
    rec.limits.dllm = -200.0;
    let at = |position: f64, moving: bool, limits: bool| MotorStatus {
        done: !moving,
        moving,
        high_limit: limits,
        low_limit: limits,
        ..MotorStatus::default().with_position(position)
    };
    rec.set_event(MotorEvent::DeviceUpdate(at(50.0, false, false)));
    rec.do_process();
    rec.put_field("VAL", EpicsValue::Double(-10.0)).unwrap();
    rec.do_process();
    assert!(rec.stat.dmov == 0);

    rec.set_event(MotorEvent::DeviceUpdate(at(49.5, true, true)));
    let ls = rec.do_process();
    assert!(sends_get_info(&ls), "C 1374: GET_INFO");
    assert!(rec.stat.dmov == 0, "C 1371: DMOV stays FALSE");

    for position in [40.0, 20.0, -5.0] {
        rec.set_event(MotorEvent::DeviceUpdate(at(position, true, false)));
        rec.do_process();
        assert!(rec.stat.dmov == 0, "still moving at {position}");
        assert_eq!(rec.pos.val, -10.0, "no mid-move VAL sync at {position}");
    }

    rec.set_event(MotorEvent::DeviceUpdate(at(-10.0, false, false)));
    rec.do_process();
    assert!(rec.stat.dmov != 0, "the stop ends the move");
    assert_eq!(rec.pos.val, -10.0);
}

#[test]
fn test_val_put_during_external_motion_parks_until_done() {
    // A home cut short by a done status (link's ACR comm loss) leaves
    // the axis homing on its own: C marks MIP_EXTERNAL when MOVN returns
    // (motorRecord.cc:1316-1321), and do_work dispatches a move only at
    // `mip == MIP_DONE || mip == MIP_RETRY` (2455), so a VAL put sends
    // nothing. pp, armed with MIP_EXTERNAL, replays the parked VAL when
    // the axis stops (1382-1398).
    use crate::device_state::StampedStatus;
    use asyn_rs::interfaces::motor::MotorStatus;
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.001;
    rec.put_field("VELO", EpicsValue::Double(1.0)).unwrap();
    rec.put_field("HVEL", EpicsValue::Double(0.01)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    let state = crate::device_state::new_shared_state();
    rec.set_device_state(state.clone());
    anchor(&mut rec, &state);
    let status = |seq, moving: bool, position: f64| {
        state.lock().unwrap().latest_status = Some(StampedStatus {
            seq,
            status: MotorStatus {
                done: !moving,
                moving,
                ..MotorStatus::default().with_position(position)
            },
        });
    };
    let pass = |rec: &mut MotorRecord| -> Vec<MotorCommand> {
        rec.process().unwrap();
        let _ = rec.after_outputs();
        state
            .lock()
            .unwrap()
            .pending_actions
            .take()
            .map(|a| a.commands)
            .unwrap_or_default()
    };
    pass(&mut rec);

    rec.put_field("HOMR", EpicsValue::Short(1)).unwrap();
    pass(&mut rec);
    status(2, true, 0.95);
    pass(&mut rec);
    assert!(rec.stat.mip.contains(MipFlags::HOMR));
    status(3, false, 0.9);
    pass(&mut rec);
    assert!(rec.stat.dmov != 0, "the done status ends the home");
    assert!(rec.stat.mip.is_empty());

    status(4, true, 0.8);
    pass(&mut rec);
    assert_eq!(rec.stat.mip, MipFlags::EXTERNAL);
    assert!(rec.stat.dmov == 0);

    rec.put_field("VAL", EpicsValue::Double(0.5)).unwrap();
    assert_eq!(pass(&mut rec), [], "no move while the axis homes");
    assert_eq!(rec.pos.val, 0.5);

    status(5, false, 0.0);
    let commands = pass(&mut rec);
    assert!(
        commands.iter().any(
            |c| matches!(c, MotorCommand::MoveAbsolute { position, .. } if *position == 500.0)
        ),
        "the parked VAL dispatches when the axis stops: {commands:?}"
    );
}

/// A jogf released into its backlash, with BL2 in flight.
fn jog_backlash_bl2() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.retry.bdst = 2.0;
    rec.put_field("BACC", EpicsValue::Double(rec.vel().accl))
        .unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.ctrl.jogf = 0;
    rec.plan_motion(CommandSource::Jogf);
    complete_stop_at(&mut rec, 30.0);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    let e = complete_stop_at(&mut rec, 28.0);
    assert!(!e.commands.is_empty(), "BL2 dispatched");
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec
}

/// C 2160-2161: a put during jog backlash returns before the VAL
/// collection, so a VAL at the readback is still val != lval at BL2 done
/// and the replay (1384-1398) moves to it from where BL2 ended — a
/// negative move, so its first leg goes to bpos = dval - bdst = 26.
#[test]
fn test_jog_backlash_put_at_readback_replays_at_bl2_done() {
    let mut rec = jog_backlash_bl2();
    rec.put_field("VAL", EpicsValue::Double(28.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Val);
    assert_eq!(e.commands, [], "put during BL2");
    let e = complete_stop_at(&mut rec, 30.0);
    assert!(
        e.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 26.0).abs() < 1e-9
        )),
        "C replays toward 28 via bpos 26: {:?}",
        e.commands
    );
}

/// C 2148-2156: a put while jogging (mip = MIP_JOGF, JOG_REQ cleared at
/// 2106) takes the stop-jogging branch: STOP_AXIS, MIP_JOG_STOP, and no
/// VAL collection.
#[test]
fn test_put_during_jog_stops_the_jog() {
    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Val);
    assert_eq!(e.commands, [MotorCommand::stop_axis()]);
    assert!(
        rec.stat.mip.contains(MipFlags::JOG_STOP),
        "{:?}",
        rec.stat.mip
    );
    assert!(!rec.stat.mip.intersects(MipFlags::JOGF | MipFlags::JOGR));
}

/// C 2148-2156 on a jog queued behind a stop (mip = JOGF|STOP): a put
/// drops the queued jog and re-sends STOP_AXIS.
#[test]
fn test_put_during_queued_jog_cancels_it() {
    let mut rec = moving_to_50(0);
    rec.put_field("DHLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    queue_jog_behind_pause_stop(&mut rec);
    rec.pos.val = 20.0;
    rec.pos.dval = 20.0;
    let e = rec.plan_motion(CommandSource::Val);
    assert_eq!(e.commands, [MotorCommand::stop_axis()]);
    rec.process_motor_info(&status_at(2600.0, false));
    let e = rec.check_completion();
    assert!(
        !e.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveVelocity { .. } | MotorCommand::MoveAbsolute { .. }
        )),
        "{:?}",
        e.commands
    );
}

/// Decided: a user STOP is not overridden (C 1874-1888 defect). A home
/// queued behind a stop (mip = HOMF|STOP, pp TRUE, C 2023-2033) is the
/// same C branch, where postProcess (856-891) would start the home when
/// the axis stops.
#[test]
fn test_stop_during_queued_home_does_not_home() {
    let mut rec = moving_to_50(0);
    rec.ctrl.homf = 1;
    let _ = rec.plan_motion(CommandSource::Homf);
    assert!(rec.stat.mip.contains(MipFlags::HOMF | MipFlags::STOP));
    rec.ctrl.stop = 1;
    let e = rec.plan_motion(CommandSource::Stop);
    assert_eq!(e.commands, [MotorCommand::stop_axis()]);
    rec.process_motor_info(&status_at(2600.0, false));
    let e = rec.check_completion();
    assert!(
        !e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::Home { .. })),
        "{:?}",
        e.commands
    );
    assert!(rec.ctrl.homf == 0);
}

/// C 1874-1888 for a jog started while moving (mip = JOGF|STOP, pp
/// TRUE): STOP_AXIS only, the button stays latched and nothing jogs.
#[test]
fn test_stop_during_queued_jog_does_not_jog() {
    let mut rec = moving_to_50(0);
    rec.put_field("DHLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    queue_jog_behind_pause_stop(&mut rec);
    assert!(rec.stat.mip.contains(MipFlags::JOGF | MipFlags::STOP));
    rec.ctrl.stop = 1;
    let e = rec.plan_motion(CommandSource::Stop);
    assert_eq!(e.commands, [MotorCommand::stop_axis()]);
    rec.process_motor_info(&status_at(2600.0, false));
    let e = rec.check_completion();
    assert!(
        !e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.ctrl.jogf, 0);
    assert_eq!(rec.stat.mip, MipFlags::empty());
}

/// C 1475-1484: a rising soft-limit violation releases every motion
/// button, whatever the stop path then does with the axis.
#[test]
fn test_soft_limit_violation_on_queued_jog_releases_buttons() {
    let mut rec = moving_to_50(0);
    rec.put_field("DHLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    queue_jog_behind_pause_stop(&mut rec);
    rec.ctrl.homr = 1;

    rec.process_motor_info(&status_at(100_050.0, true));
    let e = rec.check_completion();
    assert_eq!(rec.get_field("LVIO"), Some(EpicsValue::Short(1)));
    assert_eq!(e.commands, [MotorCommand::stop_axis()]);
    assert_eq!(rec.get_field("JOGF"), Some(EpicsValue::Short(0)));
    assert_eq!(rec.get_field("HOMR"), Some(EpicsValue::Short(0)));
}

fn jogging() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    rec.init_record(1).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("LLM", EpicsValue::Double(-1000.0)).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    rec.stat.msta = MstaFlags::MOVING;
    rec.stat.movn = 1;
    assert!(rec.stat.mip.contains(MipFlags::JOGF));
    rec
}

fn stops(e: &ProcessEffects) -> bool {
    e.commands
        .iter()
        .any(|c| matches!(c, MotorCommand::Stop { .. }))
}

/// C 2148-2156 runs on every non-callback do_work pass, so a pp(TRUE)
/// put that is not a position (SYNC, CNEN, SET, a same-value SPMG)
/// also stops a jog.
#[test]
fn test_housekeeping_put_during_jog_stops_it() {
    for src in [
        CommandSource::Sync,
        CommandSource::Cnen,
        CommandSource::Spmg,
        CommandSource::Set,
    ] {
        let mut rec = jogging();
        let e = rec.plan_motion(src);
        assert!(stops(&e), "{src:?}: {:?}", e.commands);
        assert!(rec.stat.mip.contains(MipFlags::JOG_STOP), "{src:?}");
    }
}

/// The sourceless pass a pp(TRUE) HLM/OFF/DIR put or a PROC triggers.
#[test]
fn test_sourceless_put_pass_during_jog_stops_it() {
    let mut rec = jogging();
    let e = rec.do_process();
    assert!(stops(&e), "{:?}", e.commands);
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));
}

/// C special 3042-3046: a JOGF press arms MIP_JOG_REQ only when mip ==
/// MIP_DONE, so a press during a move is inert: the move completes and
/// no jog starts.
#[test]
fn test_jog_press_during_a_move_is_inert() {
    let mut rec = moving_to_50(0);
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let e = rec.plan_motion(CommandSource::Jogf);
    assert!(!stops(&e), "{:?}", e.commands);
    rec.process_motor_info(&status_at(5000.0, false));
    let e = rec.check_completion();
    assert!(
        !e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        e.commands
    );
}

/// C: a JOGR put during a JOGF jog arms nothing (special 3049-3054 needs
/// mip == MIP_DONE); do_work 2148 stops the jog as MIP_JOG_STOP and the
/// record goes idle. No reverse jog follows.
#[test]
fn test_opposite_press_during_jog_only_stops() {
    let mut rec = jogging();
    rec.put_field("JOGR", EpicsValue::Short(1)).unwrap();
    let e = rec.plan_motion(CommandSource::Jogr);
    assert!(stops(&e), "{:?}", e.commands);
    assert_eq!(rec.stat.mip, MipFlags::JOG_STOP);
    let e = complete_stop_at(&mut rec, 30.0);
    assert!(
        !e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveVelocity { .. })),
        "{:?}",
        e.commands
    );
}

/// A second JOGF=1 put while the jog runs: special arms nothing (mip !=
/// DONE) and do_work 2148 stops the jog.
#[test]
fn test_jog_re_press_during_jog_stops_it() {
    let mut rec = jogging();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    let e = rec.plan_motion(CommandSource::Jogf);
    assert!(stops(&e), "{:?}", e.commands);
    assert!(rec.stat.mip.contains(MipFlags::JOG_STOP));
}

/// A JOGF press during a move is inert (C special 3042-3046 arms
/// MIP_JOG_REQ only at MIP_DONE). The C route to a jog queued behind a
/// stop (2106-2111) is Pause, then Go while the axis still decelerates:
/// 1913-1918 re-arms the request from the held button.
fn queue_jog_behind_pause_stop(rec: &mut MotorRecord) -> ProcessEffects {
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.plan_motion(CommandSource::Jogf);
    rec.ctrl.spmg = SpmgMode::PAUSE;
    rec.plan_motion(CommandSource::Spmg);
    rec.ctrl.spmg = SpmgMode::GO;
    let effects = rec.plan_motion(CommandSource::Spmg);
    assert_eq!(rec.stat.mip, MipFlags::JOGF | MipFlags::STOP);
    effects
}

/// A released jog queued behind a stop leaves mip = STOP|JOG_STOP (C
/// 2153-2154); postProcess syncs and then takes the JOG_STOP branch
/// (909-979), which runs the jog backlash when |BDST| >= |MRES|. The
/// queue comes from Pause/Go (a press during the move arms nothing).
#[test]
fn test_released_queued_jog_still_corrects_backlash() {
    let mut rec = moving_to_50(0);
    rec.put_field("DHLM", EpicsValue::Double(1000.0)).unwrap();
    rec.put_field("HLM", EpicsValue::Double(1000.0)).unwrap();
    rec.retry.bdst = 2.0;
    queue_jog_behind_pause_stop(&mut rec);
    rec.put_field("JOGF", EpicsValue::Short(0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Jogf);
    assert_eq!(rec.stat.mip, MipFlags::STOP | MipFlags::JOG_STOP);
    rec.process_motor_info(&status_at(3000.0, false));
    let e = rec.check_completion();
    assert!(
        e.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 2800.0).abs() < 1e-9
        )),
        "{:?}",
        e.commands
    );
}

/// C returns at 2156 before the VAL->DVAL propagation (2200), and the
/// JOG_STOP postProcess syncs DVAL to DRBV (827-849) before computing
/// the jog backlash target from it (911-918): BL1 goes to drbv - bdst.
#[test]
fn test_val_put_during_jog_does_not_steer_the_jog_backlash() {
    let mut rec = jogging();
    rec.retry.bdst = 2.0;
    let (dval, rval) = (rec.pos.dval, rec.pos.rval);
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Val);
    assert!(stops(&e), "{:?}", e.commands);
    assert_eq!(
        (rec.pos.val, rec.pos.dval, rec.pos.rval),
        (80.0, dval, rval)
    );
    let e = complete_stop_at(&mut rec, 30.0);
    assert!(
        e.commands.iter().any(|c| matches!(
            c,
            MotorCommand::MoveAbsolute { position, .. } if (position - 28.0).abs() < 1e-9
        )),
        "{:?}",
        e.commands
    );
}

/// C 1427-1431: BL2 done leaves mip = MIP_JOG_BL2, so maybeRetry runs
/// against `dval - drbv` and a miss past RDBD retries.
#[test]
fn test_jog_backlash_bl2_miss_retries() {
    let mut rec = jog_backlash_bl2();
    rec.retry.rtry = 3;
    let e = complete_stop_at(&mut rec, 25.0);
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        e.commands
    );
    assert_eq!(rec.retry.rcnt, 1);
}

/// A DVAL put during the jog backlash stays raw (C 2161); at BL2 done
/// maybeRetry finds |dval - drbv| >= RDBD and retries toward it.
#[test]
fn test_dval_put_during_jog_backlash_rtry3_retries_to_it() {
    let mut rec = jog_backlash_bl2();
    rec.retry.rtry = 3;
    rec.put_field("DVAL", EpicsValue::Double(10.0)).unwrap();
    let _ = rec.plan_motion(CommandSource::Dval);
    let e = complete_stop_at(&mut rec, 30.0);
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        e.commands
    );
}

/// A SET-mode VAL put during a jog is consumed by C's jog-stop section
/// (2148-2156), which returns before the VAL collection (2204): DVAL
/// never follows it.
#[test]
fn test_set_mode_val_put_during_jog_keeps_dval() {
    let mut rec = jogging();
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    rec.put_field("FOFF", EpicsValue::Short(1)).unwrap();
    let dval = rec.pos.dval;
    rec.put_field("VAL", EpicsValue::Double(80.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Set);
    assert!(stops(&e), "{:?}", e.commands);
    assert_eq!(rec.pos.dval, dval);
}

/// A DVAL put during the jog backlash returns at 2161 with VAL untouched,
/// and C, which asks VAL alone at BL2 completion (1384), loses it.
#[test]
fn test_dval_put_during_jog_backlash_rtry0_moves_at_its_end() {
    let mut rec = jog_backlash_bl2();
    rec.retry.rtry = 0;
    rec.put_field("DVAL", EpicsValue::Double(10.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Dval);
    assert_eq!(e.commands, [], "put during BL2");
    let e = complete_stop_at(&mut rec, 30.0);
    assert!(
        e.commands
            .iter()
            .any(|c| matches!(c, MotorCommand::MoveAbsolute { .. })),
        "{:?}",
        e.commands
    );
}

/// Review: one C build_trans call decides deferral once (devEMC18011.cc:233).
/// A device that defers the call it is asked about must see one query per
/// limit command, so the limit still goes out as INFO only.
#[test]
fn review_deferred_limit_is_asked_once() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    struct DefersOnce(AtomicUsize);
    impl crate::device_support::BuildTrans for DefersOnce {
        fn limit(&self, _: bool, _: f64, _: f64) -> crate::device_support::LimitBuild {
            crate::device_support::LimitBuild::Refused(None)
        }
        fn defers(&self, _: &MotorCommand) -> bool {
            self.0.fetch_add(1, Ordering::Relaxed) == 0
        }
    }
    let (mut rec, _) = limit_device_record(None);
    let device = std::sync::Arc::new(DefersOnce(AtomicUsize::new(0)));
    let (port, mut rx) = crate::device_support::CommandPort::capture();
    rec.set_command_port(port.with_build_trans(device.clone()));
    rec.put_field("HLM", EpicsValue::Double(50.0)).unwrap();
    let asked = device.0.load(Ordering::Relaxed);
    assert_eq!((asked, sent(&mut rx)), (1, vec![MotorCommand::Poll]));
}

#[test]
fn test_retry_on_idle_record_clears_dmov_before_the_move_block() {
    // Closed-loop DOL skips the button collection (C 1994), so a JOGF
    // press parks MIP_JOG_REQ on the idle record and the next callback
    // runs maybeRetry (1431). Its DMOV clear (1077) lets too_small
    // (2334-2343) end the too-small retry as MIP_DONE.
    let mut rec = retried_under_rdbd_in_steps();
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.init_record(1).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4998.0, 16659.0, false,
    )));
    let e = rec.do_process();
    assert_eq!(rec.retry.rcnt, 2);
    assert!(e.commands.is_empty());
    assert!(rec.stat.mip.is_empty(), "mip {:?}", rec.stat.mip);
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn test_in_position_retry_on_idle_record_clears_dmov() {
    // The same retry under RMOD_I: maybeRetry clears DMOV (1077) before
    // postProcess re-arms the settle delay (1432-1438).
    let mut rec = retried_under_rdbd_in_steps();
    rec.retry.rmod = RetryMode::IN_POSITION;
    rec.links.omsl = 1;
    rec.links.dol = "setpoint_src.VAL".into();
    rec.set_link_type("DOL", LinkType::Db);
    rec.init_record(1).unwrap();
    rec.put_field("JOGF", EpicsValue::Short(1)).unwrap();
    rec.do_process();
    assert_eq!(rec.stat.mip, MipFlags::JOG_REQ);
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4998.0, 16659.0, false,
    )));
    let e = rec.do_process();
    assert!(e.commands.is_empty());
    assert!(e.schedule_delay.is_some());
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::DELAY_REQ);
    assert_eq!((rec.retry.rcnt, rec.stat.dmov), (2, 0));
}

/// A move to 50 that stops 0.2 short under RMOD_I with DLY 0: its done
/// callback's maybeRetry starts the in-position settle (C 1427-1438).
fn settling_in_position() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.conv.eres = 0.003;
    rec.conv.ueip = 1;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = 3;
    rec.retry.rdbd = 0.025;
    rec.retry.rmod = RetryMode::IN_POSITION;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        2500.0, 8333.0, true,
    )));
    rec.do_process();
    rec.set_event(MotorEvent::DeviceUpdate(encoder_status(
        4980.0, 16600.0, false,
    )));
    let e = rec.do_process();
    assert!(e.schedule_delay.is_some());
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::DELAY_REQ);
    rec
}

#[test]
fn test_in_position_settle_parks_a_put_past_the_limit() {
    // C 2384: under RMOD_I the move block returns while MIP_RETRY is up,
    // ahead of LVIO (2397-2415), so a target put during the settle stays
    // parked and the watchdog loop goes on.
    let mut rec = settling_in_position();
    rec.put_field("VAL", EpicsValue::Double(150.0)).unwrap();
    let e = rec.plan_motion(CommandSource::Val);
    assert!(e.commands.is_empty());
    assert_eq!(
        (rec.limits.lvio, rec.pos.dval, rec.stat.dmov),
        (0, 150.0, 0)
    );
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::DELAY_REQ);
}

#[test]
fn test_put_past_the_limit_riding_an_in_position_settle_pass_is_refused() {
    // C settles on, drops the target at 2384 ahead of LVIO, and copies it
    // into the lasts at the give-up (1059-1073), unchecked. Here the axis
    // settles on at the target it has.
    let mut rec = settling_in_position();
    let stopped = || MotorEvent::DeviceUpdate(encoder_status(4980.0, 16600.0, false));
    rec.set_event(MotorEvent::DelayExpired);
    rec.do_process();
    rec.put_field("VAL", EpicsValue::Double(150.0)).unwrap();
    rec.set_event(stopped());
    let e = rec.do_process();
    assert!(e.commands.is_empty(), "{:?}", e.commands);
    assert!(e.schedule_delay.is_some());
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::DELAY_REQ);
    assert_eq!(
        (
            rec.limits.lvio,
            rec.stat.dmov,
            rec.pos.dval,
            rec.internal.ldvl
        ),
        (1, 0, 50.0, 50.0)
    );
}

fn review_probe_status(
    motor: f64,
    encoder: f64,
    moving: bool,
) -> asyn_rs::interfaces::motor::MotorStatus {
    asyn_rs::interfaces::motor::MotorStatus {
        done: !moving,
        moving,
        has_encoder: true,
        ..asyn_rs::interfaces::motor::MotorStatus::default()
            .with_position(motor)
            .with_encoder_position(encoder)
    }
}

/// A move to 50 that stops 0.2 short under RMOD_I with DLY 0.
fn review_probe_settling() -> MotorRecord {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 0.01;
    rec.conv.eres = 0.003;
    rec.conv.ueip = 1;
    rec.limits.dhlm = 100.0;
    rec.limits.dllm = -100.0;
    rec.retry.rtry = 3;
    rec.retry.rdbd = 0.025;
    rec.retry.rmod = RetryMode::IN_POSITION;
    rec.stat.msta = MstaFlags::DONE;
    rec.pos.dval = 50.0;
    rec.pos.val = 50.0;
    rec.plan_motion(CommandSource::Val);
    rec.set_event(MotorEvent::DeviceUpdate(review_probe_status(
        2500.0, 8333.0, true,
    )));
    rec.do_process();
    rec.set_event(MotorEvent::DeviceUpdate(review_probe_status(
        4980.0, 16600.0, false,
    )));
    let e = rec.do_process();
    assert!(e.schedule_delay.is_some());
    assert_eq!(rec.stat.mip, MipFlags::RETRY | MipFlags::DELAY_REQ);
    rec
}

/// C's next settle pass loads the target the axis stands short of as its
/// position (2241, 2257-2262).
#[test]
fn an_in_position_settle_in_set_mode_ends_with_nothing_loaded() {
    let mut rec = review_probe_settling();
    rec.put_field("SET", EpicsValue::Short(1)).unwrap();
    let mut passes = 0;
    while rec.stat.dmov == 0 {
        passes += 1;
        assert!(passes < 10, "{:?}", rec.stat.mip);
        rec.set_event(MotorEvent::DelayExpired);
        let e = rec.do_process();
        assert_eq!(e.commands, [MotorCommand::Poll]);
        rec.set_event(MotorEvent::DeviceUpdate(review_probe_status(
            4980.0, 16600.0, false,
        )));
        let e = rec.do_process();
        assert!(e.commands.is_empty(), "{:?}", e.commands);
    }
    assert_eq!((rec.stat.mip, rec.retry.miss), (MipFlags::empty(), 1));
}

/// A menu put keeps the raw index, as dbConvert.c putDoubleEnum stores it,
/// and each reader applies its motorRecord.cc test to that index: DIR
/// `== Pos` and FOFF truth (special DIR 2769-2783), OMSL `== closed_loop`
/// (1994), UEIP truth in use_rel (2289).
#[test]
fn an_out_of_range_menu_put_is_stored_raw_and_read_as_c_reads_it() {
    for field in [
        "DIR", "FOFF", "SET", "OMSL", "URIP", "CNEN", "NTM", "ACCU", "UEIP", "RMOD", "RSTM",
        "SPMG", "HHSV", "LLSV", "LOCK",
    ] {
        let mut rec = MotorRecord::new();
        rec.init_record(1).unwrap();
        rec.put_field(field, EpicsValue::Short(7)).unwrap();
        assert_eq!(rec.get_field(field), Some(EpicsValue::Short(7)), "{field}");
    }

    let mut rec = MotorRecord::new();
    rec.init_record(1).unwrap();
    (rec.pos.val, rec.pos.dval, rec.pos.drbv, rec.pos.off) = (2.0, 2.0, 2.0, 0.0);
    rec.put_field("FOFF", EpicsValue::Short(7)).unwrap();
    rec.put_field("DIR", EpicsValue::Short(7)).unwrap();
    assert_eq!(
        (rec.pos.val, rec.pos.off, rec.pos.rbv),
        (-2.0, 0.0, -2.0),
        "FOFF 7 acts Frozen and DIR 7 acts Neg"
    );

    rec.set_link_type("DOL", LinkType::Db);
    rec.put_field("OMSL", EpicsValue::Short(7)).unwrap();
    assert!(!rec.closed_loop_dol_collection(), "OMSL 7 acts supervisory");

    rec.retry.rtry = 3;
    rec.put_field("UEIP", EpicsValue::Short(7)).unwrap();
    assert!(rec.use_relative_moves(), "UEIP 7 is true in use_rel");
}

#[test]
fn a_restore_after_init_stores_and_sends_nothing() {
    let mut rec = MotorRecord::new();
    rec.conv.mres = 1.0;
    let state = live_axis(&mut rec);
    live_pass(&mut rec, &state, Some(status_at(3.0, false)));
    let position = (rec.pos.val, rec.pos.dval, rec.pos.rbv);
    let _ = rec.take_cycle_posted_fields();

    for (field, value) in [
        ("DHLM", EpicsValue::Double(50.0)),
        ("DLLM", EpicsValue::Double(-50.0)),
        ("MRES", EpicsValue::Double(2.0)),
        ("ERES", EpicsValue::Double(2.0)),
        ("UEIP", EpicsValue::Short(1)),
        ("OFF", EpicsValue::Double(4.0)),
        ("RSTM", EpicsValue::Short(RestoreMode::ALWAYS.0)),
    ] {
        rec.load_field(field, value.clone()).unwrap();
        assert_eq!(rec.get_field(field), Some(value), "{field}");
    }
    assert_eq!(
        (rec.limits.dhlm, rec.limits.dllm),
        (50.0, -50.0),
        "no rescale by a later MRES"
    );
    assert_eq!((rec.pos.val, rec.pos.dval, rec.pos.rbv), position);
    assert!(rec.take_cycle_posted_fields().is_empty());

    let sent = live_pass(&mut rec, &state, None).commands;
    let moves_or_loads = sent.iter().any(|c| {
        matches!(
            c,
            MotorCommand::SetPosition { .. }
                | MotorCommand::MoveAbsolute { .. }
                | MotorCommand::MoveRelative { .. }
        )
    });
    assert!(!moves_or_loads, "{sent:?}");
    assert_eq!(rec.stat.dmov, 1);
}

#[test]
fn a_drive_put_to_a_disabled_record_keeps_dmov() {
    let enabled = epics_base_rs::server::record::CommonFields::default();
    let common = |disa, disv, disp| {
        let mut common = enabled.clone();
        (common.disa, common.disv, common.disp) = (disa, disv, disp);
        common
    };
    for field in ["VAL", "DVAL", "RVAL", "RLV", "TWF", "TWR"] {
        for (common, blinks) in [
            (common(0, 1, 0), true),
            (common(1, 0, 0), true),
            (common(1, 1, 0), false),
            (common(0, 0, 0), false),
            (common(0, 1, 1), false),
        ] {
            let mut rec = MotorRecord::new();
            rec.init_record(1).unwrap();
            assert_eq!(rec.stat.dmov, 1);
            let _ = rec.take_cycle_posted_fields();
            rec.special(field, false, &common).unwrap();
            assert_eq!(rec.stat.dmov == 0, blinks, "{field} {common:?}");
            assert_eq!(!rec.take_cycle_posted_fields().is_empty(), blinks);
        }
    }
}

/// The position init loads is on its way when the resolution changes, and the
/// status it read says 0.
#[test]
fn a_new_resolution_waits_for_the_position_init_loads() {
    let mut rec = MotorRecord::new();
    rec.put_field("MRES", EpicsValue::Double(0.01)).unwrap();
    rec.put_field("DVAL", EpicsValue::Double(5.0)).unwrap();
    let loads = |effects: &ProcessEffects| -> Vec<f64> {
        let load = |c: &MotorCommand| match c {
            MotorCommand::SetPosition { position } | MotorCommand::InitPosition { position } => {
                Some(*position)
            }
            _ => None,
        };
        effects.commands.iter().filter_map(load).collect()
    };
    rec.init_record(1).unwrap();
    let init = rec.initial_readback(&status_at(0.0, false));
    assert_eq!(loads(&init), [500.0]);
    rec.put_field("MRES", EpicsValue::Double(0.02)).unwrap();
    let effects = rec.do_process();
    assert_eq!(loads(&effects), [0.0; 0]);
    assert!(effects.commands.contains(&MotorCommand::Poll));
    rec.set_event(MotorEvent::DeviceUpdate(status_at(500.0, false)));
    assert_eq!(loads(&rec.do_process()), [250.0]);
}
