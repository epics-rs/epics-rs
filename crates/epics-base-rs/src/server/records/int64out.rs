use crate::error::CaResult;
use crate::server::record::{CycleCell, CycleValue};
use crate::server::record::{MENU_YES_NO, ProcessOutcome, Record};
use crate::server::record::{RecordFields, record_impl};
use crate::types::PvString;

// int64out: 64-bit integer output.
// CA limitation: served as DBR_DOUBLE over Channel Access (precision loss for |val|>2^53).
// Native i64 storage is lossless; precision is only lost at the CA wire boundary.
//
// Alarm threshold fields (HIHI/HIGH/LOW/LOLO/HHSV/HSV/LSV/LLSV) are intentionally absent
// from the field list so they route to RecordInstance::common.analog_alarm via
// put_common_field, matching the path used by longout/ao.
//
// Manually implements [`Record`] (rather than `#[derive(EpicsRecord)]`) so the
// `process()` hook can clamp VAL to the DRVH/DRVL drive-limit window — C parity
// with `int64outRecord.c::convert` (see [`Record::process`] below).
#[derive(RecordFields)]
#[record(type = "int64out")]
pub struct Int64outRecord {
    pub val: i64,
    pub egu: PvString,
    // HOPR/LOPR/DRVH/DRVL/HYST/IVOV/ADEL/MDEL are DBF_INT64
    // (int64outRecord.dbd.pod:176-386), not DBF_DOUBLE. Stored as i64 so the
    // string→native put parse keys on `epicsParseInt64` and REFUSES a fractional
    // or out-of-i64-range caput, matching C; served over CA as DBR_DOUBLE via
    // `EpicsValue::Int64`'s wire mapping, the same as VAL.
    pub hopr: i64,
    pub lopr: i64,
    pub drvh: i64,
    pub drvl: i64,
    pub hyst: i64,
    // LALM/ALST/MLST are DBF_INT64 too, but `special(SPC_NOMOD)`: read-only, so
    // no client put reaches the parse. LALM is the alarm ladder's own
    // `epicsInt64 lalm` (`int64outRecord.c:294`) — the threshold its hysteresis
    // arm compares against — so it holds that exactly, as ALST/MLST hold the
    // values `DELTA` compares (`int64outRecord.c:350`).
    pub lalm: i64,
    pub ivoa: i16,
    pub ivov: i64,
    pub adel: i64,
    pub mdel: i64,
    pub alst: i64,
    pub mlst: i64,
    pub omsl: i16,
    pub dol: PvString,
    pub simm: i16,
    pub siml: PvString,
    pub siol: PvString,
    pub sims: i16,
    pub sdly: f64,
    /// Suppresses THIS cycle's `convert()` — C `int64outRecord.c:146` /
    /// `longoutRecord.c:155` `if (!status) convert(prec, value)`, whose convert
    /// is the DRVH/DRVL clamp. Set by
    /// [`Record::closed_loop_dol_read_failed`] and cleared by `process()`, so a
    /// dead closed-loop DOL leaves VAL exactly as the last successful cycle (or
    /// a client put) left it instead of re-clamping it into the drive window.
    #[state]
    pub skip_convert: bool,
}

impl Default for Int64outRecord {
    fn default() -> Self {
        Self {
            val: 0,
            egu: PvString::new(),
            hopr: 0,
            lopr: 0,
            drvh: 0,
            drvl: 0,
            hyst: 0,
            lalm: 0,
            ivoa: 0,
            ivov: 0,
            adel: 0,
            mdel: 0,
            alst: 0,
            mlst: 0,
            omsl: 0,
            dol: PvString::new(),
            simm: 0,
            siml: PvString::new(),
            siol: PvString::new(),
            sims: 0,
            sdly: -1.0,
            skip_convert: false,
        }
    }
}

impl Int64outRecord {
    pub fn new(val: i64) -> Self {
        Self {
            val,
            ..Default::default()
        }
    }
}

#[record_impl]
impl Record for Int64outRecord {
    crate::slot_map!(crate::server::record::dbd_generated::slots::int64out;
        fields:
        VAL => val,
        EGU => egu,
        DRVH => drvh,
        DRVL => drvl,
        HOPR => hopr,
        LOPR => lopr,
        HYST => hyst,
        ADEL => adel,
        MDEL => mdel,
        SDLY => sdly,
        IVOV => ivov,
        LALM => lalm,
        ALST => alst,
        MLST => mlst;
        custom: DOL, OMSL, SIOL, SIML, SIMM, SIMS, IVOA;
        spill: OUT, HIHI, LOLO, HIGH, LOW, HHSV, LLSV, HSV, LSV, OLDSIMM, SSCN, SIMPVT);

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::NONE
    }

    /// C `int64outRecord.c:353-376`.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::{EventMask, check_delta};
        let mut mask = m.alarm_mask();
        check_delta(
            &mut self.mlst,
            self.val,
            self.mdel,
            &mut mask,
            EventMask::VALUE,
        );
        check_delta(
            &mut self.alst,
            self.val,
            self.adel,
            &mut mask,
            EventMask::LOG,
        );
        m.post(
            crate::server::record::dbd_generated::slots::int64out::VAL,
            mask,
        );
    }

    fn record_type(&self) -> &'static str {
        "int64out"
    }

    // int64outRecord.c:113-118: a failed dset init returns before the seed.
    fn seed_deadband_tracking(&mut self, dset_init: crate::server::device_support::DsetInit) {
        if dset_init != crate::server::device_support::DsetInit::Failed {
            crate::server::record::seed_trackers_from_val(self);
        }
    }

    /// devI64outSoft.c drops `dbPutLink`'s status; devI64outSoftCallback.c returns it.
    fn process_status_rule(&self) -> crate::server::record::ProcessStatusRule {
        crate::server::record::ProcessStatusRule::io(crate::server::record::SoftStatus {
            plain: false,
            raw: false,
            async_: true,
        })
        .with_dol(crate::server::record::DolStatus::UntilWrite)
    }

    /// C `int64outRecord.c:139-150`: the scalar `dbGetLink(&prec->dol, ..., &prec->val, 0, 0)`
    /// under `dol.type != CONSTANT && omsl == menuOmslclosed_loop`.
    fn fetches_dol_closed_loop(&self) -> bool {
        true
    }

    /// The closed-loop DOL is read at `DBR_INT64` (`int64outRecord.c:138`), so a source
    /// that request cannot convert is a failed read.
    fn input_link_request(&self, link_field: &str) -> crate::server::record::InputLinkRequest {
        crate::server::record::InputLinkRequest::As(match link_field {
            "DOL" => crate::server::record::LinkReadAs::Int64,
            _ => crate::server::record::LinkReadAs::Native,
        })
    }

    /// C `int64outRecord.c:135-143`: `process()` clears `udf` to FALSE only on a
    /// successful closed-loop DOL fetch (`if (prec->dol.type!=CONSTANT &&
    /// RTN_SUCCESS(status)) prec->udf=FALSE;`); the no-DOL arm reads the current
    /// VAL and leaves `udf` alone, so `checkAlarms` (`:298-299`) raises UDF_ALARM
    /// every cycle for a bare record. `udf` is never re-derived from the stored
    /// VAL, so int64out opts out of the framework's blanket per-cycle clear. The
    /// definers are a direct VAL put (`dbPut`, `field_io.rs`) and the DOL-apply
    /// site (`processing.rs`).
    fn clears_udf(&self) -> bool {
        false
    }

    /// C `int64outRecord.c:109-111`:
    /// `if (prec->dol.type == CONSTANT) {
    ///      if (recGblInitConstantLink(&prec->dol, DBF_INT64, &prec->val))
    ///          prec->udf = FALSE; }`
    /// The framework gate (`processing.rs`) excludes a constant DOL from the
    /// per-cycle closed-loop fetch (C `!dbLinkIsConstant`), so the init-seed
    /// owner is the only place the constant can reach VAL — and a record whose
    /// VAL came from it is DEFINED.
    fn constant_init_links(&self) -> Vec<crate::server::record::ConstantInitLink> {
        vec![crate::server::record::ConstantInitLink::dol_to_val("DOL", "VAL").type_constant()]
    }

    /// C `int64outRecord.c::convert` (lines 418-423): clamp VAL into the
    /// drive-limit window `[DRVL, DRVH]` every process cycle, but only
    /// when `DRVH > DRVL` (equal limits = no clamping). DRVH/DRVL are
    /// DBF_INT64 in int64out's .dbd and are stored as i64 here, so the
    /// comparison and clamp are the direct integer clamp C's `convert`
    /// performs against the `epicsInt64 value`.
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if !self.skip_convert && self.drvh > self.drvl {
            if self.val > self.drvh {
                self.val = self.drvh;
            } else if self.val < self.drvl {
                self.val = self.drvl;
            }
        }
        self.skip_convert = false;
        Ok(ProcessOutcome::complete())
    }

    /// C `int64outRecord.c:146` — `if (!status) convert(prec, value)`: a failed
    /// closed-loop DOL read skips the convert, so the DRVH/DRVL clamp does not
    /// run and VAL keeps whatever it held.
    fn closed_loop_dol_read_failed(&mut self) {
        self.skip_convert = true;
    }

    /// `SIMM` is `DBF_MENU menu(menuYesNo)` (`int64outRecord.dbd.pod`): the
    /// integer records carry the two-choice NO/YES simulation menu, not the
    /// three-choice `menuSimm` used by the analog/binary/multibit records.
    /// Served as `DBR_ENUM` with these labels. `SIMS`/`OLDSIMM`/`OMSL`/
    /// `IVOA` are shared menus resolved centrally.
    fn menu_field_choices(&self, field: &str) -> Option<&'static [&'static str]> {
        match field {
            "SIMM" => Some(MENU_YES_NO),
            _ => None,
        }
    }

    fn put_cycle_cell(&mut self, cell: CycleCell, value: CycleValue) -> CaResult<()> {
        match (cell, value) {
            (CycleCell::Lalm, CycleValue::Int64(v)) => {
                self.validate_put("LALM", &CycleValue::Int64(v).lend())?;
                self.lalm = v;
                self.on_put("LALM");
            }
            (cell, value) => return self.put_field(cell.name(), value.into()),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::EpicsValue;

    #[test]
    fn clamps_val_into_drive_window() {
        let mut r = Int64outRecord::new(0);
        r.drvl = -10;
        r.drvh = 10;
        r.val = 50;
        r.process().unwrap();
        assert_eq!(r.val, 10, "above DRVH clamps down to DRVH");
        r.val = -50;
        r.process().unwrap();
        assert_eq!(r.val, -10, "below DRVL clamps up to DRVL");
        r.val = 3;
        r.process().unwrap();
        assert_eq!(r.val, 3, "in-window value untouched");
    }

    #[test]
    fn equal_drive_limits_disable_clamp() {
        let mut r = Int64outRecord::new(0);
        r.drvl = 0;
        r.drvh = 0; // DRVH not > DRVL
        r.val = 99999;
        r.process().unwrap();
        assert_eq!(r.val, 99999, "DRVH == DRVL: no clamping (C parity)");
    }

    #[test]
    fn put_get_val_roundtrip() {
        let mut r = Int64outRecord::new(0);
        r.put_field("VAL", EpicsValue::Int64(1234567890123))
            .unwrap();
        assert_eq!(r.get_field("VAL"), Some(EpicsValue::Int64(1234567890123)));
    }
}
