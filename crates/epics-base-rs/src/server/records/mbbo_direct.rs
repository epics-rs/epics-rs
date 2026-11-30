use crate::error::{CaError, CaResult};
use crate::server::record::{CycleCell, CycleRead, CycleValue, OutView};
use crate::server::record::{CycleHooks, MENU_SIMM, ProcessOutcome, Record};
use crate::server::record::{RecordFields, record_impl};
use crate::types::EpicsValue;
use crate::types::PvString;

use super::mbbi_direct::BIT_NAMES;

// Multi-bit binary output direct record.
// VAL holds the full unsigned 32-bit value; B0-B1F expose individual bits
// as Char (0/1). C `mbboDirectRecord.c` defines `NUM_BITS 32`.
// On process: VAL is shifted left by SHFT and written as RVAL.
// Writing to any BX field recomputes VAL from individual bits before the
// next process.
#[derive(RecordFields)]
#[record(type = "mbboDirect", get_else = Self::get_other_field, put_else = Self::put_other_field)]
pub struct MbboDirectRecord {
    #[field(hand, get = Self::get_val, put = Self::put_val)]
    pub val: u32,
    // RVAL/ORAW/RBV/ORBV/MASK are DBF_ULONG (mbboDirectRecord.dbd.pod:
    // 167,172,177,181,186) — u32 so high-bit raw/mask values round-trip.
    #[field(put = Self::put_rval)]
    pub rval: u32,
    pub oraw: u32,
    #[field(put = Self::put_rbv)]
    pub rbv: u32,
    pub orbv: u32,
    #[field(put = Self::put_mask)]
    pub mask: u32,
    // SHFT is DBF_USHORT (mbboDirectRecord.dbd.pod:201). VAL/NOBT/MLST/IVOV
    // are DBF_LONG/DBF_SHORT (signed) on the Direct variant, unlike mbbo.
    #[field(put = Self::put_shft)]
    pub shft: u16,
    #[field(put = Self::put_nobt)]
    pub nobt: i16,
    #[field(hand, get = Self::get_mlst, put = Self::put_mlst)]
    pub mlst: u32,
    /// OBIT: the bits `monitor()` last posted, moved with VAL by a bit put's
    /// `special` because `dbPut` posts that bit itself.
    #[field(hand, get = Self::get_obit, put = Self::put_obit)]
    pub obit: u32,
    #[field(put = Self::put_ivoa)]
    pub ivoa: i16,
    #[field(hand, get = Self::get_ivov, put = Self::put_ivov)]
    pub ivov: u32,
    #[field(put = Self::put_omsl)]
    pub omsl: i16,
    #[field(put = Self::put_dol)]
    pub dol: PvString,
    #[state]
    pub bits: [u8; 32], // B0-B1F
    #[field(put = Self::put_simm)]
    pub simm: i16,
    #[field(put = Self::put_siml)]
    pub siml: PvString,
    #[field(put = Self::put_siol)]
    pub siol: PvString,
    #[field(put = Self::put_sims)]
    pub sims: i16,
    #[field(put = Self::put_sdly)]
    pub sdly: f64,
    /// Set by `set_device_did_compute(true)` when a device without the
    /// callback-readback contract read RVAL/VAL ahead of `process()` on a
    /// driver callback, and by [`Record::closed_loop_dol_read_failed`];
    /// `process()` then skips its forward convert. One-shot. An
    /// `asyn:READBACK` cycle does not set it: the convert runs and the
    /// readback overwrites RVAL/VAL after it, in the OUT stage, as C's
    /// `processMbboDirect` branch (devAsynUInt32Digital.c:1084-1090) runs in
    /// `writeValue` after mbboDirectRecord.c:198's convert.
    #[state]
    skip_convert: bool,
}

impl Default for MbboDirectRecord {
    fn default() -> Self {
        Self {
            val: 0,
            rval: 0,
            oraw: 0,
            rbv: 0,
            orbv: 0,
            mask: 0,
            shft: 0,
            nobt: 0,
            mlst: 0,
            obit: 0,
            ivoa: 0,
            ivov: 0,
            omsl: 0,
            dol: PvString::new(),
            bits: [0; 32],
            simm: 0,
            siml: PvString::new(),
            siol: PvString::new(),
            sims: 0,
            sdly: -1.0,
            skip_convert: false,
        }
    }
}

impl MbboDirectRecord {
    fn val_to_bits(&mut self) {
        for i in 0..32 {
            self.bits[i] = ((self.val >> i) & 1) as u8;
        }
    }

    fn bits_to_val(&mut self) {
        self.val = 0;
        for i in 0..32 {
            self.val |= u32::from(self.bits[i] != 0) << i;
        }
    }

    /// C `mbboDirectRecord.c:342-349` `convert()` — the whole VAL->RVAL
    /// translation:
    ///
    /// ```c
    ///     prec->rval = prec->val;
    ///     if (prec->shft > 0) prec->rval <<= prec->shft;
    /// ```
    ///
    /// MASK is not read. It belongs to device support, which positions it
    /// (`prec->mask <<= prec->shft`, devMbboDirectSoftRaw.c:31) and applies it
    /// on the way OUT (`data = prec->rval & prec->mask`, `:40`) — so the
    /// record's RVAL stays the full shifted value and only the wire word is
    /// trimmed. Masking here with the record's own UNSHIFTED NOBT mask cleared
    /// exactly the bits the shift had just placed.
    ///
    /// C reaches this from two places — the ordinary `process()` path and the
    /// `IVOA = Set_output_to_IVOV` arm at `mbboDirectRecord.c:210-214` — so it
    /// lives here rather than inline in [`Record::process`], where the arm
    /// could not call it.
    fn convert(&mut self) {
        let mut raw = self.val;
        if self.shft > 0 {
            // Saturating, like every other SHFT site in this module --
            // see `mbbi_direct::convert` for why C has no answer here.
            raw = raw.checked_shl(self.shft as u32).unwrap_or(0);
        }
        self.rval = raw;
    }
}

impl MbboDirectRecord {
    // RVAL/RBV/MASK are DBF_ULONG: accept the native ULong and
    // tolerate the legacy signed Long (device support / autosave).
    #[inline(always)]
    fn put_rval(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.rval = match value {
            EpicsValue::ULong(v) => v,
            EpicsValue::Long(v) => v as u32,
            _ => return Err(CaError::TypeMismatch("RVAL".into())),
        };
        Ok(())
    }

    #[inline(always)]
    fn put_rbv(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.rbv = match value {
            EpicsValue::ULong(v) => v,
            EpicsValue::Long(v) => v as u32,
            _ => return Err(CaError::TypeMismatch("RBV".into())),
        };
        Ok(())
    }

    #[inline(always)]
    fn put_mask(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.mask = match value {
            EpicsValue::ULong(v) => v,
            EpicsValue::Long(v) => v as u32,
            _ => return Err(CaError::TypeMismatch("MASK".into())),
        };
        Ok(())
    }

    // SHFT is DBF_USHORT: accept UShort, tolerate Enum/Short.
    #[inline(always)]
    fn put_shft(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.shft = match value {
            EpicsValue::UShort(v) => v,
            EpicsValue::Enum(v) => v,
            EpicsValue::Short(v) => v as u16,
            _ => return Err(CaError::TypeMismatch("SHFT".into())),
        };
        Ok(())
    }

    #[inline(always)]
    fn put_nobt(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.nobt = v;
        } else {
            return Err(CaError::TypeMismatch("NOBT".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_ivoa(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.ivoa = v;
        } else {
            return Err(CaError::TypeMismatch("IVOA".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_omsl(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.omsl = v;
        } else {
            return Err(CaError::TypeMismatch("OMSL".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_dol(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(v) = value {
            self.dol = v;
        } else {
            return Err(CaError::TypeMismatch("DOL".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_simm(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.simm = v;
        } else {
            return Err(CaError::TypeMismatch("SIMM".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_siml(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(v) = value {
            self.siml = v;
        } else {
            return Err(CaError::TypeMismatch("SIML".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_siol(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(v) = value {
            self.siol = v;
        } else {
            return Err(CaError::TypeMismatch("SIOL".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_sims(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.sims = v;
        } else {
            return Err(CaError::TypeMismatch("SIMS".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_sdly(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Double(v) = value {
            self.sdly = v;
        } else {
            return Err(CaError::TypeMismatch("SDLY".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn get_val(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Long(self.val as i32))
    }

    #[inline(always)]
    fn get_mlst(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Long(self.mlst as i32))
    }

    #[inline(always)]
    fn get_obit(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Long(self.obit as i32))
    }

    #[inline(always)]
    fn get_ivov(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Long(self.ivov as i32))
    }

    #[inline(always)]
    fn put_val(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        match value {
            EpicsValue::Long(v) => self.val = v as u32,
            EpicsValue::Short(v) => self.val = v as u32,
            EpicsValue::Char(v) => self.val = v as u32,
            _ => return Err(CaError::TypeMismatch("VAL".into())),
        }
        Ok(())
    }

    #[inline(always)]
    fn put_mlst(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        let EpicsValue::Long(v) = value else {
            return Err(CaError::TypeMismatch(name.into()));
        };
        self.mlst = v as u32;
        Ok(())
    }

    #[inline(always)]
    fn put_obit(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        let EpicsValue::Long(v) = value else {
            return Err(CaError::TypeMismatch(name.into()));
        };
        self.obit = v as u32;
        Ok(())
    }

    #[inline(always)]
    fn put_ivov(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        let EpicsValue::Long(v) = value else {
            return Err(CaError::TypeMismatch(name.into()));
        };
        self.ivov = v as u32;
        Ok(())
    }

    /// The fields no member stores.
    #[inline(always)]
    fn get_other_field(&self, name: &str) -> Option<EpicsValue> {
        // B0..B1F are DBF_UCHAR (mbboDirectRecord.dbd.pod). Serve the bit as
        // the native `UChar` (unsigned) — it still projects to `DBR_CHAR` on
        // the wire (`dbr.rs`: `UChar -> Char`), so a client's `caget` reports
        // DBF_CHAR exactly as C does, but the put-coercion target derived from
        // this value (`dbput_request`) is now the unsigned 0..=255 range
        // instead of signed i8. C `dbFastPutConvert[DBR_STRING][DBF_UCHAR]`
        // accepts `caput .Bn 255`; the prior `Char` representation made the
        // port refuse everything above i8-max (128..=255).
        BIT_NAMES
            .iter()
            .position(|&n| n == name)
            .map(|idx| EpicsValue::UChar(self.bits[idx]))
    }

    /// The fields no member stores.
    #[inline(always)]
    fn put_other_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        let Some(idx) = BIT_NAMES.iter().position(|&n| n == name) else {
            return Err(CaError::FieldNotFound(name.to_string()));
        };
        // B0..B1F are DBF_UCHAR: C stores the cast byte, which `special()`
        // (`mbboDirectRecord.c:281-287`) and the init fold (`:150-152`) test
        // only for nonzero; `bitsFromVAL` normalises it on the next cycle.
        let bit = match value {
            EpicsValue::UChar(v) => v,
            EpicsValue::Char(v) => v as u8,
            EpicsValue::Short(v) => v as u8,
            EpicsValue::Long(v) => v as u8,
            _ => return Err(CaError::TypeMismatch(name.into())),
        };
        self.bits[idx] = bit;
        Ok(())
    }
}

#[record_impl]
impl Record for MbboDirectRecord {
    // VAL is a `u32` member the `DBF_LONG` class does not hold.
    fn cycle_cell(&self, cell: CycleCell) -> CycleRead {
        match cell {
            CycleCell::Val => CycleRead::Value(CycleValue::Long(self.val as i32)),
            _ => CycleRead::Absent,
        }
    }

    // VAL/IVOV/MLST/OBIT are DBF_LONG held as `u32`, B0..B1F rewrite VAL,
    // and the menus are `i16` served as ENUM: none of them maps.
    crate::slot_map!(crate::server::record::dbd_generated::slots::mbboDirect;
        fields:
        SHFT => shft,
        SDLY => sdly,
        NOBT => nobt,
        RVAL => rval,
        ORAW => oraw,
        RBV => rbv,
        ORBV => orbv,
        MASK => mask;
        custom: VAL, OMSL, DOL, MLST, OBIT, SIOL, SIML, SIMM, SIMS, IVOA, IVOV, B0, B1, B2, B3,
            B4, B5, B6, B7, B8, B9, BA, BB, BC, BD, BE, BF, B10, B11, B12, B13, B14, B15, B16,
            B17, B18, B19, B1A, B1B, B1C, B1D, B1E, B1F;
        spill: OUT, OLDSIMM, SSCN, SIMPVT);

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> CycleHooks {
        CycleHooks::NONE
    }

    /// C `mbboDirectRecord.c:240-242` and `:307-340`: the bits are re-derived
    /// for any VAL the dset changed, then posted on `obit ^ val` or an alarm
    /// event.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::EventMask;
        use crate::server::record::FieldSlot;
        use crate::server::record::dbd_generated::slots::mbboDirect;
        self.val_to_bits();
        let mut events = m.alarm_mask();
        if self.mlst != self.val {
            events |= EventMask::VALUE | EventMask::LOG;
            self.mlst = self.val;
        }
        m.post(mbboDirect::VAL, events);
        let alarm = events.bits() & !(EventMask::VALUE | EventMask::LOG).bits() != 0;
        let vl_events = events | EventMask::VALUE | EventMask::LOG;
        let mut posts = if alarm {
            u32::MAX
        } else {
            self.obit ^ self.val
        };
        while posts != 0 {
            let i = posts.trailing_zeros() as u16;
            posts &= posts - 1;
            m.post(FieldSlot(mbboDirect::B0.0 + i), vl_events);
        }
        self.obit = self.val;
        if self.oraw != self.rval {
            m.post(mbboDirect::RVAL, vl_events);
            self.oraw = self.rval;
        }
        if self.orbv != self.rbv {
            m.post(mbboDirect::RBV, vl_events);
            self.orbv = self.rbv;
        }
    }

    fn record_type(&self) -> &'static str {
        "mbboDirect"
    }

    /// devMbboDirectSoft.c and devMbboDirectSoftRaw.c drop `dbPutLink`'s status; devMbboDirectSoftCallback.c returns it.
    fn process_status_rule(&self) -> crate::server::record::ProcessStatusRule {
        crate::server::record::ProcessStatusRule::io(crate::server::record::SoftStatus {
            plain: false,
            raw: false,
            async_: true,
        })
    }

    /// C `mbboDirectRecord.c:176-190`: the scalar `dbGetLink(&prec->dol, ..., &prec->val, 0, 0)`
    /// under `dol.type != CONSTANT && omsl == menuOmslclosed_loop`.
    fn fetches_dol_closed_loop(&self) -> bool {
        true
    }

    /// The closed-loop DOL is read at `DBR_ULONG` (`mbboDirectRecord.c:184`), so a source
    /// that request cannot convert is a failed read.
    fn input_link_request(&self, link_field: &str) -> crate::server::record::InputLinkRequest {
        crate::server::record::InputLinkRequest::As(match link_field {
            "DOL" => crate::server::record::LinkReadAs::ULong,
            _ => crate::server::record::LinkReadAs::Native,
        })
    }

    /// `devXxxSoftRaw::init_record`'s mask (see `raw_soft_dset_mask`).
    fn init_soft_dset(&mut self, soft: crate::server::device_support::SoftDtyp) {
        if soft == crate::server::device_support::SoftDtyp::Raw {
            self.mask = super::raw_soft_dset_mask(self.mask, self.nobt == 0, self.shft);
        }
    }

    /// C `devMbboDirectSoftRaw::write_mbbo` (`devMbboDirectSoftRaw.c:40-46`):
    /// `data = prec->rval & prec->mask; dbPutLink(&prec->out, DBR_ULONG, &data,
    /// 1)`.
    fn raw_soft_output_value(&self) -> Option<EpicsValue> {
        Some(EpicsValue::ULong(self.rval & self.mask))
    }

    fn raw_soft_output_view(&self) -> Option<OutView<'_>> {
        Some(OutView::Num(CycleValue::ULong(self.rval & self.mask)))
    }

    fn set_device_did_compute(&mut self, did: bool) {
        self.skip_convert = did;
    }

    /// C `mbboDirectRecord.c::special` (263-269), the pre-store pass:
    ///
    /// ```c
    ///     if(after==0 && fieldIndex >= mbboDirectRecordB0
    ///                 && fieldIndex <= mbboDirectRecordB1F) {
    ///         if(prec->omsl == menuOmslclosed_loop) {
    ///             return S_db_noMod;
    ///         }
    ///     }
    /// ```
    ///
    /// `dbPut` propagates a non-zero pass-0 status straight out before the
    /// store (`dbAccess.c:1350-1352`), so the bit never lands and `bitsToVAL`
    /// never runs — VAL keeps the setpoint DOL is driving. Without this a
    /// `caput M.B3 1` on a closed-loop record moved VAL until the next process
    /// cycle overwrote it, which is the confusion C is refusing to allow.
    ///
    /// The pass-1 arm (`:271-291`) folds the one bit written into VAL and
    /// converts. It is here and not in `put_field` because a `.db` load
    /// stores B0-B1F with no special, so VAL keeps what the file set.
    fn special(
        &mut self,
        field: &str,
        after: bool,
        _common: &crate::server::record::CommonFields,
    ) -> CaResult<()> {
        let Some(idx) = BIT_NAMES.iter().position(|&n| n == field) else {
            return Ok(());
        };
        if !after {
            if self.omsl == 1 {
                return Err(CaError::ReadOnlyField(field.to_string()));
            }
            return Ok(());
        }
        let bit = 1u32 << idx;
        if self.bits[idx] != 0 {
            self.val |= bit;
            self.obit |= bit;
        } else {
            self.val &= !bit;
            self.obit &= !bit;
        }
        self.convert();
        Ok(())
    }

    /// C `mbboDirectRecord.c:184-186` — a failed closed-loop DOL read takes
    /// `goto CONTINUE`, jumping past `prec->udf = FALSE`, `bitsFromVAL(prec)`,
    /// `convert(prec)` and the pre-output `recGblGetTimeStampSimm`. Suppressing
    /// the convert holds RVAL and the B0..B1F bit fields at what the last
    /// successful read produced.
    fn closed_loop_dol_read_failed(&mut self) {
        self.skip_convert = true;
    }

    /// C `mbboDirectRecord.c:190-202` — the `else if (prec->udf) goto CONTINUE`
    /// skips the pre-output `recGblGetTimeStampSimm` (mbboDirectRecord.c:202);
    /// the only post-`CONTINUE:` stamp is `if (pact)`-guarded
    /// (mbboDirectRecord.c:234-236), so a soft (sync) UDF mbboDirect never
    /// stamps TIME — it stays at the EPICS epoch until VAL is defined. Opts
    /// mbboDirect into the framework's undefined timestamp-skip.
    ///
    /// NOTE: unlike mbbo, mbboDirect does NOT override
    /// `skips_forward_convert_when_undefined` (its VAL is bit-derived, so the
    /// convert is not suppressed). The timestamp-skip is a SEPARATE hook; the
    /// two are not tied together.
    fn skips_timestamp_when_undefined(&self) -> bool {
        true
    }

    /// Device readback (`asyn:READBACK` / SCAN="I/O Intr" / init seed): store
    /// the raw and set VAL to the shifted masked value, mirroring C
    /// `processMbboDirect`/`initMbboDirect` (devAsynUInt32Digital.c:1084-1090,
    /// 1058-1065). RVAL is the unshifted value the dset stores; VAL is the shifted
    /// value (no state table — Direct is the raw value). B0..B1F are derived
    /// by C's own `bitsFromVAL` sites, `init_record_tail` and
    /// `monitor`. `Applied` makes the store treat VAL as final; a
    /// process-time readback runs in the OUT stage, after the forward convert,
    /// and overwrites what it computed.
    fn apply_raw_readback(&mut self, raw: i32) -> crate::server::record::RawReadback {
        self.rval = raw as u32;
        self.val = if self.shft > 0 {
            self.rval.checked_shr(self.shft as u32).unwrap_or(0)
        } else {
            self.rval
        };
        crate::server::record::RawReadback::Applied
    }

    /// `SIMM` is `DBF_MENU menu(menuSimm)` (`mbboDirectRecord.dbd.pod`): the
    /// three-choice NO/YES/RAW simulation menu. Served as `DBR_ENUM` with
    /// these labels. `SIMS`/`OLDSIMM`/`OMSL`/`IVOA` are shared menus
    /// resolved centrally.
    fn menu_field_choices(&self, field: &str) -> Option<&'static [&'static str]> {
        match field {
            "SIMM" => Some(MENU_SIMM),
            _ => None,
        }
    }

    /// C `mbboDirectRecord.c:210-214` is `prec->val = prec->ivov;` followed by
    /// `convert(prec)` — the record's own VAL->RVAL translation
    /// (`Self::convert`, C `:342-349`), which applies SHFT. RVAL is
    /// therefore IVOV shifted, never IVOV itself.
    ///
    /// Writing `RVAL = IVOV` directly dropped the shift, so an INVALID
    /// `mbboDirect` with `field(SHFT,"8")` drove the IVOV word unshifted and
    /// the device wrote it into the wrong bit positions.
    fn apply_invalid_output_value(&mut self, ivov: EpicsValue) -> CaResult<()> {
        // IVOV is served as Long (`get_field`); VAL accepts Long.
        self.put_field("VAL", ivov)?;
        self.convert();
        Ok(())
    }

    /// C `mbboDirectRecord.c:190-195`: `process()` clears `udf` to FALSE only
    /// when a value SOURCE ran this cycle — a successful closed-loop DOL
    /// fetch. With no DOL (or a constant one), the `else if (prec->udf)` arm
    /// raises UDF_ALARM at UDFS and `goto CONTINUE`s, leaving `udf`
    /// untouched. `udf` is NEVER re-derived from the stored VAL every cycle,
    /// so the framework's blanket per-cycle clear (`processing.rs`) is wrong
    /// for mbboDirect: a bare `record(mbboDirect,"M"){}` with a client put to
    /// a PP field must stay UDF=1/INVALID, not silently clear to NO_ALARM.
    /// The real definers are covered elsewhere — a VAL put clears `udf` in
    /// `dbPut` (`field_io.rs`), a Bn bit-field put clears it via
    /// [`Self::is_udf_defining_put`] below, and a closed-loop DOL fetch
    /// clears it at the DOL-apply site (`processing.rs`, C `:188`). So
    /// mbboDirect opts out of the per-cycle clear.
    fn clears_udf(&self) -> bool {
        false
    }

    /// C `mbboDirectRecord.c:191` is the ONE base record that raises UDF
    /// with a bespoke message: `recGblSetSevrMsg(prec, UDF_ALARM,
    /// prec->udfs, "UDFS")`. Every other record uses plain `recGblSetSevr`
    /// (empty namsg). So a PVA read of an undefined mbboDirect serves
    /// `alarm.message = "UDFS"` (pvxs `iocsource.cpp:230-236` prefers the
    /// non-empty amsg), not the "UDF" condition string.
    fn udf_alarm_message(&self) -> &'static str {
        "UDFS"
    }

    /// C `mbboDirectRecord.c::special` (`after==1`, B0..B1F, line 290):
    /// `prec->udf = FALSE` — a bit-field put defines the record exactly like
    /// a VAL put, independent of `dbIsValueField` (VAL only, `field_io.rs`'s
    /// generic dbPut UDF clear). A client put to B0..B1F must clear UDF the
    /// same way a VAL put does.
    fn is_udf_defining_put(&self, field: &str) -> bool {
        field == self.primary_field() || BIT_NAMES.contains(&field)
    }

    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 1 {
            // C `mbboDirectRecord.c:123-124`, after the pass-0 return — MASK
            // from NOBT, NOBT may span 1..32 (NUM_BITS 32). MLST and ORAW are
            // the init tail's (:160-161).
            if self.mask == 0 && self.nobt > 0 && self.nobt <= 32 {
                self.mask = ((1i64 << self.nobt) - 1) as u32;
            }
            // Don't derive bits from VAL yet — `post_init_finalize_undef`
            // runs after both passes and chooses VAL→bits or bits→VAL
            // based on the framework's UDF flag.
        }
        Ok(())
    }

    /// epics-base PR `dabcf89` (2021), C `mbboDirectRecord.c:144-157`: when
    /// the record initialises with no VAL set (UDF=true) but the operator
    /// populated B0..B1F bits in the .db file, fold those bits into VAL and
    /// clear UDF.
    ///
    /// The `!prec->udf` arm of the same `if` — `bitsFromVAL(prec)` — is NOT
    /// here: it must observe the constant-DOL seed, and the seed owner runs
    /// after this hook. It lives in [`Self::seed_deadband_tracking`], the
    /// post-seed tail, where C's own `bitsFromVAL` sits relative to the seed.
    fn post_init_finalize_undef(&mut self, common_udf: &mut u8) -> CaResult<()> {
        if *common_udf != 0 && self.bits.iter().any(|&b| b != 0) {
            self.bits_to_val();
            *common_udf = 0;
        }
        Ok(())
    }

    /// C `mbboDirectRecord.c:119-120`:
    /// `if (recGblInitConstantLink(&prec->dol, DBF_ULONG, &prec->val))
    ///      prec->udf = FALSE;`
    /// The framework gate (`processing.rs`) excludes a constant DOL from the
    /// per-cycle closed-loop fetch (C `!dbLinkIsConstant`), so the init-seed
    /// owner is the only place a constant DOL can reach VAL.
    fn constant_init_links(&self) -> Vec<crate::server::record::ConstantInitLink> {
        vec![crate::server::record::ConstantInitLink::dol_to_val(
            "DOL", "VAL",
        )]
    }

    /// C `mbboDirectRecord.c:142-143,161-162` — the derived half of the init
    /// tail, run right after the constant load: `bitsFromVAL(prec)` re-derives
    /// B0..B1F from whatever VAL now holds, then `oraw = rval; orbv = rbv`. C
    /// runs `bitsFromVAL` only on the `!udf` arm, but every path that leaves
    /// UDF set also leaves VAL and the bits both zero, so the unconditional
    /// form is the same derivation. No `convert()`: C does not translate VAL to
    /// RVAL at init on this record.
    fn init_record_tail(&mut self, _: &mut crate::server::record::CommonFields) {
        self.val_to_bits();
        self.oraw = self.rval;
        self.orbv = self.rbv;
    }

    /// `devMbboDirectSoft` has no `init_record` and `devMbboDirectSoftRaw`
    /// returns 2.
    fn soft_dset_init(&self) -> crate::server::device_support::DsetInit {
        crate::server::device_support::DsetInit::DoNotConvert
    }

    /// C `mbboDirectRecord.c:128-136`: `val = rval >> shft; udf = FALSE`.
    fn dset_init_convert(&mut self) -> Option<bool> {
        self.val = self.rval.checked_shr(u32::from(self.shft)).unwrap_or(0);
        Some(false)
    }

    /// C `mbboDirectRecord.c:160` — `mlst = val`, and that is the whole tracker
    /// half: mbboDirect has neither ADEL nor LALM.
    fn seed_deadband_tracking(&mut self, _dset_init: crate::server::device_support::DsetInit) {
        self.mlst = self.val;
    }

    /// C `mbboDirectRecord.c::process` (line 198) calls `convert(prec)`, the
    /// VAL→RVAL output translation, on every non-pact process that reaches
    /// it, so a CA put to `mbboDirect.VAL` must recompute `RVAL`.
    /// `set_device_did_compute` skips it only for a device that read VAL
    /// ahead of process() on a driver callback. `mbboDirect` is an output
    /// record, so it does not override `soft_channel_skips_convert` — the
    /// soft-channel convert-skip applies only to INPUT records.
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        // [`Self::convert`] is C's `convert(prec)`. Skipped when a device read
        // VAL ahead of process(), and when a failed closed-loop DOL read took
        // C's `goto CONTINUE` (`closed_loop_dol_read_failed`). An
        // asyn:READBACK cycle converts here; its readback overwrites RVAL/VAL
        // later, in the OUT stage.
        if !self.skip_convert {
            // `mbboDirectRecord.c:196-198`.
            self.val_to_bits();
            self.convert();
        }
        self.skip_convert = false;
        Ok(ProcessOutcome::complete())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::recgbl::{EventMask, alarm_status, rec_gbl_check_udf};
    use crate::server::record::monitor::monitor_posts;
    use crate::server::record::{AlarmSeverity, CommonFields};

    /// C `bitsFromVAL` ahead of `monitor()`'s posts (`mbboDirectRecord.c:240`):
    /// the bits follow VAL, and the ones that moved post with VAL.
    #[test]
    fn monitor_derives_the_bits_from_val() {
        let mut rec = MbboDirectRecord::default();
        rec.val = 3;
        let posted: Vec<String> = monitor_posts(&mut rec, EventMask::NONE)
            .into_iter()
            .map(|(name, _)| name)
            .collect();
        assert_eq!(rec.bits[..3], [1, 1, 0]);
        assert_eq!(posted, ["VAL", "B0", "B1"]);
    }

    /// C `mbboDirectRecord.c:191` — the one base record that raises UDF with a
    /// bespoke message. The trait seam must carry it so the framework's central
    /// `rec_gbl_check_udf` sets `namsg = "UDFS"`, which pvxs prefers as
    /// `alarm.message`. The generic default is `""` (plain `recGblSetSevr`).
    #[test]
    fn mbbo_direct_udf_alarm_message_is_udfs() {
        let rec = MbboDirectRecord::default();
        assert_eq!(rec.udf_alarm_message(), "UDFS");

        // Feeding the seam through the central helper sets namsg = "UDFS".
        let mut common = CommonFields::default();
        assert!(common.udf != 0, "a fresh record is undefined");
        rec_gbl_check_udf(
            &mut common,
            rec.udf_alarm_on_exact_one(),
            rec.udf_alarm_severity(),
            rec.udf_alarm_message(),
        );
        assert_eq!(common.nsta, alarm_status::UDF_ALARM);
        assert_eq!(common.nsev, AlarmSeverity::from_u16(common.udfs as u16));
        assert_eq!(common.namsg, "UDFS");
    }
}
