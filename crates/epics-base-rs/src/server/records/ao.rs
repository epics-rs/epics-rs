use crate::error::{CaError, CaResult};
use crate::server::record::{CycleCell, CycleValue, OutView, RecordFields, record_impl};
use crate::server::record::{FieldMetadataOverride, MENU_SIMM, ProcessOutcome, Record};
use crate::types::{EpicsValue, PvString};

/// Choice labels for the output-increment-format menu, in index order.
/// C `menu(aoOIF)` (`aoRecord.dbd.pod`): 0=Full, 1=Incremental. Selects
/// whether `OVAL`/`OUT` writes the full value or the delta from the
/// previous output.
const AO_OIF_CHOICES: &[&str] = &["Full", "Incremental"];

/// Analog output record with conversion and output policy support.
/// LINR: 0=NO_CONVERSION, 1=SLOPE, 2=LINEAR
#[derive(RecordFields)]
#[record(type = "ao")]
pub struct AoRecord {
    // Display
    #[field(accept(Long))]
    pub val: f64,
    pub egu: PvString,
    pub hopr: f64,
    pub lopr: f64,
    pub prec: i16,
    pub drvh: f64,
    pub drvl: f64,
    // Conversion
    pub rval: i32,
    pub oraw: i32, // old raw value for monitor
    pub rbv: i32,  // readback value
    pub orbv: i32, // old readback value
    pub oval: f64,
    /// C `aoRecord.c:482` `prec->omod = (prec->oval != value);` — "the output
    /// moved this cycle". It opens the OVAL/RVAL/RBV post block on a cycle
    /// where VAL's own monitor mask is empty (`:535`), which is why it is a
    /// field and not a local: OROC can walk OVAL one step per cycle toward a
    /// VAL that has not moved since MLST.
    pub omod: u8,
    #[field(put = Self::put_linr)]
    pub linr: i16, // 0=NO_CONVERSION, 1=SLOPE, 2=LINEAR
    #[field(put = Self::put_eguf)]
    pub eguf: f64,
    #[field(put = Self::put_egul)]
    pub egul: f64,
    pub eslo: f64, // default 1.0
    pub eoff: f64, // engineering offset (defaults to egul for LINEAR)
    // ROFF is DBF_ULONG (aoRecord.dbd.pod:366) — stored unsigned so the full
    // 0..=2^32-1 range round-trips: a client caput 4294967295 reads back as
    // that value (promoted to DBR_DOUBLE over CA) and the RVAL+ROFF convert
    // uses C's epicsUInt32 addend. Storing it signed made a high-bit put read
    // back negative and convert with the wrong sign.
    #[field(accept(Long))]
    pub roff: u32,
    /// `ASLO` — raw-to-engineering slope applied ahead of ESLO. `aoRecord.dbd`
    /// gives it NO `initial()`, so C's calloc'd record starts at 0.0 and every
    /// use is guarded (`if (prec->aslo != 0.0) value *= prec->aslo`), i.e. 0.0
    /// means "no ASLO scaling" — it is NOT a unit slope. (`ai` is the asymmetric
    /// twin: `aiRecord.dbd` DOES declare `initial("1")`. Measured: a bare C
    /// `record(ao,..)` serves ASLO=0, a bare `record(ai,..)` serves ASLO=1.)
    pub aslo: f64,
    pub aoff: f64,
    // Output control
    pub omsl: i16,     // 0=supervisory, 1=closed_loop
    pub dol: PvString, // desired output location link
    pub oif: i16,      // 0=Full, 1=Incremental
    pub oroc: f64,     // output rate of change
    pub pval: f64,     // previous value
    // Invalid output
    pub ivoa: i16, // 0=Continue, 1=Don't drive, 2=Set to IVOV
    pub ivov: f64,
    // Monitor deadband
    pub adel: f64,
    pub mdel: f64,
    pub lalm: f64,
    pub alst: f64,
    pub mlst: f64,
    // Runtime
    /// C `prec->init`: nonzero while the next conversion is the initial one.
    /// Set by `init_record` and by an `SPC_LINCONV` put, cleared at the end of
    /// every `process`.
    pub init: i16,
    /// Set by `convert()` when a `LINR >= 3` breakpoint-table conversion
    /// fails — the table could not be resolved, or the engineering value
    /// fell past an end of the table. C `aoRecord.c::convert` raises
    /// `SOFT_ALARM/MAJOR_ALARM` and returns (rval left unchanged) in both
    /// cases (aoRecord.c:494-499). Only `check_alarms` clears it, as it
    /// raises it, so the alarm belongs to the cycle whose convert failed.
    #[state]
    bpt_error: bool,
    /// The database breakpoint-table registry (`install_breaktable_registry`),
    /// used to resolve the `LINR >= 3` table lazily.
    #[state]
    bpt_registry: Option<std::sync::Arc<crate::server::cvt_bpt::BreakTableRegistry>>,
    /// The resolved breakpoint table for the current `LINR` (C `pbrk` cache);
    /// reset to `None` when `LINR` changes so the next conversion re-resolves.
    #[state]
    bpt_table: Option<std::sync::Arc<crate::server::cvt_bpt::BrkTable>>,
    /// Cached last breakpoint interval index (C `lbrk`).
    #[state]
    lbrk: usize,
    /// Set by [`Record::set_device_did_compute`] when asyn device support has
    /// already produced the final `VAL`/`RVAL` from a raw device readback (the
    /// `raw → eng` inverse convert, [`Record::apply_raw_readback`]). When set,
    /// `process()` skips its forward `VAL → RVAL` `convert()` so the readback is
    /// not overwritten — the output analogue of `ai`'s `skip_convert`, and the
    /// faithful mirror of C `processAo`'s readback branch, which sets `rval`/
    /// `val` directly and returns without calling `convertAo` (devAsynInt32.c:
    /// 970-994). One-shot: cleared at the end of `process()`.
    #[state]
    skip_convert: bool,
    // Simulation
    pub simm: i16,
    pub siml: PvString,
    pub siol: PvString,
    pub sims: i16,
    pub sdly: f64,
}

impl Default for AoRecord {
    fn default() -> Self {
        Self {
            val: 0.0,
            egu: PvString::new(),
            hopr: 0.0,
            lopr: 0.0,
            prec: 0,
            drvh: 0.0,
            drvl: 0.0,
            rval: 0,
            oraw: 0,
            omod: 0,
            rbv: 0,
            orbv: 0,
            oval: 0.0,
            linr: 0,
            eguf: 0.0,
            egul: 0.0,
            eslo: 1.0,
            eoff: 0.0,
            roff: 0,
            aslo: 0.0,
            aoff: 0.0,
            omsl: 0,
            dol: PvString::new(),
            oif: 0,
            oroc: 0.0,
            pval: 0.0,
            ivoa: 0,
            ivov: 0.0,
            adel: 0.0,
            mdel: 0.0,
            lalm: 0.0,
            alst: 0.0,
            mlst: 0.0,
            init: 0,
            bpt_error: false,
            bpt_registry: None,
            bpt_table: None,
            lbrk: 0,
            skip_convert: false,
            simm: 0,
            siml: PvString::new(),
            siol: PvString::new(),
            sims: 0,
            sdly: -1.0,
        }
    }
}

impl AoRecord {
    pub fn new(val: f64) -> Self {
        Self {
            val,
            ..Default::default()
        }
    }

    // SPC_LINCONV parity (aoRecord.c:249-267): LINR / EGUF / EGUL are
    // tagged `special(SPC_LINCONV)` in aoRecord.dbd. C's `special()`
    // rebases `eoff = egul` INSIDE `if ((linr == menuConvertLINEAR) &&
    // pdset->special_linconv)` — the rebase is the device support's,
    // and no soft dset supplies `special_linconv` (`devAoSoftRaw.c`,
    // like `devAiSoftRaw.c:32-35`, leaves that dset slot NULL). On an
    // ao the ungated rebase was worse than on an ai: EOFF feeds the
    // VAL→RVAL convert, so retuning the display range EGUL moved the
    // hardware output. See `ai.rs` for the full C excerpt.
    // `special(SPC_LINCONV)` in aoRecord.dbd — C `special()` sets
    // `prec->init = TRUE` for a put to any of LINR / EGUF / EGUL
    // (aoRecord.c:254), so the retuned conversion starts fresh.
    //
    // The arm C opens with — `if (pdset->common.number < 6) {
    // recGblDbaddrError(S_db_noMod, paddr, "ao: special"); return
    // S_db_noMod; }` (aoRecord.c:250-253), refusing a legacy 5-entry
    // DSET table that has no `special_linconv` slot — is deliberately
    // absent here: every base-supplied soft dset declares `{6, ...}`
    // (devAoSoft.c:39, devAoSoftRaw.c:38) so the refusal is
    // unreachable through base's own device support, and this port's
    // device support is the `DeviceSupport` trait
    // (`server/device_support.rs:96`), which has no `number` field and
    // no function-pointer table, so a short dset is unrepresentable by
    // type rather than rejected at run time.
    #[inline(always)]
    fn put_linr(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        match value {
            EpicsValue::Short(v) => {
                self.linr = v;
                self.init = 1;
                // A LINR change re-selects the breakpoint table (C
                // `special_linconv`); drop the cached table + interval
                // index so the next conversion resolves the new LINR.
                self.bpt_table = None;
                self.lbrk = 0;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        }
    }

    /// [`Self::put_linr`]'s SPC_LINCONV `init` for EGUF.
    #[inline(always)]
    fn put_eguf(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        match value {
            EpicsValue::Double(v) => {
                self.eguf = v;
                self.init = 1;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        }
    }

    /// [`Self::put_linr`]'s SPC_LINCONV `init` for EGUL.
    #[inline(always)]
    fn put_egul(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        match value {
            EpicsValue::Double(v) => {
                self.egul = v;
                self.init = 1;
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        }
    }

    /// C `aoRecord.c::convert`: drive-limit clamp, OROC rate-of-change
    /// limiting, engineering→raw linearisation and raw rounding. Factored
    /// out of `process()` so the IVOA=Set_output_to_IVOV path can re-run
    /// the same conversion on `VAL = IVOV` without re-fetching DOL.
    fn convert(&mut self) {
        // Drive limits
        if self.drvh > self.drvl {
            self.val = self.val.clamp(self.drvl, self.drvh);
        }

        // C: value = prec->val, then OROC modifies value (not VAL)
        let mut value = self.val;
        self.pval = value; // pval = drive-limited desired value (like C)

        // OROC: rate of change limiting (C applies unconditionally when oroc != 0)
        if self.oroc != 0.0 {
            let diff = value - self.oval;
            if diff < 0.0 {
                if self.oroc < -diff {
                    value = self.oval - self.oroc;
                }
            } else if self.oroc < diff {
                value = self.oval + self.oroc;
            }
        }

        // C `aoRecord.c:482-483`, in this order: the flag is the comparison
        // against the PREVIOUS oval, then oval takes the new value.
        self.omod = u8::from(self.oval != value);
        self.oval = value; // oval = rate-limited output value

        // convert(): engineering units to raw value
        // Step 1: linearization (SLOPE or LINEAR)
        match self.linr {
            1 | 2 => {
                // SLOPE/LINEAR: (value - eoff) / eslo
                if self.eslo == 0.0 {
                    value = 0.0;
                } else {
                    value = (value - self.eoff) / self.eslo;
                }
            }
            0 => {} // NO_CONVERSION
            _ => {
                // LINR >= 3 selects a breakpoint-table linearisation. Resolve
                // the table lazily and cache it (C `cvtEngToRawBpt` resolves
                // via `findBrkTable` on the first call / after a LINR change).
                if self.bpt_table.is_none() {
                    self.bpt_table = self
                        .bpt_registry
                        .as_ref()
                        .and_then(|reg| reg.table_for_linr(self.linr));
                }
                match &self.bpt_table {
                    Some(table) => {
                        let (raw, status) = crate::server::cvt_bpt::cvt_eng_to_raw_bpt(
                            value,
                            table,
                            &mut self.lbrk,
                        );
                        if status == crate::server::cvt_bpt::BptStatus::OutOfRange {
                            // C `aoRecord.c:494-499`: a non-zero
                            // `cvtEngToRawBpt` raises SOFT/MAJOR and returns,
                            // leaving RVAL/ORAW unchanged. OVAL was already
                            // updated above (the OROC step), matching C which
                            // sets `oval` before the linearisation switch.
                            self.bpt_error = true;
                            return;
                        }
                        value = raw;
                    }
                    None => {
                        // Table not found: same early return (rval unchanged).
                        self.bpt_error = true;
                        return;
                    }
                }
            }
        }

        // Step 2: AOFF/ASLO adjustment
        value -= self.aoff;
        if self.aslo != 0.0 {
            value /= self.aslo;
        }

        // Step 3: ROFF subtraction and rounding with i32 saturation
        value -= self.roff as f64;
        if value >= 0.0 {
            if value >= (i32::MAX as f64 - 0.5) {
                self.rval = i32::MAX;
            } else {
                self.rval = (value + 0.5) as i32;
            }
        } else if value > (i32::MIN as f64 - 0.5) {
            self.rval = (value - 0.5) as i32;
        } else {
            self.rval = i32::MIN;
        }
        // NOT `self.oraw = self.rval` — C advances `oraw` only from inside the
        // guarded post (`aoRecord.c:542`), so a cycle that moves RVAL without
        // posting it (a caput to ASLO/AOFF/LINR, then a process with VAL
        // unchanged) must leave ORAW stale for the next guarded cycle to find.
        // `note_secondary_value_posted` is the owner.
    }

    /// `cvtRawToEngBpt` for [`Record::apply_raw_readback`]: `None` where C's
    /// fails, off the table or with no table for LINR. Out of line, so a
    /// readback without a table pays none of its register saves.
    #[inline(never)]
    fn raw_to_eng_bpt(&mut self, value: f64) -> Option<f64> {
        if self.bpt_table.is_none() {
            self.bpt_table = self
                .bpt_registry
                .as_ref()
                .and_then(|reg| reg.table_for_linr(self.linr));
        }
        let table = self.bpt_table.as_ref()?;
        let (eng, status) =
            crate::server::cvt_bpt::cvt_raw_to_eng_bpt(value, table, &mut self.lbrk);
        (status != crate::server::cvt_bpt::BptStatus::OutOfRange).then_some(eng)
    }
}

#[record_impl]
impl Record for AoRecord {
    // LINR/EGUF/EGUL reset the convert in `put_field`; menus are stored as
    // `i16` and served as ENUM, so neither maps.
    crate::slot_map!(crate::server::record::dbd_generated::slots::ao;
        fields:
        VAL => val,
        OVAL => oval,
        OROC => oroc,
        PREC => prec,
        EGU => egu,
        ROFF => roff,
        EOFF => eoff,
        ESLO => eslo,
        DRVH => drvh,
        DRVL => drvl,
        HOPR => hopr,
        LOPR => lopr,
        AOFF => aoff,
        ASLO => aslo,
        ADEL => adel,
        MDEL => mdel,
        RVAL => rval,
        SDLY => sdly,
        IVOV => ivov,
        ORAW => oraw,
        RBV => rbv,
        ORBV => orbv,
        PVAL => pval,
        LALM => lalm,
        ALST => alst,
        MLST => mlst,
        INIT => init,
        OMOD => omod;
        custom: DOL, OMSL, OIF, LINR, EGUF, EGUL, SIOL, SIML, SIMM, SIMS, IVOA;
        spill: OUT, HIHI, LOLO, HIGH, LOW, HHSV, LLSV, HSV, LSV, HYST, PBRK, LBRK, OLDSIMM,
            SSCN, SIMPVT);

    fn held_pointer(&self, field: &str) -> Option<usize> {
        match field {
            // C `pbrk`, the table `cvtRawToEngBpt`/`cvtEngToRawBpt` found.
            "PBRK" => self
                .bpt_table
                .as_ref()
                .map(|t| std::sync::Arc::as_ptr(t) as usize),
            _ => None,
        }
    }

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::NONE
    }

    /// C `aoRecord.c:520-551`.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::{EventMask, check_deadband};
        use crate::server::record::dbd_generated::slots::ao;
        let mut mask = m.alarm_mask();
        check_deadband(
            &mut self.mlst,
            self.val,
            self.mdel,
            &mut mask,
            EventMask::VALUE,
        );
        check_deadband(
            &mut self.alst,
            self.val,
            self.adel,
            &mut mask,
            EventMask::LOG,
        );
        m.post(ao::VAL, mask);
        if self.omod != 0 {
            mask |= EventMask::VALUE | EventMask::LOG;
        }
        if !mask.is_empty() {
            self.omod = 0;
            m.post(ao::OVAL, mask);
            let raw = mask | EventMask::VALUE | EventMask::LOG;
            if self.oraw != self.rval {
                m.post(ao::RVAL, raw);
                self.oraw = self.rval;
            }
            if self.orbv != self.rbv {
                m.post(ao::RBV, raw);
                self.orbv = self.rbv;
            }
        }
    }

    fn record_type(&self) -> &'static str {
        "ao"
    }

    /// `aoRecord.c:152`
    fn bad_init_ret_message(&self) -> Option<&'static str> {
        Some("ao: init_record")
    }

    /// devaoStream.c reads and writes the `aoRecord` members itself.
    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    /// devAoSoft.c, devAoSoftRaw.c and devAoSoftCallback.c return `dbPutLink`'s status.
    fn process_status_rule(&self) -> crate::server::record::ProcessStatusRule {
        crate::server::record::ProcessStatusRule::io(crate::server::record::SoftStatus {
            plain: true,
            raw: true,
            async_: true,
        })
        .with_dol(crate::server::record::DolStatus::UntilWrite)
    }

    /// C `aoRecord.c:181-184`: the `!dbLinkIsConstant(&prec->dol) && omsl ==
    /// menuOmslclosed_loop` gate calls `fetch_value` (`:433-455`), which unlike
    /// its siblings reads into a LOCAL — `dbGetLink(&prec->dol, DBR_DOUBLE,
    /// pvalue, 0, 0)` at `:444` — and adds VAL when `OIF = Incremental`
    /// (`:452-453`).
    fn fetches_dol_closed_loop(&self) -> bool {
        true
    }

    /// The closed-loop DOL is read at `DBR_DOUBLE` (`aoRecord.c:444`), so a source
    /// that request cannot convert is a failed read.
    fn input_link_request(&self, link_field: &str) -> crate::server::record::InputLinkRequest {
        crate::server::record::InputLinkRequest::As(match link_field {
            "DOL" => crate::server::record::LinkReadAs::Double,
            _ => crate::server::record::LinkReadAs::Native,
        })
    }

    /// `aoRecord.c:329-350` `get_control_double` lists `OVAL` and `PVAL`
    /// alongside `VAL` and the alarm bands, all answering the record's
    /// `DRVH`/`DRVL` (not `HOPR`/`LOPR` — `ao` is the output record). The
    /// shared VAL-class set covers `VAL` and the bands; these two are the
    /// record-specific remainder, which would otherwise fall to the
    /// `default:` arm and report the DBF_DOUBLE range of ±1e300.
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        ["OVAL", "PVAL"]
            .iter()
            .any(|f| field.eq_ignore_ascii_case(f))
            .then(|| FieldMetadataOverride {
                ctrl_limits: Some((self.drvh, self.drvl)),
                ..Default::default()
            })
    }

    /// C `devAoSoftRaw::write_ao` (`devAoSoftRaw.c:43-50`):
    /// `dbPutLink(&prec->out, DBR_LONG, &prec->rval, 1)` — the RAW word, not the
    /// engineering `OVAL` that `devAoSoft` writes.
    /// C `devAoSoftRaw.c::write_ao` (44): `dbPutLink(&prec->out, DBR_LONG,
    /// &prec->rval, 1)` — the raw word, unmasked, as DBR_LONG.
    fn raw_soft_output_value(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Long(self.rval))
    }

    fn raw_soft_output_view(&self) -> Option<OutView<'_>> {
        Some(OutView::Num(CycleValue::Long(self.rval)))
    }

    /// C `aoRecord.c:112-113`:
    /// `if (recGblInitConstantLink(&prec->dol, DBF_DOUBLE, &prec->val))
    ///      prec->udf = isnan(prec->val);`
    /// — the constant DOL both seeds VAL and DEFINES the record. Declared for
    /// the init-seed owner, which applies the isnan rule.
    fn constant_init_links(&self) -> Vec<crate::server::record::ConstantInitLink> {
        vec![crate::server::record::ConstantInitLink::dol_to_val(
            "DOL", "VAL",
        )]
    }

    /// `devAoSoft` `init_record` returns 2; `devAoSoftRaw` has none.
    fn soft_dset_init(&self) -> crate::server::device_support::DsetInit {
        crate::server::device_support::DsetInit::DoNotConvert
    }

    /// C `aoRecord.c:132-150` `case(0)`: RVAL through the readback convert,
    /// then `udf = isnan(value)`. A breakpoint failure `break`s with VAL and
    /// UDF untouched and raises nothing at init.
    fn dset_init_convert(&mut self) -> Option<bool> {
        let applied = self.apply_raw_readback(self.rval);
        (applied == crate::server::record::RawReadback::Applied).then(|| self.val.is_nan())
    }

    /// C `aoRecord.c:155-161`: `oval = pval = val`, the deadband trackers,
    /// then `oraw = rval; orbv = rbv` — all after `:152` returns
    /// `S_dev_badInitRet` for a dset status other than 0 or 2. softIoc with
    /// `field(DOL,"5")` reports OVAL=5 at init.
    fn seed_deadband_tracking(&mut self, dset_init: crate::server::device_support::DsetInit) {
        if dset_init == crate::server::device_support::DsetInit::Failed {
            return;
        }
        self.oval = self.val;
        self.pval = self.val;
        self.mlst = self.val;
        self.alst = self.val;
        self.lalm = self.val;
        self.oraw = self.rval;
        self.orbv = self.rbv;
    }

    // C `aoRecord.c::process` IVOA=Set_output_to_IVOV (lines 207-213):
    //   prec->val = prec->ivov; value = prec->ivov; convert(prec, value);
    // The full convert() runs, so OVAL *and* RVAL reflect the converted
    // IVOV — not just OVAL/VAL. Re-running process() here reproduces the
    // C convert() (OROC rate-limit + linearisation + raw rounding) so a
    // hardware ao whose device support writes RVAL drives the correctly
    // converted invalid-output value.
    fn apply_invalid_output_value(&mut self, ivov: EpicsValue) -> CaResult<()> {
        let v = ivov
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("IVOV".into()))?;
        self.val = v;
        self.process()?;
        // C raises this convert's SOFT/MAJOR under the INVALID that chose
        // IVOV, where `recGblSetSevr` changes nothing; it must not reach the
        // next cycle's `check_alarms`.
        self.bpt_error = false;
        Ok(())
    }

    fn eoff_eslo_before_dset_init(&mut self) -> Option<(f64, f64)> {
        let saved = (self.eoff, self.eslo);
        // "for old device support that doesn't know about eoff"
        if self.eslo == 1.0 && self.eoff == 0.0 {
            self.eoff = self.egul;
        }
        Some(saved)
    }

    fn eoff_eslo_after_dset_init(&mut self, (eoff, eslo): (f64, f64)) {
        if self.linr == 1 {
            self.eoff = eoff;
            self.eslo = eslo;
        }
    }

    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 1 {
            // C `aoRecord.c:120`, after pass 0 returned at :103:
            // `prec->init = TRUE;`
            self.init = 1;
        }
        Ok(())
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        // DOL/OMSL handling is done by the framework (processing.rs):
        // - A real (DB/CA/PVA) link is fetched and applied to VAL before
        //   process() (OIF=0 Full, or OIF=1 Incremental: VAL = PVAL + DOL).
        // - A *constant* DOL is applied to VAL once at init_record
        //   (`recGblInitConstantLink` parity) and is NOT re-sourced here;
        //   C `aoRecord.c:442` gates fetch_value on `!dbLinkIsConstant`,
        //   so a client caput to VAL is never clobbered by the constant.
        //
        // skip_convert: asyn device support has already produced VAL/RVAL from
        // a raw device readback via apply_raw_readback(); running the forward
        // convert() would recompute RVAL from VAL (and apply OROC/drive limits
        // C's readback path does not). C `processAo` returns from its readback
        // branch without calling convertAo (devAsynInt32.c:970-994) — mirror
        // that by skipping the forward convert this cycle.
        if !self.skip_convert {
            self.convert();
        }
        self.skip_convert = false;
        // C `aoRecord.c:237`: `prec->init = FALSE;` on the way out of EVERY
        // process, not just the first one.
        self.init = 0;
        Ok(ProcessOutcome::complete())
    }

    fn set_device_did_compute(&mut self, did_compute: bool) {
        self.skip_convert = did_compute;
    }

    /// C `aoRecord.c` closed-loop DOL failure, both halves:
    ///
    /// ```c
    /// prec->val = prec->pval;                       /* fetch_value, :441 */
    /// status = dbGetLink(&prec->dol, DBR_DOUBLE, pvalue, 0, 0);
    /// if (status) { recGblSetSevr(prec, LINK_ALARM, INVALID_ALARM); return status; }
    /// ...
    /// if (!status) convert(prec, value);            /* process, :188 */
    /// ```
    ///
    /// The revert is written before the read, so a client `caput REC.VAL` made
    /// between cycles is discarded ("don't allow dbputs to val field") and a
    /// failed read publishes the last actual output, not the put. Skipping
    /// `convert` then freezes PVAL, OVAL and RVAL — with a non-zero OROC the
    /// output ramp holds instead of taking another step toward a setpoint the
    /// link can no longer confirm.
    fn closed_loop_dol_read_failed(&mut self) {
        self.val = self.pval;
        self.skip_convert = true;
    }

    fn install_breaktable_registry(
        &mut self,
        registry: std::sync::Arc<crate::server::cvt_bpt::BreakTableRegistry>,
    ) {
        self.bpt_registry = Some(registry);
        // Force a re-resolve on the next conversion in case LINR was already
        // set to a breakpoint table before the registry was installed.
        self.bpt_table = None;
    }

    /// Apply a raw device readback to this output record: store the raw value
    /// into `RVAL` and the engineering `VAL` the `raw → eng` inverse convert
    /// gives it. `Applied` makes the asyn store path treat `VAL` as final and
    /// skip the framework's forward convert (paired with `skip_convert` for
    /// the process-time readback). C `processAo`/`initAo` readback:
    /// `pr->rval = value; <raw→eng>; pr->val = value` (devAsynInt32.c:973-994,
    /// :955-957), the exact inverse of `convert` in reverse field order:
    /// un-ROFF, un-ASLO/AOFF, then the raw→engineering linearisation. A value
    /// off the breakpoint table changes neither field.
    fn apply_raw_readback(&mut self, raw: i32) -> crate::server::record::RawReadback {
        // C: value = rval + roff; if(aslo!=0) value *= aslo; value += aoff;
        let mut value = raw as f64 + self.roff as f64;
        if self.aslo != 0.0 {
            value *= self.aslo;
        }
        value += self.aoff;

        // C: NO_CONVERSION → passthrough; LINEAR/SLOPE → value*eslo + eoff;
        // LINR >= 3 → `cvtRawToEngBpt`, whose failure (out of range OR
        // unresolvable table) skips `pr->val = value` in every C caller
        // (devAsynInt32.c:983-993, devOpcua.cpp:676-686, aoRecord.c:143-146).
        match self.linr {
            0 => {}
            1 | 2 => {
                value = value * self.eslo + self.eoff;
            }
            _ => match self.raw_to_eng_bpt(value) {
                Some(eng) => value = eng,
                None => return crate::server::record::RawReadback::Rejected,
            },
        }
        self.rval = raw;
        self.val = value;
        crate::server::record::RawReadback::Applied
    }

    /// Apply an `asynFloat64` device readback: seed `VAL` with the forward
    /// `ASLO`/`AOFF` linear scaling (`VAL = value * ASLO + AOFF`). C `initAo`
    /// (devAsynFloat64.c:628-630) seeds the init read and `processAo`
    /// (:647-649) the output-callback read with the identical conversion;
    /// neither touches `RVAL` (float64 `ao` has no raw path). Returns `true` so
    /// the asyn store path skips the forward convert. The reverse scaling
    /// `(OVAL - AOFF) / ASLO` lives on the device-write side
    /// (devAsynFloat64.c:651-654).
    fn apply_float64_readback(&mut self, raw: f64) -> bool {
        let mut value = raw;
        if self.aslo != 0.0 {
            value *= self.aslo;
        }
        value += self.aoff;
        self.val = value;
        true
    }

    fn put_cycle_cell(&mut self, cell: CycleCell, value: CycleValue) -> CaResult<()> {
        match (cell, value) {
            (CycleCell::Lalm, CycleValue::Double(v)) => self.lalm = v,
            (cell, value) => return self.put_field(cell.name(), value.into()),
        }
        Ok(())
    }

    /// `SIMM` is `DBF_MENU menu(menuSimm)` and `OIF` is `menu(aoOIF)`
    /// (`aoRecord.dbd.pod`); both served as `DBR_ENUM` with the menu's
    /// choice labels in `.dbd` index order. `SIMS`/`OLDSIMM`/`OMSL`/`IVOA`/
    /// `LINR` are shared menus resolved centrally.
    fn menu_field_choices(&self, field: &str) -> Option<&'static [&'static str]> {
        match field {
            "SIMM" => Some(MENU_SIMM),
            "OIF" => Some(AO_OIF_CHOICES),
            _ => None,
        }
    }

    /// The forward `convert()`'s (eng→raw) breakpoint failure raises
    /// `SOFT_ALARM/MAJOR_ALARM` (aoRecord.c:494-499), consumed as it is
    /// raised, so a cycle that skips convert raises none. A readback's
    /// failure raises what its device support raises (`RawReadback::Rejected`).
    fn check_alarms(&mut self, common: &mut crate::server::record::CommonFields) {
        // C uses the no-message `recGblSetSevr` (`aoRecord.c:497`), so the
        // ao AMSG stays empty on a bpt failure. This is asymmetric with ai
        // (`aiRecord.c:435` uses `recGblSetSevrMsg(…,"BPT Error")`): ai
        // carries the message, ao does not. Match C — no message here.
        if self.bpt_error {
            self.bpt_error = false;
            crate::server::recgbl::rec_gbl_set_sevr(
                common,
                crate::server::recgbl::alarm_status::SOFT_ALARM,
                crate::server::record::AlarmSeverity::Major,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SPC_LINCONV parity (aoRecord.c:255-265). This test previously asserted
    /// the OPPOSITE — that an EGUL put under LINR=LINEAR rebases `eoff = egul`
    /// — and so pinned the defect (R18-97). C's rebase lives INSIDE
    /// `if ((linr == menuConvertLINEAR) && pdset->special_linconv)`, and the
    /// soft dsets supply no `special_linconv` (`devAiSoftRaw.c:32-35` leaves
    /// that dset slot NULL), so on a soft record the rebase never runs.
    ///
    /// Oracle (softIoc 7.0.10.1-DEV, `DTYP="Raw Soft Channel"`, LINR=LINEAR,
    /// EOFF=0): `dbpf T:AO.EGUL 3.5` → `dbgf T:AO.EOFF` = **0**. EGUL is a
    /// display-range field; retuning it must not move the hardware output
    /// through `RVAL = (val - eoff) / eslo`.
    #[test]
    fn egul_put_under_linear_does_not_rebase_eoff() {
        let mut rec = AoRecord::default();
        rec.linr = 2; // LINEAR
        rec.eoff = 1.5;

        rec.put_field("EGUL", EpicsValue::Double(7.25)).unwrap();

        assert_eq!(
            rec.eoff, 1.5,
            "no soft dset provides special_linconv, so C leaves EOFF alone"
        );
        assert_eq!(rec.egul, 7.25, "the display range itself is written");
    }

    /// The same holds for the other two `special(SPC_LINCONV)` fields — the
    /// gate is the dset, not the field.
    #[test]
    fn linr_and_eguf_puts_do_not_rebase_eoff() {
        let mut rec = AoRecord::default();
        rec.eoff = 1.5;
        rec.egul = 7.25;

        rec.put_field("LINR", EpicsValue::Short(2)).unwrap();
        assert_eq!(rec.eoff, 1.5, "LINR put: EOFF untouched");

        rec.put_field("EGUF", EpicsValue::Double(100.0)).unwrap();
        assert_eq!(rec.eoff, 1.5, "EGUF put: EOFF untouched");
    }

    /// SLOPE mode (LINR=1) likewise leaves user-configured eoff/eslo alone —
    /// this arm was already correct, and stays a regression guard.
    #[test]
    fn egul_put_under_slope_does_not_touch_eoff() {
        let mut rec = AoRecord::default();
        rec.linr = 1; // SLOPE
        rec.eoff = 1.5;

        rec.put_field("EGUL", EpicsValue::Double(7.25)).unwrap();

        assert_eq!(
            rec.eoff, 1.5,
            "EGUL put under SLOPE must leave user-configured eoff alone"
        );
    }

    /// A monotonic-up ramp table: raw 0..300 -> eng 0..30, slope 0.1.
    fn ramp_registry() -> std::sync::Arc<crate::server::cvt_bpt::BreakTableRegistry> {
        let mut reg = crate::server::cvt_bpt::BreakTableRegistry::new();
        reg.insert(
            crate::server::cvt_bpt::BrkTable::build(
                "ramp",
                &[(0.0, 0.0), (100.0, 10.0), (300.0, 30.0)],
            )
            .unwrap(),
        );
        std::sync::Arc::new(reg)
    }

    /// LINR >= 3 forward `convert()` (eng -> raw) resolves the table and
    /// inverts it (C `cvtEngToRawBpt`).
    #[test]
    fn linr_breaktable_converts_eng_to_raw_in_range() {
        let mut rec = AoRecord::default();
        rec.install_breaktable_registry(ramp_registry());
        rec.aslo = 1.0;
        rec.aoff = 0.0;
        rec.roff = 0;
        rec.put_field(
            "LINR",
            EpicsValue::Short(crate::server::cvt_bpt::LINR_FIRST_USER_TABLE),
        )
        .unwrap(); // "ramp" -> first user-table index (15)
        rec.val = 5.0; // engineering

        rec.convert();

        // eng 5 -> raw 50 (inverse of the ramp).
        assert_eq!(rec.rval, 50);
        assert!(
            !rec.bpt_error,
            "in-range conversion must not raise BPT error"
        );
    }

    /// Out of range: ao DOES early-return (aoRecord.c:494-499) — RVAL is left
    /// unchanged and the error is flagged, unlike ai which keeps the
    /// extrapolated value.
    #[test]
    fn linr_breaktable_out_of_range_early_returns_keeping_rval() {
        let mut rec = AoRecord::default();
        rec.install_breaktable_registry(ramp_registry());
        rec.aslo = 1.0;
        rec.put_field(
            "LINR",
            EpicsValue::Short(crate::server::cvt_bpt::LINR_FIRST_USER_TABLE),
        )
        .unwrap(); // "ramp" -> first user-table index (15)
        rec.rval = 12345; // sentinel: must survive the early return
        rec.val = 1000.0; // eng past the table's high end (30)

        rec.convert();

        assert!(rec.bpt_error, "out-of-range must raise BPT error");
        assert_eq!(rec.rval, 12345, "ao must NOT update RVAL on a BPT failure");
    }

    /// A LINR selecting no registered table early-returns with the error
    /// flagged and RVAL unchanged.
    #[test]
    fn linr_breaktable_not_found_early_returns_keeping_rval() {
        let mut rec = AoRecord::default();
        rec.install_breaktable_registry(ramp_registry());
        rec.aslo = 1.0;
        rec.put_field(
            "LINR",
            EpicsValue::Short(crate::server::cvt_bpt::LINR_FIRST_USER_TABLE + 1),
        )
        .unwrap(); // user-block index with no loaded table
        rec.rval = 777;
        rec.val = 5.0;

        rec.convert();

        assert!(rec.bpt_error, "unresolved table must raise BPT error");
        assert_eq!(
            rec.rval, 777,
            "ao must NOT update RVAL when table is missing"
        );
    }

    fn ramp_ao(linr: i16) -> AoRecord {
        let mut rec = AoRecord::default();
        rec.install_breaktable_registry(ramp_registry());
        rec.aslo = 1.0;
        rec.put_field("LINR", EpicsValue::Short(linr)).unwrap();
        rec
    }

    /// An in-range raw readback (raw -> eng) lands in both RVAL and VAL.
    #[test]
    fn linr_breaktable_readback_converts_raw_to_eng_in_range() {
        use crate::server::record::RawReadback;

        let mut rec = ramp_ao(crate::server::cvt_bpt::LINR_FIRST_USER_TABLE);

        assert_eq!(rec.apply_raw_readback(200), RawReadback::Applied);

        // raw 200 in [100,300] -> eng = 10 + (200-100)*0.1 = 20.0.
        assert_eq!(rec.val, 20.0);
        assert_eq!(rec.rval, 200);
        assert!(!rec.bpt_error);
    }

    /// A raw readback past the table, or with no table, changes neither RVAL
    /// nor VAL and raises nothing of the record's own: the alarm, if any, is
    /// the device support's (devAsynInt32.c:983-991 raises one, devOpcua.cpp
    /// :676-681 does not).
    #[test]
    fn linr_breaktable_readback_rejected_changes_nothing() {
        use crate::server::record::{AlarmSeverity, CommonFields, RawReadback};

        for (linr, raw) in [
            (crate::server::cvt_bpt::LINR_FIRST_USER_TABLE, 400),
            (crate::server::cvt_bpt::LINR_FIRST_USER_TABLE + 1, 200),
        ] {
            let mut rec = ramp_ao(linr);
            rec.val = 99.0;
            rec.rval = 7;

            assert_eq!(rec.apply_raw_readback(raw), RawReadback::Rejected);

            assert_eq!((rec.val, rec.rval), (99.0, 7), "LINR {linr}");
            let mut common = CommonFields::default();
            rec.check_alarms(&mut common);
            assert_eq!(common.nsev, AlarmSeverity::NoAlarm, "LINR {linr}");
        }
    }

    /// The forward-convert failure (`bpt_error`) raises SOFT/MAJOR with an
    /// empty AMSG — C `aoRecord.c:497` uses no-message `recGblSetSevr`.
    #[test]
    fn forward_bpt_error_raises_soft_major_with_empty_amsg() {
        use crate::server::recgbl::alarm_status;
        use crate::server::record::{AlarmSeverity, CommonFields};

        let mut rec = AoRecord::default();
        rec.bpt_error = true;
        let mut common = CommonFields::default();

        rec.check_alarms(&mut common);

        assert_eq!(common.nsev, AlarmSeverity::Major);
        assert_eq!(common.nsta, alarm_status::SOFT_ALARM);
        assert!(common.namsg.is_empty(), "ao bpt forward AMSG must be empty");
    }

    /// A failed closed-loop DOL read skips `convert` (aoRecord.c:188), so
    /// the previous cycle's off-table convert raises nothing in it.
    #[test]
    fn forward_bpt_error_belongs_to_the_cycle_whose_convert_failed() {
        use crate::server::record::{AlarmSeverity, CommonFields};

        let mut rec = AoRecord::default();
        rec.install_breaktable_registry(ramp_registry());
        rec.aslo = 1.0;
        rec.put_field(
            "LINR",
            EpicsValue::Short(crate::server::cvt_bpt::LINR_FIRST_USER_TABLE),
        )
        .unwrap();
        rec.val = 1000.0; // past the table's high end (30)
        rec.process().unwrap();
        let mut failed = CommonFields::default();
        rec.check_alarms(&mut failed);
        assert_eq!(failed.nsev, AlarmSeverity::Major);

        rec.closed_loop_dol_read_failed();
        rec.process().unwrap();
        let mut next = CommonFields::default();
        rec.check_alarms(&mut next);
        assert_eq!(next.nsev, AlarmSeverity::NoAlarm);
    }
}
