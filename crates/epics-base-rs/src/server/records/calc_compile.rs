//! Single owner of "a put landed on a CALC-class field (`CALC`, `OCAL`) →
//! compile it → apply the record type's C disposition".
//!
//! C runs the compile from `special()` (`SPC_CALC`, or the field-index switch
//! in the synApps records), i.e. *after* `dbPut` has already stored the new
//! string. Two dispositions hang off that one hook, and they are not the same:
//!
//! - **calcRecord** (`calcRecord.c:139-155`): a `postfix()` failure is returned
//!   to the caller as `S_db_badField`. `dbPut` then skips the field's monitor
//!   post (`dbAccess.c:1399-1405` — `if (status) goto done`) and `dbPutField`
//!   skips the `pp(TRUE)` process, so the client's write FAILS
//!   (rsrv `write_action` → `ECA_PUTFAIL`). The uncompilable string stays
//!   stored and `RPCL` is left as an empty program.
//! - **calcoutRecord** (`calcoutRecord.c:326-345`), **sCalcoutRecord**
//!   (`sCalcoutRecord.c:462-480`) and **aCalcoutRecord**
//!   (`aCalcoutRecord.c:469-491`): the `postfix()` *return value* is stored in
//!   the `DBF_LONG` `CLCV`/`OCLV` field, `DBE_VALUE` is posted for it, and
//!   `special()` returns 0 — the put SUCCEEDS.
//!
//! Both dispositions consume the same two things: the compiled program and
//! `postfix()`'s return status. That status is **0 on success and -1 on
//! failure** (`postfix.c:239,507`; `sCalcPostfix.c:430,873-881`;
//! `aCalcPostfix.c:437,801-809`) — never the `CALC_ERR_*` code, which only
//! reaches the errlog line. So `caget calcout.CLCV` on a C IOC reads back 0 or
//! -1, and this module is what makes both records agree on that.
//!
//! The three engines differ on the empty expression, and the difference is
//! wire-visible: base `postfix("")` is `CALC_ERR_NULL_ARG` → -1
//! (`postfix.c:235-240`), while `sCalcPostfix("")` / `aCalcPostfix("")` return
//! 0 with an empty program (`sCalcPostfix.c:432-434`, `aCalcPostfix.c:439-441`).
//! They do NOT differ on what that program then does: it fails every evaluation
//! (see [`CompiledExpr::empty`](crate::calc::CompiledExpr::empty)).
//!
//! # Invariant
//!
//! **A CALC-class field always owns a program.** Success, empty and failure all
//! produce one — C never leaves the `RPCL` buffer absent, it writes
//! `END_EXPRESSION` into it on every failure path. So no caller may ask whether
//! a program is present; a broken CALC is not "nothing to run", it is
//! "something that always fails", and that is precisely how C makes it alarm on
//! every process instead of only at compile time.

use crate::calc::{CalcError, CompiledExpr, ExprKind, Rpcl, calc_error_str};
use crate::server::recgbl::{PutReport, ReportTail, ReportText};
use crate::types::PvString;

/// C `postfix()` success status.
pub(crate) const POSTFIX_OK: i32 = 0;
/// C `postfix()` failure status — what lands in `CLCV`/`OCLV`.
pub(crate) const POSTFIX_ERR: i32 = -1;

/// What a CALC-class compile reports beside the program it left in the
/// record's `RPCL`/`ORPC`.
pub(crate) struct CalcCompile {
    /// C `postfix()`'s return value: [`POSTFIX_OK`] or [`POSTFIX_ERR`].
    pub status: i32,
    /// The `CALC_ERR_*` condition `postfix()` reports through its
    /// `short *perror` out-parameter. Distinct from `status`, which is only
    /// 0/-1: this is what `calcErrorStr` turns into the record's own errlog
    /// line, and it never reaches `CLCV`. Private, and read only through
    /// [`CalcCompile::error_str`], so no caller can pair it with the wrong
    /// `status`.
    error: Option<CalcError>,
}

impl CalcCompile {
    /// C `postfix(pinfix, prec->rpcl, &error_number)`: the program lands in the
    /// record's own buffer, and a failure is C's `bad:` label —
    /// `*pdest = END_EXPRESSION; return -1;`. `postfix()` prints nothing; the
    /// record that called it reports. C sizes the buffer so no infix its field
    /// holds compiles past it; a program that does not fit is a failed compile
    /// here.
    fn place<const N: usize>(
        compiled: Result<CompiledExpr, CalcError>,
        rpcl: &mut Rpcl<N>,
    ) -> Self {
        match compiled.and_then(|program| rpcl.set(&program)) {
            Ok(()) => Self {
                status: POSTFIX_OK,
                error: None,
            },
            Err(e) => {
                *rpcl = Rpcl::empty();
                Self {
                    status: POSTFIX_ERR,
                    error: Some(e),
                }
            }
        }
    }

    /// C `calcErrorStr(error_number)` for a failed compile, `None` for one that
    /// succeeded — C `if (prec->clcv)` and the errlog line's `%s` in one ask,
    /// so a caller cannot test one and render the other.
    pub fn error_str(&self) -> Option<&'static str> {
        self.error
            .as_ref()
            .map(|e| calc_error_str(e.code()).unwrap_or("Unknown error"))
    }

    /// C's `short *perror` (`error_number`) for a failed compile, which
    /// scalcout prints raw on stdout (`sCalcoutRecord.c:294`, `:302`).
    pub fn error_number(&self) -> Option<i16> {
        self.error.as_ref().map(CalcError::code)
    }

    /// C `recGblRecordError(S_db_badField, prec, pmessage)` for a failed
    /// compile, the line every CALC-class record prints from `init_record`
    /// (`calcRecord.c:106`, `calcoutRecord.c:193`, `sCalcoutRecord.c:292`,
    /// `swaitRecord.c:305`). `pmessage` is each type's own C text.
    pub fn report_record_error(&self, name: &str, pmessage: &str) {
        if self.error.is_some() {
            // `S_db_badField` is `M_dbAccess|15`, positive, so C's
            // `errSymLookup` fills the slot (`dbAccessDefs.h:184`).
            crate::server::recgbl::rec_gbl_record_error("Illegal field value", name, pmessage);
        }
    }

    /// [`Self::report_in_expression`] as a `special()` makes it, under the
    /// put's hold: the [`PutReport`] the put's owner prints once the hold is
    /// down. calc and calcout (`calcRecord.c:145-151`,
    /// `calcoutRecord.c:50-66`) answer it from
    /// [`Record::take_put_report`](crate::server::record::Record::take_put_report).
    /// `None` for a compile that succeeded.
    pub fn put_report_in_expression(
        &self,
        pmessage: &'static str,
        field: &'static str,
        expr: &PvString,
    ) -> Option<PutReport> {
        self.error_str().map(|error| PutReport::RecordError {
            status: "Illegal field value",
            message: pmessage,
            then: Some(ReportTail::InExpression {
                field,
                error,
                expr: ReportText::new(&expr.as_str_lossy()),
            }),
        })
    }

    /// [`Self::report_record_error`], then the `calcErrorStr` line calc and
    /// calcout follow it with (`calcRecord.c:108-109`,
    /// `calcoutRecord.c:195-196`), naming `name.field` and its expression.
    pub fn report_in_expression(&self, name: &str, pmessage: &str, field: &str, expr: &PvString) {
        if let Some(why) = self.error_str() {
            self.report_record_error(name, pmessage);
            crate::runtime::log::errlog_vprintf(format_args!(
                "{name}.{field}: {why} in expression \"{expr}\"\n"
            ));
        }
    }
}

/// C base `postfix()` (`postfix.c`) — the numeric engine behind calc, calcout
/// and swait. An empty expression is `CALC_ERR_NULL_ARG`, status -1
/// (`crate::calc::compile_bytes` owns that rule).
pub(crate) fn postfix_into<const N: usize>(expr: &[u8], rpcl: &mut Rpcl<N>) -> CalcCompile {
    CalcCompile::place(crate::calc::compile_bytes(expr, ExprKind::Numeric), rpcl)
}

/// C `sCalcPostfix()` (`sCalcPostfix.c:410-434`) — the string engine behind
/// scalcout and transform. An empty expression is a valid empty program,
/// status 0, unlike base `postfix()`.
pub(crate) fn scalc_postfix_into<const N: usize>(expr: &[u8], rpcl: &mut Rpcl<N>) -> CalcCompile {
    CalcCompile::place(crate::calc::compile_bytes(expr, ExprKind::String), rpcl)
}

/// C `aCalcPostfix()` (`aCalcPostfix.c:410-441`) — the array engine behind
/// acalcout. An empty expression is a valid empty program, status 0.
pub(crate) fn acalc_postfix_into<const N: usize>(expr: &[u8], rpcl: &mut Rpcl<N>) -> CalcCompile {
    CalcCompile::place(crate::calc::compile_bytes(expr, ExprKind::Array), rpcl)
}
