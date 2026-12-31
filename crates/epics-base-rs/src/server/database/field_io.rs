use crate::error::{CaError, CaResult};
use crate::server::event_queue::PostBurst;
use crate::server::recgbl::PutReport;
use crate::server::record::record_instance::{LinkScanMove, ScanMove};
use crate::server::record::{
    AfterGate, NotifyWaitSet, PreparedCommonLink, PreparedLink, PutCallback, PutRefused,
    RecordCell, RecordInstance,
};
use crate::server::snapshot::Snapshot;
use crate::types::{EpicsValue, PvString, RecordName};

use super::{ChainPuts, InFrame, ProcStack, PvDatabase};

/// pvxs's `record._options.process` term (`ioc/iocsource.cpp:426-448`)
/// as the database sees it: how much processing an EXTERNAL client put
/// drives. The one enum behind both PVA sources and the QSRV group put,
/// so `True`/`False`/`Unset` are spelled once.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ProcessMode {
    /// pvxs `Unset` — process only when the record's own rules say so
    /// (C `dbPutField`'s `pp(TRUE)` + `SCAN=Passive` test).
    #[default]
    Passive,
    /// pvxs `True` — force a processing cycle after the write.
    Force,
    /// pvxs `False` — write the field and stop.
    Inhibit,
}

/// C `dbPutField`'s put-disable gate (`dbAccess.c:1255-1257`):
/// `precord->disp && paddr->pfield != &precord->disp` → `S_db_putDisabled`.
///
/// This is the FIRST gate an *external* put crosses. It precedes `dbPut` —
/// so it precedes the `SPC_NOMOD` rejection of PACT/LCNT/PUTF — and it
/// precedes the PROC-driven `dbProcess` (`dbAccess.c:1265-1277`), so
/// `caput REC.PROC 1` on a `DISP=1` record is refused, not force-processed.
///
/// A `dbPutField` entry crosses it through [`PvDatabase::check_put_field_entry`],
/// which refuses a record attribute first; the external client put
/// ([`PvDatabase::check_external_put_preconditions`]) asks it alone. Internal
/// puts (`put_pv`, link and processing writes — the `dbPut` analogue)
/// deliberately do not cross it.
fn check_put_disabled(
    instance: &crate::server::record::RecordInstance,
    field_upper: &str,
) -> CaResult<()> {
    if instance.common.disp != 0 && field_upper != "DISP" {
        return Err(CaError::PutDisabled(field_upper.to_string()));
    }
    Ok(())
}

impl PvDatabase {
    /// C `dbPutField`'s gates ahead of everything else it does
    /// (`dbAccess.c:1254-1258`): a record attribute, whose address carries
    /// `special == SPC_ATTRIBUTE` with or without `$`, is `S_db_noMod`; then
    /// [`check_put_disabled`]. The entry of every `dbPutField` analogue: the
    /// CA / `dbpf` body, a link-field put, a `DBR_PUT_ACKT`/`ACKS` put and a
    /// device's `dbPutField` from its hold.
    pub(crate) fn check_put_field_entry(
        &self,
        rec: &RecordCell,
        addr: crate::server::record::record_instance::FieldAddr,
        instance: &RecordInstance,
        field_upper: &str,
    ) -> CaResult<()> {
        // Every declared field has a desc, so only a name without one can be
        // an attribute.
        if addr.desc.is_none() && self.attribute_field_type(rec, field_upper).is_some() {
            return Err(CaError::ReadOnlyField(field_upper.to_string()));
        }
        check_put_disabled(instance, field_upper)
    }
}

/// C's `dbPut` no-modify gate — the put-side consumer of the SPC_NOMOD
/// declaration, and the refusal that also SPEAKS.
///
/// Two C rejections, both inside `dbPut` and therefore BELOW every put entry
/// point (`dbPutField` for CA/`dbpf`, `dbPutLink` for a record's OUT link,
/// `dbPutSpecial` for an internal one):
///
/// ```c
/// /* dbAccess.c:1330-1332 */
/// if (special == SPC_ATTRIBUTE) return S_db_noMod;
/// /* dbAccess.c:123-126, via dbPut -> dbPutSpecial(paddr, 0) */
/// if ((special == SPC_NOMOD) && (pass == 0)) return S_db_noMod;
/// ```
///
/// INVARIANT: a field declared `special(SPC_NOMOD)` (or `SPC_ATTRIBUTE`) MUST
/// NOT be modified by ANY runtime write, whatever route it arrives on — CA put,
/// `dbpf`, QSRV, an internal `put_pv`, or a record's OUT link. A record's own
/// `put_field` is NOT a gate: the hand-written array records write
/// NELM/FTVL/NORD there because the *load* path (`dbLoadRecords` →
/// `Record::put_field`) must set them — C likewise writes them through
/// `dbStaticLib`'s `dbPutString`, which never crosses `dbPut`.
///
/// The declaration itself lives in [`RecordInstance::is_no_mod`](crate::server::record::RecordInstance::is_no_mod), which C
/// exposes as `dbChannelSpecial(...) == SPC_NOMOD` and reads from TWO places:
/// this gate (`dbPut`, dbAccess.c:123-126) and `rsrvCheckPut`
/// (camessage.c:2540-2551), which feeds the CA ACCESS_RIGHTS write bit. This
/// function is the first consumer; `epics-ca-rs`'s `compute_access` is the
/// second.
///
/// The one thing that legitimately changes ACKS/ACKT is C's alarm
/// acknowledgement, and it does NOT come through here: `dbPut` dispatches on the
/// DBR *request type* (`DBR_PUT_ACKT`/`DBR_PUT_ACKS`, `dbAccess.c:1331-1335`)
/// ABOVE this gate, into [`RecordInstance::put_ackt`](crate::server::record::RecordInstance::put_ackt) /
/// [`RecordInstance::put_acks`](crate::server::record::RecordInstance::put_acks). The wire route for that is
/// [`PvDatabase::put_alarm_ack_from_ca`].
///
/// C's SPC_NOMOD arm is not a bare `return`: it reports before it returns.
///
/// ```c
/// /* dbAccess.c:122-127, dbPutSpecial(paddr, 0) */
/// if ((special == SPC_NOMOD) && (pass == 0)) {
///     status = S_db_noMod;
///     recGblDbaddrError(status, paddr, "dbPut");
///     return status;
/// }
/// ```
///
/// `errSymLookup(S_db_noMod)` is `"Attempt to modify noMod field"`
/// (`dbAccessDefs.h:179`), so the console line is exactly
/// `recGblDbaddrError: dbPut Attempt to modify noMod field PV: REC.FIELD` —
/// measured on softIoc @`R7.0.10` for `dbpf T:SUB.INAM` and `dbpf T:SEL.VAL`,
/// where stdout still shows the unchanged read-back and the refusal is
/// announced only here. A port that returns the status and says nothing loses
/// the whole report, because `dbpf` itself prints no diagnostic of its own.
///
/// INVARIANT: every SPC_NOMOD refusal is this `dbPut`-layer one and MUST
/// report this line (into the put's [`PutTail`], printed once the gate drops).
/// No layer above refuses SPC_NOMOD: pvxs `doPreProcessing`
/// ([`PvDatabase::check_external_put_preconditions`]) tests only DISP, so an
/// external client put is refused here, after the server's access check, and
/// a client put that writes nothing is not refused at all.
fn check_no_mod_in_db_put(
    instance: &crate::server::record::RecordInstance,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    tail: &mut PutTail,
) -> CaResult<()> {
    if instance.is_no_mod_at(field, at) {
        return Err(refuse_no_mod(field, tail));
    }
    Ok(())
}

/// The declared-field store of a body that can write a link's text: a
/// slotted link takes the parse its caller made before the hold.
fn put_declared(
    instance: &mut RecordInstance,
    field: &str,
    value: EpicsValue,
    link: &mut Option<PreparedLink>,
) -> CaResult<()> {
    match link.take() {
        Some(link) => instance.put_link_field(link, value),
        None => instance.put_declared_field(field, value),
    }
}

/// The refusal half of [`check_no_mod_in_db_put`], out of line for
/// [`refuse_link_field`]'s reason.
#[cold]
#[inline(never)]
fn refuse_no_mod(field: &str, tail: &mut PutTail) -> CaError {
    tail.report(PutReport::DbaddrError {
        status: "Attempt to modify noMod field",
        message: "dbPut",
    });
    CaError::ReadOnlyField(field.to_string())
}

/// [`check_no_mod_in_db_put`] for a `dbPutField` body, which hands a link
/// field to `dbPutFieldLink`: there C refuses a device without `dsxt` first,
/// and a NOMOD link is removed before it is refused, both under the hold
/// ([`gate_link`]). Any other field enters `dbPut`, whose
/// [`check_not_noaccess`] comes first.
fn check_no_mod_in_db_put_field(
    instance: &crate::server::record::RecordInstance,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    value: &EpicsValue,
    tail: &mut PutTail,
) -> CaResult<()> {
    check_not_noaccess(field, at, value, tail)?;
    if instance.refuses_link_put_under_hold(field) {
        return Ok(());
    }
    check_no_mod_in_db_put(instance, field, at, tail)
}

/// C `dbPut`'s `DBF_NOACCESS` refusal, the other half of `field_type >
/// DBF_DEVICE` → `S_db_badDbrtype` (`dbAccess.c:1340-1347`). `dbPutField`
/// hands only a link field to `dbPutFieldLink` (`:1261-1262`), so this field
/// reaches the gate from every put entry, and ahead of the `SPC_NOMOD` every
/// such field also carries.
fn check_not_noaccess(
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    value: &EpicsValue,
    tail: &mut PutTail,
) -> CaResult<()> {
    if at.noaccess() {
        return Err(refuse_noaccess(field, value, tail));
    }
    Ok(())
}

/// The refusal half of [`check_not_noaccess`], out of line for
/// [`refuse_link_field`]'s reason.
#[cold]
#[inline(never)]
fn refuse_noaccess(field: &str, value: &EpicsValue, tail: &mut PutTail) -> CaError {
    tail.report(PutReport::BadDbrtype {
        dbr: value.dbr_code(),
        field_type: crate::types::DbfCode::NoAccess,
    });
    CaError::BadDbrType(format!("dbPut: {field} is DBF_NOACCESS"))
}

/// C `dbPut`'s link-field refusal (`field_type > DBF_DEVICE` →
/// `S_db_badDbrtype`, `dbAccess.c:1340-1347`): only `dbPutField` may change a
/// DBF_INLINK/OUTLINK/FWDLINK field — it routes them through `dbPutFieldLink`
/// (`dbAccess.c:1261-1262`) — so every `dbPut`-analogue body refuses them
/// before converting anything. This is what stops a record's DB OUT link
/// (`dbPutLink` → `dbDbPutValue` → `dbPut`) from silently rewiring another
/// record's link field on every process. The port's `dbPutField` analogue is
/// the `put_record_field_from_ca` family, whose ordinary write path re-parses
/// the link (`RecordInstance::put_common_field`'s INP/OUT/FLNK arms);
/// `put_pv_no_process` is `dbPutField` without its process, so it stays
/// link-writable.
///
/// Runs ahead of [`check_no_mod_in_db_put`]: C reaches `SPC_NOMOD` only in
/// `dbPutSpecial(paddr, 0)` (`:1349-1350`, `:123-126`), after this gate, so a
/// read-only link field (aSub `SUBL`) answers this refusal and its print, not
/// the no-mod one.
///
/// `field` must already be upper-cased.
fn check_not_link_field(
    field: &str,
    desc: Option<&'static crate::server::record::FieldDesc>,
    value: &EpicsValue,
    tail: &mut PutTail,
) -> CaResult<()> {
    match desc {
        Some(desc) if crate::types::link_class_of(desc).is_some() => {
            Err(refuse_link_field(field, desc, value, tail))
        }
        _ => Ok(()),
    }
}

/// The refusal half of [`check_not_link_field`], out of line so the `dbPut`
/// bodies that inline the check keep their inlining budget.
#[cold]
#[inline(never)]
fn refuse_link_field(
    field: &str,
    desc: &crate::server::record::FieldDesc,
    value: &EpicsValue,
    tail: &mut PutTail,
) -> CaError {
    tail.report(PutReport::BadDbrtype {
        dbr: value.dbr_code(),
        field_type: desc.declared_dbf,
    });
    CaError::BadDbrType(format!(
        "dbPut: {field} is a link field; only dbPutField changes link fields"
    ))
}

/// C `dbPutFieldLink`'s parse-and-type gate (`dbAccess.c:1098-1135`) — the
/// half of `dbPutField` that only a link field reaches.
///
/// `dbPutField` routes on the DECLARED DBF class and on nothing else: `if
/// (dbfType >= DBF_INLINK && dbfType <= DBF_FWDLINK) return
/// dbPutFieldLink(...)` (`dbAccess.c:1259-1260`). `dbPutFieldLink` then parses
/// the text (`dbParseLink`, `:1098`) and holds it to `dbCanSetLink` (`:1131`)
/// against the device support the record's CURRENT `DTYP` binds — only `INP`
/// and `OUT` have one, so every other link field is held to `CONSTANT`, which
/// `dbCanSetLink` treats as interchangeable with `PV_LINK` and `JSON_LINK`
/// (`dbStaticLib.c:2408-2416`). A mismatch is `S_dbLib_badField`: the field
/// keeps the text it had, the record is not touched, and NOTHING is printed —
/// the refusal reaches the caller only as the put's status.
///
/// The port ran this rule from `put_common_field`'s `INP` and `OUT` arms, and
/// a pair of arms is a name list: `SDIS`, `TSEL`, `FLNK`, `SIML`, `SIOL`,
/// `calc.INPA`, `ao.DOL` and `fanout.LNK1` all stored what C refuses, through
/// `dbpf` and through CA alike. Keyed on the class here, beside
/// [`check_not_link_field`], both `dbPutField`-analogue bodies take the rule
/// from one owner and a link field the generator adds is covered the day it is
/// declared rather than the day someone remembers it.
///
/// Runs ABOVE [`check_no_mod_in_db_put`], because C's link route leaves `dbPutField`
/// before `dbPut` is called at all (`dbAccess.c:1259` vs `:1262`) and the
/// `SPC_NOMOD` refusal a link field can still take arrives later, from
/// `dbPutSpecial(paddr, 0)` at `dbAccess.c:1174`. `aSub.SUBL` is the one field
/// in the vendored population where that order is visible — `DBF_INLINK` and
/// `special(SPC_NOMOD)` both (`aSubRecord.dbd.pod:148-153`), pinned by
/// `asub_subl_is_the_only_read_only_link_field` — and it is visible as the
/// STATUS: C answers `S_dbLib_badField` to `dbpf ASUB.SUBL "@instio p"`, where
/// a no-mod-first order would answer `S_db_noMod`. A type-valid text on the
/// same field reaches the no-mod gate and is refused there, as in C.
///
/// Takes the record's DECLARATION pair rather than the instance, because that
/// is the whole of C's input here — `dbPutFieldLink` reads `paddr->precord`
/// only for its `DTYP`-bound `devSup` — and because a rule stated over
/// `(record_type, dtyp)` can be swept over every type the generator emits
/// without instantiating any of them, which is what
/// `every_declared_link_class_field_is_gated_by_class` does.
///
/// Returns the value to STORE rather than a bare verdict, because in C the
/// text the gate parses and the text the field ends up holding are the same
/// buffer — `dbParseLink` and `dbSetLink` both read `pstring`
/// (`dbAccess.c:1098`, `:1176`). Answering only "may this proceed?" and
/// letting the store path re-derive its own text is what let a
/// `DBR_CHAR` NUL — C's way of spelling "clear this link" — land as the
/// literal `"0"`. `None` means `field` is not a link field and the caller's
/// own value stands.
///
/// `dtyp` is the record's `DTYP` text, empty when the `.db` never spelled it;
/// `field` must already be upper-cased. `links` is the database's `linkList`,
/// which `dbParseLink` asks before `dbCanSetLink` runs.
pub(super) fn check_link_put(
    links: &crate::server::record::LinkList,
    record_type: &str,
    dtyp: &str,
    field: &str,
    value: &EpicsValue,
) -> CaResult<Option<EpicsValue>> {
    let Some(text) = link_put_text(record_type, field, value)? else {
        return Ok(None);
    };
    check_link_text(links, record_type, dtyp, field, text)
}

/// [`check_link_put`] for a put whose text [`PvDatabase::link_put`]
/// read before the gate: only `dbCanSetLink`, which reads DTYP under the
/// lock (`dbAccess.c:1128-1135`), is left for the hold.
fn check_parsed_link_put(
    links: &crate::server::record::LinkList,
    record_type: &str,
    dtyp: &str,
    field: &str,
    value: &EpicsValue,
    text: Option<PvString>,
) -> CaResult<Option<EpicsValue>> {
    let Some(text) = text else {
        // `link_put` read the same value by the same switch, so a link put
        // left unparsed is one the switch refuses.
        let derived = check_link_put(links, record_type, dtyp, field, value)?;
        debug_assert!(
            derived.is_none(),
            "{field}: a link put reached its hold unparsed"
        );
        return match derived {
            Some(_) => Err(CaError::BadField(format!("{field}: link text not parsed"))),
            None => Ok(None),
        };
    };
    check_link_text(links, record_type, dtyp, field, text)
}

/// The link put's `text` held to `dbParseLink`'s JSON link lookup in `links`,
/// then to `dbCanSetLink`.
fn check_link_text(
    links: &crate::server::record::LinkList,
    record_type: &str,
    dtyp: &str,
    field: &str,
    text: PvString,
) -> CaResult<Option<EpicsValue>> {
    check_json_link_lookup(links, record_type, field, &text)?;
    crate::server::record::check_link_assignment(record_type, Some(dtyp), field, &text)?;
    Ok(Some(EpicsValue::String(text)))
}

/// `dbParseLink`'s JSON link lookup of the link put's `text` in `links`.
fn check_json_link_lookup(
    links: &crate::server::record::LinkList,
    record_type: &str,
    field: &str,
    text: &PvString,
) -> CaResult<()> {
    if let Some(class) = crate::types::dbf_link_class(record_type, field) {
        crate::server::record::check_json_link_text_in(
            &text.as_str_lossy(),
            crate::server::record::LinkFieldType::for_class(class),
            crate::server::record::LinkLookup::Database(links),
        )?;
    }
    Ok(())
}

/// C `dbPutFieldLink`'s request-type switch (`dbAccess.c:1087-1099`): the
/// text a put of `value` writes into link field `field`, or `None` when
/// `field` is not a link field. Reads only the record type, the field and the
/// value, so it runs before the gate.
fn link_put_text(record_type: &str, field: &str, value: &EpicsValue) -> CaResult<Option<PvString>> {
    let Some(_) = crate::types::dbf_link_class(record_type, field) else {
        return Ok(None);
    };
    // C's request-type switch (`dbAccess.c:1084-1096`), which is the whole of
    // what a link field accepts: `DBR_STRING`, or a `DBR_CHAR`/`DBR_UCHAR`
    // buffer whose LAST element is the NUL — `pstring[nRequest - 1] != '\0'`
    // is `S_db_badDbrtype`, and so is every other request type. Measured
    // against softIoc R7.0.10 on SDIS, INPA, OUT and LNK1: a `DBR_DOUBLE`,
    // `DBR_LONG`, `DBR_SHORT` or `DBR_ENUM` put fails the channel write and
    // leaves the link alone, where the same put to a plain `DBF_STRING` field
    // (`DESC`) is converted and stored.
    let bad_type = || {
        CaError::BadDbrType(format!(
            "dbPutFieldLink: {field} takes a string or a NUL-terminated char array"
        ))
    };
    // `S_db_onlyOne` ("Illegal number of elements"). Both it and
    // `S_db_badDbrtype` answer a CA client with ECA_PUTFAIL, so the two are
    // distinguishable only in the message an internal caller (`dbpf`, a group
    // put, autosave restore) reads back.
    let only_one = || {
        CaError::BadDbrType(format!(
            "dbPutFieldLink: {field} takes exactly one string (S_db_onlyOne)"
        ))
    };
    let text = match value {
        EpicsValue::String(s) => s.clone(),
        // `DBR_STRING` takes `nRequest == 1` and nothing else: any other count
        // is `S_db_onlyOne`, because C reads only `pstring` and a caller asking
        // to write several strings into one link is asking for something the
        // field cannot express.
        EpicsValue::StringArray(v) => {
            if v.len() != 1 {
                return Err(only_one());
            }
            v[0].clone()
        }
        // `nRequest == 1`, so the one byte IS `pstring[nRequest - 1]` and must
        // be the terminator; the link text is then empty, which is how a CA
        // client clears a link with a single NUL.
        EpicsValue::Char(b) | EpicsValue::UChar(b) => {
            if *b != 0 {
                return Err(bad_type());
            }
            PvString::new()
        }
        EpicsValue::CharArray(b) | EpicsValue::UCharArray(b) => {
            // `nRequest == 0` is spelled the same as one NUL byte: no bytes to
            // terminate, and the link text is empty. Indexing
            // `pstring[nRequest - 1]` on an empty buffer is what C read before
            // the gate, so the zero case has to be answered ahead of it.
            if b.is_empty() {
                PvString::new()
            } else {
                if b.last() != Some(&0) {
                    return Err(bad_type());
                }
                let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
                PvString::from(&b[..end])
            }
        }
        _ => return Err(bad_type()),
    };
    Ok(Some(text))
}

/// What a put writes into the DBF link field `field`, read once before its
/// gate: the gate locks the record `link` reaches, the body stores `text`.
struct LinkPut<'f> {
    field: std::borrow::Cow<'f, str>,
    text: PvString,
    link: crate::server::record::ParsedLink,
}

/// The parses of a link-field put, made before its gate as C `dbPutFieldLink`
/// parses (`dbAccess.c:1101`) and picks the new dset ahead of
/// `dbScanLockMany` (`:1123`). The body swaps them in under the hold and
/// leaves the replaced ones here, so they drop once the gate is down.
#[derive(Default)]
pub(crate) struct LinkPutParses {
    text: Option<PvString>,
    link: Option<PreparedLink>,
    common: Option<PreparedCommonLink>,
}

/// Does an *external* put to `field` drive a processing cycle on this record?
///
/// C `dbPutField` (`dbAccess.c:1263-1268`) and pvxs `IOCSource::
/// doPostProcessing` (`iocsource.cpp:397-403`) ask the same question with the
/// same terms as C `processNotifyCommon` (dbNotify.c:243-246): the `PROC` field
/// always, else a `pp(TRUE)` field on a Passive record. (`dbrType <
/// DBR_PUT_ACKT` is subsumed: the alarm-ack fields are not `pp(TRUE)`.) A caller
/// that FORCES processing (`record._options.process=true`) does not consult this
/// at all — force is the caller's own term, not the record's.
///
/// `PROC` and `UDF` are the ONLY two `dbCommon` `pp(TRUE)` fields
/// (`dbCommon.dbd.pod`: PROC line 243, UDF line 552); every other `pp(TRUE)`
/// field is declared per record TYPE and reached through
/// [`Record::processes_after_put`](crate::server::record::Record::processes_after_put). Because the two `dbCommon` fields are NOT in
/// any type's `process_passive_fields()` table, they are named here directly:
/// `PROC` unconditionally (force-process on any SCAN), `UDF` on the Passive
/// branch (an ordinary `pp` field, so it processes only when `SCAN == 0`, unlike
/// PROC). Both `dbCommon` `pp(TRUE)` fields are thus handled at this one owner
/// gate, uniformly for every record type. A put to UDF is accepted+stored by
/// `put_common_field`; this gate only adds the process cycle, after which the
/// record recomputes alarms → NO_ALARM (C ends STAT/SEVR=NO_ALARM likewise).
///
/// Single owner of the rule: the single-record put route
/// ([`PvDatabase::put_record_field_from_ca`]) tests it while it already holds
/// the instance, and the QSRV group PUT — whose C twin is `doPostProcessing` —
/// reaches it through [`PvDatabase::put_drives_processing`]. Neither can drift
/// from C or from the other.
///
/// `field` must already be upper-cased.
pub(crate) fn put_drives_processing_of(
    rec: &crate::server::record::RecordCell,
    instance: &crate::server::record::RecordInstance,
    field: &str,
) -> bool {
    field == "PROC"
        || (instance.common.scan == crate::server::record::ScanType::Passive
            && (field == "UDF"
                || instance
                    .record
                    .processes_after_put(field, rec.rdes().is_pp(field))))
}

/// Drain the record's per-cycle post marks ([`Record::take_cycle_posted_fields`](crate::server::record::Record::take_cycle_posted_fields))
/// into monitor posts — the put-path counterpart of the `db_post_events` calls a
/// C `special()` makes by hand. Its callers are the two after-pass owners,
/// [`special_after_put`] and [`put_common`], and the link read that lands in
/// a record field. Only a type whose `cycle_hooks` says `WRITE_POSTED` or
/// `HAND_POSTED` is asked.
#[inline(always)]
pub(crate) fn emit_cycle_posts(instance: &mut crate::server::record::RecordInstance) {
    emit_cycle_posts_in(instance, &mut PostBurst::new());
}

/// [`emit_cycle_posts`] into the put's `burst`.
#[inline(always)]
fn emit_cycle_posts_in(instance: &mut RecordInstance, burst: &mut PostBurst) {
    use crate::server::record::CycleHooks;
    // The gate stays in every put body; the drain is out of line so a type
    // with nothing to post pays no call.
    if instance
        .cycle_hooks()
        .has(CycleHooks::WRITE_POSTED.union(CycleHooks::HAND_POSTED))
    {
        drain_cycle_posts(instance, burst);
    }
}

#[inline(never)]
fn drain_cycle_posts(instance: &mut RecordInstance, burst: &mut PostBurst) {
    loop {
        let marks = instance.record.take_cycle_posted_fields();
        post_cycle_marks_in(instance, marks, burst);
        if !instance.record.cycle_posts_remain() {
            break;
        }
    }
    while let Some((sf, mask, value)) = instance.record.take_cycle_posted_value() {
        let Some(desc) = crate::server::record::field_at(
            crate::server::record::FieldDeclaration::field_list(&*instance.record),
            sf,
        ) else {
            continue;
        };
        instance.notify_field_value_in(burst, desc, mask, value);
    }
}

/// Post `marks` as [`drain_cycle_posts`] does, committing the alarm at the
/// first `Reset*` entry.
pub(crate) fn post_cycle_marks(
    instance: &mut RecordInstance,
    marks: crate::server::record::CycleMarks,
) {
    post_cycle_marks_in(instance, marks, &mut PostBurst::new());
}

/// [`post_cycle_marks`] into the put's `burst`.
fn post_cycle_marks_in(
    instance: &mut RecordInstance,
    marks: crate::server::record::CycleMarks,
    burst: &mut PostBurst,
) {
    use crate::server::record::{CyclePostMask, EventMask};
    // The alarm a `monitor()` run from `special()` committed, once per put.
    let mut reset_alarm = None;
    for (sf, cycle_mask) in marks {
        let mask = match cycle_mask {
            // No `monitor_mask` exists on a put path (no alarm transition is
            // being resolved), so each `Monitor*` variant reduces to its
            // literal bits.
            CyclePostMask::Value | CyclePostMask::MonitorValue => EventMask::VALUE,
            CyclePostMask::MonitorLog => EventMask::LOG,
            CyclePostMask::ValueLog | CyclePostMask::MonitorValueLog => {
                EventMask::VALUE | EventMask::LOG
            }
            CyclePostMask::ResetValueLog
            | CyclePostMask::ResetValueLogOnAlarm
            | CyclePostMask::ResetAlarm => {
                let alarm =
                    *reset_alarm.get_or_insert_with(|| commit_special_reset_alarm(instance, burst));
                match cycle_mask {
                    CyclePostMask::ResetValueLog => alarm | EventMask::VALUE | EventMask::LOG,
                    _ if alarm.is_empty() => continue,
                    CyclePostMask::ResetAlarm => alarm,
                    _ => alarm | EventMask::VALUE | EventMask::LOG,
                }
            }
        };
        let Some(desc) = crate::server::record::field_at(
            crate::server::record::FieldDeclaration::field_list(&*instance.record),
            sf,
        ) else {
            continue;
        };
        instance.notify_field_in(burst, desc.name, mask);
    }
}

/// The registry half of a SNAM `special()` — C `subRecord.c::special`
/// (`:170-194`) and `aSubRecord.c::special` (`:552-578`), which resolve
/// `prec->snam` through `registryFunctionFind` and assign `prec->sadr`.
///
/// C runs it as `dbPutSpecial(paddr, 1)`, AFTER the field is stored
/// (`dbAccess.c:1350-1403`), so the name resolved is the STORED one:
/// `putStringString` truncates a DBF_STRING put to `field_size - 1` — 39 for
/// sub's `size(40)`, 40 for aSub's `size(41)` — and C looks up whatever
/// survived that. Resolving the value the caller handed in would bind a
/// routine whose name the record does not hold.
///
/// `sadr` takes the lookup result UNCONDITIONALLY, NULL included, and only then
/// does the status decide: a non-empty unregistered name is `S_db_BadSub`,
/// which `dbPut` adopts as the put's status (`if (status2) status = status2;`)
/// and whose `goto done` skips the UDF clear, the field's monitor post and — in
/// `dbPutField` — the process. The name stays stored either way.
///
/// INVARIANT: `RecordInstance::subroutine` is the registry resolution of the
/// record's current SNAM, C's `prec->sadr`. Three owners perform that
/// transition and nothing else under `src/` writes the field:
///
/// - `IocApp` (`ioc_app.rs`) and `IocBuilder` (`ioc_builder.rs`) at iocInit —
///   C's `init_record`, a different function running the same lookup.
/// - `apply_asub_dynamic_sub` (`processing.rs`) for aSub `LFLG=READ`, whose C
///   rule deliberately differs: `fetch_values` (`aSubRecord.c:262-266`) returns
///   `S_db_BadSub` BEFORE assigning `sadr`, so READ mode KEEPS the old routine
///   on an unregistered name. Routing it through this owner would clear it.
/// - this function, for every `dbPut` route, because [`special_after_put`] is
///   the one caller and every route goes through that.
///
/// `RecordInstance::new` initialises the field to `None`, which is the initial
/// state and not a transition. `put_pv_no_process` used to write SNAM while running NEITHER `special()` pass and so left the
/// binding stale; it reaches this owner through [`special_after_put`] like
/// every other put route. The remaining writers are `#[test]` fixtures binding
/// a routine without a registry.
fn snam_special_after_put(
    db: &PvDatabase,
    instance: &mut crate::server::record::RecordInstance,
    field: &str,
) -> CaResult<()> {
    if !instance.record.is_subroutine_name_field(field) {
        return Ok(());
    }
    let Some(EpicsValue::String(stored)) = instance.record.get_field(field) else {
        return Ok(());
    };
    let name = stored.as_str_lossy();
    if name.is_empty() {
        // aSub: `pfunc = 0` with no error, so `caput X.SNAM ""` unbinds and
        // succeeds (`aSubRecord.c:560-561`, stored at `:575`). sub's C returns
        // at `subRecord.c:182-186` — `epicsPrintf`, `pact = TRUE` — WITHOUT
        // reaching the `sadr` assignment, so the routine stays bound and the
        // park is what stops it running. `parks_pact()` is that distinction:
        // the record answering yes has just entered the parked state this put
        // created. Clearing there too would make `RecordInstance::subroutine`
        // mean either "nothing bound" or "a parked record's retained routine"
        // depending on the record type.
        if instance.record.parks_pact() {
            // The other half of that same C branch, and the reason a client
            // can see for the park: `epicsPrintf("%s.SNAM is empty\n",
            // prec->name)` (`subRecord.c:183`), which is `errlogPrintf`
            // (`errlog.h:90`) — the errlog, not stderr. It fires on EVERY put
            // that leaves SNAM empty, including empty -> empty, because pass 0
            // released the park before the store and this pass re-takes it.
            //
            // `parks_pact()` gates the line for the same reason it gates the
            // retained binding above: in C the print and `pact = TRUE` are one
            // block, and the only other record whose `special()` reaches an
            // empty subroutine name is aSub, which is silent AND park-free
            // (`aSubRecord.c:560-561`). A record that answers `parks_pact()`
            // therefore owes this line; `enter_pact()` in `special_after_put`
            // takes the park itself, on the same predicate, straight after.
            crate::runtime::log::errlog_vprintf(format_args!("{}.SNAM is empty\n", instance.name));
        } else {
            instance.subroutine = None;
        }
        return Ok(());
    }
    let resolved = db.find_subroutine_named(name.as_ref());
    let bad_sub = resolved.is_none();
    instance.subroutine = resolved;
    if bad_sub {
        return Err(CaError::BadField("SNAM: Subroutine not found".into()));
    }
    Ok(())
}

/// C `dbPutFieldLink`'s `dbChannelCreate` of a new PV link's target, made
/// before `dbScanLockMany` and so before this put's hold
/// (`dbAccess.c:1104-1107`). Only its errlog line is kept: locality is
/// decided where the port binds the link.
fn create_put_link_channel(
    db: &PvDatabase,
    link: Option<&PreparedLink>,
    common: Option<&PreparedCommonLink>,
) {
    use crate::server::record::{LinkProcessPolicy, ParsedLink};
    let parsed = link
        .map(PreparedLink::as_parsed)
        .or(common.map(PreparedCommonLink::as_parsed));
    if let Some(ParsedLink::Db(target)) = parsed
        && !matches!(
            target.policy,
            LinkProcessPolicy::ChannelProcess | LinkProcessPolicy::ChannelProcessPassive
        )
    {
        let _ = super::filters::db_channel_create(db, target.pvname());
    }
}

/// Print what this put's `add_record` refused, now that the hold is down.
fn report_add_record_refusal(link: &mut Option<PreparedCommonLink>, record_name: &[u8]) {
    if let Some(refusal) = link.as_mut().and_then(|l| l.add_record_refusal.take()) {
        refusal.report(&String::from_utf8_lossy(record_name));
    }
}

/// What one put's hold leaves for its owner to do once the gate is down: the
/// [`AfterGate`] work `special()` queued and the [`PutReport`] that stands in
/// for a print C makes under `dbScanLock`. Every put entry keeps one on its
/// frame, hands it to the body, and settles it through
/// `PvDatabase::settle_put`, the one place that runs the work and prints the
/// report. A put inside a process cycle has no gate to drop: it prints the
/// report in place ([`PvDatabase::emit_cycle_report`]) and discards the work.
#[derive(Default)]
pub(crate) struct PutTail {
    after: Option<AfterGate>,
    report: Option<PutReport>,
    /// The put's change of its link field, begun by [`gate_link`].
    link: Option<super::LinkChange>,
}

impl PutTail {
    /// Store the put's report. C's `dbPut` reports once (see [`PutReport`]),
    /// so a second one is a maker's bug.
    fn report(&mut self, report: PutReport) {
        debug_assert!(
            self.report.is_none(),
            "a second report in one put: {:?} then {report:?}",
            self.report
        );
        self.report = Some(report);
    }

    #[inline(always)]
    pub(crate) fn has_report(&self) -> bool {
        self.report.is_some()
    }
}

/// The write hold for a put carrying `link`. C reads DTYP under the record's
/// lock (`dbAccess.c:1128`), where the port prepared the new dset before this
/// hold; a DTYP that moved in between, or a device that came back, drops the
/// hold and rebuilds once, and a second move is refused under the hold before
/// anything moves.
fn hold_for_link<'r>(
    db: &PvDatabase,
    rec: &'r crate::server::record::RecordCell,
    link: &mut Option<PreparedCommonLink>,
) -> crate::server::record::RecordMut<'r> {
    let instance = rec.write();
    match link {
        Some(link) if link.device_moved(&instance) => {
            drop(instance);
            link.ask_add_record(db, rec);
            rec.write()
        }
        _ => instance,
    }
}

/// C `dbPutFieldLink`'s gates on a link-field put, in its order, run once
/// under the hold before `special(_, false)` and the store: for a device link
/// the `dsxt` refusal ([`RecordInstance::gate_device_link_put`]), for another
/// link `dbLinkIsDefined`; then the old link's `dbRemoveLink`, whatever the
/// text, which begins the put's [`LinkChange`](super::LinkChange)
/// ([`PvDatabase::change_link`]), kept in `tail` to finish once the
/// hold is down; and `dbPutSpecial(paddr, 0)`'s SPC_NOMOD, which leaves it
/// removed (`dbAccess.c:1149`, `:1168-1176`).
fn gate_link(
    db: &PvDatabase,
    instance: &mut RecordInstance,
    field: &str,
    changed: Option<&'static str>,
    link: &mut Option<PreparedCommonLink>,
    at: &crate::server::record::record_instance::PutAddr,
    tail: &mut PutTail,
) -> CaResult<()> {
    if let Some(link) = link.as_mut().filter(|l| instance.is_device_link(l.field())) {
        instance.gate_device_link_put(link)?;
        tail.link = Some(db.change_link(instance, link.field()));
        let refused = check_no_mod_in_db_put(instance, link.field(), at, tail);
        if refused.is_err() {
            instance.detach_device_link(link);
        }
        return refused;
    }
    let slot = instance.link_put_slot(field)?;
    if let Some(field) = changed {
        tail.link = Some(db.change_link(instance, field));
    }
    match slot {
        Some(_) => check_no_mod_in_db_put(instance, field, at, tail),
        None => Ok(()),
    }
}

/// The scan-list move a device-link put left
/// ([`RecordInstance::take_link_scan`]), settled and filed by the put on
/// every exit.
fn take_link_scan(instance: &mut RecordInstance, via: &mut PutVia<'_>) -> LinkScanMove {
    match via {
        PutVia::DbPutField {
            common: Some(link), ..
        } => instance.take_link_scan(link),
        _ => LinkScanMove::Done(crate::server::record::CommonFieldPutResult::NoChange),
    }
}

/// Move the work a `special(_, true)` left for after the gate into the put's
/// slot.
fn collect_after_gate(instance: &mut RecordInstance, tail: &mut PutTail) {
    if let Some(work) = instance.record.take_after_gate() {
        tail.after = Some(work);
    }
}

/// Move the report a `special(_, true)` made into the put's slot: always after
/// a refusal, and after an accepted put for a type that reports on one.
#[inline(always)]
fn collect_put_report(instance: &mut RecordInstance, refused: bool, tail: &mut PutTail) {
    use crate::server::record::CycleHooks;
    if refused || instance.cycle_hooks().has(CycleHooks::PUT_REPORT) {
        take_put_report(instance, tail);
    }
}

#[cold]
#[inline(never)]
fn take_put_report(instance: &mut RecordInstance, tail: &mut PutTail) {
    if let Some(report) = instance.record.take_put_report() {
        tail.report(report);
    }
}

/// [`RecordInstance::put_common_field_prepared`], whose `special(_, true)`
/// runs inside it, with the work and the posts that pass left, drained as
/// [`special_after_put`] drains them. `link` is the `dbCommon` link parse
/// made before the hold, and takes the old one back.
fn put_common(
    instance: &mut RecordInstance,
    field: &str,
    value: EpicsValue,
    link: &mut Option<PreparedCommonLink>,
    burst: &mut PostBurst,
    tail: &mut PutTail,
) -> CaResult<ScanMove> {
    let put = instance.put_common_field_prepared(field, value, link);
    collect_after_gate(instance, tail);
    collect_put_report(instance, put.is_err(), tail);
    emit_cycle_posts_in(instance, burst);
    put
}

/// C `dbPutSpecial(paddr, 1)` — the after-put `special()`, paired with the drain
/// of the link writes it queued ([`Record::take_special_actions`](crate::server::record::Record::take_special_actions)).
///
/// The pairing is the point: `special()` and its drain are ONE step, so a queued
/// action cannot survive the put that queued it — not even when `special()`
/// returns an error (C's `dbPut` `goto done`), because the drain happens before
/// the status is propagated. The caller executes `out` once the record lock is
/// released, ahead of the put-driven process cycle, which is where C runs it
/// (inside `dbPut`, before `dbPutField`'s `dbProcess`).
///
/// Every `dbPut` path in this module goes through here; nothing else may call
/// `Record::special(field, true)`.
///
/// It runs whether or not the store landed. C brackets it with
/// `/* Always do special processing if needed */` (`dbAccess.c:1398`) and
/// `if (status2) status = status2;` (`:1401-1402`), so on a refused store the
/// pass still runs and its status REPLACES the store's; `if (status) goto done`
/// (`:1404`) then skips the UDF clear and the field's monitor post. That is
/// also what keeps the pair balanced: [`special_before_put`] has already
/// latched OLDSIMM through `recGblSaveSimm`, and a store error returning
/// between the two would leave the latch with nothing to consume it.
///
/// Returns the scan move the after-put pass produced — a move only for the
/// SIMM↔SSCN swap below, which the caller settles and applies through
/// `update_scan_index` once the record lock is down.
fn special_after_put(
    db: &PvDatabase,
    instance: &mut RecordInstance,
    field: &str,
    out: &mut Vec<crate::server::record::ProcessAction>,
    burst: &mut PostBurst,
    tail: &mut PutTail,
) -> CaResult<ScanMove> {
    // C's `checkLink(prec)` inside `special()`: it needs the database, which
    // the record does not hold, so it runs here first.
    if instance.record.special_checks_links(field) {
        let name = instance.name.clone();
        db.link_check_held(name.as_bytes(), instance);
    }
    let mut status = instance.special(field, true);
    collect_after_gate(instance, tail);
    collect_put_report(instance, status.is_err(), tail);
    // The record's half above and the registry half here are ONE C function,
    // `special(paddr, 1)`, so they share the action drain, the error-path post
    // emission and the status. The record cannot do the lookup itself — the
    // function registry belongs to the database, not to the record.
    if status.is_ok() {
        status = snam_special_after_put(db, instance, field);
    }
    if status.is_ok() {
        status = linconv_special(instance, field, true, burst);
    }
    out.extend(instance.record.take_special_actions());
    // C's `prec->udf = FALSE` written from inside `special()` — histogram's
    // `clear_histogram` (`histogramRecord.c:361`) is the only one. Drained here
    // and unconditionally for the same reason the actions above are: C performs
    // the assignment before any status can divert `dbPut`.
    if instance.record.take_udf_clear() {
        instance.common.udf = 0;
    }
    // sscan's `psscan->scan = 0` (`sscanRecord.c:1571`): the field alone,
    // with the scan list left as it was — see `Record::take_scan_store`.
    if let Some(scan) = instance.record.take_scan_store() {
        instance.common.scan = scan;
    }
    // The posts `special()` made are drained here, on every `dbPut` route and
    // whatever the status, for the same reason its actions are: C's `special()`
    // calls `db_post_events` itself, before `dbPut`'s own field post
    // (`dbAccess.c:1398` vs `:1408`) and before a nonzero return — aCalcout's
    // NUSE arm posts the clamped value and only then `return (-1)`
    // (`aCalcoutRecord.c:495-499`), and `goto done` skips only dbPut's post.
    emit_cycle_posts_in(instance, burst);
    if let Err(err) = status {
        instance.post_put_link_status_in(burst);
        return Err(err);
    }

    // C `special()`'s CONSTANT-link re-seed (`calcoutRecord.c:373-378`,
    // `sCalcoutRecord.c:513-518`, `aCalcoutRecord.c:533-538`,
    // `transformRecord.c:715-723` — the four records whose C `special()` calls
    // `recGblInitConstantLink`): a put that leaves an input link constant
    // re-runs the load into that input's value field and posts it. C's own load
    // is dead: `dbPutFieldLink` clears the lset (`dbAccess.c:1170`) and calls
    // `special(1)` (`:1181`) before `dbAddLink` sets the new one (`:1206-1208`),
    // so `dbLoadLink` returns `S_db_noLSET` (`dbLink.c:236-239`) and only the
    // post runs. That C defect is not copied: without the load a
    // constant link is load-once dead state — the link layer delivers nothing
    // for a constant at process time, so `caput CO.INPB 7` would store the text
    // and leave `B` at its `.db` value forever.
    //
    // The record only DECLARES the pairs (`special_reseed_input_links`); the
    // load and C's guard on it are the shared `reseed_constant_input_link`
    // owner, over the init seed's load. Records whose C `special()` does not
    // re-seed (calc, sub, sel, aSub, swait, …) declare nothing and are
    // untouched.
    if instance
        .record
        .special_reseed_input_links()
        .iter()
        .any(|(link, _)| *link == field)
    {
        // The put funnel has already installed the link parsed before the
        // hold; a refcount, not a parse.
        let link = std::sync::Arc::clone(instance.record_link(field));
        if let Some(value_field) =
            crate::server::record::reseed_constant_input_link(&mut *instance.record, field, &link)
        {
            // The mask is the C call site's, and they disagree — calcout posts
            // a literal DBE_VALUE, transform DBE_VALUE|DBE_LOG. The record
            // carries it.
            let mask = instance.record.special_reseed_post_mask();
            instance.notify_field_in(burst, value_field, mask);
        }
    }
    // After the re-seed's value post, as C's `special()` posts them
    // (`sCalcoutRecord.c:516`, `:569`).
    instance.post_put_link_status_in(burst);

    // C `special(SPC_MOD)` pass 1 on SIMM (`longinRecord.c:171-177` and the
    // identical arm in all 21 SSCN-bearing records):
    //   `recGblCheckSimm((dbCommon *)prec, &prec->sscn, prec->oldsimm, prec->simm);`
    // Paired with `special_before_put`'s pass 0 (`recGblSaveSimm`), and gated
    // per record type by `Record::uses_recgbl_simm_helpers`.
    // C `subRecord.c::special` pass 1 (`:189-193`): the value is stored, so ask
    // again — an SNAM that is still empty re-parks PACT, a real one leaves the
    // record released by `special_before_put`. Only `enter_pact` here; C's pass 1
    // never clears PACT, and neither may this.
    if pact_park_field(&*instance.record, field) && instance.record.parks_pact() {
        instance.enter_pact();
    }

    Ok(if field == "SIMM" {
        instance.rec_gbl_check_simm()
    } else {
        ScanMove::Done(crate::server::record::CommonFieldPutResult::NoChange)
    })
}

/// The dset half of ai/ao `special(SPC_LINCONV)` (`aiRecord.c:187-198`,
/// `aoRecord.c:254-265`), run on both passes like the record half: while LINR
/// is LINEAR and the dset fills `special_linconv`, EOFF is rebased to EGUL, the
/// dset recomputes ESLO/EOFF, and each one that moved is posted.
fn linconv_special(
    instance: &mut RecordInstance,
    field: &str,
    after: bool,
    burst: &mut PostBurst,
) -> CaResult<()> {
    use crate::server::recgbl::EventMask;
    use crate::server::record::{Special, declared_field};
    const MENU_CONVERT_LINEAR: i16 = 2;

    if declared_field(instance.record.record_type(), field)
        .is_none_or(|desc| desc.special != Special::LinConv)
    {
        return Ok(());
    }
    let linear = matches!(
        instance.record.get_field("LINR"),
        Some(EpicsValue::Short(MENU_CONVERT_LINEAR))
    );
    // a put to LINR may be the one that makes it LINEAR
    if (linear || field == "LINR")
        && let Some(to) = instance.device.lent()
        && crate::server::record::dev_sup_of(
            instance.record.record_type(),
            instance.common.dtyp.as_str(),
        )
        .is_some_and(|row| row.has_special_linconv())
    {
        return Err(CaError::SpecialRefused {
            field: field.to_string(),
            status: to.refusal(),
        });
    }
    if !linear {
        return Ok(());
    }
    let Some(device) = instance
        .device
        .here_mut()
        .filter(|d| d.has_special_linconv())
    else {
        return Ok(());
    };
    let record = &mut *instance.record;
    let read = |record: &dyn crate::server::record::Record, f: &str| {
        record.get_field(f).and_then(|v| v.to_f64())
    };
    let old = [read(record, "EOFF"), read(record, "ESLO")];
    if let Some(egul) = read(record, "EGUL") {
        record.put_field("EOFF", EpicsValue::Double(egul))?;
    }
    let status = device.special_linconv(record, after);
    let moved = [
        read(record, "EOFF") != old[0],
        read(record, "ESLO") != old[1],
    ];
    for (f, moved) in ["EOFF", "ESLO"].into_iter().zip(moved) {
        if moved {
            instance.notify_field_in(burst, f, EventMask::VALUE | EventMask::LOG);
        }
    }
    status
}

/// C `dbPutSpecial(paddr, 0)` — the before-put pass, run while the record lock
/// is held and BEFORE the field's new value is stored.
///
/// The only `SPC_MOD` field in the record framework whose pass-0 does work is
/// SIMM: `recGblSaveSimm` latches the outgoing simulation mode into OLDSIMM so
/// the after-put pass can see the transition. Paired with
/// [`special_after_put`]; every `dbPut` path in this module calls both.
///
/// The other pass-0 body is `subRecord.c::special`'s park release:
/// `if (prec->snam[0] == 0 && prec->pact) { prec->pact = FALSE; prec->rpro =
/// FALSE; }` (`subRecord.c:175-178`) — the record is parked exactly while it
/// cannot process, so the store about to happen gets a clean slate and
/// [`special_after_put`] re-takes the park if the NEW value still leaves the
/// record unable to run. The record cannot reach PACT, so it answers
/// [`Record::parks_pact`](crate::server::record::Record::parks_pact) and this performs the transition.
///
/// The release returns NOTHING to the caller, deliberately. C's `special` here
/// is the two stores and no more — it does not call `dbNotifyCompletion`, and
/// nothing else on a `dbPut` path does either. `restartCheck` has six call sites
/// in `dbNotify.c`, and none is reachable from a put body: `:461` and `:465` are
/// `dbNotifyCompletion`, the cycle tail; `:430` and `:434` are `dbNotifyCancel`
/// (the symbol is `dbNotifyCancel`, `:385` — there is no `dbProcessNotifyCancel`
/// in base) and `:290` is `notifyCallback`'s `cancelWait` branch, so a cancel;
/// `:266` is neither — it sits in `processNotifyCommon` on the
/// `notifyRestartCallbackRequested` arm, which is entered only from the callback
/// (`:298`, `first == 0`) or from `dbProcessNotify` (`:382`, `first == 1`) and
/// never from a field store. A put-notify parked on this record therefore stays
/// parked across the release and is replayed by the record's NEXT cycle tail,
/// through `PvDatabase::end_process_cycle` → `apply_pact_exit`, the single drain
/// of `RecordInstance::notify_restart_list`.
///
/// So the `PactExit` this mints is dropped on purpose and loses nothing: the
/// queue is on the record, and `RecordInstance::pact_exit_without_release`
/// re-derives the bit at that tail. Do not re-add a put-body consumer for it —
/// arming here is what made a `caput SUB.SNAM` complete a put-callback C leaves
/// outstanding, and the cycle-ordering patch that contained the damage
/// (a caller-declared `RestartOwner`) promised a cycle two frames before
/// `write_db_link_value` decides whether one runs.
fn special_before_put(
    instance: &mut crate::server::record::RecordInstance,
    field: &str,
) -> CaResult<()> {
    if field == "SIMM" {
        instance.gate_simm_put()?;
        instance.rec_gbl_save_simm();
    }
    if pact_park_field(&*instance.record, field)
        && instance.record.parks_pact()
        && instance.holds_pact()
    {
        instance.common.rpro = 0;
        let _ = instance.leave_pact();
    }
    Ok(())
}

/// Is `field` one C marks `special(SPC_MOD)` for this record's PACT park?
fn pact_park_field(record: &dyn crate::server::record::Record, field: &str) -> bool {
    record
        .pact_park_fields()
        .iter()
        .any(|f| f.eq_ignore_ascii_case(field))
}

/// The `recGblResetAlarms` half of a C `monitor()` that a `special()` invokes
/// (compress SPC_RESET, [`crate::server::record::Record::special_commits_alarms`]).
///
/// C's `monitor()` opens with `recGblResetAlarms(prec)` (compressRecord.c:103),
/// committing `nsta`/`nsev` into `stat`/`sevr` — this is what clears the
/// born-UDF alarm of a never-processed record the moment a reset field is put.
/// Commits the alarm, posts any STAT/SEVR/AMSG/ACKS transition through the one
/// owner ([`crate::server::database::processing::alarm_field_posts`]), and
/// returns the `DBE_ALARM` mask C ORs into the value posts (`val_mask`,
/// recGbl.c:212 — set iff any alarm-class field moved this cycle).
///
/// Shared by `dbPut`'s success tail and its rejected-conversion path: C runs
/// `dbPutSpecial(paddr, 1)` on BOTH (dbAccess.c:1398-1404, "Always do special
/// processing if needed", before the `goto done` that bails on a failed put) —
/// a conversion that sets `status` at :1362/:1386 does NOT jump over it.
fn commit_special_reset_alarm(
    instance: &mut RecordInstance,
    burst: &mut PostBurst,
) -> crate::server::recgbl::EventMask {
    use crate::server::recgbl::EventMask;
    let alarm_result = crate::server::recgbl::rec_gbl_reset_alarms(&mut instance.common);
    crate::server::database::processing::alarm_field_posts(&instance.common, &alarm_result)
        .for_each(|desc, mask| instance.notify_declared(Some(burst), desc, mask));
    if alarm_result.alarm_changed || alarm_result.amsg_changed {
        EventMask::ALARM
    } else {
        EventMask::NONE
    }
}

/// Coerce a write `value` to a record field's stored `target` type — C
/// `dbConvert.c`'s `dbFastPutConvertRoutine[dbrType][field_type]` table.
///
/// The client-`dbPut` entry
/// ([`crate::server::record::dbput_coerce_value`]), which renders the request
/// in the destination field's shape and then runs the type row; the
/// internal-delivery entry is `put_field_internal_default`. A `DBR_STRING` write to a `DBF_MENU` or
/// `DBF_ENUM` field has a converter of its own in C (`putStringMenu`,
/// `putStringEnum`) and must not fall through to `EpicsValue::convert_to`,
/// which is field-blind and turns any unrecognised string into index 0 —
/// C stores nothing and fails the put with `S_db_badChoice`.
fn coerce_write_value(
    record: &dyn crate::server::record::Record,
    field: &str,
    shape: crate::server::record::StoredShape,
    dbaddr: bool,
    target: crate::types::DbFieldType,
    value: EpicsValue,
) -> CaResult<crate::types::c_parse::Converted> {
    crate::server::record::dbput_coerce_value_in(record, field, shape, dbaddr, target, value)
}

/// What a `dbPut` of a given value means for a given field — the single owner
/// of C `dbPut`'s value branch (`dbAccess.c:1350-1391`, tag `R7.0.10`).
enum PutRequest {
    /// Write this value; already coerced to the field's native type.
    Write(EpicsValue),
    /// C stored nothing and the put still returns **success** — `status` stays
    /// 0 either way. Two converters reach it: the ZERO-element request below,
    /// and `cvt_st_ul`'s skipped store
    /// ([`crate::types::c_parse::Converted::Unchanged`]), where the double
    /// fallback parsed but landed outside `0..=UINT_MAX`.
    ///
    /// `alarm` is the SCALAR arm's `recGblSetSevr(precord, LINK_ALARM,
    /// INVALID_ALARM)` (`dbAccess.c:1370-1371`, commit `12cfd418d`, whose
    /// subject is "fix dbPut to *set* the target to INVALID/LINK alarm when
    /// writing empty arrays into scalars" — not to reject the put). The ARRAY
    /// arm never reaches that line, so a zero-length request into a
    /// `special(SPC_DBADDR)` field raises nothing.
    StoreNothing { alarm: bool },
}

/// Resolve a put into its C `dbPut` branch.
///
/// C picks the arm at `dbAccess.c:1350`:
/// `if (nRequest>1 || paddr->pfldDes->special == SPC_DBADDR)`. Two independent
/// tests, and neither is `no_elements`, which appears only in the ARRAY arm's
/// clamp at `:1360` (`if (no_elements < nRequest) nRequest = no_elements;`).
/// The `SPC_DBADDR` disjunct is the half that matters here: it sends a
/// ZERO-length request into the array arm, where `dbPutConvertRoutine`
/// (`:1362`) copies nothing, `put_array_info(paddr, 0)` (`:1367`) drops the
/// valid length, `status` stays 0 and the put falls through to the UDF clear.
/// The scalar arm's `recGblSetSevr(LINK_ALARM, INVALID_ALARM)` at `:1371` is
/// therefore unreachable for an `SPC_DBADDR` field.
///
/// So the branch asks [`crate::server::record::FieldDeclaration::field_is_dbaddr`], the port's owner of
/// the `.dbd` declaration. Keying it on the destination's CURRENT VALUE SHAPE
/// instead is what made `caput -a MBBO.VAL 0` — `mbbo.VAL` is
/// `special(SPC_DBADDR)` (`mbboRecord.dbd.pod:194`) but stored as a scalar —
/// take the scalar arm and come back LINK/INVALID where the C IOC returns
/// NO_ALARM.
///
/// The clamp keeps the value-shape probe, because that is the question C asks
/// there: `no_elements` is the destination's capacity, and a field this port
/// stores as a scalar has capacity 1. C's array arm with `nRequest > 1` into
/// such a field clamps to one element and writes element 0, which is what
/// reducing the array to [`EpicsValue::first_element`] produces.
fn dbput_request(
    record: &dyn crate::server::record::Record,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    value: EpicsValue,
    tail: &mut PutTail,
) -> CaResult<PutRequest> {
    dbput_request_unnamed(record, field, at, value).map_err(|e| report_refusal(e, tail))
}

/// A converter's refusal leaves the report C prints with it in the put's
/// tail, for the put's owner to print once the hold is down.
#[cold]
#[inline(never)]
fn report_refusal(mut e: CaError, tail: &mut PutTail) -> CaError {
    if let CaError::BadChoice(refusal) = &mut e
        && let Some(report) = refusal.take_report()
    {
        tail.report(report);
    }
    e
}

/// The gate an `_already_locked` put entry takes from its caller, minted by
/// [`PvDatabase::lock_for_put`] for the record and field it puts. The entry
/// writes the cell the gate was taken on, so a put cannot run or settle
/// under a gate taken for another record; it drops the gate once the body
/// has run and settles the put after that.
#[must_use = "the record's gate is released as soon as this is dropped"]
pub struct HeldRecord<'n> {
    /// The name the put was made to, which a refusal reports.
    record: &'n [u8],
    field: &'n str,
    /// `None` when `record` names no record.
    target: Option<GatedRecord>,
    parses: LinkPutParses,
}

impl HeldRecord<'_> {
    fn not_found(&self) -> CaError {
        channel_not_found(self.record, self.field)
    }
}

/// The refusal of a put to `record`.`field` whose record is not there, named
/// as a by-name put's refusal names it.
fn channel_not_found(record: &[u8], field: &str) -> CaError {
    CaError::ChannelNotFound(format!("{}.{field}", String::from_utf8_lossy(record)))
}

/// The puts of one transaction made under a [`super::ManyRecordWriteGuard`]
/// (QSRV's atomic group PUT); see [`PvDatabase::put_many_locked`].
/// Each put's outcome goes back to the body, and what it owes past the gate
/// stays here until the guard is down.
pub struct HeldPuts<'a, 'h> {
    db: &'a PvDatabase,
    records: Vec<&'a [u8]>,
    owed: Vec<OwedPut<'a>>,
    _brand: Brand<'h>,
}

/// One record of a [`HeldPuts`] transaction's locked set, the only target its
/// puts take, so a put to a record outside the set cannot be written.
#[derive(Clone, Copy)]
pub struct LockedRecord<'a, 'h>(&'a [u8], Brand<'h>);

/// One [`PvDatabase::put_many_locked`] call: invariant, and chosen by the
/// call's `for<'h>` body, so a [`LockedRecord`] can neither leave the call nor
/// enter another one, where its put would lock outside `lock_records`' order.
type Brand<'h> = std::marker::PhantomData<fn(&'h ()) -> &'h ()>;

struct OwedPut<'a> {
    record: &'a [u8],
    field: &'a str,
    put: HeldPut,
}

/// What a put made under a hold its caller keeps owes once that hold is
/// down: the refusal it printed under the hold in C, the parses it replaced
/// and its [`PutTail`].
pub(crate) struct HeldPut {
    report: Option<crate::error::LinkRefusal>,
    tail: PutTail,
    /// The parses the put replaced, dropped with the hold down.
    parses: LinkPutParses,
}

impl HeldPut {
    fn new(put: &mut CaResult<()>, tail: PutTail, parses: LinkPutParses) -> Self {
        Self {
            report: put.as_mut().err().and_then(CaError::take_put_report),
            tail,
            parses,
        }
    }

    /// Settle the put made to `record`.`field`.
    pub(super) fn settle(self, db: &PvDatabase, record: &[u8], field: &str) {
        if let Some(report) = self.report {
            report.emit();
        }
        drop(self.parses);
        db.settle_put(record, field, self.tail);
    }
}

/// A link field's `dbPutField` that an entry made inside its hold, past the
/// refusals C makes before any lock (`PvDatabase::unheld_link_put`): the
/// rest, for the entry to make once the hold is down
/// ([`AsyncDbHandle::put_unheld`](super::AsyncDbHandle::put_unheld)).
#[must_use = "the link put is made by put_unheld"]
#[derive(Debug)]
pub struct UnheldLinkPut {
    record: RecordName,
    field: String,
    value: EpicsValue,
}

impl<'a, 'h> HeldPuts<'a, 'h> {
    /// `records[index]` of the [`PvDatabase::put_many_locked`] that made this.
    pub fn record(&self, index: usize) -> Option<LockedRecord<'a, 'h>> {
        let record = self.records.get(index)?;
        Some(LockedRecord(record, self._brand))
    }

    /// [`PvDatabase::put_pv_already_locked`] for one member.
    pub fn put_pv(
        &mut self,
        record: LockedRecord<'a, 'h>,
        field: &'a str,
        value: EpicsValue,
    ) -> CaResult<()> {
        let LockedRecord(record, _) = record;
        let mut visited = super::ProcStack::new();
        let mut chain = PutChain::root(&mut visited);
        let mut put = self
            .db
            .put_record_pv_body(record, field, value, &mut chain)
            .unwrap_or_else(|| Err(channel_not_found(record, field)));
        let owed = HeldPut::new(&mut put, chain.tail, LinkPutParses::default());
        self.owed.push(OwedPut {
            record,
            field,
            put: owed,
        });
        put
    }

    /// [`PvDatabase::put_record_field_from_ca_no_notify_already_locked`] for
    /// one member.
    pub fn put_record_field_from_ca_no_notify(
        &mut self,
        record: LockedRecord<'a, 'h>,
        field: &'a str,
        value: EpicsValue,
        split: PutSplit,
    ) -> CaResult<()> {
        let LockedRecord(record, _) = record;
        // pvxs's atomic group put makes its `dbPutField` under its
        // `DBManyLocker` (`groupsource.cpp:621` -> `dbChannelPutField`,
        // `iocsource.cpp:460`).
        let (put, owed) = self.db.put_field_held(record, field, value, split);
        self.owed.push(OwedPut {
            record,
            field,
            put: owed,
        });
        put
    }
}

/// [`PvDatabase::put_many_locked`]'s hold: dropping it, by return or by
/// unwind, drops the gate and then settles every put made under it.
struct SettleOnDrop<'a> {
    gate: Option<super::ManyRecordWriteGuard>,
    puts: HeldPuts<'a, 'static>,
}

impl Drop for SettleOnDrop<'_> {
    fn drop(&mut self) {
        drop(self.gate.take());
        let db = self.puts.db;
        for owed in self.puts.owed.drain(..) {
            owed.put.settle(db, owed.record, owed.field);
        }
    }
}

fn dbput_request_unnamed(
    record: &dyn crate::server::record::Record,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    value: EpicsValue,
) -> CaResult<PutRequest> {
    use crate::server::record::FieldDeclaration;
    let shape = crate::server::record::StoredShape::put_at(record, field, at.field().char_view());
    // C `no_elements` for this destination: the count the ARRAY arm clamps to.
    let dest_is_array = shape.is_array();
    if value.is_empty_array() {
        if !at.dbaddr() {
            return Ok(PutRequest::StoreNothing { alarm: true });
        }
        // Array arm, `nRequest == 0`: `put_array_info(paddr, 0)` is the store.
        // A field stored as a Vec takes the empty array as its count, and an
        // `aSub` channel of one element, stored as a scalar, has `NEx` for it.
        // `mbbo.VAL` has no count and a long string's `DBF_STRING` view leaves
        // its own alone: both keep the value the zero-element copy did not touch.
        let keeps_count = dest_is_array
            || record.dbaddr_capacity(field).is_some() && !record.field_is_long_string(field);
        if !keeps_count {
            return Ok(PutRequest::StoreNothing { alarm: false });
        }
    }
    // The coercion target is the type the record STORES, not the type it
    // SERVES — `put_field`'s arms match on what is stored. A `menu()` field is
    // declared `DBF_MENU` and served as `DBR_ENUM` with its choices, but held as
    // a bare `Short` choice index; coercing an incoming `Short` up to `Enum`
    // because the `.dbd` says `DBF_MENU` would make its `Short` arm unreachable.
    // Same rule as `put_field_internal_default` and `db_loader::apply_fields`.
    // The `.dbd` type is the fallback for a field with no current value.
    let target = shape.ty();

    // Both remaining halves of the branch belong to `coerce_write_value`, and
    // this body must not re-derive either of them: the request is rendered in
    // the destination field's shape and then converted, in that order, by the
    // one `dbPut` entry (`record::dbput_coerce_value`).
    //
    // UNCONDITIONALLY. Skipping the converter when the request already carried
    // the destination's DBF is what let a scalar reach a buffer field
    // unrendered — the shape row lives inside the entry, so the type match says
    // nothing about whether there is work to do — and a String target had to be
    // named as an exception for the same reason (`putStringString` truncates to
    // `field_size - 1`, so it is not a no-op on a type match either). With no
    // gate there is no exception list to keep in step.
    match target {
        Some(target) => match coerce_write_value(record, field, shape, at.dbaddr(), target, value)?
        {
            crate::types::c_parse::Converted::Stored(v) => Ok(PutRequest::Write(v)),
            // C's `cvt_st_ul` returned success without storing: the same
            // "nothing stored, status still 0" arm the zero-element request
            // takes, and with no `recGblSetSevr` — the converter never reaches
            // `dbAccess.c:1371`.
            crate::types::c_parse::Converted::Unchanged => {
                Ok(PutRequest::StoreNothing { alarm: false })
            }
        },
        // Neither a current value nor a declaration says what this field takes,
        // so there is no destination to render or convert against.
        None => Ok(PutRequest::Write(value)),
    }
}

/// Apply the SCALAR arm's [`PutRequest::StoreNothing`] alarm: the field is left
/// untouched and the record is driven to `LINK_ALARM`/`INVALID_ALARM`
/// (`dbAccess.c:1371` `recGblSetSevr(precord, LINK_ALARM, INVALID_ALARM)`).
fn set_empty_request_alarm(instance: &mut crate::server::record::RecordInstance) {
    crate::server::recgbl::rec_gbl_set_sevr(
        &mut instance.common,
        crate::server::recgbl::alarm_status::LINK_ALARM,
        crate::server::record::AlarmSeverity::Invalid,
    );
}

/// What the put entry point owes the caller in the way of completion — the
/// `dbPutField` / `dbPutNotify` split, plus the restart C's `dbNotify` state
/// machine performs on a put-notify that had to wait for a PACT record.
///
/// The put's wait-set travels with the request: a restarted put must signal
/// the ORIGINAL caller's receiver, which was handed out when the put first
/// arrived and was deferred, so the restart cannot mint a fresh one.
enum NotifyRequest<'a> {
    /// No `putNotify`: C `dbPutField`, or pvxs `dbChannelPut` and
    /// `doPostProcessing`, as `split` says.
    None(PutSplit),
    /// C `dbPutNotify` arriving fresh from a client: mint the wait-set.
    New,
    /// C `dbNotify.c:213-224` restart: the client's receiver already exists,
    /// this replay carries its set. Still there after the put, it was refused
    /// before it took the record.
    Deferred(&'a mut Option<std::sync::Arc<NotifyWaitSet>>),
}

/// What [`PvDatabase::install_notify_and_process_already_locked`] did with a
/// `processGetRequest`.
enum NotifyInstall {
    /// Queued behind the record's owner; the replay processes.
    Queued,
    /// Not Passive: completed without a process (`dbNotify.c:248-250`).
    Settled,
    /// Armed and processed.
    Armed,
}

#[cfg(test)]
impl NotifyInstall {
    fn is_queued(&self) -> bool {
        matches!(self, NotifyInstall::Queued)
    }

    fn is_armed(&self) -> bool {
        matches!(self, NotifyInstall::Armed)
    }
}

/// Which of C `processNotifyCommon`'s two entries a put-notify arrives on
/// (its `first` argument, dbNotify.c:207).
///
/// The two differ only in what defers them, and that difference is why the
/// entry test cannot live inside the install owner: a fresh arrival must not
/// jump a queue, a replay IS the queue head.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NotifyArrival {
    /// `dbProcessNotify` -> `processNotifyCommon(ppn, precord, 1)`: reaching
    /// the record for the first time.
    Fresh,
    /// `notifyCallback` -> `processNotifyCommon(ppn, precord, 0)`: already
    /// popped off the restart list by `take_next_notify_restart`, C
    /// `restartCheck` (dbNotify.c:149-170).
    Replay,
}

impl NotifyArrival {
    /// Must this arrival queue rather than take the slot?
    ///
    /// A FRESH notify defers on the full test (owned, PACT, or someone already
    /// queued) -- C `processNotifyCommon:213` plus the PACT arm at `:225`, and
    /// the restart-list term so a notify arriving between a completion and the
    /// restart check cannot jump the queue. A REPLAY defers only on an
    /// occupied slot: it must take the record with its successors still queued
    /// behind it, exactly as `restartCheck` assigns `precord->ppn = pfirst`
    /// while leaving the rest of `restartList` in place.
    fn defers(self, record: &crate::server::record::RecordInstance) -> bool {
        match self {
            NotifyArrival::Fresh => record.notify_put_is_owned(),
            NotifyArrival::Replay => record.has_notify(),
        }
    }

    /// C `if (first) precord->putf = TRUE;` (dbNotify.c:252-254): a replay
    /// processes without PUTF, so a busy target of its chain is not asked to
    /// process again (`processTarget`, dbDbLink.c:479-488).
    pub(crate) fn raise_putf(self, common: &mut crate::server::record::CommonFields) {
        if self == NotifyArrival::Fresh {
            common.putf = true;
        }
    }
}

impl NotifyRequest<'_> {
    fn wants_notify(&self) -> bool {
        !matches!(self, NotifyRequest::None(_))
    }

    fn driver(&self) -> ProcessDriver {
        match self {
            NotifyRequest::None(split) => ProcessDriver::Put(*split),
            NotifyRequest::New => ProcessDriver::Notify(NotifyArrival::Fresh),
            NotifyRequest::Deferred(_) => ProcessDriver::Notify(NotifyArrival::Replay),
        }
    }

    /// C `pnotifyPvt->state == notifyRestartCallbackRequested` (dbNotify.c:213)
    /// — this put already owns the record, so the ownership test that stops a
    /// fresh arrival does not apply to it.
    fn is_restart(&self) -> bool {
        matches!(self, NotifyRequest::Deferred(_))
    }

    /// The wait-set of a put on `record`, plus the receiver to hand back:
    /// `Some` only for a fresh request; a restart's went to the client at
    /// deferral.
    fn into_parked(self, record: &RecordName, db: &PvDatabase) -> Option<Parked> {
        match self {
            NotifyRequest::None(_) => None,
            NotifyRequest::New => {
                let (tx, rx) = crate::runtime::sync::oneshot::channel();
                let set = NotifyWaitSet::for_put(record, tx, db.async_handle());
                Some((set, Some(rx)))
            }
            NotifyRequest::Deferred(set) => set.take().map(|set| (set, None)),
        }
    }
}

/// A put-callback's wait-set, and its client's receiver unless a replay, whose
/// client has it already.
type Parked = (
    std::sync::Arc<NotifyWaitSet>,
    Option<crate::runtime::sync::oneshot::Receiver<()>>,
);

/// An external put as pvxs's `dbProcessNotify` leaves it when it returns,
/// where its `SecurityLogger` ends (`ioc/singlesource.cpp:354-368`): written
/// and its processing started. A blocking put's completion is
/// [`Self::settled`]'s; dropped first, the record's notify is handed back,
/// so a client that goes away mid-put wedges no put queued behind it.
pub struct ClientPutStarted<'a> {
    settling: Settling,
    /// The put's own outcome, known when it started.
    status: CaResult<()>,
    database: std::marker::PhantomData<&'a PvDatabase>,
}

/// Dropping the callback cancels the put, so a client that goes away takes it
/// off every record without a word to the database.
enum Settling {
    Nothing,
    /// A blocking put's processing; a failed completion fails the put.
    Processing(PutCallback),
    /// A blocking put of no value, waiting for the record to be free; a
    /// wait writes nothing, so nothing can mark it failed.
    Waiting(PutCallback),
}

impl ClientPutStarted<'_> {
    /// A put with nothing left to settle.
    pub fn finished(status: CaResult<()>) -> Self {
        Self::settling(Settling::Nothing, status)
    }

    fn settling(settling: Settling, status: CaResult<()>) -> Self {
        Self {
            settling,
            status,
            database: std::marker::PhantomData,
        }
    }

    /// Whether the put itself was not refused: the outcome a put-log
    /// bracket closes with.
    pub fn is_ok(&self) -> bool {
        self.status.is_ok()
    }

    /// The put's answer once its processing settled. A refusal that still
    /// processed is answered when that settles, as pvxs `doneCallback`
    /// answers `notifyError`.
    pub async fn settled(mut self) -> CaResult<()> {
        std::future::poll_fn(|cx| self.poll_settled(cx)).await
    }

    /// [`Self::settled`], polled; not again once it is ready.
    pub fn poll_settled(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<CaResult<()>> {
        use std::future::Future;
        let settled = match &mut self.settling {
            Settling::Nothing => Ok(()),
            // `ppn->status = notifyError` is the put's error, as pvxs
            // `doneCallback` answers it (`singlesource.cpp:262`).
            Settling::Processing(callback) => {
                std::task::ready!(std::pin::Pin::new(callback).poll(cx))
                    .map_err(|_| CaError::ProcessStatus(crate::error::DbStatus::FAILED))
            }
            Settling::Waiting(callback) => {
                let _ = std::task::ready!(std::pin::Pin::new(callback).poll(cx));
                Ok(())
            }
        };
        std::task::Poll::Ready(std::mem::replace(&mut self.status, Ok(())).and(settled))
    }

    /// The put apart from the borrow it was started under.
    pub fn into_owned(self) -> ClientPutStarted<'static> {
        ClientPutStarted::settling(self.settling, self.status)
    }
}

/// The one claim on a record's put-notify slot for the whole gate-held CA put
/// body, and the single finalizer every exit path out of it passes through.
///
/// The gate holds the record's whole lock set, so no other thread sees the
/// record between the claim and the process it arms. The put's own `special()`
/// does: a chain it drives may reach this record ([`join_put_notify`], C
/// `dbNotifyAdd`) and finds the slot taken. Once this put's client has gone the
/// slot is free, and that chain takes it for itself, so the release is
/// [`release_notify`]'s, of this put's own set only.
///
/// **Release is the default.** The wait-set is on the record from the claim
/// onward — ahead of the conversion, `special()`, and every `?` in them — so a
/// path that abandons the put must clear it or the record stays owned with no
/// owner, and must hand the record on to whatever queued behind it. `Drop`
/// does both, and [`NotifyClaim::commit`] is the only way to keep the slot:
/// none of the early returns carries a line of cleanup, and a new one cannot
/// forget to.
///
/// [`join_put_notify`]: crate::server::record::RecordInstance::join_put_notify
/// [`release_notify`]: crate::server::record::RecordInstance::release_notify
#[must_use = "dropping the claim releases the record's put-notify slot"]
struct NotifyClaim<'a> {
    db: &'a PvDatabase,
    held: &'a GatedRecord,
    /// `None` once committed — the record processes under the set and owns its
    /// release from then on (`end_process_cycle`, C `dbNotifyCompletion`).
    set: Option<std::sync::Arc<NotifyWaitSet>>,
}

impl NotifyClaim<'_> {
    /// The put reached its process cycle: hand the wait-set over and stop
    /// releasing it. From here the record's completion owns it
    /// (`end_process_cycle`, C `dbNotifyCompletion`).
    fn commit(mut self) -> std::sync::Arc<NotifyWaitSet> {
        self.set
            .take()
            .expect("a claim is committed exactly once, by value")
    }

    /// The put was written and drives no process cycle: C `callDone` with
    /// `notifyOK` (`dbNotify.c:263-268`). Releasing alone would drop the
    /// sender, which a replayed put's waiter reads as a failure.
    fn complete_unprocessed(mut self) {
        let set = self
            .set
            .take()
            .expect("a claim is completed exactly once, by value");
        self.release(&set);
        set.leave_unprocessed();
    }

    /// Give the slot up and the record on — C `restartCheck` where a request
    /// drives no process (`dbNotify.c:263-264`). Another chain's set in the
    /// slot hands on when that chain completes.
    fn release(&self, set: &std::sync::Arc<NotifyWaitSet>) {
        let exit = {
            let mut guard = self.held.rec.write();
            if !guard.release_notify(set) {
                return;
            }
            guard.pact_exit_without_release()
        };
        self.db.apply_pact_exit(&self.held.name, exit);
    }

    /// [`Self::commit`] for a refused put that still drives its cycle
    /// ([`PvDatabase::process_refused_notify`]), marking the set failed — C
    /// `ppn->status = notifyError` (`dbNotify.c:528-530`). A put replayed from
    /// the restart list was answered "pending" on arrival and holds only the
    /// completion, so this is how its waiter learns of the refusal.
    fn commit_refused(self) -> std::sync::Arc<NotifyWaitSet> {
        let set = self.commit();
        set.fail();
        set
    }
}

impl Drop for NotifyClaim<'_> {
    fn drop(&mut self) {
        if let Some(set) = self.set.take() {
            self.release(&set);
        }
    }
}

/// Snapshot NORD before a `dbPut` writes the value field — C `put_array_info`
/// opens with `epicsUInt32 nord = prec->nord;` (`waveformRecord.c:202-216`).
///
/// `None` for a put to any field but VAL, and for a record type that has no
/// NORD (the comparison in [`post_array_info`] then reduces to "unchanged").
fn array_nord_before_put(
    instance: &crate::server::record::RecordInstance,
    field: &str,
) -> Option<EpicsValue> {
    if field == "VAL" {
        instance.record.get_field("NORD")
    } else {
        None
    }
}

/// The tail of C `put_array_info`, and the SINGLE owner of the NORD post:
///
/// ```c
/// if (nord != prec->nord)
///     db_post_events(prec, &prec->nord, DBE_VALUE | DBE_LOG);
/// ```
///
/// `put_array_info` is called from `dbPut`, so it is reached by EVERY put
/// route — CA, `dbPutLink`, internal — and by none of them conditionally. The
/// port's array records (waveform/aai/aao/subArray) re-derive NORD inside
/// `put_field("VAL")`; this is the post half, and every `dbPut` body in this
/// module calls it after the value write, passing the snapshot taken by
/// [`array_nord_before_put`].
///
/// Note this post is NOT the process cycle's monitor post: the compiled softIoc
/// on a 10-second-SCAN waveform posts `NORD = 3` the instant `caput -a WP 3
/// 1 2 3` lands, and posts no VAL at all (waveform VAL is `pp(TRUE)`, so C
/// suppresses the value-field post in `dbPut` and the scan is 10 seconds away).
fn post_array_info(
    instance: &mut RecordInstance,
    old_nord: &Option<EpicsValue>,
    origin: u64,
    burst: &mut PostBurst,
) {
    let Some(old) = old_nord else { return };
    let moved = instance
        .record
        .get_field("NORD")
        .is_some_and(|new| new != *old);
    if moved {
        instance.notify_field_with_origin_in(
            burst,
            "NORD",
            crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
            origin,
        );
    }
}

/// C `dbPut`'s field-monitor tail (`dbAccess.c:1408-1418`) — **the one post
/// rule every `dbPut` body shares**, reached by every put route (CA,
/// `dbPutLink`, internal `put_pv`):
///
/// ```c
/// if (precord->mlis.count &&
///     !(isValueField && pfldDes->process_passive))
///     db_post_events(precord, pfieldsave, DBE_VALUE | DBE_LOG);
/// ```
///
/// The immediate post is suppressed for the value field ONLY when that field
/// is `pp(TRUE)`: for the routes that then process (`dbPutField`'s pp gate,
/// a ` PP` OUT link's `processTarget`), the cycle re-posts it via the
/// deadband snapshot with a fresh timestamp; for the routes that do not (an
/// NPP OUT link, a bare `dbPut` from driver code), C is silent until the
/// next scan — measured against softIoc in `array_put_posts_nord.rs`'s
/// header. For a value field that is NOT `pp` (calc/calcout/aSub VAL), this
/// post is the only one there is.
///
/// The suppression is a static property of the field, never of the caller's
/// intent — C's `pfldDes->process_passive` is DBD data — which is what makes
/// it shareable: `put_pv` (which never processes) and the CA route (which
/// may) apply the identical rule, exactly as C's one `dbPut` serves both
/// `dbPutLink` and `dbPutField`. `process_passive_fields()` is total and
/// fail-safe: any field of an unmodeled type (`&[]`) posts.
fn dbput_post_put_field(
    instance: &mut RecordInstance,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    origin: u64,
    burst: &mut PostBurst,
) {
    if !at.post_suppressed() {
        instance.notify_field_at(
            burst,
            field,
            at,
            crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
            origin,
        );
    }
}

/// What a `dbPut` writes: C's `(dbrType, pbuffer, nRequest)`. A front end
/// hands its decoded value over; a link write lends the source's, which the
/// lean arm reads in place and only the general arm copies.
pub(crate) enum PutSrc<'a> {
    Owned(EpicsValue),
    Value(&'a EpicsValue),
    /// The writing record's numeric output, as C's
    /// `dbPutLink(&prec->out, dbrType, &prec->oval, 1)` reads it. Built only
    /// by [`Self::of_output`].
    Num(crate::server::record::CycleValue),
    /// The writing record's long string, C `dbPutLinkLS`'s source
    /// (`lsoRecord.c:286`, `devLsoSoft.c:21`, `devPrintfSoft.c:19`). Built
    /// only by [`Self::of_output`].
    LongStr(crate::types::SharedArray<u8>),
    /// The writing record's string output, read in place for the store.
    /// `soft` takes the DTYP's soft dset value
    /// ([`RecordInstance::soft_output_value`]) over the record's plain
    /// output. Built only by [`Self::of_output`].
    Field {
        rec: InFrame<'a>,
        soft: bool,
    },
    /// The writing record's answers for an external link that does not know
    /// its target's type. Built only by `out_forms`.
    ByTarget(Box<super::PutForms>),
}

/// What [`PvDatabase::db_put_at`] stores: a [`PutSrc`], or C `dbPutLinkLS`'s
/// one `DBR_STRING` (`dbLink.c:535`), lent from the source record's buffer up
/// to its NUL as C passes `prec->val`.
pub(crate) enum PutReq<'a> {
    Src(PutSrc<'a>),
    Str(&'a [u8]),
}

impl<'a> From<PutSrc<'a>> for PutReq<'a> {
    fn from(src: PutSrc<'a>) -> Self {
        PutReq::Src(src)
    }
}

impl PutReq<'_> {
    /// The general arm's owned value; a lent string is copied here only.
    fn into_value(self) -> EpicsValue {
        match self {
            PutReq::Src(src) => src.into_value(),
            PutReq::Str(bytes) => EpicsValue::String(crate::types::PvString::from(bytes)),
        }
    }

    /// The request as one scalar element; `None` for an array, a value
    /// with no numeric row, or one still in its source record.
    fn element(&self) -> Option<crate::server::record::OutView<'_>> {
        use crate::server::record::OutView;
        match self {
            PutReq::Str(bytes) => Some(OutView::Str(bytes)),
            PutReq::Src(PutSrc::Num(n)) => Some(OutView::Num(*n)),
            PutReq::Src(src) => match src.value()? {
                EpicsValue::String(s) => Some(OutView::Str(s.as_bytes())),
                v => crate::server::record::CycleValue::from_epics(v).map(OutView::Num),
            },
        }
    }
}

impl<'a> PutSrc<'a> {
    /// `rec`'s output as a put source: lent where it has a scalar view,
    /// else the value itself. `None` when the record has nothing to write.
    pub(crate) fn of_output(rec: InFrame<'a>, inst: &RecordInstance, soft: bool) -> Option<Self> {
        use crate::server::record::OutView;
        match output_view_of(inst, soft) {
            Some(OutView::Num(n)) => Some(PutSrc::Num(n)),
            Some(OutView::Str(_)) => Some(PutSrc::Field { rec, soft }),
            Some(OutView::Chars(_)) => Some(match output_value_of(inst, soft)? {
                EpicsValue::CharArray(c) => PutSrc::LongStr(c),
                v => PutSrc::Owned(v),
            }),
            _ => output_value_of(inst, soft).map(PutSrc::Owned),
        }
    }

    /// The value, unless it is still in the source record.
    pub(crate) fn value(&self) -> Option<&EpicsValue> {
        match self {
            PutSrc::Owned(v) => Some(v),
            PutSrc::Value(v) => Some(v),
            PutSrc::Num(_) | PutSrc::LongStr(_) | PutSrc::Field { .. } | PutSrc::ByTarget(_) => {
                None
            }
        }
    }

    /// [`Self::of_output`] for a caller under the source record's guard,
    /// which a [`PutSrc::Field`] would take again: always an owned value.
    pub(crate) fn of_output_held(inst: &RecordInstance, soft: bool) -> Option<PutSrc<'static>> {
        use crate::server::record::OutView;
        let chars = matches!(output_view_of(inst, soft), Some(OutView::Chars(_)));
        Some(match output_value_of(inst, soft)? {
            EpicsValue::CharArray(c) if chars => PutSrc::LongStr(c),
            v => PutSrc::Owned(v),
        })
    }

    /// C `dbPutLinkLS` (`dbLink.c:525-536`): only a `DBF_CHAR`/`DBF_UCHAR`
    /// target takes a long string's characters; any other takes one
    /// `DBR_STRING`, this, lent from the source's buffer up to its NUL.
    /// `None` for a source that goes as it is.
    #[inline(always)]
    pub(crate) fn ls_string(&self, takes_chars: impl FnOnce() -> bool) -> Option<&[u8]> {
        match self {
            PutSrc::LongStr(chars) if !takes_chars() => {
                Some(super::char_view::long_string_field_bytes(chars))
            }
            _ => None,
        }
    }

    /// The value a target gets, by [`Self::ls_string`].
    pub(crate) fn into_value_for(self, takes_chars: impl FnOnce() -> bool) -> EpicsValue {
        match self.ls_string(takes_chars) {
            Some(bytes) => EpicsValue::String(crate::types::PvString::from(bytes)),
            None => self.into_value(),
        }
    }

    pub(crate) fn into_value(self) -> EpicsValue {
        match self {
            PutSrc::Owned(v) => v,
            PutSrc::Value(v) => v.clone(),
            PutSrc::Num(n) => n.into(),
            PutSrc::LongStr(c) => EpicsValue::CharArray(c),
            PutSrc::Field { rec, soft } => field_value(rec, soft),
            // The name came to be served here since the record was asked.
            PutSrc::ByTarget(forms) => forms.untyped_value(),
        }
    }
}

/// A [`PutSrc::Field`] materialised, for a route with no lean store.
#[cold]
#[inline(never)]
fn field_value(rec: InFrame<'_>, soft: bool) -> EpicsValue {
    output_value_of(&rec.read(), soft).expect("a record with an output view has its output value")
}

/// `dbPut` of a [`PutSrc::Field`] by the lean store: `None` when stored and
/// posted, else the value the general arm takes. Out of line so the lent
/// routes keep [`PvDatabase::db_put_at`]'s code as it was.
#[inline(never)]
fn put_lean_field(
    source: InFrame<'_>,
    soft: bool,
    target: PutTarget<'_>,
    held: Option<&super::SetGuard>,
    origin: u64,
) -> Option<EpicsValue> {
    use crate::server::record::record_instance::PutFn;
    let PutTarget { rec, field, at, .. } = target;
    if !matches!(at.put(), PutFn::General) {
        // Declared first: dropped, and delivered, after the target borrow.
        let mut burst = PostBurst::new();
        if let Some(mut instance) = store_lean_field(source, soft, rec, held, at.put()) {
            finish_put(&mut instance, field, at, &None, origin, &mut burst);
            return None;
        }
    }
    Some(field_value(source, soft))
}

fn output_view_of(inst: &RecordInstance, soft: bool) -> Option<crate::server::record::OutView<'_>> {
    if soft {
        inst.soft_output_view().flatten()
    } else {
        inst.record.output_view()
    }
}

fn output_value_of(inst: &RecordInstance, soft: bool) -> Option<EpicsValue> {
    if soft {
        inst.soft_output_value().flatten()
    } else {
        inst.record.output_link_value()
    }
}

/// The lean store of a [`PutSrc::Field`], reading the source in place:
/// `true` when stored. The string is lent across the store only into
/// another record of the held set, so no source borrow meets a target
/// borrow of its own cell or crosses an acquire (spec §1.4).
#[inline(always)]
fn store_lean_field<'r>(
    source: InFrame<'_>,
    soft: bool,
    rec: &'r std::sync::Arc<crate::server::record::RecordCell>,
    held: Option<&'r super::SetGuard>,
    put: crate::server::record::record_instance::PutFn,
) -> Option<crate::server::record::RecordMut<'r>> {
    use crate::server::record::OutView;
    let lent = source.read();
    match output_view_of(&lent, soft) {
        Some(OutView::Str(bytes)) if held.is_some_and(|h| h.holds(rec.lock_record())) => {
            if std::sync::Arc::ptr_eq(source.unframed(), rec) {
                // A self link: the string leaves the cell before it is written.
                let mut copy = [0u8; 40];
                let copy = copy.get_mut(..bytes.len())?;
                copy.copy_from_slice(bytes);
                drop(lent);
                let mut instance = rec.write_under(held);
                return store_lean_text(&mut *instance.record, put, copy).then_some(instance);
            }
            let mut instance = rec.write_under(held);
            let stored = store_lean_text(&mut *instance.record, put, bytes);
            drop(lent);
            stored.then_some(instance)
        }
        _ => None,
    }
}

/// The address a `dbPut` writes: `rec`'s registered `name`, the upper-case
/// `field` without its `$`, and `at`, resolved for that field.
#[derive(Clone, Copy)]
pub(crate) struct PutTarget<'a> {
    pub(crate) name: &'a [u8],
    pub(crate) rec: &'a std::sync::Arc<crate::server::record::RecordCell>,
    pub(crate) field: &'a str,
    pub(crate) at: &'a crate::server::record::record_instance::PutAddr,
}

/// Which C entry the `dbPut` runs under.
pub(crate) enum PutVia<'p> {
    /// `dbPut` itself (`dbPutLink`, a driver's put): a link field
    /// (`dbAccess.c:1340`) and an `SPC_NOMOD` field (`:123`) are refused.
    DbPut,
    /// `dbPutField`, whose caller has made its refusals under the read hold
    /// and whose link field takes the parses made before the gate
    /// (`dbPutFieldLink`). `refused_processes` is the notify route's: on a
    /// refusal past `dbPutSpecial(paddr, 0)` it is set to whether the put
    /// still processes the record (`putCallback` returns `didPut = 1`,
    /// `dbNotify.c:528-530`).
    DbPutField {
        link: &'p mut Option<PreparedLink>,
        common: &'p mut Option<PreparedCommonLink>,
        refused_processes: Option<&'p mut bool>,
    },
}

/// The actions a `special()` queued that process no record inline. Built
/// only by [`partition_special_actions`].
pub(crate) struct FrameActions(Vec<crate::server::record::ProcessAction>);

/// The link reads and writes a `special()` queued, which can process their
/// target. Built only by [`partition_special_actions`].
pub(crate) struct LinkActions(Vec<crate::server::record::ProcessAction>);

fn partition_special_actions(
    actions: Vec<crate::server::record::ProcessAction>,
) -> (FrameActions, LinkActions) {
    use crate::server::record::ProcessAction as A;
    let (links, frame) = actions.into_iter().partition(|a| {
        matches!(
            a,
            A::WriteDbLink { .. }
                | A::WriteDbLinkByTarget { .. }
                | A::WriteDbLinkOrReturn { .. }
                | A::ReadDbLink { .. }
                | A::GetLink { .. }
                | A::WriteDbLinkNotify { .. }
                | A::WriteDbLinkCallback { .. }
                | A::DbPutFields(_)
                | A::PutInLinkStage { .. }
        )
    });
    (FrameActions(frame), LinkActions(links))
}

/// Where a `dbPut` stands when [`PvDatabase::db_put_at`] returns: `None` is
/// done; `Some` is `special(paddr, 1)` having queued link writes, which C
/// makes inside that special (`scalerRecord.c:625` before `:629-662`) — the
/// caller runs them, then [`LinkTail::finish`].
pub(crate) type PutStage<'f> = Option<(LinkActions, LinkTail<'f>)>;

/// The rest of a `dbPut` whose special queued link writes: the special's
/// remainder, `goto done`, the udf clear and the field's post
/// (`dbAccess.c:1404-1414`).
#[must_use = "the put's status, udf clear and post are owed"]
pub(crate) struct LinkTail<'f> {
    rec: std::sync::Arc<crate::server::record::RecordCell>,
    field: std::borrow::Cow<'f, str>,
    at: crate::server::record::record_instance::PutAddr,
    origin: u64,
    old_nord: Option<EpicsValue>,
    burst: PostBurst,
    /// The put's status so far; an error is C's `goto done`.
    status: CaResult<()>,
}

impl<'f> LinkTail<'f> {
    /// The field the put addressed, as its report names it.
    pub(crate) fn field(&self) -> std::borrow::Cow<'f, str> {
        self.field.clone()
    }

    /// The tail free of the link it was addressed through, for a link write
    /// whose address must end before the special's link writes run. The
    /// field is the declaration's own name in every case but an undeclared
    /// one.
    #[cold]
    pub(crate) fn detach(self) -> LinkTail<'static> {
        let field = match self.at.field().desc {
            Some(desc) if desc.name == self.field => std::borrow::Cow::Borrowed(desc.name),
            _ => std::borrow::Cow::Owned(self.field.into_owned()),
        };
        LinkTail {
            rec: self.rec,
            field,
            at: self.at,
            origin: self.origin,
            old_nord: self.old_nord,
            burst: self.burst,
            status: self.status,
        }
    }

    pub(crate) fn finish(self, held: Option<&super::SetGuard>) -> CaResult<()> {
        let Self {
            rec,
            field,
            at,
            origin,
            old_nord,
            mut burst,
            status,
        } = self;
        status?;
        let mut instance = rec.write_under(held);
        finish_put(&mut instance, &field, &at, &old_nord, origin, &mut burst);
        Ok(())
    }
}

/// `dbPut`'s tail past `if (status) goto done` (`dbAccess.c:1406-1414`),
/// and `put_array_info`'s NORD post.
#[inline(always)]
fn finish_put(
    instance: &mut RecordInstance,
    field: &str,
    at: &crate::server::record::record_instance::PutAddr,
    old_nord: &Option<EpicsValue>,
    origin: u64,
    burst: &mut PostBurst,
) {
    if at.udf_defining() {
        instance.common.udf = 0;
    }
    dbput_post_put_field(instance, field, at, origin, burst);
    post_array_info(instance, old_nord, origin, burst);
}

/// The lean arm's store (spec §1.2), `false` where it does not apply and the
/// general arm takes the put: a slot whose variant or reserve does not hold,
/// or a request this arm does not convert (a string into a menu, or one
/// `cvt_st_*` refuses, whose report the general arm makes).
#[inline(always)]
fn store_lean(
    record: &mut dyn crate::server::record::Record,
    put: crate::server::record::record_instance::PutFn,
    src: &PutReq<'_>,
) -> bool {
    // One `store_lean_text` site: a second inlined copy takes the string
    // store out of line.
    let bytes = match src {
        PutReq::Str(bytes) => *bytes,
        PutReq::Src(PutSrc::Num(n)) => return store_lean_num(record, put, *n),
        PutReq::Src(src) => match src.value() {
            Some(EpicsValue::String(s)) => s.as_bytes(),
            Some(v) => {
                return crate::server::record::CycleValue::from_epics(v)
                    .is_some_and(|n| store_lean_num(record, put, n));
            }
            None => return false,
        },
    };
    store_lean_text(record, put, bytes)
}

/// A `DBR_STRING` request: `putStringString` into a string slot, else C's
/// scalar `cvt_st_*` row (`dbFastLinkConv.c:1698`) through
/// [`crate::types::c_parse::put_string`].
#[inline(always)]
fn store_lean_text(
    record: &mut dyn crate::server::record::Record,
    put: crate::server::record::record_instance::PutFn,
    bytes: &[u8],
) -> bool {
    use crate::server::record::record_instance::PutFn as F;
    match put {
        // `putStringString`: at most `field_size - 1` bytes.
        F::Str { slot, cap } => {
            store_str_slot(record, slot, &bytes[..bytes.len().min(usize::from(cap))])
        }
        F::General | F::Enum(_) => false,
        _ => store_lean_parsed(record, put, bytes),
    }
}

/// [`store_lean_text`] into a numeric slot, out of line: the parse is no
/// part of a string put's path.
#[inline(never)]
fn store_lean_parsed(
    record: &mut dyn crate::server::record::Record,
    put: crate::server::record::record_instance::PutFn,
    bytes: &[u8],
) -> bool {
    use crate::server::record::record_instance::PutFn as F;
    use crate::types::c_parse::{Converted, NumericField as N, put_string};
    let target = match put {
        F::Str { .. } | F::General | F::Enum(_) => return false,
        F::F64(_) => N::Double,
        F::F32(_) => N::Float,
        F::I8(_) => N::Char,
        F::U8(_) => N::UChar,
        F::I16(_) => N::Short,
        F::U16(_) => N::UShort,
        F::I32(_) => N::Long,
        F::U32(_) => N::ULong,
        F::I64(_) => N::Int64,
        F::U64(_) => N::UInt64,
    };
    let Ok(text) = std::str::from_utf8(bytes) else {
        return false;
    };
    match put_string("", target, text) {
        Ok(Converted::Stored(v)) => crate::server::record::CycleValue::from_epics(&v)
            .is_some_and(|n| store_lean_num(record, put, n)),
        Ok(Converted::Unchanged) => true,
        Err(_) => false,
    }
}

#[inline(always)]
fn store_lean_num(
    record: &mut dyn crate::server::record::Record,
    put: crate::server::record::record_instance::PutFn,
    n: crate::server::record::CycleValue,
) -> bool {
    use crate::server::record::SlotMut as M;
    use crate::server::record::record_instance::PutFn as F;
    macro_rules! store {
        ($slot:expr, $variant:ident, $to:ident) => {
            match record.slot_mut($slot) {
                Some(M::$variant(p)) => {
                    *p = n.$to();
                    true
                }
                _ => false,
            }
        };
    }
    match put {
        F::General => false,
        F::F64(s) => store!(s, F64, to_f64),
        F::F32(s) => store!(s, F32, to_f32),
        F::I8(s) => store!(s, I8, to_i8),
        F::U8(s) => store!(s, U8, to_u8),
        F::I16(s) => store!(s, I16, to_i16),
        F::U16(s) | F::Enum(s) => store!(s, U16, to_u16),
        F::I32(s) => store!(s, I32, to_i32),
        F::U32(s) => store!(s, U32, to_u32),
        F::I64(s) => store!(s, I64, to_i64),
        F::U64(s) => store!(s, U64, to_u64),
        F::Str { slot, cap } => {
            let Some(text) = render_for_string_target(&*record, n.into()) else {
                return false;
            };
            let text = text.as_bytes();
            text.len() <= usize::from(cap) && store_str_slot(record, slot, text)
        }
    }
}

/// Copy into the slot's own buffer, only within the reserve it was given at
/// load, so the store allocates nothing.
#[inline(always)]
fn store_str_slot(
    record: &mut dyn crate::server::record::Record,
    slot: crate::server::record::FieldSlot,
    bytes: &[u8],
) -> bool {
    match record.slot_mut(slot) {
        Some(crate::server::record::SlotMut::Str(s)) if s.capacity() >= bytes.len() => {
            s.set_bytes(bytes);
            true
        }
        _ => false,
    }
}

/// A number put into a `DBF_STRING` field: `cvt_f_st`/`cvt_d_st` at the
/// record's `get_precision` (`dbFastLinkConv.c:1216`/`:1333`), an integer in
/// decimal (`cvtInt32ToString` and siblings). `None` past `MAX_STRING_SIZE`.
pub(crate) fn render_for_string_target<R: crate::server::record::Record + ?Sized>(
    record: &R,
    n: crate::types::Scalar,
) -> Option<crate::types::codec::StrBuf<40>> {
    use crate::types::Scalar;
    use crate::types::codec::{StrBuf, write_cvt_double, write_cvt_float};
    use std::fmt::Write;
    let mut text = StrBuf::new();
    match n {
        Scalar::Int(i) => write!(text, "{i}"),
        Scalar::U64(u) => write!(text, "{u}"),
        Scalar::F32(v) => write_cvt_float(
            &mut text,
            v,
            crate::server::record::put_string_precision(record),
        ),
        Scalar::Float(v) => write_cvt_double(
            &mut text,
            v,
            crate::server::record::put_string_precision(record),
        ),
    }
    .ok()?;
    Some(text)
}

/// The notify route's answer to a refused `dbPut`: whether the put still
/// processes the record (`db_put_process` returns 1, `db_access.c:1025-1043`).
fn set_refused_processes(
    via: &mut PutVia<'_>,
    rec: &crate::server::record::RecordCell,
    instance: &RecordInstance,
    field: &str,
) {
    if let PutVia::DbPutField {
        refused_processes: Some(processes),
        ..
    } = via
    {
        **processes = put_drives_processing_of(rec, instance, field);
    }
}

/// A `$` put's conversion into the field (`dbAccess.c:682-701` re-types the
/// address as `DBF_CHAR`), read under the hold. A field `$` does not apply
/// to is refused as the CA front end refused it.
#[cold]
#[inline(never)]
fn put_char_view(
    instance: &RecordInstance,
    field: &str,
    value: EpicsValue,
) -> CaResult<EpicsValue> {
    let refused = || CaError::PutDisabled(field.to_string());
    let view = super::char_view::char_view(instance, field).ok_or_else(refused)?;
    view.put_value(super::char_view::CharWrite::of(value))
        .ok_or_else(refused)
}

/// A `$` address's `dbGet` as the source delivers it: every element of the
/// `DBF_CHAR` view, as a CHAR waveform source delivers its NORD. `None` is
/// a field `$` does not apply to, which `dbChannelTest` refuses. A link read
/// does not come here: it builds the image after its hold, from the view.
#[cold]
#[inline(never)]
fn read_char_view(
    instance: &crate::server::record::RecordInstance,
    field: &str,
) -> Option<EpicsValue> {
    super::char_view::char_view(instance, field).map(super::char_view::CharView::into_chars)
}

/// Does `record_type` declare a field called `field`?
///
/// C's `dbFindFieldPart` searches `papFldDes`, which is every field the
/// `.dbd` declared including the spliced-in dbCommon and the `DBF_NOACCESS`
/// internals — exactly what `record_declaration_order` carries. A record type
/// the generated table does not know declares nothing, which is what C's
/// `!precordType` guard answers too.
/// The slot whose `get_slot_f64` is the field's value itself: a field the
/// record serves as `DBF_DOUBLE`, where the numeric funnel is the identity.
#[inline(always)]
pub(crate) fn double_slot(
    addr: crate::server::record::record_instance::FieldAddr,
) -> Option<crate::server::record::FieldSlot> {
    let desc = addr.desc?;
    (desc.dbf_type == crate::types::DbFieldType::Double && !desc.runtime_typed)
        .then_some(addr.slot()?)
}

impl PvDatabase {
    /// Get a PV value synchronously, from a thread that cannot `await`.
    ///
    /// Works from a plain thread with no runtime entered (an iocsh thread, a
    /// driver's own thread) and from a multi-threaded runtime worker; see
    /// [`crate::runtime::task::block_on_sync`] for which mechanism is used
    /// where.
    ///
    /// Kept as a distinct entry point for source compatibility with the
    /// callers that predate [`Self::get_pv`] becoming a `fn`; there is no
    /// blocking left to do, so there is no current-thread-runtime failure mode
    /// either. C `dbGetField` is likewise a plain call from any thread.
    pub fn get_pv_blocking(&self, name: impl AsRef<[u8]>) -> CaResult<EpicsValue> {
        let name = name.as_ref();
        self.get_pv(name)
    }

    /// C `dbGetField(&addr, DBR_STRING, ...)` of `name`, `live` being what was
    /// just read from it: its record renders it (a float at its PREC, an index
    /// as its state label, an array as element 0); a simple PV is rendered by
    /// the value alone.
    pub(crate) fn pv_dbr_string<N: AsRef<[u8]> + ?Sized>(
        &self,
        name: &N,
        live: &EpicsValue,
    ) -> PvString {
        let (base, field) = super::parse_pv_name(name);
        match self.get_record(base) {
            Some(rec) => self.read_link_backed(
                &rec,
                field,
                &mut std::collections::HashSet::new(),
                super::ReadPolicy::Wait,
                |reader, backing| {
                    reader
                        .source_render_of(field, live, backing)
                        .dbr_string(live.clone())
                },
            ),
            None => crate::server::record::record_instance::value_as_dbr_string(live),
        }
        .unwrap_or_default()
    }

    /// Get the current value of a PV or record field.
    /// Uses resolve_field for records (3-level priority).
    ///
    /// A long string's `VAL` comes as the record stores it, its chars;
    /// [`DbChannel`](super::db_access::DbChannel) and
    /// [`AsyncDbHandle::db_get`](super::AsyncDbHandle::db_get) read it as the
    /// type asked for.
    pub fn get_pv(&self, name: impl AsRef<[u8]>) -> CaResult<EpicsValue> {
        self.read_pv(name.as_ref()).map(|(value, _)| value)
    }

    /// [`Self::get_pv`] as `dbGet` reads the field before its conversion
    /// ([`FieldAddr::dbget_source`](crate::server::record::record_instance::FieldAddr::dbget_source)).
    pub(crate) fn get_pv_source(&self, name: &[u8]) -> CaResult<EpicsValue> {
        let (value, addr) = self.read_pv(name)?;
        Ok(match addr {
            Some(addr) => addr.dbget_source(value),
            None => value,
        })
    }

    /// The value of `name`, and its address where a record holds it.
    fn read_pv(
        &self,
        name: &[u8],
    ) -> CaResult<(
        EpicsValue,
        Option<crate::server::record::record_instance::FieldAddr>,
    )> {
        let (base, field) = super::parse_pv_name(name);

        // Check simple PVs first (exact match)
        let simple = self.simple_pv_bytes(name);
        if let Some(pv) = simple {
            return Ok((pv.get(), None));
        }

        // Records — alias-aware via `get_record` (epics-base PR #336).
        if let Some(rec) = self.get_record(base) {
            let field = rec.canonical_field(field);
            // Resolved from the cell's settled declaration, before the hold.
            let addr = crate::server::record::record_instance::FieldAddr::resolve_in(&rec, &field);
            let instance = rec.read();
            let value = self.read_resolved_field_at(&instance, &field, name, addr)?;
            return Ok((value, Some(addr)));
        }

        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// The half of [`Self::get_pv`] that runs once the name HAS resolved to a
    /// record and its field to an address — the field read itself.
    ///
    /// Split out so a caller holding the record already does not resolve the
    /// name a second time to reach it. C has the same split: `dbNameToAddr`
    /// resolves once into a `dbAddr` and every later `dbGet` reads through it,
    /// which is why a `dbGetLink` costs no name work at all.
    ///
    /// `field` is upper-case already: every caller hands it a channel name's
    /// or a parsed link's field, both normalised where they were made.
    pub(crate) fn read_resolved_field_at(
        &self,
        instance: &crate::server::record::RecordInstance,
        field: &str,
        name: &[u8],
        addr: crate::server::record::record_instance::FieldAddr,
    ) -> CaResult<EpicsValue> {
        if let Some(value) = self.read_field_at(instance, field, addr) {
            return Ok(value);
        }
        // Resolve-ok-but-read-fail is a state of its own, and one
        // `ChannelNotFound` cannot hold it. C `dbNameToAddr` resolves any
        // field the `.dbd` declares, `DBF_NOACCESS` ones included, so a
        // declared field's read reaches `dbGet` and fails THERE — its
        // validity gate refuses `field_type > DBF_DEVICE` with
        // `S_db_badDbrtype` — while an undeclared name never resolves at
        // all. `dbgf` shows the two apart: `dbgf REC.TIME` prints a type
        // header and then `failed.` (`dbTest.c:994-997`, reached only
        // because the address resolved), where `dbgf REC.NOSUCH` prints
        // "not found".
        //
        // The rule is the declaration, not the `DBF_NOACCESS` class: a
        // field this record type declares but does not serve is the same
        // state — present, unreadable — and C would likewise resolve it
        // and fail the get. Naming the class here instead would put a
        // second rule at the boundary.
        Err(if addr.declared {
            CaError::BadDbrType(format!(
                "dbGet: {} is declared but has no readable value",
                String::from_utf8_lossy(name)
            ))
        } else {
            CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned())
        })
    }

    /// [`Self::read_resolved_field_at`] as the value alone — what a link
    /// read wants, which drops the error's text unread. One frame from the
    /// address to the field's accessor, so the value is built once and
    /// handed up, not repacked through a `Result` on the way.
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    pub(crate) fn read_field_at(
        &self,
        instance: &crate::server::record::RecordInstance,
        field: &str,
        addr: crate::server::record::record_instance::FieldAddr,
    ) -> Option<EpicsValue> {
        if addr.char_view() {
            return read_char_view(instance, field);
        }
        // C's `dbGet` through the `dbAddr`: a slot is a field the record's
        // typed accessor answers, and `get_slot_f64` is `get_field` followed
        // by the numeric funnel — the identity on a field served as
        // `DBF_DOUBLE`, so for one the slot read IS the by-name read. Asked
        // ahead of the attribute test, which a slot (always a declared
        // field, `FieldAddr::resolve_in`) never reaches.
        if let Some(slot) = double_slot(addr) {
            let value = instance.record.get_slot_f64(slot).map(EpicsValue::Double);
            debug_assert!(
                matches!(
                    (&value, instance.resolve_field_upper_at(field, addr.desc)),
                    (Some(EpicsValue::Double(a)), Some(EpicsValue::Double(b))) if a.to_bits() == b.to_bits()
                ),
                "{}.{field}: get_slot_f64 disagrees with get_field",
                instance.name
            );
            return value;
        }
        instance.resolve_field_upper_at(field, addr.desc)
    }

    /// Set a PV value or record field — the C `dbPut` analogue
    /// (`dbAccess.c:1316-1419`), whole: value write + `special`/`on_put`, the
    /// value-field UDF clear, and the field's `DBE_VALUE|DBE_LOG` monitor
    /// post (`dbput_post_put_field`, suppressed only for a `pp(TRUE)` value
    /// field exactly as C's tail suppresses it). Tries record `put_field`
    /// first, then `put_common_field` as fallback.
    ///
    /// Does NOT process the record — `dbPutField`'s pp gate is
    /// [`Self::put_record_field_from_ca`] — so, as with a bare C `dbPut`, a
    /// `pp(TRUE)` value field (ai/ao/waveform VAL …) posts nothing here and a
    /// caller that needs a monitor on such a field must either drive a
    /// process or use [`Self::put_pv_and_post`].
    ///
    /// Acquires the record's advisory write gate.
    pub async fn put_pv(&self, name: impl AsRef<[u8]>, value: EpicsValue) -> CaResult<()> {
        let name = name.as_ref();
        let (base, field) = super::parse_pv_name(name);
        let held = self.lock_for_put(base, field, &value);
        let mut visited = super::ProcStack::new();
        let mut chain = PutChain::root(&mut visited);
        // `put_pv_body`'s order: a simple PV of the whole name first.
        let simple = self.simple_pv_bytes(name);
        let put = match (simple, &held.target) {
            (Some(pv), _) => put_simple_pv(&pv, value),
            (None, Some(target)) => {
                self.put_resolved_pv_body(&target.name, &target.rec, field, value, &mut chain)
            }
            (None, None) => Err(CaError::ChannelNotFound(
                String::from_utf8_lossy(name).into_owned(),
            )),
        };
        self.settle_held(held, put, chain.tail)
    }

    /// `put_pv` variant for a caller already holding the
    /// record's advisory write gate (QSRV atomic group PUT). See
    /// [`Self::put_record_field_from_ca_already_locked`].
    ///
    /// This is the whole `dbPut` body — the gate-held region, and it is a
    /// `fn`. See `acquire_put_gate`.
    pub fn put_pv_already_locked(&self, held: HeldRecord<'_>, value: EpicsValue) -> CaResult<()> {
        self.put_pv_under(held, value, |_| Ok(()))
    }

    /// [`Self::put_pv_already_locked`] with `then` run after a write that was
    /// not refused, before the gate drops.
    fn put_pv_under(
        &self,
        held: HeldRecord<'_>,
        value: EpicsValue,
        then: impl FnOnce(&GatedRecord) -> CaResult<()>,
    ) -> CaResult<()> {
        let mut visited = super::ProcStack::new();
        let mut chain = PutChain::root(&mut visited);
        let put = match &held.target {
            Some(target) => self
                .put_resolved_pv_body(&target.name, &target.rec, held.field, value, &mut chain)
                .and_then(|()| then(target)),
            None => Err(held.not_found()),
        };
        self.settle_held(held, put, chain.tail)
    }

    /// The gate a put of `value` to `record`.`field` takes — `dbScanLock`,
    /// or for a DB link field also the new target's set — for a caller that
    /// then puts through an `_already_locked` entry.
    pub fn lock_for_put<'n>(
        &self,
        record: &'n (impl AsRef<[u8]> + ?Sized),
        field: &'n str,
        value: &EpicsValue,
    ) -> HeldRecord<'n> {
        self.lock_for_put_at(PutAt::Named(record.as_ref()), field, value)
    }

    /// [`Self::lock_for_put`] on the record `at` names.
    pub(super) fn lock_for_put_at<'n>(
        &self,
        at: PutAt<'n>,
        field: &'n str,
        value: &EpicsValue,
    ) -> HeldRecord<'n> {
        let Ok(gated) = self.gate_put_at(at, field, Some(value), |name, rec, link| {
            Ok::<_, std::convert::Infallible>(self.parse_link_put(name, rec, link))
        });
        let (parses, target) = gated.map_or_else(Default::default, |(p, t)| (p, Some(t)));
        HeldRecord {
            record: at.name(),
            field,
            target,
            parses,
        }
    }

    /// C `dbPutField` with no notify, made under a hold its caller keeps:
    /// QSRV's group put ([`HeldPuts`]) and device support putting from
    /// inside a dset call's hold ([`Self::put_from_held`]). The put's own
    /// gate — `dbScanLock`, or `dbPutFieldLink`'s over the new target too —
    /// nests under that hold and drops here; the rest the caller settles
    /// once its hold allows.
    pub(super) fn put_field_held(
        &self,
        record: &[u8],
        field: &str,
        value: EpicsValue,
        split: PutSplit,
    ) -> (CaResult<()>, HeldPut) {
        let mut held = self.lock_for_put(record, field, &value);
        let mut tail = PutTail::default();
        let mut put = match &held.target {
            Some(target) => self
                .put_record_field_from_ca_body(
                    target,
                    field,
                    value,
                    NotifyRequest::None(split),
                    &mut held.parses,
                    &mut tail,
                )
                .map(|_| ())
                .map_err(PutRefused::into_error),
            None => Err(held.not_found()),
        };
        let HeldRecord { target, parses, .. } = held;
        drop(target);
        let owed = HeldPut::new(&mut put, tail, parses);
        (put, owed)
    }

    /// `record`.`field`, an alias resolved, when it is a DBF link field,
    /// which C's `dbPutField` hands to `dbPutFieldLink`
    /// (`dbAccess.c:1261-1262`).
    pub(super) fn link_field(
        &self,
        record: &[u8],
        field: &str,
    ) -> Option<(RecordName, std::sync::Arc<RecordCell>, String)> {
        let (name, rec) = self.lookup_record(record)?;
        let (field, _) =
            crate::server::record::record_instance::PutAddr::resolve_named(&rec, field).ok()?;
        crate::types::dbf_link_class(rec.rdes().record_type, &field)?;
        Some((name, rec, field.into_owned()))
    }

    /// C `dbPutField` of the DBF link field `field` of `rec` made from an
    /// entry's hold, as far as C takes it with no lock: its entry gates
    /// (`dbAccess.c:1254-1258`), then `dbPutFieldLink`'s request-type switch
    /// and `dbParseLink` (`:1087-1103`). Their refusal is the put's status.
    pub(super) fn unheld_link_put(
        &self,
        rec: &RecordCell,
        record: RecordName,
        field: &str,
        value: EpicsValue,
    ) -> CaResult<UnheldLinkPut> {
        let addr = crate::server::record::record_instance::FieldAddr::resolve_in(rec, field);
        self.check_put_field_entry(rec, addr, &rec.read(), field)?;
        let record_type = rec.rdes().record_type;
        if let Some(text) = link_put_text(record_type, field, &value)? {
            check_json_link_lookup(&self.link_list(), record_type, field, &text)
                .and_then(|()| {
                    crate::server::record::check_link_text(record_type, field, text.as_bytes())
                })
                .inspect_err(CaError::emit_put_report)?;
        }
        Ok(UnheldLinkPut {
            record,
            field: field.to_owned(),
            value,
        })
    }

    /// An [`UnheldLinkPut`] made as any link put is, holding no set.
    pub(super) fn put_unheld_link(&self, put: UnheldLinkPut) -> crate::error::DbResult {
        let UnheldLinkPut {
            record,
            field,
            value,
        } = put;
        let held = self.lock_for_put(record.as_bytes(), &field, &value);
        self.put_no_notify_under(held, (), value, PutSplit::DbPutField)
            .map_err(|e| crate::error::DbStatus::of_error(&e))
    }

    /// What the link put `put` to `canonical` makes before its gate: the
    /// text, both parses and the new dset ([`LinkPutParses`]). Empty for a put
    /// that is none ([`Self::link_put`]).
    fn parse_link_put(
        &self,
        canonical: &[u8],
        rec: &std::sync::Arc<RecordCell>,
        put: Option<&LinkPut<'_>>,
    ) -> LinkPutParses {
        let Some(LinkPut { field, text, .. }) = put else {
            return LinkPutParses::default();
        };
        if let Some(desc) =
            crate::server::record::record_instance::field_desc_in(rec.rdes().fields, field)
            && let Some(class) = crate::types::link_class_of(desc)
        {
            crate::server::record::warn_discarded_cp(
                canonical,
                desc.name,
                crate::server::record::LinkFieldType::for_class(class),
                text.as_bytes(),
            );
        }
        let value = EpicsValue::String(text.clone());
        // C `dbPutFieldLink` → `dbAddLink`: a link naming no record here is
        // CA from this put on, as at iocInit.
        let mut link = PreparedLink::for_put(rec.rdes().fields, field, &value);
        if let Some(l) = link.as_mut() {
            l.relink(|parsed| self.relink(parsed));
        }
        let mut common = PreparedCommonLink::for_put(field, &value);
        if let Some(l) = common.as_mut() {
            l.relink(|parsed| self.relink(parsed));
            l.ask_add_record(self, rec);
        }
        LinkPutParses {
            text: Some(text.clone()),
            link,
            common,
        }
    }

    /// Drop `held`'s gate, then settle the put made under it.
    fn settle_held<T, E: AsRef<CaError>>(
        &self,
        held: HeldRecord<'_>,
        put: Result<T, E>,
        tail: PutTail,
    ) -> Result<T, E> {
        let HeldRecord {
            record,
            field,
            target,
            parses,
        } = held;
        drop(target);
        drop(parses);
        self.after_put_gate(record, field, put, tail)
    }

    /// A transaction of puts under C `dbScanLockMany` over `records` (QSRV's
    /// atomic group PUT). `body` runs holding every record's gate and puts
    /// through [`HeldPuts`] to the records of `records` only; once it
    /// returns the gate drops and every put
    /// settles, in the order made — on an unwind out of `body` too. The
    /// whole transaction is one `run_blocking`, so its puts hand the worker
    /// off once, not once each.
    /// `capacity` is the put count expected, so the hold allocates nothing
    /// for the list.
    ///
    /// A [`LockedRecord`] is good for its own call only; neither of these
    /// compiles:
    ///
    /// ```compile_fail,E0521
    /// # use epics_base_rs::server::database::PvDatabase;
    /// # use epics_base_rs::types::EpicsValue;
    /// fn later_call(db: &PvDatabase) {
    ///     let mut saved = None;
    ///     db.put_many_locked(&["X"], 1, |puts| saved = puts.record(0));
    ///     db.put_many_locked(&["Y"], 1, |puts| {
    ///         let _ = puts.put_pv(saved.unwrap(), "VAL", EpicsValue::Double(1.0));
    ///     });
    /// }
    /// ```
    ///
    /// ```compile_fail,E0521
    /// # use epics_base_rs::server::database::PvDatabase;
    /// # use epics_base_rs::types::EpicsValue;
    /// fn nested_call(db: &PvDatabase) {
    ///     db.put_many_locked(&["X"], 1, |outer| {
    ///         let x = outer.record(0).unwrap();
    ///         db.put_many_locked(&["Y"], 1, |inner| {
    ///             let _ = inner.put_pv(x, "VAL", EpicsValue::Double(1.0));
    ///         });
    ///     });
    /// }
    /// ```
    pub fn put_many_locked<'a, S, R>(
        &'a self,
        records: &'a [S],
        capacity: usize,
        body: impl for<'h> FnOnce(&mut HeldPuts<'a, 'h>) -> R,
    ) -> R
    where
        S: AsRef<[u8]>,
    {
        let records = records.iter().map(AsRef::as_ref).collect();
        self.put_many_under(
            records,
            capacity,
            |records| self.lock_records(records),
            body,
        )
    }

    /// [`Self::put_many_locked`] over `lock`'s records, held through
    /// [`Self::lock_many`]: `records(index)` indexes [`super::ManyLock::records`].
    pub fn put_many_locked_with<'a, R>(
        &'a self,
        lock: &'a super::ManyLock,
        capacity: usize,
        body: impl for<'h> FnOnce(&mut HeldPuts<'a, 'h>) -> R,
    ) -> R {
        let records = lock
            .records()
            .iter()
            .map(|record| record.as_bytes())
            .collect();
        self.put_many_under(records, capacity, |_| self.lock_many(lock), body)
    }

    fn put_many_under<'a, R>(
        &'a self,
        records: Vec<&'a [u8]>,
        capacity: usize,
        gate: impl FnOnce(&[&'a [u8]]) -> super::ManyRecordWriteGuard,
        body: impl for<'h> FnOnce(&mut HeldPuts<'a, 'h>) -> R,
    ) -> R {
        crate::runtime::task::run_blocking(|| {
            let mut held = SettleOnDrop {
                gate: None,
                puts: HeldPuts {
                    db: self,
                    records,
                    owed: Vec::with_capacity(capacity),
                    _brand: std::marker::PhantomData,
                },
            };
            held.gate = Some(gate(&held.puts.records));
            body(&mut held.puts)
        })
    }

    /// Take the L1 advisory write gate a put to `rec` needs.
    ///
    /// The gate boundary of the whole put family: EVERY `_already_locked`
    /// entry is the body below this line and contains no `.await`, so an
    /// caller that already owns the gate calls the body directly and a caller
    /// that does not calls [`Self::gate_put`] first. C's shape exactly —
    /// `dbPutField` does `dbScanLock(precord)` … `dbScanUnlock(precord)`
    /// around a `dbPut` that itself never blocks (`dbAccess.c:1246-1300`).
    ///
    /// The gate a put to `rec` needs — C's
    /// `dbScanLock(precord)`, or for the link put `put` `dbPutFieldLink`'s
    /// `dbScanLockMany` over the record AND the local record the new link
    /// names (`dbAccess.c:1115-1123`). The relink that follows a link write
    /// moves records between exactly those two sets, and a mover holds the
    /// sets it moves out of (`record_lock.rs`, `Registry::place`); taking
    /// both here, in id order, is what lets the relink run inside the
    /// window as a re-entry rather than nest a second set under the first.
    ///
    /// A caller that reaches a link-field write already holding the record's
    /// set (`*_already_locked`, a deferred put-notify restart) does nest the
    /// target's set under it; C's `dbPutFieldLink` nests the same way when
    /// called under a `dbScanLock`.
    fn acquire_put_gate(
        &self,
        name: &RecordName,
        rec: &std::sync::Arc<RecordCell>,
        put: Option<&LinkPut<'_>>,
    ) -> PutGate {
        if let Some(LinkPut { link, .. }) = put {
            return PutGate::Many {
                _held: self.lock_with_link_targets(name, std::iter::once(link)),
                #[cfg(test)]
                _probe: crate::server::record::record_instance::put_gate_probe::Under::enter(),
            };
        }
        PutGate::One {
            _held: self.lock_instance(rec),
            #[cfg(test)]
            _probe: crate::server::record::record_instance::put_gate_probe::Under::enter(),
        }
    }

    /// `record` resolved once, `prepare` run on the cell it names, and the
    /// gate a put of `value` to its `field` takes ([`Self::acquire_put_gate`])
    /// taken on that same cell, so the cell a put writes is the one its gate
    /// holds. `prepare` is what C makes before `dbScanLock`, given the
    /// [`LinkPut`] the gate locks by; its refusal
    /// returns before any gate. `Ok(None)` when `record` names no record: a
    /// simple PV has no `dbCommon` and therefore no `dbScanLock` in C either.
    /// The prepared value comes first, so a caller's bindings drop the gate
    /// before it.
    fn gate_put<P, E>(
        &self,
        record: &[u8],
        field: &str,
        value: Option<&EpicsValue>,
        prepare: impl FnOnce(
            &RecordName,
            &std::sync::Arc<RecordCell>,
            Option<&LinkPut<'_>>,
        ) -> Result<P, E>,
    ) -> Result<Option<(P, GatedRecord)>, E> {
        self.gate_put_at(PutAt::Named(record), field, value, prepare)
    }

    /// [`Self::gate_put`] on the record `at` names; `Ok(None)` too for a
    /// cell destroyed since its channel was opened.
    fn gate_put_at<P, E>(
        &self,
        at: PutAt<'_>,
        field: &str,
        value: Option<&EpicsValue>,
        prepare: impl FnOnce(
            &RecordName,
            &std::sync::Arc<RecordCell>,
            Option<&LinkPut<'_>>,
        ) -> Result<P, E>,
    ) -> Result<Option<(P, GatedRecord)>, E> {
        let Some((name, rec)) = self.resolve_put_at(at) else {
            return Ok(None);
        };
        // Once, as C's `dbPutFieldLink` parses once: a retry repeats only
        // the gate ([`Self::regate_put`]).
        let put = value.and_then(|value| self.link_put(&rec, field, value));
        let prepared = prepare(&name, &rec, put.as_ref())?;
        let gate = self.acquire_put_gate(&name, &rec, put.as_ref());
        if gate_holds(&rec) {
            return Ok(Some((
                prepared,
                GatedRecord {
                    _gate: gate,
                    name,
                    rec,
                },
            )));
        }
        drop(gate);
        Ok(self
            .regate_put(name, rec, put.as_ref())
            .map(|gated| (prepared, gated)))
    }

    /// The record `at` names now.
    #[inline(always)]
    fn resolve_put_at(&self, at: PutAt<'_>) -> Option<(RecordName, std::sync::Arc<RecordCell>)> {
        match at {
            PutAt::Named(record) => self.lookup_record(record),
            // A destroyed cell stays destroyed, so a retry on it ends.
            PutAt::Cell(rec) => (!rec.read().is_destroyed())
                .then(|| (rec.name().clone(), std::sync::Arc::clone(rec))),
        }
    }

    /// [`Self::gate_put_at`] past a gate that missed `rec`: the gate again, on
    /// `rec` alone. What `prepare` made is a fact of that record (a
    /// waveform's FTVL decides what its `VAL$` is), so once it is removed
    /// the put is refused, whatever record took its name.
    #[cold]
    fn regate_put(
        &self,
        name: RecordName,
        rec: std::sync::Arc<RecordCell>,
        put: Option<&LinkPut<'_>>,
    ) -> Option<GatedRecord> {
        loop {
            if rec.read().is_destroyed() {
                return None;
            }
            let gate = self.acquire_put_gate(&name, &rec, put);
            if gate_holds(&rec) {
                return Some(GatedRecord {
                    _gate: gate,
                    name,
                    rec,
                });
            }
        }
    }

    /// [`Self::gate_record_at`] on the record `record` names.
    fn gate_record(
        &self,
        record: &[u8],
        field: &str,
        value: Option<&EpicsValue>,
    ) -> Option<GatedRecord> {
        self.gate_record_at(PutAt::Named(record), field, value)
    }

    /// The gate on the record `at` names, for a caller that holds nothing
    /// made from it: past a gate that missed, `at` resolved and the gate
    /// taken again, so a name follows a replacement of its record and a
    /// channel's cell ends with that cell.
    fn gate_record_at(
        &self,
        at: PutAt<'_>,
        field: &str,
        value: Option<&EpicsValue>,
    ) -> Option<GatedRecord> {
        loop {
            let (name, rec) = self.resolve_put_at(at)?;
            let put = value.and_then(|value| self.link_put(&rec, field, value));
            let gate = self.acquire_put_gate(&name, &rec, put.as_ref());
            if gate_holds(&rec) {
                return Some(GatedRecord {
                    _gate: gate,
                    name,
                    rec,
                });
            }
        }
    }

    /// The [`LinkPut`] a put of `value` to `rec.field` is; `None` when the
    /// field is no link field, or when the request-type switch refuses the
    /// value, which the body then refuses under the gate.
    fn link_put<'f>(
        &self,
        rec: &RecordCell,
        field: &'f str,
        value: &EpicsValue,
    ) -> Option<LinkPut<'f>> {
        let record_type = rec.rdes().record_type;
        let (field, _) = rec.put_name(field);
        let class = crate::types::dbf_link_class(record_type, &field)?;
        let text = link_put_text(record_type, &field, value).ok()??;
        let link = crate::server::record::parse_link_field(
            text.as_bytes(),
            crate::server::record::LinkFieldType::for_class(class),
        );
        Some(LinkPut { field, text, link })
    }

    /// The local record DB link `link` reaches, an alias resolved —
    /// `dbPutFieldLink`'s second lock operand. The locality rule is
    /// `db_link_targets`': only a link that resolves to a record this IOC has
    /// merges lock sets, so only such a link is locked.
    pub(super) fn local_link_target(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<RecordName> {
        let crate::server::record::ParsedLink::Db(link) = link else {
            return None;
        };
        let name = self
            .resolve_alias(&link.target().record)
            .unwrap_or_else(|| link.target().record.clone());
        self.get_record_no_resolve(&name).map(|_| name)
    }

    /// C `IOCSource::doPreProcessing` gate (pvxs `ioc/iocsource.cpp:363-372`
    /// at 0156cf0).
    ///
    /// Reject an *external* put (a PVA client put routed through QSRV or the
    /// PVA source) to a `DISP=1` record's non-DISP field
    /// (`S_db_putDisabled`), the one thing pvxs refuses before any write. No
    /// value is written — this is a precondition check only. The
    /// `Force`/`Inhibit` routes write as [`Self::put_pv`] does, the internal
    /// `dbPut` analogue, which deliberately does not gate DISP (internal
    /// link/processing puts must bypass it), so the gate lives at the
    /// external put boundary, exactly as C places `doPreProcessing` in the
    /// source layer rather than in `dbPut`. A `SPC_NOMOD` field is not
    /// refused here: the put's own `dbPut` refuses it, as `dbChannelPut`
    /// does for pvxs.
    pub async fn check_external_put_preconditions(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
    ) -> CaResult<()> {
        let record_name = record_name.as_ref();
        // A missing record is not a DISP/read-only precondition violation:
        // stay silent and let the downstream put report the not-found (for
        // QSRV, inside its own `asTrapWrite` bracket). C's `doPreProcessing`
        // only runs against an established channel — the record is
        // guaranteed present there — and a `BridgeChannel` likewise always
        // binds a real record in production.
        let Some(rec) = self.get_record(record_name) else {
            return Ok(());
        };
        let (field_upper, _) = rec.put_name(field);
        // DISP=1 blocks a put to any field except DISP itself — the shared
        // gate owner, identical to the one the CA route crosses.
        check_put_disabled(&rec.read(), &field_upper)
    }

    /// pvxs `IOCSource::doPostProcessing`'s record-side terms
    /// (`iocsource.cpp:397-403`): does a put to `record_name.field` drive a
    /// processing cycle on its own?
    ///
    /// The QSRV group PUT asks this for a member whose write bypassed
    /// [`Self::put_record_field_from_ca`] (a `+type:"proc"` trigger, or a
    /// member that is `changing` but has no writable leaf), so that route
    /// applies the SAME gate as a plain field put instead of processing
    /// unconditionally. `false` for an unknown record — there is nothing to
    /// process. Force (`record._options.process=true`) is the caller's term
    /// and is not asked about here; see `put_drives_processing_of`.
    pub fn put_drives_processing(&self, record_name: impl AsRef<[u8]>, field: &str) -> bool {
        let record_name = record_name.as_ref();
        let Some(rec) = self.get_record(record_name) else {
            return false;
        };
        let (field_upper, _) = rec.put_name(field);
        let instance = rec.read();
        put_drives_processing_of(&rec, &instance, &field_upper)
    }

    /// Is `record_name.field` a DBF link field (INLINK/OUTLINK/FWDLINK)?
    ///
    /// The one owner of the classification lookup
    /// ([`crate::types::dbf_link_class`] keyed by the record's type). C
    /// callers split on it before choosing a put entry: `dbPutField` sends
    /// link fields to `dbPutFieldLink` (`dbAccess.c:1261`), `dbProcessNotify`
    /// short-circuits them past the notify machinery (`dbNotify.c:337-354`),
    /// and pvxs QSRV picks `dbChannelPutField` over `dbChannelPut` for them
    /// (`iocsource.cpp:451-458`). Port callers with a dbPutField-shaped
    /// entry make the same split against the `dbPut`-analogue bodies' refusal
    /// (`check_not_link_field`). `false` for an unknown record or a non-link
    /// field.
    pub fn is_dbf_link_field(&self, record_name: impl AsRef<[u8]>, field: &str) -> bool {
        let record_name = record_name.as_ref();
        let Some(rec) = self.get_record(record_name) else {
            return false;
        };
        let (field, _) = rec.put_name(field);
        let guard = rec.read();
        crate::types::dbf_link_class(guard.record.record_type(), &field).is_some()
    }

    pub(super) fn put_pv_body(
        &self,
        name: &[u8],
        value: EpicsValue,
        chain: &mut PutChain<'_>,
    ) -> CaResult<()> {
        // Check simple PVs first. The lookup is its own statement so the
        // `!Send` directory guard is down before `pv.set(…).await` — see the
        // `simple_pvs` field doc in `database/mod.rs`.
        let simple = self.simple_pv_bytes(name);
        if let Some(pv) = simple {
            return put_simple_pv(&pv, value);
        }

        let (base, field) = super::parse_pv_name(name);
        self.put_record_pv_body(base, field, value, chain)
            .unwrap_or_else(|| {
                Err(CaError::ChannelNotFound(
                    String::from_utf8_lossy(name).into_owned(),
                ))
            })
    }

    /// [`Self::put_pv_body`]'s record arm; `None` when `base` names no record.
    fn put_record_pv_body(
        &self,
        base: &[u8],
        field: &str,
        value: EpicsValue,
        chain: &mut PutChain<'_>,
    ) -> Option<CaResult<()>> {
        // No `link_field_write` obligation: this body refuses every link
        // field (`check_not_link_field`), so it never changes link text, and
        // a relink on that refusal would read every record in the region —
        // the calling frame's own among them.

        // Records — alias-aware (epics-base PR #336).
        let (canonical, rec) = self.lookup_record(base)?;
        Some(self.put_resolved_pv_body(&canonical, &rec, field, value, chain))
    }

    /// [`Self::put_record_pv_body`] on the record `canonical` already
    /// resolved to `rec`; `field` as the client named it.
    fn put_resolved_pv_body(
        &self,
        canonical: &[u8],
        rec: &std::sync::Arc<RecordCell>,
        field: &str,
        value: EpicsValue,
        chain: &mut PutChain<'_>,
    ) -> CaResult<()> {
        let (field, at) =
            crate::server::record::record_instance::PutAddr::resolve_named(rec, field)?;
        crate::runtime::task::run_blocking(|| {
            self.put_record_body(canonical, rec, &field, &at, value, chain)
        })
    }

    /// [`Self::put_pv_body`] for a record already resolved — C's `dbPut` on a
    /// `dbAddr`, which `dbDbPutValue` reaches with no name work. `field` is
    /// upper-case; `canonical` is `rec`'s registered name, taken before
    /// the hold so the body allocates none under it. The gate contract is
    /// `put_pv_already_locked`'s.
    pub(super) fn put_record_body(
        &self,
        canonical: &[u8],
        rec: &std::sync::Arc<crate::server::record::RecordCell>,
        field: &str,
        at: &crate::server::record::record_instance::PutAddr,
        value: EpicsValue,
        chain: &mut PutChain<'_>,
    ) -> CaResult<()> {
        // The caller holds the advisory write gate (`dbScanLock` analogue)
        // for `canonical` — see `acquire_put_gate` — across the whole
        // `dbPut`, its special's link writes included.
        let target = PutTarget {
            name: canonical,
            rec,
            field,
            at,
        };
        let stage = self.db_put_at(
            None,
            target,
            PutSrc::Owned(value).into(),
            0,
            PutVia::DbPut,
            &mut chain.tail,
        )?;
        // `visited` is the chain the put came from, so a record active on it
        // stays active for the special's link writes.
        self.finish_put_stage(canonical, rec, stage, None, chain.visited)
    }

    /// The caller's half of a [`PutStage`]: the special's link writes, then
    /// the rest of its `dbPut`, under `held` when the caller has a frame.
    pub(super) fn finish_put_stage(
        &self,
        name: &[u8],
        rec: &std::sync::Arc<crate::server::record::RecordCell>,
        stage: PutStage<'_>,
        held: Option<&super::SetGuard>,
        visited: &mut super::ProcStack,
    ) -> CaResult<()> {
        let Some((LinkActions(actions), rest)) = stage else {
            return Ok(());
        };
        self.run_special_actions(name, rec, actions, visited);
        rest.finish(held)
    }

    /// C `dbPut` (`dbAccess.c:1319-1421`) on a resolved address: the one
    /// store every put route makes. The lean arm stores a slotted field
    /// that has no special; every other put takes C's order — special 0,
    /// convert and store, the property post, special 1 whatever the store
    /// did, then past `if (status) goto done` the udf clear and the field's
    /// post. One [`PostBurst`] carries every post of the put.
    ///
    /// `origin` tags the put's own posts for self-write filtering.
    pub(crate) fn db_put_at<'f>(
        &self,
        held: Option<&super::SetGuard>,
        target: PutTarget<'f>,
        src: PutReq<'_>,
        origin: u64,
        mut via: PutVia<'_>,
        tail: &mut PutTail,
    ) -> CaResult<PutStage<'f>> {
        use crate::server::record::CommonFieldPutResult;
        use crate::server::record::record_instance::PutFn;
        let PutTarget {
            name,
            rec,
            field,
            at,
        } = target;
        if let PutReq::Src(PutSrc::Field { rec: source, soft }) = src {
            return match put_lean_field(source, soft, target, held, origin) {
                Some(value) => {
                    self.db_put_at(held, target, PutSrc::Owned(value).into(), origin, via, tail)
                }
                None => Ok(None),
            };
        }
        let mut burst = PostBurst::new();
        let mut instance = match &mut via {
            PutVia::DbPut => rec.write_under(held),
            PutVia::DbPutField { common, .. } => hold_for_link(self, rec, common),
        };
        if !matches!(at.put(), PutFn::General) && store_lean(&mut *instance.record, at.put(), &src)
        {
            finish_put(&mut instance, field, at, &None, origin, &mut burst);
            return Ok(None);
        }
        // A scalar into the primary array field: element 0 of the buffer in
        // place, `put_array_info(paddr, 1)` (`dbAccess.c:1350-1367`).
        if at.dbaddr() && !at.field().char_view() && rec.rdes().is_primary(field, &*instance.record)
        {
            if let Some(element) = src.element() {
                let old_nord = array_nord_before_put(&instance, field);
                if instance.record.put_primary_element0(element) {
                    rec.settle_after_put(&instance, at.settle());
                    finish_put(&mut instance, field, at, &old_nord, origin, &mut burst);
                    return Ok(None);
                }
            }
        }

        let value = src.into_value();
        // `dbPutFieldLink`: the parses exist only for a link field's text.
        let changed = match &via {
            PutVia::DbPutField { link, common, .. } => link
                .as_ref()
                .map(|l| l.field())
                .or_else(|| common.as_ref().map(|c| c.field())),
            PutVia::DbPut => None,
        };
        // Refused before `dbPutSpecial(paddr, 0)` returns: neither pass runs.
        let pass0 = check_not_noaccess(field, at, &value, tail)
            .and_then(|()| match &mut via {
                PutVia::DbPut => check_not_link_field(field, at.field().desc, &value, tail)
                    .and_then(|()| check_no_mod_in_db_put(&instance, field, at, tail)),
                PutVia::DbPutField { common, .. } => {
                    gate_link(self, &mut instance, field, changed, common, at, tail)
                }
            })
            .and_then(|()| instance.special(field, false))
            .and_then(|()| linconv_special(&mut instance, field, false, &mut burst))
            .and_then(|()| special_before_put(&mut instance, field));
        if let Err(e) = pass0 {
            set_refused_processes(&mut via, rec, &instance, field);
            let link_scan = take_link_scan(&mut instance, &mut via);
            let (instance, link_scan) = self.settle_link_scan(rec, instance, link_scan);
            drop(instance);
            self.apply_common_put_result(name, link_scan);
            return Err(e);
        }

        let pre = instance.pre_put_at(field, at);
        let old_nord = array_nord_before_put(&instance, field);
        let request = if at.field().char_view() {
            put_char_view(&instance, field, value)
        } else {
            Ok(value)
        }
        .and_then(|v| dbput_request(&*instance.record, field, at, v, tail));
        // `put_common` runs its own special 1.
        let mut common_ran = false;
        let mut common_result = ScanMove::Done(CommonFieldPutResult::NoChange);
        let mut status = match request {
            Err(e) => Err(e),
            // `dbAccess.c:1362`/`:1371`: nothing converted, nothing stored.
            Ok(PutRequest::StoreNothing { alarm }) => {
                if alarm {
                    set_empty_request_alarm(&mut instance);
                }
                instance.record.on_put(field);
                Ok(())
            }
            Ok(PutRequest::Write(v)) => {
                let mut no_link = None;
                let link = match &mut via {
                    PutVia::DbPutField { link, .. } => &mut **link,
                    PutVia::DbPut => &mut no_link,
                };
                match put_declared(&mut instance, field, v.clone(), link) {
                    Ok(()) => {
                        instance.record.on_put(field);
                        Ok(())
                    }
                    Err(CaError::FieldNotFound(_)) => {
                        common_ran = true;
                        let mut no_common = None;
                        let common = match &mut via {
                            PutVia::DbPutField { common, .. } => &mut **common,
                            PutVia::DbPut => &mut no_common,
                        };
                        put_common(&mut instance, field, v, common, &mut burst, tail)
                            .map(|r| common_result = r)
                    }
                    Err(e) => Err(e),
                }
            }
        };
        // "Post property updates before second dbPutSpecial".
        if status.is_ok() {
            instance.notify_field_written_if_changed_at(&mut burst, field, at, pre);
        }
        // "Always do special processing if needed"; `status2` replaces.
        let mut actions = Vec::new();
        if !common_ran {
            let special =
                special_after_put(self, &mut instance, field, &mut actions, &mut burst, tail);
            let special = match &mut via {
                PutVia::DbPutField { common, .. } if status.is_ok() => {
                    instance.rebind_declared_device_link(common, special)
                }
                _ => special,
            };
            match special {
                Ok(r) => common_result = r,
                Err(e) => status = Err(e),
            }
        }
        // C's `cvt_dbaddr` answers from the record as each create finds it.
        rec.settle_after_put(&instance, at.settle());
        if status.is_ok()
            && let Some(change) = &mut tail.link
        {
            change.add(self, &mut instance);
        }
        // What `special()` itself commits before any status diverts `dbPut`:
        // histogram SGNL's `add_count` alarm (`histogramRecord.c:329-334`,
        // raised through `nsta`/`nsev`) and mbboDirect Bn's `udf = FALSE`
        // (`mbboDirectRecord.c:290`). VAL's own clear waits for the status.
        if instance.record.special_checks_alarms(field) {
            let inst = &mut *instance;
            inst.record.check_alarms(&mut inst.common);
            let _ = crate::server::recgbl::rec_gbl_reset_alarms(&mut inst.common);
        }
        if at.udf_defining() && !rec.rdes().is_primary(field, &*instance.record) {
            instance.common.udf = 0;
        }
        if status.is_err() {
            set_refused_processes(&mut via, rec, &instance, field);
        }

        // `scanAdd` ran inside special 1 in C, ahead of the field's post.
        let (mut instance, common_result) = self.settle_scan(rec, instance, common_result);
        let (frame, links) = partition_special_actions(actions);
        if status.is_ok() && links.0.is_empty() {
            finish_put(&mut instance, field, at, &old_nord, origin, &mut burst);
        }
        let link_scan = take_link_scan(&mut instance, &mut via);
        let (instance, link_scan) = self.settle_link_scan(rec, instance, link_scan);
        drop(instance);
        self.apply_common_put_result(name, link_scan);
        if status.is_ok() {
            self.apply_common_put_result(name, common_result);
        }
        self.run_special_actions(name, rec, frame.0, &mut super::ProcStack::new());
        // C's `asSpcAsCallback` (`asDbLib.c:107-110`) on `dbPut REC.ASG`.
        if status.is_ok() && field == "ASG" {
            crate::server::access_security::notify_asg_field_changed();
        }
        if links.0.is_empty() {
            return status.map(|()| None);
        }
        Ok(Some((
            links,
            LinkTail {
                rec: std::sync::Arc::clone(rec),
                field: std::borrow::Cow::Borrowed(field),
                at: *at,
                origin,
                old_nord,
                burst,
                status,
            },
        )))
    }

    /// Move the record between scan lists after a SCAN/PHAS put or the
    /// SIMM↔SSCN swap (`recGblCheckSimm`).
    fn apply_common_put_result(
        &self,
        name: &[u8],
        result: crate::server::record::CommonFieldPutResult,
    ) {
        use crate::server::record::CommonFieldPutResult;
        match result {
            CommonFieldPutResult::ScanChanged {
                old_scan,
                new_scan,
                phas,
            } => self.update_scan_index(name, old_scan, new_scan, phas, phas),
            CommonFieldPutResult::PhasChanged {
                scan,
                old_phas,
                new_phas,
            } => self.update_scan_index(name, scan, scan, old_phas, new_phas),
            CommonFieldPutResult::NoChange => {}
        }
    }

    /// Write a value and post it, changed or not: C's driver idiom `dbPut` +
    /// `db_post_events(DBE_VALUE|DBE_LOG)`, one post per put.
    ///
    /// Use for readback/status mirror PVs that are written by sequencer-style
    /// code and need to be visible to CA monitors without triggering record
    /// processing. Clears UDF on a value-field write, as `dbPut` does.
    ///
    /// To a simple PV it is its owner's write
    /// ([`crate::server::pv::ProcessVariable::set`]): `TypeMismatch`, storing
    /// and posting nothing, for a number the PV's type has no room for. A
    /// record's field and [`Self::put_pv`] take C's cast of it.
    ///
    /// `origin`: writer ID for self-write filtering. Subscribers with the
    /// same `ignore_origin` will skip this event. Pass 0 to disable.
    pub async fn put_pv_and_post(&self, name: impl AsRef<[u8]>, value: EpicsValue) -> CaResult<()> {
        let name = name.as_ref();
        self.put_pv_and_post_with_origin(name, value, 0).await
    }

    /// Push a monitor event holding the simple PV's *current* value
    /// but with explicit alarm severity/status. Used by the gateway
    /// to surface upstream-disconnect to downstream monitor
    /// subscribers without dropping the shadow PV (which would force
    /// downstream clients into ECA_DISCONN reconnect storms on every
    /// transient hiccup). Returns `ChannelNotFound` for record-backed
    /// PVs — those carry their own `common.sevr/stat` in record
    /// processing.
    pub fn post_alarm(&self, name: impl AsRef<[u8]>, severity: u16, status: u16) -> CaResult<()> {
        let name = name.as_ref();
        let simple = self.inner.simple_pvs.lock().get(name).cloned();
        if let Some(pv) = simple {
            pv.post_alarm(severity, status);
            return Ok(());
        }
        Err(crate::error::CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// Store a full snapshot (value + alarm status/severity + timestamp) on
    /// a simple PV and post it to every value, log and alarm monitor
    /// ([`crate::server::pv::ProcessVariable::set_snapshot`], which refuses
    /// what [`Self::put_pv_and_post`] does). Returns `ChannelNotFound` for
    /// record-backed PVs (those carry their own alarm engine).
    pub async fn put_pv_and_post_snapshot(
        &self,
        name: impl AsRef<[u8]>,
        snapshot: Snapshot,
    ) -> CaResult<()> {
        let name = name.as_ref();
        let simple = self.inner.simple_pvs.lock().get(name).cloned();
        if let Some(pv) = simple {
            return pv.set_snapshot(snapshot).map_err(|_| not_its_type(&pv));
        }
        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// Install upstream `DBR_CTRL_*` metadata (display / control limits,
    /// enum labels) on a shadow simple PV WITHOUT posting an event.
    ///
    /// The CA gateway calls this once on upstream connect, after its initial
    /// `DBR_CTRL_*` get, so a later downstream `DBR_CTRL_*` / `DBR_GR_*` read
    /// returns the real limits instead of zeroed ones. No `DBE_PROPERTY`
    /// monitor event fires — nothing has *changed* yet, this only seeds the
    /// attribute cache. Mirrors C `gatePvData::getCB` → `runDataCB` →
    /// `vc->setPvData(dd)` (`gatePv.cc:1693-1695`), which seeds the property
    /// cache from the initial control get in both cache modes before any
    /// monitor is enabled.
    ///
    /// Returns `ChannelNotFound` for record-backed PVs — those own their own
    /// metadata via record processing and are not gateway shadow PVs.
    pub async fn set_pv_metadata(
        &self,
        name: impl AsRef<[u8]>,
        snapshot: &Snapshot,
    ) -> CaResult<()> {
        let name = name.as_ref();
        let simple = self.inner.simple_pvs.lock().get(name).cloned();
        if let Some(pv) = simple {
            pv.set_metadata(metadata_from_snapshot(snapshot));
            return Ok(());
        }
        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// Refresh a shadow simple PV's upstream metadata AND post a
    /// `DBE_PROPERTY` monitor event carrying `snapshot` to downstream
    /// property subscribers.
    ///
    /// `snapshot` is the decoded upstream `DBR_CTRL_*` property event: it
    /// carries the control value and the upstream `status` / `severity`,
    /// and (because control DBR structs carry no timestamp) an undefined
    /// timestamp the caller must NOT replace with a fresh wall-clock. The
    /// gateway's property monitor calls this on every upstream
    /// `DBE_PROPERTY` event, mirroring C `gatePvData::propEventCB` →
    /// `runDataCB` + `setPvData` + `runValueDataCB` +
    /// `vcPostEvent(propertyEventMask())` (`gatePv.cc:1571-1607`): the
    /// attribute cache is refreshed and a property event is posted with the
    /// upstream alarm state preserved (`setStatSevr`) and the undefined
    /// control-DBR timestamp left as-is (`gatePv.cc:1594-1595`).
    ///
    /// Returns `ChannelNotFound` for record-backed PVs, and `TypeMismatch`,
    /// changing and posting nothing, for a value that
    /// [`crate::server::pv::ProcessVariable::set`] refuses.
    pub async fn post_pv_property(
        &self,
        name: impl AsRef<[u8]>,
        snapshot: Snapshot,
    ) -> CaResult<()> {
        let name = name.as_ref();
        let simple = self.inner.simple_pvs.lock().get(name).cloned();
        if let Some(pv) = simple {
            return pv
                .refresh_property(metadata_from_snapshot(&snapshot), snapshot)
                .map_err(|_| not_its_type(&pv));
        }
        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// Like `put_pv_and_post` but with explicit origin tag.
    pub async fn put_pv_and_post_with_origin(
        &self,
        name: impl AsRef<[u8]>,
        value: EpicsValue,
        origin: u64,
    ) -> CaResult<()> {
        let name = name.as_ref();
        let (base, field) = super::parse_pv_name(name);
        // `put_pv_and_post_gated` refuses every link field.
        let mut tail = PutTail::default();
        let put = self
            .put_pv_and_post_gated(name, value, origin, &mut tail)
            .await;
        self.after_put_gate(base, field, put, tail)
    }

    async fn put_pv_and_post_gated(
        &self,
        name: &[u8],
        value: EpicsValue,
        origin: u64,
        tail: &mut PutTail,
    ) -> CaResult<()> {
        let (base, field) = super::parse_pv_name(name);

        // Simple-PV path: PVs registered via `add_pv` (e.g. CA gateway
        // shadow PVs, IOCsh stats PVs) are stored in `simple_pvs`,
        // not `records`. Without this branch the function would
        // silently return `ChannelNotFound` for every gateway-mirrored
        // PV — `ProcessVariable::set_with_origin` already does the
        // notify-subscribers fan-out internally (tagging the event with
        // `origin`, same self-write contract as the record branch) so
        // all we need here is to delegate.
        let simple = self.simple_pv_bytes(name);
        if let Some(pv) = simple {
            return pv
                .set_with_origin(value, origin)
                .map_err(|_| not_its_type(&pv));
        }

        // A public record-write API takes the same advisory write gate
        // (`dbScanLock` analogue) as every other put, held across the
        // whole `dbPut`, so a gateway or sequencer write cannot land
        // between the member writes of an atomic group.
        let gated = self.gate_put(base, field, Some(&value), |_, rec, _| {
            crate::server::record::record_instance::PutAddr::resolve_named(rec, field)
        })?;
        if let Some(((field, at), held)) = gated {
            let GatedRecord {
                name: canonical,
                rec,
                ..
            } = &held;
            let target = PutTarget {
                name: canonical,
                rec,
                field: &field,
                at: &at,
            };
            let stage = self.db_put_at(
                None,
                target,
                PutSrc::Owned(value).into(),
                origin,
                PutVia::DbPut,
                tail,
            )?;
            self.finish_put_stage(canonical, rec, stage, None, &mut super::ProcStack::new())?;
            // The driver idiom `dbPut` + `db_post_events(DBE_VALUE|DBE_LOG)`:
            // `dbPut` posts every field but a `pp(TRUE)` value field
            // (`dbAccess.c:1411-1414`), so this post is that field's, once
            // per put, changed or not.
            if at.post_suppressed() {
                rec.write().notify_field_with_origin(
                    &field,
                    crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
                    origin,
                );
            }
            return Ok(());
        }

        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// Execute the link writes a record's `special()` queued
    /// ([`Record::take_special_actions`](crate::server::record::Record::take_special_actions)).
    ///
    /// The single consumer: every `dbPut` path in this module calls it once, at
    /// the end of the put and before any `pp(TRUE)` process cycle, which is
    /// where C runs them (`dbPut` → `dbPutSpecial(paddr, 1)` → `dbPutLink`,
    /// with `dbProcess` still ahead in `dbPutField`). The put is the root of the
    /// chain these writes start, so they get a fresh visited set, exactly like a
    /// client put entering `process_record_with_links`.
    ///
    /// Must be called with no record lock held: a `WriteDbLink` can process its
    /// target, which re-enters the database.
    ///
    /// # Synchronous, and it has to stay that way
    ///
    /// This whole tail runs inside the caller's L1 gate window, and L1 is a
    /// blocking priority-inheritance mutex whose guard is `!Send`
    /// (`server::database::record_lock`). An `.await` anywhere reachable from
    /// here is therefore a compile error at the spawn sites, not a review
    /// finding.
    ///
    /// The one call that used to make it a genuine suspension is gone:
    /// `write_out_link_value` → `write_external_pv` does not call
    /// `LinkSet::put_value` from this thread. It stages the write on the
    /// database's link-put queue and returns, exactly as C `dbCaPutLink`
    /// stages into `pca->pputNative`, calls `addAction` and returns
    /// (`dbCa.c:515-602`); the CA / pva round trip runs on the
    /// queue's owner task, C's `dbCaTask` (`dbCa.c:1161-1183`). See
    /// [`super::link_put_queue`]. What is left inside the window is the
    /// re-entrant database work C also does under `dbScanLock`:
    /// `execute_process_actions` → `write_out_link_value` →
    /// `write_db_link_value` re-entering `put_pv_already_locked` and
    /// `process_target_at`, plus the cached-state `LinkSet::put_admission` probe
    /// both production lsets answer from a map lookup and an atomic — C's
    /// `if (!pca->isConnected …)` (`dbCa.c:529-532`).
    fn run_special_actions(
        &self,
        record_name: &[u8],
        rec: &std::sync::Arc<crate::server::record::RecordCell>,
        actions: Vec<crate::server::record::ProcessAction>,
        visited: &mut super::ProcStack,
    ) {
        if actions.is_empty() {
            return;
        }
        self.execute_process_actions(record_name, rec, actions, visited);
    }

    /// CA client's unified entry point for record field put.
    /// Handles DISP/PROC/PACT/LCNT checks, field put, device write, and Passive process.
    ///
    /// Acquires the record's advisory write gate
    /// (`dbScanLock` analogue) for the duration of the write.
    ///
    /// A refusal drops the completion of any process it still drove; a
    /// caller that answers a put callback uses
    /// [`Self::put_record_field_notify`].
    ///
    /// Dropping the returned [`ProcessCompletion::Async`] cancels the put: if
    /// it is still queued behind the record's owner, it is never written. A
    /// caller that does not wait for it uses
    /// [`Self::put_record_field_from_ca_no_notify`].
    ///
    /// [`ProcessCompletion::Async`]: crate::server::record::ProcessCompletion::Async
    pub async fn put_record_field_from_ca(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        value: EpicsValue,
    ) -> CaResult<crate::server::record::ProcessCompletion> {
        self.put_record_field_notify(record_name, field, value)
            .await
            .map_err(PutRefused::into_error)
    }

    /// [`Self::put_record_field_from_ca`], keeping on a refusal the
    /// completion of the process the put still drove: a caller that answers
    /// a put callback answers the error when that settles, as C does. Dropping
    /// the completion cancels the put, as it does there.
    pub async fn put_record_field_notify(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        value: EpicsValue,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        self.put_notify_at(PutAt::Named(record_name.as_ref()), field, value)
    }

    /// [`Self::put_record_field_notify`] to the record `at` names.
    pub(super) fn put_notify_at(
        &self,
        at: PutAt<'_>,
        field: &str,
        value: EpicsValue,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        let held = self.lock_for_put_at(at, field, &value);
        self.put_record_field_notify_already_locked(held, value)
    }

    /// Variant for a caller that already owns the target
    /// record's advisory write gate — the QSRV atomic group PUT,
    /// which acquired every member-record gate up-front via
    /// [`Self::lock_records`]. The per-record gate is NOT reentrant, so the
    /// atomic group path MUST use this `_already_locked` entry to avoid
    /// dead-locking on its own `ManyRecordWriteGuard`. Dropping the
    /// completion cancels the put, as in [`Self::put_record_field_from_ca`].
    pub fn put_record_field_from_ca_already_locked(
        &self,
        held: HeldRecord<'_>,
        value: EpicsValue,
    ) -> CaResult<crate::server::record::ProcessCompletion> {
        self.put_record_field_notify_already_locked(held, value)
            .map_err(PutRefused::into_error)
    }

    /// [`Self::put_record_field_from_ca_already_locked`], keeping a refused
    /// put's completion as [`Self::put_record_field_notify`] does. Dropping
    /// the completion cancels the put here too.
    pub fn put_record_field_notify_already_locked(
        &self,
        mut held: HeldRecord<'_>,
        value: EpicsValue,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        let mut tail = PutTail::default();
        let put = match &held.target {
            Some(target) => self.put_record_field_from_ca_body(
                target,
                held.field,
                value,
                NotifyRequest::New,
                &mut held.parses,
                &mut tail,
            ),
            None => Err(held.not_found().into()),
        };
        self.settle_held(held, put, tail)
    }

    /// Fire-and-forget variant — C `dbPutField` semantics: the put
    /// processes the record but creates NO put-notify wait-set (C
    /// builds a `putNotify` only in `dbPutNotify`, i.e. for
    /// WRITE_NOTIFY). A caller that does not await the returned
    /// receiver MUST use this entry: parking a wait-set whose receiver
    /// is dropped occupies `RecordInstance::notify` until the record's
    /// async work ends (a motor's whole motion), failing every
    /// legitimate WRITE_NOTIFY on the record with ECA_PUTCBINPROG in
    /// the meantime.
    pub async fn put_record_field_from_ca_no_notify(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        value: EpicsValue,
    ) -> CaResult<()> {
        let record_name = record_name.as_ref();
        self.put_record_field_from_ca_no_notify_with_origin(record_name, field, value, 0)
            .await
    }

    /// [`Self::put_record_field_from_ca_no_notify`] for an in-process writer
    /// with a self-write-filtering origin (a ported SNL state machine's
    /// `DbChannel`): every event the put's synchronous process cascade posts
    /// is tagged with `origin`, so the writer's own filtered subscriptions
    /// skip them. The ambient scope is sound here because the body below is
    /// fully synchronous — there is no await between entering the scope and
    /// the cascade's last post.
    pub async fn put_record_field_from_ca_no_notify_with_origin(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        value: EpicsValue,
        origin: u64,
    ) -> CaResult<()> {
        self.put_no_notify_at(PutAt::Named(record_name.as_ref()), field, value, origin)
    }

    /// [`Self::put_record_field_from_ca_no_notify_with_origin`] to the
    /// record `at` names.
    pub(super) fn put_no_notify_at(
        &self,
        at: PutAt<'_>,
        field: &str,
        value: EpicsValue,
        origin: u64,
    ) -> CaResult<()> {
        let held = self.lock_for_put_at(at, field, &value);
        let scope = crate::server::record::ambient_write_origin_scope(origin);
        self.put_no_notify_under(held, scope, value, PutSplit::DbPutField)
    }

    /// What a put owes once its gate is down: the errlog line a refused put
    /// still carries, its link change ([`super::LinkChange::finish`]), and
    /// the work its `special()` left ([`AfterGate`]).
    fn after_put_gate<T, E: AsRef<CaError>>(
        &self,
        record_name: &[u8],
        field: &str,
        put: Result<T, E>,
        tail: PutTail,
    ) -> Result<T, E> {
        if let Err(e) = &put {
            e.as_ref().emit_put_report();
        }
        self.settle_put(record_name, field, tail);
        put
    }

    /// [`Self::after_put_gate`] past the report: the put's link change,
    /// refused past its removal (`dbRemoveLink`, `dbAccess.c:1167-1168`) or
    /// not, and its `special()`'s work.
    fn settle_put(&self, record_name: &[u8], field: &str, tail: PutTail) {
        if let Some(report) = tail.report {
            self.emit_put_report(record_name, field, report);
        }
        if let Some(change) = tail.link {
            change.finish(self, record_name);
        }
        if let Some(work) = tail.after {
            work.run(self);
        }
    }

    /// Print the report of a put made inside a process cycle, under the
    /// cycle's hold, as C prints it under `dbScanLock`.
    #[cold]
    #[inline(never)]
    pub(crate) fn emit_cycle_report(&self, record_name: &[u8], field: &str, tail: PutTail) {
        debug_assert!(tail.link.is_none(), "a cycle's dbPut changed a link");
        if let Some(report) = tail.report {
            self.emit_put_report(record_name, field, report);
        }
    }

    /// Print the report a put made under its hold, naming the record as C's
    /// `prec->name` does: canonical, whatever alias the put used.
    #[cold]
    #[inline(never)]
    pub(super) fn emit_put_report(&self, record_name: &[u8], field: &str, report: PutReport) {
        match self.lookup_record(record_name) {
            Some((name, rec)) => report.emit(&name.to_str_lossy(), &rec.put_name(field).0),
            None => report.emit(
                &String::from_utf8_lossy(record_name),
                &crate::server::record::record_instance::upper_field(field),
            ),
        }
    }

    /// The one router for an EXTERNAL client PUT that carries pvxs's
    /// `record._options.process` / `.block` terms — QSRV's whole
    /// `onPut` decision tree (`ioc/singlesource.cpp:346-384`,
    /// `ioc/iocsource.cpp:397-419`) in one place, so the QSRV bridge
    /// channel and the native PVA source cannot disagree about what
    /// `process=false` or `block=true` means.
    ///
    /// A DBF link field ignores the requested mode: pvxs sends it down
    /// `dbPutField` whatever the client asked (`iocsource.cpp:451-458`,
    /// `dbNotify.c:337-354`), and the `dbPut`-analogue bodies refuse link
    /// fields outright, so the Passive route is the only one that can
    /// carry it.
    ///
    /// `doPreProcessing`'s one gate (`DISP` → `S_db_putDisabled`) runs here
    /// for every mode. The Passive route re-checks it inside
    /// `put_record_field_from_ca`, but the Force / Inhibit routes write as
    /// `put_pv` does — the internal `dbPut` analogue, which by design does not
    /// gate `DISP` — so the gate has to be at this boundary for the
    /// invariant to hold by construction. A `SPC_NOMOD` field is refused by
    /// every route's `dbPut`, which reports it once. A caller that needs the
    /// DISP rejection to precede its own ACF check (pvxs runs
    /// `doPreProcessing` before `doFieldPreProcessing`) still calls
    /// [`Self::check_external_put_preconditions`] itself; the check is
    /// idempotent.
    pub async fn put_field_from_client(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        value: EpicsValue,
        process: ProcessMode,
        block: bool,
    ) -> CaResult<()> {
        self.start_put_field_from_client(record_name.as_ref(), field, value, process, block)
            .await
            .settled()
            .await
    }

    /// [`Self::put_field_from_client`] up to where pvxs's `dbProcessNotify`
    /// returns (`ioc/singlesource.cpp:361-368`): written, its processing
    /// started, a blocking put's completion still to await.
    pub async fn start_put_field_from_client<'a>(
        &'a self,
        record_name: &'a [u8],
        field: &str,
        value: EpicsValue,
        process: ProcessMode,
        block: bool,
    ) -> ClientPutStarted<'a> {
        let process = if self.is_dbf_link_field(record_name, field) {
            ProcessMode::Passive
        } else {
            process
        };
        if let Err(e) = self
            .check_external_put_preconditions(record_name, field)
            .await
        {
            return ClientPutStarted::finished(Err(e));
        }
        if block && process != ProcessMode::Inhibit {
            // pvxs hands every blocking put that may process to
            // `dbProcessNotify` as `putProcessRequest`
            // (`singlesource.cpp:347-368`), which processes only for PROC or
            // a pp field of a Passive record (`dbNotify.c:243-247`):
            // `process=true` does not force it.
            // A refusal that still processed is answered when that settles,
            // as pvxs `doneCallback` answers `notifyError`.
            let (completion, status) = crate::server::record::PutRefused::outcome(
                self.put_record_field_notify(record_name, field, value)
                    .await,
            );
            let settling = match completion {
                crate::server::record::ProcessCompletion::Async(callback) => {
                    Settling::Processing(callback)
                }
                _ => Settling::Nothing,
            };
            return ClientPutStarted::settling(settling, status);
        }
        ClientPutStarted::finished(match process {
            ProcessMode::Inhibit => {
                self.put_pv([record_name, b".", field.as_bytes()].concat(), value)
                    .await
            }
            ProcessMode::Passive => {
                let held = self.lock_for_put(record_name, field, &value);
                self.put_no_notify_under(held, (), value, PutSplit::PvxsPostProcessing)
            }
            ProcessMode::Force => {
                // One `DBLocker` spans the write and `doPostProcessing`
                // (`singlesource.cpp:371-383`).
                let held = self.lock_for_put(record_name, field, &value);
                self.put_pv_under(held, value, |target| {
                    self.put_driven_process_by(
                        &target.name,
                        &target.rec,
                        ProcessDriver::Put(PutSplit::PvxsPostProcessing),
                    )
                })
            }
        })
    }

    /// A blocking external put that marked no value: pvxs sends it to
    /// `dbProcessNotify` as `processRequest` (`ioc/singlesource.cpp:363-368`),
    /// which writes and processes nothing but replies only once the record
    /// is free of an in-flight cycle or another notify (`dbNotify.c:213-231`).
    pub async fn notify_unwritten_from_client(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
    ) -> CaResult<()> {
        self.start_notify_unwritten_from_client(record_name.as_ref(), field)
            .await
            .settled()
            .await
    }

    /// [`Self::notify_unwritten_from_client`] up to where pvxs's
    /// `dbProcessNotify` returns: the wait queued, its answer still to await.
    pub async fn start_notify_unwritten_from_client<'a>(
        &'a self,
        record_name: &'a [u8],
        field: &str,
    ) -> ClientPutStarted<'a> {
        if let Err(e) = self
            .check_external_put_preconditions(record_name, field)
            .await
        {
            return ClientPutStarted::finished(Err(e));
        }
        let Some(held) = self.gate_record(record_name, "", None) else {
            return ClientPutStarted::finished(Err(channel_not_found(record_name, field)));
        };
        let mut guard = held.rec.write();
        if !guard.notify_put_is_owned() {
            return ClientPutStarted::finished(Ok(()));
        }
        let (tx, rx) = crate::runtime::sync::oneshot::channel();
        let notify = NotifyWaitSet::for_put(&held.name, tx, self.async_handle());
        let callback = PutCallback::new(rx, &notify);
        guard.queue_notify_put(crate::server::record::DeferredNotify::Wait { notify });
        drop(guard);
        drop(held);
        ClientPutStarted::settling(Settling::Waiting(callback), Ok(()))
    }

    /// An external non-blocking put that writes nothing but still owes its
    /// post-processing: pvxs's `putArray` of a null array returns before any
    /// `dbPut` (`ioc/iocsource.cpp:542-543`) and `doPostProcessing` runs as
    /// for any put (`:397-419`).
    pub async fn process_field_from_client(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        process: ProcessMode,
    ) -> CaResult<()> {
        let record_name = record_name.as_ref();
        self.check_external_put_preconditions(record_name, field)
            .await?;
        let drive = match process {
            ProcessMode::Inhibit => false,
            ProcessMode::Force => true,
            ProcessMode::Passive => self
                .get_record(record_name)
                .is_some_and(|rec| put_drives_processing_of(&rec, &rec.read(), field)),
        };
        if drive {
            self.put_driven_process(record_name, PutSplit::PvxsPostProcessing)
                .await
        } else {
            Ok(())
        }
    }

    /// C `dbPut`'s alarm-acknowledge interception (`dbAccess.c:1331-1335`) —
    /// the ONLY route that may change ACKS/ACKT at runtime.
    ///
    /// ```c
    /// if (dbrType == DBR_PUT_ACKT && field_type <= DBF_DEVICE)
    ///     return putAckt(paddr, pbuffer, 1, 1, 0);
    /// else if (dbrType == DBR_PUT_ACKS && field_type <= DBF_DEVICE)
    ///     return putAcks(paddr, pbuffer, 1, 1, 0);
    /// ```
    ///
    /// The dispatch is on the DBR *request type*, not on the field: a CA client
    /// acknowledges by sending `DBR_PUT_ACKS` down its ordinary `REC` (VAL)
    /// channel. It sits ABOVE the `SPC_NOMOD` gate, which is why
    /// `caput REC.ACKS 2` is refused by C ("Write access denied", verified on
    /// softIoc 7.0.10) while `ca_put(DBR_PUT_ACKS, REC)` clears the alarm.
    ///
    /// The put-disable gate is still crossed: C tests `precord->disp` in
    /// `dbPutField`, above `dbPut` (`dbAccess.c:1255-1257`), so an ack to a
    /// `DISP=1` record is refused. `field` is the channel's field — only the
    /// DISP gate looks at it, exactly as in C.
    ///
    /// No process cycle: `dbPut` returns straight from `putAckt`/`putAcks`, and
    /// `dbPutField`'s reprocess condition requires `dbrType < DBR_PUT_ACKT`.
    pub async fn put_alarm_ack_from_ca(
        &self,
        record_name: impl AsRef<[u8]>,
        field: &str,
        ack: crate::server::record::AlarmAck,
        value: u16,
    ) -> CaResult<()> {
        self.put_alarm_ack_at(PutAt::Named(record_name.as_ref()), field, ack, value)
    }

    /// [`Self::put_alarm_ack_from_ca`] to the record `at` names.
    pub(super) fn put_alarm_ack_at(
        &self,
        at: PutAt<'_>,
        field: &str,
        ack: crate::server::record::AlarmAck,
        value: u16,
    ) -> CaResult<()> {
        let held = self
            .gate_record_at(at, "", None)
            .ok_or_else(|| channel_not_found(at.name(), field))?;
        let field_upper = held.rec.canonical_field(field);
        let addr =
            crate::server::record::record_instance::FieldAddr::resolve_in(&held.rec, &field_upper);

        let mut instance = held.rec.write();
        self.check_put_field_entry(&held.rec, addr, &instance, &field_upper)?;
        match ack {
            crate::server::record::AlarmAck::Transient => instance.put_ackt(value),
            crate::server::record::AlarmAck::Severity => instance.put_acks(value),
        }
        Ok(())
    }

    /// Fire-and-forget + caller-held gate: see
    /// [`Self::put_record_field_from_ca_no_notify`] and
    /// [`Self::put_record_field_from_ca_already_locked`].
    pub fn put_record_field_from_ca_no_notify_already_locked(
        &self,
        held: HeldRecord<'_>,
        value: EpicsValue,
    ) -> CaResult<()> {
        self.put_no_notify_under(held, (), value, PutSplit::DbPutField)
    }

    /// The no-notify body under `held`; `scope` ends, then the gate drops,
    /// then the put settles.
    fn put_no_notify_under<S>(
        &self,
        mut held: HeldRecord<'_>,
        scope: S,
        value: EpicsValue,
        split: PutSplit,
    ) -> CaResult<()> {
        let mut tail = PutTail::default();
        let put = match &held.target {
            Some(target) => self
                .put_record_field_from_ca_body(
                    target,
                    held.field,
                    value,
                    NotifyRequest::None(split),
                    &mut held.parses,
                    &mut tail,
                )
                .map(|_| ())
                .map_err(PutRefused::into_error),
            None => Err(held.not_found()),
        };
        drop(scope);
        self.settle_held(held, put, tail)
    }

    /// C `dbProcessNotify` with `processGetRequest` (`dbtpn` with no value,
    /// `dbNotify.c:607`): process a Passive record with a put-notify wait-set
    /// and return the completion receiver; any other record completes at once
    /// (`dbNotify.c:248-250`).
    ///
    /// The completion fires only after the record's whole processing chain —
    /// including async device work (a motor move, an asyn-backed AO) —
    /// settles. A fully synchronous chain returns `Sync` (the wait-set already
    /// drained); an async record returns `Async(rx)` for the caller to await.
    /// A notify already in flight on the record does not refuse this one: it
    /// joins the record's restart queue and replays when the record frees,
    /// which is C's only outcome here. Dropping the returned completion
    /// cancels it: a request still queued then never processes.
    pub async fn process_record_with_notify(
        &self,
        record_name: impl AsRef<[u8]>,
    ) -> CaResult<crate::server::record::ProcessCompletion> {
        let record_name = record_name.as_ref();
        // The gate wraps the install AND the cycle it arms, as C's does:
        // `dbProcessNotify` takes `dbScanLock(precord)` (dbNotify.c:355) and
        // `processNotifyCommon` assigns `precord->ppn` and calls `dbProcess`
        // before the matching `dbScanUnlock` (`:257-262`). Installing ahead of
        // the gate let a gate-holding put's cycle reach `end_process_cycle`
        // on a slot it did not fill, `take` this client's wait-set and `leave`
        // it -- firing a `block=true` completion for a cycle the client never
        // requested, and leaving this one to run unarmed.
        let (installed, callback) = {
            let held = self.gate_record(record_name, "", None).ok_or_else(|| {
                CaError::ChannelNotFound(String::from_utf8_lossy(record_name).into_owned())
            })?;
            let (tx, rx) = crate::runtime::sync::oneshot::channel();
            let notify = NotifyWaitSet::for_put(&held.name, tx, self.async_handle());
            let callback = PutCallback::new(rx, &notify);
            let installed = self.install_notify_and_process_already_locked(
                &held,
                notify,
                NotifyArrival::Fresh,
                ChainPuts::default(),
            )?;
            (installed, callback)
        };
        let owed = match installed {
            NotifyInstall::Settled => None,
            _ => Some(callback),
        };
        Ok(crate::server::record::ProcessCompletion::from_signal(owed))
    }

    /// C `dbPutField`'s put-driven process decision (`dbAccess.c:1264-1277`).
    ///
    /// Reached once the put has selected the record for processing — the `PROC`
    /// field, or a `pp(TRUE)` field on a Passive record. C then splits on PACT:
    ///
    /// * **async-active** — C sets `rpro = TRUE` and does NOT call `dbProcess`.
    ///   `recGblFwdLink` (`recGbl.c:296-300`) consumes RPRO when the device
    ///   round trip completes and queues `scanOnce`, so the value this put just
    ///   wrote still reaches the device, one cycle later. Calling `dbProcess`
    ///   here instead lands in dbProcess's own PACT guard, which bumps LCNT and
    ///   after MAX_LOCK raises SCAN_ALARM — an alarm C never raises for a client
    ///   put — while dropping the deferred reprocess entirely: on two rapid
    ///   puts to a Passive async output, C writes both values to the device and
    ///   the port wrote only the first.
    /// * **idle** — C sets `putf = TRUE` (the put-driven marker, cleared at the
    ///   tail of the process cycle / in `complete_async_record_inner`, both the
    ///   `recGblFwdLink:302` analogue) and calls `dbProcess`.
    ///
    /// Single owner of that decision for every external put: the `PROC`
    /// intercept and the `pp`-field route in
    /// [`Self::put_record_field_from_ca`] both go through it, so neither can
    /// drift from C's rule or from each other. The DB-link propagation path
    /// applies the same PACT→RPRO rule at its own targets
    /// (`processing.rs:4781-4790`, `:5783-5792`, `links.rs:1519`).
    ///
    /// Two entries, one rule. `put_driven_process` acquires `record_name`'s
    /// advisory write gate (the `dbScanLock` analogue) itself;
    /// [`Self::put_driven_process_already_locked`] is for a caller that
    /// already owns it — `_record_gate` on the CA put path, or the QSRV
    /// atomic group's `lock_records` epoch. The gate is not
    /// reentrant, so a caller holding it MUST take the `_already_locked`
    /// entry.
    ///
    /// QSRV's group PUT is the second external caller (pvxs
    /// `IOCSource::doPostProcessing`, `iocsource.cpp:397-420`, whose PACT
    /// branch is this same RPRO deferral): it reaches the decision by its own
    /// route — `record._options.process`, a `+type:"proc"` member, a `pp` field
    /// — but once the answer is "process", the transition is this owner's, in
    /// both gate modes.
    /// The PACT (RPRO) branch is success, as it is in C: `dbPutField` returns
    /// the `dbProcess` status only on the branch that ran it.
    pub async fn put_driven_process(
        &self,
        record_name: impl AsRef<[u8]>,
        split: PutSplit,
    ) -> CaResult<()> {
        let Some(held) = self.gate_record(record_name.as_ref(), "", None) else {
            return Ok(());
        };
        self.put_driven_process_by(&held.name, &held.rec, ProcessDriver::Put(split))
    }

    /// [`Self::put_driven_process`] for a caller that already owns the
    /// record's advisory write gate. The gate-held body — no `.await`.
    pub fn put_driven_process_already_locked(
        &self,
        record_name: impl AsRef<[u8]>,
        split: PutSplit,
    ) -> CaResult<()> {
        let Some((name, rec)) = self.lookup_record(record_name) else {
            return Ok(());
        };
        self.put_driven_process_by(&name, &rec, ProcessDriver::Put(split))
    }

    /// The body of both, and of a put-notify's process.
    fn put_driven_process_by(
        &self,
        record_name: &[u8],
        rec: &RecordCell,
        driver: ProcessDriver,
    ) -> CaResult<()> {
        crate::runtime::task::run_blocking(|| {
            let gate = super::FrameGate::of_held(rec.lock_record());
            if !db_process_claim(rec, gate.set(), driver) {
                return Ok(());
            }
            let mut visited = crate::server::database::ProcStack::new();
            self.process_record_with_links_already_locked(record_name, &mut visited)
        })
    }

    /// C `restartCheck` (dbNotify.c:149-170) plus the restarted
    /// `processNotifyCommon` it queues: pop the oldest put-notify waiting on
    /// `record_name` and replay it whole — value, process, callback.
    ///
    /// The pop happens **after** the record's advisory write gate is taken and
    /// **before** the replay releases it, so the promoted put owns the record
    /// across the whole promotion, as C's `precord->ppn = pfirst` does. Without
    /// that, a client put arriving in the gap would take the record and the
    /// longer-waiting notify would end up behind it.
    ///
    /// The replay goes back through the ordinary put entry, so if the record has
    /// ALREADY gone active again (a scan fired between the completion and this
    /// replay), the same test queues it once more rather than writing into a
    /// busy record — the deferral is closed under its own restart. Called only
    /// from `PvDatabase::apply_pact_exit`, the single drain owner.
    pub(crate) async fn restart_next_notify_put(&self, record_name: &[u8]) {
        use crate::server::record::{DeferredNotify, ScanType};
        // One entry per callback, as C queues one `callbackRequest` per restart
        // (`restartCheck`, dbNotify.c:169): an entry that drives a cycle leaves
        // the next to that cycle's end (`:463-465`), one that drives none hands
        // it on through a fresh callback (`:263-264`).
        //
        // The clients already hold their receivers; a failure here (record gone,
        // field refused) must still release them, which dropping the wait-sets
        // does — the same completion a `dbNotifyCancel` gives the C client.
        let (rec, hands_on, put) = {
            let Some(held) = self.gate_record(record_name, "", None) else {
                return;
            };
            let rec = std::sync::Arc::clone(&held.rec);
            let Some(queued) = rec.write().take_next_notify_restart() else {
                return;
            };
            // The read of an async soft input, which its chain asked for.
            let puts = match queued {
                DeferredNotify::ProcessGet { .. } => rec.came_with.puts(),
                _ => ChainPuts::default(),
            };
            match queued {
                DeferredNotify::Put(crate::server::record::DeferredNotifyPut {
                    field,
                    value,
                    notify,
                }) => {
                    let mut tail = PutTail::default();
                    let mut notify = Some(notify);
                    // No parses: a put to a DBF link field is never deferred
                    // (`is_dbf_link_field` in the body), so none replays.
                    let put = self.put_record_field_from_ca_body(
                        &held,
                        &field,
                        value,
                        NotifyRequest::Deferred(&mut notify),
                        &mut LinkPutParses::default(),
                        &mut tail,
                    );
                    // A put that took the record hands it on itself
                    // ([`NotifyClaim`]).
                    (rec, notify.is_some(), Some((field, put, tail)))
                }
                // C `processRequest` on restart: no put, no process
                // (`dbNotify.c:263-270`).
                DeferredNotify::Wait { notify } => {
                    notify.leave_unprocessed();
                    (rec, true, None)
                }
                // C `processGetRequest` on restart: `processNotifyCommon`
                // re-enters with no `putCallback`, so the replay is the process
                // alone, and only a Passive record is processed
                // (`dbNotify.c:248-250`). The gate is already held, so this
                // takes the already-locked entry.
                DeferredNotify::Process { notify } | DeferredNotify::ProcessGet { notify, .. } => {
                    if rec.read().common.scan != ScanType::Passive {
                        notify.leave_unprocessed();
                        (rec, true, None)
                    } else {
                        let _ = self.install_notify_and_process_already_locked(
                            &held,
                            notify,
                            NotifyArrival::Replay,
                            puts,
                        );
                        (rec, false, None)
                    }
                }
            }
        };
        if let Some((field, put, tail)) = put {
            let _ = self.after_put_gate(record_name, &field, put, tail);
        }
        if hands_on {
            let exit = rec.read().pact_exit_without_release();
            self.apply_pact_exit(record_name, exit);
        }
    }

    /// Take `notify` into `held`'s slot and drive one process cycle -- the
    /// gate-held body behind every put-notify entry in this file, and the only
    /// one that reaches the record's `notify` slot.
    ///
    /// **`held` is the record's advisory write gate.** That is
    /// the whole of C's gated region: both entries take the record lock before
    /// `processNotifyCommon` runs -- `dbProcessNotify` at dbNotify.c:355 for a
    /// fresh arrival, `notifyCallback` at `:282` for a replay -- and hold it
    /// across the `precord->ppn` assignment and the `dbProcess` it arms
    /// (`:257-262`). Being an `_already_locked` body this contains no `.await`,
    /// so the gate cannot be held across a suspension.
    ///
    /// The cycle stays behind `puts`, those of the chain that asked for it.
    fn install_notify_and_process_already_locked(
        &self,
        held: &GatedRecord,
        notify: std::sync::Arc<NotifyWaitSet>,
        arrival: NotifyArrival,
        puts: ChainPuts,
    ) -> CaResult<NotifyInstall> {
        // The gated cell, not the caller's name: C addresses a notify by
        // `dbCommon *`, so an alias is the same record (`dbNotify.c:492-499`
        // and the park test at `:225-232` compare record pointers).
        {
            let mut guard = held.rec.write();
            if arrival.defers(&guard) {
                guard.queue_notify_put(crate::server::record::DeferredNotify::Process { notify });
                return Ok(NotifyInstall::Queued);
            }
            // C `processGetRequest` processes only a Passive record
            // (`dbNotify.c:248-250`); any other completes at once.
            if guard.common.scan != crate::server::record::ScanType::Passive {
                return Ok(NotifyInstall::Settled);
            }
            // Through the one install owner. Assigning the slot here instead
            // would drop the prior client's Sender, and its receiver then wakes
            // with the RecvError the CA dispatcher reads as success.
            if guard.install_or_queue_notify(notify).is_none() {
                return Ok(NotifyInstall::Queued);
            }
            arrival.raise_putf(&mut guard.common);
        }
        let mut visited = ProcStack::behind(puts);
        self.process_record_with_links_already_locked(&held.name, &mut visited)
            .or_else(CaError::unless_process_status)?;
        Ok(NotifyInstall::Armed)
    }

    /// Claim `held`'s put-notify slot for this put, in the SAME
    /// critical section that just tested it.
    ///
    /// The caller has already established that the record is free — the whole
    /// point is that the test and the claim are one critical section, so this
    /// takes the guard it tested under rather than re-reading the record.
    fn claim_put_notify<'a>(
        &'a self,
        held: &'a GatedRecord,
        guard: &mut crate::server::record::RecordInstance,
        set: std::sync::Arc<NotifyWaitSet>,
    ) -> NotifyClaim<'a> {
        // Through the one install owner, which is also what makes the
        // `expect` safe: it queues instead of installing only when the slot is
        // occupied, and the caller's test — under this same guard — said it is
        // not.
        let set = guard
            .install_or_queue_notify(set)
            .expect("the ownership test ran in this critical section, so the slot is free");
        NotifyClaim {
            db: self,
            held,
            set: Some(set),
        }
    }

    /// The process a refused put-callback still drives: a rejected PROC
    /// conversion, or "Cause B", a rejected write to a pp field. C's
    /// `putCallback` returns `didPut = 1` even when the write failed
    /// (`dbNotify.c:528-530`), so `processNotifyCommon` assigns
    /// `precord->ppn = ppn` and processes (`:243-256`): the claim is committed
    /// to that cycle, and the client's error waits for `dbNotifyCompletion`
    /// like any other answer.
    fn process_refused_notify(
        &self,
        record_name: &[u8],
        rec: &RecordCell,
        driver: ProcessDriver,
        claim: Option<(
            NotifyClaim<'_>,
            Option<crate::runtime::sync::oneshot::Receiver<()>>,
        )>,
    ) -> crate::server::record::ProcessCompletion {
        let parked = claim.map(|(c, rx)| (c.commit_refused(), rx));
        let _ = self.put_driven_process_by(record_name, rec, driver);
        parked.map_or(crate::server::record::ProcessCompletion::Sync, |parked| {
            self.parked_completion(parked)
        })
    }

    /// The gate-held body of the whole CA field-put family — a `fn`, so
    /// nothing in it can suspend while the L1 gate is held. The gate is
    /// `held`'s, taken on the cell the body writes; see `gate_put`.
    ///
    /// Record support may block in it, so with [`Self::put_driven_process`]'s
    /// body and `put_resolved_pv_body` it is where a put enters `run_blocking`.
    fn put_record_field_from_ca_body(
        &self,
        held: &GatedRecord,
        field: &str,
        value: EpicsValue,
        notify_request: NotifyRequest<'_>,
        parses: &mut LinkPutParses,
        tail: &mut PutTail,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        crate::runtime::task::run_blocking(|| {
            self.put_field_body_inline(held, field, value, notify_request, parses, tail)
        })
    }

    fn put_field_body_inline(
        &self,
        held: &GatedRecord,
        field: &str,
        mut value: EpicsValue,
        notify_request: NotifyRequest<'_>,
        parses: &mut LinkPutParses,
        tail: &mut PutTail,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        let want_notify = notify_request.wants_notify();
        let driver = notify_request.driver();

        // The canonical name and its cell, resolved once by the caller's
        // gate — alias-aware (epics-base PR #336) so a CA client that
        // connects via an alias name puts fields on the canonical record.
        let GatedRecord { name, rec, .. } = held;
        let record_name: &[u8] = name;
        let (field, at) =
            crate::server::record::record_instance::PutAddr::resolve_named(rec, field)?;

        // The caller holds the record's advisory write gate — the
        // `dbScanLock(precord)` analogue, taken by `gate_put`, under which
        // the QSRV atomic group PUT's `lock_records` over the whole member
        // set may already be. While it is held a plain write to the same
        // record blocks, so a direct backing-record write cannot land between
        // member writes of an atomic group transaction. It is held until the
        // function returns.

        // Special field intercepts (read lock, then drop)
        {
            let instance = rec.read();

            // C `dbPutField` gate order (`dbAccess.c:1254-1277`): the
            // attribute and DISP gates run BEFORE `dbPut` — hence before the
            // SPC_NOMOD rejection of PACT/LCNT/PUTF (`dbAccess.c:123`) — and
            // BEFORE the PROC-driven `dbProcess`. So on a `DISP=1` record
            // EVERY non-DISP field but an attribute, PROC included, is
            // refused with `S_db_putDisabled` and the record does not process.
            self.check_put_field_entry(rec, at.field(), &instance, &field)?;

            // C `dbPutField` hands a DBF link field to `dbPutFieldLink`
            // instead of `dbPut` (`dbAccess.c:1259-1260`), which parses the
            // text before the lock ([`PvDatabase::parse_link_put`]) and holds
            // it to `dbCanSetLink` under it — see [`check_link_put`].
            // ABOVE the no-mod gate because that is where C puts it: the link
            // route never enters `dbPut`, and the `SPC_NOMOD` refusal a link
            // field can still take comes from `dbPutSpecial(paddr, 0)`
            // (`dbAccess.c:1174` -> `:124`), which runs AFTER `dbCanSetLink`.
            if let Some(text) = check_parsed_link_put(
                &self.link_list(),
                instance.record.record_type(),
                instance.common.dtyp.as_str(),
                &field,
                &value,
                parses.text.take(),
            )? {
                value = text;
            }

            // SPC_NOMOD / read-only fields: rejected inside C's `dbPut`, i.e.
            // after the DISP gate above and before the PROC-driven process
            // below. One gate owner for every route
            // ([`check_no_mod_in_db_put`]).
            check_no_mod_in_db_put_field(&instance, &field, &at, &value, tail)?;
        }
        let LinkPutParses {
            link,
            common: common_link,
            ..
        } = parses;
        create_put_link_channel(self, link.as_ref(), common_link.as_ref());
        let is_dbf_link_field =
            crate::types::dbf_link_class(rec.rdes().record_type, &field).is_some();
        // C `dbPutFieldLink` (`dbAccess.c:1261`): a write to a DBF link field
        // relinks the record's lock set, and its parse/`dbCanSetLink` refusals
        // return before it does. Taken out below them, so a refused put never
        // relinks (a relink reads the caller's frame record too), and above
        // every write guard so that each later exit discharges it; see
        // `record_lock.rs`'s `LockSetEdit`.
        let _relink = is_dbf_link_field
            .then(|| self.link_field_write(record_name, &field))
            .flatten();

        // C `processNotifyCommon` (dbNotify.c:225-232) tests PACT ABOVE the
        // put — `if (precord->pact) { ... pnotify->state =
        // notifyRestartCallbackRequested; ... return; }` — so a put-notify that
        // lands on a busy record writes NOTHING: no value, no RPRO, no join of
        // the in-flight cycle's wait-set. The whole put is replayed by the
        // `PactExit` the record's PACT release hands to its `recGblFwdLink`
        // tail (C `dbNotifyCompletion`). Joining the running cycle instead
        // completed the callback one cycle early, on work that never saw this
        // value.
        //
        // The ownership test and the enqueue are ONE critical section (C holds
        // `dbScanLock` across both): a put queued onto a record that went idle
        // in between would wait for a restart check that already ran. A record
        // that goes idle in the window falls through and takes the put the
        // ordinary way.
        //
        // A second put-notify onto a record that already owns one is C's
        // "another processNotify owns the record" (dbNotify.c:213-220): it joins
        // the SAME queue, at the back (`ellSafeAdd`). Both tests are one arm
        // here because both have the same answer — the put waits, unwritten.
        // Refusing it instead (`S_db_Blocked` / `ECA_PUTCBINPROG`) drops the
        // client's value, and C never sends that status from this path.
        //
        // A fire-and-forget `dbPutField` is NOT deferred: it writes and raises
        // RPRO (dbAccess.c:1263-1277). Only the notify route waits.
        //
        // C `dbProcessNotify` (dbNotify.c:337-354) handles a put-notify to a
        // DBF link field (INLINK/OUTLINK/FWDLINK) as a dedicated early case,
        // ABOVE the PACT logic and the whole `processNotifyCommon` machinery:
        // "Only dbPutField will change link fields. Also the record is not
        // processed as a result." It writes the value via `dbPutField`
        // (`putFieldType`) and fires the done callback IMMEDIATELY — it never
        // reaches the PACT test, never processes, never defers. So a link
        // field always takes the value even on a busy or permanently-parked
        // record. The ordinary write path below already reproduces C's link
        // semantics for these fields (writes the value;
        // `put_drives_processing_of` is false — no link field is `pp` or PROC —
        // so it processes nothing and returns immediate completion), so a link
        // field only skips the notify slot: no claim, no queue
        // (`is_dbf_link_field` above).
        // The claim on this record's put-notify slot, held for the rest of the
        // body. `None` for a fire-and-forget put, which parks nothing — C
        // builds a `putNotify` only in `dbPutNotify`. See [`NotifyClaim`] for
        // why the claim is taken HERE, in the same critical section as the
        // ownership test below, and not at the process cycle it arms.
        let mut claim: Option<(
            NotifyClaim<'_>,
            Option<crate::runtime::sync::oneshot::Receiver<()>>,
        )> = None;
        if want_notify && !is_dbf_link_field {
            let is_restart = notify_request.is_restart();
            let mut guard = rec.write();
            // A restart is already the record's owner, so only PACT can stop it
            // (C skips dbNotify.c:213 for it and falls straight to :225).
            let must_wait = if is_restart {
                rec.is_processing(&guard)
            } else {
                guard.notify_put_is_owned()
            };
            if must_wait {
                let Some((notify, completion_rx)) = notify_request.into_parked(name, self) else {
                    // Unreachable: `want_notify` is exactly "this request

                    // carries a completion".
                    return Ok(crate::server::record::ProcessCompletion::Sync);
                };
                // The replay resolves the name again, `$` included.
                let field = if at.field().char_view() {
                    format!("{field}$")
                } else {
                    field.into_owned()
                };
                let callback = completion_rx.map(|rx| PutCallback::new(rx, &notify));
                let put = crate::server::record::DeferredNotifyPut {
                    field,
                    value,
                    notify,
                };
                let put = crate::server::record::DeferredNotify::Put(put);
                if is_restart {
                    guard.requeue_notify_put(put);
                } else {
                    guard.queue_notify_put(put);
                }
                // A queued put-notify IS async: it replays and completes on the
                // restart check that frees it (C `notifyRestartInProgress` /
                // `notifyWaitForRestart`, dbNotify.c:213-220, 225-232). `Deferred` replays
                // carry only the set, so `callback` is `None` there and
                // this maps to `Sync` — but that path is the internal restart,
                // not a fresh client put.
                return Ok(crate::server::record::ProcessCompletion::from_signal(
                    callback,
                ));
            }
            // Not deferred, so this put owns the record — take the slot now,
            // under the guard that just said it is free. Everything below runs
            // with the wait-set installed, and every way out of this function
            // that is not a process cycle drops the claim.
            if let Some((notify, completion_rx)) = notify_request.into_parked(name, self) {
                claim = Some((
                    self.claim_put_notify(held, &mut guard, notify),
                    completion_rx,
                ));
            }
        }

        // PROC intercept: trigger processing on any SCAN.
        // Falls through to the put_notify_tx registration below
        // so async records (motor, asyn-backed AO) signal real
        // completion; otherwise WRITE_NOTIFY would return ECA_NORMAL
        // before the device move actually finished.
        //
        // C `dbPutField` (dbAccess.c:1265) matches the proc field by pointer
        // with NO value check: any write to PROC — including 0 — processes the
        // record (when !pact). The standard `caput REC.PROC 0` / `dbpf REC.PROC
        // 0` force-process idiom must therefore not be skipped for a zero value.
        if field == "PROC" {
            // C `dbCommon.dbd` declares `field(PROC,DBF_UCHAR){ pp(TRUE) }`, so
            // a put to PROC does BOTH: `dbPut` stores the raw byte in
            // `prec->proc` (retained — C never resets it), AND `pp(TRUE)` drives
            // the reprocess below. The prior port kept only the reprocess and
            // dropped the byte, so `caput REC.PROC v; caget REC.PROC` always
            // read 0. Store the byte through the SAME `DBF_UCHAR` common-field
            // path DISP/RPRO use (coercion + signed readback: `caput PROC 255` →
            // `caget` = -1) in its own brief write lock so both the notify and
            // fire-and-forget paths take it, then fall through to force-process.
            // C `dbPut:1413` posts DBE_VALUE|DBE_LOG for the put field (PROC is
            // not the record's value field, so the pp-suppression never applies).
            // Store the raw PROC byte (C `dbChannelPut`). A bad conversion
            // (`caput REC.PROC 256` / non-numeric) refuses the store AND the
            // client's put — but, exactly as C's `putCallback` returns
            // `didPut = 1` while setting `notifyError` (`dbNotify.c:528-530`),
            // the PROC `pp(TRUE)`-driven `dbProcess` (`dbNotify.c:243-264`) still
            // runs on the NOTIFY path. This is the SAME rule the general put path
            // applies for a rejected pp-field conversion (`field_io.rs:1748-1806`,
            // "Cause B"); mirror it here so PROC does not diverge from UDF: carry
            // the refusal, force-process when `want_notify`, then hand the Err
            // back so the client still sees `ECA_PUTFAIL`.
            let proc_store = {
                let target = PutTarget {
                    name: record_name,
                    rec,
                    field: &field,
                    at: &at,
                };
                let via = PutVia::DbPutField {
                    link: &mut None,
                    common: &mut None,
                    refused_processes: None,
                };
                self.db_put_at(None, target, PutSrc::Owned(value).into(), 0, via, tail)
                    .and_then(|stage| {
                        self.finish_put_stage(
                            record_name,
                            rec,
                            stage,
                            None,
                            &mut super::ProcStack::new(),
                        )
                    })
            };
            if let Err(e) = proc_store {
                // `want_notify` ⇒ C `ca_put_callback`: the PROC process runs
                // despite the rejected conversion (`didPut == 1`). Fire-and-forget
                // ⇒ C plain `dbPutField`, which returns before `dbProcess` on a
                // non-zero `dbPut` status (`dbAccess.c:1263-1264`), so it must NOT
                // process. Either way the client is answered `ECA_PUTFAIL`.
                let completion = if want_notify {
                    self.process_refused_notify(record_name, rec, driver, claim.take())
                } else {
                    crate::server::record::ProcessCompletion::Unprocessed
                };
                return Err(PutRefused {
                    error: e,
                    completion,
                });
            }
            // A fire-and-forget caller parks nothing — C `dbPutField` on PROC
            // processes the record with no putNotify. A notify caller commits
            // the claim it has held since the entry gate; there is no third
            // answer to reach, because nothing could have taken the slot from
            // under it.
            let parked = claim.take().map(|(c, rx)| (c.commit(), rx));
            // C `dbPutField:1264-1277`: PROC is one of the two fields that
            // selects the record for the put-driven process — with the same
            // PACT→RPRO deferral as a `pp` field. Both go through the single
            // owner (R19-43).
            //
            // The ALREADY-LOCKED entry, unconditionally — NOT `acquire_gate`
            // passed through. By the time control reaches here the record's
            // advisory gate is held on both paths: this function took it above
            // when `acquire_gate`, and the caller (an atomic group PUT) holds it
            // when not. The gate is not reentrant, so acquiring it again
            // here deadlocks every PROC put.
            let processed = self.put_driven_process_by(record_name, rec, driver);
            return self.put_answer(parked, processed);
        }

        // C `dbPutField` -> `dbPut` (`dbAccess.c:1263`). A special's link
        // writes land inside it, so before the `pp(TRUE)` process below — a
        // record wired to scaler `.COUTP` is processed with the scaler not yet
        // armed (scalerRecord.c:623-624, before the `:637` REQSTART). `putf`
        // is not touched: C raises it at the put-driven process decision.
        //
        // A refused put-NOTIFY still processes when the gate passes: C
        // `db_put_process` returns 1 (didPut) on any `dbChannelPut` failure,
        // so `processNotifyCommon` (dbNotify.c:243-246) runs `dbProcess`, and
        // the client is still answered PUTFAIL. A plain `dbPutField` failure
        // processes nothing (`dbAccess.c:1263`).
        let mut refused_processes = false;
        let target = PutTarget {
            name: record_name,
            rec,
            field: &field,
            at: &at,
        };
        let via = PutVia::DbPutField {
            link: &mut *link,
            common: &mut *common_link,
            refused_processes: Some(&mut refused_processes),
        };
        let put = self
            .db_put_at(None, target, PutSrc::Owned(value).into(), 0, via, tail)
            .and_then(|stage| {
                self.finish_put_stage(record_name, rec, stage, None, &mut super::ProcStack::new())
            });
        report_add_record_refusal(common_link, record_name);
        if let Err(e) = put {
            let completion = if want_notify && refused_processes {
                self.process_refused_notify(record_name, rec, driver, claim.take())
            } else {
                crate::server::record::ProcessCompletion::Unprocessed
            };
            return Err(PutRefused {
                error: e,
                completion,
            });
        }

        // C `dbAccess.c::dbPutField:1263-1268` re-processes the
        // record on a put only when the put field is `pp(TRUE)` AND the
        // record is Passive (`SCAN == 0`). (The `PROC` field has its own
        // always-process intercept above, matching C's
        // `pfield == &precord->proc`; alarm-ack fields like ACKT/ACKS are
        // not `pp(TRUE)` so they fall out here, matching C's
        // `dbrType < DBR_PUT_ACKT`.) Processing on every put would
        // double-process scanned records and spuriously process puts to
        // non-`pp` fields (extra FLNK / monitors / device writes /
        // timestamps). `process_passive_fields()` is total and fail-safe: an
        // undeclared type returns `&[]`, so it processes on
        // `PROC` only — spurious processing is opt-in (a type must declare its
        // pp set), never the default.
        let should_process = {
            let instance = rec.read();
            put_drives_processing_of(rec, &instance, &field)
        };

        if !should_process {
            // No processing cycle, so C never raises `putf` (and this put did
            // not either), and a WRITE_NOTIFY caller's `callDone` runs inline;
            // a replayed one's waiter is answered here.
            if let Some((c, _rx)) = claim.take() {
                c.complete_unprocessed();
            }
            return Ok(crate::server::record::ProcessCompletion::Unprocessed);
        }

        // Set up the put-notify wait-set BEFORE processing. The wait-set
        // fires `completion_tx` only after the originating record AND
        // every FLNK/OUT chain target it triggers (sync or async) has
        // completed — C `dbNotify.c` `processNotify`/`dbNotifyCompletion`.
        // An occupied slot is QUEUED, never refused. C
        // `processNotifyCommon` answers "another processNotify owns the
        // record" with `ellSafeAdd` onto `restartList` (dbNotify.c:213-220)
        // and carries no refusal arm: `S_db_Blocked` is raised by a test
        // record's own put hook (test/ioc/db/xRecord.c:89), never by the
        // notify machinery, and `ECA_PUTCBINPROG` has exactly one sender in
        // all of base — the put-callback timeout in `write_notify_action`
        // (rsrv/camessage.c:1701 at R7.0.10).
        // Overwriting the slot instead would drop the prior Sender, waking
        // the prior caller's rx with RecvError that the CA dispatcher treats
        // as success, so the install goes through the one owner.
        //
        // A fire-and-forget put parks NOTHING — C builds a `putNotify`
        // only in `dbPutNotify`; `dbPutField` processes the record with
        // no notify state at all. It therefore neither conflicts with
        // nor disturbs a WRITE_NOTIFY already parked on the record.
        let parked = claim.take().map(|(c, rx)| (c.commit(), rx));

        // When a CA put writes directly to VAL on an INPUT record whose
        // VAL is the engineering value, the built-in `RVAL → VAL`
        // `convert()` must be suppressed for the put-driven process —
        // re-deriving VAL from a stale RVAL would clobber the value the
        // operator just wrote (the soft ai preset-NaN case, processing.rs
        // ~line 677). The framework expresses this by calling
        // `set_device_did_compute(true)`.
        //
        // This MUST be gated on `soft_input_skips_convert()`: only a dset
        // that returns 2 skips the convert, so Raw Soft Channel re-derives
        // VAL from RVAL as C does. Output
        // records (mbbo/mbbo_direct/bo/ao) implement
        // `set_device_did_compute` as "skip the VAL → RVAL output
        // convert" — the OPPOSITE direction. C `boRecord.c::process`
        // (line 207) converts on every non-pact process;
        // `mbboRecord.c::process` (line 217) and `mbboDirectRecord.c::process`
        // (line 198) do unless a closed-loop DOL read fails or VAL is
        // undefined, which a VAL put has just cleared. A CA VAL-put on an
        // output record MUST recompute RVAL/ORAW. Suppressing it there
        // left RVAL/ORAW/ORBV stale. Output records return the default
        // `false` from `soft_channel_skips_convert()`.
        if field == "VAL" {
            let mut guard = rec.write();
            if guard.soft_input_skips_convert() {
                guard.record.set_device_did_compute(true);
            }
        }

        // Process the record after field put — through the single owner of C's
        // `dbPutField:1268-1277` decision, so an async-active record takes the
        // RPRO deferral instead of a doomed re-entrant `dbProcess`.
        let processed = self.put_driven_process_by(record_name, rec, driver);

        self.put_answer(parked, processed)
    }

    /// Put a PV value without triggering process: `dbPutField` without its
    /// process.
    ///
    /// Unlike the `dbPut`-analogue bodies (`put_pv`, `put_pv_and_post`) this
    /// entry accepts DBF link fields, as `dbPutField` does through
    /// `dbPutFieldLink`, a re-parse write that never processes. That is
    /// exactly this body's behavior (`put_common_field`'s INP/OUT/FLNK arms,
    /// no process), so the `check_not_link_field` refusal does not apply here.
    /// Autosave's boot restore is NOT this: it stores through the static
    /// database ([`Self::put_pv_static`]) and reaches here only for a
    /// `DBF_NOACCESS` field, C's `dbPut` (`dbrestore.c:296-302`).
    pub async fn put_pv_no_process(
        &self,
        name: impl AsRef<[u8]>,
        value: EpicsValue,
    ) -> CaResult<()> {
        let name = name.as_ref();
        let (base, field) = super::parse_pv_name(name);
        let mut tail = PutTail::default();
        let put = self.put_pv_no_process_gated(name, value, &mut tail).await;
        self.after_put_gate(base, field, put, tail)
    }

    async fn put_pv_no_process_gated(
        &self,
        name: &[u8],
        mut value: EpicsValue,
        tail: &mut PutTail,
    ) -> CaResult<()> {
        let (base, field) = super::parse_pv_name(name);

        let simple = self.simple_pv_bytes(name);
        if let Some(pv) = simple {
            return put_simple_pv(&pv, value);
        }

        // Records — alias-aware (epics-base PR #336).
        // `put_pv_no_process` is a public record-write API. It must take
        // the advisory write gate (`dbScanLock` analogue) so its put
        // cannot land between the member writes of a QSRV atomic group or
        // a pvalink atomic scan epoch holding `lock_records`. Taken
        // on the record, so an alias and its target share one gate
        // for the reason C's do — one `dbCommon`, one `lset`. Held
        // until return.
        // Parsed before the gate, and bound ahead of it so the parses
        // the put replaces drop after it.
        let gated = self.gate_put(base, field, Some(&value), |name, rec, link| {
            let (field, at) =
                crate::server::record::record_instance::PutAddr::resolve_named(rec, field)?;
            let parses = self.parse_link_put(name, rec, link);
            Ok::<_, CaError>((field, at, parses))
        })?;
        if let Some(((field, at, mut parses), held)) = gated {
            let GatedRecord {
                name: canonical_base,
                rec,
                ..
            } = &held;
            // A `dbPutField`, so a link text is held to `dbCanSetLink`
            // exactly as a `caput` is. Above the no-mod gate for the reason
            // given at the other body: C's link route is above `dbPut`.
            // Both refusals read only what the gate above keeps still.
            {
                let instance = rec.read();
                if let Some(text) = check_parsed_link_put(
                    &self.link_list(),
                    instance.record.record_type(),
                    instance.common.dtyp.as_str(),
                    &field,
                    &value,
                    parses.text.take(),
                )? {
                    value = text;
                }
                // The SPC_NOMOD half of `dbPutSpecial(paddr, 0)`, refused
                // before the rset's `special()` is ever dispatched
                // (`dbAccess.c:122-127`). `dbPutField` — the call this body
                // models — reaches it like every other entry, through `dbPut`
                // (`dbAccess.c:1265`), so this put cannot write a field the
                // `.dbd` declares immutable. This route was the one
                // dbPut-analogue body that skipped the gate, which left
                // asynRecord's twelve `special(SPC_NOMOD)` fields (OMAX, AINP,
                // TINP, IMAX, NORD, EOMR, I32INP, UI32INP, F64INP, SPR, OPTR,
                // IPTR) writable, and dbCommon's with them.
                check_no_mod_in_db_put_field(&instance, &field, &at, &value, tail)?;
            }
            let LinkPutParses {
                link,
                common: common_link,
                ..
            } = &mut parses;
            create_put_link_channel(self, link.as_ref(), common_link.as_ref());
            // C `dbPutFieldLink` (`dbAccess.c:1261`): a write to a DBF link
            // field relinks the record's lock set, inside the gate window
            // above, which holds both sets the relink moves between. Below
            // the refusals C returns before relinking, above the write guard
            // so that every later exit discharges it; see `record_lock.rs`'s
            // `LockSetEdit`.
            let _relink = self.link_field_write(canonical_base, &field);

            // `dbPutField` -> `dbPut`: the request is converted through the
            // `dbPutConvertRoutine` type row against the served field
            // (`dbAccess.c:1350-1391`), as every route converts it, and the
            // put posts as C's `dbPut` does.
            let target = PutTarget {
                name: canonical_base,
                rec,
                field: &field,
                at: &at,
            };
            let via = PutVia::DbPutField {
                link: &mut *link,
                common: &mut *common_link,
                refused_processes: None,
            };
            let put = self
                .db_put_at(None, target, PutSrc::Owned(value).into(), 0, via, tail)
                .and_then(|stage| {
                    self.finish_put_stage(
                        canonical_base,
                        rec,
                        stage,
                        None,
                        &mut super::ProcStack::new(),
                    )
                });
            report_add_record_refusal(common_link, canonical_base);
            return put;
        }

        Err(CaError::ChannelNotFound(
            String::from_utf8_lossy(name).into_owned(),
        ))
    }

    /// `SR_get_array_info`'s `dbNameToAddr` of `name` (`dbAccess.c:660-705`):
    /// the field autosave sizes a member by. A `$` makes a string or link
    /// field a `DBF_CHAR` array; what follows is a filter, not read here.
    /// `None` for a name that is no record's field.
    pub fn restore_target(&self, name: impl AsRef<[u8]>) -> Option<RestoreTarget> {
        let parts = super::DbNameParts::of(name.as_ref());
        let target = self
            .field_target(parts.record, parts.field)
            .or_else(|| self.attribute_target(parts.record, parts.field))?;
        let rec = self.get_record(parts.record)?;
        let (field, _) = rec.put_name(parts.field);
        // `dbEntryToAddr` runs the field's `cvt_dbaddr`; dbStatic's
        // `dbFindRecord` ([`Self::static_restore_target`]) does not.
        self.resolve_addr(&rec, &field);
        if !parts.tail.starts_with(b"$") {
            return Some(target);
        }
        let view = super::char_view::char_view(&rec.read(), &field)?;
        Some(RestoreTarget {
            dbf: crate::types::DbfCode::Char,
            elements: view.no_elements as u32,
            addr_type: crate::types::DbfCode::Char,
            field_size: 1,
            ..target
        })
    }

    /// dbrestore.c's dbStatic `dbFindRecord` of `name` (`dbStaticLib.c:1574-1582,
    /// 1847-1858`), which refuses anything after the field but white space.
    pub fn static_restore_target(&self, name: impl AsRef<[u8]>) -> Option<RestoreTarget> {
        let parts = super::DbNameParts::of(name.as_ref());
        if !parts.tail.first().is_none_or(u8::is_ascii_whitespace) {
            return None;
        }
        self.field_target(parts.record, parts.field)
    }

    /// `dbNameToAddr`'s record attribute: `dbPutRecordAttribute`'s
    /// `DBF_STRING` of `MAX_STRING_SIZE`, `SPC_ATTRIBUTE` (`dbStaticLib.c:1268-1271`).
    fn attribute_target(&self, base: &[u8], field: &str) -> Option<RestoreTarget> {
        use crate::types::DbfCode;
        self.attribute_field_type(&*self.get_record(base)?, field)?;
        Some(RestoreTarget {
            dbf: DbfCode::String,
            calc: false,
            no_mod: false,
            elements: 1,
            addr_type: DbfCode::String,
            field_size: super::char_view::MAX_STRING_SIZE as u16,
        })
    }

    fn field_target(&self, base: &[u8], field: &str) -> Option<RestoreTarget> {
        use crate::server::record::FieldDeclaration;
        use crate::server::record::dbd_generated::{DB_COMMON_FIELDS, DB_COMMON_NOACCESS};
        let rec = self.get_record(base)?;
        let (field, _) = rec.put_name(field);
        let inst = rec.read();
        let no_mod = inst.is_no_mod(&field);
        let desc = crate::server::record::record_instance::field_desc_of(&*inst.record, &field)
            .or_else(|| DB_COMMON_FIELDS.iter().find(|d| d.name == field));
        let Some(desc) = desc else {
            // A DBF_NOACCESS field kept only by name (MLOK, MLIS, BKLNK, ...):
            // C has its `dbFldDes`, so it is found, as one element.
            let named = |names: &[&str]| names.contains(&&*field);
            return (named(inst.record.noaccess_names()) || named(DB_COMMON_NOACCESS)).then_some(
                RestoreTarget {
                    dbf: crate::types::DbfCode::NoAccess,
                    calc: false,
                    no_mod,
                    elements: 1,
                    addr_type: crate::types::DbfCode::NoAccess,
                    field_size: 0,
                },
            );
        };
        let value = desc
            .runtime_typed
            .then(|| inst.resolve_field(&field))
            .flatten();
        let (addr_type, _) = super::char_view::field_addr_types(desc, value.as_ref());
        let size = crate::server::record::served_element_size(&*inst.record, desc, addr_type);
        drop(inst);
        Some(RestoreTarget {
            dbf: desc.declared_dbf,
            calc: desc.declared_special == crate::server::record::Special::Calc,
            no_mod,
            elements: rec.no_elements(&field)?,
            addr_type,
            field_size: super::char_view::c_field_size(addr_type, size).unwrap_or(0),
        })
    }

    /// C `dbPutMenuIndex` (`dbStaticRun.c:540-561`): `index` stored only when
    /// `0 <= index < nChoice`, a bound the `.db` loader's own does not keep.
    /// A refusal is `InvalidValue` of the status's `errSymLookup` text alone.
    pub async fn put_pv_menu_index(&self, name: impl AsRef<[u8]>, index: i32) -> CaResult<()> {
        let name = name.as_ref();
        let (base, field) = super::parse_pv_name(name);
        let rec = self
            .get_record(base)
            .ok_or_else(|| CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned()))?;
        let (field, _) = rec.put_name(field);
        let record_type = rec.read().record.record_type().to_string();
        let choices = crate::server::db_loader::menu_choices_of(&record_type, &field)
            .ok_or_else(|| CaError::InvalidValue("Menu not found".into()))?;
        let label = usize::try_from(index)
            .ok()
            .and_then(|i| choices.get(i))
            .ok_or_else(|| CaError::InvalidValue("Bad Field value".into()))?;
        self.put_pv_static(name, label).await
    }

    /// C `dbPutString` on the record's static entry (`dbStaticLib.c:2570-2662`):
    /// `text` converted as a `.db` field value is, with no `special()`, no
    /// processing and no post. A VAL put also clears UDF, as there. A
    /// refusal is `InvalidValue` of the status's `errSymLookup` text alone.
    pub async fn put_pv_static(
        &self,
        name: impl AsRef<[u8]>,
        text: impl AsRef<[u8]>,
    ) -> CaResult<()> {
        let (name, text) = (name.as_ref(), text.as_ref());
        let (base, field) = super::parse_pv_name(name);
        // What C's `pstring` holds: the text up to its first NUL.
        let mut def = crate::server::db_loader::DbFieldDef::new(field, text);
        let Ok(gated) = self.gate_put(
            base,
            field,
            Some(&EpicsValue::String(def.value.clone())),
            |_, rec, _| Ok::<_, std::convert::Infallible>(rec.put_name(field).0),
        );
        let (put_name, held) = gated
            .ok_or_else(|| CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned()))?;
        def.name = put_name.into();
        let rec = &held.rec;
        let record_name = String::from_utf8_lossy(base).into_owned();
        let field = [def];
        let [crate::server::db_loader::DbFieldDef { name, value, .. }] = &field;
        let _relink = self.link_field_write(&held.name, name);
        // C's set after init (`dbStaticLib.c:2636-2643`) leaves the old link
        // with its lset and the new one unopened; here a link whose record's
        // links are open is changed as a put's is ([`super::LinkChange`]),
        // past `dbCanSetLink` alone, so one with no lset is stored over, its
        // text stored as the load stores it and added in place. Any other
        // is the load's set, past no refusal, but a link it replaces is
        // released as a merge's is: a read or a put may have opened it.
        // Whether the links are open is read under the hold that stores the
        // link, so iocInit's link pass opens the link either way.
        let link_field = crate::server::record::declared_field(rec.rdes().record_type, name)
            .filter(|desc| crate::types::link_class_of(desc).is_some())
            .map(|desc| desc.name);
        let mut common = Vec::new();
        let mut change = None;
        let mut replaces = Vec::new();
        // Declared ahead of the hold, so what leaves the record is dropped
        // after it on every exit.
        let mut added = None;
        // A dbCommon link's parse, made before the hold as a put's is.
        let link_value = link_field.map(|field| (field, EpicsValue::String(value.clone())));
        let mut common_link = link_value
            .as_ref()
            .and_then(|(field, value)| PreparedCommonLink::for_put(field, value));
        // Refused before any link changes, as `dbPutString` refuses ahead of
        // its field switch. A SPC_CALC text `postfix()` refuses is stored all
        // the same.
        let refusal = crate::server::db_loader::menu_value_refusal(
            rec.rdes().record_type,
            &record_name,
            name,
            value.as_bytes(),
        )
        .map(|refusal| {
            if let Some(notice) = &refusal.notice {
                notice.print();
            }
            (
                refusal.stored,
                CaError::InvalidValue(refusal.status().into()),
            )
        });
        let refusal = match refusal {
            Some((false, refused)) => return Err(refused),
            Some((true, refused)) => Some(refused),
            None => None,
        };
        let stored = (|| {
            let mut inst = rec.write();
            let reopen = inst.links_opened();
            match &link_value {
                Some((link_field, link_value)) if reopen => {
                    check_link_put(
                        &self.link_list(),
                        inst.record.record_type(),
                        inst.common.dtyp.as_str(),
                        link_field,
                        link_value,
                    )?;
                    change = Some(self.change_link(&mut inst, link_field));
                }
                _ => replaces = PvDatabase::links_before_load_set(&inst, &field),
            }
            crate::server::db_loader::apply_fields(&mut *inst, &field, &mut common)?;
            if let Some(refused) = refusal {
                return Err(refused);
            }
            if link_field.is_some() {
                for (field, value) in common.drain(..) {
                    let moved =
                        inst.put_common_field_db_load_prepared(&field, value, &mut common_link)?;
                    let _ = moved.unlent(&mut inst);
                }
            }
            if let Some(change) = &mut change {
                added = self.add_stored_link(&mut inst, name);
                change.add(self, &mut inst);
            }
            Ok(())
        })();
        drop((added, common_link));
        if let Some(change) = change {
            change.finish(self, base);
        }
        let stored = stored.and_then(|()| {
            common
                .into_iter()
                .try_for_each(|(field, value)| self.put_common_static(base, rec, &field, value))
        });
        self.release_replaced_links(rec, replaces);
        stored
    }

    /// A static store of `value` into the dbCommon `field` of `rec`, its
    /// scan lists moved for a SCAN or PHAS change.
    fn put_common_static(
        &self,
        base: &[u8],
        rec: &std::sync::Arc<crate::server::record::RecordCell>,
        field: &str,
        value: EpicsValue,
    ) -> CaResult<()> {
        let mut link = PreparedCommonLink::for_put(field, &value);
        let put = {
            let mut guard = rec.write();
            let put = guard.put_common_field_db_load_prepared(field, value, &mut link);
            put.map(|moved| self.settle_scan(rec, guard, moved).1)
        };
        drop(link);
        match put? {
            crate::server::record::CommonFieldPutResult::ScanChanged {
                old_scan,
                new_scan,
                phas,
            } => self.update_scan_index(base, old_scan, new_scan, phas, phas),
            crate::server::record::CommonFieldPutResult::PhasChanged {
                scan,
                old_phas,
                new_phas,
            } => self.update_scan_index(base, scan, scan, old_phas, new_phas),
            crate::server::record::CommonFieldPutResult::NoChange => {}
        }
        Ok(())
    }

    /// C `SR_put_array_values` (`dbrestore.c:329-357`): the array converted
    /// into the field, a dbCommon one included, and the element count set,
    /// with no `special()`, no processing and no post.
    pub fn put_pv_array_static(&self, name: impl AsRef<[u8]>, value: EpicsValue) -> CaResult<()> {
        let name = name.as_ref();
        let (base, field) = super::parse_pv_name(name);
        let Ok(gated) = self.gate_put(base, field, Some(&value), |_, rec, _| {
            Ok::<_, std::convert::Infallible>(rec.put_name(field).0)
        });
        let (field, held) = gated
            .ok_or_else(|| CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned()))?;
        let rec = &held.rec;
        let owned = crate::server::db_loader::record_owns_field(&*rec.read().record, &field);
        match owned {
            true => {
                let mut inst = rec.write();
                let put = inst.put_declared_field(&field, value);
                inst.recount_after_store(&field);
                put
            }
            false => self.put_common_static(base, rec, &field, value),
        }
    }
}

/// [`PvDatabase::restore_target`]'s answer: the field's declared `DBF_*`
/// type, whether it is `special(SPC_CALC)`, whether a put may not write it
/// ([`RecordInstance::is_no_mod`]), and `dbNameToAddr`'s element count.
#[derive(Debug, Clone, Copy)]
pub struct RestoreTarget {
    pub dbf: crate::types::DbfCode,
    pub calc: bool,
    pub no_mod: bool,
    pub elements: u32,
    /// `dbNameToAddr`'s `field_type`, which a `cvt_dbaddr` re-types.
    pub addr_type: crate::types::DbfCode,
    /// `dbNameToAddr`'s `field_size`, 0 where the port has no width.
    pub field_size: u16,
}

/// The simple-PV arm of every `dbPut` analogue here.
fn put_simple_pv(pv: &crate::server::pv::ProcessVariable, value: EpicsValue) -> CaResult<()> {
    pv.put(value).map_err(|_| not_its_type(pv))
}

/// The refusal of a value that `pv`'s type does not take.
fn not_its_type(pv: &crate::server::pv::ProcessVariable) -> CaError {
    CaError::TypeMismatch(pv.name.to_string())
}

/// Project a decoded `DBR_CTRL_*` / `DBR_GR_*` snapshot's metadata fields
/// (display / control limits, enum labels) into the shadow-PV
/// [`PvMetadata`](crate::server::pv::PvMetadata) the CA gateway installs.
/// A non-metadata (TIME/STS) snapshot carries `None` in all three, which
/// clears the shadow metadata — but the gateway only ever feeds this a
/// control-class snapshot, matching C `setPvData` replacing the attribute
/// gdd wholesale from the control get/event.
fn metadata_from_snapshot(snapshot: &Snapshot) -> crate::server::pv::PvMetadata {
    crate::server::pv::PvMetadata {
        display: snapshot.display.clone(),
        control: snapshot.control.clone(),
        enums: snapshot.enums.clone(),
    }
}

/// What [`PvDatabase::acquire_put_gate`] holds: one record's set, or — for a
/// DBF link field — the record's and the new target's, as `dbPutFieldLink`
/// holds them.
enum PutGate {
    One {
        _held: super::record_lock::RecordWriteGuard,
        #[cfg(test)]
        _probe: crate::server::record::record_instance::put_gate_probe::Under,
    },
    Many {
        _held: super::record_lock::ManyRecordWriteGuard,
        #[cfg(test)]
        _probe: crate::server::record::record_instance::put_gate_probe::Under,
    },
}

/// Whether a put gate just taken on `rec` holds the record its lookup found.
/// `remove_record` unregisters and destroys a record under its own
/// set: a live cell whose set this thread holds is still the one its name
/// resolves to. Any other was removed after the lookup.
#[inline(always)]
fn gate_holds(rec: &RecordCell) -> bool {
    rec.lock_record().held_by_this_thread() && !rec.read().is_destroyed()
}

/// A record a put resolved once ([`PvDatabase::gate_put`]), and the put's
/// gate, which holds that cell.
struct GatedRecord {
    _gate: PutGate,
    /// The name the record is registered under.
    name: RecordName,
    rec: std::sync::Arc<RecordCell>,
}

/// The record a put lands on: the one a name resolves to when the gate is
/// taken, or the cell a channel was opened on (C's `dbChannel` `dbAddr`),
/// which a record registered under its name since does not replace.
#[derive(Clone, Copy)]
pub(super) enum PutAt<'a> {
    Named(&'a [u8]),
    Cell(&'a std::sync::Arc<RecordCell>),
}

impl<'a> PutAt<'a> {
    /// The name a refusal and the settle past the gate use.
    fn name(self) -> &'a [u8] {
        match self {
            PutAt::Named(name) => name,
            PutAt::Cell(rec) => rec.name(),
        }
    }
}

/// A `dbPut` body's frame: the [`PutTail`] its entry settles, and the chain
/// its `special()` link writes run on, so a record active on that chain stays
/// active for them. Not the spec's `LinkTail`, which carries one special's
/// remainder across its own link writes; this is the whole put's. `repr(C)`
/// with `tail` first keeps `&mut chain.tail` the chain pointer.
#[repr(C)]
pub(super) struct PutChain<'v> {
    pub(super) tail: PutTail,
    pub(super) visited: &'v mut super::ProcStack,
}

impl<'v> PutChain<'v> {
    /// A put entering from outside any cycle, on `visited` (a fresh stack).
    pub(super) fn root(visited: &'v mut super::ProcStack) -> Self {
        Self {
            tail: PutTail::default(),
            visited,
        }
    }
}

impl PvDatabase {
    /// A put's answer once the process it drove has run.
    ///
    /// A put-callback answers when its wait-set drains — the whole FLNK/OUT
    /// chain, an async target it merely started included. It never reads the
    /// process status (`dbNotify`). A plain put returns that status,
    /// `dbPutField`'s `dbProcess` (`dbAccess.c:1279`).
    fn put_answer(
        &self,
        parked: Option<Parked>,
        processed: CaResult<()>,
    ) -> Result<crate::server::record::ProcessCompletion, PutRefused> {
        match parked {
            Some(parked) => Ok(self.parked_completion(parked)),
            None => processed
                .map(|()| crate::server::record::ProcessCompletion::Sync)
                .map_err(|e| CaError::ProcessStatus(crate::error::DbStatus::of_error(&e)).into()),
        }
    }

    /// The completion of a put-callback whose process ran under `parked`.
    fn parked_completion(
        &self,
        (notify, completion_rx): Parked,
    ) -> crate::server::record::ProcessCompletion {
        crate::server::record::ProcessCompletion::from_signal(
            completion_rx.map(|rx| PutCallback::new(rx, &notify)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::PvDatabase;
    use super::{NotifyArrival, NotifyWaitSet};
    use crate::types::EpicsValue;

    /// A read of a DECLARED field that has no value is a read FAILURE, not a
    /// missing channel — and the two must leave `get_pv` by different doors.
    ///
    /// Measured against softIoc R7.0.10. `dbgf T:AI.TIME` and
    /// `dbgf T:AI.BKPT` resolve and then fail: C prints
    /// `recGblDbaddrError: … Illegal Database Request Type PV: T:AI.TIME` and
    /// a `failed.` line, because `dbNameToAddr` resolves every declared field
    /// — `dbCommon.dbd.pod:543-548` and `:564-569` declare `BKPT` and `TIME`
    /// as `DBF_NOACCESS` — and `dbGet`'s validity gate then refuses
    /// `field_type > DBF_DEVICE` with `S_db_badDbrtype`. `dbgf T:AI.NOSUCH`
    /// prints `PV 'T:AI.NOSUCH' not found` instead: nothing resolved.
    ///
    /// The port answered `ChannelNotFound` to all three, so `dbgf REC.TIME`
    /// was indistinguishable from a typo. Note this holds today WITHOUT a
    /// `FieldDesc` for `TIME`/`BKPT` — `record_declaration_order` already
    /// lists them, which is what `declares_field` reads.
    #[epics_macros_rs::epics_test]
    async fn a_declared_field_with_no_value_reads_as_a_failure_not_a_missing_channel() {
        use crate::error::CaError;
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("T:AI", Box::new(AiRecord::new(1.5)))
            .await
            .unwrap();

        for field in ["TIME", "BKPT"] {
            let name = format!("T:AI.{field}");
            match db.get_pv(&name) {
                Err(CaError::BadDbrType(msg)) => assert!(
                    msg.contains(&name),
                    "the status must name the field, got {msg:?}"
                ),
                other => panic!(
                    "{name} is declared and unreadable, so it must fail the READ; got {other:?}"
                ),
            }
        }

        // Undeclared field, and a record that does not exist: both are
        // genuinely absent and keep C's `dbNameToAddr` answer.
        for name in ["T:AI.NOSUCH", "T:NOSUCHREC.VAL"] {
            assert!(
                matches!(db.get_pv(name), Err(CaError::ChannelNotFound(_))),
                "{name} resolves to nothing and must stay not-found, got {:?}",
                db.get_pv(name)
            );
        }

        // The readable controls are untouched, including the `DBF_UINT64`
        // `UTAG` that sits between `TIME` and `BKPT` in `dbCommon` and reads
        // fine in both.
        assert_eq!(db.get_pv("T:AI.VAL").unwrap(), EpicsValue::Double(1.5));
        assert_eq!(db.get_pv("T:AI.UTAG").unwrap(), EpicsValue::UInt64(0));
        assert_eq!(
            db.get_pv("T:AI.NAME").unwrap(),
            EpicsValue::String("T:AI".into())
        );
        assert_eq!(
            db.get_pv("T:AI.RTYP").unwrap(),
            EpicsValue::String("ai".into())
        );
    }

    /// Regression: prior to fixing B1, `put_pv_and_post` walked only
    /// `inner.records` and returned `ChannelNotFound` for everything
    /// `add_pv`-registered. The CA gateway's monitor forwarder uses
    /// `add_pv` then expects `put_pv_and_post` to fan-out to
    /// downstream subscribers — without the simple-PV branch, every
    /// upstream event was silently dropped and the gateway delivered
    /// no monitors.
    #[epics_macros_rs::epics_test]
    async fn put_pv_and_post_handles_simple_pv() {
        let db = PvDatabase::new();
        db.add_pv("gw:test", EpicsValue::Double(0.0)).await.unwrap();

        // Should NOT return ChannelNotFound.
        db.put_pv_and_post("gw:test", EpicsValue::Double(42.0))
            .await
            .expect("simple PV put_pv_and_post must succeed");

        // Value actually landed.
        let pv = db.find_pv("gw:test").expect("PV exists");
        assert!(matches!(pv.get(), EpicsValue::Double(v) if v == 42.0));
    }

    /// Regression: `get_pv`, `put_pv`, `put_pv_and_post`,
    /// and `put_pv_no_process` all bypassed `get_record` and walked
    /// `self.inner.records` directly, so alias names from epics-base
    /// PR #336 silently returned `ChannelNotFound`. A later fix closed
    /// `get_record` but the same defect was hiding in field_io.rs.
    /// All four CA-server-and-bridge entry points must accept aliases.
    #[epics_macros_rs::epics_test]
    async fn field_io_entry_points_accept_aliases() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CANON", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_alias("ALT", "CANON").await.unwrap();

        // get_pv via alias
        db.put_pv("CANON.VAL", EpicsValue::Double(1.5))
            .await
            .unwrap();
        let v = db.get_pv("ALT.VAL").unwrap();
        assert!(matches!(v, EpicsValue::Double(x) if x == 1.5));

        // put_pv via alias
        db.put_pv("ALT.VAL", EpicsValue::Double(7.0)).await.unwrap();
        let v = db.get_pv("CANON.VAL").unwrap();
        assert!(matches!(v, EpicsValue::Double(x) if x == 7.0));

        // put_pv_and_post via alias
        db.put_pv_and_post("ALT.VAL", EpicsValue::Double(11.0))
            .await
            .unwrap();
        let v = db.get_pv("CANON.VAL").unwrap();
        assert!(matches!(v, EpicsValue::Double(x) if x == 11.0));

        // put_pv_no_process via alias
        db.put_pv_no_process("ALT.VAL", EpicsValue::Double(13.0))
            .await
            .unwrap();
        let v = db.get_pv("ALT.VAL").unwrap();
        assert!(matches!(v, EpicsValue::Double(x) if x == 13.0));
    }

    /// A `DBR_STRING` menu label written to a `DBF_MENU` field resolves
    /// against THAT field's own menu (C `dbConvert` `putStringMenu`), not the
    /// field-blind global table that `EpicsValue::convert_to` would consult.
    /// Covers the `put_pv` (`put_pv_inner`) and `put_pv_and_post` coercion
    /// sites; the CA field-put path (`put_record_field_from_ca_inner`) shares
    /// the identical `coerce_write_value` helper.
    #[epics_macros_rs::epics_test]
    async fn write_path_menu_label_resolves_against_field_menu() {
        use crate::server::records::sel::SelRecord;

        let db = PvDatabase::new();
        db.add_record("SEL", Box::new(SelRecord::default()))
            .await
            .unwrap();

        // put_pv (put_pv_inner): "Specified" is selSELM index 0, NOT the
        // menuFanout index 1 the global table would have returned.
        db.put_pv("SEL.SELM", EpicsValue::String("Specified".into()))
            .await
            .unwrap();
        assert_eq!(db.get_pv("SEL.SELM").unwrap(), EpicsValue::Enum(0));

        // put_pv_and_post: a later choice, proving the whole menu.
        db.put_pv_and_post("SEL.SELM", EpicsValue::String("High Signal".into()))
            .await
            .unwrap();
        assert_eq!(db.get_pv("SEL.SELM").unwrap(), EpicsValue::Enum(1));

        // A bare numeric string still resolves (C epicsParseUInt16 fallback).
        db.put_pv("SEL.SELM", EpicsValue::String("2".into()))
            .await
            .unwrap();
        assert_eq!(db.get_pv("SEL.SELM").unwrap(), EpicsValue::Enum(2));
    }

    /// `set_pv_metadata` installs the upstream `DBR_CTRL_*` metadata on a
    /// shadow simple PV WITHOUT posting any event (the CA gateway's
    /// connect-time seed). A later GET-class read must then see the
    /// installed limits/units, and a `DBE_PROPERTY` subscriber must NOT
    /// have received anything (nothing *changed* yet). An unknown / record
    /// name is rejected with `ChannelNotFound`.
    #[epics_macros_rs::epics_test]
    async fn set_pv_metadata_installs_without_posting() {
        use crate::error::CaError;
        use crate::server::snapshot::{DisplayInfo, Snapshot};
        use crate::types::DbFieldType;
        use std::time::SystemTime;

        let db = PvDatabase::new();
        db.add_pv("gw:meta", EpicsValue::Double(0.0)).await.unwrap();

        // A DBE_PROPERTY subscriber attached BEFORE the seed — it must stay
        // empty, because seeding metadata is not a property *change*.
        const DBE_PROPERTY: u16 = 8;
        let pv = db.find_pv("gw:meta").expect("PV exists");
        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_PROPERTY)
            .expect("subscriber added");

        // Build a CTRL-class snapshot carrying display metadata.
        let mut ctrl = Snapshot::new(EpicsValue::Double(0.0), 0, 0, SystemTime::UNIX_EPOCH);
        ctrl.display = Some(DisplayInfo {
            units: "mm".into(),
            precision: 3,
            upper_disp_limit: 10.0,
            lower_disp_limit: -10.0,
            ..Default::default()
        });

        db.set_pv_metadata("gw:meta", &ctrl)
            .await
            .expect("simple PV set_pv_metadata must succeed");

        // The metadata landed on the shadow PV.
        let installed = pv.metadata();
        assert_eq!(
            installed.display.expect("display metadata installed").units,
            "mm"
        );

        // No event was posted (seed != change).
        assert!(
            prop_rx.try_recv().is_err(),
            "set_pv_metadata must not post a DBE_PROPERTY event"
        );

        // Unknown / non-simple PV is rejected.
        assert!(matches!(
            db.set_pv_metadata("no:such:pv", &ctrl).await,
            Err(CaError::ChannelNotFound(_))
        ));
    }

    /// `post_pv_property` refreshes the shadow metadata AND posts a
    /// `DBE_PROPERTY` event carrying the supplied snapshot's metadata,
    /// upstream status/severity, and (undefined control-DBR) timestamp — to
    /// `DBE_PROPERTY` subscribers only. This is the DB-routing layer the
    /// gateway's property monitor drives on every upstream `DBE_PROPERTY`
    /// event. An unknown / record name is rejected with `ChannelNotFound`.
    #[epics_macros_rs::epics_test]
    async fn post_pv_property_refreshes_and_posts_property_event() {
        use crate::error::CaError;
        use crate::server::snapshot::{DisplayInfo, Snapshot};
        use crate::types::{DbFieldType, WallTime};

        const DBE_PROPERTY: u16 = 8;
        const DBE_VALUE: u16 = 1;
        const MAJOR: u16 = 2;
        const HIGH: u16 = 3;

        let db = PvDatabase::new();
        db.add_pv("gw:prop", EpicsValue::Double(0.0)).await.unwrap();
        let pv = db.find_pv("gw:prop").expect("PV exists");

        let mut prop_rx = pv
            .add_subscriber(1, DbFieldType::Double, DBE_PROPERTY)
            .expect("property subscriber added");
        let mut val_rx = pv
            .add_subscriber(2, DbFieldType::Double, DBE_VALUE)
            .expect("value subscriber added");

        // Upstream CTRL event: metadata + MAJOR/HIGH alarm + a fixed past
        // timestamp that is unmistakably not a fresh wall clock.
        let upstream_ts = WallTime::from_unix(2_000_000, 0);
        let mut ctrl = Snapshot::new(EpicsValue::Double(5.0), HIGH, MAJOR, upstream_ts);
        ctrl.display = Some(DisplayInfo {
            units: "V".into(),
            precision: 1,
            ..Default::default()
        });

        db.post_pv_property("gw:prop", ctrl)
            .await
            .expect("simple PV post_pv_property must succeed");

        // The metadata was refreshed on the shadow PV.
        assert_eq!(
            pv.metadata().display.expect("metadata refreshed").units,
            "V"
        );

        // The DBE_PROPERTY subscriber received the metadata-bearing event,
        // with the upstream alarm and timestamp preserved.
        let ev = prop_rx
            .try_recv()
            .expect("DBE_PROPERTY subscriber receives the property event");
        // Units are read at delivery, from the PV, over the posted log.
        let mut delivered = pv.snapshot();
        ev.write_log_over(&mut delivered);
        assert_eq!(
            delivered
                .display
                .clone()
                .expect("event carries metadata")
                .units,
            "V"
        );
        assert_eq!(ev.sevr(), MAJOR, "upstream severity preserved");
        assert_eq!(ev.stat(), HIGH, "upstream status preserved");
        assert_eq!(
            ev.time(),
            upstream_ts,
            "control-DBR timestamp preserved, not a fresh wall clock"
        );

        // The DBE_VALUE-only subscriber must NOT receive a property event.
        assert!(
            val_rx.try_recv().is_err(),
            "DBE_VALUE-only subscriber must not receive a property post"
        );

        // Unknown / non-simple PV is rejected.
        let again = Snapshot::new(EpicsValue::Double(0.0), 0, 0, WallTime::UNIX_EPOCH);
        assert!(matches!(
            db.post_pv_property("no:such:pv", again).await,
            Err(CaError::ChannelNotFound(_))
        ));
    }

    /// A property event the PV's type has no conversion for leaves the PV as
    /// it was; one it takes is posted once, read by the labels it brings.
    #[epics_macros_rs::epics_test]
    async fn post_pv_property_installs_only_what_the_pv_takes() {
        use crate::error::CaError;
        use crate::server::snapshot::{EnumInfo, Snapshot};
        use crate::types::{DbFieldType, WallTime};

        const DBE_ALL: u16 = 1 | 2 | 4 | 8;
        const MAJOR: u16 = 2;
        const HIGH: u16 = 3;

        let event = |label: &str, status, severity, secs| {
            let value = EpicsValue::String(label.into());
            let time = WallTime::from_unix(secs, 0);
            Snapshot::new(value, status, severity, time)
        };
        let db = PvDatabase::new();
        db.add_pv("gw:switch", EpicsValue::Enum(0)).await.unwrap();
        let pv = db.find_pv("gw:switch").expect("PV exists");
        let mut held = event("OFF", HIGH, MAJOR, 1_000_000);
        held.enums = Some(EnumInfo::new(vec!["OFF".into(), "ON".into()]));
        db.set_pv_metadata("gw:switch", &held).await.unwrap();
        db.put_pv_and_post_snapshot("gw:switch", held)
            .await
            .unwrap();
        let mut rx = pv
            .add_subscriber(1, DbFieldType::Enum, DBE_ALL)
            .expect("subscriber added");
        let seen = || {
            let s = pv.snapshot();
            let labels = s.enums.expect("labels").strings.to_vec();
            (
                s.value,
                s.alarm.status,
                s.alarm.severity,
                s.timestamp,
                labels,
            )
        };
        let before = seen();

        let mut refused = event("ON", 0, 0, 2_000_000);
        refused.enums = Some(EnumInfo::new(vec!["SHUT".into(), "OPEN".into()]));
        let mut taken = event("OPEN", 0, 0, 2_000_000);
        taken.enums = refused.enums.clone();

        assert!(matches!(
            db.post_pv_property("gw:switch", refused).await,
            Err(CaError::TypeMismatch(_))
        ));
        assert_eq!(seen(), before);
        assert!(rx.try_recv().is_err(), "a refused event posts nothing");

        db.post_pv_property("gw:switch", taken)
            .await
            .expect("one of its own labels");
        let posted = rx.try_recv().expect("the property post");
        assert_eq!(posted.value().as_value(), Some(&EpicsValue::Enum(1)));
        assert_eq!(seen().4, ["SHUT", "OPEN"]);
        assert!(rx.try_recv().is_err(), "posted once");
    }

    /// Regression: `put_record_field_from_ca` (the CA
    /// server's main put fast path) must accept aliases. Pre-fix it
    /// only consulted `inner.records` directly. Also exercises the
    /// canonical-name normalisation that protects subsequent
    /// `process_record_with_links` / `update_scan_index` calls.
    #[epics_macros_rs::epics_test]
    async fn put_record_field_from_ca_accepts_alias() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CANON", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        db.add_alias("ALT", "CANON").await.unwrap();

        // Put VAL via the alias name.
        let _ = db
            .put_record_field_from_ca("ALT", "VAL", EpicsValue::Double(2.5))
            .await
            .expect("put via alias must succeed");

        // Read back via canonical to confirm the value landed on the
        // right record.
        let v = db.get_pv("CANON.VAL").unwrap();
        assert!(matches!(v, EpicsValue::Double(x) if x == 2.5));
    }

    /// Regression: a DBR_PUT_ACKT alarm-acknowledge put posts a record-wide
    /// DBE_ALARM (C `dbAccess.c:1299` putAckt
    /// `db_post_events(precord, NULL, DBE_ALARM)`), so an alarm-mask monitor
    /// on ANY field is notified — and a DBE_VALUE-only monitor is not.
    /// Pre-fix the ack field posted only itself with DBE_VALUE|DBE_LOG, so no
    /// alarm-mask subscriber observed the acknowledgement, and the post fired
    /// on every put regardless of whether `ackt` changed.
    #[epics_macros_rs::epics_test]
    async fn alarm_ack_put_posts_record_wide_dbe_alarm() {
        use crate::server::recgbl::EventMask;
        use crate::server::records::ai::AiRecord;
        use crate::types::DbFieldType;

        let db = PvDatabase::new();
        db.add_record("A:REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let rec = db.get_record("A:REC").expect("record exists");

        let (mut alarm_rx, mut value_rx) = {
            let mut inst = rec.write();
            let a = inst
                .add_subscriber("VAL", 1, DbFieldType::Double, EventMask::ALARM.bits())
                .expect("alarm subscriber");
            let v = inst
                .add_subscriber("VAL", 2, DbFieldType::Double, EventMask::VALUE.bits())
                .expect("value subscriber");
            (a, v)
        };

        // The client acknowledges through its ordinary VAL channel with a
        // DBR_PUT_ACKT request type (C `dbAccess.c:1331`). ACKT defaults YES
        // (true), so writing 0 (disable transient acknowledgement) is a real
        // change.
        db.put_alarm_ack_from_ca(
            "A:REC",
            "VAL",
            crate::server::record::AlarmAck::Transient,
            0,
        )
        .await
        .expect("ackt put");

        // The alarm-mask monitor on VAL receives the record-wide DBE_ALARM.
        assert!(
            alarm_rx.try_recv().is_ok(),
            "DBE_ALARM subscriber must receive the record-wide alarm post"
        );
        // The DBE_VALUE-only monitor on VAL must NOT: VAL's value is unchanged.
        assert!(
            value_rx.try_recv().is_err(),
            "DBE_VALUE-only subscriber must not receive the alarm post"
        );

        // Re-putting the same ACKT value is a no-op: C putAckt returns early
        // on an unchanged ackt, so no further alarm post fires.
        db.put_alarm_ack_from_ca(
            "A:REC",
            "VAL",
            crate::server::record::AlarmAck::Transient,
            0,
        )
        .await
        .expect("ackt re-put");
        assert!(
            alarm_rx.try_recv().is_err(),
            "unchanged ACKT must post nothing"
        );
    }

    /// A put posts the field every time, changed or not, and does not
    /// restamp the record: C `dbPut` posts every field but a `pp(TRUE)`
    /// value field (`dbAccess.c:1411-1414`), and only the process cycle
    /// stamps TIME. HIHI is a CommonFields-stored field, whose value
    /// `Record::get_field` alone cannot see. Boundary: unchanged vs changed.
    #[epics_macros_rs::epics_test]
    async fn unchanged_put_to_a_common_stored_field_posts_without_restamp() {
        use crate::server::recgbl::EventMask;
        use crate::server::records::ai::AiRecord;
        use crate::types::DbFieldType;

        let db = PvDatabase::new();
        db.add_record("NP:REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let rec = db.get_record("NP:REC").expect("record exists");
        let mut hihi_rx = rec
            .write()
            .add_subscriber("HIHI", 1, DbFieldType::Double, EventMask::VALUE.bits())
            .expect("HIHI subscriber");

        db.put_pv_and_post("NP:REC.HIHI", EpicsValue::Double(10.0))
            .await
            .expect("first HIHI put");
        assert!(hihi_rx.try_recv().is_ok(), "a changed HIHI must post");
        let stamped = rec.read().common.time;

        db.put_pv_and_post("NP:REC.HIHI", EpicsValue::Double(10.0))
            .await
            .expect("unchanged HIHI put");
        assert!(
            hihi_rx.try_recv().is_ok(),
            "an unchanged HIHI posts, as C dbPut does"
        );
        assert!(hihi_rx.try_recv().is_err(), "one post per put");
        assert_eq!(
            rec.read().common.time,
            stamped,
            "an unchanged put must not restamp the record"
        );
    }

    /// `post_property` writes the `setEnums` block silently and posts a
    /// single `DBE_PROPERTY` monitor on VAL — the C
    /// `db_post_events(precord, &precord->val, DBE_PROPERTY)` that asyn's
    /// runtime enum re-propagation drives (devAsynInt32.c callbackEnum). Two
    /// halves, and only the pair pins the shape: a `DBE_VALUE`-only VAL
    /// subscriber must NOT receive it (re-keying enum strings is a property
    /// change, not a new reading), and a `DBE_PROPERTY` subscriber on the
    /// written state field must not either (`setEnums` posts on nothing).
    #[epics_macros_rs::epics_test]
    async fn post_property_writes_the_block_and_posts_dbe_property_on_val() {
        use crate::server::device_support::PropertyPost;
        use crate::server::recgbl::EventMask;
        use crate::server::records::mbbi::MbbiRecord;
        use crate::types::DbFieldType;

        let db = PvDatabase::new();
        db.add_record("M:ENUM", Box::new(MbbiRecord::new(0)))
            .await
            .unwrap();
        let rec = db.get_record("M:ENUM").expect("record exists");

        let (mut val_prop_rx, mut val_value_rx, mut zrst_prop_rx) = {
            let mut inst = rec.write();
            let vp = inst
                .add_subscriber("VAL", 1, DbFieldType::Enum, EventMask::PROPERTY.bits())
                .expect("VAL property subscriber");
            let vv = inst
                .add_subscriber("VAL", 2, DbFieldType::Enum, EventMask::VALUE.bits())
                .expect("VAL value subscriber");
            let zp = inst
                .add_subscriber("ZRST", 3, DbFieldType::String, EventMask::PROPERTY.bits())
                .expect("ZRST property subscriber");
            (vp, vv, zp)
        };

        let written = db
            .post_property(
                "M:ENUM",
                PropertyPost {
                    writes: vec![("ZRST".to_string(), EpicsValue::String("LABEL".into()))],
                    post_field: "VAL".to_string(),
                },
            )
            .expect("post_property succeeds");
        assert_eq!(written, vec!["ZRST".to_string()]);

        // The field landed on the record.
        assert_eq!(
            db.get_pv("M:ENUM.ZRST").unwrap(),
            EpicsValue::String("LABEL".into())
        );

        assert!(
            val_prop_rx.try_recv().is_ok(),
            "the DBE_PROPERTY VAL subscriber is the one C posts to"
        );
        assert!(
            val_value_rx.try_recv().is_err(),
            "DBE_VALUE-only subscriber must not receive a property post"
        );
        assert!(
            zrst_prop_rx.try_recv().is_err(),
            "setEnums rewrites the state fields and posts on none of them"
        );
    }

    /// Regression: a direct CA put to a record whose value field VAL is NOT
    /// `pp(TRUE)` (calc / calcout / aSub) must still fire a DBE_VALUE monitor.
    /// C `dbAccess.c::dbPut:1408-1413` posts the value field immediately
    /// unless it is `pp(TRUE)`. The port previously suppressed the immediate
    /// post for every `VAL` and — with the `should_process` gate — skipped
    /// the reprocess cycle for a non-`pp` VAL, so the operator's write fired
    /// no monitor at all. calc's VAL is not in its `pp` field set, so the
    /// immediate post is the only event that can fire.
    #[epics_macros_rs::epics_test]
    async fn ca_put_to_non_pp_val_posts_monitor() {
        use crate::server::database::db_access::DbSubscription;
        use crate::server::records::calc::CalcRecord;

        let db = PvDatabase::new();
        db.add_record("CALC1", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();

        let mut sub = DbSubscription::subscribe(&db, "CALC1.VAL")
            .await
            .expect("subscribe to CALC1.VAL");

        db.put_record_field_from_ca("CALC1", "VAL", EpicsValue::Double(5.0))
            .await
            .expect("CA put to CALC1.VAL must succeed");

        let got = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, sub.recv_f64())
            .await
            .expect("a DBE_VALUE monitor must fire for a direct VAL put to a non-pp record");
        assert_eq!(got, Some(5.0));
    }

    /// R8-22 (record-field path): a record monitor whose event queue runs short
    /// of room during a burst must receive its EARLIER DISTINCT queued updates
    /// and then a tail entry carrying the latest value. C `db_queue_event_log`
    /// replaces only `*pLastLog` (`dbEvent.c:812-827`); the earlier entries stay
    /// queued and each is delivered by `event_read`.
    ///
    /// Each non-pp `VAL` put posts exactly one DBE_VALUE monitor with the put
    /// value and does NOT reprocess (see `ca_put_to_non_pp_val_posts_monitor`),
    /// so N distinct puts produce a strictly increasing 1..=N stream.
    ///
    /// Before the fix the producer parked the newest value in a side coalesce
    /// slot and `next_event`, finding it set, discarded the whole queued backlog
    /// — the burst came out as one event instead of {1..=appended-1, N}.
    #[epics_macros_rs::epics_test]
    async fn r8_22_db_burst_keeps_earlier_distinct_updates() {
        use crate::server::database::db_access::DbSubscription;
        use crate::server::event_queue::{event_que_size, events_per_que};
        use crate::server::records::calc::CalcRecord;

        let db = PvDatabase::new();
        db.add_record("CALC1", Box::new(CalcRecord::new("0")))
            .await
            .unwrap();
        let mut sub = DbSubscription::subscribe(&db, "CALC1.VAL")
            .await
            .expect("subscribe to CALC1.VAL");

        // With no consumer draining, the first `appended` puts take ring entries
        // and every later put replaces the tail entry in place.
        let appended = event_que_size() - events_per_que();
        let burst = appended + 40;
        for i in 1..=burst {
            db.put_record_field_from_ca("CALC1", "VAL", EpicsValue::Double(i as f64))
                .await
                .expect("CA put to CALC1.VAL must succeed");
        }

        // Drain every immediately-available delivery; the recv past the
        // last event has nothing queued and times out, ending collection.
        let mut seq = Vec::new();
        while let Ok(Some(v)) =
            crate::runtime::task::timeout(std::time::Duration::from_millis(200), sub.recv_f64())
                .await
        {
            seq.push(v);
        }
        let want: Vec<f64> = (1..appended)
            .map(|i| i as f64)
            .chain(std::iter::once(burst as f64))
            .collect();
        assert_eq!(
            seq, want,
            "record burst delivery must be {{earlier distinct backlog…, coalesced tail}}"
        );
    }

    /// The notify slot has exactly two states when a restart replay installs
    /// on it, and both must be handled by the one install owner.
    ///
    /// C cannot reach the occupied one: `restartCheck` (dbNotify.c:149-170)
    /// pops the head and assigns `precord->ppn = pfirst` under a single lock,
    /// so a restarted notify already owns the record before its callback runs.
    /// The port pops under the put gate and installs a moment later, both
    /// through the one gate-held owner. Assigning over the slot would drop the
    /// prior client's
    /// Sender, and its receiver then wakes with `RecvError`, which the CA
    /// dispatcher reads as a successful put-callback: the client is told its
    /// write completed on a cycle that never ran.
    #[epics_macros_rs::epics_test]
    async fn a_replay_onto_a_taken_notify_slot_queues_instead_of_overwriting() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("REPLAY:TAKEN", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("REPLAY:TAKEN").expect("record exists");

        let (owner_tx, _owner_rx) = crate::runtime::sync::oneshot::channel();
        let owner = rec
            .write()
            .install_or_queue_notify(NotifyWaitSet::new(owner_tx))
            .expect("a free slot installs");

        let (client_tx, _client_rx) = crate::runtime::sync::oneshot::channel();
        assert!(
            db.install_notify_and_process_already_locked(
                &db.gate_record(b"REPLAY:TAKEN", "", None)
                    .expect("the record is loaded"),
                NotifyWaitSet::new(client_tx),
                NotifyArrival::Replay,
                super::ChainPuts::default(),
            )
            .expect("the record is loaded")
            .is_queued(),
            "the slot is owned, so the replay must drive no process cycle"
        );
        assert!(
            rec.read()
                .notify_set()
                .is_some_and(|n| std::sync::Arc::ptr_eq(n, &owner)),
            "the owner's wait-set must survive the replay"
        );
        assert!(
            rec.read().notify_restart_pending(),
            "the replay must be queued behind the owner, not dropped"
        );
    }

    /// C `dbNotifyCancel` takes a queued request off the list at once
    /// (`dbNotify.c:400-410`), so clients that come and go while a record
    /// stays busy leave nothing behind.
    #[epics_macros_rs::epics_test]
    async fn a_cancel_empties_the_restart_list_of_a_record_still_busy() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CANCEL:QUEUED", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("CANCEL:QUEUED").expect("record exists");
        rec.write().enter_pact();

        let put = |v| db.put_record_field_from_ca("CANCEL:QUEUED", "VAL", EpicsValue::Double(v));
        let gone = put(1.0).await.unwrap();
        let _waiting = put(2.0).await.unwrap();
        let also_gone = put(3.0).await.unwrap();
        assert_eq!(rec.read().notify_restart_len(), 3);

        drop((gone, also_gone));
        assert_eq!(rec.read().notify_restart_len(), 1);
    }

    /// A replayed put's client may leave between the put's claim and the
    /// claim's end, and the cancel that empties the slot then lets another
    /// chain take it. The claim gives up its own set only: each request queued
    /// behind it still runs once, after the chain that took the record.
    #[epics_macros_rs::epics_test]
    async fn a_claim_cancelled_before_its_end_gives_up_no_other_set() {
        use crate::runtime::sync::oneshot;
        use crate::server::record::DeferredNotify;
        use crate::server::records::calc::CalcRecord;

        for (completes, taken) in [(false, false), (false, true), (true, false), (true, true)] {
            let what = format!("completes {completes}, taken {taken}");
            let db = PvDatabase::new();
            db.add_record("CLAIM:GONE", Box::new(CalcRecord::new("VAL+1")))
                .await
                .unwrap();
            let rec = db.get_record("CLAIM:GONE").expect("record exists");
            let (client_tx, client) = oneshot::channel();
            let queued = [oneshot::channel(), oneshot::channel()];
            let chain = taken.then(PvDatabase::new_put_notify);

            let held = db.gate_record(b"CLAIM:GONE", "", None).unwrap();
            let claim = db.claim_put_notify(&held, &mut rec.write(), NotifyWaitSet::new(client_tx));
            let queued = queued.map(|(tx, answer)| {
                rec.write().queue_notify_put(DeferredNotify::Process {
                    notify: NotifyWaitSet::new(tx),
                });
                answer
            });
            drop(client);
            assert!(
                !rec.read().has_notify(),
                "{what}: the cancel frees the slot"
            );
            if let Some((set, _)) = &chain {
                rec.write().join_put_notify(Some(set));
            }
            if completes {
                claim.complete_unprocessed();
            } else {
                drop(claim);
            }
            let owner = rec.read().notify_set().cloned();
            assert_eq!(
                owner.as_ref().map(std::sync::Arc::as_ptr),
                chain.as_ref().map(|(set, _)| std::sync::Arc::as_ptr(set)),
                "{what}: the slot is the chain's, or free"
            );
            drop((owner, held));

            if let Some((set, answer)) = chain {
                db.process_record_with_links("CLAIM:GONE", &mut super::super::ProcStack::new())
                    .await
                    .unwrap();
                set.leave();
                crate::runtime::task::timeout(fact_budget::FACT_BUDGET, answer)
                    .await
                    .unwrap_or_else(|_| panic!("{what}: the chain's set never completes"))
                    .unwrap();
            }
            for answer in queued {
                crate::runtime::task::timeout(fact_budget::FACT_BUDGET, answer)
                    .await
                    .unwrap_or_else(|_| panic!("{what}: a queued request is stranded"))
                    .unwrap();
            }
            assert!(!rec.read().has_notify() && !rec.read().has_notify_restart());
            assert_eq!(
                db.get_pv("CLAIM:GONE").unwrap(),
                EpicsValue::Double(if taken { 3.0 } else { 2.0 }),
                "{what}: one cycle each"
            );
        }
    }

    /// Nobody cancels: the claim's own end hands the record on.
    #[epics_macros_rs::epics_test]
    async fn a_claim_that_ends_unprocessed_hands_the_record_on() {
        use crate::runtime::sync::oneshot;
        use crate::server::record::DeferredNotify;
        use crate::server::records::ai::AiRecord;

        for completes in [false, true] {
            let db = PvDatabase::new();
            db.add_record("CLAIM:OVER", Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            let rec = db.get_record("CLAIM:OVER").expect("record exists");
            let (client_tx, client) = oneshot::channel();
            let (tx, queued) = oneshot::channel();
            {
                let held = db.gate_record(b"CLAIM:OVER", "", None).unwrap();
                let claim =
                    db.claim_put_notify(&held, &mut rec.write(), NotifyWaitSet::new(client_tx));
                rec.write().queue_notify_put(DeferredNotify::Process {
                    notify: NotifyWaitSet::new(tx),
                });
                if completes {
                    claim.complete_unprocessed();
                } else {
                    drop(claim);
                }
            }
            assert_eq!(client.await.is_ok(), completes);
            crate::runtime::task::timeout(fact_budget::FACT_BUDGET, queued)
                .await
                .unwrap_or_else(|_| panic!("completes {completes}: a queued request is stranded"))
                .unwrap();
        }
    }

    /// The claim's owner path: a put-notify that reaches its process cycle
    /// commits, so the wait-set on the record is the one the client waits on
    /// and nothing releases it behind the cycle's back.
    ///
    /// This replaces the three `park_put_notify` boundary tests. Two of their
    /// boundaries no longer exist to test: "the slot was taken while we were
    /// writing" cannot happen now that the claim is taken in the same critical
    /// section as the ownership test, and "the record vanished between the put
    /// and the park" cannot happen now that the record handle is resolved once
    /// at the top of the body and used throughout.
    #[epics_macros_rs::epics_test]
    async fn a_put_notify_that_processes_commits_its_claim() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CLAIM:PROC", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("CLAIM:PROC").expect("record exists");

        let done = db
            .put_record_field_from_ca("CLAIM:PROC", "VAL", EpicsValue::Double(3.5))
            .await
            .expect("a VAL put is accepted");
        // A passive ai with no chain settles inside the cycle, so the wait-set
        // has already fired and the record no longer owns it — the completion
        // path (C `dbNotifyCompletion`) took it, not the claim.
        assert!(matches!(
            done,
            crate::server::record::ProcessCompletion::Sync
        ));
        assert!(
            !rec.read().has_notify(),
            "the completed cycle must leave the slot free"
        );
        assert_eq!(
            rec.read().record.get_field("VAL"),
            Some(EpicsValue::Double(3.5))
        );
    }

    /// A formerly-bypassing early return: the put drives no process cycle, so
    /// the claim is never committed and `Drop` has to put the slot back.
    ///
    /// `DESC` is not `pp(TRUE)`, so `put_drives_processing_of` is false and the
    /// body returns `Ok(Sync)` at the last early return before the park. Before
    /// the claim moved to the entry gate nothing was installed on this path, so
    /// there was nothing to leak; now there is, and only the finalizer stops
    /// the record from being owned by a put that has already returned.
    #[epics_macros_rs::epics_test]
    async fn a_put_notify_that_drives_no_process_leaves_no_owner() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CLAIM:NOPROC", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("CLAIM:NOPROC").expect("record exists");

        db.put_record_field_from_ca(
            "CLAIM:NOPROC",
            "DESC",
            EpicsValue::String("a description".into()),
        )
        .await
        .expect("a DESC put is accepted");
        assert!(
            !rec.read().has_notify(),
            "a put that processed nothing must not leave the record owned"
        );
        assert!(
            !rec.read().notify_restart_pending(),
            "nothing was queued, so nothing may be left on the restart list"
        );
        // The record is free for the next put-notify, which is the property the
        // leak would destroy: an owned record queues every later notify.
        db.put_record_field_from_ca("CLAIM:NOPROC", "VAL", EpicsValue::Double(1.0))
            .await
            .expect("the next put-notify must not be queued behind a stale owner");
        assert_eq!(
            rec.read().record.get_field("VAL"),
            Some(EpicsValue::Double(1.0))
        );
    }

    /// The other formerly-bypassing early return: the write is refused, so the
    /// body returns `Err` — and because C still processes on a refused notify
    /// put (`didPut = 1`, dbNotify.c:528-530 → `:243-256`), the claim is
    /// committed to that cycle rather than released under it.
    ///
    /// Either way the record must not stay owned once the call returns; the
    /// two outcomes differ in WHO releases the set, not in whether it is
    /// released.
    #[epics_macros_rs::epics_test]
    async fn a_refused_put_notify_leaves_no_owner() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("CLAIM:REFUSED", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("CLAIM:REFUSED").expect("record exists");

        let refused = db
            .put_record_field_from_ca(
                "CLAIM:REFUSED",
                "VAL",
                EpicsValue::String("not a number".into()),
            )
            .await;
        assert!(refused.is_err(), "a non-numeric VAL put must be refused");
        assert!(
            !rec.read().has_notify(),
            "a refused put-notify must not leave the record owned"
        );
        assert!(
            !rec.read().notify_restart_pending(),
            "a refused put-notify must queue nothing"
        );
    }

    /// The discriminator `a_refused_put_notify_leaves_no_owner` cannot supply.
    /// Commit-then-cycle and release-then-cycle agree only once the cycle has
    /// COMPLETED, so an end-state assertion cannot separate them. Give the
    /// cycle somewhere to stop — a calcout with `ODLY > 0` returns
    /// `AsyncPendingNotify` and finishes on the delayed callback — and they
    /// disagree while it is in flight.
    ///
    /// C is unambiguous: `putCallback` returns `didPut = 1` on the refused
    /// write (`dbNotify.c:528-530`), so `processNotifyCommon` assigns
    /// `precord->ppn = ppn` and calls `dbProcess` (`:243-256`) — the record
    /// processes UNDER the notify, and `dbNotifyCompletion` is what ends it.
    /// Releasing the claim first runs the same cycle with no notifier attached.
    #[epics_macros_rs::epics_test]
    async fn a_refused_put_notify_stays_installed_while_its_cycle_is_async() {
        use crate::server::records::calcout::CalcoutRecord;

        let db = PvDatabase::new();
        db.add_record("CLAIM:ODLY", Box::new(CalcoutRecord::default()))
            .await
            .unwrap();
        let rec = db.get_record("CLAIM:ODLY").expect("record exists");
        // Long enough that the delayed continuation cannot land mid-test.
        db.put_record_field_from_ca("CLAIM:ODLY", "ODLY", EpicsValue::Double(3600.0))
            .await
            .expect("ODLY is settable");
        assert!(
            !rec.read().has_notify(),
            "the ODLY put drives no cycle, so it owns nothing"
        );

        // C `caput REC.PROC <non-numeric>`: the store is refused and the
        // `pp(TRUE)` process still runs.
        let refused = db
            .put_record_field_notify("CLAIM:ODLY", "PROC", EpicsValue::String("nope".into()))
            .await;
        assert!(refused.is_err(), "a non-numeric PROC put must be refused");
        assert!(
            rec.read().is_processing(),
            "ODLY > 0 defers the calcout output, so the cycle is still in flight"
        );
        assert!(
            rec.read().has_notify(),
            "the async cycle runs under the refused put's wait-set: releasing \
             the claim before driving it leaves that cycle with no notifier"
        );
    }

    /// The same boundary for the OTHER commit-before-the-cycle site: "Cause B",
    /// a refused conversion on a `pp` field that still drives the record. The
    /// PROC intercept above has its own copy of this rule, so a discriminator
    /// for one does not cover the other.
    #[epics_macros_rs::epics_test]
    async fn a_refused_pp_field_put_stays_installed_while_its_cycle_is_async() {
        use crate::server::records::calcout::CalcoutRecord;

        let db = PvDatabase::new();
        db.add_record("CLAIM:ODLYB", Box::new(CalcoutRecord::default()))
            .await
            .unwrap();
        let rec = db.get_record("CLAIM:ODLYB").expect("record exists");
        db.put_record_field_from_ca("CLAIM:ODLYB", "ODLY", EpicsValue::Double(3600.0))
            .await
            .expect("ODLY is settable");

        // `A` is `pp(TRUE)` for calcout (C `calcoutRecord.dbd`), so a refused
        // conversion on it takes the Cause-B arm rather than returning early.
        let refused = db
            .put_record_field_notify("CLAIM:ODLYB", "A", EpicsValue::String("nope".into()))
            .await;
        assert!(refused.is_err(), "a non-numeric A put must be refused");
        assert!(
            rec.read().is_processing(),
            "ODLY > 0 defers the calcout output, so the cycle is still in flight"
        );
        assert!(
            rec.read().has_notify(),
            "Cause B commits to its cycle for the same reason the PROC refusal \
             does: C reaches doProcess with didPut = 1 and assigns precord->ppn"
        );
    }

    /// The other boundary value of the same slot: free, so the replay installs
    /// and drives the cycle.
    #[epics_macros_rs::epics_test]
    async fn a_replay_onto_a_free_notify_slot_installs_and_drives_the_cycle() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        db.add_record("REPLAY:FREE", Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
        let rec = db.get_record("REPLAY:FREE").expect("record exists");

        let (client_tx, _client_rx) = crate::runtime::sync::oneshot::channel();
        assert!(
            db.install_notify_and_process_already_locked(
                &db.gate_record(b"REPLAY:FREE", "", None)
                    .expect("the record is loaded"),
                NotifyWaitSet::new(client_tx),
                NotifyArrival::Replay,
                super::ChainPuts::default(),
            )
            .expect("the record is loaded")
            .is_armed(),
            "a free slot installs and processes"
        );
        assert!(
            !rec.read().notify_restart_pending(),
            "nothing is queued when the replay took the slot"
        );
    }

    /// The gate is keyed on the DECLARED DBF class, so the claim to prove is
    /// over the CLASS and not over the ten fields the defect was found on.
    ///
    /// `#C0 S0 @p` parses to `VME_IO` (C `dbParseLink`'s `hwid == "CS"` arm,
    /// `dbStaticLib.c:2315`, which does not consult the field type), and no
    /// vendored `device()` line in this workspace declares a bus at all — the
    /// generated tables carry `CONSTANT` and `INST_IO` and nothing else. So C
    /// refuses that text on EVERY `DBF_INLINK`/`DBF_OUTLINK`/`DBF_FWDLINK`
    /// field of every record type, and every one of them must be refused here.
    ///
    /// The exempt set is named rather than counted loosely: a record type whose
    /// `.dbd` declares no `device()` has no `devSup` for `INP`/`OUT`, so
    /// `declared_link_type` answers `None` — nothing to compare, and C would
    /// have a device support there that this port does not (see
    /// `declared_link_type`'s own note). Those are the ONLY fields the sweep
    /// may skip, and they are all `INP`/`OUT`.
    #[test]
    fn every_declared_link_class_field_is_gated_by_class() {
        use crate::server::record::dbd_generated::RECORD_TYPES;
        use crate::server::record::{declared_fields, declared_link_type};

        let hw = EpicsValue::String("#C0 S0 @p".into());
        let mut gated = 0usize;
        let mut exempt = Vec::new();
        let mut accepted = Vec::new();
        for record_type in RECORD_TYPES {
            for desc in declared_fields(record_type) {
                if crate::types::link_class_of(desc).is_none() {
                    continue;
                }
                if declared_link_type(record_type, None, desc.name).is_none() {
                    exempt.push(format!("{record_type}.{}", desc.name));
                    continue;
                }
                if super::check_link_put(
                    &crate::server::record::LinkList::base(),
                    record_type,
                    "",
                    desc.name,
                    &hw,
                )
                .is_err()
                {
                    gated += 1;
                } else {
                    accepted.push(format!("{record_type}.{}", desc.name));
                }
            }
        }
        assert!(
            accepted.is_empty(),
            "a hardware link no vendored device() declares was accepted on {accepted:?}"
        );
        assert!(
            exempt
                .iter()
                .all(|f| f.ends_with(".INP") || f.ends_with(".OUT")),
            "only the device link of a type with no vendored device() may be exempt: {exempt:?}"
        );
        // The generator emits 265 DBF_INLINK, 103 DBF_OUTLINK and 17
        // DBF_FWDLINK declarations across its record tables, plus dbCommon's
        // TSEL/SDIS/FLNK once per type. A drop here means the sweep stopped
        // seeing the population, not that the population shrank.
        assert_eq!(
            gated + exempt.len(),
            LINK_CLASS_FIELD_COUNT,
            "the sweep must reach every declared link-class field"
        );
        assert!(gated > 400, "only {gated} fields reached the gate");

        // The ten fields the defect was cited on are inside what was just
        // swept — the sample, shown to be part of the population.
        for (record_type, field) in [
            ("ai", "SDIS"),
            ("ai", "TSEL"),
            ("ai", "FLNK"),
            ("ai", "SIML"),
            ("ai", "SIOL"),
            ("ai", "INP"),
            ("calc", "INPA"),
            ("ao", "DOL"),
            ("ao", "OUT"),
            ("fanout", "LNK1"),
        ] {
            assert!(
                super::check_link_put(
                    &crate::server::record::LinkList::base(),
                    record_type,
                    "",
                    field,
                    &hw
                )
                .is_err(),
                "{record_type}.{field} must refuse a VME_IO link"
            );
        }
    }

    /// The element-count boundaries of `dbPutFieldLink`'s request-type switch,
    /// one case per boundary. C gained both gates in the `nRequest` fix: a
    /// `DBR_CHAR` buffer of zero bytes means "clear the link", spelled the same
    /// as one NUL byte, and a `DBR_STRING` put takes exactly one element.
    #[test]
    fn a_link_put_takes_one_string_or_a_terminated_char_buffer() {
        let clear = |v: EpicsValue| {
            super::check_link_put(
                &crate::server::record::LinkList::base(),
                "ai",
                "",
                "SDIS",
                &v,
            )
        };

        // DBR_CHAR / DBR_UCHAR by count: 0 clears, 1 NUL clears, an
        // unterminated buffer refuses, a terminated one takes its text.
        for empty in [
            EpicsValue::CharArray(Vec::new().into()),
            EpicsValue::UCharArray(Vec::new().into()),
        ] {
            assert_eq!(
                clear(empty).unwrap(),
                Some(EpicsValue::String(String::new().into())),
                "nRequest == 0 clears the link, as one NUL byte does"
            );
        }
        assert_eq!(
            clear(EpicsValue::CharArray(vec![0].into())).unwrap(),
            Some(EpicsValue::String(String::new().into()))
        );
        assert!(
            clear(EpicsValue::CharArray(vec![b'X', b'Y'].into())).is_err(),
            "a char buffer whose last element is not the NUL is S_db_badDbrtype"
        );
        assert_eq!(
            clear(EpicsValue::CharArray(vec![b'O', b'K', 0].into())).unwrap(),
            Some(EpicsValue::String("OK".into()))
        );

        // DBR_STRING by count: only one element is legal.
        assert_eq!(
            clear(EpicsValue::StringArray(vec!["OK".into()].into())).unwrap(),
            Some(EpicsValue::String("OK".into()))
        );
        for n in [0usize, 2, 3] {
            let v = EpicsValue::StringArray(vec!["OK".into(); n].into());
            let err = clear(v).unwrap_err().to_string();
            assert!(
                err.contains("S_db_onlyOne"),
                "a {n}-element string put must be S_db_onlyOne, got {err}"
            );
        }
    }

    /// The population the sweep above walks, counted once so a change in the
    /// generator's output shows up as one failure rather than as a silently
    /// smaller sweep.
    const LINK_CLASS_FIELD_COUNT: usize = 505;

    /// The gate order is observable exactly where a link-class field is also
    /// `special(SPC_NOMOD)`: C runs `dbCanSetLink` first and reaches the
    /// no-mod refusal only from `dbPutSpecial(paddr, 0)` afterwards, so on
    /// such a field a type-invalid text answers `S_dbLib_badField` and a
    /// type-valid one answers `S_db_noMod`. `aSub.SUBL` is the only field in
    /// the vendored population that is both, and the count is pinned rather
    /// than assumed: a second one appearing changes which orders are
    /// equivalent, and this is the test that says so.
    #[test]
    fn asub_subl_is_the_only_read_only_link_field() {
        use crate::server::record::dbd_generated::RECORD_TYPES;
        use crate::server::record::{Special, declared_fields};

        let mut offenders = Vec::new();
        for record_type in RECORD_TYPES {
            for desc in declared_fields(record_type) {
                if crate::types::link_class_of(desc).is_none() {
                    continue;
                }
                if desc.read_only
                    || desc.special == Special::NoMod
                    || desc.declared_special == Special::NoMod
                {
                    offenders.push(format!("{record_type}.{}", desc.name));
                }
            }
        }
        assert_eq!(
            offenders,
            ["aSub.SUBL"],
            "the set of link fields where the gate order is observable has changed"
        );
    }

    /// The wiring: both `dbPutField`-analogue bodies refuse the link C refuses,
    /// across all three DBF classes and both storage kinds (a `dbCommon` link
    /// held in `CommonFields`, and one declared by the record type itself), and
    /// the refused field keeps the text it had.
    ///
    /// `@instio p` is the text to use because it is what a user actually types
    /// — every asyn device support takes that form — and because it is refused
    /// for the reason C gives: these fields have no `devSup`, so
    /// `dbCanSetLink` holds them to `CONSTANT` (`dbStaticLib.c:2403`).
    #[epics_macros_rs::epics_test]
    async fn both_db_put_field_bodies_refuse_a_device_link_on_every_class() {
        use crate::server::records::ao::AoRecord;
        use crate::server::records::calc::CalcRecord;
        use crate::server::records::fanout::FanoutRecord;

        let db = PvDatabase::new();
        db.add_record("LK:CALC", Box::new(CalcRecord::new("A")))
            .await
            .unwrap();
        db.add_record("LK:AO", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
        db.add_record("LK:FO", Box::new(FanoutRecord::new()))
            .await
            .unwrap();

        // (record, field, DBF class, storage) — INLINK/OUTLINK/FWDLINK each
        // appear in both a `dbCommon` and a record-declared row.
        let cases = [
            ("LK:CALC", "SDIS"), // DBF_INLINK,   dbCommon
            ("LK:CALC", "TSEL"), // DBF_INLINK,   dbCommon
            ("LK:CALC", "INPA"), // DBF_INLINK,   record-declared
            ("LK:AO", "DOL"),    // DBF_INLINK,   record-declared
            ("LK:AO", "SIML"),   // DBF_INLINK,   record-declared
            ("LK:AO", "SIOL"),   // DBF_OUTLINK,  record-declared
            ("LK:AO", "OUT"),    // DBF_OUTLINK,  dbCommon
            ("LK:CALC", "FLNK"), // DBF_FWDLINK,  dbCommon
            ("LK:FO", "LNK1"),   // DBF_FWDLINK,  record-declared
        ];

        for (name, field) in cases {
            let before = db
                .get_pv(format!("{name}.{field}"))
                .unwrap_or_else(|e| panic!("{name}.{field} must be readable: {e}"));

            let ca = db
                .put_record_field_from_ca_no_notify(
                    name,
                    field,
                    EpicsValue::String("@instio p".into()),
                )
                .await;
            assert!(
                ca.is_err(),
                "{name}.{field}: a caput of an INST_IO link must be refused, as C's \
                 dbPutFieldLink refuses it"
            );

            let restore = db
                .put_pv_no_process(
                    &format!("{name}.{field}"),
                    EpicsValue::String("@instio p".into()),
                )
                .await;
            assert!(
                restore.is_err(),
                "{name}.{field}: put_pv_no_process is a dbPutField too"
            );

            let after = db
                .get_pv(format!("{name}.{field}"))
                .unwrap_or_else(|e| panic!("{name}.{field} must still be readable: {e}"));
            assert_eq!(
                format!("{before:?}"),
                format!("{after:?}"),
                "{name}.{field} must keep the text it had — C leaves the link untouched"
            );
        }

        // The control: the same fields take a link of the type they DO expect,
        // so the gate refuses by type and not by class membership.
        db.put_record_field_from_ca_no_notify(
            "LK:CALC",
            "INPA",
            EpicsValue::String("SRC.VAL".into()),
        )
        .await
        .expect("a PV_LINK is what CONSTANT accepts (dbStaticLib.c:2408-2416)");
        let stored = db.get_pv("LK:CALC.INPA").unwrap();
        let EpicsValue::String(stored) = stored else {
            panic!("a link field serves as DBF_STRING, got {stored:?}");
        };
        assert!(
            stored.as_str_lossy().starts_with("SRC.VAL"),
            "the accepted link is the one that was written, got {stored:?}"
        );
    }

    /// C's request-type switch for a link field (`dbAccess.c:1084-1096`):
    /// `DBR_STRING`, or `DBR_CHAR`/`DBR_UCHAR` whose last element is the NUL,
    /// and `S_db_badDbrtype` for everything else. Measured against softIoc
    /// R7.0.10 over CA on `SDIS`, `INPA`, `OUT` and `LNK1` — a `DBR_DOUBLE`,
    /// `DBR_LONG`, `DBR_SHORT` or `DBR_ENUM` put fails the channel write and
    /// leaves the link text alone, while a lone NUL byte succeeds and CLEARS
    /// the link. The port used to convert every one of them to a string and
    /// store it, so `caput` of a number turned a link into `"5"`.
    ///
    /// `DESC` is the control: it is `DBF_STRING` and not a link, so the same
    /// requests are converted and stored there, in C and here alike. That is
    /// what makes this a rule about the link route rather than about strings.
    #[epics_macros_rs::epics_test]
    async fn a_link_field_takes_only_a_string_or_a_nul_terminated_char_array() {
        use crate::server::records::calc::CalcRecord;

        let db = PvDatabase::new();
        db.add_record("TY:CALC", Box::new(CalcRecord::new("A")))
            .await
            .unwrap();
        db.put_record_field_from_ca_no_notify(
            "TY:CALC",
            "SDIS",
            EpicsValue::String("SRC.VAL".into()),
        )
        .await
        .expect("a DBR_STRING link put is what C accepts");

        for bad in [
            EpicsValue::Double(5.0),
            EpicsValue::Long(5),
            EpicsValue::Short(5),
            EpicsValue::Enum(1),
            EpicsValue::Float(5.0),
            EpicsValue::Int64(5),
            // `pstring[nRequest - 1] != '\0'` with `nRequest == 1`.
            EpicsValue::Char(b'S'),
            EpicsValue::UChar(b'S'),
            // Same test with a longer buffer: the LAST element must be the NUL,
            // an interior one does not save it.
            EpicsValue::CharArray(b"SRC.VAL".to_vec().into()),
            EpicsValue::CharArray(b"SRC\0VAL".to_vec().into()),
        ] {
            let ca = db
                .put_record_field_from_ca_no_notify("TY:CALC", "SDIS", bad.clone())
                .await;
            assert!(
                matches!(ca, Err(crate::server::database::CaError::BadDbrType(_))),
                "a {bad:?} put to a link field is S_db_badDbrtype in C, got {ca:?}"
            );
            let restore = db.put_pv_no_process("TY:CALC.SDIS", bad.clone()).await;
            assert!(
                matches!(
                    restore,
                    Err(crate::server::database::CaError::BadDbrType(_))
                ),
                "put_pv_no_process is a dbPutField too, got {restore:?} for {bad:?}"
            );
            let held = db.get_pv("TY:CALC.SDIS").unwrap();
            assert!(
                matches!(&held, EpicsValue::String(s) if s.as_str_lossy().starts_with("SRC.VAL")),
                "a refused put must leave the link text alone, got {held:?}"
            );
        }

        // The NUL-terminated char array is C's other accepted form, and the
        // text is the C string it holds — not the byte values, and not the
        // bytes past the terminator.
        db.put_record_field_from_ca_no_notify(
            "TY:CALC",
            "SDIS",
            EpicsValue::CharArray(b"OTHER.VAL\0".to_vec().into()),
        )
        .await
        .expect("a NUL-terminated DBR_CHAR buffer is accepted");
        let held = db.get_pv("TY:CALC.SDIS").unwrap();
        assert!(
            matches!(&held, EpicsValue::String(s) if s.as_str_lossy().starts_with("OTHER.VAL")),
            "the stored text is the C string in the buffer, got {held:?}"
        );

        // A lone NUL is `nRequest == 1` with the terminator in place: accepted,
        // and the link text is empty. Storing the byte's decimal spelling
        // (`"0"`) is the bug this arm closes.
        db.put_record_field_from_ca_no_notify("TY:CALC", "SDIS", EpicsValue::Char(0))
            .await
            .expect("a lone NUL clears the link, as in C");
        assert_eq!(
            db.get_pv("TY:CALC.SDIS").unwrap(),
            EpicsValue::String("".into()),
            "C stores the empty C string, not the byte's decimal spelling"
        );

        // Control: DESC is DBF_STRING and not a link, so C converts and stores.
        db.put_record_field_from_ca_no_notify("TY:CALC", "DESC", EpicsValue::Double(5.0))
            .await
            .expect("a non-link string field converts, in C and here");
        assert!(
            matches!(db.get_pv("TY:CALC.DESC").unwrap(),
                     EpicsValue::String(s) if s.as_str_lossy() == "5"),
            "the control must show the refusal is the link route, not the string type"
        );
    }

    /// `put_pv_no_process` is a `dbPutField`, so it must run the
    /// `dbPutConvertRoutine` type row — not just the shape arm. A saved
    /// `DBF_DOUBLE` field stored as a string (`"3.5"`) has to reach the record
    /// through `putStringDouble`'s parse, the same row the client `dbPut` path
    /// runs, instead of being handed to `put_field` as a raw `String` that its
    /// numeric arm refuses. Before the type row was wired into
    /// `put_pv_no_process`, the positive restore below failed with
    /// `TypeMismatch` and the field kept its default `0.0`.
    #[epics_macros_rs::epics_test]
    async fn an_autosave_restore_runs_the_dbputconvertroutine_type_row() {
        use crate::server::records::calc::CalcRecord;

        let db = PvDatabase::new();
        db.add_record("TY:CALC", Box::new(CalcRecord::new("A+1")))
            .await
            .unwrap();

        // A served DBF_DOUBLE field restored from its saved string spelling is
        // PARSED through the type row, exactly as `caput CALC.A 3.5` would be.
        db.put_pv_no_process("TY:CALC.A", EpicsValue::String("3.5".into()))
            .await
            .expect("a numeric string restore parses through the convert row");
        assert!(
            matches!(db.get_pv("TY:CALC.A").unwrap(),
                     EpicsValue::Double(v) if (v - 3.5).abs() < 1e-9),
            "the restored A must be the parsed number 3.5, got {:?}",
            db.get_pv("TY:CALC.A")
        );

        // And an unparseable one is REFUSED by `epicsParseFloat64`, leaving the
        // field alone — the field-blind path would have stored `0.0` instead.
        let bad = db
            .put_pv_no_process("TY:CALC.A", EpicsValue::String("not_a_number".into()))
            .await;
        assert!(
            bad.is_err(),
            "an unparseable numeric restore is refused, got {bad:?}"
        );
        assert!(
            matches!(db.get_pv("TY:CALC.A").unwrap(),
                     EpicsValue::Double(v) if (v - 3.5).abs() < 1e-9),
            "a refused restore leaves A at 3.5, got {:?}",
            db.get_pv("TY:CALC.A")
        );
    }

    /// A `dbPut` of a link field is refused before anything changes, so it
    /// owes no relink: the lock sets keep their ids, and nothing reads the
    /// calling frame's record, which a frame holding it for writing (an OUT
    /// link put from inside its process) would turn into a panic.
    #[epics_macros_rs::epics_test]
    async fn a_refused_link_field_put_relinks_nothing() {
        use super::super::FrameGate;
        use crate::error::CaError;
        use crate::server::ioc_builder::IocBuilder;
        use std::collections::HashMap;

        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(ai, "SRC") {
    field(FLNK, "DST")
}
record(ai, "DST") {
}
record(ai, "OTHER") {
}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let ids = || ["SRC", "DST", "OTHER"].map(|r| db.lock_set_of(r).unwrap().id);
        let before = ids();
        assert_eq!(before[0], before[1], "FLNK joins SRC and DST");

        let src = db.get_record("SRC").unwrap();
        let gate = FrameGate::of_held(src.lock_record());
        let held = gate.frame(&src).write();
        for name in ["DST.FLNK", "DST.INP"] {
            let refused = db.put_pv_body(
                name.as_bytes(),
                EpicsValue::String("OTHER".into()),
                &mut super::PutChain::root(&mut crate::server::database::ProcStack::new()),
            );
            assert!(
                matches!(refused, Err(CaError::BadDbrType(_))),
                "{name}: {refused:?}"
            );
        }
        drop(held);
        drop(gate);

        assert_eq!(ids(), before);
    }

    /// Every put of a simple PV is in the type it has, its owner's
    /// `put_pv_and_post` too.
    #[epics_macros_rs::epics_test]
    async fn a_put_of_a_simple_pv_keeps_its_type() {
        let db = PvDatabase::new();
        db.add_pv("P", EpicsValue::Double(0.0)).await.unwrap();
        let text = |s: &str| EpicsValue::String(s.into());
        db.put_pv("P", text("1.5")).await.unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Double(1.5));
        db.put_pv_no_process("P", EpicsValue::Long(3))
            .await
            .unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Double(3.0));
        for refused in [
            db.put_pv("P", text("abc")).await,
            db.put_pv_no_process("P", text("abc")).await,
            db.put_pv_and_post("P", text("abc")).await,
        ] {
            assert!(matches!(
                refused,
                Err(crate::error::CaError::TypeMismatch(_))
            ));
        }
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Double(3.0));
        db.put_pv_and_post("P", text("4.5")).await.unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Double(4.5));
    }

    /// A number a simple PV's type has no room for is C's cast of it by a put,
    /// and refused by the owner's writes.
    #[epics_macros_rs::epics_test]
    async fn a_put_casts_what_an_owners_write_refuses() {
        let db = PvDatabase::new();
        db.add_pv("P", EpicsValue::Short(0)).await.unwrap();
        let of = |v: f64| EpicsValue::Double(v);
        db.put_pv("P", of(70000.0)).await.unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Short(4464));
        db.put_pv_no_process("P", of(70001.0)).await.unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Short(4465));
        let mut snapshot = db.find_pv("P").unwrap().snapshot();
        snapshot.value = of(f64::NAN);
        for refused in [
            db.put_pv_and_post("P", of(70000.0)).await,
            db.put_pv_and_post_with_origin("P", of(f64::NAN), 3).await,
            db.put_pv_and_post_snapshot("P", snapshot.clone()).await,
            db.post_pv_property("P", snapshot).await,
        ] {
            assert!(matches!(
                refused,
                Err(crate::error::CaError::TypeMismatch(_))
            ));
        }
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Short(4465));
        db.put_pv_and_post("P", of(4.7)).await.unwrap();
        assert_eq!(db.get_pv("P").unwrap(), EpicsValue::Short(4));
    }

    /// The `dbPutField` routes accept link fields, but their DISP, request
    /// type and `dbCanSetLink` refusals return before C's relink, so a
    /// refused put relinks nothing either — including from inside a frame
    /// that holds a record of the same set for writing.
    #[epics_macros_rs::epics_test]
    async fn a_refused_db_put_field_link_put_relinks_nothing() {
        use super::super::FrameGate;
        use crate::server::ioc_builder::IocBuilder;
        use std::collections::HashMap;

        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(ai, "SRC") {
    field(FLNK, "DST")
}
record(ai, "DST") {
}
record(ai, "OFF") {
    field(DISP, "1")
}
record(ai, "OTHER") {
}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let ids = || ["SRC", "DST", "OFF", "OTHER"].map(|r| db.lock_set_of(r).unwrap().id);
        let before = ids();
        let other = || EpicsValue::String("OTHER".into());
        let refusals = [
            ("DST.FLNK", EpicsValue::Double(1.0)),
            ("DST.INP", EpicsValue::String("#C0 S0".into())),
            ("OFF.FLNK", other()),
        ];

        let src = db.get_record("SRC").unwrap();
        let gate = FrameGate::of_held(src.lock_record());
        let held = gate.frame(&src).write();
        for (name, value) in refusals.clone() {
            let (record, field) = name.split_once('.').unwrap();
            let mut put = db.lock_for_put(record, field, &value);
            let refused = db.put_record_field_from_ca_body(
                put.target.as_ref().expect("the record is loaded"),
                field,
                value,
                super::NotifyRequest::New,
                &mut put.parses,
                &mut super::PutTail::default(),
            );
            assert!(refused.is_err(), "{name}: {refused:?}");
        }
        drop(held);
        drop(gate);
        assert_eq!(ids(), before);

        // The autosave route refuses on request type and `dbCanSetLink`; it
        // takes the put gate itself, so it runs outside the frame.
        for (name, value) in refusals.into_iter().take(2) {
            let refused = db.put_pv_no_process(name, value).await;
            assert!(refused.is_err(), "{name}: {refused:?}");
        }
        assert_eq!(ids(), before);
    }

    /// `LINK:A` and `LINK:B`, a lock set each.
    async fn two_linkable_records() -> PvDatabase {
        let db = PvDatabase::new();
        for name in ["LINK:A", "LINK:B"] {
            let ai = Box::new(crate::server::records::ai::AiRecord::new(0.0));
            db.add_record(name, ai).await.unwrap();
        }
        db.build_lock_sets();
        db
    }

    /// Every request `dbPutFieldLink`'s switch (`dbAccess.c:1084-1096`) reads
    /// `text` from.
    fn link_text_requests(text: &str) -> Vec<(&'static str, EpicsValue)> {
        let chars = |tail: &str| [text, tail].concat().into_bytes();
        let mut requests = vec![
            ("INP", EpicsValue::String(text.into())),
            ("INP", EpicsValue::StringArray(vec![text.into()].into())),
            ("INP", EpicsValue::CharArray(chars("\0").into())),
            ("INP$", EpicsValue::CharArray(chars("\0").into())),
            ("INP$", EpicsValue::UCharArray(chars("\0junk\0").into())),
        ];
        if text.is_empty() {
            requests.extend([
                ("INP$", EpicsValue::Char(0)),
                ("INP", EpicsValue::UChar(0)),
                ("INP$", EpicsValue::CharArray(Vec::new().into())),
            ]);
        }
        requests
    }

    /// C `dbPutFieldLink` locks the target of the text it stores
    /// (`dbAccess.c:1115-1123`), whichever request type brought the text; a
    /// request its switch refuses stores nothing.
    #[epics_macros_rs::epics_test]
    async fn a_link_put_s_gate_holds_the_target_its_text_names() {
        const TEXT: &str = "LINK:B NPP NMS";
        let db = two_linkable_records().await;
        let target = db.get_record("LINK:B").unwrap();
        let stores =
            |text: &str| db.get_pv("LINK:A.INP").unwrap() == EpicsValue::String(text.into());
        let put = |field, value: &EpicsValue| {
            let held = db.lock_for_put("LINK:A", field, value);
            let target_held = target.lock_record().held_by_this_thread();
            let put = db.put_record_field_from_ca_no_notify_already_locked(held, value.clone());
            (put.is_ok(), target_held)
        };
        for (field, value) in link_text_requests(TEXT) {
            for (clear_field, clear) in link_text_requests("") {
                assert_eq!(put(field, &value), (true, true), "{value:?}");
                assert!(stores(TEXT), "{value:?}");
                assert!(put(clear_field, &clear).0, "{clear:?}");
                assert!(stores(""), "{clear:?}");
            }
        }

        for value in [
            EpicsValue::Double(0.0),
            EpicsValue::Char(1),
            EpicsValue::CharArray(TEXT.as_bytes().to_vec().into()),
            EpicsValue::StringArray(vec![TEXT.into(), TEXT.into()].into()),
            EpicsValue::StringArray(Vec::new().into()),
        ] {
            assert!(!put("INP", &value).0, "{value:?}");
            assert!(stores(""), "{value:?}");
        }
    }

    /// Two records linked at each other from two threads: a put that took
    /// its target's set under its own would wedge both.
    #[epics_macros_rs::epics_test]
    async fn crossed_link_puts_of_any_request_type_never_wedge() {
        let db = two_linkable_records().await;
        let done = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let putters = [("LINK:A", "LINK:B"), ("LINK:B", "LINK:A")].map(|(record, target)| {
            let (db, done) = (db.clone(), done.clone());
            std::thread::spawn(move || {
                let requests = || link_text_requests(target).into_iter();
                let clears = link_text_requests("").into_iter().cycle();
                for _ in 0..500 {
                    for (set, clear) in requests().zip(clears.clone()) {
                        for (field, value) in [set, clear] {
                            let held = db.lock_for_put(record, field, &value);
                            db.put_record_field_from_ca_no_notify_already_locked(held, value)
                                .unwrap();
                        }
                    }
                }
                done.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            })
        });
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while done.load(std::sync::atomic::Ordering::SeqCst) < 2 {
            assert!(
                std::time::Instant::now() < deadline,
                "crossed link puts wedged"
            );
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        for putter in putters {
            putter.join().unwrap();
        }
    }

    /// `ACC` adds up the value `O` has at each of its cycles.
    async fn summing_records() -> std::sync::Arc<PvDatabase> {
        crate::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ao, "O") { field(FLNK, "ACC") }
                   record(calc, "ACC") {
                       field(INPA, "O") field(INPB, "ACC.VAL") field(CALC, "A+B")
                   }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0
    }

    fn put_processed(db: &PvDatabase, value: EpicsValue) -> crate::error::CaResult<()> {
        let put = db.put_field_from_client("O", "VAL", value, super::ProcessMode::Force, false);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        match std::pin::pin!(put).poll(&mut cx) {
            std::task::Poll::Ready(put) => put,
            std::task::Poll::Pending => panic!("a put that does not block has nothing to await"),
        }
    }

    /// pvxs holds one `DBLocker` over a put and its `doPostProcessing`
    /// (`ioc/singlesource.cpp:371-383`): each `process=true` put processes
    /// the value it wrote, never the one of another client.
    #[epics_macros_rs::epics_test]
    async fn concurrent_process_true_puts_each_process_their_own_value() {
        const PUTS: usize = 5_000;
        const VALUES: [f64; 2] = [1.0, 1e6];
        let db = &summing_records().await;
        let start = &std::sync::Barrier::new(VALUES.len());
        std::thread::scope(|s| {
            for value in VALUES {
                s.spawn(move || {
                    start.wait();
                    for _ in 0..PUTS {
                        put_processed(db, EpicsValue::Double(value)).unwrap();
                    }
                });
            }
        });
        assert_eq!(
            db.get_pv("ACC").unwrap(),
            EpicsValue::Double(PUTS as f64 * VALUES.iter().sum::<f64>())
        );
    }

    /// `doPostProcessing` (`ioc/iocsource.cpp:404-419`) processes an idle
    /// record and leaves RPRO on an active one; a refused put never gets
    /// there.
    #[epics_macros_rs::epics_test]
    async fn a_process_true_put_processes_only_an_idle_record_it_wrote() {
        let db = summing_records().await;
        let rec = db.get_record("O").unwrap();
        let after = |put: EpicsValue| {
            let ok = put_processed(&db, put).is_ok();
            assert!(!rec.lock_record().held_by_this_thread());
            let rpro = rec.read().common.rpro;
            (ok, db.get_pv("O").unwrap(), rpro, db.get_pv("ACC").unwrap())
        };
        let double = EpicsValue::Double;

        assert_eq!(after(double(2.0)), (true, double(2.0), 0, double(2.0)));
        let refused = EpicsValue::String("no number".into());
        assert_eq!(after(refused), (false, double(2.0), 0, double(2.0)));
        rec.write().enter_pact();
        assert_eq!(after(double(3.0)), (true, double(3.0), 1, double(2.0)));
    }

    /// C `dbPutFieldLink` parses the text (`dbAccess.c:1101`) before
    /// `dbScanLockMany` (`:1123`), and a transform INPx `special()` re-seed (`transformRecord.c:718`)
    /// reads that parse: no link parse runs under a put gate on the CA put,
    /// the no-notify put or the restore, and the replaced parse is freed by
    /// the time the put returns.
    #[epics_macros_rs::epics_test]
    async fn a_link_text_put_parses_before_its_gate() {
        use crate::server::record::record_instance::put_gate_probe;
        use std::collections::HashMap;

        let (db, _) = crate::server::ioc_builder::IocBuilder::new()
            .register_record_type("transform", || {
                Box::new(crate::server::records::transform::TransformRecord::default())
            })
            .db_string(
                r#"
record(transform, "CO") { field(INPA, "SRC") }
record(ao, "AO") { field(OUT, "SRC PP") }
record(ai, "SRC") {}
"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let co = db.get_record("CO").unwrap();
        let old_inpa = || std::sync::Arc::downgrade(co.read().record_link("INPA"));
        let text = |t: &str| EpicsValue::String(t.into());
        put_gate_probe::take();

        let old = old_inpa();
        db.put_record_field_from_ca("CO", "INPA", text("7"))
            .await
            .unwrap();
        assert_eq!(put_gate_probe::take(), 0, "CA put: parses under the gate");
        assert!(
            old.upgrade().is_none(),
            "CA put: the old INPA parse outlived the put"
        );
        assert_eq!(
            db.get_pv("CO.A").unwrap(),
            EpicsValue::Double(7.0),
            "re-seeded"
        );

        // A `dbCommon` link: its parse is the framework's, not a slot.
        db.put_record_field_from_ca_no_notify("AO", "OUT", text("CO PP"))
            .await
            .unwrap();
        assert_eq!(
            put_gate_probe::take(),
            0,
            "no-notify put: parses under the gate"
        );

        let old = old_inpa();
        db.put_pv_no_process("CO.INPA", text("9")).await.unwrap();
        assert_eq!(put_gate_probe::take(), 0, "restore: parses under the gate");
        assert!(
            old.upgrade().is_none(),
            "restore: the old INPA parse outlived the put"
        );
        assert_eq!(
            db.get_pv("CO.A").unwrap(),
            EpicsValue::Double(9.0),
            "re-seeded"
        );
    }

    /// A by-name link put whose record is removed and re-added between its
    /// parse and its gate parses once, as C's `dbPutFieldLink` does, so
    /// `warn_discarded_cp` prints once. The parse is the removed record's,
    /// so a replacement of any type refuses the put as one to a record that
    /// is gone.
    #[epics_macros_rs::epics_test]
    async fn a_link_put_that_loses_its_record_parses_once() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::log::{errlog_add_listener, errlog_flush, errlog_remove_listener};
        use crate::server::record::Record;
        let ao = || -> Box<dyn Record> { Box::new(crate::server::records::ao::AoRecord::new(0.0)) };
        let bo = || -> Box<dyn Record> { Box::new(crate::server::records::bo::BoRecord::new(0)) };
        let text = || EpicsValue::String("LOSE:ELSEWHERE CP".into());
        let db = PvDatabase::new();
        for (name, replacement) in [("LOSE:AO", ao()), ("LOSE:BO", bo())] {
            db.add_record(name, ao()).await.unwrap();
            let heard = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let id = errlog_add_listener({
                let (heard, needle) = (heard.clone(), format!("{name}.OUT"));
                move |m| {
                    if m.contains(&needle) {
                        heard.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    }
                }
            });
            let parses = || {
                errlog_flush();
                heard.load(std::sync::atomic::Ordering::Relaxed)
            };

            let old = db.get_record(name).unwrap();
            let held = db.lock_instance(&old);
            let putter = std::thread::spawn({
                let db = db.clone();
                move || {
                    crate::runtime::task::block_on_sync(db.put_record_field_from_ca(
                        name,
                        "OUT",
                        text(),
                    ))
                }
            });
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while parses() == 0 {
                assert!(
                    std::time::Instant::now() < deadline,
                    "{name}: the put parses"
                );
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            assert!(db.remove_record(name).await);
            db.add_record(name, replacement).await.unwrap();
            drop(held);
            let put = putter.join().unwrap().unwrap();

            assert_eq!(parses(), 1, "{name}: parses of the one put");
            errlog_remove_listener(id);
            let channel = format!("{name}.OUT");
            assert!(
                matches!(&put, Err(crate::error::CaError::ChannelNotFound(n)) if *n == channel),
                "{name}: {put:?}"
            );
            let out = db.get_pv(&channel).unwrap();
            assert_eq!(out, EpicsValue::String("".into()), "{name}");
        }
    }

    /// `put` on a thread of its own, its outcome once the record its lookup
    /// found, held here, is removed and `replacement` registered under `name`.
    async fn put_across_a_replacement<T: Send + 'static>(
        db: &PvDatabase,
        name: &'static str,
        replacement: Box<dyn crate::server::record::Record>,
        put: impl FnOnce(PvDatabase) -> T + Send + 'static,
    ) -> T {
        let old = db.get_record(name).unwrap();
        let held = db.lock_instance(&old);
        let unfound = std::sync::Arc::strong_count(&old);
        let putter = std::thread::spawn({
            let db = db.clone();
            move || put(db)
        });
        // The putter's lookup holds the cell it found.
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while std::sync::Arc::strong_count(&old) == unfound {
            assert!(
                std::time::Instant::now() < deadline,
                "{name}: the put looks the record up"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(db.remove_record(name).await);
        db.add_record(name, replacement).await.unwrap();
        drop(held);
        putter.join().unwrap()
    }

    /// What a put resolves before its gate is a fact of the record it read,
    /// not of its type: a STRING waveform's `VAL$` is not a DOUBLE one's.
    #[epics_macros_rs::epics_test]
    async fn a_put_prepared_on_a_removed_record_refuses_its_replacement() {
        use crate::server::records::waveform::WaveformRecord;
        use crate::types::DbFieldType;
        let db = PvDatabase::new();
        let string = Box::new(WaveformRecord::new(4, DbFieldType::String));
        db.add_record("W", string).await.unwrap();
        let double = Box::new(WaveformRecord::new(4, DbFieldType::Double));
        let put = put_across_a_replacement(&db, "W", double, |db| {
            let value = EpicsValue::String("abc".into());
            crate::runtime::task::block_on_sync(db.put_pv_no_process("W.VAL$", value)).unwrap()
        })
        .await;
        assert!(
            matches!(&put, Err(crate::error::CaError::ChannelNotFound(n)) if n == "W.VAL$"),
            "{put:?}"
        );
    }

    /// A put that resolves nothing before its gate holds nothing of the
    /// record its lookup found, so it takes the one its name names once the
    /// gate holds, of any type.
    #[epics_macros_rs::epics_test]
    async fn an_alarm_ack_takes_the_record_that_replaced_its_lookup() {
        use crate::server::record::AlarmAck;
        let db = PvDatabase::new();
        let ao = Box::new(crate::server::records::ao::AoRecord::new(0.0));
        db.add_record("ACK", ao).await.unwrap();
        let bo = Box::new(crate::server::records::bo::BoRecord::new(0));
        let put = put_across_a_replacement(&db, "ACK", bo, |db| {
            let ack = db.put_alarm_ack_from_ca("ACK", "VAL", AlarmAck::Transient, 0);
            crate::runtime::task::block_on_sync(ack).unwrap()
        })
        .await;
        put.unwrap();
        assert_eq!(db.get_pv("ACK.ACKT").unwrap(), EpicsValue::Short(0));
    }
}

/// C `dbAccessDebugPUTF` (`dbAccess.c:69`), declared by `dbCore.dbd:26`
/// for `var dbAccessDebugPUTF 1`. C tests it with a bare `if`, so any
/// non-zero value sets it.
static DB_ACCESS_DEBUG_PUTF: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(0);

#[inline]
pub(crate) fn db_access_debug_putf() -> i32 {
    DB_ACCESS_DEBUG_PUTF.load(std::sync::atomic::Ordering::Relaxed)
}

pub(crate) fn set_db_access_debug_putf(value: i32) {
    DB_ACCESS_DEBUG_PUTF.store(value, std::sync::atomic::Ordering::Relaxed);
}

/// The C put whose PACT split a put-driven process is: it names the line
/// `db_process_claim` prints when it defers to RPRO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PutSplit {
    /// `dbPutField` (`dbAccess.c:1271-1274`), and `db_process`
    /// (`db_access.c:1048-1051`), which prints the same line.
    DbPutField,
    /// pvxs `IOCSource::doPostProcessing` (`iocsource.cpp:402-406`).
    PvxsPostProcessing,
}

impl PutSplit {
    #[cold]
    fn trace_rpro(self, record: impl std::fmt::Display) {
        let what = match self {
            PutSplit::DbPutField => "dbPutField",
            PutSplit::PvxsPostProcessing => "single source onPut",
        };
        crate::stdout_println!(
            "{}: {what} to Active '{record}', setting RPRO=1",
            crate::runtime::task::thread_name_self()
        );
    }
}

/// What a put-driven process is run for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ProcessDriver {
    Put(PutSplit),
    Notify(NotifyArrival),
}

/// C `db_process`'s PACT split (`db_access.c:1046-1057`), shared by every
/// put-driven process and every CA CP/CPP update (`dbCa.c:1255`): an active
/// record takes RPRO and is not processed; an idle one takes PUTF, but for a
/// restarted put-notify ([`NotifyArrival::raise_putf`]). Returns whether the
/// caller goes on to process it. `held` is the record's lock set, which C
/// holds from the claim to the end of the process.
///
/// A put-notify has no RPRO line: `processNotifyCommon` waits out PACT before
/// it processes (`dbNotify.c:225-232`).
pub(crate) fn db_process_claim(
    rec: &crate::server::record::RecordCell,
    held: &super::SetGuard,
    driver: ProcessDriver,
) -> bool {
    let mut instance = rec.write_in(held);
    if rec.is_processing(&instance) {
        if let ProcessDriver::Put(split) = driver
            && db_access_debug_putf() != 0
            && instance.common.tpro != 0
        {
            split.trace_rpro(&instance.name);
        }
        instance.common.rpro = 1;
        return false;
    }
    match driver {
        ProcessDriver::Put(_) => instance.common.putf = true,
        ProcessDriver::Notify(arrival) => arrival.raise_putf(&mut instance.common),
    }
    true
}
