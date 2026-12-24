use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::{
    CycleHooks, EPICS_TIME_EVENT_DEVICE_TIME, FieldDesc, FieldIx, Monitor, ProcessContext,
    ProcessOutcome, Record, declared_field_ix,
};
use epics_base_rs::server::record::{RecordFields, record_impl};
use epics_base_rs::types::{EpicsValue, PvString, WallTime};

use super::dbd_generated;
use crate::device_support::time_of_day::{epics_time_parts, local_time};

const RVAL: FieldIx = declared_field_ix(dbd_generated::TIMESTAMP_FIELDS, "RVAL");

/// Maximum number of visible (non-NUL) bytes in the VAL/OVAL fields.
///
/// `timestampRecord.dbd` declares `VAL`/`OVAL` as `char val[40]`, and C
/// `timestampRecord.c:140` calls `epicsTimeToStrftime(val, sizeof(val), ...)`.
/// `epicsTimeToStrftime` wraps `strftime`, which writes at most
/// `sizeof(val)` bytes *including* the terminating NUL — so the buffer
/// holds at most 39 visible characters. A Rust `String` carries no NUL
/// terminator, so the visible-byte bound is 39, not 40.
const VAL_VISIBLE_MAX: usize = 39;

/// Timestamp format strings indexed by TST field value.
///
/// Mirrors the `switch(tst)` in `timestampRecord.c:100-138`. Any TST value
/// outside `0..=10` falls through C's `default:` branch to format 0
/// (`YY/MM/DD HH:MM:SS`).
const TIMESTAMP_FORMATS: &[&str] = &[
    "%y/%m/%d %H:%M:%S", // 0  timestampTST_YY_MM_DD_HH_MM_SS
    "%m/%d/%y %H:%M:%S", // 1  timestampTST_MM_DD_YY_HH_MM_SS
    "%b %d %H:%M:%S %y", // 2  timestampTST_MM_DD_HH_MM_SS_YY
    "%b %d %H:%M:%S",    // 3  timestampTST_MM_DD_HH_MM_SS
    "%H:%M:%S",          // 4  timestampTST_HH_MM_SS
    "%H:%M",             // 5  timestampTST_HH_MM
    "%d/%m/%y %H:%M:%S", // 6  timestampTST_DD_MM_YY_HH_MM_SS
    "%d %b %H:%M:%S %y", // 7  timestampTST_DD_MM_HH_MM_SS_YY
    "%d-%b-%Y %H:%M:%S", // 8  timestampTST_VMS
    "%b %d %Y %H:%M:%S", // 9  timestampTST_MM_DD_YYYY, then `.%03f`
    "%m/%d/%y %H:%M:%S", // 10 timestampTST_MM_DD_YY, then `.%03f`
];

/// Timestamp record — generates formatted timestamp strings.
///
/// Ported from EPICS std module `timestampRecord.c`.
#[derive(RecordFields)]
#[record(
    type = "timestamp",
    crate_path = "epics_base_rs",
    slots = "crate::records::dbd_generated::slots"
)]
pub struct TimestampRecord {
    /// Current formatted timestamp string (VAL).
    #[field(put = Self::put_val)]
    pub val: PvString,
    /// Previous value for change detection (OVAL).
    pub oval: PvString,
    /// Seconds past EPICS epoch (RVAL). DBF_ULONG in C; the Rust value
    /// model has no unsigned-32 scalar, so this follows the project
    /// convention of mapping DBF_ULONG to `i32`/`EpicsValue::Long`.
    /// `field(RVAL,DBF_ULONG)` (`timestampRecord.dbd:28`) — C
    /// `ptimestamp->rval = ptimestamp->time.secPastEpoch` (`timestampRecord.c:94`),
    /// and `secPastEpoch` is an `epicsUInt32`. Stored `i32` and served
    /// `EpicsValue::Long` while the port hand-wrote its own field table.
    pub rval: u32,
    /// Timestamp format selector (TST), a DBF_MENU. Values `0..=10`
    /// select an explicit format; any other value is rendered with
    /// format 0 (C `switch` `default:` branch).
    pub tst: i16,
    /// `dbCommon.tse` as the pass began, before its stamp reads TSEL.
    #[state]
    tse: i16,
}

impl Default for TimestampRecord {
    fn default() -> Self {
        Self {
            val: PvString::new(),
            oval: PvString::new(),
            rval: 0,
            tst: 0,
            tse: 0,
        }
    }
}

impl TimestampRecord {
    fn format_time(&self, sec_past_epoch: u32, nsec: u32) -> PvString {
        let tst = match self.tst {
            tst @ 1..=10 => tst as usize,
            _ => 0,
        };
        let mut formatted = local_time(sec_past_epoch)
            .format(TIMESTAMP_FORMATS[tst])
            .to_string();
        if tst >= 9 {
            let ms = round_subsec_to_millis(nsec);
            formatted.push_str(&format!(".{ms:03}"));
        }
        truncate_to(PvString::from(formatted), VAL_VISIBLE_MAX)
    }
}

/// Truncate `s` to at most `max` bytes.
///
/// C stores VAL/OVAL in a fixed `char[40]` buffer whose last byte is the
/// NUL terminator, so at most 39 visible bytes survive. C `strftime`
/// truncates the buffer byte for byte, so this cut is on a raw byte
/// boundary and a non-UTF-8 VAL written by a client round-trips verbatim.
fn truncate_to(s: PvString, max: usize) -> PvString {
    if s.len() > max {
        PvString::from_bytes(s.as_bytes()[..max].to_vec())
    } else {
        s
    }
}

/// Round a sub-second nanosecond count to a 3-digit millisecond field.
///
/// C `epicsTime.cpp:234-239` renders the `%03f` fractional field by
/// ROUNDING the nanoseconds to the nearest millisecond, with a clamp
/// that prevents the rounded value from carrying into whole seconds:
/// ```text
/// frac = nsec + div[fracWid]/2;            // div[3] = 1e6, so +5e5
/// if (frac >= 1000000000) frac = 1000000000 - 1;
/// frac /= div[fracWid];                    // /1e6 -> 0..=999
/// ```
/// A naive `nsec / 1_000_000` truncates, biasing every value on a
/// half-millisecond boundary down by one (e.g. 1.7 ms → `.001` instead
/// of `.002`). The `min` clamp keeps a near-`1e9` nanosecond count from
/// rounding up to `1000` ms (which would need a carry into the seconds
/// field C never performs here).
fn round_subsec_to_millis(nsec: u32) -> u32 {
    let frac = (nsec + 500_000).min(1_000_000_000 - 1);
    frac / 1_000_000
}

impl TimestampRecord {
    #[inline(always)]
    fn put_val(&mut self, name: &'static str, value: EpicsValue) -> CaResult<()> {
        match value {
            EpicsValue::String(v) => {
                // VAL is a `char[40]` field in C; the last byte is the
                // NUL terminator, so 39 visible bytes at most.
                self.val = truncate_to(v, VAL_VISIBLE_MAX);
                Ok(())
            }
            _ => Err(CaError::TypeMismatch(name.into())),
        }
    }
}

#[record_impl(crate_path = "epics_base_rs")]
impl Record for TimestampRecord {
    epics_base_rs::slot_map!(crate::records::dbd_generated::slots::timestamp;
        RVAL => rval);

    fn record_type(&self) -> &'static str {
        "timestamp"
    }

    /// VAL and RVAL follow the stamp, in [`Self::time_stamped`].
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete())
    }

    fn cycle_hooks(&self) -> CycleHooks {
        CycleHooks::ALL.union(CycleHooks::STAMP_REQUEST)
    }

    /// C `timestampRecord.c:90-93` tests TSE itself, ahead of the TSEL read
    /// inside `recGblGetTimeStamp`.
    fn take_time_stamp_request(&mut self) -> bool {
        self.tse != EPICS_TIME_EVENT_DEVICE_TIME
    }

    /// `time(0)`.
    fn own_time_stamp(&mut self) -> Option<WallTime> {
        Some(WallTime::from_unix(WallTime::now().unix_secs(), 0))
    }

    fn time_stamped(&mut self, time: WallTime) {
        let (sec_past_epoch, nsec) = epics_time_parts(time);
        self.rval = sec_past_epoch;
        self.val = if self.rval == 0 {
            "-NULL-".into()
        } else {
            self.format_time(sec_past_epoch, nsec)
        };
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        dbd_generated::TIMESTAMP_FIELDS
    }

    fn declared_dbaddr_fields(&self) -> Option<&'static [&'static str]> {
        Some(dbd_generated::TIMESTAMP_DBADDR)
    }

    fn set_process_context(&mut self, ctx: &ProcessContext) {
        self.tse = ctx.tse;
    }

    /// C `monitor()` (`timestampRecord.c:152-164`): VAL and RVAL, with the
    /// alarm mask and `DBE_VALUE|DBE_LOG`, only when the rendered string moved
    /// (`strncmp(oval, val)`), then OVAL takes VAL. An alarm alone posts
    /// nothing, and RVAL, refreshed every process, posts only with VAL.
    fn monitor(&mut self, m: &mut Monitor<'_>) {
        if self.oval != self.val {
            let mask = m.alarm_mask() | EventMask::VALUE | EventMask::LOG;
            m.post_val(mask);
            m.post_ix(RVAL, mask);
            self.oval.clone_from(&self.val);
        }
    }

    fn clears_udf(&self) -> bool {
        true
    }
}

#[cfg(test)]
mod subsec_round_tests {
    use super::round_subsec_to_millis;

    // C `epicsTime.cpp:234-239` rounds the `%03f` fractional field to
    // the nearest millisecond; the previous `nsec / 1e6` truncated.
    #[test]
    fn rounds_to_nearest_millisecond() {
        // Below the half-ms point: rounds down.
        assert_eq!(round_subsec_to_millis(0), 0);
        assert_eq!(round_subsec_to_millis(499_999), 0);
        assert_eq!(round_subsec_to_millis(1_400_000), 1);
        // Exactly half a millisecond: C's `+ div/2` rounds up.
        assert_eq!(round_subsec_to_millis(500_000), 1);
        assert_eq!(round_subsec_to_millis(1_500_000), 2);
        // Above the half-ms point: rounds up — the case truncation got
        // wrong (1.7 ms truncated to .001, now rounds to .002).
        assert_eq!(round_subsec_to_millis(1_700_000), 2);
    }

    // The clamp keeps a near-1e9 nanosecond count from rounding up to
    // 1000 ms (C `if (frac >= 1e9) frac = 1e9 - 1`), which would need a
    // carry into the seconds field the record never performs.
    #[test]
    fn clamps_instead_of_carrying_into_seconds() {
        assert_eq!(round_subsec_to_millis(999_500_000), 999);
        assert_eq!(round_subsec_to_millis(999_999_999), 999);
    }
}

#[cfg(test)]
mod menu_choice_tests {
    use super::{TimestampRecord, dbd_generated};
    use epics_base_rs::server::record::FieldDeclaration;
    use epics_base_rs::server::record::{Record, RecordInstance};
    use epics_base_rs::types::EpicsValue;

    // TST is menu(timestampTST) served as Short; the base snapshot path
    // promotes it to DBR_ENUM and attaches the wire-visible format labels.
    #[test]
    fn timestamp_tst_snapshot_is_enum_with_labels() {
        let mut rec = TimestampRecord::default();
        rec.put_field("TST", EpicsValue::Short(4)).unwrap(); // HH:MM:SS
        let inst = RecordInstance::new("TS:TST", rec);

        let snap = inst.snapshot_for_field("TST").unwrap();
        assert_eq!(snap.value, EpicsValue::Enum(4));
        let strings = &snap.enums.as_ref().unwrap().strings;
        assert_eq!(strings.len(), 11);
        assert_eq!(strings[4], "HH:MM:SS");
    }

    /// The choices are the DECLARATION's, not a record hook's: `TST` is
    /// `DBF_MENU menu(timestampTST)` in `timestampRecord.dbd`, so its
    /// `FieldDesc` carries the choices and every consumer reads them from
    /// there. This used to assert a hand-written `TIMESTAMP_TST_CHOICES` that
    /// `menu_field_choices` returned — a second declaration of the same menu.
    #[test]
    fn timestamp_tst_choices_come_from_the_declaration() {
        let rec = TimestampRecord::default();
        let tst = rec
            .field_list()
            .iter()
            .find(|f| f.name == "TST")
            .expect("TST is declared");
        assert_eq!(tst.menu, Some(dbd_generated::MENU_TIMESTAMP_TST));
        let val = rec
            .field_list()
            .iter()
            .find(|f| f.name == "VAL")
            .expect("VAL is declared");
        assert_eq!(val.menu, None);
    }
}
