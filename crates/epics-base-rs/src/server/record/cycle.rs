//! The `dbCommon` stages a record that runs its own C `process()` calls, in
//! the order its C `process()` names them.

use super::monitor::Monitor;
use super::record_instance::{FieldSubscriber, UdfAlarm};
use super::{CommonFields, FieldDesc, ProcessSnapshot};
use crate::server::recgbl::{self, AlarmResetResult, EventMask};

/// A record type that runs its own C `process()` on the cycle
/// [`Record::process_owner`](super::Record::process_owner) hands it.
pub trait ProcessOwner {
    /// C `process()` from `readValue` to `recGblFwdLink`, calling each
    /// `dbCommon` stage on `cx` where its C source calls it.
    fn process_in(&mut self, cx: &mut Cycle<'_>) -> crate::error::DbResult;
}

/// What [`ProcessOwner::process_in`] reaches besides the record itself: one
/// soft-channel cycle with a constant INP, a TSEL that is no link and SIMM
/// NO, under the record's lock.
pub struct Cycle<'a> {
    name: &'a [u8],
    common: &'a mut CommonFields,
    udf_alarm: Option<UdfAlarm>,
    fields: &'static [FieldDesc],
    val: Option<&'static FieldDesc>,
    subs: &'a [FieldSubscriber],
    snapshot: &'a mut ProcessSnapshot,
    pub(crate) reset: Option<AlarmResetResult>,
    pub(crate) fires_fwd: bool,
}

impl<'a> Cycle<'a> {
    #[inline(always)]
    pub(crate) fn new(
        name: &'a [u8],
        common: &'a mut CommonFields,
        udf_alarm: Option<UdfAlarm>,
        fields: &'static [FieldDesc],
        val: Option<&'static FieldDesc>,
        subs: &'a [FieldSubscriber],
        snapshot: &'a mut ProcessSnapshot,
    ) -> Self {
        Self {
            name,
            common,
            udf_alarm,
            fields,
            val,
            subs,
            snapshot,
            reset: None,
            fires_fwd: false,
        }
    }

    #[inline(always)]
    pub fn common(&mut self) -> &mut CommonFields {
        self.common
    }

    /// `recGblGetTimeStampSimm`, with C's `timeLast = prec->time` before it.
    #[inline(always)]
    pub fn stamp(&mut self) {
        let begun = self.common.begin_stamp();
        // SIMM is NO on this cycle, so no SIOL stamp is asked for.
        crate::server::database::TselStamp::None
            .stamp_begun(begun, self.name, self.common, || false);
    }

    /// The type's `if (prec->udf) recGblSetSevr(prec, UDF_ALARM, ...)`.
    #[inline(always)]
    pub fn check_udf(&mut self) {
        if let Some(udf) = self.udf_alarm {
            recgbl::rec_gbl_check_udf(self.common, udf.exact_one, udf.severity, udf.message);
        }
    }

    /// `monitor()`'s opening `recGblResetAlarms`; the posts the record makes
    /// on the returned [`Monitor`] are delivered once it returns.
    #[inline(always)]
    pub fn monitor(&mut self) -> Monitor<'_> {
        let reset = recgbl::rec_gbl_reset_alarms(self.common);
        let mask = if reset.alarm_changed || reset.amsg_changed {
            EventMask::ALARM
        } else {
            EventMask::NONE
        };
        self.reset = Some(reset);
        Monitor::new(
            mask,
            self.common,
            self.fields,
            self.val,
            self.subs,
            self.snapshot,
        )
    }

    /// `recGblFwdLink`: FLNK is processed once the record returns.
    #[inline(always)]
    pub fn fwd_link(&mut self) {
        self.fires_fwd = true;
    }
}
