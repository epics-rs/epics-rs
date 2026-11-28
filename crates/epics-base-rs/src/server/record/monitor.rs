//! What a record's C `monitor()` hands `db_post_events`, and nothing else.

use std::borrow::Cow;

use super::record_instance::{FieldSubscriber, field_desc_in};
use super::{
    CommonFields, CycleMarks, CyclePostMask, FieldDesc, FieldIx, FieldSlot, PostName, PostedValue,
    ProcessSnapshot,
};
use crate::server::recgbl::EventMask;

/// The posting side of one process cycle's `monitor()`, handed to
/// [`Record::monitor`](super::Record::monitor) after `recGblResetAlarms`.
///
/// A post names a field and a mask, as `db_post_events` does; the value is
/// read once the record is released. A post nobody is subscribed to keeps
/// only its mask.
pub struct Monitor<'a> {
    alarm_mask: EventMask,
    common: &'a mut CommonFields,
    fields: &'static [FieldDesc],
    val: Option<&'static FieldDesc>,
    subs: &'a [FieldSubscriber],
    snapshot: &'a mut ProcessSnapshot,
    /// A unit test's [`monitor_posts`] keeps every post's name.
    #[cfg(test)]
    watch_all: bool,
}

impl<'a> Monitor<'a> {
    pub(crate) fn new(
        alarm_mask: EventMask,
        common: &'a mut CommonFields,
        fields: &'static [FieldDesc],
        val: Option<&'static FieldDesc>,
        subs: &'a [FieldSubscriber],
        snapshot: &'a mut ProcessSnapshot,
    ) -> Self {
        Self {
            alarm_mask,
            common,
            fields,
            val,
            subs,
            snapshot,
            #[cfg(test)]
            watch_all: false,
        }
    }

    /// `recGblResetAlarms`' return: `DBE_ALARM` when the severity, status or
    /// message moved this cycle.
    #[inline(always)]
    pub fn alarm_mask(&self) -> EventMask {
        self.alarm_mask
    }

    pub fn common(&self) -> &CommonFields {
        self.common
    }

    /// The `dbCommon` cells a record without its own MLST/ALST deadbands VAL
    /// against.
    pub fn common_mut(&mut self) -> &mut CommonFields {
        self.common
    }

    /// `db_post_events(prec, &field, mask)` of the record's own field at
    /// `slot`. An empty mask posts nothing, as in C.
    #[inline(always)]
    pub fn post(&mut self, slot: FieldSlot, mask: EventMask) {
        if mask.is_empty() {
            return;
        }
        if let Some(desc) = self.fields.get(usize::from(slot.0)) {
            self.post_name(PostName::Declared(desc), mask);
        }
    }

    /// [`Self::post`] of VAL, by name for a type with no field table.
    #[inline(always)]
    pub fn post_val(&mut self, mask: EventMask) {
        if mask.is_empty() {
            return;
        }
        match self.val {
            Some(desc) => self.post_name(PostName::Declared(desc), mask),
            None => self.post_name(PostName::Named(Cow::Borrowed("VAL")), mask),
        }
    }

    /// [`Self::post`] of the field at `ix` in `dbCommon`-then-own order.
    pub fn post_ix(&mut self, ix: FieldIx, mask: EventMask) {
        if mask.is_empty() {
            return;
        }
        if let Some(desc) = super::field_at(self.fields, ix) {
            self.post_name(PostName::Declared(desc), mask);
        }
    }

    /// [`Self::post`] of a field by name; a name the type declares posts as
    /// its declaration.
    pub fn post_named(&mut self, name: &'static str, mask: EventMask) {
        if mask.is_empty() {
            return;
        }
        let post = match field_desc_in(self.fields, name) {
            Some(desc) if desc.name == name => PostName::Declared(desc),
            _ => PostName::Named(Cow::Borrowed(name)),
        };
        self.post_name(post, mask);
    }

    /// The marks the record made during `process()`, each with the mask of
    /// the C call site that made it. `monitor_mask` is the C `monitor()`'s
    /// own mask at the point the marks post.
    pub fn post_marks(&mut self, marks: CycleMarks, monitor_mask: EventMask) {
        let aux = self.alarm_mask | EventMask::VALUE | EventMask::LOG;
        for (ix, cycle_mask) in marks {
            let mask = match cycle_mask {
                CyclePostMask::Value => EventMask::VALUE,
                CyclePostMask::ValueLog => EventMask::VALUE | EventMask::LOG,
                CyclePostMask::MonitorValueLog
                | CyclePostMask::ResetValueLog
                | CyclePostMask::ResetValueLogOnAlarm => aux,
                CyclePostMask::ResetAlarm => self.alarm_mask,
                CyclePostMask::MonitorValue => monitor_mask | EventMask::VALUE,
                CyclePostMask::MonitorLog => monitor_mask | EventMask::LOG,
            };
            self.post_ix(ix, mask);
        }
    }

    /// C's input loop `if (*pnew != *pprev || always) { db_post_events(prec,
    /// pnew, mask); *pprev = *pnew; }` over the fields at consecutive slots
    /// from `first`. Returns whether it wrote `prev`.
    #[inline(always)]
    pub fn post_moved<const N: usize>(
        &mut self,
        first: FieldSlot,
        new: &[f64; N],
        prev: &mut [f64; N],
        always: bool,
        mask: EventMask,
    ) -> bool {
        const { assert!(N <= 64) };
        // One branch-free pass finds which inputs moved, and only those are
        // copied: a moving cycle moves a few of them.
        let mut moved = if always {
            u64::MAX.checked_shr(64 - N as u32).unwrap_or(0)
        } else {
            new.iter()
                .zip(prev.iter())
                .enumerate()
                .fold(0, |m, (i, (n, p))| m | (u64::from(n != p) << i))
        };
        if moved == 0 {
            return false;
        }
        let mut copy = moved;
        while copy != 0 {
            let i = copy.trailing_zeros() as usize;
            copy &= copy - 1;
            prev[i] = new[i];
        }
        if mask.is_empty() {
            return true;
        }
        let run = self.fields.get(usize::from(first.0)..).unwrap_or_default();
        let run = &run[..run.len().min(N)];
        // A slot past the table posts nothing, as in `post`.
        moved &= u64::MAX.checked_shr(64 - run.len() as u32).unwrap_or(0);
        // Each monitor is matched against the run once, not once per post: an
        // input NaN moves on every cycle.
        let watched = self.subs.iter().fold(0, |w, sub| w | sub.watched_in(run));
        #[cfg(test)]
        let watched = if self.watch_all { u64::MAX } else { watched };
        if moved & !watched != 0 {
            self.snapshot.push_unwatched(mask);
        }
        let mut hit = moved & watched;
        while hit != 0 {
            let i = hit.trailing_zeros() as usize;
            hit &= hit - 1;
            self.snapshot
                .push((PostName::Declared(&run[i]), PostedValue::Ref, mask));
        }
        true
    }

    #[inline(always)]
    fn post_name(&mut self, name: PostName, mask: EventMask) {
        #[cfg(test)]
        if self.watch_all {
            return self.snapshot.push((name, PostedValue::Ref, mask));
        }
        if self.subs.iter().any(|sub| sub.watches(&name)) {
            self.snapshot.push((name, PostedValue::Ref, mask));
        } else {
            self.snapshot.push_unwatched(mask);
        }
    }
}

/// C's usual `monitor()`, for a type that writes none: VAL against MDEL/ADEL
/// with `dbCommon`'s MLST/ALST, and every cycle for a VAL that is no number;
/// then the marks `process()` made.
pub fn default_monitor<R: super::Record + ?Sized>(record: &mut R, m: &mut Monitor<'_>) {
    let mut mask = m.alarm_mask();
    match record
        .val()
        .as_ref()
        .and_then(crate::types::EpicsValue::to_f64)
    {
        Some(val) => {
            let cell = |name: &str| {
                record
                    .get_field(name)
                    .as_ref()
                    .and_then(crate::types::EpicsValue::to_f64)
                    .unwrap_or(0.0)
            };
            let (mdel, adel) = (cell("MDEL"), cell("ADEL"));
            let common = m.common_mut();
            crate::server::recgbl::check_deadband(
                &mut common.mlst,
                val,
                mdel,
                &mut mask,
                EventMask::VALUE,
            );
            crate::server::recgbl::check_deadband(
                &mut common.alst,
                val,
                adel,
                &mut mask,
                EventMask::LOG,
            );
        }
        None => mask |= EventMask::VALUE | EventMask::LOG,
    }
    m.post_val(mask);
    loop {
        m.post_marks(record.take_cycle_posted_fields(), mask);
        if !record.cycle_posts_remain() {
            break;
        }
    }
}

/// Every post `record.monitor()` makes after a `recGblResetAlarms` that
/// returned `alarm_mask`, by field name, subscribed or not.
#[cfg(test)]
pub(crate) fn monitor_posts<R: super::Record + ?Sized>(
    record: &mut R,
    alarm_mask: EventMask,
) -> Vec<(String, EventMask)> {
    let mut common = CommonFields::default();
    let mut snapshot = ProcessSnapshot::new();
    let fields = super::FieldDeclaration::field_list(record);
    let mut m = Monitor {
        alarm_mask,
        common: &mut common,
        fields,
        val: field_desc_in(fields, "VAL").filter(|desc| desc.name == "VAL"),
        subs: &[],
        snapshot: &mut snapshot,
        watch_all: true,
    };
    record.monitor(&mut m);
    snapshot
        .iter()
        .map(|(name, _, mask)| (name.to_string(), *mask))
        .collect()
}
