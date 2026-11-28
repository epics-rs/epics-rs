use crate::error::{CaError, CaResult};
use crate::server::database::AsyncDbHandle;
use crate::server::record::{CycleCell, CycleRead};
use crate::server::record::{ProcessOutcome, Record};
use crate::types::{EpicsValue, PvString};

/// `VAL`/`OVAL` are `size(20)` `char[20]` buffers in C
/// (`stateRecord.dbd.pod`): 19 payload bytes + an implicit NUL.
const STATE_SIZE: usize = 20;

fn truncate_bytes(s: PvString, max: usize) -> PvString {
    if s.len() <= max {
        return s;
    }
    PvString::from_bytes(s.as_bytes()[..max].to_vec())
}

/// `state` record — a place for a state program to publish an ASCII string
/// for an operator interface (C `stateRecord.c`).
///
/// `process()` posts `VAL` only when it differs from `OVAL`, then copies
/// `VAL` into the `SPC_NOMOD` `OVAL` tracker and scans the forward link
/// (`stateRecord.c:96-129`), in [`Record::monitor`]: the record has no
/// MDEL/ADEL deadband, matching C's pure `strncmp(oval, val)` test.
///
/// **Deprecated** in upstream EPICS (slated for removal in EPICS 7.1; replace
/// with a `stringin`). C `init_record` pass 0 prints a deprecation warning;
/// the port mirrors it in [`Record::init_record`].
pub struct StateRecord {
    /// `VAL` — the published state string (`DBF_STRING`, `size(20)`,
    /// `pp(TRUE)`).
    pub val: PvString,
    /// `OVAL` — previously posted value (`DBF_STRING`, `SPC_NOMOD`),
    /// the change tracker for `VAL` monitors.
    pub oval: PvString,
    /// Record name, delivered by the framework at `add_record`
    /// ([`Record::set_async_context`]); used to name the deprecation
    /// warning exactly as C does.
    name: Option<crate::types::RecordName>,
}

impl Default for StateRecord {
    fn default() -> Self {
        Self {
            val: PvString::new(),
            oval: PvString::new(),
            name: None,
        }
    }
}

impl StateRecord {
    pub fn new(val: &str) -> Self {
        Self {
            val: truncate_bytes(PvString::from(val), STATE_SIZE - 1),
            ..Default::default()
        }
    }
}

impl Record for StateRecord {
    crate::slot_map!(crate::server::record::dbd_generated::slots::state;
        fields:;
        custom: VAL, OVAL;
        spill:);

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::NONE
    }

    /// C `stateRecord.c:109-120`: VAL only on the `strncmp` change.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::EventMask;
        if self.oval != self.val {
            let mask = m.alarm_mask() | EventMask::VALUE | EventMask::LOG;
            m.post(
                crate::server::record::dbd_generated::slots::state::VAL,
                mask,
            );
            self.oval.clone_from(&self.val);
        }
    }

    fn record_type(&self) -> &'static str {
        "state"
    }

    /// C `stateRecord.c::init_record` pass 0 warns through `errlogPrintf`
    /// that the record type is deprecated (`stateRecord.c:84-90`), so `eltc 0`
    /// silences it and a log listener receives it.
    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 0 {
            let name = self
                .name
                .as_ref()
                .map_or("<unknown>".into(), |n| n.to_str_lossy());
            crate::runtime::log::errlog_vprintf(format_args!(
                "WARNING: Using deprecated record type \"state\" for record \"{name}\".\n\
                 This record type will be removed beginning with EPICS 7.1. Please replace it\n\
                 by a stringin record.\n"
            ));
        }
        Ok(())
    }

    fn set_async_context(&mut self, name: crate::types::RecordName, _db: AsyncDbHandle) {
        self.name = Some(name);
    }

    /// C `stateRecord.c::monitor` (lines 120-129): post `VAL` when
    /// `strncmp(oval, val)` differs, then copy `VAL` into `OVAL`. The change
    /// is captured before the copy so the framework's VAL-post gate reads
    /// the C result.
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete())
    }

    fn cycle_cell(&self, cell: CycleCell) -> CycleRead {
        match cell {
            CycleCell::Val | CycleCell::Oval => CycleRead::ByName,
            _ => CycleRead::Absent,
        }
    }

    fn val(&self) -> Option<EpicsValue> {
        Some(EpicsValue::String(self.val.clone()))
    }

    /// C `process` sets `udf = FALSE` unconditionally (`stateRecord.c:99`);
    /// the default would copy VAL through [`Self::val`] to say the same.
    fn value_is_undefined(&self) -> bool {
        false
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::String(self.val.clone())),
            "OVAL" => Some(EpicsValue::String(self.oval.clone())),
            _ => None,
        }
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => match value {
                EpicsValue::String(s) => self.val = truncate_bytes(s, STATE_SIZE - 1),
                _ => return Err(CaError::TypeMismatch("VAL".into())),
            },
            "OVAL" => match value {
                EpicsValue::String(s) => self.oval = truncate_bytes(s, STATE_SIZE - 1),
                _ => return Err(CaError::TypeMismatch("OVAL".into())),
            },
            _ => return Err(CaError::FieldNotFound(name.to_string())),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::recgbl::EventMask;
    use crate::server::record::monitor::monitor_posts;

    /// `monitor()` posts a changed VAL and copies it into OVAL, then posts
    /// nothing on a repeat.
    #[test]
    fn process_posts_on_change_then_quiesces() {
        let mut rec = StateRecord::default();
        rec.put_field("VAL", EpicsValue::String("Idle".into()))
            .unwrap();
        rec.process().unwrap();
        let all = EventMask::VALUE | EventMask::LOG;
        assert_eq!(
            monitor_posts(&mut rec, EventMask::NONE),
            [("VAL".to_string(), all)]
        );
        assert_eq!(
            rec.get_field("OVAL"),
            Some(EpicsValue::String("Idle".into()))
        );
        rec.process().unwrap();
        assert!(monitor_posts(&mut rec, EventMask::NONE).is_empty());
    }

    /// VAL is `size(20)` in C: a longer string is truncated to 19 bytes.
    #[test]
    fn val_truncated_to_field_size() {
        let mut rec = StateRecord::default();
        rec.put_field("VAL", EpicsValue::String("y".repeat(40).into()))
            .unwrap();
        match rec.get_field("VAL") {
            Some(EpicsValue::String(s)) => assert_eq!(s.len(), 19),
            other => panic!("expected String, got {other:?}"),
        }
    }
}
