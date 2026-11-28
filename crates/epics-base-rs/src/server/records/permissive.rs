use crate::error::{CaError, CaResult};
use crate::server::record::{CycleCell, CycleRead, CycleValue};
use crate::server::record::{ProcessOutcome, Record};
use crate::types::{EpicsValue, PvString};

/// `LABL` is a `size(20)` `char[20]` in C (`permissiveRecord.dbd.pod`):
/// the button label holds 19 payload bytes + an implicit NUL.
const LABL_SIZE: usize = 20;

fn truncate_bytes(s: PvString, max: usize) -> PvString {
    if s.len() <= max {
        return s;
    }
    PvString::from_bytes(s.as_bytes()[..max].to_vec())
}

/// `permissive` record — operator-permission gate between a server and a
/// client (C `permissiveRecord.c`).
///
/// Two `DBF_USHORT` flags carry the protocol: `VAL` ("Status") and `WFLG`
/// ("Wait Flag"). `process()` posts `VAL` when it differs from `OVAL` and
/// `WFLG` when it differs from `OFLG`, both with `DBE_VALUE | DBE_LOG`, then
/// copies the new values into the `SPC_NOMOD` old-value trackers and scans
/// the forward link (`permissiveRecord.c:81-117`).
///
/// Monitor wiring: `VAL` posts from [`Record::monitor`] on C's pure
/// `oval != val` test — the record has no MDEL/ADEL deadband. `WFLG` posts on C's own
/// `oflg != wflg`, not on a compare against what a client was last sent: a
/// `dbpf WFLG 1` is posted by `dbPut` and again by the `monitor()` it
/// processes. `OVAL`/`OFLG` mirror C's post-`monitor()` tracker state.
///
/// **Deprecated** in upstream EPICS, but still part of the base record set.
pub struct PermissiveRecord {
    /// `VAL` — "Status" (`DBF_USHORT`, `pp(TRUE)`).
    pub val: u16,
    /// `OVAL` — "Old Status" (`DBF_USHORT`, `SPC_NOMOD`). Tracks the
    /// previously posted `VAL`.
    pub oval: u16,
    /// `WFLG` — "Wait Flag" (`DBF_USHORT`, `pp(TRUE)`).
    pub wflg: u16,
    /// `OFLG` — "Old Flag" (`DBF_USHORT`, `SPC_NOMOD`). Tracks the
    /// previously posted `WFLG`.
    pub oflg: u16,
    /// `LABL` — "Button Label" (`DBF_STRING`, `size(20)`, `pp(TRUE)`).
    pub labl: PvString,
}

impl Default for PermissiveRecord {
    fn default() -> Self {
        Self {
            val: 0,
            oval: 0,
            wflg: 0,
            oflg: 0,
            labl: PvString::new(),
        }
    }
}

impl Record for PermissiveRecord {
    crate::slot_map!(crate::server::record::dbd_generated::slots::permissive;
        fields:
        VAL => val,
        WFLG => wflg,
        OVAL => oval,
        OFLG => oflg;
        custom: LABL;
        spill:);

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::NONE
    }

    /// C `permissiveRecord.c:93-116`: OVAL and OFLG are copied every cycle.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::EventMask;
        use crate::server::record::dbd_generated::slots::permissive;
        let mask = m.alarm_mask() | EventMask::VALUE | EventMask::LOG;
        let (oval, oflg) = (self.oval, self.oflg);
        self.oval = self.val;
        self.oflg = self.wflg;
        if oval != self.val {
            m.post(permissive::VAL, mask);
        }
        if oflg != self.wflg {
            m.post(permissive::WFLG, mask);
        }
    }

    fn record_type(&self) -> &'static str {
        "permissive"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete())
    }

    fn cycle_cell(&self, cell: CycleCell) -> CycleRead {
        match cell {
            CycleCell::Val => CycleRead::Value(CycleValue::UShort(self.val)),
            CycleCell::Oval => CycleRead::Value(CycleValue::UShort(self.oval)),
            _ => CycleRead::Absent,
        }
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::UShort(self.val)),
            "OVAL" => Some(EpicsValue::UShort(self.oval)),
            "WFLG" => Some(EpicsValue::UShort(self.wflg)),
            "OFLG" => Some(EpicsValue::UShort(self.oflg)),
            "LABL" => Some(EpicsValue::String(self.labl.clone())),
            _ => None,
        }
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = ushort_of(name, value)?,
            "OVAL" => self.oval = ushort_of(name, value)?,
            "WFLG" => self.wflg = ushort_of(name, value)?,
            "OFLG" => self.oflg = ushort_of(name, value)?,
            "LABL" => match value {
                EpicsValue::String(s) => self.labl = truncate_bytes(s, LABL_SIZE - 1),
                _ => return Err(CaError::TypeMismatch("LABL".into())),
            },
            _ => return Err(CaError::FieldNotFound(name.to_string())),
        }
        Ok(())
    }
}

/// Coerce a put value to `u16`, accepting the `DBF_USHORT` wire type plus
/// the `Short`/`Long` an internal/db-load put may carry.
fn ushort_of(field: &str, value: EpicsValue) -> CaResult<u16> {
    match value {
        EpicsValue::UShort(v) => Ok(v),
        EpicsValue::Short(v) => Ok(v as u16),
        EpicsValue::Long(v) => Ok(v as u16),
        EpicsValue::Enum(v) => Ok(v),
        _ => Err(CaError::TypeMismatch(field.into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::recgbl::EventMask;
    use crate::server::record::RecordInstance;
    use crate::server::record::monitor::monitor_posts;

    /// A cycle copies VAL into OVAL and WFLG into OFLG
    /// (`permissiveRecord.c:105-106`), posting each that moved.
    #[test]
    fn process_copies_trackers() {
        let mut rec = PermissiveRecord::default();
        rec.put_field("VAL", EpicsValue::UShort(1)).unwrap();
        rec.put_field("WFLG", EpicsValue::UShort(1)).unwrap();
        rec.process().unwrap();
        let posted: Vec<String> = monitor_posts(&mut rec, EventMask::NONE)
            .into_iter()
            .map(|(name, _)| name)
            .collect();
        assert_eq!(posted, ["VAL", "WFLG"]);
        assert_eq!(rec.get_field("OVAL"), Some(EpicsValue::UShort(1)));
        assert_eq!(rec.get_field("OFLG"), Some(EpicsValue::UShort(1)));
    }

    /// VAL posts on the C `oval != val` test made before the tracker copy:
    /// on a changed cycle, not on an unchanged one.
    #[test]
    fn value_changed_gate_tracks_oval() {
        let mut rec = PermissiveRecord::default();
        let val_posted = |rec: &mut PermissiveRecord| {
            rec.process().unwrap();
            monitor_posts(rec, EventMask::NONE)
                .iter()
                .any(|(name, _)| name == "VAL")
        };
        rec.put_field("VAL", EpicsValue::UShort(7)).unwrap();
        assert!(val_posted(&mut rec));
        assert!(!val_posted(&mut rec));
    }

    /// LABL is `size(20)` in C: a longer label is truncated to 19 bytes.
    #[test]
    fn labl_truncated_to_field_size() {
        let mut rec = PermissiveRecord::default();
        rec.put_field("LABL", EpicsValue::String("x".repeat(40).into()))
            .unwrap();
        match rec.get_field("LABL") {
            Some(EpicsValue::String(s)) => assert_eq!(s.len(), 19),
            other => panic!("expected String, got {other:?}"),
        }
    }

    /// VAL is `DBF_USHORT`, served as an unsigned scalar.
    #[test]
    fn val_snapshot_is_ushort() {
        let mut rec = PermissiveRecord::default();
        rec.put_field("VAL", EpicsValue::UShort(3)).unwrap();
        let inst = RecordInstance::new("PERM:VAL", rec);
        let snap = inst.snapshot_for_field("VAL").unwrap();
        assert_eq!(snap.value, EpicsValue::UShort(3));
    }
}
