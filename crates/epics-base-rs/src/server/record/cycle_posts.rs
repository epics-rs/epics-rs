//! A record alone in a database, processed through
//! `PvDatabase::process_record`, with a subscriber taking every event class on
//! each watched field: a cycle's posts are the events those subscribers
//! receive. The unit-test twin of `tests/integration/engine_cycle_posts.rs`.

use std::sync::Arc;

use crate::server::database::PvDatabase;
use crate::server::event_queue::EventReader;
use crate::server::recgbl::EventMask;
use crate::server::record::{Record, RecordCell, RecordMut};
use crate::types::{DbFieldType, EpicsValue};

pub(crate) struct Engine {
    pub(crate) db: Arc<PvDatabase>,
    name: String,
    cell: Arc<RecordCell>,
    readers: Vec<(String, EventReader)>,
}

/// One cycle's events: field, mask and the value delivered.
#[derive(Debug, Default)]
pub(crate) struct Posts(pub(crate) Vec<(String, EventMask, EpicsValue)>);

impl Posts {
    /// The mask of `field`'s first post.
    pub(crate) fn mask(&self, field: &str) -> Option<EventMask> {
        self.0.iter().find(|(f, ..)| f == field).map(|(_, m, _)| *m)
    }

    pub(crate) fn posted(&self, field: &str) -> bool {
        self.mask(field).is_some()
    }

    /// Every mask `field` posted with, in order.
    pub(crate) fn masks(&self, field: &str) -> Vec<EventMask> {
        self.0
            .iter()
            .filter(|(f, ..)| f == field)
            .map(|(_, m, _)| *m)
            .collect()
    }

    pub(crate) fn fields(&self) -> Vec<&str> {
        self.0.iter().map(|(f, ..)| f.as_str()).collect()
    }
}

impl Engine {
    pub(crate) async fn new(name: &str, record: impl Record, watch: &[&str]) -> Self {
        let db = Arc::new(PvDatabase::new());
        db.add_record(name, Box::new(record)).await.unwrap();
        let cell = db.get_record(name).unwrap();
        let mut engine = Self {
            db,
            name: name.to_string(),
            cell,
            readers: Vec::new(),
        };
        for field in watch {
            engine.watch(field);
        }
        engine
    }

    pub(crate) fn watch(&mut self, field: &str) {
        let every = EventMask::VALUE | EventMask::LOG | EventMask::ALARM | EventMask::PROPERTY;
        let mut inst = self.cell.write();
        let ty = inst
            .snapshot_for_field(field)
            .map_or(DbFieldType::Double, |s| s.value.db_field_type());
        let sid = self.readers.len() as u32 + 1;
        let reader = inst
            .add_subscriber(field, sid, ty, every.bits())
            .unwrap_or_else(|e| panic!("{field}: {e:?}"));
        self.readers.push((field.to_string(), reader));
    }

    pub(crate) fn inst(&self) -> RecordMut<'_> {
        self.cell.write()
    }

    /// One `process_record`, and what it posted to the watched fields.
    pub(crate) async fn process(&mut self) -> Posts {
        for (_, reader) in &mut self.readers {
            while reader.try_recv().is_ok() {}
        }
        self.db.process_record(&self.name).await.unwrap();
        let inst = self.cell.read();
        let mut posts = Vec::new();
        for (field, reader) in &mut self.readers {
            while let Ok(event) = reader.try_recv() {
                // A reference log reads the live field at delivery.
                let value = match event.value().as_value() {
                    Some(v) => v.clone(),
                    None => inst.snapshot_for_field(field).unwrap().value,
                };
                posts.push((field.clone(), event.mask(), value));
            }
        }
        Posts(posts)
    }
}
