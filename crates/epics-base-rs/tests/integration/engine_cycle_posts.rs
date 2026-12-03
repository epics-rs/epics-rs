//! A record alone in a database, processed through
//! `PvDatabase::process_record` as a scan or a FLNK processes it, with a
//! subscriber taking every event class on each watched field: a cycle's
//! posts are the events those subscribers receive.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::{Record, RecordCell, RecordMut};
use epics_base_rs::types::{DbFieldType, EpicsValue};

pub struct Engine {
    pub db: Arc<PvDatabase>,
    name: String,
    cell: Arc<RecordCell>,
    readers: Vec<(String, EventReader)>,
}

/// One cycle's events: field, mask and the value delivered.
#[derive(Debug, Default)]
pub struct Posts(pub Vec<(String, EventMask, EpicsValue)>);

impl Posts {
    /// The mask of `field`'s first post.
    pub fn mask(&self, field: &str) -> Option<EventMask> {
        self.0.iter().find(|(f, ..)| f == field).map(|(_, m, _)| *m)
    }

    pub fn posted(&self, field: &str) -> bool {
        self.mask(field).is_some()
    }

    /// The value of `field`'s first post.
    pub fn value(&self, field: &str) -> Option<&EpicsValue> {
        self.0.iter().find(|(f, ..)| f == field).map(|(_, _, v)| v)
    }

    pub fn fields(&self) -> Vec<&str> {
        self.0.iter().map(|(f, ..)| f.as_str()).collect()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

impl Engine {
    pub async fn new(name: &str, record: impl Record, watch: &[&str]) -> Self {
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

    pub fn watch(&mut self, field: &str) {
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

    pub fn inst(&self) -> RecordMut<'_> {
        self.cell.write()
    }

    /// One `process_record`, and what it posted to the watched fields.
    pub async fn process(&mut self) -> Posts {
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
