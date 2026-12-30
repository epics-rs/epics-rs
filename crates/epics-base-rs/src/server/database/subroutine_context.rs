//! What a [`Subroutine::Context`](crate::server::record::Subroutine) function
//! reaches besides its record's fields: C's `prec->name`, `prec->dpvt`, and
//! the IOC it takes `dbScanLock` and `scanOnce` against.

use std::any::Any;
use std::sync::{Arc, Weak};

use super::{ChainPuts, ProcStack, ProcessCallback, PvDatabase, PvDatabaseInner};
use crate::server::record::RecordCell;
use crate::types::RecordName;

/// The database a record lives in, held weakly so the record never keeps it
/// alive. Unset (dead) on a record no database owns.
#[derive(Clone, Default)]
pub(crate) struct RecordDb(Weak<PvDatabaseInner>);

impl RecordDb {
    pub(crate) fn of(db: &PvDatabase) -> Self {
        Self(Arc::downgrade(&db.inner))
    }

    /// The database, or `None` once it is gone.
    pub(crate) fn upgrade(&self) -> Option<PvDatabase> {
        self.0.upgrade().map(|inner| PvDatabase { inner })
    }
}

/// Handed to a context subroutine for one call.
pub struct SubroutineContext<'a> {
    pub(crate) name: &'a RecordName,
    pub(crate) db: &'a RecordDb,
    pub(crate) pvt: &'a mut Option<Box<dyn Any + Send + Sync>>,
    /// Set by [`Self::pend`]; `None` where the cycle cannot wait: at INAM's
    /// call, and in the pass that ends it.
    pub(crate) pending: Option<&'a mut bool>,
}

impl SubroutineContext<'_> {
    /// C `prec->name`.
    pub fn name(&self) -> &RecordName {
        self.name
    }

    /// The record's database, or `None` once it is gone.
    pub fn db(&self) -> Option<PvDatabase> {
        self.db.upgrade()
    }

    /// C `scanOnce(precord)` of any record from the routine. Its run stays
    /// behind the CA puts of the chain that called the routine, which
    /// [`PvDatabase::scan_once`] knows of the record itself only.
    pub fn scan_once(&self, name: &[u8]) {
        let Some(db) = self.db() else {
            return;
        };
        let (Some((_, own)), Some((_, cell))) =
            (db.lookup_record(self.name), db.lookup_record(name))
        else {
            return;
        };
        db.scan_once_behind(&cell, own.came_with.puts());
    }

    /// C `prec->dpvt` as the type the INAM routine stored, or `None` when it
    /// holds nothing or something else.
    pub fn dpvt<T: Any + Send + Sync>(&mut self) -> Option<&mut T> {
        self.pvt.as_mut()?.downcast_mut()
    }

    /// C `prec->dpvt = ...`.
    pub fn set_dpvt<T: Any + Send + Sync>(&mut self, value: T) {
        *self.pvt = Some(Box::new(value));
    }

    /// C's asynchronous subroutine, `prec->pact = TRUE; return 0`: the record
    /// stays active, with no stamp, alarm, post, output or forward link,
    /// until the callback handed back runs. That calls the routine again.
    /// `None` where the cycle ends with the call: in that second call (C
    /// finds `prec->pact` set), for an INAM routine, and once the database
    /// is gone.
    pub fn pend(&mut self) -> Option<ProcessCallback> {
        let db = self.db.upgrade()?;
        let pending = self.pending.as_deref_mut()?;
        *pending = true;
        Some(db.async_handle().process_callback(self.name.as_bytes()))
    }
}

impl PvDatabase {
    /// C `scanOnce(prec)`: process `name` once, after the caller lets go of
    /// it. Unlike [`crate::server::record::ProcessAction::ScanOnce`] there is
    /// no Passive gate, because no put of the caller's processes the record.
    ///
    /// Queued on the libcom `scanOnce` queue and processed on its one thread.
    /// The frame runs to its end on that thread, as C's `onceTask` holds
    /// `dbScanLock` through `dbProcess`: the next request cannot start
    /// before it. Only a request made while another IOC of the process is
    /// shutting down may run beside those queued before that shutdown.
    ///
    /// A record already waiting is not queued again. C queues every request
    /// (`dbScan.c:660-694`); here two made before the record runs process it
    /// once, and one record asked for faster than it runs cannot fill the
    /// ring and drop every other record's request. A request made once its
    /// process has started queues another. That bounds these requests by the
    /// record count, so they are queued in order with the ring's but never
    /// refused, where C drops them once `onceQueueSize` are waiting.
    ///
    /// A request once the scan has stopped is never run, as C `scanStop`
    /// ends `onceTask` behind what was queued before it (`dbScan.c:179-181`,
    /// :717).
    ///
    /// The record asks for itself: its PVA puts then stay behind the CA puts
    /// of the chains that have come to it. A routine asks for another record
    /// through [`SubroutineContext::scan_once`], and who asks for no chain,
    /// through [`Self::scan_once_behind_no_chain`].
    pub fn scan_once(&self, name: &[u8]) {
        if let Some((_, cell)) = self.lookup_record(name) {
            self.scan_once_behind(&cell, cell.came_with.puts());
        }
    }

    /// [`Self::scan_once`] for what no processing chain has brought about, as a
    /// monitor's event: no CA put holds up the run's PVA puts.
    pub fn scan_once_behind_no_chain(&self, name: &[u8]) {
        if let Some((_, cell)) = self.lookup_record(name) {
            self.scan_once_behind(&cell, ChainPuts::default());
        }
    }

    /// [`Self::scan_once`] by the chain with `puts` behind it.
    pub(super) fn scan_once_behind(&self, cell: &Arc<RecordCell>, puts: ChainPuts) {
        self.scan_control().admit_once(|| {
            let Some(ticket) = cell.queue_once(puts) else {
                return;
            };
            let (db, record) = (self.clone(), cell.name().clone());
            crate::runtime::task::background_scan_once_record(Box::new(move || {
                let mut visited = ProcStack::behind(ticket.start());
                let _ = db.process_record_with_links_sync(record.as_bytes(), &mut visited);
            }));
        });
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;
    use std::sync::Mutex;
    use std::time::Duration;

    use crate::server::ioc_builder::IocBuilder;

    static RAN_ON: Mutex<Vec<String>> = Mutex::new(Vec::new());

    /// C `onceTask` processes the record on the `scanOnce` thread
    /// (`dbScan.c:715-717`), not on a callback band.
    #[epics_macros_rs::epics_test]
    async fn scan_once_processes_on_the_scan_once_thread() {
        let db = IocBuilder::new()
            .register_context_subroutine(
                "whereAmI",
                Box::new(|_rec, _ctx| {
                    let name = std::thread::current().name().unwrap_or("").to_string();
                    RAN_ON.lock().unwrap().push(name);
                    Ok(0)
                }),
            )
            .db_string(
                r#"record(aSub, "ONCE") { field(SNAM, "whereAmI") }"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.scan_once(b"ONCE");
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while std::time::Instant::now() < deadline {
            if !RAN_ON.lock().unwrap().is_empty() {
                break;
            }
            crate::runtime::task::sleep(Duration::from_millis(10)).await;
        }
        assert_eq!(*RAN_ON.lock().unwrap(), ["scanOnce"]);
    }
}
