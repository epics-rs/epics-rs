//! Another IOC beside the one under test: its records, its CA server and
//! their locks.

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use std::collections::HashMap;
use std::sync::Arc;

/// The records of an IOC just started.
pub async fn load(records: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// The CA server of `db`: dropped, its runtime closes its circuits.
pub async fn serve(port: u16, db: &Arc<PvDatabase>) -> tokio::runtime::Runtime {
    // RTEMS-EXEC-MODEL-ALLOW(1): not built on the exec backend, by the cfg of the module.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let db = db.clone();
    let built = rt.spawn(async move {
        epics_ca_rs::server::CaServer::from_parts(db, port, Some(0), None, None)
            .await
            .unwrap()
    });
    let server = built.await.unwrap();
    rt.spawn(async move { server.run().await });
    rt
}

/// The lock of `record`, held until it is dropped.
pub struct Hold(std::sync::mpsc::Sender<()>, std::thread::JoinHandle<()>);

impl Hold {
    pub fn of(db: &Arc<PvDatabase>, record: &'static str) -> Hold {
        let db = db.clone();
        let (held, is_held) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel();
        let holder = std::thread::spawn(move || {
            let _held = db.lock_record(record);
            held.send(()).unwrap();
            released.recv().unwrap();
        });
        is_held.recv().unwrap();
        Hold(release, holder)
    }

    pub fn release(self) {
        self.0.send(()).unwrap();
        self.1.join().unwrap();
    }
}
