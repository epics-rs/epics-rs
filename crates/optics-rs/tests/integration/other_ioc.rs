//! Another IOC beside the one under test: its records, its CA server and
//! their locks.

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use std::collections::HashMap;
use std::sync::{Arc, mpsc};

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

/// The CA server of `db`, on either backend.
pub async fn rsrv(port: u16, db: &Arc<PvDatabase>) -> RsrvServing {
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.unwrap();
    RsrvServing::start(db.clone(), sockets, None, None)
        .await
        .unwrap()
}

#[cfg(tokio_backend)]
pub type Serving = tokio::runtime::Runtime;

/// The CA server of `db`: dropped, its runtime closes its circuits.
#[cfg(tokio_backend)]
pub async fn serve(port: u16, db: &Arc<PvDatabase>) -> Serving {
    // RTEMS-EXEC-MODEL-ALLOW(1): not built on the exec backend, by its cfg.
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

#[cfg(exec_backend)]
pub struct Serving(epics_ca_rs::server::blocking_serving::BlockingCaServing);

#[cfg(exec_backend)]
impl Serving {
    pub fn shutdown_background(self) {
        self.0.shutdown();
    }
}

/// The CA server of `db`.
#[cfg(exec_backend)]
pub async fn serve(port: u16, db: &Arc<PvDatabase>) -> Serving {
    use epics_ca_rs::server::blocking_serving::BlockingCaServing;
    Serving(BlockingCaServing::start(port, 0, db.clone(), Default::default()).unwrap())
}

/// Runs `body` where a record that is held blocks only the thread that waits
/// for it.
pub fn on_threads(body: impl Future<Output = ()>) {
    #[cfg(tokio_backend)]
    {
        let runtime = task::ioc_runtime_builder()
            .worker_threads(8)
            .build()
            .unwrap();
        // The worker that waits for a held record may be the one that ran the
        // timers. A spawn from outside wakes another, which runs them on.
        let handle = runtime.handle().clone();
        let (ended, has_ended) = mpsc::channel::<()>();
        std::thread::spawn(move || {
            let tick = std::time::Duration::from_millis(50);
            while has_ended.recv_timeout(tick) == Err(mpsc::RecvTimeoutError::Timeout) {
                handle.spawn(async {});
            }
        });
        let _ended = ended;
        runtime.block_on(body);
    }
    #[cfg(not(tokio_backend))]
    task::test_block_on(body);
}

/// The lock of `record`, held until it is dropped.
pub struct Hold(mpsc::Sender<()>, std::thread::JoinHandle<()>);

impl Hold {
    pub fn of(db: &Arc<PvDatabase>, record: &'static str) -> Hold {
        let db = db.clone();
        let (held, is_held) = mpsc::channel();
        let (release, released) = mpsc::channel();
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
