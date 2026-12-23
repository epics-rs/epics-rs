//! A plain PV that is reopened as another type or removed, and a record that
//! is deleted, take the channels opened on them along, on every server
//! driver: a client whose name came back is on the new one, and one whose
//! name did not is told so.
#![cfg(feature = "client")]

use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Arc;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server::PvDatabaseSource;
#[cfg(tokio_backend)]
use epics_pva_rs::server_native::PvaServer;
use epics_pva_rs::server_native::blocking::BlockingPvaServer;
use epics_pva_rs::server_native::config::PvaServerConfig;
#[cfg(unix)]
use epics_pva_rs::server_native::reactor::ReactorPvaServer;
use fact_budget::FACT_BUDGET;
use futures_util::future::join_all;

/// The plain PV or record that ends.
pub(crate) const PV: &str = "ENDS";
/// Another name of the record.
const ALIAS: &str = "ENDS:ALIAS";
/// What the name holds after the end, a string where it was a number.
pub(crate) const NEW: &str = "second";

#[derive(Clone, Copy, Debug)]
pub(crate) enum Driver {
    #[cfg(tokio_backend)]
    Tokio,
    Blocking,
    #[cfg(unix)]
    Reactor,
}

impl Driver {
    pub(crate) const ALL: &[Self] = &[
        #[cfg(tokio_backend)]
        Self::Tokio,
        Self::Blocking,
        #[cfg(unix)]
        Self::Reactor,
    ];

    pub(crate) fn serve(self, db: &Arc<PvDatabase>) -> Serving {
        let source = Arc::new(PvDatabaseSource::new(db.clone()));
        let bind = (Ipv4Addr::LOCALHOST, 0);
        let config = PvaServerConfig::isolated();
        let reactor = Reactor::current().expect("inside the test runtime");
        match self {
            #[cfg(tokio_backend)]
            Self::Tokio => {
                let server = PvaServer::isolated(source).expect("server");
                Serving {
                    addr: server.tcp_addr(),
                    stop: Some(Box::new(move || drop(server))),
                }
            }
            Self::Blocking => {
                let server = BlockingPvaServer::bind(bind, source, config).expect("server");
                let server = Arc::new(server);
                let serving = server.clone();
                let thread = std::thread::spawn(move || serving.serve(&reactor, || true));
                Serving {
                    addr: server.local_addr().expect("addr"),
                    stop: Some(Box::new(move || {
                        server.shutdown();
                        let _ = thread.join();
                    })),
                }
            }
            #[cfg(unix)]
            Self::Reactor => {
                let server = ReactorPvaServer::bind(bind, source, config).expect("server");
                let server = Arc::new(server);
                let serving = server.clone();
                let thread = std::thread::spawn(move || serving.serve(&reactor, || true));
                Serving {
                    addr: server.local_addr().expect("addr"),
                    stop: Some(Box::new(move || {
                        server.shutdown();
                        let _ = thread.join();
                    })),
                }
            }
        }
    }
}

pub(crate) struct Serving {
    pub(crate) addr: SocketAddr,
    stop: Option<Box<dyn FnOnce() + Send>>,
}

impl Drop for Serving {
    fn drop(&mut self) {
        self.stop.take().expect("dropped once")();
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum End {
    /// A plain PV takes another type.
    Reopened,
    /// A plain PV is removed.
    Removed,
    /// A record is deleted.
    Deleted,
}

impl End {
    pub(crate) async fn first(self, db: &PvDatabase) {
        if self == Self::Deleted {
            db.add_record(PV, Box::new(AiRecord::new(1.0)))
                .await
                .expect("record");
            db.add_alias(ALIAS, PV).await.expect("alias");
        } else {
            db.add_pv(PV, EpicsValue::Double(1.0)).await.expect("PV");
        }
    }

    pub(crate) async fn end(self, db: &PvDatabase) {
        match self {
            Self::Reopened => {
                db.reopen_simple_pv(ProcessVariable::new(PV, EpicsValue::String(NEW.into())))
                    .expect("the PV is there");
            }
            Self::Removed => assert!(db.remove_simple_pv(PV).await.is_some()),
            Self::Deleted => assert!(db.remove_record(PV).await),
        }
    }

    pub(crate) async fn second(self, db: &PvDatabase) {
        match self {
            Self::Reopened => {}
            Self::Removed => db
                .add_pv(PV, EpicsValue::String(NEW.into()))
                .await
                .expect("PV"),
            Self::Deleted => {
                db.add_record(PV, Box::new(StringinRecord::new(NEW)))
                    .await
                    .expect("record");
                db.add_alias(ALIAS, PV).await.expect("alias");
            }
        }
    }
}

fn value_of(nt: &PvField) -> ScalarValue {
    match nt {
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(v)) => v.clone(),
            other => panic!("no scalar value: {other:?}"),
        },
        other => panic!("not a structure: {other:?}"),
    }
}

/// What a monitor and a GET of `channel` see of `end`. The name comes back
/// once the monitor is told that it went when `gap` is set, else at once.
async fn ends(driver: Driver, end: End, channel: &str, gap: bool) {
    let what = format!("{driver:?} {end:?} {channel} gap={gap}");
    let db = Arc::new(PvDatabase::new());
    end.first(&db).await;
    let server = driver.serve(&db);
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    let first = ScalarValue::Double(1.0);
    let second = ScalarValue::String(NEW.into());

    let (tx, mut seen) = tokio::sync::mpsc::unbounded_channel();
    let monitor = client.pvmonitor_events(
        channel,
        None,
        MonitorEventMask {
            mask_connected: true,
            mask_disconnected: false,
        },
        move |event| {
            let _ = tx.send(match event {
                MonitorEvent::Data { value, .. } => Ok(value_of(&value)),
                other => Err(format!("{other:?}")),
            });
        },
    );
    let ops = async {
        assert_eq!(seen.recv().await, Some(Ok(first.clone())), "{what}");
        let got = client.pvget(channel).await.expect("GET before");
        assert_eq!(value_of(&got), first, "{what}");

        end.end(&db).await;
        if !gap {
            end.second(&db).await;
        }
        assert_eq!(
            seen.recv().await,
            Some(Err("Disconnected".into())),
            "{what}"
        );
        if gap {
            end.second(&db).await;
        }

        assert_eq!(seen.recv().await, Some(Ok(second.clone())), "{what}");
        let got = client.pvget(channel).await;
        let got = got.unwrap_or_else(|e| panic!("{what}: GET after: {e}"));
        assert_eq!(value_of(&got), second, "{what}");
        let put = client.pvput(channel, "third").await;
        put.unwrap_or_else(|e| panic!("{what}: PUT after: {e}"));
        let third = ScalarValue::String("third".into());
        assert_eq!(seen.recv().await, Some(Ok(third)), "{what}");
    };
    epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("{what}: the monitor ended: {end:?}"),
            () = ops => {}
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{what}: not told of the end"));
}

async fn on_every_driver(end: End, channel: &str, gap: bool) {
    let cases = Driver::ALL.iter().map(|&d| ends(d, end, channel, gap));
    join_all(cases).await;
}

#[epics_macros_rs::epics_test]
async fn a_pv_reopened_as_another_type_ends_its_channels() {
    on_every_driver(End::Reopened, PV, false).await;
}

#[epics_macros_rs::epics_test]
async fn a_pv_removed_and_added_again_ends_its_channels() {
    on_every_driver(End::Removed, PV, false).await;
}

#[epics_macros_rs::epics_test]
async fn a_removed_pv_ends_its_channels() {
    on_every_driver(End::Removed, PV, true).await;
}

#[epics_macros_rs::epics_test]
async fn a_deleted_record_ends_its_channels() {
    on_every_driver(End::Deleted, PV, true).await;
}

#[epics_macros_rs::epics_test]
async fn a_record_deleted_and_loaded_again_ends_its_channels_by_every_name() {
    for channel in ["ENDS.VAL", ALIAS] {
        on_every_driver(End::Deleted, channel, false).await;
    }
}
