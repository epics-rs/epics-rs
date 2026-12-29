//! A plain PV that is reopened as another type or removed, and a record that
//! is deleted, take the channels opened on them along, on every server
//! driver: a client whose name came back is on the new one, and one whose
//! name did not is told so. So does a name that is taken from its record.
#![cfg(feature = "client")]

use std::collections::HashMap;
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::ChannelSource;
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
/// The record's channel of a field.
const PV_VAL: &str = "ENDS.VAL";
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
        self.serve_source(Arc::new(PvDatabaseSource::new(db.clone())))
    }

    pub(crate) fn serve_source(self, source: Arc<impl ChannelSource + 'static>) -> Serving {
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
    /// An alias alone is deleted, and given to another record.
    Unaliased,
    /// A plain PV is registered as the channel of a record's field.
    Shadowed,
}

impl End {
    pub(crate) async fn first(self, db: &PvDatabase) {
        if matches!(self, Self::Deleted | Self::Unaliased | Self::Shadowed) {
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
            Self::Unaliased => assert!(db.remove_record(ALIAS).await),
            Self::Shadowed => db
                .add_pv(PV_VAL, EpicsValue::String(NEW.into()))
                .await
                .expect("PV"),
        }
    }

    pub(crate) async fn second(self, db: &PvDatabase) {
        match self {
            Self::Reopened | Self::Shadowed => {}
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
            Self::Unaliased => {
                db.add_record("OTHER", Box::new(StringinRecord::new(NEW)))
                    .await
                    .expect("record");
                db.add_alias(ALIAS, "OTHER").await.expect("alias");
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

    let (tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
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
    for channel in [PV_VAL, ALIAS] {
        on_every_driver(End::Deleted, channel, false).await;
    }
}

#[epics_macros_rs::epics_test]
async fn an_alias_given_to_another_record_ends_its_channels() {
    for channel in [ALIAS, "ENDS:ALIAS.VAL"] {
        on_every_driver(End::Unaliased, channel, false).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_deleted_alias_ends_its_channels() {
    on_every_driver(End::Unaliased, ALIAS, true).await;
}

#[epics_macros_rs::epics_test]
async fn a_pv_registered_as_a_field_s_channel_ends_the_record_s() {
    on_every_driver(End::Shadowed, PV_VAL, false).await;
}

/// The record's channels by its own name go on without a gap.
#[epics_macros_rs::epics_test]
async fn an_alias_s_end_leaves_the_channels_by_the_record_s_name() {
    for &driver in Driver::ALL {
        let db = Arc::new(PvDatabase::new());
        End::Unaliased.first(&db).await;
        let server = driver.serve(&db);
        let client = PvaClient::builder()
            .server_addr(server.addr)
            .timeout(FACT_BUDGET)
            .build();
        let (tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let monitor = client.pvmonitor_events(
            PV,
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
            let next = |v| Some(Ok(ScalarValue::Double(v)));
            assert_eq!(seen.recv().await, next(1.0), "{driver:?}");
            End::Unaliased.end(&db).await;
            End::Unaliased.second(&db).await;
            client.pvput(PV, "2").await.expect("PUT");
            assert_eq!(seen.recv().await, next(2.0), "{driver:?}");
        };
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
            tokio::select! {
                end = monitor => panic!("{driver:?}: the monitor ended: {end:?}"),
                () = ops => {}
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{driver:?}: no update"));
    }
}

/// A blocking PUT under way when its name moves on is answered by the record
/// it runs in, and not sent again to the one the name finds next.
#[epics_macros_rs::epics_test]
async fn a_put_under_way_when_its_alias_moves_runs_once() {
    let delayed = r#"field(CALC, "A") field(ODLY, "0.3")"#;
    let records = format!(
        r#"record(calcout, "{PV}") {{ alias("{ALIAS}") {delayed} }}
           record(calcout, "OTHER") {{ {delayed} }}"#
    );
    for &driver in Driver::ALL {
        let (db, _) = IocBuilder::new()
            .db_string(&records, &HashMap::new())
            .expect("records")
            .build()
            .await
            .expect("IOC");
        let server = driver.serve(&db);
        let client = PvaClient::builder()
            .server_addr(server.addr)
            .timeout(FACT_BUDGET)
            .build();
        let block = PvRequestBuilder::new()
            .field("value")
            .record("block", true)
            .build();
        let channel = format!("{ALIAS}.A");
        let put = client.pvput_with_request(&channel, &block, "5");
        let runs = || db.get_record(PV).expect("record").read().is_processing();
        let moved = async {
            while !runs() {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
            assert!(db.remove_record(ALIAS).await);
            db.add_alias(ALIAS, "OTHER").await.expect("alias");
            assert!(runs(), "{driver:?}: the PUT ended first");
        };
        let both = async { tokio::join!(put, moved) };
        let (put, ()) = epics_base_rs::runtime::task::timeout(FACT_BUDGET, both)
            .await
            .unwrap_or_else(|_| panic!("{driver:?}: no answer"));
        put.unwrap_or_else(|e| panic!("{driver:?}: {e}"));
        let holds = |name: &str| db.get_pv(name).expect("field");
        assert_eq!(holds("ENDS.A"), EpicsValue::Double(5.0), "{driver:?}");
        assert_eq!(holds("OTHER.A"), EpicsValue::Double(0.0), "{driver:?}");

        client.pvput(&channel, "6").await.expect("PUT after");
        assert_eq!(holds("ENDS.A"), EpicsValue::Double(5.0), "{driver:?}");
        assert_eq!(holds("OTHER.A"), EpicsValue::Double(6.0), "{driver:?}");
    }
}

/// The record a PUT runs in is deleted after the alias it came by: the PUT
/// ends with its channel, and what the alias finds next is not written.
#[epics_macros_rs::epics_test]
async fn a_put_whose_record_goes_after_its_alias_ends_with_its_channel() {
    let records = format!(
        r#"record(calcout, "{PV}") {{ alias("{ALIAS}") field(CALC, "A") field(ODLY, "3600") }}
           record(calcout, "OTHER") {{ field(CALC, "A") }}"#
    );
    for &driver in Driver::ALL {
        let (db, _) = IocBuilder::new()
            .db_string(&records, &HashMap::new())
            .expect("records")
            .build()
            .await
            .expect("IOC");
        let server = driver.serve(&db);
        let client = PvaClient::builder()
            .server_addr(server.addr)
            .timeout(FACT_BUDGET)
            .build();
        let block = PvRequestBuilder::new()
            .field("value")
            .record("block", true)
            .build();
        let channel = format!("{ALIAS}.A");
        let put = client.pvput_with_request(&channel, &block, "5");
        let gone = async {
            while !db.get_record(PV).expect("record").read().is_processing() {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
            assert!(db.remove_record(ALIAS).await);
            assert!(db.remove_record(PV).await);
            db.add_alias(ALIAS, "OTHER").await.expect("alias");
        };
        let both = async { tokio::join!(put, gone) };
        let (put, ()) = epics_base_rs::runtime::task::timeout(FACT_BUDGET, both)
            .await
            .unwrap_or_else(|_| panic!("{driver:?}: no answer"));
        assert!(
            matches!(put, Err(PvaError::Disconnected)),
            "{driver:?}: {put:?}"
        );
        let held = || db.get_pv("OTHER.A").expect("field");
        assert_eq!(held(), EpicsValue::Double(0.0), "{driver:?}");
        client.pvput(&channel, "6").await.expect("PUT after");
        assert_eq!(held(), EpicsValue::Double(6.0), "{driver:?}");
    }
}
