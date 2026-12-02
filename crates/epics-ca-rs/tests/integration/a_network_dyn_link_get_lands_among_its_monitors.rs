//! A recDynLink get on a network channel lands its read among the link's
//! monitors in the order its circuit carried them: a get asked while an
//! older update is still on its way keeps its read, so a change the server
//! made since without a post (one inside the deadband) is not lost.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::{AsyncDbHandle, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::rec_dyn_link::{
    CaType, Deliver, Io, LinkEvent, LinkHost, LinkSpec, RecDynLink,
};
use epics_base_rs::server::record::{FieldDesc, Record};
use epics_base_rs::types::{DbFieldType, EpicsValue, RecordName};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::CaServerBuilder;

const SRC: &str = "NET:DYN";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Cb {
    Search,
    Monitor,
    Get,
}

static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

#[derive(Default)]
struct Linked {
    link: RecDynLink<Cb>,
    log: Vec<Cb>,
    handle: Option<AsyncDbHandle>,
}

impl Record for Linked {
    fn record_type(&self) -> &'static str {
        "linked"
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(0.0))
    }
    fn put_field(&mut self, name: &str, _value: EpicsValue) -> CaResult<()> {
        Err(CaError::FieldNotFound(name.into()))
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
    fn set_async_context(&mut self, _name: RecordName, db: AsyncDbHandle) {
        self.handle = Some(db);
    }
    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }
}

fn with_t<R>(db: &PvDatabase, f: impl FnOnce(&mut Linked) -> R) -> R {
    let rec = db.get_record("T").unwrap();
    let mut inst = rec.write();
    f(inst
        .record
        .as_any_mut()
        .unwrap()
        .downcast_mut::<Linked>()
        .unwrap())
}

async fn wait_until(what: &str, done: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}

fn logged(db: &PvDatabase, cb: Cb) -> usize {
    with_t(db, |t| t.log.iter().filter(|&&c| c == cb).count())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_asked_while_an_older_update_is_delivered_keeps_its_read() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (served, _) = IocBuilder::new()
        .db_string(&format!(r#"record(ao, "{SRC}") {{}}"#), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    served.ioc_init().await;
    let server = CaServerBuilder::serving(served.clone(), None, None)
        .port(0)
        .build()
        .await
        .expect("CA server");
    let port = server.udp_port();
    tokio::spawn(async move { server.run().await });
    // SAFETY: the process reads its environment only through `std::env`.
    unsafe {
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"));
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
        own_process::set_in_own_process("EPICS_CA_SERVER_PORT", port.to_string());
    }

    let (db, _) = IocBuilder::new()
        .register_record_type("linked", || Box::new(Linked::default()))
        .db_string(r#"record(linked, "T") {}"#, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    install_calink_resolver(
        &db,
        epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
    )
    .await;

    let held = Arc::new(AtomicBool::new(false));
    let asked = Arc::new(AtomicBool::new(false));
    with_t(&db, |t| {
        let handle = t.handle.clone().unwrap();
        let (is_held, was_asked, to) = (held.clone(), asked.clone(), handle.clone());
        let deliver: Deliver = Arc::new(move |generation, event| {
            if matches!(&event, LinkEvent::Monitor(v) if v.values.first() == Some(&1.0)) {
                is_held.store(true, Ordering::SeqCst);
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while !was_asked.load(Ordering::SeqCst) && Instant::now() < deadline {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            to.with_record("T", |r| {
                let t = r.as_any_mut().unwrap().downcast_mut::<Linked>().unwrap();
                if let Some(cb) = t.link.apply(generation, event) {
                    t.log.push(cb);
                }
            })
        });
        let spec = LinkSpec {
            io: Io::Input,
            ca_type: CaType::Double,
            scalar: true,
            search_callback: Some(Cb::Search),
            monitor_callback: Some(Cb::Monitor),
        };
        let host = LinkHost {
            handle: &handle,
            record: b"T",
        };
        assert_eq!(t.link.add(host, SRC, spec, deliver), 0);
    });
    wait_until("the first update never came", || {
        logged(&db, Cb::Monitor) > 0
    })
    .await;

    served
        .put_pv_and_post(SRC, EpicsValue::Double(1.0))
        .await
        .unwrap();
    wait_until("the update of 1 never came", || held.load(Ordering::SeqCst)).await;
    served.put_pv(SRC, EpicsValue::Double(2.0)).await.unwrap();
    assert_eq!(with_t(&db, |t| t.link.get_callback(&mut 1, Cb::Get)), 0);
    asked.store(true, Ordering::SeqCst);
    wait_until("the get never completed", || logged(&db, Cb::Get) > 0).await;
    with_t(&db, |t| {
        assert_eq!(t.link.get(1), Some(&[2.0][..]), "{:?}", t.log);
        assert_eq!(t.link.status, 0, "{:?}", t.log);
    });
}
