//! A waveform whose DTYP writes (`asynOctetWrite`, `asynOctetWriteBinary`)
//! with `asyn:READBACK`: the pass its driver callback asks for takes the
//! callback's value and writes nothing, every other pass writes
//! (devAsynOctet.c:744-767).
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::error::AsynResult;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::ParamSetValue;
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::types::EpicsValue;

type Writes = Arc<Mutex<Vec<(usize, String)>>>;

/// Calls every write back, as a driver with a setpoint parameter does.
struct Echo {
    base: PortDriverBase,
    writes: Writes,
}

impl PortDriver for Echo {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        let text = String::from_utf8_lossy(data).into_owned();
        self.writes.lock().unwrap().push((user.reason, text));
        self.base.set_string_param(user.reason, user.addr, data)?;
        self.base.call_param_callbacks(user.addr)?;
        Ok(data.len())
    }
}

/// Each output binding, with C's ring of one and with `asyn:FIFO` 0.
const RECORDS: [(&str, &str, &str); 4] = [
    ("TEXT", "asynOctetWrite", ""),
    ("TEXT0", "asynOctetWrite", r#"info(asyn:FIFO, "0")"#),
    ("BIN", "asynOctetWriteBinary", ""),
    ("BIN0", "asynOctetWriteBinary", r#"info(asyn:FIFO, "0")"#),
];

fn port(name: &str, can_block: bool, db: &PvDatabase, writes: Writes) -> PortRuntimeHandle {
    let mut base = PortDriverBase::new(
        name,
        1,
        PortFlags {
            can_block,
            ..PortFlags::default()
        },
        InterfaceMask::DRV_USER.or(InterfaceMask::OCTET),
        InterfaceMask::OCTET,
    );
    for (param, ..) in RECORDS {
        base.create_param(param, ParamType::Octet).unwrap();
    }
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Echo { base, writes }, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        name,
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    runtime
}

fn text(db: &PvDatabase, name: &str) -> String {
    let rec = db.get_record(name).unwrap();
    let rec = rec.read();
    match rec.record.get_field("VAL") {
        // asynPortDriver counts the string's NUL (asynPortDriver.cpp:818).
        Some(EpicsValue::CharArray(bytes)) => {
            let text = bytes.split(|&b| b == 0).next().unwrap_or_default();
            String::from_utf8_lossy(text).into_owned()
        }
        other => panic!("{name}.VAL is {other:?}"),
    }
}

/// The record is idle and shows `want`.
async fn shows(db: &PvDatabase, name: &str, want: &str) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let idle = !db.get_record(name).unwrap().read().is_processing();
        if idle && text(db, name) == want {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "{name} idle={idle} shows {:?}, not {want:?}",
            text(db, name)
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

async fn reads_back(port_name: &str, can_block: bool) {
    let writes = Writes::default();
    let db = Arc::new(PvDatabase::new());
    let runtime = port(port_name, can_block, &db, writes.clone());
    let records: String = RECORDS
        .iter()
        .map(|(name, dtyp, info)| {
            format!(
                "record(waveform, \"{name}\") {{ field(DTYP, \"{dtyp}\") \
                 field(INP, \"@asyn({port_name},0,1){name}\") field(FTVL, \"CHAR\") \
                 field(NELM, \"16\") info(asyn:READBACK, \"1\") {info} }}\n"
            )
        })
        .collect();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();

    let update = async |reason: usize, value: &str| {
        let set = ParamSetValue::Value {
            reason,
            addr: 0,
            value: ParamValue::Octet(value.as_bytes().into()),
        };
        let port = runtime.port_handle();
        port.set_params_and_notify(0, vec![set]).await.unwrap();
    };
    for (reason, (name, ..)) in RECORDS.into_iter().enumerate() {
        // The first value it ever has is the driver's.
        update(reason, "one").await;
        shows(&db, name, "one").await;
        for (put, next) in [("putA", "two"), ("putB", "three")] {
            let value = EpicsValue::CharArray(put.as_bytes().to_vec().into());
            let done = db
                .put_record_field_notify(name, "VAL", value)
                .await
                .unwrap();
            if let Some(done) = done.into_handle() {
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, done)
                    .await
                    .expect("a put with completion ends")
                    .unwrap();
            }
            shows(&db, name, put).await;
            // Behind the write's own callback, which has been taken once
            // this one shows.
            update(reason, next).await;
            shows(&db, name, next).await;
        }
        let sevr = db.get_record(name).unwrap().read().common.sevr;
        assert_eq!(sevr, AlarmSeverity::NoAlarm, "{name}");
    }
    let puts = |reason| [(reason, "putA".to_string()), (reason, "putB".to_string())];
    let want: Vec<_> = (0..RECORDS.len()).flat_map(puts).collect();
    assert_eq!(*writes.lock().unwrap(), want, "each put writes once");
}

#[epics_base_rs::epics_test]
async fn on_a_port_that_cannot_block() {
    reads_back("OWRB", false).await;
}

#[epics_base_rs::epics_test]
async fn on_a_blocking_port() {
    reads_back("OWRBCB", true).await;
}
