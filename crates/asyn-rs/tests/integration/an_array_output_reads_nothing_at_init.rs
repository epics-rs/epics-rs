//! An asyn array output reads nothing from the driver at init: C
//! devAsynXXXArray.cpp:97-200 queues no ASYN_INIT read, so an aao keeps NORD 0
//! and stays undefined until it is put or processed.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

struct Device {
    base: PortDriverBase,
    reads: Arc<AtomicUsize>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn read_int32_array(&mut self, _: &AsynUser, buf: &mut [i32]) -> AsynResult<usize> {
        self.reads.fetch_add(1, Ordering::SeqCst);
        let data = [1, 2, 3];
        let n = data.len().min(buf.len());
        buf[..n].copy_from_slice(&data[..n]);
        Ok(n)
    }
}

#[epics_base_rs::epics_test]
async fn an_array_output_reads_nothing_at_init() {
    let reads = Arc::new(AtomicUsize::new(0));
    let db = Arc::new(PvDatabase::new());
    let mut base = PortDriverBase::new(
        "ARRINIT",
        1,
        PortFlags::default(),
        InterfaceMask::DRV_USER.or(InterfaceMask::INT32_ARRAY),
        InterfaceMask::INT32_ARRAY,
    );
    base.create_param("ARR", ParamType::Int32Array).unwrap();
    let (runtime, _actor) = create_port_runtime_unclaimed(
        Device {
            base,
            reads: reads.clone(),
        },
        RuntimeConfig::default(),
    )
    .unwrap();
    asyn_rs::registry::register_port(
        "ARRINIT",
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(
            r#"record(aao, "ARRINIT:AAO") { field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(ARRINIT,0,1)ARR") field(FTVL, "LONG") field(NELM, "4") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;

    let rec = db.get_record("ARRINIT:AAO").unwrap();
    let inst = rec.read();
    assert_eq!(
        (
            reads.load(Ordering::SeqCst),
            inst.record.get_field("NORD"),
            inst.common.udf,
        ),
        (0, Some(EpicsValue::ULong(0)), 1),
    );
}
