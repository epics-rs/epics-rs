//! AOUT, AINP, IEOS and OEOS are `char[40]` in C: what a client puts goes to
//! the device byte for byte, and what the device sends reaches the client so,
//! up to the NUL that ends a string (asynRecord.c:1488-1625, :1954-2024).
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::error::AsynResult;
use asyn_rs::interpose::{EomReason, OctetReadResult};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

struct Device {
    base: PortDriverBase,
    written: Arc<Mutex<Vec<Vec<u8>>>>,
    reply: Arc<Mutex<Vec<u8>>>,
    eos: Arc<Mutex<[Vec<u8>; 2]>>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        self.written.lock().unwrap().push(data.to_vec());
        Ok(data.len())
    }
    fn io_read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        let reply = self.reply.lock().unwrap();
        buf[..reply.len()].copy_from_slice(&reply);
        OctetReadResult::ok(reply.len(), EomReason::END)
    }
    fn set_input_eos(&mut self, _user: &AsynUser, eos: &[u8]) -> AsynResult<()> {
        self.eos.lock().unwrap()[0] = eos.to_vec();
        Ok(())
    }
    fn get_input_eos(&self, _user: &AsynUser) -> AsynResult<Vec<u8>> {
        Ok(self.eos.lock().unwrap()[0].clone())
    }
    fn set_output_eos(&mut self, _user: &AsynUser, eos: &[u8]) -> AsynResult<()> {
        self.eos.lock().unwrap()[1] = eos.to_vec();
        Ok(())
    }
    fn get_output_eos(&self, _user: &AsynUser) -> AsynResult<Vec<u8>> {
        Ok(self.eos.lock().unwrap()[1].clone())
    }
}

async fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_byte_that_is_not_utf8_passes_the_record_unchanged() {
    let db = Arc::new(PvDatabase::new());
    let written = Arc::new(Mutex::new(Vec::new()));
    let reply = Arc::new(Mutex::new(Vec::new()));
    let eos = Arc::new(Mutex::new([Vec::new(), Vec::new()]));
    let (runtime, _actor) = create_port_runtime_unclaimed(
        Device {
            base: PortDriverBase::new(
                "ARBYTES",
                1,
                PortFlags::default(),
                InterfaceMask::OCTET,
                InterfaceMask::NONE,
            ),
            written: written.clone(),
            reply: reply.clone(),
            eos: eos.clone(),
        },
        RuntimeConfig::default(),
    )
    .unwrap();
    asyn_rs::registry::register_port(
        "ARBYTES",
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(
        IocBuilder::new().register_record_type("asyn", || Box::new(AsynRecord::default())),
    )
    .with_database(db)
    .db_string(
        r#"record(asyn, "R") { field(DTYP, "asynRecordDevice") field(PORT, "ARBYTES")
           field(TMOD, "Write/Read") }"#,
        &HashMap::new(),
    )
    .unwrap()
    .build()
    .await
    .unwrap();
    db.ioc_init().await;

    let bytes = |field: &str| match db.get_pv(format!("R.{field}")).unwrap() {
        EpicsValue::String(s) => s.as_bytes().to_vec(),
        other => panic!("{field}: {other:?}"),
    };
    let string = |b: &[u8]| EpicsValue::String(b.to_vec().into());

    for (put, sent, answer, shown) in [
        // Latin-1: a micro and a degree sign.
        (
            &b"SET \xb5"[..],
            &b"SET \xb5"[..],
            &b"25.3\xb0C"[..],
            &b"25.3\xb0C"[..],
        ),
        // The longest value the field holds is as long on the wire.
        (&[0xb5; 39], &[0xb5; 39], &[0xb0; 39], &[0xb0; 39]),
        // UTF-8 stays UTF-8.
        (
            "µ\\r".as_bytes(),
            "µ\r".as_bytes(),
            "°".as_bytes(),
            "°".as_bytes(),
        ),
        // A NUL ends the text.
        (b"q", b"q", b"AB\0CD", b"AB"),
    ] {
        *reply.lock().unwrap() = answer.to_vec();
        written.lock().unwrap().clear();
        db.put_record_field_from_ca("R", "AOUT", string(put))
            .await
            .unwrap();
        wait_for("the device was not written", || {
            !written.lock().unwrap().is_empty()
        })
        .await;
        assert_eq!(written.lock().unwrap()[0], sent);
        assert_eq!(bytes("AOUT"), put);
        wait_for(&format!("AINP is {:02x?}", bytes("AINP")), || {
            bytes("AINP") == shown
        })
        .await;
        assert_eq!(
            db.get_pv("R.NORD").unwrap(),
            EpicsValue::Long(answer.len() as i32)
        );
    }

    for (at, field) in ["IEOS", "OEOS"].into_iter().enumerate() {
        db.put_record_field_from_ca("R", field, string(b"\xb5"))
            .await
            .unwrap();
        wait_for(&format!("{field}: {:02x?}", eos.lock().unwrap()), || {
            eos.lock().unwrap()[at] == b"\xb5"
        })
        .await;
        wait_for("the field shows the driver's EOS", || {
            bytes(field) == br"\xb5"
        })
        .await;
    }
}
