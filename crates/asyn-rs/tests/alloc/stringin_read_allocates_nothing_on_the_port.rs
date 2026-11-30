//! C devAsynOctet's `readIt` passes the record's own value buffer to
//! `pasynOctet->read` (devAsynOctet.c:693-717), so the port thread reads a
//! stringin without allocating, whether the read succeeds or fails after its
//! bytes. Counted on the port's actor over a blocking port's read cycles;
//! the buffer each read lends still reaches the driver zeroed to the
//! record's size.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use alloc_count::named::{self, Name};
use asyn_rs::error::{AsynError, AsynStatus};
use asyn_rs::interpose::{EomReason, OctetReadResult};
use asyn_rs::param::ParamType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const PORT: &str = "OCTREAD";

static THREADS: [Name; 1] = [Name::Exact(PORT)];

static READS: AtomicUsize = AtomicUsize::new(0);
/// Reads handed a buffer other than `MAX_STRING_SIZE` zeros.
static DIRTY: AtomicUsize = AtomicUsize::new(0);

struct Device {
    base: PortDriverBase,
    /// Every read times out after its bytes, as on a partial line.
    fail: bool,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        if buf.len() != 40 || buf.iter().any(|&b| b != 0) {
            DIRTY.fetch_add(1, Ordering::SeqCst);
        }
        buf[..2].copy_from_slice(b"ok");
        READS.fetch_add(1, Ordering::SeqCst);
        let read = OctetReadResult::ok(2, EomReason::empty());
        if !self.fail {
            return read;
        }
        OctetReadResult {
            status: Err(AsynError::Status {
                status: AsynStatus::Timeout,
                message: String::new(),
            }),
            ..read
        }
    }
}

/// One put to PROC, waited out: the read ran and the re-entry left.
async fn cycle(db: &PvDatabase, n: usize) {
    db.put_record_field_from_ca_no_notify("SI", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
    while READS.load(Ordering::SeqCst) < n || db.get_record("SI").unwrap().read().is_processing() {
        assert!(Instant::now() < deadline, "cycle {n} never completed");
        std::thread::yield_now();
    }
}

/// The port actor's allocations over 20 reads of a stringin, after the
/// first sized its buffer.
async fn port_allocs(fail: bool) -> u64 {
    let mut base = PortDriverBase::new(
        PORT,
        1,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
        InterfaceMask::OCTET | InterfaceMask::DRV_USER,
        InterfaceMask::NONE,
    );
    base.create_param("MSG", ParamType::Octet).unwrap();
    let (rt, _jh) =
        create_port_runtime_unclaimed(Device { base, fail }, RuntimeConfig::default()).unwrap();
    let db = Arc::new(PvDatabase::new());
    asyn_rs::registry::register_port(
        PORT,
        rt.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(
            "record(stringin, \"SI\") { field(DTYP, \"asynOctetRead\") \
             field(INP, \"@asyn(OCTREAD,0,1)MSG\") }\n",
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();

    for n in 1..=3 {
        cycle(&db, n).await;
    }
    let window = named::open(&THREADS);
    for n in 4..24 {
        cycle(&db, n).await;
    }
    let [actor] = window.close().map(|c| c.allocs);
    assert_eq!(
        db.get_pv("SI").unwrap(),
        EpicsValue::String("ok".into()),
        "the reads reached VAL"
    );
    actor
}

#[epics_base_rs::epics_test]
async fn a_stringin_read_allocates_nothing_on_the_port() {
    assert_eq!(
        (port_allocs(false).await, DIRTY.load(Ordering::SeqCst)),
        (0, 0),
        "20 stringin reads allocated on the port's actor; reads lent a dirty buffer"
    );
}

/// The failed read's bytes go to the record, and its buffer comes back
/// for the next read.
#[epics_base_rs::epics_test]
async fn a_failed_stringin_read_allocates_nothing_on_the_port() {
    assert_eq!(
        (port_allocs(true).await, DIRTY.load(Ordering::SeqCst)),
        (0, 0),
        "20 failed stringin reads allocated on the port's actor; reads lent a dirty buffer"
    );
}
