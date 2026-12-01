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

/// One test's port, and what its driver saw.
struct Case {
    port: &'static str,
    /// The port's actor.
    threads: [Name; 1],
    /// Every read times out after its bytes, as on a partial line.
    fail: bool,
    reads: AtomicUsize,
    /// Reads handed a buffer other than `MAX_STRING_SIZE` zeros.
    dirty: AtomicUsize,
}

impl Case {
    const fn new(port: &'static str, fail: bool) -> Self {
        Self {
            port,
            threads: [Name::Exact(port)],
            fail,
            reads: AtomicUsize::new(0),
            dirty: AtomicUsize::new(0),
        }
    }
}

static READ: Case = Case::new("OCTREAD", false);
static FAILED_READ: Case = Case::new("OCTREADFAIL", true);

struct Device {
    base: PortDriverBase,
    case: &'static Case,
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
            self.case.dirty.fetch_add(1, Ordering::SeqCst);
        }
        buf[..2].copy_from_slice(b"ok");
        self.case.reads.fetch_add(1, Ordering::SeqCst);
        let read = OctetReadResult::ok(2, EomReason::empty());
        if !self.case.fail {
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
async fn cycle(db: &PvDatabase, case: &Case, n: usize) {
    db.put_record_field_from_ca_no_notify("SI", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
    while case.reads.load(Ordering::SeqCst) < n
        || db.get_record("SI").unwrap().read().is_processing()
    {
        assert!(Instant::now() < deadline, "cycle {n} never completed");
        std::thread::yield_now();
    }
}

/// The port actor's allocations over 20 reads of a stringin, after the
/// first sized its buffer.
async fn port_allocs(case: &'static Case) -> u64 {
    let mut base = PortDriverBase::new(
        case.port,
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
        create_port_runtime_unclaimed(Device { base, case }, RuntimeConfig::default()).unwrap();
    let db = Arc::new(PvDatabase::new());
    asyn_rs::registry::register_port(
        case.port,
        rt.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(
            &format!(
                "record(stringin, \"SI\") {{ field(DTYP, \"asynOctetRead\") \
                 field(INP, \"@asyn({},0,1)MSG\") }}\n",
                case.port
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();

    for n in 1..=3 {
        cycle(&db, case, n).await;
    }
    let window = named::open(&case.threads);
    for n in 4..24 {
        cycle(&db, case, n).await;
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
        (port_allocs(&READ).await, READ.dirty.load(Ordering::SeqCst)),
        (0, 0),
        "20 stringin reads allocated on the port's actor; reads lent a dirty buffer"
    );
}

/// The failed read's bytes go to the record, and its buffer comes back
/// for the next read.
#[epics_base_rs::epics_test]
async fn a_failed_stringin_read_allocates_nothing_on_the_port() {
    assert_eq!(
        (
            port_allocs(&FAILED_READ).await,
            FAILED_READ.dirty.load(Ordering::SeqCst)
        ),
        (0, 0),
        "20 failed stringin reads allocated on the port's actor; reads lent a dirty buffer"
    );
}
