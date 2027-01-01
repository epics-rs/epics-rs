//! A thread that holds a record may wait for a port: asynRecord asks the
//! driver for `drvUserCreate` in `special` (asynRecord.c:1249), and a
//! subroutine asks a device by asynOctetSyncIO. So the port's thread, on its
//! way through a stream record's protocol, waits for no record.

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::{InterfaceMask, InterfaceType};
use asyn_rs::interpose::{EomReason, OctetReadResult};
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::param::ParamType;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::sync_io::SyncIOHandle;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use epics_base_rs::server::database::{PvDatabase, sync_driver_wait};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

use super::a_driver_callback_waits_for_no_record::wait_until;

const PROTOCOL: &str = "Terminator = LF; LockTimeout = 100000; WriteTimeout = 100000;
    ReplyTimeout = 100000; ReadTimeout = 100000; ask { out 'Q1'; in '%d'; out 'OK?'; in 'OK'; }
    tell { out 'Q1'; in '%d'; out 'R%(\\$1.REASON)d'; }";
/// `REC` asks the device by `Q1` and `OK?`, and `N` counts its cycles.
const RECORDS: &str = r#"
record(ai, "REC") { field(DTYP, "stream") field(INP, "@p.proto ask DEV") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

/// Where the port's thread is while another takes the record.
#[derive(Clone, Copy, PartialEq)]
enum At {
    /// In a request made before the record's, which waits for the port.
    AnotherRequest,
    /// In the write of the record's `out`.
    Write,
    /// In the read of the record's `in`.
    Read,
}

/// Which of the two waits for the other first.
#[derive(Clone, Copy)]
enum First {
    /// The port's thread is at the record's run when the put asks the port.
    ThePort,
    /// The put has asked the port when its thread comes to the record's run.
    ThePut,
}

/// A device that answers `Q1` by 41, 42, …, `OK?` by `OK` and `Q2` by 72. At
/// `stops` it says so and goes on when it is told to, once.
struct Dev {
    base: PortDriverBase,
    stops: Option<At>,
    stopped: Sender<()>,
    go: Mutex<Receiver<()>>,
    asked: Arc<Mutex<Vec<String>>>,
    answer: Vec<u8>,
}

impl Dev {
    fn may_stop(&mut self, at: At) {
        if self.stops.take_if(|stops| *stops == at).is_some() {
            self.stopped.send(()).unwrap();
            let _ = self.go.lock().unwrap().recv();
        }
    }
}

impl PortDriver for Dev {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, _: &mut AsynUser, _: i32) -> AsynResult<()> {
        self.may_stop(At::AnotherRequest);
        Ok(())
    }
    fn write_octet(&mut self, _: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        let mut asked = self.asked.lock().unwrap();
        asked.push(String::from_utf8_lossy(data).trim_end().to_owned());
        self.answer = match &**asked.last().unwrap() {
            "Q1" => {
                let n = asked.iter().filter(|asked| *asked == "Q1").count();
                format!("{}\n", 40 + n).into_bytes()
            }
            "OK?" => b"OK\n".to_vec(),
            "Q2" => b"72\n".to_vec(),
            _ => Vec::new(),
        };
        drop(asked);
        self.may_stop(At::Write);
        Ok(data.len())
    }
    fn read_octet(&mut self, _: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        if self.answer.is_empty() {
            return OctetReadResult::failed(AsynError::Status {
                status: AsynStatus::Timeout,
                message: "no input".into(),
            });
        }
        self.may_stop(At::Read);
        let rest = self.answer.split_off(buf.len().min(self.answer.len()));
        buf[..self.answer.len()].copy_from_slice(&self.answer);
        let read = std::mem::replace(&mut self.answer, rest).len();
        let eom = match self.answer.is_empty() {
            true => EomReason::END,
            false => EomReason::CNT,
        };
        OctetReadResult::ok(read, eom)
    }
}

struct Ioc {
    db: Arc<PvDatabase>,
    port: PortHandle,
    stopped: Receiver<()>,
    go: Sender<()>,
    asked: Arc<Mutex<Vec<String>>>,
    /// What the subroutine `asks` got, and when it begins.
    answers: Receiver<Result<String, String>>,
    asks: Receiver<()>,
    _protocols: tempfile::TempDir,
}

/// [`RECORDS`] and `more` on the port `DEV`.
async fn ioc(stops: At, more: &str) -> Ioc {
    let protocols = tempfile::tempdir().unwrap();
    std::fs::write(protocols.path().join("p.proto"), PROTOCOL).unwrap();
    // SAFETY: this process runs this test alone, no other thread of it yet.
    unsafe { own_process::set_in_own_process("STREAM_PROTOCOL_PATH", protocols.path()) };
    stream_rs::asyn::register();

    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let interfaces =
        InterfaceMask::OCTET_TRANSPORT | InterfaceMask::DRV_USER | InterfaceMask::INT32;
    let mut base = PortDriverBase::new("DEV", 1, flags, interfaces, InterfaceMask::OCTET);
    base.create_param("FIRST", ParamType::Octet).unwrap();
    base.create_param("SECOND", ParamType::Octet).unwrap();
    let (stop, stopped) = channel();
    let (go, goes) = channel();
    let asked = Arc::new(Mutex::new(Vec::new()));
    let dev = Dev {
        base,
        stops: Some(stops),
        stopped: stop,
        go: Mutex::new(goes),
        asked: asked.clone(),
        answer: Vec::new(),
    };
    let db = Arc::new(PvDatabase::new());
    let manager = PortManager::new();
    let gate = db.scan_control().interrupt_gate();
    manager
        .register_port(claim_port_driver("DEV").unwrap(), dev, gate)
        .unwrap();
    let port = manager.find_port_handle("DEV").unwrap();

    let user = SyncIOHandle::from_handle(port.clone(), 0, FACT_BUDGET / 2, InterfaceType::Octet);
    let user = user.unwrap();
    let (begins, asks) = channel();
    let (got, answers) = channel();
    let builder = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .register_subroutine("asks", move |_| {
            begins.send(()).unwrap();
            let read = sync_driver_wait(|| user.write_read(0, b"Q2\n", 39));
            let (data, status) = read.into_parts();
            let text = String::from_utf8_lossy(&data).trim_end().to_owned();
            let _ = got.send(status.map(|_| text).map_err(|e| e.to_string()));
            Ok(0)
        });
    let (name, factory) = asyn_rs::asyn_record::asyn_record_factory();
    let ioc = stream_rs::dev::register(builder.register_record_type(name, factory))
        .with_database(db.clone())
        .db_string(&format!("{RECORDS}{more}"), &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    Ioc {
        db,
        port,
        stopped,
        go,
        asked,
        answers,
        asks,
        _protocols: protocols,
    }
}

impl Ioc {
    /// A client's put on a thread of its own, which holds the record until it
    /// is told to go on ([`Put::goes_on`]).
    fn put(&self, record: &'static str, field: &'static str, value: &str) -> Put {
        let value = EpicsValue::String(value.into());
        let db = self.db.clone();
        let (holds, held) = channel();
        let (go, goes) = channel::<()>();
        let (done, ended) = channel();
        std::thread::spawn(move || {
            let hold = db.lock_for_put(record, field, &value);
            let _ = holds.send(());
            let _ = goes.recv();
            let put = db.put_record_field_from_ca_no_notify_already_locked(hold, value);
            let _ = done.send(put.map(drop).map_err(|e| e.to_string()));
        });
        Put { held, go, ended }
    }

    /// `REC` is processed and its run is `at` where the device stops.
    fn stops(&self, at: At) {
        if at == At::AnotherRequest {
            let port = self.port.clone();
            let write = RequestOp::Int32Write { value: 1 };
            std::thread::spawn(move || port.submit_blocking(write, AsynUser::new(0)));
            self.stopped.recv_timeout(FACT_BUDGET).unwrap();
        }
        self.put("REC", "PROC", "1").goes_on().ends("REC's PROC");
        if at != At::AnotherRequest {
            self.stopped.recv_timeout(FACT_BUDGET).unwrap();
        }
    }

    fn get(&self, pv: &str) -> String {
        self.db.get_pv(pv).unwrap().text_g().to_string()
    }

    /// `REC` has had its `cycle`th value, once and without an alarm.
    fn has_read(&self, cycle: u32) {
        wait_until("the record's cycle", || self.get("N") == cycle.to_string());
        assert_eq!(self.get("REC"), (40 + cycle).to_string());
        assert_eq!(self.get("REC.SEVR"), "0");
    }

    /// The record had its value from the run and has the next one from
    /// another, each asked for once and whole, `others` between them.
    fn goes_on(&self, others: &[&str]) {
        self.has_read(1);
        self.put("REC", "PROC", "1").goes_on().ends("the next PROC");
        self.has_read(2);
        let asked = self.asked.lock().unwrap();
        let run: &[&str] = &["Q1", "OK?"];
        assert_eq!(*asked, [run, others, run].concat());
    }
}

struct Put {
    held: Receiver<()>,
    go: Sender<()>,
    ended: Receiver<Result<(), String>>,
}

impl Put {
    fn holds(&self) {
        self.held.recv_timeout(FACT_BUDGET).unwrap();
    }
    fn goes_on(self) -> Self {
        self.go.send(()).unwrap();
        self
    }
    fn ends(self, what: &str) {
        let ended = self.ended.recv_timeout(FACT_BUDGET);
        assert_eq!(ended, Ok(Ok(())), "{what}");
    }
}

/// The put of `value` to `field` of the asynRecord `AR` among `records`, made
/// while the device is `at` its stop.
async fn puts(at: At, first: First, records: &str, field: &'static str, value: &str) -> Ioc {
    let ioc = ioc(at, records).await;
    ioc.stops(at);
    let mut put = ioc.put("AR", field, value);
    put.holds();
    if let First::ThePut = first {
        put = put.goes_on();
        // not-a-wait: pacing, so the put is at the port's queue.
        std::thread::sleep(Duration::from_millis(20));
    }
    ioc.go.send(()).unwrap();
    if let First::ThePort = first {
        // not-a-wait: pacing, so the port's thread is at the record's run.
        std::thread::sleep(Duration::from_millis(20));
        put = put.goes_on();
    }
    put.ends(&format!("the put to {field}"));
    ioc
}

/// The put attaches `AR` to the port's parameter SECOND.
async fn attaches(at: At, first: First, records: &str, field: &'static str, value: &str) -> Ioc {
    let ioc = puts(at, first, records, field, value).await;
    assert_eq!(ioc.get("AR.REASON"), "1");
    assert_eq!(ioc.get("AR.PCNCT"), "1");
    assert_eq!(ioc.get("AR.ERRS"), "");
    ioc
}

macro_rules! attaches {
    ($($name:ident: $at:ident, $ar:expr, $field:literal = $value:literal;)*) => {$(
        mod $name {
            use super::super::*;

            fn attaches(first: First) {
                let ar = format!("record(asyn, \"AR\") {{ {} }}", $ar);
                test_block_on(async {
                    let ioc = super::super::attaches(At::$at, first, &ar, $field, $value).await;
                    ioc.goes_on(&[]);
                });
            }

            #[test]
            fn the_port_waits_first() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                attaches(First::ThePort);
            }

            #[test]
            fn the_put_waits_first() {
                if crate::common::ran_in_own_process() {
                    return;
                }
                attaches(First::ThePut);
            }
        }
    )*};
}

/// The asynRecord is in the lock set of `REC`.
mod in_one_lock_set {
    attaches! {
        drvinfo: Read,
            r#"field(FLNK, "REC") field(PORT, "DEV") field(DRVINFO, "FIRST")"#, "DRVINFO" = "SECOND";
        port: Read,
            r#"field(FLNK, "REC") field(DRVINFO, "SECOND")"#, "PORT" = "DEV";
        addr: Read,
            r#"field(FLNK, "REC") field(PORT, "DEV") field(DRVINFO, "SECOND")"#, "ADDR" = "1";
        pcnct: Read,
            r#"field(FLNK, "REC") field(PORT, "DEV") field(DRVINFO, "SECOND")"#, "PCNCT" = "1";
        drvinfo_in_the_write: Write,
            r#"field(FLNK, "REC") field(PORT, "DEV")"#, "DRVINFO" = "SECOND";
        drvinfo_ahead_of_the_run: AnotherRequest,
            r#"field(FLNK, "REC") field(PORT, "DEV")"#, "DRVINFO" = "SECOND";
    }
}

mod in_two_lock_sets {
    attaches! {
        drvinfo: Read, r#"field(PORT, "DEV") field(DRVINFO, "FIRST")"#, "DRVINFO" = "SECOND";
        port: Read, r#"field(DRVINFO, "SECOND")"#, "PORT" = "DEV";
        addr: Read, r#"field(PORT, "DEV") field(DRVINFO, "SECOND")"#, "ADDR" = "1";
        pcnct: Read, r#"field(PORT, "DEV") field(DRVINFO, "SECOND")"#, "PCNCT" = "1";
        drvinfo_in_the_write: Write, r#"field(PORT, "DEV")"#, "DRVINFO" = "SECOND";
        drvinfo_ahead_of_the_run: AnotherRequest, r#"field(PORT, "DEV")"#, "DRVINFO" = "SECOND";
    }
}

/// `REC`'s run goes on from its read to an `out` of the REASON of `told`, an
/// asynRecord the format puts in the record's lock set.
fn tells(first: First, told: &str) {
    let records = format!(
        r#"
record(asyn, "AR") {{ field(PORT, "DEV") field(DRVINFO, "FIRST") }}
record(asyn, "OTHER") {{ field(PORT, "DEV") field(DRVINFO, "FIRST") }}
record(ai, "REC") {{ field(INP, "@p.proto tell({told}) DEV") }}"#
    );
    test_block_on(async {
        let ioc = attaches(At::Read, first, &records, "DRVINFO", "SECOND").await;
        ioc.has_read(1);
        // The put and the run are not ordered: the REASON before it or after.
        let one = ioc.asked.lock().unwrap().last().unwrap().clone();
        assert!(["R0", "R1"].contains(&&*one), "{one}");
        let next = format!("R{}", ioc.get(&format!("{told}.REASON")));
        ioc.put("REC", "PROC", "1").goes_on().ends("the next PROC");
        ioc.has_read(2);
        assert_eq!(*ioc.asked.lock().unwrap(), ["Q1", &one, "Q1", &next]);
    });
}

macro_rules! tells {
    ($($name:ident: $first:ident, $told:literal;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            tells(First::$first, $told);
        }
    )*};
}

tells! {
    an_out_of_the_put_s_record_the_port_waits_first: ThePort, "AR";
    an_out_of_the_put_s_record_the_put_waits_first: ThePut, "AR";
    an_out_of_another_record_the_port_waits_first: ThePort, "OTHER";
    an_out_of_another_record_the_put_waits_first: ThePut, "OTHER";
}

/// `A` asks the device by a blocking request while `REC` waits for its answer,
/// and has its own after the record's run.
#[test]
fn a_subroutine_in_another_lock_set_is_answered() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(At::Read, r#"record(aSub, "A") { field(SNAM, "asks") }"#).await;
        ioc.stops(At::Read);
        let put = ioc.put("A", "PROC", "1").goes_on();
        ioc.asks.recv_timeout(FACT_BUDGET).unwrap();
        ioc.go.send(()).unwrap();
        let answer = ioc.answers.recv_timeout(FACT_BUDGET);
        assert_eq!(answer, Ok(Ok("72".into())), "the subroutine's answer");
        put.ends("A's PROC");
        ioc.goes_on(&["Q2"]);
    });
}

/// The driver knows no such name: the put says so at once, and the record
/// keeps the parameter it has.
fn refused(ar: &str) {
    let ar =
        format!(r#"record(asyn, "AR") {{ {ar} field(PORT, "DEV") field(DRVINFO, "SECOND") }}"#);
    test_block_on(async {
        let ioc = puts(At::Read, First::ThePort, &ar, "DRVINFO", "NONE").await;
        assert_eq!(ioc.get("AR.REASON"), "1");
        assert_eq!(ioc.get("AR.ERRS"), "Error in asynDrvUser->create()");
        ioc.goes_on(&[]);
    });
}

#[test]
fn a_name_is_refused_in_one_lock_set() {
    if crate::common::ran_in_own_process() {
        return;
    }
    refused(r#"field(FLNK, "REC")"#);
}

#[test]
fn a_name_is_refused_in_two_lock_sets() {
    if crate::common::ran_in_own_process() {
        return;
    }
    refused("");
}
