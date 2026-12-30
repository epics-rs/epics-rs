//! IOC integration — the `asyn-rs` `PortDriver` and the `iocsh` commands.
//!
//! Available only with the `ioc` feature. Port of the `drvModbusAsyn` /
//! `modbusInterpose` IOC-facing surface:
//!
//! - [`ModbusPortDriver`] implements `asyn_rs::port::PortDriver`, wrapping a
//!   [`ModbusEngine`]. Records bind through `drv_user_create`: the `drvInfo`
//!   string selects a data-type parameter (the *reason*) and the asyn `addr`
//!   carries the register offset.
//! - [`SyncIoTransport`] bridges [`ModbusEngine`]'s [`OctetTransport`] onto an
//!   underlying `asyn-rs` octet port via blocking sync I/O.
//! - `modbusInterposeConfig` records a link type for an octet port;
//!   `drvModbusAsynConfigure` creates the driver and its poller.
//!
//! The C `pasynUser->drvUser` per-record `{dataType, len}` struct maps onto two
//! asyn-rs channels: the data type is encoded in the reason, and the optional
//! `=N` string length is returned from `drv_user_create` as the per-record
//! octet cap (`DrvUserInfo::max_octet_len`), which the binding applies to its
//! octet buffer length — the asyn-rs analogue of C `getStringLen` capping the
//! asyn octet `maxLen`; the driver counts a string's terminating zero into it.
//! The `=N` suffix is validated as C does: it is legal only for the eight
//! string types and must be a non-negative integer, so an invalid `drvInfo`
//! fails record init rather than being silently accepted.
//!
//! # Absolute addressing
//!
//! When the port is configured with `modbusStartAddress == -1` the driver is
//! in *absolute* addressing mode. The C `drvModbusAsyn` then disables the
//! read poller and every record issues an individual Modbus request to its
//! own absolute wire address (the asyn `addr`) with a per-record length.
//! [`ModbusPortDriver`] mirrors this: each accessor branches on
//! [`ModbusConfig::absolute_addressing`] and, in absolute mode, calls
//! [`ModbusEngine::read_absolute`] / [`ModbusEngine::write_absolute`] instead
//! of indexing the polled buffer; `poll_cycle` is a no-op and the periodic
//! poller is not spawned.

use std::borrow::Cow;
use std::collections::{BTreeSet, HashMap};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::sync::Notify;

use asyn_rs::error::{AsynError, AsynResult, AsynStatus, OctetStep};
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interpose::{EomReason, OctetReadResult};
use asyn_rs::interrupt::{ClientId, InterruptClient, InterruptFilter, InterruptValue};
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{DrvUser, DrvUserInfo, DrvUserRequest, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::{OctetRead, RequestOp};
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::create_port_runtime;
use asyn_rs::sync_io::SyncIOHandle;
use asyn_rs::trace::TraceMask;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::iocsh::registry::*;
use epics_base_rs::types::c_parse;

use crate::datatype::{self, ModbusDataType};
use crate::driver::{
    IoStatistics, IoTrace, ModbusConfig, ModbusEngine, ModbusFunctionCode, ModbusIoResponse,
    OctetTransport, TransportFailure,
};
use crate::error::{IoStatus, ModbusError, ModbusResult};
use crate::interpose::{
    LinkRead, LinkType, MbapAccumulator, TransactionIdCounter, closed_before_reply,
};

/// `drvInfo` used by records that want the port's *default* data type — the C
/// `MODBUS_DATA_STRING`. Records needing a different type pass the data-type
/// string itself (e.g. `INT32_LE`) as `drvInfo`.
const PARAM_DATA: &str = "MODBUS_DATA";

/// Control/statistics parameter names (the `MODBUS_*_STRING` defines that are
/// registered with `asynPortDriver`, not data-type strings).
const PARAM_READ: &str = "MODBUS_READ";
const PARAM_READ_OK: &str = "READ_OK";
const PARAM_WRITE_OK: &str = "WRITE_OK";
const PARAM_IO_ERRORS: &str = "IO_ERRORS";
const PARAM_LAST_IO_TIME: &str = "LAST_IO_TIME";
const PARAM_MAX_IO_TIME: &str = "MAX_IO_TIME";
const PARAM_POLL_DELAY: &str = "POLL_DELAY";
const PARAM_ENABLE_HISTOGRAM: &str = "ENABLE_HISTOGRAM";
const PARAM_READ_HISTOGRAM: &str = "READ_HISTOGRAM";
const PARAM_HISTOGRAM_BIN_TIME: &str = "HISTOGRAM_BIN_TIME";
const PARAM_HISTOGRAM_TIME_AXIS: &str = "HISTOGRAM_TIME_AXIS";

/// `AsynError` → `ModbusError` bridge — the inverse of [`to_asyn`] and the
/// only place an octet-port failure is narrowed to a Modbus one. The status
/// the port reported decides the variant: a read that timed out has to stay a
/// timeout all the way to the record, because `asyn-rs` turns `Timeout` into
/// TIMEOUT_ALARM (adapter.rs:866) and a plain error into READ_ALARM (:870), so
/// flattening it into a message string told every record the wrong reason.
fn from_asyn(e: AsynError) -> ModbusError {
    let status = match e.status() {
        AsynStatus::Timeout => return ModbusError::Timeout,
        AsynStatus::Overflow => IoStatus::Overflow,
        AsynStatus::Disconnected => IoStatus::Disconnected,
        AsynStatus::Disabled => IoStatus::Disabled,
        _ => IoStatus::Error,
    };
    ModbusError::Io(status, e.to_string())
}

/// The octet port's `errorMessage` a [`ModbusError`] carries.
fn error_message(e: &ModbusError) -> String {
    match e {
        ModbusError::Io(_, message) => message.clone(),
        e => e.to_string(),
    }
}

/// `ModbusError` → `AsynError` bridge.
fn to_asyn(e: ModbusError) -> AsynError {
    let status = match e {
        ModbusError::Timeout => AsynStatus::Timeout,
        ModbusError::Io(IoStatus::Overflow, _) => AsynStatus::Overflow,
        ModbusError::Io(IoStatus::Disconnected, _) => AsynStatus::Disconnected,
        ModbusError::Io(IoStatus::Disabled, _) => AsynStatus::Disabled,
        _ => AsynStatus::Error,
    };
    AsynError::Status {
        status,
        message: e.to_string(),
    }
}

/// Decode a poller register block (from a record's offset to the block end)
/// into an int32 array — the relative-mode decode of `read_int32_array`,
/// one element per `register_count` registers. Mirrors C `readPoller`'s
/// `for (i=0; offset<modbusLength_; i++) readPlcInt32(...)` array fan-out
/// (drvModbusAsyn.cpp:1840-1843). A malformed element decode aborts the poll.
fn decode_block_int32(dt: ModbusDataType, regs: &[u16]) -> AsynResult<Vec<i32>> {
    let rc = dt.register_count().max(1);
    let mut out = Vec::with_capacity(regs.len() / rc);
    let mut n = 0;
    while (n + 1) * rc <= regs.len() {
        out.push(
            datatype::read_int32(dt, &regs[n * rc..])
                .map_err(to_asyn)?
                .0,
        );
        n += 1;
    }
    Ok(out)
}

/// Why a node's decode delivered no reading this cycle.
enum Refusal {
    /// Not the data reason.
    Reason(usize),
    /// Outside the register block.
    Offset { offset: i32, max: usize },
    /// The data type does not fit in the registers left at the offset.
    Fit { offset: i32, error: AsynError },
}

impl Refusal {
    /// The rest of C's `readPoller` trace line.
    fn what(&self) -> String {
        match self {
            Self::Reason(reason) => format!("invalid pasynUser->reason {reason}"),
            Self::Offset { offset, max } => format!("invalid memory request {offset}, max={max}"),
            Self::Fit { offset, error } => {
                format!("offset {offset} data type does not fit: {error}")
            }
        }
    }
}

/// What a node too narrow for its data type is fired with. C fires the
/// over-read with `auxStatus = ioStatus_` (drvModbusAsyn.cpp:1736-1738); after a
/// good poll that read is past `data_`, allocated at `modbusLength_` (:286,
/// :2487), so C's value is undefined and is not copied: rs fires a zero with
/// `asynError` there, and with the failed poll's own status otherwise.
fn fit_failure(
    iface: Option<InterfaceType>,
    io_status: AsynStatus,
) -> Option<(ParamValue, AsynStatus)> {
    let status = match io_status {
        AsynStatus::Success => AsynStatus::Error,
        failed => failed,
    };
    let value = match iface? {
        InterfaceType::Int32 => ParamValue::Int32(0),
        InterfaceType::Int64 => ParamValue::Int64(0),
        InterfaceType::Float64 => ParamValue::Float64(0.0),
        InterfaceType::UInt32Digital => ParamValue::UInt32Digital(0),
        InterfaceType::Octet => ParamValue::Octet(Arc::from([])),
        InterfaceType::Int32Array => ParamValue::Int32Array(Vec::new().into()),
        InterfaceType::Float64Array => ParamValue::Float64Array(Vec::new().into()),
        _ => return None,
    };
    Some((value, status))
}

/// Where C `readPoller` walks an interface's interrupt list in the cycle.
fn poller_list_rank(iface: Option<InterfaceType>) -> usize {
    [
        InterfaceType::UInt32Digital,
        InterfaceType::Int32,
        InterfaceType::Int64,
        InterfaceType::Float64,
        InterfaceType::Int32Array,
        InterfaceType::Float64Array,
        InterfaceType::Octet,
    ]
    .iter()
    .position(|i| Some(*i) == iface)
    .unwrap_or(usize::MAX)
}

/// Float64 twin of [`decode_block_int32`] (C `readPlcFloat` fan-out,
/// drvModbusAsyn.cpp:1875-1878).
fn decode_block_float64(dt: ModbusDataType, regs: &[u16]) -> AsynResult<Vec<f64>> {
    let rc = dt.register_count().max(1);
    let mut out = Vec::with_capacity(regs.len() / rc);
    let mut n = 0;
    while (n + 1) * rc <= regs.len() {
        out.push(
            datatype::read_float(dt, &regs[n * rc..])
                .map_err(to_asyn)?
                .0,
        );
        n += 1;
    }
    Ok(out)
}

/// A C `drvModbusAsyn` accessor (drvModbusAsyn.cpp:508-1592): the name its
/// refusals print under, and the functions its `switch (modbusFunction_)` has
/// an arm for. Every other function is its `default:` refusal.
#[derive(Clone, Copy)]
enum Accessor {
    ReadUInt32Digital,
    WriteUInt32Digital,
    ReadInt32,
    WriteInt32,
    ReadInt64,
    WriteInt64,
    ReadFloat64,
    WriteFloat64,
    ReadFloat64Array,
    WriteFloat64Array,
    ReadInt32Array,
    WriteInt32Array,
    ReadOctet,
    WriteOctet,
}

impl Accessor {
    /// C's `functionName`.
    fn c_name(self) -> &'static str {
        match self {
            Self::ReadUInt32Digital => "readUInt32D",
            Self::WriteUInt32Digital => "writeUInt32D",
            Self::ReadInt32 => "readInt32",
            Self::WriteInt32 => "writeInt32",
            Self::ReadInt64 => "readInt64",
            Self::WriteInt64 => "writeInt64",
            Self::ReadFloat64 => "readFloat64",
            Self::WriteFloat64 => "writeFloat64",
            Self::ReadFloat64Array => "readFloat64Array",
            Self::WriteFloat64Array => "writeFloat64Array",
            Self::ReadInt32Array => "readInt32Array",
            Self::WriteInt32Array => "writeInt32Array",
            Self::ReadOctet => "readOctet",
            Self::WriteOctet => "writeOctet",
        }
    }

    fn serves(self, function: ModbusFunctionCode) -> bool {
        use ModbusFunctionCode as F;
        match self {
            Self::ReadUInt32Digital | Self::ReadInt32 => true,
            Self::ReadInt64 | Self::ReadFloat64 | Self::ReadFloat64Array | Self::ReadInt32Array => {
                function != F::ReportSlaveId
            }
            Self::ReadOctet => matches!(
                function,
                F::ReadHoldingRegisters
                    | F::ReadInputRegisters
                    | F::ReadInputRegistersF23
                    | F::WriteMultipleRegisters
                    | F::WriteMultipleRegistersF23
            ),
            Self::WriteUInt32Digital => matches!(
                function,
                F::WriteSingleCoil | F::WriteSingleRegister | F::WriteMultipleRegisters
            ),
            Self::WriteInt32 | Self::WriteInt64 | Self::WriteFloat64 => matches!(
                function,
                F::WriteSingleCoil
                    | F::WriteSingleRegister
                    | F::WriteMultipleRegisters
                    | F::WriteMultipleRegistersF23
            ),
            Self::WriteFloat64Array | Self::WriteInt32Array => matches!(
                function,
                F::WriteMultipleCoils | F::WriteMultipleRegisters | F::WriteMultipleRegistersF23
            ),
            Self::WriteOctet => matches!(
                function,
                F::WriteMultipleRegisters | F::WriteMultipleRegistersF23
            ),
        }
    }
}

// ---------------------------------------------------------------------------
// Transport bridge
// ---------------------------------------------------------------------------

/// An [`OctetTransport`] backed by an `asyn-rs` octet port through blocking
/// sync I/O. Modbus framing is applied by [`ModbusEngine`] before the bytes
/// reach this layer, so the underlying port is a plain octet port (no asyn
/// interpose required).
pub struct SyncIoTransport {
    handle: SyncIOHandle,
    /// Slept before each frame write, mirroring C's pre-write
    /// `epicsThreadSleep(writeDelay)` (`modbusInterpose.c:246`); zero disables
    /// it. Needed by slow serial PLCs that require an inter-frame gap.
    write_delay: Duration,
    /// Stream reassembly for Modbus/TCP. `None` for the links that deliver one
    /// message per read: UDP datagrams, and the serial links whose framing the
    /// port's EOS or inter-character gap already resolves.
    mbap: Option<MbapAccumulator>,
    /// What failed in the exchange the last `write_read` began.
    failure: Option<TransportFailure>,
    /// When the last read gives up; `None` when it waits forever.
    deadline: Option<Instant>,
}

impl SyncIoTransport {
    /// Wrap a sync-I/O handle to the underlying octet port, with no pre-write
    /// delay (the `modbusInterposeConfig writeDelayMsec` default).
    pub fn new(handle: SyncIOHandle, link: LinkType) -> Self {
        Self::with_write_delay(handle, Duration::ZERO, link)
    }

    /// Wrap a sync-I/O handle with an explicit pre-write delay
    /// (C `modbusInterposeConfig writeDelayMsec`).
    ///
    /// `link` is required rather than defaulted: a Modbus/TCP transport that
    /// does not reassemble is the desynchronising reader this exists to
    /// prevent, so it must not be constructible by omission.
    pub fn with_write_delay(handle: SyncIOHandle, write_delay: Duration, link: LinkType) -> Self {
        Self {
            handle,
            write_delay,
            mbap: matches!(link, LinkType::Tcp).then(MbapAccumulator::new),
            failure: None,
            deadline: None,
        }
    }

    fn start_timeout(&mut self) {
        self.deadline = self.handle.timeout().map(deadline_from_now);
    }

    /// The single reader: every byte this transport takes off the port passes
    /// through here, so a Modbus/TCP link's reassembly cannot be bypassed by
    /// adding a second read path — which is exactly what a `write_read` that
    /// returned the raw chunk did, truncating any reply split across segments.
    ///
    /// `first` is the chunk a combined write-read op already has in hand; the
    /// accumulator asks the port for more only when that chunk is short of a
    /// whole MBAP frame.
    ///
    /// `expected` is the reply's on-wire length as the request implies it, and
    /// it is the count every read here asks for. A capacity must not be used
    /// in its place: with no terminator configured the octet layer returns
    /// early only once the requested count is met, so a read for
    /// `MAX_MODBUS_FRAME_SIZE` waits out the whole timeout on every
    /// well-formed reply and reports it as an I/O error.
    fn frame_from(
        &mut self,
        expected: usize,
        first: Option<LinkRead>,
        rest: Option<Duration>,
    ) -> crate::error::ModbusResult<Vec<u8>> {
        let handle = match rest {
            Some(rest) => &self.handle.with_timeout(rest),
            None => &self.handle,
        };
        let failure = &mut self.failure;
        let mut first = first;
        let mut read_chunk = move |need: usize| match first.take() {
            Some(read) => Ok(read),
            None => rescue(handle.read_octet(0, need), true, failure),
        };
        match self.mbap.as_mut() {
            // Modbus/TCP: one read is a slice of the stream, not a frame.
            Some(acc) => acc.read_frame(expected, read_chunk),
            None => match read_chunk(expected)? {
                LinkRead::Closed(buf) if buf.is_empty() => Err(closed_before_reply()),
                LinkRead::Open(buf) | LinkRead::Closed(buf) => Ok(buf),
            },
        }
    }
}

/// The bytes an octet read delivered, failing or not, or the failure itself
/// when it delivered none; when nothing is rescued, `failure` keeps what C
/// `writeRead` would report beside the status. `wrote` is whether an earlier
/// step already sent the request.
///
/// C `asynOctetSyncIO`'s `writeRead` publishes `*nbytesIn` beside a failing
/// status (asynOctetSyncIO.c:262-269), and `modbusInterpose::readIt` reads them
/// back: a reply shorter than the `replySize` the read asked for leaves the EOS
/// layer waiting out the timeout, so C rescues the transfer for the Modbus
/// exception that case really is (modbusInterpose.c:350-354). Here the framing
/// layer's own completeness test — the end of the MBAP frame, or the RTU CRC —
/// decides, instead of C's hard-coded nine bytes.
fn rescue(
    read: OctetRead,
    wrote: bool,
    failure: &mut Option<TransportFailure>,
) -> crate::error::ModbusResult<LinkRead> {
    let closed = read.eom().contains(EomReason::END);
    let (data, status) = read.into_parts();
    match status {
        Err(e) if data.is_empty() => {
            *failure = Some(TransportFailure {
                wrote: wrote || e.octet_step() == Some(OctetStep::Read),
                nread: 0,
                message: e.message(),
            });
            Err(from_asyn(e))
        }
        _ if closed => Ok(LinkRead::Closed(data)),
        _ => Ok(LinkRead::Open(data)),
    }
}

/// [`from_asyn`], keeping the port's `errorMessage` as the message.
fn octet_failure(e: AsynError) -> ModbusError {
    let message = e.message();
    match from_asyn(e) {
        ModbusError::Io(status, _) => ModbusError::Io(status, message),
        other => other,
    }
}

impl OctetTransport for SyncIoTransport {
    fn write_frame(&mut self, data: &[u8]) -> crate::error::ModbusResult<()> {
        // C sleeps before every write (modbusInterpose.c:246); the modbus
        // driver runs on a blocking sync-I/O thread (the same one that blocks
        // in `write_octet`/`read_octet`), so a blocking sleep here matches
        // `epicsThreadSleep` without stalling the async executor.
        if !self.write_delay.is_zero() {
            std::thread::sleep(self.write_delay);
        }
        self.handle
            .write_octet(0, data)
            .map(|_| ())
            .map_err(from_asyn)
    }

    fn resend_frame(&mut self, data: &[u8]) -> crate::error::ModbusResult<()> {
        // UDP retransmit after a read failure: C resends via the raw octet
        // write (modbusInterpose.c:358), bypassing writeIt's pre-write
        // epicsThreadSleep(writeDelay) (:246). No pacing delay on a retransmit.
        self.handle
            .write_octet(0, data)
            .map(|_| ())
            .map_err(from_asyn)
    }

    fn reset_stream(&mut self) {
        if let Some(acc) = self.mbap.as_mut() {
            acc.reset();
        }
    }

    fn transport_failure(&self) -> Option<TransportFailure> {
        self.failure.clone()
    }

    /// The octet user is connected at address 0, as C's
    /// `pasynOctetSyncIO->connect(octetPortName, 0, ...)`. A query that fails
    /// reads as autoConnect: C ignores both statuses.
    fn manual_connection(&self) -> Option<bool> {
        let port = self.handle.port().ok()?;
        match port.is_auto_connect_blocking(0) {
            Ok(false) => port.is_connected_blocking(0).ok(),
            _ => None,
        }
    }

    fn disconnect_device(&mut self) -> crate::error::ModbusResult<()> {
        self.handle
            .port()
            .and_then(|port| port.disconnect_blocking())
            .map_err(octet_failure)
    }

    fn connect_device(&mut self) -> crate::error::ModbusResult<()> {
        self.handle
            .port()
            .and_then(|port| port.connect_blocking())
            .map_err(octet_failure)
    }

    fn read_frame(
        &mut self,
        expected: usize,
        _timeout: Duration,
    ) -> crate::error::ModbusResult<Vec<u8>> {
        self.start_timeout();
        self.frame_from(expected, None, None)
    }

    fn read_on(&mut self, expected: usize) -> crate::error::ModbusResult<Vec<u8>> {
        let rest = self
            .deadline
            .map(|deadline| deadline.saturating_duration_since(Instant::now()));
        self.frame_from(expected, None, rest)
    }

    fn hold(&mut self) -> crate::error::ModbusResult<Box<dyn std::any::Any>> {
        match self.handle.queue_lock_port() {
            Ok(lock) => Ok(Box::new(lock)),
            Err(e) => {
                self.failure = Some(TransportFailure {
                    wrote: false,
                    nread: 0,
                    message: e.message(),
                });
                Err(from_asyn(e))
            }
        }
    }

    /// C `asynOctetSyncIO.c:231-276` through `SyncIOHandle::write_read`.
    ///
    /// The flush reaches the octet port's own input buffer and nothing above
    /// it, so what it discards is unread bytes on the link — a late reply from
    /// a timed-out exchange still sitting on the socket. Any framing state
    /// held above this layer is out of its reach and must be reset by whoever
    /// owns it; do not read this as a guarantee that the link is resynchronised
    /// end to end.
    fn write_read(
        &mut self,
        data: &[u8],
        expected: usize,
        _timeout: Duration,
    ) -> crate::error::ModbusResult<Vec<u8>> {
        if !self.write_delay.is_zero() {
            std::thread::sleep(self.write_delay);
        }
        self.failure = None;
        if let Some(acc) = self.mbap.as_mut() {
            acc.begin(data);
        }
        self.start_timeout();
        let first = rescue(
            self.handle.write_read(0, data, expected),
            false,
            &mut self.failure,
        )?;
        self.frame_from(expected, Some(first), None)
    }
}

// ---------------------------------------------------------------------------
// Port driver
// ---------------------------------------------------------------------------

/// C `modbusDrvUser_t`, which `drvUserCreate` hangs on a record's
/// `pasynUser` when its data type is not the port's or it names a string
/// length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ModbusDrvUser {
    data_type: ModbusDataType,
    /// The `=N` string length; C keeps -1 for none.
    len: Option<usize>,
}

impl ModbusDrvUser {
    fn of(drv_user: Option<&DrvUser>) -> Option<&Self> {
        drv_user?.downcast_ref()
    }

    /// The characters this client's string may take, its terminating zero
    /// among them; no bound without an `=N` (C `getStringLen`).
    fn string_len(drv_user: Option<&DrvUser>) -> usize {
        Self::of(drv_user).and_then(|d| d.len).unwrap_or(usize::MAX)
    }
}

/// The `drv_user` of the poller's own write to `MODBUS_READ`: hand out the
/// block kept for `interruptAccept`. Every other write there reads the slave.
struct DeliverKept;

impl DeliverKept {
    fn user(read_reason: usize) -> AsynUser {
        AsynUser::new(read_reason)
            .with_addr(0)
            .with_drv_user(Some(Arc::new(Self)))
    }

    fn asked_by(user: &AsynUser) -> bool {
        user.drv_user.as_ref().is_some_and(|d| d.is::<Self>())
    }
}

/// The parameters the `drvModbusAsyn` constructor creates and seeds before
/// any of its checks (drvModbusAsyn.cpp:215-230), so a half-built port has
/// them too.
struct ModbusParams {
    data_reason: usize,
    read_reason: usize,
    read_ok_reason: usize,
    write_ok_reason: usize,
    io_errors_reason: usize,
    last_io_reason: usize,
    max_io_reason: usize,
    poll_delay_reason: usize,
    enable_histogram_reason: usize,
    read_histogram_reason: usize,
    histogram_bin_reason: usize,
    histogram_axis_reason: usize,
}

impl ModbusParams {
    /// C's base: one parameter list, and a `getAddress` that answers 0 for
    /// every user because the asyn address is the register offset
    /// (drvModbusAsyn.cpp:157-164, :497-502).
    fn base(port_name: &str) -> PortDriverBase {
        let flags = PortFlags {
            multi_device: true,
            can_block: true,
            ..PortFlags::default()
        };
        let mut base =
            PortDriverBase::new(port_name, 1, flags, MODBUS_INTERFACES, MODBUS_INTERRUPTS);
        base.set_get_address(|_, _| Ok(0));
        base
    }

    /// drvModbusAsyn.cpp:215-230, in C's order and types.
    fn create(base: &mut PortDriverBase) -> AsynResult<Self> {
        let data_reason = base.create_param(PARAM_DATA, ParamType::Int32)?;
        let read_reason = base.create_param(PARAM_READ, ParamType::Int32)?;
        let enable_histogram_reason =
            base.create_param(PARAM_ENABLE_HISTOGRAM, ParamType::UInt32Digital)?;
        let read_histogram_reason = base.create_param(PARAM_READ_HISTOGRAM, ParamType::Int32)?;
        let histogram_bin_reason = base.create_param(PARAM_HISTOGRAM_BIN_TIME, ParamType::Int32)?;
        let histogram_axis_reason =
            base.create_param(PARAM_HISTOGRAM_TIME_AXIS, ParamType::Int32Array)?;
        let poll_delay_reason = base.create_param(PARAM_POLL_DELAY, ParamType::Float64)?;
        let read_ok_reason = base.create_param(PARAM_READ_OK, ParamType::Int32)?;
        let write_ok_reason = base.create_param(PARAM_WRITE_OK, ParamType::Int32)?;
        let io_errors_reason = base.create_param(PARAM_IO_ERRORS, ParamType::Int32)?;
        let last_io_reason = base.create_param(PARAM_LAST_IO_TIME, ParamType::Int32)?;
        let max_io_reason = base.create_param(PARAM_MAX_IO_TIME, ParamType::Int32)?;
        for r in [
            read_ok_reason,
            write_ok_reason,
            io_errors_reason,
            last_io_reason,
            max_io_reason,
        ] {
            base.set_int32_param(r, 0, 0)?;
        }
        Ok(Self {
            data_reason,
            read_reason,
            read_ok_reason,
            write_ok_reason,
            io_errors_reason,
            last_io_reason,
            max_io_reason,
            poll_delay_reason,
            enable_histogram_reason,
            read_histogram_reason,
            histogram_bin_reason,
            histogram_axis_reason,
        })
    }
}

/// drvModbusAsyn.cpp:159-160: the interrupt mask is the interface mask less
/// asynDrvUser.
const MODBUS_INTERRUPTS: InterfaceMask = InterfaceMask::INT32
    .or(InterfaceMask::UINT32_DIGITAL)
    .or(InterfaceMask::INT64)
    .or(InterfaceMask::FLOAT64)
    .or(InterfaceMask::INT32_ARRAY)
    .or(InterfaceMask::FLOAT64_ARRAY)
    .or(InterfaceMask::OCTET);
const MODBUS_INTERFACES: InterfaceMask = MODBUS_INTERRUPTS.or(InterfaceMask::DRV_USER);

/// `drvModbusAsyn` as its constructor leaves it when a check after
/// `registerPort` fails (drvModbusAsyn.cpp:259-305): registered, parameters
/// created, `initialized_` false. Every `drvUserCreate` disables the caller and
/// returns `asynDisabled` (:353-356) and `connect` refuses (:459), so no
/// record reaches its I/O.
struct ModbusHalfBuilt {
    base: PortDriverBase,
}

impl ModbusHalfBuilt {
    fn new(port_name: &str) -> AsynResult<Self> {
        let mut base = ModbusParams::base(port_name);
        ModbusParams::create(&mut base)?;
        Ok(Self { base })
    }

    fn disabled() -> AsynError {
        AsynError::Status {
            status: AsynStatus::Disabled,
            message: String::new(),
        }
    }
}

impl PortDriver for ModbusHalfBuilt {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn drv_user_create(&mut self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        self.base.disable_addr(req.addr);
        Err(Self::disabled())
    }

    fn connect(&mut self, _user: &AsynUser) -> AsynResult<()> {
        Err(Self::disabled())
    }

    fn connect_addr(&mut self, _user: &AsynUser) -> AsynResult<()> {
        Err(Self::disabled())
    }
}

/// The Modbus `asyn-rs` port driver — the `drvModbusAsyn` equivalent.
pub struct ModbusPortDriver {
    base: PortDriverBase,
    engine: ModbusEngine,
    transport: Box<dyn OctetTransport>,
    /// reason of `MODBUS_DATA`, every data record's (C `P_Data`).
    data_reason: usize,
    /// reason of the `MODBUS_READ` trigger parameter.
    read_reason: usize,
    /// reasons of the statistics parameters.
    read_ok_reason: usize,
    write_ok_reason: usize,
    io_errors_reason: usize,
    last_io_reason: usize,
    max_io_reason: usize,
    /// reasons of the histogram parameters.
    enable_histogram_reason: usize,
    read_histogram_reason: usize,
    histogram_bin_reason: usize,
    histogram_axis_reason: usize,
    /// reason of the POLL_DELAY control parameter.
    poll_delay_reason: usize,
    /// Live poll period in milliseconds, shared with the poller task so a
    /// runtime POLL_DELAY write retunes it (C `pollDelay_`).
    poll_delay: Arc<AtomicU64>,
    /// Wakes the poller when POLL_DELAY changes so the new period takes effect
    /// immediately, not after the current sleep (C `readPollerEventId_`), and
    /// when a block is kept for the gate (`fanout_pending`).
    poll_wake: Arc<Notify>,
    /// Previous poll's register block — the baseline for the on-change gate
    /// (C `prevData`, drvModbusAsyn.cpp:1612/1934). Empty until the first poll.
    prev_data: Vec<u16>,
    /// Force the next successful poll's on-change callbacks regardless of
    /// whether the data changed (C `forceCallback_`, :331/1654). Set for the
    /// first cycle and after an I/O error; cleared at each cycle end (:1928).
    force_callback: bool,
    /// Status of the last poll's Modbus I/O (C `ioStatus_`, :1644). Every
    /// interrupt the poll cycle fires carries it as the callback's `auxStatus`
    /// (:1699/1738/1774/1810/1845/1880/1916), which is what drives an I/O-Intr
    /// record to READ/INVALID while the PLC is unreachable and back to NO_ALARM
    /// when it returns.
    io_status: AsynStatus,
    /// Status of the *previous* poll (C `prevIOStatus`, :1602). The cycle
    /// compares against it to detect the two transitions C acts on: a status
    /// change forces the callbacks (:1654), and an unchanged *error* status is a
    /// persistent failure whose callbacks C skips entirely (:1647-1651).
    prev_io_status: AsynStatus,
    /// Set by a persistent-error cycle so the poller task applies C's 1.0 s
    /// error backoff before the next cycle (`epicsThreadSleep(1.0)`, :1649).
    /// The poller task is the sole reader and clears it by swapping.
    poll_backoff: Arc<AtomicBool>,
    /// A poll ran while `interruptAccept` was closed and its callbacks are
    /// held for the gate: C's poller sits between its I/O and its callbacks
    /// until the gate opens (drvModbusAsyn.cpp:1663-1667). The poller task
    /// waits for the gate and asks for them with [`DeliverKept`].
    fanout_pending: Arc<AtomicBool>,
    /// The clients whose data type has already been reported as not fitting
    /// its offset: the line prints at a record's first failing poll only.
    fit_reported: BTreeSet<ClientId>,
}

impl ModbusPortDriver {
    /// Build a Modbus port driver. `transport` carries framed bytes to the
    /// underlying octet port.
    pub fn new(
        port_name: &str,
        config: ModbusConfig,
        link_type: LinkType,
        transport: Box<dyn OctetTransport>,
    ) -> AsynResult<Self> {
        Self::with_transaction_counter(
            port_name,
            config,
            link_type,
            transport,
            TransactionIdCounter::default(),
        )
    }

    /// As [`Self::new`], but drawing MBAP transaction IDs from the octet
    /// port's shared counter instead of a private one.
    pub fn with_transaction_counter(
        port_name: &str,
        config: ModbusConfig,
        link_type: LinkType,
        transport: Box<dyn OctetTransport>,
        counter: TransactionIdCounter,
    ) -> AsynResult<Self> {
        let mut engine =
            ModbusEngine::with_transaction_counter(config, link_type, counter).map_err(to_asyn)?;
        engine.record_traces();
        let mut base = ModbusParams::base(port_name);
        let ModbusParams {
            data_reason,
            read_reason,
            read_ok_reason,
            write_ok_reason,
            io_errors_reason,
            last_io_reason,
            max_io_reason,
            poll_delay_reason,
            enable_histogram_reason,
            read_histogram_reason,
            histogram_bin_reason,
            histogram_axis_reason,
        } = ModbusParams::create(&mut base)?;

        let poll_delay_secs = engine.config().poll_delay.as_secs_f64();

        let mut driver = Self {
            base,
            engine,
            transport,
            data_reason,
            read_reason,
            read_ok_reason,
            write_ok_reason,
            io_errors_reason,
            last_io_reason,
            max_io_reason,
            enable_histogram_reason,
            read_histogram_reason,
            histogram_bin_reason,
            histogram_axis_reason,
            poll_delay_reason,
            poll_delay: Arc::new(AtomicU64::new(poll_delay_secs.to_bits())),
            poll_wake: Arc::new(Notify::new()),
            prev_data: Vec::new(),
            // C sets forceCallback_ = true when the read-poller thread is
            // created (drvModbusAsyn.cpp:331), so the first cycle fires every
            // interface unconditionally.
            force_callback: true,
            // C `ioStatus_` starts at asynError (drvModbusAsyn.cpp:171): until
            // an acquisition has actually filled `data_`, a read must report
            // the port has no value, not hand out the zeroed buffer. The
            // readOnce below is what clears it on a write-function port; on a
            // read-function port the first poll does. `prevIOStatus` is a
            // separate thing — a readPoller local initialised to asynSuccess
            // (:1602) — so the first failing poll is an error *transition* and
            // fires the error callbacks.
            io_status: AsynStatus::Error,
            prev_io_status: AsynStatus::Success,
            poll_backoff: Arc::new(AtomicBool::new(false)),
            fanout_pending: Arc::new(AtomicBool::new(false)),
            fit_reported: BTreeSet::new(),
        };
        driver.read_once();
        Ok(driver)
    }

    /// Seed a write-function port's register cache with one read at
    /// construction — C `drvModbusAsyn.cpp:311-317`.
    ///
    /// A write-function port has no poller, so this single transaction is the
    /// only thing that ever fills `data_`; without it every output record's
    /// initial readback is a fabricated zero that the record then writes back
    /// to the live PLC register. C skips it in absolute mode (no cache) and on
    /// a zero poll delay, and in the latter case the reads stay in error
    /// rather than serving the zeros — that asymmetry is deliberate and is why
    /// `io_status` is only cleared when the read actually succeeds.
    fn read_once(&mut self) {
        let config = self.engine.config();
        let Some(function) = config.function.read_once_function() else {
            return;
        };
        if config.absolute_addressing() || config.poll_delay.is_zero() {
            return;
        }
        let addr = (config.start_address + config.readback_offset()).max(0) as u16;
        self.io_status = match self.modbus_io(|e, t| e.read_once(t, function, addr)) {
            Ok(()) => AsynStatus::Success,
            Err(e) => to_asyn(e).status(),
        };
    }

    /// The `modbusDrvUser_t` C's `drvUserCreate` hangs on a data client:
    /// only when its type is not the port's or it names a length (:414-419).
    fn drv_user_for(&self, data_type: ModbusDataType, len: Option<usize>) -> Option<DrvUser> {
        (data_type != self.engine.config().data_type || len.is_some())
            .then(|| Arc::new(ModbusDrvUser { data_type, len }) as DrvUser)
    }

    /// C `getDataType` (drvModbusAsyn.cpp:2356-2365): a `MODBUS_DATA`
    /// client's type is its drvUser's when `drvUserCreate` hung one on it,
    /// else the port's. `None` for any other reason.
    fn datatype_of(&self, reason: usize, drv_user: Option<&DrvUser>) -> Option<ModbusDataType> {
        (reason == self.data_reason).then(|| {
            ModbusDrvUser::of(drv_user).map_or(self.engine.config().data_type, |d| d.data_type)
        })
    }

    /// The type a record's own read or write converts by: on a coil function
    /// one word a coil, whatever the client's type (drvModbusAsyn.cpp:684-688,
    /// :754-759). The poller's callbacks convert by the client's (:1735).
    fn accessor_type(&self, user: &AsynUser) -> Option<ModbusDataType> {
        let data_type = self.datatype_of(user.reason, user.drv_user.as_ref())?;
        Some(if self.engine.config().function.is_bit() {
            ModbusDataType::UInt16
        } else {
            data_type
        })
    }

    /// C's `"%s::%s port %s <what>"` accessor refusal at `ASYN_TRACE_ERROR`,
    /// and the `asynError` it returns.
    fn refuse(&self, accessor: Accessor, what: std::fmt::Arguments<'_>) -> AsynError {
        let what = what.to_string();
        self.base.trace_print(
            TraceMask::ERROR,
            format_args!(
                "drvModbusAsyn::{} port {} {what}\n",
                accessor.c_name(),
                self.base.port_name
            ),
        );
        AsynError::Status {
            status: AsynStatus::Error,
            message: what,
        }
    }

    /// The `checkOffset` a scalar accessor opens with.
    fn accessor_offset(&self, accessor: Accessor, offset: i32) -> AsynResult<()> {
        self.engine
            .check_offset(offset)
            .map_err(|_| self.refuse(accessor, format_args!("invalid offset {offset}")))
    }

    /// The accessor's `switch (modbusFunction_)`.
    fn accessor_function(&self, accessor: Accessor) -> AsynResult<()> {
        let function = self.engine.config().function;
        if accessor.serves(function) {
            return Ok(());
        }
        Err(self.refuse(
            accessor,
            format_args!("invalid request for Modbus function {}", function.as_i32()),
        ))
    }

    /// An array or octet accessor's data type: those refuse every reason but
    /// `P_Data` (and the histogram arrays, served before this).
    fn accessor_data_type(
        &self,
        accessor: Accessor,
        user: &AsynUser,
    ) -> AsynResult<ModbusDataType> {
        self.accessor_type(user).ok_or_else(|| {
            self.refuse(
                accessor,
                format_args!("invalid pasynUser->reason {}", user.reason),
            )
        })
    }

    /// Modbus address for `offset`, relative to the configured start address.
    fn modbus_address(&self, offset: i32) -> u16 {
        (self.engine.config().start_address.max(0) + offset) as u16
    }

    /// Whether the port is configured for absolute addressing.
    /// The polled register block, or the poller's last I/O status when that
    /// poll failed.
    ///
    /// Every relative-mode read accessor in C gates on `ioStatus_` before it
    /// touches `data_` — fourteen sites, two per accessor
    /// (`drvModbusAsyn.cpp:527/531`, `:677/681`, `:838/842`, `:984/988`,
    /// `:1127/1130`, `:1296/1299`, `:1466/1469`) — so a record scanning on its
    /// own period during a PLC outage raises an alarm instead of re-serving
    /// the last good value with `NO_ALARM`. One owner rather than seven copies
    /// of the test, so an accessor added later cannot quietly skip it.
    ///
    /// The poller's own fan-out does NOT go through here: C's `readPoller`
    /// runs the interrupt callbacks with the failed status attached
    /// (`drvModbusAsyn.cpp:1647`) rather than suppressing them.
    fn read_string_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> AsynResult<usize> {
        let dt = self.accessor_data_type(Accessor::ReadOctet, user)?;
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        // C `readOctet` (drvModbusAsyn.cpp:1464-1465) issues
        // `doModbusIO(..., min((int)maxChars, modbusLength_))` on an absolute
        // port: the request length in REGISTERS equals the string CHAR count,
        // because `readPlcString` (drvModbusAsyn.cpp:3001-3052) advances
        // `offset` by exactly one register per loop iteration regardless of
        // encoding. The single-byte encodings (`StringHigh`/`StringLow`/
        // `ZStringHigh`/`ZStringLow`) therefore need one register per char,
        // so the word count must be `buf.len()` (the char count) — not
        // `div_ceil(2)`, which would under-read them by half. The two-byte
        // encodings are over-read harmlessly, exactly as C over-reads them.
        // `read_absolute_words` clamps the count to `config.length`,
        // matching C's `min(maxChars, modbusLength_)`.
        let len = ModbusDrvUser::string_len(user.drv_user.as_ref());
        let words = buf.len().min(len).max(1);
        let regs = self.read_registers(Accessor::ReadOctet, user.addr, words)?;
        let room = buf.len().min(len.saturating_sub(1));
        let (bytes, _) = datatype::read_string(dt, &regs, room).map_err(to_asyn)?;
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        Ok(n)
    }

    fn polled_data(&self) -> AsynResult<&[u16]> {
        if self.io_status != AsynStatus::Success {
            return Err(AsynError::Status {
                status: self.io_status,
                message: format!("{}: the last Modbus poll failed", self.base.port_name),
            });
        }
        Ok(self.engine.data())
    }

    fn is_absolute(&self) -> bool {
        self.engine.config().absolute_addressing()
    }

    /// The Modbus function an absolute-mode *read* must issue. Port of
    /// `checkModbusFunction` (drvModbusAsyn.cpp:2406-2412): a read port uses
    /// its own function; a write port uses its `readOnceFunction`. A write
    /// port with no poll delay has no defined readback function — C returns
    /// `asynError`, mirrored here.
    fn absolute_read_function(&self) -> AsynResult<ModbusFunctionCode> {
        let cfg = self.engine.config();
        if cfg.function.is_read() {
            return Ok(cfg.function);
        }
        if cfg.poll_delay.is_zero() {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "absolute-mode readback needs a non-zero poll delay".into(),
            });
        }
        cfg.function
            .readonce_function()
            .ok_or_else(|| AsynError::Status {
                status: AsynStatus::Error,
                message: format!(
                    "Modbus function {:?} has no readback function",
                    cfg.function
                ),
            })
    }

    /// Absolute-mode per-record read: issue one Modbus request at the wire
    /// address `addr` and return `count` words. Port of the
    /// `absoluteAddressing_` read branch shared by every read accessor.
    fn read_absolute_words(&mut self, addr: i32, count: usize) -> AsynResult<Vec<u16>> {
        let function = self.absolute_read_function()?;
        let words = self
            .modbus_io(|e, t| e.read_absolute(t, function, addr, count))
            .map_err(to_asyn);
        // C keeps every absolute read's status in `ioStatus_`
        // (drvModbusAsyn.cpp:525-1464), which `manage_connection` reads.
        self.io_status = words
            .as_ref()
            .map_or_else(|e| e.status(), |_| AsynStatus::Success);
        words
    }

    /// The registers a C read accessor decodes once its prologue has run: an
    /// absolute port's own request of `words` registers at the checked
    /// `offset`, or the polled block from it. Its function switch comes after
    /// that I/O, as in C.
    fn read_registers(
        &mut self,
        accessor: Accessor,
        offset: i32,
        words: usize,
    ) -> AsynResult<Cow<'_, [u16]>> {
        let regs = if self.is_absolute() {
            Cow::Owned(self.read_absolute_words(offset, words)?)
        } else {
            Cow::Borrowed(&self.polled_data()?[offset as usize..])
        };
        self.accessor_function(accessor)?;
        Ok(regs)
    }

    /// Absolute-mode per-record write: issue one Modbus request carrying
    /// `regs` at the wire address `addr` with the configured write function.
    fn write_absolute_regs(&mut self, addr: i32, regs: &[u16]) -> AsynResult<()> {
        let function = self.engine.config().function;
        self.modbus_io(|e, t| e.write_absolute(t, function, addr, regs))
            .map_err(to_asyn)
    }

    /// One acquisition cycle: read all registers, refresh every touched
    /// record's parameter and fire its I/O Intr callbacks. Port of the data
    /// half of `readPoller`.
    fn poll_cycle(&mut self) -> AsynResult<()> {
        // Absolute addressing has no periodic poller (drvModbusAsyn.cpp:267):
        // each record reads its own wire address on access. Nothing to do.
        if self.is_absolute() {
            return Ok(());
        }
        if !self.engine.config().function.is_read() {
            return Ok(());
        }

        // The acquisition's I/O status is *port state*, not the outcome of this
        // request: C `readPoller` stores it in `ioStatus_` (drvModbusAsyn.cpp:
        // 1644-1645) and keeps polling forever — a failed read never ends the poller
        // and never suppresses the record callbacks. The failure reaches the
        // records as the `auxStatus` of the interrupt callbacks below, which is
        // what drives them to READ/INVALID; propagating it as an `Err` here
        // instead would abort the cycle before a single record learned about it
        // (and, in the old poller task, kill the poller for good).
        self.io_status = match self.modbus_io(|e, t| e.poll(t)) {
            Ok(_) => AsynStatus::Success,
            // `AsynError::status()` is the single owner of "which asynStatus is
            // this?" — it reads a queue refusal (a disabled/disconnected port
            // turning the request down) as the `asynDisabled`/`asynDisconnected`
            // it is, where matching `AsynError::Status` by hand flattened both to
            // `asynError` and told every record the wrong reason.
            Err(e) => to_asyn(e).status(),
        };

        // A *persistent* error — this poll failed and so did the previous one —
        // is the one case C skips the callbacks for: it sleeps 1.0 s and starts
        // the next cycle (drvModbusAsyn.cpp:1646-1651), leaving `forceCallback_`,
        // `prevIOStatus` and `prevData` exactly as the transition cycle left
        // them. The records already carry the error status from that transition;
        // re-firing it every second would be pure churn. Hand the backoff to the
        // poller task, the owner of this port's pacing.
        if self.io_status != AsynStatus::Success && self.io_status == self.prev_io_status {
            self.poll_backoff.store(true, Ordering::Relaxed);
            return Ok(());
        }

        // An I/O-status *transition* (good→bad or bad→good) forces the callbacks
        // regardless of whether the data changed (C :1654) — on the way down so
        // every record alarms, on the way up so every record recovers with the
        // fresh value.
        if self.io_status != self.prev_io_status {
            self.force_callback = true;
        }

        self.fan_out_or_keep();
        Ok(())
    }

    /// Callbacks fanned out into a closed gate are lost to the records, yet
    /// would advance `prev_io_status`, so a failure would never be delivered
    /// at all: the block is kept, and the poller woken to wait for the gate.
    fn fan_out_or_keep(&mut self) {
        let accepting = self.base.interrupts.accepting();
        self.fanout_pending.store(!accepting, Ordering::Relaxed);
        if accepting {
            // The cycle always runs to the end of the interrupt list — a binding
            // that cannot be decoded is skipped by `fire_binding`, not raised —
            // so the baseline advances and the force clears exactly once per
            // cycle (C :1928-1934), with no abort path to recover from.
            self.run_poll_cycle();
        } else {
            self.poll_wake.notify_one();
        }
    }

    /// The body of one poll cycle: fire every bound interface with the
    /// freshly-polled block (on-change gated per C `readPoller`, each callback
    /// carrying the poll's `io_status` as its `auxStatus`), then advance the
    /// on-change baseline (`prev_data` / `prev_io_status`) and clear the
    /// one-shot `force_callback`. A client that cannot be decoded does not
    /// stop [`fire_client`](Self::fire_client), so the cycle always reaches
    /// the end of the interrupt list.
    ///
    /// The Modbus read itself happened in [`poll_cycle`](Self::poll_cycle); on a
    /// failed read the engine's register block still holds the last good data and
    /// C fires it unchanged, with the failing status attached (:1644-1699).
    fn run_poll_cycle(&mut self) {
        let io_status = self.io_status;

        // On-change gate, mirroring C `readPoller`. int32/int64/float64 and
        // float64Array fire every cycle (ADC averaging, drvModbusAsyn.cpp:
        // 1714/1858); uInt32Digital (:1700, per-offset masked change),
        // int32Array (:1824) and octet (:1893) fire only on `forceCallback_ ||
        // anyChanged`. `anyChanged` is the port-wide block compare (memcmp
        // data_ vs prevData, :1658); `force` covers the first cycle and
        // post-I/O-error recovery (:331/1654).
        let force = self.force_callback;
        let any_changed = self.prev_data.as_slice() != self.engine.data();
        let port_gate = force || any_changed;

        // Fire every record on the interrupt list, exactly like C `readPoller`
        // (drvModbusAsyn.cpp:1600-1928), which walks the per-interface interrupt
        // lists populated at `registerInterruptUser` — independent of whether
        // the record was ever read. The interrupt registry is the single owner
        // of "which records want a fire"; the driver keeps no parallel set
        // seeded by reads. A read-seeded `active` set left every `SCAN="I/O
        // Intr"` record dead, since such a record never reads on its own — its
        // first (and every) value must come from the poller's fire.
        let mut clients = self.base.interrupts.subscribed_clients();
        // C walks one list per interface, in this order (drvModbusAsyn.cpp:
        // 1674, 1716, 1752, 1788, 1825, 1860, 1894).
        clients.sort_by_key(|c| poller_list_rank(c.filter.iface));
        let mut observed = Vec::new();
        for client in clients {
            // One unserviceable client must cost only its own record. A
            // legal offset can still be too narrow for the datatype bound
            // there (offset 9 of a 10-register block read as INT32_LE), and
            // letting that decode abort the cycle silenced every `SCAN="I/O
            // Intr"` record on the port, every cycle, with IO_ERRORS reading
            // 0 because the wire transaction had succeeded. C never aborts
            // either: `readPlcInt64` reads `data_[offset+1]` (and +2, +3)
            // with no bound (drvModbusAsyn.cpp:2487-2556, `readPlcFloat`
            // :2808-2862), past the end of `data_`, which is allocated at
            // `modbusLength_` (:286), for an offset this narrow — a C defect,
            // not copied — and fires the rest of the list. The decode runs on
            // a failed read's transition cycle too, in C as here (:1644-1745
            // gate nothing on `ioStatus_`).
            //
            // C prints nothing here. The refusal is printed once per record,
            // at its first failing poll (a user decision), because the port
            // stays `asynSuccess` and IO_ERRORS stays 0, so the line is the
            // only sign of the misconfiguration; the record's alarm still
            // fires on every poll.
            self.fire_client(&client, force, port_gate, io_status);
            let f = &client.filter;
            let key = (f.reason, f.user_addr, f.iface);
            if !observed.contains(&key) {
                observed.push(key);
                self.fire_rings(f, force, port_gate, io_status);
            }
        }

        // Cycle completed: advance the on-change baseline, latch the I/O
        // status this cycle's callbacks carried, and clear the one-shot force
        // flag (C drvModbusAsyn.cpp:1928-1934). Every binding on the list has
        // had its turn by here — an unserviceable one cost only itself — so
        // the baseline describes exactly what the records were told.
        let snapshot: Vec<u16> = self.engine.data().to_vec();
        self.prev_data = snapshot;
        self.prev_io_status = io_status;
        self.force_callback = false;
    }

    /// Report a binding the poll cycle could not service as
    /// `drvModbusAsyn::readPoller port <port> <what>` at `ASYN_TRACE_ERROR`,
    /// C's shape (drvModbusAsyn.cpp:1723-1725 and :1730-1732); `what` is the
    /// rest of C's line.
    ///
    /// The cycle skips the binding either way — this is the only thing that
    /// distinguishes a record whose offset is unserviceable from one whose
    /// device is simply quiet, since neither raises IO_ERRORS and neither
    /// moves the port's status off `asynSuccess`. Emitted every cycle, as C
    /// emits it, so `asynSetTraceMask <port> 0 0` is the same escape hatch.
    fn trace_binding_error(&self, what: &str) {
        self.base.trace_print(
            TraceMask::ERROR,
            format_args!(
                "drvModbusAsyn::readPoller port {} {what}\n",
                self.base.port_name
            ),
        );
    }

    /// The other half of skipping a client: the record still has to hear
    /// about it, since a `SCAN="I/O Intr"` record never reads on its own.
    /// [`fit_failure`] says with what.
    fn fire_client_failure(&self, client: &InterruptClient, io_status: AsynStatus) {
        if let Some((value, status)) = fit_failure(client.filter.iface, io_status) {
            self.fire(client, value, status);
        }
    }

    /// C `pInterrupt->callback(userPvt, pasynUser, value)` with
    /// `pasynUser->auxStatus = ioStatus_` set first.
    fn fire(&self, client: &InterruptClient, value: ParamValue, aux_status: AsynStatus) {
        let value = self.interrupt_value(&client.filter, value, aux_status);
        self.base.interrupts.notify_client(client.id, value);
    }

    /// A ring is no C interrupt node, so no client's decode is its value:
    /// it reads the offset as a node with no drvUser would, with the port's
    /// data type (C `getDataType`, drvModbusAsyn.cpp:2356-2364), and the
    /// refusal of that decode only. Not traced: C has no node to report.
    fn fire_rings(
        &self,
        filter: &InterruptFilter,
        force: bool,
        port_gate: bool,
        io_status: AsynStatus,
    ) {
        let node = InterruptFilter {
            drv_user: None,
            uint32_mask: None,
            ..filter.clone()
        };
        let (value, status) = match self.decode(&node, force, port_gate) {
            Ok(Some(value)) => (value, io_status),
            Ok(None) | Err(Refusal::Reason(_) | Refusal::Offset { .. }) => return,
            Err(Refusal::Fit { .. }) => match fit_failure(filter.iface, io_status) {
                Some(failure) => failure,
                None => return,
            },
        };
        let value = self.interrupt_value(filter, value, status);
        self.base.interrupts.notify_rings(value);
    }

    fn interrupt_value(
        &self,
        filter: &InterruptFilter,
        value: ParamValue,
        aux_status: AsynStatus,
    ) -> InterruptValue {
        InterruptValue {
            reason: filter.reason.unwrap_or_default(),
            addr: filter.user_addr.unwrap_or_default(),
            value,
            timestamp: self.base.get_time_stamp(),
            aux_status,
            iface: filter.iface,
            // The per-offset change test already ran in the decode.
            uint32_changed_mask: match filter.iface {
                Some(InterfaceType::UInt32Digital) => !0,
                _ => 0,
            },
            // C readPoller's octet callback passes ASYN_EOM_CNT
            // (drvModbusAsyn.cpp:1921).
            eom_reason: match filter.iface {
                Some(InterfaceType::Octet) => EomReason::CNT,
                _ => EomReason::empty(),
            },
            ..Default::default()
        }
    }

    /// Fire one interrupt client with this cycle's register block, decoded
    /// at its own offset with its own data type, as C `readPoller` does for
    /// each node (drvModbusAsyn.cpp:1669-1924).
    fn fire_client(
        &mut self,
        client: &InterruptClient,
        force: bool,
        port_gate: bool,
        io_status: AsynStatus,
    ) {
        match self.decode(&client.filter, force, port_gate) {
            Ok(Some(value)) => self.fire(client, value, io_status),
            Ok(None) => {}
            Err(refusal @ Refusal::Fit { .. }) => {
                if self.fit_reported.insert(client.id) {
                    self.trace_binding_error(&refusal.what());
                }
                self.fire_client_failure(client, io_status);
            }
            // C's invalid-reason and invalid-offset arms trace every poll and
            // fire nothing.
            Err(refusal) => self.trace_binding_error(&refusal.what()),
        }
    }

    /// This cycle's value for a node with `filter`, or `None` when its
    /// interface's gate holds it back.
    fn decode(
        &self,
        filter: &InterruptFilter,
        force: bool,
        port_gate: bool,
    ) -> Result<Option<ParamValue>, Refusal> {
        let reason = filter.reason.unwrap_or_default();
        let Some(dt) = self.datatype_of(reason, filter.drv_user.as_ref()) else {
            // C's `pasynUser->reason != P_Data` arm (drvModbusAsyn.cpp:
            // 1722-1727), reached by an `I/O Intr` READ_OK/IO_ERRORS record.
            // C then `break`s, starving every later record on that interface
            // list each poll — a C defect, not copied: only this client is
            // skipped here.
            return Err(Refusal::Reason(reason));
        };
        // C `checkOffset` failing prints "invalid memory request %d, max=%d"
        // at ASYN_TRACE_ERROR (the check itself at :2395-2404) and `break`s,
        // starving the rest of the list — a C defect, not copied
        // (drvModbusAsyn.cpp:1729-1734).
        let data = self.engine.data();
        let offset = filter.user_addr.unwrap_or(-1);
        if offset < 0 || offset as usize >= data.len() {
            let max = data.len();
            return Err(Refusal::Offset { offset, max });
        }
        let fit = |error: AsynError| Refusal::Fit { offset, error };
        let regs = &data[offset as usize..];
        // int32/int64/float64 and float64Array fire every cycle (ADC
        // averaging, :1714/1858); uInt32Digital (:1673), int32Array (:1824)
        // and octet (:1893) only on `forceCallback_ || anyChanged`.
        let value = match filter.iface {
            Some(InterfaceType::UInt32Digital) if port_gate => {
                // C fires on a per-offset masked change (:1695-1707) and
                // hands the callback the masked word.
                let mask = match filter.uint32_mask {
                    Some(m) if m != 0 && m != 0xFFFF => m,
                    _ => !0,
                };
                let word = u32::from(regs[0]) & mask;
                let prev = self.prev_data.get(offset as usize).copied();
                let prev = u32::from(prev.unwrap_or(0)) & mask;
                if !force && word == prev {
                    return Ok(None);
                }
                ParamValue::UInt32Digital(word)
            }
            Some(InterfaceType::Int32) => ParamValue::Int32(
                datatype::read_int32(dt, regs)
                    .map_err(|e| fit(to_asyn(e)))?
                    .0,
            ),
            Some(InterfaceType::Int64) => ParamValue::Int64(
                datatype::read_int64(dt, regs)
                    .map_err(|e| fit(to_asyn(e)))?
                    .0,
            ),
            Some(InterfaceType::Float64) => ParamValue::Float64(
                datatype::read_float(dt, regs)
                    .map_err(|e| fit(to_asyn(e)))?
                    .0,
            ),
            Some(InterfaceType::Int32Array) if port_gate => {
                ParamValue::Int32Array(decode_block_int32(dt, regs).map_err(fit)?.into())
            }
            Some(InterfaceType::Float64Array) => {
                ParamValue::Float64Array(decode_block_float64(dt, regs).map_err(fit)?.into())
            }
            Some(InterfaceType::Octet) if port_gate && dt.is_string() => {
                // C `getStringLen(pasynUser, sizeof(stringBuffer))` (:1914).
                let len = ModbusDrvUser::string_len(filter.drv_user.as_ref());
                let room = (regs.len() * 2).min(len.saturating_sub(1));
                let (bytes, _) =
                    datatype::read_string(dt, regs, room).map_err(|e| fit(to_asyn(e)))?;
                // The register block goes to the subscriber as the bytes it
                // is: a PLC's string registers are not required to hold UTF-8.
                ParamValue::Octet(bytes.into())
            }
            _ => return Ok(None),
        };
        Ok(Some(value))
    }

    /// Every Modbus transaction goes through here. C `doModbusIO` sets each
    /// statistic's param where it moves that counter (drvModbusAsyn.cpp:
    /// 2205-2341) and never posts them; whatever `callParamCallbacks` runs next
    /// on list 0 does.
    fn modbus_io<T>(
        &mut self,
        io: impl FnOnce(&mut ModbusEngine, &mut dyn OctetTransport) -> ModbusResult<T>,
    ) -> ModbusResult<T> {
        let result = self
            .manage_connection()
            .and_then(|()| io(&mut self.engine, self.transport.as_mut()));
        for line in self.engine.take_traces() {
            self.trace_io(&line);
        }
        let moved = self.engine.stats.take_moved();
        let s = &self.engine.stats;
        for (bit, reason, v) in [
            (IoStatistics::READ_OK, self.read_ok_reason, s.read_ok),
            (IoStatistics::WRITE_OK, self.write_ok_reason, s.write_ok),
            (IoStatistics::IO_ERRORS, self.io_errors_reason, s.io_errors),
            (IoStatistics::LAST_IO, self.last_io_reason, s.last_io_msec),
            (IoStatistics::MAX_IO, self.max_io_reason, s.max_io_msec),
        ] {
            if moved & bit != 0 {
                self.base
                    .set_int32_param(reason, 0, v as i32)
                    .expect("statistics params are created in new");
            }
        }
        result
    }

    /// The head of C `doModbusIO` (drvModbusAsyn.cpp:1968-2003): an octet port
    /// that leaves its connection to the driver is disconnected and
    /// reconnected after an I/O error or a dropped link, and a failed connect
    /// ends the transaction before any request goes out.
    ///
    /// C prints the disconnect/connect failure with the octet user's
    /// `errorMessage`, which those calls never set, so it repeats the last
    /// `writeRead` error; this prints the failing call's own message.
    fn manage_connection(&mut self) -> ModbusResult<()> {
        let Some(connected) = self.transport.manual_connection() else {
            return Ok(());
        };
        if self.io_status == AsynStatus::Success && connected {
            return Ok(());
        }
        let port = &self.base.port_name;
        let p = "drvModbusAsyn::doModbusIO port";
        if self.io_status != AsynStatus::Success {
            self.base
                .trace_print(TraceMask::ERROR, format_args!("{p} {port} has I/O error\n"));
        }
        if !connected {
            self.base.trace_print(
                TraceMask::ERROR,
                format_args!("{p} {port} is disconnected\n"),
            );
        }
        match self.transport.disconnect_device() {
            Ok(()) => self.base.trace_print(
                TraceMask::FLOW,
                format_args!("{p} {port} disconnect device OK\n"),
            ),
            Err(e) => self.base.trace_print(
                TraceMask::ERROR,
                format_args!("{p} {port} disconnect error={}\n", error_message(&e)),
            ),
        }
        match self.transport.connect_device() {
            Ok(()) => {
                self.base.trace_print(
                    TraceMask::FLOW,
                    format_args!("{p} {port} connect device OK\n"),
                );
                Ok(())
            }
            Err(e) => {
                self.base.trace_print(
                    TraceMask::ERROR,
                    format_args!("{p} {port} connect device error={}\n", error_message(&e)),
                );
                Err(e)
            }
        }
    }

    /// C prints these through `pasynUserSelf` (drvModbusAsyn.cpp:2187-2312).
    fn trace_io(&self, line: &IoTrace) {
        let port = &self.base.port_name;
        match line {
            IoTrace::WriteReadFailed {
                error,
                nwrite,
                request_size,
                nread,
            } => self.base.trace_print(
                TraceMask::ERROR,
                format_args!(
                    "drvModbusAsyn::doModbusIO port {port} error calling writeRead, \
                     error={error}, nwrite={nwrite}/{request_size}, nread={nread}\n"
                ),
            ),
            IoTrace::WriteReadRecovered {
                errors,
                nwrite,
                request_size,
                nread,
            } => self.base.trace_print(
                TraceMask::ERROR,
                format_args!(
                    "drvModbusAsyn::doModbusIO port {port} writeRead status back to normal \
                     having had {errors} errors, nwrite={nwrite}/{request_size}, nread={nread}\n"
                ),
            ),
            IoTrace::Exception(code) => self.base.trace_print(
                if *code == 5 {
                    TraceMask::WARNING
                } else {
                    TraceMask::ERROR
                },
                format_args!("drvModbusAsyn::doModbusIO port {port} Modbus exception={code}\n"),
            ),
            IoTrace::WordCount { expected, received } => self.base.trace_print(
                TraceMask::ERROR,
                format_args!(
                    "drvModbusAsyn::doModbusIO, port {port} expected {expected} words, \
                     actually received {received}\n"
                ),
            ),
        }
    }

    /// Flush a freshly-converted set of registers to the slave with the
    /// configured write function.
    ///
    /// The register cache (`engine.data_`) is NOT touched. C's scalar writes
    /// — `writeInt32` (`drvModbusAsyn.cpp:760-776`), `writeInt64` (`:920-936`),
    /// `writeFloat64`, `writeUInt32Digital` (`:596-617`) — convert the value
    /// into a *local* `epicsUInt16 buffer[4]` / `epicsUInt16 data` and send
    /// that; `data_` keeps whatever the poller (or the init read-once) last
    /// put there. Only the array/string writes transmit *from* `data_`, and
    /// they use [`Self::flush_write_staged`].
    fn flush_write(&mut self, offset: i32, regs: &[u16]) -> AsynResult<()> {
        if self.is_absolute() {
            return self.write_absolute_regs(offset, regs);
        }
        let function = self.engine.config().function;
        let addr = self.modbus_address(offset);
        self.modbus_io(|e, t| e.do_modbus_io(t, function, addr, regs, regs.len()))
            .map_err(to_asyn)?;
        Ok(())
    }

    /// [`Self::flush_write`] for a scalar write's registers. The FC06 PDU
    /// carries one register, so a value spanning several on a
    /// WRITE_SINGLE_REGISTER port goes out as one request per register at
    /// consecutive addresses (`for (i=0; i<bufferLen; i++) doModbusIO(...,
    /// modbusAddress+i, ...)`); `run` is what the C write does after one fails.
    fn write_scalar(&mut self, offset: i32, regs: &[u16], run: RegisterRun) -> AsynResult<()> {
        if self.engine.config().function != ModbusFunctionCode::WriteSingleRegister
            || regs.len() < 2
        {
            return self.flush_write(offset, regs);
        }
        let mut last = Ok(());
        for (i, &r) in regs.iter().enumerate() {
            last = self.flush_write(offset + i as i32, &[r]);
            if last.is_err() && run == RegisterRun::StopAtFailure {
                break;
            }
        }
        last
    }

    /// Flush registers that C transmits *from* the register cache.
    ///
    /// C's array and string writes — `writeInt32Array` (`drvModbusAsyn.cpp:
    /// 1402`), `writeFloat64Array` (`:1232`), `writeOctet` (`:1548`) —
    /// set `dataAddress = data_ + offset` and convert the record's elements
    /// straight INTO `data_`, so the cache carries the written values and a
    /// cached read on the port sees them. The conversion happens before the
    /// I/O, so a failed request still leaves the staged values behind.
    ///
    /// Absolute mode stages nothing: C aliases `data_` as a scratch transmit
    /// buffer there (`dataAddress = data_; outIndex = 0;`, `:1219-1221`), and
    /// the port's reads go to the wire rather than to the cache, so the staged
    /// words are never observable.
    fn flush_write_staged(&mut self, offset: i32, regs: &[u16]) -> AsynResult<()> {
        if !self.is_absolute() {
            let buf = self.engine.data_mut();
            for (i, &r) in regs.iter().enumerate() {
                if let Some(slot) = buf.get_mut(offset as usize + i) {
                    *slot = r;
                }
            }
        }
        self.flush_write(offset, regs)
    }
}

/// What a scalar write does with the rest of its FC06 registers after one
/// fails — each C write has its own loop.
#[derive(Clone, Copy, PartialEq, Eq)]
enum RegisterRun {
    /// `writeInt32`, `writeInt64` (drvModbusAsyn.cpp:763-767, :923-927): every
    /// register is sent and the last one's status returned.
    SendAll,
    /// `writeFloat64` (:1068-1072): the first failure returns.
    StopAtFailure,
}

/// The drvUser `=N` string length (drvModbusAsyn.cpp:397-404):
/// `int len = strtol(suffix, &endptr, 0)`, refused when `endptr[0] != '\0'`
/// or `len < 0`. `None` is C's refusal; the caller stashes the length as the
/// per-record octet cap (C `drvUser->len`).
fn parse_drvuser_string_len(suffix: &str) -> Option<i32> {
    let (v, end) = c_parse::strtol(suffix, 0);
    let len = c_parse::long_to_int(v);
    (end == suffix.len() && len >= 0).then_some(len)
}

impl PortDriver for ModbusPortDriver {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn drv_user_create(&mut self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        // C `drvUserCreate` (drvModbusAsyn.cpp:368-433): the drvInfo up to the
        // first '=' is matched case-insensitively against the data-type names;
        // anything else, `MODBUS_DATA` included, goes to the base class whole.
        // The record's DTYP plays no part: the drvInfo alone names the type.
        let (drv_info, addr) = (req.drv_info.as_str(), req.addr);
        let (type_name, suffix) = match drv_info.split_once('=') {
            Some((name, suffix)) => (name, Some(suffix)),
            None => (drv_info, None),
        };
        let Some(datatype) = ModbusDataType::from_type_string(type_name) else {
            return self.base.drv_user_create(req);
        };
        // C's refusals leave `pasynUser->errorMessage` untouched; the trace
        // line is the whole report.
        let refused = || AsynError::Status {
            status: AsynStatus::Error,
            message: String::new(),
        };
        if self.engine.check_offset(addr).is_err() {
            self.base.trace_print(
                TraceMask::ERROR,
                format_args!(
                    "drvModbusAsyn::drvUserCreate port {} invalid offset {addr}\n",
                    self.base.port_name
                ),
            );
            return Err(refused());
        }
        // `=N` is legal only on the eight string types (:387-412); its length
        // is C `modbusDrvUser_t.len`, which `getStringLen` caps `maxLen` to.
        let mut len = None;
        if let Some(suffix) = suffix {
            if !datatype.is_string() {
                self.base.trace_print(
                    TraceMask::ERROR,
                    format_args!(
                        "drvModbusAsyn::drvUserCreate port {} invalid drvUser: {drv_info}\n",
                        self.base.port_name
                    ),
                );
                return Err(refused());
            }
            let Some(n) = parse_drvuser_string_len(suffix) else {
                self.base.trace_print(
                    TraceMask::ERROR,
                    format_args!(
                        "drvModbusAsyn::drvUserCreate port {} invalid string length: {suffix}\n",
                        self.base.port_name
                    ),
                );
                return Err(refused());
            };
            len = Some(n as usize);
        }
        let reason = self.data_reason;
        self.base.trace_print_at(
            addr,
            reason as i32,
            TraceMask::FLOW,
            file!(),
            line!(),
            format_args!(
                "drvModbusAsyn::drvUserCreate, port {} data type={}\n",
                self.base.port_name,
                datatype.as_str()
            ),
        );
        Ok(DrvUserInfo {
            max_octet_len: len,
            drv_user: self.drv_user_for(datatype, len),
            ..DrvUserInfo::from_reason(reason)
        })
    }

    fn connect_addr(&mut self, user: &AsynUser) -> AsynResult<()> {
        // C `connect` (drvModbusAsyn.cpp:455-467) validates the register offset
        // (the asyn `addr`) against the addressing-mode bounds and returns
        // `asynError` for an out-of-range offset, so a misconfigured record
        // fails to connect instead of connecting and alarming on every I/O
        // (R52). modbus is a multi-device port, so `connect_addr` is the
        // per-`addr` connect the framework drives; reject before marking the
        // address connected. The bounds are the same `check_offset` enforces
        // per I/O (absolute `0..=0xFFFF`, relative `0..length`).
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        self.base.connect_addr(user.addr);
        Ok(())
    }

    fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
        // C `drvModbusAsyn::readInt32` (drvModbusAsyn.cpp:653-723): only the
        // `P_Data` reason runs the Modbus decode path; every other reason
        // (statistics/control params) delegates to `asynPortDriver::readInt32`,
        // whose `getAddress` reads list 0 at any asyn address.
        let Some(dt) = self.accessor_type(user) else {
            return self.base.read_int32_param(user);
        };
        self.accessor_offset(Accessor::ReadInt32, user.addr)?;
        // Absolute mode: read this record's own wire address now (the C
        // `absoluteAddressing_` branch issues an individual `doModbusIO`).
        // C `readInt32` (drvModbusAsyn.cpp:675-676) uses a FIXED request
        // length of `min(2, modbusLength_)` registers, not the data-type
        // width. `read_absolute_words` clamps to `config.length`.
        let regs = self.read_registers(Accessor::ReadInt32, user.addr, 2)?;
        Ok(datatype::read_int32(dt, &regs).map_err(to_asyn)?.0)
    }

    fn read_int64(&mut self, user: &AsynUser) -> AsynResult<i64> {
        // Non-data reason → cached parameter value (see `read_int32`).
        let Some(dt) = self.accessor_type(user) else {
            return self.base.read_int64_param(user);
        };
        self.accessor_offset(Accessor::ReadInt64, user.addr)?;
        // C `readInt64` (drvModbusAsyn.cpp:836-837) uses a FIXED request
        // length of `min(4, modbusLength_)` registers.
        let regs = self.read_registers(Accessor::ReadInt64, user.addr, 4)?;
        Ok(datatype::read_int64(dt, &regs).map_err(to_asyn)?.0)
    }

    fn read_float64(&mut self, user: &AsynUser) -> AsynResult<f64> {
        // Non-data reason → cached parameter value (see `read_int32`).
        let Some(dt) = self.accessor_type(user) else {
            return self.base.read_float64_param(user);
        };
        self.accessor_offset(Accessor::ReadFloat64, user.addr)?;
        // C `readFloat64` (drvModbusAsyn.cpp:982-983) uses a FIXED request
        // length of `min(4, modbusLength_)` registers.
        let regs = self.read_registers(Accessor::ReadFloat64, user.addr, 4)?;
        Ok(datatype::read_float(dt, &regs).map_err(to_asyn)?.0)
    }

    fn read_uint32_digital(&mut self, user: &AsynUser, mask: u32) -> AsynResult<u32> {
        // Non-data reason (e.g. ENABLE_HISTOGRAM) → cached parameter value;
        // see `read_int32` for the C parity reference.
        if self.accessor_type(user).is_none() {
            return self.base.read_uint32_digital_param(user, mask);
        }
        self.accessor_offset(Accessor::ReadUInt32Digital, user.addr)?;
        // C `readUInt32Digital` reads `min(1, modbusLength_)` words.
        let regs = self.read_registers(Accessor::ReadUInt32Digital, user.addr, 1)?;
        let raw = regs.first().copied().unwrap_or(0) as u32;
        Ok(if mask == 0 { raw } else { raw & mask })
    }

    /// C `readOctet` sets `*eomReason = ASYN_EOM_CNT` on every successful
    /// P_Data read (drvModbusAsyn.cpp:1480), and the poller octet callback
    /// passes `ASYN_EOM_CNT` too (:1921): a register-snapshot read is always
    /// a complete logical message, never a stream fragment. It moves the
    /// string or fails having moved none.
    fn read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
        self.read_string_octet(user, buf)
            .map(|n| (n, EomReason::CNT | EomReason::LEFT_IN_PORT))
            .into()
    }

    fn read_int32_array(&mut self, user: &AsynUser, buf: &mut [i32]) -> AsynResult<usize> {
        // Histogram parameters serve fixed-length diagnostic arrays.
        if user.reason == self.read_histogram_reason {
            let h = &self.engine.stats.histogram;
            let n = h.len().min(buf.len());
            for (slot, &v) in buf[..n].iter_mut().zip(h) {
                *slot = v as i32;
            }
            return Ok(n);
        }
        if user.reason == self.histogram_axis_reason {
            let bin = self.engine.stats.histogram_ms_per_bin.max(1) as i32;
            let n = crate::driver::HISTOGRAM_LENGTH.min(buf.len());
            for (i, slot) in buf[..n].iter_mut().enumerate() {
                *slot = i as i32 * bin;
            }
            return Ok(n);
        }
        // Otherwise a Modbus data array — one element per `register_count`.
        let dt = self.accessor_data_type(Accessor::ReadInt32Array, user)?;
        let rc = dt.register_count().max(1);
        // Absolute mode: C `readInt32Array` (drvModbusAsyn.cpp:1294-1295)
        // issues `doModbusIO(..., std::min((int)maxChans, modbusLength_))` —
        // it requests the smaller of the record's array length (`maxChans`,
        // i.e. `buf.len()`) and `modbusLength_` (`config.length`). It then
        // decodes elements from offset 0. (`readFloat64Array`,
        // drvModbusAsyn.cpp:1125-1126, uses the bare `modbusLength_` instead,
        // so `read_float64_array` differs deliberately.)
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        let count = buf.len().min(self.engine.config().length);
        let regs = self.read_registers(Accessor::ReadInt32Array, user.addr, count)?;
        let mut n = 0;
        while n < buf.len() && (n + 1) * rc <= regs.len() {
            buf[n] = datatype::read_int32(dt, &regs[n * rc..])
                .map_err(to_asyn)?
                .0;
            n += 1;
        }
        Ok(n)
    }

    fn read_float64_array(&mut self, user: &AsynUser, buf: &mut [f64]) -> AsynResult<usize> {
        // C `readFloat64Array` serves the diagnostic histogram arrays too
        // (drvModbusAsyn.cpp:1181-1191), exactly like `readInt32Array`
        // (:1350-1360) — an aai/waveform with FTVL=DOUBLE binding to
        // READ_HISTOGRAM / HISTOGRAM_TIME_AXIS must work, not just the LONG one.
        if user.reason == self.read_histogram_reason {
            let h = &self.engine.stats.histogram;
            let n = h.len().min(buf.len());
            for (slot, &v) in buf[..n].iter_mut().zip(h) {
                *slot = v as f64;
            }
            return Ok(n);
        }
        if user.reason == self.histogram_axis_reason {
            let bin = self.engine.stats.histogram_ms_per_bin.max(1) as f64;
            let n = crate::driver::HISTOGRAM_LENGTH.min(buf.len());
            for (i, slot) in buf[..n].iter_mut().enumerate() {
                *slot = i as f64 * bin;
            }
            return Ok(n);
        }
        let dt = self.accessor_data_type(Accessor::ReadFloat64Array, user)?;
        let rc = dt.register_count().max(1);
        // Absolute mode: per-record read at the wire address (see
        // `read_int32_array`).
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        let count = self.engine.config().length;
        let regs = self.read_registers(Accessor::ReadFloat64Array, user.addr, count)?;
        let mut n = 0;
        while n < buf.len() && (n + 1) * rc <= regs.len() {
            buf[n] = datatype::read_float(dt, &regs[n * rc..])
                .map_err(to_asyn)?
                .0;
            n += 1;
        }
        Ok(n)
    }

    fn write_int32_array(&mut self, user: &AsynUser, data: &[i32]) -> AsynResult<()> {
        let dt = self.accessor_data_type(Accessor::WriteInt32Array, user)?;
        self.accessor_function(Accessor::WriteInt32Array)?;
        // Reject a negative or out-of-range offset before it is cast to
        // `usize` in `flush_write` and wraps to a bogus wire address.
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        let absolute = self.is_absolute();
        let limit = self.engine.config().length;
        let rc = dt.register_count().max(1);
        let mut regs = Vec::new();
        // C `writeInt32Array` (drvModbusAsyn.cpp:1373-1417) converts inside
        // `for (i=0; i<maxChans && outIndex<modbusLength_; i++)`. The loop
        // guard `outIndex < modbusLength_` is tested at element start, so an
        // element is emitted whole (full `register_count` registers) only
        // while `outIndex < modbusLength_`; once `outIndex` reaches
        // `modbusLength_` the conversion stops, truncating the record array
        // on the wire. `outIndex` is initialized to `0` in absolute mode and
        // to the record's register `offset` in relative mode
        // (drvModbusAsyn.cpp:1388-1396) — so the clamp applies in BOTH modes.
        let mut out_index = if absolute { 0usize } else { user.addr as usize };
        for &v in data {
            if out_index >= limit {
                break;
            }
            regs.extend(datatype::write_int32(dt, v).map_err(to_asyn)?);
            out_index += rc;
        }
        self.flush_write_staged(user.addr, &regs)
    }

    fn write_float64_array(&mut self, user: &AsynUser, data: &[f64]) -> AsynResult<()> {
        let dt = self.accessor_data_type(Accessor::WriteFloat64Array, user)?;
        self.accessor_function(Accessor::WriteFloat64Array)?;
        // Reject a negative or out-of-range offset before it is cast to
        // `usize` in `flush_write` and wraps to a bogus wire address.
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        let absolute = self.is_absolute();
        let limit = self.engine.config().length;
        let rc = dt.register_count().max(1);
        let mut regs = Vec::new();
        // C `writeFloat64Array` (drvModbusAsyn.cpp:1203-1247) converts inside
        // `for (i=0; i<maxChans && outIndex<modbusLength_; i++)` — same
        // `outIndex < modbusLength_` cap as `writeInt32Array`; whole elements
        // only, truncated at `modbusLength_`. `outIndex` starts at `0` in
        // absolute mode and at the record's register `offset` in relative
        // mode (drvModbusAsyn.cpp:1218-1226), so the clamp applies in BOTH
        // modes.
        let mut out_index = if absolute { 0usize } else { user.addr as usize };
        for &v in data {
            if out_index >= limit {
                break;
            }
            regs.extend(datatype::write_float(dt, v).map_err(to_asyn)?);
            out_index += rc;
        }
        self.flush_write_staged(user.addr, &regs)
    }

    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        // Writing MODBUS_READ runs the poll cycle before the write completes.
        // C only signals the poller (drvModbusAsyn.cpp:790-793), so a read
        // right after the write still sees registers cached mid-move; in the
        // AMCI ang1 pair that made C retry a 1-step move. That is a C defect,
        // not copied: do not turn this back into a signal.
        if user.reason == self.read_reason {
            if DeliverKept::asked_by(user) {
                if self.fanout_pending.load(Ordering::Relaxed) {
                    self.fan_out_or_keep();
                }
                return Ok(());
            }
            // Nothing collects this status: the poller task holds a
            // `PortHandle` and has no caller of its own, exactly as C's
            // `readPoller` thread has none. So the cycle reports its own
            // faults here rather than returning them into a discard.
            let result = self.poll_cycle();
            if let Err(ref e) = result {
                self.base.trace_print(
                    TraceMask::ERROR,
                    format_args!(
                        "drvModbusAsyn::readPoller port {} poll cycle failed: {e}\n",
                        self.base.port_name
                    ),
                );
            }
            return result;
        }
        // HISTOGRAM_BIN_TIME sets the histogram bin width.
        if user.reason == self.histogram_bin_reason {
            // C `writeInt32` (drvModbusAsyn.cpp:794-803): set the bin width
            // (clamp <1 to 1), then erase the existing counts — the old counts
            // no longer map to the rebinned widths. (C also rebuilds the time
            // axis; here the axis is recomputed on demand in read_int32_array /
            // read_float64_array, so only the count erase is needed.)
            self.engine.stats.histogram_ms_per_bin = value.max(1) as u32;
            self.engine.stats.clear_histogram();
            return Ok(());
        }
        // Any other non-data reason is C's `asynPortDriver::writeInt32`
        // (drvModbusAsyn.cpp:805), whose callbacks also post the statistics.
        let Some(dt) = self.accessor_type(user) else {
            return self.base.write_int32_param(user, value);
        };
        self.accessor_offset(Accessor::WriteInt32, user.addr)?;
        self.accessor_function(Accessor::WriteInt32)?;
        let regs = datatype::write_int32(dt, value).map_err(to_asyn)?;
        self.write_scalar(user.addr, &regs, RegisterRun::SendAll)
    }

    fn write_int64(&mut self, user: &mut AsynUser, value: i64) -> AsynResult<()> {
        // C `writeInt64` hands a non-data reason to `asynPortDriver::writeInt64`
        // (drvModbusAsyn.cpp:951).
        let Some(dt) = self.accessor_type(user) else {
            return self.base.write_int64_param(user, value);
        };
        self.accessor_offset(Accessor::WriteInt64, user.addr)?;
        self.accessor_function(Accessor::WriteInt64)?;
        let regs = datatype::write_int64(dt, value).map_err(to_asyn)?;
        self.write_scalar(user.addr, &regs, RegisterRun::SendAll)
    }

    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        // POLL_DELAY retunes the read poller's period at runtime. C
        // `writeFloat64` (drvModbusAsyn.cpp:1094-1099) sets `pollDelay_` and
        // signals the poller event. The `ao` writes seconds; store the period
        // in milliseconds and wake the poller so the new period takes effect
        // immediately rather than after the current sleep. Checked before
        // `datatype_of`, which would otherwise reject this non-data reason.
        if user.reason == self.poll_delay_reason {
            // Stored as the `double` C keeps in `pollDelay_`, not as a
            // truncated millisecond count: the poller's own `> 0.0` test
            // (drvModbusAsyn.cpp:1631) is then the single place that decides
            // timed-wait vs block, and a sub-millisecond period cannot
            // masquerade as the block-until-signalled zero.
            self.poll_delay.store(value.to_bits(), Ordering::Relaxed);
            self.poll_wake.notify_one();
            return Ok(());
        }
        // C `writeFloat64` ignores any other non-data reason and returns
        // asynSuccess (drvModbusAsyn.cpp:1094-1101).
        let Some(dt) = self.accessor_type(user) else {
            return Ok(());
        };
        self.accessor_offset(Accessor::WriteFloat64, user.addr)?;
        self.accessor_function(Accessor::WriteFloat64)?;
        let regs = datatype::write_float(dt, value).map_err(to_asyn)?;
        self.write_scalar(user.addr, &regs, RegisterRun::StopAtFailure)
    }

    fn write_uint32_digital(
        &mut self,
        user: &mut AsynUser,
        value: u32,
        mask: u32,
    ) -> AsynResult<()> {
        // ENABLE_HISTOGRAM toggles read-time histogram accumulation.
        if user.reason == self.enable_histogram_reason {
            // C `writeUInt32Digital` (drvModbusAsyn.cpp:633-641): on an OFF→ON
            // transition, erase the existing counts before enabling so a
            // re-enable starts clean. A no-op when already enabled or on
            // disable.
            let enabling = value != 0;
            if enabling && !self.engine.stats.histogram_enabled {
                self.engine.stats.clear_histogram();
            }
            self.engine.stats.histogram_enabled = enabling;
            return Ok(());
        }
        // Any other non-data reason is C's `asynPortDriver::writeUInt32Digital`
        // (drvModbusAsyn.cpp:643).
        if self.accessor_type(user).is_none() {
            return self.base.write_uint32_digital_param(user, value, mask);
        }
        self.accessor_offset(Accessor::WriteUInt32Digital, user.addr)?;
        self.accessor_function(Accessor::WriteUInt32Digital)?;
        // C `writeUInt32Digital` (drvModbusAsyn.cpp:595-625): WRITE_SINGLE_COIL
        // writes the value directly, ignoring the mask; WRITE_SINGLE_REGISTER /
        // WRITE_MULTIPLE_REGISTERS read/modify/write the masked bits, but ONLY
        // when the mask is partial. A mask of 0 or 0xFFFF writes the value
        // directly with no readback. The readback is a fresh Modbus
        // READ_HOLDING_REGISTERS at `modbusAddress + readbackOffset_` (the Wago
        // readback offset), in both relative and absolute addressing.
        let function = self.engine.config().function;
        let merged =
            if function == ModbusFunctionCode::WriteSingleCoil || mask == 0 || mask == 0xFFFF {
                value
            } else {
                // modbusAddress: the wire address (offset in absolute mode,
                // start_address + offset in relative mode).
                let modbus_address = if self.is_absolute() {
                    user.addr
                } else {
                    i32::from(self.modbus_address(user.addr))
                };
                let readback =
                    (modbus_address + self.engine.config().readback_offset()).max(0) as u16;
                let response = self
                    .modbus_io(|e, t| {
                        e.do_modbus_io(
                            t,
                            ModbusFunctionCode::ReadHoldingRegisters,
                            readback,
                            &[],
                            1,
                        )
                    })
                    .map_err(to_asyn)?;
                let current = match response {
                    ModbusIoResponse::Data(regs) => u32::from(regs.first().copied().unwrap_or(0)),
                    // Exception 05 copies nothing into C's readback
                    // destination, which is the local `epicsUInt16 data =
                    // value` (drvModbusAsyn.cpp:578, :2231-2237) — so the
                    // read/modify/write merges the record's own value with
                    // itself, instead of merging against a zero word that was
                    // never read.
                    ModbusIoResponse::Acknowledged => value & 0xFFFF,
                };
                // data |= (value & mask); data &= (value | ~mask)
                (current & !mask) | (value & mask)
            };
        self.flush_write(user.addr, &[merged as u16])?;
        Ok(())
    }

    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        let dt = self.accessor_data_type(Accessor::WriteOctet, user)?;
        self.accessor_function(Accessor::WriteOctet)?;
        self.engine.check_offset(user.addr).map_err(to_asyn)?;
        // Word budget for the string. In relative mode the string shares the
        // polled buffer, so it is bounded by the registers above `addr`. In
        // absolute mode `addr` is the wire address (unrelated to the buffer);
        // the string is bounded by the whole `config.length` scratch budget,
        // matching C `writeOctet`'s use of the full `data_` buffer.
        let budget = if self.is_absolute() {
            self.engine.config().length
        } else {
            self.engine.config().length - user.addr as usize
        };
        // C `writeOctet` (drvModbusAsyn.cpp:1519-1531): a Z string's zero goes
        // to the device inside the `=N`, and is not among the characters
        // reported back.
        let len = ModbusDrvUser::string_len(user.drv_user.as_ref());
        let zero = dt.is_zero_terminated_string();
        let text = &data[..data.len().min(len.saturating_sub(zero as usize))];
        let mut bytes = text.to_vec();
        if zero && len > 0 {
            bytes.push(0);
        }
        let (regs, consumed) = datatype::write_string(dt, &bytes, budget).map_err(to_asyn)?;
        self.flush_write_staged(user.addr, &regs)?;
        Ok(consumed.min(text.len()))
    }
}

// ---------------------------------------------------------------------------
// iocsh commands
// ---------------------------------------------------------------------------

/// The settings declared by `modbusInterposeConfig` for one octet port: the
/// Modbus link type, the I/O timeout, and the pre-write delay. C stores these
/// on the interpose `modbusPvt` (`modbusInterpose.c:83-85`).
#[derive(Clone, Copy)]
struct InterposeSettings {
    link: LinkType,
    /// Applied to each transport read/write (C `pasynUser->timeout`,
    /// `modbusInterpose.c:248/337`); `READ_TIMEOUT` when unset (C `DEFAULT_TIMEOUT`).
    timeout: Duration,
    /// Slept before each frame write (C `epicsThreadSleep(writeDelay)`,
    /// `modbusInterpose.c:246`); zero disables it.
    write_delay: Duration,
}

impl Default for InterposeSettings {
    fn default() -> Self {
        Self {
            link: LinkType::Tcp,
            timeout: crate::driver::READ_TIMEOUT,
            write_delay: Duration::ZERO,
        }
    }
}

/// The MBAP transaction-ID counters, one per octet port — the ownership C
/// gets for free by hanging `transactionId` off the interpose `modbusPvt`
/// (`modbusInterpose.c:91`). Entries are never removed: an octet port outlives
/// every Modbus port configured on it.
static OCTET_TXIDS: Mutex<Option<HashMap<String, TransactionIdCounter>>> = Mutex::new(None);

/// The counter for `octet_port`, creating it on first use.
fn octet_transaction_counter(octet_port: &str) -> TransactionIdCounter {
    OCTET_TXIDS
        .lock()
        .unwrap()
        .get_or_insert_with(HashMap::new)
        .entry(octet_port.to_string())
        .or_default()
        .clone()
}

/// Interpose settings declared by `modbusInterposeConfig`, keyed by octet port
/// name, consumed by `drvModbusAsynConfigure`.
static PENDING_LINKS: Mutex<Option<HashMap<String, InterposeSettings>>> = Mutex::new(None);

fn record_interpose(octet_port: &str, settings: InterposeSettings) {
    let mut g = PENDING_LINKS.lock().unwrap();
    g.get_or_insert_with(HashMap::new)
        .insert(octet_port.to_string(), settings);
}

fn take_interpose(octet_port: &str) -> InterposeSettings {
    PENDING_LINKS
        .lock()
        .unwrap()
        .as_ref()
        .and_then(|m| m.get(octet_port).copied())
        .unwrap_or_default()
}

/// `modbusInterposeConfig portName linkType timeoutMsec writeDelayMsec` — port
/// of the C `modbusInterposeConfig`. Here it only records the link type for
/// the octet port; framing itself is done by [`ModbusEngine`].
pub fn modbus_interpose_config_command() -> CommandDef {
    CommandDef::new(
        "modbusInterposeConfig",
        vec![
            ArgDesc {
                name: "portName",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "linkType",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "timeoutMsec",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "writeDelayMsec",
                arg_type: ArgType::Int,
            },
        ],
        "modbusInterposeConfig portName linkType timeoutMsec writeDelayMsec",
        |args: &[ArgValue], _ctx: &CommandContext| -> CommandResult {
            let (port, settings) = parse_interpose_args(args)?;
            record_interpose(&port, settings);
            Ok(CommandOutcome::Continue)
        },
    )
}

/// Parse the `modbusInterposeConfig portName linkType timeoutMsec
/// writeDelayMsec` arguments into the octet port name and its
/// [`InterposeSettings`]. Mirrors C `modbusInterposeConfig`
/// (modbusInterpose.c:134-136): the timeout is `timeoutMsec/1000`, falling
/// back to `DEFAULT_TIMEOUT` (2 s = `READ_TIMEOUT`) when 0/unset; the write
/// delay is `writeDelayMsec/1000`, zero when 0/unset.
fn parse_interpose_args(args: &[ArgValue]) -> Result<(String, InterposeSettings), String> {
    let port = match sval(args, 0) {
        Some(s) => s.to_str()?.to_owned(),
        None => return Err("portName required".into()),
    };
    let link = ival(args, 1);
    let link =
        LinkType::from_i32(link as i32).ok_or_else(|| format!("invalid link type {link}"))?;
    let timeout = match ival(args, 2) {
        v if v > 0 => Duration::from_millis(v as u64),
        _ => crate::driver::READ_TIMEOUT,
    };
    let write_delay = match ival(args, 3) {
        v if v > 0 => Duration::from_millis(v as u64),
        _ => Duration::ZERO,
    };
    Ok((
        port,
        InterposeSettings {
            link,
            timeout,
            write_delay,
        },
    ))
}

/// `drvModbusAsynConfigure portName octetPortName slave function startAddr
/// length dataType pollMsec plcType` — port of the C `drvModbusAsynConfigure`.
pub fn drv_modbus_asyn_configure_command(
    handle: epics_base_rs::runtime::task::RuntimeHandle,
) -> CommandDef {
    CommandDef::new(
        "drvModbusAsynConfigure",
        vec![
            ArgDesc {
                name: "portName",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "octetPortName",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "modbusSlave",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "modbusFunction",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "modbusStartAddress",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "modbusLength",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "dataType",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "pollMsec",
                arg_type: ArgType::Int,
            },
            ArgDesc {
                name: "plcType",
                arg_type: ArgType::String,
            },
        ],
        "drvModbusAsynConfigure portName octetPort slave function startAddr length dataType pollMsec plcType",
        ModbusConfigHandler { handle },
    )
}

struct ModbusConfigHandler {
    handle: epics_base_rs::runtime::task::RuntimeHandle,
}

/// `drvModbusAsynConfigure`'s arguments as C hands them to the constructor.
#[derive(Debug)]
struct ConfigureArgs {
    port_name: String,
    octet_port: String,
    slave: i32,
    function: i32,
    start_address: i32,
    length: i32,
    data_type: ModbusDataType,
    poll_msec: i32,
    plc_type: String,
}

/// Parse the `drvModbusAsynConfigure` positional arguments. The data type may
/// be given as a name (`INT32_LE`) or a numeric `modbusDataType_t` index; it is
/// the one argument C resolves before the constructor registers the port
/// (drvModbusAsyn.cpp:3117-3133), so the one refusal here frees the name.
fn parse_configure_args(args: &[ArgValue]) -> Result<ConfigureArgs, String> {
    let s = |i: usize| match sval(args, i) {
        Some(v) => v.to_str().map(str::to_owned),
        None => Err(format!("argument {i} must be a string")),
    };
    let n = |i: usize| ival(args, i) as i32;
    let dt_str = s(6)?;
    // drvModbusAsyn.cpp:3120 `atoi`. C hands an index past the table to the
    // constructor unchecked, which later reads `modbusDataTypes[]` out of
    // bounds; that defect is not copied.
    let data_type = if dt_str.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        ModbusDataType::from_i32(c_parse::atoi(&dt_str))
            .ok_or_else(|| format!("invalid data type index '{dt_str}'"))?
    } else {
        ModbusDataType::from_type_string(&dt_str)
            .ok_or_else(|| format!("unknown data type '{dt_str}'"))?
    };
    Ok(ConfigureArgs {
        port_name: s(0)?,
        octet_port: s(1)?,
        slave: n(2),
        function: n(3),
        start_address: n(4),
        length: n(5),
        data_type,
        poll_msec: n(7),
        plc_type: s(8).unwrap_or_default(),
    })
}

impl ConfigureArgs {
    /// The constructor's checks after `registerPort` (drvModbusAsyn.cpp:259-280);
    /// a refusal is the `ASYN_TRACE_ERROR` line C prints before it returns.
    fn config(&self) -> Result<ModbusConfig, String> {
        let port = &self.port_name;
        let function = ModbusFunctionCode::from_i32(self.function).ok_or_else(|| {
            format!(
                "drvModbusAsyn::drvModbusAsyn port {port} unsupported Modbus function {}",
                self.function
            )
        })?;
        if self.length <= 0 {
            return Err(format!(
                "drvModbusAsyn::drvModbusAsyn, port {port} memory length<=0"
            ));
        }
        let max = function.max_length();
        if self.length as usize > max {
            return Err(format!(
                "drvModbusAsyn::drvModbusAsyn, port {port} memory length={} too large, max={max}",
                self.length
            ));
        }
        Ok(ModbusConfig {
            slave: self.slave as u8,
            function,
            start_address: self.start_address,
            length: self.length as usize,
            data_type: self.data_type,
            poll_delay: Duration::from_millis(self.poll_msec.max(0) as u64),
            plc_type: self.plc_type.clone(),
        })
    }
}

/// Build `driver`'s runtime under `claim` and publish it to `ctx`'s database.
fn start_port<D: PortDriver>(
    claim: asyn_rs::registry::PortClaim,
    driver: D,
    ctx: &CommandContext,
) -> Result<
    (
        asyn_rs::runtime::PortRuntimeHandle,
        asyn_rs::port_handle::PortHandle,
    ),
    CommandOutcome,
> {
    let port_name = claim.name().to_string();
    // A port whose actor thread the OS refused is not a port: dropping the
    // claim frees the name. Same end state as C by a different route — a
    // failed `registerPort` throws out of the constructor
    // (asynPortDriver.cpp:4036-4040), iocsh catches it
    // (iocsh.cpp:1269-1279) and st.cmd continues with the port missing.
    // Both failures below report as that throw.
    let Ok((runtime, _jh)) = create_port_runtime(&claim, driver, RuntimeConfig::default()) else {
        return Err(
            ctx.cxx_error(asyn_rs::manager::report_port_driver_register_failure(
                &port_name,
            )),
        );
    };
    let port_handle = runtime.port_handle().clone();
    // Owned by the database this command's IOC runs, so its seed waits
    // for that database's open.
    let owner = ctx.db().scan_control().interrupt_gate();
    if claim.publish(port_handle.clone(), owner).is_err() {
        // Nothing published this port, so ask the actor to stop.
        runtime.shutdown();
        return Err(
            ctx.cxx_error(asyn_rs::manager::report_port_driver_register_failure(
                &port_name,
            )),
        );
    }
    Ok((runtime, port_handle))
}

impl CommandHandler for ModbusConfigHandler {
    fn call(&self, args: &[ArgValue], ctx: &CommandContext) -> CommandResult {
        let args = parse_configure_args(args).map_err(|e| e.to_string())?;
        let ConfigureArgs {
            port_name,
            octet_port,
            ..
        } = &args;
        // `drvModbusAsyn` is an `asynPortDriver` subclass (drvModbusAsyn.h:123):
        // its base registers the port before the body builds anything.
        let claim = match asyn_rs::manager::claim_port_driver(port_name) {
            Ok(claim) => claim,
            Err(e) => return Ok(ctx.cxx_error(e)),
        };
        let interpose = take_interpose(octet_port);
        let link = interpose.link;

        // The body's refusals come after registration, so C keeps the port
        // with `initialized_` false and Configure still returns asynSuccess
        // (drvModbusAsyn.cpp:3134-3140).
        let built = args.config().and_then(|config| {
            let refused = |iface: &str| {
                format!(
                    "drvModbusAsyn::drvModbusAsyn port {port_name} can't connect to {iface} on Octet server {octet_port}."
                )
            };
            let (sync, octet) = SyncIOHandle::connect_port(
                octet_port,
                0,
                interpose.timeout,
                InterfaceType::Octet,
            );
            octet.map_err(|_| refused("asynOctet"))?;
            SyncIOHandle::connect_port(octet_port, 0, interpose.timeout, InterfaceType::Common)
                .1
                .map_err(|_| refused("asynCommon"))?;
            Ok((config, sync))
        });
        let (config, sync) = match built {
            Ok(built) => built,
            Err(line) => {
                let half = ModbusHalfBuilt::new(port_name).map_err(|e| e.to_string())?;
                let (_runtime, port_handle) = match start_port(claim, half, ctx) {
                    Ok(started) => started,
                    Err(outcome) => return Ok(outcome),
                };
                let _ = port_handle.with_driver_blocking(move |d: &mut ModbusHalfBuilt| {
                    d.base
                        .trace_print(TraceMask::ERROR, format_args!("{line}\n"))
                });
                return Ok(CommandOutcome::Continue);
            }
        };
        // The read poller is started only for a relative-addressing read port.
        // An absolute-addressing port has no poller (drvModbusAsyn.cpp:267,
        // `if (absoluteAddressing_) needReadThread = 0;`) — each record reads
        // its own wire address on access.
        let needs_poller = config.function.is_read() && !config.absolute_addressing();

        // The configured timeout (C `modbusInterposeConfig timeoutMsec`) drives
        // both the underlying read and write; the write delay is applied by the
        // transport before each frame write (R53).
        let transport = Box::new(SyncIoTransport::with_write_delay(
            sync,
            interpose.write_delay,
            link,
        ));

        // C's transaction-ID counter lives on the interpose `modbusPvt`, one
        // per octet port (`modbusInterpose.c:91`), so every Modbus port on
        // this octet port draws from the same sequence and their concurrent
        // requests stay distinguishable.
        let driver = ModbusPortDriver::with_transaction_counter(
            port_name,
            config,
            link,
            transport,
            octet_transaction_counter(octet_port),
        )
        .map_err(|e| e.to_string())?;
        let read_reason = driver.read_reason;
        // Cloned before the driver moves into the runtime: the poller reads the
        // live period from the shared atomic each cycle and the wake lets a
        // POLL_DELAY write interrupt the current sleep (R46). `poll_backoff` is
        // the poll cycle's request for C's persistent-error sleep.
        let poll_delay = driver.poll_delay.clone();
        let poll_wake = driver.poll_wake.clone();
        let poll_backoff = driver.poll_backoff.clone();
        let fanout_pending = driver.fanout_pending.clone();

        let (runtime, port_handle) = match start_port(claim, driver, ctx) {
            Ok(started) => started,
            Err(outcome) => return Ok(outcome),
        };
        // The registry above holds a live `PortHandle` for this port, which is
        // what keeps its actor alive; the `PortRuntimeHandle` may drop here.
        drop(runtime);

        // Spawn the read poller — periodically triggers a poll cycle by
        // writing the MODBUS_READ parameter. Port of the `readPoller` thread.
        // C creates it on `needReadThread` alone (drvModbusAsyn.cpp:319-332),
        // with no poll-delay term: a `pollMsec=0` port parks the thread on
        // `epicsEventWait` and a later `P_PollDelay` write signals it awake
        // (:1093-1099, "it might ... not be polling at all"). Gating the spawn
        // on the initial delay would leave that signal with no receiver, so
        // the port could never be started.
        if needs_poller {
            self.handle.spawn(read_poller(
                port_handle.clone(),
                read_reason,
                poll_delay,
                poll_wake,
                poll_backoff,
                fanout_pending,
            ));
        }

        Ok(CommandOutcome::Continue)
    }
}

/// C's persistent-I/O-error sleep (`epicsThreadSleep(1.0)`,
/// drvModbusAsyn.cpp:1649): once a poll has failed twice in a row the poller
/// stops hammering the unreachable slave at the poll period and retries once a
/// second until it answers.
const POLL_ERROR_BACKOFF: Duration = Duration::from_secs(1);

/// C's `interruptAccept` re-check period in `readPoller`
/// (`epicsThreadSleep(0.1)`, drvModbusAsyn.cpp:1665).
const INTERRUPT_ACCEPT_RECHECK: Duration = Duration::from_millis(100);

/// How long the poller waits for a period of `secs`, or `None` for C's
/// block-until-signalled mode.
///
/// C's whole rule is `pollDelay_ > 0.0` (drvModbusAsyn.cpp:1631), which zero,
/// any negative value and NaN all fail.
fn poll_period(secs: f64) -> Option<Duration> {
    (secs > 0.0).then(|| epics_base_rs::runtime::time::duration_from_secs(secs))
}

/// The read-poller task — port of the C `readPoller` thread's loop control
/// (drvModbusAsyn.cpp:1627-1935). It waits the live poll period, then triggers
/// one poll cycle by writing the `MODBUS_READ` parameter (C signals
/// `readPollerEventId_`; here the write runs the cycle inside the port actor).
///
/// The loop exits on exactly one condition: the port actor is gone — the Rust
/// equivalent of C's `if (modbusExiting_) break;` (:1637). A Modbus I/O error is
/// **not** an exit condition and never has been in C: the poll cycle delivers it
/// to the records as an alarm status and the poller keeps going, so an outage
/// alarms the records and a recovered link brings them back with no IOC restart.
/// The cycle asks for the 1.0 s backoff (`poll_backoff`) once the error is
/// persistent, exactly as C sleeps before its next `doModbusIO`.
async fn read_poller(
    handle: asyn_rs::port_handle::PortHandle,
    read_reason: usize,
    poll_delay: Arc<AtomicU64>,
    poll_wake: Arc<Notify>,
    poll_backoff: Arc<AtomicBool>,
    fanout_pending: Arc<AtomicBool>,
) {
    loop {
        // Read the live period each cycle so a runtime POLL_DELAY write retunes
        // it. A wake (POLL_DELAY changed) ends the wait early — C signals
        // readPollerEventId_ and re-waits with the new pollDelay_ — then we
        // re-read the period.
        // C `readPoller` (drvModbusAsyn.cpp:1631-1635): a positive delay is a
        // timed wait, anything else blocks until the poller is signalled. A
        // zero-delay port is C's on-demand mode, not a max-rate loop.
        match poll_period(f64::from_bits(poll_delay.load(Ordering::Relaxed))) {
            Some(period) => {
                let _ = epics_base_rs::runtime::task::timeout(period, poll_wake.notified()).await;
            }
            None => poll_wake.notified().await,
        }
        if handle.is_closed() {
            break;
        }
        // C re-reads `interruptAccept` every 0.1 s (drvModbusAsyn.cpp:1665).
        if fanout_pending.load(Ordering::Relaxed) {
            while !handle.interrupts().accepting() && !handle.is_closed() {
                tokio::time::sleep(INTERRUPT_ACCEPT_RECHECK).await;
            }
            let _ = handle
                .submit_async(
                    RequestOp::Int32Write { value: 1 },
                    DeliverKept::user(read_reason),
                )
                .await;
            continue;
        }
        // The cycle's own I/O status reaches the records as their callback
        // status; an `Err` here is an internal fault, and the driver has
        // already printed it at ASYN_TRACE_ERROR from inside the cycle
        // (`write_int32`, the `read_reason` arm) — this task holds a handle,
        // not the port, so it has no trace of its own to write to and
        // nothing to add. C's `readPoller` likewise returns its status to
        // nobody and prints where the fault happens.
        let _ = handle.write_int32(read_reason, 0, 1).await;
        if poll_backoff.swap(false, Ordering::Relaxed) {
            tokio::time::sleep(POLL_ERROR_BACKOFF).await;
        }
    }
}

/// Register the Modbus `iocsh` commands on an `IocApplication`.
///
/// The underlying octet port is created with `asyn-rs`'s own
/// `drvAsynIPPortConfigure` (registered via
/// `asyn_rs::iocsh::register_asyn_commands`) — call that as well.
pub fn register_modbus_commands(
    app: epics_ca_rs::server::ioc_app::IocApplication,
    handle: epics_base_rs::runtime::task::RuntimeHandle,
) -> epics_ca_rs::server::ioc_app::IocApplication {
    app.register_startup_command(modbus_interpose_config_command())
        .register_startup_command(drv_modbus_asyn_configure_command(handle))
}

#[cfg(test)]
mod tests {
    use super::*;
    use asyn_rs::runtime::port::create_port_runtime_unclaimed;

    fn args(v: Vec<ArgValue>) -> Vec<ArgValue> {
        v
    }

    /// A transport that never produces traffic — sufficient for tests that
    /// exercise the offset-checking paths, which fail before any I/O.
    struct NullTransport;

    impl OctetTransport for NullTransport {
        fn write_frame(&mut self, _data: &[u8]) -> crate::error::ModbusResult<()> {
            Ok(())
        }
        fn read_frame(
            &mut self,
            _expected: usize,
            _timeout: Duration,
        ) -> crate::error::ModbusResult<Vec<u8>> {
            Err(ModbusError::Timeout)
        }
    }

    /// A transport that replays a queue of canned response frames — lets a
    /// test drive `poll_cycle` through a successful engine poll. Every written
    /// frame is appended to `written`, a shared buffer the test can inspect
    /// after the driver call to assert the on-wire request shape.
    type WriteLog = std::sync::Arc<std::sync::Mutex<Vec<Vec<u8>>>>;

    struct ReplayTransport {
        responses: std::collections::VecDeque<crate::error::ModbusResult<Vec<u8>>>,
        written: WriteLog,
    }

    /// A driver built by hand reads `interruptAccept` open, as one past
    /// `iocInit` does; a test of the closed gate replaces the manager.
    fn test_driver(
        port_name: &str,
        config: ModbusConfig,
        link_type: LinkType,
        transport: Box<dyn OctetTransport>,
    ) -> AsynResult<ModbusPortDriver> {
        let mut driver = ModbusPortDriver::new(port_name, config, link_type, transport)?;
        driver
            .base
            .own_interrupts(epics_base_rs::runtime::interrupt_accept::InterruptGate::opened());
        Ok(driver)
    }

    impl ReplayTransport {
        fn new(responses: Vec<crate::error::ModbusResult<Vec<u8>>>) -> Self {
            Self {
                responses: responses.into_iter().collect(),
                written: std::sync::Arc::new(std::sync::Mutex::new(Vec::new())),
            }
        }

        /// A handle onto the shared write log, cloned before the transport is
        /// moved into the driver so the test can read it back afterwards.
        fn written_handle(&self) -> WriteLog {
            std::sync::Arc::clone(&self.written)
        }
    }

    impl OctetTransport for ReplayTransport {
        fn write_frame(&mut self, data: &[u8]) -> crate::error::ModbusResult<()> {
            self.written.lock().unwrap().push(data.to_vec());
            Ok(())
        }
        fn read_frame(
            &mut self,
            _expected: usize,
            _timeout: Duration,
        ) -> crate::error::ModbusResult<Vec<u8>> {
            self.responses
                .pop_front()
                .unwrap_or(Err(ModbusError::Timeout))
        }
    }

    /// An octet port that keeps whatever the wire delivered in an input
    /// buffer until somebody reads it — the state a Modbus link is left in
    /// when a reply arrives later than the transaction that asked for it.
    struct BufferedOctetPort {
        base: PortDriverBase,
        /// Bytes waiting to be read, oldest first.
        pending: Arc<Mutex<std::collections::VecDeque<Vec<u8>>>>,
        /// One canned reply per write, delivered into `pending` as the
        /// request goes out.
        replies: std::collections::VecDeque<Vec<u8>>,
        /// Every request frame this port was asked to send.
        written: WriteLog,
    }

    impl PortDriver for BufferedOctetPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_flush(&mut self, _user: &mut AsynUser) -> AsynResult<()> {
            self.pending.lock().unwrap().clear();
            Ok(())
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            self.written.lock().unwrap().push(data.to_vec());
            if let Some(reply) = self.replies.pop_front() {
                self.pending.lock().unwrap().push_back(reply);
            }
            Ok(data.len())
        }
        fn io_read_octet(
            &mut self,
            _user: &AsynUser,
            buf: &mut [u8],
        ) -> asyn_rs::interpose::OctetReadResult {
            let frame = self.pending.lock().unwrap().pop_front().unwrap_or_default();
            let n = frame.len().min(buf.len());
            buf[..n].copy_from_slice(&frame[..n]);
            asyn_rs::interpose::OctetReadResult::ok(n, asyn_rs::interpose::EomReason::empty())
        }
    }

    /// Finding 2: the transaction-ID counter is owned by the OCTET port, so
    /// every Modbus port configured on it draws from one sequence. C gets this
    /// by hanging `transactionId` off the interpose `modbusPvt`
    /// (`modbusInterpose.c:91`), which exists once per octet port; with a
    /// counter per Modbus port both stamp 1 on their first request and the
    /// MBAP check at `driver.rs` can no longer tell one port's reply from the
    /// other's.
    #[test]
    fn one_transaction_id_sequence_per_octet_port() {
        let coils = octet_transaction_counter("MB_TXID_SHARED");
        let holding = octet_transaction_counter("MB_TXID_SHARED");
        let other = octet_transaction_counter("MB_TXID_OTHER");
        let mut coils =
            crate::interpose::ModbusFramer::with_transaction_counter(LinkType::Tcp, coils);
        let mut holding =
            crate::interpose::ModbusFramer::with_transaction_counter(LinkType::Tcp, holding);
        let mut other =
            crate::interpose::ModbusFramer::with_transaction_counter(LinkType::Tcp, other);
        let a = coils.frame_request(&[0x01, 0x01]).unwrap().transaction_id;
        let b = holding.frame_request(&[0x01, 0x03]).unwrap().transaction_id;
        assert_ne!(a, b, "two ports on one octet port must not reuse an ID");
        assert_eq!((a, b), (Some(1), Some(2)));
        // A different octet port is a different sequence, as in C.
        assert_eq!(
            other.frame_request(&[0x01, 0x03]).unwrap().transaction_id,
            Some(1)
        );
    }

    /// An octet port that tags every reply with the request that asked for it,
    /// and records the order the port actually served its ops in.
    ///
    /// The tag is the request's first byte. `io_read_octet` answers with the
    /// tag of the most recent write, which is what makes a non-atomic
    /// write-then-read observable: interleave two clients and one of them
    /// reads the other's reply.
    struct TaggedOctetPort {
        base: PortDriverBase,
        shared: Arc<std::sync::Mutex<TagLog>>,
    }

    #[derive(Default)]
    struct TagLog {
        ops: Vec<(u8, &'static str)>,
        last_written: u8,
    }

    impl PortDriver for TaggedOctetPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            let tag = data[0];
            let mut g = self.shared.lock().unwrap();
            g.last_written = tag;
            g.ops.push((tag, "write"));
            Ok(data.len())
        }
        fn io_read_octet(
            &mut self,
            _user: &AsynUser,
            buf: &mut [u8],
        ) -> asyn_rs::interpose::OctetReadResult {
            let mut g = self.shared.lock().unwrap();
            let tag = g.last_written;
            g.ops.push((tag, "read"));
            buf[0] = tag;
            asyn_rs::interpose::OctetReadResult::ok(1, asyn_rs::interpose::EomReason::empty())
        }
    }

    /// Finding 1, rewritten against the real transport: `SyncIoTransport`'s
    /// `write_read` must keep the request and its reply in one port-actor op
    /// (C `asynOctetSyncIO.c:231-276`, the `queueLockPort` bracket), so a
    /// second Modbus port sharing the octet port cannot be served between the
    /// halves and consume this one's reply.
    ///
    /// The old version of this test asserted `calls == ["write_read"]` on an
    /// in-crate mock, which pins the shape of the fix rather than its effect:
    /// it passes for any implementation that merely *names* `write_read`, and
    /// it would keep passing if the override were dropped for a plain
    /// write-then-read on the same handle. This one runs two clients against
    /// one real port actor and asserts what the lock is for.
    #[test]
    fn a_write_read_exchange_is_atomic_against_a_second_port_on_the_same_octet_handle() {
        const EXCHANGES: usize = 200;

        let shared = Arc::new(std::sync::Mutex::new(TagLog::default()));
        let (runtime, _jh) = create_port_runtime_unclaimed(
            TaggedOctetPort {
                base: PortDriverBase::new(
                    "MB_OCTET_TAGGED",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                shared: Arc::clone(&shared),
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");

        // Two clients of the SAME octet port, exactly as two drvModbusAsyn
        // ports configured on one drvAsynIPPort would be.
        let clients: Vec<_> = [0xA0u8, 0xB0u8]
            .into_iter()
            .map(|tag| {
                let mut transport = SyncIoTransport::new(
                    SyncIOHandle::from_handle(
                        runtime.port_handle().clone(),
                        0,
                        crate::driver::READ_TIMEOUT,
                        InterfaceType::Octet,
                    )
                    .unwrap(),
                    LinkType::Rtu,
                );
                std::thread::spawn(move || {
                    for i in 0..EXCHANGES {
                        let req = [tag, i as u8];
                        let reply = transport
                            // The port hands back one byte per read, so one
                            // byte is this reply's whole on-wire length.
                            .write_read(&req, 1, crate::driver::READ_TIMEOUT)
                            .expect("the exchange must complete");
                        assert_eq!(
                            reply[0], tag,
                            "client {tag:#04x} was served the other client's reply"
                        );
                    }
                })
            })
            .collect();
        for c in clients {
            c.join().expect("neither client may fail its own exchange");
        }

        // The port's own view: every write is answered before the next one is
        // accepted. Two writes in a row means the actor served a second
        // client's request inside this one's exchange.
        let g = shared.lock().unwrap();
        assert_eq!(g.ops.len(), 2 * 2 * EXCHANGES, "every op must be recorded");
        for pair in g.ops.windows(2) {
            assert!(
                !(pair[0].1 == "write" && pair[1].1 == "write"),
                "a second request was accepted before {:#04x}'s reply was read: {:?}",
                pair[0].0,
                pair
            );
        }
    }

    /// An octet port shared with another client: every call of the Modbus
    /// exchange finds one more request of that client in the queue. Reads take
    /// `replies` in turn, `None` being a read that times out.
    struct SharedOctetPort {
        base: PortDriverBase,
        port: Arc<std::sync::OnceLock<asyn_rs::port_handle::PortHandle>>,
        replies: std::vec::IntoIter<Option<Vec<u8>>>,
        log: Arc<std::sync::Mutex<Vec<&'static str>>>,
    }

    const OTHER: &[u8] = b"other client";

    impl SharedOctetPort {
        fn call(&self, what: &'static str) {
            self.log.lock().unwrap().push(what);
            let request = asyn_rs::request::RequestOp::OctetWrite {
                data: OTHER.to_vec(),
            };
            let port = self.port.get().expect("set before the exchange");
            port.try_submit(request, AsynUser::new(0).with_addr(0))
                .expect("the queue has room");
        }
    }

    impl PortDriver for SharedOctetPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_flush(&mut self, _user: &mut AsynUser) -> AsynResult<()> {
            self.call("flush");
            Ok(())
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            if data == OTHER {
                self.log.lock().unwrap().push("other");
            } else {
                self.call("write");
            }
            Ok(data.len())
        }
        fn io_read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
            self.call("read");
            match self.replies.next().flatten() {
                Some(bytes) => {
                    buf[..bytes.len()].copy_from_slice(&bytes);
                    OctetReadResult::ok(bytes.len(), EomReason::empty())
                }
                None => OctetReadResult::failed(AsynError::Status {
                    status: AsynStatus::Timeout,
                    message: "no reply".into(),
                }),
            }
        }
    }

    /// C holds the octet port from the flush to the last read
    /// (modbusInterpose.c:346-369 runs inside asynOctetSyncIO.c:231-276): a
    /// reply in two parts, one behind an old transaction ID's and one after a
    /// UDP resend each come with no other client served in between.
    #[test]
    fn an_exchange_of_several_port_calls_lets_no_other_client_between_them() {
        let reply = holding_reply(1, 2);
        let old = holding_reply(0, 2);
        let (head, tail) = reply.split_at(9);
        let cases = [
            (
                "split",
                LinkType::Tcp,
                vec![Some(head.to_vec()), Some(tail.to_vec())],
                &["flush", "write", "read", "read"][..],
            ),
            (
                "old_id",
                LinkType::Tcp,
                vec![Some(old), Some(reply.clone())],
                &["flush", "write", "read", "read"],
            ),
            (
                "resend",
                LinkType::Udp,
                vec![None, Some(reply.clone())],
                &["flush", "write", "read", "write", "read"],
            ),
        ];
        for (case, link, replies, own) in cases {
            let log = Arc::<std::sync::Mutex<Vec<&'static str>>>::default();
            let port = Arc::new(std::sync::OnceLock::new());
            let (runtime, _jh) = create_port_runtime_unclaimed(
                SharedOctetPort {
                    base: PortDriverBase::new(
                        &format!("MB_SHARED_{case}"),
                        1,
                        PortFlags {
                            can_block: true,
                            ..PortFlags::default()
                        },
                        InterfaceMask::OCTET,
                        InterfaceMask::NONE,
                    ),
                    port: Arc::clone(&port),
                    replies: replies.into_iter(),
                    log: Arc::clone(&log),
                },
                RuntimeConfig::default(),
            )
            .expect("port runtime must start");
            assert!(port.set(runtime.port_handle().clone()).is_ok());
            let handle = SyncIOHandle::from_handle(
                runtime.port_handle().clone(),
                0,
                crate::driver::READ_TIMEOUT,
                InterfaceType::Octet,
            )
            .unwrap();
            let mut driver = test_driver(
                &format!("MB_HELD_{case}"),
                test_config(0, 2),
                link,
                Box::new(SyncIoTransport::new(handle, link)),
            )
            .unwrap();

            driver.poll_cycle().expect("the cycle must complete");
            assert_eq!(driver.io_status, AsynStatus::Success, "{case}");
            assert_eq!(log.lock().unwrap()[..own.len()], *own, "{case}");
            runtime.shutdown();
        }
    }

    /// C's `writeRead` ends where the port refuses its lock
    /// (asynOctetSyncIO.c:245-248): nothing is sent, a UDP link does not
    /// resend, and the port's own status and message are the failure.
    #[test]
    fn a_refused_port_lock_ends_the_exchange() {
        let log = Arc::<std::sync::Mutex<Vec<&'static str>>>::default();
        let (runtime, _jh) = create_port_runtime_unclaimed(
            SharedOctetPort {
                base: PortDriverBase::new(
                    "MB_UNLOCKABLE",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                port: Arc::default(),
                replies: Vec::new().into_iter(),
                log: Arc::clone(&log),
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        let port = runtime.port_handle().clone();
        port.submit_blocking(
            asyn_rs::request::RequestOp::SetEnable { yes: false },
            AsynUser::default(),
        )
        .unwrap();
        let handle =
            SyncIOHandle::from_handle(port, 0, crate::driver::READ_TIMEOUT, InterfaceType::Octet)
                .unwrap();
        let mut transport = SyncIoTransport::new(handle, LinkType::Udp);
        let mut engine =
            crate::driver::ModbusEngine::new(test_config(0, 2), LinkType::Udp).unwrap();

        let refused = engine.poll(&mut transport).unwrap_err();
        assert!(
            matches!(refused, ModbusError::Io(IoStatus::Disabled, _)),
            "{refused:?}"
        );
        let failure = transport.transport_failure().unwrap();
        assert!(!failure.wrote);
        assert!(failure.message.contains("disabled"), "{}", failure.message);
        assert!(log.lock().unwrap().is_empty());
        runtime.shutdown();
    }

    /// The write delay is a pause of the link, not of the client
    /// (modbusInterpose.c:246 sleeps under the port's lock): no request
    /// follows another client's reply sooner than that.
    #[test]
    fn a_write_delay_keeps_the_link_quiet_before_every_request() {
        const DELAY: Duration = Duration::from_millis(5);

        struct Paced {
            base: PortDriverBase,
            replied: Option<Instant>,
            gaps: Arc<std::sync::Mutex<Vec<Duration>>>,
            slave: u8,
        }
        impl PortDriver for Paced {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
                self.slave = data[0];
                if let Some(replied) = self.replied {
                    self.gaps.lock().unwrap().push(replied.elapsed());
                }
                Ok(data.len())
            }
            fn io_read_octet(&mut self, _user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
                buf[0] = self.slave;
                self.replied = Some(Instant::now());
                OctetReadResult::ok(1, EomReason::empty())
            }
        }

        let gaps = Arc::<std::sync::Mutex<Vec<Duration>>>::default();
        let (runtime, _jh) = create_port_runtime_unclaimed(
            Paced {
                base: PortDriverBase::new(
                    "MB_PACED",
                    1,
                    PortFlags {
                        can_block: true,
                        ..PortFlags::default()
                    },
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                replied: None,
                gaps: Arc::clone(&gaps),
                slave: 0,
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        let clients = [1u8, 2].map(|slave| {
            let handle = SyncIOHandle::from_handle(
                runtime.port_handle().clone(),
                0,
                crate::driver::READ_TIMEOUT,
                InterfaceType::Octet,
            )
            .unwrap();
            let mut transport = SyncIoTransport::with_write_delay(handle, DELAY, LinkType::Rtu);
            std::thread::spawn(move || {
                for _ in 0..20 {
                    let _held = transport.hold().unwrap();
                    let reply = transport
                        .write_read(&[slave], 1, crate::driver::READ_TIMEOUT)
                        .unwrap();
                    assert_eq!(reply, [slave]);
                }
            })
        });
        for client in clients {
            client.join().unwrap();
        }
        let gaps = gaps.lock().unwrap();
        assert_eq!(gaps.len(), 39);
        assert!(gaps.iter().all(|gap| *gap >= DELAY), "{gaps:?}");
        runtime.shutdown();
    }

    /// An octet port that answers every read the way a silent slave does: the
    /// port's own read deadline expires and it reports `asynTimeout`.
    struct TimingOutOctetPort {
        base: PortDriverBase,
    }

    impl PortDriver for TimingOutOctetPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            Ok(data.len())
        }
        fn io_read_octet(
            &mut self,
            _user: &AsynUser,
            _buf: &mut [u8],
        ) -> asyn_rs::interpose::OctetReadResult {
            asyn_rs::interpose::OctetReadResult::failed(AsynError::Status {
                status: AsynStatus::Timeout,
                message: "no reply within the read deadline".into(),
            })
        }
    }

    /// Finding 8: the octet port reports `asynTimeout` for a slave that never
    /// answered, and that status has to survive the transport hop — asyn-rs
    /// turns `Timeout` into TIMEOUT_ALARM (adapter.rs:866) and a plain error
    /// into READ_ALARM (:870), so a flattened status alarms every record with
    /// the wrong reason and hides the one diagnosis an operator can act on.
    #[test]
    fn a_port_read_timeout_reaches_the_records_as_a_timeout() {
        let (runtime, _jh) = create_port_runtime_unclaimed(
            TimingOutOctetPort {
                base: PortDriverBase::new(
                    "MB_OCTET_SILENT",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        let sync = SyncIOHandle::from_handle(
            runtime.port_handle().clone(),
            0,
            crate::driver::READ_TIMEOUT,
            InterfaceType::Octet,
        )
        .unwrap();
        let mut driver = test_driver(
            "MB_SILENT",
            test_config(0, 4),
            LinkType::Rtu,
            Box::new(SyncIoTransport::new(sync, LinkType::Rtu)),
        )
        .expect("an RTU read config must build");

        driver
            .poll_cycle()
            .expect("a failed poll is port state, not a cycle error");
        assert_eq!(
            driver.io_status,
            AsynStatus::Timeout,
            "the octet port's timeout must reach the records as a timeout"
        );

        // The same status on the absolute-addressing path, where the record's
        // own read is the I/O rather than a poller's.
        let mut absolute = test_driver(
            "MB_SILENT_ABS",
            test_config(-1, 4),
            LinkType::Rtu,
            Box::new(SyncIoTransport::new(
                SyncIOHandle::from_handle(
                    runtime.port_handle().clone(),
                    0,
                    crate::driver::READ_TIMEOUT,
                    InterfaceType::Octet,
                )
                .unwrap(),
                LinkType::Rtu,
            )),
        )
        .expect("an RTU read config must build");
        let (reason, reason_du) = data_param(&absolute, ModbusDataType::UInt16);
        // The record's link supplies the modbus register as the asyn address.
        // C reads it with the raw `pasynManager->getAddr` and refuses a
        // negative one in `checkOffset` (drvModbusAsyn.cpp:2397) before any
        // I/O, so an unaddressed user would test that refusal, not the
        // timeout this case is about.
        let err = absolute
            .read_int32(
                &AsynUser::new(reason)
                    .with_drv_user(reason_du.clone())
                    .with_addr(0),
            )
            .expect_err("a silent slave must fail the read");
        assert_eq!(
            err.status(),
            AsynStatus::Timeout,
            "the per-record read must report the timeout too"
        );

        runtime.shutdown();
    }

    /// An octet port whose slave has closed the TCP connection: every read
    /// is the IP port's `recv` of 0, which it reports as a successful read of
    /// nothing with `ASYN_EOM_END` (drvAsynIPPort.c:869-874).
    struct ClosedByPeerOctetPort {
        base: PortDriverBase,
    }

    impl PortDriver for ClosedByPeerOctetPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            Ok(data.len())
        }
        fn io_read_octet(&mut self, _user: &AsynUser, _buf: &mut [u8]) -> OctetReadResult {
            OctetReadResult::ok(0, EomReason::END)
        }
    }

    /// A slave that closes the connection fails C's `writeRead` with
    /// `asynError` (modbusInterpose.c:346-369 re-reads the closed socket,
    /// drvAsynIPPort.c:776-784 refuses it), so the records alarm READ/INVALID,
    /// not TIMEOUT.
    #[test]
    fn a_connection_closed_by_the_slave_reaches_the_records_as_an_error() {
        let (runtime, _jh) = create_port_runtime_unclaimed(
            ClosedByPeerOctetPort {
                base: PortDriverBase::new(
                    "MB_OCTET_CLOSED",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        let sync = SyncIOHandle::from_handle(
            runtime.port_handle().clone(),
            0,
            crate::driver::READ_TIMEOUT,
            InterfaceType::Octet,
        )
        .unwrap();
        let mut driver = test_driver(
            "MB_CLOSED",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(SyncIoTransport::new(sync, LinkType::Tcp)),
        )
        .expect("a TCP read config must build");

        driver
            .poll_cycle()
            .expect("a failed poll is port state, not a cycle error");
        assert_eq!(
            driver.io_status,
            AsynStatus::Error,
            "a closed connection must reach the records as asynError, not a timeout"
        );

        runtime.shutdown();
    }

    /// Wrap a bare Modbus PDU in an RTU frame (CRC-16, low byte first).
    fn rtu_response(pdu: &[u8]) -> Vec<u8> {
        let crc = crate::interpose::compute_crc(pdu);
        let mut frame = pdu.to_vec();
        frame.push((crc & 0xFF) as u8);
        frame.push((crc >> 8) as u8);
        frame
    }

    /// A slave that keeps answering late must not keep the request of another
    /// one alive: what is read past its reply is read in the time that is
    /// left. An old transaction ID starts the time again, as C's re-read does
    /// (modbusInterpose.c:348-366).
    #[test]
    fn a_skipped_serial_reply_does_not_renew_the_timeout() {
        const REPLY_TIME: Duration = Duration::from_millis(5);

        struct SlowReplies {
            base: PortDriverBase,
            replies: std::vec::IntoIter<Vec<u8>>,
            waits: Arc<Mutex<Vec<Duration>>>,
        }
        impl PortDriver for SlowReplies {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
                Ok(data.len())
            }
            fn io_read_octet(&mut self, user: &AsynUser, buf: &mut [u8]) -> OctetReadResult {
                self.waits.lock().unwrap().push(user.timeout.unwrap());
                // not-a-wait: the time a reply takes on the line.
                std::thread::sleep(REPLY_TIME);
                let reply = self.replies.next().expect("a read past the own reply");
                buf[..reply.len()].copy_from_slice(&reply);
                OctetReadResult::ok(reply.len(), EomReason::empty())
            }
        }

        let late = rtu_response(&[0x02, 0x03, 0x02, 0x22, 0x22]);
        let own = [0x01, 0x03, 0x02, 0x11, 0x11];
        let cases = [
            (
                "MB_LATE_RTU",
                LinkType::Rtu,
                vec![late.clone(), late, rtu_response(&own)],
            ),
            (
                "MB_LATE_TCP",
                LinkType::Tcp,
                vec![
                    tcp_response(9, &own),
                    tcp_response(9, &own),
                    tcp_response(1, &own),
                ],
            ),
        ];
        for (name, link, replies) in cases {
            let waits = Arc::<Mutex<Vec<Duration>>>::default();
            let (runtime, _jh) = create_port_runtime_unclaimed(
                SlowReplies {
                    base: PortDriverBase::new(
                        name,
                        1,
                        PortFlags {
                            can_block: true,
                            ..PortFlags::default()
                        },
                        InterfaceMask::OCTET,
                        InterfaceMask::NONE,
                    ),
                    replies: replies.into_iter(),
                    waits: Arc::clone(&waits),
                },
                RuntimeConfig::default(),
            )
            .expect("port runtime must start");
            let handle = SyncIOHandle::from_handle(
                runtime.port_handle().clone(),
                0,
                crate::driver::READ_TIMEOUT,
                InterfaceType::Octet,
            )
            .unwrap();
            let mut engine = crate::driver::ModbusEngine::new(test_config(0, 1), link).unwrap();
            engine
                .poll(&mut SyncIoTransport::new(handle, link))
                .unwrap();
            assert_eq!(engine.data(), [0x1111], "{name}");
            runtime.shutdown();

            let waits = waits.lock().unwrap();
            let used = |n: u32| match link {
                LinkType::Rtu => REPLY_TIME * n,
                _ => Duration::ZERO,
            };
            assert_eq!(waits.len(), 3, "{name}");
            for (n, wait) in (0..).zip(waits.iter()) {
                assert!(
                    *wait <= crate::driver::READ_TIMEOUT - used(n),
                    "{name}: {waits:?}"
                );
                assert_eq!(*wait == crate::driver::READ_TIMEOUT, used(n).is_zero());
            }
        }
    }

    /// Finding 1: C runs every Modbus transaction through
    /// `pasynOctetSyncIO->writeRead`, which flushes the port's input buffer
    /// inside the lock before the write (`asynOctetSyncIO.c:250`). Without
    /// that flush a reply that arrived after its own transaction timed out is
    /// handed to the NEXT one, and on an RTU link — no transaction ID —
    /// nothing else can tell the two apart, so the port stays exactly one
    /// frame behind for the life of the IOC.
    #[test]
    fn a_reply_left_in_the_port_buffer_is_flushed_before_the_next_request() {
        let stale = rtu_response(&[0x01, 0x03, 0x02, 0x99, 0x99]);
        let fresh = rtu_response(&[0x01, 0x03, 0x02, 0x11, 0x11]);
        let pending = Arc::new(Mutex::new(std::collections::VecDeque::from(vec![stale])));
        let driver = BufferedOctetPort {
            base: PortDriverBase::new(
                "MB_OCTET_STALE",
                1,
                PortFlags::default(),
                InterfaceMask::OCTET,
                InterfaceMask::NONE,
            ),
            pending,
            replies: std::collections::VecDeque::from(vec![fresh]),
            written: Arc::new(Mutex::new(Vec::new())),
        };
        let (runtime, _jh) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
            .expect("port runtime must start");
        let sync = SyncIOHandle::from_handle(
            runtime.port_handle().clone(),
            0,
            crate::driver::READ_TIMEOUT,
            InterfaceType::Octet,
        )
        .unwrap();
        let mut transport = SyncIoTransport::new(sync, LinkType::Rtu);
        let mut engine = ModbusEngine::new(test_config(0, 1), LinkType::Rtu)
            .expect("an RTU read config must build");
        engine.poll(&mut transport).expect("the poll must succeed");
        assert_eq!(
            engine.data(),
            [0x1111],
            "the poll must decode its own reply, not the frame left over from \
             the previous transaction"
        );
        runtime.shutdown();
    }

    /// Wrap a bare Modbus PDU in a Modbus/TCP MBAP frame for `txid`.
    fn tcp_response(txid: u16, pdu: &[u8]) -> Vec<u8> {
        let mut frame = crate::protocol::MbapHeader::new(txid, pdu.len() as u16)
            .to_bytes()
            .to_vec();
        frame.extend_from_slice(pdu);
        frame
    }

    /// The `ReadHoldingRegisters` reply C's constructor `readOnce` consumes on
    /// a register write-function port, carrying `first` in register 0 and
    /// zeros after it.
    fn read_once_reply(length: usize, first: u16) -> Vec<u8> {
        let mut pdu = vec![0x01u8, 0x03, (length * 2) as u8];
        pdu.extend_from_slice(&first.to_be_bytes());
        pdu.resize(3 + length * 2, 0);
        pdu
    }

    /// drvModbusAsyn.cpp:157-160, for the constructed port and for the one a
    /// failed constructor check leaves registered.
    #[test]
    fn the_port_registers_drv_modbus_asyn_s_interfaces() {
        let c = (0x4A7B, 0x4A78);
        let masks = |b: &PortDriverBase| (b.interface_mask().bits(), b.interrupt_mask().bits());
        let built = test_driver(
            "mbmask",
            test_config(0, 1),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .unwrap();
        assert_eq!(masks(&built.base), c);
        let half = ModbusHalfBuilt::new("mbmaskhalf").unwrap();
        assert_eq!(masks(&half.base), c);
    }

    /// A write-function port configured the way C's `pollMsec=0` ports are:
    /// no poller and, per `drvModbusAsyn.cpp:312`'s `(pollDelay_ != 0)` term,
    /// no constructor `readOnce` either. Tests about write behaviour use this
    /// so their canned transport queue holds only the write they are asserting
    /// on.
    fn write_config(function: ModbusFunctionCode, length: usize) -> ModbusConfig {
        ModbusConfig {
            function,
            poll_delay: Duration::ZERO,
            ..test_config(0, length)
        }
    }

    /// An octet port that delivers one 259-byte MBAP reply across two reads,
    /// 140 bytes then 119 — what a real TCP socket does to a full-length
    /// Modbus/TCP response.
    struct SplitReplyPort {
        base: PortDriverBase,
        chunks: Arc<std::sync::Mutex<Vec<Vec<u8>>>>,
    }

    impl PortDriver for SplitReplyPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            Ok(data.len())
        }
        fn io_read_octet(
            &mut self,
            _user: &AsynUser,
            buf: &mut [u8],
        ) -> asyn_rs::interpose::OctetReadResult {
            let mut g = self.chunks.lock().unwrap();
            if g.is_empty() {
                return asyn_rs::interpose::OctetReadResult::failed(AsynError::Status {
                    status: AsynStatus::Timeout,
                    message: "no more chunks".into(),
                });
            }
            let mut c = g.remove(0);
            if c.len() > buf.len() {
                let rest = c.split_off(buf.len());
                g.insert(0, rest);
            }
            buf[..c.len()].copy_from_slice(&c);
            asyn_rs::interpose::OctetReadResult::ok(c.len(), asyn_rs::interpose::EomReason::empty())
        }
    }

    /// `write_read` is a SECOND read path into the same transport, so it has to
    /// reach the same MBAP reassembly `read_frame` does. It did not: the
    /// combined op returned whatever one `write_read` produced, so a reply
    /// split across TCP segments arrived truncated and the transaction died on
    /// a short frame. Both paths now go through `SyncIoTransport::frame_from`.
    #[test]
    fn a_reply_split_across_two_reads_is_reassembled_by_write_read() {
        // 125 registers: 6 MBAP + unit + fn + bytecount + 250 = 259 bytes.
        let mut pdu = vec![0x01u8, 0x03, 0xFA];
        for i in 0..125u16 {
            pdu.extend_from_slice(&i.to_be_bytes());
        }
        let mut frame = Vec::new();
        frame.extend_from_slice(&1u16.to_be_bytes()); // transaction id
        frame.extend_from_slice(&0u16.to_be_bytes()); // protocol id
        frame.extend_from_slice(&(pdu.len() as u16).to_be_bytes());
        frame.extend_from_slice(&pdu);
        assert_eq!(frame.len(), 259, "the reply must be the 259 bytes cited");
        let (a, b) = frame.split_at(140);

        let chunks = Arc::new(std::sync::Mutex::new(vec![a.to_vec(), b.to_vec()]));
        let (runtime, _jh) = create_port_runtime_unclaimed(
            SplitReplyPort {
                base: PortDriverBase::new(
                    "MB_OCTET_SPLIT",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                chunks,
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        let mut driver = test_driver(
            "MB_SPLIT",
            test_config(0, 125),
            LinkType::Tcp,
            Box::new(SyncIoTransport::new(
                SyncIOHandle::from_handle(
                    runtime.port_handle().clone(),
                    0,
                    crate::driver::READ_TIMEOUT,
                    InterfaceType::Octet,
                )
                .unwrap(),
                LinkType::Tcp,
            )),
        )
        .expect("a TCP read config must build");

        driver.poll_cycle().expect("the cycle must complete");
        assert_eq!(
            driver.io_status,
            AsynStatus::Success,
            "a split reply must be reassembled and served"
        );
        assert_eq!(driver.engine.data()[124], 124);

        runtime.shutdown();
    }

    /// The octet port of one test, its reads scripted through the returned list.
    fn scripted_octet_port(
        name: &str,
    ) -> (
        asyn_rs::runtime::port::PortRuntimeHandle,
        Arc<std::sync::Mutex<Vec<Vec<u8>>>>,
    ) {
        let chunks = Arc::<std::sync::Mutex<Vec<Vec<u8>>>>::default();
        let base = PortDriverBase::new(
            name,
            1,
            PortFlags::default(),
            InterfaceMask::OCTET,
            InterfaceMask::NONE,
        );
        let port = SplitReplyPort {
            base,
            chunks: Arc::clone(&chunks),
        };
        let (runtime, _jh) = create_port_runtime_unclaimed(port, RuntimeConfig::default())
            .expect("port runtime must start");
        (runtime, chunks)
    }

    fn transport_on(
        runtime: &asyn_rs::runtime::port::PortRuntimeHandle,
        link: LinkType,
    ) -> SyncIoTransport {
        let port = runtime.port_handle().clone();
        let timeout = crate::driver::READ_TIMEOUT;
        let handle = SyncIOHandle::from_handle(port, 0, timeout, InterfaceType::Octet).unwrap();
        SyncIoTransport::new(handle, link)
    }

    /// The reply to a write of 2 at address 5, its header declaring `echo`
    /// bytes behind the function code.
    fn write_reply(function: ModbusFunctionCode, echo: u8) -> Vec<u8> {
        let mut frame = vec![0, 1, 0, 0, 0, 2 + echo, 1, function.wire_code()];
        frame.extend_from_slice(&[0, 5, 0, 2]);
        frame
    }

    /// C takes what one read gave (modbusInterpose.c:366-378) and looks only at
    /// the function code (drvModbusAsyn.cpp:2324-2345), so a device that leaves
    /// out the address or the value is served there.
    #[test]
    fn a_write_reply_that_ends_before_its_echo_does_ends_the_write() {
        let (runtime, chunks) = scripted_octet_port("MB_OCTET_CUT_ECHO");
        for function in [
            ModbusFunctionCode::WriteSingleRegister,
            ModbusFunctionCode::WriteMultipleRegisters,
        ] {
            for link in [LinkType::Tcp, LinkType::Udp] {
                for echo in 0..=4 {
                    let case = format!("{function:?} {link:?}, {echo} bytes of echo");
                    let mut reply = write_reply(function, echo);
                    reply.truncate(8 + usize::from(echo));
                    *chunks.lock().unwrap() = vec![reply];
                    let mut engine =
                        crate::driver::ModbusEngine::new(write_config(function, 8), link).unwrap();
                    engine
                        .write_absolute(&mut transport_on(&runtime, link), function, 5, &[2])
                        .unwrap_or_else(|e| panic!("{case}: {e}"));
                    assert_eq!((engine.stats.write_ok, engine.stats.io_errors), (1, 0));
                }
            }
        }
        runtime.shutdown();
    }

    /// A header that declares less than the device sends ends the write at the
    /// first segment; the rest may come after the flush of the next exchange,
    /// here of another Modbus port on the same octet port.
    #[test]
    fn the_late_end_of_a_write_reply_does_not_reach_the_next_exchange() {
        let (runtime, chunks) = scripted_octet_port("MB_OCTET_LATE_ECHO");
        let link = LinkType::Tcp;
        for function in [
            ModbusFunctionCode::WriteSingleRegister,
            ModbusFunctionCode::WriteMultipleRegisters,
        ] {
            for echo in 0..4 {
                for flushed in 0..=4 - echo {
                    let mut head = write_reply(function, echo);
                    let late = head.split_off(8 + usize::from(echo + flushed));
                    head.truncate(8 + usize::from(echo));
                    let next = [late, holding_reply(2, 2)].concat();
                    for split in 1..=next.len() {
                        let case = format!(
                            "{function:?}, {echo} bytes in time, {flushed} flushed, split {split}"
                        );
                        let counter = TransactionIdCounter::default();
                        let engine = |config| {
                            crate::driver::ModbusEngine::with_transaction_counter(
                                config,
                                link,
                                counter.clone(),
                            )
                            .unwrap()
                        };
                        let mut writer = engine(write_config(function, 8));
                        let mut reader = engine(test_config(0, 2));

                        *chunks.lock().unwrap() = vec![head.clone()];
                        writer
                            .write_absolute(&mut transport_on(&runtime, link), function, 5, &[2])
                            .unwrap_or_else(|e| panic!("{case}: {e}"));

                        let (one, two) = next.split_at(split);
                        *chunks.lock().unwrap() = vec![one.to_vec(), two.to_vec()];
                        chunks.lock().unwrap().retain(|chunk| !chunk.is_empty());
                        reader
                            .poll(&mut transport_on(&runtime, link))
                            .unwrap_or_else(|e| panic!("{case}: {e}"));
                        assert_eq!(reader.data(), [1000, 1001], "{case}");
                        assert!(chunks.lock().unwrap().is_empty(), "{case}");
                    }
                }
            }
        }
        runtime.shutdown();
    }

    /// An octet port whose every write fails with `status`.
    struct RefusingPort {
        base: PortDriverBase,
        status: AsynStatus,
    }

    impl PortDriver for RefusingPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, _data: &[u8]) -> AsynResult<usize> {
            Err(AsynError::Status {
                status: self.status,
                message: "refused".into(),
            })
        }
    }

    /// C `doModbusIO` returns `writeRead`'s own status (drvModbusAsyn.cpp:
    /// 2177-2208), so an octet port that is disconnected reaches the records
    /// as asynDisconnected (COMM), not asynError (READ).
    #[test]
    fn a_poll_keeps_the_octet_ports_failure_status() {
        for status in [
            AsynStatus::Disconnected,
            AsynStatus::Disabled,
            AsynStatus::Overflow,
            AsynStatus::Error,
        ] {
            let (runtime, _jh) = create_port_runtime_unclaimed(
                RefusingPort {
                    base: PortDriverBase::new(
                        "MB_OCTET_REFUSING",
                        1,
                        PortFlags::default(),
                        InterfaceMask::OCTET,
                        InterfaceMask::NONE,
                    ),
                    status,
                },
                RuntimeConfig::default(),
            )
            .expect("port runtime must start");
            let mut driver = test_driver(
                "MB_REFUSING",
                test_config(0, 4),
                LinkType::Tcp,
                Box::new(SyncIoTransport::new(
                    SyncIOHandle::from_handle(
                        runtime.port_handle().clone(),
                        0,
                        crate::driver::READ_TIMEOUT,
                        InterfaceType::Octet,
                    )
                    .unwrap(),
                    LinkType::Tcp,
                )),
            )
            .expect("a TCP read config must build");
            driver.poll_cycle().expect("the cycle must complete");
            assert_eq!(driver.io_status, status);
            runtime.shutdown();
        }
    }

    /// An octet port that answers like a socket: each read takes the next
    /// queued chunk and a read with nothing left waits out its timeout and
    /// fails (C `drvAsynIPPort::readIt`'s EWOULDBLOCK arm,
    /// drvAsynIPPort.c:852-866). Every read is counted, because the cost of
    /// asking for bytes the reply does not hold is one extra read that can
    /// only end in that timeout.
    struct CountedReplyPort {
        base: PortDriverBase,
        chunks: Arc<Mutex<std::collections::VecDeque<Vec<u8>>>>,
        reads: Arc<Mutex<usize>>,
    }

    impl PortDriver for CountedReplyPort {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn io_write_octet(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
            Ok(data.len())
        }
        fn io_read_octet(
            &mut self,
            _user: &AsynUser,
            buf: &mut [u8],
        ) -> asyn_rs::interpose::OctetReadResult {
            *self.reads.lock().unwrap() += 1;
            let chunk = self.chunks.lock().unwrap().pop_front();
            match chunk {
                Some(c) => {
                    let n = c.len().min(buf.len());
                    buf[..n].copy_from_slice(&c[..n]);
                    asyn_rs::interpose::OctetReadResult::ok(
                        n,
                        asyn_rs::interpose::EomReason::empty(),
                    )
                }
                None => asyn_rs::interpose::OctetReadResult::failed(AsynError::Status {
                    status: AsynStatus::Timeout,
                    message: "nothing left on the link".into(),
                }),
            }
        }
    }

    /// A Modbus/TCP read port over a [`CountedReplyPort`] carrying the EOS
    /// interpose `drvAsynIPPortConfigure` installs unless the startup line
    /// passes `noProcessEos` (asyn drvAsynIPPort.c:1061-1064, mirrored by
    /// `IpPortDriver::apply_ip_port_configure`) — the layer the `modbus-ioc`
    /// example's port actually reads through.
    fn eos_tcp_port(
        name: &'static str,
        length: usize,
        chunks: Vec<Vec<u8>>,
    ) -> (
        ModbusPortDriver,
        asyn_rs::runtime::PortRuntimeHandle,
        Arc<Mutex<usize>>,
    ) {
        let reads = Arc::new(Mutex::new(0usize));
        let (runtime, _jh) = create_port_runtime_unclaimed(
            CountedReplyPort {
                base: PortDriverBase::new(
                    name,
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                chunks: Arc::new(Mutex::new(chunks.into())),
                reads: Arc::clone(&reads),
            },
            RuntimeConfig::default(),
        )
        .expect("port runtime must start");
        // Exactly what the IP port's own configure does:
        // `asynInterposeEosConfig(portName, -1, 1, 1)`.
        runtime
            .port_handle()
            .push_eos_interpose_blocking(asyn_rs::interpose::PORT_CHAIN, true, true)
            .expect("the default EOS layer must install");
        let driver = test_driver(
            name,
            test_config(0, length),
            LinkType::Tcp,
            Box::new(SyncIoTransport::new(
                SyncIOHandle::from_handle(
                    runtime.port_handle().clone(),
                    0,
                    crate::driver::READ_TIMEOUT,
                    InterfaceType::Octet,
                )
                .unwrap(),
                LinkType::Tcp,
            )),
        )
        .expect("a TCP read config must build");
        (driver, runtime, reads)
    }

    /// A function-3 reply carrying `len` registers from 1000 up.
    fn holding_reply(transaction_id: u16, len: usize) -> Vec<u8> {
        let mut pdu = vec![0x01u8, 0x03, (len * 2) as u8];
        for i in 0..len as u16 {
            pdu.extend_from_slice(&(1000 + i).to_be_bytes());
        }
        let mut frame = Vec::new();
        frame.extend_from_slice(&transaction_id.to_be_bytes());
        frame.extend_from_slice(&0u16.to_be_bytes());
        frame.extend_from_slice(&(pdu.len() as u16).to_be_bytes());
        frame.extend_from_slice(&pdu);
        frame
    }

    /// The EOS layer returns early only once the requested count is met
    /// (asynInterposeEos.c:224-227), so the count a read asks for is what
    /// delimits a Modbus frame. Asking for a buffer capacity asks for bytes no
    /// reply contains: the read spends its whole timeout, and that is one
    /// wasted timeout per transaction even where the frame is recovered from
    /// the partial — the `modbus-ioc` example polled at 0.5 Hz against a
    /// 100 ms poll delay. C asks for exactly `replySize` plus this link's
    /// framing (drvModbusAsyn.cpp:2096-2206, modbusInterpose.c:345), so no
    /// read of a well-formed reply ever reaches a timeout.
    ///
    /// `a_reply_split_across_two_reads_is_reassembled_by_write_read` is the
    /// same shape with no EOS layer and cannot see any of this: without it a
    /// short read is a plain success.
    #[test]
    fn a_tcp_reply_costs_no_timeout_through_the_default_eos_interpose() {
        let frame = holding_reply(1, 10);
        assert_eq!(frame.len(), 29, "ten registers answer in 29 bytes");
        // Split, so the reply also has to survive reassembly through the layer.
        let (a, b) = frame.split_at(20);
        let (mut driver, runtime, reads) =
            eos_tcp_port("MB_EOS_COUNT", 10, vec![a.to_vec(), b.to_vec()]);

        driver.poll_cycle().expect("the cycle must complete");

        assert_eq!(
            driver.io_status,
            AsynStatus::Success,
            "a well-formed reply must not be reported as an I/O error"
        );
        assert_eq!(driver.engine.data()[0], 1000);
        assert_eq!(driver.engine.data()[9], 1009);
        assert_eq!(driver.engine.stats.read_ok, 1);
        assert_eq!(driver.engine.stats.io_errors, 0);
        assert_eq!(
            *reads.lock().unwrap(),
            2,
            "one read per delivered chunk and not one more: a third read has \
             nothing to return and can only spend the whole timeout"
        );

        runtime.shutdown();
    }

    /// An exception reply is shorter than the `replySize` the request implies,
    /// so the read it answers cannot meet its count and the EOS layer hands up
    /// `asynTimeout` with the nine bytes attached. C rescues exactly that case
    /// by byte count (`nbytesActual == 9` and the exception bit,
    /// modbusInterpose.c:350-354); here the function code says the frame is
    /// whole, so the rescue needs no magic number — and the exception must
    /// reach the caller as an exception, with no I/O error counted
    /// (drvModbusAsyn.cpp:2229-2246).
    #[test]
    fn a_short_exception_reply_is_rescued_from_the_read_that_timed_out() {
        // Unit 1, fcode 0x83 (3 | 0x80), exception 02 (illegal data address).
        let pdu = vec![0x01u8, 0x83, 0x02];
        let mut frame = Vec::new();
        frame.extend_from_slice(&1u16.to_be_bytes());
        frame.extend_from_slice(&0u16.to_be_bytes());
        frame.extend_from_slice(&(pdu.len() as u16).to_be_bytes());
        frame.extend_from_slice(&pdu);
        assert_eq!(frame.len(), 9, "the exception reply C rescues is 9 bytes");
        let (mut driver, runtime, _reads) = eos_tcp_port("MB_EOS_EXC", 10, vec![frame]);

        driver.poll_cycle().expect("the cycle must complete");

        assert_eq!(
            driver.engine.stats.io_errors, 0,
            "a Modbus exception is the slave answering, not a transport failure"
        );
        assert_eq!(
            driver.engine.stats.read_ok, 0,
            "and it is not a successful read either"
        );
        assert_eq!(
            driver.io_status,
            AsynStatus::Error,
            "the exception must reach the records as an error"
        );

        runtime.shutdown();
    }

    /// A `MODBUS_DATA` client of type `dt`, as `drvUserCreate` binds one.
    fn data_param(driver: &ModbusPortDriver, dt: ModbusDataType) -> (usize, Option<DrvUser>) {
        (driver.data_reason, driver.drv_user_for(dt, None))
    }

    fn test_config(start_address: i32, length: usize) -> ModbusConfig {
        ModbusConfig {
            slave: 1,
            function: ModbusFunctionCode::ReadHoldingRegisters,
            start_address,
            length,
            data_type: ModbusDataType::UInt16,
            poll_delay: Duration::from_millis(100),
            plc_type: String::new(),
        }
    }

    /// C creates `MODBUS_DATA` first (drvModbusAsyn.cpp:213), so a record
    /// with no drvInfo — `@asyn(PORT OFFSET)` skips drvUserCreate and binds
    /// reason 0 — reads the port's default data type, not INT16.
    #[test]
    fn reason_zero_is_modbus_data_at_the_port_default_type() {
        let mut config = test_config(0, 4);
        config.data_type = ModbusDataType::Float32Be;
        let driver = test_driver(
            "MB_REASON0",
            config,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![])),
        )
        .expect("config must build");
        assert_eq!(driver.base.find_param(PARAM_DATA), Some(0));
        assert_eq!(
            driver.datatype_of(0, None).unwrap(),
            ModbusDataType::Float32Be
        );
    }

    /// A read port configured with absolute addressing builds successfully —
    /// absolute mode is supported, not rejected.
    #[test]
    fn absolute_addressing_driver_builds() {
        let driver = test_driver(
            "MB_ABS",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("absolute addressing port must build");
        assert!(driver.is_absolute());
    }

    /// R51: the drvUser `=N` suffix is validated as C does — legal only for
    /// the eight string types, where it must be a non-negative integer
    /// (`strtol` base 0). A bare type, a valid string length, hex, and an empty
    /// suffix resolve; garbage, a negative length, and any suffix on a
    /// non-string type are rejected so record init fails (drvModbusAsyn.cpp
    /// :387-412).
    #[test]
    fn drv_user_create_validates_string_length_suffix() {
        let mut driver = test_driver(
            "MB_DRVUSER",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        // Accepted.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH", 0))
                .is_ok()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=5", 0))
                .is_ok()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=0x10", 0))
                .is_ok()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=010", 0))
                .is_ok()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=", 0))
                .is_ok(),
            "empty length parses as 0, which C accepts"
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16", 0))
                .is_ok()
        );
        // Rejected: garbage / negative length on a string type.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=abc", 0))
                .is_err()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=5x", 0))
                .is_err()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=-3", 0))
                .is_err()
        );
        // Rejected: a length suffix on a non-string type.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16=5", 0))
                .is_err()
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("UINT16=0", 0))
                .is_err()
        );
        // Still rejected: an unknown type name.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("NOPE", 0))
                .is_err()
        );
    }

    /// C `drvUserCreate` (drvModbusAsyn.cpp:374-430): a data-type name
    /// matches case-insensitively and binds `MODBUS_DATA`, with a drvUser only
    /// when the type is not the port's or a length was given. `MODBUS_DATA`
    /// itself names no type and goes to the base, with no offset check.
    #[test]
    fn drv_user_create_binds_a_data_type_to_modbus_data() {
        let mut driver = test_driver(
            "MB_DU_DATA",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        let data = driver.base.find_param(PARAM_DATA).unwrap();
        let mut bind = |drv_info: &str, addr: i32| {
            let info = driver
                .drv_user_create(&DrvUserRequest::new(drv_info, addr))
                .unwrap();
            (
                info.reason,
                ModbusDrvUser::of(info.drv_user.as_ref()).copied(),
            )
        };
        let own = |data_type, len| Some(ModbusDrvUser { data_type, len });
        assert_eq!(bind("int16", 0), (data, own(ModbusDataType::Int16, None)));
        assert_eq!(
            bind("Float32_LE", 0),
            (data, own(ModbusDataType::Float32Le, None))
        );
        assert_eq!(bind("UINT16", 0), (data, None), "the port's own type");
        assert_eq!(
            bind("string_high=5", 0),
            (data, own(ModbusDataType::StringHigh, Some(5)))
        );
        assert_eq!(bind("MODBUS_DATA", 15), (data, None));
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new(" INT16", 0))
                .is_err(),
            "C does not trim the drvInfo"
        );
    }

    /// C's data-type refusals return `asynError` without touching
    /// `pasynUser->errorMessage` (drvModbusAsyn.cpp:380-410).
    #[test]
    fn a_refused_data_type_carries_no_message() {
        let mut driver = test_driver(
            "MB_DU_MSG",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        for (drv_info, addr) in [("INT16", 16), ("INT16=5", 0), ("STRING_HIGH=x", 0)] {
            match driver.drv_user_create(&DrvUserRequest::new(drv_info, addr)) {
                Err(e) => assert_eq!(
                    (e.status(), e.message()),
                    (AsynStatus::Error, String::new()),
                    "{drv_info}"
                ),
                Ok(_) => panic!("{drv_info} must be refused"),
            }
        }
    }

    /// C's constructor (drvModbusAsyn.cpp:157-224) makes one parameter list
    /// (maxAddr 1; `getAddress` always answers 0, :497-502) of twelve
    /// parameters, before any check that can leave the port half-built.
    #[test]
    fn the_port_has_c_s_twelve_parameters_in_one_list() {
        let params = |base: &PortDriverBase| {
            let names: Vec<_> = (0..)
                .map_while(|i| {
                    Some((
                        base.params.param_name(i)?.to_string(),
                        base.params.param_type(i)?,
                    ))
                })
                .collect();
            (names, base.max_addr)
        };
        let c = (
            [
                (PARAM_DATA, ParamType::Int32),
                (PARAM_READ, ParamType::Int32),
                (PARAM_ENABLE_HISTOGRAM, ParamType::UInt32Digital),
                (PARAM_READ_HISTOGRAM, ParamType::Int32),
                (PARAM_HISTOGRAM_BIN_TIME, ParamType::Int32),
                (PARAM_HISTOGRAM_TIME_AXIS, ParamType::Int32Array),
                (PARAM_POLL_DELAY, ParamType::Float64),
                (PARAM_READ_OK, ParamType::Int32),
                (PARAM_WRITE_OK, ParamType::Int32),
                (PARAM_IO_ERRORS, ParamType::Int32),
                (PARAM_LAST_IO_TIME, ParamType::Int32),
                (PARAM_MAX_IO_TIME, ParamType::Int32),
            ]
            .map(|(n, t)| (n.to_string(), t))
            .to_vec(),
            1,
        );
        let mut driver = test_driver(
            "MB_PARAMS",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        assert_eq!(params(&driver.base), c);
        let half = ModbusHalfBuilt::new("MB_PARAMS_HALF").unwrap();
        assert_eq!(params(&half.base), c);
        let read_ok = driver
            .drv_user_create(&DrvUserRequest::new(PARAM_READ_OK, 99))
            .expect("every address is list 0");
        assert_eq!(read_ok.reason, driver.read_ok_reason);
    }

    /// A drvInfo naming no data type goes to the base class, which prints the
    /// unknown name (drvModbusAsyn.cpp:432-433, asynPortDriver.cpp:3570-3574);
    /// a refused data-type drvInfo prints drvModbusAsyn's own line (:405-409).
    #[test]
    fn a_refused_drv_user_create_prints_its_c_line() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;

        let driver = test_driver(
            "MB_DU_TRACE",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        let path =
            std::env::temp_dir().join(format!("modbus_MB_DU_TRACE_{}.trace", std::process::id()));
        let services = PortServices::new();
        services.trace().set_trace_file(
            Some("MB_DU_TRACE"),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        let (runtime, _jh) = create_port_runtime_unclaimed(
            driver,
            RuntimeConfig {
                services,
                ..RuntimeConfig::default()
            },
        )
        .expect("the modbus port runtime must start");
        let handle = runtime.port_handle();
        assert!(matches!(
            handle.drv_user_create_blocking(&DrvUserRequest::new("NOPE=5", 0)),
            Err(AsynError::ParamNotFound(_))
        ));
        assert!(
            handle
                .drv_user_create_blocking(&DrvUserRequest::new("INT16=5", 0))
                .is_err()
        );
        runtime.shutdown();

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        assert!(
            logged.contains("asynPortDriver:drvUserCreate: addr=0, cannot find parameter NOPE=5\n"),
            "{logged}"
        );
        assert!(
            logged.contains(
                "drvModbusAsyn::drvUserCreate port MB_DU_TRACE invalid drvUser: INT16=5\n"
            ),
            "{logged}"
        );
    }

    /// R52: `connect_addr` rejects an out-of-range register offset (the asyn
    /// `addr`), mirroring C `connect` (drvModbusAsyn.cpp:455-467) which returns
    /// `asynError` so a misconfigured record fails to connect rather than
    /// connecting and alarming on every I/O.
    #[test]
    fn connect_addr_rejects_out_of_range_offset() {
        // Relative mode: valid offsets are 0..length (here 16).
        let mut relative = test_driver(
            "MB_CONN_REL",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        assert!(
            relative
                .connect_addr(&AsynUser::new(0).with_addr(5))
                .is_ok()
        );
        assert!(
            relative
                .connect_addr(&AsynUser::new(0).with_addr(16))
                .is_err(),
            "offset == length is out of range in relative mode"
        );
        assert!(
            relative
                .connect_addr(&AsynUser::new(0).with_addr(99))
                .is_err()
        );

        // Absolute mode: the full 16-bit wire range 0..=0xFFFF is valid.
        let mut absolute = test_driver(
            "MB_CONN_ABS",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("absolute config must build");
        assert!(absolute.is_absolute());
        assert!(
            absolute
                .connect_addr(&AsynUser::new(0).with_addr(0xFFFF))
                .is_ok(),
            "0xFFFF is the top of the absolute wire range"
        );
        assert!(
            absolute
                .connect_addr(&AsynUser::new(0).with_addr(0x1_0000))
                .is_err(),
            "0x10000 is one past the 16-bit wire range"
        );
    }

    /// A data-type drvInfo with an out-of-range register offset (the asyn
    /// `addr`) fails at `drv_user_create` (record bind), mirroring C
    /// `drvUserCreate` (drvModbusAsyn.cpp:378-384) which runs `getAddr` +
    /// `checkOffset` inside the data-type branch and returns `asynError`, so a
    /// misconfigured record fails init rather than alarming on every I/O. A
    /// non-data (statistics) drvInfo skips the check, as C falls through to the
    /// base class with no offset validation (:433).
    /// C's data-type branch ends with a FLOW line through the caller's user,
    /// its reason the data parameter's (drvModbusAsyn.cpp:420-427).
    #[test]
    fn drv_user_create_prints_the_data_type_through_the_callers_device() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::{TraceFile, TraceInfoMask};

        let driver = test_driver(
            "MB_DU_TR",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        let path =
            std::env::temp_dir().join(format!("modbus_MB_DU_TR_{}.trace", std::process::id()));
        let services = PortServices::new();
        let trace = services.trace().clone();
        let (runtime, _jh) = create_port_runtime_unclaimed(
            driver,
            RuntimeConfig {
                services,
                ..RuntimeConfig::default()
            },
        )
        .expect("the modbus port runtime must start");
        // Device slots exist once the port has registered as multi-device.
        trace.set_device_trace_mask("MB_DU_TR", 5, TraceMask::FLOW);
        trace.set_device_trace_info_mask("MB_DU_TR", 5, TraceInfoMask::PORT);
        trace.set_device_trace_file(
            "MB_DU_TR",
            5,
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        let info = runtime
            .port_handle()
            .drv_user_create_blocking(&DrvUserRequest::new("INT16", 5))
            .unwrap();
        runtime.shutdown();

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        assert!(
            logged.contains(&format!(
                "[MB_DU_TR,5,{}] drvModbusAsyn::drvUserCreate, port MB_DU_TR data type=INT16\n",
                info.reason
            )),
            "{logged}"
        );
    }

    #[test]
    fn drv_user_create_rejects_out_of_range_offset_for_data_reason() {
        // Relative mode: valid offsets are 0..length (here 16).
        let mut driver = test_driver(
            "MB_DU_OFF",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        // In-range data offset binds.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16", 5))
                .is_ok()
        );
        // Out-of-range data offset fails at bind, not per-I/O.
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16", 16))
                .is_err(),
            "offset == length is out of range in relative mode"
        );
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16", 99))
                .is_err()
        );
        // A non-data (statistics) reason skips `checkOffset` and goes to the
        // base class, whose `getAddress` is drvModbusAsyn's: 0 for every
        // address (drvModbusAsyn.cpp:497-502).
        assert!(
            driver
                .drv_user_create(&DrvUserRequest::new("READ_OK", 99))
                .is_ok()
        );
    }

    /// A valid `TYPE=N` suffix on a string type yields the per-record octet cap
    /// (C `drvUser->len`, consumed by `getStringLen`); no suffix yields no cap;
    /// `TYPE=` yields 0 (C accepts `strtol("")` == 0). A non-string type never
    /// carries a cap.
    #[test]
    fn drv_user_create_returns_octet_len_cap() {
        let mut driver = test_driver(
            "MB_DU_CAP",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("relative config must build");
        assert_eq!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=5", 0))
                .unwrap()
                .max_octet_len,
            Some(5)
        );
        assert_eq!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=0x10", 0))
                .unwrap()
                .max_octet_len,
            Some(16)
        );
        assert_eq!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH", 0))
                .unwrap()
                .max_octet_len,
            None,
            "no suffix → no cap (C leaves drvUser->len at -1)"
        );
        assert_eq!(
            driver
                .drv_user_create(&DrvUserRequest::new("STRING_HIGH=", 0))
                .unwrap()
                .max_octet_len,
            Some(0),
            "TYPE= caps to 0 (C strtol(\"\") == 0)"
        );
        assert_eq!(
            driver
                .drv_user_create(&DrvUserRequest::new("INT16", 0))
                .unwrap()
                .max_octet_len,
            None,
            "a non-string type never carries an octet cap"
        );
    }

    /// `=N` counts the terminating zero (drvModbusAsyn.cpp:1454, :1914, :3045):
    /// a read and a poll callback give N - 1 characters at most.
    #[test]
    fn a_string_length_counts_the_terminating_zero_when_read() {
        let text = b"HELLOWORLD";
        let mut pdu = vec![0x01u8, 0x03, 20];
        pdu.extend(text.iter().flat_map(|&c| [c, 0]));
        let mut cfg = test_config(0, 10);
        cfg.data_type = ModbusDataType::StringHigh;
        let mut driver = test_driver(
            "MB_STR_LEN_R",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("relative string config must build");
        let cases = [
            ("STRING_HIGH=0", 0),
            ("STRING_HIGH=1", 0),
            ("STRING_HIGH=2", 1),
            ("STRING_HIGH=6", 5),
            ("STRING_HIGH=10", 9),
            ("STRING_HIGH=11", 10),
            ("STRING_HIGH", 10),
        ]
        .map(|(info, n)| {
            let info = driver.drv_user_create(&DrvUserRequest::new(info, 0));
            (info.unwrap(), &text[..n])
        });
        let logs = cases.each_ref().map(|(info, _)| {
            let log = FireLog::default();
            let sub = log.client(
                &driver.base.interrupts,
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(info.reason),
                    drv_user: info.drv_user.clone(),
                    addr: Some(0),
                    user_addr: Some(0),
                    iface: Some(InterfaceType::Octet),
                    ..Default::default()
                },
            );
            (log, sub)
        });
        driver.poll_cycle().expect("the poll must succeed");
        for ((info, want), (mut log, _sub)) in cases.into_iter().zip(logs) {
            let len = info.max_octet_len;
            let user = AsynUser::new(info.reason)
                .with_drv_user(info.drv_user)
                .with_addr(0);
            let mut buf = [0u8; 40];
            let read = driver.read_octet(&user, &mut buf);
            read.status.expect("the cached read must succeed");
            assert_eq!(&buf[..read.nbytes_transferred], want, "read, N = {len:?}");
            let fires = drain_addr0_fires(&mut log, info.reason);
            let [fire] = &fires[..] else {
                panic!("one callback per poll, got {}", fires.len());
            };
            let ParamValue::Octet(got) = &fire.value else {
                panic!("an octet callback carries bytes, got {:?}", fire.value);
            };
            assert_eq!(&got[..], want, "poll callback, N = {len:?}");
        }
    }

    /// A write never leaves the string's `=N` registers: a Z string's zero is
    /// the last of them and is not counted (drvModbusAsyn.cpp:1519-1552).
    #[test]
    fn a_string_length_bounds_the_registers_a_write_touches() {
        for (info, text, sent, count) in [
            ("ZSTRING_HIGH=6", &b"HELL"[..], &b"HELL\0"[..], 4),
            ("ZSTRING_HIGH=6", b"HELLO", b"HELLO\0", 5),
            ("ZSTRING_HIGH=6", b"HELLOW", b"HELLO\0", 5),
            ("ZSTRING_HIGH=6", b"HELLOWORLD", b"HELLO\0", 5),
            ("ZSTRING_HIGH=1", b"HELLO", b"\0", 0),
            ("ZSTRING_HIGH=12", b"HELLOWORLD", b"HELLOWORLD\0", 10),
            ("ZSTRING_HIGH", b"HELLOWORLD", b"HELLOWORLD\0", 10),
            ("STRING_HIGH=6", b"HELLOW", b"HELLOW", 6),
            ("STRING_HIGH=6", b"HELLOWORLD", b"HELLOW", 6),
        ] {
            let echo = [0x01, 0x10, 0, 0, 0, sent.len() as u8];
            let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &echo))]);
            let written = transport.written_handle();
            let mut driver = test_driver(
                "MB_STR_LEN_W",
                write_config(ModbusFunctionCode::WriteMultipleRegisters, 16),
                LinkType::Tcp,
                Box::new(transport),
            )
            .expect("relative string config must build");
            let du = driver
                .drv_user_create(&DrvUserRequest::new(info, 0))
                .unwrap();
            let mut user = AsynUser::new(du.reason)
                .with_drv_user(du.drv_user)
                .with_addr(0);
            let n = driver.write_octet(&mut user, text).expect("string write");
            let registers: Vec<u8> = sent.iter().flat_map(|&c| [c, 0]).collect();
            let label = String::from_utf8_lossy(text);
            assert_eq!(
                written.lock().unwrap()[0][13..],
                registers,
                "{info} {label}"
            );
            assert_eq!(n, count, "{info} {label}");
        }
    }

    /// Unit-level coverage of the `strtol` base-0 accept/reject set the
    /// drvUser validator depends on (drvModbusAsyn.cpp:398-404).
    #[test]
    fn parse_drvuser_string_len_matches_strtol_base0() {
        assert_eq!(parse_drvuser_string_len("5"), Some(5));
        assert_eq!(parse_drvuser_string_len("0"), Some(0));
        assert_eq!(parse_drvuser_string_len(""), Some(0));
        assert_eq!(parse_drvuser_string_len("0x10"), Some(16));
        assert_eq!(parse_drvuser_string_len("0X1f"), Some(31));
        assert_eq!(parse_drvuser_string_len("010"), Some(8)); // octal
        assert_eq!(parse_drvuser_string_len("+7"), Some(7));
        assert_eq!(parse_drvuser_string_len("abc"), None);
        assert_eq!(parse_drvuser_string_len("5x"), None);
        assert_eq!(parse_drvuser_string_len("-3"), None);
        assert_eq!(parse_drvuser_string_len("-"), None);
        // libcom `strtol`: C `isspace`, the glibc `0b` prefix, nothing
        // converted leaves `endptr` at the blanks, and `len` is an `int`.
        assert_eq!(parse_drvuser_string_len("  "), None);
        assert_eq!(parse_drvuser_string_len("\u{0b}5"), Some(5));
        assert_eq!(parse_drvuser_string_len("0b11"), Some(3));
        if std::ffi::c_long::BITS == 64 {
            assert_eq!(parse_drvuser_string_len("4294967301"), Some(5));
        }
    }

    /// Absolute-mode `read_int32`: the record's asyn `addr` is the absolute
    /// wire address; the accessor issues an individual Modbus request there
    /// and decodes the response — no shared polled buffer is consulted.
    #[test]
    fn absolute_read_int32_issues_request_at_wire_address() {
        // ReadHoldingRegisters response. `read_int32` now issues a fixed
        // 2-register request (C `readInt32`, drvModbusAsyn.cpp:675-676), so the
        // response carries two words; the UINT16 value decodes from the first.
        let pdu = [0x01u8, 0x03, 0x04, 0xBE, 0xEF, 0x00, 0x00];
        let mut driver = test_driver(
            "MB_ABS_RD",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        // Wire address far beyond the 16-word scratch buffer — legal in
        // absolute mode (0..=65535).
        user.addr = 0x2710;
        let v = driver
            .read_int32(&user)
            .expect("absolute read must succeed");
        assert_eq!(v, 0xBEEF);
    }

    /// R50: an absolute-addressing port has no poller, and the statistics once
    /// read 0 forever there. C `doModbusIO` moves them on every I/O
    /// (drvModbusAsyn.cpp:2255/2279/2301), so after one successful absolute
    /// read READ_OK must be 1 and IO_ERRORS 0.
    #[test]
    fn absolute_read_publishes_statistics() {
        let pdu = [0x01u8, 0x03, 0x04, 0xBE, 0xEF, 0x00, 0x00];
        let mut driver = test_driver(
            "MB_ABS_STATS",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("absolute config must build");
        let (data_reason, data_reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(data_reason).with_drv_user(data_reason_du.clone());
        user.addr = 0x2710;
        driver
            .read_int32(&user)
            .expect("absolute read must succeed");

        // The statistics longins read their params (asyn addr 0) on scan.
        let read_ok_reason = driver.base.find_param(PARAM_READ_OK).unwrap();
        let io_errors_reason = driver.base.find_param(PARAM_IO_ERRORS).unwrap();
        assert_eq!(
            driver.read_int32(&AsynUser::new(read_ok_reason)).unwrap(),
            1,
            "READ_OK must be published after an absolute read (R50)"
        );
        assert_eq!(
            driver.read_int32(&AsynUser::new(io_errors_reason)).unwrap(),
            0,
        );
    }

    /// A statistic a record wrote reads back until its own counter moves: C
    /// sets each one's param only at that counter's site (drvModbusAsyn.cpp:
    /// 2205-2341), so a read moves READ_OK and LAST_IO_TIME and leaves the
    /// written WRITE_OK and IO_ERRORS.
    #[test]
    fn a_written_statistic_holds_until_its_counter_moves() {
        let pdu = [0x01u8, 0x03, 0x04, 0xBE, 0xEF, 0x00, 0x00];
        let mut driver = test_driver(
            "MB_STAT_WRITE",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("absolute config must build");
        let stats = [
            PARAM_READ_OK,
            PARAM_WRITE_OK,
            PARAM_IO_ERRORS,
            PARAM_LAST_IO_TIME,
            PARAM_MAX_IO_TIME,
        ]
        .map(|name| driver.base.find_param(name).unwrap());
        for reason in stats {
            driver
                .write_int32(&mut AsynUser::new(reason), 77)
                .expect("a statistic takes asynPortDriver::writeInt32");
        }
        let (data_reason, data_reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(data_reason).with_drv_user(data_reason_du.clone());
        user.addr = 0x2710;
        driver
            .read_int32(&user)
            .expect("absolute read must succeed");

        let read = |driver: &mut ModbusPortDriver, reason| {
            driver.read_int32(&AsynUser::new(reason)).unwrap()
        };
        let s = driver.engine.stats.clone();
        // MAX_IO_TIME moves only past the engine's own maximum, 0 here.
        let max_io = if s.max_io_msec > 0 {
            s.max_io_msec as i32
        } else {
            77
        };
        assert_eq!(
            stats.map(|reason| read(&mut driver, reason)),
            [1, 77, 77, s.last_io_msec as i32, max_io]
        );
    }

    /// R50 error path: C setIntegerParams P_IOErrors inside `doModbusIO` on a
    /// transport failure *before* it returns the error (drvModbusAsyn.cpp:
    /// 2206), so a failed absolute read must still publish IO_ERRORS = 1.
    #[test]
    fn absolute_read_failure_publishes_io_errors() {
        let mut driver = test_driver(
            "MB_ABS_STATS_ERR",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Err(ModbusError::Timeout)])),
        )
        .expect("absolute config must build");
        let (data_reason, data_reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(data_reason).with_drv_user(data_reason_du.clone());
        user.addr = 0x2710;
        driver
            .read_int32(&user)
            .expect_err("a timed-out absolute read must fail");

        let io_errors_reason = driver.base.find_param(PARAM_IO_ERRORS).unwrap();
        let read_ok_reason = driver.base.find_param(PARAM_READ_OK).unwrap();
        assert_eq!(
            driver.read_int32(&AsynUser::new(io_errors_reason)).unwrap(),
            1,
            "IO_ERRORS must be published even on a failed absolute read (R50)"
        );
        assert_eq!(
            driver.read_int32(&AsynUser::new(read_ok_reason)).unwrap(),
            0,
        );
    }

    /// R47: re-enabling the histogram (OFF→ON) must erase stale counts first
    /// (C drvModbusAsyn.cpp:633-641). Disabling, or re-asserting ENABLE while
    /// already on, must NOT clear.
    #[test]
    fn enable_histogram_rising_edge_clears_counts() {
        let mut driver = test_driver(
            "MB_HIST_EN",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("config must build");
        let reason = driver.base.find_param(PARAM_ENABLE_HISTOGRAM).unwrap();
        let mut user = AsynUser::new(reason);

        // Enable, then stash a count as if an I/O had been timed.
        driver.write_uint32_digital(&mut user, 1, 0xFFFF).unwrap();
        driver.engine.stats.histogram[3] = 5;
        // Re-asserting ENABLE while already on must NOT clear (no rising edge).
        driver.write_uint32_digital(&mut user, 1, 0xFFFF).unwrap();
        assert_eq!(driver.engine.stats.histogram[3], 5);
        // Disabling must NOT clear (C clears only on the OFF→ON edge).
        driver.write_uint32_digital(&mut user, 0, 0xFFFF).unwrap();
        assert_eq!(driver.engine.stats.histogram[3], 5);
        // OFF→ON re-enable must erase the stale count.
        driver.write_uint32_digital(&mut user, 1, 0xFFFF).unwrap();
        assert_eq!(driver.engine.stats.histogram[3], 0);
        assert!(driver.engine.stats.histogram_enabled);
    }

    /// R48: changing HISTOGRAM_BIN_TIME must set the (clamped) bin width and
    /// erase the existing counts, which no longer map to the new bins
    /// (C drvModbusAsyn.cpp:794-803).
    #[test]
    fn histogram_bin_time_change_clears_counts() {
        let mut driver = test_driver(
            "MB_HIST_BIN",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("config must build");
        let reason = driver.base.find_param(PARAM_HISTOGRAM_BIN_TIME).unwrap();
        let mut user = AsynUser::new(reason);
        driver.engine.stats.histogram[7] = 9;

        driver.write_int32(&mut user, 5).unwrap();
        assert_eq!(driver.engine.stats.histogram_ms_per_bin, 5);
        assert_eq!(driver.engine.stats.histogram[7], 0, "counts must be erased");

        // A value below 1 clamps to 1 (C `if (histogramMsPerBin_ < 1) = 1`).
        driver.engine.stats.histogram[7] = 4;
        driver.write_int32(&mut user, 0).unwrap();
        assert_eq!(driver.engine.stats.histogram_ms_per_bin, 1);
        assert_eq!(driver.engine.stats.histogram[7], 0);
    }

    /// R49: READ_HISTOGRAM and HISTOGRAM_TIME_AXIS must serve a Float64 array
    /// binding (aai/waveform FTVL=DOUBLE), not only the LONG path — C
    /// `readFloat64Array` serves both (drvModbusAsyn.cpp:1181-1191).
    #[test]
    fn read_float64_array_serves_histogram() {
        let mut driver = test_driver(
            "MB_HIST_F64",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("config must build");
        driver.engine.stats.histogram_ms_per_bin = 4;
        driver.engine.stats.histogram[0] = 11;
        driver.engine.stats.histogram[2] = 22;

        let hist_reason = driver.base.find_param(PARAM_READ_HISTOGRAM).unwrap();
        let axis_reason = driver.base.find_param(PARAM_HISTOGRAM_TIME_AXIS).unwrap();

        let mut hbuf = [0.0f64; 5];
        let n = driver
            .read_float64_array(&AsynUser::new(hist_reason), &mut hbuf)
            .unwrap();
        assert_eq!(n, 5);
        assert_eq!(hbuf[0], 11.0);
        assert_eq!(hbuf[2], 22.0);

        let mut abuf = [0.0f64; 5];
        let n = driver
            .read_float64_array(&AsynUser::new(axis_reason), &mut abuf)
            .unwrap();
        assert_eq!(n, 5);
        // axis[i] = i * bin, bin = 4.
        assert_eq!(abuf, [0.0, 4.0, 8.0, 12.0, 16.0]);
    }

    /// R46: a POLL_DELAY write (the poll_delay.template `ao`, in seconds) must
    /// succeed and retune the live poll period, not error out through
    /// `datatype_of`. C `writeFloat64` sets `pollDelay_` and signals the poller
    /// (drvModbusAsyn.cpp:1094-1099).
    ///
    /// Finding 5: the cell carries C's own `double`. The old millisecond `as
    /// u64` truncation gave three distinct inputs the same stored 0 — an
    /// operator's on-demand `caput 0`, a legitimate sub-millisecond period,
    /// and `caput nan` (`f64::max` returns the other operand for NaN) — and 0
    /// then meant free-run rather than C's block-until-signalled.
    #[test]
    fn poll_delay_write_keeps_the_value_the_poller_tests() {
        let mut driver = test_driver(
            "MB_POLL_DELAY",
            test_config(0, 16),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("config must build");
        let stored = |d: &ModbusPortDriver| f64::from_bits(d.poll_delay.load(Ordering::Relaxed));
        // Initial period seeded from test_config = 100 ms.
        assert_eq!(stored(&driver), 0.1);
        let reason = driver.base.find_param(PARAM_POLL_DELAY).unwrap();
        let mut user = AsynUser::new(reason);
        driver
            .write_float64(&mut user, 2.5)
            .expect("POLL_DELAY write must succeed");
        assert_eq!(stored(&driver), 2.5);

        // A sub-millisecond period survives as itself and stays a timed wait.
        driver.write_float64(&mut user, 0.0002).unwrap();
        assert_eq!(stored(&driver), 0.0002);
        assert_eq!(
            poll_period(stored(&driver)),
            Some(Duration::from_micros(200)),
            "a sub-millisecond period is still a timed wait, not on-demand"
        );

        // Zero, negative and NaN all fail C's `pollDelay_ > 0.0` and are
        // therefore the same block-until-signalled mode — but they stay
        // distinguishable in the cell instead of collapsing onto one integer.
        for v in [0.0, -1.0, f64::NAN] {
            driver.write_float64(&mut user, v).unwrap();
            assert_eq!(
                poll_period(stored(&driver)),
                None,
                "{v} must select block-until-signalled"
            );
        }
    }

    /// Finding 5: `caput POLL_DELAY 0` is C's on-demand mode — `readPoller`
    /// blocks on `epicsEventWait` (drvModbusAsyn.cpp:1634) and runs one cycle
    /// per signal. The port turned it into a max-rate loop that saturated the
    /// link and starved every other master on the bus.
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_zero_poll_delay_blocks_until_signalled_instead_of_free_running() {
        let good = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let responses: Vec<crate::error::ModbusResult<Vec<u8>>> =
            (1..=64u16).map(|t| Ok(tcp_response(t, &good))).collect();
        let transport = ReplayTransport::new(responses);
        let written = transport.written_handle();
        let driver = test_driver(
            "MB_ONDEMAND",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("config must build");
        let read_reason = driver.read_reason;
        let poll_delay = driver.poll_delay.clone();
        let poll_wake = driver.poll_wake.clone();
        let poll_backoff = driver.poll_backoff.clone();
        let fanout_pending = driver.fanout_pending.clone();
        // The on-demand configuration: `drvModbusAsynConfigure(... pollMsec=0)`.
        poll_delay.store(0.0f64.to_bits(), Ordering::Relaxed);

        let (runtime, _jh) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
            .expect("runtime must start");
        let handle = runtime.port_handle().clone();
        let poller = tokio::spawn(read_poller(
            handle,
            read_reason,
            poll_delay,
            poll_wake.clone(),
            poll_backoff,
            fanout_pending,
        ));

        // An hour of virtual time with nothing to wake the poller. A free-run
        // loop empties the 64-frame queue in the first few iterations.
        tokio::time::advance(Duration::from_secs(3600)).await;
        for _ in 0..64 {
            tokio::task::yield_now().await;
        }
        assert_eq!(
            written.lock().unwrap().len(),
            0,
            "a zero poll delay must issue no transaction until it is signalled"
        );

        // One signal, one cycle — C's `epicsEventSignal` from the P_PollDelay
        // write (drvModbusAsyn.cpp:1098).
        poll_wake.notify_one();
        // The port actor runs on its own OS thread, so the cycle completes
        // when that thread gets there, not after a fixed number of yields on
        // this one; wait on the write itself with a bound that only trips on
        // a genuinely dead poller.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        while written.lock().unwrap().is_empty() {
            assert!(
                Instant::now() < deadline,
                "the signalled poller never issued its cycle"
            );
            tokio::task::yield_now().await;
        }
        assert_eq!(
            written.lock().unwrap().len(),
            1,
            "one signal must produce exactly one poll cycle"
        );

        poller.abort();
        runtime.shutdown();
    }

    /// An iocsh `CommandContext` for driving a command handler directly. The
    /// Modbus configure handler uses neither the database nor the bridge; it
    /// needs the context only to satisfy `CommandHandler::call`.
    fn make_ctx() -> epics_base_rs::server::iocsh::registry::CommandContext {
        epics_base_rs::server::iocsh::registry::CommandContext::new(
            Arc::new(epics_base_rs::server::database::PvDatabase::new()),
            epics_base_rs::runtime::task::BlockingBridge::capture(),
        )
    }

    /// `drvModbusAsyn` derives from `asynPortDriver`, so a configure whose
    /// `registerPort` is refused prints C's two stdout lines — the manager's
    /// `already registered` (asynManager.c:2056) and the constructor's
    /// (asynPortDriver.cpp:4036-4040) — and the command fails as a C++ throw.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_duplicate_modbus_port_prints_the_two_register_port_lines() {
        use epics_base_rs::server::iocsh::registry::ArgValue;
        const TEST: &str = "ioc::tests::a_duplicate_modbus_port_prints_the_two_register_port_lines";
        if own_process::is_child() {
            record_interpose(
                "OCTET_DUPLINE",
                InterposeSettings {
                    link: LinkType::Rtu,
                    timeout: crate::driver::READ_TIMEOUT,
                    write_delay: Duration::ZERO,
                },
            );
            let octet = BufferedOctetPort {
                base: PortDriverBase::new(
                    "OCTET_DUPLINE",
                    1,
                    PortFlags::default(),
                    InterfaceMask::OCTET,
                    InterfaceMask::NONE,
                ),
                pending: Arc::new(Mutex::new(std::collections::VecDeque::new())),
                replies: Default::default(),
                written: Arc::new(Mutex::new(Vec::new())),
            };
            let (octet_rt, _jh) = create_port_runtime_unclaimed(octet, RuntimeConfig::default())
                .expect("octet runtime must start");
            asyn_rs::asyn_record::register_port(
                "OCTET_DUPLINE",
                octet_rt.port_handle().clone(),
                &asyn_rs::registry::open_owner(),
            )
            .expect("the octet port must publish");
            let handler = ModbusConfigHandler {
                handle: tokio::runtime::Handle::current(),
            };
            let args = [
                ArgValue::String("MB_DUPLINE".into()),
                ArgValue::String("OCTET_DUPLINE".into()),
                ArgValue::Int(1),
                ArgValue::Int(3),
                ArgValue::Int(0),
                ArgValue::Int(4),
                ArgValue::String("UINT16".into()),
                ArgValue::Int(0),
            ];
            handler.call(&args, &make_ctx()).expect("first configure");
            println!(
                "SECOND={}",
                matches!(
                    handler.call(&args, &make_ctx()),
                    Ok(epics_base_rs::server::iocsh::registry::CommandOutcome::Failed)
                )
            );
            return;
        }
        let mut child = own_process::Child::new(TEST);
        child.command().env("NO_COLOR", "1");
        let out = child.output();
        let stdout = String::from_utf8_lossy(&out.stdout);
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "{stdout}{stderr}");
        // iocsh's report of the constructor's throw (iocsh.cpp:1275-1279).
        assert!(
            stderr
                .lines()
                .any(|l| l == "C++ error: asynPortDriver:asynPortDriver ERROR: Can't register port: MB_DUPLINE"),
            "{stderr}"
        );
        let lines: Vec<&str> = stdout.lines().collect();
        let at = lines
            .iter()
            .position(|l| *l == "asynCommon:registerDriver MB_DUPLINE already registered")
            .unwrap_or_else(|| panic!("no already-registered line:\n{stdout}"));
        assert_eq!(
            lines.get(at + 1).copied(),
            Some("asynPortDriver:asynPortDriver ERROR: Can't register port: MB_DUPLINE"),
            "{stdout}"
        );
        assert!(lines.contains(&"SECOND=true"), "{stdout}");
    }

    /// C checks the function, the length and the octet port in the
    /// constructor body, after its base registered the port
    /// (drvModbusAsyn.cpp:259-305), and Configure returns asynSuccess anyway
    /// (:3134-3140). The port stays registered with `initialized_` false: a
    /// second Configure is refused, and a record's drvUserCreate is disabled
    /// (:353-356). The data-type lookup runs before the constructor
    /// (:3117-3133), so its refusal leaves the name free.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_constructor_refusal_keeps_the_port_registered_and_disabled() {
        use epics_base_rs::server::iocsh::registry::{ArgValue, CommandOutcome};
        const TEST: &str =
            "ioc::tests::a_constructor_refusal_keeps_the_port_registered_and_disabled";
        let configure = |port: &str, octet: &str, function: i64, data_type: &str| {
            ModbusConfigHandler {
                handle: tokio::runtime::Handle::current(),
            }
            .call(
                &[
                    ArgValue::String(port.into()),
                    ArgValue::String(octet.into()),
                    ArgValue::Int(1),
                    ArgValue::Int(function),
                    ArgValue::Int(0),
                    ArgValue::Int(4),
                    ArgValue::String(data_type.into()),
                    ArgValue::Int(0),
                ],
                &make_ctx(),
            )
        };
        if own_process::is_child() {
            // A port without asynOctet fails the first connect
            // (drvModbusAsyn.cpp:294); every port has asynCommon
            // (asynPortDriver.cpp:4015).
            struct Declared(PortDriverBase);
            impl PortDriver for Declared {
                fn base(&self) -> &PortDriverBase {
                    &self.0
                }
                fn base_mut(&mut self) -> &mut PortDriverBase {
                    &mut self.0
                }
            }
            let driver = Declared(PortDriverBase::new(
                "OCTET_NO_OCTET",
                1,
                PortFlags::default(),
                InterfaceMask::OPTION,
                InterfaceMask::NONE,
            ));
            let (rt, _jh) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
                .expect("octet runtime must start");
            asyn_rs::asyn_record::register_port(
                "OCTET_NO_OCTET",
                rt.port_handle().clone(),
                &asyn_rs::registry::open_owner(),
            )
            .expect("the octet port must publish");
            for (port, octet, function) in [
                ("MB_HALF_FN", "NO_SUCH_OCTET", 99),
                ("MB_HALF_OCTET", "NO_SUCH_OCTET", 3),
                ("MB_HALF_NO_OCTET", "OCTET_NO_OCTET", 3),
            ] {
                assert!(matches!(
                    configure(port, octet, function, "UINT16"),
                    Ok(CommandOutcome::Continue)
                ));
                let handle = asyn_rs::asyn_record::get_port(port)
                    .expect("the half-built port stays registered")
                    .handle
                    .clone();
                let refused = handle
                    .drv_user_create(&DrvUserRequest::new("UINT16", 0))
                    .await
                    .expect_err("drvUserCreate on a half-built port");
                assert_eq!(refused.status(), AsynStatus::Disabled, "{refused}");
            }
            println!("SECOND");
            let second = configure("MB_HALF_FN", "NO_SUCH_OCTET", 99, "UINT16");
            assert!(matches!(second, Ok(CommandOutcome::Failed)));
            println!("BADTYPE");
            assert!(configure("MB_HALF_TYPE", "NO_SUCH_OCTET", 3, "NONSENSE").is_err());
            assert!(asyn_rs::asyn_record::get_port("MB_HALF_TYPE").is_none());
            assert!(asyn_rs::manager::claim_port_driver("MB_HALF_TYPE").is_ok());
            return;
        }
        let mut child = own_process::Child::new(TEST);
        child.command().env("NO_COLOR", "1");
        let out = child.output();
        let stdout = String::from_utf8_lossy(&out.stdout);
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "{stdout}{stderr}");
        for line in [
            "drvModbusAsyn::drvModbusAsyn port MB_HALF_FN unsupported Modbus function 99",
            "drvModbusAsyn::drvModbusAsyn port MB_HALF_OCTET can't connect to asynOctet on Octet server NO_SUCH_OCTET.",
            "drvModbusAsyn::drvModbusAsyn port MB_HALF_NO_OCTET can't connect to asynOctet on Octet server OCTET_NO_OCTET.",
        ] {
            assert!(
                stderr.lines().any(|l| l.ends_with(line)),
                "{line}\n{stderr}"
            );
        }
        let second = stdout.split_once("SECOND\n").expect("the child ran").1;
        let lines: Vec<&str> = second.lines().collect();
        assert_eq!(
            lines[..2],
            [
                "asynCommon:registerDriver MB_HALF_FN already registered",
                "asynPortDriver:asynPortDriver ERROR: Can't register port: MB_HALF_FN",
            ],
            "{stdout}"
        );
    }

    /// Finding 6: C creates the read-poller thread on `needReadThread` alone
    /// (drvModbusAsyn.cpp:319-332) — there is no poll-delay term — and the
    /// `P_PollDelay` write signals it precisely because the thread "might have
    /// a long poll time, or not be polling at all" (:1093-1099). A `pollMsec=0`
    /// read port is therefore a live thread parked on `epicsEventWait` that a
    /// later `caput <port>:POLL_DELAY` starts. Gating the spawn on the initial
    /// delay leaves that signal with no receiver and the port dead for the life
    /// of the IOC.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_zero_poll_delay_read_port_starts_when_poll_delay_is_written() {
        use epics_base_rs::server::iocsh::registry::ArgValue;

        record_interpose(
            "OCTET_LATESTART",
            InterposeSettings {
                link: LinkType::Rtu,
                timeout: crate::driver::READ_TIMEOUT,
                write_delay: Duration::ZERO,
            },
        );
        let requests: WriteLog = Arc::new(Mutex::new(Vec::new()));
        let reply = rtu_response(&[0x01, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4]);
        let octet = BufferedOctetPort {
            base: PortDriverBase::new(
                "OCTET_LATESTART",
                1,
                PortFlags::default(),
                InterfaceMask::OCTET,
                InterfaceMask::NONE,
            ),
            pending: Arc::new(Mutex::new(std::collections::VecDeque::new())),
            replies: (0..64).map(|_| reply.clone()).collect(),
            written: Arc::clone(&requests),
        };
        let (octet_rt, _jh) = create_port_runtime_unclaimed(octet, RuntimeConfig::default())
            .expect("octet runtime must start");
        asyn_rs::asyn_record::register_port(
            "OCTET_LATESTART",
            octet_rt.port_handle().clone(),
            &asyn_rs::registry::open_owner(),
        )
        .expect("the octet port must publish");

        // `drvModbusAsynConfigure MB_LATESTART OCTET_LATESTART 1 3 0 4 UINT16 0`
        // — the last argument is C's `pollMsec`.
        let handler = ModbusConfigHandler {
            handle: tokio::runtime::Handle::current(),
        };
        handler
            .call(
                &[
                    ArgValue::String("MB_LATESTART".into()),
                    ArgValue::String("OCTET_LATESTART".into()),
                    ArgValue::Int(1),
                    ArgValue::Int(3),
                    ArgValue::Int(0),
                    ArgValue::Int(4),
                    ArgValue::String("UINT16".into()),
                    ArgValue::Int(0),
                ],
                &make_ctx(),
            )
            .expect("drvModbusAsynConfigure must succeed");

        // On-demand means on-demand: no traffic until the port is told to poll.
        for _ in 0..64 {
            tokio::task::yield_now().await;
        }
        assert!(
            requests.lock().unwrap().is_empty(),
            "a pollMsec=0 port must not poll before it is signalled"
        );

        let mb = asyn_rs::asyn_record::get_port("MB_LATESTART")
            .expect("the Modbus port must be published")
            .handle
            .clone();
        let reason = mb
            .drv_user_create(&DrvUserRequest::new(PARAM_POLL_DELAY, 0))
            .await
            .expect("POLL_DELAY must resolve");
        mb.write_float64(reason, 0, 0.05)
            .await
            .expect("the POLL_DELAY write must land");

        // The write signals the poller, which must exist to hear it.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        while requests.lock().unwrap().is_empty() {
            assert!(
                Instant::now() < deadline,
                "writing POLL_DELAY never started the port: no poller was spawned"
            );
            tokio::task::yield_now().await;
        }

        octet_rt.shutdown();
    }

    /// Absolute-mode `read_octet` for a single-byte string encoding
    /// (`StringHigh`): C `readPlcString` (drvModbusAsyn.cpp:3001-3052) consumes
    /// exactly one register per character for `dataTypeStringHigh`, so
    /// `readOctet` (drvModbusAsyn.cpp:1464-1465) requests `min(maxChars,
    /// modbusLength_)` registers — one per char. A 10-char read must request
    /// 10 registers and return the full 10-char string, not a half-length one.
    #[test]
    fn absolute_read_octet_single_byte_string_reads_full_length() {
        // 10 ReadHoldingRegisters words, each high byte one ASCII char of
        // "ABCDEFGHIJ". Response PDU: fc 0x03, byte_count 20, then 10 words.
        let chars = b"ABCDEFGHIJ";
        let mut pdu = vec![0x01u8, 0x03, (chars.len() * 2) as u8];
        for &c in chars {
            pdu.push(c); // high byte = char (StringHigh)
            pdu.push(0x00); // low byte unused
        }
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 64);
        cfg.data_type = ModbusDataType::StringHigh;
        let mut driver = test_driver("MB_ABS_STR", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x3000;
        // The record buffer (`NELM`) holds 10 chars.
        let mut buf = [0u8; 10];
        let read = driver.read_octet(&user, &mut buf);
        read.status.expect("absolute octet read must succeed");
        let n = read.nbytes_transferred;
        // Full 10-char string, not truncated to 5 by a `div_ceil(2)` request.
        assert_eq!(n, 10, "single-byte string must read all 10 chars");
        assert_eq!(&buf, b"ABCDEFGHIJ");
        // The on-wire request must ask for 10 registers (one per char),
        // matching C `min(maxChars, modbusLength_)` — not 5.
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute read request");
        // TCP frame: 6-byte MBAP header, then PDU
        // [slave, fcode, addr_hi, addr_lo, count_hi, count_lo].
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x03, 0x30, 0x00, 0x00, 0x0A],
            "request must target wire addr 0x3000 with a 10-register count"
        );
    }

    /// `io_read_octet` must report `ASYN_EOM_CNT` even when the decoded
    /// string is SHORTER than the record buffer — mirroring C `readOctet`
    /// (drvModbusAsyn.cpp:1480) which sets `*eomReason = ASYN_EOM_CNT`
    /// unconditionally. The generic `PortDriver` synthesis would return `empty`
    /// here because the buffer did not fill (R55).
    #[test]
    fn read_octet_eom_always_flags_cnt_for_short_string() {
        // High bytes spell "ABCD\0FGHIJ": the embedded NUL truncates the
        // decoded string to 4 chars, well under the 10-char buffer.
        let chars = b"ABCD\0FGHIJ";
        let mut pdu = vec![0x01u8, 0x03, (chars.len() * 2) as u8];
        for &c in chars {
            pdu.push(c); // high byte = char (StringHigh)
            pdu.push(0x00); // low byte unused
        }
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let mut cfg = test_config(-1, 64);
        cfg.data_type = ModbusDataType::StringHigh;
        let mut driver = test_driver("MB_ABS_STR_EOM", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x3000;
        let mut buf = [0u8; 10];
        let r = driver.io_read_octet(&user, &mut buf);
        r.status.expect("absolute octet read must succeed");
        let (n, eom) = (r.nbytes_transferred, r.eom_reason);
        assert_eq!(n, 4, "string truncates at the embedded NUL to 4 chars");
        assert!(n < buf.len(), "test must exercise the not-full-buffer case");
        assert_eq!(
            eom,
            EomReason::CNT | EomReason::LEFT_IN_PORT,
            "modbus octet read must always flag ASYN_EOM_CNT (R55)"
        );
        assert_eq!(&buf[..4], b"ABCD");
    }

    /// Absolute-mode `read_int32` issues a fixed-length request of
    /// `min(2, modbusLength_)` = 2 registers, matching C `readInt32`
    /// (drvModbusAsyn.cpp:675-676) — independent of the record's data type
    /// width (here `UInt16`, whose `register_count()` is 1).
    #[test]
    fn absolute_read_int32_issues_fixed_two_register_request() {
        // ReadHoldingRegisters response for two words.
        let pdu = [0x01u8, 0x03, 0x04, 0xBE, 0xEF, 0x00, 0x00];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        let mut driver = test_driver(
            "MB_ABS_I32_LEN",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x2710;
        driver
            .read_int32(&user)
            .expect("absolute read must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute read request");
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x03, 0x27, 0x10, 0x00, 0x02],
            "read_int32 must request a fixed 2-register count (C min(2,len))"
        );
    }

    /// Absolute-mode `read_float64` issues a fixed-length request of
    /// `min(4, modbusLength_)` = 4 registers, matching C `readFloat64`
    /// (drvModbusAsyn.cpp:982-983).
    #[test]
    fn absolute_read_float64_issues_fixed_four_register_request() {
        // ReadHoldingRegisters response for four words.
        let pdu = [0x01u8, 0x03, 0x08, 0, 0, 0, 0, 0, 0, 0, 0];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 16);
        cfg.data_type = ModbusDataType::Float64Le;
        let mut driver = test_driver("MB_ABS_F64_LEN", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Float64Le);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x2710;
        driver
            .read_float64(&user)
            .expect("absolute read must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute read request");
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x03, 0x27, 0x10, 0x00, 0x04],
            "read_float64 must request a fixed 4-register count (C min(4,len))"
        );
    }

    /// Absolute-mode `read_int32_array` with a record array length
    /// (`buf.len()`) smaller than `config.length`: C `readInt32Array`
    /// (drvModbusAsyn.cpp:1294-1295) issues
    /// `doModbusIO(..., std::min((int)maxChans, modbusLength_))`, so the
    /// on-wire request must ask for `min(buf.len(), config.length)` registers
    /// — not the bare `config.length`, which would over-read. With a 4-element
    /// record buffer and `config.length` 16, the request count must be 4.
    #[test]
    fn absolute_read_int32_array_request_clamps_to_record_array_length() {
        // ReadHoldingRegisters response for four words: 0x0001..=0x0004.
        let pdu = [
            0x01u8, 0x03, 0x08, 0x00, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x04,
        ];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        // `config.length` 16 is larger than the 4-element record buffer.
        let mut driver = test_driver(
            "MB_ABS_I32ARR_LEN",
            test_config(-1, 16),
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x2710;
        // Record array length (`NELM` / `maxChans`) is 4, below config.length.
        let mut buf = [0i32; 4];
        let n = driver
            .read_int32_array(&user, &mut buf)
            .expect("absolute int32-array read must succeed");
        assert_eq!(n, 4, "all 4 record-buffer elements must decode");
        assert_eq!(buf, [1, 2, 3, 4], "decoded values from response offset 0");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute read request");
        // The on-wire request must ask for 4 registers — min(buf.len()=4,
        // config.length=16) — matching C `min(maxChans, modbusLength_)`.
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x03, 0x27, 0x10, 0x00, 0x04],
            "request count must be min(buf.len(), config.length) = 4, not 16"
        );
    }

    /// Absolute-mode `write_int32`: the record's asyn `addr` is the wire
    /// address; the accessor issues an individual write request there. A wire
    /// address beyond the parameter table must not fault on a cache update.
    #[test]
    fn absolute_write_int32_issues_request_at_wire_address() {
        // WriteSingleRegister echo response.
        let pdu = [0x01u8, 0x06, 0x27, 0x10, 0x12, 0x34];
        let mut cfg = test_config(-1, 4);
        cfg.function = ModbusFunctionCode::WriteSingleRegister;
        let mut driver = test_driver(
            "MB_ABS_WR",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        // Wire address 0x2710 is well past the 4-word scratch buffer and past
        // the parameter table — the write must still succeed.
        user.addr = 0x2710;
        driver
            .write_int32(&mut user, 0x1234)
            .expect("absolute write must succeed");
    }

    /// Finding 3: after a failed poll every relative-mode read accessor must
    /// report the poller's status, not re-serve the pre-outage cache. C gates
    /// all seven on `ioStatus_` before touching `data_` (fourteen sites, two
    /// arms each); the port had the gate on none of them, so a record on its
    /// own `SCAN` period held its last good value with `NO_ALARM` for the
    /// whole outage. One case per accessor, on all three boundaries: poll
    /// succeeded, poll failed, poll recovered. Recovery is its own boundary
    /// because a gate that latches on the first failure and never clears
    /// satisfies the first two on its own.
    #[test]
    fn every_relative_read_reports_a_failed_poll_instead_of_the_stale_cache() {
        let good = [
            0x01u8, 0x03, 0x08, 0x11, 0x11, 0x22, 0x22, 0x33, 0x33, 0x44, 0x44,
        ];
        let recovered = [
            0x01u8, 0x03, 0x08, 0x55, 0x55, 0x66, 0x66, 0x77, 0x77, 0x88, 0x88,
        ];
        let driver = test_driver(
            "MB_IOSTATUS",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &good)),
                Err(ModbusError::Timeout),
                Ok(tcp_response(3, &recovered)),
            ])),
        )
        .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut driver = driver;
        let user = AsynUser::new(reason)
            .with_drv_user(reason_du.clone())
            .with_addr(0);

        // Boundary A — the poll succeeded: every accessor serves the block.
        driver.poll_cycle().expect("the first poll must run");
        assert_eq!(driver.read_int32(&user).unwrap(), 0x1111);
        assert_eq!(driver.read_int64(&user).unwrap(), 0x1111);
        assert_eq!(driver.read_float64(&user).unwrap(), 4369.0);
        assert_eq!(driver.read_uint32_digital(&user, 0xFFFF).unwrap(), 0x1111);
        let mut i32s = [0i32; 4];
        assert_eq!(driver.read_int32_array(&user, &mut i32s).unwrap(), 4);
        let mut f64s = [0f64; 4];
        assert_eq!(driver.read_float64_array(&user, &mut f64s).unwrap(), 4);
        let (string_reason, string_reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let string_user = AsynUser::new(string_reason)
            .with_drv_user(string_reason_du.clone())
            .with_addr(0);
        let mut octets = [0u8; 4];
        driver
            .read_octet(&string_user, &mut octets)
            .status
            .expect("a string read must serve the block too");

        // Boundary B — the poll failed: every one of the seven reports it.
        driver
            .poll_cycle()
            .expect("a failed poll is port state, not an Err");
        // The stale block is physically still there: the gate is what keeps it
        // from a record, not an eviction. Asserting this pins which of the two
        // mechanisms the test is exercising.
        assert_eq!(
            driver.engine.data()[0],
            0x1111,
            "a failed poll must leave the previous block in the cache"
        );
        let failed = |r: AsynResult<()>| match r {
            Err(AsynError::Status { status, .. }) => status,
            other => panic!("a read after a failed poll must carry the poll status: {other:?}"),
        };
        assert_eq!(
            failed(driver.read_int32(&user).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_int64(&user).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_float64(&user).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_uint32_digital(&user, 0xFFFF).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_int32_array(&user, &mut i32s).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_float64_array(&user, &mut f64s).map(|_| ())),
            AsynStatus::Timeout
        );
        assert_eq!(
            failed(driver.read_octet(&string_user, &mut octets).status),
            AsynStatus::Timeout
        );

        // Boundary C — the poll recovered: every accessor opens again, and on
        // the new block rather than the one it was refusing to serve.
        driver.poll_cycle().expect("the recovering poll must run");
        assert_eq!(driver.io_status, AsynStatus::Success);
        assert_eq!(driver.read_int32(&user).unwrap(), 0x5555);
        assert_eq!(driver.read_int64(&user).unwrap(), 0x5555);
        assert_eq!(driver.read_float64(&user).unwrap(), 21845.0);
        assert_eq!(driver.read_uint32_digital(&user, 0xFFFF).unwrap(), 0x5555);
        assert_eq!(driver.read_int32_array(&user, &mut i32s).unwrap(), 4);
        assert_eq!(i32s[0], 0x5555);
        assert_eq!(driver.read_float64_array(&user, &mut f64s).unwrap(), 4);
        assert_eq!(f64s[0], 21845.0);
        driver
            .read_octet(&string_user, &mut octets)
            .status
            .expect("a string read must serve the recovered block too");
    }

    /// Finding 4: a write-function port has no poller, so C seeds its cache
    /// with one `readOnce` at construction and, where it does not run one,
    /// leaves `ioStatus_` at its `asynError` initial value
    /// (`drvModbusAsyn.cpp:171`, `:312-317`). The port did neither, so an
    /// output record's initial readback was a fabricated 0 with
    /// `asynSuccess` — which the record then wrote back to the live PLC
    /// register. Three boundaries: readOnce ran, readOnce skipped, and a read
    /// port before its first poll.
    #[test]
    fn a_write_port_seeds_from_the_plc_and_never_serves_a_fabricated_zero() {
        // Boundary A — pollMsec != 0: the readOnce runs and the readback is
        // the PLC's value, not 0.
        let mut cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 4);
        cfg.poll_delay = Duration::from_millis(100);
        let mut driver = test_driver(
            "MB_READONCE",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(
                1,
                &read_once_reply(4, 0x1234),
            ))])),
        )
        .expect("a write config must build");
        let reason = driver.data_reason;
        let user = AsynUser::new(reason).with_addr(0);
        assert_eq!(driver.read_int32(&user).expect("seeded readback"), 0x1234);

        // Boundary B — pollMsec == 0: C runs no readOnce and every read stays
        // in error rather than handing out the zeroed buffer.
        let mut driver = test_driver(
            "MB_NO_READONCE",
            write_config(ModbusFunctionCode::WriteMultipleRegisters, 4),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("a write config must build");
        let reason = driver.data_reason;
        let user = AsynUser::new(reason).with_addr(0);
        assert!(
            driver.read_int32(&user).is_err(),
            "an unseeded write port must not serve its zeroed cache"
        );

        // Boundary C — a read port before its first poll is the same rule:
        // C `ioStatus_` starts asynError, so nothing serves the zeros.
        let mut driver = test_driver(
            "MB_UNPOLLED",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("a read config must build");
        let reason = driver.data_reason;
        let user = AsynUser::new(reason).with_addr(0);
        assert!(
            driver.read_int32(&user).is_err(),
            "a read port must not serve its cache before the first poll"
        );
    }

    /// In absolute mode `poll_cycle` is a no-op: there is no polled block.
    #[test]
    fn absolute_poll_cycle_is_noop() {
        let mut driver = test_driver(
            "MB_ABS_POLL",
            test_config(-1, 8),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("absolute config must build");
        // No transport traffic is consumed — a no-op cannot time out.
        driver
            .poll_cycle()
            .expect("absolute poll_cycle must be a no-op, not error");
    }

    /// Absolute-mode `write_int32_array` with a record array longer than
    /// `config.length`: C `writeInt32Array` (drvModbusAsyn.cpp:1412-1417)
    /// converts inside `for (i=0; i<maxChans && outIndex<modbusLength_; i++)`,
    /// so it emits whole elements only while `outIndex < modbusLength_` and
    /// truncates the on-wire write at `modbusLength_`. With INT32 (2 registers
    /// per element) and `config.length` 4, a 6-element record array must write
    /// exactly 2 whole elements = 4 registers, not all 12 registers.
    #[test]
    fn absolute_write_int32_array_request_clamps_to_modbus_length() {
        // WriteMultipleRegisters echo response: slave, fc 0x10, address,
        // quantity (4 registers).
        let pdu = [0x01u8, 0x10, 0x27, 0x10, 0x00, 0x04];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        // `config.length` 4 registers — smaller than the 6-element INT32
        // record array (12 registers).
        let mut cfg = test_config(-1, 4);
        cfg.function = ModbusFunctionCode::WriteMultipleRegisters;
        let mut driver = test_driver(
            "MB_ABS_WI32ARR_LEN",
            cfg,
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x2710;
        // 6 INT32 elements = 12 registers; only 2 elements (4 registers) fit.
        let data = [1i32, 2, 3, 4, 5, 6];
        driver
            .write_int32_array(&user, &data)
            .expect("absolute int32-array write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute write request");
        // TCP frame: 7-byte MBAP, then PDU [unit, fc=0x10, addr_hi, addr_lo,
        // qty_hi, qty_lo, byte_count, data...]. Quantity must be 4 registers.
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x10, 0x27, 0x10, 0x00, 0x04],
            "on-wire register count must be capped at config.length = 4"
        );
        // byte_count = 4 registers * 2 = 8; data begins at frame offset 13,
        // so the frame ends at 13 + 8 = 21 bytes — only 4 registers on wire.
        assert_eq!(frames[0][12], 0x08, "byte count must be 8 (4 registers)");
        assert_eq!(frames[0].len(), 21, "frame carries only 4 registers");
    }

    /// Absolute-mode `write_float64_array` with a record array longer than
    /// `config.length`: C `writeFloat64Array` (drvModbusAsyn.cpp:1242-1247)
    /// uses the same `for (i=0; i<maxChans && outIndex<modbusLength_; i++)`
    /// guard. FLOAT64 is 4 registers per element. With `config.length` 6, the
    /// first element starts at `outIndex` 0 (< 6) and is written whole
    /// (`outIndex` -> 4); the second starts at 4 (< 6) and is also written
    /// whole (`outIndex` -> 8); the third starts at 8 (>= 6) so the loop
    /// stops. The wire write is 2 whole elements = 8 registers — note this
    /// exceeds `config.length` because C emits a whole element once its start
    /// index passes the guard.
    #[test]
    fn absolute_write_float64_array_request_clamps_to_modbus_length() {
        // WriteMultipleRegisters echo response: 8 registers.
        let pdu = [0x01u8, 0x10, 0x27, 0x10, 0x00, 0x08];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 6);
        cfg.function = ModbusFunctionCode::WriteMultipleRegisters;
        let mut driver = test_driver(
            "MB_ABS_WF64ARR_LEN",
            cfg,
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Float64Le);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x2710;
        // 4 FLOAT64 elements = 16 registers; only 2 whole elements fit (the
        // second starts at outIndex 4, still < config.length 6).
        let data = [1.0f64, 2.0, 3.0, 4.0];
        driver
            .write_float64_array(&user, &data)
            .expect("absolute float64-array write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one absolute write request");
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x10, 0x27, 0x10, 0x00, 0x08],
            "on-wire register count must be 2 whole FLOAT64 elements = 8"
        );
        // byte_count = 8 registers * 2 = 16; data begins at frame offset 13,
        // so the frame ends at 13 + 16 = 29 bytes.
        assert_eq!(frames[0][12], 0x10, "byte count must be 16 (8 registers)");
        assert_eq!(frames[0].len(), 29, "frame carries only 8 registers");
    }

    /// Relative-mode `write_int32_array` with `offset + total_registers >
    /// config.length`: C `writeInt32Array` (drvModbusAsyn.cpp:1392-1396)
    /// initializes `outIndex = offset` in relative mode, then the conversion
    /// loop `for (i=0; i<maxChans && outIndex<modbusLength_; i++)`
    /// (drvModbusAsyn.cpp:1412-1417) caps the on-wire write at
    /// `modbusLength_`. With INT32 (2 registers per element),
    /// `config.length` 6 and record `addr` 3, `outIndex` starts at 3:
    /// element 0 starts at 3 (< 6) -> whole, outIndex 5; element 1 starts at
    /// 5 (< 6) -> whole, outIndex 7; element 2 starts at 7 (>= 6) -> loop
    /// stops. A 5-element record array writes exactly 2 whole elements =
    /// 4 registers, not all 10.
    #[test]
    fn relative_write_int32_array_request_clamps_to_modbus_length() {
        // WriteMultipleRegisters echo response: slave, fc 0x10, address 3,
        // quantity (4 registers).
        let pdu = [0x01u8, 0x10, 0x00, 0x03, 0x00, 0x04];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        // Relative mode (start_address >= 0), config.length 6 registers.
        let cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 6);
        let mut driver = test_driver(
            "MB_REL_WI32ARR_LEN",
            cfg,
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 3;
        // 5 INT32 elements = 10 registers; from outIndex 3 only 2 whole
        // elements (4 registers) fit before outIndex reaches config.length 6.
        let data = [1i32, 2, 3, 4, 5];
        driver
            .write_int32_array(&user, &data)
            .expect("relative int32-array write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one relative write request");
        // TCP frame: 7-byte MBAP, then PDU [unit, fc=0x10, addr_hi, addr_lo,
        // qty_hi, qty_lo, byte_count, data...]. Wire address = start_address
        // (0) + offset (3) = 3; quantity must be 4 registers.
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x10, 0x00, 0x03, 0x00, 0x04],
            "on-wire register count must be capped at config.length - offset"
        );
        assert_eq!(frames[0][12], 0x08, "byte count must be 8 (4 registers)");
        assert_eq!(frames[0].len(), 21, "frame carries only 4 registers");
    }

    /// Relative-mode `write_float64_array` with `offset + total_registers >
    /// config.length`: C `writeFloat64Array` (drvModbusAsyn.cpp:1222-1226)
    /// initializes `outIndex = offset` in relative mode; the loop
    /// `for (i=0; i<maxChans && outIndex<modbusLength_; i++)`
    /// (drvModbusAsyn.cpp:1242-1247) caps the wire write. FLOAT64 is 4
    /// registers per element. With `config.length` 6 and record `addr` 3,
    /// `outIndex` starts at 3: element 0 starts at 3 (< 6) -> whole, outIndex
    /// 7; element 1 starts at 7 (>= 6) -> loop stops. A 3-element record
    /// array writes exactly 1 whole element = 4 registers.
    #[test]
    fn relative_write_float64_array_request_clamps_to_modbus_length() {
        // WriteMultipleRegisters echo response: 4 registers at address 3.
        let pdu = [0x01u8, 0x10, 0x00, 0x03, 0x00, 0x04];
        let transport = ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 6);
        let mut driver = test_driver(
            "MB_REL_WF64ARR_LEN",
            cfg,
            LinkType::Tcp,
            Box::new(transport),
        )
        .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Float64Le);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 3;
        // 3 FLOAT64 elements = 12 registers; from outIndex 3 only 1 whole
        // element (4 registers) fits before outIndex reaches config.length 6.
        let data = [1.0f64, 2.0, 3.0];
        driver
            .write_float64_array(&user, &data)
            .expect("relative float64-array write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "exactly one relative write request");
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x10, 0x00, 0x03, 0x00, 0x04],
            "on-wire register count must be 1 whole FLOAT64 element = 4"
        );
        assert_eq!(frames[0][12], 0x08, "byte count must be 8 (4 registers)");
        assert_eq!(frames[0].len(), 21, "frame carries only 4 registers");
    }

    /// A multi-register data type written through a WRITE_SINGLE_REGISTER
    /// (FC06) port is sent as one single-register request per register at
    /// consecutive addresses. C `writeInt32` loops
    /// `for (i=0; i<bufferLen; i++) doModbusIO(..., modbusAddress+i, buffer+i,
    /// ...)` (drvModbusAsyn.cpp:763-766). Boundary: an INT32_BE value writes
    /// two FC06 requests — high word at `addr`, low word at `addr+1` — not a
    /// single request that drops the second register.
    #[test]
    fn relative_write_single_register_loops_per_register() {
        // Two FC06 echoes, one per single-register write (txid increments).
        let echo_hi = tcp_response(1, &[0x01, 0x06, 0x00, 0x01, 0x12, 0x34]);
        let echo_lo = tcp_response(2, &[0x01, 0x06, 0x00, 0x02, 0x56, 0x78]);
        let transport = ReplayTransport::new(vec![Ok(echo_hi), Ok(echo_lo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver("MB_REL_WSR_I32", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 1;
        driver
            .write_int32(&mut user, 0x1234_5678)
            .expect("single-register int32 write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(
            frames.len(),
            2,
            "two single-register requests, one per word"
        );
        // FC06 PDU: [unit, 0x06, addr_hi, addr_lo, val_hi, val_lo].
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x06, 0x00, 0x01, 0x12, 0x34],
            "first request writes the high word at addr 1"
        );
        assert_eq!(
            &frames[1][6..12],
            &[0x01, 0x06, 0x00, 0x02, 0x56, 0x78],
            "second request writes the low word at addr 2"
        );
    }

    /// After a failed FC06 register `writeInt32` still sends the next and
    /// returns its status (drvModbusAsyn.cpp:763-767); `writeFloat64` returns
    /// at the failure (:1068-1072).
    #[test]
    fn a_failed_single_register_ends_only_a_float64_write() {
        let echo_lo = tcp_response(2, &[0x01, 0x06, 0x00, 0x02, 0x56, 0x78]);
        let transport = ReplayTransport::new(vec![Err(ModbusError::Timeout), Ok(echo_lo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver("MB_WSR_RUN", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 1;
        driver
            .write_int32(&mut user, 0x1234_5678)
            .expect("the last register's status is the write's");
        assert_eq!(written.lock().unwrap().len(), 2, "both registers are sent");

        let transport = ReplayTransport::new(vec![Err(ModbusError::Timeout)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver("MB_WSR_RUN_F", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Float32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 1;
        driver
            .write_float64(&mut user, 1.5)
            .expect_err("the first failure is the write's");
        assert_eq!(written.lock().unwrap().len(), 1, "the run stops there");
    }

    /// C `readInt32Array`/`readFloat64Array` decode a relative port's block
    /// from the record's offset (`getAddr`, drvModbusAsyn.cpp:1289/:1120, then
    /// `data_[offset]` onward), as the poller's array callback does.
    #[test]
    fn a_relative_array_read_starts_at_its_offset() {
        let mut driver = test_driver(
            "MB_ARR_OFF",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .unwrap();
        driver.engine.data_mut().copy_from_slice(&[10, 20, 30, 40]);
        driver.io_status = AsynStatus::Success;
        let (reason, du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(du);
        user.addr = 2;
        let mut ints = [0; 4];
        let n = driver.read_int32_array(&user, &mut ints).unwrap();
        assert_eq!(ints[..n], [30, 40]);
        let mut floats = [0.0; 4];
        let n = driver.read_float64_array(&user, &mut floats).unwrap();
        assert_eq!(floats[..n], [30.0, 40.0]);
    }

    /// A C accessor refuses in its own name (drvModbusAsyn.cpp:508-1592): a
    /// failed `checkOffset`, a function its `switch` has no arm for, and an
    /// array or octet client of no Modbus data each print a TRACE_ERROR line
    /// and put nothing on the wire.
    #[test]
    fn an_accessor_refusal_prints_in_its_c_name() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;
        let port = "MB_REFUSE";
        let transport = ReplayTransport::new(vec![]);
        let written = transport.written_handle();
        let mut cfg = test_config(0, 4);
        cfg.function = ModbusFunctionCode::ReportSlaveId;
        let mut driver = test_driver(port, cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        driver.io_status = AsynStatus::Success;
        let path = std::env::temp_dir().join(format!("modbus_{port}_{}.trace", std::process::id()));
        PortServices::global().trace().set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );

        let (reason, du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(du);
        user.addr = 0;
        let mut refused = vec![
            driver.write_int32(&mut user, 1).is_err(),
            driver.read_int64(&user).is_err(),
        ];
        user.addr = 99;
        refused.push(driver.write_float64(&mut user, 1.0).is_err());
        let stat = AsynUser::new(driver.read_ok_reason);
        refused.push(driver.read_octet(&stat, &mut [0; 8]).status.is_err());

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        assert_eq!(refused, [true; 4]);
        assert!(written.lock().unwrap().is_empty(), "no request is sent");
        for tail in [
            format!("drvModbusAsyn::writeInt32 port {port} invalid request for Modbus function 17"),
            format!("drvModbusAsyn::readInt64 port {port} invalid request for Modbus function 17"),
            format!("drvModbusAsyn::writeFloat64 port {port} invalid offset 99"),
            format!(
                "drvModbusAsyn::readOctet port {port} invalid pasynUser->reason {}",
                driver.read_ok_reason
            ),
        ] {
            assert!(
                logged.lines().any(|l| l.ends_with(&tail)),
                "expected a line ending {tail:?}; the trace file holds {logged:?}"
            );
        }
    }

    /// Absolute-mode counterpart: the per-register FC06 loop also applies when
    /// `modbusAddress = offset` (C writeInt32 absolute branch,
    /// drvModbusAsyn.cpp:747-766) — two requests at the wire address and the
    /// next register.
    #[test]
    fn absolute_write_single_register_loops_per_register() {
        let echo_hi = tcp_response(1, &[0x01, 0x06, 0x01, 0x00, 0x12, 0x34]);
        let echo_lo = tcp_response(2, &[0x01, 0x06, 0x01, 0x01, 0x56, 0x78]);
        let transport = ReplayTransport::new(vec![Ok(echo_hi), Ok(echo_lo)]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 4);
        cfg.function = ModbusFunctionCode::WriteSingleRegister;
        let mut driver = test_driver("MB_ABS_WSR_I32", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x0100;
        driver
            .write_int32(&mut user, 0x1234_5678)
            .expect("absolute single-register int32 write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(
            frames.len(),
            2,
            "two single-register requests, one per word"
        );
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x06, 0x01, 0x00, 0x12, 0x34],
            "first request writes the high word at wire addr 0x0100"
        );
        assert_eq!(
            &frames[1][6..12],
            &[0x01, 0x06, 0x01, 0x01, 0x56, 0x78],
            "second request writes the low word at wire addr 0x0101"
        );
    }

    /// C `writeInt32Array`/`writeFloat64Array` accept only write-multiple
    /// functions and return asynError otherwise (drvModbusAsyn.cpp:1422-1427 /
    /// 1252-1257). An array write on a WRITE_SINGLE_REGISTER port must error,
    /// not silently fan out per-register or drop registers.
    #[test]
    fn array_write_rejects_non_multiple_write_function() {
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 8);
        let mut driver = test_driver("MB_WSR_ARR", cfg, LinkType::Tcp, Box::new(NullTransport))
            .expect("config must build");
        let (i32_reason, i32_reason_du) = data_param(&driver, ModbusDataType::Int32Be);
        let (f64_reason, f64_reason_du) = data_param(&driver, ModbusDataType::Float64Le);
        let i32_user = AsynUser::new(i32_reason).with_drv_user(i32_reason_du.clone());
        let f64_user = AsynUser::new(f64_reason).with_drv_user(f64_reason_du.clone());
        assert!(
            driver.write_int32_array(&i32_user, &[1, 2, 3]).is_err(),
            "int32-array write on FC06 port must be rejected"
        );
        assert!(
            driver.write_float64_array(&f64_user, &[1.0, 2.0]).is_err(),
            "float64-array write on FC06 port must be rejected"
        );
    }

    /// C `writeUInt32Digital` (drvModbusAsyn.cpp:604) writes the value
    /// directly when `mask == 0 || mask == 0xFFFF`; only a partial mask does a
    /// read/modify/write. A full mask in absolute mode must therefore issue a
    /// single write request and no readback read.
    #[test]
    fn uint32_digital_full_mask_writes_directly_without_readback() {
        // One FC06 write echo; if a readback read were issued there would be a
        // second written frame (the read request) before the write.
        let echo = tcp_response(1, &[0x01, 0x06, 0x01, 0x00, 0xAB, 0xCD]);
        let transport = ReplayTransport::new(vec![Ok(echo)]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 4);
        cfg.function = ModbusFunctionCode::WriteSingleRegister;
        let mut driver = test_driver("MB_ABS_WSR_DIG", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0x0100;
        driver
            .write_uint32_digital(&mut user, 0xABCD, 0xFFFF)
            .expect("full-mask digital write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(
            frames.len(),
            1,
            "full mask writes directly, no readback read"
        );
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x06, 0x01, 0x00, 0xAB, 0xCD],
            "single FC06 write of the full value at the wire address"
        );
    }

    /// A partial mask does a fresh READ_HOLDING_REGISTERS at
    /// `modbusAddress + readbackOffset_` (drvModbusAsyn.cpp:608-616), merges
    /// the masked bits, then writes — in relative mode too. The base value must
    /// come from a wire read, not the polled buffer.
    #[test]
    fn uint32_digital_partial_mask_reads_then_writes() {
        // Read echo (current = 0xAB12), then the merged write echo.
        let read_echo = tcp_response(1, &[0x01, 0x03, 0x02, 0xAB, 0x12]);
        // merged = (0xAB12 & 0xFF00) | (0x00F0 & 0x00FF) = 0xABF0.
        let write_echo = tcp_response(2, &[0x01, 0x06, 0x00, 0x02, 0xAB, 0xF0]);
        let transport = ReplayTransport::new(vec![Ok(read_echo), Ok(write_echo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver("MB_REL_WSR_DIG", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 2;
        driver
            .write_uint32_digital(&mut user, 0x00F0, 0x00FF)
            .expect("partial-mask digital write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(
            frames.len(),
            2,
            "a fresh wire read precedes the masked write"
        );
        // FC03 read of one register at the readback wire address (start 0 +
        // offset 2 + readbackOffset 0).
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x03, 0x00, 0x02, 0x00, 0x01],
            "readback reads one holding register at the wire address"
        );
        // FC06 write of the merged value.
        assert_eq!(
            &frames[1][6..12],
            &[0x01, 0x06, 0x00, 0x02, 0xAB, 0xF0],
            "write carries (current & ~mask) | (value & mask)"
        );
    }

    /// R8-70 sibling: the masked-write readback can itself answer exception 05.
    /// C's readback destination is the local `epicsUInt16 data = value`
    /// (drvModbusAsyn.cpp:578) and exception 05 copies nothing into it (:2231),
    /// so the merge runs against the record's own value and the write carries it
    /// unchanged. Treating the empty response as a zero word (the old
    /// `unwrap_or(0)`) instead cleared every bit outside the mask.
    #[test]
    fn uint32_digital_partial_mask_readback_acknowledge_merges_the_written_value() {
        // The readback answers exception 05 (fcode 0x83), then the write echoes.
        // The value carries bits OUTSIDE the mask (0xAB00), which is what
        // separates C's behaviour (they survive, because the merge base is the
        // record's own value) from a zero merge base (they are cleared).
        let ack = tcp_response(1, &[0x01, 0x83, 0x05]);
        let write_echo = tcp_response(2, &[0x01, 0x06, 0x00, 0x02, 0xAB, 0x12]);
        let transport = ReplayTransport::new(vec![Ok(ack), Ok(write_echo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver("MB_REL_WSR_ACK", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 2;
        driver
            .write_uint32_digital(&mut user, 0xAB12, 0x00FF)
            .expect("an Acknowledge readback is a success, not an error");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 2, "the readback still precedes the write");
        // merged = (value & ~mask) | (value & mask) = value = 0xAB12. A zero
        // merge base would have written 0x0012, dropping the high byte.
        assert_eq!(
            &frames[1][6..12],
            &[0x01, 0x06, 0x00, 0x02, 0xAB, 0x12],
            "with nothing read back, the merge runs against the value C left in \
             its readback local — the record's own value"
        );
    }

    /// A WRITE_SINGLE_COIL port writes the value directly and ignores the mask
    /// (drvModbusAsyn.cpp:596-600) — it must never do a holding-register
    /// readback even with a partial mask.
    #[test]
    fn uint32_digital_coil_writes_directly_without_readback() {
        let echo = tcp_response(1, &[0x01, 0x05, 0x00, 0x05, 0xFF, 0x00]);
        let transport = ReplayTransport::new(vec![Ok(echo)]);
        let written = transport.written_handle();
        let mut cfg = test_config(-1, 16);
        cfg.function = ModbusFunctionCode::WriteSingleCoil;
        let mut driver = test_driver("MB_ABS_WSC_DIG", cfg, LinkType::Tcp, Box::new(transport))
            .expect("absolute coil config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 5;
        // Partial mask (1) would have triggered a readback under the old flat
        // logic; the coil path must ignore it.
        driver
            .write_uint32_digital(&mut user, 1, 1)
            .expect("coil digital write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "coil write is direct, no readback read");
        assert_eq!(
            &frames[0][6..12],
            &[0x01, 0x05, 0x00, 0x05, 0xFF, 0x00],
            "single FC05 coil write set ON"
        );
    }

    const WIDE_AND_NOT: [ModbusDataType; 7] = [
        ModbusDataType::UInt16,
        ModbusDataType::Int32Be,
        ModbusDataType::Int32Le,
        ModbusDataType::Float32Be,
        ModbusDataType::Float32Le,
        ModbusDataType::Float64Be,
        ModbusDataType::StringHigh,
    ];

    /// A port of eight coils of `function` whose first reply sets 1 and 7.
    fn coil_port(
        function: ModbusFunctionCode,
        data_type: ModbusDataType,
        echoes: &[&[u8]],
    ) -> (ModbusPortDriver, WriteLog) {
        let mut replies = vec![Ok(tcp_response(1, &[0x01, 0x01, 0x01, 0b1000_0010]))];
        replies.extend(
            (2..)
                .zip(echoes)
                .map(|(txid, pdu)| Ok(tcp_response(txid, pdu))),
        );
        let transport = ReplayTransport::new(replies);
        let written = transport.written_handle();
        let config = ModbusConfig {
            function,
            data_type,
            ..test_config(0, 8)
        };
        let name = format!("MB_COIL_{function:?}_{data_type:?}_{}", echoes.len());
        let mut driver = test_driver(&name, config, LinkType::Tcp, Box::new(transport)).unwrap();
        if function.is_read() {
            driver.poll_cycle().unwrap();
        }
        written.lock().unwrap().clear();
        (driver, written)
    }

    /// Up to the port's last coil: one of a wider type would need the coils
    /// after it.
    #[test]
    fn a_coil_reads_as_one_word_whatever_the_type() {
        for function in [
            ModbusFunctionCode::ReadCoils,
            ModbusFunctionCode::WriteSingleCoil,
            ModbusFunctionCode::WriteMultipleCoils,
        ] {
            for dt in WIDE_AND_NOT {
                let (mut driver, _) = coil_port(function, dt, &[]);
                for (addr, coil) in [(0, 0), (1, 1), (6, 0), (7, 1)] {
                    let user = AsynUser::new(driver.data_reason).with_addr(addr);
                    let what = format!("{function:?} {dt:?} coil {addr}");
                    assert_eq!(driver.read_int32(&user).unwrap(), coil, "{what}");
                    assert_eq!(driver.read_int64(&user).unwrap(), i64::from(coil), "{what}");
                    assert_eq!(
                        driver.read_float64(&user).unwrap(),
                        f64::from(coil),
                        "{what}"
                    );
                }
                let user = AsynUser::new(driver.data_reason).with_addr(1);
                let (mut ints, mut floats) = ([9; 8], [9.0; 8]);
                let n = driver.read_int32_array(&user, &mut ints).unwrap();
                assert_eq!(ints[..n], [1, 0, 0, 0, 0, 0, 1], "{function:?} {dt:?}");
                let n = driver.read_float64_array(&user, &mut floats).unwrap();
                assert_eq!(
                    floats[..n],
                    ints[..7].iter().map(|&v| v.into()).collect::<Vec<f64>>()
                );
            }
        }
    }

    #[test]
    fn a_coil_is_written_from_one_word_whatever_the_type() {
        let on = [0x01, 0x05, 0x00, 0x07, 0xFF, 0x00];
        let off = [0x01, 0x05, 0x00, 0x07, 0x00, 0x00];
        let three = [0x01, 0x0F, 0x00, 0x05, 0x00, 0x03];
        for dt in WIDE_AND_NOT {
            let (mut driver, written) = coil_port(
                ModbusFunctionCode::WriteSingleCoil,
                dt,
                &[&on, &off, &on, &off, &on, &off],
            );
            let mut user = AsynUser::new(driver.data_reason).with_addr(7);
            driver.write_int32(&mut user, 1).unwrap();
            driver.write_int32(&mut user, 0).unwrap();
            driver.write_int64(&mut user, 1).unwrap();
            driver.write_int64(&mut user, 0).unwrap();
            driver.write_float64(&mut user, 1.0).unwrap();
            driver.write_float64(&mut user, 0.0).unwrap();
            let sent: Vec<_> = written
                .lock()
                .unwrap()
                .iter()
                .map(|f| f[6..].to_vec())
                .collect();
            assert_eq!(sent, [on, off, on, off, on, off], "{dt:?}");

            // Five values for the three coils that are left from coil 5 on.
            let (mut driver, written) = coil_port(
                ModbusFunctionCode::WriteMultipleCoils,
                dt,
                &[&three, &three],
            );
            let user = AsynUser::new(driver.data_reason).with_addr(5);
            driver.write_int32_array(&user, &[1, 0, 1, 1, 1]).unwrap();
            driver
                .write_float64_array(&user, &[1.0, 0.0, 1.0, 1.0, 1.0])
                .unwrap();
            for frame in written.lock().unwrap().iter() {
                assert_eq!(frame[6..], [&three[..], &[0x01, 0b101]].concat(), "{dt:?}");
            }
            assert_eq!(written.lock().unwrap().len(), 2);
        }
    }

    /// C's poller converts a coil by the client's own type.
    #[test]
    fn a_callback_converts_a_coil_by_its_client_s_type() {
        let (mut driver, _) =
            coil_port(ModbusFunctionCode::ReadCoils, ModbusDataType::Int32Be, &[]);
        let mut log = FireLog::default();
        let _client = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(driver.data_reason),
                addr: Some(0),
                user_addr: Some(1),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        driver.run_poll_cycle();
        let fired = log.try_recv().unwrap();
        assert!(
            matches!(fired.value, ParamValue::Int32(0x1_0000)),
            "{:?}",
            fired.value
        );
    }

    /// A function that cannot service a digital write (a read function here)
    /// returns an error, matching C's `default: asynError`
    /// (drvModbusAsyn.cpp:620-625) — it must not fall through to a write.
    #[test]
    fn uint32_digital_rejects_invalid_function() {
        // test_config defaults to ReadHoldingRegisters.
        let mut driver = test_driver(
            "MB_DIG_RDFN",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("read config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 1;
        assert!(
            driver.write_uint32_digital(&mut user, 1, 1).is_err(),
            "digital write on a read-function port must be rejected"
        );
    }

    /// A Z-string (zero-terminated) octet write must place a terminating NUL
    /// register on the wire. C `writeOctet` (drvModbusAsyn.cpp:1519-1529) sizes
    /// the write at `getStringLen(maxChars + 1)`, so "Hi" through ZSTRING_HIGH
    /// writes three registers — 'H', 'i', and a NUL — not two.
    #[test]
    fn zstring_octet_write_appends_terminating_nul() {
        // FC16 echo: three registers written at address 0.
        let echo = tcp_response(1, &[0x01, 0x10, 0x00, 0x00, 0x00, 0x03]);
        let transport = ReplayTransport::new(vec![Ok(echo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 8);
        let mut driver = test_driver("MB_ZSTR_W", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative string config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::ZStringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        driver
            .write_octet(&mut user, b"Hi")
            .expect("zstring write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "one FC16 write request");
        // FC16 header: [unit, 0x10, addr_hi, addr_lo, qty_hi, qty_lo, byte_ct].
        assert_eq!(
            &frames[0][6..13],
            &[0x01, 0x10, 0x00, 0x00, 0x00, 0x03, 0x06],
            "quantity 3 registers, byte count 6 — includes the NUL register"
        );
        // 'H'=0x4800, 'i'=0x6900, NUL=0x0000 (ZSTRING_HIGH = char in high byte).
        assert_eq!(
            &frames[0][13..19],
            &[0x48, 0x00, 0x69, 0x00, 0x00, 0x00],
            "third register is the terminating NUL"
        );
    }

    /// A non-Z string octet write must NOT append a NUL — the distinction is
    /// the whole point of the Z-string types. "Hi" through STRING_HIGH writes
    /// exactly two registers.
    #[test]
    fn plain_string_octet_write_has_no_terminating_nul() {
        let echo = tcp_response(1, &[0x01, 0x10, 0x00, 0x00, 0x00, 0x02]);
        let transport = ReplayTransport::new(vec![Ok(echo)]);
        let written = transport.written_handle();
        let cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 8);
        let mut driver = test_driver("MB_STR_W", cfg, LinkType::Tcp, Box::new(transport))
            .expect("relative string config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        driver
            .write_octet(&mut user, b"Hi")
            .expect("plain string write must succeed");
        let frames = written.lock().unwrap();
        assert_eq!(frames.len(), 1, "one FC16 write request");
        assert_eq!(
            &frames[0][6..13],
            &[0x01, 0x10, 0x00, 0x00, 0x00, 0x02, 0x04],
            "quantity 2 registers, byte count 4 — no NUL register"
        );
        assert_eq!(
            &frames[0][13..17],
            &[0x48, 0x00, 0x69, 0x00],
            "two registers, no terminator"
        );
    }

    /// C `writeOctet` (drvModbusAsyn.cpp:1545-1563) accepts only the
    /// write-multiple-registers functions; a string write on any other
    /// function returns asynError.
    #[test]
    fn octet_write_rejects_non_multiple_register_function() {
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 8);
        let mut driver = test_driver("MB_STR_BADFN", cfg, LinkType::Tcp, Box::new(NullTransport))
            .expect("config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        assert!(
            driver.write_octet(&mut user, b"Hi").is_err(),
            "string write on a single-register port must be rejected"
        );
    }

    /// An `addr` beyond `config.length` must yield a clean error from the
    /// read/write accessors, not an out-of-bounds panic on the engine buffer.
    #[test]
    fn out_of_range_addr_returns_error_not_panic() {
        let mut driver = test_driver(
            "MB_OOR",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(NullTransport),
        )
        .expect("non-absolute config must build");
        // UINT16 is a numeric data parameter; recover its reason.
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        // addr 100 is well past the 4-word buffer.
        user.addr = 100;

        assert!(driver.read_int32(&user).is_err());
        assert!(driver.read_int64(&user).is_err());
        assert!(driver.read_float64(&user).is_err());
        assert!(driver.read_uint32_digital(&user, 0).is_err());
        let mut sbuf = [0u8; 8];
        assert!(driver.read_octet(&user, &mut sbuf).status.is_err());

        let mut wuser = AsynUser::new(reason).with_drv_user(reason_du.clone());
        wuser.addr = 100;
        assert!(driver.write_int32(&mut wuser, 1).is_err());
        assert!(driver.write_int64(&mut wuser, 1).is_err());
        assert!(driver.write_float64(&mut wuser, 1.0).is_err());
        assert!(driver.write_uint32_digital(&mut wuser, 1, 0).is_err());
        assert!(driver.write_octet(&mut wuser, b"hi").is_err());
    }

    /// A subscriber may bind an out-of-range offset (the interrupt registry
    /// does not range-check). `poll_cycle` walks the subscriber bindings, so it
    /// must skip such a binding via its bounds guard instead of indexing the
    /// engine buffer out of bounds and panicking.
    #[test]
    fn poll_cycle_skips_out_of_range_subscriber_binding_without_panic() {
        // ReadHoldingRegisters response for the 4-word buffer: slave 1, fc 3,
        // byte_count 8, four zero registers. The engine's first poll expects
        // TCP transaction id 1.
        let pdu = [0x01u8, 0x03, 0x08, 0, 0, 0, 0, 0, 0, 0, 0];
        let mut driver = test_driver(
            "MB_POLL_OOR",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);

        // Out-of-range read/write still fail cleanly at the accessor.
        let mut ruser = AsynUser::new(reason).with_drv_user(reason_du.clone());
        ruser.addr = 100;
        assert!(driver.read_int32(&ruser).is_err());
        let mut wuser = AsynUser::new(reason).with_drv_user(reason_du.clone());
        wuser.addr = 100;
        assert!(driver.write_int32(&mut wuser, 1).is_err());

        // Register an interrupt subscriber at the out-of-range offset, then run
        // a full poll cycle (engine poll succeeds, bindings iterated). The
        // 4-word buffer has no index 100, so poll_cycle's bounds guard must skip
        // the binding rather than panic.
        let (_sub, _rx) = driver
            .base
            .interrupts
            .register_interrupt_user(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(reason),
                    drv_user: reason_du.clone(),
                    addr: Some(100),
                    iface: Some(InterfaceType::Int32),
                    ..Default::default()
                },
                4096,
            )
            .unwrap();
        driver
            .poll_cycle()
            .expect("poll_cycle must skip the out-of-range subscriber binding, not error");
    }

    /// Finding 7: an offset can be legal on its own (`offset < length`, C
    /// `checkOffset` drvModbusAsyn.cpp:2415-2422) and still be too narrow for
    /// the datatype bound there — offset 3 of a 4-register block read as
    /// INT32_LE needs two words and has one. That decode failure used to
    /// propagate out of the whole cycle, so no record on the port fired at
    /// all, every cycle, while IO_ERRORS stayed 0 because the wire
    /// transaction had succeeded. C fires the rest of the list regardless —
    /// `readPlcInt32` (:1736) over-reads `data_` instead.
    #[test]
    fn a_binding_too_narrow_for_its_datatype_costs_only_its_own_record() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_NARROW_BINDING",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (good, good_du) = data_param(&driver, ModbusDataType::UInt16);
        let (narrow, narrow_du) = data_param(&driver, ModbusDataType::Int32Le);

        let log = FireLog::default();
        let _good_sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(good),
                drv_user: good_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        // The last register of the block, read as a two-register type.
        let _narrow_sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(narrow),
                drv_user: narrow_du.clone(),
                addr: Some(3),
                user_addr: Some(3),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        driver
            .poll_cycle()
            .expect("one unserviceable binding must not fail the cycle");

        let mut good_value = None;
        let mut narrow_status = None;
        while let Ok(iv) = rx.try_recv() {
            if iv.reason == good
                && iv.addr == 0
                && let (Some(InterfaceType::Int32), ParamValue::Int32(v)) = (iv.iface, &iv.value)
            {
                good_value = Some((*v, iv.aux_status));
            }
            if iv.reason == narrow && iv.addr == 3 {
                narrow_status = Some(iv.aux_status);
            }
        }
        assert_eq!(
            good_value,
            Some((1, AsynStatus::Success)),
            "the healthy record must still receive its register, unalarmed"
        );
        assert_eq!(
            narrow_status,
            Some(AsynStatus::Error),
            "after a good poll the binding that cannot be decoded reaches its \
             record alarmed: C over-reads data_ there with no alarm"
        );
    }

    /// On a failed poll C still fires the too-narrow binding, with
    /// `auxStatus = ioStatus_` (drvModbusAsyn.cpp:1736-1738): a disconnected
    /// port's record reads COMM there, so the refusal carries the poll's
    /// status and keeps `asynError` only for a decode of good data.
    #[test]
    fn a_too_narrow_binding_on_a_failed_poll_carries_the_poll_s_status() {
        let mut driver = test_driver(
            "MB_NARROW_FAILED",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Err(ModbusError::Io(
                crate::error::IoStatus::Disconnected,
                "port not connected".into(),
            ))])),
        )
        .expect("non-absolute config must build");
        let (narrow, narrow_du) = data_param(&driver, ModbusDataType::Int32Le);
        let mut rx = FireLog::default();
        let _narrow = rx.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(narrow),
                addr: Some(0),
                user_addr: Some(3),
                iface: Some(InterfaceType::Int32),
                drv_user: narrow_du,
                ..Default::default()
            },
        );

        driver.poll_cycle().unwrap();

        let mut narrow_status = None;
        while let Ok(iv) = rx.try_recv() {
            if iv.reason == narrow && iv.addr == 3 {
                narrow_status = Some(iv.aux_status);
            }
        }
        assert_eq!(narrow_status, Some(AsynStatus::Disconnected));
    }

    /// Negative control for the alarm: a cycle in which every binding decodes
    /// must raise nothing at all — no `asynError` callback and no trace line.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_cycle_with_no_unserviceable_binding_raises_nothing() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;

        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let driver = test_driver(
            "MB_TRACE_CLEAN",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (good, good_du) = data_param(&driver, ModbusDataType::UInt16);
        let read_reason = driver.read_reason;
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(good),
                drv_user: good_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        let path = std::env::temp_dir().join(format!(
            "modbus_MB_TRACE_CLEAN_{}.trace",
            std::process::id()
        ));
        let services = PortServices::new();
        let trace = services.trace().clone();
        // Named, not global. C `tracePvtInit` (asynManager.c:449-459) gives
        // every port its own `tracePvt` — `traceFileStderr`, mask
        // ASYN_TRACE_ERROR — and copies nothing from `pasynBase->trace`, so a
        // portless `asynSetTraceFile` is a default this port never reads. The
        // portless form used to leak into every port, which is what these two
        // cases were written against; against the C behaviour it would aim the
        // sink at a file the driver never writes to, leaving the negative case
        // below unable to fail.
        trace.set_trace_file(
            Some("MB_TRACE_CLEAN"),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        let (runtime, _jh) = create_port_runtime_unclaimed(
            driver,
            RuntimeConfig {
                services,
                ..RuntimeConfig::default()
            },
        )
        .expect("the modbus port runtime must start");
        runtime
            .port_handle()
            .write_int32(read_reason, 0, 1)
            .await
            .expect("a clean cycle must succeed");
        runtime.shutdown();

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        assert_eq!(
            logged, "",
            "a cycle every binding could serve must print nothing"
        );
        while let Ok(iv) = rx.try_recv() {
            assert_ne!(
                iv.aux_status,
                AsynStatus::Error,
                "no record may be alarmed by a cycle that served every binding"
            );
        }
    }

    /// An out-of-range node fires nothing, as C's `checkOffset` arm does,
    /// and the nodes after it still fire: C's `break` there starves them
    /// (drvModbusAsyn.cpp:1729-1734), a C defect not copied.
    #[test]
    fn an_out_of_range_node_fires_nothing_and_the_list_goes_on() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_ALL_NARROW",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        // In list order: offset 99 is no offset of this block, offset 3 is
        // too narrow for INT32_LE, offset 0 reads the port's UINT16.
        // Held for the whole cycle: dropping a guard unregisters its binding.
        let log = FireLog::default();
        let _subs: Vec<_> = [
            (99, ModbusDataType::Int32Le),
            (3, ModbusDataType::Int32Le),
            (0, ModbusDataType::UInt16),
        ]
        .into_iter()
        .map(|(addr, dt)| {
            let (reason, drv_user) = data_param(&driver, dt);
            log.client(
                &driver.base.interrupts,
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(reason),
                    drv_user,
                    addr: Some(0),
                    user_addr: Some(addr),
                    iface: Some(InterfaceType::Int32),
                    ..Default::default()
                },
            )
        })
        .collect();
        let mut rx = log.clone();

        driver
            .poll_cycle()
            .expect("a cycle with unserviceable bindings still completes");

        let fired: Vec<_> = std::iter::from_fn(|| rx.try_recv().ok())
            .map(|iv| (iv.addr, iv.value.as_int32().unwrap(), iv.aux_status))
            .collect();
        assert_eq!(
            fired,
            [(3, 0, AsynStatus::Error), (0, 1, AsynStatus::Success)]
        );
    }

    /// The other half of the same skip: the record it belongs to never
    /// processes, so the trace line is the operator's *only* signal that the
    /// binding is misconfigured — the wire transaction succeeded, so IO_ERRORS
    /// stays 0 and the port's status stays `asynSuccess`. C prints the
    /// neighbouring `checkOffset` failure at `ASYN_TRACE_ERROR`
    /// (drvModbusAsyn.cpp:1730-1732) for exactly that reason.
    ///
    /// Goes through `create_port_runtime` rather than calling `poll_cycle`
    /// directly because `PortServices::bind` is the only site allowed to give
    /// a port its trace manager.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_unserviceable_binding_is_reported_at_trace_error() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;

        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let driver = test_driver(
            "MB_TRACE_NARROW",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (narrow, narrow_du) = data_param(&driver, ModbusDataType::Int32Le);
        let read_reason = driver.read_reason;
        // The last register of the block, read as a two-register type.
        let log = FireLog::default();
        let _narrow_sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(narrow),
                drv_user: narrow_du.clone(),
                addr: Some(3),
                user_addr: Some(3),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );

        // Distinct per case and per process: the sibling case above holds
        // the other constant, and the pid keeps a second run of this suite
        // off both sinks.
        let path = std::env::temp_dir().join(format!(
            "modbus_MB_TRACE_NARROW_{}.trace",
            std::process::id()
        ));
        let services = PortServices::new();
        let trace = services.trace().clone();
        // Named, not global. C `tracePvtInit` (asynManager.c:449-459) gives
        // every port its own `tracePvt` — `traceFileStderr`, mask
        // ASYN_TRACE_ERROR — and copies nothing from `pasynBase->trace`, so a
        // portless `asynSetTraceFile` is a default this port never reads. The
        // portless form used to leak into every port, which is what these two
        // cases were written against; against the C behaviour it would aim the
        // sink at a file the driver never writes to, leaving the negative case
        // below unable to fail.
        trace.set_trace_file(
            Some("MB_TRACE_NARROW"),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        let (runtime, _jh) = create_port_runtime_unclaimed(
            driver,
            RuntimeConfig {
                services,
                ..RuntimeConfig::default()
            },
        )
        .expect("the modbus port runtime must start");

        // C signals `readPollerEventId_`; here the MODBUS_READ write runs one
        // cycle inside the port actor and returns when it is done, so nothing
        // in this test races the poller.
        runtime
            .port_handle()
            .write_int32(read_reason, 0, 1)
            .await
            .expect("one unserviceable binding must not fail the cycle");
        runtime.shutdown();

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        assert!(
            logged.contains("MB_TRACE_NARROW") && logged.contains("offset 3"),
            "the skipped binding must name the port and the offset it could not \
             serve; the trace file holds {logged:?}"
        );
    }

    /// The two C-defined refusals print C's own text: `invalid
    /// pasynUser->reason %d` (drvModbusAsyn.cpp:1723-1725), which an
    /// `I/O Intr` READ_OK record reaches because it sits on the asynInt32
    /// interrupt list with a reason that is not `P_Data`, and `invalid
    /// memory request %d, max=%d` (:1730-1732).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn binding_refusals_print_c_readpoller_text() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;

        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let driver = test_driver(
            "MB_TRACE_C_TEXT",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let read_ok = driver
            .base
            .find_param(PARAM_READ_OK)
            .expect("READ_OK parameter must exist");
        let good = driver.data_reason;
        let read_reason = driver.read_reason;
        let log = FireLog::default();
        let _subs: Vec<_> = [(read_ok, 0), (good, 99)]
            .into_iter()
            .map(|(reason, addr)| {
                log.client(
                    &driver.base.interrupts,
                    asyn_rs::interrupt::InterruptFilter {
                        reason: Some(reason),
                        addr: Some(addr),
                        user_addr: Some(addr),
                        iface: Some(InterfaceType::Int32),
                        ..Default::default()
                    },
                )
            })
            .collect();

        let path = std::env::temp_dir().join(format!(
            "modbus_MB_TRACE_C_TEXT_{}.trace",
            std::process::id()
        ));
        let services = PortServices::new();
        services.trace().set_trace_file(
            Some("MB_TRACE_C_TEXT"),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        let (runtime, _jh) = create_port_runtime_unclaimed(
            driver,
            RuntimeConfig {
                services,
                ..RuntimeConfig::default()
            },
        )
        .expect("the modbus port runtime must start");
        runtime
            .port_handle()
            .write_int32(read_reason, 0, 1)
            .await
            .expect("refused bindings must not fail the cycle");
        runtime.shutdown();

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        for tail in [
            format!(
                "drvModbusAsyn::readPoller port MB_TRACE_C_TEXT invalid pasynUser->reason {read_ok}"
            ),
            "drvModbusAsyn::readPoller port MB_TRACE_C_TEXT invalid memory request 99, max=4"
                .to_string(),
        ] {
            assert!(
                logged.lines().any(|l| l.ends_with(&tail)),
                "expected a line ending {tail:?}; the trace file holds {logged:?}"
            );
        }
    }

    /// C `getDataType` (drvModbusAsyn.cpp:2356-2365): a data client decodes
    /// with the type its drvUser names, else the port's.
    #[test]
    fn a_data_read_decodes_with_its_drv_user_data_type() {
        let pdu = [0x01u8, 0x03, 0x08, 0xFF, 0xFF, 0, 1, 0, 2, 0, 3];
        let mut driver = test_driver(
            "MB_DRVUSER_TYPE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        driver.poll_cycle().expect("poll_cycle must succeed");
        let data = driver.base.find_param(PARAM_DATA).unwrap();
        let port_type = AsynUser::new(data).with_addr(0);
        assert_eq!(driver.read_int32(&port_type).unwrap(), 0xFFFF);
        let int16: DrvUser = Arc::new(ModbusDrvUser {
            data_type: ModbusDataType::Int16,
            len: None,
        });
        let own_type = AsynUser::new(data).with_addr(0).with_drv_user(Some(int16));
        assert_eq!(driver.read_int32(&own_type).unwrap(), -1);
        assert_eq!(driver.read_float64(&own_type).unwrap(), -1.0);
    }

    /// C `readPoller` (drvModbusAsyn.cpp:1714-1749) reads each int32 node's
    /// own offset (`getAddr`) and type (`getDataType`), so two records on one
    /// interface list get their own values.
    #[test]
    fn each_poller_client_gets_its_own_offset_and_drv_user_type() {
        let pdu = [0x01u8, 0x03, 0x08, 0xFF, 0xFF, 0, 1, 0, 2, 0, 3];
        let mut driver = test_driver(
            "MB_PER_CLIENT",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let data = driver.base.find_param(PARAM_DATA).unwrap();
        let int16: DrvUser = Arc::new(ModbusDrvUser {
            data_type: ModbusDataType::Int16,
            len: None,
        });
        let filter =
            |user_addr: i32, drv_user: Option<DrvUser>| asyn_rs::interrupt::InterruptFilter {
                reason: Some(data),
                addr: Some(0),
                user_addr: Some(user_addr),
                drv_user,
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            };
        let (port_type, own_type, offset2) =
            (FireLog::default(), FireLog::default(), FireLog::default());
        let _a = port_type.client(&driver.base.interrupts, filter(0, None));
        let _b = own_type.client(&driver.base.interrupts, filter(0, Some(int16)));
        let _c = offset2.client(&driver.base.interrupts, filter(2, None));
        driver.poll_cycle().expect("poll_cycle must succeed");
        let one = |mut log: FireLog| {
            let iv = log.try_recv().expect("each client is fired");
            assert!(log.try_recv().is_err(), "and only once");
            (iv.addr, iv.value.as_int32().unwrap())
        };
        assert_eq!(one(port_type), (0, 0xFFFF));
        assert_eq!(one(own_type), (0, -1));
        assert_eq!(one(offset2), (2, 2));
    }

    /// BUG 1 regression — a statistics reason is not `MODBUS_DATA`.
    /// `read_int32` must return the param `doModbusIO` set (C
    /// `readInt32` delegates `reason != P_Data` to `asynPortDriver::readInt32`),
    /// not error.
    #[test]
    fn read_int32_returns_cached_value_for_statistics_reason() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_STATS_READ",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");

        // READ_OK is a statistics param — not a Modbus data parameter.
        let read_ok = driver.read_ok_reason;
        // Before any I/O it reads the seeded 0, not an error.
        let user = AsynUser::new(read_ok);
        assert_eq!(
            driver
                .read_int32(&user)
                .expect("statistics reason must be readable"),
            0
        );

        // One poll moves the counter and its param, at addr 0 and at -1.
        driver.poll_cycle().expect("poll_cycle must succeed");
        assert_eq!(driver.read_int32(&user).unwrap(), 1);
        assert_eq!(
            driver
                .read_int32(&AsynUser::new(read_ok).with_addr(0))
                .unwrap(),
            1
        );

        // The other statistics counters are equally readable.
        for reason in [
            driver.write_ok_reason,
            driver.io_errors_reason,
            driver.last_io_reason,
            driver.max_io_reason,
        ] {
            let u = AsynUser::new(reason);
            assert!(
                driver.read_int32(&u).is_ok(),
                "statistics reason {reason} must be readable via read_int32"
            );
        }
    }

    /// drvModbusAsyn.cpp:497-502: `getAddress` answers list 0 for every
    /// user, so a non-data read at a register offset reads list 0.
    #[test]
    fn a_non_data_read_at_an_offset_reads_list_0() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_STATS_ADDR",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        driver.poll_cycle().expect("poll_cycle must succeed");
        let at_3 = |reason| AsynUser::new(reason).with_addr(3);
        assert_eq!(driver.read_int32(&at_3(driver.read_ok_reason)).unwrap(), 1);
        let (delay, histogram) = (driver.poll_delay_reason, driver.enable_histogram_reason);
        driver.base.set_float64_param(delay, 0, 0.25).unwrap();
        assert_eq!(driver.read_float64(&at_3(delay)).unwrap(), 0.25);
        driver
            .base
            .set_uint32_param(histogram, 0, 1, !0, 0)
            .unwrap();
        assert_eq!(driver.read_uint32_digital(&at_3(histogram), !0).unwrap(), 1);
    }

    /// Opens `interruptAccept` as `iocInit` would and subscribes, so a post
    /// is seen if one is made.
    fn subscribe_opened(
        driver: &mut ModbusPortDriver,
    ) -> asyn_rs::interrupt::AsyncInterruptReceiver {
        driver
            .base
            .own_interrupts(epics_base_rs::runtime::interrupt_accept::InterruptGate::opened());
        driver.base.interrupts.subscribe_async(256, 4096)
    }

    /// C `drvModbusAsyn` never calls `callParamCallbacks`, so a poll cycle that
    /// moves the statistics counters posts no monitor for them: an I/O Intr
    /// statistics record hears nothing, a scanned one reads the counter.
    #[test]
    fn poll_cycle_posts_no_statistics_monitor() {
        // ReadHoldingRegisters response for the 4-word buffer.
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_STATS_MON",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let read_ok_reason = driver.read_ok_reason;
        let mut rx = subscribe_opened(&mut driver);
        driver.poll_cycle().expect("poll_cycle must succeed");

        assert_eq!(driver.engine.stats.read_ok, 1);
        while let Ok(iv) = rx.try_recv() {
            assert_ne!(iv.reason, read_ok_reason, "READ_OK was posted: {iv:?}");
        }
        assert_eq!(
            driver.read_int32(&AsynUser::new(read_ok_reason)).unwrap(),
            1
        );
    }

    /// A write that falls through to C `asynPortDriver::writeInt32`
    /// (drvModbusAsyn.cpp:805) runs `callParamCallbacks` on list 0, which
    /// posts the statistics `doModbusIO` moved since the last flush.
    #[test]
    fn generic_int32_write_posts_the_statistics() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_STATS_WRITE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (read_ok, write_ok) = (driver.read_ok_reason, driver.write_ok_reason);
        let mut rx = subscribe_opened(&mut driver);
        driver.poll_cycle().expect("poll_cycle must succeed");
        while rx.try_recv().is_ok() {}

        driver
            .write_int32(&mut AsynUser::new(write_ok).with_addr(0), 7)
            .expect("a statistics reason takes the generic write");
        let mut posted = Vec::new();
        while let Ok(iv) = rx.try_recv() {
            if let ParamValue::Int32(v) = iv.value {
                posted.push((iv.reason, iv.addr, v));
            }
        }
        assert!(
            posted.contains(&(read_ok, 0, 1)),
            "READ_OK must post with the write: {posted:?}"
        );
        assert!(posted.contains(&(write_ok, 0, 7)), "{posted:?}");
    }

    /// R54: one Modbus offset feeds several asyn interfaces, each needing the
    /// value in its own type. A poll cycle must fire a separately-decoded value
    /// per interface — int32 / int64 / float64 / the raw uInt32Digital word —
    /// not one collapsed Float64. Port of `readPoller`'s per-interface fan-out
    /// (drvModbusAsyn.cpp:1700-1815): an asynUInt32Digital `bi` sees the raw
    /// register word while an asynInt32 `ai` sees the multi-register integer.
    #[test]
    fn poll_cycle_fires_per_interface_typed_values() {
        // 4 holding registers: 0x0001, 0x0002, 0x0003, 0x0004.
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_PER_IFACE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");

        // Activate the INT32_LE reason at addr 0. As a 32-bit little-endian
        // value the two-register decode (0x0002_0001 = 131073) differs from the
        // raw word (regs[0] = 1) the uInt32Digital interface delivers — so the
        // per-interface decode is observable, not the same number typed four
        // ways. `datatype_of` is per-reason, so the value is decoded as
        // Int32Le even though the port's config datatype is UInt16.
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Le);
        // One record per scalar interface at addr 0; each gets the value
        // decoded for its own interface.
        let log = FireLog::default();
        let _subs: Vec<_> = [
            InterfaceType::Int32,
            InterfaceType::Int64,
            InterfaceType::Float64,
            InterfaceType::UInt32Digital,
        ]
        .into_iter()
        .map(|iface| {
            log.client(
                &driver.base.interrupts,
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(reason),
                    drv_user: reason_du.clone(),
                    addr: Some(0),
                    user_addr: Some(0),
                    iface: Some(iface),
                    ..Default::default()
                },
            )
        })
        .collect();

        let mut rx = log.clone();
        driver.poll_cycle().expect("poll_cycle must succeed");

        let mut int32 = None;
        let mut int64 = None;
        let mut float64 = None;
        let mut uint32 = None;
        while let Ok(iv) = rx.try_recv() {
            if iv.reason != reason || iv.addr != 0 {
                continue;
            }
            match (iv.iface, &iv.value) {
                (Some(InterfaceType::Int32), ParamValue::Int32(v)) => int32 = Some(*v),
                (Some(InterfaceType::Int64), ParamValue::Int64(v)) => int64 = Some(*v),
                (Some(InterfaceType::Float64), ParamValue::Float64(v)) => float64 = Some(*v),
                (Some(InterfaceType::UInt32Digital), ParamValue::UInt32Digital(v)) => {
                    uint32 = Some(*v);
                }
                other => panic!("unexpected per-interface fire: {other:?}"),
            }
        }

        assert_eq!(
            int32,
            Some(0x0002_0001),
            "asynInt32 must see the 32-bit Int32Le decode"
        );
        assert_eq!(
            int64,
            Some(0x0002_0001),
            "asynInt64 must see the widened integer"
        );
        assert_eq!(
            float64,
            Some(131073.0),
            "asynFloat64 must see the float decode"
        );
        assert_eq!(
            uint32,
            Some(1),
            "asynUInt32Digital must see the raw register word, not the collapsed value"
        );
    }

    /// A `subscribe_async_filtered` ring on the port sees the offset a
    /// record is bound at, read with the port's UINT16, not the record's
    /// INT32_LE.
    #[test]
    fn poll_cycle_fire_reaches_a_ring() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_FIRE_RING",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Le);
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du,
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut ring = driver
            .base
            .interrupts
            .subscribe_async_filtered(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(reason),
                    addr: Some(0),
                    ..Default::default()
                },
                8,
                0,
            )
            .unwrap();
        driver.poll_cycle().expect("poll_cycle must succeed");
        let iv = ring.try_recv().expect("the ring saw no fire");
        assert_eq!(iv.value.as_int32().unwrap(), 1);
    }

    /// Clients bound at one offset each take their own fire, but a ring
    /// observing that offset takes one value per poll, not one per client.
    #[test]
    fn a_ring_takes_one_value_per_poll_from_clients_at_one_offset() {
        let pdu = [0x01u8, 0x03, 0x02, 0xff, 0xff];
        let mut driver = test_driver(
            "MB_RING_ONCE",
            test_config(0, 1),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let log = FireLog::default();
        let _subs: Vec<_> = [
            ModbusDataType::Int16,
            ModbusDataType::Int16,
            ModbusDataType::UInt16,
        ]
        .into_iter()
        .map(|dt| {
            let (reason, drv_user) = data_param(&driver, dt);
            log.client(
                &driver.base.interrupts,
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(reason),
                    drv_user,
                    addr: Some(0),
                    user_addr: Some(0),
                    iface: Some(InterfaceType::Int32),
                    ..Default::default()
                },
            )
        })
        .collect();
        let mut ring = driver
            .base
            .interrupts
            .subscribe_async_filtered(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(driver.data_reason),
                    addr: Some(0),
                    ..Default::default()
                },
                8,
                0,
            )
            .unwrap();
        driver.poll_cycle().expect("poll_cycle must succeed");
        assert_eq!(log.0.lock().unwrap().len(), 3, "each client's own fire");
        assert_eq!(ring.try_recv().unwrap().value.as_int32().unwrap(), 65535);
        assert!(ring.try_recv().is_err(), "a second copy reached the ring");
    }

    /// What a ring at offset 0 of a one-register UINT16 port holding 0xFFFF
    /// takes in one poll, with `clients` bound there in that order.
    fn ring_after_a_poll(port: &str, clients: &[ModbusDataType]) -> Vec<(i32, AsynStatus)> {
        let pdu = [0x01u8, 0x03, 0x02, 0xff, 0xff];
        let mut driver = test_driver(
            port,
            test_config(0, 1),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("non-absolute config must build");
        let log = FireLog::default();
        let _subs: Vec<_> = clients
            .iter()
            .map(|&dt| {
                let (reason, drv_user) = data_param(&driver, dt);
                log.client(
                    &driver.base.interrupts,
                    asyn_rs::interrupt::InterruptFilter {
                        reason: Some(reason),
                        drv_user,
                        addr: Some(0),
                        user_addr: Some(0),
                        iface: Some(InterfaceType::Int32),
                        ..Default::default()
                    },
                )
            })
            .collect();
        let mut ring = driver
            .base
            .interrupts
            .subscribe_async_filtered(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(driver.data_reason),
                    addr: Some(0),
                    ..Default::default()
                },
                8,
                0,
            )
            .unwrap();
        driver.poll_cycle().expect("poll_cycle must succeed");
        std::iter::from_fn(|| ring.try_recv().ok())
            .map(|iv| (iv.value.as_int32().unwrap(), iv.aux_status))
            .collect()
    }

    /// A ring is no C interrupt node; it reads an offset as a node with no
    /// drvUser does, with the port's data type (drvModbusAsyn.cpp:2356-2364),
    /// whatever the clients bound there and whichever registered first.
    #[test]
    fn a_ring_decodes_with_the_port_s_data_type_in_either_registration_order() {
        let (int16, uint16) = (ModbusDataType::Int16, ModbusDataType::UInt16);
        for (port, clients) in [
            ("MB_RING_TYPE_A", [int16, uint16]),
            ("MB_RING_TYPE_B", [uint16, int16]),
        ] {
            assert_eq!(
                ring_after_a_poll(port, &clients),
                [(65535, AsynStatus::Success)],
                "{clients:?}"
            );
        }
    }

    /// A client whose type does not fit at the offset is refused alone: the
    /// ring still reads the offset with the port's type.
    #[test]
    fn a_ring_reads_past_a_refused_first_client() {
        let clients = [ModbusDataType::Int32Le, ModbusDataType::Int16];
        assert_eq!(
            ring_after_a_poll("MB_RING_REFUSED", &clients),
            [(65535, AsynStatus::Success)]
        );
    }

    /// What a ring takes when the poll answers `reply` and the port's
    /// INT32_LE type is too narrow at offset 3 of its 4 registers.
    fn refused_ring_fires(
        port: &str,
        reply: Result<Vec<u8>, ModbusError>,
    ) -> Vec<(i32, AsynStatus)> {
        let mut config = test_config(0, 4);
        config.data_type = ModbusDataType::Int32Le;
        let mut driver = test_driver(
            port,
            config,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![reply])),
        )
        .expect("non-absolute config must build");
        let log = FireLog::default();
        let _narrow = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(driver.data_reason),
                addr: Some(0),
                user_addr: Some(3),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut ring = driver
            .base
            .interrupts
            .subscribe_async_filtered(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(driver.data_reason),
                    ..Default::default()
                },
                8,
                0,
            )
            .unwrap();
        driver.poll_cycle().unwrap();
        std::iter::from_fn(|| ring.try_recv().ok())
            .map(|iv| (iv.addr, iv.aux_status))
            .collect()
    }

    /// A refused ring takes a failed poll's status, as C's `auxStatus =
    /// ioStatus_` stamps it (drvModbusAsyn.cpp:1738), and `asynError` after a
    /// good one, where C over-reads `data_`.
    #[test]
    fn a_refused_ring_carries_a_failed_poll_s_status_else_error() {
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        assert_eq!(
            refused_ring_fires("MB_RING_NARROW_GOOD", Ok(tcp_response(1, &pdu))),
            [(3, AsynStatus::Error)]
        );
        let down = ModbusError::Io(
            crate::error::IoStatus::Disconnected,
            "port not connected".into(),
        );
        assert_eq!(
            refused_ring_fires("MB_RING_NARROW_FAILED", Err(down)),
            [(3, AsynStatus::Disconnected)]
        );
    }

    /// The fit refusal prints at a record's first failing poll only, while
    /// its alarm fires on every poll; a second record gets its own line.
    #[test]
    fn a_fit_refusal_prints_once_per_record_and_alarms_every_poll() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::TraceFile;

        const POLLS: u16 = 5;
        let port = "MB_FIT_ONCE";
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut config = test_config(0, 4);
        config.data_type = ModbusDataType::Int32Le;
        let replies = (1..=POLLS)
            .map(|txid| Ok(tcp_response(txid, &pdu)))
            .collect();
        let mut driver = test_driver(
            port,
            config,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(replies)),
        )
        .expect("non-absolute config must build");
        let log = FireLog::default();
        let narrow = |addr| asyn_rs::interrupt::InterruptFilter {
            reason: Some(driver.data_reason),
            addr: Some(addr),
            user_addr: Some(3),
            iface: Some(InterfaceType::Int32),
            ..Default::default()
        };
        let _first = log.client(&driver.base.interrupts, narrow(0));
        let _second = log.client(&driver.base.interrupts, narrow(1));

        let path = std::env::temp_dir().join(format!("modbus_{port}_{}.trace", std::process::id()));
        PortServices::global().trace().set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(Mutex::new(
                std::fs::File::create(&path).expect("the trace sink must open"),
            ))),
        );
        for _ in 0..POLLS {
            driver
                .poll_cycle()
                .expect("a refused client must not fail the cycle");
        }

        let logged = std::fs::read_to_string(&path).expect("the trace sink must be readable");
        let _ = std::fs::remove_file(&path);
        let lines = logged
            .lines()
            .filter(|l| l.contains("offset 3 data type does not fit"))
            .count();
        assert_eq!(
            lines, 2,
            "one line per record over {POLLS} polls: {logged:?}"
        );
        assert_eq!(
            log.0.lock().unwrap().len(),
            2 * POLLS as usize,
            "each record's alarm fires on every poll"
        );
    }

    /// R56: a `SCAN="I/O Intr"` asynInt32ArrayIn / asynFloat64ArrayIn waveform
    /// must update every poll. C `readPoller` fires the int32Array / float64Array
    /// interrupt lists with the whole register block decoded from the record's
    /// offset (drvModbusAsyn.cpp:1840-1886); the Rust poll fires the array
    /// interfaces too — but only when a record is bound (the subscriber-presence
    /// gate mirrors C iterating an empty interrupt list). This pins both the fire
    /// (with correct whole-block contents) and the gate (silent when unbound).
    #[test]
    fn poll_cycle_fires_array_interfaces_only_when_a_record_is_bound() {
        // 4 holding registers 0x0001..0x0004, replayed for two polls.
        let pdu = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let mut driver = test_driver(
            "MB_ARRAY_IOINTR",
            test_config(0, 4),
            LinkType::Tcp,
            // Two polls: the framer increments the transaction ID per request
            // (1 then 2), so the replies must carry the matching txid or the
            // poll skips them as stale and times out.
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &pdu)),
                Ok(tcp_response(2, &pdu)),
            ])),
        )
        .expect("non-absolute config must build");

        // INT32_LE reason at addr 0 (rc=2, two registers per element), so the
        // 4-register block decodes to two elements. No prior read: the poller
        // fires purely from the registered subscribers, exactly as a real
        // SCAN="I/O Intr" waveform — which never reads on its own — relies on.
        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Le);

        // --- Poll 1: array records ARE bound (mailbox subscribers present). ---
        let log = FireLog::default();
        let _sub_i = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32Array),
                ..Default::default()
            },
        );
        let _sub_f = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Float64Array),
                ..Default::default()
            },
        );
        let mut rx = log.clone();
        driver.poll_cycle().expect("poll_cycle must succeed");

        let mut int32_arr = None;
        let mut float64_arr = None;
        while let Ok(iv) = rx.try_recv() {
            match (iv.iface, iv.value) {
                (Some(InterfaceType::Int32Array), ParamValue::Int32Array(a)) => {
                    int32_arr = Some(a.to_vec());
                }
                (Some(InterfaceType::Float64Array), ParamValue::Float64Array(a)) => {
                    float64_arr = Some(a.to_vec());
                }
                _ => {}
            }
        }
        // INT32_LE: regs[0..2]=[1,2]=0x0002_0001=131073, regs[2..4]=[3,4]=
        // 0x0004_0003=262147 — the whole block, one element per two registers.
        assert_eq!(
            int32_arr.as_deref(),
            Some(&[131073i32, 262147][..]),
            "asynInt32Array must get the whole-block per-element Int32Le decode"
        );
        assert_eq!(
            float64_arr.as_deref(),
            Some(&[131073.0f64, 262147.0][..]),
            "asynFloat64Array must get the float decode of the same block"
        );

        // --- Poll 2: no array record bound (subscribers dropped) → gate skips. ---
        drop(_sub_i);
        drop(_sub_f);
        let mut rx2 = log.clone();
        driver.poll_cycle().expect("second poll_cycle must succeed");
        while let Ok(iv) = rx2.try_recv() {
            assert!(
                !matches!(
                    iv.iface,
                    Some(InterfaceType::Int32Array) | Some(InterfaceType::Float64Array)
                ),
                "no array interface may fire when no array record is bound \
                 (subscriber-presence gate)"
            );
        }
    }

    /// Every value the poller fires at the clients registered through it,
    /// in firing order.
    #[derive(Default, Clone)]
    struct FireLog(Arc<Mutex<std::collections::VecDeque<asyn_rs::interrupt::InterruptValue>>>);

    impl FireLog {
        /// A record client with `filter`, as device support registers one.
        fn client(
            &self,
            interrupts: &asyn_rs::interrupt::InterruptManager,
            filter: asyn_rs::interrupt::InterruptFilter,
        ) -> asyn_rs::interrupt::SyncCallbackSubscription {
            let log = self.0.clone();
            interrupts
                .register_sync_callback(filter, move |iv| {
                    log.lock().unwrap().push_back(iv.clone());
                })
                .unwrap()
        }

        fn try_recv(&mut self) -> Result<asyn_rs::interrupt::InterruptValue, ()> {
            self.0.lock().unwrap().pop_front().ok_or(())
        }
    }

    /// Drain every buffered interrupt fire for `(reason, addr 0)`, in order.
    /// The R57 on-change tests inspect which interfaces fired each poll.
    fn drain_addr0_fires(
        rx: &mut FireLog,
        reason: usize,
    ) -> Vec<asyn_rs::interrupt::InterruptValue> {
        let mut out = Vec::new();
        while let Ok(iv) = rx.try_recv() {
            if iv.reason == reason && iv.addr == 0 {
                out.push(iv);
            }
        }
        out
    }

    fn count_iface(fires: &[asyn_rs::interrupt::InterruptValue], iface: InterfaceType) -> usize {
        fires.iter().filter(|iv| iv.iface == Some(iface)).count()
    }

    /// A 4-register ReadHoldingRegisters response PDU for the given words.
    fn regs_pdu(words: [u16; 4]) -> Vec<u8> {
        let mut p = vec![0x01u8, 0x03, 0x08];
        for w in words {
            p.push((w >> 8) as u8);
            p.push((w & 0xff) as u8);
        }
        p
    }

    /// R57: a `uInt32Digital` I/O-Intr record fires only on a per-offset masked
    /// change, mirroring C `readPoller` (drvModbusAsyn.cpp:1695-1707) — not every
    /// poll. The first cycle forces; an unchanged word is suppressed even when
    /// a different offset changed (per-offset, not port-wide); a changed word
    /// fires each client whose own `@asynMask` bits changed, with the masked
    /// word.
    #[test]
    fn poll_cycle_uint32_digital_fires_only_on_per_offset_masked_change() {
        let mut driver = test_driver(
            "MB_U32D_ONCHANGE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([1, 2, 3, 4]))), // word@0 = 1
                Ok(tcp_response(2, &regs_pdu([1, 9, 3, 4]))), // word@0 unchanged (only @1 changed)
                Ok(tcp_response(3, &regs_pdu([5, 9, 3, 4]))), // word@0 1 -> 5 (changed bits 0x0004)
            ])),
        )
        .expect("non-absolute config must build");

        // UInt16 reason (rc=1) at addr 0 — the fired word is regs[0].
        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::UInt32Digital),
                ..Default::default()
            },
        );
        // A record whose @asynMask 0x0003 does not cover the bit poll 3 flips.
        let masked = FireLog::default();
        let _masked = masked.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::UInt32Digital),
                uint32_mask: Some(0x0003),
            },
        );
        let mut masked_rx = masked.clone();
        let mut rx = log.clone();

        let u32d = |fires: &[asyn_rs::interrupt::InterruptValue]| -> Vec<(u32, u32)> {
            fires
                .iter()
                .filter_map(|iv| match (iv.iface, &iv.value) {
                    (Some(InterfaceType::UInt32Digital), ParamValue::UInt32Digital(v)) => {
                        Some((*v, iv.uint32_changed_mask))
                    }
                    _ => None,
                })
                .collect()
        };

        // Poll 1: force -> fires word=1 with all bits marked changed.
        driver.poll_cycle().expect("poll 1 must succeed");
        assert_eq!(
            u32d(&drain_addr0_fires(&mut rx, reason)),
            vec![(1, !0)],
            "first poll forces the uInt32Digital fire with all bits marked changed"
        );
        assert_eq!(
            u32d(&drain_addr0_fires(&mut masked_rx, reason)),
            vec![(1, !0)],
            "the forced fire carries the word masked by the client's 0x0003"
        );

        // Poll 2: word@0 unchanged though the block changed (regs[1]) -> no fire.
        driver.poll_cycle().expect("poll 2 must succeed");
        assert!(
            u32d(&drain_addr0_fires(&mut rx, reason)).is_empty(),
            "an unchanged word must not fire uInt32Digital even when another \
             offset changed (per-offset gate, not port-wide)"
        );

        // Poll 3: word@0 1 -> 5 flips 0x0004 only.
        driver.poll_cycle().expect("poll 3 must succeed");
        assert_eq!(
            u32d(&drain_addr0_fires(&mut rx, reason)),
            vec![(5, !0)],
            "a changed word fires the unmasked client"
        );
        assert!(
            drain_addr0_fires(&mut masked_rx, reason).is_empty(),
            "1 & 0x0003 == 5 & 0x0003, so the masked client is not fired"
        );
    }

    /// R57: `int32Array` fires only on a port-wide change (C `forceCallback_ ||
    /// anyChanged`, drvModbusAsyn.cpp:1824), while the int32/int64/float64
    /// scalars AND `float64Array` fire every poll (ADC-averaging, :1716/1860).
    /// An unchanged second poll must therefore drop int32Array but keep the
    /// unconditional fires; a changed third poll fires int32Array again.
    #[test]
    fn poll_cycle_int32_array_gated_on_change_scalars_unconditional() {
        let mut driver = test_driver(
            "MB_ARR_ONCHANGE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([1, 2, 3, 4]))),
                Ok(tcp_response(2, &regs_pdu([1, 2, 3, 4]))), // unchanged
                Ok(tcp_response(3, &regs_pdu([7, 2, 3, 4]))), // regs[0] changed
            ])),
        )
        .expect("non-absolute config must build");

        let (reason, reason_du) = data_param(&driver, ModbusDataType::Int32Le);
        let log = FireLog::default();
        let _si = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32Array),
                ..Default::default()
            },
        );
        let _sf = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Float64Array),
                ..Default::default()
            },
        );
        let _scalars: Vec<_> = [InterfaceType::Int32, InterfaceType::UInt32Digital]
            .into_iter()
            .map(|iface| {
                log.client(
                    &driver.base.interrupts,
                    asyn_rs::interrupt::InterruptFilter {
                        reason: Some(reason),
                        drv_user: reason_du.clone(),
                        addr: Some(0),
                        user_addr: Some(0),
                        iface: Some(iface),
                        ..Default::default()
                    },
                )
            })
            .collect();
        let mut rx = log.clone();

        // Poll 1 (force): int32Array + float64Array + scalars all fire.
        driver.poll_cycle().expect("poll 1 must succeed");
        let f1 = drain_addr0_fires(&mut rx, reason);
        assert_eq!(
            count_iface(&f1, InterfaceType::Int32Array),
            1,
            "poll 1 int32Array"
        );
        assert_eq!(
            count_iface(&f1, InterfaceType::Float64Array),
            1,
            "poll 1 float64Array"
        );
        assert_eq!(
            count_iface(&f1, InterfaceType::Int32),
            1,
            "poll 1 int32 scalar"
        );

        // Poll 2 (unchanged): int32Array gated OFF; float64Array + scalars stay
        // on; uInt32Digital gated off (word unchanged).
        driver.poll_cycle().expect("poll 2 must succeed");
        let f2 = drain_addr0_fires(&mut rx, reason);
        assert_eq!(
            count_iface(&f2, InterfaceType::Int32Array),
            0,
            "int32Array must NOT fire on an unchanged poll (port-wide change gate)"
        );
        assert_eq!(
            count_iface(&f2, InterfaceType::Float64Array),
            1,
            "float64Array fires every poll (unconditional, ADC averaging)"
        );
        assert_eq!(
            count_iface(&f2, InterfaceType::Int32),
            1,
            "int32 scalar fires every poll (unconditional)"
        );
        assert_eq!(
            count_iface(&f2, InterfaceType::UInt32Digital),
            0,
            "uInt32Digital must NOT fire on an unchanged word"
        );

        // Poll 3 (regs[0] changed): int32Array fires again.
        driver.poll_cycle().expect("poll 3 must succeed");
        let f3 = drain_addr0_fires(&mut rx, reason);
        assert_eq!(
            count_iface(&f3, InterfaceType::Int32Array),
            1,
            "int32Array fires again once the block changes"
        );
    }

    /// R57: an `asynOctet` I/O-Intr record fires only when the port data changes
    /// (C `forceCallback_ || anyChanged`, drvModbusAsyn.cpp:1893) — not every
    /// poll. First poll forces; an identical second poll is silent; a changed
    /// third poll fires.
    #[test]
    fn poll_cycle_octet_fires_only_on_change() {
        // StringHigh: each register's high byte is one ASCII char.
        let str_pdu = |s: &[u8; 4]| -> Vec<u8> {
            let mut p = vec![0x01u8, 0x03, 0x08];
            for &c in s {
                p.push(c);
                p.push(0x00);
            }
            p
        };
        let mut cfg = test_config(0, 4);
        cfg.data_type = ModbusDataType::StringHigh;
        let mut driver = test_driver(
            "MB_OCTET_ONCHANGE",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &str_pdu(b"ABCD"))),
                Ok(tcp_response(2, &str_pdu(b"ABCD"))), // unchanged
                Ok(tcp_response(3, &str_pdu(b"ABCE"))), // last char changed
            ])),
        )
        .expect("non-absolute string config must build");

        let (reason, reason_du) = data_param(&driver, ModbusDataType::StringHigh);
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Octet),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        driver.poll_cycle().expect("poll 1 must succeed");
        let fires = drain_addr0_fires(&mut rx, reason);
        assert_eq!(
            count_iface(&fires, InterfaceType::Octet),
            1,
            "first poll forces the octet fire"
        );
        // C passes ASYN_EOM_CNT (drvModbusAsyn.cpp:1921).
        let octet = fires
            .iter()
            .find(|iv| iv.iface == Some(InterfaceType::Octet));
        assert_eq!(octet.unwrap().eom_reason, EomReason::CNT);

        driver.poll_cycle().expect("poll 2 must succeed");
        assert_eq!(
            count_iface(&drain_addr0_fires(&mut rx, reason), InterfaceType::Octet),
            0,
            "an unchanged poll must not fire octet (port-wide change gate)"
        );

        driver.poll_cycle().expect("poll 3 must succeed");
        assert_eq!(
            count_iface(&drain_addr0_fires(&mut rx, reason), InterfaceType::Octet),
            1,
            "octet fires again once the string changes"
        );
    }

    /// R57: an I/O error forces the on-change callbacks even if the data is
    /// unchanged, mirroring C's `forceCallback_` on an I/O-status transition
    /// (drvModbusAsyn.cpp:1654) — once on the way down (the failed cycle fires
    /// the last good data with the failing status, R8-69) and once on the way
    /// back up, so the recovered cycle re-fires uInt32Digital with `!0` despite
    /// the word being identical.
    /// An octet port with autoConnect off: what `ManualLink` does and sees.
    #[derive(Default)]
    struct LinkState {
        connected: bool,
        refuse_connect: bool,
        writes: usize,
    }

    /// [`ReplayTransport`] over a port whose connection C `doModbusIO`
    /// manages itself.
    struct ManualLink {
        replies: ReplayTransport,
        state: Arc<Mutex<LinkState>>,
    }

    impl OctetTransport for ManualLink {
        fn write_frame(&mut self, data: &[u8]) -> crate::error::ModbusResult<()> {
            self.state.lock().unwrap().writes += 1;
            self.replies.write_frame(data)
        }
        fn read_frame(
            &mut self,
            expected: usize,
            timeout: Duration,
        ) -> crate::error::ModbusResult<Vec<u8>> {
            self.replies.read_frame(expected, timeout)
        }
        fn manual_connection(&self) -> Option<bool> {
            Some(self.state.lock().unwrap().connected)
        }
        fn disconnect_device(&mut self) -> crate::error::ModbusResult<()> {
            self.state.lock().unwrap().connected = false;
            Ok(())
        }
        fn connect_device(&mut self) -> crate::error::ModbusResult<()> {
            let mut state = self.state.lock().unwrap();
            if state.refuse_connect {
                return Err(ModbusError::Io(
                    crate::error::IoStatus::Error,
                    "connect refused".into(),
                ));
            }
            state.connected = true;
            Ok(())
        }
    }

    /// drvModbusAsyn.cpp:1968-2003: with autoConnect off, an I/O error or a
    /// dropped link makes `doModbusIO` disconnect and reconnect the device
    /// first, and a failed connect ends it before any request goes out.
    #[test]
    fn do_modbus_io_reconnects_a_manual_link_as_c() {
        use asyn_rs::trace::{TraceFile, TraceInfoMask};
        let port = "MB_RECONNECT";
        let state = Arc::new(Mutex::new(LinkState::default()));
        let mut driver = test_driver(
            port,
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ManualLink {
                replies: ReplayTransport::new(vec![
                    Ok(tcp_response(1, &regs_pdu([1, 2, 3, 4]))),
                    Ok(tcp_response(2, &regs_pdu([1, 2, 3, 4]))),
                ]),
                state: Arc::clone(&state),
            }),
        )
        .expect("non-absolute config must build");
        let path = std::env::temp_dir().join(format!("{port}_{}.trace", std::process::id()));
        let trace = asyn_rs::services::PortServices::global().trace().clone();
        trace.set_trace_mask(Some(port), TraceMask::ERROR | TraceMask::FLOW);
        trace.set_trace_info_mask(Some(port), TraceInfoMask::empty());
        trace.set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(Mutex::new(std::fs::File::create(&path).unwrap()))),
        );
        let p = "drvModbusAsyn::doModbusIO port MB_RECONNECT";
        let seen = std::cell::Cell::new(0);
        let take = || {
            let text = std::fs::read_to_string(&path).unwrap();
            let new = text[seen.replace(text.len())..].to_owned();
            new.lines()
                .filter_map(|l| l.strip_prefix(p).map(str::to_owned))
                .collect::<Vec<_>>()
        };

        // ioStatus_ starts as asynError, so the first transaction reconnects.
        let _ = driver.poll_cycle();
        assert_eq!(
            take(),
            [
                " has I/O error",
                " is disconnected",
                " disconnect device OK",
                " connect device OK"
            ]
        );
        assert_eq!(driver.io_status, AsynStatus::Success);

        let _ = driver.poll_cycle();
        assert_eq!(
            take(),
            Vec::<String>::new(),
            "a good, connected link is left alone"
        );

        {
            let mut s = state.lock().unwrap();
            s.connected = false;
            s.refuse_connect = true;
        }
        let writes = state.lock().unwrap().writes;
        let _ = driver.poll_cycle();
        assert_eq!(
            take(),
            [
                " is disconnected",
                " disconnect device OK",
                " connect device error=connect refused"
            ]
        );
        assert_eq!(state.lock().unwrap().writes, writes, "C skips the request");
        assert_eq!(driver.io_status, AsynStatus::Error);
        let _ = std::fs::remove_file(&path);
    }

    /// C `doModbusIO` prints the writeRead status edge, not every failure
    /// (drvModbusAsyn.cpp:2187-2203), and a Modbus exception at ERROR, or at
    /// WARNING for exception 5 (:2229-2246); all go through `pasynUserSelf`.
    #[test]
    fn do_modbus_io_traces_as_c() {
        use asyn_rs::trace::{TraceFile, TraceInfoMask};
        let port = "MB_IO_TRACE";
        let mut driver = test_driver(
            port,
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Err(ModbusError::Io(
                    crate::error::IoStatus::Disconnected,
                    "port SP1 not connected".into(),
                )),
                Err(ModbusError::Io(
                    crate::error::IoStatus::Disconnected,
                    "port SP1 not connected".into(),
                )),
                Ok(tcp_response(3, &regs_pdu([1, 2, 3, 4]))),
                Ok(tcp_response(4, &[0x01, 0x83, 0x02])),
                Ok(tcp_response(5, &[0x01, 0x83, 0x05])),
                Ok(tcp_response(6, &[0x01, 0x03, 0x04, 0, 1, 0, 2])),
            ])),
        )
        .expect("non-absolute config must build");
        let path = std::env::temp_dir().join(format!("{port}_{}.trace", std::process::id()));
        let trace = asyn_rs::services::PortServices::global().trace().clone();
        trace.set_trace_mask(Some(port), TraceMask::ERROR | TraceMask::WARNING);
        trace.set_trace_info_mask(Some(port), TraceInfoMask::empty());
        trace.set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(Mutex::new(std::fs::File::create(&path).unwrap()))),
        );
        for _ in 0..6 {
            let _ = driver.poll_cycle();
        }
        let logged = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(
            logged,
            "drvModbusAsyn::doModbusIO port MB_IO_TRACE error calling writeRead, \
             error=port SP1 not connected, nwrite=6/6, nread=0\n\
             drvModbusAsyn::doModbusIO port MB_IO_TRACE writeRead status back to normal \
             having had 2 errors, nwrite=6/6, nread=10\n\
             drvModbusAsyn::doModbusIO port MB_IO_TRACE Modbus exception=2\n\
             drvModbusAsyn::doModbusIO port MB_IO_TRACE Modbus exception=5\n\
             drvModbusAsyn::doModbusIO, port MB_IO_TRACE expected 4 words, actually received 2\n"
        );
    }

    #[test]
    fn poll_cycle_io_error_forces_next_unchanged_cycle() {
        let mut driver = test_driver(
            "MB_FORCE_RECOVER",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([1, 2, 3, 4]))), // poll 1 ok
                Err(ModbusError::Timeout),                    // poll 2 I/O error
                Ok(tcp_response(3, &regs_pdu([1, 2, 3, 4]))), // poll 3 ok, UNCHANGED
            ])),
        )
        .expect("non-absolute config must build");

        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::UInt32Digital),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        driver.poll_cycle().expect("poll 1 must succeed");
        let _ = drain_addr0_fires(&mut rx, reason); // discard the forced first fire

        // Poll 2 errors: the I/O-status transition forces a re-fire carrying the
        // last good word and the failing status (C :1654/1697), so the record
        // alarms instead of freezing.
        driver
            .poll_cycle()
            .expect("an I/O error reaches the records as a callback status, not as an Err");
        let f2 = drain_addr0_fires(&mut rx, reason);
        let u32d2: Vec<(u32, u32, AsynStatus)> = f2
            .iter()
            .filter_map(|iv| match (iv.iface, &iv.value) {
                (Some(InterfaceType::UInt32Digital), ParamValue::UInt32Digital(v)) => {
                    Some((*v, iv.uint32_changed_mask, iv.aux_status))
                }
                _ => None,
            })
            .collect();
        assert_eq!(
            u32d2,
            vec![(1, !0, AsynStatus::Timeout)],
            "the failed poll forces a re-fire of the last good word with the failing status"
        );

        // Poll 3: data identical to poll 1, but the error forced a re-fire.
        driver.poll_cycle().expect("poll 3 must succeed");
        let f3 = drain_addr0_fires(&mut rx, reason);
        let u32d: Vec<(u32, u32)> = f3
            .iter()
            .filter_map(|iv| match (iv.iface, &iv.value) {
                (Some(InterfaceType::UInt32Digital), ParamValue::UInt32Digital(v)) => {
                    Some((*v, iv.uint32_changed_mask))
                }
                _ => None,
            })
            .collect();
        assert_eq!(
            u32d,
            vec![(1, !0)],
            "post-I/O-error recovery forces a uInt32Digital re-fire (mask !0) even \
             though the word is unchanged"
        );
    }

    /// R57, restated for the scoped-skip rule of finding 7. A subscriber bound
    /// at a tail offset whose datatype overruns the block (INT32_LE, rc=2, at
    /// the last register) no longer aborts the cycle: it is skipped, every
    /// other binding is serviced, and the on-change baseline advances as on any
    /// clean cycle. The old contract — abort, then re-arm `force_callback` so
    /// the next clean cycle recovers — existed only to repair that abort, so
    /// with nothing lost a later identical cycle must stay quiet on the
    /// on-change-gated interfaces instead of re-firing unchanged data.
    #[test]
    fn a_skipped_binding_does_not_freeze_the_on_change_baseline() {
        let mut driver = test_driver(
            "MB_MIDLOOP_ABORT",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([1, 2, 3, 4]))),
                Ok(tcp_response(2, &regs_pdu([1, 2, 3, 4]))), // unchanged
                Ok(tcp_response(3, &regs_pdu([1, 2, 3, 4]))), // unchanged
            ])),
        )
        .expect("non-absolute config must build");

        let (u16_reason, u16_reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let (i32_reason, i32_reason_du) = data_param(&driver, ModbusDataType::Int32Le);

        // Good uInt32Digital binding at addr 0 (word = regs[0], always decodable).
        let log = FireLog::default();
        let _good = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(u16_reason),
                drv_user: u16_reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::UInt32Digital),
                ..Default::default()
            },
        );
        let _good_i32 = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(u16_reason),
                drv_user: u16_reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        let u32d = |fires: &[asyn_rs::interrupt::InterruptValue]| -> Vec<(u32, u32)> {
            fires
                .iter()
                .filter_map(|iv| match (iv.iface, &iv.value) {
                    (Some(InterfaceType::UInt32Digital), ParamValue::UInt32Digital(v)) => {
                        Some((*v, iv.uint32_changed_mask))
                    }
                    _ => None,
                })
                .collect()
        };

        // Poll 1: clean forced first cycle -> uInt32Digital@0 fires (1, !0);
        // force cleared, prev_data advanced.
        driver.poll_cycle().expect("poll 1 must succeed");
        assert_eq!(u32d(&drain_addr0_fires(&mut rx, u16_reason)), vec![(1, !0)]);

        // Bind an INT32_LE (rc=2) subscriber at addr 3: regs[3..] is one word, so
        // the per-offset read_int32 decode errors and aborts the cycle mid-loop.
        let sub_bad = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(i32_reason),
                drv_user: i32_reason_du.clone(),
                addr: Some(3),
                user_addr: Some(3),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );

        // Poll 2: the tail binding is skipped, the rest of the cycle runs.
        driver
            .poll_cycle()
            .expect("a tail-offset decode overrun must not abort poll 2");
        let fires = drain_addr0_fires(&mut rx, u16_reason);
        assert_eq!(
            count_iface(&fires, InterfaceType::Int32),
            1,
            "the healthy binding must still be serviced in the cycle that skips \
             the unserviceable one"
        );
        assert!(
            u32d(&fires).is_empty(),
            "the word is unchanged and the force was cleared by poll 1, so the \
             on-change-gated interface must stay quiet"
        );

        // Drop the bad binding so poll 3 has nothing to skip.
        drop(sub_bad);

        // Poll 3: data identical to poll 1, and poll 2 advanced the baseline
        // like any completed cycle — there is nothing to recover, so the
        // on-change-gated uInt32Digital@0 stays quiet.
        driver.poll_cycle().expect("poll 3 must succeed");
        assert!(
            u32d(&drain_addr0_fires(&mut rx, u16_reason)).is_empty(),
            "a skipped binding costs nothing but its own record, so no later \
             cycle owes a forced re-fire of unchanged data"
        );
    }

    #[test]
    fn parse_configure_args_named_datatype() {
        let parsed = parse_configure_args(&args(vec![
            ArgValue::String("PLC1".into()),
            ArgValue::String("OCTET1".into()),
            ArgValue::Int(1),
            ArgValue::Int(3), // ReadHoldingRegisters
            ArgValue::Int(0),
            ArgValue::Int(10),
            ArgValue::String("INT32_LE".into()),
            ArgValue::Int(100),
            ArgValue::String("Koyo".into()),
        ]))
        .unwrap();
        assert_eq!(parsed.port_name, "PLC1");
        assert_eq!(parsed.octet_port, "OCTET1");
        let cfg = parsed.config().unwrap();
        assert_eq!(cfg.function, ModbusFunctionCode::ReadHoldingRegisters);
        assert_eq!(cfg.data_type, ModbusDataType::Int32Le);
        assert_eq!(cfg.length, 10);
        assert_eq!(cfg.poll_delay, Duration::from_millis(100));
        assert_eq!(cfg.readback_offset(), 0);
    }

    /// R53: `modbusInterposeConfig` reads the optional `timeoutMsec` and
    /// `writeDelayMsec` args (C modbusInterpose.c:134-136) instead of dropping
    /// them — a configured read timeout and inter-frame write delay must reach
    /// the transport.
    #[test]
    fn parse_interpose_args_reads_timeout_and_write_delay() {
        // All four args: timeout 500 ms, write delay 50 ms.
        let (port, s) = parse_interpose_args(&args(vec![
            ArgValue::String("OCTET1".into()),
            ArgValue::Int(0), // TCP
            ArgValue::Int(500),
            ArgValue::Int(50),
        ]))
        .unwrap();
        assert_eq!(port, "OCTET1");
        assert_eq!(s.link, LinkType::Tcp);
        assert_eq!(s.timeout, Duration::from_millis(500));
        assert_eq!(s.write_delay, Duration::from_millis(50));

        // Omitted/zero timeout falls back to DEFAULT_TIMEOUT (READ_TIMEOUT);
        // omitted/zero write delay is zero.
        let (_, s) = parse_interpose_args(&args(vec![
            ArgValue::String("OCTET2".into()),
            ArgValue::Int(0),
            ArgValue::Int(0),
        ]))
        .unwrap();
        assert_eq!(s.timeout, crate::driver::READ_TIMEOUT);
        assert_eq!(s.write_delay, Duration::ZERO);

        // Bare two-arg form: defaults for both.
        let (_, s) = parse_interpose_args(&args(vec![
            ArgValue::String("OCTET3".into()),
            ArgValue::Int(1), // RTU
        ]))
        .unwrap();
        assert_eq!(s.link, LinkType::Rtu);
        assert_eq!(s.timeout, crate::driver::READ_TIMEOUT);
        assert_eq!(s.write_delay, Duration::ZERO);

        // An omitted linkType is C's `args[1].ival` 0, Modbus/TCP
        // (modbusInterpose.c:521).
        let (_, s) = parse_interpose_args(&args(vec![
            ArgValue::String("OCTET4".into()),
            ArgValue::Missing,
        ]))
        .unwrap();
        assert_eq!(s.link, LinkType::Tcp);

        // record/take round-trip preserves the settings.
        record_interpose(
            "OCTET_RT",
            InterposeSettings {
                link: LinkType::Rtu,
                timeout: Duration::from_millis(750),
                write_delay: Duration::from_millis(20),
            },
        );
        let got = take_interpose("OCTET_RT");
        assert_eq!(got.timeout, Duration::from_millis(750));
        assert_eq!(got.write_delay, Duration::from_millis(20));
        // An unconfigured port yields the defaults.
        let def = take_interpose("OCTET_NEVER_SET");
        assert_eq!(def.link, LinkType::Tcp);
        assert_eq!(def.timeout, crate::driver::READ_TIMEOUT);
        assert_eq!(def.write_delay, Duration::ZERO);
    }

    #[test]
    fn parse_configure_args_numeric_datatype() {
        // Data type index 4 = UInt16 (5th entry, 0-based).
        let cfg = parse_configure_args(&args(vec![
            ArgValue::String("P".into()),
            ArgValue::String("O".into()),
            ArgValue::Int(1),
            ArgValue::Int(4),
            ArgValue::Int(0),
            ArgValue::Int(5),
            ArgValue::String("4".into()),
            ArgValue::Int(0),
        ]))
        .unwrap()
        .config()
        .unwrap();
        assert_eq!(cfg.data_type, ModbusDataType::UInt16);
        // C `atoi` stops at the first non-digit.
        let cfg = parse_configure_args(&args(vec![
            ArgValue::String("P".into()),
            ArgValue::String("O".into()),
            ArgValue::Int(1),
            ArgValue::Int(4),
            ArgValue::Int(0),
            ArgValue::Int(5),
            ArgValue::String("4 # UINT16".into()),
            ArgValue::Int(0),
        ]))
        .unwrap()
        .config()
        .unwrap();
        assert_eq!(cfg.data_type, ModbusDataType::UInt16);
    }

    /// C checks the function and the length in the constructor, after
    /// registerPort (drvModbusAsyn.cpp:259-280), so parsing accepts them and
    /// `config` refuses with C's line.
    #[test]
    fn config_refuses_function_and_length_with_the_constructor_lines() {
        let config = |function: i64, length: i64| {
            parse_configure_args(&args(vec![
                ArgValue::String("P".into()),
                ArgValue::String("O".into()),
                ArgValue::Int(1),
                ArgValue::Int(function),
                ArgValue::Int(0),
                ArgValue::Int(length),
                ArgValue::String("UINT16".into()),
                ArgValue::Int(0),
            ]))
            .unwrap()
            .config()
            .unwrap_err()
        };
        assert_eq!(
            config(99, 5),
            "drvModbusAsyn::drvModbusAsyn port P unsupported Modbus function 99"
        );
        assert_eq!(
            config(3, 0),
            "drvModbusAsyn::drvModbusAsyn, port P memory length<=0"
        );
        assert_eq!(
            config(3, 126),
            "drvModbusAsyn::drvModbusAsyn, port P memory length=126 too large, max=125"
        );
        // An omitted int is C's `ival` 0 (drvModbusAsyn.cpp:3172), so it
        // reaches the constructor's check rather than a parse refusal.
        let omitted = parse_configure_args(&args(vec![
            ArgValue::String("P".into()),
            ArgValue::String("O".into()),
            ArgValue::Int(1),
            ArgValue::Int(3),
            ArgValue::Int(0),
            ArgValue::Missing,
            ArgValue::String("UINT16".into()),
            ArgValue::Missing,
        ]))
        .unwrap();
        assert_eq!((omitted.length, omitted.poll_msec), (0, 0));
        assert_eq!(
            omitted.config().unwrap_err(),
            "drvModbusAsyn::drvModbusAsyn, port P memory length<=0"
        );
    }

    #[test]
    fn parse_configure_args_rejects_unknown_datatype() {
        let err = parse_configure_args(&args(vec![
            ArgValue::String("P".into()),
            ArgValue::String("O".into()),
            ArgValue::Int(1),
            ArgValue::Int(3),
            ArgValue::Int(0),
            ArgValue::Int(5),
            ArgValue::String("NONSENSE".into()),
            ArgValue::Int(0),
        ]))
        .unwrap_err();
        assert!(err.contains("data type"));
    }
    // ---- R7-63: scalar writes must not stage into the register cache ----

    /// C `writeInt32` (drvModbusAsyn.cpp:748-776) converts the value into a
    /// LOCAL `epicsUInt16 buffer[4]` and sends that; `data_` — the register
    /// cache the poller fills and `readInt32` (`:541,:550`) serves — is never
    /// touched. So a read record on a write port keeps returning the
    /// last-polled / init-read value after a write, not the just-written one.
    #[test]
    fn relative_scalar_write_leaves_the_register_cache_untouched() {
        // WriteMultipleRegisters echo response.
        let pdu = [0x01u8, 0x10, 0x00, 0x00, 0x00, 0x01];
        // A poller-less write port with a non-zero poll delay, so the
        // constructor `readOnce` runs and is what fills the cache — the write
        // ack is then the port's SECOND transaction.
        let mut cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 4);
        cfg.poll_delay = Duration::from_millis(100);
        let mut driver = test_driver(
            "MB_WR_NOSTAGE",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &read_once_reply(4, 0x1111))),
                Ok(tcp_response(2, &pdu)),
            ])),
        )
        .expect("config must build");
        assert_eq!(
            driver.engine.data()[0],
            0x1111,
            "the constructor readOnce must seed the cache from the PLC"
        );

        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        driver
            .write_int32(&mut user, 0x2222)
            .expect("scalar write must succeed");

        assert_eq!(
            driver.engine.data()[0],
            0x1111,
            "C's scalar write converts into a local buffer; the cache keeps the polled value"
        );
        assert_eq!(
            driver.read_int32(&user).expect("cached read"),
            0x1111,
            "a read on the write port is served the polled value, not the written one"
        );
    }

    /// C's data writes (drvModbusAsyn.cpp:739-787, :1506-1550) send the
    /// registers and stop: no param is set and no `callParamCallbacks` runs,
    /// so neither the written value nor the statistics the write moved post.
    #[test]
    fn relative_data_write_posts_nothing() {
        let mut driver = test_driver(
            "MB_WR_NOPOST",
            write_config(ModbusFunctionCode::WriteMultipleRegisters, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &[0x01, 0x10, 0x00, 0x00, 0x00, 0x01])),
                Ok(tcp_response(2, &[0x01, 0x10, 0x00, 0x00, 0x00, 0x01])),
            ])),
        )
        .expect("config must build");
        let mut rx = subscribe_opened(&mut driver);
        let mut user = AsynUser::new(driver.data_reason).with_addr(0);
        driver.write_int32(&mut user, 7).expect("int32 write");
        let (reason, drv_user) = data_param(&driver, ModbusDataType::StringHigh);
        let mut user = AsynUser::new(reason).with_drv_user(drv_user).with_addr(0);
        driver.write_octet(&mut user, b"Hi").expect("octet write");

        assert_eq!(driver.engine.stats.write_ok, 2);
        if let Ok(iv) = rx.try_recv() {
            panic!("a data write posted {iv:?}");
        }
    }

    /// C hands a non-data `writeUInt32Digital`/`writeInt64` to
    /// `asynPortDriver` (drvModbusAsyn.cpp:643, :951), which stores and posts
    /// it, and ignores a non-data `writeFloat64` (:1094-1101). None of them
    /// touches the wire.
    #[test]
    fn non_data_writes_take_the_asyn_port_driver_path() {
        let mut driver = test_driver(
            "MB_WR_NONDATA",
            write_config(ModbusFunctionCode::WriteMultipleRegisters, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![])),
        )
        .expect("config must build");
        let u32_reason = driver
            .base
            .create_param("X_U32", ParamType::UInt32Digital)
            .unwrap();
        let i64_reason = driver.base.create_param("X_I64", ParamType::Int64).unwrap();
        let mut rx = subscribe_opened(&mut driver);

        driver
            .write_uint32_digital(&mut AsynUser::new(u32_reason).with_addr(0), 0x5, 0xF)
            .expect("generic uint32 write");
        driver
            .write_int64(&mut AsynUser::new(i64_reason).with_addr(0), 1 << 40)
            .expect("generic int64 write");
        driver
            .write_float64(&mut AsynUser::new(driver.read_ok_reason).with_addr(0), 1.0)
            .expect("a non-data float64 write is ignored");

        assert_eq!(driver.base.get_uint32_param(u32_reason, 0).unwrap(), 0x5);
        assert_eq!(driver.base.get_int64_param(i64_reason, 0).unwrap(), 1 << 40);
        assert_eq!(
            driver
                .base
                .get_int32_param(driver.read_ok_reason, 0)
                .unwrap(),
            0
        );
        let mut posted = Vec::new();
        while let Ok(iv) = rx.try_recv() {
            posted.push(iv.reason);
        }
        assert!(posted.contains(&u32_reason), "{posted:?}");
        assert!(posted.contains(&i64_reason), "{posted:?}");
        assert_eq!(
            driver.engine.stats.write_ok + driver.engine.stats.io_errors,
            0
        );
    }

    /// The uint32-digital scalar write is the same C shape (`epicsUInt16 data
    /// = value;` at drvModbusAsyn.cpp:578, sent from that local) — no staging.
    #[test]
    fn relative_uint32_digital_write_leaves_the_register_cache_untouched() {
        let pdu = [0x01u8, 0x06, 0x00, 0x00, 0x00, 0x0f];
        let cfg = write_config(ModbusFunctionCode::WriteSingleRegister, 4);
        let mut driver = test_driver(
            "MB_WR_DIG_NOSTAGE",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("config must build");
        driver.engine.data_mut()[0] = 0x1111;

        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        // mask 0xFFFF -> straight write, no read/modify/write.
        driver
            .write_uint32_digital(&mut user, 0x000f, 0xffff)
            .expect("digital write must succeed");

        assert_eq!(driver.engine.data()[0], 0x1111, "cache untouched");
    }

    /// Control: the ARRAY write does stage. C `writeInt32Array`
    /// (drvModbusAsyn.cpp:1402) converts straight into `data_` and transmits
    /// from it (`dataAddress = data_ + offset`), so the cache carries the
    /// written registers.
    #[test]
    fn relative_array_write_stages_into_the_register_cache() {
        let pdu = [0x01u8, 0x10, 0x00, 0x00, 0x00, 0x02];
        let cfg = write_config(ModbusFunctionCode::WriteMultipleRegisters, 4);
        let mut driver = test_driver(
            "MB_WR_ARR_STAGE",
            cfg,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Ok(tcp_response(1, &pdu))])),
        )
        .expect("config must build");
        driver.engine.data_mut()[0] = 0x1111;
        driver.engine.data_mut()[1] = 0x1111;

        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let mut user = AsynUser::new(reason).with_drv_user(reason_du.clone());
        user.addr = 0;
        driver
            .write_int32_array(&user, &[0x2222, 0x3333])
            .expect("array write must succeed");

        assert_eq!(driver.engine.data()[0], 0x2222, "array write stages reg 0");
        assert_eq!(driver.engine.data()[1], 0x3333, "array write stages reg 1");
    }

    /// R8-69: the poll cycle's I/O status is port state that reaches the records
    /// as their callback status — it is never a reason to stop delivering.
    /// Walks C `readPoller`'s full status state machine (drvModbusAsyn.cpp:
    /// 1644-1654, :1928-1934) across four cycles:
    ///
    /// 1. clean poll → callbacks carry `Success` and the fresh data;
    /// 2. I/O failure (transition) → `forceCallback_` set, callbacks still fire,
    ///    carrying the failing status and the last good data (records alarm);
    /// 3. I/O failure again (persistent) → callbacks skipped, 1.0 s backoff asked
    ///    for, no `Err` out of the cycle;
    /// 4. link restored → status transition forces the callbacks again, now with
    ///    `Success` and the fresh data (records recover).
    #[test]
    fn poll_cycle_delivers_io_error_status_to_records_and_recovers() {
        let good1 = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        let good2 = [0x01u8, 0x03, 0x08, 0, 9, 0, 8, 0, 7, 0, 6];
        // Cycle 1 succeeds, cycles 2 and 3 time out, cycle 4 succeeds. The
        // transaction id advances on every request, failed ones included.
        let mut driver = test_driver(
            "MB_IO_ERR",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &good1)),
                Err(ModbusError::Timeout),
                Err(ModbusError::Timeout),
                Ok(tcp_response(4, &good2)),
            ])),
        )
        .expect("non-absolute config must build");

        let (reason, reason_du) = data_param(&driver, ModbusDataType::UInt16);
        let log = FireLog::default();
        let _sub = log.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                drv_user: reason_du.clone(),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let mut rx = log.clone();

        // The Int32 fires this cycle produced, as (value, aux_status).
        let int32_fires = |rx: &mut FireLog| {
            let mut out = Vec::new();
            while let Ok(iv) = rx.try_recv() {
                if iv.reason == reason
                    && iv.addr == 0
                    && iv.iface == Some(InterfaceType::Int32)
                    && let ParamValue::Int32(v) = iv.value
                {
                    out.push((v, iv.aux_status));
                }
            }
            out
        };

        // 1. Clean poll.
        driver.poll_cycle().expect("clean poll must succeed");
        assert_eq!(
            int32_fires(&mut rx),
            vec![(1, AsynStatus::Success)],
            "a clean cycle delivers the fresh value with Success status"
        );

        // 2. First failure — an I/O-status transition. C fires every interrupt
        // list with `auxStatus = ioStatus_` (:1699 uInt32Digital, :1738
        // int32), so the record alarms (READ/INVALID) while keeping the
        // last good value.
        driver
            .poll_cycle()
            .expect("an I/O error is delivered to the records, not returned as a request failure");
        assert_eq!(
            int32_fires(&mut rx),
            vec![(1, AsynStatus::Timeout)],
            "the error transition fires the last good data with the failing status"
        );
        assert!(
            !driver.poll_backoff.load(Ordering::Relaxed),
            "the transition cycle does not back off — C only sleeps once the error persists"
        );

        // 3. Second failure — persistent. C skips the callbacks entirely and
        // sleeps 1.0 s (:1647-1651); the records already carry the alarm.
        driver
            .poll_cycle()
            .expect("a persistent I/O error must not end the cycle in an error either");
        assert!(
            int32_fires(&mut rx).is_empty(),
            "a persistent error fires no callbacks"
        );
        assert!(
            driver.poll_backoff.load(Ordering::Relaxed),
            "a persistent error asks the poller for C's 1.0 s backoff"
        );
        assert_eq!(
            driver.engine.stats.io_errors, 2,
            "both failed polls counted as I/O errors"
        );

        // 4. Link restored — the status transition forces the callbacks.
        driver
            .poll_cycle()
            .expect("the recovered poll must succeed");
        assert_eq!(
            int32_fires(&mut rx),
            vec![(9, AsynStatus::Success)],
            "recovery re-fires every record with the fresh value and Success status"
        );
    }

    /// C `readPoller` does its I/O, then waits for `interruptAccept` before
    /// the callbacks (drvModbusAsyn.cpp:1663-1667). A poll that fails before
    /// `iocInit` must reach the records once the gate opens: fanned out into
    /// the closed gate, it set `prev_io_status` and every later failure read
    /// as persistent, so a 100 ms port's records stayed UDF.
    #[test]
    fn a_poll_before_interrupt_accept_fans_out_once_the_gate_opens() {
        use epics_base_rs::runtime::interrupt_accept::InterruptGate;
        // One response: the delivery after the gate opens does no I/O.
        let mut driver = test_driver(
            "MB_PRE_INIT",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![Err(ModbusError::Timeout)])),
        )
        .expect("non-absolute config must build");
        let gate = InterruptGate::new();
        driver.base.own_interrupts(gate.clone());
        let (reason, _) = data_param(&driver, ModbusDataType::UInt16);
        let mut rx = FireLog::default();
        let _sub = rx.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let int32_fires = |rx: &mut FireLog| {
            let mut out = Vec::new();
            while let Ok(iv) = rx.try_recv() {
                if iv.reason == reason && iv.iface == Some(InterfaceType::Int32) {
                    out.push(iv.aux_status);
                }
            }
            out
        };

        driver.poll_cycle().unwrap();
        assert!(
            int32_fires(&mut rx).is_empty(),
            "no fan-out into a closed gate"
        );
        assert!(driver.fanout_pending.load(Ordering::Relaxed));

        let mut deliver = DeliverKept::user(driver.read_reason);
        driver.write_int32(&mut deliver, 1).unwrap();
        assert!(int32_fires(&mut rx).is_empty(), "the gate is still closed");
        assert!(driver.fanout_pending.load(Ordering::Relaxed));

        gate.set(true);
        for fires in [vec![AsynStatus::Timeout], vec![]] {
            driver.write_int32(&mut deliver, 1).unwrap();
            assert_eq!(int32_fires(&mut rx), fires);
            assert!(!driver.fanout_pending.load(Ordering::Relaxed));
        }
        assert_eq!(driver.engine.stats.io_errors, 1, "the delivery did no I/O");
    }

    /// MODBUS_READ reads the slave whether or not a block is kept, and the
    /// records get the newest one only.
    #[test]
    fn a_modbus_read_never_stands_in_for_a_kept_block() {
        use epics_base_rs::runtime::interrupt_accept::InterruptGate;
        let block = |txid, first| Ok(tcp_response(txid, &regs_pdu([first, 2, 3, 4])));
        let mut driver = test_driver(
            "MB_READ_KEPT",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                block(1, 111),
                block(2, 222),
                block(3, 333),
            ])),
        )
        .unwrap();
        let gate = InterruptGate::new();
        driver.base.own_interrupts(gate.clone());
        let (mut rx, _sub) = int32_client(&driver);
        let mut read = AsynUser::new(driver.read_reason).with_addr(0);

        driver.write_int32(&mut read, 1).unwrap();
        driver.write_int32(&mut read, 1).unwrap();
        assert!(int32_values(&mut rx).is_empty());
        assert_eq!(driver.engine.data()[0], 222);

        gate.set(true);
        driver.write_int32(&mut read, 1).unwrap();
        assert_eq!(int32_values(&mut rx), [333]);
        driver
            .write_int32(&mut DeliverKept::user(driver.read_reason), 1)
            .unwrap();
        assert!(int32_values(&mut rx).is_empty());
    }

    /// The I/O Intr client of a longin on register 0.
    fn int32_client(
        driver: &ModbusPortDriver,
    ) -> (FireLog, asyn_rs::interrupt::SyncCallbackSubscription) {
        let (reason, _) = data_param(driver, ModbusDataType::UInt16);
        let log = FireLog::default();
        let client = log.client(
            &driver.base.interrupts,
            InterruptFilter {
                reason: Some(reason),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        (log, client)
    }

    fn int32_values(log: &mut FireLog) -> Vec<i32> {
        std::iter::from_fn(|| log.try_recv().ok())
            .map(|iv| match iv.value {
                ParamValue::Int32(v) => v,
                other => panic!("{other:?}"),
            })
            .collect()
    }

    /// A PINI record's MODBUS_READ runs before `iocInit` ends, on a port that
    /// polls on demand or hardly ever: its block reaches the records at the
    /// open, and the next MODBUS_READ brings the slave's new one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_read_before_ioc_init_ends_is_delivered_at_its_end() {
        use epics_base_rs::runtime::interrupt_accept::InterruptGate;
        for (name, poll_delay) in [
            ("MB_PINI_READ_0", Duration::ZERO),
            ("MB_PINI_READ_LONG", fact_budget::FACT_BUDGET * 10),
        ] {
            let mut config = test_config(0, 4);
            config.poll_delay = poll_delay;
            let transport = ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([111, 2, 3, 4]))),
                Ok(tcp_response(2, &regs_pdu([222, 2, 3, 4]))),
            ]);
            let written = transport.written_handle();
            let mut driver = test_driver(name, config, LinkType::Tcp, Box::new(transport)).unwrap();
            let gate = InterruptGate::new();
            driver.base.own_interrupts(gate.clone());
            let (mut rx, _sub) = int32_client(&driver);
            let read_reason = driver.read_reason;
            let (delay, wake) = (driver.poll_delay.clone(), driver.poll_wake.clone());
            let backoff = driver.poll_backoff.clone();
            let pending = driver.fanout_pending.clone();
            let (runtime, _jh) =
                create_port_runtime_unclaimed(driver, RuntimeConfig::default()).unwrap();
            let handle = runtime.port_handle().clone();
            let poller = tokio::spawn(read_poller(
                handle.clone(),
                read_reason,
                delay,
                wake,
                backoff,
                pending,
            ));

            handle.write_int32(read_reason, 0, 1).await.unwrap();
            assert!(int32_values(&mut rx).is_empty());
            gate.set(true);
            let values = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                loop {
                    let values = int32_values(&mut rx);
                    if !values.is_empty() {
                        break values;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("the open must deliver the kept block");
            assert_eq!(values, [111]);
            assert_eq!(written.lock().unwrap().len(), 1, "the delivery did no I/O");

            handle.write_int32(read_reason, 0, 1).await.unwrap();
            assert_eq!(int32_values(&mut rx), [222]);
            assert_eq!(written.lock().unwrap().len(), 2);

            runtime.shutdown();
            poller.abort();
        }
    }

    /// R8-69: the read-poller task survives Modbus I/O errors. On the unfixed
    /// tree the first failing poll broke the loop and the port never polled
    /// again (every I/O-Intr record frozen until an IOC restart). C `readPoller`
    /// exits only on `modbusExiting_` (drvModbusAsyn.cpp:1637) — here, only when
    /// the port actor is gone.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn read_poller_keeps_polling_through_io_errors() {
        let good = [0x01u8, 0x03, 0x08, 0, 1, 0, 2, 0, 3, 0, 4];
        // Two failed polls (the second is persistent → 1.0 s backoff), then the
        // link comes back and every later poll succeeds.
        let mut responses: Vec<crate::error::ModbusResult<Vec<u8>>> =
            vec![Err(ModbusError::Timeout), Err(ModbusError::Timeout)];
        for txid in 3..=12u16 {
            responses.push(Ok(tcp_response(txid, &good)));
        }
        let mut config = test_config(0, 4);
        config.poll_delay = Duration::from_millis(20);
        let driver = test_driver(
            "MB_POLLER_LIVE",
            config,
            LinkType::Tcp,
            Box::new(ReplayTransport::new(responses)),
        )
        .expect("non-absolute config must build");
        let read_reason = driver.read_reason;
        let read_ok_reason = driver.read_ok_reason;
        let poll_delay = driver.poll_delay.clone();
        let poll_wake = driver.poll_wake.clone();
        let poll_backoff = driver.poll_backoff.clone();
        let fanout_pending = driver.fanout_pending.clone();

        let (runtime, _jh) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
            .expect("the port runtime thread must start");
        let handle = runtime.port_handle().clone();
        let poller = tokio::spawn(read_poller(
            handle.clone(),
            read_reason,
            poll_delay,
            poll_wake,
            poll_backoff,
            fanout_pending,
        ));

        // The two failures cost the 1.0 s persistent-error backoff; after it the
        // recovered link must produce successful reads. A dead poller reads 0.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        loop {
            let read_ok = handle
                .read_int32(read_ok_reason, 0)
                .await
                .expect("READ_OK must be readable");
            if read_ok > 0 {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "the poller must keep polling after the I/O errors and recover — READ_OK={read_ok}"
            );
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(!poller.is_finished(), "the poller task must still be alive");

        // Stopping the port is what ends the poller: `handle.is_closed()` is
        // its only exit. Dropping the `PortRuntimeHandle` would not do it —
        // the shutdown channel closing is deliberately not a stop condition
        // (port_actor.rs:347-364), and this test still holds a `PortHandle`,
        // so the actor would keep running and the poller with it.
        runtime.shutdown();
        tokio::time::timeout(Duration::from_secs(2), poller)
            .await
            .expect("the poller must exit once the port actor is gone")
            .expect("the poller task must not panic");
    }

    /// The poller holds a pre-`iocInit` poll's callbacks for the gate and
    /// polls no further meanwhile, as C's `readPoller` does
    /// (drvModbusAsyn.cpp:1663-1667); the open delivers the failure.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn read_poller_waits_for_interrupt_accept_before_its_callbacks() {
        use epics_base_rs::runtime::interrupt_accept::InterruptGate;
        let mut config = test_config(0, 4);
        config.poll_delay = Duration::from_millis(20);
        let transport = ReplayTransport::new(vec![Err(ModbusError::Timeout)]);
        let written = transport.written_handle();
        let mut driver = test_driver("MB_POLLER_GATE", config, LinkType::Tcp, Box::new(transport))
            .expect("non-absolute config must build");
        let gate = InterruptGate::new();
        driver.base.own_interrupts(gate.clone());
        let (reason, _) = data_param(&driver, ModbusDataType::UInt16);
        let mut rx = FireLog::default();
        let _sub = rx.client(
            &driver.base.interrupts,
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                addr: Some(0),
                user_addr: Some(0),
                iface: Some(InterfaceType::Int32),
                ..Default::default()
            },
        );
        let read_reason = driver.read_reason;
        let poll_delay = driver.poll_delay.clone();
        let poll_wake = driver.poll_wake.clone();
        let poll_backoff = driver.poll_backoff.clone();
        let fanout_pending = driver.fanout_pending.clone();

        let (runtime, _jh) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
            .expect("the port runtime thread must start");
        let poller = tokio::spawn(read_poller(
            runtime.port_handle().clone(),
            read_reason,
            poll_delay,
            poll_wake,
            poll_backoff,
            fanout_pending,
        ));

        let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        while written.lock().unwrap().is_empty() {
            assert!(Instant::now() < deadline, "the poller never polled");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        // Many poll delays for a poll the gate should hold.
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert_eq!(written.lock().unwrap().len(), 1, "one poll, then the wait");
        assert!(
            rx.try_recv().is_err(),
            "nothing fanned out into the closed gate"
        );

        gate.set(true);
        let fire = tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                if let Ok(iv) = rx.try_recv() {
                    break iv;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the open must deliver the held callbacks");
        assert_eq!(fire.aux_status, AsynStatus::Timeout);
        assert_eq!(written.lock().unwrap().len(), 1, "the delivery did no I/O");

        runtime.shutdown();
        let _ = tokio::time::timeout(Duration::from_secs(2), poller).await;
    }

    /// MB-2 regression: no relative-addressing reader may serve the register
    /// cache after a failed poll. C gates every one of them on `ioStatus_`
    /// (drvModbusAsyn.cpp:531/681/842/988/1130/1299/1469); without that gate a
    /// dead PLC keeps a record reading its last good value at NO_ALARM forever.
    /// The three boundaries are poll-succeeded / poll-failed / poll-recovered,
    /// each crossed by all seven readers.
    #[test]
    fn no_reader_serves_the_cache_after_a_failed_poll() {
        let mut driver = test_driver(
            "MB_IOSTATUS_GATE",
            test_config(0, 4),
            LinkType::Tcp,
            Box::new(ReplayTransport::new(vec![
                Ok(tcp_response(1, &regs_pdu([0x0041, 2, 3, 4]))),
                Err(ModbusError::Timeout),
                Ok(tcp_response(3, &regs_pdu([0x0042, 5, 6, 7]))),
            ])),
        )
        .expect("relative config must build");

        let (num, num_du) = data_param(&driver, ModbusDataType::UInt16);
        let (text, text_du) = data_param(&driver, ModbusDataType::StringHigh);
        let mut nuser = AsynUser::new(num).with_drv_user(num_du.clone());
        nuser.addr = 0;
        let mut suser = AsynUser::new(text).with_drv_user(text_du.clone());
        suser.addr = 0;

        // Every reader, run once. `Ok`/`Err` is all each boundary asserts;
        // the values are covered by the decode tests.
        macro_rules! read_all {
            ($d:expr) => {{
                let mut i32s = [0i32; 2];
                let mut f64s = [0f64; 2];
                let mut sbuf = [0u8; 4];
                vec![
                    ("read_int32", $d.read_int32(&nuser).is_ok()),
                    ("read_int64", $d.read_int64(&nuser).is_ok()),
                    ("read_float64", $d.read_float64(&nuser).is_ok()),
                    (
                        "read_uint32_digital",
                        $d.read_uint32_digital(&nuser, 0).is_ok(),
                    ),
                    (
                        "read_octet",
                        $d.read_octet(&suser, &mut sbuf).status.is_ok(),
                    ),
                    (
                        "read_int32_array",
                        $d.read_int32_array(&nuser, &mut i32s).is_ok(),
                    ),
                    (
                        "read_float64_array",
                        $d.read_float64_array(&nuser, &mut f64s).is_ok(),
                    ),
                ]
            }};
        }

        driver.poll_cycle().expect("poll 1 must complete");
        for (name, ok) in read_all!(driver) {
            assert!(ok, "{name} must serve the cache after a successful poll");
        }

        // The poll fails; the cache still holds poll 1's block, which is
        // exactly what must not reach a record.
        driver
            .poll_cycle()
            .expect("a failed poll still completes a cycle");
        assert_ne!(driver.io_status, AsynStatus::Success);
        assert_eq!(
            driver.engine.data()[0],
            0x0041,
            "the failed poll leaves the stale block in place — the gate, not the \
             cache, is what stops it reaching a record"
        );
        for (name, ok) in read_all!(driver) {
            assert!(
                !ok,
                "{name} must not serve the stale cache after a failed poll"
            );
        }
        // The status reaches the record verbatim, so the alarm mapping in
        // `port_actor::combine_read_alarm` sees TIMEOUT rather than a flat error.
        match driver.read_int32(&nuser) {
            Err(AsynError::Status { status, .. }) => {
                assert_eq!(
                    status,
                    AsynStatus::Timeout,
                    "the poll status reaches the record"
                )
            }
            other => panic!("expected the stored poll status, got {other:?}"),
        }

        // Recovery: the next good poll re-opens every reader.
        driver.poll_cycle().expect("poll 3 must complete");
        assert_eq!(driver.io_status, AsynStatus::Success);
        for (name, ok) in read_all!(driver) {
            assert!(
                ok,
                "{name} must serve the cache again once the poll recovers"
            );
        }
    }
}
