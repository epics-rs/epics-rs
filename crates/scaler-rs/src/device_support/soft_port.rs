//! C `drvScalerSoftConfigure(port, maxChans, pvTemplate)`
//! (`drvScalerSoft.c:178-275`): a soft scaler port whose counters are the
//! database PVs `pvTemplate % 1 .. pvTemplate % maxChans`.
//!
//! C reads those PVs with `dbGetField` from inside the scaler's `process()`,
//! nesting the input's lock under the scaler's. Here the inputs are the
//! scaler's lock partners ([`ScalerDriver::input_records`]), so its hold is
//! theirs too. A task of the port's own writes the arm's zeros after the hold.

use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::log::errlog_printf;
use epics_base_rs::runtime::task::{CallbackPriority, spawn_background};
use epics_base_rs::server::database::{AsyncDbHandle, DbAddr, PvDatabase};
use epics_base_rs::types::{DbFieldType, EpicsValue, RecordName};
use epics_libcom_rs::cfmt::{self, Bounded, Count, Directive, Length, Sink, Spec};

use super::scaler_asyn::{ScalerAsynDeviceSupport, ScalerDriver};
use super::scaler_soft::{CountSource, SoftScalerDriver};
use crate::records::scaler::MAX_SCALER_CHANNELS;

/// C `char pvName[MAX_PVNAME_SIZE]` (`drvScalerSoft.c:48`, `:564`).
const MAX_PVNAME_SIZE: usize = 40;

/// A `drvScalerSoftConfigure` template, parsed once: C hands it to
/// `epicsSnprintf(pvName, 40, pvTemplate, i+1)` (`drvScalerSoft.c:569`), so
/// it is a printf format taking at most one `int`.
enum Piece {
    Text(Vec<u8>),
    Int(Spec),
}

fn parse_template(template: &str) -> Result<Vec<Piece>, String> {
    let mut pieces = Vec::new();
    let mut text = Vec::new();
    let mut ints = 0;
    let mut rest = template.as_bytes();
    while let Some(at) = rest.iter().position(|&c| c == b'%') {
        text.extend_from_slice(&rest[..at]);
        let d = Directive::parse(rest, at);
        let directive = &rest[at..d.end];
        rest = &rest[d.end..];
        if directive == b"%%" {
            text.push(b'%');
            continue;
        }
        let int = matches!(d.base.conv, b'd' | b'i') && d.length == Length::None;
        if !int || d.width == Count::Arg || d.prec == Count::Arg {
            return Err(format!(
                "PV template {template:?}: {} is not an int conversion",
                String::from_utf8_lossy(directive)
            ));
        }
        ints += 1;
        if ints > 1 {
            return Err(format!("PV template {template:?} takes more than one int"));
        }
        pieces.push(Piece::Text(std::mem::take(&mut text)));
        pieces.push(Piece::Int(d.spec(|| 0)));
    }
    text.extend_from_slice(rest);
    pieces.push(Piece::Text(text));
    Ok(pieces)
}

/// C `epicsSnprintf(pvName, MAX_PVNAME_SIZE, template, n)`: the output cut to
/// the buffer, less its NUL.
fn pv_name(pieces: &[Piece], n: i64) -> String {
    let mut name = Bounded::new(Vec::new(), MAX_PVNAME_SIZE - 1);
    for piece in pieces {
        match piece {
            Piece::Text(t) => name.put(t),
            Piece::Int(spec) => {
                cfmt::print_int(&mut name, spec, n);
            }
        }
    }
    let whole = name.out.utf8_chunks().next().map_or("", |c| c.valid());
    whole.to_string()
}

/// One port's input PVs, shared by its driver, the port registry and the
/// task that writes an arm's zeros.
struct PvInputs {
    /// Each input, channel order.
    names: Vec<String>,
    /// C `connectState`; unset is `stateUnconnected`.
    connection: OnceLock<Connection>,
    /// Wakes the task to write an arm's zeros to the inputs.
    zero: tokio::sync::Notify,
    /// The arms, and those whose zeros the task has written. While they
    /// differ every input counts as the zero it is owed.
    cleared: AtomicU64,
    zeroed: AtomicU64,
}

enum Connection {
    /// Each input's address, channel order.
    Connected(AsyncDbHandle, Vec<DbAddr>),
    /// C `stateFailed`: an input PV does not exist.
    Failed,
}

impl PvInputs {
    /// C `if (pPvt->connectState != stateConnected) return(asynError)`.
    fn connected(&self) -> CaResult<(&AsyncDbHandle, &[DbAddr])> {
        match self.connection.get() {
            Some(Connection::Connected(db, addrs)) => Ok((db, addrs)),
            _ => Err(CaError::Disconnected),
        }
    }

    /// C `scalerArmCommand` writes the zeros with `dbPutField`; the task
    /// writes them once the arming cycle has released the scaler.
    async fn write_zeros(self: Arc<Self>, db: Arc<PvDatabase>) {
        loop {
            self.zero.notified().await;
            let arm = self.cleared.load(Ordering::Acquire);
            for name in &self.names {
                let (record, field) = name.split_once('.').unwrap_or((name, "VAL"));
                let put = db
                    .put_record_field_from_ca_no_notify(record, field, EpicsValue::Long(0))
                    .await;
                if let Err(e) = put {
                    errlog_printf(&format!("drvScalerSoft: dbPutField {name} 0: {e}\n"));
                }
            }
            self.zeroed.store(arm, Ordering::Release);
        }
    }
}

/// A [`CountSource`] reading a port's input PVs.
pub struct PvCounts(Arc<PvInputs>);

impl CountSource for PvCounts {
    /// C `dbGetField(addr, DBR_LONG, &counts[i], NULL, NULL, NULL)` of each
    /// input. One it cannot read keeps the count it had, and so does a field
    /// of `scaler`, which its `process()` has borrowed.
    fn sample(
        &mut self,
        counts: &mut [u32; MAX_SCALER_CHANNELS],
        scaler: Option<&RecordName>,
    ) -> CaResult<()> {
        let (db, addrs) = self.0.connected()?;
        if self.0.cleared.load(Ordering::Acquire) != self.0.zeroed.load(Ordering::Acquire) {
            *counts = [0; MAX_SCALER_CHANNELS];
            return Ok(());
        }
        for ((count, name), addr) in counts.iter_mut().zip(&self.0.names).zip(addrs) {
            if scaler == Some(&addr.record) {
                continue;
            }
            match db.db_get(name, DbFieldType::Long, 1, None).map(|s| s.value) {
                Some(EpicsValue::Long(v)) => *count = v as u32,
                Some(EpicsValue::LongArray(a)) if !a.is_empty() => *count = a[0] as u32,
                _ => {}
            }
        }
        Ok(())
    }

    fn clear(&mut self) -> CaResult<()> {
        self.0.connected()?;
        self.0.cleared.fetch_add(1, Ordering::AcqRel);
        self.0.zero.notify_one();
        Ok(())
    }

    fn input_records(&self) -> Vec<RecordName> {
        let record = |name: &String| name.split('.').next().unwrap_or_default().into();
        self.0.names.iter().map(record).collect()
    }
}

struct SoftPort {
    driver: Arc<Mutex<Box<dyn ScalerDriver>>>,
    inputs: Arc<PvInputs>,
}

/// The soft scaler ports an IOC configured — C's asyn port registry, for the
/// ports `drvScalerSoftConfigure` registers.
#[derive(Default)]
pub struct SoftScalerPorts {
    ports: Mutex<HashMap<String, SoftPort>>,
}

impl SoftScalerPorts {
    /// C `drvScalerSoftConfigure(port, max_chans, pv_template)`. The template
    /// is formatted as C's `epicsSnprintf` formats it, with the channel
    /// number from 1, into a 40-byte name; a template C would read anything
    /// but one `int` from is refused.
    pub fn configure(&self, port: &str, max_chans: usize, pv_template: &str) -> Result<(), String> {
        let pieces = parse_template(pv_template).map_err(|e| format!("{port}: {e}"))?;
        let mut ports = self.ports.lock().unwrap();
        if ports.contains_key(port) {
            // C `registerPort` refuses a second port of the same name.
            return Err(format!("{port}: port already registered"));
        }
        let max_chans = max_chans.min(MAX_SCALER_CHANNELS);
        let names = (1..=max_chans)
            .map(|i| pv_name(&pieces, i as i64))
            .collect();
        let inputs = Arc::new(PvInputs {
            names,
            connection: OnceLock::new(),
            zero: tokio::sync::Notify::new(),
            cleared: AtomicU64::new(0),
            zeroed: AtomicU64::new(0),
        });
        let driver = SoftScalerDriver::with_source(max_chans, PvCounts(Arc::clone(&inputs)));
        ports.insert(
            port.to_string(),
            SoftPort {
                driver: Arc::new(Mutex::new(Box::new(driver))),
                inputs,
            },
        );
        Ok(())
    }

    /// `Asyn Scaler` device support on `port`, or `None` for a port nobody
    /// configured (C `devScalerAsyn` fails `connectDevice`).
    pub fn device_support(&self, port: &str) -> Option<ScalerAsynDeviceSupport> {
        let ports = self.ports.lock().unwrap();
        let driver = Arc::clone(&ports.get(port)?.driver);
        Some(ScalerAsynDeviceSupport::shared(driver))
    }

    /// C `connectPVs` (`drvScalerSoft.c:558-583`), run once the database is
    /// loaded: resolve every input. A port with a missing input prints C's
    /// message, is `stateFailed` and refuses reads and arms; the other ports
    /// are unaffected, as in C, where each port connects on its own thread.
    pub fn connect(&self, db: &Arc<PvDatabase>) {
        for (port, soft) in self.ports.lock().unwrap().iter() {
            let inputs = &soft.inputs;
            if inputs.connection.get().is_some() {
                continue;
            }
            let handle = db.async_handle();
            let mut addrs = Vec::with_capacity(inputs.names.len());
            for name in &inputs.names {
                let Some(addr) = handle.name_to_dbaddr(name, None) else {
                    // C asynPrint ASYN_TRACE_ERROR, then `stateFailed`.
                    epics_base_rs::stderr_println!(
                        "drvScalerSoft::connectPVs port {port} can't find PV {name}."
                    );
                    break;
                };
                addrs.push(addr);
            }
            let connection = if addrs.len() == inputs.names.len() {
                spawn_background(
                    CallbackPriority::Medium,
                    Arc::clone(inputs).write_zeros(Arc::clone(db)),
                );
                Connection::Connected(handle, addrs)
            } else {
                Connection::Failed
            };
            let _ = inputs.connection.set(connection);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn name(template: &str, n: i64) -> String {
        pv_name(&parse_template(template).unwrap(), n)
    }

    /// Each row is glibc `snprintf(buf, 40, template, n)`.
    #[test]
    fn templates_format_as_c_snprintf() {
        let rows = [
            ("c%d", 12, "c12"),
            ("c%03d", 1, "c001"),
            ("c%-3d|", 1, "c1  |"),
            ("c%3d", 12, "c 12"),
            ("c%+d", 1, "c+1"),
            ("c% d", 12, "c 12"),
            ("c%.3d", 12, "c012"),
            ("c%5.3d", 1, "c  001"),
            ("c%-05d|", 12, "c12   |"),
            ("c%#d", 1, "c1"),
            ("c%i", 12, "c12"),
            ("100%%c%d", 1, "100%c1"),
            ("fixed", 12, "fixed"),
            ("c%0-4d|", 1, "c1   |"),
            ("c%+05d", 12, "c+0012"),
            ("x%d_y", 1, "x1_y"),
            (
                "abcdefghijklmnopqrstuvwxyz0123456789ABC%d",
                5,
                "abcdefghijklmnopqrstuvwxyz0123456789ABC",
            ),
            (
                "abcdefghijklmnopqrstuvwxyz0123456789AB%03d",
                5,
                "abcdefghijklmnopqrstuvwxyz0123456789AB0",
            ),
            ("c%i\u{e9}", 1, "c1\u{e9}"),
            (
                "abcdefghijklmnopqrstuvwxyz0123456789A%d\u{e9}",
                5,
                "abcdefghijklmnopqrstuvwxyz0123456789A5",
            ),
            ("c%.70000d", 7, "c00000000000000000000000000000000000000"),
            (
                "c%2147483647d",
                7,
                "c                                      ",
            ),
        ];
        for (template, n, c) in rows {
            assert_eq!(name(template, n), c, "{template:?} {n}");
        }
    }

    #[test]
    fn a_template_reading_other_than_one_int_is_refused() {
        for template in [
            "c%s",
            "c%ld",
            "c%*d",
            "c%.*d",
            "c%d%d",
            "c%",
            "c%2147483648d",
            "c%99999999999999999999999d",
        ] {
            assert!(parse_template(template).is_err(), "{template:?}");
        }
    }
}
