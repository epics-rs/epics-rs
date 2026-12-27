//! `saveData_writeXDR.c`'s MDA file writes: `writeScanRecInProgress`,
//! `writeScanRecCompleted`, `saveExtraPV` and the file half of
//! `proc_scan_cpt`, over the scan state the CA side keeps.
//!
//! The scans of one file are a chain (`nxt`), here an index into the
//! task's scan list. One C defect is not copied: every `ftell` failure
//! check compares a `long` against `(u_int)(-1)`, which never matches on
//! LP64, so a failed `getpos` went on to write at offset -1; here it fails
//! the write.

use std::borrow::Cow;
use std::fs::{File, OpenOptions};
use std::io::{BufWriter, ErrorKind, Seek, SeekFrom, Write};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicI32, Ordering};
use std::time::Duration;

use epics_base_rs::types::PvString;
use epics_libcom_rs::runtime::crt_errno;
#[cfg(not(test))]
use epics_libcom_rs::runtime::fs::close as close_file;
use parking_lot::Mutex;
#[cfg(test)]
use tests::close_file;

use super::write_xdr::Xdr;

/// `FILE_FORMAT_VERSION`.
pub const FILE_FORMAT_VERSION: f32 = 1.4;

pub const SCAN_NBP: usize = 4;
pub const SCAN_NBD: usize = 70;
pub const SCAN_NBT: usize = 4;

pub const XXNV_OK: i16 = 0;
pub const XXNV_BADPV: i16 = 1;
pub const XXNV_NOPV: i16 = 2;

pub const STATUS_INACTIVE: i16 = 0;
pub const STATUS_ACTIVE_OK: i16 = 1;
pub const STATUS_ACTIVE_FS_ERROR: i16 = 2;
pub const STATUS_ERROR: i16 = 3;

/// `MAX_STRING_SIZE`: a `DBR_STRING`, NUL included.
pub const MAX_STRING_SIZE: usize = 40;

/// `debug_saveData`.
pub static DEBUG_SAVE_DATA: AtomicI32 = AtomicI32::new(0);
/// `debug_saveDataMsg`.
pub static DEBUG_SAVE_DATA_MSG: AtomicI32 = AtomicI32::new(0);

/// C `Debug<n>(d, ...)`: printed when `d <= debug_saveData`.
macro_rules! debug {
    ($d:expr, $($arg:tt)*) => {
        if $d <= $crate::save_data::mda::DEBUG_SAVE_DATA.load(std::sync::atomic::Ordering::Relaxed) {
            epics_base_rs::stdout_print!($($arg)*);
        }
    };
}
pub(crate) use debug;

/// One positioner and its readback (`pxnv` … `rxcv`).
#[derive(Debug, Clone)]
pub struct Positioner {
    /// In the header of this run, whatever its links do until the end.
    pub saved: bool,
    pub pxnv: i16,
    pub pxpv: PvString,
    pub pxds: PvString,
    pub pxsm: PvString,
    /// `pxeu.units`.
    pub pxeu: PvString,
    pub rxnv: i16,
    pub rxpv: PvString,
    pub rxds: PvString,
    /// `rxeu.units`.
    pub rxeu: PvString,
    /// `pxra`: the readback array, `mpts` long once allocated.
    pub pxra: Vec<f64>,
    pub pxra_fpos: i64,
    pub rxcv: f64,
}

impl Default for Positioner {
    fn default() -> Self {
        Self {
            saved: false,
            pxnv: XXNV_NOPV,
            pxpv: PvString::new(),
            pxds: PvString::new(),
            pxsm: PvString::new(),
            pxeu: PvString::new(),
            rxnv: XXNV_NOPV,
            rxpv: PvString::new(),
            rxds: PvString::new(),
            rxeu: PvString::new(),
            pxra: Vec::new(),
            pxra_fpos: 0,
            rxcv: 0.0,
        }
    }
}

impl Positioner {
    /// C's test for a positioner the file carries.
    pub fn valid(&self) -> bool {
        self.pxnv == XXNV_OK || self.rxnv == XXNV_OK
    }
}

/// One detector (`dxnv` … `dxcv`).
#[derive(Debug, Clone)]
pub struct Detector {
    pub saved: bool,
    pub dxnv: i16,
    pub dxpv: PvString,
    pub dxds: PvString,
    /// `dxeu.units`.
    pub dxeu: PvString,
    /// `dxda`, allocated `mpts` long once the detector is valid.
    pub dxda: Option<Vec<f32>>,
    pub dxda_fpos: i64,
    pub dxcv: f32,
}

impl Default for Detector {
    fn default() -> Self {
        Self {
            saved: false,
            dxnv: XXNV_NOPV,
            dxpv: PvString::new(),
            dxds: PvString::new(),
            dxeu: PvString::new(),
            dxda: None,
            dxda_fpos: 0,
            dxcv: 0.0,
        }
    }
}

/// One trigger (`txnv` … `txpvRec`).
#[derive(Debug, Clone)]
pub struct Trigger {
    pub saved: bool,
    pub txnv: i16,
    /// 0 when the trigger is another sscan record's `.EXSC`.
    pub txsc: i16,
    pub txpv: PvString,
    pub txcd: f32,
    pub txpv_rec: PvString,
}

impl Default for Trigger {
    fn default() -> Self {
        Self {
            saved: false,
            txnv: XXNV_NOPV,
            txsc: 1,
            txpv: PvString::new(),
            txcd: 0.0,
            txpv_rec: PvString::new(),
        }
    }
}

/// C `SCAN` without its channels.
#[derive(Debug, Clone)]
pub struct Scan {
    pub name: PvString,
    pub scan_dim: i16,
    pub fname: PvString,
    pub ffname: PvString,
    /// The `_nn` of the two names, 0 for none.
    pub nn: u32,
    /// The file of that name is one this run made, and may write anew.
    pub made: bool,
    pub header: Header,
    /// The scan this run is an inner one of; none for the outermost of a file.
    pub outer: Option<usize>,
    /// Which of its outer scan's inner runs this one is.
    pub slot: i64,
    /// How many inner runs this one has had.
    pub inner_runs: i64,
    /// The running scan whose inner one the next run is.
    pub next_outer: Option<usize>,
    /// The inner scan, an index into the scan list.
    pub nxt: Option<usize>,
    pub saved_seek_pos: i64,
    pub offset: i64,
    pub offset_extra_pv: i64,
    /// Where the offsets of its inner scans go.
    pub inner_offsets: i64,
    pub counter: i64,
    /// The start as `epicsTimeToStrftime` gave it.
    pub stamp: String,
    pub dims_offset: i64,
    pub regular_offset: i64,
    pub old_npts: i64,
    pub data: i16,
    pub mpts: i64,
    /// The points of this run, which its header says.
    pub npts: i64,
    /// `NPTS`, the points of the next run.
    pub next_npts: i64,
    pub cpt: i64,
    pub bcpt: i64,
    pub cpt_fpos: i64,
    pub time_fpos: i64,
    pub nb_pos: i32,
    pub nb_det: i32,
    pub nb_trg: i32,
    pub pos: [Positioner; SCAN_NBP],
    pub det: Vec<Detector>,
    pub trg: [Trigger; SCAN_NBT],
}

impl Scan {
    /// `connectScan`'s initial state.
    pub fn new(name: impl Into<PvString>) -> Self {
        Self {
            name: name.into(),
            scan_dim: 1,
            fname: PvString::new(),
            ffname: PvString::new(),
            nn: 0,
            made: false,
            header: Header::Unsaved,
            outer: None,
            slot: 0,
            inner_runs: 0,
            next_outer: None,
            nxt: None,
            saved_seek_pos: 0,
            offset: 0,
            offset_extra_pv: 0,
            inner_offsets: 0,
            counter: 0,
            stamp: String::new(),
            dims_offset: 0,
            regular_offset: 0,
            old_npts: 0,
            data: -1,
            mpts: 0,
            npts: 0,
            next_npts: 0,
            cpt: 0,
            bcpt: 0,
            cpt_fpos: 0,
            time_fpos: 0,
            nb_pos: 0,
            nb_det: 0,
            nb_trg: 0,
            pos: Default::default(),
            det: vec![Detector::default(); SCAN_NBD],
            trg: Default::default(),
        }
    }

    /// The file of a new run is `<stem>.mda` in `dir`, with `_nn` when that
    /// name is taken.
    pub(super) fn name_file(&mut self, dir: &[u8], stem: &[u8]) {
        self.fname = [stem, b".mda"].concat().into();
        self.ffname = [dir, self.fname.as_bytes()].concat().into();
        while file_status(&self.ffname).is_ok() {
            self.next_name();
        }
    }

    fn next_name(&mut self) {
        let ending = |nn| match nn {
            0 => ".mda".to_string(),
            nn => format!("_{nn:02}.mda"),
        };
        let (old, new) = (ending(self.nn), ending(self.nn + 1));
        self.nn += 1;
        self.made = false;
        for name in [&mut self.fname, &mut self.ffname] {
            let name_of = name.as_bytes();
            let stem = name_of.strip_suffix(old.as_bytes()).unwrap_or(name_of);
            *name = [stem, new.as_bytes()].concat().into();
        }
    }
}

/// The header of a scan's run, which its data and its inner scans' headers
/// find their places by.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Header {
    /// The run started while nothing was saved.
    Unsaved,
    Owed,
    Written,
}

/// Scan `i` and those inside it, each once: a link may lead back to a scan
/// already passed.
pub(super) fn chain(scans: &[Scan], i: usize) -> Vec<usize> {
    let mut chain = vec![i];
    let mut last = i;
    while let Some(n) = scans[last].nxt.filter(|n| !chain.contains(n)) {
        chain.push(n);
        last = n;
    }
    chain
}

/// Scan `i` starts, `saved` or not: as the next inner run of the scan around
/// it, while that one has a point for it, or as the outermost of a file, which
/// the caller then names.
pub fn begin(scans: &mut [Scan], i: usize, saved: bool) {
    end(scans, i);
    drop_owed(scans, i);
    let outer = scans[i]
        .next_outer
        .filter(|&o| scans[o].inner_runs < scans[o].npts);
    scans[i].outer = outer;
    let s = &mut scans[i];
    s.inner_runs = 0;
    (s.nn, s.made) = (0, false);
    s.npts = s.next_npts;
    s.pos.iter_mut().for_each(|p| p.saved = p.valid());
    s.det.iter_mut().for_each(|d| d.saved = d.dxnv == XXNV_OK);
    s.trg.iter_mut().for_each(|t| t.saved = t.txnv == XXNV_OK);
    s.nb_pos = s.pos.iter().filter(|p| p.saved).count() as i32;
    s.nb_det = s.det.iter().filter(|d| d.saved).count() as i32;
    s.nb_trg = s.trg.iter().filter(|t| t.saved).count() as i32;
    if let Some(o) = outer {
        scans[i].slot = scans[o].inner_runs;
        scans[o].inner_runs += 1;
        scans[i].scan_dim = scans[o].scan_dim - 1;
    } else {
        // scan_getDim and reset_old_npts
        let ranks = chain(scans, i);
        for &c in &ranks {
            scans[c].old_npts = -1;
        }
        scans[i].scan_dim = ranks.len() as i16;
    }
    scans[i].header = Header::Unsaved;
    if saved {
        scans[i].header = Header::Owed;
        if let Some(n) = scans[i].nxt.filter(|_| scans[i].scan_dim > 1) {
            scans[n].next_outer = Some(i);
        }
    }
}

/// What is owed inside the run scan `i` was in goes unsaved, with the runs it
/// was to have: its place went with that run's header.
fn drop_owed(scans: &mut [Scan], i: usize) {
    let owed = |s: &Scan| s.outer == Some(i) && s.header == Header::Owed;
    while let Some(inner) = scans.iter().position(owed) {
        scans[inner].header = Header::Unsaved;
        end(scans, inner);
        drop_owed(scans, inner);
    }
}

/// Scan `i` is over: no later run is an inner one of it.
pub fn end(scans: &mut [Scan], i: usize) {
    for s in scans.iter_mut().filter(|s| s.next_outer == Some(i)) {
        s.next_outer = None;
    }
}

/// An extra PV's value as the last `DBR_CTRL_*` / `DBR_STRING` get left it
/// (`PV_NODE.pval`, `count`).
#[derive(Debug, Clone, PartialEq)]
pub enum ExtraValue {
    String(PvString),
    Char { units: PvString, value: Vec<u8> },
    Short { units: PvString, value: Vec<i16> },
    Long { units: PvString, value: Vec<i32> },
    Float { units: PvString, value: Vec<f32> },
    Double { units: PvString, value: Vec<f64> },
}

impl ExtraValue {
    /// The `dbr_type` the file records.
    pub fn dbr_type(&self) -> i32 {
        match self {
            ExtraValue::String(_) => 0,
            ExtraValue::Short { .. } => 29,
            ExtraValue::Float { .. } => 30,
            ExtraValue::Char { .. } => 32,
            ExtraValue::Long { .. } => 33,
            ExtraValue::Double { .. } => 34,
        }
    }

    fn count(&self) -> usize {
        match self {
            ExtraValue::String(_) => 1,
            ExtraValue::Char { value, .. } => value.len(),
            ExtraValue::Short { value, .. } => value.len(),
            ExtraValue::Long { value, .. } => value.len(),
            ExtraValue::Float { value, .. } => value.len(),
            ExtraValue::Double { value, .. } => value.len(),
        }
    }
}

/// One `PV_NODE`: the name, and the description and value its gets fill
/// under the node's lock.
#[derive(Debug)]
pub struct ExtraPv {
    pub name: PvString,
    pub state: Mutex<ExtraPvState>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ExtraPvState {
    pub desc: PvString,
    pub value: ExtraValue,
}

/// What the file writes reach beyond the scan: `save_status` and its PV,
/// the `[message]` and `[filename]` PVs, and the extra PVs.
pub trait Env {
    fn save_status(&self) -> i16;
    /// `save_status = status`, then the put to the `[status]` PV.
    fn set_save_status(&mut self, status: i16);
    /// `sendUserMessage`.
    fn user_message(&mut self, msg: PvString);
    /// Tell the name of the file of scan `i`'s run: as a message, and in the
    /// `[filename]` PV unless another run was named since.
    fn writing_to(&mut self, i: usize, fname: &PvString);
    fn extra_pvs(&self) -> &[Arc<ExtraPv>];
}

/// `strncpy(dst, s, max - 1)`.
pub(super) fn bounded(s: impl AsRef<[u8]>, max: usize) -> PvString {
    let s = s.as_ref();
    s[..s.len().min(max - 1)].into()
}

/// `text` and `name` as a `DBR_STRING` holds them.
pub(super) fn message(text: &str, name: &PvString) -> PvString {
    bounded([text.as_bytes(), name.as_bytes()].concat(), MAX_STRING_SIZE)
}

/// The file C opens by `name`; Windows has names of UTF-8 only.
pub(super) fn path(name: &[u8]) -> Cow<'_, Path> {
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        Path::new(std::ffi::OsStr::from_bytes(name)).into()
    }
    #[cfg(not(unix))]
    match String::from_utf8_lossy(name) {
        Cow::Borrowed(name) => Path::new(name).into(),
        Cow::Owned(name) => std::path::PathBuf::from(name).into(),
    }
}

/// C `fileStatus`: `stat`, a trailing `/` or `\` ignored.
pub fn file_status(fname: impl AsRef<[u8]>) -> std::io::Result<()> {
    let fname = fname.as_ref();
    let local = fname
        .strip_suffix(b"/")
        .or_else(|| fname.strip_suffix(b"\\"))
        .unwrap_or(fname);
    std::fs::metadata(path(local)).map(|_| ()).inspect_err(|e| {
        if DEBUG_SAVE_DATA.load(Ordering::Relaxed) != 0 {
            epics_base_rs::stdout_println!(
                "saveData: stat returned -1 for filename '{}'; errno={}",
                String::from_utf8_lossy(local),
                crt_errno::errno(e).unwrap_or(0)
            );
        }
    })
}

type MdaFile = Xdr<BufWriter<File>>;

fn errno_text(e: &std::io::Error) -> (i32, String) {
    (crt_errno::errno(e).unwrap_or(0), crt_errno::strerror(e))
}

/// C `fclose` with the retry after 0.1 s: true when the file took the
/// data, which no caller may say before. C's retry calls `fclose` on the
/// stream it already closed; this retries the flush, and a failed close is
/// for the caller's whole write to retry.
fn close(fd: MdaFile, who: &str, ffname: &PvString) -> bool {
    let failed = |retry: &str, e: std::io::Error| {
        let (errno, text) = errno_text(&e);
        epics_base_rs::stdout_println!(
            "saveData:{who}: {retry}fclose({ffname}) returned -1, errno = {errno} ('{text}')"
        );
    };
    let mut w = fd.into_inner();
    let mut flushed = w.flush().map_err(|e| failed("", e));
    if flushed.is_err() {
        std::thread::sleep(Duration::from_millis(100));
        flushed = w.flush().map_err(|e| failed("retry ", e));
    }
    let (file, _) = w.into_parts();
    let closed = close_file(file).map_err(|e| failed("", e));
    flushed.is_ok() && closed.is_ok()
}

/// Open a file that is there.
fn open(ffname: &PvString) -> std::io::Result<MdaFile> {
    let mut options = OpenOptions::new();
    let file = options.read(true).write(true).open(path(ffname.as_bytes()));
    file.map(mda_file)
}

fn mda_file(file: File) -> MdaFile {
    Xdr::new(BufWriter::new(file))
}

/// Open the file of scan `i`'s run, empty. Its name was free when the run got
/// it, but maybe only because the directory was away: a file there that this
/// run did not make stays, and the run takes the next free name.
fn make(scans: &mut [Scan], i: usize, env: &mut impl Env) -> std::io::Result<MdaFile> {
    let scan = &mut scans[i];
    let mut options = OpenOptions::new();
    options.read(true).write(true);
    if scan.made {
        let mut own = options.clone();
        match own.truncate(true).open(path(scan.ffname.as_bytes())) {
            Err(e) if e.kind() == ErrorKind::NotFound => {}
            own => return own.map(mda_file),
        }
    }
    options.create_new(true);
    let told = scan.nn;
    let new = loop {
        match options.open(path(scan.ffname.as_bytes())) {
            Err(e) if e.kind() == ErrorKind::AlreadyExists => scan.next_name(),
            new => break new,
        }
    };
    if scan.nn != told {
        env.writing_to(i, &scan.fname);
    }
    scan.made |= new.is_ok();
    new.map(mda_file)
}

/// `saveExtraPV`: true when every write succeeded.
fn save_extra_pv(fd: &mut MdaFile, extra: &[Arc<ExtraPv>]) -> bool {
    let mut ok = fd.int(extra.len() as i32);
    for pv in extra {
        let state = pv.state.lock();
        ok &= fd.counted_string(pv.name.as_bytes());
        ok &= fd.counted_string(state.desc.as_bytes());
        let value = &state.value;
        ok &= fd.int(value.dbr_type());
        if !matches!(value, ExtraValue::String(_)) {
            ok &= fd.long(value.count() as i64);
        }
        match value {
            ExtraValue::String(s) => ok &= fd.counted_string(s.as_bytes()),
            ExtraValue::Char { units, value } => {
                ok &= fd.counted_string(units.as_bytes());
                ok &= fd.vector(value, Xdr::char);
            }
            ExtraValue::Short { units, value } => {
                ok &= fd.counted_string(units.as_bytes());
                ok &= fd.vector(value, Xdr::short);
            }
            ExtraValue::Long { units, value } => {
                ok &= fd.counted_string(units.as_bytes());
                ok &= fd.vector(value, Xdr::int);
            }
            ExtraValue::Float { units, value } => {
                ok &= fd.counted_string(units.as_bytes());
                ok &= fd.vector(value, Xdr::float);
            }
            ExtraValue::Double { units, value } => {
                ok &= fd.counted_string(units.as_bytes());
                ok &= fd.vector(value, Xdr::double);
            }
        }
    }
    ok
}

/// `ftell` as the file writes use it: `None` on failure.
fn getpos(fd: &mut MdaFile) -> Option<i64> {
    match fd.getpos() {
        -1 => None,
        pos => Some(pos),
    }
}

/// Write what is owed of the headers scan `i` needs, the outermost first.
pub fn write_headers(scans: &mut [Scan], i: usize, is_retry: bool, env: &mut impl Env) -> bool {
    if scans[i].header != Header::Owed {
        return scans[i].header == Header::Written;
    }
    if let Some(o) = scans[i].outer
        && !write_headers(scans, o, is_retry, env)
    {
        return false;
    }
    write_scan_rec_in_progress(scans, i, is_retry, env)
}

/// `writeScanRecInProgress`: open the file, write the header when this is
/// the outermost scan, the scan's header and info, and reserve its data.
fn write_scan_rec_in_progress(
    scans: &mut [Scan],
    i: usize,
    is_retry: bool,
    env: &mut impl Env,
) -> bool {
    const WHO: &str = "writeScanRecInProgress";
    let outer = scans[i].outer;
    if let Some(o) = outer {
        scans[i].fname = scans[o].fname.clone();
        scans[i].ffname = scans[o].ffname.clone();
    }
    debug!(
        3,
        "saveData:writeScanRecInProgress: Opening file '{}'\n", scans[i].ffname
    );
    let file = match outer {
        Some(_) => open(&scans[i].ffname),
        None => make(scans, i, env),
    };
    let opened = match file {
        Ok(fd) => match file_status(&scans[i].ffname) {
            Ok(()) => Some(fd),
            Err(e) => {
                let (errno, text) = errno_text(&e);
                epics_base_rs::stdout_println!(
                    "saveData:writeScanRecInProgress: stat({}) set errno to {errno} ('{text}')",
                    scans[i].ffname
                );
                None
            }
        },
        Err(_) => None,
    };
    let mut fd = match opened {
        Some(fd) => fd,
        None => {
            epics_base_rs::stdout_println!(
                "saveData:writeScanRecInProgress({}): can't open data file!!",
                scans[i].name
            );
            env.user_message(message("!! Can't open file ", &scans[i].fname));
            env.set_save_status(STATUS_ERROR);
            return false;
        }
    };

    if let Some(o) = outer {
        scans[i].dims_offset = scans[o].dims_offset + 4;
        scans[i].regular_offset = scans[o].regular_offset;
        scans[i].offset = scans[o].inner_offsets + scans[i].slot * 4;
        let pscan = &mut scans[i];
        if is_retry && pscan.saved_seek_pos != 0 {
            // A failed earlier attempt moved the end of the file: go back
            // to where it was on the first attempt.
            if fd
                .get_mut()
                .seek(SeekFrom::Start(pscan.saved_seek_pos as u64))
                .is_err()
            {
                return false;
            }
        } else {
            // Append this scan to the data file.
            match fd.get_mut().seek(SeekFrom::End(0)) {
                Ok(end) => pscan.saved_seek_pos = end as i64,
                Err(_) => {
                    pscan.saved_seek_pos = 0;
                    return false;
                }
            }
        }
    }

    let written = write_in_progress_body(&mut scans[i], &mut fd).is_some();
    if !close(fd, WHO, &scans[i].ffname) || !written {
        return false;
    }
    scans[i].header = Header::Written;
    scans[i].old_npts = scans[i].npts;
    if env.save_status() == STATUS_ERROR {
        env.set_save_status(STATUS_ACTIVE_OK);
    }
    if is_retry {
        epics_base_rs::stdout_println!(
            "saveData:writeScanRecInProgress({}): retry succeeded",
            scans[i].name
        );
        env.user_message(message("Retry succeeded for ", &scans[i].fname));
    } else {
        env.user_message(message("Wrote data to ", &scans[i].fname));
    }
    true
}

/// The writes of `writeScanRecInProgress` up to its `cleanup:` label:
/// `None` when one failed.
fn write_in_progress_body(pscan: &mut Scan, fd: &mut MdaFile) -> Option<()> {
    if pscan.outer.is_none() {
        debug!(3, "saveData:writeScanRecInProgress: Writing file header\n");
        let mut ok = fd.float(FILE_FORMAT_VERSION);
        ok &= fd.long(pscan.counter);
        debug!(
            2,
            "saveData:writeScanRecInProgress: scan_dim={}\n", pscan.scan_dim
        );
        ok &= fd.short(pscan.scan_dim);
        let dims_offset = getpos(fd)?;
        pscan.dims_offset = dims_offset;
        debug!(
            2,
            "saveData:writeScanRecInProgress:({}) scan_dim={}, dims_offset={}\n",
            pscan.name,
            pscan.scan_dim,
            pscan.dims_offset
        );
        for _ in 0..pscan.scan_dim {
            ok &= fd.int(-1);
        }
        let regular_offset = getpos(fd)?;
        pscan.regular_offset = regular_offset;
        // regular (rectangular array) = true
        ok &= fd.int(1);
        let offset_extra_pv = getpos(fd)?;
        pscan.offset_extra_pv = offset_extra_pv;
        ok &= fd.long(0);
        if !ok {
            return None;
        }
        debug!(3, "saveData:writeScanRecInProgress: File Header written\n");
    }

    let scan_offset = getpos(fd)?;
    debug!(
        2,
        "saveData:writeScanRecInProgress:({}) scan_offset={}\n", pscan.name, scan_offset
    );

    // Scan header.
    debug!(
        3,
        "saveData:writeScanRecInProgress: Writing per-scan header\n"
    );
    let mut ok = fd.short(pscan.scan_dim);
    ok &= fd.long(pscan.npts);
    let cpt_fpos = getpos(fd)?;
    pscan.cpt_fpos = cpt_fpos;
    ok &= fd.long(pscan.cpt);
    if pscan.scan_dim > 1 {
        // The inner scans' offsets go here.
        let table = getpos(fd)?;
        pscan.inner_offsets = table;
        ok &= fd.setpos(table + pscan.npts * 4);
    }
    if !ok {
        return None;
    }

    // Scan info.
    debug!(3, "saveData:writeScanRecInProgress: Save scan info\n");
    ok &= fd.counted_string(pscan.name.as_bytes());
    let time_fpos = getpos(fd)?;
    pscan.time_fpos = time_fpos;
    ok &= fd.counted_string(pscan.stamp.as_bytes());
    ok &= fd.int(pscan.nb_pos);
    ok &= fd.int(pscan.nb_det);
    ok &= fd.int(pscan.nb_trg);
    if !ok {
        return None;
    }

    if pscan.nb_pos != 0 {
        for (n, p) in pscan.pos.iter().enumerate() {
            if p.saved {
                debug!(3, "saveData:writeScanRecInProgress: Pos[{n}] info\n");
                ok &= fd.int(n as i32);
                for s in [
                    &p.pxpv, &p.pxds, &p.pxsm, &p.pxeu, &p.rxpv, &p.rxds, &p.rxeu,
                ] {
                    ok &= fd.counted_string(s.as_bytes());
                }
            }
        }
    }
    if !ok {
        return None;
    }
    if pscan.nb_det != 0 {
        for (n, d) in pscan.det.iter().enumerate() {
            if d.saved {
                debug!(3, "saveData:writeScanRecInProgress: Det[{n}] info\n");
                ok &= fd.int(n as i32);
                for s in [&d.dxpv, &d.dxds, &d.dxeu] {
                    ok &= fd.counted_string(s.as_bytes());
                }
            }
        }
    }
    if !ok {
        return None;
    }
    if pscan.nb_trg != 0 {
        for (n, t) in pscan.trg.iter().enumerate() {
            if t.saved {
                debug!(3, "saveData:writeScanRecInProgress: Trg[{n}] info\n");
                ok &= fd.int(n as i32);
                ok &= fd.counted_string(t.txpv.as_bytes());
                ok &= fd.float(t.txcd);
            }
        }
    }
    if !ok {
        return None;
    }

    // File space for the data.
    let data_start = getpos(fd)?;
    let mut data_size = 0;
    if pscan.nb_pos != 0 {
        for (n, p) in pscan.pos.iter_mut().enumerate() {
            if p.saved {
                debug!(
                    3,
                    "saveData:writeScanRecInProgress: Allocate space for Pos[{n}]\n"
                );
                p.pxra_fpos = data_start + data_size;
                data_size += pscan.npts * 8;
            }
        }
    }
    if pscan.nb_det != 0 {
        for (n, d) in pscan.det.iter_mut().enumerate() {
            if d.saved {
                debug!(
                    3,
                    "saveData:writeScanRecInProgress: Allocate space for Det[{n}]\n"
                );
                d.dxda_fpos = data_start + data_size;
                data_size += pscan.npts * 4;
            }
        }
    }
    if data_size > 0 {
        if fd.get_mut().seek(SeekFrom::Current(data_size - 1)).is_err() {
            return None;
        }
        // C does not check this fwrite.
        let _ = fd.get_mut().write_all(&[0]);
    }

    if pscan.old_npts < pscan.npts {
        ok &= fd.setpos(pscan.dims_offset);
        debug!(
            2,
            "saveData:writeScanRecInProgress:({}) scan_dim={}, dims_offset={}\n",
            pscan.name,
            pscan.scan_dim,
            pscan.dims_offset
        );
        if !ok {
            return None;
        }
        ok &= fd.long(pscan.npts);
    }
    if pscan.old_npts != -1 && pscan.old_npts != pscan.npts {
        // npts changed during a multidimensional scan: regular = false.
        ok &= fd.setpos(pscan.regular_offset);
        if !ok {
            return None;
        }
        ok &= fd.int(0);
    }

    if pscan.outer.is_some() {
        debug!(
            15,
            "saveData:writeScanRecInProgress({}): writing offset {} at loc {}\n",
            pscan.name,
            scan_offset,
            pscan.offset
        );
        ok &= fd.setpos(pscan.offset);
        if !ok {
            return None;
        }
        ok &= fd.long(scan_offset);
    }
    ok.then_some(())
}

/// `writeScanRecCompleted`: write the arrays `fetch` fills (C's
/// `ca_array_get`s of `PxRA`/`DxDA`, `false` when they did not all
/// complete), the last point, and, for the outermost scan, the extra PVs.
pub fn write_scan_rec_completed(
    scan: &mut Scan,
    is_retry: bool,
    env: &mut impl Env,
    fetch: impl FnOnce(&mut Scan) -> bool,
) -> bool {
    const WHO: &str = "writeScanRecCompleted";
    let mut fd = match open(&scan.ffname) {
        Ok(fd) if file_status(&scan.ffname).is_ok() => fd,
        _ => {
            epics_base_rs::stdout_println!(
                "saveData:writeScanRecCompleted({}): can't open data file!!",
                scan.name
            );
            env.user_message(message("!! Can't open file ", &scan.fname));
            env.set_save_status(STATUS_ERROR);
            return false;
        }
    };

    debug!(
        3,
        "saveData:writeScanRecCompleted: writing {} to {}\n", scan.name, scan.fname
    );
    // The cpt that goes with the buffered arrays.
    scan.cpt = scan.bcpt;
    debug!(
        5,
        "saveData:writeScanRecCompleted({}): bcpt={}\n", scan.name, scan.bcpt
    );

    // A saved detector with no array yet gets one (C allocates it here).
    if scan.nb_det != 0 {
        for (n, d) in scan.det.iter_mut().enumerate() {
            if d.saved && d.dxda.is_none() {
                d.dxda = Some(vec![0.0; scan.mpts.max(0) as usize]);
                epics_base_rs::stdout_println!(
                    "saveData:writeScanRecCompleted: Allocated array for det {}.D{:02}DA",
                    scan.name,
                    n + 1
                );
                let msg = format!("Allocated mem for {}.D{:02}DA", scan.name, n + 1);
                env.user_message(bounded(msg, MAX_STRING_SIZE));
            }
        }
    }
    let fetched = fetch(scan);
    // Zero the points the scan did not acquire.
    let (bcpt, npts) = (scan.bcpt.max(0) as usize, scan.npts.max(0) as usize);
    if scan.nb_pos != 0 {
        for p in scan.pos.iter_mut().filter(|p| p.saved) {
            for v in p.pxra.iter_mut().take(npts).skip(bcpt) {
                *v = 0.0;
            }
        }
    }
    if scan.nb_det != 0 {
        for d in scan.det.iter_mut() {
            if let Some(dxda) = d.dxda.as_mut() {
                for v in dxda.iter_mut().take(npts).skip(bcpt) {
                    *v = 0.0;
                }
            }
        }
    }
    if !fetched {
        debug!(
            3,
            "saveData:writeScanRecCompleted: unable to get all valid arrays \n"
        );
        env.user_message("!! Can't get data".into());
        return false;
    }

    let ok = write_completed_body(scan, is_retry, env.extra_pvs(), &mut fd);
    if !close(fd, WHO, &scan.ffname) || !ok {
        return false;
    }
    if scan.outer.is_none() {
        env.user_message(message("Done writing ", &scan.fname));
    }
    if env.save_status() == STATUS_ERROR {
        env.set_save_status(STATUS_ACTIVE_OK);
    }
    if is_retry {
        epics_base_rs::stdout_println!(
            "saveData:writeScanRecCompleted({}): retry succeeded",
            scan.name
        );
        let msg = format!("Retry succeeded for '{}'", scan.name);
        env.user_message(bounded(msg, MAX_STRING_SIZE));
    } else {
        env.user_message(message("Wrote data to ", &scan.fname));
    }
    true
}

/// An array `npts` long as C's `writeXDR_vector` reads it: the buffer,
/// zero past its end (C's buffer is `mpts` long and zeroed at allocation).
fn padded<T: Copy + Default>(v: &[T], npts: i64) -> Vec<T> {
    let npts = npts.max(0) as usize;
    let mut out: Vec<T> = v.iter().copied().take(npts).collect();
    out.resize(npts, T::default());
    out
}

fn write_completed_body(
    scan: &mut Scan,
    is_retry: bool,
    extra: &[Arc<ExtraPv>],
    fd: &mut MdaFile,
) -> bool {
    let mut ok = true;
    if scan.nb_pos != 0 {
        for p in scan.pos.iter().filter(|p| p.saved) {
            ok &= fd.setpos(p.pxra_fpos);
            if !ok {
                return false;
            }
            ok &= fd.vector(&padded(&p.pxra, scan.npts), Xdr::double);
        }
    }
    if scan.nb_det != 0 {
        for d in scan.det.iter().filter(|d| d.saved) {
            if let Some(dxda) = &d.dxda {
                ok &= fd.setpos(d.dxda_fpos);
                if !ok {
                    return false;
                }
                ok &= fd.vector(&padded(dxda, scan.npts), Xdr::float);
            }
        }
    }
    ok &= fd.setpos(scan.cpt_fpos);
    if !ok {
        return false;
    }
    ok &= fd.long(scan.bcpt);

    if scan.outer.is_none() {
        // The extra PVs go at the end of the file; a retry goes back to
        // where the end was on the first attempt.
        if is_retry && scan.saved_seek_pos != 0 {
            if fd
                .get_mut()
                .seek(SeekFrom::Start(scan.saved_seek_pos as u64))
                .is_err()
            {
                return false;
            }
        } else {
            match fd.get_mut().seek(SeekFrom::End(0)) {
                Ok(end) => scan.saved_seek_pos = end as i64,
                Err(_) => {
                    scan.saved_seek_pos = 0;
                    return false;
                }
            }
        }
        let Some(extra_at) = getpos(fd) else {
            return false;
        };
        ok &= save_extra_pv(fd, extra);
        ok &= fd.setpos(scan.offset_extra_pv);
        if !ok {
            return false;
        }
        ok &= fd.long(extra_at);
    }
    ok
}

/// The file half of `proc_scan_cpt`: point `cpt` of every saved
/// positioner (`rxcv`) and detector (`dxcv`).
pub fn write_cpt(scan: &Scan, env: &mut impl Env) {
    let mut fd = match open(&scan.ffname) {
        Ok(fd) => fd,
        Err(_) => {
            epics_base_rs::stdout_println!(
                "saveData:proc_scan_cpt({}): can't open data file!!",
                scan.name
            );
            env.user_message(message("!! Can't open file ", &scan.fname));
            env.set_save_status(STATUS_ERROR);
            return;
        }
    };
    let ok = write_cpt_body(scan, &mut fd);
    if close(fd, "proc_scan_cpt", &scan.ffname) && ok && env.save_status() == STATUS_ERROR {
        env.user_message(message("Wrote data to ", &scan.fname));
        env.set_save_status(STATUS_ACTIVE_OK);
    }
}

fn write_cpt_body(scan: &Scan, fd: &mut MdaFile) -> bool {
    if !(fd.setpos(scan.cpt_fpos) && fd.long(scan.cpt)) {
        return false;
    }
    if scan.nb_pos != 0 {
        for p in scan.pos.iter().filter(|p| p.saved) {
            if !(fd.setpos(p.pxra_fpos + (scan.cpt - 1) * 8) && fd.double(p.rxcv)) {
                return false;
            }
        }
    }
    if scan.nb_det != 0 {
        for d in scan.det.iter().filter(|d| d.saved) {
            if !(fd.setpos(d.dxda_fpos + (scan.cpt - 1) * 4) && fd.float(d.dxcv)) {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;

    use super::*;

    const STAMP: &str = "Sep 09, 2021 01:46:40.123457";

    thread_local! {
        /// How many of this thread's next closes fail.
        static FAILING_CLOSES: Cell<u32> = const { Cell::new(0) };
    }

    pub fn fail_closes(n: u32) {
        FAILING_CLOSES.set(n);
    }

    pub fn failing_closes() -> u32 {
        FAILING_CLOSES.get()
    }

    /// `runtime::fs::close`, or a full disk seen at the close.
    pub fn close_file(file: File) -> std::io::Result<()> {
        epics_libcom_rs::runtime::fs::close(file)?;
        if failing_closes() == 0 {
            return Ok(());
        }
        FAILING_CLOSES.set(failing_closes() - 1);
        Err(std::io::ErrorKind::StorageFull.into())
    }

    struct TestEnv {
        status: i16,
        messages: Vec<PvString>,
        extra: Vec<Arc<ExtraPv>>,
    }

    impl Env for TestEnv {
        fn save_status(&self) -> i16 {
            self.status
        }
        fn set_save_status(&mut self, status: i16) {
            self.status = status;
        }
        fn user_message(&mut self, msg: PvString) {
            self.messages.push(msg);
        }
        fn writing_to(&mut self, _: usize, fname: &PvString) {
            self.user_message(message("Writing to ", fname));
        }
        fn extra_pvs(&self) -> &[Arc<ExtraPv>] {
            &self.extra
        }
    }

    fn pv(name: &str, desc: &str, value: ExtraValue) -> Arc<ExtraPv> {
        Arc::new(ExtraPv {
            name: name.into(),
            state: Mutex::new(ExtraPvState {
                desc: desc.into(),
                value,
            }),
        })
    }

    /// `extra_pvs()` of `tests/fixtures/save_data/mda.c`.
    fn env() -> TestEnv {
        let units = |u: &str| u.into();
        TestEnv {
            status: STATUS_ACTIVE_OK,
            messages: Vec::new(),
            extra: vec![
                pv("ioc:str", "a string", ExtraValue::String("hello".into())),
                pv(
                    "ioc:chr",
                    "",
                    ExtraValue::Char {
                        units: units("ch"),
                        value: vec![b'a', 0x80, b'c'],
                    },
                ),
                pv(
                    "ioc:shrt",
                    "shorts",
                    ExtraValue::Short {
                        units: units("s"),
                        value: vec![-1, 2],
                    },
                ),
                pv(
                    "ioc:lng",
                    "long",
                    ExtraValue::Long {
                        units: units("counts"),
                        value: vec![100000],
                    },
                ),
                pv(
                    "ioc:flt",
                    "floats",
                    ExtraValue::Float {
                        units: units("V"),
                        value: vec![1.5, 2.5],
                    },
                ),
                pv(
                    "ioc:dbl",
                    "double",
                    ExtraValue::Double {
                        units: units(""),
                        value: vec![3.25],
                    },
                ),
            ],
        }
    }

    fn new_scan(name: &str, mpts: i64) -> Scan {
        let mut s = Scan::new(name);
        s.mpts = mpts;
        s.data = 0;
        s
    }

    fn set_pos(s: &mut Scan, i: usize, pxnv: i16, rxnv: i16, tag: &str) {
        let n = i + 1;
        let mpts = s.mpts as usize;
        s.pos[i] = Positioner {
            pxnv,
            pxpv: format!("{tag}:m{n}").into(),
            pxds: format!("motor {n}").into(),
            pxsm: "LINEAR".into(),
            pxeu: "mm".into(),
            rxnv,
            rxpv: format!("{tag}:m{n}.RBV").into(),
            rxds: format!("readback {n}").into(),
            rxeu: if rxnv == XXNV_OK { "um" } else { "" }.into(),
            pxra: (0..mpts)
                .map(|j| n as f64 * 100.0 + j as f64 * 0.5)
                .collect(),
            ..Positioner::default()
        };
    }

    fn set_det(s: &mut Scan, i: usize, alloc: bool, tag: &str) {
        let n = i + 1;
        let mpts = s.mpts as usize;
        s.det[i] = Detector {
            dxnv: XXNV_OK,
            dxpv: format!("{tag}:det{n}").into(),
            dxds: format!("detector {n}").into(),
            dxeu: "cts".into(),
            dxda: alloc.then(|| {
                (0..mpts)
                    .map(|j| n as f32 * 10.0 + j as f32 * 0.25)
                    .collect()
            }),
            ..Detector::default()
        };
    }

    fn point(s: &mut Scan, cpt: i64, env: &mut TestEnv) {
        for (i, p) in s.pos.iter_mut().enumerate() {
            p.rxcv = -((i + 1) as f64) - cpt as f64 * 0.125;
        }
        for (i, d) in s.det.iter_mut().enumerate() {
            d.dxcv = (cpt * 1000 + i as i64) as f32;
        }
        s.cpt = cpt;
        write_cpt(s, env);
    }

    /// Whether a write is retried, and after what.
    #[derive(Clone, Copy, PartialEq)]
    enum Retry {
        No,
        /// The first attempt was good as well.
        AfterSuccess,
        AfterFailedClose,
    }

    /// A write whose close fails: false, and nothing says it wrote.
    fn fail_the_close(env: &mut TestEnv, write: impl FnOnce(&mut TestEnv) -> bool) {
        let (status, messages) = (env.status, env.messages.len());
        fail_closes(1);
        assert!(!write(env));
        assert_eq!(failing_closes(), 0);
        assert_eq!((env.status, env.messages.len()), (status, messages));
    }

    fn start(scans: &mut [Scan], i: usize, retry: Retry, env: &mut TestEnv) {
        begin(scans, i, true);
        scans[i].cpt = 0;
        scans[i].stamp = STAMP.into();
        scans[i].saved_seek_pos = 0;
        let retry = retry == Retry::AfterFailedClose;
        if retry {
            fail_the_close(env, |env| write_headers(scans, i, false, env));
        }
        assert!(write_headers(scans, i, retry, env));
    }

    fn end(scans: &mut [Scan], i: usize, bcpt: i64, retry: Retry, env: &mut TestEnv) {
        scans[i].bcpt = bcpt;
        scans[i].saved_seek_pos = 0;
        if retry == Retry::AfterFailedClose {
            fail_the_close(env, |env| {
                write_scan_rec_completed(&mut scans[i], false, env, |_| true)
            });
        } else {
            assert!(write_scan_rec_completed(&mut scans[i], false, env, |_| {
                true
            }));
        }
        if retry != Retry::No {
            assert!(write_scan_rec_completed(&mut scans[i], true, env, |_| true));
        }
        super::end(scans, i);
    }

    /// The 1D scan of `mda.c`: a readback-only positioner, a trigger, a
    /// detector without an array, stopped after 3 of 5 points.
    #[test]
    fn scan_1d_matches_c() {
        let dir = tempfile::tempdir().unwrap();
        let mut env = env();
        let mut s = new_scan("ioc:scan1", 10);
        s.counter = 7;
        s.next_npts = 5;
        set_pos(&mut s, 0, XXNV_OK, XXNV_OK, "ioc");
        set_pos(&mut s, 2, XXNV_BADPV, XXNV_OK, "ioc");
        set_det(&mut s, 0, true, "ioc");
        set_det(&mut s, 5, true, "ioc");
        set_det(&mut s, 69, false, "ioc");
        s.trg[1].txnv = XXNV_OK;
        s.trg[1].txpv = "ioc:scanH.EXSC".into();
        s.trg[1].txcd = 1.0;
        s.fname = "t_0007.mda".into();
        s.ffname = dir.path().join("mda1d.mda").to_str().unwrap().into();
        let mut scans = vec![s];
        start(&mut scans, 0, Retry::No, &mut env);
        for p in 1..=3 {
            point(&mut scans[0], p, &mut env);
        }
        end(&mut scans, 0, 3, Retry::No, &mut env);
        assert_eq!(
            std::fs::read(path(scans[0].ffname.as_bytes())).unwrap(),
            include_bytes!("../../tests/fixtures/save_data/mda1d.mda")
        );
        assert_eq!(
            env.messages,
            [
                "Wrote data to t_0007.mda",
                "Allocated mem for ioc:scan1.D70DA",
                "Done writing t_0007.mda",
                "Wrote data to t_0007.mda",
            ]
        );
    }

    /// The 2D scan of `mda.c`, whose inner npts drops on the last outer
    /// point: `outer_end` is the retry of the outer end, `rest` of every
    /// other start and end.
    fn scan_2d(outer_end: Retry, rest: Retry) -> (TestEnv, Vec<u8>) {
        let dir = tempfile::tempdir().unwrap();
        let mut env = env();
        let mut o = new_scan("ioc:scan2", 3);
        let mut inner = new_scan("ioc:scan1", 4);
        o.nxt = Some(1);
        o.counter = 8;
        o.next_npts = 3;
        set_pos(&mut o, 1, XXNV_OK, XXNV_NOPV, "out");
        set_det(&mut o, 2, true, "out");
        inner.next_npts = 4;
        set_pos(&mut inner, 0, XXNV_OK, XXNV_OK, "in");
        set_det(&mut inner, 0, true, "in");
        set_det(&mut inner, 1, true, "in");
        o.fname = "t_0008.mda".into();
        o.ffname = dir.path().join("mda2d.mda").to_str().unwrap().into();
        let mut scans = vec![o, inner];
        start(&mut scans, 0, rest, &mut env);
        for k in 1..=3 {
            if k == 3 {
                scans[1].next_npts = 3;
            }
            start(&mut scans, 1, rest, &mut env);
            for p in 1..=scans[1].npts {
                point(&mut scans[1], p, &mut env);
            }
            let npts = scans[1].npts;
            end(&mut scans, 1, npts, rest, &mut env);
            point(&mut scans[0], k, &mut env);
        }
        end(&mut scans, 0, 3, outer_end, &mut env);
        (
            env,
            std::fs::read(path(scans[0].ffname.as_bytes())).unwrap(),
        )
    }

    #[test]
    fn scan_2d_matches_c() {
        let (env, file) = scan_2d(Retry::AfterSuccess, Retry::No);
        assert_eq!(
            file,
            include_bytes!("../../tests/fixtures/save_data/mda2d.mda")
        );
        assert_eq!(
            env.messages.last().unwrap(),
            "Retry succeeded for 'ioc:scan2'"
        );
    }

    /// The retry of a write whose close failed gives the file its first
    /// attempt would have.
    #[test]
    fn a_failed_close_is_a_failed_write() {
        let (_, untroubled) = scan_2d(Retry::No, Retry::No);
        let retry = Retry::AfterFailedClose;
        let (_, retried) = scan_2d(retry, retry);
        assert!(retried == untroubled);
    }

    /// The ranks in a file are those of its outermost scan's start: a scan
    /// linked later has a file of its own, one no longer linked keeps its place.
    #[test]
    fn a_link_made_in_mid_run_joins_no_file() {
        let scan = |name| Scan {
            next_npts: 9,
            ..new_scan(name, 9)
        };
        let mut scans = ["a", "b", "c"].map(scan);
        scans[0].nxt = Some(1);
        begin(&mut scans, 0, true);
        scans[1].nxt = Some(2);
        begin(&mut scans, 1, true);
        begin(&mut scans, 2, true);
        assert_eq!((scans[1].outer, scans[2].outer), (Some(0), None));

        (scans[0].nxt, scans[1].nxt) = (Some(2), None);
        begin(&mut scans, 2, true);
        begin(&mut scans, 1, true);
        assert_eq!((scans[1].outer, scans[2].outer), (Some(0), None));

        // The outer scan starts anew, its end not seen.
        begin(&mut scans, 0, true);
        assert_eq!(scans[1].header, Header::Unsaved);
        begin(&mut scans, 1, true);
        begin(&mut scans, 2, true);
        assert_eq!((scans[1].outer, scans[2].outer), (None, Some(0)));
    }

    /// The point's write has no retry; its end says no more than it did.
    #[test]
    fn a_point_whose_close_failed_leaves_the_error() {
        let dir = tempfile::tempdir().unwrap();
        let mut env = env();
        let mut s = new_scan("ioc:scan1", 4);
        s.next_npts = 4;
        set_det(&mut s, 0, true, "ioc");
        s.ffname = dir.path().join("cpt.mda").to_str().unwrap().into();
        let mut scans = vec![s];
        start(&mut scans, 0, Retry::No, &mut env);
        env.status = STATUS_ERROR;
        fail_the_close(&mut env, |env| {
            point(&mut scans[0], 1, env);
            false
        });
        point(&mut scans[0], 1, &mut env);
        assert_eq!(env.status, STATUS_ACTIVE_OK);
    }

    /// A run whose directory is away as it gets its name, and back for its
    /// `back`th try: the `taken` names keep their files, and the run has one
    /// file, whatever fails after that. With a file in the directory's place
    /// the error is another than "not found".
    #[test]
    fn a_name_that_was_free_for_want_of_its_directory_is_not_overwritten() {
        let nn = |n: usize| match n {
            0 => "t_0001.mda".to_string(),
            n => format!("t_0001_{n:02}.mda"),
        };
        let run = || {
            let mut scans = vec![new_scan("ioc:scan1", 4)];
            scans[0].next_npts = 4;
            begin(&mut scans, 0, true);
            scans
        };
        let whole = tempfile::NamedTempFile::new().unwrap();
        let mut scans = run();
        scans[0].ffname = whole.path().to_str().unwrap().into();
        scans[0].made = true;
        assert!(write_headers(&mut scans, 0, false, &mut env()));
        let whole = std::fs::read(whole.path()).unwrap();
        for (taken, back, behind_a_file) in [
            (0, 1, false),
            (1, 0, false),
            (1, 1, false),
            (1, 1, true),
            (1, 5, false),
            (3, 2, false),
            (100, 2, false),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let (here, there) = (dir.path().join("here"), dir.path().join("there"));
            let leaves = || {
                std::fs::rename(&here, &there).unwrap();
                if behind_a_file {
                    std::fs::write(&here, "").unwrap();
                }
            };
            let returns = || {
                if behind_a_file {
                    std::fs::remove_file(&here).unwrap();
                }
                std::fs::rename(&there, &here).unwrap();
            };
            std::fs::create_dir(&here).unwrap();
            for n in 0..taken {
                std::fs::write(here.join(nn(n)), "kept").unwrap();
            }
            let mut env = env();
            let mut scans = run();
            leaves();
            let in_dir = format!("{}/", here.to_str().unwrap());
            scans[0].name_file(in_dir.as_bytes(), b"t_0001");
            assert_eq!(scans[0].fname, "t_0001.mda");

            let mut tries = 0;
            let mut header = |scans: &mut [Scan], env: &mut TestEnv| {
                tries += 1;
                write_headers(scans, 0, tries > 1, env)
            };
            for _ in 0..back {
                assert!(!header(&mut scans, &mut env));
            }
            returns();
            // The file is made, deleted, made again, then lost, then back with
            // half a header.
            let own = here.join(nn(taken));
            for deleted in [true, false] {
                fail_closes(1);
                assert!(!header(&mut scans, &mut env));
                assert!(own.exists(), "{taken} taken, back for try {back}");
                if deleted {
                    std::fs::remove_file(&own).unwrap();
                }
            }
            leaves();
            assert!(!header(&mut scans, &mut env));
            returns();
            assert!(header(&mut scans, &mut env));

            let case = format!("{taken} taken, back for try {back}");
            assert_eq!(scans[0].fname, nn(taken).as_str(), "{case}");
            assert!(scans[0].ffname.as_bytes().ends_with(nn(taken).as_bytes()));
            assert_eq!(std::fs::read_dir(&here).unwrap().count(), taken + 1);
            for n in 0..taken {
                let kept = std::fs::read(here.join(nn(n))).unwrap();
                assert_eq!(kept, b"kept", "{case}: {}", nn(n));
            }
            assert!(std::fs::read(own).unwrap() == whole);
            let told = env
                .messages
                .iter()
                .filter(|m| m.as_bytes().starts_with(b"Writing to "));
            let told: Vec<_> = told.cloned().collect();
            let new = [message("Writing to ", &scans[0].fname)];
            assert_eq!(told, new[..usize::from(taken > 0)], "{case}");
        }
    }

    /// A run that made its file, lost it and had to take the next name keeps
    /// what is under that one.
    #[test]
    fn the_next_name_is_not_the_run_s_own_file() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = format!("{}/", dir.path().to_str().unwrap());
        let mut env = env();
        let mut scans = [new_scan("ioc:scan1", 4)];
        scans[0].next_npts = 4;
        begin(&mut scans, 0, true);
        scans[0].name_file(in_dir.as_bytes(), b"t_0001");
        fail_closes(1);
        assert!(!write_headers(&mut scans, 0, false, &mut env));
        assert!(dir.path().join("t_0001.mda").exists());
        scans[0].next_name();
        let next = dir.path().join("t_0001_01.mda");
        std::fs::write(&next, "kept").unwrap();
        assert!(write_headers(&mut scans, 0, true, &mut env));
        assert_eq!(scans[0].fname, "t_0001_02.mda");
        assert_eq!(std::fs::read(next).unwrap(), b"kept");
    }

    /// Two runs that got one name, neither file made yet, have a file each.
    #[test]
    fn two_runs_of_one_name_have_a_file_each() {
        let dir = tempfile::tempdir().unwrap();
        let in_dir = format!("{}/", dir.path().to_str().unwrap());
        let mut env = env();
        let mut scans = ["ioc:scan1", "ioc:scan2"].map(|name| new_scan(name, 4));
        for i in 0..2 {
            scans[i].next_npts = 4;
            begin(&mut scans, i, true);
            scans[i].name_file(in_dir.as_bytes(), b"t_0001");
        }
        for (i, fname) in ["t_0001.mda", "t_0001_01.mda"].into_iter().enumerate() {
            assert!(write_headers(&mut scans, i, false, &mut env));
            assert_eq!(scans[i].fname, fname);
            let file = std::fs::read(dir.path().join(fname)).unwrap();
            let name = scans[i].name.as_bytes();
            assert!(file.windows(name.len()).any(|w| w == name), "{fname}");
        }
    }

    /// A missing file is C's "can't open": the error status and message.
    #[test]
    fn missing_file_sets_error_status() {
        let dir = tempfile::tempdir().unwrap();
        let mut env = env();
        let mut s = new_scan("ioc:scan1", 4);
        s.outer = Some(1);
        s.header = Header::Owed;
        let mut outer = new_scan("ioc:scan2", 4);
        outer.fname = "gone.mda".into();
        outer.ffname = dir.path().join("gone.mda").to_str().unwrap().into();
        outer.header = Header::Written;
        assert!(!write_headers(&mut [s, outer], 0, false, &mut env));
        assert_eq!(env.status, STATUS_ERROR);
        assert_eq!(env.messages, ["!! Can't open file gone.mda"]);
    }

    /// A missing directory is the CRT's ENOENT on Windows too, not
    /// ERROR_PATH_NOT_FOUND's code and sentence.
    #[test]
    fn a_failed_stat_reads_as_c_errno() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gone").join("x.mda");
        let e = file_status(path.to_str().unwrap()).unwrap_err();
        assert_eq!(errno_text(&e), (2, "No such file or directory".into()));
    }
}
