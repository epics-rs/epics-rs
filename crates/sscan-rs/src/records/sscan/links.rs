//! The `recDynLink` side: `lookupPV`, the link callbacks, `delayCallback`,
//! `checkLink` and `checkConnections` (`sscanRecord.c:2307-3190`).
//!
//! A read-back or detector PV of this database is read through `dbGet`, and
//! its search callback runs at lookup; every other PV goes through a
//! `recDynLink` (C's `useDynLinkAlways`).

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::background::{CallbackPriority, QueueBody};
use epics_base_rs::runtime::task::request_cell;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::AsyncDbHandle;
use epics_base_rs::server::record::OwnFrame;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::DbfCode;
use epics_base_rs::types::c_parse::{NumericField, get_string};
use epics_libcom_rs::cfmt::CFloat;

use crate::rec_dyn_link::{
    ACCESS_READ, ACCESS_WRITE, CaType, Deliver, FATAL_ERROR, Io, LinkEvent, LinkHost, LinkSpec,
    Metadata, silence_limit,
};

/// Link events in arrival order. A `recDynLink` thread records an event here without
/// the record's lock, then applies the queue under it; `special`, which runs
/// under that lock, applies it itself while it waits for a connect.
#[derive(Default)]
pub(crate) struct Inbox {
    events: Mutex<VecDeque<(usize, u64, LinkEvent)>>,
    arrived: Condvar,
}

impl Inbox {
    fn push(&self, li: usize, generation: u64, event: LinkEvent) {
        self.events
            .lock()
            .unwrap()
            .push_back((li, generation, event));
        self.arrived.notify_all();
    }

    /// The oldest event, and whether more are queued behind it.
    fn pop(&self) -> Option<((usize, u64, LinkEvent), bool)> {
        let mut events = self.events.lock().unwrap();
        let event = events.pop_front()?;
        Some((event, !events.is_empty()))
    }

    /// Wait until an event is queued; `false` at `deadline` with none.
    fn wait(&self, deadline: Instant) -> bool {
        let mut events = self.events.lock().unwrap();
        while events.is_empty() {
            let Some(left) = deadline.checked_duration_since(Instant::now()) else {
                return false;
            };
            events = self.arrived.wait_timeout(events, left).unwrap().0;
        }
        true
    }
}

/// The record's [`Inbox`] applied under its lock, as one cell per record: C
/// runs each link callback on its `recDynLink` thread, and a full band here
/// delays the events, never drops them.
pub(crate) struct LinkEvents {
    pub(crate) h: AsyncDbHandle,
    pub(crate) name: String,
    pub(crate) inbox: Arc<Inbox>,
}

impl QueueBody for LinkEvents {
    fn queued(&self) -> usize {
        self.inbox.events.lock().unwrap().len()
    }

    fn serve_oldest(&self) -> Option<CallbackPriority> {
        let mut next = None;
        with_sscan(&self.h, &self.name, |s, own| {
            next = s.apply_event(own).then(|| s.band.priority());
        });
        next
    }
}

use super::*;

impl SscanRecord {
    /// The closure a link's events are handed to: queued, then applied
    /// under the record's lock from a callback worker, so the `recDynLink`
    /// threads never wait on that lock and keep feeding a `special` that
    /// holds it.
    fn deliver(&self, li: usize) -> Option<Deliver> {
        let events = self.link_events.clone()?;
        let inbox = self.inbox.clone();
        let band = self.band.clone();
        Some(Arc::new(move |generation, event| {
            inbox.push(li, generation, event);
            let _ = request_cell(band.priority(), &events);
        }))
    }

    /// The oldest queued link event: `recDynLink` applies it, then the
    /// callback C would call runs. `true` when more were queued behind it.
    fn apply_event(&mut self, own: OwnFrame<'_>) -> bool {
        let Some(((li, generation, event), more)) = self.inbox.pop() else {
            return false;
        };
        let found = match &event {
            LinkEvent::Ctrl(meta) => Some(meta.clone()),
            _ => None,
        };
        let cut = matches!(&event, LinkEvent::PutDone(Err(e))
            if *e == CaError::Disconnected.to_string());
        let value = event.monitored();
        let first = !self.links[li].is_valued();
        match self.links[li].apply(generation, event) {
            Some(Cb::Search) => self.pv_search_callback(own, li, found),
            Some(Cb::PosMon) => self.pos_mon_callback(li, value, first),
            Some(Cb::PosMonGet) => self.pos_mon_get_cb(li),
            Some(Cb::Notify) => self.notify_callback(li, cut),
            Some(Cb::UserGet) => self.user_get_callback(li),
            None => {}
        }
        more
    }

    /// C's wait in `special` for a connect in progress on link `li`
    /// (`sscanRecord.c:1315-1350`): up to `sscanRecordConnectWaitSeconds`.
    /// C's callbacks clear the flags without the record lock this put holds;
    /// the port's run under it, so the wait applies arriving events itself.
    pub(crate) fn wait_for_connect(&mut self, own: OwnFrame<'_>, li: usize) {
        let busy = |s: &Self| {
            s.lpvt[li].connect_in_progress
                || (link_type(li) == LinkType::PositionerIn && s.lpvt[li].waiting_for_pos_mon)
        };
        if !busy(self) {
            return;
        }
        self.errlog(&format!(
            "{}:special:connect already in progress for link {}.  Waiting...",
            self.name,
            link_name(li)
        ));
        if li < NUM_PVS && knob(&SSCAN_RECORD_CONNECT_WAIT_SECONDS) < 0 {
            self.errlog(&format!(
                "{}:special: sscanRecordConnectWaitSeconds can't be negative; setting it to zero.",
                self.name
            ));
            SSCAN_RECORD_CONNECT_WAIT_SECONDS.store(0, Ordering::Relaxed);
        }
        // C checks once per whole-second sleep; this returns at the event
        // that clears `busy`.
        let secs = knob(&SSCAN_RECORD_CONNECT_WAIT_SECONDS).max(0) as u64;
        let deadline = deadline_from_now(std::time::Duration::from_secs(secs));
        loop {
            while self.apply_event(own) {}
            if !busy(self) {
                return;
            }
            if !self.inbox.wait(deadline) {
                break;
            }
        }
        self.errlog(&format!(
            "{}:special:connect still in progress for link {}.  Trying new PV name.",
            self.name,
            link_name(li)
        ));
    }

    /// `recDynLinkAddInput` / `recDynLinkAddOutput` on link `li`.
    fn add_link(&mut self, li: usize, pv: &str, io: Io, ca_type: CaType, scalar: bool) {
        let (Some(handle), Some(deliver)) = (self.handle.clone(), self.deliver(li)) else {
            return;
        };
        self.keep_position(li);
        let spec = LinkSpec {
            io,
            ca_type,
            scalar,
            search_callback: Some(Cb::Search),
            monitor_callback: (li < R1_IN).then_some(Cb::PosMon),
        };
        let host = LinkHost {
            handle: &handle,
            record: self.name.as_bytes(),
        };
        self.links[li].add(host, pv, spec, deliver);
        self.lpvt[li].get = UserGet::None;
        self.lpvt[li].shown = None;
        self.lpvt[li].announced_at = None;
    }

    /// Before link `li` forgets it: PxCV stays at the last value.
    fn keep_position(&mut self, li: usize) {
        if li < NUM_POS
            && let Some(v) = self.links[li].last_monitored()
            && v != self.pos[li].cv
        {
            self.pos[li].cv = v;
            self.post(pf(li, p::CV));
        }
    }

    /// `recDynLinkClear` on link `li`.
    pub(crate) fn clear_link(&mut self, li: usize) {
        self.keep_position(li);
        self.links[li].clear();
        self.lpvt[li].get = UserGet::None;
        self.lpvt[li].shown = None;
        self.lpvt[li].announced_at = None;
    }

    /// C `dbNameToAddr(pvn[i], pAddr)` for read-back or detector `i`: when
    /// it resolves, the PV is read by `dbGet` and the search callback runs
    /// now, with no link.
    fn lookup_local(&mut self, own: OwnFrame<'_>, i: usize) -> bool {
        let pv = self.pvn[i].as_bytes();
        self.lpvt[i].local = self.handle.as_ref().and_then(|h| {
            Some(LocalPv {
                no_elements: h.name_to_addr(pv)? as usize,
                is_string: h
                    .name_to_dbaddr(pv, Some(own.of(self)))
                    .is_some_and(|a| a.field_type == DbfCode::String),
                addr: h.db_get_addr(pv),
            })
        });
        if self.lpvt[i].local.is_none() {
            return false;
        }
        // C defect, not copied: C `lookupPV` leaves the link of an earlier
        // remote PV open and unused (`sscanRecord.c:2378`, `:2393`).
        if self.links[i].is_added() {
            self.clear_link(i);
        }
        self.pv_search_callback(own, i, None);
        true
    }

    /// C `dbGet(puserPvt->pAddr, ty, .., &nRequest = n)` on local link `li`.
    pub(crate) fn db_get_value(
        &mut self,
        own: OwnFrame<'_>,
        li: usize,
        ty: DbFieldType,
        n: usize,
    ) -> Option<EpicsValue> {
        if self.lpvt[li].local.as_ref()?.is_string {
            return self.db_get(own, li, ty, n).map(|s| s.value);
        }
        // Out of the record, which the read borrows.
        let mut local = self.lpvt[li].local.take()?;
        let value = local.addr.get(ty, n, Some(own.of(self)));
        self.lpvt[li].local = Some(local);
        value
    }

    /// [`Self::db_get_value`] with the field's metadata, C's `options`. Of a
    /// `DBF_STRING` field, the elements C's conversion loop writes: up to the
    /// first of the `n` that is no number.
    pub(crate) fn db_get(
        &self,
        own: OwnFrame<'_>,
        li: usize,
        ty: DbFieldType,
        n: usize,
    ) -> Option<Snapshot> {
        let handle = self.handle.as_ref()?;
        let pv = self.pvn[li % NUM_PVS].as_bytes();
        let get = |ty| handle.db_get(pv, ty, n, Some(own.of(self)));
        let local = self.lpvt[li].local.as_ref()?;
        if !local.is_string {
            return get(ty);
        }
        let mut snap = get(DbFieldType::String)?;
        let text = match std::mem::replace(&mut snap.value, EpicsValue::Double(0.0)) {
            EpicsValue::StringArray(a) if local.no_elements > 1 => a,
            _ => Vec::from_iter(handle.get_dbr_string(pv, Some(own.of(self)))).into(),
        };
        let row = NumericField::of(ty)?;
        let read: Vec<f64> = text
            .iter()
            .map_while(|s| get_string(row, &s.as_str_lossy()).ok()?.to_f64())
            .collect();
        if read.is_empty() && !text.is_empty() {
            return None;
        }
        snap.value = EpicsValue::DoubleArray(read.into());
        Some(snap)
    }

    /// `recDynLinkGetNelem`, or `pAddr->no_elements` for a local PV.
    fn nelem(&self, li: usize) -> usize {
        match &self.lpvt[li].local {
            Some(pv) => pv.no_elements,
            None => self.links[li].nelem().unwrap_or(1),
        }
    }

    /// C `lookupPV`: open the link(s) of PV name `i`.
    pub(crate) fn lookup_pv(&mut self, own: OwnFrame<'_>, i: usize) {
        // A `.DESC` field is read as `.VAL`.
        let b = self.pvn[i].as_bytes();
        if let Some(dot) = b.iter().rposition(|&c| c == b'.') {
            if b[dot..].starts_with(b".DESC") {
                let mut v = b[..dot].to_vec();
                v.extend_from_slice(b".VAL");
                self.pvn[i] = PvString::from_bytes(v);
                self.post(PV0 + i);
            }
        }
        let pv = String::from_utf8_lossy(self.pvn[i].as_bytes()).into_owned();
        match link_type(i) {
            LinkType::PositionerIn => {
                self.lpvt[i + NUM_PVS].connect_in_progress = true;
                self.add_link(i + NUM_PVS, &pv, Io::Output, CaType::Double, true);
                self.lpvt[i].connect_in_progress = true;
                self.lpvt[i].waiting_for_pos_mon = true;
                self.add_link(i, &pv, Io::Input, CaType::Double, true);
            }
            LinkType::Readback => {
                if pv.starts_with("TIME") || pv.starts_with("time") {
                    // C leaves the link of an earlier PV open: its next connect
                    // makes that PV the read-back again.
                    if self.links[i].is_added() {
                        self.clear_link(i);
                    }
                    self.lpvt[i].ts = true;
                    self.set_nv(i, NO_PV);
                    self.post(NV0 + i);
                    return;
                }
                self.lpvt[i].ts = false;
                if !self.lookup_local(own, i) {
                    self.lpvt[i].connect_in_progress = true;
                    self.add_link(i, &pv, Io::Input, CaType::Double, false);
                }
            }
            LinkType::Detector => {
                if !self.lookup_local(own, i) {
                    self.lpvt[i].connect_in_progress = true;
                    self.add_link(i, &pv, Io::Input, CaType::Float, false);
                }
            }
            LinkType::Trigger | LinkType::ReadArrayTrig | LinkType::BsAs => {
                self.lpvt[i].connect_in_progress = true;
                self.add_link(i, &pv, Io::Output, CaType::Float, true);
            }
            LinkType::PositionerOut => {}
        }
    }

    /// C `pvSearchCallback`: a link (dis)connected, and may have changed
    /// again since. Its rights changing calls it too, where C's record keeps
    /// what they were at the connect.
    fn pv_search_callback(&mut self, own: OwnFrame<'_>, li: usize, found: Option<Metadata>) {
        let pv = li % NUM_PVS;
        let lt = link_type(li);
        let input = matches!(
            lt,
            LinkType::PositionerIn | LinkType::Readback | LinkType::Detector
        );
        let mut st = self.nv[pv];
        self.lpvt[li].connect_in_progress = false;
        let local = self.lpvt[li].local.is_some();
        if local {
            st = PV_OK;
        } else if found.is_none() {
            self.link_lost(pv);
            st |= if input { PV_NO_READ } else { PV_NO_WRITE };
        } else {
            self.lpvt[li].announced_at = Some(Instant::now());
            let access = self.links[li].check_access();
            if input {
                if access & ACCESS_READ == 0 {
                    st |= PV_NO_READ;
                } else {
                    st &= if lt == LinkType::PositionerIn {
                        !PV_NO_READ
                    } else {
                        !PV_NC
                    };
                }
            } else {
                if access & ACCESS_READ != 0 {
                    st &= !PV_NO_READ;
                }
                if access & ACCESS_WRITE == 0 {
                    st |= PV_NO_WRITE;
                } else {
                    st &= !PV_NO_WRITE;
                }
            }
        }

        // What the operator wrote over it stays through a change of rights.
        let filled = !local && found == self.lpvt[li].shown;
        match lt {
            _ if filled => {}
            LinkType::PositionerIn if st & PV_NO_READ == 0 => {
                self.lpvt[li].shown = found.clone();
                let link = &self.links[li];
                let (units, precision, limits) =
                    (link.units(8), link.precision(), link.control_limits());
                let q = &mut self.pos[pv];
                if let Some(u) = units {
                    q.eu = PvString::from_bytes(u.as_bytes());
                }
                if let Some(pr) = precision {
                    q.pr = pr;
                }
                if let Some((lr, hr)) = limits {
                    (q.lr, q.hr) = (lr, hr);
                }
                for off in [p::EU, p::PR, p::HR, p::LR] {
                    self.post(pf(pv, off));
                }
            }
            LinkType::Readback if st & PV_NO_READ == 0 => {
                self.lpvt[li].shown = found.clone();
                let nelem = self.nelem(li);
                if nelem > 1 {
                    self.set_smsg("Array-valued positioner read-back");
                }
                self.lpvt[li].nelem = nelem;
            }
            LinkType::Detector if st == PV_OK => {
                self.lpvt[li].shown = found.clone();
                let di = pv - D1_IN;
                let (units, precision, limits) = if self.lpvt[li].local.is_some() {
                    // C's `dbGet` fills an absent property with zeros.
                    match self.db_get(own, li, DbFieldType::Float, 1) {
                        Some(s) => {
                            let u = s.units().map_or(&[][..], |u| u.as_bytes());
                            (
                                Some(PvString::from_bytes(&u[..u.len().min(15)])),
                                Some(s.precision().unwrap_or(0)),
                                Some(s.graphic_limits().unwrap_or((0.0, 0.0))),
                            )
                        }
                        None => (None, None, None),
                    }
                } else {
                    let link = &self.links[li];
                    (
                        link.units(8).map(|u| PvString::from_bytes(u.as_bytes())),
                        link.precision(),
                        link.graphic_limits(),
                    )
                };
                let q = &mut self.det[di];
                if let Some(u) = units {
                    q.eu = u;
                }
                if let Some(pr) = precision {
                    q.pr = pr;
                }
                if let Some((lr, hr)) = limits {
                    (q.lr, q.hr) = (lr, hr);
                }
                for off in [d::EU, d::PR, d::HR, d::LR] {
                    self.post(df(di, off));
                }
                let nelem = self.nelem(li);
                if nelem > 1 {
                    self.set_smsg("Array-valued detector");
                }
                if self.lpvt[li].nelem == 0 {
                    self.errlog(&format!(
                        "{}: Allocating memory for detector {} (link '{}')",
                        self.name,
                        di + 1,
                        link_name(li)
                    ));
                    let n = self.mpts_len();
                    self.det_buf[di] = Some([vec![0.0; n], vec![0.0; n]]);
                }
                self.lpvt[li].nelem = nelem;
            }
            _ => {}
        }

        let old = self.nv[pv];
        if found.is_some() {
            self.rights_are(pv, st);
        } else {
            self.lpvt[li].shown = None;
            self.lpvt[li].announced_at = None;
            self.set_nv(pv, st);
        }
        if st != old {
            self.post(NV0 + pv);
        }
        if self.ask_refused(li..li + 1) {
            self.get_settled();
        }
        // C asks only at a link that is PV_OK, which an output that may not be
        // read never is.
        if local || found.is_some() || self.faze != faze::SCAN_PENDING {
            self.go_on(called_by::PVSEARCH);
        }
    }

    /// A link changed, a positioner brought the first value of its connection
    /// or the wait for that is over: a scan that waits looks whether it may
    /// start.
    fn go_on(&mut self, called_by: u16) {
        match self.faze {
            _ if self.timer == Some(Timer::Link) => {
                if self.awaits_links() {
                    return;
                }
            }
            faze::SCAN_PENDING => {
                if !self.links_up() || self.awaits_position() {
                    return;
                }
                self.scan_by_search = true;
            }
            faze::INIT_SCAN | faze::BEFORE_SCAN_WAIT if self.timer == Some(Timer::Position) => {}
            _ => return,
        }
        self.cancel_delay();
        self.called_by = called_by;
        self.scan_once();
    }

    /// Whether a scan in `SCAN_PENDING` has its links. One aborted meanwhile
    /// is over then.
    pub(crate) fn links_up(&mut self) -> bool {
        self.check_connections();
        if self.bad_output || self.bad_input {
            self.cancel_delay();
            return false;
        }
        if self.xsc == 0 {
            self.cancel_delay();
            self.set_faze(faze::IDLE);
            self.set_smsg("Scan aborted");
            return false;
        }
        true
    }

    /// Whether what link `li` reads came on the connection it has now. Until
    /// that has brought a value, it is an earlier one's.
    pub(crate) fn is_current(&self, li: usize) -> bool {
        self.links[li].is_valued() && self.links[li].is_announced()
    }

    /// The positioner a scan waits for before it takes where it stands, and
    /// how long that has brought no value since its connect was announced: at
    /// most as long as its link waits for the metadata.
    pub(crate) fn awaited_position(&self) -> Option<(usize, Duration)> {
        (0..NUM_POS).find_map(|i| {
            let l = &self.lpvt[i];
            if !self.in_use(i) || (self.is_current(i) && !l.waiting_for_pos_mon) {
                return None;
            }
            // The events of one that is not announced are on their way.
            let announced_at = l.announced_at.filter(|_| self.links[i].is_announced());
            let silent = announced_at.map_or(Duration::ZERO, |at| at.elapsed());
            (silent < silence_limit()).then_some((i, silent))
        })
    }

    /// Whether the scan waits for where a positioner stands. It says so when
    /// the value does not come with the connection.
    pub(crate) fn awaits_position(&mut self) -> bool {
        let Some((i, silent)) = self.awaited_position() else {
            return false;
        };
        const NAMED_AFTER: Duration = Duration::from_secs(1);
        let until = if silent < NAMED_AFTER {
            NAMED_AFTER
        } else {
            self.set_smsg(&format!("Waiting for P{}'s position", i + 1));
            silence_limit()
        };
        self.request_delay(Timer::Position, (until - silent).as_secs_f32());
        true
    }

    /// C `posMonCallback`: positioner `li`'s value changed to `value`, which
    /// is posted whatever the link has learned since; the `first` of its
    /// connection may be what the scan waits for.
    fn pos_mon_callback(&mut self, li: usize, value: Option<f64>, first: bool) {
        match value {
            Some(v) => self.pos[li].cv = v,
            None => self.errlog(&format!(
                "{}:posMonCallback: recDynLinkGet returned -1, pvIndex={li}, cv={:.6}",
                self.name,
                CFloat(self.pos[li].cv)
            )),
        }
        self.post(pf(li, p::CV));
        // The first monitor may be stale: a get confirms it.
        if self.lpvt[li].waiting_for_pos_mon {
            self.confirm_position(li);
        } else if first {
            self.go_on(called_by::POSMON);
        }
    }

    fn confirm_position(&mut self, li: usize) {
        let mut n = 1;
        self.links[li].get_callback(&mut n, Cb::PosMonGet);
    }

    /// C `posMonCallbackGetCB`.
    fn pos_mon_get_cb(&mut self, li: usize) {
        if self.lpvt[li].waiting_for_pos_mon {
            self.lpvt[li].waiting_for_pos_mon = false;
            if let Some(v) = self.link_get1(li) {
                self.pos[li].cv = v;
            }
        }
        self.go_on(called_by::POSMON);
    }

    /// C `notifyCallback`: a put-callback on link `li` completed, or was `cut`
    /// off with its connection.
    fn notify_callback(&mut self, li: usize, cut: bool) {
        if self.faze == faze::IDLE {
            self.set_smsg("callback while scan record is idle");
            return;
        }
        let status = self.links[li].status;
        if status != 0 {
            self.errlog(&format!("{}: notifyCallback: error {status}", self.name));
        }
        if status == FATAL_ERROR && !(cut && self.put_cut(li)) {
            self.put_failed("Scan aborted by notifyCallback");
        }
        match link_type(li) {
            LinkType::Trigger => {
                if self.num_trig_cb != 0 {
                    self.num_trig_cb -= 1;
                    if self.num_trig_cb == 0 {
                        self.settle(After::Triggers, called_by::NOTIFY_TRIG);
                    }
                }
            }
            LinkType::ReadArrayTrig => {
                if self.num_aread_cb != 0 {
                    self.num_aread_cb -= 1;
                    if self.num_aread_cb == 0 {
                        if self.held() {
                            self.set_smsg("Scan paused by operator");
                            return;
                        }
                        self.called_by = called_by::NOTIFY_READ_ARRAY_TRIG;
                        self.scan_once();
                    }
                }
            }
            _ => {
                if self.num_pos_cb == 0 {
                    return;
                }
                self.num_pos_cb -= 1;
                if self.num_pos_cb != 0 {
                    return;
                }
                if self.faze == faze::CHECK_MOTORS {
                    self.settle(After::Moves, called_by::NOTIFY);
                    return;
                }
                if self.held() {
                    self.set_smsg("Scan paused by operator");
                    return;
                }
                self.called_by = called_by::NOTIFY;
                if !self.misses_link() {
                    self.put_is_over();
                }
                self.scan_once();
            }
        }
    }

    /// A put the scan waits for has failed: that ends it.
    pub(crate) fn put_failed(&mut self, why: &str) {
        if self.xsc != 0 {
            self.losses = None;
        }
        self.xsc = 0;
        self.post(XSC);
        self.exsc = 0;
        self.post(EXSC);
        self.set_smsg(why);
        self.set_alrt(1);
    }

    /// The scan goes on from the put of its return move or its after-scan
    /// link.
    pub(crate) fn put_is_over(&mut self) {
        if self.faze == faze::RETRACE_WAIT {
            self.set_faze(faze::AFTER_SCAN_DO);
        } else if self.faze == faze::AFTER_SCAN_WAIT {
            self.faze = faze::SCAN_DONE;
        }
    }

    /// C `userGetCallback`: a get the scan queued completed.
    fn user_get_callback(&mut self, li: usize) {
        let status = self.links[li].status;
        let get = self.lpvt[li].get;
        match get {
            UserGet::Out(n) | UserGet::Refused { n, asked: true, .. } if status != 0 => {
                let since = match get {
                    UserGet::Refused { since, .. } => since,
                    _ => Instant::now(),
                };
                if !get.is_refused() && !self.lpvt[li].given_up {
                    self.errlog(&format!(
                        "{}:userGetCallback: error {status} on link '{}'.  Retrying.",
                        self.name,
                        link_name(li)
                    ));
                }
                // C asks again at once, for as long as it is refused.
                if !self.links[li].is_found() {
                    self.send_get(li, n, get);
                } else if self.xsc == 0 || self.goes_without(li, since) {
                    self.set_get(li, UserGet::None);
                } else {
                    let asked = false;
                    self.set_get(li, UserGet::Refused { n, asked, since });
                    if let Some(cell) = &self.retry {
                        self.start_cell(cell, ASK_AGAIN);
                    }
                }
            }
            UserGet::Out(n) | UserGet::Refused { n, asked: true, .. } => {
                self.lpvt[li].given_up = false;
                self.set_get(li, UserGet::Answered(n));
            }
            UserGet::Again(n) => self.send_get(li, n, UserGet::Out(n)),
            UserGet::Abandoned => {
                self.set_get(li, UserGet::None);
                return;
            }
            UserGet::None | UserGet::Refused { asked: false, .. } | UserGet::Answered(_) => return,
        }
        self.get_settled();
    }

    /// Every step of the scan's get on input `li`. `SMSG` names the link a
    /// scan holds for.
    pub(crate) fn set_get(&mut self, li: usize, get: UserGet) {
        let was = std::mem::replace(&mut self.lpvt[li].get, get);
        if was.is_refused() != get.is_refused()
            && self.xsc != 0
            && !self.held()
            && !self.say_refused()
        {
            self.set_smsg("Scanning ...");
        }
    }

    /// Whether the scan holds for a refused get.
    pub(crate) fn say_refused(&mut self) -> bool {
        let first = INPUTS
            .into_iter()
            .find(|&li| self.lpvt[li].get.is_refused());
        if let Some(li) = first {
            self.set_smsg(&format!("Waiting for {}'s value", link_name(li)));
        }
        first.is_some()
    }

    /// Sends the refused gets of `links` once more: at the link's change,
    /// [`ASK_AGAIN`] after the last refusal and at the end of a pause. The
    /// client itself refuses that of a link that may not be read. `true` when
    /// one is given up, its link being lost.
    pub(crate) fn ask_refused(&mut self, links: std::ops::Range<usize>) -> bool {
        let mut given_up = false;
        if self.held() {
            return given_up;
        }
        for li in links {
            let UserGet::Refused {
                n,
                asked: false,
                since,
            } = self.lpvt[li].get
            else {
                continue;
            };
            let asked = true;
            self.send_get(li, n, UserGet::Refused { n, asked, since });
            given_up |= !self.lpvt[li].get.is_refused();
        }
        given_up
    }

    /// An abort waits for no get that is not out.
    pub(crate) fn drop_refused(&mut self) {
        for li in INPUTS {
            if let UserGet::Refused { asked: false, .. } = self.lpvt[li].get {
                self.set_get(li, UserGet::None);
            }
        }
    }

    /// The scan goes on once none of its gets is waited for.
    pub(crate) fn get_settled(&mut self) {
        if self.gets_waiting() != 0 {
            return;
        }
        if self.held() {
            self.set_smsg("Scan paused by operator");
            return;
        }
        self.called_by = called_by::USERGETCALLBACK;
        self.scan_once();
    }

    /// C `delayCallback`: a `DDLY`/`PDLY`/`RDLY` wait ran out, or the one for
    /// a position or a lost link.
    pub(crate) fn delay_callback(&mut self) {
        self.called_by |= called_by::DELAY;
        if self.timer == Some(Timer::Position) {
            self.go_on(self.called_by);
            return;
        }
        if self.timer == Some(Timer::Link) {
            self.link_wait_over();
            return;
        }
        let resumed = self.timer.take() == Some(Timer::Resume);
        match self.settling.and_then(|after| self.own_delay(after)) {
            Some(secs) if resumed => self.request_delay(Timer::Settle, secs),
            _ => self.wait_for_client(),
        }
    }

    /// C `checkLink`: whether link `li` is unusable for `need`; updates PV
    /// state `pv` from what the link says. One whose connect is still to be
    /// announced is waited for: C counts it as usable, and its scan starts
    /// and leaves it out.
    fn check_link(&mut self, li: usize, need: i32, pv: usize) -> bool {
        if self.lpvt[li].connect_in_progress {
            return true;
        }
        let old = self.nv[pv];
        let mut bad = false;
        // A local PV has no link to check.
        if self.lpvt[li].local.is_none() {
            if self.links[li].is_announced() {
                if self.links[li].check_access() & need == 0 {
                    let missing = if need == ACCESS_READ {
                        PV_NO_READ
                    } else {
                        PV_NO_WRITE
                    };
                    self.rights_are(pv, old | missing);
                    bad = true;
                } else if link_type(li) == LinkType::Detector && self.lpvt[li].shown.is_none() {
                    // Granted since: its announcement brings its buffers.
                    bad = true;
                } else {
                    // A positioner's state is that of two links.
                    let had = match link_type(li) {
                        LinkType::PositionerIn => PV_NO_READ,
                        LinkType::PositionerOut => PV_NO_WRITE,
                        _ => PV_NC,
                    };
                    self.rights_are(pv, old & !had);
                }
            } else {
                // One that is told of new rights keeps its state till then.
                if !self.links[li].is_found() {
                    self.set_nv(pv, PV_NC);
                }
                bad = true;
            }
        }
        if self.nv[pv] != old {
            self.post(NV0 + pv);
        }
        bad
    }

    /// PV `k` is a new one, or none, or lost its connection.
    pub(crate) fn set_nv(&mut self, k: usize, st: u16) {
        self.nv[k] = st;
        self.lpvt[k].in_use = st == PV_OK;
        self.lpvt[k].given_up = false;
    }

    /// The state of PV `k` by the rights its links have now.
    fn rights_are(&mut self, k: usize, st: u16) {
        self.nv[k] = st;
        self.lpvt[k].in_use |= st == PV_OK;
    }

    /// Whether the scan reads or writes PV `k`: it has been `PV_OK` since it
    /// connected. A right taken away since makes the request fail, which is
    /// dealt with; leaving the PV out would lose its values unsaid.
    pub(crate) fn in_use(&self, k: usize) -> bool {
        self.lpvt[k].in_use
    }

    /// C `checkConnections`: recompute `badOutputPv` / `badInputPv`.
    pub(crate) fn check_connections(&mut self) {
        let (mut bad_out, mut bad_in) = (false, false);
        for j in 0..NUM_PVS {
            if self.nv[j] == NO_PV {
                continue;
            }
            match link_type(j) {
                LinkType::PositionerIn => {
                    bad_out |= self.check_link(j, ACCESS_READ, j);
                    bad_out |= self.check_link(j + NUM_PVS, ACCESS_WRITE, j);
                }
                LinkType::Readback | LinkType::Detector => {
                    bad_in |= self.check_link(j, ACCESS_READ, j);
                }
                _ => bad_out |= self.check_link(j, ACCESS_WRITE, j),
            }
        }
        (self.bad_output, self.bad_input) = (bad_out, bad_in);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;
    use std::time::Duration;

    use epics_base_rs::runtime::task::timeout;
    use epics_base_rs::server::database::db_access::DbSubscription;
    use epics_base_rs::server::ioc_builder::IocBuilder;
    use epics_base_rs::server::record::Record;
    use epics_base_rs::types::{DbFieldType, EpicsValue};

    use super::super::{D1_IN, PvString, R1_IN, SscanRecord, T1_OUT, with_sscan};
    use crate::rec_dyn_link::LinkEvent;

    /// C's `special` logs "Waiting..." and only then tests
    /// `connectInProgress` before its first sleep (`sscanRecord.c:1316-1328`):
    /// a connect that lands in between ends the wait without sleeping. Forced
    /// here by holding the record's lock, which keeps the queued connect from
    /// being applied, until the link's whole connect is queued.
    #[epics_base_rs::epics_test]
    async fn a_connect_queued_before_the_first_check_ends_the_wait_unslept() {
        let (name, factory) = crate::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .db_string(
                "record(ao, \"M\") {}\nrecord(sscan, \"S\") {}\n",
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let h = db.async_handle();
        let (done, waited) = tokio::sync::oneshot::channel();
        // Off this runtime, which may be the one a network link runs on.
        std::thread::spawn(move || {
            with_sscan(&h, "S", |s: &mut SscanRecord, own| {
                s.pvn[T1_OUT] = PvString::from_bytes(b"M");
                s.pv_written(own, T1_OUT);
                {
                    let queued = |events: &std::collections::VecDeque<(usize, u64, LinkEvent)>| {
                        events
                            .iter()
                            .any(|(li, _, e)| *li == T1_OUT && matches!(e, LinkEvent::Ctrl(_)))
                    };
                    let inbox = &s.inbox;
                    let events = inbox.events.lock().unwrap();
                    drop(inbox.arrived.wait_while(events, |e| !queued(e)).unwrap());
                }
                assert!(s.lpvt[T1_OUT].connect_in_progress);
                let t0 = std::time::Instant::now();
                s.wait_for_connect(own, T1_OUT);
                let _ = done.send((t0.elapsed(), s.lpvt[T1_OUT].connect_in_progress));
            });
        });
        let (waited, in_progress) = waited.await.unwrap();
        assert!(!in_progress);
        assert!(waited < Duration::from_millis(900), "{waited:?}");
        let mut lines = errlog.finish();
        lines.retain(|m| m.contains("S:special:connect"));
        assert!(lines.iter().any(|l| l.contains("Waiting...")), "{lines:?}");
        assert!(
            !lines.iter().any(|l| l.contains("Trying new PV name.")),
            "{lines:?}"
        );
        assert_eq!(db.get_pv("S.T1NV").unwrap().to_f64(), Some(0.0));
    }

    /// A value whose callback still waits stays PxCV when its link is cleared
    /// or gets another PV.
    #[epics_base_rs::epics_test]
    async fn a_position_outlives_its_link() {
        let (name, factory) = crate::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .db_string(
                "record(ao, \"M\") {}\nrecord(sscan, \"S\") {}\n",
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let monitor = DbSubscription::subscribe(&db, "S.P1CV").await;
        let mut monitor = monitor.unwrap();
        // A PV that is there may have brought its own value by the read.
        for (last, next) in [(5.0, "NOWHERE"), (6.0, "")] {
            db.put_pv("M", EpicsValue::Double(last)).await.unwrap();
            let h = db.async_handle();
            let (done, changed) = tokio::sync::oneshot::channel();
            // Off this runtime, which may be the one a network link runs on.
            std::thread::spawn(move || {
                with_sscan(&h, "S", |s: &mut SscanRecord, own| {
                    s.pvn[0] = PvString::from_bytes(b"M");
                    s.lookup_pv(own, 0);
                    {
                        let events = s.inbox.events.lock().unwrap();
                        let waits = |_: &mut _| s.links[0].last_monitored() != Some(last);
                        drop(s.inbox.arrived.wait_while(events, waits).unwrap());
                    }
                    if next.is_empty() {
                        s.clear_link(0);
                    } else {
                        s.pvn[0] = PvString::from_bytes(next.as_bytes());
                        s.lookup_pv(own, 0);
                    }
                    let _ = done.send(s.get_field("P1CV"));
                });
            });
            let position = changed.await.unwrap().unwrap();
            assert_eq!(position.to_f64(), Some(last), "to {next:?}");
            let posted = async { while monitor.recv_f64().await != Some(last) {} };
            timeout(fact_budget::FACT_BUDGET, posted)
                .await
                .expect("not posted");
        }
    }

    #[epics_base_rs::epics_test]
    async fn a_run_applies_all_the_link_events_waiting() {
        use epics_base_rs::runtime::task::{request_cell, spawn_background};
        let (name, factory) = crate::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .db_string("record(sscan, \"S\") {}\n", &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let mut parts = None;
        with_sscan(&db.async_handle(), "S", |s: &mut SscanRecord, _| {
            parts = Some((
                s.inbox.clone(),
                s.link_events.clone().unwrap(),
                s.band.priority(),
            ));
        });
        let (inbox, events, band) = parts.unwrap();
        let queued = || {
            let inbox = inbox.clone();
            spawn_background(band, async move { inbox.events.lock().unwrap().len() })
        };

        let (started_tx, started) = std::sync::mpsc::channel();
        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(spawn_background(band, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        for _ in 0..51 {
            inbox.push(T1_OUT, 0, LinkEvent::Down);
            request_cell(band, &events).unwrap();
        }
        let behind = queued();
        drop(release);
        assert_eq!(behind.await.unwrap(), 0);
    }

    /// C's `cv=%f` spells a NaN `nan`, and `-nan` when its sign bit is set.
    #[epics_base_rs::epics_test]
    async fn a_failed_pos_mon_get_logs_a_nan_cv_as_c_does() {
        let (name, factory) = crate::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .db_string("record(sscan, \"SNAN\") {}\n", &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let h = db.async_handle();
        std::thread::spawn(move || {
            with_sscan(&h, "SNAN", |s: &mut SscanRecord, _| {
                for cv in [f64::NAN, -f64::NAN] {
                    s.pos[0].cv = cv;
                    s.pos_mon_callback(0, None, true);
                }
            });
        })
        .join()
        .unwrap();
        let errlog_lines = errlog.finish();
        let lines: Vec<&str> = errlog_lines
            .iter()
            .filter(|m| m.starts_with("SNAN:posMonCallback"))
            .map(|m| m.trim_end())
            .collect();
        assert_eq!(
            lines,
            [
                "SNAN:posMonCallback: recDynLinkGet returned -1, pvIndex=0, cv=nan",
                "SNAN:posMonCallback: recDynLinkGet returned -1, pvIndex=0, cv=-nan",
            ]
        );
    }

    #[epics_base_rs::epics_test]
    async fn a_local_input_keeps_its_size_its_type_and_its_address() {
        let (name, factory) = crate::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .db_string(
                "record(waveform, \"NUM\") { field(NELM, \"2\") field(FTVL, \"DOUBLE\") }\n\
                 record(waveform, \"STR\") { field(NELM, \"3\") field(FTVL, \"STRING\") }\n\
                 record(sscan, \"S\") {}\n",
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let h = db.async_handle();
        let numbers = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
        let texts = |v: &[&str]| EpicsValue::StringArray(v.iter().map(|s| (*s).into()).collect());
        db.put_pv("NUM", numbers(&[1.5, 2.5])).await.unwrap();
        db.put_pv("STR", texts(&["3", "4", "x"])).await.unwrap();
        std::thread::spawn(move || {
            with_sscan(&h, "S", |s: &mut SscanRecord, own| {
                for (li, pv) in [(R1_IN, b"NUM"), (D1_IN, b"STR")] {
                    s.pvn[li] = PvString::from_bytes(pv);
                    s.lookup_pv(own, li);
                }
                let ty = DbFieldType::Double;
                for _ in 0..2 {
                    assert_eq!(
                        s.db_get_value(own, R1_IN, ty, 2),
                        Some(numbers(&[1.5, 2.5]))
                    );
                    let read = s.db_get_value(own, D1_IN, ty, 3);
                    assert_eq!(read, Some(numbers(&[3.0, 4.0])));
                    for (li, size, is_string) in [(R1_IN, 2, false), (D1_IN, 3, true)] {
                        let local = s.lpvt[li].local.as_ref().unwrap();
                        assert_eq!((local.no_elements, local.is_string), (size, is_string));
                    }
                }
                let kept = |li: usize| s.lpvt[li].local.as_ref().unwrap().addr.clone();
                let own = Some(own.of(s));
                let read = kept(R1_IN).get(ty, 2, own);
                assert_eq!(read, Some(numbers(&[1.5, 2.5])));
                let read = kept(D1_IN).get(DbFieldType::String, 3, own);
                assert_eq!(read, Some(texts(&["3", "4", "x"])));
            });
        })
        .join()
        .unwrap();
    }
}
