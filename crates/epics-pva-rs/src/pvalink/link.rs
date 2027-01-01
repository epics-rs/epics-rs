//! `PvaLink` — a single live PVA link bound to a remote PV.

// RTEMS-EXEC-MODEL-ALLOW(24): checked - these run and pass in the exec-backend
// suite.

use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap};
use std::convert::Infallible;
use std::future::poll_fn;
use std::ops::Range;
use std::sync::Arc;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU8, AtomicU64, AtomicUsize, Ordering};
use std::task::{Context, Poll};
use std::time::Duration;

use parking_lot::Mutex;
use tokio::sync::futures::Notified;
use tokio::sync::{Notify, oneshot, watch};

use crate::client::PvaClient;
use crate::client_native::channel::OwedPut;
use crate::client_native::context::ConnectHandle;
use crate::client_native::monitor_queue::FencePoint;
use crate::client_native::ops_v2::{
    CircuitFault, MonitorEvent, MonitorEventMask, OpLife, PutAnswer, PutAnswered, PutClaim, PutEnd,
    PutHold, PutLeaf, PutOp, PutReply, first_leaf, put_target, typed_put_target,
};
use crate::client_native::turns::next_order;
use crate::error::{PvaError, PvaResult};
use crate::proto::BitSet;
use crate::pv_request::PvRequestExpr;
use crate::pvdata::{
    FieldDesc, Pairing, PvField, PvStructure, ScalarType, ScalarValue, TextParts, is_empty_array,
    member_bit, member_of_text, member_with_bit,
};
use epics_base_rs::runtime::background::{
    CallbackBody, CallbackCell, CallbackHandle, CallbackPriority,
};
use epics_base_rs::runtime::task::{self, TaskAbortHandle};
use epics_base_rs::server::database::{
    LinkDbfType, LinkRead, LinkRef, LinkSerial, LinkShape, PutAdmission, PutForms,
};

use super::config::{ProcMode, PvaLinkConfig};

#[derive(Debug, thiserror::Error)]
pub enum PvaLinkError {
    #[error("PVA error: {0}")]
    Pva(#[from] crate::error::PvaError),
    #[error("pvalink monitor for {0:?} is disconnected (cached value is stale)")]
    Disconnected(String),
    #[error("field {0:?} not found in remote NT structure")]
    FieldNotFound(String),
    #[error("field {0:?} is not a scalar")]
    NotScalar(String),
    #[error("link config parse error: {0}")]
    Config(#[from] super::config::PvaLinkParseError),
    #[error("local-only link {0:?} has no matching local record")]
    NotLocal(String),
    #[error("pvalink link to {0:?} was removed")]
    Removed(String),
}

pub type PvaLinkResult<T> = Result<T, PvaLinkError>;

/// The CP/CPP scans a link's monitor owes its targets: the work pvxs's
/// `pvaLinkChannel` queues on `linkGlobal_t::worker`
/// (`pvxs/ioc/pvalink_channel.cpp:39-76`, `:329-441`), as a cell on the
/// pvxlink thread, so owing a scan allocates nothing and the scan pass,
/// which takes blocking record locks, never runs on the reactor.
///
/// A value update and a disconnect owe the same scan: pvxs scans every CP
/// and eligible CPP target after both, with no value comparison
/// (`pvxs/ioc/pvalink_channel.cpp:360-373`, `:422-432`). The pass reads the
/// link's `latest`, so a trigger carries nothing.
///
/// Up to the link's `Q` triggers queue; one past them coalesces into one
/// further scan and is counted, as EPICS `db_queue_event_log` replaces the
/// last event of a full queue and bumps `nreplace` (`dbEvent.c:812-827`).
///
/// A run makes one scan and requests the next, as pvxs `run()` takes one event
/// and pushes the channel back on `linkGlobal->queue`
/// (`pvxs/ioc/pvalink_channel.cpp:436-441`): a link that is never quiet takes
/// turns with the others.
pub(crate) struct OwedScans {
    cell: std::sync::Weak<CallbackCell<Self>>,
    /// Queued triggers in `COUNT`, a coalesced one in `COALESCED`, and
    /// `BOUND` once the pass is. One word, so a trigger and the bind each
    /// see the other and the later of them requests the run.
    word: AtomicUsize,
    /// `Q`.
    depth: usize,
    /// Triggers that coalesced: EPICS `evSubscrip::nreplace`.
    replaced: AtomicU64,
    pass: OnceLock<ScanPass>,
}

/// Where a link's [`OwedScans`] run, and what each one runs.
pub(crate) struct ScanPass {
    pub(crate) worker: CallbackHandle,
    pub(crate) scan: Box<dyn Fn() + Send + Sync>,
}

const COUNT: usize = usize::MAX >> 2;
const COALESCED: usize = 1 << (usize::BITS - 2);
const BOUND: usize = 1 << (usize::BITS - 1);
const OWED: usize = COUNT | COALESCED;

impl OwedScans {
    fn cell(queue_size: usize) -> Arc<CallbackCell<Self>> {
        CallbackCell::new_cyclic(|cell| Self {
            cell: cell.clone(),
            word: AtomicUsize::new(0),
            depth: queue_size.clamp(1, COUNT),
            replaced: AtomicU64::new(0),
            pass: OnceLock::new(),
        })
    }

    /// Take one owed scan; whether more are owed behind it, `None` when none
    /// was owed.
    fn take(&self) -> Option<bool> {
        let left = |w: usize| {
            if w & COUNT != 0 {
                Some(w - 1)
            } else if w & COALESCED != 0 {
                Some(w & !COALESCED)
            } else {
                None
            }
        };
        let before = self
            .word
            .try_update(Ordering::AcqRel, Ordering::Acquire, left)
            .ok()?;
        left(before).map(|w| w & OWED != 0)
    }
}

impl CallbackBody for OwedScans {
    fn run(&self) {
        let Some(pass) = self.pass.get() else {
            return;
        };
        let Some(more) = self.take() else {
            return;
        };
        (pass.scan)();
        if more && let Some(cell) = self.cell.upgrade() {
            request_scans(&cell);
        }
    }
}

/// Owe one scan. Only the trigger that finds nothing owed requests the run:
/// whatever was owed already has one pending, which takes this one too.
fn owe_scan(scans: &Arc<CallbackCell<OwedScans>>) {
    let owed = scans.body();
    let (Ok(prev) | Err(prev)) = owed
        .word
        .try_update(Ordering::AcqRel, Ordering::Acquire, |w| {
            Some(if w & COUNT < owed.depth {
                w + 1
            } else {
                w | COALESCED
            })
        });
    if prev & COUNT >= owed.depth {
        owed.replaced.fetch_add(1, Ordering::Relaxed);
    }
    if prev & (BOUND | OWED) == BOUND {
        request_scans(scans);
    }
}

fn request_scans(scans: &Arc<CallbackCell<OwedScans>>) {
    if let Some(pass) = scans.body().pass.get() {
        // `Err` is only `NotInit`, which a `DedicatedExecutor` never is; one
        // that has shut down drops the request, as C's `callbackStop` does.
        let _ = pass.worker.request_cell(CallbackPriority::Medium, scans);
    }
}

/// pvxs `pvaLinkChannel::connected`, `num_disconnect`, `num_type_change` and
/// `op_put`, with its links' `put_scratch` and `put_queue`
/// (`pvxs/ioc/pvalink.h:150-170`): what pvxs moves under
/// `pvaLinkChannel::lock`. The connection changes only under [`Outbox`]'s
/// lock, where a write's gate reads it, so a disconnect sorts every write
/// staged before it and refuses or keeps every one after.
#[derive(Default)]
pub(crate) struct Connection {
    /// The [`Seen`] of the channel's monitor.
    seen: AtomicU8,
    /// [`Self::down`] is the one place the count moves.
    disconnects: AtomicUsize,
    /// [`Self::up`] is the one place the count moves.
    type_changes: AtomicUsize,
    outbox: OutboxCell,
}

/// What the channel's monitor last saw.
#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Seen {
    /// No value since the channel had no server, or ever.
    Opening,
    /// A value: pvxs `connected`.
    Up,
    /// Its own end, by the server, which sends it no value.
    Ended,
}

/// The channel's [`Outbox`] under its lock: a guard that changed it wakes
/// every op waiting on it ([`Self::changes`]).
#[derive(Default)]
struct OutboxCell {
    outbox: Mutex<Outbox>,
    changed: Arc<Notify>,
}

impl OutboxCell {
    /// Every reply that has come is taken in first ([`Outbox::take_in`]): what
    /// is done with the outbox knows it, whether or not its op's task ran. That
    /// task, which the reply woke, wakes the ops waiting ([`Connection::land`]).
    fn lock(&self) -> OutboxGuard<'_> {
        let mut out = self.outbox.lock();
        out.take_in();
        let touched = out.arrange();
        OutboxGuard {
            out,
            changed: &self.changed,
            touched,
        }
    }

    /// The end of `op`'s DATA `data`, for its task alone, which is woken by it.
    fn poll_reply(&self, op: &ChannelPut, data: &Data, cx: &mut Context<'_>) -> Poll<Replied> {
        let mut out = self.lock();
        let owed = (out.out.unanswered.iter_mut()).find(|u| u.data.at == data.at);
        let Some(owed) = owed else {
            return Poll::Ready(match op.answer.get() {
                Some(_) => Replied::Answered,
                None => Replied::Replaced,
            });
        };
        let Some(answered) = std::task::ready!(owed.reply.poll(Some(cx))) else {
            return Poll::Ready(Replied::Lost);
        };
        out.answered(data.at, answered);
        Poll::Ready(Replied::Answered)
    }

    /// The next change after this call.
    fn changes(&self) -> Notified<'_> {
        self.changed.notified()
    }
}

struct OutboxGuard<'a> {
    out: parking_lot::MutexGuard<'a, Outbox>,
    changed: &'a Notify,
    touched: bool,
}

impl std::ops::Deref for OutboxGuard<'_> {
    type Target = Outbox;

    fn deref(&self) -> &Outbox {
        &self.out
    }
}

impl std::ops::DerefMut for OutboxGuard<'_> {
    fn deref_mut(&mut self) -> &mut Outbox {
        self.touched = true;
        &mut self.out
    }
}

impl Drop for OutboxGuard<'_> {
    fn drop(&mut self) {
        if self.out.arrange() || self.touched {
            self.changed.notify_waiters();
        }
    }
}

impl Connection {
    /// A value arrived; true when it connects the channel. The first one
    /// since the channel was down connects it and counts a type change, as
    /// pvxs's `run()` re-creates its cache
    /// (`pvxs/ioc/pvalink_channel.cpp:342-353`).
    pub(crate) fn up(&self) -> bool {
        // Most values: the outbox and its replies are left to who uses them.
        if self.is_up() {
            return false;
        }
        let _out = self.outbox.lock();
        let connects = !self.see(Seen::Up);
        if connects {
            self.type_changes.fetch_add(1, Ordering::Relaxed);
        }
        connects
    }

    /// A link's write, staged under the lock its gates read: the put it
    /// starts unless `defer`, and a `block` one's wait. `found` as
    /// [`Self::takes_writes`] asks it.
    fn write(
        self: &Arc<Self>,
        link: Writer<'_>,
        field: &str,
        staged: StagedPut,
        defer: bool,
        found: impl FnOnce() -> bool,
    ) -> Result<Written, Refused> {
        let (waiter, waited) = match staged.block && !defer {
            true => {
                let (tx, rx) = oneshot::channel();
                (Some(tx), Some(rx))
            }
            false => (None, None),
        };
        let mut out = self.outbox.lock();
        if !staged.retry && !self.takes_writes(found) {
            return Err(Refused::Disconnected);
        }
        // Under the lock `Outbox::detach` takes: a write in flight across
        // its link's removal is staged before the removal drops it, or not
        // at all.
        if link.removed() {
            return Err(Refused::Removed);
        }
        out.stage(link.serial(), field, staged, waiter);
        let sending = if defer {
            Sendings::default()
        } else {
            let sending = self.start(&mut out, !self.is_up());
            out.newer_waits();
            sending
        };
        Ok(Written { sending, waited })
    }

    /// A value arrived: the puts connecting the channel owes, if any.
    fn connect(self: &Arc<Self>) -> Sendings {
        if self.up() {
            self.resend()
        } else {
            Sendings::default()
        }
    }

    /// The put owed what a disconnect kept, as `retry` re-tries the most
    /// recent incomplete put on (re)connect (`pvalink.rst:99-100`): the
    /// channel's own, woken, as a write its circuit's loss left to send
    /// changes nothing it waits on, or else a new one. A value connecting
    /// the channel asks for it, and so does the op whose DATA was lost
    /// ([`Self::lost`]): a monitor already down tells no disconnect.
    fn resend(self: &Arc<Self>) -> Sendings {
        self.resend_from(&mut self.outbox.lock())
    }

    /// The op of `data` ended without its reply: a write in it that may go
    /// twice ([`Write::goes_again`]) is to send again and any other is over,
    /// whether or not the monitor, which may have had no value yet, tells of
    /// the loss ([`Self::down`]).
    fn lost(self: &Arc<Self>, data: &Data, pv_name: &str) -> Sendings {
        let mut out = self.outbox.lock();
        out.drop_writes(pv_name, |w, taken| {
            !w.goes_again() && taken.is_some_and(|t| t.sent_in(data.at))
        });
        out.retire(data.at, Fate::Unknown);
        out.settle();
        self.resend_from(&mut out)
    }

    fn resend_from(self: &Arc<Self>, out: &mut Outbox) -> Sendings {
        if out.put.is_none() && out.going().next().is_some() {
            return self.start(out, false);
        }
        out.tell();
        self.left(out)
    }

    /// The connection is lost: `None` when it was down already; else one
    /// disconnect counted, the channel's writes and put sorted
    /// ([`Outbox::lose_put`]), and the put [`Self::left`] starts.
    pub(crate) fn down(self: &Arc<Self>, pv_name: &str) -> Option<Sendings> {
        let mut out = self.outbox.lock();
        if !self.is_up() {
            return None;
        }
        self.see(Seen::Opening);
        self.disconnects.fetch_add(1, Ordering::Relaxed);
        Some(self.lose(&mut out, pv_name))
    }

    /// The channel may have lost its server before a value came: a write
    /// taken since it was found goes as [`Self::down`]'s do.
    fn lose_early(self: &Arc<Self>, pv_name: &str, found: impl FnOnce() -> bool) -> Sendings {
        let mut out = self.outbox.lock();
        if self.takes_writes(found) {
            return Sendings::default();
        }
        self.lose(&mut out, pv_name)
    }

    /// The monitor ended, whatever its channel: no write is taken for it
    /// until a value comes.
    fn ended(self: &Arc<Self>, pv_name: &str) -> Sendings {
        let mut out = self.outbox.lock();
        self.see(Seen::Ended);
        self.lose(&mut out, pv_name)
    }

    fn lose(self: &Arc<Self>, out: &mut Outbox, pv_name: &str) -> Sendings {
        out.lose_put(pv_name);
        self.left(out)
    }

    /// `link` left the channel ([`Outbox::detach`]): the put [`Self::left`]
    /// starts.
    fn detach(self: &Arc<Self>, link: LinkSerial) -> Sendings {
        let mut out = self.outbox.lock();
        out.detach(link);
        self.left(&mut out)
    }

    /// Writes left the channel's put other than by its own result, with
    /// their link, the connection or a replaced put's reply: a put left owing
    /// nothing ends, and the writes staged behind it go to the next, as its
    /// successful landing hands them (`linkPutDone` then `put()`,
    /// `pvxs/ioc/pvalink_channel.cpp:205-208`). A place is its write's: a put
    /// that now goes later than its own goes by a new op.
    fn left(self: &Arc<Self>, out: &mut Outbox) -> Sendings {
        out.arrange();
        let is_over = out.put.is_some() && !out.owes();
        if is_over {
            out.end_put();
        }
        if is_over || out.second.is_none() && out.is_kept_back() {
            return self.start(out, false);
        }
        [false, true].map(|second| self.goes_on(out, second))
    }

    /// The put goes on, or by a new op if that has a later place or its DATA is
    /// out.
    fn goes_on(self: &Arc<Self>, out: &mut Outbox, second: bool) -> Option<Sending> {
        let order = out.renumber(second)?;
        Some(self.begin(out, second, order))
    }

    /// pvxs `pvaLinkChannel::put(force)` under its lock
    /// (`pvxs/ioc/pvalink_channel.cpp:220-281`): the staged writes go into the
    /// channel's put or the second ([`Outbox::queue_staged`]), and one that now
    /// goes later is replaced, which "cancels in-progress put" (`:267`). It is
    /// sent connected or not, as pvxs execs its op here and the op waits for its
    /// own channel (`:266-279`). A forward link's force is its write, with no
    /// value. `away`: a new write comes and the channel is not up.
    fn start(self: &Arc<Self>, out: &mut Outbox, away: bool) -> Sendings {
        out.queue_staged(away);
        [false, true].map(|second| match out.slot(second) {
            Some(_) => self.goes_on(out, second),
            None => (out.order(second)).map(|order| self.begin(out, second, order)),
        })
    }

    fn begin(self: &Arc<Self>, out: &mut Outbox, second: bool, order: u64) -> Sending {
        let op = Arc::new(ChannelPut {
            state: watch::Sender::default(),
            answer: OnceLock::new(),
            owed: OwedPut::new(order),
        });
        let is_closed = second && out.put.as_ref().is_some_and(|slot| slot.is_closed);
        let slot = if second {
            &mut out.second
        } else {
            &mut out.put
        };
        if let Some(was) = slot.take() {
            op.owed.replace(&was.op.owed);
            was.end();
        }
        *slot = Some(Slot {
            op: op.clone(),
            answered: Vec::new(),
            is_closed,
        });
        Sending {
            channel: self.clone(),
            op,
        }
    }

    /// A newer write waited its time for the answer to the request of `asked`:
    /// `op`'s put asks anew if that is still out and the channel's newest. An
    /// older one is given up on the newer's answer ([`Self::build`]). Its place
    /// is still right, so [`Self::goes_on`] would keep the op. Every new op, of
    /// whichever reason, is [`Self::begin`]'s, under the lock that ends the old.
    fn overdue(self: &Arc<Self>, op: &Arc<ChannelPut>, asked: task::Instant) -> Option<Sending> {
        let mut out = self.outbox.lock();
        let second = out.second.is_some();
        let is_newest = out.slot(second).is_some_and(|slot| slot.is_of(op));
        if !is_newest || op.owed.asked() != Some(asked) {
            return None;
        }
        let order = out.order(second)?;
        Some(self.begin(&mut out, second, order))
    }

    /// `op` asks for its readback, which has what every reply before it told
    /// of. Nothing that waits for the outbox to change waits for this.
    fn reads(&self, op: &Arc<ChannelPut>) {
        let mut out = self.outbox.lock();
        let Outbox { put, second, .. } = &mut *out.out;
        if let Some(slot) = put.iter_mut().chain(second).find(|slot| slot.is_of(op)) {
            slot.answered.clear();
        }
    }

    /// [`Outbox::build`], and the puts it starts. The second's DATA goes behind
    /// the first's, `put` back to wait while that has a place ahead of it. Once
    /// it has none, the server owes the first an answer that may never come: its
    /// op ends there, this one takes its writes, and the second's go by a new
    /// one. If this one did not ask for what those need, a new op for them
    /// could be behind the second's new one, and so on for ever: it waits for
    /// the first's to go, and once that holds it no longer the two are one put.
    fn build<P: PutWire>(
        self: &Arc<Self>,
        op: &Arc<ChannelPut>,
        asked: Asked,
        mut put: P,
        pv_name: &str,
    ) -> Result<(Build<P::Sent, P::Claim>, [Option<Sending>; 3]), (P, task::Instant)> {
        let mut out = self.outbox.lock();
        let mut again = None;
        if let (Some(first), Some(second)) = (&out.out.put, &out.out.second) {
            if second.is_of(op) {
                if !put.life().is_alive() {
                    let lost = Build::Unsent(PvaError::Disconnected);
                    return Ok((lost, [None, None, None]));
                }
                let passes = (out.out.next(&first.op)).is_none_or(|next| next.asks.met_by(asked));
                let gone = &self.outbox.changed;
                if let Some(until) = put.is_behind(&first.op.owed, passes, gone) {
                    return Err((put, until));
                }
                first.op.owed.cancel();
                if passes {
                    out.end_put();
                    out.put = out.second.take();
                    again = (out.order(true)).map(|order| self.begin(&mut out, true, order));
                } else {
                    out.promote();
                }
            }
        }
        if out.put.as_ref().is_some_and(|first| first.is_of(op)) {
            put.goes_first(out.second.as_ref().map(|second| &second.op.owed));
        }
        let built = out.build(op, asked, put, pv_name);
        let [first, second] = self.left(&mut out);
        Ok((built, [again, first, second]))
    }

    /// pvxs `linkPutDone` (`pvxs/ioc/pvalink_channel.cpp:186-217`): the
    /// channel's put ends with its result, a failed one with its errlog line
    /// (`:192-193`) and a completed one restarted (`:205-208`), taking every
    /// write staged behind it. A refused one is restarted only for the writes
    /// that were not in it. A put no longer the channel's, which pvxs cancels
    /// (`:267`), still answers its DATA with its reply and prints its own
    /// failure, and its result is not the channel's put's: that one goes by
    /// what the reply left it ([`Self::left`]). What a reply says of the writes
    /// is told already ([`Outbox::take_in`]).
    fn land(
        self: &Arc<Self>,
        op: &Arc<ChannelPut>,
        landing: Landing<'_>,
        pv_name: &str,
    ) -> Sendings {
        let mut out = self.outbox.lock();
        let holds = out.holds(op);
        let restarts = match landing {
            Landing::Unsent(e) => {
                put_error(pv_name, &e);
                out.unsent(op, &e);
                false
            }
            Landing::Refused(answer, init) => {
                let e = answer.error();
                let ended = out.refused(op, &init, &e);
                answer.print(pv_name, &e, ended);
                out.going().next().is_some()
            }
            Landing::Answered(Answer { reply: Ok(()), .. }) => true,
            Landing::Answered(Answer {
                reply: Err(answer),
                ended,
                ..
            }) => {
                answer.print(pv_name, &answer.error(), *ended);
                out.going().next().is_some()
            }
        };
        if !holds {
            return self.resend_from(&mut out);
        }
        out.end_put();
        out.arrange();
        if restarts && out.put.is_none() {
            return self.start(&mut out, false);
        }
        self.left(&mut out)
    }

    fn is_up(&self) -> bool {
        self.seen() == Seen::Up
    }

    fn seen(&self) -> Seen {
        match self.seen.load(Ordering::Acquire) {
            OPENING => Seen::Opening,
            UP => Seen::Up,
            _ => Seen::Ended,
        }
    }

    /// Whether it was [`Seen::Up`].
    fn see(&self, seen: Seen) -> bool {
        self.seen.swap(seen as u8, Ordering::AcqRel) == UP
    }

    /// A non-retry write is taken once the channel's server is `found`, and its
    /// record is in LINK alarm until the first value connects the channel. Of
    /// a record's two links whose servers come back together, the one it
    /// writes may have its value later than the one that processes it; pvxs,
    /// which gives both theirs on one thread by PV name
    /// (`pvxs/ioc/pvalink.cpp:66-77`), loses that write if the target's name
    /// sorts last.
    fn admission(&self, found: impl FnOnce() -> bool) -> PutAdmission {
        match self.seen() {
            Seen::Up => PutAdmission::Connected,
            Seen::Opening if found() => PutAdmission::Opening,
            Seen::Opening | Seen::Ended => PutAdmission::Refused,
        }
    }

    fn takes_writes(&self, found: impl FnOnce() -> bool) -> bool {
        self.admission(found) != PutAdmission::Refused
    }
}

const OPENING: u8 = Seen::Opening as u8;
const UP: u8 = Seen::Up as u8;

/// The channel's writes and its put: the one owner of a write's state.
#[derive(Default)]
pub(crate) struct Outbox {
    /// Each link's writes, pvxs's per-link `put_scratch` and `put_queue`
    /// (`pvxs/ioc/pvalink.h:231-233`).
    writes: HashMap<LinkSerial, LinkWrites>,
    /// DATAs built so far.
    built: u64,
    /// The DATAs no reply has answered, each until its reply
    /// ([`Self::take_in`]), a DATA replacing it ([`Self::build`]) or the end
    /// of its op ([`Connection::lost`]).
    unanswered: Vec<Unanswered>,
    /// The last reply's: no writer is told how its write ended ahead of the
    /// monitor frames that came before.
    after: FencePoint,
    /// By bit, the newest write in a DATA no longer out that no server
    /// refused ([`Self::retire`]): a lost older one goes out over none.
    went: BTreeMap<usize, Newest>,
    /// The channel's put, pvxs's `op_put`.
    put: Option<Slot>,
    /// The one behind it, with each link's [`LinkWrites::next`]: there while a
    /// link has one, `put` has a write to send and no other is
    /// ([`Self::arrange`]). Its INIT goes out at once, so a link that writes
    /// faster than its server answers keeps `put` from nothing.
    second: Option<Slot>,
    /// The newest write's number in [`WRITES`].
    last: u64,
    /// The order of the first write made since any other channel's.
    run: u64,
    /// The type the channel's last INIT gave: every bit kept of its DATAs is
    /// one of it, or past its last the place in `lacks` of what only a type
    /// before it had ([`Self::number_by`]).
    target: Option<Arc<TargetType>>,
    lacks: Vec<Member>,
}

/// How many writes all channels' links made.
static WRITES: AtomicU64 = AtomicU64::new(0);

#[derive(Default)]
struct LinkWrites {
    /// The newest, which no put has taken: pvxs's `put_scratch`.
    staged: Option<Write>,
    /// The one a put took that no reply has completed. A newer one a put
    /// takes supersedes it.
    taken: Option<(Write, Taken)>,
    /// The one [`Outbox::second`] is to send, behind `taken`.
    next: Option<Write>,
}

impl LinkWrites {
    fn is_empty(&self) -> bool {
        self.staged.is_none() && self.taken.is_none() && self.next.is_none()
    }

    /// The second put takes what is staged.
    fn queue(&mut self) {
        if let Some(mut staged) = self.staged.take() {
            if let Some(older) = self.next.take() {
                staged.supersedes(older, false);
            }
            self.next = Some(staged);
        }
    }

    /// A put takes `write`.
    fn take(&mut self, mut write: Write, unanswered: &[Unanswered]) {
        self.supersede(&mut write, unanswered);
        self.taken = Some((write, Taken::Queued));
    }

    fn supersede(&mut self, newer: &mut Write, unanswered: &[Unanswered]) {
        if let Some((older, taken)) = self.taken.take() {
            let is_out = unanswered.iter().any(|u| taken.sent_in(u.data.at));
            newer.supersedes(older, is_out);
        }
    }
}

/// Why [`Connection::write`] refused a write.
enum Refused {
    /// A non-retry write [`Connection::takes_writes`] does not take.
    Disconnected,
    /// Its link was removed.
    Removed,
}

/// What [`Connection::write`] staged.
struct Written {
    /// The puts it started.
    sending: Sendings,
    /// A `block` write's wait.
    waited: Option<oneshot::Receiver<Told>>,
}

/// How a `block` write ended, and what its writer waits for first
/// ([`Outbox::after`]).
type Told = (PvaResult<()>, FencePoint);

/// The op a build sends its DATA on: [`PutOp`], or a test's.
trait PutWire {
    type Sent;
    /// [`PutClient::Claim`].
    type Claim;
    fn intro(&self) -> &Arc<FieldDesc>;
    fn life(&self) -> OpLife;
    /// [`PutOp::present_marks`].
    fn present_marks(&self) -> BitSet;
    /// [`PutOp::assign`].
    fn assign(&mut self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> PvaResult<BitSet>;
    /// [`PutOp::holds`].
    fn holds(&self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> bool;
    /// [`PutOp::send_present_now`].
    fn send(
        self,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<(Box<dyn DataReply>, Self::Sent)>;
    /// [`PutOp::again`].
    fn again(self, owed: &OwedPut) -> Self::Claim;
    /// [`PutOp::goes_first`].
    fn goes_first(&mut self, second: Option<&OwedPut>);
    /// [`PutOp::is_behind`].
    fn is_behind(
        &mut self,
        first: &OwedPut,
        passes: bool,
        gone: &Arc<Notify>,
    ) -> Option<task::Instant>;
}

impl PutWire for PutOp {
    type Sent = PutHold;
    type Claim = PutClaim;

    fn intro(&self) -> &Arc<FieldDesc> {
        self.introspection()
    }

    fn life(&self) -> OpLife {
        PutOp::life(self)
    }

    fn present_marks(&self) -> BitSet {
        PutOp::present_marks(self)
    }

    fn assign(&mut self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> PvaResult<BitSet> {
        PutOp::assign(self, target, leaf)
    }

    fn holds(&self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        PutOp::holds(self, target, leaf)
    }

    fn send(
        self,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<(Box<dyn DataReply>, PutHold)> {
        let (reply, hold) = self.send_present_now(changed, superseded)?.split();
        Ok((Box::new(reply), hold))
    }

    fn again(self, owed: &OwedPut) -> PutClaim {
        PutOp::again(self, owed)
    }

    fn goes_first(&mut self, second: Option<&OwedPut>) {
        PutOp::goes_first(self, second);
    }

    fn is_behind(
        &mut self,
        first: &OwedPut,
        passes: bool,
        gone: &Arc<Notify>,
    ) -> Option<task::Instant> {
        PutOp::is_behind(self, first, passes, gone)
    }
}

/// The client a put is sent with: [`PvaClient`], or a test's.
trait PutClient: Clone + Send + Sync + 'static {
    type Op: PutWire<Sent: PutWait, Claim = Self::Claim> + Send;
    /// [`PvaClient::pvput_claim`]'s.
    type Claim: Send;
    /// INIT an op that asks `asked`, the one `claimed` if there is one, and
    /// read the target back, `reads` called right before that is asked for.
    fn begin(
        &self,
        pv: &str,
        asked: Asked,
        owed: &OwedPut,
        claimed: Option<Self::Claim>,
        reads: impl FnOnce() + Send,
    ) -> impl Future<Output = Result<Self::Op, PutEnd>> + Send;
    /// [`send_put`] of `next`, in a task of its own.
    fn spawn_next(&self, pv: &str, next: Sending);
    /// [`PvaClient::op_timeout`].
    fn timeout(&self) -> Duration;
}

impl PutClient for PvaClient {
    type Op = PutOp;
    type Claim = PutClaim;

    async fn begin(
        &self,
        pv: &str,
        asked: Asked,
        owed: &OwedPut,
        claimed: Option<PutClaim>,
        reads: impl FnOnce() + Send,
    ) -> Result<PutOp, PutEnd> {
        let request = build_put_request(asked.proc, asked.block);
        (self.pvput_begin_claimed(pv, &request, owed, claimed, reads)).await
    }

    fn spawn_next(&self, pv: &str, next: Sending) {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a channel put runs on the IOC's reactor");
        spawn_put(&reactor, self, pv, [Some(next), None]);
    }

    fn timeout(&self) -> Duration {
        self.op_timeout()
    }
}

/// The op of a sent DATA: [`PutHold`], or a test's.
trait PutWait: Send {
    /// [`PutHold::waits`].
    fn waits(&mut self) -> impl Future<Output = Infallible> + Send;
    /// [`PutHold::fault`].
    fn fault(&self, why: &CircuitFault);
}

impl PutWait for PutHold {
    fn waits(&mut self) -> impl Future<Output = Infallible> + Send {
        PutHold::waits(self)
    }

    fn fault(&self, why: &CircuitFault) {
        PutHold::fault(self, why)
    }
}

/// A sent DATA's reply: [`PutReply`], or a test's.
trait DataReply: Send {
    /// [`PutReply::poll`].
    fn poll(&mut self, cx: Option<&mut Context<'_>>) -> Poll<Option<PutAnswered>>;
}

impl DataReply for PutReply {
    fn poll(&mut self, cx: Option<&mut Context<'_>>) -> Poll<Option<PutAnswered>> {
        PutReply::poll(self, cx)
    }
}

impl PutAnswer {
    /// What its writers' waits end with.
    fn error(&self) -> PvaError {
        match self {
            PutAnswer::Refused(e) => retell(e),
            PutAnswer::Unreadable(fault) => {
                PvaError::Protocol(format!("unreadable reply: {}", fault.0))
            }
        }
    }

    /// The line of a put it failed. One that cost the circuit has none for a
    /// put it `ended` no write of: [`Outbox::drop_writes`] told of them.
    fn print(&self, pv_name: &str, e: &PvaError, ended: bool) {
        if ended || matches!(self, PutAnswer::Refused(_)) {
            put_error(pv_name, e);
        }
    }
}

/// The link a write is from: a database link, which writes nothing once
/// the database removed it, as [`LinkRef::is_removed`] asks of an lset
/// keeping state per link, or a caller's own.
#[derive(Clone, Copy)]
pub(crate) enum Writer<'a> {
    Link(LinkRef<'a>),
    Own(LinkSerial),
}

impl Writer<'_> {
    fn serial(self) -> LinkSerial {
        match self {
            Writer::Link(link) => link.serial(),
            Writer::Own(serial) => serial,
        }
    }

    fn removed(self) -> bool {
        matches!(self, Writer::Link(link) if link.is_removed())
    }
}

/// What a `link` wrote to its `field`.
struct Wrote {
    link: LinkSerial,
    field: String,
    put: StagedPut,
    /// Its place among the writes of all channels ([`next_order`]): of two
    /// links' writes to one field, the later one's value goes out. pvxs
    /// assigns them in `links` order instead
    /// (`pvxs/ioc/pvalink_channel.cpp:133`).
    order: u64,
    /// That of the oldest write of its link it goes for: none of those is
    /// known to be at the server.
    since: AtomicU64,
}

/// A link's write.
struct Write {
    /// Shared with the DATA it is in, which keeps it when the write leaves.
    wrote: Arc<Wrote>,
    /// The `block` writers waiting for it, its link's older writes' among
    /// them: the reply answering it ends their waits, and so do a put
    /// failing before it sends it and a value of it that the target cannot
    /// take. Dropping it ends them disconnected.
    waiters: Vec<oneshot::Sender<Told>>,
    /// [`Outbox::run`] once it is to be sent, with what was deferred until
    /// then.
    run: Option<u64>,
}

impl Write {
    /// It goes for its link's `older` one, whose writers wait for it.
    fn supersedes(&mut self, older: Write, is_out: bool) {
        if !is_out {
            self.goes_since(&older);
        }
        self.waiters.extend(older.waiters);
    }
}

impl std::ops::Deref for Write {
    type Target = Wrote;

    fn deref(&self) -> &Wrote {
        &self.wrote
    }
}

impl Wrote {
    fn goes_since(&self, older: &Wrote) {
        let since = older.since.load(Ordering::Relaxed);
        self.since.fetch_min(since, Ordering::Relaxed);
    }

    fn is_forward(&self) -> bool {
        matches!(self.put.value, QueuedPut::Forward)
    }

    /// Where it goes in a target of type `intro`: `None` for a forward and
    /// for a field the target lacks, left out unreported as `linkBuildPut`
    /// skips it (`pvxs/ioc/pvalink_channel.cpp:145`).
    fn place<'a>(&self, intro: &'a FieldDesc) -> Option<Place<'a>> {
        (!self.is_forward()).then(|| Place::of(intro, &self.field))?
    }

    /// Assign it to `put` at its [`Self::place`] there, but for `over`: the
    /// bits assigned, or `None` where its record puts nothing to a target of
    /// that type.
    fn assign(
        &self,
        at: &Place<'_>,
        over: &BitSet,
        put: &mut impl PutWire,
    ) -> Option<PvaResult<BitSet>> {
        let leaf = match &self.put.value {
            _ if over.get(at.bits.start) => return Some(Ok(BitSet::new())),
            QueuedPut::Field(PvField::Structure(s)) if !over.is_empty() => {
                PutLeaf::Typed(PvField::Structure(without(s, at.target(), over)))
            }
            value => value.leaf(put.intro(), at)?,
        };
        Some(match &at.refused {
            Some(why) => Err(retell(why)),
            None => put.assign(at.target(), &leaf),
        })
    }

    /// Whether [`Self::assign`] has nothing to assign but for `over`, in a
    /// target of type `intro`: a member that lacks is not over.
    fn is_over(&self, over: &BitSet, intro: &FieldDesc) -> bool {
        self.place(intro).is_some_and(|at| {
            over.get(at.bits.start)
                || match &self.put.value {
                    QueuedPut::Field(PvField::Structure(s)) => {
                        first_leaf(&without(s, at.target(), over)).is_none()
                    }
                    _ => false,
                }
        })
    }

    /// The bits [`Self::assign`] gives in a target of type `intro`, if it
    /// converts.
    fn names(&self, intro: &FieldDesc) -> BitSet {
        let mut bits = BitSet::new();
        let Some(at) = self.place(intro) else {
            return bits;
        };
        // An empty array assigns nothing to a scalar field.
        let mut value = |(bit, desc): (usize, &FieldDesc), empty| {
            if !(empty && matches!(desc, FieldDesc::Scalar(_))) {
                bits.set(bit);
            }
        };
        match &self.put.value {
            QueuedPut::Field(PvField::Structure(s)) if at.bits.len() > 1 => {
                members(s, at.target(), &mut |target, member| {
                    value(target, is_empty_array(member))
                });
            }
            QueuedPut::Field(field) => value(at.target(), is_empty_array(field)),
            QueuedPut::Forms(forms) => {
                if let Some(form) = forms.for_target(Some(target_shape(intro, &at))) {
                    value(at.target(), form.count() == 0);
                }
            }
            QueuedPut::Str(_) => at.bits.for_each(|bit| bits.set(bit)),
            QueuedPut::Forward => {}
        }
        bits
    }
}

/// The bit and type in a target of each member of `s`, which goes to the
/// target's field `to`, or `None` for one that lacks.
fn targets<'a>(s: &PvStructure, to: (usize, &'a FieldDesc)) -> Vec<Option<(usize, &'a FieldDesc)>> {
    let fields = to.1.members().unwrap_or_default();
    let mut typed = Pairing::default();
    let target = |i| {
        let at = typed.find(&s.fields, i, fields)?;
        Some((to.0 + member_bit(fields, at), &fields[at].1))
    };
    (0..s.fields.len()).map(target).collect()
}

/// Gives `f` each member of `s`, which goes to the target's field `to`, that
/// the target has as one value: its bit and type there.
fn members<'a>(
    s: &PvStructure,
    to: (usize, &'a FieldDesc),
    f: &mut impl FnMut((usize, &'a FieldDesc), &PvField),
) {
    for ((_, member), to) in s.fields.iter().zip(targets(s, to)) {
        match (to, member) {
            (Some(to), _) if to.1.total_bits() == 1 => f(to, member),
            (Some(to), PvField::Structure(s)) => members(s, to, f),
            _ => {}
        }
    }
}

/// `s`, which goes to the target's field `to`, without what it has of `over`:
/// an empty structure there, which assigns nothing, as a name `s` repeats goes
/// by its place.
fn without(s: &PvStructure, to: (usize, &FieldDesc), over: &BitSet) -> PvStructure {
    let mut left = s.clone();
    for ((_, member), to) in left.fields.iter_mut().zip(targets(s, to)) {
        match (to, &mut *member) {
            (Some((bit, desc)), _) if desc.total_bits() == 1 => {
                if over.get(bit) {
                    *member = PvField::Structure(PvStructure::new(""));
                }
            }
            (Some(to), PvField::Structure(s)) => *s = without(s, to, over),
            _ => {}
        }
    }
    left
}

/// Where a write to a field goes in a target.
struct Place<'a> {
    desc: &'a FieldDesc,
    /// Those it may assign, its field's own first.
    bits: Range<usize>,
    /// Why a put to the field is refused: its name does not say which it is.
    refused: Option<PvaError>,
}

impl<'a> Place<'a> {
    fn of(intro: &'a FieldDesc, field: &str) -> Option<Self> {
        let value = typed_put_target(intro, field).map(|(target, _)| target);
        let ((bit, desc), refused) = match value.or_else(|_| put_target(intro, &[field])) {
            Ok(target) => (target, None),
            Err(why) => (intro.member_of_text(&[field], |_, _| ())?, Some(why)),
        };
        Some(Self {
            desc,
            bits: bit..bit + desc.total_bits(),
            refused,
        })
    }

    fn target(&self) -> (usize, &'a FieldDesc) {
        (self.bits.start, self.desc)
    }
}

impl Write {
    /// Whether it goes again once a put that sent it had no answer: the newest
    /// value of a `retry` link is not to be lost, and the server may apply it
    /// twice. A forward has no value and would only process its target twice.
    fn goes_again(&self) -> bool {
        self.put.retry && !self.is_forward()
    }

    fn end(&mut self, result: &PvaResult<()>, after: &FencePoint) {
        for waiter in self.waiters.drain(..) {
            let _ = waiter.send((result.as_ref().copied().map_err(retell), after.clone()));
        }
    }
}

/// What a put took, for as long as it had no answer.
enum Taken {
    /// No put has built it: pvxs's `put_queue`, drained by `linkBuildPut`
    /// (`pvxs/ioc/pvalink_channel.cpp:127-184`), so a put replaced before
    /// its build hands it to the one replacing it.
    Queued,
    /// In a DATA, unanswered: neither a put replacing its own nor a
    /// disconnect its binding outlived knows whether the server applied it.
    /// One that [`Write::goes_again`] does once that DATA's op has ended,
    /// where no newer write went out ([`Outbox::written_over`]). pvxs's
    /// `linkBuildPut` has used up its `put_queue`.
    Sent(Data),
}

impl Taken {
    /// Whether it is in the DATA `at`, whose reply alone answers it.
    fn sent_in(&self, at: u64) -> bool {
        matches!(self, Taken::Sent(data) if data.at == at)
    }
}

/// A write the next build is for.
struct Going<'a> {
    link: LinkSerial,
    write: &'a Write,
    /// The bits a newer write went out to since it was lost: they go back as
    /// they were read if its record asks for processing.
    over: BitSet,
}

impl Going<'_> {
    /// The bits it is to assign in a target of type `intro`.
    fn names(&self, intro: &FieldDesc) -> BitSet {
        let mut names = self.write.names(intro);
        self.over.iter().for_each(|bit| names.clear(bit));
        names
    }
}

/// What is known of a DATA no longer out.
#[derive(Clone, Copy, PartialEq)]
enum Fate {
    Stored,
    Refused,
    Unknown,
}

/// A write by its order, and itself while no reply says the server had it.
#[derive(Default)]
struct Newest {
    order: u64,
    unsure: Option<Arc<Wrote>>,
}

/// A DATA a build queued: its op, and its place in build order, which is
/// its place on the wire.
#[derive(Clone)]
struct Data {
    on: OpLife,
    at: u64,
}

/// A DATA on the wire. What it is to the next is a fact of its own, not of
/// the writes still in it: the server may have stored it, whoever left.
struct Unanswered {
    data: Data,
    op: Arc<ChannelPut>,
    reply: Box<dyn DataReply>,
    /// The values it writes, each bit the newest's.
    carries: Vec<Carried>,
    /// The values of others then unanswered that it sends back, over a
    /// readback that may be older, each bit the newest's.
    returns: Vec<Carried>,
    /// All it sends, what goes back as it was read among it.
    sends: BitSet,
    /// What it has the server process ([`Next::processes`]), as `proc` asks.
    processes: BitSet,
    proc: ProcMode,
    /// Its INIT asked `block`: a server that has the record busy holds it
    /// back, and stores all it sends over what a newer DATA wrote meanwhile
    /// (`dbNotify.c:213-231`).
    block: bool,
}

impl Unanswered {
    /// The server has what `done` put there, or newer than ours.
    fn stored_in(&mut self, done: &Unanswered) {
        for told in done.carries.iter().chain(&done.returns) {
            (self.carries.iter_mut().chain(&mut self.returns))
                .filter(|c| c.wrote.order <= told.wrote.order)
                .for_each(|c| c.stored.union_with(&told.bits));
        }
    }
}

/// A value in a DATA, and the bits it assigned.
#[derive(Clone)]
struct Carried {
    wrote: Arc<Wrote>,
    bits: BitSet,
    /// Those a reply says the server has: a readback is as new, and may be
    /// newer, so they go back as it has them ([`Outbox::answered`]).
    stored: BitSet,
}

impl Carried {
    fn new(wrote: Arc<Wrote>, bits: BitSet) -> Self {
        Self {
            wrote,
            bits,
            stored: BitSet::new(),
        }
    }

    /// Drops its bits but those to `stay`: whether any does.
    fn keep(&mut self, stay: impl Fn(usize) -> bool) -> bool {
        let bits = std::mem::take(&mut self.bits);
        (bits.iter().filter(|&bit| stay(bit))).for_each(|bit| self.bits.set(bit));
        !self.bits.is_empty()
    }

    /// The bits no reply says the server has.
    fn unsure(&self) -> BitSet {
        let mut bits = self.bits.clone();
        self.stored.iter().for_each(|bit| bits.clear(bit));
        bits
    }

    /// Gives `f` what it wrote of `bits` to a target of type `intro`, with its
    /// bit and type there: of a structure in one of the target's, each member
    /// alone.
    fn each(
        &self,
        intro: &FieldDesc,
        bits: &BitSet,
        f: &mut impl FnMut((usize, &FieldDesc), &PutLeaf),
    ) {
        let Some(at) = self.wrote.place(intro).filter(|at| at.refused.is_none()) else {
            return;
        };
        match &self.wrote.put.value {
            QueuedPut::Field(PvField::Structure(s)) if at.bits.len() > 1 => {
                members(s, at.target(), &mut |target, member| {
                    if bits.get(target.0) {
                        f(target, &PutLeaf::Typed(member.clone()));
                    }
                });
            }
            value => {
                if let Some(leaf) = value.leaf(intro, &at) {
                    f(at.target(), &leaf);
                }
            }
        }
    }

    /// Assign it to `put`, of type `intro`, again: the bits it assigned, not
    /// all of its own where another type had its field.
    fn lay(&self, intro: &FieldDesc, put: &mut impl PutWire) -> BitSet {
        let mut laid = BitSet::new();
        self.each(intro, &self.bits, &mut |target, leaf| {
            laid.union_with(&put.assign(target, leaf).unwrap_or_default());
        });
        laid
    }
}

fn meet(a: &BitSet, b: &BitSet) -> bool {
    a.iter().any(|bit| b.get(bit))
}

/// What a put's INIT asks.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Asked {
    proc: ProcMode,
    block: bool,
}

impl Asked {
    fn met_by(self, asked: Asked) -> bool {
        self.proc == asked.proc && self.block <= asked.block
    }
}

/// The bits of `wrote` a newer write went out to.
fn gone_over(went: &BTreeMap<usize, Newest>, wrote: &Wrote, intro: &FieldDesc) -> BitSet {
    let mut over = BitSet::new();
    (wrote.names(intro).iter())
        .filter(|bit| went.get(bit).is_some_and(|n| n.order > wrote.order))
        .for_each(|bit| over.set(bit));
    over
}

/// The next DATA of the channel's put.
struct Next<'a> {
    asks: Asked,
    /// The writes it goes out for, in write order.
    going: Vec<Going<'a>>,
    /// The DATAs it ends with their values taken along, by
    /// [`Self::take_over`].
    over: Vec<&'a Unanswered>,
    /// The others out on a live binding, in build order.
    live: Vec<&'a Unanswered>,
    /// [`Outbox::went`].
    went: &'a BTreeMap<usize, Newest>,
}

/// A [`Next`] in the put it goes out in.
struct Filled {
    marks: BitSet,
    /// What of those its writes assigned, `carries`' bits.
    writes: BitSet,
    /// What of those goes back as the readback has it.
    read: BitSet,
    carries: Vec<Carried>,
    returns: Vec<Carried>,
    /// Those of the values taken along it has not.
    unput: Vec<Unput>,
}

/// The order of a write with no value for the target: it did not convert, or
/// `Ok` where its record puts none.
type Unput = (u64, PvaResult<()>);

/// An INIT sent for a [`Next`], and the orders of its writes.
struct Init {
    asks: Asked,
    going: Vec<u64>,
}

impl<'a> Next<'a> {
    fn init(self) -> Init {
        Init {
            asks: self.asks,
            going: self.going.iter().map(|g| g.write.order).collect(),
        }
    }

    fn links(&self) -> impl Iterator<Item = LinkSerial> {
        self.going.iter().map(|g| g.link)
    }

    fn is_forward(&self) -> bool {
        self.going.iter().any(|g| g.write.is_forward())
    }

    /// What a DATA that writes `writes` sends, as far as the readback has it.
    fn sends(&self, target: &TargetType, writes: &BitSet) -> BitSet {
        if self.is_forward() {
            return BitSet::all_set(target.intro.total_bits());
        }
        let mut touched = writes.clone();
        (self.going.iter())
            .filter(|g| g.write.put.proc != ProcMode::Npp)
            .for_each(|g| touched.union_with(&g.over));
        let mut sends = target.put_values(&touched);
        sends.union_with(&touched);
        sends
    }

    /// What such a DATA has the server process: a record is once anything of
    /// it is marked, so this goes by the type and not by the readback.
    fn processes(&self, target: &TargetType, writes: &BitSet) -> BitSet {
        match self.asks.proc {
            ProcMode::Npp => BitSet::new(),
            _ => self.sends(target, writes),
        }
    }

    /// Moves to `over` each `block` DATA that sends a leaf this one is to
    /// write, for itself or for one it takes over: left out, it might be stored
    /// last, whole ([`Unanswered::block`]). So no leaf a DATA writes is in an
    /// older `block` one still out. Those of its values not written over go out
    /// again with this one, processed as it asked. A forward of it does not, as
    /// it has no value. What this one may then write is returned. A write of its
    /// own is newer than any out to the same leaf ([`Outbox::written_over`]).
    fn take_over(&mut self, intro: &FieldDesc) -> BitSet {
        let mut own = BitSet::new();
        (self.going.iter()).for_each(|g| own.union_with(&g.names(intro)));
        let mut writes = own.clone();
        while let Some(at) = (self.live.iter()).position(|u| u.block && meet(&u.sends, &writes)) {
            let u = self.live.remove(at);
            if !u.carries.iter().all(|c| own.covers(&c.bits)) {
                self.asks.proc = as_much(self.asks.proc, u.proc);
            }
            u.carries.iter().for_each(|c| writes.union_with(&c.bits));
            self.over.push(u);
        }
        writes
    }

    /// The DATAs one that writes `writes` ends besides those it takes over:
    /// those it replaces altogether, itself or with the unanswered ones behind
    /// them that stay, each value written over and at least the same processed.
    /// pvxs's put cancels the one before whatever it was for
    /// (`pvxs/ioc/pvalink_channel.cpp:267`), and a server may drop what it had
    /// not begun; and nothing goes again for the sake of one that does not
    /// wait, for its record would process once more than asked.
    fn ended(&self, target: &TargetType, writes: &BitSet) -> Vec<&'a Unanswered> {
        let mut ended = Vec::new();
        if self.live.is_empty() {
            return ended;
        }
        let mut written = writes.clone();
        let own = self.processes(target, writes);
        let mut processed = vec![(self.asks.proc, &own)];
        for &u in self.live.iter().rev() {
            let mut again = BitSet::new();
            (processed.iter())
                .filter(|(proc, _)| *proc == ProcMode::Pp || u.proc != ProcMode::Pp)
                .for_each(|(_, of)| again.union_with(of));
            if u.carries.iter().all(|c| written.covers(&c.bits)) && again.covers(&u.processes) {
                ended.push(u);
                continue;
            }
            u.carries.iter().for_each(|c| written.union_with(&c.bits));
            processed.push((u.proc, &u.processes));
        }
        ended
    }

    /// Assign to `put`, of type `target`, what the DATA writes, over what it
    /// sends back: or those of `going` with no value for it.
    fn fill(&self, target: &TargetType, put: &mut impl PutWire) -> Result<Filled, Vec<Unput>> {
        let intro = &*target.intro;
        let mut going: Vec<_> = (self.going.iter())
            .filter_map(|g| Assign::of(&g.write.wrote, g.over.clone(), intro))
            .collect();
        let along: Vec<_> = (self.over.iter())
            .flat_map(|u| &u.carries)
            .filter_map(|c| Assign::of(&c.wrote, gone_over(self.went, &c.wrote, intro), intro))
            .collect();
        let mut fields = BitSet::new();
        (going.iter().chain(&along))
            .flat_map(|a| a.at.bits.clone())
            .for_each(|bit| fields.set(bit));
        let may_go_back = self.sends(target, &fields);
        let mut present = put.present_marks();
        mark_members(intro, 0, &mut present);
        // The readback may be older than those on their way to what may go
        // back, or than a newer one out since whose DATA is over. One that a
        // target of this type does not take it cannot come to hold: what was
        // read goes back there.
        let mut returns: Vec<Carried> = Vec::new();
        for c in (self.over.iter().chain(&self.live))
            .flat_map(|u| u.carries.iter().chain(&u.returns))
            .map(|c| Carried::new(c.wrote.clone(), c.unsure()))
            .filter(|c| meet(&c.bits, &may_go_back))
        {
            let newer = |bit| self.went.get(&bit).filter(|n| n.order > c.wrote.order);
            for (bit, newest) in c.bits.iter().filter_map(|bit| Some((bit, newer(bit)?))) {
                if let Some(wrote) = &newest.unsure {
                    let mut at = BitSet::new();
                    at.set(bit);
                    returns.push(Carried::new(wrote.clone(), at));
                }
            }
            returns.push(c);
        }
        returns.sort_unstable_by_key(|c| c.wrote.order);
        returns.dedup_by(|same, c| {
            let one = same.wrote.order == c.wrote.order;
            if one {
                c.bits.union_with(&same.bits);
            }
            one
        });
        for c in &mut returns {
            let laid = c.lay(intro, put);
            c.keep(|bit| laid.get(bit));
            present.union_with(&c.bits);
        }
        let (mut carries, mut writes, mut unput) = assign_writes(&going, put);
        if !unput.is_empty() {
            return Err(unput);
        }
        if !along.is_empty() {
            going.extend(along);
            going.sort_by_key(|a| a.wrote.order);
            (carries, writes, unput) = assign_writes(&going, put);
        }
        let (mut marks, mut back) = (writes.clone(), BitSet::new());
        (self.sends(target, &writes).iter())
            .filter(|&bit| present.get(bit) && !writes.get(bit))
            .for_each(|bit| back.set(bit));
        marks.union_with(&back);
        let mut read = back;
        returns.reverse();
        returns.retain_mut(|c| {
            let any = c.keep(|bit| read.get(bit));
            c.bits.iter().for_each(|bit| read.clear(bit));
            any
        });
        Ok(Filled {
            marks,
            writes,
            read,
            carries,
            returns,
            unput,
        })
    }
}

impl Outbox {
    /// `put_scratch = value` (`pvxs/ioc/pvalink_lset.cpp:653-656`).
    fn stage(
        &mut self,
        link: LinkSerial,
        field: &str,
        put: StagedPut,
        waiter: Option<oneshot::Sender<Told>>,
    ) {
        let order = next_order();
        let at = WRITES.fetch_add(1, Ordering::Relaxed);
        if at != self.last + 1 {
            self.run = order;
        }
        self.last = at;
        let mut write = Write {
            wrote: Arc::new(Wrote {
                link,
                field: field.to_owned(),
                put,
                order,
                since: AtomicU64::new(order),
            }),
            waiters: waiter.into_iter().collect(),
            run: None,
        };
        let mut is_due = false;
        let staged = &mut self.writes.entry(link).or_default().staged;
        if let Some(older) = staged.take() {
            // It goes when the older would have.
            is_due = older.run.is_some();
            write.supersedes(older, false);
        }
        *staged = Some(write);
        if is_due {
            self.falls_due();
        }
    }

    /// Every staged write is to go, and none behind a newer one: also what was
    /// deferred before the one that is due.
    fn falls_due(&mut self) {
        for staged in self.writes.values_mut().filter_map(|w| w.staged.as_mut()) {
            staged.run.get_or_insert(self.run);
        }
    }

    fn staged(&self) -> impl Iterator<Item = &Write> {
        self.writes.values().filter_map(|w| w.staged.as_ref())
    }

    /// pvxs `put()` moving each link's `put_scratch` to its `put_queue`
    /// (`pvxs/ioc/pvalink_channel.cpp:231-235`), or to the second put's: all of
    /// them once there is one or a link's last write is still to go, so the
    /// first never waits for more than one write of each link. A channel that is
    /// `away` answers neither, and its first takes what it can.
    fn queue_staged(&mut self, away: bool) {
        let writes_again =
            |w: &LinkWrites| w.staged.is_some() && matches!(w.taken, Some((_, Taken::Queued)));
        let is_closed = self.put.as_ref().is_some_and(|slot| slot.is_closed);
        let joins =
            away || self.second.is_none() && !is_closed && !self.writes.values().any(writes_again);
        self.falls_due();
        if joins {
            self.writes.values_mut().for_each(LinkWrites::queue);
            self.regroup();
            (self.writes.values_mut()).for_each(|w| w.staged = w.next.take());
        }
        self.fill_second();
    }

    /// The second put takes staged writes, the oldest first and as many as it
    /// can without one to be processed newer than one only stored: a write of
    /// another channel between the two may need that value unprocessed. The
    /// others stay staged until the first's DATA is out ([`Connection::left`]).
    fn fill_second(&mut self) {
        let mut runs: Vec<_> = self.staged().map(|w| w.run).collect();
        runs.sort_unstable();
        while let Some(last) = runs.pop() {
            let goes = |w: &&Write| w.run <= last;
            let group = (self.writes.values())
                .filter_map(|w| w.staged.as_ref().filter(goes).or(w.next.as_ref()));
            let stores = |w: &&Write| w.put.proc == ProcMode::Npp;
            let stored = group.clone().filter(stores).map(|w| w.run).min();
            let mut processed = group.filter(|w| !stores(w)).map(|w| w.run);
            if stored.is_none_or(|first| processed.all(|run| run <= first)) {
                (self.writes.values_mut())
                    .filter(|w| w.staged.as_ref().is_some_and(|w| w.run <= last))
                    .for_each(LinkWrites::queue);
                return;
            }
        }
    }

    fn is_kept_back(&self) -> bool {
        self.staged().any(|w| w.run.is_some())
    }

    /// The channel's put takes the writes it can, the oldest first, and leaves
    /// the others to the second: not those that would have it process what
    /// another channel's write before them needs stored only, or store after
    /// that what it needs processed. A link's older write goes with its newer
    /// one, but for what it only stores.
    fn regroup(&mut self) {
        for w in self.writes.values_mut() {
            if let Some(mut next) = w.next.take() {
                if !matches!(&w.taken, Some((older, _)) if older.put.proc == ProcMode::Npp) {
                    w.supersede(&mut next, &self.unanswered);
                }
                w.next = Some(next);
            }
        }
        while let Some(run) = (self.of(true).map(|g| g.write))
            .min_by_key(|w| w.order)
            .map(|w| w.run)
        {
            let alike = || {
                let proc = self.proc(false);
                let of_run = self.of(true).filter(|g| g.write.run == run);
                let of_run = combine_proc(of_run.map(|g| g.write.put.proc));
                of_run == proc && !self.of(false).any(|g| g.write.put.proc == ProcMode::Npp)
                    || combine_proc([proc, of_run].into_iter()) == ProcMode::Npp
            };
            if (self.order(false)).is_some_and(|place| Some(place) < run) && !alike() {
                break;
            }
            for w in self.writes.values_mut() {
                if let Some(next) = w.next.take_if(|next| next.run == run) {
                    w.take(next, &self.unanswered);
                }
            }
        }
    }

    /// The writes the next build of the channel's put is for, or its `second`'s.
    fn of(&self, second: bool) -> impl Iterator<Item = Going<'_>> {
        self.writes.iter().filter_map(move |(&link, w)| {
            let (write, over) = match (second, &w.next, &w.taken) {
                (true, Some(next), _) => (next, BitSet::new()),
                (false, _, Some((write, Taken::Queued))) => (write, BitSet::new()),
                (false, _, Some((write, Taken::Sent(data)))) => {
                    (write, self.written_over(write, data)?)
                }
                _ => return None,
            };
            Some(Going { link, write, over })
        })
    }

    fn going(&self) -> impl Iterator<Item = Going<'_>> {
        self.of(false)
    }

    fn proc(&self, second: bool) -> ProcMode {
        combine_proc(self.of(second).map(|g| g.write.put.proc))
    }

    /// The order a put's DATA goes out in, among all channels' to its server:
    /// what it has processed must have every value written before, so its
    /// newest write's, and what it only stores must be there for what is
    /// processed after, so the oldest's.
    fn order(&self, second: bool) -> Option<u64> {
        let [mut oldest, mut stored, mut newest] = [None; 3];
        let older = |a: Option<u64>, b| Some(a.map_or(b, |a| a.min(b)));
        let proc = combine_proc(self.of(second).map(|g| {
            let since = g.write.since.load(Ordering::Relaxed);
            oldest = older(oldest, since);
            if g.write.put.proc == ProcMode::Npp {
                stored = older(stored, since);
            } else {
                newest = newest.max(Some(g.write.order));
            }
            g.write.put.proc
        }));
        match proc {
            ProcMode::Npp => oldest,
            _ => stored.max(newest),
        }
    }

    fn slot(&self, second: bool) -> Option<&Slot> {
        if second { &self.second } else { &self.put }.as_ref()
    }

    /// The put goes by what it owes now, unless that goes later than what it
    /// began for or its DATA is out: then the order of the op it needs.
    fn renumber(&self, second: bool) -> Option<u64> {
        let slot = self.slot(second)?;
        let order = self.order(second)?;
        let mut out = self.unanswered.iter().filter(|u| u.data.on.is_alive());
        let is_out = out.any(|u| slot.is_of(&u.op));
        if is_out || order > slot.op.owed.order() {
            return Some(order);
        }
        slot.op.owed.renumber(order);
        None
    }

    /// The one owner of when there is a second put: whether that changed.
    fn arrange(&mut self) -> bool {
        if self.second.is_none() {
            return false;
        }
        if self.writes.values().all(|w| w.next.is_none()) {
            self.end_second();
        } else if self.put.is_none() || self.going().next().is_none() {
            self.promote();
        } else {
            return false;
        }
        true
    }

    /// The second put is the channel's put, with what that has left to send.
    fn promote(&mut self) {
        self.end_put();
        for w in self.writes.values_mut() {
            if let Some(next) = w.next.take() {
                w.take(next, &self.unanswered);
            }
        }
        self.put = self.second.take();
        self.renumber(false);
    }

    /// The first is the channel's newest put again, and looks what waits for it.
    fn end_second(&mut self) {
        if let Some(second) = self.second.take() {
            second.end();
            self.tell();
        }
    }

    /// The puts look again.
    fn tell(&self) {
        for slot in self.put.iter().chain(&self.second) {
            slot.op.state.send_modify(|_| {});
        }
    }

    /// A write came: it is newer than what the channel's puts have asked.
    fn newer_waits(&self) {
        for slot in self.put.iter().chain(&self.second) {
            if let Some(asked) = slot.op.owed.asked() {
                let waits = PutState::NewerWaits(asked);
                (slot.op.state).send_if_modified(|s| std::mem::replace(s, waits) != waits);
            }
        }
    }

    fn taken(&self) -> impl Iterator<Item = (LinkSerial, &Write, &Taken)> {
        (self.writes.iter())
            .filter_map(|(link, w)| w.taken.as_ref().map(|(write, taken)| (*link, write, taken)))
    }

    /// The bits of `w`, sent in `data`, that a newer write went out to, if `w`
    /// is to go again: `data`'s op has ended without its reply, and no DATA is
    /// out with a newer write to the rest of it. One of those may be refused,
    /// and then `w` is the newest there.
    fn written_over(&self, w: &Write, data: &Data) -> Option<BitSet> {
        if self.owed(data) {
            return None;
        }
        let intro = &self.target.as_ref()?.intro;
        let over = gone_over(&self.went, w, intro);
        let mut left = w.names(intro);
        over.iter().for_each(|bit| left.clear(bit));
        let to_come = (self.unanswered.iter())
            .flat_map(|u| u.carries.iter().chain(&u.returns))
            .any(|c| c.wrote.order > w.order && meet(&c.bits, &left));
        (!to_come).then_some(over)
    }

    /// The DATA `at` is out no longer, with what is known of what it sent.
    fn retire(&mut self, at: u64, fate: Fate) -> Option<Unanswered> {
        let i = self.unanswered.iter().position(|u| u.data.at == at)?;
        let u = self.unanswered.remove(i);
        if fate == Fate::Unknown {
            for Carried { wrote, .. } in &u.carries {
                let link = self.writes.get(&wrote.link);
                let newest =
                    link.and_then(|w| w.taken.as_ref().map(|(w, _)| w).or(w.next.as_ref()));
                newest.inspect(|w| w.goes_since(wrote));
            }
        }
        if fate != Fate::Refused {
            let stored = fate == Fate::Stored;
            for c in u.carries.iter().chain(&u.returns) {
                for bit in c.bits.iter() {
                    let newest = self.went.entry(bit).or_default();
                    let order = c.wrote.order;
                    if order >= newest.order {
                        let had = order == newest.order && newest.unsure.is_none();
                        let unsure = (!stored && !had).then(|| c.wrote.clone());
                        *newest = Newest { order, unsure };
                    }
                }
            }
        }
        Some(u)
    }

    /// Whether a reply says the server had the newest write that went out to
    /// `bit`.
    fn has_newest(&self, bit: usize) -> bool {
        (self.went.get(&bit)).is_some_and(|newest| newest.unsure.is_none())
    }

    /// Each write lost with its circuit that has no value left to send and asks
    /// for no processing leaves: done, where a reply says the server had the
    /// newer ones.
    fn settle(&mut self) {
        let Some(target) = self.target.clone() else {
            return;
        };
        let over: Vec<_> = (self.going())
            .filter(|g| g.write.put.proc == ProcMode::Npp && !g.over.is_empty())
            .filter(|g| g.write.is_over(&g.over, &target.intro))
            .map(|g| (g.link, g.over.iter().all(|bit| self.has_newest(bit))))
            .collect();
        for (link, stored) in over {
            let result = if stored {
                Ok(())
            } else {
                Err(PvaError::Disconnected)
            };
            self.end_taken(&[link], result);
        }
    }

    /// The next DATA of `op`, if `op` is one of the channel's puts and has a
    /// write to send. It never waits for the reply to another: a server carries
    /// out a circuit's puts in the order it gets them.
    ///
    /// Its INIT asks `if((reqProcess&2) || force) proc = "true"` over what it
    /// sends, a forward asking PP, and `block` if a writer waits for it,
    /// pvxs's `!after_put.empty()` (`pvxs/ioc/pvalink_channel.cpp:222-260`):
    /// for one of those, or for one in a DATA this may end, as far as the
    /// fields they name tell.
    fn next(&self, op: &Arc<ChannelPut>) -> Option<Next<'_>> {
        let second = self.is_second(op);
        if !second && !self.holds(op) {
            return None;
        }
        let mut going: Vec<_> = self.of(second).collect();
        if going.is_empty() {
            return None;
        }
        going.sort_unstable_by_key(|g| g.write.order);
        let waits = |w: &Write| !w.waiters.is_empty();
        let mut next = Next {
            asks: Asked {
                proc: combine_proc(going.iter().map(|g| g.write.put.proc)),
                block: going.iter().any(|g| waits(g.write)),
            },
            going,
            over: Vec::new(),
            live: (self.unanswered.iter())
                .filter(|u| u.data.on.is_alive())
                .collect(),
            went: &self.went,
        };
        if let Some(target) = self.target.as_ref().filter(|_| !next.live.is_empty()) {
            let writes = next.take_over(&target.intro);
            next.asks.block |= (next.over.iter().copied())
                .chain(next.ended(target, &writes))
                .flat_map(|u| self.sent_in(u.data.at))
                .any(|(_, w)| waits(w));
        }
        Some(next)
    }

    /// The writes the DATA `at` is to answer.
    fn sent_in(&self, at: u64) -> impl Iterator<Item = (LinkSerial, &Write)> {
        self.taken()
            .filter(move |(_, _, taken)| taken.sent_in(at))
            .map(|(link, w, _)| (link, w))
    }

    /// `op` ended with no answer, its circuit not lost: a `retry` write it was
    /// to send stays for the put a reconnect starts, any other leaves with
    /// `why`.
    fn unsent(&mut self, op: &Arc<ChannelPut>, why: &PvaError) {
        if self.holds(op) {
            let going: Vec<_> = self.going().map(|g| g.link).collect();
            self.fail(&going, why, |w| !w.put.retry);
        } else if self.is_second(op) {
            self.fail_second(why, |w| !w.put.retry);
        }
    }

    /// `op` was answered with `why` before its DATA: whether a write left with
    /// it. That answers the writes `init` was for; one that became `op`'s to
    /// send since, made then or its own DATA's circuit lost, stays.
    fn refused(&mut self, op: &Arc<ChannelPut>, init: &Init, why: &PvaError) -> bool {
        let is_for = |w: &Write| init.going.contains(&w.order);
        if self.is_second(op) {
            let mut is_due = false;
            for w in self.writes.values_mut() {
                if let Some(next) = w.next.take_if(|next| !is_for(next)) {
                    match &mut w.staged {
                        Some(newer) => newer.supersedes(next, false),
                        None => w.staged = Some(next),
                    }
                    is_due = true;
                }
            }
            if is_due {
                self.falls_due();
            }
            return self.fail_second(why, |_| true);
        }
        let going = self.going().filter(|g| is_for(g.write));
        let links: Vec<_> = going.map(|g| g.link).collect();
        self.holds(op) && self.fail(&links, why, |_| true)
    }

    /// As [`Self::fail`], the second put, whose writes that stay go with the
    /// first's.
    fn fail_second(&mut self, why: &PvaError, over: impl Fn(&Write) -> bool) -> bool {
        let mut left = false;
        for w in self.writes.values_mut() {
            match w.next.take() {
                Some(mut write) if over(&write) => {
                    write.end(&Err(retell(why)), &self.after);
                    left = true;
                }
                Some(mut write) => {
                    write.waiters.clear();
                    w.take(write, &self.unanswered);
                }
                None => {}
            }
        }
        self.writes.retain(|_, w| !w.is_empty());
        self.end_second();
        left
    }

    /// A put failed with `why` before it sent the writes of `links`: those
    /// `over` picks leave with it, and nobody waits for the others any more.
    fn fail(
        &mut self,
        links: &[LinkSerial],
        why: &PvaError,
        over: impl Fn(&Write) -> bool,
    ) -> bool {
        let mut left = false;
        for link in links {
            let Some(w) = self.writes.get_mut(link) else {
                continue;
            };
            if let Some((mut write, _)) = w.taken.take_if(|(w, _)| over(w)) {
                write.end(&Err(retell(why)), &self.after);
                left = true;
            } else if let Some((write, _)) = &mut w.taken {
                write.waiters.clear();
            }
        }
        self.writes.retain(|_, w| !w.is_empty());
        left
    }

    /// The build of `op`'s attempt whose INIT asked `asked`, on `put`, if its
    /// put still asks that: `linkBuildPut` assigning every write that goes
    /// out into the `GetOPut` readback (`_doGet`, `src/clientget.cpp:678-692`;
    /// `pvxs/ioc/pvalink_channel.cpp:127-184`), whose union keeps its
    /// selection. The readback's own leaves are not sent, as pvput's are not
    /// (`tools/put.cpp:124-125`): pvxs's link sends them, its TODO, and so
    /// writes a value older than the DATA over another put's. Only a forward's,
    /// which writes no field and has a group process the ones it marks, and
    /// [`TargetType::put_values`] go back. The DATA is queued under this lock,
    /// so the channel's DATAs reach the wire in build order.
    ///
    /// Each write is converted alone, and one whose own value the target
    /// cannot take leaves with its own error: what goes out, what that
    /// ends and what it asks are the rest's. A DATA that does not encode
    /// ends every write new in it with the error, as they would fail each
    /// later DATA too. A build that leaves none to send ends the put. pvxs's
    /// builder throwing for one link has used up every link's `put_queue`.
    fn build<P: PutWire>(
        &mut self,
        op: &Arc<ChannelPut>,
        asked: Asked,
        mut put: P,
        pv_name: &str,
    ) -> Build<P::Sent, P::Claim> {
        let target = self.number_by(put.intro());
        let Some(mut next) = self.next(op) else {
            return Build::Ended;
        };
        let waited = next.asks.block;
        let filled = loop {
            match next.fill(&target, &mut put) {
                Ok(filled) => break filled,
                Err(unput) => self.end_unput(unput, pv_name),
            }
            // [`Connection::left`] sees to it.
            if self.renumber(false).is_some() {
                return Build::Ended;
            }
            next = match self.next(op) {
                Some(next) => next,
                None => {
                    self.end_put();
                    return Build::Ended;
                }
            };
        };
        let older = self.reads_older(&filled.read, &target.intro, &put);
        // A `block` whose writer has its answer meanwhile goes out as pvxs's
        // does; one of a write that did not convert is asked for nothing.
        if next.asks.proc != asked.proc
            || next.asks.block != asked.block && (next.asks.block || waited)
            || older
        {
            if let Some(slot) = self.put.as_mut().filter(|_| older) {
                slot.is_closed = true;
            }
            return Build::Asked(put.again(&op.owed));
        }
        let going: Vec<LinkSerial> = next.links().collect();
        let ending: Vec<Data> = (next.over.iter().copied())
            .chain(next.ended(&target, &filled.writes))
            .map(|u| u.data.clone())
            .collect();
        let left = (ending.iter()).flat_map(|data| self.sent_in(data.at));
        let links: Vec<LinkSerial> = (going.iter().copied())
            .chain(left.map(|(link, _)| link))
            .collect();
        let processes = next.processes(&target, &filled.writes);
        // What it asks to have processed goes, but no reply will tell of a value
        // of its own.
        let untold: Vec<LinkSerial> = (next.going.iter())
            .filter(|g| {
                let has = |bit| filled.writes.get(bit) || self.has_newest(bit);
                !g.over.iter().all(has)
            })
            .map(|g| g.link)
            .collect();
        let data = Data {
            on: put.life(),
            at: self.built + 1,
        };
        let ops: Vec<OpLife> = ending.iter().map(|data| data.on.clone()).collect();
        match put.send(&filled.marks, &ops) {
            Ok((reply, sent)) => {
                self.built = data.at;
                self.end_unput(filled.unput, pv_name);
                for link in links {
                    if let Some((write, taken)) =
                        self.writes.get_mut(&link).and_then(|w| w.taken.as_mut())
                    {
                        *taken = Taken::Sent(data.clone());
                        if untold.contains(&link) {
                            write.end(&Err(PvaError::Disconnected), &self.after);
                        }
                    }
                }
                self.unanswered.push(Unanswered {
                    data: data.clone(),
                    op: op.clone(),
                    reply,
                    carries: filled.carries,
                    returns: filled.returns,
                    sends: filled.marks,
                    processes,
                    proc: asked.proc,
                    block: asked.block,
                });
                for ended in &ending {
                    self.retire(ended.at, Fate::Unknown);
                }
                self.settle();
                Build::Sent(sent, data)
            }
            Err(e) if is_disconnect(&e) => Build::Unsent(e),
            Err(e) => {
                put_error(pv_name, &e);
                self.end_taken(&going, Err(e));
                self.end_put();
                Build::Ended
            }
        }
    }

    /// The target of type `intro`, by whose bits the outbox keeps what it
    /// knows of the DATAs out and answered from now on.
    fn number_by(&mut self, intro: &Arc<FieldDesc>) -> Arc<TargetType> {
        if let Some(kept) = &self.target
            && *kept.intro == **intro
        {
            return kept.clone();
        }
        let target = Arc::new(TargetType::new(intro.clone()));
        let Some(was) = self.target.replace(target.clone()) else {
            return target;
        };
        let mut stood = Member::all(&was.intro);
        stood.append(&mut self.lacks);
        let has: HashMap<_, _> = Member::all(intro).into_iter().zip(0..).collect();
        let mut number = |bit: usize| {
            let member = &stood[bit];
            has.get(member).copied().unwrap_or_else(|| {
                let known = self.lacks.iter().position(|lacked| lacked == member);
                intro.total_bits()
                    + known.unwrap_or_else(|| {
                        self.lacks.push(member.clone());
                        self.lacks.len() - 1
                    })
            })
        };
        self.went = (std::mem::take(&mut self.went).into_iter())
            .map(|(bit, newest)| (number(bit), newest))
            .collect();
        let mut renumber = |bits: &mut BitSet| {
            for bit in std::mem::take(bits).iter() {
                bits.set(number(bit));
            }
        };
        let puts = self.put.iter_mut().chain(&mut self.second);
        let answered = puts.flat_map(|slot| &mut slot.answered);
        let mut carried: Vec<_> = answered.map(|a| &mut a.carried).collect();
        for u in &mut self.unanswered {
            renumber(&mut u.sends);
            renumber(&mut u.processes);
            carried.extend(u.carries.iter_mut().chain(&mut u.returns));
        }
        for c in carried {
            renumber(&mut c.bits);
            renumber(&mut c.stored);
        }
        // A newer write may have had all of one to a member it has again.
        self.settle();
        target
    }

    /// Whether `put`'s readback, of type `intro`, may be older than a write to
    /// what of it goes back, `read`: it has another value there than the newest
    /// a reply told of since it was asked for, or, as a refused one may be
    /// stored or not, than that or the newest accepted one. That may as well be
    /// what the target made of that value: no reply says so.
    fn reads_older(&self, read: &BitSet, intro: &FieldDesc, put: &impl PutWire) -> bool {
        let mut answered: Vec<_> = (self.put.iter()).flat_map(|slot| &slot.answered).collect();
        answered.sort_unstable_by_key(|a| std::cmp::Reverse(a.carried.wrote.order));
        let mut read = read.clone();
        answered.iter().any(|Answered { carried, refused }| {
            let mut newest = BitSet::new();
            for bit in (carried.unsure().iter()).filter(|&bit| read.get(bit)) {
                newest.set(bit);
            }
            if !refused {
                newest.iter().for_each(|bit| read.clear(bit));
            }
            let mut holds = true;
            if !newest.is_empty() {
                carried.each(intro, &newest, &mut |target, leaf| {
                    holds &= put.holds(target, leaf);
                });
            }
            !holds
        })
    }

    /// The writes `unput` names leave with their own results.
    fn end_unput(&mut self, unput: Vec<Unput>, pv_name: &str) {
        for (order, end) in unput {
            if let Err(why) = &end {
                put_error(pv_name, why);
            }
            let link = (self.taken()).find_map(|(link, w, _)| (w.order == order).then_some(link));
            self.end_taken(link.as_slice(), end);
        }
    }

    /// The writes a put took of `links` leave with `result`.
    fn end_taken(&mut self, links: &[LinkSerial], result: PvaResult<()>) {
        for link in links {
            if let Some((mut write, _)) = self.writes.get_mut(link).and_then(|w| w.taken.take()) {
                write.end(&result, &self.after);
            }
        }
        self.writes.retain(|_, w| !w.is_empty());
    }

    /// The one way a reply is told: every one that has come. A circuit's reader
    /// delivers them in the order they came, and the last look finds none, so
    /// whoever acts on one, an INIT's or a readback's too, does so after every
    /// reply before it was told here.
    fn take_in(&mut self) {
        while let Some((at, answered)) = self.come() {
            self.answered(at, answered);
        }
    }

    fn come(&mut self) -> Option<(u64, PutAnswered)> {
        (self.unanswered.iter_mut()).find_map(|u| match u.reply.poll(None) {
            Poll::Ready(answered) => Some((u.data.at, answered?)),
            Poll::Pending => None,
        })
    }

    /// The reply to the DATA `at` completes every write in it.
    fn answered(&mut self, at: u64, (reply, after): PutAnswered) {
        let fate = match reply {
            Ok(()) => Fate::Stored,
            Err(PutAnswer::Refused(_)) => Fate::Refused,
            Err(PutAnswer::Unreadable(_)) => Fate::Unknown,
        };
        let Some(done) = self.retire(at, fate) else {
            return;
        };
        self.after = std::mem::take(&mut self.after).later(after.clone());
        let result = reply.as_ref().copied().map_err(PutAnswer::error);
        // The next binding may be to another server, or a restarted one.
        if result.is_ok() && done.data.on.is_alive() {
            (self.unanswered.iter_mut()).for_each(|u| u.stored_in(&done));
        }
        let refused = result.is_err();
        let answered = |carried| Answered { carried, refused };
        if let Some(slot) = &mut self.second {
            let carried = done.carries.iter().chain(&done.returns).cloned();
            slot.answered.extend(carried.map(answered));
        }
        if let Some(slot) = &mut self.put {
            let carried = done.carries.into_iter().chain(done.returns);
            slot.answered.extend(carried.map(answered));
        }
        let mut ended = false;
        for w in self.writes.values_mut() {
            if let Some((mut write, _)) = w.taken.take_if(|(_, t)| t.sent_in(at)) {
                write.end(&result, &self.after);
                ended = true;
            }
        }
        self.writes.retain(|_, w| !w.is_empty());
        let _ = done.op.answer.set(Answer {
            reply,
            ended,
            after,
        });
        self.settle();
    }

    /// Whether the put has anything left to send or to hear back.
    fn owes(&self) -> bool {
        self.writes.values().any(|w| w.taken.is_some())
    }

    /// Whether `data`'s reply is still to come: no DATA replaced it.
    fn owed(&self, data: &Data) -> bool {
        self.unanswered.iter().any(|u| u.data.at == data.at)
    }

    /// Take the channel's put out of its slot: the one place a put ends, so
    /// it ends once.
    fn end_put(&mut self) -> Option<Slot> {
        let slot = self.put.take()?;
        slot.end();
        Some(slot)
    }

    fn holds(&self, op: &Arc<ChannelPut>) -> bool {
        self.put.as_ref().is_some_and(|slot| slot.is_of(op))
    }

    fn is_second(&self, op: &Arc<ChannelPut>) -> bool {
        self.second.as_ref().is_some_and(|slot| slot.is_of(op))
    }

    /// The monitor saw the channel's connection lost: the one transition
    /// that keeps its put. A `retry` link's writes stay, a forward that has
    /// gone out until its op ends ([`Connection::lost`]), and a put owing one
    /// goes out again on the next circuit; any other
    /// write is dropped, its writer's wait with it, and [`Connection::left`]
    /// ends a put left owing nothing, pvxs's `onDisconnect` and
    /// `op_put.reset()`
    /// (`pvxs/ioc/pvalink_link.cpp:75-81`, `pvalink_channel.cpp:368`). pvxs
    /// drops a retry link's too, its TODO at `pvalink_link.cpp:78`; we keep
    /// it, as `retry` is documented to (`pvalink.rst:99-100`).
    fn lose_put(&mut self, pv_name: &str) {
        self.drop_writes(pv_name, |w, _| !w.put.retry);
        self.regroup();
        if self.owes() {
            self.tell();
        }
    }

    /// The staged and the taken writes `over` picks are lost with the
    /// connection, their writers' waits with them. One [`put_error`] line
    /// tells of them, where pvxs says nothing: a write once taken raises no
    /// alarm in its record.
    fn drop_writes(&mut self, pv_name: &str, over: impl Fn(&Write, Option<&Taken>) -> bool) {
        let mut lost = false;
        self.writes.retain(|_, w| {
            lost |= w.staged.take_if(|w| over(w, None)).is_some();
            lost |= w.taken.take_if(|(w, taken)| over(w, Some(taken))).is_some();
            lost |= w.next.take_if(|w| over(w, None)).is_some();
            !w.is_empty()
        });
        if lost {
            put_error(pv_name, &PvaError::Disconnected);
        }
    }

    /// `link` left the channel, pvxs's `~pvaLink` erasing it from `links`
    /// (`pvxs/ioc/pvalink_link.cpp:27-35`): no build finds its writes.
    fn detach(&mut self, link: LinkSerial) {
        self.writes.remove(&link);
    }

    /// The channel closed, pvxs's `~pvaLinkChannel`: its writes go nowhere
    /// and its put ends. A DATA left here would keep its op live
    /// ([`Self::owed`]).
    fn close(&mut self) {
        self.writes.clear();
        self.unanswered.clear();
        self.end_put();
        self.arrange();
    }
}

/// A target's type and what its puts need to know of it.
struct TargetType {
    intro: Arc<FieldDesc>,
    /// The bits of each record in it and those of its `value`, the target's
    /// own first. A forward needs none.
    records: OnceLock<Vec<(Range<usize>, Range<usize>)>>,
}

impl TargetType {
    fn new(intro: Arc<FieldDesc>) -> Self {
        Self {
            intro,
            records: OnceLock::new(),
        }
    }

    /// The `value` each record of a target puts when a DATA marks `marks`.
    /// pvxs's QSRV up to 1.5.3 stores it whatever is marked, so a DATA without
    /// it would store a default: a single record's always (`onPut`,
    /// `pvxs/ioc/singlesource.cpp`), a group member's once anything of the
    /// member is (`putGroupField`, `pvxs/ioc/groupsource.cpp`). Ours stores a
    /// single scalar's so.
    fn put_values(&self, marks: &BitSet) -> BitSet {
        let mut out = BitSet::new();
        (self.records().iter())
            .filter(|(record, _)| record.start == 0 || marks.any_in(record.clone()))
            .flat_map(|(_, value)| value.clone())
            .for_each(|bit| out.set(bit));
        out
    }

    fn records(&self) -> &[(Range<usize>, Range<usize>)] {
        fn walk(desc: &FieldDesc, at: usize, out: &mut Vec<(Range<usize>, Range<usize>)>) {
            let FieldDesc::Structure { fields, .. } = desc else {
                return;
            };
            if is_record(desc, at != 0)
                && let Some(Place { bits, .. }) = Place::of(desc, "")
            {
                out.push((at..at + desc.total_bits(), at + bits.start..at + bits.end));
            }
            let mut child = at + 1;
            for (_, desc) in fields {
                walk(desc, child, out);
                child += desc.total_bits();
            }
        }
        self.records.get_or_init(|| {
            let mut records = Vec::new();
            walk(&self.intro, 0, &mut records);
            records
        })
    }
}

/// What a bit stands for in every type a target may have, by the names on the
/// way to it.
#[derive(Clone, PartialEq, Eq, Hash)]
enum Member {
    Structure(Vec<String>),
    /// By the fewest names a link may give it ([`typed_put_target`]): an
    /// NTEnum has its value at others than an NTScalar.
    Value(Vec<String>),
}

impl Member {
    /// Those of a target of type `intro`, by bit.
    fn all(intro: &FieldDesc) -> Vec<Self> {
        fn walk(desc: &FieldDesc, path: Vec<String>, value: Vec<String>, out: &mut Vec<Member>) {
            let FieldDesc::Structure { struct_id, fields } = desc else {
                return out.push(Member::Value(value));
            };
            out.push(Member::Structure(path.clone()));
            for (name, member) in fields {
                let mut at = path.clone();
                at.push(name.clone());
                let value = match &**name {
                    "value" => value.clone(),
                    "index" if struct_id == "enum_t" => value.clone(),
                    _ => at.clone(),
                };
                walk(member, at, value, out);
            }
        }
        let mut members = Vec::new();
        walk(intro, Vec::new(), Vec::new(), &mut members);
        members
    }
}

/// Whether `desc` is a record as QSRV serves it (`pvxs/src/nt.cpp:37-150`).
/// A group may map more fields into a record's structure `in_group`, and may
/// give an NT `+id` to itself, which has a `record`, or to a structure of
/// other records' fields, which lacks some of these.
fn is_record(desc: &FieldDesc, in_group: bool) -> bool {
    let FieldDesc::Structure { struct_id, fields } = desc else {
        return false;
    };
    let nt = (struct_id.strip_prefix("epics:nt/")).and_then(|id| id.split_once(':'));
    let typed = match nt {
        Some(("NTScalar" | "NTScalarArray", _)) => "display.units",
        Some(("NTEnum", _)) => "value.index",
        _ => return false,
    };
    let has = |path| desc.bit_for_path(path).is_some();
    let own = |name: &str| {
        [
            "value",
            "alarm",
            "timeStamp",
            "display",
            "control",
            "valueAlarm",
        ]
        .contains(&name)
    };
    has("value")
        && has("alarm")
        && has("timeStamp")
        && has("display.description")
        && has(typed)
        && (in_group || fields.iter().all(|(name, _)| own(name)))
}

/// Mark every member of each structure of `desc`, at bit `at`, whose own bit
/// marks them all.
fn mark_members(desc: &FieldDesc, at: usize, marks: &mut BitSet) {
    let FieldDesc::Structure { fields, .. } = desc else {
        return;
    };
    if marks.get(at) {
        (at..at + desc.total_bits()).for_each(|bit| marks.set(bit));
        return;
    }
    let mut child = at + 1;
    for (_, desc) in fields {
        mark_members(desc, child, marks);
        child += desc.total_bits();
    }
}

/// A write to assign, but for `over` of it.
struct Assign<'a> {
    wrote: &'a Arc<Wrote>,
    at: Place<'a>,
    over: BitSet,
}

impl<'a> Assign<'a> {
    fn of(wrote: &'a Arc<Wrote>, over: BitSet, intro: &'a FieldDesc) -> Option<Self> {
        let at = wrote.place(intro)?;
        Some(Self { wrote, at, over })
    }
}

/// Assign `going` to `put`, in write order: the values, each bit the newest's,
/// the bits they assigned, and the writes without one, but for one whose field
/// a newer one took.
fn assign_writes(
    going: &[Assign<'_>],
    put: &mut impl PutWire,
) -> (Vec<Carried>, BitSet, Vec<Unput>) {
    let mut carries: Vec<Carried> = Vec::new();
    let mut unput: Vec<(usize, Unput)> = Vec::new();
    for Assign { wrote, at, over } in going {
        match wrote.assign(at, over, put) {
            Some(Ok(bits)) if !bits.is_empty() => {
                unput.retain(|(bit, _)| *bit != at.bits.start);
                carries.push(Carried::new(Arc::clone(wrote), bits));
            }
            Some(Ok(_)) => {}
            Some(Err(e)) => unput.push((at.bits.start, (wrote.order, Err(e)))),
            None => unput.push((at.bits.start, (wrote.order, Ok(())))),
        }
    }
    let mut writes = BitSet::new();
    carries.reverse();
    carries.retain_mut(|c| {
        let any = c.keep(|bit| !writes.get(bit));
        writes.union_with(&c.bits);
        any
    });
    let unput = unput.into_iter().map(|(_, unput)| unput).collect();
    (carries, writes, unput)
}

struct Slot {
    /// No newer write joins it: it asked again for an older readback, or began
    /// behind such a one.
    is_closed: bool,
    op: Arc<ChannelPut>,
    /// What the DATAs answered since `op` asked for its readback had
    /// written, which that may be older than.
    answered: Vec<Answered>,
}

impl Slot {
    fn is_of(&self, op: &Arc<ChannelPut>) -> bool {
        Arc::ptr_eq(&self.op, op)
    }

    fn end(&self) {
        self.op.owed.end();
        self.op.state.send_replace(PutState::Ended);
    }
}

struct Answered {
    carried: Carried,
    /// The server may have stored some of it.
    refused: bool,
}

/// What [`Outbox::build`] did with an attempt.
enum Build<S, C> {
    /// Its DATA is queued.
    Sent(S, Data),
    /// Its put is to ask again, on the op claimed here: its INIT does not ask
    /// what it now needs, or its readback may be older than a write answered
    /// since ([`Outbox::reads_older`]).
    Asked(C),
    /// Its put has ended, or has no write to send ([`Connection::left`]): the
    /// build itself ends one none of whose writes converted or whose DATA does
    /// not encode.
    Ended,
    /// The circuit was lost before the DATA went out: its writes stay.
    Unsent(PvaError),
}

/// What one attempt of [`send_put`] did.
enum Attempt<S> {
    Sent(S, Data),
    Unsent(PvaError),
    Refused(PutAnswer, Init),
}

/// A put's end by its own result, never a lost circuit, after which
/// [`send_put`] sends it again.
enum Landing<'a> {
    /// It failed before it sent a DATA, and no server answered it.
    Unsent(PvaError),
    /// Its INIT was answered so.
    Refused(PutAnswer, Init),
    /// The server's reply to its DATA.
    Answered(&'a Answer),
}

/// How a sent DATA ended.
enum Replied {
    /// By its reply, which [`ChannelPut::answer`] has.
    Answered,
    /// Its op ended without one.
    Lost,
    /// Its put is no longer the channel's, and another DATA replaced it or
    /// the channel closed.
    Replaced,
}

struct Answer {
    reply: Result<(), PutAnswer>,
    /// It ended a write.
    ended: bool,
    after: FencePoint,
}

/// One channel put.
struct ChannelPut {
    state: watch::Sender<PutState>,
    /// The reply to its DATA, once told ([`Outbox::take_in`]).
    answer: OnceLock<Answer>,
    /// Its place at the server among the other channels' puts.
    owed: OwedPut,
}

#[derive(Clone, Copy, Default, PartialEq)]
enum PutState {
    #[default]
    Sending,
    /// A newer write waits for the answer to its request of then.
    NewerWaits(task::Instant),
    /// No longer the channel's: replaced, done, or cancelled by a lost
    /// connection, a leaving link, its channel or its sender dropping.
    Ended,
}

/// `e` again for another waiter: its variant and text.
fn retell(e: &PvaError) -> PvaError {
    match e {
        PvaError::Io(io) => PvaError::Io(std::io::Error::new(io.kind(), io.to_string())),
        PvaError::Timeout => PvaError::Timeout,
        PvaError::Interrupted => PvaError::Interrupted,
        PvaError::ChannelNotFound(s) => PvaError::ChannelNotFound(s.clone()),
        PvaError::Protocol(s) => PvaError::Protocol(s.clone()),
        PvaError::ResourceExhausted(s) => PvaError::ResourceExhausted(s.clone()),
        PvaError::ConnectionRefused => PvaError::ConnectionRefused,
        PvaError::InvalidValue(s) => PvaError::InvalidValue(s.clone()),
        PvaError::Decode(s) => PvaError::Decode(s.clone()),
        PvaError::Disconnected => PvaError::Disconnected,
        PvaError::RemoteError(status) => PvaError::RemoteError(status.clone()),
        PvaError::Finished => PvaError::Finished,
        PvaError::Connected => PvaError::Connected,
    }
}

/// The channel's put to send and the second, each if it is a new one.
pub(crate) type Sendings = [Option<Sending>; 2];

/// A put to send, taken under the lock that started it. Never dropped under
/// that lock, which its drop takes.
pub(crate) struct Sending {
    channel: Arc<Connection>,
    op: Arc<ChannelPut>,
}

impl Drop for Sending {
    /// A put dropped before its result is cancelled, as dropping pvxs's op.
    fn drop(&mut self) {
        let mut out = self.channel.outbox.lock();
        out.unsent(&self.op, &PvaError::Disconnected);
        if out.holds(&self.op) {
            out.end_put();
        }
    }
}

/// Send the channel's put, its attempts until one ends otherwise than by a
/// lost circuit, which pvxs answers by re-pending its auto-exec op from
/// every state but Connecting and Done (`src/clientget.cpp:126,380-395`).
/// An attempt after a lost circuit yields first, so a circuit that fails at
/// once cannot keep the put from seeing its end.
///
/// No deadline: the put lasts until its result, the put replacing it, or a
/// disconnect that keeps nothing of it, as pvxs's.
async fn send_put<C: PutClient>(
    client: &C,
    pv_name: &str,
    sending: Sending,
    mut claimed: Option<C::Claim>,
) {
    let landing = loop {
        // The replacing put, or a disconnect that keeps nothing of it, drops
        // the attempt, which destroys its op on the wire.
        let attempt = tokio::select! {
            biased;
            () = ended(client, pv_name, &sending) => return,
            attempt = put_once(client, pv_name, &sending, &mut claimed) => attempt,
        };
        match attempt {
            Attempt::Unsent(PvaError::Disconnected) => {}
            Attempt::Unsent(e) => break Landing::Unsent(e),
            Attempt::Refused(answer, init) => break Landing::Refused(answer, init),
            // Its reply answers writes whatever ended the put since, and
            // tells whether the server is done with its values, so the op
            // lives until it or until another DATA replaces its own. pvxs's
            // replacing put cancels the op at once (`:267`).
            Attempt::Sent(sent, data) => match reply(&sending, sent, &data).await {
                Replied::Answered => {
                    let answer = sending.op.answer.get();
                    break Landing::Answered(answer.expect("its DATA was answered"));
                }
                Replied::Lost => {
                    spawn_nexts(client, pv_name, sending.channel.lost(&data, pv_name));
                }
                Replied::Replaced => return,
            },
        }
        task::yield_now().await;
    };
    let next = sending.channel.land(&sending.op, landing, pv_name);
    spawn_nexts(client, pv_name, next);
}

/// The put's end, which it brings about itself when the server owes its request
/// an answer for longer than an op may take and a newer write waits for that.
async fn ended(client: &impl PutClient, pv_name: &str, sending: &Sending) {
    let mut state = sending.op.state.subscribe();
    loop {
        let now = *state.borrow_and_update();
        match now {
            PutState::Ended => return,
            PutState::NewerWaits(asked) => {
                let until = OwedPut::held_until(asked, client.timeout());
                if task::timeout_at(until, state.changed()).await.is_ok() {
                    continue;
                }
                let anew = sending.channel.overdue(&sending.op, asked);
                spawn_nexts(client, pv_name, [anew]);
            }
            PutState::Sending => {}
        }
        let _ = state.changed().await;
    }
}

fn spawn_nexts<const N: usize>(client: &impl PutClient, pv_name: &str, next: [Option<Sending>; N]) {
    for next in next.into_iter().flatten() {
        client.spawn_next(pv_name, next);
    }
}

/// Waits for the end of `data`, whose op lasts as long as this. Its put's own
/// result comes behind the monitor frames read before the reply.
async fn reply<S: PutWait>(sending: &Sending, mut sent: S, data: &Data) -> Replied {
    let outbox = &sending.channel.outbox;
    let replied = {
        let mut waits = std::pin::pin!(sent.waits());
        loop {
            let changes = outbox.changes();
            tokio::select! {
                biased;
                replied = poll_fn(|cx| outbox.poll_reply(&sending.op, data, cx)) => break replied,
                () = changes => {}
                never = &mut waits => match never {},
            }
        }
    };
    if let Some(Answer { reply, after, .. }) = sending.op.answer.get() {
        if let Err(PutAnswer::Unreadable(why)) = reply {
            sent.fault(why);
        }
        after.clone().reached().await;
    }
    replied
}

/// One attempt of [`send_put`]: pvxs's op, its INIT asking what its put
/// asks, built by [`Outbox::build`]. A put with no write to send makes no
/// attempt until its state or the outbox changes: the op whose DATA lost its
/// circuit wakes it ([`Connection::lost`]).
async fn put_once<C: PutClient>(
    client: &C,
    pv_name: &str,
    sending: &Sending,
    claimed: &mut Option<C::Claim>,
) -> Attempt<<C::Op as PutWire>::Sent> {
    let mut state = sending.op.state.subscribe();
    let outbox = &sending.channel.outbox;
    loop {
        state.borrow_and_update();
        let changes = outbox.changes();
        let init = outbox.lock().next(&sending.op).map(Next::init);
        let Some(init) = init else {
            // Its place would hold the circuit's other puts back.
            *claimed = None;
            // An end resolves `ended`.
            tokio::select! {
                _ = state.changed() => {}
                () = changes => {}
            }
            continue;
        };
        let reads = || sending.channel.reads(&sending.op);
        let began = client.begin(pv_name, init.asks, &sending.op.owed, claimed.take(), reads);
        let mut put = match began.await {
            Ok(put) => put,
            Err(PutEnd::Answered(answer)) => return Attempt::Refused(answer, init),
            Err(PutEnd::NoReply(e)) => return Attempt::Unsent(e),
        };
        let built = loop {
            let changes = outbox.changes();
            let until;
            (put, until) = match (sending.channel).build(&sending.op, init.asks, put, pv_name) {
                Ok((built, next)) => {
                    spawn_nexts(client, pv_name, next);
                    break built;
                }
                Err(waits) => waits,
            };
            let _ = task::timeout_at(until, changes).await;
        };
        match built {
            Build::Sent(sent, data) => return Attempt::Sent(sent, data),
            Build::Asked(again) => *claimed = Some(again),
            Build::Ended => {}
            Build::Unsent(e) => return Attempt::Unsent(e),
        }
    }
}

/// pvxs's errlog line for a failed put (`pvxs/ioc/pvalink_channel.cpp:192-193`).
fn put_error(pv_name: &str, e: &PvaError) {
    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
        "{pv_name} PVA link put ERROR: {}\n",
        put_what(e)
    ));
}

/// pvxs's `e.what()` for a failed put: a server's refusal is its message
/// alone (`RemoteError(msg)`, `src/client.cpp:83-85`).
fn put_what(e: &PvaError) -> Cow<'_, str> {
    match e {
        PvaError::RemoteError(status) => Cow::Borrowed(status.message().unwrap_or_default()),
        e => Cow::Owned(e.to_string()),
    }
}

/// Send the channel's puts on `reactor`, every put the same way: it is the
/// channel's, as pvxs's `op_put`, and no writer's future carries it.
fn spawn_put(
    reactor: &epics_base_rs::runtime::task::Reactor,
    client: &PvaClient,
    pv_name: &str,
    sendings: Sendings,
) {
    for sending in sendings.into_iter().flatten() {
        reactor.spawn(put_task(client, pv_name, sending));
    }
}

/// The task of [`spawn_put`], its op claimed when this returns: the puts of a
/// circuit's channels reach the server in the order they are started in.
fn put_task(
    client: &PvaClient,
    pv_name: &str,
    sending: Sending,
) -> impl Future<Output = ()> + Send + 'static {
    let claimed = client.pvput_claim(pv_name, &sending.op.owed);
    let (client, pv_name) = (client.clone(), pv_name.to_owned());
    async move { send_put(&client, &pv_name, sending, claimed).await }
}

/// The channel's monitor saw `value`: the first since it was down connects
/// the channel and sends what a disconnect kept ([`Connection::resend`]).
/// Value and connection change in one hold of `latest`, as under the lock of
/// pvxs's channel (`pvxs/ioc/pvalink_channel.cpp:325-357`).
fn inp_connect(
    channel: &Arc<Connection>,
    latest: &Mutex<Option<Arc<PvField>>>,
    value: PvField,
    reactor: &epics_base_rs::runtime::task::Reactor,
    client: &PvaClient,
    pv_name: &str,
) {
    let kept = {
        let mut latest = latest.lock();
        *latest = Some(Arc::new(value));
        channel.connect()
    };
    spawn_put(reactor, client, pv_name, kept);
}

/// Drops the writes taken for a channel that then loses its server before a
/// value comes, for as long as its monitor runs.
async fn inp_lose_early(
    connected: &Arc<Connection>,
    reactor: &epics_base_rs::runtime::task::Reactor,
    client: &PvaClient,
    pv_name: &str,
) -> std::convert::Infallible {
    let Ok(channel) = client.channel(pv_name).await else {
        // The monitor ends with the same error.
        match std::future::pending::<std::convert::Infallible>().await {}
    };
    let lost = || {
        let next = connected.lose_early(pv_name, || channel.is_found());
        spawn_put(reactor, client, pv_name, next);
    };
    channel.watch_lost(lost).await
}

/// Take an INP link from connected to disconnected: stamp the
/// disconnect time and enqueue the payload-less scan trigger that makes
/// CP / passive-CPP targets process and expose LINK_ALARM/INVALID.
///
/// **The single owner of that transition**, called from the two places
/// that can observe it — the monitor's `Disconnected`/`Finished` event and
/// the subscription future returning — so neither can implement half of it.
/// Idempotent by construction: the [`Connection::down`] gate means the
/// second observer of one outage is a no-op, and a subscription that never
/// delivered an event synthesizes no scan at all. The gate is ours, not
/// pvxs parity: pvxs has
/// one observer, so its `catch(client::Disconnect&)` arm clears `connected`
/// and runs every link's `onDisconnect()` unconditionally
/// (`pvxs/ioc/pvalink_channel.cpp:360-373`, `pvxs/ioc/pvalink_link.cpp:75-81`); its
/// `if(!connected)` at `pvalink_channel.cpp:342` is the value-update path's
/// reconnect arm, not a disconnect gate. `onDisconnect` drops a `retry`
/// link's writes too; ours keeps them, see [`Outbox::lose_put`].
fn inp_disconnect_scan(
    connected: &Arc<Connection>,
    reactor: &epics_base_rs::runtime::task::Reactor,
    client: &PvaClient,
    pv_name: &str,
    snaps: &Mutex<Snaps>,
    scans: &Arc<CallbackCell<OwedScans>>,
) {
    let Some(next) = connected.down(pv_name) else {
        return;
    };
    spawn_put(reactor, client, pv_name, next);
    // pvxs `snap_time = e.time` (`pvxs/ioc/pvalink_channel.cpp:372`). We have
    // no client-supplied exception time, so the observation moment (now) is
    // the closest analogue.
    if let Ok(dur) = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        snaps
            .lock()
            .disconnect((dur.as_secs() as i64, dur.subsec_nanos() as i32));
    }
    // CP / passive-CPP targets process the disconnect and raise
    // LINK_ALARM/INVALID though no value follows it.
    owe_scan(scans);
}

/// pvxs `pvaLink`'s `snap_severity` / `snap_message` / `snap_time` /
/// `snap_tag` (`pvxs/ioc/pvalink.h:248-251`), which the alarm and timestamp
/// getters report: a value read latches them (`pvalink_lset.cpp:396-422`)
/// and a disconnect sets every link's time (`pvalink_channel.cpp:370-373`).
///
/// Keyed by the selected field root (`""` = top level) because one shared
/// `PvaLink` serves sibling DB links that differ in `.field` (the registry
/// keys on `(pv, pipeline, Q)`, not field), and pvxs reads the snapshot at
/// `root[fieldName]`. A field with no entry holds pvxs's initial snapshot,
/// `INVALID_ALARM` and blank, with the last disconnect's time.
#[derive(Default)]
struct Snaps {
    fields: HashMap<String, Snap>,
    disconnected_at: Option<(i64, i32)>,
}

struct Snap {
    severity: i32,
    message: Arc<str>,
    time: (i64, i32),
    tag: u64,
}

/// pvxs's initial `snap_time = {}`, the EPICS epoch, as `(seconds past the
/// POSIX epoch, nanoseconds)`.
pub(crate) const NO_TIME: (i64, i32) = (
    epics_base_rs::runtime::general_time::EPICS_EPOCH_UNIX_SECS as i64,
    0,
);

impl Snaps {
    fn alarm(&self, field: &str) -> (i32, Arc<str>) {
        // pvxs initial `snap_severity` (`pvxs/ioc/pvalink.h:250`).
        const INVALID_ALARM: i32 = 3;
        self.fields.get(field).map_or_else(
            || (INVALID_ALARM, no_text()),
            |snap| (snap.severity, snap.message.clone()),
        )
    }

    fn stamp(&self, field: &str) -> (i64, i32, u64) {
        match self.fields.get(field) {
            Some(snap) => (snap.time.0, snap.time.1, snap.tag),
            None => {
                let (secs, nsec) = self.disconnected_at.unwrap_or(NO_TIME);
                (secs, nsec, 0)
            }
        }
    }

    fn disconnect(&mut self, time: (i64, i32)) {
        for snap in self.fields.values_mut() {
            snap.time = time;
        }
        self.disconnected_at = Some(time);
    }
}

/// A live PVA link channel: pvxs `pvaLinkChannel`, one per
/// `(channelName, pvRequest)` whichever input and output links attach to
/// it. Its monitor task spawns at open, or, opened while its IOC builds,
/// once the IOC is built.
pub struct PvaLink {
    /// Field declaration order matters: Rust drops fields in
    /// declaration order, so `monitor` MUST come BEFORE
    /// `client`. The spawned monitor task holds its own clone of the
    /// PvaClient; if the parent client field drops first and that
    /// shutdown is cancellation-token-driven (not refcount-only),
    /// the still-running task hits I/O errors before the abort
    /// lands. Order: abort first → task stops → client drops cleanly.
    monitor: OnceLock<MonitorAbort>,
    config: PvaLinkConfig,
    client: PvaClient,
    /// Latest received value (INP only — None until first event), one
    /// shared snapshot per update so a read borrows it.
    latest: Arc<Mutex<Option<Arc<PvField>>>>,
    /// The channel's connection, kept by the monitor (B-pvalink-restart),
    /// and its puts.
    ///
    /// The monitor task is a re-subscribe loop: it marks the channel up
    /// while a subscription is live and down the moment `pvmonitor`
    /// returns (IOC restart / transient I/O), then re-subscribes with
    /// exponential backoff. `is_connected()` reads it so a downstream IOC
    /// restart is reflected as a disconnect instead of serving the stale
    /// cached value forever.
    channel: Arc<Connection>,
    /// The CP/CPP scans the monitor task owes, run once the resolver binds
    /// their pass ([`Self::bind_scan_pass`]).
    scans: Arc<CallbackCell<OwedScans>>,
    /// What the last value read latched. Shared with the monitor task,
    /// whose disconnect writes the time.
    snaps: Arc<Mutex<Snaps>>,
}

/// The blank remote message, shared so a snapshot without one allocates
/// nothing.
fn no_text() -> Arc<str> {
    static NONE: std::sync::LazyLock<Arc<str>> = std::sync::LazyLock::new(|| Arc::from(""));
    NONE.clone()
}

/// `text` as the `Arc<str>` a record's message store shares: `held` when it
/// already says it, so only a changed remote message allocates.
fn shared_text(held: Option<&Arc<str>>, text: &str) -> Arc<str> {
    match held {
        Some(held) if **held == *text => held.clone(),
        _ if text.is_empty() => no_text(),
        _ => Arc::from(text),
    }
}

/// A queued OUT-link Put, preserving the caller's original value
/// form so the deferred replay uses the same type-correct path the
/// immediate Put would have used.
#[derive(Debug, Clone)]
enum QueuedPut {
    /// From [`PvaLink::write`] — replayed via the string `pvput`
    /// path so the text is coerced against the channel's native
    /// scalar type, not forced to a `String` field.
    Str(String),
    /// From [`PvaLink::write_pv_field`] — assigned into the PUT verbatim.
    Field(PvField),
    /// From [`PvaLink::put_out_forms`] — the one for the target's type is
    /// assigned.
    Forms(Arc<PutForms>),
    /// From [`PvaLink::scan_forward`]: no value, its PP the request.
    Forward,
}

impl QueuedPut {
    /// What goes to the field at `at` of a target of type `intro`.
    fn leaf(&self, intro: &FieldDesc, at: &Place<'_>) -> Option<PutLeaf> {
        match self {
            QueuedPut::Field(f) => Some(PutLeaf::Typed(f.clone())),
            QueuedPut::Forms(forms) => {
                let value = forms.for_target(Some(target_shape(intro, at)))?;
                Some(PutLeaf::Typed(crate::epics_convert::epics_to_pv_field(
                    value,
                )))
            }
            QueuedPut::Str(s) => Some(PutLeaf::Str(s.clone())),
            QueuedPut::Forward => None,
        }
    }
}

/// One field's staged OUT write on the shared channel, carrying the
/// originating link's PUT options. Several of these — one per
/// participating sibling field — combine into one upstream PUT, so the
/// per-link `proc`/`block` must travel with the value rather than being
/// read from the shared owner's representative `config`.
#[derive(Debug, Clone)]
struct StagedPut {
    /// The value to write, in its original string/typed form.
    value: QueuedPut,
    /// The originating link's process mode — folded into the combined
    /// PUT's process option (PP/CP/CPP beats NPP).
    proc: ProcMode,
    /// The originating link's `block` flag (`record._options.block`).
    block: bool,
    /// The originating link's `retry`: [`Outbox::lose_put`] keeps the write.
    retry: bool,
}

/// Makes the client's channel and keeps it in the search ring while it has no
/// server, as pvxs keeps every channel: a lost circuit's channels are then
/// searched again in the order they were made, not as each monitor wakes.
/// `None` if the client cannot search, which the monitor meets too.
async fn hold_channel(client: &PvaClient, pv_name: &str) -> Option<ConnectHandle> {
    client.connect(pv_name).exec().await.ok()
}

struct MonitorAbort(TaskAbortHandle);

impl Drop for MonitorAbort {
    fn drop(&mut self) {
        self.0.abort();
    }
}

impl Drop for PvaLink {
    /// The channel's put ends with it, as pvxs's `op_put` with its
    /// `pvaLinkChannel`.
    fn drop(&mut self) {
        self.channel.outbox.lock().close();
    }
}

impl PvaLink {
    /// Open a link against the configured PV, using the caller's
    /// [`PvaClient`].
    ///
    /// For INP+monitor links, this also spawns a background monitor task.
    ///
    /// The client is **injected, never built here**. pvxs holds exactly
    /// one `client::Context` for the whole IOC —
    /// `linkGlobal->provider_remote`, built once in `linkGlobal_t::alloc()`
    /// (`pvxs/ioc/pvalink.h:107`, `pvxs/ioc/pvalink.cpp:51-64`) — and every
    /// `pvaLinkChannel` runs on it. A client built per link would give each
    /// link its own `ConnectionPool` (keyed on `SocketAddr`) and its own
    /// search engine, so N links to one upstream IOC would open N TCP
    /// connections instead of one. [`super::registry::PvaLinkRegistry`] is
    /// the single owner of that client and passes a clone here; that is why
    /// this signature takes one rather than calling `PvaClient::builder()`.
    pub async fn open(config: PvaLinkConfig, client: PvaClient) -> PvaLinkResult<Self> {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("PvaLink::open is awaited on the IOC's reactor");
        let link = Self::held(config, client);
        link.start_monitor(None, &reactor);
        Ok(link)
    }

    /// A channel whose monitor [`Self::start_monitor`] has not started:
    /// pvxs's `pvaLinkChannel` before its `open()`, never connected.
    pub(super) fn held(config: PvaLinkConfig, client: PvaClient) -> Self {
        Self {
            monitor: OnceLock::new(),
            scans: OwedScans::cell(config.queue_size),
            config,
            client,
            latest: Arc::new(Mutex::new(None)),
            channel: Arc::new(Connection::default()),
            snaps: Arc::default(),
        }
    }

    /// pvxs `pvaLinkChannel::open` (`pvxs/ioc/pvalink_channel.cpp:101-122`),
    /// once: the channel's re-subscribe loop on `reactor`, for as long as the
    /// channel lives. Every channel runs this one monitor, whichever links
    /// attach to it. It opens the channel a non-retry write needs a server
    /// on, and its disconnect sorts the channel's writes and put, so an output
    /// link needs it as much as an input link needs the value.
    ///
    /// The loop owns `hold`, or takes [`Self::hold_channel`] itself.
    pub(super) fn start_monitor(
        &self,
        hold: Option<ConnectHandle>,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) {
        self.monitor
            .get_or_init(|| self.spawn_monitor(hold, reactor));
    }

    /// The hold the monitor's loop keeps its channel with.
    pub(super) async fn hold_channel(&self) -> Option<ConnectHandle> {
        hold_channel(&self.client, &self.config.pv_name).await
    }

    fn spawn_monitor(
        &self,
        mut hold: Option<ConnectHandle>,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> MonitorAbort {
        let client = &self.client;
        let pv_name = self.config.pv_name.clone();
        let latest_clone = self.latest.clone();
        let client_clone = client.clone();
        let connected_for_task = self.channel.clone();
        let snaps_task = self.snaps.clone();
        let scans_task = self.scans.clone();
        let reactor_task = reactor.clone();
        // B4-pipeline / B4-Q: when the link asks for pipeline
        // flow-control or a non-default queue depth, build a
        // pvRequest carrying `record[pipeline=...,queueSize=N]`
        // so the negotiation reaches the server. Otherwise use
        // the plain monitor (lower overhead, matches prior
        // behaviour).
        let request = monitor_request(&self.config);
        // B-pvalink-restart: the INP monitor is a re-subscribe
        // loop, mirroring `channel_cache.rs::spawn_upstream_monitor`.
        // The subscription runs on the TYPED EVENT STREAM
        // (`pvmonitor_events`), not on the value-only `pvmonitor`,
        // because the disconnect must arrive as an EVENT — see
        // `inp_disconnect_scan` below.
        let join = reactor.spawn(async move {
            let mut backoff = Duration::from_millis(250);
            let max_backoff = Duration::from_secs(30);
            loop {
                if hold.is_none() {
                    hold = hold_channel(&client_clone, &pv_name).await;
                }
                let latest_inner = latest_clone.clone();
                let connected_inner = connected_for_task.clone();
                let (client_ev, pv_ev, reactor_ev) =
                    (client_clone.clone(), pv_name.clone(), reactor_task.clone());
                let connected_disc = connected_for_task.clone();
                let scans_ev = scans_task.clone();
                let snaps_ev = snaps_task.clone();
                // pvxs's pvalink channel is driven by the monitor's
                // event stream: value updates and the
                // `catch(client::Disconnect&)` branch
                // (`pvxs/ioc/pvalink_channel.cpp:335-373`). Ours must be too.
                // `Connected` is masked there (`:110-112`): the channel is
                // connected by its first value, not by the circuit.
                //
                // `mask_disconnected: false` is the load-bearing half.
                // `op_monitor_events` RE-SUBSCRIBES INTERNALLY on
                // connection loss (`ops_v2.rs`, `MonitorEnd::ConnectionLost`
                // → deliver `Disconnected`, sleep, loop), so the
                // subscription future does NOT return when the upstream
                // IOC dies. Inferring the disconnect from that future
                // returning — what this loop did before — therefore
                // never fired: measured on the RTEMS stage-5 target —
                // killing the upstream left both downstream records at
                // their stale value with `SEVR=0 STAT=0` and
                // `is_connected() == true`, while the
                // client itself correctly reported the peer gone
                // (`conn alive=false channels=[]`, `active=0 searching=2`).
                let on_event = move |ev: MonitorEvent| match ev {
                    MonitorEvent::Connected { .. } => {}
                    MonitorEvent::Data { value, .. } => {
                        inp_connect(
                            &connected_inner,
                            &latest_inner,
                            value,
                            &reactor_ev,
                            &client_ev,
                            &pv_ev,
                        );
                        owe_scan(&scans_ev);
                    }
                    // A clean end-of-stream is as much a loss of the
                    // live value as a dropped circuit: pvxs pushes
                    // `Finished()` into the same stream the
                    // `Disconnect` lands in, and `pvaLinkChannel`
                    // stops being `connected` either way.
                    MonitorEvent::Disconnected | MonitorEvent::Finished => {
                        inp_disconnect_scan(
                            &connected_disc,
                            &reactor_ev,
                            &client_ev,
                            &pv_ev,
                            &snaps_ev,
                            &scans_ev,
                        );
                    }
                };
                let events = client_clone.pvmonitor_events(
                    &pv_name,
                    request.as_ref(),
                    MonitorEventMask {
                        mask_connected: true,
                        mask_disconnected: false,
                    },
                    on_event,
                );
                let result = tokio::select! {
                    result = events => result,
                    never = inp_lose_early(&connected_for_task, &reactor_task, &client_clone, &pv_name)
                        => match never {},
                };
                // The subscription future returned — the stream ended
                // for good (`Remote`, or the channel closed),
                // rather than dropping a circuit it re-subscribes to
                // itself. Same transition, same owner: idempotent
                // because it is gated on the prior `connected` state,
                // so a `Disconnected` event already handled above does
                // not scan twice here.
                inp_disconnect_scan(
                    &connected_for_task,
                    &reactor_task,
                    &client_clone,
                    &pv_name,
                    &snaps_task,
                    &scans_task,
                );
                let next = connected_for_task.ended(&pv_name);
                spawn_put(&reactor_task, &client_clone, &pv_name, next);
                match &result {
                    Ok(()) => tracing::debug!(
                        pv = %pv_name,
                        "pvalink: INP monitor ended, re-subscribing"
                    ),
                    Err(e) => tracing::warn!(
                        pv = %pv_name,
                        error = %e,
                        backoff_ms = backoff.as_millis() as u64,
                        "pvalink: INP monitor failed, will retry"
                    ),
                }
                task::sleep_background(backoff).await;
                backoff = std::cmp::min(backoff * 2, max_backoff);
            }
        });
        MonitorAbort(join.abort_handle())
    }

    /// Total monitor events that overran the bounded scan-trigger queue
    /// and coalesced into the latest value (EPICS `evSubscrip::nreplace`,
    /// `dbEvent.c:821`). A non-zero count means intermediate events were
    /// folded into the newest — not silently dropped — and the owning
    /// record still scanned. Surfaced for diagnostics and regression
    /// tests.
    pub fn monitor_overrun_count(&self) -> u64 {
        self.scans.body().replaced.load(Ordering::Relaxed)
    }

    /// Bind the pass this link's owed scans run. The first bind holds; a
    /// later one is dropped, so a link's scans run one pass however often
    /// its records attach.
    pub(crate) fn bind_scan_pass(&self, pass: ScanPass) {
        let owed = self.scans.body();
        if owed.pass.set(pass).is_err() {
            return;
        }
        if owed.word.fetch_or(BOUND, Ordering::AcqRel) & OWED != 0 {
            request_scans(&self.scans);
        }
    }

    pub fn config(&self) -> &PvaLinkConfig {
        &self.config
    }

    /// Read the current value of the linked field.
    ///
    /// In monitor mode this returns the cached latest value; otherwise it
    /// triggers a fresh GET.
    pub async fn read(&self) -> PvaLinkResult<PvField> {
        self.read_with_field(&self.config.field.clone()).await
    }

    /// Like [`Self::read`] but selects `field` instead of
    /// `self.config.field`. Lets the resolver pass a per-link field
    /// selector when multiple DB links share a cached upstream channel
    /// but differ in which sub-field they target (pvxs
    /// `pvxs/ioc/pvalink_link.cpp:91` — `root = lchan->root[fieldName]`).
    pub async fn read_with_field(&self, field: &str) -> PvaLinkResult<PvField> {
        // the channel serves its cached value ONLY
        // while the subscription is live. When the upstream monitor is
        // down — an IOC restart / transient I/O, or before the first
        // event has ever arrived — the cache is not a valid current
        // read; surface a failed read so the lset's `get_value`
        // returns `None` and base processing raises LINK_ALARM/INVALID,
        // instead of handing back a stale value as if it were fresh.
        // The `latest` slot is still retained for the diagnostic
        // accessor (`latest_value`). Mirrors
        // pvxs `pvaGetValue`'s `!self->valid()` gate
        // (pvxs/ioc/pvalink_lset.cpp:259-272), which returns failure while
        // disconnected and does NOT fall back to a one-shot GET.
        if !self.is_connected() {
            return Err(PvaLinkError::Disconnected(self.config.pv_name.clone()));
        }
        let cached = self.latest.lock();
        match cached.as_ref() {
            Some(v) => {
                // value-read latch: pvxs `pvaGetValue` copies the live
                // `fld_severity` / `fld_message` into the snapshot on
                // every connected read (`pvxs/ioc/pvalink_lset.cpp:412-422`).
                self.latch_snapshot(field, v, |_| ());
                Ok(select_link_value(v, field).clone())
            }
            None => Err(PvaLinkError::Disconnected(self.config.pv_name.clone())),
        }
    }

    /// Synchronous fast-path read: return the cached field if the
    /// monitor has delivered at least one event, without ever
    /// awaiting. Returns `None` while disconnected or before the first
    /// event.
    ///
    /// Lets the record-link resolver path skip `block_on` on every
    /// process — the typical hot case where a monitor has already
    /// populated the cache. Mirrors `pvaGetValue` — the sync read of
    /// the cached `latest` slot (`pvxs/ioc/pvalink_lset.cpp:259`).
    pub fn try_read_cached(&self) -> Option<PvField> {
        self.try_read_cached_with_field(&self.config.field.clone())
    }

    /// Like [`Self::try_read_cached`] but selects `field` instead of
    /// `self.config.field`. Mirrors the per-link field override path
    /// (`pvxs/ioc/pvalink_link.cpp:91`).
    pub fn try_read_cached_with_field(&self, field: &str) -> Option<PvField> {
        self.with_cached_value(field, PvField::clone)
    }

    /// [`Self::try_read_cached_with_field`] handing `read` the selected
    /// value in place, so a record-thread read copies nothing it does not
    /// convert.
    pub fn with_cached_value<R>(&self, field: &str, read: impl FnOnce(&PvField) -> R) -> Option<R> {
        // same disconnect gate as `read_with_field` — the
        // sync fast path must never serve a stale cached value while the
        // monitor subscription is down. Returning `None` makes the lset
        // `get_value` fall through to the (also-gated) slow path and
        // ultimately report no value, so base raises LINK_ALARM/INVALID.
        if !self.is_connected() {
            return None;
        }
        let cached = self.latest.lock();
        let v = cached.as_ref()?;
        // value-read latch — same as `read_with_field` (pvxs
        // `pvaGetValue` snapshot, `pvxs/ioc/pvalink_lset.cpp:412-422`).
        self.latch_snapshot(field, v, |_| ());
        Some(read(select_link_value(v, field)))
    }

    /// The value as `read` converts it, with the alarm behind `sevr`'s gate
    /// and the time this read latched: `pvaGetValue` serves all of them of
    /// one `lchan->root` under one lock (`pvxs/ioc/pvalink_lset.cpp:396-442`).
    /// `None` while the link is not valid.
    pub(super) fn read_link(
        &self,
        field: &str,
        sevr: super::config::SevrMode,
        read: impl FnOnce(&PvField) -> Option<epics_base_rs::types::EpicsValue>,
    ) -> Option<LinkRead> {
        if !self.is_connected() {
            return None;
        }
        let cached = self.latest.lock();
        let v = cached.as_ref()?;
        let latched = self.latch_snapshot(field, v, |snap| {
            let raised = sevr.propagates(snap.severity);
            LinkRead {
                severity: raised.then_some(snap.severity),
                message: (raised && !snap.message.is_empty()).then(|| snap.message.clone()),
                time: Some((snap.time.0, snap.time.1, snap.tag)),
                ..LinkRead::default()
            }
        });
        Some(match read(select_link_value(v, field)) {
            Some(value) => LinkRead {
                value: Some(value),
                ..latched
            },
            None => LinkRead::default(),
        })
    }

    /// Convenience: read the value as f64.
    pub async fn read_scalar_f64(&self) -> PvaLinkResult<f64> {
        let pv = self.read().await?;
        scalar_as_f64(&pv).ok_or_else(|| PvaLinkError::NotScalar(self.config.field.clone()))
    }

    /// Write a string value to the linked PV (OUT direction only) as
    /// `link`, using THIS link's own `config` options. Convenience wrapper
    /// over the shared-channel staging path for direct callers and tests;
    /// the record OUT-link dispatch uses [`Self::put_out_field`] to pass
    /// each sibling's per-call options onto the shared owner.
    ///
    /// delegates to [`Self::write_with_block`] with `block=false`.
    pub async fn write(&self, link: LinkSerial, value_str: &str) -> PvaLinkResult<()> {
        self.write_with_block(link, value_str, false).await
    }

    /// Like [`Self::write`] but passes `block` through to the PUT pvRequest
    /// (`record._options.block`). Mirrors `pvaPutValueX(wait)` →
    /// `block = !after_put.empty()` (`pvxs/ioc/pvalink_lset.cpp:650-651`,
    /// `pvxs/ioc/pvalink_channel.cpp:222-223`).
    pub async fn write_with_block(
        &self,
        link: LinkSerial,
        value_str: &str,
        block: bool,
    ) -> PvaLinkResult<()> {
        self.stage_and_flush(
            Writer::Own(link),
            &self.config,
            block,
            QueuedPut::Str(value_str.to_string()),
        )
        .await
    }

    /// Write a typed `PvField` directly (no string round-trip) as `link`,
    /// using THIS link's own `config` options. For large arrays this avoids
    /// the O(N) `Display` allocation + O(N) pvput parse-back that a
    /// string write triggers.
    ///
    /// delegates to [`Self::write_pv_field_with_block`] with
    /// `block=false`.
    pub async fn write_pv_field(&self, link: LinkSerial, value: &PvField) -> PvaLinkResult<()> {
        self.write_pv_field_with_block(link, value, false).await
    }

    /// Like [`Self::write_pv_field`] but passes `block` through.
    pub async fn write_pv_field_with_block(
        &self,
        link: LinkSerial,
        value: &PvField,
        block: bool,
    ) -> PvaLinkResult<()> {
        self.stage_and_flush(
            Writer::Own(link),
            &self.config,
            block,
            QueuedPut::Field(value.clone()),
        )
        .await
    }

    /// Stage + flush a string OUT write of `link` onto this shared channel
    /// owner using the PER-CALL link config's options.
    ///
    /// The record OUT-link dispatch resolves each sibling link's own
    /// `field` / `proc` / `defer` / `retry` and routes it here, so
    /// siblings that share this channel each apply their own options:
    /// the shared `self.config` is only the first opener's
    /// representative config and never drives a sibling's PUT behavior
    /// (pvxs keeps the per-link options on the child `pvaLink`,
    /// `pvxs/ioc/pvalink.h:65`). The write supersedes `link`'s last one
    /// and no other link's; a link the database removed writes nothing.
    ///
    /// `block` requests a completion-aware PUT (`record._options.block`)
    /// — set for a `dbPutLinkAsync` write such as `Async Soft Channel`
    /// (pvxs `pvaPutValueAsync`); a plain OUT write, put-notify chain
    /// included, passes `false` (`pvaPutValue`).
    pub async fn put_out_str(
        &self,
        link: LinkRef<'_>,
        link_cfg: &PvaLinkConfig,
        value_str: &str,
        block: bool,
    ) -> PvaLinkResult<()> {
        self.stage_and_flush(
            Writer::Link(link),
            link_cfg,
            block,
            QueuedPut::Str(value_str.to_string()),
        )
        .await
    }

    /// Typed-`PvField` twin of [`Self::put_out_str`] — keeps a large
    /// array on the typed PUT path instead of a string round-trip.
    /// `block` carries the same put-notify / blocking-put semantics as
    /// [`Self::put_out_str`].
    pub async fn put_out_field(
        &self,
        link: LinkRef<'_>,
        link_cfg: &PvaLinkConfig,
        value: &PvField,
        block: bool,
    ) -> PvaLinkResult<()> {
        self.stage_and_flush(
            Writer::Link(link),
            link_cfg,
            block,
            QueuedPut::Field(value.clone()),
        )
        .await
    }

    /// [`Self::put_out_field`] of a record that has yet to learn the type
    /// it writes to.
    pub(crate) async fn put_out_forms(
        &self,
        link: LinkRef<'_>,
        link_cfg: &PvaLinkConfig,
        forms: PutForms,
        block: bool,
    ) -> PvaLinkResult<()> {
        let value = QueuedPut::Forms(Arc::new(forms));
        self.stage_and_flush(Writer::Link(link), link_cfg, block, value)
            .await
    }

    /// Core OUT-write path: stage `value` as `link`'s write to its `field`
    /// on the shared channel, then — unless `defer` — put every staged
    /// write in one upstream PUT. Mirrors pvxs `pvaPutValue`
    /// (`pvxs/ioc/pvalink_lset.cpp:645-653`): `put_scratch = value; if(!defer)
    /// lchan->put()`.
    async fn stage_and_flush(
        &self,
        link: Writer<'_>,
        link_cfg: &PvaLinkConfig,
        block: bool,
        value: QueuedPut,
    ) -> PvaLinkResult<()> {
        let staged = StagedPut {
            value,
            proc: link_cfg.proc,
            block,
            retry: link_cfg.retry,
        };
        self.put(link, &link_cfg.field, staged, link_cfg.defer)
            .await
            .map(|_| ())
    }

    /// The channel put every OUT write and forward link takes, as pvxs
    /// `pvaPutValueX` / `pvaScanForward` under `lchan->lock`. Returns the
    /// number of upstream PUTs sent (0 or 1).
    ///
    /// pvxs's `if(!self->retry && !self->valid()) return -1`
    /// (`pvxs/ioc/pvalink_lset.cpp:609,677`) comes first, before staging, as
    /// [`Connection::takes_writes`]: a non-retry write to a channel with no
    /// server occupies nothing. `retry` is the writing link's own
    /// option; the channel is shared and its `config` is the first opener's.
    /// A retry put on a down channel is sent all the same, its op waiting for
    /// the channel. The put replaces the channel's one, whose waiters then
    /// wait for it.
    ///
    /// Only a `block` write waits, the one pvxs puts in `after_put`
    /// (`if(wait)`, `pvxs/ioc/pvalink_lset.cpp:658`), for the reply answering
    /// it; any other returns once the put starts, as `pvaPutValueX` and
    /// `pvaScanForward` return without waiting (`:661,691`). pvxs's
    /// `after_put` waits for whichever put lands, its replacing put having
    /// cancelled the one before.
    async fn put(
        &self,
        link: Writer<'_>,
        field: &str,
        staged: StagedPut,
        defer: bool,
    ) -> PvaLinkResult<usize> {
        let retry = staged.retry;
        let written = self.hand_over(link, field, staged, defer)?;
        if written.sending.iter().all(Option::is_none) {
            return Ok(0);
        }
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a pva link put is awaited on the IOC's reactor");
        spawn_put(
            &reactor,
            &self.client,
            &self.config.pv_name,
            written.sending,
        );
        let Some(waited) = written.waited else {
            return Ok(1);
        };
        let Ok((result, after)) = waited.await else {
            // Dropped with no result: a retry write is kept for the next
            // circuit ([`Outbox::fail`]), or its link left.
            return match retry {
                true => Ok(0),
                false => Err(PvaLinkError::Pva(PvaError::Disconnected)),
            };
        };
        after.reached().await;
        result.map(|()| 1).map_err(PvaLinkError::Pva)
    }

    /// [`Connection::write`] on this link's channel.
    fn hand_over(
        &self,
        link: Writer<'_>,
        field: &str,
        staged: StagedPut,
        defer: bool,
    ) -> PvaLinkResult<Written> {
        let pv_name = || self.config.pv_name.clone();
        let found = || self.client.is_found(&self.config.pv_name);
        (self.channel.write(link, field, staged, defer, found)).map_err(|refused| match refused {
            Refused::Disconnected => PvaLinkError::Disconnected(pv_name()),
            Refused::Removed => PvaLinkError::Removed(pv_name()),
        })
    }

    /// Number of links whose write is staged on this channel: the
    /// `put_scratch`es no put has taken.
    pub fn staged_count(&self) -> usize {
        self.channel.outbox.lock().staged().count()
    }

    /// `link` left this channel ([`super::PvaLinkRegistry::detach_link`]):
    /// its write goes nowhere. `reactor` runs the next put, if its leaving
    /// ends the channel's one.
    pub(crate) fn detach(&self, link: LinkSerial, reactor: &epics_base_rs::runtime::task::Reactor) {
        let next = self.channel.detach(link);
        spawn_put(reactor, &self.client, &self.config.pv_name, next);
    }

    /// Fire this link's forward link (FLNK): trigger the remote target to
    /// process, transferring no value. Mirrors pvxs `pvaScanForward`
    /// (`pvxs/ioc/pvalink_lset.cpp:672-688`), which is `lchan->put(true)`
    /// at `:691` — the forced arm of the same channel put every OUT write
    /// takes, so it goes through `Self::put` here too.
    ///
    /// It must NOT be a PVA `PROCESS` (cmd 16): pvxs implements no handler
    /// for that command anywhere. `CMD_PROCESS` occurs once in its tree, as
    /// the enum constant at `src/pvaproto.h:632`, and `ConnBase`'s command
    /// switch (`src/conn.cpp:249-276`) drains an unrecognised command's body
    /// at `default:` without replying, so a forward link spelled that way
    /// leaves the remote record unprocessed and blocks to the op timeout.
    ///
    /// Its gate is the one an OUT write has (`Connection::takes_writes`),
    /// as pvxs tests `if(!self->retry && !self->valid())` in both
    /// (`pvxs/ioc/pvalink_lset.cpp:617,677`). A non-retry link on a channel
    /// with no server yields `Disconnected`, with no trigger sent and no
    /// blocking connect attempted. A `retry`
    /// link skips the gate and issues the put anyway: pvxs reaches
    /// `lchan->put(true)`, whose `doit = force` is unconditionally true
    /// (`pvxs/ioc/pvalink_channel.cpp:226,266`), so the operation is started and
    /// waits for its channel. `retry` is the
    /// forwarding link's own option, `self->retry`: this channel is shared by
    /// every link to the PV and its `config` is only the first opener's.
    /// The forward is `link`'s write, with no value.
    pub async fn scan_forward(&self, link: LinkSerial, retry: bool) -> PvaLinkResult<()> {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a pva link put is awaited on the IOC's reactor");
        self.forward(Writer::Own(link), retry, &reactor)
    }

    /// [`Self::scan_forward`] as `link`, its put on `reactor`.
    pub(crate) fn forward(
        &self,
        link: Writer<'_>,
        retry: bool,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> PvaLinkResult<()> {
        let staged = StagedPut {
            value: QueuedPut::Forward,
            proc: ProcMode::Pp,
            block: false,
            retry,
        };
        // "FWD_LINK is never deferred, and always results in a Put"
        // (`pvxs/ioc/pvalink_lset.cpp:682`).
        let written = self.hand_over(link, "", staged, false)?;
        spawn_put(reactor, &self.client, &self.config.pv_name, written.sending);
        Ok(())
    }

    /// True when the link currently has a live upstream connection.
    /// Mirrors pvxs `pvaIsConnected` (pvxs/ioc/pvalink_lset.cpp:186).
    ///
    /// B-pvalink-restart: this reads the
    /// monitor task's live-connection flag — it goes `false` the
    /// moment the upstream subscription ends (IOC restart / transient
    /// I/O) and back `true` once the re-subscribe loop delivers a
    /// fresh value, so a cached value alone never reads as connected.
    /// A test link built without a
    /// monitor falls back to "a value has been cached".
    pub fn is_connected(&self) -> bool {
        self.channel.is_up()
    }

    /// What a write or forward of a link of this channel gets, `retry` being
    /// that link's option: pvxs skips its gate for it, and the alarm with it
    /// (`pvxs/ioc/pvalink_lset.cpp:617,677`).
    pub(crate) fn admission(&self, retry: bool) -> PutAdmission {
        if retry {
            return PutAdmission::Connected;
        }
        let found = || self.client.is_found(&self.config.pv_name);
        self.channel.admission(found)
    }

    /// pvxs `num_disconnect`: how many times the monitor lost its connection.
    pub fn num_disconnect(&self) -> usize {
        self.channel.disconnects.load(Ordering::Relaxed)
    }

    /// pvxs `num_type_change`: how many times the monitor connected.
    pub fn num_type_change(&self) -> usize {
        self.channel.type_changes.load(Ordering::Relaxed)
    }

    /// pvxs `op_put` set: the channel's put has not ended. A `retry` put on a
    /// down channel is in flight while its op waits for the channel.
    pub fn put_in_flight(&self) -> bool {
        self.channel.outbox.lock().put.is_some()
    }

    /// pvxs `pvaLink::valid`: connected, and a value has arrived
    /// (`lchan->connected && lchan->root`, `pvalink_link.cpp:69-72`).
    pub fn is_valid(&self) -> bool {
        self.is_connected() && self.latest.lock().is_some()
    }

    /// Raw remote NT `alarm.severity` of the latest cached value, read
    /// relative to the link's selected field root, in EPICS severity
    /// numbering (`0 = NO_ALARM` … `3 = INVALID`). `None` when no value
    /// is cached or the selected root carries no alarm sub-field.
    ///
    /// `field` selects the metadata root exactly as pvxs does: a
    /// non-empty `fieldName` rebinds `root = lchan->root[fieldName]` and
    /// `fld_severity` is then resolved relative to that selected root
    /// (`pvxs/ioc/pvalink_link.cpp:90-110`,
    /// `pvxs/ioc/pvalink_lset.cpp:412-430`). `field=""` keeps the
    /// top-level root.
    fn remote_alarm_severity(&self, field: &str) -> Option<i32> {
        let cached = self.latest.lock();
        let PvField::Structure(s) = select_target(cached.as_ref()?, field) else {
            return None;
        };
        let PvField::Structure(a) = s.get_field("alarm")? else {
            return None;
        };
        match a.get_field("severity")? {
            PvField::Scalar(sv) => scalar_value_to_f64(sv).map(|f| f as i32),
            _ => None,
        }
    }

    /// Pure extraction of the remote `(severity, message)` from an NT
    /// value at the selected field root, with pvxs `pvaGetValue` snapshot
    /// semantics (`pvxs/ioc/pvalink_lset.cpp:412-422`): the severity
    /// defaults to `NO_ALARM` when the alarm sub-field is absent, and the
    /// message is the remote `alarm.message` — blank unless the severity
    /// is non-`NO_ALARM` (pvxs clears `snap_message` when
    /// `snap_severity == 0`). Pure so the value-read latch and any caller
    /// share one extraction rule.
    fn alarm_from_value<'v>(value: &'v PvField, field: &str) -> (i32, Cow<'v, str>) {
        let PvField::Structure(s) = select_target(value, field) else {
            // A cached value that is not a structure carries no alarm
            // sub-field — `NO_ALARM`, no message (pvxs default snapshot).
            return (0, Cow::Borrowed(""));
        };
        let alarm = match s.get_field("alarm") {
            Some(PvField::Structure(a)) => Some(a),
            _ => None,
        };
        let severity = alarm
            .and_then(|a| a.get_field("severity"))
            .and_then(|sv| match sv {
                PvField::Scalar(sv) => scalar_value_to_f64(sv).map(|f| f as i32),
                _ => None,
            })
            .unwrap_or(0);
        // pvxs only latches the message when `snap_severity != 0`
        // (`pvxs/ioc/pvalink_lset.cpp:418-421`); a NO_ALARM snapshot has none.
        let message = if severity != 0 {
            alarm
                .and_then(|a| a.get_field("message"))
                .and_then(|m| match m {
                    PvField::Scalar(ScalarValue::String(m)) => Some(m.as_str_lossy()),
                    _ => None,
                })
                .unwrap_or_default()
        } else {
            Cow::Borrowed("")
        };
        (severity, message)
    }

    /// Latch `field`'s snapshot from the value being read: pvxs
    /// `pvaGetValue` copying `fld_*` into `snap_*` on every connected read
    /// (`pvxs/ioc/pvalink_lset.cpp:396-422`). The alarm and timestamp getters
    /// report THIS, not the live cached monitor value — so a
    /// connected-but-never-read link reports the initial INVALID/blank
    /// exactly like pvxs `dbGetAlarm` before the first `dbGetLink`
    /// (`pvxs/test/testpvalink.cpp:373-375`). Called from the value-read
    /// path ([`Self::read_with_field`] / [`Self::try_read_cached_with_field`])
    /// on a connected read. Reuses the existing key and the held message in
    /// steady state, so a hot read allocates only when the remote message
    /// text changes.
    fn latch_snapshot<R>(&self, field: &str, value: &PvField, serve: impl FnOnce(&Snap) -> R) -> R {
        let (severity, message) = Self::alarm_from_value(value, field);
        let (time, tag) = Self::stamp_from_value(value, field);
        let mut g = self.snaps.lock();
        match g.fields.get_mut(field) {
            Some(snap) => {
                snap.message = shared_text(Some(&snap.message), &message);
                snap.severity = severity;
                snap.time = time;
                snap.tag = tag;
                serve(snap)
            }
            None => {
                let message = shared_text(None, &message);
                let snap = Snap {
                    severity,
                    message,
                    time,
                    tag,
                };
                let served = serve(&snap);
                g.fields.insert(field.to_string(), snap);
                served
            }
        }
    }

    /// Ungated remote alarm snapshot — the remote `(severity, status,
    /// message)` LATCHED at the last successful value read, WITHOUT the
    /// maximize-severity (`MS`/`NMS`/`MSI`) gate that
    /// [`Self::link_alarm_severity_with`] applies for owning-record
    /// propagation.
    ///
    /// The Rust counterpart of pvxs `pvaGetAlarmMsg`
    /// (`pvxs/ioc/pvalink_lset.cpp:542-569`): it reads the cached
    /// `snap_severity` / `snap_message` directly and never consults the
    /// link's `sevr` mode, so a default `NMS` link still reports its
    /// remote severity here even though it leaves the owning record
    /// unraised. The status is derived from severity by
    /// [`epics_base_rs::server::database::RemoteAlarm::from_severity_message`].
    ///
    /// Crucially it reports the value-read-LATCHED snapshot
    /// (`Self::latch_snapshot`), not the live cached monitor
    /// alarm. pvxs `snap_severity` is initialized to `INVALID_ALARM`
    /// with a blank message (`pvxs/ioc/pvalink.h:250`) and only
    /// `pvaGetValue` updates it; so a connected link that has never been
    /// read reports `INVALID_ALARM`/`LINK_ALARM`/blank here, exactly like
    /// pvxs `dbGetAlarm` before the first `dbGetLink`
    /// (`pvxs/test/testpvalink.cpp:373-375`).
    ///
    /// `CHECK_VALID` is honoured (`pvxs/ioc/pvalink_lset.cpp:548`): a
    /// disconnected-stale monitor link serves no snapshot even though
    /// its last value is retained, and a link with no cached value
    /// yields `None`.
    pub fn remote_alarm_snapshot(
        &self,
        field: &str,
    ) -> Option<epics_base_rs::server::database::RemoteAlarm> {
        use epics_base_rs::server::database::RemoteAlarm;
        if self.monitor_disconnected_stale() || self.latest.lock().is_none() {
            return None;
        }
        let (severity, message) = self.snaps.lock().alarm(field);
        Some(RemoteAlarm::from_severity_message(severity, message))
    }

    /// true iff this monitor link previously delivered a
    /// value but its subscription is now down — the cached `latest` is
    /// stale. This is the precise "disconnected after connect" state
    /// that must contribute LINK_ALARM/INVALID through the alarm hooks.
    ///
    /// A link that NEVER connected (no cached value) is deliberately
    /// excluded here: the value path (`get_value` → `None` → base
    /// LINK_ALARM/INVALID, gated by the parsed link type) owns that
    /// case. Excluding it also keeps the base bare-name alarm loop
    /// (which tries every registered lset) from
    /// mis-claiming a name a sibling lset actually owns — a PVA lset
    /// asked about a CA name lazily opens a never-connecting PVA
    /// link, and must report `None` (not INVALID) so the loop falls
    /// through to the CA lset. Mirrors pvxs `pvaLink::valid()` going
    /// false on disconnect while the snapshot is retained
    /// (`pvxs/ioc/pvalink_channel.cpp:370-373`; the retention is pvxs's own comment
    /// at `:375-376`).
    fn monitor_disconnected_stale(&self) -> bool {
        // In this order: the first value connects in the hold that caches it.
        self.latest.lock().is_some() && !self.is_connected()
    }

    /// Severity to fold into the owning record's `LINK_ALARM`, after
    /// applying the link's `MS`/`NMS`/`MSI` maximize-severity mode
    /// (B2). Returns `None` when no alarm should propagate — i.e.
    /// `NMS`, or the remote severity does not meet the mode's
    /// threshold, or no value is cached yet.
    ///
    /// Mirrors `pvxs/ioc/pvalink_lset.cpp:424-430` — the `recGblSetSevrMsg`
    /// gate that propagates `snap_severity` into `LINK_ALARM` only
    /// when `(sevr==MS && sev!=NO_ALARM) || (sevr==MSI && sev==INVALID)`.
    pub fn link_alarm_severity(&self) -> Option<i32> {
        self.link_alarm_severity_with(&self.config.field, self.config.sevr)
    }

    /// Like [`Self::link_alarm_severity`] but gates on a
    /// caller-supplied `sevr` mode instead of this link's
    /// `self.config.sevr`.
    ///
    /// the registry can return a cached INP `PvaLink` whose
    /// `config.sevr` belongs to whichever caller opened it first.
    /// Two INP links to the same remote PV with different `sevr`
    /// options would otherwise share one link's `MS`/`NMS`/`MSI`
    /// gate. The resolver passes the caller's own parsed `sevr` so
    /// each link applies its own maximize-severity mode (pvxs
    /// `pvaLinkConfig::sevr` is per-link, `pvxs/ioc/pvalink.h:65`).
    pub fn link_alarm_severity_with(
        &self,
        field: &str,
        sevr: super::config::SevrMode,
    ) -> Option<i32> {
        // a disconnected monitor link is INVALID
        // regardless of the MS/NMS/MSI gate — a broken link is a local
        // failure, not a remote-severity propagation that NMS would
        // suppress. pvxs `pvaGetValue` sets LINK_ALARM/INVALID_ALARM
        // unconditionally while `!valid()` (pvxs/ioc/pvalink_lset.cpp:259-272).
        // Routing INVALID(3) through this existing `alarm_severity`
        // hook means consumers reading the alarm path — not just the
        // value path — also observe the disconnect, via the same
        // single source of truth (`is_connected`).
        if self.monitor_disconnected_stale() {
            return Some(3); // INVALID
        }
        let sev = self.remote_alarm_severity(field)?;
        if sevr.propagates(sev) {
            Some(sev)
        } else {
            None
        }
    }

    /// Best-effort alarm message for the linked PV.
    ///
    /// B2: the message is gated by the link's maximize-severity mode
    /// (`MS`/`NMS`/`MSI`). It returns `Some(..)` only when the remote
    /// severity actually propagates per [`Self::link_alarm_severity`] —
    /// the database consults this hook to decide whether to raise
    /// `LINK_ALARM` on the owning record, so an `NMS` link (the
    /// default) must report no alarm even when the remote PV is in
    /// alarm. Mirrors pvxs `pvaGetAlarmMsg` (pvxs/ioc/pvalink_lset.cpp:542),
    /// which reads the same `snap_*` slots that the `MS`/`MSI` gate
    /// at `pvxs/ioc/pvalink_lset.cpp:412-416` populates.
    ///
    /// When the remote NT structure has no `alarm.message` string but
    /// the severity does propagate, a synthetic message is returned so
    /// the alarm is still observable.
    pub fn alarm_message(&self) -> Option<Arc<str>> {
        self.alarm_message_with(&self.config.field, self.config.sevr)
    }

    /// Like [`Self::alarm_message`] but gates on a caller-supplied
    /// `sevr` mode instead of this link's `self.config.sevr`.
    ///
    /// same rationale as [`Self::link_alarm_severity_with`] —
    /// the alarm-message gate must use the caller's per-link `sevr`,
    /// not whichever cached link's mode happens to be shared.
    ///
    /// The text is the snapshot's own `Arc` when the value read this cycle
    /// latched the same message, so an alarmed link's steady cycle shares
    /// it rather than allocating.
    pub fn alarm_message_with(
        &self,
        field: &str,
        sevr: super::config::SevrMode,
    ) -> Option<Arc<str>> {
        // disconnect dominates — report the link failure,
        // not the stale remote alarm message. Pairs with the INVALID
        // severity `link_alarm_severity_with` returns for the same
        // state, so the owning record's LINK_ALARM carries a disconnect
        // message rather than a misleading snapshot of the last remote
        // alarm string.
        if self.monitor_disconnected_stale() {
            static DISCONNECTED: std::sync::LazyLock<Arc<str>> =
                std::sync::LazyLock::new(|| Arc::from("pvalink monitor disconnected"));
            return Some(DISCONNECTED.clone());
        }
        // Severity gate first — NMS / sub-threshold links report
        // nothing.
        self.link_alarm_severity_with(field, sevr)?;
        let cached = self.latest.lock();
        // Resolve the alarm string relative to the link's selected
        // field root, matching `remote_alarm_severity` — pvxs reads
        // `fld_message` from the same selected `root[fieldName]`
        // (`pvxs/ioc/pvalink_link.cpp:90-110`,
        // `pvxs/ioc/pvalink_lset.cpp:412-430`).
        let PvField::Structure(s) = select_target(cached.as_ref()?, field) else {
            return None;
        };
        let msg = s.get_field("alarm").and_then(|alarm| {
            let PvField::Structure(a) = alarm else {
                return None;
            };
            match a.get_field("message") {
                Some(PvField::Scalar(ScalarValue::String(m))) if !m.is_empty() => {
                    Some(m.as_str_lossy())
                }
                _ => None,
            }
        });
        // No `alarm.message` leaves pvxs's `snap_message` empty
        // (`pvalink_lset.cpp:423-427`).
        let msg = msg?;
        let held = self.snaps.lock();
        Some(shared_text(
            held.fields.get(field).map(|snap| &snap.message),
            &msg,
        ))
    }

    /// Latest cached NT value, if any. Returned as the raw [`PvField`]
    /// so callers can pull whichever sub-field they need (alarm,
    /// timeStamp, value, etc.).
    pub fn latest_value(&self) -> Option<PvField> {
        self.latest.lock().as_deref().cloned()
    }

    /// pvxs `pvaGetTimeStampTag` (`pvxs/ioc/pvalink_lset.cpp:585-601`):
    /// `field`'s snapshot, `(seconds, nanoseconds, userTag)`, while the link
    /// is valid (`CHECK_VALID`).
    pub fn time_stamp(&self, field: &str) -> Option<(i64, i32, u64)> {
        self.is_valid().then(|| self.snap_stamp(field))
    }

    /// The `snap_time` / `snap_tag` pvxs `pvaGetValue` copies into a
    /// `time=true` link's record on every read, failed or not
    /// (`pvxs/ioc/pvalink_lset.cpp:268-272`, `:438-442`): the last read's,
    /// the disconnect's time once the channel drops (the tag stays), and
    /// `{0,0}` before either.
    pub fn snap_stamp(&self, field: &str) -> (i64, i32, u64) {
        self.snaps.lock().stamp(field)
    }

    /// The `snap_time` / `snap_tag` pvxs latches from `value` at the selected
    /// field root (`pvxs/ioc/pvalink_link.cpp:90-110`,
    /// `pvxs/ioc/pvalink_lset.cpp:396-414`): `{0,0}` without
    /// `timeStamp.secondsPastEpoch`, and 0 for an absent nanoseconds or tag.
    fn stamp_from_value(value: &PvField, field: &str) -> ((i64, i32), u64) {
        let PvField::Structure(s) = select_target(value, field) else {
            return (NO_TIME, 0);
        };
        let Some(PvField::Structure(t)) = s.get_field("timeStamp") else {
            return (NO_TIME, 0);
        };
        let secs = match t.get_field("secondsPastEpoch") {
            Some(PvField::Scalar(ScalarValue::Long(v))) => Some(*v),
            Some(PvField::Scalar(ScalarValue::ULong(v))) => Some(*v as i64),
            _ => None,
        };
        let time = secs.map_or(NO_TIME, |secs| {
            let nsec = match t.get_field("nanoseconds") {
                Some(PvField::Scalar(ScalarValue::Int(v))) => *v,
                Some(PvField::Scalar(ScalarValue::UInt(v))) => *v as i32,
                _ => 0,
            };
            (secs, nsec)
        });
        // The wire field is a signed int32; zero-extend (`as u32 as u64`)
        // rather than sign-extend so a bit-31 tag like 0x9000_0000 widens
        // to 0x0000_0000_9000_0000, not 0xFFFF_FFFF_9000_0000 (the
        // pvData `as<uint32_t>()` reinterpret, not `as<epicsUTag>()`).
        let utag = match t.get_field("userTag") {
            Some(PvField::Scalar(ScalarValue::Int(v))) => *v as u32 as u64,
            Some(PvField::Scalar(ScalarValue::UInt(v))) => *v as u64,
            _ => 0,
        };
        (time, utag)
    }

    /// Remote display / control / valueAlarm metadata snapshot for
    /// this link's cached NT value.
    ///
    /// Mirrors the pvxs pvalink lset metadata getters
    /// (`pvxs/ioc/pvalink_lset.cpp:199`–`:540`):
    ///
    /// * `dbf_type` / `element_count` derive from the value at the
    ///   link's field path (`config.field`) — `pvaGetDBFtype` reads
    ///   `fld_value.type()`, `pvaGetElements` reads its array length
    ///   or `1` for a scalar.
    /// * `graphic_limits` / `control_limits` / `alarm_limits` /
    ///   `precision` / `units` / `description` are read from the
    ///   *top-level* NT `display` / `control` / `valueAlarm`
    ///   sub-structures — `pvaGetGraphicLimits` &c. read
    ///   `fld_meta["display.limitLow"]`, etc.
    ///
    /// Returns `None` when no value is cached (link not connected).
    /// Each field is `None` when the remote NT value did not carry
    /// that metadata — the caller then keeps its local default,
    /// exactly as the C getters leave the buffer untouched on a
    /// missing `Value::as`.
    pub fn link_metadata(&self) -> Option<epics_base_rs::server::database::LinkMetadata> {
        self.link_metadata_with(&self.config.field)
    }

    /// Like [`Self::link_metadata`] but derives DBF type and element
    /// count from a caller-supplied `field` path instead of this
    /// link's `self.config.field`.
    ///
    /// the registry can return a cached INP `PvaLink` whose
    /// `config.field` belongs to whichever caller opened it first, so
    /// two INP links to the same remote PV with different `field`
    /// options would otherwise report the same DBF type / element
    /// count. The resolver passes the caller's own parsed `field`
    /// (pvxs `pvaGetDBFtype` reads the per-link `fld_value`,
    /// `pvxs/ioc/pvalink_lset.cpp:199`).
    pub fn link_metadata_with(
        &self,
        field: &str,
    ) -> Option<epics_base_rs::server::database::LinkMetadata> {
        use epics_base_rs::server::database::LinkMetadata;

        // same gate as the value/timestamp getters — a
        // disconnected monitor link must not surface its stale latched
        // display/control/valueAlarm metadata, DBF type or element
        // count. pvxs's `CHECK_VALID` (`valid() = connected && root`)
        // makes every metadata getter (`pvaGetGraphicLimits`,
        // `pvaGetDBFtype`, …) a no-op while disconnected even though
        // the NT snapshot is retained.
        if self.monitor_disconnected_stale() {
            return None;
        }

        let root = self.latest.lock().clone()?;
        let shape = link_shape_of(&root, field);

        // display / control / valueAlarm are read from the selected
        // metadata root, NOT the top-level root. pvxs derives `fld_meta`
        // from the same selected root as `fld_value`: when `fieldName`
        // is non-empty, `root = lchan->root[fieldName]` and every
        // `fld_meta["display.*"]` / `["control.*"]` / `["valueAlarm.*"]`
        // is resolved relative to that selected root
        // (`pvxs/ioc/pvalink_link.cpp:90-110`,
        // `pvxs/ioc/pvalink_lset.cpp:444-540`). A link selecting a
        // nested member must expose that member's engineering units,
        // precision and graphic/control/alarm limits — not the
        // container's. A scalar/array field selection has no nested
        // metadata sub-structures, so its metadata root is empty.
        let meta_root = match select_target(&root, field) {
            s @ PvField::Structure(_) => s,
            _ => &NULL_FIELD,
        };
        let graphic_limits = limit_pair(meta_root, "display.limitLow", "display.limitHigh");
        let control_limits = limit_pair(meta_root, "control.limitLow", "control.limitHigh");
        let alarm_limits = {
            let lolo = scalar_as_f64(extract_field(meta_root, "valueAlarm.lowAlarmLimit"));
            let lo = scalar_as_f64(extract_field(meta_root, "valueAlarm.lowWarningLimit"));
            let hi = scalar_as_f64(extract_field(meta_root, "valueAlarm.highWarningLimit"));
            let hihi = scalar_as_f64(extract_field(meta_root, "valueAlarm.highAlarmLimit"));
            match (lolo, lo, hi, hihi) {
                // pvxs writes each of the four buffers independently
                // and leaves a missing one untouched; we only surface
                // the alarm-limit set when at least one is present,
                // defaulting the absent ones to 0.0 to mirror a
                // record's zero-initialised limit fields.
                (None, None, None, None) => None,
                (a, b, c, d) => Some((
                    a.unwrap_or(0.0),
                    b.unwrap_or(0.0),
                    c.unwrap_or(0.0),
                    d.unwrap_or(0.0),
                )),
            }
        };
        let precision =
            scalar_as_f64(extract_field(meta_root, "display.precision")).map(|p| p as i16);
        let units = string_field(meta_root, "display.units");
        let description = string_field(meta_root, "display.description");

        Some(LinkMetadata {
            dbf_type: shape.dbf_type,
            element_count: shape.element_count,
            graphic_limits,
            control_limits,
            alarm_limits,
            precision,
            units,
            description,
        })
    }

    /// [`Self::link_metadata_with`]'s DBF type and element count alone,
    /// under the same gate, allocating nothing.
    pub fn link_shape_with(&self, field: &str) -> Option<LinkShape> {
        if self.monitor_disconnected_stale() {
            return None;
        }
        let root = self.latest.lock().clone()?;
        Some(link_shape_of(&root, field))
    }

    /// Test-only constructor: build a [`PvaLink`] with no monitor, up when
    /// `cached` stands in for the monitor's first value. Lets the unit tests
    /// exercise the cache-reading accessors (`link_alarm_severity`,
    /// `alarm_message`, `try_read_cached`) and the defer queue
    /// without standing up a PVA server.
    #[cfg(test)]
    pub(crate) fn for_test(config: PvaLinkConfig, cached: Option<PvField>) -> Self {
        let (link, channel) = Self::for_test_with_monitor_flag(config, cached);
        if link.latest.lock().is_some() {
            channel.up();
        }
        link
    }

    /// Test-only constructor: build a [`PvaLink`] around a
    /// caller-supplied [`PvaClient`] (typically one pinned at a test
    /// `PvaServer` address). Lets a server-backed test exercise the
    /// real `write` / `write_pv_field` wire paths without UDP
    /// discovery.
    ///
    /// The link is marked CONNECTED:
    /// a link built around a live, server-pinned client stands in for
    /// one whose channel monitor has already delivered its first event,
    /// so the OUT-write disconnect gate (`stage_and_flush`) lets non-retry
    /// writes through to the real wire path. A test wanting the
    /// disconnected case uses [`Self::for_test`] (no client) or
    /// [`Self::for_test_with_monitor_flag`] with the flag left false.
    #[cfg(test)]
    pub(crate) fn for_test_with_client(config: PvaLinkConfig, client: PvaClient) -> Self {
        let (mut link, channel) = Self::for_test_with_monitor_flag(config, None);
        link.client = client;
        channel.up();
        link
    }

    /// Test-only constructor for a link whose live-connection flag is
    /// externally controllable (INP+monitor or OUT). Returns the link
    /// plus the shared [`Connection`] so a test can simulate the
    /// re-subscribe loop's connect / event / disconnect transitions
    /// (B-pvalink-restart) without standing up a PVA server. For an OUT
    /// link, setting the flag `true` stands in for the channel monitor
    /// having connected, so the `stage_and_flush` disconnect gate lets
    /// non-retry writes stage (offline staging/coalescing tests).
    #[cfg(test)]
    pub(crate) fn for_test_with_monitor_flag(
        config: PvaLinkConfig,
        cached: Option<PvField>,
    ) -> (Self, Arc<Connection>) {
        let client = PvaClient::builder().timeout(Duration::from_secs(1)).build();
        let flag = Arc::new(Connection::default());
        let link = Self {
            monitor: OnceLock::new(),
            scans: OwedScans::cell(config.queue_size),
            config,
            client,
            latest: Arc::new(Mutex::new(cached.map(Arc::new))),
            channel: flag.clone(),
            snaps: Arc::default(),
        };
        (link, flag)
    }

    /// Test-only: wait for the channel's put, and any it restarts, to end;
    /// a write with no waiter returns before it does.
    #[cfg(test)]
    pub(crate) async fn put_landed(&self) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while self.put_in_flight() {
            assert!(std::time::Instant::now() < deadline, "the put never ended");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Test-only: stamp the disconnect-event time the monitor task
    /// would record on a live circuit drop, so a disconnect-stale
    /// `time_stamp` read can be exercised without a real subscription
    /// transition.
    #[cfg(test)]
    pub(crate) fn record_disconnect_time_for_test(&self, secs: i64, nsec: i32) {
        self.snaps.lock().disconnect((secs, nsec));
    }

    /// Test-only: the monitor's delivery of `value`.
    #[cfg(test)]
    pub(crate) fn set_latest_for_test(&self, value: PvField) {
        *self.latest.lock() = Some(Arc::new(value));
    }

    /// Test-only: [`Self::start_monitor`] has run.
    #[cfg(test)]
    pub(crate) fn monitor_started(&self) -> bool {
        self.monitor.get().is_some()
    }

    /// Test-only: the scan a monitor update owes.
    #[cfg(test)]
    pub(crate) fn owe_scan_for_test(&self) {
        owe_scan(&self.scans);
    }

    #[cfg(test)]
    pub(crate) fn owes_scans_for_test(&self) -> bool {
        self.scans.body().word.load(Ordering::Acquire) & OWED != 0
    }

    /// Test-only: the monitor task seeing its subscription end.
    #[cfg(test)]
    pub(crate) fn disconnect_for_test(&self) {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a test disconnects on its reactor");
        inp_disconnect_scan(
            &self.channel,
            &reactor,
            &self.client,
            &self.config.pv_name,
            &self.snaps,
            &self.scans,
        );
    }

    /// Test-only: the monitor task seeing a value, on the current reactor.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn connect_for_test(&self) {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a test connects on its reactor");
        inp_connect(
            &self.channel,
            &self.latest,
            PvField::Null,
            &reactor,
            &self.client,
            &self.config.pv_name,
        );
    }
}

/// True iff a [`crate::PvaError`] indicates the upstream is currently
/// unreachable (as opposed to a value-level rejection). Used to
/// decide whether a `retry` link should queue the Put (B4).
///
/// pvxs gates `retry` on `!pvaLink::valid()` — "the channel is not
/// connected" — so the classification here mirrors that: I/O errors,
/// timeouts, refused connections, an unresolved channel, and the
/// search-failure (`no servers found`) case all mean "not connected
/// yet", and a `retry` link queues the Put for replay on connect. A
/// genuine value rejection (`InvalidValue`, `Decode`) is not a
/// disconnect — retrying it would fail identically.
fn is_disconnect(e: &crate::error::PvaError) -> bool {
    use crate::error::PvaError;
    match e {
        PvaError::Io(_)
        | PvaError::Timeout
        | PvaError::ChannelNotFound(_)
        | PvaError::ConnectionRefused
        // The explicit disconnect variant: the virtual circuit dropped
        // after connecting, so a `retry` link queues the Put for replay.
        | PvaError::Disconnected
        // This side could not allocate for an inbound message and shed the
        // circuit rather than aborting the IOC (`epics-pva-rs` peer_buf).
        // The channel is down afterwards exactly as if the peer had closed
        // it, so it classifies with the transport failures, not with the
        // value rejections — a `retry` link queues for replay on reconnect.
        | PvaError::ResourceExhausted(_) => true,
        // The client reports a failed name search as a Protocol
        // error ("no servers found for PV ..."); that is a
        // not-connected condition, not a protocol violation. A
        // create_channel rejection ("create_channel(X) failed: unknown
        // PV") is the same "unresolved channel" condition expressed by
        // a pinned server that lacks the PV — the channel could not be
        // established, so a `retry` link queues for replay once the PV
        // appears (the UDP-search form, "no servers found", already
        // maps here). Mirrors `ChannelNotFound` above.
        PvaError::Protocol(msg) => {
            let m = msg.to_ascii_lowercase();
            m.contains("no servers found")
                || m.contains("not connected")
                || m.contains("disconnect")
                || m.contains("create_channel")
                || m.contains("unknown pv")
        }
        PvaError::InvalidValue(_) | PvaError::Decode(_) => false,
        // an interrupted *wait* is not a disconnect. The
        // channel stays connected and the underlying Put keeps running,
        // recoverable by a later `wait` (`epics-pva-rs` error.rs:11-16) —
        // it is neither a "not connected yet" condition nor a value
        // rejection. A `retry` link must NOT queue it: the original Put
        // is still in flight, so replaying on the next connect would
        // duplicate the write.
        PvaError::Interrupted => false,
        // `RemoteError` is a server-side rejection on a *connected*
        // channel (not transport-down); `Finished` / `Connected` are
        // lifecycle sentinels, never a "not connected yet" condition. A
        // `retry` link must not queue on any of them — the server has
        // already answered, or the channel is up.
        PvaError::RemoteError(_) | PvaError::Finished | PvaError::Connected => false,
    }
}

/// Build the pvRequest for an OUT PUT operation from the link's
/// [`ProcMode`] and the caller's `block` argument. Mirrors pvxs
/// `pvxs/ioc/pvalink_channel.cpp:28-47` (putReq template) + `220-263` (runtime
/// process/block computation):
///   - `record._options.process` ← [`ProcMode::put_process_request`]
///     (`Default → "passive"`, `Npp → "false"`, `Pp`/`Cp`/`Cpp → "true"`)
///   - `block`                   → `"true"` / `"false"` (pvxs `wait`)
///
/// the process value is the three-way wire string the
/// `ProcMode` enum derives, not a two-way bool, so `Default` and `Npp`
/// stay distinct and `Cp`/`Cpp` can request remote processing on PUT.
fn build_put_request(proc: ProcMode, block: bool) -> PvRequestExpr {
    PvRequestExpr {
        fields: vec![],
        // `pvxs/ioc/pvalink_channel.cpp:35-36`: `String("process")` carries
        // the "true"/"false"/"passive" word; `Bool("block")` is a typed
        // boolean. Match those wire types exactly.
        record_options: vec![
            (
                "process".to_string(),
                ScalarValue::String(proc.put_process_request().into()),
            ),
            ("block".to_string(), ScalarValue::Boolean(block)),
        ],
        field_options: vec![],
    }
}

/// Resolve the combined `record._options.process` mode across all
/// fields participating in one PUT. Mirrors pvxs
/// `pvxs/ioc/pvalink_channel.cpp:257-263`: PP/CP/CPP force processing
/// (`"true"`) over NPP (`"false"`); a bare `Default` leaves the remote
/// default (`"passive"`). PP wins when both PP and NPP are present.
fn combine_proc(modes: impl Iterator<Item = ProcMode>) -> ProcMode {
    let mut any_process = false;
    let mut any_npp = false;
    for m in modes {
        match m {
            ProcMode::Pp | ProcMode::Cp | ProcMode::Cpp => any_process = true,
            ProcMode::Npp => any_npp = true,
            ProcMode::Default => {}
        }
    }
    if any_process {
        ProcMode::Pp
    } else if any_npp {
        ProcMode::Npp
    } else {
        ProcMode::Default
    }
}

/// The kind of processing that has as much processed as each of two DATAs
/// asked, where [`combine_proc`] has the links of one speak for it: `NPP` over
/// `passive`.
fn as_much(a: ProcMode, b: ProcMode) -> ProcMode {
    match (a, b) {
        (ProcMode::Npp, other) | (other, ProcMode::Npp) => other,
        (ProcMode::Default, other) | (other, ProcMode::Default) => other,
        _ => ProcMode::Pp,
    }
}

/// build the pvRequest for a pvalink channel's monitor (pvxs
/// `makeRequest()`, whichever links attach to the channel).
///
/// pvxs `pvaLink::makeRequest` (`pvxs/ioc/pvalink_link.cpp:49-65`) ALWAYS
/// emits three fields on every pvalink monitor request:
///
///   - `record._options.pipeline`  — boolean, honors `cfg.pipeline`
///   - `record._options.atomic`    — hard-coded `true` (forces the
///     remote QSRV/group to assemble atomic snapshots even when the
///     local pvalink isn't part of an atomic scan batch — these are
///     related but distinct concepts).
///   - `record._options.queueSize` — int, defaults to 4 even when
///     no other option requires negotiation.
///
/// The earlier Rust path returned `None` for the default monitor,
/// so a no-options INP link sent no pvRequest and the remote server
/// fell back to its own defaults — including possibly non-atomic
/// snapshots and a different queue depth. Match pvxs by always
/// returning a request with all three fields populated.
fn monitor_request(config: &PvaLinkConfig) -> Option<crate::pv_request::PvRequestExpr> {
    let mut req = crate::pv_request::PvRequestExpr::default();
    // `pvxs/ioc/pvalink_link.cpp:56-65 makeRequest`: `Bool("pipeline")`,
    // `Bool("atomic")`, `UInt32("queueSize")` — typed, not strings.
    req.record_options.push((
        "pipeline".to_string(),
        ScalarValue::Boolean(config.pipeline),
    ));
    // `pvxs/ioc/pvalink_link.cpp:64`: forced true on the remote request,
    // independent of `cfg.atomic` (the local scan-batch flag).
    req.record_options
        .push(("atomic".to_string(), ScalarValue::Boolean(true)));
    req.record_options.push((
        "queueSize".to_string(),
        ScalarValue::UInt(u32::try_from(config.queue_size.max(1)).unwrap_or(u32::MAX)),
    ));
    Some(req)
}

/// Select the link's *target* from the remote root, following pvxs's
/// `pvaLink::onTypeChange()` rule (`pvxs/ioc/pvalink_link.cpp:90-110`):
/// an empty `field` selects the top-level root (`lchan->root`); a
/// non-empty `field` selects `root[field]` (a dotted path navigates
/// through nested structures). The target is the basis both for the
/// value (see [`select_link_value`]) and for the display / control /
/// valueAlarm metadata.
fn select_target<'v>(root: &'v PvField, field: &str) -> &'v PvField {
    if field.is_empty() {
        return root;
    }
    field_at(root, field).unwrap_or_else(|met| dotted_field(root, field).unwrap_or(met))
}

/// The field the text `field` means by a member whose own name holds a dot.
#[cold]
fn dotted_field<'v>(root: &'v PvField, field: &str) -> Option<&'v PvField> {
    fn members(value: &PvField) -> Option<&[(String, PvField)]> {
        value.deref_selected().members()
    }
    let pieces = [field];
    let mut parts = TextParts::of(&pieces);
    let head = parts.next()?;
    member_of_text(members(root)?, head, parts, &members, &mut |_, _| ())
        .map(PvField::deref_selected)
}

/// What a path that names no field selects.
static NULL_FIELD: PvField = PvField::Null;

/// The DBF type and element count of the value `field` selects from `root`
/// ([`select_link_value`]): pvxs `pvaGetDBFtype` / `pvaGetElements` read
/// `fld_value` (`pvxs/ioc/pvalink_lset.cpp:199-258`).
fn link_shape_of(root: &PvField, field: &str) -> LinkShape {
    let value_field = select_link_value(root, field);
    LinkShape {
        dbf_type: link_dbf_type(value_field),
        element_count: link_element_count(value_field),
    }
}

/// Select the link's *value* from the remote root, following pvxs's
/// `pvaGetDBFtype` / `onTypeChange` rule
/// (`pvxs/ioc/pvalink_lset.cpp:199-240`, `pvxs/ioc/pvalink_link.cpp:90-110`):
/// after [`select_target`] picks the target, if that target is itself
/// a structure (an NTScalar/NTScalarArray) its `.value` child is the
/// value; otherwise the selected target *is* the value (a top-level
/// or sub-field scalar/array).
///
/// For the default empty `field` on an NTScalar this yields `root.value`
/// — identical to the former hard-coded `field="value"`; the new
/// behavior is that a top-level non-structure value (a bare scalar/array
/// PV) is selected directly instead of being searched for a non-existent
/// `value` child, and that an explicitly selected sub-structure drills
/// into its own `.value`.
fn select_link_value<'v>(root: &'v PvField, field: &str) -> &'v PvField {
    // A selected union / non-empty variant resolves to its concrete
    // member before the value is read — pvxs `value.lookup("->")`
    // (`pvxs/ioc/pvalink_lset.cpp:278-279`); the NTNDArray `value` member is a
    // discriminated union. `deref_selected` is idempotent on plain
    // structures/scalars, so the NTScalar `.value` path is unchanged.
    match select_target(root, field).deref_selected() {
        PvField::Structure(s) => s
            .get_field("value")
            .map_or(&NULL_FIELD, PvField::deref_selected),
        other => other,
    }
}

/// Walk a dotted field path through a [`PvField`] and return the leaf value.
///
/// A selected union / non-empty variant is dereferenced to its concrete
/// member at every descent step and at the leaf (pvxs `lookup("->")`),
/// so a path that crosses an NTNDArray-style union resolves to the
/// active member instead of stopping at the union.
fn extract_field<'v>(root: &'v PvField, path: &str) -> &'v PvField {
    field_at(root, path).unwrap_or_else(|met| met)
}

/// [`extract_field`], what it returns for a path that names no field an `Err`.
fn field_at<'v>(root: &'v PvField, path: &str) -> Result<&'v PvField, &'v PvField> {
    if path.is_empty() {
        return Ok(root.deref_selected());
    }
    let mut cursor = root;
    for segment in path.split('.') {
        cursor = match cursor.deref_selected() {
            PvField::Structure(s) => s.get_field(segment).ok_or(&NULL_FIELD)?,
            other => return Err(other),
        };
    }
    Ok(cursor.deref_selected())
}

fn scalar_as_f64(field: &PvField) -> Option<f64> {
    match field {
        PvField::Scalar(sv) => scalar_value_to_f64(sv),
        PvField::Structure(s) => s.get_value().and_then(scalar_value_to_f64),
        _ => None,
    }
}

/// pvxs `Value::as<double>()`: a string is `parseTo<double>`
/// (`data.cpp:455`), and one that does not parse has no value.
fn scalar_value_to_f64(v: &ScalarValue) -> Option<f64> {
    Some(match v {
        ScalarValue::Boolean(b) => {
            if *b {
                1.0
            } else {
                0.0
            }
        }
        ScalarValue::Byte(x) => *x as f64,
        ScalarValue::UByte(x) => *x as f64,
        ScalarValue::Short(x) => *x as f64,
        ScalarValue::UShort(x) => *x as f64,
        ScalarValue::Int(x) => *x as f64,
        ScalarValue::UInt(x) => *x as f64,
        ScalarValue::Long(x) => *x as f64,
        ScalarValue::ULong(x) => *x as f64,
        ScalarValue::Float(x) => *x as f64,
        ScalarValue::Double(x) => *x,
        ScalarValue::String(s) => {
            return crate::pvdata::convert::parse_to_f64(&s.as_str_lossy()).ok();
        }
    })
}

/// The shape of the target field at `at` in `intro`: [`link_shape_of`] of its
/// value, but that an array is one at any length.
fn target_shape(intro: &FieldDesc, at: &Place<'_>) -> LinkShape {
    fn is_state(desc: &FieldDesc, bit: usize) -> bool {
        let FieldDesc::Structure { struct_id, fields } = desc else {
            return false;
        };
        match member_with_bit(fields, bit) {
            Some((at, 0)) => struct_id == "enum_t" && fields[at].0 == "index",
            Some((at, bit)) => is_state(&fields[at].1, bit),
            None => false,
        }
    }
    let (dbf_type, count) = match at.desc {
        _ if is_state(intro, at.bits.start) => (LinkDbfType::Enum, 1),
        FieldDesc::Scalar(t) => (scalar_dbf_type(*t), 1),
        FieldDesc::ScalarArray(t) => (scalar_dbf_type(*t), i64::MAX),
        _ => (LinkDbfType::Long, 1),
    };
    LinkShape {
        dbf_type: Some(dbf_type),
        element_count: Some(count),
    }
}

fn scalar_dbf_type(t: ScalarType) -> LinkDbfType {
    match t {
        ScalarType::Byte => LinkDbfType::Char,
        ScalarType::UByte => LinkDbfType::UChar,
        ScalarType::Short => LinkDbfType::Short,
        ScalarType::UShort => LinkDbfType::UShort,
        ScalarType::Int => LinkDbfType::Long,
        ScalarType::UInt => LinkDbfType::ULong,
        ScalarType::Long => LinkDbfType::Int64,
        ScalarType::ULong => LinkDbfType::UInt64,
        ScalarType::Float => LinkDbfType::Float,
        ScalarType::Double => LinkDbfType::Double,
        ScalarType::String => LinkDbfType::String,
        // No DBF type: the `default:` arm of pvxs's `pvaGetDBFtype`.
        ScalarType::Boolean => LinkDbfType::Long,
    }
}

/// Map the cached NT value at the link's field path to a DBF type,
/// mirroring pvxs `pvaGetDBFtype` (`pvxs/ioc/pvalink_lset.cpp:199`).
///
/// An NT `enum_t` structure (an `index` integer + `choices` string
/// array) maps to `Enum`; a scalar / scalar array maps by element
/// type. Every other *connected* value shape — an unknown structure, a
/// `Null`/missing selected field, a null union — maps to `Long`, the
/// `default:` arm of pvxs `pvaGetDBFtype` (`pvxs/ioc/pvalink_lset.cpp:199-240`),
/// which returns `DBF_LONG` for any unmappable value type. This getter
/// is only reached for a connected link (the caller gates on the
/// disconnect/no-cache case and returns no metadata at all), so it
/// never returns `None`: `None` from the lset means "not connected",
/// `Some(Long)` means "connected but unmappable".
fn link_dbf_type(value_field: &PvField) -> Option<LinkDbfType> {
    // Follow a selected union / non-empty variant to its concrete member
    // first — pvxs reads `fld_value.lookup("->")` for an Any/Union value
    // (`pvxs/ioc/pvalink_lset.cpp:278-279`). Idempotent on plain scalars/arrays.
    let value_field = value_field.deref_selected();

    let from_scalar = |sv: &ScalarValue| Some(scalar_dbf_type(sv.scalar_type()));

    match value_field {
        PvField::Scalar(sv) => from_scalar(sv),
        // An empty generic array has lost its element type; a connected
        // link still reports a type, so fall back to the pvxs default.
        PvField::ScalarArray(arr) => arr
            .first()
            .and_then(from_scalar)
            .or(Some(LinkDbfType::Long)),
        PvField::ScalarArrayTyped(arr) => Some(scalar_dbf_type(arr.scalar_type())),
        PvField::Structure(s) => {
            // NTEnum: pvxs maps a struct with an integer `index` and a
            // `choices` string array to `DBF_ENUM`.
            let has_index = matches!(
                s.get_field("index"),
                Some(PvField::Scalar(
                    ScalarValue::Byte(_)
                        | ScalarValue::UByte(_)
                        | ScalarValue::Short(_)
                        | ScalarValue::UShort(_)
                        | ScalarValue::Int(_)
                        | ScalarValue::UInt(_)
                        | ScalarValue::Long(_)
                        | ScalarValue::ULong(_)
                ))
            );
            let has_choices = matches!(
                s.get_field("choices"),
                Some(PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_))
            );
            if has_index && has_choices {
                Some(LinkDbfType::Enum)
            } else {
                // A struct carrying a `value` sub-field (an NT struct)
                // — recurse into `value` so a link with an empty
                // field path still resolves the DBF type, matching
                // pvxs's "if fieldName empty, use top struct value". An
                // unknown struct with no mappable `value` is the
                // connected-but-unmappable case → `Long`.
                Some(
                    s.get_field("value")
                        .and_then(link_dbf_type)
                        .unwrap_or(LinkDbfType::Long),
                )
            }
        }
        // Null, a missing selected field, a null union — connected but
        // unmappable → pvxs `pvaGetDBFtype` default `DBF_LONG`.
        _ => Some(LinkDbfType::Long),
    }
}

/// Element count for the cached NT value at the link's field path:
/// the array length, or `1` for a scalar. Mirrors pvxs
/// `pvaGetElements` (`pvxs/ioc/pvalink_lset.cpp:242-257`), whose
/// non-array branch sets `*nelements = 1`. Like [`link_dbf_type`] this
/// getter is only reached for a connected link, so every connected
/// non-array / unmappable shape reports `1` and `None` is reserved for
/// "not connected".
fn link_element_count(value_field: &PvField) -> Option<i64> {
    // Selected union / non-empty variant → concrete member first, so an
    // NTNDArray union reports the active array's length, not the union
    // (pvxs `lookup("->")`, `pvxs/ioc/pvalink_lset.cpp:278-279`). Idempotent.
    match value_field.deref_selected() {
        PvField::Scalar(_) => Some(1),
        PvField::ScalarArray(arr) => Some(arr.len() as i64),
        PvField::ScalarArrayTyped(arr) => Some(arr.len() as i64),
        // NT struct: count the `value` sub-field (NTEnum index → 1); a
        // struct with no `value` is a connected non-array shape → 1.
        PvField::Structure(s) => s.get_field("value").map_or(Some(1), link_element_count),
        // Null / missing field / null union — connected, one element.
        _ => Some(1),
    }
}

/// Read a `(lo, hi)` limit pair from two dotted NT paths. Returns
/// `None` only when *neither* path resolves to a scalar — a missing
/// half defaults to `0.0`, mirroring pvxs leaving an unwritten
/// `*lo`/`*hi` buffer untouched against a record's zero-initialised
/// limit field.
fn limit_pair(root: &PvField, lo_path: &str, hi_path: &str) -> Option<(f64, f64)> {
    let lo = scalar_as_f64(extract_field(root, lo_path));
    let hi = scalar_as_f64(extract_field(root, hi_path));
    match (lo, hi) {
        (None, None) => None,
        (l, h) => Some((l.unwrap_or(0.0), h.unwrap_or(0.0))),
    }
}

/// Read a dotted NT path that should hold a string scalar. Empty
/// strings are treated as "absent" so an NT value that carries an
/// empty `display.units` does not override a record's local EGU.
fn string_field(root: &PvField, path: &str) -> Option<String> {
    match extract_field(root, path) {
        PvField::Scalar(ScalarValue::String(s)) if !s.is_empty() => Some(s.to_string()),
        _ => None,
    }
}

#[cfg(test)]
trait OnePut {
    /// The channel's or the second, where a test has it start one alone.
    fn one_put(self) -> Option<Sending>;
}

#[cfg(test)]
impl OnePut for Sendings {
    fn one_put(self) -> Option<Sending> {
        let [first, last] = self;
        assert!(first.is_none() || last.is_none(), "two puts start");
        first.or(last)
    }
}

#[cfg(test)]
mod outbox_model;
#[cfg(test)]
mod overlapping_puts;
#[cfg(test)]
mod put_turns;
#[cfg(test)]
mod type_changes;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::PvStructure;

    /// pvxs reads a string field as a double with `parseTo<double>`
    /// (`data.cpp:455`); one that does not parse is no number at all.
    #[test]
    fn a_string_reads_as_parse_to_double() {
        let s = |t: &str| PvField::Scalar(ScalarValue::String(t.into()));
        assert_eq!(scalar_as_f64(&s(" 0x10")), Some(16.0));
        assert_eq!(scalar_as_f64(&s("abc")), None);
    }

    /// A pvxlink worker and a pass on it running `scan`.
    fn pvxlink_pass(
        scan: impl Fn() + Send + Sync + 'static,
    ) -> (
        epics_base_rs::runtime::background::DedicatedExecutor,
        ScanPass,
    ) {
        let worker = epics_base_rs::runtime::background::DedicatedExecutor::new(
            "pvxlink-test",
            epics_base_rs::runtime::task::ThreadPriority::Medium,
            1,
        )
        .unwrap();
        let pass = ScanPass {
            worker: worker.handle(),
            scan: Box::new(scan),
        };
        (worker, pass)
    }

    /// A pvxlink worker and a pass on it that reports each scan it runs.
    fn reported_pass() -> (
        epics_base_rs::runtime::background::DedicatedExecutor,
        ScanPass,
        std::sync::mpsc::Receiver<()>,
    ) {
        let (ran, runs) = std::sync::mpsc::channel();
        let (worker, pass) = pvxlink_pass(move || {
            let _ = ran.send(());
        });
        (worker, pass, runs)
    }

    /// `Q` triggers queue and the ones past them coalesce into one scan,
    /// counted (EPICS `db_queue_event_log`, `dbEvent.c:812-827`); what was
    /// owed before the bind runs on it, a trigger after it runs too, and a
    /// second bind is dropped.
    #[test]
    fn owed_scans_queue_to_q_coalesce_past_it_and_run_on_the_first_bind() {
        let link = PvaLink::for_test(
            PvaLinkConfig {
                queue_size: 2,
                ..inp_cfg(SevrMode::Nms)
            },
            None,
        );
        for _ in 0..4 {
            link.owe_scan_for_test();
        }
        assert_eq!(link.monitor_overrun_count(), 2);

        let (worker, pass, runs) = reported_pass();
        link.bind_scan_pass(pass);
        let (_rebound_worker, rebound, rebound_runs) = reported_pass();
        link.bind_scan_pass(rebound);
        let wait = || runs.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        for _ in 0..3 {
            wait();
        }
        link.owe_scan_for_test();
        wait();
        drop(worker);
        assert!(runs.try_recv().is_err(), "each owed scan runs once");
        assert!(rebound_runs.try_recv().is_err(), "a second bind is dropped");
    }

    /// pvxs `run()` pushes the channel back on `linkGlobal->queue` after one
    /// event (`pvalink_channel.cpp:436-441`).
    #[test]
    fn the_second_owed_scan_runs_behind_what_the_worker_has_queued() {
        use epics_base_rs::runtime::task::CallbackPriority;
        let link = PvaLink::for_test(
            PvaLinkConfig {
                queue_size: 2,
                ..inp_cfg(SevrMode::Nms)
            },
            None,
        );
        link.owe_scan_for_test();
        link.owe_scan_for_test();

        let (ran, order) = std::sync::mpsc::channel();
        let other = ran.clone();
        let (_worker, pass) = pvxlink_pass(move || {
            let _ = ran.send("scan");
        });
        let worker = pass.worker.clone();
        let (release, held) = std::sync::mpsc::channel::<()>();
        let hold = Box::new(move || {
            let _ = held.recv();
        });
        worker.request(CallbackPriority::Medium, hold).unwrap();
        link.bind_scan_pass(pass);
        let other = Box::new(move || {
            let _ = other.send("other");
        });
        worker.request(CallbackPriority::Medium, other).unwrap();
        drop(release);
        let ran: Vec<_> = (0..3)
            .map(|_| order.recv_timeout(fact_budget::FACT_BUDGET).unwrap())
            .collect();
        assert_eq!(ran, ["scan", "other", "scan"]);
    }

    #[test]
    fn extract_top_level_value() {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.5))));
        let root = PvField::Structure(s);
        let v = extract_field(&root, "value");
        match v {
            PvField::Scalar(ScalarValue::Double(d)) => assert_eq!(*d, 1.5),
            other => panic!("got {other:?}"),
        }
    }

    #[test]
    fn extract_nested_field() {
        let mut alarm = PvStructure::new("alarm_t");
        alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(2))));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        let root = PvField::Structure(root);
        let value = extract_field(&root, "alarm.severity");
        assert!(matches!(value, PvField::Scalar(ScalarValue::Int(2))));
    }

    #[test]
    fn missing_field_returns_null() {
        let s = PvStructure::new("epics:nt/NTScalar:1.0");
        let s = PvField::Structure(s);
        let v = extract_field(&s, "nope");
        assert!(matches!(v, PvField::Null));
    }

    /// pvxs selected-root rule (`select_link_value`,
    /// `pvxs/ioc/pvalink_link.cpp:90-110`): empty field selects the top-level
    /// value (`.value` for a structure, else the root itself); a
    /// non-empty field selects `root[field]` then `.value` if that is a
    /// structure. Default `field=""` on an NTScalar still yields the
    /// scalar, but a bare top-level value is now selected directly
    /// instead of being searched for a missing `value` child.
    #[test]
    fn select_link_value_follows_pvxs_selected_root_rule() {
        // NTScalar, empty field → .value.
        let mut nt = PvStructure::new("epics:nt/NTScalar:1.0");
        nt.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(2.5))));
        let nt = PvField::Structure(nt);
        assert!(matches!(
            select_link_value(&nt, ""),
            PvField::Scalar(ScalarValue::Double(d)) if *d == 2.5
        ));
        // explicit field="value" yields the same scalar.
        assert!(matches!(
            select_link_value(&nt, "value"),
            PvField::Scalar(ScalarValue::Double(d)) if *d == 2.5
        ));

        // Bare top-level scalar (PV whose root is not an NT structure):
        // empty field selects the scalar itself, not a missing child.
        let bare = PvField::Scalar(ScalarValue::Long(7));
        assert!(matches!(
            select_link_value(&bare, ""),
            PvField::Scalar(ScalarValue::Long(7))
        ));

        // Non-empty field selecting a nested structure drills into its
        // own `.value`.
        let mut sub = PvStructure::new("epics:nt/NTScalar:1.0");
        sub.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Long(42))));
        let mut outer = PvStructure::new("some_t");
        outer.fields.push(("sub".into(), PvField::Structure(sub)));
        let outer = PvField::Structure(outer);
        assert!(matches!(
            select_link_value(&outer, "sub"),
            PvField::Scalar(ScalarValue::Long(42))
        ));
    }

    /// `link_metadata` derives the DBF type from the selected value. A
    /// link whose `field` selects a nested NTScalar-shaped structure
    /// must report that structure's `.value` DBF type.
    #[test]
    fn link_metadata_dbf_drills_selected_substructure_value() {
        use epics_base_rs::server::database::LinkDbfType;

        let mut sub = PvStructure::new("epics:nt/NTScalar:1.0");
        sub.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Long(42))));
        let mut outer = PvStructure::new("some_t");
        outer.fields.push(("sub".into(), PvField::Structure(sub)));

        let cfg = PvaLinkConfig {
            field: "sub".to_string(),
            ..PvaLinkConfig::defaults_for("META:PV", LinkDirection::Inp)
        };
        let link = PvaLink::for_test(cfg, Some(PvField::Structure(outer)));
        let meta = link.link_metadata().expect("metadata present");
        // PVA `long` → DBF Int64 (full 64-bit width); the point is that
        // a DBF type is derived at all, from the sub-structure's .value.
        assert_eq!(
            meta.dbf_type,
            Some(LinkDbfType::Int64),
            "DBF type must come from the selected sub-structure's .value"
        );
    }

    /// An NTNDArray carries its pixels in a discriminated `value` union
    /// (pvxs `nt.cpp:208-220`; `testNTNDArray` writes `value->floatValue`).
    /// A pvalink reading it must follow the union to its active member —
    /// pvxs `value.lookup("->")` (`pvxs/ioc/pvalink_lset.cpp:278-279`) — so the
    /// field-path extraction, DBF-type mapping and element-count mapping
    /// all resolve `floatValue`, not the opaque union.
    #[test]
    fn ntndarray_union_value_reads_through_selected_member() {
        use epics_base_rs::server::database::LinkDbfType;

        let mut nd = PvStructure::new("epics:nt/NTNDArray:1.0");
        nd.fields.push((
            "value".into(),
            PvField::Union {
                // exact discriminant index is immaterial to the deref
                // (any `selector >= 0` selects the active member).
                selector: 9,
                variant_name: "floatValue".into(),
                value: Box::new(PvField::scalar_array_float(vec![1.5f32, 2.5, 3.5])),
            },
        ));
        // monitor=true so the sync cached-read accessor is live; the
        // for_test link reports connected (a cached value is present).
        let cfg = PvaLinkConfig {
            monitor: true,
            ..PvaLinkConfig::defaults_for("ND:PV", LinkDirection::Inp)
        };
        let link = PvaLink::for_test(cfg, Some(PvField::Structure(nd)));

        // field-path extraction follows the union to its active member.
        let selected = link
            .try_read_cached_with_field("")
            .expect("cached value present");
        assert_eq!(
            selected,
            PvField::scalar_array_float(vec![1.5f32, 2.5, 3.5]),
            "selected value must be the union's active floatValue member"
        );

        // DBF type / element count map the dereferenced array, not the
        // union.
        let meta = link.link_metadata().expect("metadata present");
        assert_eq!(
            meta.dbf_type,
            Some(LinkDbfType::Float),
            "DBF type must come from the selected floatValue member"
        );
        assert_eq!(
            meta.element_count,
            Some(3),
            "element count is the active array's length"
        );
    }

    /// pvxs `pvaGetDBFtype` returns `DBF_LONG` and `pvaGetElements`
    /// returns `1` for any *connected* but unmappable value
    /// (`pvxs/ioc/pvalink_lset.cpp:199-257` default arms). The DB link API
    /// reads `None` as "not connected", so the connected fallback must be
    /// distinct from the genuine no-cache (disconnected) case, which
    /// alone yields `None`.
    #[test]
    fn connected_unmappable_value_falls_back_to_dbf_long_one_element() {
        use epics_base_rs::server::database::LinkDbfType;

        // (a) connected NT struct with no mappable `value` child.
        let mut tbl = PvStructure::new("epics:nt/NTTable:1.0");
        tbl.fields
            .push(("labels".into(), PvField::Scalar(ScalarValue::Int(1))));
        let link = PvaLink::for_test(
            PvaLinkConfig::defaults_for("U:PV", LinkDirection::Inp),
            Some(PvField::Structure(tbl)),
        );
        let meta = link.link_metadata().expect("connected → Some metadata");
        assert_eq!(
            meta.dbf_type,
            Some(LinkDbfType::Long),
            "connected unmappable struct → DBF_LONG"
        );
        assert_eq!(meta.element_count, Some(1), "connected unmappable → 1");

        // (b) connected value but the selected field is missing.
        let mut nt = PvStructure::new("epics:nt/NTScalar:1.0");
        nt.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        let link2 = PvaLink::for_test(
            PvaLinkConfig {
                field: "nonexistent".into(),
                ..PvaLinkConfig::defaults_for("U:PV", LinkDirection::Inp)
            },
            Some(PvField::Structure(nt)),
        );
        let meta2 = link2.link_metadata().expect("connected → Some metadata");
        assert_eq!(
            meta2.dbf_type,
            Some(LinkDbfType::Long),
            "connected, missing field → DBF_LONG"
        );
        assert_eq!(meta2.element_count, Some(1), "missing field → 1");

        // (c) the no-cache (disconnected) case is the only `None`.
        let link3 = PvaLink::for_test(
            PvaLinkConfig::defaults_for("U:PV", LinkDirection::Inp),
            None,
        );
        assert!(
            link3.link_metadata().is_none(),
            "no cached value → None (not connected), distinct from the fallback"
        );
    }

    /// A link whose `field` selects a nested structure must read its
    /// alarm severity, alarm message AND timestamp from that selected
    /// root — not from the top-level NT alarm/timeStamp. pvxs rebinds
    /// `root = lchan->root[fieldName]` in `onTypeChange`
    /// (`pvxs/ioc/pvalink_link.cpp:90-110`) and then resolves
    /// `fld_severity`/`fld_message`/`fld_seconds`/`fld_nanoseconds`/
    /// `fld_usertag` relative to that root
    /// (`pvxs/ioc/pvalink_lset.cpp:399-430`).
    #[test]
    fn alarm_and_timestamp_resolve_at_selected_field_root() {
        // Top-level alarm is NO_ALARM and timeStamp is secs=1; the
        // selected `member` sub-structure carries MAJOR(2)/"member hot"
        // and a distinct timeStamp secs=999, ns=7, userTag=5.
        let mut top_alarm = PvStructure::new("alarm_t");
        top_alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(0))));
        let mut top_ts = PvStructure::new("time_t");
        top_ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(1)),
        ));
        top_ts
            .fields
            .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(0))));

        let mut mem_alarm = PvStructure::new("alarm_t");
        mem_alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(2))));
        mem_alarm.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String("member hot".into())),
        ));
        let mut mem_ts = PvStructure::new("time_t");
        mem_ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(999)),
        ));
        mem_ts
            .fields
            .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(7))));
        mem_ts
            .fields
            .push(("userTag".into(), PvField::Scalar(ScalarValue::Int(5))));
        let mut member = PvStructure::new("epics:nt/NTScalar:1.0");
        member
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(7.0))));
        member
            .fields
            .push(("alarm".into(), PvField::Structure(mem_alarm)));
        member
            .fields
            .push(("timeStamp".into(), PvField::Structure(mem_ts)));

        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        root.fields
            .push(("alarm".into(), PvField::Structure(top_alarm)));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(top_ts)));
        root.fields
            .push(("member".into(), PvField::Structure(member)));
        let value = PvField::Structure(root);

        // field="member", MS: alarm/message/timestamp come from member.
        let cfg = PvaLinkConfig {
            field: "member".to_string(),
            monitor: true,
            sevr: SevrMode::Ms,
            ..PvaLinkConfig::defaults_for("SEL:PV", LinkDirection::Inp)
        };
        let link = PvaLink::for_test(cfg, Some(value.clone()));
        assert_eq!(
            link.link_alarm_severity(),
            Some(2),
            "severity must come from the selected member, not top-level NO_ALARM"
        );
        assert_eq!(
            link.alarm_message().as_deref(),
            Some("member hot"),
            "message must come from the selected member"
        );
        link.try_read_cached_with_field("member");
        assert_eq!(
            link.time_stamp("member"),
            Some((999, 7, 5)),
            "timestamp/userTag must come from the selected member"
        );

        // field="" reads the top-level root: NO_ALARM does not
        // propagate (None), and the timestamp is the top-level secs=1.
        let cfg_top = PvaLinkConfig {
            monitor: true,
            sevr: SevrMode::Ms,
            ..PvaLinkConfig::defaults_for("SEL:PV", LinkDirection::Inp)
        };
        let link_top = PvaLink::for_test(cfg_top, Some(value));
        assert_eq!(
            link_top.link_alarm_severity(),
            None,
            "top-level NO_ALARM under MS propagates nothing"
        );
        assert_eq!(link_top.alarm_message(), None);
        link_top.try_read_cached_with_field("");
        assert_eq!(
            link_top.time_stamp(""),
            Some((1, 0, 0)),
            "empty field reads the top-level timeStamp"
        );
    }

    use super::super::config::LinkDirection;
    use super::super::config::{PvaLinkConfig, SevrMode};

    /// Build an NTScalar-shaped structure with an `alarm.severity`
    /// (and optional `alarm.message`).
    fn nt_with_alarm(severity: i32, message: Option<&str>) -> PvField {
        let mut alarm = PvStructure::new("alarm_t");
        alarm.fields.push((
            "severity".into(),
            PvField::Scalar(ScalarValue::Int(severity)),
        ));
        if let Some(m) = message {
            alarm.fields.push((
                "message".into(),
                PvField::Scalar(ScalarValue::String(m.into())),
            ));
        }
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(7.0))));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        PvField::Structure(root)
    }

    fn inp_cfg(sevr: SevrMode) -> PvaLinkConfig {
        PvaLinkConfig {
            monitor: true,
            sevr,
            ..PvaLinkConfig::defaults_for("X", LinkDirection::Inp)
        }
    }

    // ---- B2: MS / NMS / MSI severity propagation on the read path ----

    #[test]
    fn b2_nms_drops_all_severities() {
        for sev in 1..=3 {
            let link = PvaLink::for_test(
                inp_cfg(SevrMode::Nms),
                Some(nt_with_alarm(sev, Some("bad"))),
            );
            assert_eq!(link.link_alarm_severity(), None, "sev={sev}");
            assert_eq!(link.alarm_message(), None, "sev={sev}");
        }
    }

    #[test]
    fn b2_ms_propagates_any_nonzero_severity() {
        // NO_ALARM does not propagate.
        let ok = PvaLink::for_test(inp_cfg(SevrMode::Ms), Some(nt_with_alarm(0, None)));
        assert_eq!(ok.link_alarm_severity(), None);
        assert_eq!(ok.alarm_message(), None);
        // MINOR / MAJOR / INVALID all propagate.
        for sev in 1..=3 {
            let link = PvaLink::for_test(
                inp_cfg(SevrMode::Ms),
                Some(nt_with_alarm(sev, Some("oops"))),
            );
            assert_eq!(link.link_alarm_severity(), Some(sev), "sev={sev}");
            assert_eq!(link.alarm_message().as_deref(), Some("oops"), "sev={sev}");
        }
    }

    #[test]
    fn b2_msi_propagates_only_invalid() {
        let minor = PvaLink::for_test(inp_cfg(SevrMode::Msi), Some(nt_with_alarm(1, Some("m"))));
        assert_eq!(minor.link_alarm_severity(), None);
        let major = PvaLink::for_test(inp_cfg(SevrMode::Msi), Some(nt_with_alarm(2, Some("m"))));
        assert_eq!(major.link_alarm_severity(), None);
        let invalid =
            PvaLink::for_test(inp_cfg(SevrMode::Msi), Some(nt_with_alarm(3, Some("dead"))));
        assert_eq!(invalid.link_alarm_severity(), Some(3));
        assert_eq!(invalid.alarm_message().as_deref(), Some("dead"));
    }

    #[test]
    fn b2_no_message_when_no_alarm_message_field() {
        // MS link, severity propagates, but the NT struct has no
        // alarm.message — pvxs stores an empty snap_message.
        let link = PvaLink::for_test(inp_cfg(SevrMode::Ms), Some(nt_with_alarm(2, None)));
        assert_eq!(link.link_alarm_severity(), Some(2));
        assert_eq!(link.alarm_message(), None);
    }

    #[test]
    fn b2_no_cached_value_means_no_alarm() {
        let link = PvaLink::for_test(inp_cfg(SevrMode::Ms), None);
        assert_eq!(link.link_alarm_severity(), None);
        assert_eq!(link.alarm_message(), None);
    }

    // ---- ungated remote alarm snapshot (pvxs pvaGetAlarmMsg) ----

    /// The ungated remote alarm snapshot is LATCHED at the value read,
    /// not read live from the cached monitor value — and it stays ungated
    /// by `sevr`. This is pvxs `testMeta()`
    /// (`pvxs/test/testpvalink.cpp:333-457`): on a connected default
    /// `NMS` pvalink, `dbGetAlarm()` reports `LINK_ALARM`/`INVALID_ALARM`
    /// with a blank message BEFORE the first `dbGetLink()` (pvxs
    /// initializes `snap_severity = INVALID_ALARM`, `pvxs/ioc/pvalink.h:250`), and
    /// only AFTER `dbGetLink()` does it report the remote
    /// `LINK_ALARM`/`MINOR`/message — because `pvaGetValue` latches
    /// `snap_*` (`pvxs/ioc/pvalink_lset.cpp:412-422`) and `pvaGetAlarmMsg` does not
    /// consult `sevr` (`pvxs/ioc/pvalink_lset.cpp:542-569`).
    #[test]
    fn alarm_snapshot_latches_on_value_read_ungated_by_sevr() {
        let link = PvaLink::for_test(inp_cfg(SevrMode::Nms), Some(nt_with_alarm(1, Some("hi"))));
        // gated path: NMS propagates nothing to the owning record, and
        // (unlike the snapshot) reads the cached value live — it does not
        // latch.
        assert_eq!(link.link_alarm_severity(), None);
        assert_eq!(link.alarm_message(), None);
        // BEFORE the first value read: the snapshot is the pvxs initial
        // INVALID_ALARM(3) + LINK_ALARM(14) + blank, NOT the cached MINOR.
        let pre = link.remote_alarm_snapshot("").expect("connected snapshot");
        assert_eq!(pre.severity, 3); // INVALID_ALARM
        assert_eq!(pre.status, 14); // LINK_ALARM
        assert_eq!(&*pre.message, "");
        // a value read latches the snapshot (pvxs pvaGetValue).
        assert!(link.try_read_cached_with_field("").is_some());
        // AFTER the read: remote MINOR(1) + LINK_ALARM(14) + message.
        let post = link.remote_alarm_snapshot("").expect("connected snapshot");
        assert_eq!(post.severity, 1);
        assert_eq!(post.status, 14); // LINK_ALARM
        assert_eq!(&*post.message, "hi");
    }

    /// `MS` link with a remote MAJOR alarm: BOTH the gated owning-record
    /// contribution (record raised) AND the ungated snapshot report the
    /// remote severity. pvxs `testMetaMS()` — `sevr:"MS"` raises the
    /// owning record's pending alarm (`pvxs/test/testpvalink.cpp:467-514`); the
    /// snapshot is unchanged by the gate.
    #[test]
    fn alarm_snapshot_matches_gated_path_for_ms() {
        let link = PvaLink::for_test(inp_cfg(SevrMode::Ms), Some(nt_with_alarm(2, Some("oops"))));
        // gated path: MS raises the owning record.
        assert_eq!(link.link_alarm_severity(), Some(2));
        // a value read latches the snapshot (pvxs pvaGetValue).
        assert!(link.try_read_cached_with_field("").is_some());
        // ungated snapshot: same remote MAJOR + LINK_ALARM + message.
        let snap = link.remote_alarm_snapshot("").expect("connected snapshot");
        assert_eq!(snap.severity, 2);
        assert_eq!(snap.status, 14); // LINK_ALARM
        assert_eq!(&*snap.message, "oops");
    }

    /// A NO_ALARM cached value yields a snapshot with severity 0, status
    /// NO_ALARM(0), and an empty message — pvxs clears `snap_message`
    /// unless `snap_severity != 0` (`pvxs/ioc/pvalink_lset.cpp:418-421`) and sets
    /// `status = snap_severity ? LINK_ALARM : NO_ALARM`
    /// (`pvxs/ioc/pvalink_lset.cpp:554`).
    #[test]
    fn alarm_snapshot_no_alarm_has_zero_status_and_blank_message() {
        let link = PvaLink::for_test(
            inp_cfg(SevrMode::Nms),
            Some(nt_with_alarm(0, Some("ignored"))),
        );
        // a value read latches the snapshot (pvxs pvaGetValue).
        assert!(link.try_read_cached_with_field("").is_some());
        let snap = link.remote_alarm_snapshot("").expect("connected snapshot");
        assert_eq!(snap.severity, 0);
        assert_eq!(snap.status, 0); // NO_ALARM
        assert_eq!(&*snap.message, "", "NO_ALARM snapshot carries no message");
    }

    /// CHECK_VALID: a disconnected-stale monitor link serves no snapshot
    /// even though its last value is retained, and a link with no cached
    /// value yields `None` (pvxs `pvaGetAlarmMsg` returns -1 while
    /// `!valid()` — `pvxs/ioc/pvalink_lset.cpp:548`).
    #[test]
    fn alarm_snapshot_refuses_stale_while_disconnected() {
        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Nms),
            Some(nt_with_alarm(2, Some("was-major"))),
        );
        flag.up();
        // latch a real snapshot so the disconnect-refusal below is not
        // merely refusing the initial INVALID default.
        assert!(link.try_read_cached_with_field("").is_some());
        let snap = link
            .remote_alarm_snapshot("")
            .expect("connected monitor serves the snapshot");
        assert_eq!(snap.severity, 2);
        flag.down("DOWN");
        assert!(
            link.remote_alarm_snapshot("").is_none(),
            "disconnected-stale monitor refuses the snapshot (CHECK_VALID)"
        );
        // no cached value at all → None regardless of connection state.
        let empty = PvaLink::for_test(inp_cfg(SevrMode::Nms), None);
        assert!(empty.remote_alarm_snapshot("").is_none());
    }

    // ---- B4: monitor_request (Q / pipeline) ----

    /// pvxs `pvaLink::makeRequest` always emits pipeline +
    /// atomic + queueSize even on a defaults-only INP monitor.
    /// Regression for the prior `None`-for-defaults shortcut that
    /// silently let the remote server fall back to its own defaults.
    #[test]
    fn b4_monitor_request_always_carries_pvxs_options() {
        let cfg = PvaLinkConfig::defaults_for("X", LinkDirection::Inp);
        let req = monitor_request(&cfg).expect("defaults still yield a request");
        // pipeline = false on default config; queueSize = pvxs default 4;
        // atomic = forced true.
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "pipeline" && *v == ScalarValue::Boolean(false))
        );
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "atomic" && *v == ScalarValue::Boolean(true)),
            "atomic must be hard-coded true on remote pvalink monitor requests"
        );
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "queueSize" && *v == ScalarValue::UInt(4)),
            "queueSize must default to pvxs's 4 on no-options links"
        );
    }

    #[test]
    fn b4_monitor_request_carries_queue_size() {
        let cfg = PvaLinkConfig {
            queue_size: 16,
            ..PvaLinkConfig::defaults_for("X", LinkDirection::Inp)
        };
        let req = monitor_request(&cfg).expect("non-default Q yields a request");
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "queueSize" && *v == ScalarValue::UInt(16))
        );
    }

    #[test]
    fn b4_monitor_request_carries_pipeline() {
        let cfg = PvaLinkConfig {
            pipeline: true,
            ..PvaLinkConfig::defaults_for("X", LinkDirection::Inp)
        };
        let req = monitor_request(&cfg).expect("pipeline yields a request");
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "pipeline" && *v == ScalarValue::Boolean(true))
        );
        // pvxs `makeRequest` always sends queueSize alongside pipeline.
        assert!(req.record_options.iter().any(|(k, _)| k == "queueSize"));
    }

    /// A channel opened by an OUT link monitors with the pvxs `makeRequest()`
    /// pvRequest (`pvxs/ioc/pvalink_link.cpp:49-65`), as one opened by an
    /// INP link does. Regression for an OUT-only option-less `pvmonitor`
    /// that negotiated no atomic/pipeline/queue on the monitor that gates
    /// OUT writes.
    #[test]
    fn out_connection_monitor_request_matches_pvxs_make_request() {
        let cfg = PvaLinkConfig {
            pipeline: true,
            queue_size: 16,
            ..PvaLinkConfig::defaults_for("X", LinkDirection::Out)
        };
        let req = monitor_request(&cfg).expect("OUT monitor must carry a pvRequest");
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "atomic" && *v == ScalarValue::Boolean(true)),
            "OUT monitor request must force atomic=true"
        );
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "pipeline" && *v == ScalarValue::Boolean(true)),
            "OUT monitor request must carry pipeline=true"
        );
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "queueSize" && *v == ScalarValue::UInt(16)),
            "OUT monitor request must carry queueSize=16"
        );
    }

    /// A forward link on a DISCONNECTED channel must NOT issue a process:
    /// pvxs `pvaScanForward`'s `!retry && !valid()` gate
    /// (`pvxs/ioc/pvalink_lset.cpp:677`) returns immediately — no blocking connect,
    /// no wire trigger — so the owning record can alarm LINK/INVALID. The
    /// monitor flag is left false, standing in for a channel whose monitor
    /// has not connected.
    #[tokio::test]
    async fn scan_forward_on_disconnected_link_is_gated() {
        let (link, _flag) = PvaLink::for_test_with_monitor_flag(inp_cfg(SevrMode::Ms), None);
        assert!(!link.is_connected());
        match link.scan_forward(fwd(), link.config().retry).await {
            Err(PvaLinkError::Disconnected(_)) => {}
            other => {
                panic!("disconnected forward must be gated to Disconnected, got {other:?}")
            }
        }
    }

    /// The other arm of the SAME gate: `retry` is the first term of
    /// `if(!self->retry && !self->valid())` (`pvxs/ioc/pvalink_lset.cpp:677`), so a
    /// `retry` link on a disconnected channel is NOT gated — pvxs falls
    /// through to `lchan->put(true)`, which starts the operation
    /// unconditionally (`pvxs/ioc/pvalink_channel.cpp:226,266`) and lets the client
    /// hold it until the channel connects. The put here cannot succeed
    /// (no server), so what this pins is only that the failure is not the
    /// gate's `Disconnected`. The channel is opened without `retry`: the
    /// gate reads the forwarding link's, not the first opener's.
    #[tokio::test]
    async fn scan_forward_on_disconnected_retry_link_is_not_gated() {
        let (link, _flag) = PvaLink::for_test_with_monitor_flag(inp_cfg(SevrMode::Ms), None);
        assert!(!link.config().retry);
        assert!(!link.is_connected());
        if let Err(PvaLinkError::Disconnected(_)) = link.scan_forward(fwd(), true).await {
            panic!("a retry link must skip the !valid() gate, not return Disconnected");
        }
    }

    // ---- R5-PVA-1: the forward link is a PUT, never cmd 16 ----

    /// What the scripted pvxs-faithful server below observed.
    #[derive(Default)]
    struct ConnSwitchObs {
        /// Application commands that fell to `default:` — pvxs drains and
        /// never answers these (`conn.cpp:250-253`).
        drained: Vec<u8>,
        /// Raw PUT INIT pvRequest bytes, as they arrived.
        put_init_req: Option<Vec<u8>>,
        /// The pvRequest of the op the last PUT DATA came on.
        data_init_req: Option<Vec<u8>>,
        /// Raw PUT DATA payload, from the `changed` BitSet onwards.
        put_data_body: Option<Vec<u8>>,
        /// PUT INITs that arrived.
        put_inits: usize,
        /// The first this many PUT INITs close the circuit unanswered.
        drop_put_inits: usize,
        /// PUT DATAs that arrived.
        put_datas: usize,
        /// The first this many PUT DATAs close the circuit unanswered.
        drop_put_datas: usize,
        /// Nonzero: this PUT INIT closes the circuit unanswered at once.
        close_at_init: usize,
        /// Nonzero: this PUT DATA closes the circuit unanswered at once.
        close_at_data: usize,
        /// The first this many PUT DATAs get no reply, the circuit kept.
        unanswered_datas: usize,
        /// The first this many PUT DATA replies wait for `release`.
        hold_data_replies: usize,
        /// The first this many PUT DATA replies cross the next one: they go
        /// out just before its reply.
        late_data_replies: usize,
        /// Nonzero: this PUT DATA's reply is a refusal.
        refuse_data: usize,
        /// Nonzero: the PUT INITs from this one on are refused.
        refuse_inits_from: usize,
        /// The first this many PUT INIT replies wait for `release`.
        hold_init_replies: usize,
        /// `GetOPut` readbacks that were asked for.
        readbacks: usize,
        /// The first this many readbacks wait for `release`.
        hold_readbacks: usize,
        /// Set: a held PUT DATA reply is a DESTROY_CHANNEL instead, the
        /// circuit kept.
        destroy_for_held_data: bool,
        /// The first this many replies to PUTs of this subcommand end in the
        /// middle of their status.
        garble: Option<(u8, usize)>,
        /// Circuits the server served.
        circuits: usize,
        /// The PV has a second double, `other`.
        has_other: bool,
        /// The CID of the last CREATE_CHANNEL.
        cid: u32,
        /// DESTROY_CHANNELs the client sent.
        channel_destroys: usize,
        /// DESTROY_REQUESTs the client sent.
        request_destroys: usize,
        /// Set: a PUT INIT or DATA that closes the circuit, or whose reply is
        /// held, waits for it first.
        release: Option<Arc<tokio::sync::Notify>>,
        /// Set: the server refuses a MONITOR INIT, waiting for it first.
        refuse_monitor: Option<Arc<tokio::sync::Notify>>,
        /// Set: the server accepts no circuit before it.
        accept: Option<Arc<tokio::sync::Notify>>,
        /// Set: notified, the server closes the circuit it serves.
        kill: Option<Arc<tokio::sync::Notify>>,
    }

    /// A scripted server that IS pvxs `ConnBase`'s command switch
    /// (`pvxs/src/conn.cpp:249-276`): CREATE_CHANNEL and PUT are answered,
    /// and every other application command falls to `default:`, which
    /// debug-logs, `evbuffer_drain`s the body and replies nothing.
    ///
    /// CMD_PROCESS (16) is one of those. pvxs has no `CASE(PROCESS)`: the
    /// constant occurs exactly once in its tree, as the enum member at
    /// `src/pvaproto.h:632`.
    async fn spawn_conn_switch_server(
        obs: Arc<std::sync::Mutex<ConnSwitchObs>>,
        refuse_put: bool,
    ) -> std::net::SocketAddr {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind scripted server");
        let addr = listener.local_addr().expect("scripted server addr");
        let accept = obs.lock().unwrap().accept.clone();
        tokio::spawn(async move {
            if let Some(accept) = accept {
                accept.notified().await;
            }
            while let Ok((sock, _)) = listener.accept().await {
                tokio::spawn(serve_conn_switch(sock, obs.clone(), refuse_put));
            }
        });
        addr
    }

    async fn serve_conn_switch(
        mut sock: tokio::net::TcpStream,
        obs: Arc<std::sync::Mutex<ConnSwitchObs>>,
        refuse_put: bool,
    ) {
        use crate::proto::{
            ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
            encode_string_into,
        };
        use crate::pvdata::{FieldDesc, ScalarType};
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        const ORDER: ByteOrder = ByteOrder::Little;
        const SID: u32 = 7;

        fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
            let mut out = Vec::new();
            PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
            out.extend_from_slice(&payload);
            out
        }

        let mut hello = Vec::new();
        PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0)
            .write_into(&mut hello);
        let mut p = Vec::new();
        p.put_u32(0x10000, ORDER);
        p.put_u16(32_767, ORDER);
        encode_size_into(1, ORDER, &mut p);
        encode_string_into("anonymous", ORDER, &mut p);
        hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
        if sock.write_all(&hello).await.is_err() {
            return;
        }

        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        let mut late = Vec::new();
        let mut init_reqs = std::collections::HashMap::new();
        let kill = {
            let mut obs = obs.lock().unwrap();
            obs.circuits += 1;
            obs.kill.clone()
        };
        let garbled = |subcmd: u8| match &mut obs.lock().unwrap().garble {
            Some((garbled, left)) if *garbled == subcmd && *left > 0 => {
                *left -= 1;
                true
            }
            _ => false,
        };
        loop {
            let read = match &kill {
                Some(kill) => tokio::select! {
                    () = kill.notified() => return,
                    read = sock.read(&mut chunk) => read,
                },
                None => sock.read(&mut chunk).await,
            };
            let Ok(n) = read else {
                return;
            };
            if n == 0 {
                return;
            }
            buf.extend_from_slice(&chunk[..n]);

            while buf.len() >= 8 {
                let len = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]) as usize;
                if buf.len() < 8 + len {
                    break;
                }
                let cmd = buf[3];
                let is_control = buf[2] & 0x01 != 0;
                let payload = buf[8..8 + len].to_vec();
                buf.drain(..8 + len);
                if is_control {
                    continue;
                }

                if cmd == Command::ConnectionValidation.code() {
                    let out = app_frame(Command::ConnectionValidated.code(), vec![0xFF]);
                    if sock.write_all(&out).await.is_err() {
                        return;
                    }
                } else if cmd == Command::CreateChannel.code() {
                    let cid = u32::from_le_bytes([payload[2], payload[3], payload[4], payload[5]]);
                    obs.lock().unwrap().cid = cid;
                    let mut p = Vec::new();
                    p.put_u32(cid, ORDER);
                    p.put_u32(SID, ORDER);
                    Status::ok().write_into(ORDER, &mut p);
                    if sock
                        .write_all(&app_frame(Command::CreateChannel.code(), p))
                        .await
                        .is_err()
                    {
                        return;
                    }
                } else if cmd == Command::Put.code() {
                    // sid(u32) + ioid(u32) + subcmd(u8) + …
                    let ioid = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
                    let subcmd = payload[8];
                    let mut p = Vec::new();
                    p.put_u32(ioid, ORDER);
                    if subcmd != 0x00 && garbled(subcmd) {
                        if subcmd == 0x08 {
                            obs.lock().unwrap().put_inits += 1;
                        }
                        p.extend([subcmd, 0x01]);
                        let reply = app_frame(Command::Put.code(), p);
                        if sock.write_all(&reply).await.is_err() {
                            return;
                        }
                        continue;
                    }
                    if subcmd & 0x40 != 0 {
                        // GetOPut: the present value, `value` = 5 marked.
                        let held = {
                            let mut obs = obs.lock().unwrap();
                            obs.readbacks += 1;
                            (obs.readbacks <= obs.hold_readbacks)
                                .then(|| obs.release.clone())
                                .flatten()
                        };
                        if let Some(release) = held {
                            release.notified().await;
                        }
                        p.put_u8(0x40);
                        Status::ok().write_into(ORDER, &mut p);
                        let mut changed = crate::proto::BitSet::new();
                        changed.set(1);
                        changed.write_into(ORDER, &mut p);
                        p.put_f64(5.0, ORDER);
                        if sock
                            .write_all(&app_frame(Command::Put.code(), p))
                            .await
                            .is_err()
                        {
                            return;
                        }
                        continue;
                    }
                    if subcmd & 0x08 != 0 {
                        init_reqs.insert(ioid, payload[9..].to_vec());
                        let (closing, held) = {
                            let mut obs = obs.lock().unwrap();
                            obs.put_inits += 1;
                            obs.put_init_req = Some(payload[9..].to_vec());
                            let held = (obs.put_inits <= obs.hold_init_replies)
                                .then(|| obs.release.clone())
                                .flatten();
                            let closing = if obs.put_inits == obs.close_at_init {
                                Some(None)
                            } else {
                                (obs.put_inits <= obs.drop_put_inits).then(|| obs.release.clone())
                            };
                            (closing, held)
                        };
                        if let Some(release) = closing {
                            if let Some(release) = release {
                                release.notified().await;
                            }
                            return;
                        }
                        if let Some(release) = held {
                            release.notified().await;
                        }
                        p.put_u8(0x08);
                        let refused = {
                            let obs = obs.lock().unwrap();
                            obs.refuse_inits_from != 0 && obs.put_inits >= obs.refuse_inits_from
                        };
                        if refuse_put || refused {
                            Status::error("PUT refused").write_into(ORDER, &mut p);
                            if sock
                                .write_all(&app_frame(Command::Put.code(), p))
                                .await
                                .is_err()
                            {
                                return;
                            }
                            continue;
                        }
                        Status::ok().write_into(ORDER, &mut p);
                        let mut fields =
                            vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))];
                        if obs.lock().unwrap().has_other {
                            fields.push(("other".into(), FieldDesc::Scalar(ScalarType::Double)));
                        }
                        let intro = FieldDesc::Structure {
                            struct_id: "epics:nt/NTScalar:1.0".into(),
                            fields: fields.into(),
                        };
                        crate::pvdata::encode::encode_type_desc(&intro, ORDER, &mut p);
                    } else {
                        let (closing, held) = {
                            let mut obs = obs.lock().unwrap();
                            obs.put_datas += 1;
                            obs.put_data_body = Some(payload[9..].to_vec());
                            obs.data_init_req = init_reqs.get(&ioid).cloned();
                            if obs.put_datas <= obs.unanswered_datas {
                                continue;
                            }
                            let held = (obs.put_datas <= obs.hold_data_replies)
                                .then(|| obs.release.clone())
                                .flatten();
                            let closing = if obs.put_datas == obs.close_at_data {
                                Some(None)
                            } else {
                                (obs.put_datas <= obs.drop_put_datas).then(|| obs.release.clone())
                            };
                            (closing, held)
                        };
                        if let Some(release) = closing {
                            if let Some(release) = release {
                                release.notified().await;
                            }
                            return;
                        }
                        if let Some(release) = held {
                            release.notified().await;
                            let (destroy, cid) = {
                                let obs = obs.lock().unwrap();
                                (obs.destroy_for_held_data, obs.cid)
                            };
                            if destroy {
                                let mut d = Vec::new();
                                d.put_u32(SID, ORDER);
                                d.put_u32(cid, ORDER);
                                if sock
                                    .write_all(&app_frame(Command::DestroyChannel.code(), d))
                                    .await
                                    .is_err()
                                {
                                    return;
                                }
                                continue;
                            }
                        }
                        let (is_late, refused) = {
                            let obs = obs.lock().unwrap();
                            (
                                obs.put_datas <= obs.late_data_replies,
                                obs.put_datas == obs.refuse_data,
                            )
                        };
                        p.put_u8(0x00);
                        if garbled(0x00) {
                            p.put_u8(0x01);
                        } else if refused {
                            Status::error("DATA refused").write_into(ORDER, &mut p);
                        } else {
                            Status::ok().write_into(ORDER, &mut p);
                        }
                        late.extend(app_frame(Command::Put.code(), p));
                        if !is_late && sock.write_all(&std::mem::take(&mut late)).await.is_err() {
                            return;
                        }
                        continue;
                    }
                    if sock
                        .write_all(&app_frame(Command::Put.code(), p))
                        .await
                        .is_err()
                    {
                        return;
                    }
                } else if let Some(refuse) = (cmd == Command::Monitor.code())
                    .then(|| obs.lock().unwrap().refuse_monitor.clone())
                    .flatten()
                {
                    refuse.notified().await;
                    let mut p = payload[4..8].to_vec();
                    p.put_u8(0x08);
                    Status::error("MONITOR refused").write_into(ORDER, &mut p);
                    if sock.write_all(&app_frame(cmd, p)).await.is_err() {
                        return;
                    }
                } else if cmd == Command::DestroyChannel.code() {
                    obs.lock().unwrap().channel_destroys += 1;
                } else if cmd == Command::DestroyRequest.code() {
                    obs.lock().unwrap().request_destroys += 1;
                } else {
                    // `default:` — log, drain, reply nothing.
                    obs.lock().unwrap().drained.push(cmd);
                }
            }
        }
    }

    /// A pvalink forward link must reach a pvxs server, so it may not be
    /// spelled CMD_PROCESS: `pvaScanForward` is `lchan->put(true)`
    /// (`pvxs/ioc/pvalink_lset.cpp:683`), which `pvaLinkChannel::put` turns into a
    /// PUT with `record._options.process = "true"`
    /// (`pvxs/ioc/pvalink_channel.cpp:257-263`) whose `linkBuildPut` returns
    /// the fetched present value untouched (`:127-184`,
    /// `src/clientget.cpp:678-692`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn forward_link_puts_the_present_value_with_process_true() {
        use crate::proto::ByteOrder;
        use crate::pvdata::{PvField, ScalarValue};

        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs::default()));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("FWD:TGT", LinkDirection::Inp),
            client,
        );

        link.scan_forward(fwd(), link.config().retry)
            .await
            .expect("the forward link must complete against a pvxs command switch");
        link.put_landed().await;

        let seen = obs.lock().unwrap();
        assert!(
            seen.drained.is_empty(),
            "the forward link sent command(s) pvxs drains at `default:`: {:?}",
            seen.drained
        );

        // The INIT pvRequest carries `record._options.process = "true"`.
        let req_bytes = seen
            .put_init_req
            .as_ref()
            .expect("the forward link must open a PUT");
        let mut cur = std::io::Cursor::new(&req_bytes[..]);
        let req_desc = crate::pvdata::encode::decode_type_desc(&mut cur, ByteOrder::Little)
            .expect("pvRequest descriptor");
        let req_val =
            crate::pvdata::encode::decode_pv_field(&req_desc, &mut cur, ByteOrder::Little)
                .expect("pvRequest value");
        assert!(
            matches!(req_val, PvField::Structure(_)),
            "pvRequest is not a structure: {req_val:?}"
        );
        let process = extract_field(&req_val, "record._options.process");
        assert_eq!(
            *process,
            PvField::Scalar(ScalarValue::String("true".into())),
            "a forced put pins record._options.process to \"true\" \
             (pvxs/ioc/pvalink_channel.cpp:258-260)"
        );

        // The DATA phase is the present value as fetched, marked as fetched.
        let data = seen
            .put_data_body
            .as_ref()
            .expect("the forward link must send the PUT data phase");
        let mut cur = std::io::Cursor::new(&data[..]);
        let changed =
            crate::proto::BitSet::decode(&mut cur, ByteOrder::Little).expect("changed bitset");
        assert!(
            changed.get(1) && changed.count() == 1,
            "a forward link sends back the readback's marks: {changed:?}"
        );
        let rest = &data[cur.position() as usize..];
        assert_eq!(
            rest,
            5.0f64.to_le_bytes(),
            "the target's present value goes back unchanged"
        );
    }

    /// A forward link's refused PUT ends with no waiter to report to:
    /// `linkPutDone` prints it with `errlogPrintf` and
    /// raises no record alarm, `// TODO: signal INVALID_ALARM ?`
    /// (`pvxs/ioc/pvalink_channel.cpp:192-195`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_refused_forward_link_put_ends() {
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs::default()));
        let addr = spawn_conn_switch_server(obs.clone(), true).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("FWD:TGT", LinkDirection::Inp),
            client,
        );

        link.scan_forward(fwd(), link.config().retry).await.unwrap();
        link.put_landed().await;
        assert!(
            obs.lock().unwrap().put_init_req.is_some(),
            "the server refused the put"
        );
    }

    #[cfg(tokio_backend)]
    /// A forward link has no waiter: `pvaScanForward` returns once
    /// `lchan->put(true)` starts the put (`pvxs/ioc/pvalink_lset.cpp:691`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_forward_link_does_not_wait_for_its_put() {
        let (_server, client, seen, answer) = answered_put_server();
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Inp),
            client,
        );
        tokio::time::timeout(Duration::from_millis(500), link.scan_forward(fwd(), false))
            .await
            .expect("a forward link does not wait for its put")
            .unwrap();
        wait_for_puts(&seen, 1).await;
        assert!(link.put_in_flight());
        answer.send(Ok(())).unwrap();
        link.put_landed().await;
    }

    #[cfg(tokio_backend)]
    /// A record that counts its `process()` calls and holds a VAL, so a
    /// test can see both halves of a forward link: the remote record ran,
    /// and the value it held was not disturbed.
    struct ProcCountRecord {
        val: f64,
        processed: Arc<std::sync::atomic::AtomicUsize>,
    }

    #[cfg(tokio_backend)]
    impl epics_base_rs::server::record::Record for ProcCountRecord {
        fn record_type(&self) -> &'static str {
            "ai"
        }
        fn process(
            &mut self,
        ) -> epics_base_rs::error::CaResult<epics_base_rs::server::record::ProcessOutcome> {
            self.processed
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Ok(epics_base_rs::server::record::ProcessOutcome::complete())
        }
        fn get_field(&self, n: &str) -> Option<epics_base_rs::types::EpicsValue> {
            // Only VAL: every other name must fall through to the common
            // fields, or SIMM resolves to this value and the cycle bails
            // as an illegal simulation mode before `process()` runs.
            match n {
                "" | "VAL" => Some(epics_base_rs::types::EpicsValue::Double(self.val)),
                _ => None,
            }
        }
        fn put_field(
            &mut self,
            _n: &str,
            v: epics_base_rs::types::EpicsValue,
        ) -> epics_base_rs::error::CaResult<()> {
            if let epics_base_rs::types::EpicsValue::Double(d) = v {
                self.val = d;
            }
            Ok(())
        }
        fn declared_fields(&self) -> &'static [epics_base_rs::server::record::FieldDesc] {
            &[]
        }
    }

    #[cfg(tokio_backend)]
    /// The same forward link end to end against an epics-rs PVA server
    /// over a real record: the target must process, and its VAL must not
    /// move — `pvaScanForward` (`pvxs/ioc/pvalink_lset.cpp:672-688`) calls
    /// `lchan->put(true)` without ever touching `put_scratch`, so a forward
    /// link transfers no value.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn forward_link_processes_a_native_record_without_moving_its_value() {
        use crate::server::PvDatabaseSource;
        #[cfg(tokio_backend)]
        use crate::server_native::PvaServer;
        use epics_base_rs::server::database::PvDatabase;
        use std::sync::atomic::{AtomicUsize, Ordering};

        let processed = Arc::new(AtomicUsize::new(0));
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "FWD:REC",
            Box::new(ProcCountRecord {
                val: 5.0,
                processed: processed.clone(),
            }),
        )
        .await
        .expect("record added");

        let server = PvaServer::isolated(Arc::new(PvDatabaseSource::new(db.clone())))
            .expect("test PVA server starts");
        let addr = server.tcp_addr();

        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("FWD:REC", LinkDirection::Inp),
            client,
        );

        link.scan_forward(fwd(), link.config().retry)
            .await
            .expect("forward link fires");
        link.put_landed().await;

        assert_eq!(
            processed.load(Ordering::SeqCst),
            1,
            "record._options.process=\"true\" must process the target once"
        );
        let val = db
            .get_record("FWD:REC")
            .expect("record present")
            .read()
            .resolve_field("VAL");
        assert_eq!(
            val,
            Some(epics_base_rs::types::EpicsValue::Double(5.0)),
            "a forward link transfers no value, so VAL must be untouched"
        );
    }

    // ---- B4: defer / retry Put queue ----

    fn out_cfg(defer: bool, retry: bool) -> PvaLinkConfig {
        PvaLinkConfig {
            defer,
            retry,
            ..PvaLinkConfig::defaults_for("X", LinkDirection::Out)
        }
    }

    /// A CONNECTED OUT link for offline staging/coalescing tests:
    /// stands in for an OUT channel whose connection monitor has
    /// fired, so the `stage_and_flush` disconnect gate
    /// (`pvxs/ioc/pvalink_lset.cpp:609`) lets non-retry writes stage without a
    /// live server. The disconnected case uses [`PvaLink::for_test`].
    fn connected_out(defer: bool, retry: bool) -> PvaLink {
        let (link, flag) = PvaLink::for_test_with_monitor_flag(out_cfg(defer, retry), None);
        flag.up();
        link
    }

    /// The link a test's writes with its channel's own config are.
    fn own() -> LinkSerial {
        own_link().serial()
    }

    /// The link of a test's own-config writes, as a database link.
    fn own_link() -> LinkRef<'static> {
        static OWN: std::sync::LazyLock<epics_base_rs::server::record::OpenLatch> =
            std::sync::LazyLock::new(Default::default);
        LinkRef::new(b"", &OWN)
    }

    /// The forward link of a test's forwards.
    fn fwd() -> LinkSerial {
        static FWD: std::sync::LazyLock<epics_base_rs::server::record::OpenLatch> =
            std::sync::LazyLock::new(Default::default);
        LinkRef::new(b"", &FWD).serial()
    }

    /// A database link of its own.
    pub(super) fn new_link() -> LinkRef<'static> {
        LinkRef::new(b"", Box::leak(Box::default()))
    }

    /// Read the single staged value (tests stage exactly one link's).
    fn sole_staged(link: &PvaLink) -> Option<QueuedPut> {
        link.channel
            .outbox
            .lock()
            .staged()
            .next()
            .map(|w| w.put.value.clone())
    }

    #[tokio::test]
    async fn b4_defer_coalesces_to_most_recent() {
        // Connected OUT link: the disconnect gate lets these non-retry
        // deferred writes stage so the most-recent-wins coalescing is
        // what's exercised, not the gate.
        let link = connected_out(true, false);
        assert_eq!(link.staged_count(), 0);
        // defer=true: write stages, returns Ok without a server.
        link.write(own(), "42").await.expect("deferred write is Ok");
        assert_eq!(link.staged_count(), 1);
        // A second deferred write of the SAME link supersedes the first
        // — one staged value per link (most-recent-PUT wins), not a
        // FIFO log of stale intermediate writes.
        link.write_pv_field(own(), &PvField::Scalar(ScalarValue::Double(1.0)))
            .await
            .expect("deferred typed write is Ok");
        assert_eq!(link.staged_count(), 1);
        // The retained value is the most recent (the typed Double),
        // not the superseded "42".
        match sole_staged(&link) {
            Some(QueuedPut::Field(PvField::Scalar(ScalarValue::Double(d)))) => assert_eq!(d, 1.0),
            other => panic!("most-recent write must be retained, got {other:?}"),
        }
    }

    /// MINOR (pvalink string-PUT): a deferred string `write` is staged
    /// as a `QueuedPut::Str`, NOT a `PvField::Scalar(String)`. The
    /// replay then goes through the string `pvput` path, which coerces
    /// the text against the channel's native scalar type. A typed
    /// `write_pv_field` is staged as `QueuedPut::Field` verbatim.
    #[tokio::test]
    async fn minor_deferred_string_put_keeps_string_form() {
        let str_link = connected_out(true, false);
        str_link.write(own(), "42").await.unwrap();
        match sole_staged(&str_link) {
            Some(QueuedPut::Str(s)) => assert_eq!(s, "42"),
            other => panic!("string write must stage QueuedPut::Str, got {other:?}"),
        }

        let field_link = connected_out(true, false);
        field_link
            .write_pv_field(own(), &PvField::Scalar(ScalarValue::Double(1.0)))
            .await
            .unwrap();
        match sole_staged(&field_link) {
            Some(QueuedPut::Field(PvField::Scalar(ScalarValue::Double(d)))) => assert_eq!(d, 1.0),
            other => panic!("typed write must stage QueuedPut::Field, got {other:?}"),
        }
    }

    #[tokio::test]
    async fn b4_no_retry_surfaces_disconnect_error() {
        // retry=false, disconnected (no client) → the `stage_and_flush`
        // gate (`pvxs/ioc/pvalink_lset.cpp:609` `!retry && !valid()`) drops
        // the write before staging: surface the error, stage nothing.
        let link = PvaLink::for_test(out_cfg(false, false), None);
        let r = link.write(own(), "7").await;
        assert!(
            matches!(r, Err(PvaLinkError::Disconnected(_))),
            "non-retry write must surface a disconnect error, got {r:?}"
        );
        assert_eq!(link.staged_count(), 0);
        assert!(!link.put_in_flight());
    }

    /// A DEFERRED non-retry write to a
    /// disconnected channel must error and stage NOTHING — pvxs gates
    /// every put, deferred or not, on `!retry && !valid()` at the very
    /// top of `pvaPutValueX`, BEFORE the `if(!defer) lchan->put()`
    /// branch (`pvxs/ioc/pvalink_lset.cpp:609,653`); a staged value that can
    /// never be delivered would sit queued forever and the owning record
    /// would never see the disconnect alarm. The non-deferred sibling
    /// is covered by `b4_no_retry_surfaces_disconnect_error`.
    #[tokio::test]
    async fn defer_no_retry_to_disconnected_upstream_errors() {
        // defer=true, retry=false, disconnected (no client).
        let link = PvaLink::for_test(out_cfg(true, false), None);
        assert!(!link.is_connected(), "no client ⟹ disconnected");
        let r = link.write(own(), "9").await;
        assert!(
            matches!(r, Err(PvaLinkError::Disconnected(_))),
            "deferred non-retry write to a disconnected channel must error \
             (pre-fix it returned Ok and staged), got {r:?}"
        );
        assert_eq!(
            link.staged_count(),
            0,
            "the undeliverable value must NOT occupy the scratch"
        );
        assert!(!link.put_in_flight());
    }

    /// A disconnect after the first value keeps a `retry` link's put, its
    /// write queued for the next circuit, and ends any other's, pvxs's
    /// `op_put.reset()` (`pvxs/ioc/pvalink_channel.cpp:368`); see
    /// `Outbox::lose_put`. No server answers `X`, so the put waits for its
    /// channel.
    #[tokio::test]
    async fn a_disconnect_keeps_only_a_retry_put() {
        for retry in [false, true] {
            let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, retry), None);
            channel.up();
            link.write(own(), "2").await.unwrap();
            assert_eq!(queued(&link), ["2"], "retry={retry}");
            assert!(channel.down("DOWN").is_some());
            assert_eq!(link.put_in_flight(), retry, "retry={retry}");
            assert_eq!(queued(&link).len(), usize::from(retry), "retry={retry}");
        }
    }

    #[cfg(tokio_backend)]
    /// A disconnect that keeps a put for a `retry` write ends a non-retry
    /// writer's wait on it with the disconnect, its write dropped. No server
    /// answers `X`.
    #[tokio::test]
    async fn a_disconnect_ends_a_non_retry_wait_on_a_kept_put() {
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, false), None);
        channel.up();
        let link = Arc::new(link);
        let waiter = tokio::spawn({
            let link = link.clone();
            async move {
                link.put_out_str(own_link(), &out_cfg(false, false), "1", true)
                    .await
            }
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !link.put_in_flight() {
            assert!(
                std::time::Instant::now() < deadline,
                "the put never started"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let retry_b = PvaLinkConfig {
            field: "b".into(),
            ..out_cfg(false, true)
        };
        link.put_out_str(new_link(), &retry_b, "9", false)
            .await
            .unwrap();
        assert!(channel.down("DOWN").is_some());
        let r = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the disconnect ends the wait")
            .unwrap();
        assert!(r.is_err(), "the non-retry write alarms: {r:?}");
        assert!(link.put_in_flight(), "kept for the retry write");
        assert_eq!(queued(&link), ["9"]);
    }

    /// A link's newer write leaves the one a put took to that put's build,
    /// as pvxs keeps `put_queue` apart from `put_scratch`
    /// (`pvxs/ioc/pvalink_channel.cpp:231-235`). No server answers `X`.
    #[tokio::test]
    async fn a_newer_write_leaves_a_queued_one_to_its_put() {
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(true, false), None);
        channel.up();
        link.write(own(), "1").await.unwrap();
        let trigger = PvaLinkConfig {
            field: "b".into(),
            ..out_cfg(false, false)
        };
        link.put_out_str(new_link(), &trigger, "9", false)
            .await
            .unwrap();
        link.write(own(), "2").await.unwrap();
        let mut writes = queued(&link);
        writes.sort();
        assert_eq!(writes, ["1", "9"]);
        assert!(matches!(sole_staged(&link), Some(QueuedPut::Str(s)) if s == "2"));
    }

    /// A write of a link the database removed stages nothing and starts no
    /// put.
    #[tokio::test]
    async fn a_removed_links_write_stages_nothing() {
        let db = epics_base_rs::server::database::PvDatabase::new();
        db.add_record(
            "R",
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        )
        .await
        .unwrap();
        db.put_pv_static("R.OUT", "UP:PV CA").await.unwrap();
        let (_, old) = db
            .record_held_links("R")
            .into_iter()
            .find(|(f, _)| f == "OUT")
            .expect("a held link");
        db.put_pv_no_process("R.OUT", epics_base_rs::types::EpicsValue::String("".into()))
            .await
            .unwrap();
        let ext = old.external().unwrap();
        assert!(ext.open.is_removed());
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, true), None);
        channel.up();
        let r = link
            .put_out_str(
                LinkRef::new(b"UP:PV", ext.open),
                &out_cfg(false, true),
                "1",
                false,
            )
            .await;
        assert!(matches!(r, Err(PvaLinkError::Removed(_))), "{r:?}");
        assert!(!link.put_in_flight());
        assert_eq!(link.staged_count(), 0);
    }

    /// A forward a disconnect kept goes with the write's put that replaces
    /// it, which asks `process=true` for it. No server answers `X`.
    #[tokio::test]
    async fn a_kept_forward_goes_with_the_put_replacing_it() {
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, true), None);
        channel.up();
        link.scan_forward(fwd(), true).await.unwrap();
        assert!(channel.down("DOWN").is_some());
        assert!(link.put_in_flight(), "kept for the retry forward");
        let npp = PvaLinkConfig {
            proc: ProcMode::Npp,
            field: "b".into(),
            ..out_cfg(false, true)
        };
        link.put_out_str(new_link(), &npp, "1", false)
            .await
            .unwrap();
        assert_eq!(request(&link).map(|(proc, _)| proc), Some(ProcMode::Pp));
    }

    /// A link leaving the channel ends a put it leaves owing nothing, its
    /// process request with it, whether or not a disconnect kept the put.
    /// No server answers `X`.
    #[tokio::test]
    async fn a_put_its_only_writer_left_ends() {
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, false), None);
        channel.up();
        let pp = PvaLinkConfig {
            proc: ProcMode::Pp,
            ..out_cfg(false, false)
        };
        let writer = new_link();
        link.put_out_str(writer, &pp, "1", false).await.unwrap();
        assert!(link.put_in_flight());
        link.detach(writer.serial(), &crate::test_reactor());
        assert!(!link.put_in_flight());
    }

    /// A disconnect keeps a `retry` link's staged write and drops any other's
    /// (`pvaLink::onDisconnect`, `pvxs/ioc/pvalink_link.cpp:75-81`); a channel
    /// never up has no disconnect.
    #[tokio::test]
    async fn a_disconnect_keeps_only_retry_staged_writes() {
        for retry in [false, true] {
            let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(true, retry), None);
            assert!(channel.down("DOWN").is_none(), "never up: no disconnect");
            channel.up();
            link.write(own(), "1").await.unwrap();
            assert!(!link.put_in_flight(), "a deferred write is not a put");
            assert!(channel.down("DOWN").is_some());
            assert_eq!(link.staged_count(), usize::from(retry), "retry={retry}");
            assert_eq!(link.num_disconnect(), 1);
        }
    }

    /// A put before the channel's put built replaces it and carries its
    /// writes, the newest per link, as `linkBuildPut` sends every queued
    /// value (`pvxs/ioc/pvalink_channel.cpp:133-147`). No server answers
    /// `X`, so nothing builds.
    #[tokio::test]
    async fn writes_before_a_build_join_one_put() {
        let link = PvaLink::for_test(out_cfg(false, true), None);
        let other = PvaLinkConfig {
            field: "b".into(),
            ..out_cfg(false, true)
        };
        link.write(own(), "1").await.unwrap();
        link.put_out_str(new_link(), &other, "9", false)
            .await
            .unwrap();
        link.write(own(), "2").await.unwrap();
        assert!(link.put_in_flight());
        assert_eq!(link.staged_count(), 0);
        let mut writes = queued(&link);
        writes.sort();
        assert_eq!(writes, ["2", "9"]);
    }

    /// A put dropped before its result ends its block writers' waits: a write
    /// that is over with it is told Disconnected, a retry write that stays for
    /// the next put is told nothing.
    #[test]
    fn a_put_dropped_before_its_result_ends_its_writers_waits() {
        for retry in [false, true] {
            let channel = Arc::new(Connection::default());
            let (waiter, mut waited) = oneshot::channel();
            let sending = {
                let mut out = channel.outbox.lock();
                out.stage(
                    own(),
                    "",
                    StagedPut {
                        value: QueuedPut::Str("3".into()),
                        proc: ProcMode::Default,
                        block: true,
                        retry,
                    },
                    Some(waiter),
                );
                channel
                    .start(&mut out, true)
                    .one_put()
                    .expect("a put starts")
            };
            drop(sending);
            let told = waited.try_recv();
            if retry {
                assert!(matches!(told, Err(oneshot::error::TryRecvError::Closed)));
            } else {
                assert!(matches!(told, Ok((Err(PvaError::Disconnected), _))));
            }
            let left = channel.outbox.lock().going().count();
            assert_eq!(left, usize::from(retry), "retry {retry}");
        }
    }

    /// A put ended by an error the client met before it reached a server, a
    /// search engine that could not bind its socket among them, is logged
    /// once and not restarted, as pvxs's `linkPutDone` logs every failed put
    /// (`pvxs/ioc/pvalink_channel.cpp:192-193`).
    #[test]
    fn a_put_ended_by_a_client_io_error_is_logged_once() {
        let channel = Arc::new(Connection::default());
        let sending = {
            let mut out = channel.outbox.lock();
            out.stage(
                fwd(),
                "",
                StagedPut {
                    value: QueuedPut::Forward,
                    proc: ProcMode::Pp,
                    block: false,
                    retry: false,
                },
                None,
            );
            channel
                .start(&mut out, true)
                .one_put()
                .expect("a forced put starts")
        };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let restarted = channel.land(
            &sending.op,
            Landing::Unsent(PvaError::Io(std::io::Error::other("no socket"))),
            "LAND:IO",
        );
        let mut lines = errlog.finish();
        lines.retain(|m| m.contains("LAND:IO"));
        assert!(restarted.one_put().is_none());
        assert_eq!(
            lines,
            ["LAND:IO PVA link put ERROR: I/O error: no socket\n"]
        );
    }

    /// A put whose INIT was refused prints its failure though the reply to
    /// the put it replaced, landing first, ended it.
    #[test]
    fn a_put_another_landing_ended_prints_its_own_failure() {
        let channel = Arc::new(Connection::default());
        channel.up();
        let life = OpLife::for_test(Arc::new(std::sync::atomic::AtomicBool::new(true)));
        let write = |link: LinkSerial, value: &str| {
            let staged = StagedPut {
                value: QueuedPut::Str(value.into()),
                proc: ProcMode::Default,
                block: false,
                retry: false,
            };
            let written = channel.write(Writer::Own(link), "", staged, false, || false);
            written
                .ok()
                .and_then(|w| w.sending.one_put())
                .expect("the write starts a put")
        };
        let first = write(own(), "1");
        let built = {
            let mut out = channel.outbox.lock();
            let asked = (out.next(&first.op).map(|n| n.asks)).expect("the put has a write to send");
            let mut op = outbox_model::FakeOp::on(life);
            out.build(&first.op, asked, &mut op, "LAND:OTHER")
        };
        let Build::Sent((), data) = built else {
            panic!("the first put sends its DATA");
        };
        let gone = new_link().serial();
        let second = write(gone, "2");
        let init = (channel.outbox.lock().next(&second.op).map(Next::init)).expect("a put to send");
        assert!(channel.detach(gone).one_put().is_none());
        let refused = PvaError::RemoteError(crate::proto::Status::error("INIT refused"));
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let reply = (Ok(()), FencePoint::default());
        channel.outbox.lock().answered(data.at, reply);
        let answered = Landing::Answered(first.op.answer.get().expect("its reply"));
        assert!(
            channel
                .land(&first.op, answered, "LAND:OTHER")
                .one_put()
                .is_none()
        );
        assert!(!channel.outbox.lock().holds(&second.op));
        assert!(
            channel
                .land(
                    &second.op,
                    Landing::Refused(PutAnswer::Refused(refused), init),
                    "LAND:OTHER"
                )
                .one_put()
                .is_none()
        );
        let mut lines = errlog.finish();
        lines.retain(|m| m.contains("LAND:OTHER"));
        assert_eq!(lines, ["LAND:OTHER PVA link put ERROR: INIT refused\n"]);
    }

    /// A reply read after its circuit was lost completes the `retry` write in
    /// its DATA, though another link's put failed in between: sent again, that
    /// write would undo the newer one the reply reported done.
    #[test]
    fn a_late_reply_completes_a_write_another_put_failed_with() {
        let channel = Arc::new(Connection::default());
        channel.up();
        let circuit = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let write = |field: &str, value: &str, retry: bool| {
            let staged = StagedPut {
                value: QueuedPut::Str(value.into()),
                proc: ProcMode::Default,
                block: false,
                retry,
            };
            let written = channel.write(
                Writer::Own(new_link().serial()),
                field,
                staged,
                false,
                || false,
            );
            (written.ok().and_then(|w| w.sending.one_put())).expect("the write starts a put")
        };
        let _older = write("value", "1", true);
        let newer = write("value", "2", false);
        let built = {
            let mut out = channel.outbox.lock();
            let asked = (out.next(&newer.op).map(|n| n.asks)).expect("the put has writes to send");
            let mut op = outbox_model::FakeOp::on(OpLife::for_test(circuit.clone()));
            out.build(&newer.op, asked, &mut op, "LATE:REPLY")
        };
        let Build::Sent((), data) = built else {
            panic!("the put sends its DATA");
        };
        circuit.store(false, Ordering::SeqCst);
        let other = write("control", "3", false);
        let init = (channel.outbox.lock().next(&other.op).map(Next::init)).expect("a put to send");
        let refused = PvaError::RemoteError(crate::proto::Status::error("INIT refused"));
        assert!(
            channel
                .land(
                    &other.op,
                    Landing::Refused(PutAnswer::Refused(refused), init),
                    "LATE:REPLY"
                )
                .one_put()
                .is_none()
        );
        let reply = (Ok(()), FencePoint::default());
        channel.outbox.lock().answered(data.at, reply);
        let answered = Landing::Answered(newer.op.answer.get().expect("its reply"));
        assert!(
            channel
                .land(&newer.op, answered, "LATE:REPLY")
                .one_put()
                .is_none()
        );
        assert!(
            channel
                .down("DOWN")
                .is_some_and(|puts| puts.one_put().is_none())
        );
        assert!(
            channel.connect().one_put().is_none(),
            "a done write goes out again"
        );
    }

    /// A lost write ended by the reply to a newer one: its writer goes on after
    /// the updates before that reply, though one that came earlier is told last.
    #[test]
    fn a_lost_write_is_told_after_the_updates_before_the_newer_ones_reply() {
        use crate::client_native::monitor_queue::{Deliver, DeliveryFence, MonitorSink};
        use crate::proto::{ByteOrder, Command, PvaHeader};
        struct Updates;
        impl Deliver for Updates {
            fn deliver(&mut self, _: &crate::decode::Frame) -> bool {
                true
            }
            fn closed(&mut self) {}
            fn cancelled(&mut self) {}
        }
        let fence = DeliveryFence::new();
        let (sink, monitor) = MonitorSink::new(4, false, &fence);
        monitor.attach_unrun(Box::new(Updates));
        let behind_an_update = || {
            let payload = vec![1, 0, 0, 0, 0];
            let order = ByteOrder::Little;
            let header = PvaHeader::application(true, order, Command::Monitor.code(), 5);
            sink.push(crate::decode::Frame {
                header,
                payload: payload.into(),
            });
            fence.point()
        };
        let channel = Arc::new(Connection::default());
        channel.up();
        let send = |circuit: &Arc<std::sync::atomic::AtomicBool>, field, value: &str, waits| {
            let staged = StagedPut {
                value: QueuedPut::Str(value.into()),
                proc: ProcMode::Npp,
                block: waits,
                retry: waits,
            };
            let link = Writer::Own(new_link().serial());
            let written = channel.write(link, field, staged, false, || false);
            let Ok(Written { sending, waited }) = written else {
                panic!("the write is taken");
            };
            let put = (sending.one_put()).expect("the write starts a put");
            let mut out = channel.outbox.lock();
            let asked = (out.next(&put.op).map(|n| n.asks)).expect("the put has a write to send");
            let mut op = outbox_model::FakeOp::on(OpLife::for_test(circuit.clone()));
            let Build::Sent((), data) = out.build(&put.op, asked, &mut op, "TOLD:AFTER") else {
                panic!("the put sends its DATA");
            };
            (put, data, waited)
        };
        let circuit = || Arc::new(std::sync::atomic::AtomicBool::new(true));
        let (first, second) = (circuit(), circuit());
        let (_older, lost, waited) = send(&first, "value", "1", true);
        first.store(false, Ordering::SeqCst);
        let (_newer, newer, _) = send(&second, "value", "2", false);
        let (_other, other, _) = send(&second, "control", "3", false);
        let earlier = behind_an_update();
        fence.hand_on_ready();
        let later = behind_an_update();
        {
            let mut out = channel.outbox.lock();
            out.answered(newer.at, (Ok(()), later));
            out.answered(other.at, (Ok(()), earlier));
        }
        assert!(channel.lost(&lost, "TOLD:AFTER").one_put().is_none());
        let told = waited.expect("its writer waits").try_recv();
        let (result, after) = told.expect("the newer one's reply ends it");
        assert!(result.is_ok(), "{result:?}");
        assert!(!after.is_reached(), "told ahead of an update before it");
        fence.hand_on_ready();
        assert!(after.is_reached());
    }

    /// Its INIT gave another type, and it comes to its build once the put that
    /// replaced it has sent its DATA.
    #[test]
    fn a_replaced_put_makes_no_later_one_send_an_older_value_back() {
        let channel = Arc::new(Connection::default());
        channel.up();
        let life = || OpLife::for_test(Arc::new(std::sync::atomic::AtomicBool::new(true)));
        let write = |field: &str, value: QueuedPut, proc: ProcMode| {
            let staged = StagedPut {
                value,
                proc,
                block: false,
                retry: false,
            };
            let link = Writer::Own(new_link().serial());
            let written = channel.write(link, field, staged, false, || false);
            (written.ok().and_then(|w| w.sending.one_put())).expect("the write starts a put")
        };
        let build = |put: &Sending, op: &mut outbox_model::FakeOp| {
            let asked = Asked {
                proc: ProcMode::Pp,
                block: false,
            };
            (channel.outbox.lock()).build(&put.op, asked, op, "REPLACED:LATE")
        };
        let older = write("value", QueuedPut::Str("1".into()), ProcMode::Pp);
        let newer = write("control", QueuedPut::Str("2".into()), ProcMode::Pp);
        let built = build(&newer, &mut outbox_model::FakeOp::on(life()));
        assert!(matches!(built, Build::Sent(..)));
        let value = ("value".into(), FieldDesc::Scalar(ScalarType::Double));
        let less = Arc::new(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![value].into(),
        });
        let built = build(&older, &mut outbox_model::FakeOp::of(less, life()));
        assert!(matches!(built, Build::Ended));
        let forward = write("", QueuedPut::Forward, ProcMode::Pp);
        let mut op = outbox_model::FakeOp::on(life());
        assert!(matches!(build(&forward, &mut op), Build::Sent(..)));
        assert_eq!(op.sent("control"), Some("2"));
    }

    /// A put's refusal answers the writes its INIT was asked for, not a `retry`
    /// one in another DATA whose circuit ended since: that one goes again and
    /// keeps its writer's wait, whether the refusal is read before the loss is
    /// told of or after it.
    #[test]
    fn a_refusal_leaves_a_retry_write_its_init_was_not_asked_for() {
        for lost_first in [false, true] {
            let channel = Arc::new(Connection::default());
            channel.up();
            let circuit = Arc::new(std::sync::atomic::AtomicBool::new(true));
            let write = |field: &str, value: &str, retry: bool| {
                let staged = StagedPut {
                    value: QueuedPut::Str(value.into()),
                    proc: ProcMode::Default,
                    block: retry,
                    retry,
                };
                let link = Writer::Own(new_link().serial());
                let written = (channel.write(link, field, staged, false, || false).ok())
                    .expect("the write is taken");
                let put = (written.sending.one_put()).expect("the write starts a put");
                (put, written.waited)
            };
            let (first, wait) = write("value", "1", true);
            let mut wait = wait.expect("a block write waits");
            let built = {
                let mut out = channel.outbox.lock();
                let asked =
                    (out.next(&first.op).map(|n| n.asks)).expect("the put has a write to send");
                let mut op = outbox_model::FakeOp::on(OpLife::for_test(circuit.clone()));
                out.build(&first.op, asked, &mut op, "REFUSED:LATE")
            };
            let Build::Sent((), data) = built else {
                panic!("the put sends its DATA");
            };
            let (other, _) = write("control", "3", false);
            let init =
                (channel.outbox.lock().next(&other.op).map(Next::init)).expect("a put to send");
            circuit.store(false, Ordering::SeqCst);
            let e = PvaError::RemoteError(crate::proto::Status::error("INIT refused"));
            let landing = Landing::Refused(PutAnswer::Refused(e), init);
            let refused = || channel.land(&other.op, landing, "REFUSED:LATE");
            let lost = || channel.lost(&data, "REFUSED:LATE");
            let started = if lost_first {
                [lost(), refused()]
            } else {
                [refused(), lost()]
            };
            let started = started.into_iter().flatten().flatten();
            let again: Vec<_> = started.collect();
            let [again] = &again[..] else {
                panic!("{lost_first}: {} puts", again.len());
            };
            let out = channel.outbox.lock();
            assert!(out.next(&again.op).is_some_and(|n| n.asks.block));
            let sends: Vec<_> = out.going().map(|g| g.write.field.clone()).collect();
            assert_eq!(sends, ["value"], "{lost_first}");
            drop(out);
            assert!(
                wait.try_recv()
                    .is_err_and(|e| e == oneshot::error::TryRecvError::Empty)
            );
        }
    }

    /// The link whose channel has never connected, its client pinned at a
    /// server: pvxs's `pvaLinkChannel` before its monitor's first value.
    #[cfg(tokio_backend)]
    fn down_link(config: PvaLinkConfig, client: PvaClient) -> PvaLink {
        let (mut link, _) = PvaLink::for_test_with_monitor_flag(config, None);
        link.client = client;
        link
    }

    #[cfg(tokio_backend)]
    /// A retry forward on a channel not connected goes to its server at
    /// once with its process override: `pvaScanForward` skips the gate for
    /// `retry` and `put(true)` execs the op (`pvxs/ioc/pvalink_lset.cpp:685-691`,
    /// `pvxs/ioc/pvalink_channel.cpp:258-279`), which waits for its own
    /// channel, not for the monitor.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_forward_on_a_down_channel_reaches_its_server() {
        use crate::proto::ByteOrder;

        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs::default()));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = down_link(
            PvaLinkConfig::defaults_for("FWD:TGT", LinkDirection::Inp),
            client,
        );
        link.scan_forward(fwd(), true).await.unwrap();
        link.put_landed().await;
        assert!(!link.is_connected());
        let seen = obs.lock().unwrap();
        let req_bytes = seen
            .put_init_req
            .as_ref()
            .expect("the forward never went out");
        let mut cur = std::io::Cursor::new(&req_bytes[..]);
        let req_desc = crate::pvdata::encode::decode_type_desc(&mut cur, ByteOrder::Little)
            .expect("pvRequest descriptor");
        let req_val =
            crate::pvdata::encode::decode_pv_field(&req_desc, &mut cur, ByteOrder::Little)
                .expect("pvRequest value");
        assert_eq!(
            *extract_field(&req_val, "record._options.process"),
            PvField::Scalar(ScalarValue::String("true".into()))
        );
        assert!(
            seen.put_data_body.is_some(),
            "the forward's data never went out"
        );
    }

    #[cfg(tokio_backend)]
    /// A put sent while its channel is down outlives a circuit lost before
    /// its INIT reply and goes out on the next circuit, as pvxs's
    /// `GPROp::disconnected` re-pends a Creating op (`src/clientget.cpp:391-395`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_sent_while_down_outlives_a_circuit_lost_before_its_init_reply() {
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs {
            drop_put_inits: 1,
            ..ConnSwitchObs::default()
        }));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = down_link(
            PvaLinkConfig::defaults_for("FWD:TGT", LinkDirection::Inp),
            client,
        );
        link.scan_forward(fwd(), true).await.unwrap();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_inits, 2);
        assert!(seen.put_data_body.is_some(), "the put never went out");
    }

    #[cfg(tokio_backend)]
    /// A forward is a trigger, `retry` or not: sent, it never goes again,
    /// though its reply is lost with the circuit; not sent, it goes on the
    /// next one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_forward_goes_out_once() {
        for retry in [false, true] {
            for (sent, script) in [
                (
                    false,
                    ConnSwitchObs {
                        drop_put_inits: 1,
                        ..ConnSwitchObs::default()
                    },
                ),
                (
                    true,
                    ConnSwitchObs {
                        drop_put_datas: 1,
                        ..ConnSwitchObs::default()
                    },
                ),
            ] {
                let (link, obs) = link_to_script(script, retry).await;
                link.scan_forward(fwd(), true).await.unwrap();
                link.put_landed().await;
                link.connect_for_test();
                link.put_landed().await;
                let inits = if sent { 1 } else { 2 };
                let seen = obs.lock().unwrap();
                assert_eq!(
                    (seen.put_inits, seen.put_datas),
                    (inits, 1),
                    "retry={retry} sent={sent}"
                );
                assert!(taken(&link).is_empty(), "retry={retry} sent={sent}");
            }
        }
    }

    /// A link to the scripted server, `retry` or not, its channel never up.
    #[cfg(tokio_backend)]
    async fn link_to_script(
        obs: ConnSwitchObs,
        retry: bool,
    ) -> (PvaLink, Arc<std::sync::Mutex<ConnSwitchObs>>) {
        link_to_script_pv("OUT:TGT", obs, retry).await
    }

    /// [`link_to_script`] under a PV name of the test's own, for its
    /// [`put_errors`]: the errlog is the whole process's.
    #[cfg(tokio_backend)]
    async fn link_to_script_pv(
        pv: &str,
        obs: ConnSwitchObs,
        retry: bool,
    ) -> (PvaLink, Arc<std::sync::Mutex<ConnSwitchObs>>) {
        let obs = Arc::new(std::sync::Mutex::new(obs));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let config = PvaLinkConfig {
            retry,
            ..PvaLinkConfig::defaults_for(pv, LinkDirection::Out)
        };
        (down_link(config, client), obs)
    }

    #[cfg(tokio_backend)]
    async fn until_server_saw(
        obs: &std::sync::Mutex<ConnSwitchObs>,
        saw: impl Fn(&ConnSwitchObs) -> bool,
    ) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !saw(&obs.lock().unwrap()) {
            assert!(
                std::time::Instant::now() < deadline,
                "the server never saw it"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// The process option the scripted server's last PUT INIT asked.
    #[cfg(tokio_backend)]
    fn asked_process(obs: &ConnSwitchObs) -> String {
        match asked(&obs.put_init_req, "process") {
            PvField::Scalar(ScalarValue::String(asked)) => asked.to_string(),
            other => panic!("process option {other:?}"),
        }
    }

    /// What the PUT INIT `request` asked of `option`.
    #[cfg(tokio_backend)]
    fn asked(request: &Option<Vec<u8>>, option: &str) -> PvField {
        let request = request.as_ref().expect("a PUT INIT");
        let mut cur = std::io::Cursor::new(&request[..]);
        let order = crate::proto::ByteOrder::Little;
        let desc =
            crate::pvdata::encode::decode_type_desc(&mut cur, order).expect("pvRequest descriptor");
        let value = crate::pvdata::encode::decode_pv_field(&desc, &mut cur, order)
            .expect("pvRequest value");
        extract_field(&value, &format!("record._options.{option}")).clone()
    }

    /// The `value` the scripted server's last PUT DATA carried.
    #[cfg(tokio_backend)]
    fn data_value(obs: &ConnSwitchObs) -> f64 {
        let data = obs.put_data_body.as_ref().expect("a PUT DATA");
        let mut cur = std::io::Cursor::new(&data[..]);
        crate::proto::BitSet::decode(&mut cur, crate::proto::ByteOrder::Little)
            .expect("changed bitset");
        let (value, _) = data[cur.position() as usize..]
            .split_first_chunk()
            .expect("a double");
        f64::from_le_bytes(*value)
    }

    #[cfg(tokio_backend)]
    /// A `retry` link's put queued behind a channel not yet created outlives
    /// a disconnect after the first value and goes out on the next circuit,
    /// as `retry` is documented to (`pvalink.rst:99-100`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_queued_at_a_disconnect_goes_out_on_reconnect() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        link.disconnect_for_test();
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A `retry` link's put whose circuit is lost after its INIT goes out on
    /// the next circuit with its write, the channel up before or not.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_lost_after_its_init_goes_out_with_its_write() {
        for first_value in [false, true] {
            let release = Arc::new(tokio::sync::Notify::new());
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    drop_put_inits: 1,
                    release: Some(release.clone()),
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            if first_value {
                link.channel.up();
            }
            link.write(own(), "3").await.unwrap();
            until_server_saw(&obs, |o| o.put_inits == 1).await;
            link.disconnect_for_test();
            release.notify_one();
            link.put_landed().await;
            let seen = obs.lock().unwrap();
            assert_eq!(
                (seen.put_inits, seen.put_datas),
                (2, 1),
                "first_value={first_value}"
            );
            assert_eq!(data_value(&seen), 3.0, "first_value={first_value}");
        }
    }

    #[cfg(tokio_backend)]
    /// A `retry` link's put whose circuit is lost after its DATA goes out
    /// again with its write, though the server may have applied the first:
    /// the newest value is never lost. pvxs's re-pended op sends the readback
    /// instead, `linkBuildPut` having taken the write (`pvalink_channel.cpp:135`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_lost_after_its_data_goes_out_again_with_its_write() {
        for first_value in [false, true] {
            let release = Arc::new(tokio::sync::Notify::new());
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    drop_put_datas: 1,
                    release: Some(release.clone()),
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            if first_value {
                link.channel.up();
            }
            link.write(own(), "3").await.unwrap();
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            link.disconnect_for_test();
            release.notify_one();
            link.put_landed().await;
            let seen = obs.lock().unwrap();
            assert_eq!(
                (seen.put_inits, seen.put_datas),
                (2, 2),
                "first_value={first_value}"
            );
            assert_eq!(data_value(&seen), 3.0, "first_value={first_value}");
        }
    }

    #[cfg(tokio_backend)]
    /// A put whose DATA is left to another sender of its circuit, whose write
    /// then fails, ends as one whose circuit is lost after its DATA: over with
    /// `Disconnected`, or sent again for a `retry` link. Either way the link
    /// is free for the next write.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_left_to_a_write_that_fails_is_lost_with_its_circuit() {
        use crate::client_native::server_conn::tests::WriteUnderWay;

        for retry in [false, true] {
            let release = Arc::new(tokio::sync::Notify::new());
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    hold_readbacks: 1,
                    release: Some(release.clone()),
                    ..ConnSwitchObs::default()
                },
                retry,
            )
            .await;
            let link = Arc::new(link);
            link.channel.up();
            let put = tokio::spawn({
                let link = link.clone();
                async move {
                    let config = &link.config;
                    link.put_out_str(own_link(), config, "3", true).await
                }
            });
            until_server_saw(&obs, |o| o.readbacks == 1).await;
            let channel = link.client.channel("OUT:TGT").await.unwrap();
            let (conn, _) = channel.ensure_active().await.unwrap();
            let write = WriteUnderWay::on(conn);
            release.notify_one();
            until_server_saw(&obs, |_| write.left() > 0).await;
            write.fail();

            let put = tokio::time::timeout(fact_budget::FACT_BUDGET, put).await;
            let put = put.expect("the write still waits").unwrap();
            link.put_landed().await;
            assert_eq!(queued(&link), [""; 0], "retry={retry}");
            if retry {
                assert!(put.is_ok(), "{put:?}");
                assert_eq!(data_value(&obs.lock().unwrap()), 3.0);
            } else {
                let lost = matches!(&put, Err(PvaLinkError::Pva(PvaError::Disconnected)));
                assert!(lost, "{put:?}");
            }
            let again = usize::from(retry);
            assert_eq!(obs.lock().unwrap().put_datas, again, "retry={retry}");

            link.write(own(), "4").await.unwrap();
            link.put_landed().await;
            let seen = obs.lock().unwrap();
            assert_eq!((seen.put_datas, data_value(&seen)), (again + 1, 4.0));
        }
    }

    #[cfg(tokio_backend)]
    /// A put that learns of its lost circuit after the channel is up again
    /// leaves the writes staged since: only the monitor's disconnect sorts
    /// them. The completed put's restart sends the staged write.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_losing_its_circuit_late_keeps_writes_staged_since() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_inits: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        link.disconnect_for_test();
        link.channel.up();
        let deferred = PvaLinkConfig {
            defer: true,
            retry: false,
            ..link.config.clone()
        };
        link.put_out_str(new_link(), &deferred, "8", false)
            .await
            .unwrap();
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 2);
        assert_eq!(data_value(&seen), 8.0);
    }

    #[cfg(tokio_backend)]
    /// A refused INIT is the write's answer, `retry` or not: one line tells of
    /// it, and neither the next connect nor the next put sends it, the refusal
    /// gone. pvxs keeps its `put_queue` for the next put
    /// (`pvxs/ioc/pvalink_channel.cpp:135-146`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_refused_before_its_build_ends_its_writes() {
        for (pv, retry) in [("INIT:ONCE", false), ("INIT:RETRY", true)] {
            let (link, obs) = link_to_script_pv(
                pv,
                ConnSwitchObs {
                    refuse_inits_from: 1,
                    ..ConnSwitchObs::default()
                },
                retry,
            )
            .await;
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            link.channel.up();
            link.write(own(), "3").await.unwrap();
            link.put_landed().await;
            assert!(taken(&link).is_empty(), "{pv}");
            obs.lock().unwrap().refuse_inits_from = 0;
            link.disconnect_for_test();
            link.connect_for_test();
            link.put_landed().await;
            assert_eq!(obs.lock().unwrap().put_inits, 1, "{pv}");
            link.channel.up();
            link.scan_forward(fwd(), false).await.unwrap();
            link.put_landed().await;
            let lines = put_errors(&link, errlog);
            assert_eq!(lines, [format!("{pv} PVA link put ERROR: PUT refused\n")]);
            let seen = obs.lock().unwrap();
            assert_eq!((seen.put_inits, seen.put_datas), (2, 1), "{pv}");
            assert_eq!(data_value(&seen), 5.0, "{pv}: the readback");
        }
    }

    #[cfg(tokio_backend)]
    /// An unreadable reply is an answer too, to an INIT (0x08), a readback
    /// (0x40) or a DATA (0x00): it ends the write and its writer's wait with
    /// one line, and the circuit it resets is reset once. Every later write
    /// goes out, however many replies stay unreadable.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_unreadable_reply_ends_the_write() {
        for (subcmd, retry, garbled) in [
            (0x08, true, 1),
            (0x40, true, 1),
            (0x00, false, 1),
            (0x00, true, 1),
            (0x00, true, 3),
        ] {
            let case = format!("{subcmd:#x} retry={retry} garbled={garbled}");
            let pv = format!("GARBLED:{subcmd:x}:{retry}:{garbled}");
            let (link, obs) = link_to_script_pv(
                &pv,
                ConnSwitchObs {
                    garble: Some((subcmd, garbled)),
                    ..ConnSwitchObs::default()
                },
                retry,
            )
            .await;
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            for nth in 1..=garbled {
                link.channel.up();
                let value = nth.to_string();
                let waited = tokio::time::timeout(
                    fact_budget::FACT_BUDGET,
                    link.put_out_str(own_link(), link.config(), &value, true),
                )
                .await
                .expect("the wait ended");
                assert!(waited.is_err(), "{case}: {waited:?}");
                link.put_landed().await;
                assert!(taken(&link).is_empty(), "{case}");
                link.disconnect_for_test();
                link.connect_for_test();
                link.put_landed().await;
            }
            link.channel.up();
            link.write(own(), "9").await.unwrap();
            link.put_landed().await;
            let lines = put_errors(&link, errlog);
            assert_eq!(lines.len(), garbled, "{case}: {lines:?}");
            let line = format!("{pv} PVA link put ERROR: protocol error: unreadable reply: ");
            assert!(lines.iter().all(|l| l.starts_with(&line)), "{lines:?}");
            let seen = obs.lock().unwrap();
            let datas = if subcmd == 0 { garbled + 1 } else { 1 };
            assert_eq!(
                (seen.circuits, seen.put_inits, seen.put_datas),
                (garbled + 1, garbled + 1, datas),
                "{case}"
            );
            assert_eq!(data_value(&seen), 9.0, "{case}");
        }
    }

    #[cfg(tokio_backend)]
    /// An unreadable reply costs the other links of its circuit nothing: a
    /// retry write in flight there goes again on the next one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_unreadable_reply_leaves_the_circuits_other_links_their_writes() {
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs {
            garble: Some((0x00, 1)),
            unanswered_datas: 1,
            ..ConnSwitchObs::default()
        }));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = |pv: &str| {
            let config = PvaLinkConfig {
                retry: true,
                ..PvaLinkConfig::defaults_for(pv, LinkDirection::Out)
            };
            down_link(config, client.clone())
        };
        let (other, garbled) = (link("OUT:OTHER"), link("OUT:GARBLED"));
        other.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        garbled.write(own(), "4").await.unwrap();
        garbled.put_landed().await;
        assert!(taken(&garbled).is_empty());
        other.put_landed().await;
        assert!(taken(&other).is_empty());
        let seen = obs.lock().unwrap();
        assert_eq!((seen.circuits, seen.put_datas), (2, 3));
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A put whose result lands after a disconnect kept it leaves nothing
    /// queued: its built writes end with it, delivered or refused.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_landing_after_its_loss_leaves_nothing_queued() {
        for refuse_data in [0, 1] {
            let release = Arc::new(tokio::sync::Notify::new());
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    hold_data_replies: 1,
                    refuse_data,
                    release: Some(release.clone()),
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            link.channel.up();
            link.write(own(), "3").await.unwrap();
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            link.disconnect_for_test();
            release.notify_one();
            link.put_landed().await;
            assert_eq!(
                obs.lock().unwrap().put_datas,
                1,
                "refuse_data={refuse_data}"
            );
            assert!(taken(&link).is_empty(), "refuse_data={refuse_data}");
        }
    }

    #[cfg(tokio_backend)]
    /// A kept put goes out without what the disconnect dropped: a non-retry
    /// forward link's `process=true` goes with its force, and the retry write
    /// it kept asks its own NPP. pvxs asks only what the put itself took from
    /// the scratch (`pvxs/ioc/pvalink_channel.cpp:228-260`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_kept_put_takes_its_process_option_from_what_it_kept() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs {
            accept: Some(accept.clone()),
            ..ConnSwitchObs::default()
        }));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = down_link(
            PvaLinkConfig {
                retry: true,
                proc: ProcMode::Npp,
                ..PvaLinkConfig::defaults_for("OUT:TGT", LinkDirection::Out)
            },
            client,
        );
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        link.scan_forward(fwd(), false).await.unwrap();
        link.disconnect_for_test();
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        let req_bytes = seen.put_init_req.as_ref().expect("a PUT INIT");
        let mut cur = std::io::Cursor::new(&req_bytes[..]);
        let order = crate::proto::ByteOrder::Little;
        let req_desc =
            crate::pvdata::encode::decode_type_desc(&mut cur, order).expect("pvRequest descriptor");
        let req_val = crate::pvdata::encode::decode_pv_field(&req_desc, &mut cur, order)
            .expect("pvRequest value");
        assert_eq!(
            *extract_field(&req_val, "record._options.process"),
            PvField::Scalar(ScalarValue::String("false".into()))
        );
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A non-retry put that sees its own circuit lost re-pends its write, as
    /// pvxs's op does (`src/clientget.cpp:380-395`): only the monitor's
    /// disconnect drops it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_losing_its_circuit_keeps_its_writes_for_the_monitor() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_inits: 1,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (2, 1));
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A retry write whose circuit was lost after its DATA ends when the put
    /// sending it again is refused before its build, as any write does.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_lost_write_ends_when_its_resend_is_refused() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_datas: 1,
                refuse_inits_from: 2,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        link.put_landed().await;
        assert_eq!(obs.lock().unwrap().put_inits, 2);
        assert!(taken(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// An INIT asked before a disconnect changed what its put asks is not
    /// built: the put begins again with what it kept.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_begun_before_a_disconnect_asks_again_what_it_kept() {
        let release = Arc::new(tokio::sync::Notify::new());
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs {
            hold_init_replies: 1,
            release: Some(release.clone()),
            ..ConnSwitchObs::default()
        }));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let link = down_link(
            PvaLinkConfig {
                retry: true,
                defer: true,
                proc: ProcMode::Npp,
                ..PvaLinkConfig::defaults_for("OUT:TGT", LinkDirection::Out)
            },
            client,
        );
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        link.scan_forward(fwd(), false).await.unwrap();
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        link.disconnect_for_test();
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (2, 1));
        let req_bytes = seen.put_init_req.as_ref().expect("a PUT INIT");
        let mut cur = std::io::Cursor::new(&req_bytes[..]);
        let order = crate::proto::ByteOrder::Little;
        let req_desc =
            crate::pvdata::encode::decode_type_desc(&mut cur, order).expect("pvRequest descriptor");
        let req_val = crate::pvdata::encode::decode_pv_field(&req_desc, &mut cur, order)
            .expect("pvRequest value");
        assert_eq!(
            *extract_field(&req_val, "record._options.process"),
            PvField::Scalar(ScalarValue::String("false".into()))
        );
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A disconnect drops a non-retry writer's `block` with its write and
    /// its wait: a put replacing the kept one asks no block for it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_disconnect_drops_a_non_retry_writers_block() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let obs = Arc::new(std::sync::Mutex::new(ConnSwitchObs {
            accept: Some(accept.clone()),
            ..ConnSwitchObs::default()
        }));
        let addr = spawn_conn_switch_server(obs.clone(), false).await;
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let retry = PvaLinkConfig {
            retry: true,
            ..PvaLinkConfig::defaults_for("OUT:TGT", LinkDirection::Out)
        };
        let waiting = PvaLinkConfig {
            field: "other".into(),
            ..PvaLinkConfig::defaults_for("OUT:TGT", LinkDirection::Out)
        };
        let link = Arc::new(down_link(retry.clone(), client));
        link.channel.up();
        link.put_out_str(own_link(), &retry, "3", false)
            .await
            .unwrap();
        let waiter = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(new_link(), &waiting, "1", true).await }
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while queued(&link).len() < 2 {
            assert!(
                std::time::Instant::now() < deadline,
                "the block write never started its put"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        link.disconnect_for_test();
        assert!(
            tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                .await
                .expect("the disconnect ends the non-retry wait")
                .unwrap()
                .is_err()
        );
        link.put_out_str(own_link(), &retry, "4", false)
            .await
            .unwrap();
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        // The replaced put's INIT may reach the server after its own.
        let req_bytes = seen.data_init_req.as_ref().expect("a PUT INIT");
        let mut cur = std::io::Cursor::new(&req_bytes[..]);
        let order = crate::proto::ByteOrder::Little;
        let req_desc =
            crate::pvdata::encode::decode_type_desc(&mut cur, order).expect("pvRequest descriptor");
        let req_val = crate::pvdata::encode::decode_pv_field(&req_desc, &mut cur, order)
            .expect("pvRequest value");
        assert_eq!(
            *extract_field(&req_val, "record._options.block"),
            PvField::Scalar(ScalarValue::Boolean(false))
        );
        assert_eq!(data_value(&seen), 4.0);
    }

    #[cfg(tokio_backend)]
    /// A disconnect the put's circuit outlives, as the monitor's `Finished`
    /// or a loss the put saw and got past first, leaves its DATA live: a put
    /// replacing it does not send that again.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_replaced_after_a_disconnect_its_circuit_outlived_sends_nothing_again() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_data_replies: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        link.disconnect_for_test();
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &other, "1", false)
            .await
            .unwrap();
        assert_eq!(queued(&link), ["1"]);
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 2);
        let data = seen.put_data_body.as_ref().expect("a PUT DATA");
        let marked = crate::proto::BitSet::decode(
            &mut std::io::Cursor::new(&data[..]),
            crate::proto::ByteOrder::Little,
        )
        .expect("changed bitset");
        assert_eq!(marked.iter().next(), None, "the target has no such field");
    }

    #[cfg(tokio_backend)]
    /// A kept put replaced while the channel is down sends nothing of its
    /// own: the newest write goes out once.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_kept_put_replaced_while_down_sends_the_newest_once() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "1").await.unwrap();
        link.disconnect_for_test();
        link.write(own(), "2").await.unwrap();
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 2.0);
    }

    #[cfg(tokio_backend)]
    /// A link dropped while its channel is down sends nothing: its kept put
    /// ends with it. A second link's write on the same client is the one put
    /// the server sees.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_link_dropped_while_down_sends_nothing() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "1").await.unwrap();
        link.disconnect_for_test();
        assert!(link.put_in_flight());
        let (config, client) = (link.config.clone(), link.client.clone());
        drop(link);
        let witness = down_link(config, client);
        witness.write(LinkSerial::new(), "7").await.unwrap();
        accept.notify_one();
        witness.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 7.0);
    }

    #[cfg(tokio_backend)]
    /// A `retry` write that waits (`pvaPutValueAsync`) on a put a disconnect
    /// kept ends with the re-sent put's result, not with the disconnect.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_waiting_retry_write_ends_with_the_resent_put() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_inits: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        let link = Arc::new(link);
        let waiter = tokio::spawn({
            let link = link.clone();
            async move {
                let write = StagedPut {
                    value: QueuedPut::Str("3".into()),
                    proc: link.config.proc,
                    block: true,
                    retry: true,
                };
                link.put(Writer::Own(own()), "", write, false).await
            }
        });
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        link.disconnect_for_test();
        release.notify_one();
        let sent = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the put ended")
            .unwrap()
            .unwrap();
        assert_eq!(sent, 1, "the re-sent put's result, not the disconnect");
        assert_eq!(obs.lock().unwrap().put_datas, 1);
    }

    #[cfg(tokio_backend)]
    /// The record waiting for a `retry` write alarms once the write is given
    /// up: lost with its circuit, and a newer one, lost too, went out over it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_waiting_retry_write_given_up_fails() {
        for proc in [ProcMode::Npp, ProcMode::Pp] {
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    unanswered_datas: 1,
                    close_at_data: 2,
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            let link = Arc::new(link);
            let kept = PvaLinkConfig {
                proc,
                ..link.config().clone()
            };
            let newer = PvaLinkConfig {
                retry: false,
                ..kept.clone()
            };
            let waiter = tokio::spawn({
                let link = link.clone();
                async move { link.put_out_str(own_link(), &kept, "3", true).await }
            });
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            link.put_out_str(new_link(), &newer, "5", false)
                .await
                .unwrap();
            let told = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                .await
                .expect("the wait ends")
                .unwrap();
            assert!(told.is_err(), "{proc:?}: the server may have neither");
        }
    }

    #[cfg(tokio_backend)]
    /// The record waiting for a `retry` write goes on without an alarm once its
    /// put ends unsent: the write stays for the next one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_waiting_retry_write_that_stays_is_no_failure() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_init_replies: 1,
                release: Some(Arc::new(tokio::sync::Notify::new())),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        let link = Arc::new(link);
        let waiter = tokio::spawn({
            let link = link.clone();
            async move {
                let cfg = link.config().clone();
                link.put_out_str(own_link(), &cfg, "3", true).await
            }
        });
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        let op = link.channel.outbox.lock().put.as_ref().unwrap().op.clone();
        let next = link
            .channel
            .land(&op, Landing::Unsent(PvaError::Timeout), "T");
        assert!(next.one_put().is_none());
        let told = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the wait ends")
            .unwrap();
        assert!(told.is_ok(), "{told:?}");
        assert_eq!(taken(&link), ["3"]);
    }

    #[cfg(tokio_backend)]
    /// A write ends with the reply to its own DATA: the forward after it sends
    /// the readback, and the loss of their circuit sends nothing again.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_sent_write_ends_with_its_reply() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                close_at_data: 2,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        link.put_landed().await;
        link.scan_forward(fwd(), true).await.unwrap();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (2, 2));
        assert_eq!(data_value(&seen), 5.0);
    }

    #[cfg(tokio_backend)]
    /// The reply to a later DATA to another field does not end a sent write,
    /// which its server may still refuse or finish after it: once the circuit
    /// is lost, the next build sends the write again.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_sent_write_outlives_the_reply_to_another_fields_data() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                close_at_data: 3,
                has_other: true,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &other, "1", false)
            .await
            .unwrap();
        link.put_landed().await;
        assert_eq!(taken(&link), ["3"]);
        link.scan_forward(fwd(), true).await.unwrap();
        link.put_landed().await;
        assert!(taken(&link).is_empty());
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 4);
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// The reply to a replaced put's DATA still ends the writes in it: the
    /// op lives until that reply, though the put replacing it fails at its
    /// INIT and sends no DATA of its own.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_replaced_puts_reply_still_ends_its_writes() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_data_replies: 1,
                refuse_inits_from: 2,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &other, "1", false)
            .await
            .unwrap();
        release.notify_one();
        link.put_landed().await;
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !taken(&link).is_empty() {
            assert!(
                std::time::Instant::now() < deadline,
                "the reply never ended the write"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(obs.lock().unwrap().put_datas, 1);
    }

    #[cfg(tokio_backend)]
    /// A put replaced after its DATA went out ends, its op with it, before a
    /// later DATA to its field goes out, whose reply answers its writes too:
    /// a server answering no DATA holds one op per field.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_replaced_put_ends_once_a_later_data_is_out_on_its_binding() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 2,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        link.put_out_str(new_link(), link.config(), "1", false)
            .await
            .unwrap();
        until_server_saw(&obs, |o| o.put_datas == 2 && o.request_destroys == 1).await;
        assert_eq!(taken(&link), ["1", "3"], "no reply answered either");
        link.write(own(), "4").await.unwrap();
        link.put_landed().await;
        assert!(
            taken(&link).is_empty(),
            "the third DATA's reply answers all"
        );
    }

    #[cfg(tokio_backend)]
    /// A non-retry write is over with the circuit its DATA was on, its monitor
    /// yet to tell of the loss, in one line, and the put it leaves nothing
    /// sends nothing: no stale readback goes out.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_non_retry_write_is_over_with_the_circuit_of_its_data() {
        let (link, obs) = link_to_script_pv(
            "UP:LOST",
            ConnSwitchObs {
                drop_put_datas: 1,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        link.write(own(), "3").await.unwrap();
        link.put_landed().await;
        assert!(link.is_connected(), "no monitor told of the loss");
        assert!(taken(&link).is_empty());
        assert_eq!(
            put_errors(&link, errlog),
            ["UP:LOST PVA link put ERROR: channel disconnected\n"]
        );
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (1, 1));
    }

    #[cfg(tokio_backend)]
    async fn until_taken(link: &PvaLink) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while link.admission(false) == PutAdmission::Refused {
            assert!(
                std::time::Instant::now() < deadline,
                "the channel never had a server"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    #[cfg(tokio_backend)]
    /// A non-retry write is refused while its channel has no server and sent
    /// once it has one, its monitor's first value still to come: the value
    /// that processed its record may be a channel's found with it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_non_retry_write_waits_for_a_server_not_for_a_value() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.start_monitor(None, &crate::test_reactor());
        let refused = link.write(own(), "3").await;
        assert!(matches!(refused, Err(PvaLinkError::Disconnected(_))));
        accept.notify_one();
        until_taken(&link).await;
        link.write(own(), "4").await.unwrap();
        link.put_landed().await;
        assert_eq!(
            link.admission(false),
            PutAdmission::Opening,
            "the server sends no value"
        );
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 4.0);
    }

    #[cfg(tokio_backend)]
    /// A non-retry write taken before the first value is dropped with the
    /// server it was taken for, in one line: the next server gets no old
    /// value.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_non_retry_write_is_dropped_with_a_server_lost_before_a_value() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script_pv(
            "EARLY:LOST",
            ConnSwitchObs {
                drop_put_inits: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        link.start_monitor(None, &crate::test_reactor());
        until_taken(&link).await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        release.notify_one();
        link.put_landed().await;
        assert_eq!((taken(&link).len(), link.staged_count()), (0, 0));
        assert_eq!(obs.lock().unwrap().put_datas, 0);
        until_taken(&link).await;
        link.write(own(), "4").await.unwrap();
        link.put_landed().await;
        assert_eq!(
            put_errors(&link, errlog),
            ["EARLY:LOST PVA link put ERROR: channel disconnected\n"]
        );
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 4.0);
    }

    #[cfg(tokio_backend)]
    /// The writes that wait for the channel's first server reach it newest
    /// last, and none is told lost: a `retry` link's from the start, any
    /// other's from the server found on.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn the_newest_write_before_the_first_value_is_the_last_sent() {
        for (pv, retry) in [("EARLY:TWO", false), ("EARLY:KEPT", true)] {
            let accept = Arc::new(tokio::sync::Notify::new());
            let release = Arc::new(tokio::sync::Notify::new());
            let (link, obs) = link_to_script_pv(
                pv,
                ConnSwitchObs {
                    accept: Some(accept.clone()),
                    hold_init_replies: 1,
                    release: Some(release.clone()),
                    ..ConnSwitchObs::default()
                },
                retry,
            )
            .await;
            let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
            link.start_monitor(None, &crate::test_reactor());
            if !retry {
                accept.notify_one();
                until_taken(&link).await;
            }
            link.write(own(), "3").await.unwrap();
            link.write(own(), "4").await.unwrap();
            accept.notify_one();
            until_server_saw(&obs, |o| o.put_inits == 1).await;
            link.write(own(), "5").await.unwrap();
            release.notify_one();
            link.put_landed().await;
            assert!(!link.is_connected(), "the server sends no value");
            assert_eq!(data_value(&obs.lock().unwrap()), 5.0, "retry {retry}");
            assert!(taken(&link).is_empty() && link.staged_count() == 0);
            let lines = put_errors(&link, errlog);
            assert!(lines.is_empty(), "{lines:?}");
        }
    }

    #[cfg(tokio_backend)]
    /// A channel whose server refuses its monitor gets no value to wait for:
    /// no non-retry write is taken, its circuit up all the same.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_channel_whose_monitor_was_refused_takes_no_non_retry_write() {
        let refuse = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                refuse_monitor: Some(refuse.clone()),
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.start_monitor(None, &crate::test_reactor());
        until_taken(&link).await;
        refuse.notify_one();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while link.admission(false) != PutAdmission::Refused {
            assert!(
                std::time::Instant::now() < deadline,
                "the refused monitor's channel still takes writes"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(link.client.is_found("OUT:TGT"), "its circuit is up");
        let refused = link.write(own(), "4").await;
        assert!(matches!(refused, Err(PvaLinkError::Disconnected(_))));
        assert_eq!(obs.lock().unwrap().put_inits, 0);
    }

    #[cfg(tokio_backend)]
    /// The channel's put its writers' leaving left nothing to send ends with
    /// the reply answering the last write it waited on, a replaced put's.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_its_writers_left_ends_with_the_reply_it_waited_on() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_data_replies: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let leaving = new_link();
        link.put_out_str(leaving, link.config(), "1", false)
            .await
            .unwrap();
        link.detach(leaving.serial(), &crate::test_reactor());
        assert!(link.put_in_flight(), "the first DATA is unanswered");
        release.notify_one();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while link.put_in_flight() {
            assert!(std::time::Instant::now() < deadline, "the put never ended");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(taken(&link).is_empty());
        assert_eq!(obs.lock().unwrap().put_datas, 1);
    }

    /// A link to a server that never answers its first PUT DATA, its channel
    /// up: `writer`'s 3 is in that DATA, and `sibling`'s deferred 8 is staged
    /// behind it.
    #[cfg(tokio_backend)]
    async fn staged_behind_an_unanswered_put(
        writer: LinkRef<'_>,
        sibling: LinkRef<'_>,
        sibling_retry: bool,
    ) -> (PvaLink, Arc<std::sync::Mutex<ConnSwitchObs>>) {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        link.put_out_str(writer, link.config(), "3", false)
            .await
            .unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let deferred = PvaLinkConfig {
            defer: true,
            retry: sibling_retry,
            ..link.config().clone()
        };
        link.put_out_str(sibling, &deferred, "8", false)
            .await
            .unwrap();
        assert_eq!(link.staged_count(), 1);
        (link, obs)
    }

    #[cfg(tokio_backend)]
    /// A write staged behind a put goes out though the put's only writer
    /// leaves before the reply, as pvxs's `~pvaLink` leaves `op_put` to
    /// `linkPutDone`, which puts again
    /// (`pvxs/ioc/pvalink_channel.cpp:205-208`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_write_staged_behind_a_put_its_writer_left_goes_out() {
        let leaving = new_link();
        let (link, obs) = staged_behind_an_unanswered_put(leaving, new_link(), false).await;
        link.detach(leaving.serial(), &crate::test_reactor());
        until_server_saw(&obs, |o| o.put_datas == 2).await;
        link.put_landed().await;
        assert_eq!(data_value(&obs.lock().unwrap()), 8.0);
    }

    #[cfg(tokio_backend)]
    /// A `retry` write staged behind a put a disconnect ends goes out on the
    /// next circuit, though it was deferred.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_write_staged_behind_a_put_a_disconnect_ended_goes_out() {
        let (link, obs) = staged_behind_an_unanswered_put(new_link(), new_link(), true).await;
        link.disconnect_for_test();
        until_server_saw(&obs, |o| o.put_datas == 2).await;
        link.put_landed().await;
        assert_eq!(data_value(&obs.lock().unwrap()), 8.0);
    }

    #[cfg(tokio_backend)]
    /// A write staged behind a put its writer left goes out once a replaced
    /// put's reply, though a refusal, answers the last write that put waited
    /// on: the refusal is not the channel's put's own.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_replaced_puts_refusal_leaves_a_staged_write_to_go_out() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_data_replies: 1,
                refuse_data: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        // The server reads nothing more until `release`, so the replacing
        // put builds nothing before its writer leaves.
        let leaving = new_link();
        link.put_out_str(leaving, link.config(), "1", false)
            .await
            .unwrap();
        let deferred = PvaLinkConfig {
            defer: true,
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &deferred, "8", false)
            .await
            .unwrap();
        link.detach(leaving.serial(), &crate::test_reactor());
        release.notify_one();
        until_server_saw(&obs, |o| o.put_datas == 2).await;
        link.put_landed().await;
        assert_eq!(data_value(&obs.lock().unwrap()), 8.0);
    }

    #[cfg(tokio_backend)]
    /// A put left nothing to send while another put's DATA is out sends the
    /// retry write in that DATA once a disconnect keeps it, its binding lost.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_with_nothing_to_send_sends_what_a_disconnect_kept() {
        let (release, kill) = (
            Arc::new(tokio::sync::Notify::new()),
            Arc::new(tokio::sync::Notify::new()),
        );
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_init_replies: 2,
                unanswered_datas: 1,
                release: Some(release.clone()),
                kill: Some(kill.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        release.notify_one();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let leaving = new_link();
        link.put_out_str(leaving, link.config(), "1", false)
            .await
            .unwrap();
        until_server_saw(&obs, |o| o.put_inits == 2).await;
        link.detach(leaving.serial(), &crate::test_reactor());
        release.notify_one();
        // The second put built nothing and let its op go.
        until_server_saw(&obs, |o| o.request_destroys == 1).await;
        kill.notify_one();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !sent_on_a_lost_binding(&link) {
            assert!(
                std::time::Instant::now() < deadline,
                "the circuit never went"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        link.disconnect_for_test();
        until_server_saw(&obs, |o| o.put_datas == 2).await;
        link.put_landed().await;
        assert_eq!(data_value(&obs.lock().unwrap()), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A retry write in a replaced put's DATA goes out again when its circuit
    /// is lost, though the channel's monitor, down all along, tells no
    /// disconnect: with the channel's put, left nothing to send, or a new one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_write_lost_while_the_monitor_is_down_goes_out_again() {
        for put_left in [true, false] {
            let (release, kill) = (
                Arc::new(tokio::sync::Notify::new()),
                Arc::new(tokio::sync::Notify::new()),
            );
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    hold_init_replies: 2,
                    unanswered_datas: 1,
                    release: Some(release.clone()),
                    kill: Some(kill.clone()),
                    has_other: true,
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            let link = Arc::new(link);
            let cfg = link.config().clone();
            let waiter = tokio::spawn({
                let (link, cfg) = (link.clone(), cfg.clone());
                async move { link.put_out_str(own_link(), &cfg, "3", true).await }
            });
            until_server_saw(&obs, |o| o.put_inits == 1).await;
            release.notify_one();
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            let sibling = new_link();
            let other = PvaLinkConfig {
                field: "other".into(),
                ..cfg.clone()
            };
            link.put_out_str(sibling, &other, "1", false).await.unwrap();
            until_server_saw(&obs, |o| o.put_inits == 2).await;
            if put_left {
                link.detach(sibling.serial(), &crate::test_reactor());
            }
            release.notify_one();
            if put_left {
                // The second put built nothing and let its op go.
                until_server_saw(&obs, |o| o.request_destroys == 1).await;
            } else {
                link.put_landed().await;
            }
            assert_eq!(link.put_in_flight(), put_left);
            assert_eq!(taken(&link), ["3"], "its own reply never came");
            let sent = obs.lock().unwrap().put_datas;
            kill.notify_one();
            until_server_saw(&obs, |o| o.put_datas == sent + 1).await;
            assert_eq!(data_value(&obs.lock().unwrap()), 3.0);
            let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                .await
                .expect("the waiter ended")
                .unwrap();
            assert!(waited.is_ok(), "{waited:?}");
        }
    }

    #[cfg(tokio_backend)]
    /// A block write's wait ends with the reply answering it, whatever ends
    /// the put replacing its own after: here its only other writer leaves.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_block_write_ends_with_the_reply_answering_it() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_init_replies: 2,
                hold_data_replies: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        let link = Arc::new(link);
        let cfg = link.config().clone();
        let waiter = tokio::spawn({
            let (link, cfg) = (link.clone(), cfg.clone());
            async move { link.put_out_str(own_link(), &cfg, "3", true).await }
        });
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        release.notify_one();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let leaving = new_link();
        link.put_out_str(leaving, &cfg, "1", false).await.unwrap();
        release.notify_one();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while taken(&link).contains(&"3".to_string()) {
            assert!(std::time::Instant::now() < deadline, "the reply never came");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        link.detach(leaving.serial(), &crate::test_reactor());
        assert!(!link.put_in_flight(), "nothing left to send");
        let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the waiter ended")
            .unwrap();
        assert!(waited.is_ok(), "{waited:?}");
        release.notify_one();
    }

    #[cfg(tokio_backend)]
    /// Another link's write to the field of a block write no reply answers
    /// replaces its DATA, and asks `block` for it: the reply to that one ends
    /// the wait, and a refusal of the replaced one crossing it does not.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn the_reply_to_the_data_replacing_a_block_writes_ends_its_wait() {
        for script in [
            ConnSwitchObs {
                unanswered_datas: 1,
                ..ConnSwitchObs::default()
            },
            ConnSwitchObs {
                late_data_replies: 1,
                refuse_data: 1,
                ..ConnSwitchObs::default()
            },
        ] {
            let (link, obs) = link_to_script(script, false).await;
            link.channel.up();
            let link = Arc::new(link);
            let cfg = link.config().clone();
            let waiter = tokio::spawn({
                let (link, cfg) = (link.clone(), cfg.clone());
                async move { link.put_out_str(own_link(), &cfg, "3", true).await }
            });
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            let plain = link.put_out_str(new_link(), &cfg, "1", false).await;
            plain.unwrap();
            let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                .await
                .expect("the waiter ended")
                .unwrap();
            assert!(waited.is_ok(), "{waited:?}");
            let seen = obs.lock().unwrap();
            assert_eq!((seen.put_datas, data_value(&seen)), (2, 1.0));
            assert_eq!(
                asked(&seen.data_init_req, "block"),
                PvField::Scalar(ScalarValue::Boolean(true))
            );
            assert!(taken(&link).is_empty());
        }
    }

    #[cfg(tokio_backend)]
    /// A put replacing a waited one's DATA answers for that writer too, by a
    /// refusal and a lost circuit as by a reply.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_replacing_put_that_fails_ends_both_writers_waits() {
        for (script, why) in [
            (
                ConnSwitchObs {
                    refuse_data: 2,
                    ..ConnSwitchObs::default()
                },
                "DATA refused",
            ),
            (
                ConnSwitchObs {
                    close_at_data: 2,
                    ..ConnSwitchObs::default()
                },
                "",
            ),
        ] {
            let script = ConnSwitchObs {
                unanswered_datas: 1,
                ..script
            };
            let (link, obs) = link_to_script(script, false).await;
            link.channel.up();
            let link = Arc::new(link);
            let write = |value: &'static str| {
                let link = link.clone();
                let cfg = link.config().clone();
                tokio::spawn(async move { link.put_out_str(new_link(), &cfg, value, true).await })
            };
            let older = write("3");
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            let newer = write("1");
            if why.is_empty() {
                until_server_saw(&obs, |o| o.put_datas == 2).await;
                // What the channel's monitor makes of the lost circuit.
                link.disconnect_for_test();
            }
            for waiter in [older, newer] {
                let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                    .await
                    .expect("the waiter ended")
                    .unwrap();
                let Err(PvaLinkError::Pva(e)) = &waited else {
                    panic!("{why}: {waited:?}");
                };
                match e {
                    PvaError::RemoteError(s) => assert_eq!(s.message(), Some(why)),
                    e => assert!(why.is_empty() && is_disconnect(e), "{why}: {e:?}"),
                }
            }
            assert!(taken(&link).is_empty(), "{why}");
        }
    }

    #[cfg(tokio_backend)]
    /// A put refused before its DATA has replaced nothing: the older DATA
    /// stands, its writer still waiting, and the next put replaces it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_refused_put_leaves_the_data_it_was_to_replace() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                refuse_inits_from: 2,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        let link = Arc::new(link);
        let cfg = link.config().clone();
        let older = tokio::spawn({
            let (link, cfg) = (link.clone(), cfg.clone());
            async move { link.put_out_str(new_link(), &cfg, "3", true).await }
        });
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let refused = link.put_out_str(new_link(), &cfg, "1", true).await;
        assert!(matches!(
            &refused,
            Err(PvaLinkError::Pva(PvaError::RemoteError(s))) if s.message() == Some("PUT refused")
        ));
        assert!(!older.is_finished());
        assert_eq!(taken(&link), ["3"]);
        obs.lock().unwrap().refuse_inits_from = 0;
        let next = link.put_out_str(own_link(), &cfg, "2", true).await;
        next.unwrap();
        older.await.unwrap().unwrap();
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_datas, data_value(&seen)), (2, 2.0));
        assert!(taken(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// Two `retry` links' writes in one replacing put, its circuit lost: both
    /// go again, the newer value on top, and their writers' waits with them.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_replacing_put_lost_with_its_circuit_goes_again_for_both_retry_writers() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                close_at_data: 2,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        let link = Arc::new(link);
        let write = |value: &'static str| {
            let link = link.clone();
            let cfg = link.config().clone();
            tokio::spawn(async move { link.put_out_str(new_link(), &cfg, value, true).await })
        };
        let older = write("3");
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let newer = write("1");
        for waiter in [older, newer] {
            let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
                .await
                .expect("the waiter ended")
                .unwrap();
            assert!(waited.is_ok(), "{waited:?}");
        }
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_datas, data_value(&seen)), (3, 1.0));
        assert!(taken(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// A block write no reply answers keeps one put live, that of the newest
    /// DATA: another link's puts replacing its own each end the one before.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_unanswered_block_write_keeps_one_put_live() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: usize::MAX,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        let link = Arc::new(link);
        let cfg = link.config().clone();
        let put = |link: &PvaLink| {
            let out = link.channel.outbox.lock();
            Arc::downgrade(&out.put.as_ref().expect("a put sends the write").op)
        };
        let waiter = tokio::spawn({
            let (link, cfg) = (link.clone(), cfg.clone());
            async move { link.put_out_str(own_link(), &cfg, "3", true).await }
        });
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let mut puts = vec![put(&link)];
        let other = new_link();
        for n in 1..=20 {
            link.put_out_str(other, &cfg, &n.to_string(), false)
                .await
                .unwrap();
            puts.push(put(&link));
            until_server_saw(&obs, |o| o.put_datas == n + 1).await;
        }
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let live = puts.iter().filter(|p| p.strong_count() > 0).count();
            if live <= 1 {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "{live} of {} puts stay live",
                puts.len()
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(taken(&link), ["20", "3"]);
        link.disconnect_for_test();
        let waited = tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the waiter ended")
            .unwrap();
        assert!(
            matches!(&waited, Err(PvaLinkError::Pva(e)) if is_disconnect(e)),
            "{waited:?}"
        );
    }

    #[cfg(tokio_backend)]
    /// A block write whose put is refused before sending it ends with the
    /// refusal, its wait too, as pvxs's `linkPutDone` scans `after_put` after
    /// a failed put (`pvxs/ioc/pvalink_channel.cpp:186-217`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_block_write_its_put_fails_before_sending_ends_with_the_failure() {
        let (link, _obs) = link_to_script(
            ConnSwitchObs {
                refuse_inits_from: 1,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        let cfg = link.config().clone();
        let waited = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.put_out_str(own_link(), &cfg, "3", true),
        )
        .await
        .expect("the wait ended");
        assert!(refused_with(&waited, "PUT refused"), "{waited:?}");
        assert!(taken(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// A block write the target cannot take ends its wait with why, as the
    /// build that refused it ends the write.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_block_write_the_target_cannot_take_ends_with_why() {
        let (link, obs) = link_to_script(ConnSwitchObs::default(), false).await;
        link.channel.up();
        let cfg = link.config().clone();
        let waited = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.put_out_str(own_link(), &cfg, "abc", true),
        )
        .await
        .expect("the wait ended");
        assert!(
            matches!(&waited, Err(PvaLinkError::Pva(e)) if !is_disconnect(e)),
            "{waited:?}"
        );
        assert!(queued(&link).is_empty());
        assert_eq!(obs.lock().unwrap().put_datas, 0);
    }

    #[cfg(tokio_backend)]
    /// Two links' writes to one field send the newer value alone: an older
    /// one the target cannot take is not converted and prints nothing.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_newer_write_to_a_field_goes_out_though_an_older_one_cannot() {
        let (link, obs) = link_to_script_pv("BAD:OLDER", ConnSwitchObs::default(), true).await;
        let deferred = PvaLinkConfig {
            defer: true,
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &deferred, "abc", false)
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        link.write(own(), "8").await.unwrap();
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        assert!(lines.is_empty(), "{lines:?}");
        assert_eq!(data_value(&obs.lock().unwrap()), 8.0);
    }

    /// `link`'s config with its writes left for a sibling's put to send.
    #[cfg(tokio_backend)]
    fn deferred(link: &PvaLink) -> PvaLinkConfig {
        PvaLinkConfig {
            defer: true,
            ..link.config().clone()
        }
    }

    /// The error lines `link`'s puts printed.
    #[cfg(tokio_backend)]
    fn put_errors(
        link: &PvaLink,
        errlog: epics_base_rs::runtime::log::ErrlogCapture,
    ) -> Vec<String> {
        let mut lines = errlog.finish();
        lines.retain(|m| m.contains(&link.config().pv_name));
        lines
    }

    #[cfg(tokio_backend)]
    /// One link's value the target cannot take ends that link's write, with
    /// its own line and why to its waiter; the other link's goes out.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_value_the_target_cannot_take_leaves_its_siblings_their_data() {
        let (link, obs) = link_to_script_pv(
            "BAD:OTHER",
            ConnSwitchObs {
                has_other: true,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        link.put_out_str(new_link(), &deferred(&link), "3", false)
            .await
            .unwrap();
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let waited = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.put_out_str(own_link(), &other, "abc", true),
        )
        .await
        .expect("the wait ended");
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        let Err(PvaLinkError::Pva(why)) = &waited else {
            panic!("{waited:?}");
        };
        assert_eq!(
            lines,
            [format!("BAD:OTHER PVA link put ERROR: {}\n", put_what(why))]
        );
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 3.0);
        assert!(queued(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// Two links' writes to one field, the newer of which the target cannot
    /// take: the older one is the field's value.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_older_write_to_a_field_goes_out_when_the_newer_one_cannot() {
        let (link, obs) = link_to_script_pv("BAD:NEWER", ConnSwitchObs::default(), true).await;
        link.put_out_str(new_link(), &deferred(&link), "3", false)
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        link.write(own(), "abc").await.unwrap();
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        assert_eq!(lines.len(), 1, "{lines:?}");
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// An empty array into a scalar field assigns nothing, as `linkBuildPut`
    /// skips it, so an older write to the field is still its value.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn an_older_write_to_a_field_goes_out_under_an_empty_array() {
        let (link, obs) = link_to_script_pv("BAD:EMPTY", ConnSwitchObs::default(), true).await;
        link.put_out_str(new_link(), &deferred(&link), "3", false)
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let empty = PvField::ScalarArray(Vec::new());
        link.put_out_field(own_link(), link.config(), &empty, false)
            .await
            .unwrap();
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        assert!(lines.is_empty(), "{lines:?}");
        assert_eq!(data_value(&obs.lock().unwrap()), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A put none of whose values the target can take sends no DATA and
    /// ends, each write with its own error.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_none_of_whose_values_convert_sends_no_data() {
        let (link, obs) = link_to_script_pv("BAD:BOTH", ConnSwitchObs::default(), false).await;
        link.channel.up();
        link.put_out_str(new_link(), &deferred(&link), "abc", false)
            .await
            .unwrap();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let waited = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.put_out_str(own_link(), link.config(), "xyz", true),
        )
        .await
        .expect("the wait ended");
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        assert_eq!(lines.len(), 2, "{lines:?}");
        assert!(lines.iter().any(|l| l.contains("abc")), "{lines:?}");
        assert!(lines.iter().any(|l| l.contains("xyz")), "{lines:?}");
        assert!(
            matches!(&waited, Err(PvaLinkError::Pva(e)) if put_what(e).contains("xyz")),
            "{waited:?}"
        );
        assert!(queued(&link).is_empty());
        assert_eq!(obs.lock().unwrap().put_datas, 0);
    }

    #[cfg(tokio_backend)]
    /// A value the target's union cannot take ends its write with the error,
    /// printed once, and leaves the channel to the writes after it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_value_the_union_cannot_take_ends_its_write() {
        use crate::pvdata::{FieldDesc, PvStructure, ScalarType, ScalarValue, VariantValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let points = |id: &str| FieldDesc::StructureArray {
            struct_id: id.into(),
            fields: vec![("x".into(), FieldDesc::ScalarArray(ScalarType::Int))].into(),
        };
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                (
                    "value".into(),
                    FieldDesc::Union {
                        struct_id: String::new(),
                        variants: vec![("points".into(), points(""))],
                    },
                ),
                ("other".into(), FieldDesc::Scalar(ScalarType::Double)),
            ]
            .into(),
        };
        let mut initial = PvStructure::new("");
        initial.fields.push((
            "value".into(),
            PvField::Union {
                selector: -1,
                variant_name: String::new(),
                value: Box::new(PvField::Null),
            },
        ));
        let zero = PvField::Scalar(ScalarValue::Double(0.0));
        initial.fields.push(("other".into(), zero));
        let pv = SharedPV::build_mailbox();
        pv.open(desc, PvField::Structure(initial)).unwrap();
        let source = SharedSource::new();
        source.add("BAD:ENCODE", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let config = PvaLinkConfig {
            retry: true,
            ..PvaLinkConfig::defaults_for("BAD:ENCODE", LinkDirection::Out)
        };
        let link = PvaLink::for_test_with_client(config, client);
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };

        let mut point = PvStructure::new("point_t");
        let word = PvField::ScalarArray(vec![ScalarValue::String("abc".into())]);
        point.fields.push(("x".into(), word));
        let value = PvField::Variant(Box::new(VariantValue {
            desc: Some(points("point_t")),
            value: PvField::StructureArray(vec![Some(point)]),
        }));
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let waited = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.write_pv_field_with_block(own(), &value, true),
        )
        .await
        .expect("the wait ended");
        link.put_landed().await;
        let lines = put_errors(&link, errlog);
        let Err(PvaLinkError::Pva(why @ PvaError::InvalidValue(_))) = &waited else {
            panic!("{waited:?}");
        };
        assert_eq!(
            lines,
            [format!(
                "BAD:ENCODE PVA link put ERROR: {}\n",
                put_what(why)
            )]
        );

        tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            link.put_out_str(new_link(), &other, "3", true),
        )
        .await
        .expect("the wait ended")
        .expect("no write is left to fail this one's DATA");
        assert_eq!(struct_double(&pv.current().unwrap(), "other"), 3.0);
        assert!(queued(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// A `retry` link's write kept across a disconnect outlives a sibling's
    /// value the target cannot take, and goes out on the next circuit.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_kept_retry_write_outlives_a_siblings_value_that_cannot_convert() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        link.disconnect_for_test();
        link.write(new_link().serial(), "abc").await.unwrap();
        assert_eq!(queued(&link).len(), 2);
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 3.0);
        assert!(queued(&link).is_empty());
    }

    #[cfg(tokio_backend)]
    /// A write no put carries, its put ended without an answer, goes out when
    /// its channel connects: `retry` re-tries the most recent incomplete put
    /// on (re)connect (`pvalink.rst:99-100`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_write_no_put_carries_goes_out_when_its_channel_connects() {
        for retry in [false, true] {
            let (link, obs) = link_to_script(ConnSwitchObs::default(), retry).await;
            let sending = {
                let mut out = link.channel.outbox.lock();
                let staged = StagedPut {
                    value: QueuedPut::Str("3".into()),
                    proc: ProcMode::Default,
                    block: false,
                    retry,
                };
                out.stage(own(), "", staged, None);
                link.channel
                    .start(&mut out, true)
                    .one_put()
                    .expect("a put starts")
            };
            drop(sending);
            assert!(!link.put_in_flight());
            link.connect_for_test();
            link.put_landed().await;
            assert!(taken(&link).is_empty(), "retry={retry}");
            let sent = usize::from(retry);
            assert_eq!(obs.lock().unwrap().put_datas, sent, "retry={retry}");
        }
    }

    #[cfg(tokio_backend)]
    /// A write goes out beside an unanswered forward, with its own process
    /// option: the target processes once for the forward.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_forward_is_not_repeated_by_the_put_beside_it() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.scan_forward(fwd(), true).await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let npp = PvaLinkConfig {
            proc: ProcMode::Npp,
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &npp, "4", true).await.unwrap();
        assert_eq!(taken(&link), ["forward"]);
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (2, 2));
        assert_eq!(asked_process(&seen), "false");
        assert_eq!(data_value(&seen), 4.0);
    }

    #[cfg(tokio_backend)]
    /// A write beside an unanswered forward goes out alone once the circuit
    /// is lost, and asks its own NPP: the forward has gone.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_write_beside_a_forward_goes_alone_once_its_circuit_is_lost() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_datas: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.scan_forward(fwd(), true).await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let npp = PvaLinkConfig {
            proc: ProcMode::Npp,
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &npp, "4", false)
            .await
            .unwrap();
        assert_eq!(request(&link), Some((ProcMode::Npp, false)));
        release.notify_one();
        link.put_landed().await;
        assert!(taken(&link).is_empty());
        let seen = obs.lock().unwrap();
        assert_eq!((seen.put_inits, seen.put_datas), (2, 2));
        assert_eq!(asked_process(&seen), "false");
        assert_eq!(data_value(&seen), 4.0);
    }

    #[cfg(tokio_backend)]
    /// Whichever step of its put loses the circuit, the newer of two
    /// unanswered writes to a field is the one sent last.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_newer_write_wins_wherever_its_put_loses_the_circuit() {
        for (close_at_init, close_at_data) in [(2, 0), (0, 2)] {
            let (link, obs) = link_to_script(
                ConnSwitchObs {
                    unanswered_datas: 1,
                    close_at_init,
                    close_at_data,
                    ..ConnSwitchObs::default()
                },
                true,
            )
            .await;
            link.write(own(), "3").await.unwrap();
            until_server_saw(&obs, |o| o.put_datas == 1).await;
            link.put_out_str(new_link(), link.config(), "4", false)
                .await
                .unwrap();
            link.put_landed().await;
            let lost = format!("lost at INIT {close_at_init}, DATA {close_at_data}");
            assert!(taken(&link).is_empty(), "{lost}");
            let seen = obs.lock().unwrap();
            assert_eq!(seen.put_datas, if close_at_data == 0 { 2 } else { 3 });
            assert_eq!(data_value(&seen), 4.0, "{lost}");
        }
    }

    #[cfg(tokio_backend)]
    /// A write a replacing put finds in a DATA still unanswered goes out
    /// again with that put's build once the circuit is lost, as a server
    /// stopped after the DATA and then killed loses it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_sent_write_goes_out_again_once_its_binding_ends_unanswered() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_datas: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        let other = PvaLinkConfig {
            field: "other".into(),
            ..link.config().clone()
        };
        link.put_out_str(new_link(), &other, "1", false)
            .await
            .unwrap();
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 2);
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A write whose channel the server destroys under its DATA, the circuit
    /// kept, goes out again on the channel's next binding: the binding, not
    /// the circuit, says the DATA went unanswered.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_write_whose_channel_the_server_destroyed_goes_out_again() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                hold_data_replies: 1,
                destroy_for_held_data: true,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.channel_destroys, 1);
        assert_eq!(seen.put_datas, 2);
        assert_eq!(data_value(&seen), 3.0);
    }

    #[cfg(tokio_backend)]
    /// A retry link's write outlives a later non-retry link's write to the
    /// same field: a server stopped across both and then killed drops the
    /// non-retry write, and the retry one goes out on the next circuit. The
    /// bridge's WRT 6 then WR 5 on REM.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_write_outlives_a_later_non_retry_write_to_its_field() {
        let release = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                drop_put_inits: 1,
                release: Some(release.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        link.channel.up();
        let plain = PvaLinkConfig {
            retry: false,
            ..link.config().clone()
        };
        link.write(own(), "6").await.unwrap();
        until_server_saw(&obs, |o| o.put_inits == 1).await;
        link.put_out_str(new_link(), &plain, "5", false)
            .await
            .unwrap();
        link.disconnect_for_test();
        release.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 6.0);
    }

    #[cfg(tokio_backend)]
    /// A retry link leaving its channel takes its write along, and a put a
    /// disconnect kept for that write alone ends: `~pvaLink` leaves `links`
    /// (`pvxs/ioc/pvalink_link.cpp:27-35`). A staying link's later write is
    /// the one put the server sees.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_detached_retry_links_write_is_not_sent() {
        let accept = Arc::new(tokio::sync::Notify::new());
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                accept: Some(accept.clone()),
                ..ConnSwitchObs::default()
            },
            true,
        )
        .await;
        let link = Arc::new(link);
        let cfg = Arc::new(link.config().clone());
        let registry = crate::pvalink::PvaLinkRegistry::with_client(link.client.clone());
        registry.insert_for_test(&cfg, link.clone());
        let leaving = epics_base_rs::types::RecordName::from(b"LEAVING".as_slice());
        let staying = epics_base_rs::types::RecordName::from(b"STAYING".as_slice());
        let gone = LinkSerial::new();
        registry.attach_link(&cfg, &leaving, "OUT", gone);
        registry.attach_link(&cfg, &staying, "OUT", LinkSerial::new());
        link.channel.up();
        link.write(gone, "3").await.unwrap();
        link.disconnect_for_test();
        assert!(link.put_in_flight(), "kept for the retry write");
        assert!(!registry.detach_link(&cfg, gone, &crate::test_reactor()));
        assert!(!link.put_in_flight(), "kept for nothing");
        link.write(LinkSerial::new(), "7").await.unwrap();
        accept.notify_one();
        link.put_landed().await;
        let seen = obs.lock().unwrap();
        assert_eq!(seen.put_datas, 1);
        assert_eq!(data_value(&seen), 7.0);
    }

    #[cfg(tokio_backend)]
    /// A retry write that waits (`pvaPutValueAsync`) on a channel not
    /// connected waits for its put's end, as pvxs puts its record in
    /// `after_put` and completes it from `linkPutDone`
    /// (`pvxs/ioc/pvalink_lset.cpp:658-661`, `pvxs/ioc/pvalink_channel.cpp:214-215`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_waiting_retry_write_on_a_down_channel_waits_for_its_put() {
        let (_server, client, seen, answer) = answered_put_server();
        let cfg = PvaLinkConfig {
            retry: true,
            ..PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out)
        };
        let link = Arc::new(down_link(cfg.clone(), client));
        let waiter = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(own_link(), &cfg, "1", true).await }
        });
        wait_for_puts(&seen, 1).await;
        assert!(!waiter.is_finished(), "the server has not answered");
        assert!(!link.is_connected());
        answer.send(Ok(())).unwrap();
        tokio::time::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the put ended")
            .unwrap()
            .unwrap();
        assert_eq!(*seen.lock().unwrap(), [1.0]);
    }

    /// The values of the writes a put took and no reply has completed.
    #[cfg(tokio_backend)]
    pub(super) fn taken(link: &PvaLink) -> Vec<String> {
        let out = link.channel.outbox.lock();
        let mut values: Vec<String> = out
            .writes
            .values()
            .filter_map(|w| w.taken.as_ref())
            .map(|(w, _)| match &w.put.value {
                QueuedPut::Str(s) => s.clone(),
                QueuedPut::Field(f) => format!("{f:?}"),
                QueuedPut::Forward => "forward".into(),
                QueuedPut::Forms(forms) => format!("{forms:?}"),
            })
            .collect();
        values.sort();
        values
    }

    /// Put what is staged, as the next non-deferred write would; true when
    /// a put started.
    #[cfg(tokio_backend)]
    fn drain(link: &PvaLink) -> bool {
        let sending = link.channel.start(&mut link.channel.outbox.lock(), true);
        let started = sending.iter().any(Option::is_some);
        let reactor =
            epics_base_rs::runtime::task::Reactor::current().expect("a test drains on its reactor");
        spawn_put(&reactor, &link.client, &link.config.pv_name, sending);
        started
    }

    /// A write is in a DATA whose binding ended.
    #[cfg(tokio_backend)]
    fn sent_on_a_lost_binding(link: &PvaLink) -> bool {
        let out = link.channel.outbox.lock();
        out.writes
            .values()
            .any(|w| matches!(&w.taken, Some((_, Taken::Sent(d))) if !d.on.is_alive()))
    }

    /// What the channel's put asks its INIT.
    fn request(link: &PvaLink) -> Option<(ProcMode, bool)> {
        let out = link.channel.outbox.lock();
        let op = out.put.as_ref()?.op.clone();
        out.next(&op).map(|n| (n.asks.proc, n.asks.block))
    }

    /// The values of the writes the next build sends.
    fn queued(link: &PvaLink) -> Vec<String> {
        let out = link.channel.outbox.lock();
        out.going()
            .map(|g| match &g.write.put.value {
                QueuedPut::Str(s) => s.clone(),
                QueuedPut::Field(f) => format!("{f:?}"),
                QueuedPut::Forward => "forward".into(),
                QueuedPut::Forms(forms) => format!("{forms:?}"),
            })
            .collect()
    }

    // ---- B-pvalink-restart: INP monitor disconnect reflection ----

    /// `is_connected()` for an INP+monitor link is driven by the monitor
    /// task's live-connection flag, so an upstream disconnect (IOC restart /
    /// transient I/O) is reflected even though a value is still cached.
    #[test]
    fn bug2_is_connected_reflects_monitor_disconnect() {
        // Link with a cached value (a prior event) but the monitor
        // flag still false — not yet (re)connected.
        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Nms),
            Some(PvField::Scalar(ScalarValue::Double(1.0))),
        );
        assert!(
            !link.is_connected(),
            "cached value alone must NOT report connected"
        );

        // Monitor delivers an event → flag flips true.
        flag.up();
        assert!(link.is_connected(), "live subscription reports connected");

        // Upstream subscription ends (IOC restart) → flag false, even
        // though `latest` still holds the stale cached value.
        flag.down("DOWN");
        assert!(
            link.latest_value().is_some(),
            "stale value is still cached after disconnect"
        );
        assert!(
            !link.is_connected(),
            "disconnect must be reflected despite the stale cached value"
        );

        // Re-subscribe loop delivers a fresh event → connected again.
        flag.up();
        assert!(link.is_connected(), "re-subscribe restores connected");
    }

    // ---- disconnected monitor must not serve stale ----
    // Tested by invariant boundary, not by narrative: the four
    // (cached, connected) corners each get one case.

    /// Boundary (cached=Some, connected=false): a monitor link that
    /// HAD a value but whose subscription is now down. Every read
    /// hook MUST refuse the stale cache; the alarm hooks MUST report
    /// LINK/INVALID regardless of the link's NMS mode (a disconnect is
    /// a link failure, not a remote-severity propagation NMS suppresses).
    /// The diagnostic `latest_value` slot survives.
    #[tokio::test]
    async fn fr13_disconnected_monitor_read_fails_and_reports_invalid() {
        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Nms),
            Some(nt_with_alarm(0, None)),
        );
        // Connected once, then dropped.
        flag.up();
        flag.down("DOWN");

        // Value reads refuse the stale cache.
        assert!(
            matches!(link.read().await, Err(PvaLinkError::Disconnected(_))),
            "disconnected monitor read must fail, not return the stale value"
        );
        assert!(
            link.try_read_cached().is_none(),
            "sync fast path must return None while disconnected"
        );

        // Alarm hooks report INVALID(3) + a disconnect message even
        // though the link is NMS (which suppresses remote severities).
        assert_eq!(
            link.link_alarm_severity_with("", SevrMode::Nms),
            Some(3),
            "disconnect must surface INVALID regardless of NMS"
        );
        assert_eq!(
            link.alarm_message_with("", SevrMode::Nms).as_deref(),
            Some("pvalink monitor disconnected"),
            "disconnect message, not the stale remote alarm string"
        );

        // The cached value itself is preserved for diagnostics/timestamp.
        assert!(
            link.latest_value().is_some(),
            "stale value retained for diagnostic accessors"
        );
    }

    /// Boundary (cached=Some, connected=true): a live monitor link
    /// serves its cached value and propagates the MS-gated remote
    /// severity exactly as before — the FR-13 gate is inert when
    /// connected.
    #[tokio::test]
    async fn fr13_connected_monitor_serves_cached_value_and_remote_alarm() {
        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Ms),
            Some(nt_with_alarm(2, Some("hot"))),
        );
        flag.up();

        assert!(link.read().await.is_ok(), "live monitor read succeeds");
        assert!(
            link.try_read_cached().is_some(),
            "live monitor fast path returns the cached value"
        );
        // MS link, remote MAJOR(2) → propagates 2, not the disconnect INVALID.
        assert_eq!(link.link_alarm_severity_with("", SevrMode::Ms), Some(2));
        assert_eq!(
            link.alarm_message_with("", SevrMode::Ms).as_deref(),
            Some("hot")
        );
    }

    /// Boundary (cached=None, connected=false): a monitor link that
    /// NEVER connected. Reads fail (no GET-bootstrap for monitor
    /// links), but `alarm_severity` returns `None` — NOT INVALID — so
    /// the base's bare-name alarm loop, which tries every
    /// registered lset, does not let a PVA lset mis-claim a name a
    /// sibling lset owns. The never-connected INVALID is owned by the
    /// value path (`get_value` → None → base LINK/INVALID, gated by the
    /// parsed link type).
    #[tokio::test]
    async fn fr13_never_connected_monitor_reports_no_alarm_but_read_fails() {
        let (link, _flag) = PvaLink::for_test_with_monitor_flag(inp_cfg(SevrMode::Ms), None);
        assert!(
            matches!(link.read().await, Err(PvaLinkError::Disconnected(_))),
            "never-connected monitor read fails (no stale, no GET-bootstrap)"
        );
        assert!(link.try_read_cached().is_none());
        assert_eq!(
            link.link_alarm_severity_with("", SevrMode::Ms),
            None,
            "never-connected link must not claim INVALID via the alarm hook"
        );
        assert_eq!(link.alarm_message_with("", SevrMode::Ms), None);
    }

    /// Boundary (cached=Some, connected=false): the FR-13 stale gate is
    /// a defect *family* — it must cover every lset getter that
    /// surfaces cached NT-derived state, not just value/alarm. pvxs
    /// gates each metadata getter through `CHECK_VALID`, so a
    /// disconnected monitor's `time_stamp` (`pvaGetTimeStampTag`) and
    /// `link_metadata` (`pvaGetGraphicLimits`/`pvaGetDBFtype`/…) must
    /// report no-data while the snapshot is retained — exactly like the
    /// value read. The existing `for_test(None)` case
    /// only covers cached=None; this covers cached=Some+disconnected.
    #[tokio::test]
    async fn fr13_disconnected_monitor_metadata_and_timestamp_refuse_stale() {
        // NT value carrying a timeStamp slot and a display sub-structure
        // so both getters have something to (wrongly) serve if ungated.
        let mut ts = PvStructure::new("time_t");
        ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(1_700_000_000)),
        ));
        ts.fields
            .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(42))));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        root.fields
            .push(("display".into(), nt_display(-9.0, 9.0, "arb", "linked", 2)));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(ts)));

        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Nms),
            Some(PvField::Structure(root)),
        );

        // Connected: both getters serve the cached metadata/timestamp
        // (the FR-13 gate is inert while connected).
        flag.up();
        link.try_read_cached_with_field("");
        assert_eq!(
            link.time_stamp(""),
            Some((1_700_000_000, 42, 0)),
            "connected monitor surfaces the cached timestamp; no userTag \
             field in the fixture, so the tag defaults to 0"
        );
        assert!(
            link.link_metadata().is_some(),
            "connected monitor surfaces the cached metadata"
        );

        // Disconnected: both getters refuse the stale snapshot through
        // CHECK_VALID.
        flag.down("DOWN");
        assert!(
            link.time_stamp("").is_none(),
            "disconnected monitor must not serve the stale latched timestamp"
        );
        assert!(
            link.link_metadata().is_none(),
            "disconnected monitor must not serve the stale latched metadata"
        );
        assert!(
            link.latest_value().is_some(),
            "snapshot retained (pvxs keeps root; CHECK_VALID gates the getters)"
        );

        // Once the circuit-drop time is recorded (pvxs `snap_time =
        // e.time`), a `time=true` read writes THAT moment — not the stale
        // value's 1_700_000_000 — while the getter stays gated.
        link.record_disconnect_time_for_test(1_800_000_500, 7);
        assert_eq!(link.snap_stamp(""), (1_800_000_500, 7, 0));
        assert!(link.time_stamp("").is_none());
        assert!(
            link.link_metadata().is_none(),
            "metadata getter stays gated even after a disconnect time is \
             recorded"
        );
    }

    /// On a disconnect-stale `time=true` read the adopted timestamp is
    /// the disconnect-event moment, but the `userTag` is carried over
    /// from the last cached value — pvxs leaves `snap_tag` untouched in
    /// `onDisconnect` (`pvxs/ioc/pvalink_channel.cpp:372` sets only `snap_time`),
    /// so the tag the record adopts on the invalid read
    /// (`pvxs/ioc/pvalink_lset.cpp:268-270`) is whatever the prior connected read
    /// latched. A fixture with a non-zero tag proves the value's tag —
    /// not 0, and not the stale value seconds — survives the adoption.
    #[tokio::test]
    async fn pvalink_disconnect_time_carries_last_value_usertag() {
        let mut ts = PvStructure::new("time_t");
        ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(1_700_000_000)),
        ));
        ts.fields
            .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(42))));
        ts.fields
            .push(("userTag".into(), PvField::Scalar(ScalarValue::Int(0x55))));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(ts)));

        let (link, flag) = PvaLink::for_test_with_monitor_flag(
            inp_cfg(SevrMode::Nms),
            Some(PvField::Structure(root)),
        );

        // Connected: the full remote timestamp+tag.
        flag.up();
        link.try_read_cached_with_field("");
        assert_eq!(link.time_stamp(""), Some((1_700_000_000, 42, 0x55)));

        // Disconnected with a recorded drop time: adopt the drop time
        // (seconds/nanos), but keep the last value's userTag 0x55.
        flag.down("DOWN");
        link.record_disconnect_time_for_test(1_800_000_500, 7);
        assert_eq!(
            link.snap_stamp(""),
            (1_800_000_500, 7, 0x55),
            "disconnect-event time with the last value's userTag preserved"
        );
    }

    /// The remote `timeStamp.userTag` is a signed int32 on the wire, but
    /// the adopted record tag is a 64-bit `epicsUTag`. Widening must
    /// zero-extend (`as u32 as u64`), never sign-extend: a bit-31 tag
    /// like 0x9000_0000 must widen to 0x0000_0000_9000_0000, not
    /// 0xFFFF_FFFF_9000_0000. This is the pvData `as<uint32_t>()` (not
    /// `as<epicsUTag>()`) read at `pvxs/ioc/pvalink_lset.cpp:406-409`. Boundaries:
    /// absent tag, small positive, and the bit-31 sign boundary on both
    /// the signed `Int` and unsigned `UInt` carriers.
    #[tokio::test]
    async fn pvalink_usertag_widens_without_sign_extension() {
        // Build a connected monitor link whose cached NT value carries a
        // timeStamp with the given userTag field, then read the tag.
        let read_tag = |usertag: Option<PvField>| -> Option<u64> {
            let mut ts = PvStructure::new("time_t");
            ts.fields.push((
                "secondsPastEpoch".into(),
                PvField::Scalar(ScalarValue::Long(1_700_000_000)),
            ));
            ts.fields
                .push(("nanoseconds".into(), PvField::Scalar(ScalarValue::Int(42))));
            if let Some(f) = usertag {
                ts.fields.push(("userTag".into(), f));
            }
            let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
            root.fields
                .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
            root.fields
                .push(("timeStamp".into(), PvField::Structure(ts)));
            let (link, flag) = PvaLink::for_test_with_monitor_flag(
                inp_cfg(SevrMode::Nms),
                Some(PvField::Structure(root)),
            );
            flag.up();
            link.try_read_cached_with_field("");
            link.time_stamp("").map(|(_, _, utag)| utag)
        };

        // Absent userTag → 0 (pvxs `else snap_tag = 0`).
        assert_eq!(read_tag(None), Some(0), "absent userTag adopts tag 0");
        // Small positive signed tag → identity.
        assert_eq!(
            read_tag(Some(PvField::Scalar(ScalarValue::Int(5)))),
            Some(5),
            "small positive userTag widens to itself"
        );
        // bit-31 set on the signed `Int` carrier: 0x9000_0000 as i32 is
        // negative, so a naive `as u64` would sign-extend.
        assert_eq!(
            read_tag(Some(PvField::Scalar(ScalarValue::Int(
                0x9000_0000u32 as i32
            )))),
            Some(0x0000_0000_9000_0000),
            "bit-31 signed userTag must zero-extend, not sign-extend to \
             0xFFFF_FFFF_9000_0000"
        );
        // int32 -1 widens to 0xFFFF_FFFF, not u64::MAX.
        assert_eq!(
            read_tag(Some(PvField::Scalar(ScalarValue::Int(-1)))),
            Some(0x0000_0000_FFFF_FFFF),
            "int32 -1 userTag must widen to 0xFFFF_FFFF, not 0xFFFF_FFFF_FFFF_FFFF"
        );
        // Same boundary on the unsigned `UInt` carrier.
        assert_eq!(
            read_tag(Some(PvField::Scalar(ScalarValue::UInt(0x9000_0000)))),
            Some(0x0000_0000_9000_0000),
            "bit-31 unsigned userTag widens cleanly"
        );
    }

    /// BUG 2: a live INP+monitor link spawns the re-subscribe loop. Before the first event
    /// the link reports disconnected (no liveness proven yet); the
    /// monitor task is present so a later disconnect is observable.
    #[tokio::test]
    async fn bug2_inp_monitor_link_installs_connection_flag() {
        // INP + monitor against a PV with no server reachable. `open`
        // spawns the re-subscribe loop; `pvmonitor` fails fast and the
        // loop backs off — `is_connected()` stays false (no event
        // delivered) instead of being absent/true.
        let cfg = PvaLinkConfig {
            monitor: true,
            ..PvaLinkConfig::defaults_for("BUG2:NOPV", LinkDirection::Inp)
        };
        let link = PvaLink::open(
            cfg,
            PvaClient::builder().timeout(Duration::from_secs(1)).build(),
        )
        .await
        .expect("open INP monitor link");
        assert!(
            !link.is_connected(),
            "no event delivered yet → not connected"
        );
    }

    #[test]
    fn b4_is_disconnect_classification() {
        use crate::error::PvaError;
        assert!(is_disconnect(&PvaError::Timeout));
        assert!(is_disconnect(&PvaError::ConnectionRefused));
        assert!(is_disconnect(&PvaError::ChannelNotFound("x".into())));
        // value / protocol rejections are NOT disconnects.
        assert!(!is_disconnect(&PvaError::InvalidValue("x".into())));
        assert!(!is_disconnect(&PvaError::Protocol("x".into())));
        assert!(!is_disconnect(&PvaError::Decode("x".into())));
    }

    // ---- pvalink DB-link metadata hooks ----

    /// Build a numeric `display` sub-structure with limitLow/limitHigh,
    /// units, description and precision.
    fn nt_display(lo: f64, hi: f64, units: &str, desc: &str, prec: i32) -> PvField {
        let mut d = PvStructure::new("");
        d.fields
            .push(("limitLow".into(), PvField::Scalar(ScalarValue::Double(lo))));
        d.fields
            .push(("limitHigh".into(), PvField::Scalar(ScalarValue::Double(hi))));
        d.fields.push((
            "units".into(),
            PvField::Scalar(ScalarValue::String(units.into())),
        ));
        d.fields.push((
            "description".into(),
            PvField::Scalar(ScalarValue::String(desc.into())),
        ));
        d.fields
            .push(("precision".into(), PvField::Scalar(ScalarValue::Int(prec))));
        PvField::Structure(d)
    }

    /// Build a numeric `control` sub-structure with limitLow/limitHigh.
    fn nt_control(lo: f64, hi: f64) -> PvField {
        let mut c = PvStructure::new("");
        c.fields
            .push(("limitLow".into(), PvField::Scalar(ScalarValue::Double(lo))));
        c.fields
            .push(("limitHigh".into(), PvField::Scalar(ScalarValue::Double(hi))));
        PvField::Structure(c)
    }

    /// Build a `valueAlarm` sub-structure with the four limit fields.
    fn nt_value_alarm(lolo: f64, lo: f64, hi: f64, hihi: f64) -> PvField {
        let mut v = PvStructure::new("");
        v.fields.push((
            "lowAlarmLimit".into(),
            PvField::Scalar(ScalarValue::Double(lolo)),
        ));
        v.fields.push((
            "lowWarningLimit".into(),
            PvField::Scalar(ScalarValue::Double(lo)),
        ));
        v.fields.push((
            "highWarningLimit".into(),
            PvField::Scalar(ScalarValue::Double(hi)),
        ));
        v.fields.push((
            "highAlarmLimit".into(),
            PvField::Scalar(ScalarValue::Double(hihi)),
        ));
        PvField::Structure(v)
    }

    /// a pvalink must surface the linked PV's remote
    /// display / control / valueAlarm metadata, DBF type and element
    /// count through the DB-link metadata hook — the Rust counterpart
    /// of the pvxs pvalink lset metadata getters installed in
    /// `pva_lset` (`pvxs/ioc/pvalink_lset.cpp:715-719`) and exercised by
    /// `pvxs/test/testpvalink.cpp:437-454`.
    ///
    /// The cached NT value carries the same metadata shape and the
    /// same numbers `pvxs/test/testpvalink.cpp:437-454` asserts (graphic -9/9,
    /// control -10/10, alarm -8/-7/7/8, precision 2, units "arb",
    /// scalar element count 1).
    #[test]
    fn br_r24_link_metadata_surfaces_remote_display_control_valuealarm() {
        use epics_base_rs::server::database::LinkDbfType;

        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        root.fields
            .push(("display".into(), nt_display(-9.0, 9.0, "arb", "linked", 2)));
        root.fields
            .push(("control".into(), nt_control(-10.0, 10.0)));
        root.fields
            .push(("valueAlarm".into(), nt_value_alarm(-8.0, -7.0, 7.0, 8.0)));

        let link = PvaLink::for_test(inp_cfg(SevrMode::Nms), Some(PvField::Structure(root)));
        let meta = link
            .link_metadata()
            .expect("connected link must expose metadata");

        assert_eq!(meta.dbf_type, Some(LinkDbfType::Double), "DBF type");
        assert_eq!(meta.element_count, Some(1), "scalar element count");
        assert_eq!(meta.graphic_limits, Some((-9.0, 9.0)), "graphic limits");
        assert_eq!(meta.control_limits, Some((-10.0, 10.0)), "control limits");
        assert_eq!(
            meta.alarm_limits,
            Some((-8.0, -7.0, 7.0, 8.0)),
            "alarm limits (lolo, lo, hi, hihi)"
        );
        assert_eq!(meta.precision, Some(2), "display precision");
        assert_eq!(meta.units.as_deref(), Some("arb"), "display units");
        assert_eq!(
            meta.description.as_deref(),
            Some("linked"),
            "display description"
        );
    }

    /// A link whose `field` selects a nested member must expose THAT
    /// member's display/control/valueAlarm metadata, not the parent
    /// PV's. pvxs derives `fld_meta` from the same selected root as
    /// `fld_value` (`pvxs/ioc/pvalink_link.cpp:90-110`,
    /// `pvxs/ioc/pvalink_lset.cpp:444-540`).
    #[test]
    fn link_metadata_resolves_display_control_valuealarm_at_selected_field_root() {
        use epics_base_rs::server::database::LinkDbfType;

        // Nested member NTScalar with its OWN distinct metadata.
        let mut member = PvStructure::new("epics:nt/NTScalar:1.0");
        member
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(2.0))));
        member.fields.push((
            "display".into(),
            nt_display(-90.0, 90.0, "MEM", "member", 4),
        ));
        member
            .fields
            .push(("control".into(), nt_control(-100.0, 100.0)));
        member.fields.push((
            "valueAlarm".into(),
            nt_value_alarm(-80.0, -70.0, 70.0, 80.0),
        ));

        // Top-level NTScalar with DIFFERENT metadata + the member.
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        root.fields
            .push(("display".into(), nt_display(-9.0, 9.0, "TOP", "top", 2)));
        root.fields
            .push(("control".into(), nt_control(-10.0, 10.0)));
        root.fields
            .push(("valueAlarm".into(), nt_value_alarm(-8.0, -7.0, 7.0, 8.0)));
        root.fields
            .push(("member".into(), PvField::Structure(member)));
        let value = PvField::Structure(root);

        // field="member": every metadatum comes from the member.
        let cfg = PvaLinkConfig {
            field: "member".to_string(),
            ..PvaLinkConfig::defaults_for("META:PV", LinkDirection::Inp)
        };
        let meta = PvaLink::for_test(cfg, Some(value.clone()))
            .link_metadata()
            .expect("metadata present");
        assert_eq!(meta.dbf_type, Some(LinkDbfType::Double));
        assert_eq!(meta.element_count, Some(1));
        assert_eq!(
            meta.graphic_limits,
            Some((-90.0, 90.0)),
            "graphic limits must come from the selected member"
        );
        assert_eq!(
            meta.control_limits,
            Some((-100.0, 100.0)),
            "control limits must come from the selected member"
        );
        assert_eq!(
            meta.alarm_limits,
            Some((-80.0, -70.0, 70.0, 80.0)),
            "alarm limits must come from the selected member"
        );
        assert_eq!(meta.precision, Some(4), "member precision");
        assert_eq!(meta.units.as_deref(), Some("MEM"), "member units");
        assert_eq!(meta.description.as_deref(), Some("member"));

        // field="": every metadatum comes from the top-level root.
        let cfg_top = PvaLinkConfig::defaults_for("META:PV", LinkDirection::Inp);
        let meta_top = PvaLink::for_test(cfg_top, Some(value))
            .link_metadata()
            .expect("metadata present");
        assert_eq!(meta_top.graphic_limits, Some((-9.0, 9.0)));
        assert_eq!(meta_top.control_limits, Some((-10.0, 10.0)));
        assert_eq!(meta_top.alarm_limits, Some((-8.0, -7.0, 7.0, 8.0)));
        assert_eq!(meta_top.precision, Some(2));
        assert_eq!(meta_top.units.as_deref(), Some("TOP"));
        assert_eq!(meta_top.description.as_deref(), Some("top"));
    }

    /// A scalar/array field selection has no nested metadata
    /// sub-structures, so the metadata root is empty and no
    /// display/control/valueAlarm is surfaced — the metadata scalar
    /// value must NOT be misread as a graphic/alarm limit. (`extract_field`
    /// on a non-structure returns the scalar itself; the structural
    /// guard in `link_metadata_with` prevents that scalar from leaking
    /// into the limit reads.)
    #[test]
    fn link_metadata_scalar_field_has_no_nested_metadata() {
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(42.0))));
        root.fields
            .push(("display".into(), nt_display(-9.0, 9.0, "TOP", "top", 2)));

        // Select the bare scalar `value` field directly.
        let cfg = PvaLinkConfig {
            field: "value".to_string(),
            ..PvaLinkConfig::defaults_for("META:PV", LinkDirection::Inp)
        };
        let meta = PvaLink::for_test(cfg, Some(PvField::Structure(root)))
            .link_metadata()
            .expect("metadata present");
        assert_eq!(
            meta.graphic_limits, None,
            "a scalar field selection exposes no display limits"
        );
        assert_eq!(
            meta.units, None,
            "a scalar field selection exposes no units"
        );
        assert_eq!(meta.precision, None);
    }

    /// a not-yet-connected link (no cached value) reports no
    /// metadata — the record then keeps its local defaults. And an
    /// NTEnum value maps to `DBF_ENUM` with element count 1.
    #[test]
    fn br_r24_link_metadata_none_when_disconnected_and_enum_maps_to_dbf_enum() {
        use epics_base_rs::server::database::LinkDbfType;

        let disconnected = PvaLink::for_test(inp_cfg(SevrMode::Nms), None);
        assert!(
            disconnected.link_metadata().is_none(),
            "no cached value → no metadata snapshot"
        );

        // NTEnum: `value` is a struct with an integer `index` and a
        // `choices` string array → DBF_ENUM.
        let mut enum_value = PvStructure::new("enum_t");
        enum_value
            .fields
            .push(("index".into(), PvField::Scalar(ScalarValue::Int(1))));
        enum_value.fields.push((
            "choices".into(),
            PvField::ScalarArray(vec![
                ScalarValue::String("OFF".into()),
                ScalarValue::String("ON".into()),
            ]),
        ));
        let mut root = PvStructure::new("epics:nt/NTEnum:1.0");
        root.fields
            .push(("value".into(), PvField::Structure(enum_value)));
        let link = PvaLink::for_test(inp_cfg(SevrMode::Nms), Some(PvField::Structure(root)));
        let meta = link.link_metadata().expect("connected");
        assert_eq!(meta.dbf_type, Some(LinkDbfType::Enum), "NTEnum → DBF_ENUM");
        assert_eq!(meta.element_count, Some(1), "enum index element count");
    }

    /// pvalink OUT writes must carry proc/block/field options in
    /// the PUT pvRequest.
    ///
    /// On main: `build_put_request` did not exist — no pvRequest was built
    /// and `record._options.process` / `block` never reached the server.
    /// After fix: `build_put_request` produces the correct pvRequest.
    ///
    /// pvxs parity:
    ///   pvxs/ioc/pvalink_channel.cpp:31-38 (putReq template)
    ///   pvxs/ioc/pvalink_channel.cpp:220-263 (runtime process/block computation)
    ///   pvxs/ioc/pvalink_channel.cpp:138 (field targeting via top[fieldName])
    #[test]
    fn br_r11_pvalink_out_options_preserved() {
        // proc=PP → process="true" (typed String wire descriptor)
        let req = build_put_request(ProcMode::Pp, false);
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "process" && *v == ScalarValue::String("true".into())),
            "proc=PP must produce process=true in pvRequest"
        );

        // proc=Default → process="passive" (distinct from NPP)
        let req = build_put_request(ProcMode::Default, false);
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "process" && *v == ScalarValue::String("passive".into())),
            "proc=Default must produce process=passive in pvRequest"
        );

        // block=true must appear in pvRequest as a typed boolean
        let req = build_put_request(ProcMode::Pp, true);
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "block" && *v == ScalarValue::Boolean(true)),
            "block=true must appear in pvRequest"
        );

        // block=false must appear in pvRequest as a typed boolean
        let req = build_put_request(ProcMode::Default, false);
        assert!(
            req.record_options
                .iter()
                .any(|(k, v)| k == "block" && *v == ScalarValue::Boolean(false)),
            "block=false must appear in pvRequest"
        );

        // A deferred write with field="DESC" and proc=PP queues the
        // value; when flushed the replay uses build_put_request.
        // Verify the defer path still enqueues (does not bypass).
        let cfg = PvaLinkConfig {
            field: "DESC".to_string(),
            proc: ProcMode::Pp,
            defer: true,
            ..PvaLinkConfig::defaults_for("BR11:PV", LinkDirection::Out)
        };
        // Connected so the disconnect gate lets the deferred write
        // stage (we're checking the defer path enqueues, not the gate).
        let (link, flag) = PvaLink::for_test_with_monitor_flag(cfg, None);
        flag.up();
        // Deferred write queues without hitting the network.
        tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap()
            .block_on(async {
                link.write_with_block(own(), "hello", true)
                    .await
                    .expect("deferred write_with_block must enqueue");
            });
        assert_eq!(link.staged_count(), 1, "one entry staged");
    }

    /// An upstream that dies must disconnect the INP link and drive one
    /// disconnect scan — even though the client's monitor RE-SUBSCRIBES
    /// INTERNALLY and its future never returns.
    ///
    /// `op_monitor_events` handles `MonitorEnd::ConnectionLost` by pushing
    /// `MonitorEvent::Disconnected` and looping, so a subscriber that infers
    /// the disconnect from "the subscription future returned" learns nothing
    /// when the peer dies. Measured on the RTEMS stage-5 target: with the
    /// upstream IOC killed, the client correctly reported
    /// `conn alive=false channels=[]`, `active=0 searching=2`, while both
    /// downstream records still read
    /// `SEVR=0 STAT=0` at their stale value and the link still claimed
    /// `connected=true`.
    ///
    /// This is the end-to-end shape of that: a real server, a real
    /// subscription, the server dropped underneath it.
    // Reactor-dependent, and unusually so — it is the RE-dial that needs the
    // reactor, not the first one. Losing the peer makes the client re-dial
    // from a background-executor thread, and on the exec backend that thread
    // has no tokio reactor while `dial_pva`'s hosted arm is still
    // `tokio::net` (`TcpStream::connect` → `PollEvented::new` → "no reactor
    // running"). The feature swaps the executor, not the transport; the
    // target does not have this shape at all, because `exec_backend` (which
    // every `epics_embedded_target` build sets) selects the blocking dial.
    // Gated out on the exec backend (stage 3); the on-target boot is what
    // proves this path there.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn upstream_death_disconnects_the_inp_monitor_link() {
        use crate::pvdata::{FieldDesc, ScalarType};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("DISC:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();

        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let cfg = PvaLinkConfig {
            monitor: true,
            proc: ProcMode::Cp,
            scan_on_update: true,
            ..PvaLinkConfig::defaults_for("DISC:PV", LinkDirection::Inp)
        };
        let link = PvaLink::open(cfg, client).await.expect("link opens");
        let (ran, mut runs) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let (_worker, pass) = pvxlink_pass(move || {
            let _ = ran.send(());
        });
        link.bind_scan_pass(pass);

        tokio::time::timeout(Duration::from_secs(10), runs.recv())
            .await
            .expect("the initial monitor update must scan");
        assert!(link.is_connected(), "a live subscription reports connected");

        drop(server);

        tokio::time::timeout(Duration::from_secs(10), runs.recv())
            .await
            .expect(
                "a dead upstream must owe a disconnect scan; the monitor \
                 future does not return — it re-subscribes internally",
            );
        assert!(
            !link.is_connected(),
            "a dead upstream must not keep reporting connected"
        );
    }

    /// pvxs connects a channel and takes the value doing it in one hold of the
    /// channel's lock (`pvxs/ioc/pvalink_channel.cpp:325-357`). A link up with
    /// its value still to be cached fails a read on its first connect, and
    /// serves the value of before an outage on a later one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_link_connects_with_its_value_in_the_cache() {
        use crate::pvdata::{FieldDesc, ScalarType};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let value = |n| PvField::Scalar(ScalarValue::Double(n));
        let deadline =
            || epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let pv = SharedPV::new();
        let source = SharedSource::new();
        source.add("CONN:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let cfg = PvaLinkConfig::defaults_for("CONN:PV", LinkDirection::Inp);
        let link = Arc::new(PvaLink::open(cfg, client).await.expect("link opens"));
        let until = async |connected| {
            let deadline = deadline();
            while link.is_connected() != connected {
                assert!(std::time::Instant::now() < deadline, "up: {connected}");
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        };

        let mut early = Vec::new();
        for n in [1.0, 2.0] {
            let (link_held, pv_opened, first) = (link.clone(), pv.clone(), value(n));
            let deadline = deadline();
            let held = tokio::task::spawn_blocking(move || {
                let cached = link_held.latest.lock();
                let double = FieldDesc::Scalar(ScalarType::Double);
                pv_opened.open(double, first).unwrap();
                while pv_opened.subscriber_count() == 0 {
                    assert!(std::time::Instant::now() < deadline, "no subscription");
                    std::thread::sleep(Duration::from_millis(5));
                }
                // absence-window: the link connected while its value waits.
                std::thread::sleep(Duration::from_millis(300));
                link_held.is_connected().then(|| cached.clone())
            });
            early.push(held.await.unwrap());
            until(true).await;
            assert_eq!(link.try_read_cached(), Some(value(n)));
            pv.close();
            until(false).await;
        }
        assert_eq!(early, [None, None], "the cache it connected with");
    }

    /// The first value is no loss of the connection it makes, to an alarm
    /// asked for as it comes.
    #[epics_base_rs::epics_test]
    async fn an_alarm_asked_for_as_the_first_value_comes_tells_no_disconnect() {
        let cfg = PvaLinkConfig::defaults_for("CONN:PV", LinkDirection::Inp);
        let (link, channel) = PvaLink::for_test_with_monitor_flag(cfg, None);
        let (latest, client) = (&link.latest, &link.client);
        let value = PvField::Scalar(ScalarValue::Double(1.0));
        let reactor = crate::test_reactor();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let alarm = std::thread::scope(|threads| {
            let outbox = channel.outbox.lock();
            threads.spawn(|| inp_connect(&channel, latest, value, &reactor, client, "CONN:PV"));
            while latest.try_lock().is_some_and(|latest| latest.is_none()) {
                assert!(std::time::Instant::now() < deadline, "no value came");
                std::thread::sleep(Duration::from_millis(1));
            }
            let asked = threads.spawn(|| (link.link_alarm_severity(), link.alarm_message()));
            // absence-window: the alarm judged by the flag of before the value.
            std::thread::sleep(Duration::from_millis(100));
            drop(outbox);
            asked.join().unwrap()
        });
        assert_eq!(alarm, (None, None));
    }

    #[cfg(tokio_backend)]
    /// a typed (`PvField`) OUT write to a query-bearing link
    /// `pva://PV?field=<subfield>` must land the typed value on the
    /// selected sub-field, not on the root `value`. pvxs `linkBuildPut`
    /// (`pvxs/ioc/pvalink_channel.cpp:138`) targets `top[fieldName]`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn mr_r4_typed_field_put_targets_subfield() {
        use crate::pvdata::{FieldDesc, ScalarType};
        #[cfg(tokio_backend)]
        use crate::server_native::PvaServer;
        use crate::server_native::{SharedPV, SharedSource};

        // Structure PV with a root `value` array and an `aux` array
        // sub-field, built as a writable mailbox so the field-targeted
        // PUT stores and posts. A plain `SharedPV::new()` rejects every
        // PUT ("PUT not supported by this PV" — pvxs `sharedpv.cpp:209-227`
        // makes a handler-less SharedPV non-writable), which would mask
        // what this test checks: that a typed write lands in `aux`.
        let desc = FieldDesc::Structure {
            struct_id: "structure".into(),
            fields: vec![
                ("value".into(), FieldDesc::ScalarArray(ScalarType::Long)),
                ("aux".into(), FieldDesc::ScalarArray(ScalarType::Long)),
            ]
            .into(),
        };
        let initial = PvField::Structure(PvStructure {
            struct_id: "structure".into(),
            fields: vec![
                (
                    "value".into(),
                    PvField::ScalarArray(vec![ScalarValue::Long(1), ScalarValue::Long(2)]),
                ),
                (
                    "aux".into(),
                    PvField::ScalarArray(vec![ScalarValue::Long(7), ScalarValue::Long(8)]),
                ),
            ],
        });
        let pv = SharedPV::build_mailbox();
        pv.open(desc, initial).unwrap();
        let source = SharedSource::new();
        source.add("MR_R4:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();

        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let cfg = PvaLinkConfig {
            field: "aux".to_string(),
            ..PvaLinkConfig::defaults_for("MR_R4:PV", LinkDirection::Out)
        };
        let link = PvaLink::for_test_with_client(cfg, client);

        // Typed OUT write of a Long array to the `aux` sub-field.
        link.write_pv_field(
            own(),
            &PvField::ScalarArray(vec![
                ScalarValue::Long(100),
                ScalarValue::Long(200),
                ScalarValue::Long(300),
            ]),
        )
        .await
        .expect("typed field-targeted write must succeed");

        link.put_landed().await;

        let current = pv.current().expect("PV has a current value");
        let PvField::Structure(s) = current else {
            panic!("expected structure value");
        };
        // Normalize an array field to `Vec<i64>` — the wire
        // round-trip may yield `ScalarArrayTyped`, logically equal to
        // a `ScalarArray` of the same elements.
        fn longs(field: &PvField) -> Vec<i64> {
            let scalars = match field {
                PvField::ScalarArray(v) => v.clone(),
                PvField::ScalarArrayTyped(t) => t.to_scalar_values(),
                other => panic!("expected an array field, got {other:?}"),
            };
            scalars
                .into_iter()
                .map(|sv| match sv {
                    ScalarValue::Long(x) => x,
                    other => panic!("expected Long element, got {other:?}"),
                })
                .collect()
        }

        let aux = s.get_field("aux").expect("aux sub-field present");
        assert_eq!(
            longs(aux),
            vec![100, 200, 300],
            "typed write must update the `aux` sub-field"
        );
        let value = s.get_field("value").expect("value sub-field present");
        assert_eq!(
            longs(value),
            vec![1, 2],
            "root `value` must be untouched by a field-targeted write"
        );
    }

    /// Combined-PUT process precedence (`pvxs/ioc/pvalink_channel.cpp:257-263`):
    /// any PP/CP/CPP forces processing over NPP; a bare `Default` leaves
    /// the remote default. PP wins when PP and NPP both contribute.
    #[test]
    fn combine_proc_precedence() {
        use ProcMode::*;
        // PP/CP/CPP force processing, even alongside NPP/Default.
        assert_eq!(combine_proc([Npp, Pp].into_iter()), Pp);
        assert_eq!(combine_proc([Default, Cp].into_iter()), Pp);
        assert_eq!(combine_proc([Npp, Cpp, Default].into_iter()), Pp);
        // Only NPP present → explicit no-process.
        assert_eq!(combine_proc([Npp, Npp].into_iter()), Npp);
        assert_eq!(combine_proc([Default, Npp].into_iter()), Npp);
        // Only Default → remote default (passive).
        assert_eq!(combine_proc([Default, Default].into_iter()), Default);
        assert_eq!(combine_proc(std::iter::empty()), Default);
    }

    #[cfg(tokio_backend)]
    fn double_struct_desc() -> crate::pvdata::FieldDesc {
        use crate::pvdata::{FieldDesc, ScalarType};
        FieldDesc::Structure {
            struct_id: "structure".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("setpoint".into(), FieldDesc::Scalar(ScalarType::Double)),
            ]
            .into(),
        }
    }

    #[cfg(tokio_backend)]
    fn double_struct_initial() -> PvField {
        PvField::Structure(PvStructure {
            struct_id: "structure".into(),
            fields: vec![
                ("value".into(), PvField::Scalar(ScalarValue::Double(0.0))),
                ("setpoint".into(), PvField::Scalar(ScalarValue::Double(0.0))),
            ],
        })
    }

    #[cfg(tokio_backend)]
    fn struct_double(v: &PvField, field: &str) -> f64 {
        let PvField::Structure(s) = v else {
            panic!("expected structure, got {v:?}");
        };
        match s.get_field(field).expect("field present") {
            PvField::Scalar(ScalarValue::Double(d)) => *d,
            other => panic!("expected Double at {field}, got {other:?}"),
        }
    }

    #[cfg(tokio_backend)]
    /// BRIDGE-RS OUT coalescing: two OUT links to DIFFERENT fields of one
    /// structured PV — one `defer`/NPP, one non-deferred/PP — that share
    /// one channel owner emit a SINGLE combined upstream PUT. The
    /// deferred field is NOT sent on its own; the non-deferred sibling
    /// flushes both at once (`pvxs/ioc/pvalink_channel.cpp:127-263`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn out_links_coalesce_into_one_combined_put() {
        #[cfg(tokio_backend)]
        use crate::server_native::PvaServer;
        use crate::server_native::{SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(double_struct_desc(), double_struct_initial())
            .unwrap();
        let source = SharedSource::new();
        source.add("COAL:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();

        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        // One shared channel owner; two sibling links stage onto it.
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("COAL:PV", LinkDirection::Out),
            client,
        );

        // Link A: field=value, defer=true, NPP — stages, does NOT send.
        let cfg_value = PvaLinkConfig {
            field: "value".to_string(),
            proc: ProcMode::Npp,
            defer: true,
            ..PvaLinkConfig::defaults_for("COAL:PV", LinkDirection::Out)
        };
        link.put_out_str(new_link(), &cfg_value, "10", false)
            .await
            .expect("deferred stage is Ok");
        assert_eq!(link.staged_count(), 1, "deferred write staged, not sent");
        tokio::time::sleep(Duration::from_millis(60)).await;
        assert_eq!(
            struct_double(&pv.current().unwrap(), "value"),
            0.0,
            "a deferred field must NOT reach the server before the trigger"
        );

        // Link B: field=setpoint, non-deferred, PP — flushes BOTH fields
        // in one combined PUT.
        let cfg_setpoint = PvaLinkConfig {
            field: "setpoint".to_string(),
            proc: ProcMode::Pp,
            ..PvaLinkConfig::defaults_for("COAL:PV", LinkDirection::Out)
        };
        link.put_out_str(new_link(), &cfg_setpoint, "20", false)
            .await
            .expect("trigger write flushes the channel");
        assert_eq!(
            link.staged_count(),
            0,
            "scratch drained by the combined PUT"
        );

        link.put_landed().await;
        let current = pv.current().expect("PV value");
        assert_eq!(
            struct_double(&current, "value"),
            10.0,
            "the deferred field landed via the combined PUT"
        );
        assert_eq!(
            struct_double(&current, "setpoint"),
            20.0,
            "the triggering field landed in the same combined PUT"
        );
    }

    #[cfg(tokio_backend)]
    /// BRIDGE-RS defer drain: two `defer=true` writes to different fields
    /// stay staged until a non-deferred put, then go as ONE combined PUT
    /// (pvxs `documentation/pvalink.rst:111-113`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn deferred_fields_drain_in_one_put() {
        #[cfg(tokio_backend)]
        use crate::server_native::PvaServer;
        use crate::server_native::{SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(double_struct_desc(), double_struct_initial())
            .unwrap();
        let source = SharedSource::new();
        source.add("DEFER:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();

        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let link = PvaLink::for_test_with_client(
            PvaLinkConfig::defaults_for("DEFER:PV", LinkDirection::Out),
            client,
        );

        let defer_value = PvaLinkConfig {
            field: "value".to_string(),
            defer: true,
            ..PvaLinkConfig::defaults_for("DEFER:PV", LinkDirection::Out)
        };
        let defer_setpoint = PvaLinkConfig {
            field: "setpoint".to_string(),
            defer: true,
            ..PvaLinkConfig::defaults_for("DEFER:PV", LinkDirection::Out)
        };
        link.put_out_str(new_link(), &defer_value, "11", false)
            .await
            .unwrap();
        link.put_out_str(new_link(), &defer_setpoint, "22", false)
            .await
            .unwrap();
        assert_eq!(
            link.staged_count(),
            2,
            "both deferred writes staged, none sent"
        );
        tokio::time::sleep(Duration::from_millis(60)).await;
        let pre = pv.current().unwrap();
        assert_eq!(struct_double(&pre, "value"), 0.0, "nothing sent yet");
        assert_eq!(struct_double(&pre, "setpoint"), 0.0, "nothing sent yet");

        // A non-deferred put → one combined PUT carrying both fields.
        assert!(
            drain(&link),
            "two deferred fields drain as ONE upstream PUT"
        );
        assert_eq!(link.staged_count(), 0);

        link.put_landed().await;
        let current = pv.current().unwrap();
        assert_eq!(struct_double(&current, "value"), 11.0);
        assert_eq!(struct_double(&current, "setpoint"), 22.0);
    }

    #[cfg(tokio_backend)]
    /// pvxs `linkPutDone` restarts the channel's put when one succeeds
    /// (`pvxs/ioc/pvalink_channel.cpp:205-208`), so a deferred write staged
    /// while a put is in flight goes out as that put completes, with no
    /// further write (softIocPVX: `PUT 2` 2.00 s after a 2 s `PUT 1`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_deferred_write_goes_out_when_the_put_ahead_of_it_completes() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::new();
        pv.open(double_struct_desc(), double_struct_initial())
            .unwrap();
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (open_gate, gate) = std::sync::mpsc::channel::<()>();
        let gate = std::sync::Mutex::new(Some(gate));
        pv.on_put({
            let seen = seen.clone();
            move |_, v| {
                seen.lock().unwrap().push(struct_double(v.field(), "value"));
                // The first put stays in flight until the gate opens, its
                // worker handed off so the runtime's timers still run.
                if let Some(gate) = gate.lock().unwrap().take() {
                    let _ = tokio::task::block_in_place(|| gate.recv());
                }
                Ok(())
            }
        });
        let source = SharedSource::new();
        source.add("SLOW:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_secs(3))
            .build();
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let deferred = PvaLinkConfig {
            defer: true,
            ..out.clone()
        };
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let wait_for = |n: usize| {
            let seen = seen.clone();
            async move {
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(3));
                while seen.lock().unwrap().len() < n && std::time::Instant::now() < deadline {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }
        };

        let first = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(own_link(), &out, "1", false).await }
        });
        wait_for(1).await;
        link.put_out_str(new_link(), &deferred, "2", false)
            .await
            .unwrap();
        assert_eq!(link.staged_count(), 1, "the deferred write is staged");
        open_gate.send(()).unwrap();
        first.await.unwrap().unwrap();
        wait_for(2).await;
        assert_eq!(
            *seen.lock().unwrap(),
            [1.0, 2.0],
            "the deferred write goes out when the put ahead of it completes"
        );
        assert_eq!(link.staged_count(), 0);
    }

    /// `SLOW:PV` on an isolated server whose first put stays in flight until
    /// the returned gate opens, then succeeds or (`refuse_first`) is refused.
    #[cfg(tokio_backend)]
    fn gated_put_server(
        refuse_first: bool,
    ) -> (
        crate::server_native::PvaServer,
        PvaClient,
        Arc<std::sync::Mutex<Vec<f64>>>,
        std::sync::mpsc::Sender<()>,
    ) {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::new();
        pv.open(double_struct_desc(), double_struct_initial())
            .unwrap();
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (open_gate, gate) = std::sync::mpsc::channel::<()>();
        let gate = std::sync::Mutex::new(Some(gate));
        pv.on_put({
            let seen = seen.clone();
            move |_, v| {
                seen.lock().unwrap().push(struct_double(v.field(), "value"));
                if let Some(gate) = gate.lock().unwrap().take() {
                    let _ = tokio::task::block_in_place(|| gate.recv());
                    if refuse_first {
                        return Err("refused".into());
                    }
                }
                Ok(())
            }
        });
        let source = SharedSource::new();
        source.add("SLOW:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_secs(3))
            .build();
        (server, client, seen, open_gate)
    }

    /// `SLOW:PV` on an isolated server that holds each put until the
    /// returned sender answers it, in the order the puts arrive.
    #[cfg(tokio_backend)]
    fn answered_put_server() -> (
        crate::server_native::PvaServer,
        PvaClient,
        Arc<std::sync::Mutex<Vec<f64>>>,
        std::sync::mpsc::Sender<Result<(), String>>,
    ) {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::new();
        pv.open(double_struct_desc(), double_struct_initial())
            .unwrap();
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (answer, answers) = std::sync::mpsc::channel();
        let answers = std::sync::Mutex::new(answers);
        pv.on_put({
            let seen = seen.clone();
            move |_, v| {
                seen.lock().unwrap().push(struct_double(v.field(), "value"));
                tokio::task::block_in_place(|| answers.lock().unwrap().recv()).unwrap_or(Ok(()))
            }
        });
        let source = SharedSource::new();
        source.add("SLOW:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_secs(3))
            .build();
        (server, client, seen, answer)
    }

    /// The server's refusal `message`.
    #[cfg(tokio_backend)]
    fn refused_with(r: &PvaLinkResult<()>, message: &str) -> bool {
        matches!(r, Err(PvaLinkError::Pva(crate::error::PvaError::RemoteError(s)))
            if s.message() == Some(message))
    }

    #[cfg(tokio_backend)]
    /// pvxs `linkPutDone` restarts the put only when one succeeds
    /// (`pvxs/ioc/pvalink_channel.cpp:205-208`): a deferred write staged
    /// behind a refused put stays staged (softIocPVX: no `PUT 2`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_deferred_write_stays_staged_when_the_put_ahead_of_it_fails() {
        let (_server, client, seen, open_gate) = gated_put_server(true);
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let deferred = PvaLinkConfig {
            defer: true,
            ..out.clone()
        };
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let first = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(own_link(), &out, "1", true).await }
        });
        while seen.lock().unwrap().is_empty() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        link.put_out_str(new_link(), &deferred, "2", false)
            .await
            .unwrap();
        open_gate.send(()).unwrap();
        assert!(first.await.unwrap().is_err(), "the server refuses put 1");
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert_eq!(*seen.lock().unwrap(), [1.0]);
        assert_eq!(link.staged_count(), 1, "the deferred write waits");
    }

    /// Wait for `SLOW:PV`'s server to see `n` puts.
    #[cfg(tokio_backend)]
    async fn wait_for_puts(seen: &std::sync::Mutex<Vec<f64>>, n: usize) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while seen.lock().unwrap().len() < n {
            assert!(std::time::Instant::now() < deadline, "put {n} never came");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    }

    #[cfg(tokio_backend)]
    /// pvxs's monitor `catch(client::Disconnect&)` ends the put on the wire,
    /// `op_put.reset()` (`pvxs/ioc/pvalink_channel.cpp:369`): it is off the
    /// wire at the disconnect, and its record sees the disconnect then, not
    /// the server's later answer. A deferred write staged after that stays
    /// staged: neither that answer nor a connect starts a put for it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_disconnect_ends_the_put_on_the_wire() {
        let (_server, client, seen, open_gate) = gated_put_server(false);
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let deferred_retry = PvaLinkConfig {
            defer: true,
            retry: true,
            ..out.clone()
        };
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let first = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(own_link(), &out, "1", true).await }
        });
        wait_for_puts(&seen, 1).await;
        assert!(link.channel.down("DOWN").is_some());
        assert!(!link.put_in_flight(), "the disconnect ends the put");
        let first = tokio::time::timeout(Duration::from_millis(500), first)
            .await
            .expect("the put ends at the disconnect");
        assert!(first.unwrap().is_err(), "the non-retry write alarms");
        link.put_out_str(new_link(), &deferred_retry, "2", false)
            .await
            .unwrap();
        open_gate.send(()).unwrap();
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert_eq!(*seen.lock().unwrap(), [1.0]);
        assert_eq!(link.staged_count(), 1, "nothing restarts the put");
        assert!(!link.put_in_flight());
        link.connect_for_test();
        assert!(!link.put_in_flight(), "a connect starts no put");
        assert_eq!(link.staged_count(), 1);
    }

    #[cfg(tokio_backend)]
    /// pvxs's pvalink put sets no deadline (`pvalink_channel.cpp:264-277`):
    /// one its server holds past the client's timeout stays on the wire
    /// until its result.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_outlasts_the_client_timeout() {
        let (server, _, seen, open_gate) = gated_put_server(false);
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_millis(300))
            .build();
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let first = tokio::spawn({
            let link = link.clone();
            async move { link.put_out_str(own_link(), &out, "1", true).await }
        });
        wait_for_puts(&seen, 1).await;
        tokio::time::sleep(Duration::from_millis(1200)).await;
        assert!(!first.is_finished(), "the put outlasts the client timeout");
        assert!(link.put_in_flight());
        open_gate.send(()).unwrap();
        first.await.unwrap().unwrap();
        assert!(!link.put_in_flight());
    }

    #[cfg(tokio_backend)]
    /// A put replaces the channel's put in flight, "cancels in-progress put"
    /// (`pvxs/ioc/pvalink_channel.cpp:267`): the replaced put has no result,
    /// and its waiter waits for the replacing put and gets its result, as
    /// the one `linkPutDone` scans the channel's `after_put` (`:203,292`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_put_replaces_the_one_in_flight() {
        let (_server, client, seen, answer) = answered_put_server();
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let put = |value: &'static str| {
            let (link, out) = (link.clone(), out.clone());
            tokio::spawn(async move { link.put_out_str(own_link(), &out, value, true).await })
        };
        let first = put("1");
        wait_for_puts(&seen, 1).await;
        let second = put("2");
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!first.is_finished(), "its put was replaced, not ended");
        answer.send(Err("refused 1".into())).unwrap();
        wait_for_puts(&seen, 2).await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!first.is_finished(), "put 2 has not ended");
        assert!(!second.is_finished());
        answer.send(Err("refused 2".into())).unwrap();
        for waiter in [first, second] {
            let r = tokio::time::timeout(Duration::from_secs(5), waiter)
                .await
                .expect("put 2 ended")
                .unwrap();
            assert!(refused_with(&r, "refused 2"), "{r:?}");
        }
        assert_eq!(*seen.lock().unwrap(), [1.0, 2.0]);
        assert!(!link.put_in_flight());
    }

    #[cfg(tokio_backend)]
    /// A write with no waiter returns once its put starts, as pvxs
    /// `pvaPutValue` returns after `lchan->put()`
    /// (`pvxs/ioc/pvalink_lset.cpp:661`), though the put blocks for the
    /// waiter of the one it replaced (`pvalink_channel.cpp:223`), which waits
    /// for it: the write is its link's newer one.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_write_with_no_waiter_does_not_wait_for_the_put() {
        let (_server, client, seen, answer) = answered_put_server();
        let out = PvaLinkConfig::defaults_for("SLOW:PV", LinkDirection::Out);
        let link = Arc::new(PvaLink::for_test_with_client(out.clone(), client));
        let waiter = tokio::spawn({
            let (link, out) = (link.clone(), out.clone());
            async move { link.put_out_str(own_link(), &out, "1", true).await }
        });
        wait_for_puts(&seen, 1).await;
        tokio::time::timeout(
            Duration::from_millis(500),
            link.put_out_str(own_link(), &out, "2", false),
        )
        .await
        .expect("a write with no waiter does not wait for the put")
        .unwrap();
        assert!(
            request(&link).is_some_and(|(_, block)| block),
            "put 2 blocks for put 1's waiter"
        );
        answer.send(Ok(())).unwrap();
        wait_for_puts(&seen, 2).await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!waiter.is_finished(), "the waiter waits for put 2");
        answer.send(Err("refused 2".into())).unwrap();
        let r = tokio::time::timeout(Duration::from_secs(5), waiter)
            .await
            .expect("put 2 ended")
            .unwrap();
        assert!(refused_with(&r, "refused 2"), "{r:?}");
        assert_eq!(*seen.lock().unwrap(), [1.0, 2.0]);
    }

    /// The channel's put ends with the link, as pvxs's `op_put` with its
    /// `pvaLinkChannel`.
    #[tokio::test]
    async fn dropping_the_link_ends_its_put() {
        let (link, channel) = PvaLink::for_test_with_monitor_flag(out_cfg(false, true), None);
        link.write(own(), "7").await.unwrap();
        assert!(link.put_in_flight());
        drop(link);
        assert!(channel.outbox.lock().put.is_none());
    }

    #[cfg(tokio_backend)]
    /// So does its op on the wire, its DATA sent and unanswered.
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn dropping_the_link_cancels_its_sent_put() {
        let (link, obs) = link_to_script(
            ConnSwitchObs {
                unanswered_datas: 1,
                ..ConnSwitchObs::default()
            },
            false,
        )
        .await;
        link.channel.up();
        link.write(own(), "3").await.unwrap();
        until_server_saw(&obs, |o| o.put_datas == 1).await;
        // Keeps the circuit open past the link's own client.
        let _client = link.client.clone();
        drop(link);
        until_server_saw(&obs, |o| o.request_destroys == 1).await;
    }

    #[cfg(tokio_backend)]
    /// BRIDGE-RS retry replay: a `retry=true` write issued while the
    /// target channel does not exist goes out once it does, with no
    /// further write (pvxs's op waits for its channel, `pvalink.rst:99-100`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_retry_put_goes_out_once_its_channel_exists() {
        use crate::pvdata::{FieldDesc, ScalarType};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        // Server is up the whole time; the channel is absent at first.
        let source = Arc::new(SharedSource::new());
        let server = PvaServer::isolated(source.clone()).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_secs(2))
            .build();
        let cfg = PvaLinkConfig {
            retry: true,
            ..PvaLinkConfig::defaults_for("RETRY:PV", LinkDirection::Out)
        };
        let link = PvaLink::open(cfg, client).await.expect("open");

        link.write(own(), "42")
            .await
            .expect("a retry put is not refused");
        assert!(link.put_in_flight());

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(0.0)),
        )
        .unwrap();
        source.add("RETRY:PV", pv.clone());

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(20));
        while pv.current() != Some(PvField::Scalar(ScalarValue::Double(42.0))) {
            assert!(
                std::time::Instant::now() < deadline,
                "the retry put never went out: {:?}",
                pv.current()
            );
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    }

    #[cfg(tokio_backend)]
    /// pvxs masks the monitor's `Connected` (`pvalink_channel.cpp:110-112`):
    /// a channel to a PV with no value yet is not connected, and the first
    /// value connects it and counts one type change (`:342-353`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn the_first_value_connects_the_channel() {
        use crate::pvdata::{FieldDesc, ScalarType};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let source = Arc::new(SharedSource::new());
        let pv = SharedPV::new();
        source.add("TYPE:PV", pv.clone());
        let server = PvaServer::isolated(source).expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(Duration::from_secs(2))
            .build();
        let cfg = PvaLinkConfig::defaults_for("TYPE:PV", LinkDirection::Inp);
        let link = PvaLink::open(cfg, client.clone()).await.expect("open");

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(20));
        while client.report().channels_active == 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "the channel never connected"
            );
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        tokio::time::sleep(Duration::from_millis(300)).await;
        assert!(!link.is_connected(), "a circuit is not a value");
        assert_eq!(link.num_type_change(), 0);

        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(1.0)),
        )
        .unwrap();
        while !link.is_connected() {
            assert!(std::time::Instant::now() < deadline, "the value never came");
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        assert_eq!(link.num_type_change(), 1);
    }

    /// softIocPVX writes an unmarked `value` as its type default, so a
    /// forward link that marks nothing zeroes an ai and blanks a stringin.
    /// pvxs's own forward sends the readback back and leaves both as they were.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[test]
    #[ignore = "spawns pvxs softIocPVX; runs in --profile interop"]
    fn a_forward_link_leaves_a_softiocpvx_target_value_alone() {
        use epics_oracle_rs::ioc::{Ioc as _, PvxIoc, PvxTools};

        let dir = tempfile::tempdir().expect("temp dir");
        let db = dir.path().join("fwd.db");
        std::fs::write(
            &db,
            "record(ai, \"FWD:AI\") { field(VAL, \"5\") }\n\
             record(stringin, \"FWD:SI\") { field(VAL, \"hello\") }\n",
        )
        .expect("write the db");
        let tools = PvxTools::discover().expect("the pvxs tools");
        let ioc = PvxIoc::boot(&tools, &db).expect("boot softIocPVX");
        let addr: std::net::SocketAddr = ([127, 0, 0, 1], ioc.port()).into();

        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            for pv in ["FWD:AI", "FWD:SI"] {
                let client = PvaClient::builder()
                    .server_addr(addr)
                    .timeout(Duration::from_secs(5))
                    .build();
                let before = client.pvget(pv).await.expect("read before");
                let link = PvaLink::for_test_with_client(
                    PvaLinkConfig::defaults_for(pv, LinkDirection::Inp),
                    client.clone(),
                );
                link.scan_forward(fwd(), true)
                    .await
                    .expect("forward link fires");
                link.put_landed().await;
                let after = client.pvget(pv).await.expect("read after");
                let value = |v: &PvField| match v {
                    PvField::Structure(s) => s.get_field("value").cloned(),
                    _ => None,
                };
                assert_eq!(value(&after), value(&before), "{pv}");
            }
        });
    }

    /// A write to one member of a softIocPVX group marks that member alone,
    /// so the group put neither rewrites nor processes the others: member
    /// `b`'s FLNK counts nothing. pvxs's own link sends the readback's marks
    /// too (`linkBuildPut`, its TODO).
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[test]
    #[ignore = "spawns pvxs softIocPVX; runs in --profile interop"]
    fn a_group_member_write_leaves_the_other_members_alone() {
        use epics_oracle_rs::ioc::{Ioc as _, PvxIoc, PvxTools};

        let dir = tempfile::tempdir().expect("temp dir");
        let db = dir.path().join("grp.db");
        std::fs::write(
            &db,
            "record(ao, \"GRP:A\") { field(VAL, \"1\")\n\
               info(Q:group, {\"GRP:G\":{\"a\":{\"+channel\":\"VAL\", \"+putorder\":0}}}) }\n\
             record(ao, \"GRP:B\") { field(VAL, \"2\") field(FLNK, \"GRP:CNT\")\n\
               info(Q:group, {\"GRP:G\":{\"b\":{\"+channel\":\"VAL\", \"+putorder\":1}}}) }\n\
             record(calc, \"GRP:CNT\") { field(INPA, \"GRP:CNT\") field(CALC, \"A+1\") }\n",
        )
        .expect("write the db");
        let tools = PvxTools::discover().expect("the pvxs tools");
        let ioc = PvxIoc::boot(&tools, &db).expect("boot softIocPVX");
        let addr: std::net::SocketAddr = ([127, 0, 0, 1], ioc.port()).into();

        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let client = PvaClient::builder()
                .server_addr(addr)
                .timeout(Duration::from_secs(5))
                .build();
            let mut cfg = PvaLinkConfig::defaults_for("GRP:G", LinkDirection::Out);
            cfg.field = "a".into();
            cfg.proc = ProcMode::Pp;
            let link = PvaLink::for_test_with_client(cfg, client.clone());
            link.write(own(), "7").await.expect("member write");
            link.put_landed().await;
            let value = |v: PvField| match v {
                PvField::Structure(s) => match s.get_field("value") {
                    Some(PvField::Scalar(ScalarValue::Double(d))) => Some(*d),
                    _ => None,
                },
                _ => None,
            };
            let a = value(client.pvget("GRP:A").await.expect("read A"));
            let b = value(client.pvget("GRP:B").await.expect("read B"));
            let cnt = value(client.pvget("GRP:CNT").await.expect("read CNT"));
            assert_eq!(a, Some(7.0));
            assert_eq!(b, Some(2.0));
            assert_eq!(cnt, Some(0.0), "member b was processed");
        });
    }

    /// softIocPVX stores a record's unmarked `value` as empty or zero once a
    /// DATA marks another field of it, so a write beside it sends the present
    /// one: to a record of its own, and to a member of a group.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[test]
    #[ignore = "spawns pvxs softIocPVX; runs in --profile interop"]
    fn a_write_beside_a_softiocpvx_value_leaves_the_value() {
        use crate::pvdata::TypedScalarArray;
        use epics_oracle_rs::ioc::{Ioc as _, PvxIoc, PvxTools};

        let dir = tempfile::tempdir().expect("temp dir");
        let db = dir.path().join("side.db");
        std::fs::write(
            &db,
            "record(waveform, \"SIDE:WF\") { field(FTVL, \"STRING\") field(NELM, \"4\")\n\
               field(INP, {const:[\"one\", \"two\"]}) }\n\
             record(ao, \"SIDE:A\") { field(VAL, \"5\")\n\
               info(Q:group, {\"SIDE:G\":{\"a\":{\"+channel\":\"VAL\", \"+putorder\":0}}}) }\n",
        )
        .expect("write the db");
        let tools = PvxTools::discover().expect("the pvxs tools");
        let ioc = PvxIoc::boot(&tools, &db).expect("boot softIocPVX");
        let addr: std::net::SocketAddr = ([127, 0, 0, 1], ioc.port()).into();

        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let client = PvaClient::builder()
                .server_addr(addr)
                .timeout(fact_budget::FACT_BUDGET)
                .build();
            let value = async |pv: &str| match client.pvget(pv).await.expect("read") {
                PvField::Structure(s) => s.get_field("value").cloned(),
                other => panic!("{pv} is {other:?}"),
            };
            let strings = ["one", "two"].map(Into::into).to_vec();
            for (pv, field, record, present) in [
                (
                    "SIDE:WF",
                    "alarm.severity",
                    "SIDE:WF",
                    PvField::ScalarArrayTyped(TypedScalarArray::String(strings.into())),
                ),
                (
                    "SIDE:G",
                    "a.alarm.severity",
                    "SIDE:A",
                    PvField::Scalar(ScalarValue::Double(5.0)),
                ),
            ] {
                assert_eq!(value(record).await.as_ref(), Some(&present));
                let mut cfg = PvaLinkConfig::defaults_for(pv, LinkDirection::Out);
                cfg.field = field.into();
                let link = PvaLink::for_test_with_client(cfg, client.clone());
                link.write(own(), "0").await.expect("the write");
                link.put_landed().await;
                assert_eq!(value(record).await, Some(present), "{pv} {field}");
            }
        });
    }

    /// pvxs `linkBuildPut` assigns a scalar to `value.index` when the target
    /// `value` is an `enum_t` (`pvalink_channel.cpp:152-154`): a softIocPVX
    /// longout linked to an mbbo with 2 leaves the mbbo at index 2.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[test]
    #[ignore = "spawns pvxs softIocPVX; runs in --profile interop"]
    fn a_scalar_put_to_an_enum_target_writes_its_index() {
        use epics_oracle_rs::ioc::{Ioc as _, PvxIoc, PvxTools};

        let dir = tempfile::tempdir().expect("temp dir");
        let db = dir.path().join("enum.db");
        std::fs::write(
            &db,
            "record(mbbo, \"ENUM:MB\") { field(ZRST, \"A\") field(ONST, \"B\")\n\
               field(TWST, \"C\") field(VAL, \"0\") }\n",
        )
        .expect("write the db");
        let tools = PvxTools::discover().expect("the pvxs tools");
        let ioc = PvxIoc::boot(&tools, &db).expect("boot softIocPVX");
        let addr: std::net::SocketAddr = ([127, 0, 0, 1], ioc.port()).into();

        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let client = PvaClient::builder()
                .server_addr(addr)
                .timeout(Duration::from_secs(5))
                .build();
            let index = async || match client.pvget("ENUM:MB").await.expect("read MB") {
                PvField::Structure(s) => match s.get_field("value") {
                    Some(PvField::Structure(e)) => e.get_field("index").cloned(),
                    _ => None,
                },
                _ => None,
            };
            let mut cfg = PvaLinkConfig::defaults_for("ENUM:MB", LinkDirection::Out);
            cfg.proc = ProcMode::Pp;
            let link = PvaLink::for_test_with_client(cfg.clone(), client.clone());
            link.write_pv_field(own(), &PvField::Scalar(ScalarValue::Int(2)))
                .await
                .expect("typed write");
            link.put_landed().await;
            assert_eq!(index().await, Some(PvField::Scalar(ScalarValue::Int(2))));
            let link = PvaLink::for_test_with_client(cfg.clone(), client.clone());
            link.write(own(), "1").await.expect("text write");
            link.put_landed().await;
            assert_eq!(index().await, Some(PvField::Scalar(ScalarValue::Int(1))));
            // An ao source stages a double; the index takes it converted.
            let link = PvaLink::for_test_with_client(cfg, client.clone());
            link.write_pv_field(own(), &PvField::Scalar(ScalarValue::Double(2.0)))
                .await
                .expect("double write");
            link.put_landed().await;
            assert_eq!(index().await, Some(PvField::Scalar(ScalarValue::Int(2))));
        });
    }

    /// A later write ends a waited put softIocPVX has not answered: on a busy
    /// record at 1, which only a 0 ends, and on a calcout another client's put
    /// holds, where the waited value is never written.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite.
    #[test]
    #[ignore = "spawns pvxs softIocPVX; runs in --profile interop"]
    fn a_later_write_ends_a_waited_put_softiocpvx_holds() {
        use epics_oracle_rs::ioc::{Ioc as _, PvxIoc, PvxTools};

        let dir = tempfile::tempdir().expect("temp dir");
        let db = dir.path().join("waited.db");
        std::fs::write(
            &db,
            "record(busy, \"WAIT:BUSY\") {}\n\
             record(calcout, \"WAIT:CALC\") { field(CALC, \"A\") field(ODLY, \"1\") }\n",
        )
        .expect("write the db");
        let tools = PvxTools::discover().expect("the pvxs tools");
        let ioc = PvxIoc::boot(&tools, &db).expect("boot softIocPVX");
        let addr: std::net::SocketAddr = ([127, 0, 0, 1], ioc.port()).into();

        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let client = PvaClient::builder()
                .server_addr(addr)
                .timeout(fact_budget::FACT_BUDGET)
                .build();
            let seen = |pv: &'static str| {
                let values = Arc::new(parking_lot::Mutex::new(Vec::<String>::new()));
                let into = values.clone();
                let monitor = client.pvmonitor_handle(
                    pv,
                    move |_, value| {
                        let value = extract_field(value, "value");
                        let value = match value {
                            PvField::Structure(e) => e.get_field("index"),
                            other => Some(other),
                        };
                        let value = match value {
                            Some(PvField::Scalar(v)) => v.to_string(),
                            other => panic!("{pv} is {other:?}"),
                        };
                        if into.lock().last() != Some(&value) {
                            into.lock().push(value);
                        }
                    },
                    |_| {},
                );
                async move { (monitor.await.expect("subscribe"), values) }
            };
            let until = async |what: &str, met: &dyn Fn() -> bool| {
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while !met() {
                    assert!(std::time::Instant::now() < deadline, "{what}");
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            };
            let waited = |link: &Arc<PvaLink>, value: &'static str| {
                let link = link.clone();
                tokio::spawn(
                    async move { link.write_with_block(LinkSerial::new(), value, true).await },
                )
            };

            let (_busy, busy) = seen("WAIT:BUSY").await;
            until("the busy's first value", &|| *busy.lock() == ["0"]).await;
            let link = Arc::new(PvaLink::for_test_with_client(
                PvaLinkConfig::defaults_for("WAIT:BUSY", LinkDirection::Out),
                client.clone(),
            ));
            let first = waited(&link, "1");
            until("the waited 1 lands", &|| *busy.lock() == ["0", "1"]).await;
            link.write(own(), "0").await.expect("the later write");
            until("the 0 ends the waited put", &|| first.is_finished()).await;
            first.await.expect("its task").expect("the 0's answer");
            until("the 0 lands", &|| *busy.lock() == ["0", "1", "0"]).await;

            let (_calc, calc) = seen("WAIT:CALC.A").await;
            until("the calc's first value", &|| *calc.lock() == ["0"]).await;
            let holder = tokio::spawn({
                let client = client.clone();
                async move {
                    let block = PvRequestExpr::parse("record[block=true]field()").unwrap();
                    client.pvput_with_request("WAIT:CALC.A", &block, "1").await
                }
            });
            until("the holder's 1 lands", &|| *calc.lock() == ["0", "1"]).await;
            let link = Arc::new(PvaLink::for_test_with_client(
                PvaLinkConfig::defaults_for("WAIT:CALC.A", LinkDirection::Out),
                client.clone(),
            ));
            let first = waited(&link, "3");
            let sent = || link.channel.outbox.lock().unanswered.len() == 1;
            until("the 3 goes out", &sent).await;
            link.write(own(), "7").await.expect("the later write");
            until("the 7 ends the waited put", &|| first.is_finished()).await;
            first.await.expect("its task").expect("the 7's answer");
            holder.await.expect("its task").expect("the holder's put");
            until("the 7 lands", &|| *calc.lock() == ["0", "1", "7"]).await;
        });
    }
}
