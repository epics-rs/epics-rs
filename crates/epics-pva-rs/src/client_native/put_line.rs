//! The one-call puts to a name whose DATA is not queued yet, oldest first.
//!
//! The line is the name's, not its channel's: a put takes its place before it
//! waits for a channel, and keeps it when the name gets a new one.
//!
//! The DATA of such a put MUST NOT be queued while one it [`follows`] is in
//! the line, and never once one that follows it went ahead. pvxs makes each
//! step of a put in its reader, so its puts end in the order they began in;
//! here the DATA comes from the put's own task, and two tasks woken by two
//! INIT replies run in either order, which would leave the older value on the
//! server.
//!
//! A put goes ahead of an older one by being sent, and by nothing else: until
//! its write is known to have succeeded the older one waits, and takes its turn
//! if it did not. An older one that is being written by then stays in the line
//! until its own write ends, as others may wait for it, and is not tried again.
//!
//! A put enters, goes and leaves at the same cost however long the line is: it
//! knows its neighbours and those that wait for it. Its DATA gets its place on
//! the circuit under the line's lock and is written after it, so what several
//! threads send goes out in one write. One that has nobody to let go or to take
//! along ends its write without the lock ([`PutLine::let_out`]).
//!
//! [`follows`]: Taken::follows

use std::collections::hash_map::{Entry, OccupiedEntry};
use std::collections::{BTreeSet, HashMap};
use std::future::poll_fn;
use std::iter::successors;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Weak};
use std::task::{Context, Poll, Waker};
use std::time::Duration;

use epics_base_rs::runtime::task::{Instant, Issuer, deadline_from_now, timeout};
use parking_lot::{Mutex, MutexGuard};

use super::ioid_map::IoidHash;
use crate::error::{PvaError, PvaResult};

/// How long a put waits for one that is slow, or is not polled any more,
/// before it goes ahead: once for one with no DATA yet, twice for one that has
/// it.
const LIMIT: Duration = Duration::from_secs(1);

/// The lines of a client's names. Each is held by the name's channels and by
/// the puts in it, and the last of them takes it out of here: no put can stand
/// in it then.
#[derive(Default)]
pub(super) struct PutLines(Mutex<HashMap<Arc<str>, Weak<PutLine>>>);

impl PutLines {
    /// The one line of `name`.
    pub(super) fn of(self: &Arc<Self>, name: &str) -> Arc<PutLine> {
        let mut lines = self.0.lock();
        if let Some(line) = lines.get(name).and_then(Weak::upgrade) {
            return line;
        }
        let name: Arc<str> = name.into();
        let line = Arc::new(PutLine {
            line: Mutex::default(),
            out: AtomicU64::default(),
            listed: Some((name.clone(), Arc::downgrade(self))),
        });
        lines.insert(name, Arc::downgrade(&line));
        line
    }
}

#[derive(Default)]
pub(super) struct PutLine {
    line: Mutex<Line>,
    /// The number of [`Line::out`]. Who sets it back to 0 has that put: itself
    /// as it was sent, or the next to take the lock.
    out: AtomicU64,
    /// Nowhere for a channel of its own.
    listed: Option<(Arc<str>, Weak<PutLines>)>,
}

impl PutLine {
    /// The one way to the line, which has every put in it that was not sent.
    fn lock(&self) -> MutexGuard<'_, Line> {
        let mut line = self.line.lock();
        if let Some((issuer, alone)) = line.out.take() {
            if self.end_out(alone.number) {
                line.alone.insert(issuer, alone);
            } else {
                line.left(alone.taken);
            }
        }
        line
    }

    /// Lets the put, which stood alone and has its DATA queued, out of the line
    /// at the end of a hold of it. If nobody comes before it is sent, that is
    /// all it takes.
    fn let_out(&self, line: &mut Line, issuer: Issuer, alone: Alone) {
        self.out.store(alone.number, Ordering::Relaxed);
        line.out = Some((issuer, alone));
    }

    /// Whether the put was still out.
    fn end_out(&self, number: u64) -> bool {
        let (from, to) = (Ordering::Relaxed, Ordering::Relaxed);
        self.out.compare_exchange(number, 0, from, to).is_ok()
    }
}

impl Drop for PutLine {
    fn drop(&mut self) {
        let Some((name, lines)) = self.listed.take() else {
            return;
        };
        if let Some(lines) = lines.upgrade() {
            let mut lines = lines.0.lock();
            // The name may have a new line by now.
            if lines
                .get(&name)
                .is_some_and(|line| line.strong_count() == 0)
            {
                lines.remove(&name);
            }
        }
    }
}

#[derive(Default)]
struct Line {
    newest: u64,
    /// The puts that are the only one in each of their rows, by issuer: they
    /// wait for none, and none waits for them. The rest of the line has them
    /// only once a second one enters such a row ([`Self::link`]).
    alone: HashMap<Issuer, Alone, IoidHash>,
    /// Whose the one of `alone` is that stands in the calls' row.
    alone_call: Option<Issuer>,
    /// The one [`PutLine::let_out`] of `alone`: None while the line is locked.
    out: Option<(Issuer, Alone)>,
    /// The others, by number.
    puts: HashMap<u64, Put, IoidHash>,
    issuers: HashMap<Issuer, Row, IoidHash>,
    calls: Row,
    writing: Vec<Writing>,
}

/// A put whose DATA has its place on the circuit and is being written: one a
/// thread at most. Only [`Line::written`] takes it out of the line.
struct Writing {
    number: u64,
    /// A later one was sent.
    passed: bool,
}

struct Alone {
    number: u64,
    taken: Taken,
    /// As one of [`Line::writing`], which no later one can have passed.
    writing: bool,
}

/// A put is in the row of its issuer, and one of `start_put` in that of the
/// calls too.
const ISSUER: usize = 0;
const CALLS: usize = 1;

#[derive(Default)]
struct Row {
    newest: Option<u64>,
    /// Those that have DATA, and wait for an older one.
    ready: BTreeSet<u64>,
}

struct Put {
    issuer: Issuer,
    taken: Taken,
    /// The next put in each row.
    older: [Option<u64>; 2],
    newer: [Option<u64>; 2],
    waits_for: Option<u64>,
    /// Those that wait for it.
    waiters: Vec<Waiter>,
}

/// DATA that has its place on a circuit.
pub(super) trait Queued {
    /// Writes it: an error if nothing of it went out, or will.
    fn finish(self) -> PvaResult<()>;
}

/// The number of a put, and what wakes it.
type Waiter = (u64, Waker);

/// When a put took its place.
#[derive(Clone, Copy)]
pub(super) enum Taken {
    AtFirstPoll,
    /// In the call of `start_put`.
    InCall,
}

impl Taken {
    /// The rows whose older puts are known to have begun before this one. A
    /// first poll tells that only within one task: of two tasks spawned back to
    /// back a tokio worker polls the second one first.
    fn follows(self) -> &'static [usize] {
        match self {
            Taken::AtFirstPoll => &[ISSUER],
            Taken::InCall => &[ISSUER, CALLS],
        }
    }
}

impl Put {
    fn follows(&self, older: &Put) -> bool {
        let called = |put: &Put| matches!(put.taken, Taken::InCall);
        self.issuer == older.issuer || called(self) && called(older)
    }
}

impl Line {
    fn put(&mut self, number: u64) -> &mut Put {
        let put = self.puts.get_mut(&number);
        put.expect("a put that leaves is taken out of its neighbours")
    }

    /// The new put's number, and whether there is one it follows.
    fn enter(&mut self, issuer: Issuer, taken: Taken) -> (u64, bool) {
        self.newest += 1;
        let number = self.newest;
        let called = matches!(taken, Taken::InCall);
        let other_call = self.alone_call.is_some() || self.calls.newest.is_some();
        if !(called && other_call)
            && !self.issuers.contains_key(&issuer)
            && let Entry::Vacant(free) = self.alone.entry(issuer)
        {
            free.insert(Alone {
                number,
                taken,
                writing: false,
            });
            if called {
                self.alone_call = Some(issuer);
            }
            return (number, false);
        }
        self.link(issuer);
        if called && let Some(other) = self.alone_call {
            self.link(other);
        }
        (number, self.stand(number, issuer, taken))
    }

    /// Puts the one of `issuer` that stood alone in its rows.
    fn link(&mut self, issuer: Issuer) {
        if let Some(alone) = self.take_alone(issuer) {
            self.stand(alone.number, issuer, alone.taken);
            if alone.writing {
                self.writing.push(Writing {
                    number: alone.number,
                    passed: false,
                });
            }
        }
    }

    /// The put, if it stands alone.
    fn alone(&mut self, issuer: Issuer, number: u64) -> Option<OccupiedEntry<'_, Issuer, Alone>> {
        match self.alone.entry(issuer) {
            Entry::Occupied(alone) if alone.get().number == number => Some(alone),
            _ => None,
        }
    }

    fn take_alone(&mut self, issuer: Issuer) -> Option<Alone> {
        let alone = self.alone.remove(&issuer)?;
        self.left(alone.taken);
        Some(alone)
    }

    /// A put `taken` so stands alone no more.
    fn left(&mut self, taken: Taken) {
        if matches!(taken, Taken::InCall) {
            self.alone_call = None;
        }
    }

    /// Puts the newest put in its rows. Returns whether there is one it follows.
    fn stand(&mut self, number: u64, issuer: Issuer, taken: Taken) -> bool {
        let called = matches!(taken, Taken::InCall);
        let own = self.issuers.entry(issuer).or_default();
        let older = [
            own.newest.replace(number),
            called.then(|| self.calls.newest.replace(number)).flatten(),
        ];
        for row in [ISSUER, CALLS] {
            if let Some(older) = older[row] {
                self.put(older).newer[row] = Some(number);
            }
        }
        let put = Put {
            issuer,
            taken,
            older,
            newer: [None; 2],
            waits_for: None,
            waiters: Vec::new(),
        };
        self.puts.insert(number, put);
        taken.follows().iter().any(|&row| older[row].is_some())
    }

    /// What the put waits for after `limits` waited out: a newer one that is
    /// being written, or else the nearest older one. After one limit a put goes
    /// ahead of those with no DATA yet, as one that has it waits for the same
    /// put and goes about now.
    fn holder(&self, number: u64, limits: u8) -> Option<u64> {
        let put = &self.puts[&number];
        let mut writing = self.writing.iter().map(|one| one.number);
        if let Some(newer) = writing.find(|newer| *newer > number && self.puts[newer].follows(put))
        {
            return Some(newer);
        }
        let holds = |older: &u64| self.writing.iter().all(|one| one.number != *older);
        let nearest = |&row: &usize| match limits {
            0 => {
                let next = |older: &u64| self.puts[older].older[row];
                successors(put.older[row], next).find(holds)
            }
            1 => {
                let row = [&self.issuers[&put.issuer], &self.calls][row];
                row.ready.range(..number).rev().copied().find(holds)
            }
            _ => None,
        };
        put.taken.follows().iter().filter_map(nearest).max()
    }

    /// Whether the put has DATA that waits for an older one.
    fn set_ready(&mut self, number: u64, ready: bool) {
        let &mut Put { issuer, taken, .. } = self.put(number);
        for &row in taken.follows() {
            let row = self.row(row, issuer);
            if ready {
                row.ready.insert(number);
            } else {
                row.ready.remove(&number);
            }
        }
    }

    fn row(&mut self, row: usize, issuer: Issuer) -> &mut Row {
        match row {
            ISSUER => self.issuers.entry(issuer).or_default(),
            _ => &mut self.calls,
        }
    }

    fn stop_waiting(&mut self, number: u64) -> Option<Waiter> {
        let waits_for = self.put(number).waits_for.take()?;
        let waiters = &mut self.put(waits_for).waiters;
        let at = waiters.iter().position(|waiter| waiter.0 == number)?;
        Some(waiters.swap_remove(at))
    }

    /// Those that waited for the put, for the caller to wake.
    fn let_go(&mut self, number: u64) -> Vec<Waiter> {
        let waiters = std::mem::take(&mut self.put(number).waiters);
        for waiter in &waiters {
            self.put(waiter.0).waits_for = None;
        }
        waiters
    }

    /// Takes the put out of the line, and lets go of those that waited for it.
    fn remove(&mut self, number: u64) -> Vec<Waiter> {
        let waiters = self.let_go(number);
        let put = self.puts.remove(&number).expect("found under this lock");
        for &row in put.taken.follows() {
            let (older, newer) = (put.older[row], put.newer[row]);
            if let Some(older) = older {
                self.put(older).newer[row] = newer;
            }
            if let Some(newer) = newer {
                self.put(newer).older[row] = older;
            }
            if row == ISSUER && older.is_none() && newer.is_none() {
                self.issuers.remove(&put.issuer);
                continue;
            }
            let row = self.row(row, put.issuer);
            row.ready.remove(&number);
            if newer.is_none() {
                row.newest = older;
            }
        }
        waiters
    }

    /// Takes the put, which was sent, out of the line, and those it went ahead
    /// of that are not being written. Returns whom to wake.
    fn sent(&mut self, number: u64) -> Vec<Waiter> {
        let mut wake = Vec::new();
        for &row in self.put(number).taken.follows() {
            let mut next = self.put(number).older[row];
            while let Some(older) = next {
                next = self.put(older).older[row];
                let mut writing = self.writing.iter_mut();
                if let Some(older) = writing.find(|one| one.number == older) {
                    older.passed = true;
                    continue;
                }
                wake.extend(self.stop_waiting(older));
                wake.append(&mut self.remove(older));
            }
        }
        wake.append(&mut self.remove(number));
        wake
    }

    /// Ends the write of the put. Returns whom to wake.
    fn written(&mut self, issuer: Issuer, number: u64, sent: bool) -> Vec<Waiter> {
        if let Some(mut alone) = self.alone(issuer, number) {
            alone.get_mut().writing = false;
            if sent {
                self.take_alone(issuer);
            }
            return Vec::new();
        }
        let at = self.writing.iter().position(|one| one.number == number);
        let passed = at.is_some_and(|at| self.writing.swap_remove(at).passed);
        if sent {
            self.sent(number)
        } else if passed {
            self.remove(number)
        } else if self.puts.contains_key(&number) {
            self.set_ready(number, false);
            self.let_go(number)
        } else {
            // Passed after its circuit had refused its DATA.
            Vec::new()
        }
    }

    /// A waker can drop a put, which takes the lock.
    fn wake(line: MutexGuard<'_, Self>, waiters: Vec<Waiter>) {
        drop(line);
        waiters.into_iter().for_each(|(_, waker)| waker.wake());
    }
}

/// A put's place in the line, over all its attempts.
pub(super) struct PutPlace {
    line: Arc<PutLine>,
    issuer: Issuer,
    number: u64,
    /// Of a put that follows one, as no other waits.
    end: Option<Instant>,
    gone: AtomicBool,
}

impl PutPlace {
    pub(super) fn take(line: &Arc<PutLine>, op_timeout: Duration, taken: Taken) -> Self {
        let issuer = Issuer::current();
        let (number, follows) = line.lock().enter(issuer, taken);
        Self {
            line: line.clone(),
            issuer,
            number,
            end: follows.then(|| deadline_from_now(op_timeout)),
            gone: AtomicBool::new(false),
        }
    }

    /// Sends the put's DATA, queued by `queue`, in its turn. If that fails, the
    /// put keeps its place for its next attempt.
    pub(super) async fn send<Q: Queued>(
        &self,
        queue: impl FnOnce() -> PvaResult<Q>,
    ) -> PvaResult<()> {
        let mut queue = Some(queue);
        let first = self.poll_send(&mut Context::from_waker(Waker::noop()), 0, &mut queue);
        if let Poll::Ready(sent) = first {
            return sent;
        }
        // Boxed, as every put would carry the room for its timers and few wait.
        Box::pin(self.wait_and_send(queue)).await
    }

    async fn wait_and_send<Q: Queued>(
        &self,
        mut queue: Option<impl FnOnce() -> PvaResult<Q>>,
    ) -> PvaResult<()> {
        let Some(end) = self.end else {
            return poll_fn(|cx| self.poll_send(cx, 0, &mut queue)).await;
        };
        for limits in 0..3 {
            let left = end.saturating_duration_since(Instant::now());
            if limits > 0 && left.is_zero() {
                break;
            }
            let wait = if limits < 2 {
                LIMIT.min(left / 2)
            } else {
                left
            };
            let sent = poll_fn(|cx| self.poll_send(cx, limits, &mut queue));
            if let Ok(sent) = timeout(wait, sent).await {
                return sent;
            }
        }
        // Too late for an answer, while an older one may still have the time.
        Err(PvaError::Timeout)
    }

    fn poll_send<Q: Queued>(
        &self,
        cx: &mut Context<'_>,
        limits: u8,
        queue: &mut Option<impl FnOnce() -> PvaResult<Q>>,
    ) -> Poll<PvaResult<()>> {
        let number = self.number;
        // Under the lock, or a later put could go ahead of this DATA.
        let mut queue = || queue.take().expect("a put that went is not polled again")();
        let _old;
        let mut line = self.line.lock();
        let queued = if let Some(mut alone) = line.alone(self.issuer, number) {
            let queued = queue();
            if queued.is_ok() {
                alone.get_mut().writing = true;
                let alone = alone.remove();
                self.line.let_out(&mut line, self.issuer, alone);
            }
            queued
        } else {
            if !line.puts.contains_key(&number) {
                let why = "not sent, a later put to this PV went ahead";
                return Poll::Ready(Err(PvaError::Protocol(why.into())));
            }
            _old = line.stop_waiting(number);
            if let Some(older) = line.holder(number, limits) {
                line.set_ready(number, true);
                line.put(number).waits_for = Some(older);
                line.put(older).waiters.push((number, cx.waker().clone()));
                drop(line);
                return Poll::Pending;
            }
            let queued = queue();
            if queued.is_ok() {
                line.writing.push(Writing {
                    number,
                    passed: false,
                });
            }
            queued
        };
        drop(line);
        // No await from here to its drop: an older put waits for that alone.
        let mut going = Going {
            place: self,
            sent: false,
        };
        let sent = queued.and_then(Queued::finish);
        going.sent = sent.is_ok();
        Poll::Ready(sent)
    }
}

/// A put that has gone to be written. Its drop alone lets go those that wait
/// for it, and takes those it went ahead of out of the line if it was sent.
struct Going<'a> {
    place: &'a PutPlace,
    sent: bool,
}

impl Drop for Going<'_> {
    fn drop(&mut self) {
        let place = self.place;
        place.gone.store(self.sent, Ordering::Relaxed);
        if self.sent && place.line.end_out(place.number) {
            return;
        }
        let mut line = place.line.lock();
        let wake = line.written(place.issuer, place.number, self.sent);
        Line::wake(line, wake);
    }
}

impl Drop for PutPlace {
    fn drop(&mut self) {
        if *self.gone.get_mut() {
            return;
        }
        let mut line = self.line.lock();
        if line.alone(self.issuer, self.number).is_some() {
            line.take_alone(self.issuer);
        } else if line.puts.contains_key(&self.number) {
            let _own = line.stop_waiting(self.number);
            let waiters = line.remove(self.number);
            Line::wake(line, waiters);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::OnceCell;
    use std::pin::pin;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::mpsc;
    use std::task::Wake;

    use futures_util::FutureExt;

    use super::*;

    impl Queued for () {
        fn finish(self) -> PvaResult<()> {
            Ok(())
        }
    }

    type Sent = Mutex<Vec<u32>>;

    fn data(sent: &Sent, value: u32) -> impl FnOnce() -> PvaResult<()> + '_ {
        move || {
            sent.lock().push(value);
            Ok(())
        }
    }

    fn take_as(line: &Arc<PutLine>, taken: Taken) -> PutPlace {
        PutPlace::take(line, Duration::from_secs(60), taken)
    }

    fn take(line: &Arc<PutLine>) -> PutPlace {
        take_as(line, Taken::AtFirstPoll)
    }

    fn nobody_in(line: &PutLine) -> bool {
        let line = line.lock();
        let rows = line.issuers.is_empty() && line.calls.newest.is_none();
        let alone = line.alone.is_empty() && line.alone_call.is_none();
        rows && alone && line.puts.is_empty() && line.writing.is_empty()
    }

    fn on_a_thread<T: Send>(begin: impl FnOnce() -> T + Send) -> T {
        std::thread::scope(|s| s.spawn(begin).join().unwrap())
    }

    #[epics_macros_rs::epics_test]
    async fn a_put_waits_only_for_one_it_is_known_to_follow() {
        let ways = ["polled", "called"];
        let pairs = ways.iter().flat_map(|one| ways.map(|two| (*one, two)));
        for ((one, two), elsewhere) in pairs.flat_map(|pair| [(pair, false), (pair, true)]) {
            let what = format!("{one}, on another thread: {elsewhere}; then {two}");
            let (line, sent) = (Arc::default(), Sent::default());
            let begin = |way| {
                let taken = match way {
                    "polled" => Taken::AtFirstPoll,
                    _ => Taken::InCall,
                };
                take_as(&line, taken)
            };
            let first = if elsewhere {
                on_a_thread(|| begin(one))
            } else {
                begin(one)
            };
            let second = begin(two);
            let waits = match two {
                "polled" => !elsewhere,
                _ => !elsewhere || one != "polled",
            };

            let mut going = pin!(second.send(data(&sent, 2)));
            assert_eq!(going.as_mut().now_or_never().is_none(), waits, "{what}");
            let gone = first.send(data(&sent, 1)).now_or_never();
            assert!(matches!(gone, Some(Ok(()))), "{what}: {gone:?}");
            if waits {
                let gone = going.now_or_never();
                assert!(matches!(gone, Some(Ok(()))), "{what}: {gone:?}");
            }
            let order = if waits { [1, 2] } else { [2, 1] };
            assert_eq!(*sent.lock(), order, "{what}");
            assert!(nobody_in(&line), "{what}");
        }
    }

    #[test]
    fn a_name_keeps_its_line_as_long_as_somebody_holds_it() {
        let lines = Arc::<PutLines>::default();
        let line = lines.of("A");
        let place = take(&line);
        drop(line);
        let line = lines.of("A");
        assert!(Arc::ptr_eq(&line, &place.line));
        assert!(!Arc::ptr_eq(&line, &lines.of("B")));
        drop(place);
        assert!(Arc::ptr_eq(&line, &lines.of("A")));
        assert_eq!(lines.0.lock().len(), 1);
        drop(line);
        assert!(lines.0.lock().is_empty());
    }

    /// No runtime here, so it asks for no timer either.
    #[test]
    fn a_put_alone_goes_at_once() {
        let (line, sent) = (Arc::default(), Sent::default());
        for taken in [Taken::AtFirstPoll, Taken::InCall] {
            let gone = take_as(&line, taken).send(data(&sent, 1)).now_or_never();
            assert!(matches!(gone, Some(Ok(()))), "{gone:?}");
            assert!(nobody_in(&line));
        }
    }

    #[derive(Default)]
    struct Woken(AtomicUsize);

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_put_that_leaves_wakes_the_one_behind_it() {
        for goes in [true, false] {
            let (line, sent) = (Arc::default(), Sent::default());
            let (first, second) = (take(&line), take(&line));
            let woken = Arc::<Woken>::default();
            let waker = woken.clone().into();
            let mut going = pin!(second.send(data(&sent, 2)));
            assert!(
                going
                    .as_mut()
                    .poll(&mut Context::from_waker(&waker))
                    .is_pending()
            );
            assert_eq!(woken.0.load(Ordering::Relaxed), 0);
            if goes {
                assert!(first.send(data(&sent, 1)).now_or_never().is_some());
            } else {
                drop(first);
            }
            assert_eq!(woken.0.load(Ordering::Relaxed), 1, "sent: {goes}");
            assert!(going.now_or_never().is_some());
        }
    }

    /// The one that passes waits for the same put, and for no other.
    #[epics_macros_rs::epics_test]
    async fn a_passed_put_wakes_the_one_behind_it() {
        let (line, sent) = (Arc::default(), Sent::default());
        let stuck = take_as(&line, Taken::InCall);
        let other = on_a_thread(|| take_as(&line, Taken::InCall));
        let passes = take(&line);
        let woken = Arc::<Woken>::default();
        let waker = woken.clone().into();
        let mut going = Some(data(&sent, 2));
        let pending = other.poll_send(&mut Context::from_waker(&waker), 0, &mut going);
        assert!(pending.is_pending());
        let mut cx = Context::from_waker(Waker::noop());
        let sends = passes.poll_send(&mut cx, 1, &mut Some(data(&sent, 3)));
        assert!(matches!(sends, Poll::Ready(Ok(()))), "{sends:?}");
        assert_eq!(woken.0.load(Ordering::Relaxed), 1);
        let gone = other.poll_send(&mut cx, 0, &mut going);
        assert!(matches!(gone, Poll::Ready(Ok(()))), "{gone:?}");
        assert!(stuck.send(data(&sent, 1)).now_or_never().unwrap().is_err());
        assert_eq!(*sent.lock(), [3, 2]);
    }

    /// Its turn has come, and its task has not run yet.
    #[epics_macros_rs::epics_test]
    async fn a_woken_put_is_not_passed() {
        let (line, sent) = (Arc::default(), Sent::default());
        let [first, second, third] = [(); 3].map(|()| take(&line));
        let mut going = pin!(second.send(data(&sent, 2)));
        assert!(going.as_mut().now_or_never().is_none());
        assert!(first.send(data(&sent, 1)).now_or_never().is_some());
        let mut cx = Context::from_waker(Waker::noop());
        let mut last = Some(data(&sent, 3));
        assert!(third.poll_send(&mut cx, 1, &mut last).is_pending());
        let gone = going.now_or_never();
        assert!(matches!(gone, Some(Ok(()))), "{gone:?}");
        assert!(third.poll_send(&mut cx, 1, &mut last).is_ready());
        assert_eq!(*sent.lock(), [1, 2, 3]);
    }

    #[epics_macros_rs::epics_test]
    async fn a_put_that_could_not_be_sent_keeps_its_place() {
        let lost = || PvaError::Disconnected;
        let ways = [true, false].map(|queued| [(queued, "before"), (queued, "after")]);
        for (queued, begun) in ways.into_iter().flatten() {
            let what = format!("queued: {queued}, the second one begun {begun}");
            let (line, sent) = (Arc::default(), Sent::default());
            let first = take(&line);
            let before = (begun == "before").then(|| take(&line));
            let queue = || queued.then_some(Writes(|| Err(lost()))).ok_or_else(lost);
            let gone = first.send(queue).now_or_never();
            assert!(
                matches!(gone, Some(Err(PvaError::Disconnected))),
                "{what}: {gone:?}"
            );
            let second = before.unwrap_or_else(|| take(&line));
            let mut going = pin!(second.send(data(&sent, 2)));
            assert!(going.as_mut().now_or_never().is_none(), "{what}");
            assert!(first.send(data(&sent, 1)).now_or_never().is_some());
            assert!(going.now_or_never().is_some(), "{what}");
            assert_eq!(*sent.lock(), [1, 2], "{what}");
            assert!(nobody_in(&line), "{what}");
        }
    }

    /// The DATA of a put past its check is ahead of every later one's, whatever
    /// the later one's limits.
    #[epics_macros_rs::epics_test]
    async fn a_put_that_goes_is_not_passed() {
        let (line, sent) = (Arc::default(), Sent::default());
        let (first, second) = (take(&line), take(&line));
        let (passes, passed) = mpsc::channel();
        std::thread::scope(|s| {
            let gone = first.send(|| {
                s.spawn(|| {
                    let mut going = Some(data(&sent, 2));
                    let mut cx = Context::from_waker(Waker::noop());
                    passes.send(second.poll_send(&mut cx, 2, &mut going))
                });
                // not-a-wait: how long the other thread has to go wrong
                let passed = passed.recv_timeout(Duration::from_millis(50));
                assert!(passed.is_err(), "{passed:?}");
                data(&sent, 1)()
            });
            let gone = gone.now_or_never();
            assert!(matches!(gone, Some(Ok(()))), "{gone:?}");
        });
        assert!(matches!(passed.recv(), Ok(Poll::Ready(Ok(())))));
        assert_eq!(*sent.lock(), [1, 2]);
    }

    /// DATA whose write is what it says.
    struct Writes<W>(W);

    impl<W: FnOnce() -> PvaResult<()>> Queued for Writes<W> {
        fn finish(self) -> PvaResult<()> {
            (self.0)()
        }
    }

    /// The second one's DATA has its place behind the first one's before the
    /// write of either, and their circuit ends in the first one's.
    #[epics_macros_rs::epics_test]
    async fn puts_whose_write_failed_keep_their_places() {
        for begun in ["before the write", "in it"] {
            let (line, sent) = (Arc::default(), Sent::default());
            let (first, second) = (take(&line), OnceCell::new());
            let second = || second.get_or_init(|| take(&line));
            if begun == "before the write" {
                second();
            }
            let lost = || Ok(Writes(|| Err(PvaError::Disconnected)));
            let lost_both = || {
                let gone = second().send(lost).now_or_never();
                assert!(matches!(gone, Some(Err(PvaError::Disconnected))), "{begun}");
                Err(PvaError::Disconnected)
            };
            let gone = first.send(|| Ok(Writes(lost_both))).now_or_never();
            assert!(matches!(gone, Some(Err(PvaError::Disconnected))), "{begun}");

            let mut going = pin!(second().send(data(&sent, 2)));
            assert!(going.as_mut().now_or_never().is_none(), "{begun}");
            assert!(first.send(data(&sent, 1)).now_or_never().is_some());
            assert!(matches!(going.now_or_never(), Some(Ok(()))), "{begun}");
            assert_eq!(*sent.lock(), [1, 2], "{begun}");
        }
    }

    /// As on two circuits: the first one's ended in its write, and the second
    /// one went on the next.
    #[epics_macros_rs::epics_test]
    async fn a_put_whose_write_failed_is_not_sent_after_a_later_one() {
        let begun = ["before the write", "in it"];
        let cases = begun.map(|begun| [(begun, Taken::AtFirstPoll), (begun, Taken::InCall)]);
        for (begun, taken) in cases.into_iter().flatten() {
            let (line, sent) = (Arc::default(), Sent::default());
            let first = take_as(&line, taken);
            let second = || match taken {
                Taken::AtFirstPoll => take(&line),
                Taken::InCall => on_a_thread(|| take_as(&line, taken)),
            };
            let before = (begun == "before the write").then(second);
            let lost = || {
                let second = before.unwrap_or_else(second);
                let gone = second.send(data(&sent, 2)).now_or_never();
                assert!(matches!(gone, Some(Ok(()))), "{begun}: {gone:?}");
                Err(PvaError::Disconnected)
            };
            let gone = first.send(|| Ok(Writes(lost))).now_or_never();
            assert!(matches!(gone, Some(Err(PvaError::Disconnected))), "{begun}");
            let gone = first.send(data(&sent, 1)).now_or_never();
            assert!(gone.is_some_and(passed), "{begun}");
            assert_eq!(*sent.lock(), [2], "{begun}");
            assert!(nobody_in(&line), "{begun}");
        }
    }

    /// The second one went ahead of the first. The third, which does not follow
    /// the first, is sent in the second one's write.
    #[epics_macros_rs::epics_test]
    async fn a_put_passed_in_its_write_still_holds_an_older_one() {
        let ends = ["written", "failed"].map(|end| [(end, true), (end, false)]);
        for (end, calls_last) in ends.into_iter().flatten() {
            let what = format!("{end}, the last two are calls: {calls_last}");
            let (line, sent) = (Arc::default(), Sent::default());
            let called = || take_as(&line, Taken::InCall);
            let (first, (second, third)) = if calls_last {
                (take(&line), (called(), on_a_thread(called)))
            } else {
                (called(), on_a_thread(|| (called(), take(&line))))
            };
            let mut waits = pin!(first.send(data(&sent, 1)));
            let write = || {
                let gone = third.send(data(&sent, 3)).now_or_never();
                assert!(matches!(gone, Some(Ok(()))), "{what}: {gone:?}");
                let held = waits.as_mut().now_or_never();
                assert!(held.is_none(), "{what}: {held:?}");
                match end {
                    "written" => Ok(()),
                    _ => Err(PvaError::Disconnected),
                }
            };
            let queue = || {
                sent.lock().push(2);
                Ok(Writes(write))
            };
            let mut cx = Context::from_waker(Waker::noop());
            let gone = second.poll_send(&mut cx, 1, &mut Some(queue));
            let written = end == "written";
            assert_eq!(matches!(gone, Poll::Ready(Ok(()))), written, "{what}");
            let went = waits.now_or_never().expect("its turn");
            if written {
                assert!(passed(went), "{what}");
                assert_eq!(*sent.lock(), [2, 3], "{what}");
            } else {
                assert!(went.is_ok(), "{what}: {went:?}");
                assert_eq!(*sent.lock(), [2, 3, 1], "{what}");
                let again = second.send(data(&sent, 2)).now_or_never();
                assert!(again.is_some_and(passed), "{what}");
            }
            assert!(nobody_in(&line), "{what}");
        }
    }

    fn passed(sent: PvaResult<()>) -> bool {
        matches!(sent, Err(PvaError::Protocol(why)) if why.starts_with("not sent, a later put"))
    }

    /// The thread that runs both is held until the newer one's limits are over.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_put_that_is_not_sent_strikes_out_no_older_one() {
        for what in ["late", "not polled again", "not queued", "not written"] {
            let (line, sent) = (Arc::default(), Sent::default());
            let older = take(&line);
            let op_timeout = Duration::from_millis(if what == "late" { 500 } else { 1_000 });
            let newer = PutPlace::take(&line, op_timeout, Taken::AtFirstPoll);
            let mut waiting = pin!(async {
                let queue = || match what {
                    "not queued" => Err(PvaError::Disconnected),
                    "late" | "not polled again" => panic!("{what}: queued"),
                    _ => Ok(Writes(|| {
                        let held_back = older.send(data(&sent, 1)).now_or_never();
                        assert!(held_back.is_none(), "{held_back:?}");
                        Err(PvaError::Disconnected)
                    })),
                };
                newer.send(queue).await
            });
            assert!(waiting.as_mut().now_or_never().is_none(), "{what}");
            tokio::time::advance(Duration::from_millis(600)).await;
            if what != "not polled again" {
                let end = waiting.as_mut().now_or_never();
                let as_due = match &end {
                    Some(Err(PvaError::Timeout)) => what == "late",
                    Some(Err(PvaError::Disconnected)) => what != "late",
                    _ => false,
                };
                assert!(as_due, "{what}: {end:?}");
            }
            let went = older.send(data(&sent, 1)).now_or_never();
            assert!(matches!(went, Some(Ok(()))), "{what}: {went:?}");
            assert_eq!(*sent.lock(), [1], "{what}");
        }
    }

    /// The third goes past the second and is not sent, while the first is
    /// written or while the second is, which then is not sent either.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_row_of_puts_that_were_not_sent_strikes_out_none() {
        for written in [1, 2] {
            let (line, sent) = (Arc::default(), Sent::default());
            let [first, second, third] = [(); 3].map(|()| take(&line));
            let lost = || Ok(Writes(|| Err(PvaError::Disconnected)));
            let mut past = Box::pin(third.send(lost));
            assert!(past.as_mut().now_or_never().is_none());
            tokio::time::advance(LIMIT).await;
            let mut past = || {
                let end = past.as_mut().now_or_never();
                assert!(matches!(end, Some(Err(PvaError::Disconnected))), "{end:?}");
            };
            if written == 1 {
                let write = || {
                    past();
                    sent.lock().push(1);
                    Ok(())
                };
                first.send(|| Ok(Writes(write))).await.unwrap();
            } else {
                let write = || {
                    past();
                    Err(PvaError::Disconnected)
                };
                let end = second.send(|| Ok(Writes(write))).await;
                assert!(matches!(end, Err(PvaError::Disconnected)), "{end:?}");
                let went = first.send(data(&sent, 1)).now_or_never();
                assert!(matches!(went, Some(Ok(()))), "{went:?}");
            }
            let went = second.send(data(&sent, 2)).now_or_never();
            assert!(matches!(went, Some(Ok(()))), "{went:?}");
            let went = third.send(data(&sent, 3)).now_or_never();
            assert!(matches!(went, Some(Ok(()))), "{went:?}");
            assert_eq!(*sent.lock(), [1, 2, 3]);
        }
    }

    /// The older one is ready while the newer one is written, whose limit was
    /// over.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn an_older_put_goes_by_the_outcome_of_the_write_ahead_of_it() {
        for write in ["written", "failed", "panicked"] {
            let (line, sent) = (Arc::default(), Sent::default());
            let (older, newer) = (take(&line), take(&line));
            let mut going = Box::pin(older.send(data(&sent, 1)));
            let end = newer.send(|| {
                Ok(Writes(|| {
                    assert!(going.as_mut().now_or_never().is_none());
                    match write {
                        "written" => sent.lock().push(2),
                        "failed" => return Err(PvaError::Disconnected),
                        _ => panic!("as the test wants it"),
                    }
                    Ok(())
                }))
            });
            let end = std::panic::AssertUnwindSafe(end).catch_unwind().await;
            assert_eq!(end.is_err(), write == "panicked");
            let written = write == "written";
            assert_eq!(matches!(end, Ok(Ok(()))), written, "{write}");
            let end = going.now_or_never().expect("its turn");
            assert_eq!(passed(end), written, "{write}");
            assert_eq!(*sent.lock(), if written { [2] } else { [1] });
        }
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_put_passes_the_one_it_waits_for() {
        for (op_timeout, limit) in [(60_000, 1_000), (1_000, 500)] {
            let op_timeout = Duration::from_millis(op_timeout);
            let (line, sent) = (Arc::default(), Sent::default());
            let other = on_a_thread(|| take(&line));
            let places = [(); 3].map(|()| PutPlace::take(&line, op_timeout, Taken::AtFirstPoll));
            let [stuck, second, third] = places;
            let begun = Instant::now();
            second.send(data(&sent, 2)).await.unwrap();
            assert_eq!(begun.elapsed(), Duration::from_millis(limit));
            third.send(data(&sent, 3)).await.unwrap();
            other.send(data(&sent, 9)).await.unwrap();
            for _attempt in 0..2 {
                assert!(passed(stuck.send(data(&sent, 1)).await));
            }
            assert_eq!(begun.elapsed(), Duration::from_millis(limit));
            assert_eq!(*sent.lock(), [2, 3, 9]);
        }
    }

    /// Both waited for the same one, and both limits are over.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_ready_put_is_not_passed() {
        let (line, sent) = (Arc::default(), Sent::default());
        let [stuck, second, third] = [(); 3].map(|()| take(&line));
        let mut second = pin!(second.send(data(&sent, 2)));
        let mut third = pin!(third.send(data(&sent, 3)));
        assert!(second.as_mut().now_or_never().is_none());
        assert!(third.as_mut().now_or_never().is_none());
        tokio::time::advance(LIMIT).await;
        assert!(third.as_mut().now_or_never().is_none());
        assert!(matches!(second.now_or_never(), Some(Ok(()))));
        assert!(matches!(third.now_or_never(), Some(Ok(()))));
        assert!(passed(stuck.send(data(&sent, 1)).await));
        assert_eq!(*sent.lock(), [2, 3]);
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_ready_put_is_not_passed_behind_one_with_no_data() {
        let (line, sent) = (Arc::default(), Sent::default());
        let [stuck, second, third, fourth] = [(); 4].map(|()| take(&line));
        let mut second = pin!(second.send(data(&sent, 2)));
        let mut fourth = pin!(fourth.send(data(&sent, 4)));
        assert!(second.as_mut().now_or_never().is_none());
        assert!(fourth.as_mut().now_or_never().is_none());
        tokio::time::advance(LIMIT).await;
        assert!(fourth.as_mut().now_or_never().is_none());
        assert!(matches!(second.now_or_never(), Some(Ok(()))));
        assert!(matches!(fourth.now_or_never(), Some(Ok(()))));
        for passed_by in [stuck, third] {
            assert!(passed(passed_by.send(data(&sent, 1)).await));
        }
        assert_eq!(*sent.lock(), [2, 4]);
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn a_ready_put_nobody_polls_is_passed_after_a_second_one() {
        let (line, sent) = (Arc::default(), Sent::default());
        let [stuck, second, third] = [(); 3].map(|()| take(&line));
        let mut second = pin!(second.send(data(&sent, 2)));
        assert!(second.as_mut().now_or_never().is_none());
        let begun = Instant::now();
        third.send(data(&sent, 3)).await.unwrap();
        assert_eq!(begun.elapsed(), 2 * LIMIT);
        assert!(passed(second.await));
        assert!(passed(stuck.send(data(&sent, 1)).await));
        assert_eq!(*sent.lock(), [3]);
    }
}
