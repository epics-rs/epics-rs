//! What [`super`]'s channels share: the messages not taken yet, the waiting
//! receiver and the end, in one atomic word. All of the channels' unsafe code
//! is here.

use std::marker::PhantomData;
use std::ops::{Deref, DerefMut};
use std::panic::{RefUnwindSafe, UnwindSafe};
use std::ptr::{slice_from_raw_parts_mut, with_exposed_provenance_mut};
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::task::Waker;

use super::error::TryRecvError;

/// On the address of a [`Node`]: it holds the waiting receiver.
const WAITS: usize = 1;
/// On the word: no message comes any more.
const CLOSED: usize = 2;

/// So many nodes a list has of its own at most, for 16 messages and the taker's
/// next wait; one bit of [`List::unused`] each.
pub(super) const OWN: usize = 16 + 1;

/// [`List::newest`] is one of these:
///
/// - 0: no message, and nobody waits;
/// - the address of a node that holds the newest message; its `next` leads to
///   the older ones, the oldest ends with 0;
/// - the address of a node `| WAITS`, which holds the waker of the receiver. No
///   message is there, and the node's `next` is 0;
/// - 0 or the newest message, `| CLOSED`: as above, for good. A closed word
///   never becomes open, never holds a waker and takes no message.
///
/// A step is one compare-and-swap, so a thread that is stopped anywhere has
/// done its step or has not begun it, and nobody waits for it.
///
/// Who owns a node: the one who made it, or took its bit out of `unused`, until
/// his compare-and-swap put it into the word; then the word, with all that its
/// `next` leads to; then the one whose compare-and-swap took it out, until he
/// frees it or gives its bit back. A push that finds a message there leaves it
/// in the word, under its own. Only an owner reads or writes a node, with one
/// exception: only the [`Taker`] takes messages, so while it is borrowed the
/// messages in the word stay, unchanged, and it may look at them.
///
/// The word and `next` are addresses and not pointers, because a push may find
/// the address it has read in the word again after that node was freed: then a
/// later node is there, and to link to that one is right. A pointer read before
/// would still be one to the freed node.
///
/// The word is changed by compare-and-swap only, by each with `Release` at
/// least. So one that takes a list out with `Acquire` sees what each of its
/// pushes wrote, not only the last one's. `unused` is changed likewise, so one
/// that takes a bit out with `Acquire` sees the node as it was left. And one that
/// is told the end reads it with `Acquire`: it sees what the other side did before.
///
/// With `()` in place of the [`CacheLine`] a list is a third as large, for one
/// that is seldom used.
pub(super) struct List<T, B, A = CacheLine> {
    newest: Apart<AtomicUsize, A>,
    /// Which of the list's own nodes nobody has; each of them holds nothing.
    /// While all are in use, each further message has one that is allocated for
    /// it and freed after it.
    unused: Apart<AtomicU32, A>,
    /// The address of the first of the list's own nodes.
    own: usize,
    own_nodes: usize,
    /// What else the ends share.
    pub(super) beside: B,
    /// Messages go from thread to thread, and nobody but their owner sees one.
    _messages: PhantomData<Mutex<T>>,
}

/// As much as a CPU hands from one core to another at once.
#[cfg_attr(target_pointer_width = "64", repr(align(128)))]
#[cfg_attr(not(target_pointer_width = "64"), repr(align(32)))]
pub(super) struct CacheLine;

/// Changed by one thread while others change its neighbours, so it has each `A`
/// it is in for itself.
pub(super) struct Apart<T, A = CacheLine> {
    word: T,
    _begins: [A; 0],
}

impl<T, A> Apart<T, A> {
    pub(super) fn new(word: T) -> Self {
        Self { word, _begins: [] }
    }
}

impl<T, A> Deref for Apart<T, A> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.word
    }
}

struct Node<T> {
    next: usize,
    holds: Holds<T>,
}

enum Holds<T> {
    Nothing,
    Message(T),
    Receiver(Waker),
}

impl<T> Node<T> {
    /// The node at an address of a [`Mine`], with or without a tag.
    fn at(word: usize) -> *mut Self {
        with_exposed_provenance_mut(word & !(WAITS | CLOSED))
    }

    fn unused() -> Self {
        Self {
            next: 0,
            holds: Holds::Nothing,
        }
    }
}

/// The address of a node that its holder owns; made by [`List::node`] and by
/// who takes a node out of the word. [`List::keep`] ends it.
#[must_use]
struct Mine<T>(usize, PhantomData<Box<Node<T>>>);

impl<T> Mine<T> {
    /// # Safety
    ///
    /// `word` leads to a node, which is the caller's alone.
    unsafe fn new(word: usize) -> Self {
        Self(word & !(WAITS | CLOSED), PhantomData)
    }
}

impl<T> Deref for Mine<T> {
    type Target = Node<T>;

    fn deref(&self) -> &Node<T> {
        // SAFETY: a node, and nobody else reads or writes it.
        unsafe { &*Node::at(self.0) }
    }
}

impl<T> DerefMut for Mine<T> {
    fn deref_mut(&mut self) -> &mut Node<T> {
        // SAFETY: a node, and nobody else reads or writes it.
        unsafe { &mut *Node::at(self.0) }
    }
}

impl<T, B, A> List<T, B, A> {
    /// The waiting receiver is returned, to be woken. The message comes back if
    /// the list is closed.
    pub(super) fn push(&self, message: T) -> Result<Option<Waker>, T> {
        let mut node = self.node();
        node.holds = Holds::Message(message);
        let mut word = self.newest.load(Ordering::Acquire);
        while word & CLOSED == 0 {
            let waits = word & WAITS != 0;
            node.next = if waits { 0 } else { word };
            match self.put(word, node, 0) {
                // SAFETY: the word held the receiver, and `put` took it out.
                Ok(()) => return Ok(waits.then(|| unsafe { self.receiver_in(word) })),
                Err(back) => (word, node) = back,
            }
        }
        match self.empty(node) {
            Holds::Message(message) => Err(message),
            _ => unreachable!("the message was put there above"),
        }
    }

    /// Lets no message come any more. The waiting receiver is returned, to be
    /// woken or dropped.
    pub(super) fn close(&self) -> Option<Waker> {
        let mut word = self.newest.load(Ordering::Relaxed);
        loop {
            let waits = word & WAITS != 0;
            let left = if waits { 0 } else { word };
            match self.swap(word, left | CLOSED) {
                // SAFETY: the word held the receiver, and the swap took it out.
                Ok(()) => return waits.then(|| unsafe { self.receiver_in(word) }),
                Err(now) => word = now,
            }
        }
    }

    pub(super) fn is_closed(&self) -> bool {
        self.newest.load(Ordering::Acquire) & CLOSED != 0
    }

    #[cfg(test)]
    pub(super) fn is_waited_for(&self) -> bool {
        self.newest.load(Ordering::Acquire) & WAITS != 0
    }

    fn swap(&self, word: usize, to: usize) -> Result<(), usize> {
        self.newest
            .compare_exchange_weak(word, to, Ordering::AcqRel, Ordering::Acquire)
            .map(drop)
    }

    /// Puts `node` with `tag` in the place of `word`. If that is not the word
    /// any more, the node comes back with the word of now.
    fn put(&self, word: usize, node: Mine<T>, tag: usize) -> Result<(), (usize, Mine<T>)> {
        self.swap(word, node.0 | tag).map_err(|now| (now, node))
    }

    /// # Safety
    ///
    /// The caller has taken `word`, a node `| WAITS`, out of the list.
    unsafe fn receiver_in(&self, word: usize) -> Waker {
        // SAFETY: the caller's alone.
        match self.empty(unsafe { Mine::new(word) }) {
            Holds::Receiver(waker) => waker,
            _ => unreachable!("a word that says so holds the receiver"),
        }
    }

    /// For the [`Taker`]: all messages, one at least, turned round. They are the
    /// caller's; the oldest is returned.
    fn take_all(&self, count: &mut Count) -> Result<usize, TryRecvError> {
        let mut word = self.newest.load(Ordering::Acquire);
        loop {
            match word {
                CLOSED => return Err(TryRecvError::Disconnected),
                0 => return Err(TryRecvError::Empty),
                _ if word & WAITS != 0 => return Err(TryRecvError::Empty),
                _ => match self.swap(word, word & CLOSED) {
                    Ok(()) => break,
                    Err(now) => word = now,
                },
            }
        }
        *count.newest.get_mut() = 0;
        let mut node = word & !CLOSED;
        let mut oldest = 0;
        while node != 0 {
            // SAFETY: the swap took it out, with all that its `next` leads to.
            let next = unsafe { &mut (*Node::<T>::at(node)).next };
            let older = std::mem::replace(next, oldest);
            oldest = node;
            node = older;
            count.taken += 1;
        }
        Ok(oldest)
    }

    /// One that holds nothing.
    fn node(&self) -> Mine<T> {
        let mut unused = self.unused.load(Ordering::Relaxed);
        while unused != 0 {
            let others = unused & (unused - 1);
            match self.unused.compare_exchange_weak(
                unused,
                others,
                Ordering::Acquire,
                Ordering::Relaxed,
            ) {
                Ok(_) => {
                    let before = unused.trailing_zeros() as usize;
                    let node = self.own + before * size_of::<Node<T>>();
                    // SAFETY: one of the list's own, and the swap took it.
                    return unsafe { Mine::new(node) };
                }
                Err(now) => unused = now,
            }
        }
        let node = Box::into_raw(Box::new(Node::<T>::unused()));
        // SAFETY: just made.
        unsafe { Mine::new(node.expose_provenance()) }
    }

    /// What `node` holds; the node itself is given back.
    fn empty(&self, mut node: Mine<T>) -> Holds<T> {
        let holds = std::mem::replace(&mut node.holds, Holds::Nothing);
        self.keep(node);
        holds
    }

    /// For a node that holds nothing.
    fn keep(&self, node: Mine<T>) {
        let before = node.0.wrapping_sub(self.own) / size_of::<Node<T>>();
        if before < self.own_nodes {
            self.unused.fetch_or(1 << before, Ordering::Release);
        } else {
            // SAFETY: none of the list's own, so `node` had it from a `Box`.
            drop(unsafe { Box::from_raw(Node::<T>::at(node.0)) });
        }
    }
}

impl<T, B, A> Drop for List<T, B, A> {
    /// The [`Taker`] has emptied the list, and closed it, as it went.
    fn drop(&mut self) {
        let own = slice_from_raw_parts_mut(Node::<T>::at(self.own), self.own_nodes);
        // SAFETY: `list` had them from a `Box`, and nobody else is left.
        drop(unsafe { Box::from_raw(own) });
    }
}

/// Two wakers with one address wake the same task, as long as one of them is
/// there.
pub(super) fn address(waker: &Waker) -> (usize, usize) {
    let vtable = std::ptr::from_ref(waker.vtable());
    (waker.data().addr(), vtable.addr())
}

/// Of a [`Taker`]'s messages, so that none is counted twice.
#[derive(Default)]
struct Count {
    /// Those that `oldest` leads to.
    taken: usize,
    /// The newest one in the list when it was last asked, or 0; only newer ones
    /// can have come since. [`COUNTING`] while a thread has it and `in_list` for
    /// itself: a shared taker counts too.
    newest: AtomicUsize,
    /// Those in the list up to `newest`, if that is one.
    in_list: AtomicUsize,
}

/// No node's address.
const COUNTING: usize = 1;

/// The one that takes the messages of a [`List`], and waits for them.
pub(super) struct Taker<T, B, A = CacheLine> {
    list: Arc<List<T, B, A>>,
    /// The oldest of the messages taken out of the list and not handed out yet,
    /// or 0; `next` leads to the newer ones. This one owns them.
    oldest: usize,
    count: Count,
    /// The last node used up, for the next wait.
    used: Option<Mine<T>>,
    /// Of the waker that this one has put into the list: while the list holds
    /// it, no other waker can have its address.
    waits: Option<(usize, usize)>,
}

// SAFETY: a shared one counts messages and hands none out, not by reference
// either, so it asks of them only what sending them does.
unsafe impl<T: Send, B: Send + Sync, A: Send + Sync> Sync for Taker<T, B, A> {}

/// A panic can only come from a message's or a waker's own code, and none of it
/// runs while a node is in between two owners.
impl<T, B: RefUnwindSafe, A> UnwindSafe for Taker<T, B, A> {}
impl<T, B: RefUnwindSafe, A> RefUnwindSafe for Taker<T, B, A> {}

type Ends<T, B, A> = (Arc<List<T, B, A>>, Taker<T, B, A>);

/// An empty list with `own` nodes, 1 to [`OWN`], and the only taker of it.
pub(super) fn list<T, B, A>(beside: B, own: usize) -> Ends<T, B, A> {
    const { assert!(align_of::<Node<T>>() > WAITS | CLOSED && OWN <= u32::BITS as usize) };
    let nodes: Box<[Node<T>]> = (0..own).map(|_| Node::unused()).collect();
    let list = Arc::new(List {
        newest: Apart::new(AtomicUsize::new(0)),
        unused: Apart::new(AtomicU32::new(u32::MAX >> (u32::BITS as usize - own))),
        own_nodes: own,
        own: Box::into_raw(nodes).cast::<Node<T>>().expose_provenance(),
        beside,
        _messages: PhantomData,
    });
    let taker = Taker {
        list: Arc::clone(&list),
        oldest: 0,
        count: Count::default(),
        used: None,
        waits: None,
    };
    (list, taker)
}

impl<T, B, A> Taker<T, B, A> {
    pub(super) fn list(&self) -> &List<T, B, A> {
        &self.list
    }

    /// The oldest message.
    pub(super) fn next(&mut self) -> Result<T, TryRecvError> {
        if self.oldest == 0 {
            self.oldest = self.list.take_all(&mut self.count)?;
        }
        self.count.taken -= 1;
        // SAFETY: this one's alone, and `oldest` leads to the one after it from
        // the next line on.
        let mut node = unsafe { Mine::<T>::new(self.oldest) };
        self.oldest = node.next;
        let message = match self.used {
            Some(_) => self.list.empty(node),
            None => {
                let message = std::mem::replace(&mut node.holds, Holds::Nothing);
                self.used = Some(node);
                message
            }
        };
        match message {
            Holds::Message(message) => Ok(message),
            _ => unreachable!("only a push links nodes"),
        }
    }

    /// The message that `is` the one gives its place to `by`, or leaves it.
    pub(super) fn replace(&mut self, is: impl Fn(&T) -> bool, by: &mut Option<T>) -> Option<T> {
        let mut link = &raw mut self.oldest;
        loop {
            // SAFETY: `oldest`, or the `next` of a node that it leads to; both
            // are this one's alone, and nothing else borrows them here.
            let link_to = unsafe { &mut *link };
            if *link_to == 0 {
                *link_to = self.list.take_all(&mut self.count).ok()?;
            }
            // SAFETY: as above, and `next` is not 0.
            let mut node = unsafe { Mine::<T>::new(*link_to) };
            if let Holds::Message(message) = &mut node.holds
                && is(message)
            {
                if let Some(by) = by.take() {
                    return Some(std::mem::replace(message, by));
                }
                *link_to = node.next;
                self.count.taken -= 1;
                match self.list.empty(node) {
                    Holds::Message(message) => return Some(message),
                    _ => unreachable!("seen above"),
                }
            }
            link = &raw mut node.next;
        }
    }

    /// Whether `waker` is woken by the next message or the end; if not, one of
    /// them is there.
    pub(super) fn wait(&mut self, waker: &Waker) -> bool {
        if self.oldest != 0 {
            return false;
        }
        let address = Some(address(waker));
        let mut word = self.list.newest.load(Ordering::Acquire);
        if word & WAITS != 0 && self.waits == address {
            return true;
        }
        let waker = Holds::Receiver(waker.clone());
        let mut node = self.used.take().unwrap_or_else(|| self.list.node());
        node.next = 0;
        node.holds = waker;
        while word == 0 || word & WAITS != 0 {
            match self.list.put(word, node, WAITS) {
                Ok(()) => {
                    self.waits = address;
                    if word != 0 {
                        // SAFETY: it held this one's former waker, and `put`
                        // took it out.
                        drop(unsafe { self.list.receiver_in(word) });
                    }
                    return true;
                }
                Err(back) => (word, node) = back,
            }
        }
        drop(self.list.empty(node));
        false
    }

    pub(super) fn is_empty(&self) -> bool {
        let word = self.list.newest.load(Ordering::Acquire);
        self.oldest == 0 && (word & WAITS != 0 || word & !CLOSED == 0)
    }

    /// Each message there when the word is read. Looks at those that came since
    /// it was last asked.
    pub(super) fn len(&self) -> usize {
        // Before the word: another one's count may be newer than a word read
        // earlier, and what it counted not be in there.
        let counted = self.count.newest.swap(COUNTING, Ordering::Acquire);
        let word = self.list.newest.load(Ordering::Acquire);
        let newest = if word & WAITS != 0 { 0 } else { word & !CLOSED };
        let (mut in_list, until) = match counted {
            // Nobody waits for another one that counts.
            0 | COUNTING => (0, 0),
            _ => (self.count.in_list.load(Ordering::Relaxed), counted),
        };
        let mut node = newest;
        while node != until {
            in_list += 1;
            // SAFETY: in the list, where it stays while `self` is borrowed;
            // `until` is there too, or 0.
            node = unsafe { (*Node::<T>::at(node)).next };
        }
        if counted != COUNTING {
            self.count.in_list.store(in_list, Ordering::Relaxed);
            self.count.newest.store(newest, Ordering::Release);
        }
        self.count.taken + in_list
    }
}

impl<T, B, A> Drop for Taker<T, B, A> {
    /// Closes the list and drops its messages one by one; the others go too
    /// when one of them panics.
    fn drop(&mut self) {
        struct Rest<'a, T, B, A>(&'a mut Taker<T, B, A>);
        impl<T, B, A> Drop for Rest<'_, T, B, A> {
            fn drop(&mut self) {
                while let Ok(message) = self.0.next() {
                    drop(message);
                }
                if let Some(used) = self.0.used.take() {
                    self.0.list.keep(used);
                }
            }
        }
        let receiver = self.list.close();
        let rest = Rest(self);
        drop(receiver);
        while let Ok(message) = rest.0.next() {
            drop(message);
        }
    }
}

/// Without a runtime or a lock of ours, so that miri and the sanitizers can
/// run them.
#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::atomic::AtomicUsize;
    use std::task::Wake;
    use std::thread;

    use super::*;

    /// Counts its wakes, and lets the thread that made it go on.
    struct Woken(AtomicUsize, thread::Thread);

    impl Woken {
        fn new() -> (Arc<Self>, Waker) {
            let woken = Arc::new(Self(AtomicUsize::new(0), thread::current()));
            (Arc::clone(&woken), Waker::from(woken))
        }

        fn times(&self) -> usize {
            self.0.load(Ordering::Relaxed)
        }
    }

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
            self.1.unpark();
        }
    }

    fn list<T>() -> (Arc<List<T, ()>>, Taker<T, ()>) {
        super::list((), 2)
    }

    fn send<T, B>(list: &List<T, B>, message: T) -> Result<(), T> {
        list.push(message)?.into_iter().for_each(Waker::wake);
        Ok(())
    }

    /// The next message, for which this thread waits; `None` at the end.
    fn receive<T, B>(taker: &mut Taker<T, B>, waker: &Waker) -> Option<T> {
        loop {
            match taker.next() {
                Ok(message) => return Some(message),
                Err(TryRecvError::Disconnected) => return None,
                Err(TryRecvError::Empty) if taker.wait(waker) => thread::park(),
                Err(TryRecvError::Empty) => {}
            }
        }
    }

    const SENDERS: usize = 3;
    const EACH: usize = if cfg!(miri) { 8 } else { 20_000 };

    /// Counts its own drops, at its number.
    struct Counted<'a>(&'a [AtomicUsize], usize);

    impl Drop for Counted<'_> {
        fn drop(&mut self) {
            self.0[self.1].fetch_add(1, Ordering::Relaxed);
        }
    }

    /// `SENDERS` threads send [`EACH`] messages each, while `take` has the
    /// taker; returns how many were refused.
    fn sent_while(take: impl FnOnce(Taker<Counted<'_>, ()>) + Send) -> usize {
        let drops: Vec<_> = (0..SENDERS * EACH).map(|_| AtomicUsize::new(0)).collect();
        let (list, taker) = list();
        let refused = AtomicUsize::new(0);
        thread::scope(|s| {
            for sender in 0..SENDERS {
                let (list, drops, refused) = (Arc::clone(&list), &drops[..], &refused);
                s.spawn(move || {
                    for n in 0..EACH {
                        if send(&list, Counted(drops, sender * EACH + n)).is_err() {
                            refused.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                });
            }
            s.spawn(|| take(taker));
        });
        let dropped = drops.iter().map(|times| times.load(Ordering::Relaxed));
        assert!(dropped.eq(std::iter::repeat_n(1, SENDERS * EACH)));
        refused.into_inner()
    }

    #[test]
    fn a_waiting_taker_gets_each_message_once_and_in_its_senders_order() {
        let refused = sent_while(|mut taker| {
            let (_, waker) = Woken::new();
            let mut last = [None; SENDERS];
            for _ in 0..SENDERS * EACH {
                let Counted(_, n) = *receive(&mut taker, &waker).as_ref().unwrap();
                assert!(last[n / EACH].replace(n) < Some(n));
            }
            assert!(taker.next().is_err());
        });
        assert_eq!(refused, 0);
    }

    #[test]
    fn a_taker_that_goes_drops_each_message_it_has_not_handed_out() {
        for takes in [0, 1, EACH] {
            sent_while(|mut taker| {
                let (_, waker) = Woken::new();
                (0..takes).for_each(|_| drop(receive(&mut taker, &waker)));
                assert!(taker.wait(&waker) || !taker.is_empty());
            });
        }
    }

    #[test]
    fn the_end_wakes_a_taker_that_begins_to_wait() {
        for _ in 0..if cfg!(miri) { 4 } else { 2_000 } {
            let (list, mut taker) = list();
            thread::scope(|s| {
                s.spawn(|| {
                    send(&list, 1).unwrap();
                    list.close().into_iter().for_each(Waker::wake);
                });
                let (_, waker) = Woken::new();
                assert_eq!(receive(&mut taker, &waker), Some(1));
                assert_eq!(receive(&mut taker, &waker), None);
            });
        }
    }

    #[test]
    fn a_waker_replaced_while_a_message_comes_is_woken_or_finds_it() {
        for _ in 0..if cfg!(miri) { 4 } else { 2_000 } {
            let (list, mut taker) = list();
            thread::scope(|s| {
                let ((first, a), (second, b)) = (Woken::new(), Woken::new());
                assert!(taker.wait(&a));
                s.spawn(|| send(&list, 1).unwrap());
                let waits = taker.wait(&b);
                assert_eq!(receive(&mut taker, &b), Some(1));
                assert!(first.times() + second.times() <= 1);
                assert!(waits || second.times() == 0);
            });
        }
    }

    #[test]
    fn only_the_last_waker_is_kept_until_it_is_woken() {
        let (list, mut taker) = list();
        let ((first, a), (second, b)) = (Woken::new(), Woken::new());
        assert!(taker.wait(&a) && taker.wait(&a));
        assert_eq!(Arc::strong_count(&first), 3, "one is in the list");
        assert!(taker.wait(&b));
        assert_eq!(Arc::strong_count(&first), 2);
        assert!((taker.is_empty(), taker.len()) == (true, 0));
        send(&list, 1).unwrap();
        send(&list, 2).unwrap();
        assert_eq!((first.times(), second.times()), (0, 1));
        assert_eq!(Arc::strong_count(&second), 2);
        assert!(!taker.wait(&a), "a message is there");
        assert_eq!(taker.next(), Ok(1));
        assert!(!taker.wait(&a), "another one is");
        send(&list, 3).unwrap();
        assert_eq!((taker.len(), taker.is_empty()), (2, false));
        assert_eq!((taker.next(), taker.next()), (Ok(2), Ok(3)));
        assert!(taker.wait(&a));
        drop(taker);
        assert_eq!((first.times(), Arc::strong_count(&first)), (0, 2));
        assert_eq!(list.push(4).err(), Some(4));
    }

    #[test]
    fn a_message_is_replaced_or_taken_wherever_it_is() {
        for at in 1..=6 {
            for by in [Some(9), None] {
                let (list, mut taker) = list();
                (0..=3).for_each(|n| send(&list, n).unwrap());
                assert_eq!(taker.next(), Ok(0));
                (4..=5).for_each(|n| send(&list, n).unwrap());
                let (there, mut put) = (at <= 5, by);
                let former = taker.replace(|n| *n == at, &mut put);
                assert_eq!((former, put), (there.then_some(at), by.filter(|_| !there)));
                send(&list, 7).unwrap();
                let left = (1..=5).filter_map(|n| if n == at { by } else { Some(n) });
                left.chain([7])
                    .for_each(|n| assert_eq!(taker.next(), Ok(n)));
                assert_eq!(taker.replace(|_| true, &mut None), None);
            }
        }
    }

    #[test]
    fn a_closed_list_gives_what_it_took_before() {
        let (list, mut taker) = list();
        send(&list, 1).unwrap();
        assert!(list.close().is_none());
        assert_eq!((send(&list, 2), list.is_closed()), (Err(2), true));
        assert_eq!((taker.len(), taker.is_empty()), (1, false));
        let (_, waker) = Woken::new();
        assert!(!taker.wait(&waker));
        assert_eq!(taker.next(), Ok(1));
        assert!(!taker.wait(&waker), "the end is there");
        assert_eq!(taker.next(), Err(TryRecvError::Disconnected));
        assert!(taker.is_empty());
    }

    /// Two threads ask while a third sends, so one's count is there for the other.
    #[test]
    fn a_shared_taker_counts_for_each_of_its_threads() {
        let messages = if cfg!(miri) { 100 } else { 100_000 };
        let (list, taker) = list();
        thread::scope(|scope| {
            for _ in 0..2 {
                scope.spawn(|| {
                    let mut last = 0;
                    while last < messages {
                        let now = taker.len();
                        assert!((last..=messages).contains(&now), "{now} after {last}");
                        last = now;
                        thread::yield_now();
                    }
                });
            }
            (0..messages).for_each(|n| send(&list, n).unwrap());
        });
        assert_eq!(taker.len(), messages);
    }

    /// Counted now and then, beside a queue that is dealt with likewise.
    #[test]
    fn a_taker_counts_what_it_would_give() {
        let mut random = 1_u32;
        let mut below = |end: u32| {
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            random % end
        };
        for _ in 0..if cfg!(miri) { 4 } else { 500 } {
            let ((list, mut taker), mut there) = (list(), VecDeque::new());
            let (_, waker) = Woken::new();
            for n in 0..200 {
                match below(8) {
                    // It grows, then it shrinks.
                    0..=3 if n < 100 => {
                        send(&list, n).unwrap();
                        there.push_back(n);
                    }
                    0..=4 => assert_eq!(taker.next().ok(), there.pop_front()),
                    5 => {
                        let (which, by) = (below(n + 1), (below(2) == 0).then_some(n));
                        let at = there.iter().position(|&m| m == which);
                        let former = taker.replace(|&m| m == which, &mut by.clone());
                        assert_eq!(former, at.map(|_| which));
                        match (at, by) {
                            (Some(at), Some(by)) => there[at] = by,
                            (Some(at), None) => drop(there.remove(at)),
                            (None, _) => {}
                        }
                    }
                    6 => assert_eq!(taker.wait(&waker), there.is_empty()),
                    _ => assert_eq!(
                        (taker.len(), taker.is_empty()),
                        (there.len(), there.is_empty())
                    ),
                }
            }
        }
    }

    /// Its drop would overflow this stack if one message's led to the next's.
    #[test]
    fn a_long_list_is_dropped_message_by_message() {
        let long = if cfg!(miri) { 100 } else { 200_000 };
        let small = thread::Builder::new().stack_size(64 * 1024);
        let dropped = small.spawn(move || {
            let drops: Vec<_> = (0..long).map(|_| AtomicUsize::new(0)).collect();
            let (list, mut taker) = list();
            (0..long).for_each(|n| assert!(send(&list, Counted(&drops, n)).is_ok()));
            drop(taker.next());
            drop(taker);
            let times = drops.iter().map(|times| times.load(Ordering::Relaxed));
            times.sum::<usize>()
        });
        assert_eq!(dropped.unwrap().join().unwrap(), long);
    }

    #[test]
    fn a_message_or_waker_that_panics_as_it_is_dropped_takes_no_other_along() {
        struct Panics<'a>(Option<Counted<'a>>);
        impl Drop for Panics<'_> {
            fn drop(&mut self) {
                assert!(self.0.is_some(), "a message's own panic");
            }
        }
        struct PanicsToo;
        impl Wake for PanicsToo {
            fn wake(self: Arc<Self>) {
                unreachable!("another took its place");
            }
        }
        impl Drop for PanicsToo {
            fn drop(&mut self) {
                panic!("a waker's own panic");
            }
        }
        use std::panic::{AssertUnwindSafe, catch_unwind};

        let drops: Vec<_> = (0..4).map(|_| AtomicUsize::new(0)).collect();
        let counted = |n| Panics(Some(Counted(&drops, n)));
        let (list, mut taker) = list();
        for message in [counted(0), counted(1), Panics(None), counted(2)] {
            assert!(send(&list, message).is_ok());
        }
        drop(taker.next());
        assert!(catch_unwind(AssertUnwindSafe(|| drop(taker))).is_err());
        let dropped = drops.iter().map(|times| times.load(Ordering::Relaxed));
        assert!(dropped.eq([1, 1, 1, 0]));

        let (list, mut taker) = super::list((), 2);
        assert!(taker.wait(&Waker::from(Arc::new(PanicsToo))));
        let (_, waker) = Woken::new();
        let replaced = catch_unwind(AssertUnwindSafe(|| taker.wait(&waker)));
        assert!(replaced.is_err() && taker.wait(&waker));
        send(&list, 1).unwrap();
        assert_eq!(taker.next(), Ok(1));
    }
}
