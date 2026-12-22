//! How many connections the gateway has upstream for its users, all of them
//! together: at most half of what the process may have open, so that they
//! leave it the other half to accept clients and to reach the upstreams.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_from_now;
use parking_lot::Mutex;

pub(crate) struct Descriptors {
    /// Asked each time, as the process's limit can be changed while it runs.
    limit: fn() -> Option<usize>,
    held: AtomicUsize,
}

impl Descriptors {
    pub(crate) const fn of_the_process() -> Self {
        Self::limited(|| for_users(soft_limit()))
    }

    pub(crate) const fn limited(limit: fn() -> Option<usize>) -> Self {
        Self {
            limit,
            held: AtomicUsize::new(0),
        }
    }

    pub(crate) fn limit(&self) -> Option<usize> {
        (self.limit)()
    }

    fn take(&self) -> bool {
        let limit = self.limit();
        let taken = |held| limit.is_none_or(|limit| held < limit).then_some(held + 1);
        self.held
            .try_update(Ordering::Relaxed, Ordering::Relaxed, taken)
            .is_ok()
    }
}

/// One user's part: a place for each server their client has a connection to
/// or may be making one, however many ops go there. The servers that the
/// gateway has no connection to itself are `None`, all of them, until a
/// connection there is counted.
pub(crate) struct Share {
    of: &'static Descriptors,
    /// How long the client may go on making a connection no op waits for.
    dial: Duration,
    places: Mutex<HashMap<Option<SocketAddr>, Place>>,
}

#[derive(Default)]
struct Place {
    /// The ops on their way there.
    opening: usize,
    /// Until when a connection that an op gave up waiting for may still be in
    /// the making.
    dialing: Option<Instant>,
    /// Whether the last count found a connection there. One that an op may
    /// have made since is taken for made.
    counted: bool,
}

impl Place {
    fn may_be_connecting(&self) -> bool {
        self.opening > 0 || self.dialing.is_some_and(|until| Instant::now() < until)
    }
}

/// An op on its way to its upstream. Dropped before it [`Self::ended`], it
/// leaves the client making the connection.
pub(crate) struct Opening<'a> {
    share: &'a Share,
    to: Option<SocketAddr>,
    ended: bool,
}

impl Share {
    pub(crate) fn new(of: &'static Descriptors, dial: Duration) -> Self {
        Self {
            of,
            dial,
            places: Mutex::default(),
        }
    }

    pub(crate) fn held(&self) -> usize {
        self.places.lock().len()
    }

    /// Whether ops were opened whose connections, if any, are not counted.
    pub(crate) fn uncounted(&self) -> bool {
        let places = self.places.lock();
        (places.values()).any(|p| !p.counted && !p.may_be_connecting())
    }

    /// `None` when the users have all they may and this one no place at `to`.
    pub(crate) fn open(&self, to: Option<SocketAddr>) -> Option<Opening<'_>> {
        let mut places = self.places.lock();
        if let Some(place) = places.get_mut(&to) {
            place.opening += 1;
        } else {
            let mut place = if self.of.take() {
                Place::default()
            } else {
                given_up(&mut places)?
            };
            place.opening = 1;
            places.insert(to, place);
        }
        Some(Opening {
            share: self,
            to,
            ended: false,
        })
    }

    /// Keeps the places of the servers `connected` to, and of those whose
    /// connection may still be in the making.
    pub(crate) fn count(&self, connected: impl FnOnce() -> Vec<SocketAddr>) {
        let mut places = self.places.lock();
        let before = places.len();
        places.values_mut().for_each(|p| p.counted = false);
        for server in connected() {
            if !places.contains_key(&Some(server))
                && let Some(place) = given_up(&mut places)
            {
                places.insert(Some(server), place);
            }
            let place = places.entry(Some(server)).or_default();
            (place.counted, place.dialing) = (true, None);
        }
        places.retain(|_, p| p.counted || p.may_be_connecting());
        let more = places.len().wrapping_sub(before);
        self.of.held.fetch_add(more, Ordering::Relaxed);
    }
}

/// The place of a connection given up on whose server was not known: the one
/// that the client is making, or has made, to a server without a place.
fn given_up(places: &mut HashMap<Option<SocketAddr>, Place>) -> Option<Place> {
    let place = places.get(&None)?;
    (place.opening == 0).then(|| places.remove(&None)).flatten()
}

impl Drop for Share {
    fn drop(&mut self) {
        self.of.held.fetch_sub(self.held(), Ordering::Relaxed);
    }
}

impl Opening<'_> {
    /// The op is open or failed: the client makes no connection for it now.
    pub(crate) fn ended(mut self) {
        self.ended = true;
    }
}

impl Drop for Opening<'_> {
    fn drop(&mut self) {
        if let Some(place) = self.share.places.lock().get_mut(&self.to) {
            place.opening -= 1;
            if !self.ended {
                place.dialing = Some(deadline_from_now(self.share.dial));
            }
        }
    }
}

fn for_users(soft_limit: Option<usize>) -> Option<usize> {
    soft_limit.map(|limit| (limit / 2).max(1))
}

/// How many descriptors the process may have open. `None` when that has no
/// limit or cannot be told.
#[cfg(all(unix, not(target_os = "rtems")))]
fn soft_limit() -> Option<usize> {
    let mut limit = libc::rlimit {
        rlim_cur: libc::RLIM_INFINITY,
        rlim_max: libc::RLIM_INFINITY,
    };
    // SAFETY: `limit` is an `rlimit` of this frame's for the call to fill.
    let told = unsafe { libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit) } == 0;
    (told && limit.rlim_cur != libc::RLIM_INFINITY)
        .then(|| usize::try_from(limit.rlim_cur).ok())
        .flatten()
}

/// RTEMS's libc crate names no `RLIMIT_NOFILE`.
#[cfg(not(all(unix, not(target_os = "rtems"))))]
fn soft_limit() -> Option<usize> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    static THREE: Descriptors = Descriptors::limited(|| Some(3));

    #[test]
    fn users_have_half_of_a_soft_limit_and_no_limit_without_one() {
        assert_eq!(for_users(Some(1024)), Some(512));
        assert_eq!(for_users(Some(1)), Some(1));
        assert_eq!(for_users(None), None);
        #[cfg(target_os = "linux")]
        {
            let limits = std::fs::read_to_string("/proc/self/limits").unwrap();
            let files = limits.lines().find(|l| l.starts_with("Max open files"));
            let soft = files.unwrap().split_whitespace().nth(3).unwrap();
            assert_eq!(soft_limit(), soft.parse().ok(), "{soft}");
        }
    }

    const LONG: Duration = Duration::from_secs(3600);

    fn servers<const N: usize>() -> [SocketAddr; N] {
        std::array::from_fn(|i| SocketAddr::from(([127, 0, 0, 1], i as u16 + 1)))
    }

    /// A server counts as connected to from the first op opened there until
    /// the connections are counted, and then too while one is still opening.
    /// What a user had is free once they are gone.
    #[test]
    fn a_share_is_never_less_than_the_connections_its_user_has() {
        let [a, b, c] = servers();
        let (alice, bob) = (Share::new(&THREE, LONG), Share::new(&THREE, LONG));
        alice.open(Some(a)).unwrap().ended();
        alice.open(Some(b)).unwrap().ended();
        let opening = bob.open(Some(a)).unwrap();
        assert!(alice.open(Some(c)).is_none() && bob.open(Some(b)).is_none());
        assert!(alice.uncounted() && !bob.uncounted());

        alice.count(|| vec![b]);
        bob.count(Vec::new);
        assert_eq!((alice.held(), bob.held()), (1, 1));
        assert!(!alice.uncounted());
        bob.open(None).unwrap().ended();
        assert!(alice.open(Some(a)).is_none());

        opening.ended();
        bob.count(|| vec![c]);
        assert_eq!(bob.held(), 1);
        drop(alice);
        assert_eq!(THREE.held.load(Ordering::Relaxed), 1);
        drop(bob);
        assert_eq!(THREE.held.load(Ordering::Relaxed), 0);
    }

    /// Any number of one user's ops to one server take one place, also when
    /// no other is free, and the last to open leaves it.
    #[test]
    fn a_users_ops_to_one_server_share_a_place() {
        static ONE: Descriptors = Descriptors::limited(|| Some(1));
        let [server] = servers();
        let (alice, bob) = (Share::new(&ONE, LONG), Share::new(&ONE, LONG));
        let ops = [(); 5].map(|()| alice.open(Some(server)).unwrap());
        assert_eq!((alice.held(), alice.uncounted()), (1, false));
        assert!(bob.open(Some(server)).is_none());
        ops.into_iter().for_each(Opening::ended);
        assert_eq!((alice.held(), alice.uncounted()), (1, true));
        alice.count(|| vec![server]);
        assert_eq!((alice.held(), alice.uncounted()), (1, false));
        alice.open(Some(server)).unwrap().ended();
        assert!(!alice.uncounted());
        alice.count(Vec::new);
        assert!(bob.open(Some(server)).is_some());
    }

    /// The connection an op gave up waiting for has its place for as long as
    /// the client may be making it, or until it is found made and then lost.
    #[test]
    fn a_connection_given_up_on_keeps_its_place_while_it_may_be_made() {
        static THREE: Descriptors = Descriptors::limited(|| Some(3));
        let [server] = servers();
        let (alice, bob) = (Share::new(&THREE, LONG), Share::new(&THREE, Duration::ZERO));
        drop(alice.open(Some(server)).unwrap());
        drop(bob.open(Some(server)).unwrap());
        assert_eq!((alice.uncounted(), bob.uncounted()), (false, true));
        alice.count(Vec::new);
        bob.count(Vec::new);
        assert_eq!((alice.held(), bob.held()), (1, 0));
        alice.count(|| vec![server]);
        alice.count(Vec::new);
        assert_eq!(alice.held(), 0);
    }
    /// A connection given up on before its server was known takes no second
    /// place once that is: neither for the next op there nor when it is
    /// counted.
    #[test]
    fn a_connection_given_up_on_is_the_one_its_server_is_then_known_for() {
        static TWO: Descriptors = Descriptors::limited(|| Some(2));
        let [a, b] = servers();
        let (alice, bob) = (Share::new(&TWO, LONG), Share::new(&TWO, LONG));
        drop(alice.open(None).unwrap());
        let bobs = bob.open(None).unwrap();
        assert!(
            bob.open(Some(b)).is_none(),
            "the op to the unknown one is on"
        );
        alice.open(Some(a)).unwrap().ended();
        assert!(alice.open(Some(b)).is_none());
        drop(bobs);
        bob.count(|| vec![b]);
        assert_eq!((alice.held(), bob.held()), (1, 1));
        assert!(bob.open(None).is_none());
    }
}
