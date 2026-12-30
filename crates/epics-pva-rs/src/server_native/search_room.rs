//! The places for the names of SEARCHes a server's source still looks up.

use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Weak};

use parking_lot::Mutex;

/// The places of the room, each for one name of up to 255 bytes. Alone a
/// client gets half of those above [`RESERVE`], which is 16,384.
pub(crate) const PLACES: usize = 40_960;

/// The last places of the room, for clients that hold fewer than [`SCREEN`]:
/// one with thousands of names no one has never gets to them.
const RESERVE: usize = 8_192;
const SCREEN: usize = 200;

/// The last of those, for clients that hold fewer than [`FEW`]. Many clients
/// with no more than that can still fill the room.
const LAST_RESERVE: usize = 4_096;
const FEW: usize = 100;

/// [`PLACES`] places for all who ask.
pub(crate) struct Room(Mutex<Taken>);

struct Taken {
    free: usize,
    /// The clients that hold places or ask for some.
    clients: BTreeMap<SocketAddr, Weak<Client>>,
}

/// Who asks for places of [`Room`], known by the address its answers go to.
pub(crate) struct Client {
    room: Arc<Room>,
    address: SocketAddr,
    /// The places it holds, under the lock of `room`.
    held: AtomicUsize,
}

/// Places of the room, given back when dropped.
pub(crate) struct Places {
    client: Arc<Client>,
    places: usize,
}

impl Room {
    pub(crate) fn new() -> Self {
        Self(Mutex::new(Taken {
            free: PLACES,
            clients: BTreeMap::new(),
        }))
    }

    pub(crate) fn client(self: &Arc<Self>, address: SocketAddr) -> Arc<Client> {
        let mut taken = self.0.lock();
        let known = taken.clients.entry(address).or_default();
        known.upgrade().unwrap_or_else(|| {
            let client = Arc::new(Client {
                room: Arc::clone(self),
                address,
                held: AtomicUsize::new(0),
            });
            *known = Arc::downgrade(&client);
            client
        })
    }
}

impl Client {
    /// `places` for one name more, if the client may hold as many as it has
    /// then.
    pub(crate) fn take(self: &Arc<Self>, places: usize) -> Option<Places> {
        let mut taken = self.room.0.lock();
        let few = if taken.free > LAST_RESERVE {
            SCREEN
        } else {
            FEW
        };
        let most = few.max(taken.free.saturating_sub(RESERVE));
        if self.held.load(Relaxed) + places > most {
            return None;
        }
        taken.free = taken.free.checked_sub(places)?;
        self.held.fetch_add(places, Relaxed);
        let client = Arc::clone(self);
        Some(Places { client, places })
    }
}

impl Drop for Places {
    fn drop(&mut self) {
        let mut taken = self.client.room.0.lock();
        taken.free += self.places;
        self.client.held.fetch_sub(self.places, Relaxed);
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        let mut taken = self.room.0.lock();
        let known = taken.clients.get(&self.address);
        if known.is_some_and(|known| known.strong_count() == 0) {
            taken.clients.remove(&self.address);
        }
    }
}

#[cfg(test)]
impl Room {
    pub(crate) fn free(&self) -> usize {
        self.0.lock().free
    }

    /// All places but `left`, held by clients of 10.0.0.1 that take what they
    /// get.
    pub(crate) fn taken_but(self: &Arc<Self>, left: usize) -> Vec<Places> {
        let mut taken = Vec::new();
        for port in 1.. {
            let client = self.client(([10, 0, 0, 1], port).into());
            while self.free() > left {
                let Some(place) = client.take(1) else {
                    break;
                };
                taken.push(place);
            }
            if self.free() == left {
                break;
            }
        }
        taken
    }

    /// Wait until no client has a place.
    pub(crate) async fn is_whole(&self) {
        let whole = async {
            while !self.0.lock().clients.is_empty() {
                epics_base_rs::runtime::task::yield_now().await;
            }
        };
        let whole = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, whole);
        whole.await.expect("room is given back");
        assert_eq!(self.free(), PLACES);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn client(room: &Arc<Room>, port: usize) -> Arc<Client> {
        room.client(([127, 0, 0, 1], port as u16).into())
    }

    /// The places client `port` gets of `wanted` asked for one by one.
    fn takes(room: &Arc<Room>, port: usize, wanted: usize) -> Vec<Places> {
        let client = client(room, port);
        (0..wanted).map_while(|_| client.take(1)).collect()
    }

    /// A client with many names gets half of what is left above the reserve,
    /// and more once others give theirs back.
    #[test]
    fn a_client_with_many_names_leaves_the_reserve() {
        let room = Arc::new(Room::new());
        let mut first = takes(&room, 1, 20_000);
        assert_eq!(first.len(), 16_384);
        first.truncate(1_000);
        first.extend(takes(&room, 1, 20_000));
        assert_eq!(first.len(), 16_384);
        let mut second = takes(&room, 2, 20_000);
        assert_eq!(second.len(), 8_192);
        assert_eq!(room.free(), RESERVE + 8_192);
        drop(first);
        second.extend(takes(&room, 2, 20_000));
        assert_eq!(second.len(), 16_384);
    }

    /// At each step a client with one place less than its bound takes one
    /// and one at the bound does not, which it does a place earlier.
    #[test]
    fn a_reserve_is_for_clients_with_few_places() {
        for (last, most) in [(RESERVE + SCREEN, SCREEN), (LAST_RESERVE, FEW)] {
            let room = Arc::new(Room::new());
            let mut few = takes(&room, 1, most - 1);
            let mut bound = takes(&room, 2, most);
            let _other = takes(&room, 3, most);
            let _others = room.taken_but(last + 1);
            bound.push(client(&room, 2).take(1).unwrap());
            assert_eq!(room.free(), last);
            assert!(client(&room, 3).take(1).is_none(), "{last}");
            assert!(client(&room, 1).take(2).is_none(), "{last}");
            few.push(client(&room, 1).take(1).unwrap());
            assert!(client(&room, 1).take(1).is_none(), "{last}");
        }
    }

    #[test]
    fn a_full_room_takes_no_one_until_a_place_is_given_back() {
        let room = Arc::new(Room::new());
        let mut others = room.taken_but(1);
        assert!(client(&room, 1).take(2).is_none());
        others.extend(client(&room, 1).take(1));
        assert_eq!(room.free(), 0);
        assert!(client(&room, 2).take(1).is_none());
        others.pop();
        assert!(client(&room, 2).take(1).is_some());
    }

    /// A screen's names have their places beside clients that ask for many
    /// names no one has, whether those ask one after the other or in turn.
    #[test]
    fn a_newcomer_has_room_beside_clients_with_many_names() {
        for (clients, names, newcomer) in [
            (1, 40_000, 200),
            (2, 40_000, 200),
            (6, 8_000, 200),
            (20, 8_000, 200),
            (200, 200, 100),
        ] {
            for in_turn in [false, true] {
                let room = Arc::new(Room::new());
                let asked = (0..clients * names).map(|n| match in_turn {
                    true => n % clients,
                    false => n / names,
                });
                let held: Vec<_> = asked.filter_map(|n| client(&room, n).take(1)).collect();
                let kept = takes(&room, 5_000, 200).len();
                assert!(kept >= newcomer, "{kept} beside {clients} of {names}");
                drop(held);
            }
        }
    }

    /// Clients that have asked and hold no place count no more.
    #[epics_macros_rs::epics_test]
    async fn clients_without_a_place_are_forgotten() {
        let room = Arc::new(Room::new());
        let held: Vec<_> = (0..100_000)
            .filter_map(|n| client(&room, n % 1_000).take(1 + n % 3))
            .collect();
        assert!(room.free() < 100);
        drop(held);
        room.is_whole().await;
        assert_eq!(takes(&room, 5_000, 20_000).len(), 16_384);
    }
}
