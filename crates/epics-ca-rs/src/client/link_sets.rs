//! The database links opened in one pass, and the channels lost with one
//! circuit.
//!
//! An input that processes its record may forward to a record whose own link
//! is still being connected, and that record's write is then refused. So the
//! subscription of a CP or CPP link goes out only when every link of its set
//! is created, refused, gone or unanswered. C has this from `dbCaTask`, which
//! issues the creates of its whole work list before it flushes any request.
//!
//! The first answer for a channel lost with a circuit is the news that its
//! server is back, so the rest is asked for then, once, and not at each
//! channel's own next search.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_after;

/// How long after its first answer a set may hold anything.
const LIMIT: Duration = Duration::from_secs(1);

/// The coordinator's sets. A method that can complete a set returns the
/// channels it held, whose subscriptions go out now.
#[derive(Default)]
pub(super) struct LinkSets {
    /// Every database link's channel.
    links: HashSet<u32>,
    /// The set each member is in.
    in_set: HashMap<u32, u64>,
    sets: BTreeMap<u64, LinkSet>,
    /// The passes under way, and the set each fills.
    passes: HashMap<u64, u64>,
    next: u64,
}

struct LinkSet {
    /// Its pass may still add links.
    forming: bool,
    /// The links nothing is known of yet.
    waiting: BTreeSet<u32>,
    /// The links connected.
    up: BTreeSet<u32>,
    /// The channels lost with the links, for whom no link waits, until any
    /// member is answered.
    others: BTreeSet<u32>,
    /// `LIMIT` after the first answer for a link.
    until: Option<Instant>,
}

/// What to ask for as an answer comes.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Ask {
    /// The links a set waits for until they are answered or unanswered.
    pub(crate) awaited: Vec<u32>,
    pub(crate) rest: Vec<u32>,
}

impl LinkSets {
    fn form(&mut self, forming: bool, waiting: BTreeSet<u32>, others: BTreeSet<u32>) -> u64 {
        let id = self.next;
        self.next += 1;
        self.sets.insert(
            id,
            LinkSet {
                forming,
                waiting,
                up: BTreeSet::new(),
                others,
                until: None,
            },
        );
        id
    }

    /// A link's channel is made, by `pass` if one is under way.
    pub(super) fn opened(&mut self, cid: u32, pass: Option<u64>) {
        self.links.insert(cid);
        let Some(pass) = pass else { return };
        let id = match self.passes.get(&pass) {
            Some(&id) => id,
            None => {
                let id = self.form(true, BTreeSet::new(), BTreeSet::new());
                self.passes.insert(pass, id);
                id
            }
        };
        if let Some(set) = self.sets.get_mut(&id) {
            set.waiting.insert(cid);
            self.in_set.insert(cid, id);
        }
    }

    /// `pass` opens no more links. The rest of them is asked for now if their
    /// server has answered already.
    pub(super) fn end_pass(&mut self, pass: u64) -> (Vec<u32>, Ask) {
        let Some(id) = self.passes.remove(&pass) else {
            return Default::default();
        };
        let Some(set) = self.sets.get_mut(&id) else {
            return Default::default();
        };
        set.forming = false;
        let awaited = match set.until {
            Some(_) => set.waiting.iter().copied().collect(),
            None => Vec::new(),
        };
        let ask = Ask {
            awaited,
            ..Ask::default()
        };
        (self.complete(id), ask)
    }

    /// One circuit was lost with the channels `cids`.
    pub(super) fn lost(&mut self, cids: &[u32]) -> Vec<u32> {
        let released = cids.iter().flat_map(|&cid| self.left(cid)).collect();
        if cids.len() < 2 {
            return released;
        }
        let (mut links, mut others): (BTreeSet<u32>, BTreeSet<u32>) =
            cids.iter().partition(|cid| self.links.contains(cid));
        // One link has nothing to wait for.
        if links.len() == 1 {
            others.append(&mut links);
        }
        let id = self.form(false, links, others);
        self.in_set.extend(cids.iter().map(|&cid| (cid, id)));
        released
    }

    /// A server answered `cid`'s search. The first answer for any member asks
    /// for all the others. The first for a link asks for the other links, and
    /// from then on the set waits for them.
    pub(super) fn found(&mut self, cid: u32, now: Instant) -> Ask {
        let Some(&id) = self.in_set.get(&cid) else {
            return Ask::default();
        };
        let Some(set) = self.sets.get_mut(&id) else {
            return Ask::default();
        };
        let others = std::mem::take(&mut set.others);
        for other in &others {
            self.in_set.remove(other);
        }
        let but_cid = |cids: &BTreeSet<u32>| cids.iter().copied().filter(|&c| c != cid).collect();
        let mut ask = Ask {
            awaited: Vec::new(),
            rest: but_cid(&others),
        };
        if others.contains(&cid) {
            ask.rest.extend(&set.waiting);
            if set.waiting.is_empty() {
                self.sets.remove(&id);
            }
        } else if set.until.is_none() {
            set.until = Some(deadline_after(now, LIMIT));
            if !set.forming {
                ask.awaited = but_cid(&set.waiting);
            }
        }
        ask
    }

    pub(super) fn connected(&mut self, cid: u32) -> Vec<u32> {
        let Some(&id) = self.in_set.get(&cid) else {
            return Vec::new();
        };
        if let Some(set) = self.sets.get_mut(&id)
            && set.waiting.remove(&cid)
        {
            set.up.insert(cid);
        }
        self.complete(id)
    }

    /// `cid` keeps its set waiting no longer: refused, unanswered, or taken
    /// away by its server.
    pub(super) fn left(&mut self, cid: u32) -> Vec<u32> {
        let Some(id) = self.in_set.remove(&cid) else {
            return Vec::new();
        };
        if let Some(set) = self.sets.get_mut(&id) {
            set.waiting.remove(&cid);
            set.up.remove(&cid);
            set.others.remove(&cid);
        }
        self.complete(id)
    }

    /// `cid`'s channel is closed.
    pub(super) fn dropped(&mut self, cid: u32) -> Vec<u32> {
        let released = self.left(cid);
        self.links.remove(&cid);
        released
    }

    /// Whether `cid` is a link whose set still waits for one.
    pub(super) fn holds(&self, cid: u32) -> bool {
        self.in_set
            .get(&cid)
            .and_then(|id| self.sets.get(id))
            .is_some_and(|set| set.waiting.contains(&cid) || set.up.contains(&cid))
    }

    pub(super) fn deadline(&self) -> Option<Instant> {
        self.sets.values().filter_map(|set| set.until).min()
    }

    pub(super) fn expire(&mut self, now: Instant) -> Vec<u32> {
        let mut released = Vec::new();
        self.sets.retain(|_, set| {
            let over = set.until.is_some_and(|until| until <= now);
            if over {
                released.extend(std::mem::take(&mut set.up));
            }
            !over
        });
        released
    }

    fn complete(&mut self, id: u64) -> Vec<u32> {
        let Some(set) = self.sets.get_mut(&id) else {
            return Vec::new();
        };
        if set.forming || !set.waiting.is_empty() {
            return Vec::new();
        }
        let held = std::mem::take(&mut set.up).into_iter().collect();
        if set.others.is_empty() {
            self.sets.remove(&id);
        }
        held
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PASS: u64 = 7;

    fn ask(awaited: &[u32], rest: &[u32]) -> Ask {
        Ask {
            awaited: awaited.into(),
            rest: rest.into(),
        }
    }

    /// Nothing is kept of a set that is over.
    fn is_empty(sets: &LinkSets) -> bool {
        sets.sets.is_empty() && sets.in_set.is_empty()
    }

    /// The set of a pass that opened `cids` and is over.
    fn opened(cids: std::ops::Range<u32>) -> LinkSets {
        let mut sets = LinkSets::default();
        for cid in cids {
            sets.opened(cid, Some(PASS));
        }
        assert_eq!(sets.end_pass(PASS), Default::default());
        sets
    }

    #[test]
    fn a_set_holds_until_its_last_member_is_known() {
        let mut sets = opened(0..4);
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.connected(2), Vec::<u32>::new());
        assert_eq!(sets.left(1), Vec::<u32>::new());
        assert!(sets.holds(0) && sets.holds(2) && !sets.holds(1));
        assert_eq!(sets.connected(3), [0, 2, 3]);
        assert!((0..4).all(|cid| !sets.holds(cid)));
        assert!(sets.sets.is_empty() && sets.passes.is_empty());
    }

    #[test]
    fn a_member_that_is_dropped_or_lost_again_holds_nothing() {
        for go in [
            LinkSets::dropped,
            LinkSets::left,
            |sets: &mut LinkSets, cid| sets.lost(&[cid]),
        ] {
            let mut sets = opened(0..2);
            assert_eq!(sets.connected(0), Vec::<u32>::new());
            assert_eq!(go(&mut sets, 1), [0]);

            let mut sets = opened(0..2);
            assert_eq!(sets.connected(0), Vec::<u32>::new());
            assert_eq!(go(&mut sets, 0), Vec::<u32>::new());
            assert_eq!(sets.connected(1), [1]);
        }
    }

    #[test]
    fn a_pass_under_way_holds_what_it_opened() {
        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS));
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert!(sets.holds(0));
        sets.opened(1, Some(PASS));
        assert_eq!(sets.end_pass(PASS), Default::default());
        assert!(sets.holds(0));
        assert_eq!(sets.connected(1), [0, 1]);

        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS));
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.end_pass(PASS), (vec![0], ask(&[], &[])));
        assert_eq!(sets.end_pass(PASS + 1), Default::default());
    }

    #[test]
    fn a_link_opened_later_is_in_no_older_set() {
        let mut sets = opened(0..2);
        sets.opened(2, None);
        sets.opened(3, Some(PASS + 1));
        assert!(!sets.holds(2));
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.connected(1), [0, 1]);
        assert!(sets.holds(3));
    }

    #[test]
    fn a_lost_circuit_makes_a_set_of_its_links() {
        let mut sets = opened(0..6);
        (0..6).for_each(|cid| drop(sets.connected(cid)));
        assert_eq!(sets.lost(&[1, 2, 9]), Vec::<u32>::new());
        assert!(sets.holds(1) && sets.holds(2));
        assert!(!sets.holds(0) && !sets.holds(9));
        assert_eq!(sets.lost(&[4]), Vec::<u32>::new());
        assert!(!sets.holds(4), "one link has nothing to wait for");
        assert_eq!(sets.connected(1), Vec::<u32>::new());
        assert_eq!(sets.connected(2), [1, 2]);
    }

    /// The limit runs once, from the first answer: a later one, a later member
    /// or a later set moves nothing.
    #[test]
    fn a_set_holds_for_the_limit_and_no_longer() {
        let t0 = Instant::now();
        let mut sets = opened(0..3);
        assert_eq!(sets.deadline(), None);
        assert_eq!(sets.found(0, t0), ask(&[1, 2], &[]));
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.found(1, deadline_after(t0, LIMIT / 2)), Ask::default());
        assert_eq!(sets.connected(1), Vec::<u32>::new());
        assert_eq!(sets.deadline(), Some(deadline_after(t0, LIMIT)));
        assert_eq!(
            sets.expire(deadline_after(t0, LIMIT - Duration::from_nanos(1))),
            Vec::<u32>::new()
        );
        assert!(sets.holds(0));
        assert_eq!(sets.expire(deadline_after(t0, LIMIT)), [0, 1]);
        assert!(!sets.holds(0));
        assert_eq!(sets.deadline(), None);
        assert_eq!(sets.found(2, deadline_after(t0, LIMIT)), Ask::default());
        assert_eq!(sets.connected(2), Vec::<u32>::new());
        assert!(!sets.holds(2));
    }

    /// A pass still opening is asked for as a whole when it ends, and one that
    /// outlives the limit adds to no set.
    #[test]
    fn a_pass_answered_while_it_opens_seeks_the_rest_at_its_end() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        (0..3).for_each(|cid| sets.opened(cid, Some(PASS)));
        assert_eq!(sets.found(0, t0), Ask::default());
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.end_pass(PASS), (vec![], ask(&[1, 2], &[])));

        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS));
        assert_eq!(sets.found(0, t0), Ask::default());
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.expire(deadline_after(t0, LIMIT)), [0]);
        sets.opened(1, Some(PASS));
        assert!(!sets.holds(1));
        assert_eq!(sets.end_pass(PASS), Default::default());
    }

    #[test]
    fn the_first_answer_after_a_loss_asks_for_the_rest_once() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        assert_eq!(sets.lost(&[1, 2, 3, 4]), Vec::<u32>::new());
        assert_eq!(sets.deadline(), None);
        assert_eq!(sets.found(9, t0), Ask::default());
        assert_eq!(sets.found(3, t0), ask(&[], &[1, 2, 4]));
        assert!(is_empty(&sets));
        assert_eq!(sets.found(1, t0), Ask::default());
    }

    /// Two servers go and one comes back: its answer asks for nothing of the
    /// other's.
    #[test]
    fn a_circuit_is_not_answered_for_by_another() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        sets.lost(&[1, 2, 3]);
        sets.lost(&[4, 5, 6]);
        assert_eq!(sets.found(2, t0), ask(&[], &[1, 3]));
        assert_eq!(sets.found(5, t0), ask(&[], &[4, 6]));
        assert!(is_empty(&sets));
    }

    #[test]
    fn a_dropped_channel_leaves_its_group() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        sets.lost(&[1, 2, 3]);
        assert_eq!(sets.dropped(2), Vec::<u32>::new());
        assert_eq!(sets.found(1, t0), ask(&[], &[3]));

        sets.lost(&[1, 2, 3]);
        (1..=3).for_each(|cid| drop(sets.dropped(cid)));
        assert!(is_empty(&sets));
    }

    #[test]
    fn a_channel_lost_again_is_in_the_later_group_only() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        sets.lost(&[1, 2, 3, 4]);
        assert_eq!(sets.found(1, t0), ask(&[], &[2, 3, 4]));
        sets.lost(&[1, 2]);
        assert_eq!(sets.found(3, t0), Ask::default());
        assert_eq!(sets.found(2, t0), ask(&[], &[1]));

        sets.lost(&[1, 2, 3, 4]);
        sets.lost(&[1, 2]);
        assert_eq!(sets.found(3, t0), ask(&[], &[4]));
        assert_eq!(sets.found(1, t0), ask(&[], &[2]));
        assert!(is_empty(&sets));
    }

    /// A gateway may be back before the server of its links: the links are
    /// asked for with the rest, and still hold each other when they come.
    #[test]
    fn an_answer_for_no_link_leaves_the_links_their_set() {
        let t0 = Instant::now();
        let later = deadline_after(t0, 20 * LIMIT);
        let mut sets = opened(0..3);
        (0..3).for_each(|cid| drop(sets.connected(cid)));
        sets.lost(&[0, 1, 2, 7, 8]);
        assert_eq!(sets.found(8, t0), ask(&[], &[7, 0, 1, 2]));
        assert_eq!(sets.deadline(), None);
        assert_eq!(sets.found(1, later), ask(&[0, 2], &[]));
        assert_eq!(sets.connected(1), Vec::<u32>::new());
        assert_eq!(sets.deadline(), Some(deadline_after(later, LIMIT)));

        sets.lost(&[0, 1, 2, 7, 8]);
        assert_eq!(sets.found(1, t0), ask(&[0, 2], &[7, 8]));
        assert_eq!(sets.connected(1), Vec::<u32>::new());
        assert_eq!(sets.found(7, t0), Ask::default());
        assert_eq!(sets.connected(0), Vec::<u32>::new());
        assert_eq!(sets.connected(2), [0, 1, 2]);
        assert!(sets.sets.is_empty());
    }

    /// With every link gone the group still waits for its answer.
    #[test]
    fn a_group_outlives_its_links() {
        let t0 = Instant::now();
        let mut sets = opened(0..2);
        (0..2).for_each(|cid| drop(sets.connected(cid)));
        sets.lost(&[0, 1, 7, 8]);
        assert_eq!(sets.dropped(0), Vec::<u32>::new());
        assert_eq!(sets.dropped(1), Vec::<u32>::new());
        assert_eq!(sets.found(7, t0), ask(&[], &[8]));
        assert!(is_empty(&sets));
    }
}
