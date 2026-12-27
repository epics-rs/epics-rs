//! The database links opened in one pass, and the channels lost with one
//! circuit.
//!
//! An input that processes its record may forward to a record whose own link
//! is still being connected, and that record's write is then refused. So the
//! subscription of a CP or CPP link goes out only when every link of its set
//! is created, refused or gone, or when nothing more is heard of the rest. C
//! has this from `dbCaTask`, which issues the creates of its whole work list
//! before it flushes any request.
//!
//! The first answer for a channel lost with a circuit is the news that its
//! server is back, so the rest is asked for then, once, and not at each
//! channel's own next search.

use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_after;

/// How long after its first answer a set holds for a link still being created.
const LIMIT: Duration = Duration::from_secs(1);

/// The silence that ends a set once each link is asked for in vain or found:
/// a busy server answers after its name counts as unanswered. Twice what those
/// searches take at the shortest round trip.
const SILENCE: Duration = Duration::from_millis(450);

/// What each link of the client adds to the longest hold, which ends a set
/// whose server answers a few at a time: ten times what the client spends on
/// connecting one, as all its sets may come at once.
const PER_LINK: Duration = Duration::from_micros(250);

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

/// How far a link of a set is.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    Sought,
    /// Searched for in vain, and searched on.
    Unanswered,
    /// Found, its channel being created.
    Creating,
    Connected,
}

/// The links of a set, each at one stage.
#[derive(Default)]
struct Members {
    stages: BTreeMap<u32, Stage>,
    /// How many are at each.
    count: [usize; 4],
}

impl Members {
    fn add(&mut self, cid: u32) {
        if let Entry::Vacant(link) = self.stages.entry(cid) {
            link.insert(Stage::Sought);
            self.count[Stage::Sought as usize] += 1;
        }
    }

    fn remove(&mut self, cid: u32) {
        if let Some(at) = self.stages.remove(&cid) {
            self.count[at as usize] -= 1;
        }
    }

    /// `cid` is at `to` now. False, and nothing changes, if that says nothing
    /// new of it.
    fn advance(&mut self, cid: u32, to: Stage) -> bool {
        let Some(at) = self.stages.get_mut(&cid) else {
            return false;
        };
        let advances = match to {
            Stage::Sought => false,
            Stage::Unanswered => *at == Stage::Sought,
            Stage::Creating | Stage::Connected => *at != Stage::Connected,
        };
        if advances {
            self.count[*at as usize] -= 1;
            self.count[to as usize] += 1;
            *at = to;
        }
        advances
    }

    fn any(&self, at: Stage) -> bool {
        self.count[at as usize] > 0
    }

    fn all_connected(&self) -> bool {
        self.count[Stage::Connected as usize] == self.stages.len()
    }

    fn at(&self, stage: Stage) -> impl Iterator<Item = u32> {
        let at = self.stages.iter().filter(move |&(_, &at)| at == stage);
        at.map(|(&cid, _)| cid)
    }
}

struct LinkSet {
    /// Its pass may still add links.
    forming: bool,
    links: Members,
    /// The channels lost with the links, for whom no link waits, until any
    /// member is answered.
    others: BTreeSet<u32>,
    /// From the first answer for a link, once.
    hold: Option<Hold>,
}

struct Hold {
    first: Instant,
    /// When a link of the set was last opened, found or created.
    latest: Instant,
}

impl LinkSet {
    fn heard(&mut self, now: Instant) {
        if let Some(hold) = &mut self.hold {
            hold.latest = now;
        }
    }

    /// When it lets go of its links, for a client with `links`. `unread`:
    /// answers have come that nobody has looked at, so there is no silence to
    /// speak of, nor is there before each link has been searched for.
    fn end(&self, links: usize, unread: bool) -> Option<Instant> {
        let Hold { first, latest } = self.hold.as_ref()?;
        let longest = deadline_after(*first, LIMIT + PER_LINK * links as u32);
        if unread || self.links.any(Stage::Sought) {
            return Some(longest);
        }
        let mut end = deadline_after(*latest, SILENCE);
        if self.forming || self.links.any(Stage::Creating) {
            end = end.max(deadline_after(*first, LIMIT));
        }
        Some(end.min(longest))
    }
}

/// What to ask for as an answer comes.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct Ask {
    /// The links a set waits for until they are answered or unanswered.
    pub(crate) awaited: Vec<u32>,
    pub(crate) rest: Vec<u32>,
}

impl LinkSets {
    fn form(&mut self, forming: bool, others: BTreeSet<u32>) -> u64 {
        let id = self.next;
        self.next += 1;
        self.sets.insert(
            id,
            LinkSet {
                forming,
                links: Members::default(),
                others,
                hold: None,
            },
        );
        id
    }

    /// A link's channel is made, by `pass` if one is under way.
    pub(super) fn opened(&mut self, cid: u32, pass: Option<u64>, now: Instant) {
        self.links.insert(cid);
        let Some(pass) = pass else { return };
        let id = match self.passes.get(&pass) {
            Some(&id) => id,
            None => {
                let id = self.form(true, BTreeSet::new());
                self.passes.insert(pass, id);
                id
            }
        };
        if let Some(set) = self.sets.get_mut(&id) {
            set.links.add(cid);
            set.heard(now);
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
        let awaited = match set.hold {
            Some(_) => set.links.at(Stage::Sought).collect(),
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
        let id = self.form(false, others);
        if let Some(set) = self.sets.get_mut(&id) {
            links.into_iter().for_each(|cid| set.links.add(cid));
        }
        self.in_set.extend(cids.iter().map(|&cid| (cid, id)));
        released
    }

    /// A server answered `cid`'s search. The first answer for any member asks
    /// for all the others. The first for a link asks for the other links, and
    /// from then on the set waits for them, for as long as they are heard of.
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
        if others.contains(&cid) {
            let rest = others.into_iter().filter(|&other| other != cid);
            let rest = rest.chain(set.links.at(Stage::Sought)).collect();
            if set.links.all_connected() {
                self.sets.remove(&id);
            }
            return Ask {
                rest,
                ..Ask::default()
            };
        }
        let mut ask = Ask {
            rest: others.into_iter().collect(),
            ..Ask::default()
        };
        let first = set.hold.is_none();
        set.hold.get_or_insert(Hold {
            first: now,
            latest: now,
        });
        if set.links.advance(cid, Stage::Creating) {
            set.heard(now);
        }
        if first && !set.forming {
            ask.awaited = set.links.at(Stage::Sought).collect();
        }
        ask
    }

    pub(super) fn connected(&mut self, cid: u32, now: Instant) -> Vec<u32> {
        let Some(&id) = self.in_set.get(&cid) else {
            return Vec::new();
        };
        if let Some(set) = self.sets.get_mut(&id)
            && set.links.advance(cid, Stage::Connected)
        {
            set.heard(now);
        }
        self.complete(id)
    }

    /// `cid` has been searched for in vain since its set was first answered.
    pub(super) fn unanswered(&mut self, cid: u32) {
        if let Some(id) = self.in_set.get(&cid)
            && let Some(set) = self.sets.get_mut(id)
            && set.hold.is_some()
        {
            set.links.advance(cid, Stage::Unanswered);
        }
    }

    /// `cid` keeps its set waiting no longer: refused, or taken away by its
    /// server.
    pub(super) fn left(&mut self, cid: u32) -> Vec<u32> {
        let Some(id) = self.in_set.remove(&cid) else {
            return Vec::new();
        };
        if let Some(set) = self.sets.get_mut(&id) {
            set.links.remove(cid);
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
        let set = self.in_set.get(&cid).and_then(|id| self.sets.get(id));
        set.is_some_and(|set| set.links.stages.contains_key(&cid))
    }

    /// `unread` as for [`LinkSet::end`].
    pub(super) fn deadline(&self, unread: bool) -> Option<Instant> {
        let links = self.links.len();
        let ends = self.sets.values().filter_map(|set| set.end(links, unread));
        ends.min()
    }

    pub(super) fn expire(&mut self, now: Instant, unread: bool) -> Vec<u32> {
        let links = self.links.len();
        let mut released = Vec::new();
        self.sets.retain(|_, set| {
            let over = set.end(links, unread).is_some_and(|end| end <= now);
            if over {
                released.extend(set.links.at(Stage::Connected));
            }
            !over
        });
        released
    }

    fn complete(&mut self, id: u64) -> Vec<u32> {
        let Some(set) = self.sets.get_mut(&id) else {
            return Vec::new();
        };
        if set.forming || !set.links.all_connected() {
            return Vec::new();
        }
        let held = std::mem::take(&mut set.links).stages.into_keys().collect();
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
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        for cid in cids {
            sets.opened(cid, Some(PASS), t0);
        }
        assert_eq!(sets.end_pass(PASS), Default::default());
        sets
    }

    #[test]
    fn a_set_holds_until_its_last_member_is_known() {
        let t0 = Instant::now();
        let mut sets = opened(0..4);
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.connected(2, t0), Vec::<u32>::new());
        assert_eq!(sets.left(1), Vec::<u32>::new());
        assert!(sets.holds(0) && sets.holds(2) && !sets.holds(1));
        assert_eq!(sets.connected(3, t0), [0, 2, 3]);
        assert!((0..4).all(|cid| !sets.holds(cid)));
        assert!(sets.sets.is_empty() && sets.passes.is_empty());
    }

    #[test]
    fn a_member_that_is_dropped_or_lost_again_holds_nothing() {
        let t0 = Instant::now();
        for go in [
            LinkSets::dropped,
            LinkSets::left,
            |sets: &mut LinkSets, cid| sets.lost(&[cid]),
        ] {
            let mut sets = opened(0..2);
            assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
            assert_eq!(go(&mut sets, 1), [0]);

            let mut sets = opened(0..2);
            assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
            assert_eq!(go(&mut sets, 0), Vec::<u32>::new());
            assert_eq!(sets.connected(1, t0), [1]);
        }
    }

    #[test]
    fn a_pass_under_way_holds_what_it_opened() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS), t0);
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert!(sets.holds(0));
        sets.opened(1, Some(PASS), t0);
        assert_eq!(sets.end_pass(PASS), Default::default());
        assert!(sets.holds(0));
        assert_eq!(sets.connected(1, t0), [0, 1]);

        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS), t0);
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.end_pass(PASS), (vec![0], ask(&[], &[])));
        assert_eq!(sets.end_pass(PASS + 1), Default::default());
    }

    #[test]
    fn a_link_opened_later_is_in_no_older_set() {
        let t0 = Instant::now();
        let mut sets = opened(0..2);
        sets.opened(2, None, t0);
        sets.opened(3, Some(PASS + 1), t0);
        assert!(!sets.holds(2));
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.connected(1, t0), [0, 1]);
        assert!(sets.holds(3));
    }

    #[test]
    fn a_lost_circuit_makes_a_set_of_its_links() {
        let t0 = Instant::now();
        let mut sets = opened(0..6);
        (0..6).for_each(|cid| drop(sets.connected(cid, t0)));
        assert_eq!(sets.lost(&[1, 2, 9]), Vec::<u32>::new());
        assert!(sets.holds(1) && sets.holds(2));
        assert!(!sets.holds(0) && !sets.holds(9));
        assert_eq!(sets.lost(&[4]), Vec::<u32>::new());
        assert!(!sets.holds(4), "one link has nothing to wait for");
        assert_eq!(sets.connected(1, t0), Vec::<u32>::new());
        assert_eq!(sets.connected(2, t0), [1, 2]);
    }

    const JUST: Duration = Duration::from_nanos(1);

    fn at(t0: Instant, ms: u64) -> Instant {
        deadline_after(t0, Duration::from_millis(ms))
    }

    /// A set of 2,000 links, the first `heard` of them connected one every
    /// `each` ms from `t0` on and the others sought.
    fn answered_every(t0: Instant, each: u64, heard: u32) -> LinkSets {
        let mut sets = opened(0..2000);
        for cid in 0..heard {
            let now = at(t0, each * u64::from(cid));
            assert_eq!(sets.expire(now, false), Vec::<u32>::new(), "{cid}");
            sets.found(cid, now);
            assert_eq!(sets.connected(cid, now), Vec::<u32>::new());
        }
        sets
    }

    /// [`answered_every`], the others searched for in vain.
    fn others_unanswered(t0: Instant, each: u64, heard: u32) -> LinkSets {
        let mut sets = answered_every(t0, each, heard);
        (heard..2000).for_each(|cid| sets.unanswered(cid));
        sets
    }

    /// The set lets go at `end`, not before, and is forgotten.
    fn ends_at(mut sets: LinkSets, end: Instant) {
        assert_eq!(sets.deadline(false), Some(end));
        let before = end.checked_sub(JUST).unwrap();
        assert_eq!(sets.expire(before, false), Vec::<u32>::new());
        assert!(sets.holds(0));
        assert_eq!(sets.expire(end, false)[0], 0);
        assert!(!sets.holds(0));
        assert_eq!(sets.deadline(false), None);
        assert_eq!(sets.found(999, end), Ask::default());
        assert_eq!(sets.connected(999, end), Vec::<u32>::new());
        assert!(!sets.holds(999));
    }

    /// 20,000 records with two links each, whose opening takes 1.2 s and whose
    /// answers take another 0.8 s.
    #[test]
    fn a_set_holds_while_its_links_are_heard_of() {
        const LINKS: u32 = 40_000;
        let t0 = Instant::now();
        let each = |from, us, cid| deadline_after(from, Duration::from_micros(us) * cid);
        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS), t0);
        sets.found(0, t0);
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        for cid in 1..LINKS {
            let now = each(t0, 30, cid);
            assert!(sets.expire(now, false).is_empty(), "{cid} opened");
            sets.opened(cid, Some(PASS), now);
        }
        let (held, ask) = sets.end_pass(PASS);
        assert_eq!((held.len(), ask.awaited.len()), (0, LINKS as usize - 1));
        let open = each(t0, 30, LINKS);
        for cid in 1..LINKS {
            let now = each(open, 20, cid);
            assert!(sets.expire(now, false).is_empty(), "{cid} answered");
            sets.found(cid, now);
            let held = sets.connected(cid, now).len();
            assert_eq!(held, if cid + 1 < LINKS { 0 } else { LINKS as usize });
        }
        assert!(sets.sets.is_empty());
    }

    #[test]
    fn a_set_holds_while_a_link_is_sought() {
        let t0 = Instant::now();
        ends_at(answered_every(t0, 0, 1), at(t0, 1500));
        ends_at(answered_every(t0, 0, 1999), at(t0, 1500));
        let mut sets = answered_every(t0, 0, 1);
        (1..1999).for_each(|cid| sets.unanswered(cid));
        ends_at(sets, at(t0, 1500));
    }

    #[test]
    fn a_set_ends_in_silence_once_the_others_are_unanswered() {
        let t0 = Instant::now();
        ends_at(others_unanswered(t0, 0, 1), at(t0, 450));
        ends_at(others_unanswered(t0, 900, 2), at(t0, 1350));
        ends_at(others_unanswered(t0, 1100, 2), at(t0, 1500));
    }

    #[test]
    fn a_link_being_created_holds_its_set_to_the_limit_and_then_in_silence() {
        let t0 = Instant::now();
        let creating = |ms| {
            let mut sets = others_unanswered(t0, 0, 1);
            assert_eq!(sets.found(1, at(t0, ms)), Ask::default());
            sets
        };
        ends_at(creating(549), at(t0, 1000));
        ends_at(creating(551), at(t0, 1001));
        let mut sets = creating(549);
        assert_eq!(sets.connected(1, at(t0, 600)), Vec::<u32>::new());
        ends_at(sets, at(t0, 1050));
    }

    /// One server of twenty is busy, and answers for its links 0.4 s after
    /// they count as unanswered.
    #[test]
    fn a_set_waits_for_the_answers_that_come_late() {
        const LINKS: u32 = 20_000;
        const LATE: u32 = 19_000;
        let t0 = Instant::now();
        let mut sets = opened(0..LINKS);
        for cid in 0..LATE {
            sets.found(cid, t0);
            assert_eq!(sets.connected(cid, t0), Vec::<u32>::new());
        }
        (LATE..LINKS).for_each(|cid| sets.unanswered(cid));
        let late = at(t0, 400);
        assert_eq!(sets.expire(late, false), Vec::<u32>::new());
        for cid in LATE..LINKS {
            assert_eq!(sets.found(cid, late), Ask::default());
            let held = sets.connected(cid, late).len();
            assert_eq!(held, if cid + 1 < LINKS { 0 } else { LINKS as usize });
        }
        assert!(sets.sets.is_empty());
    }

    /// What was unanswered before the links were lost again says nothing of
    /// the search after it.
    #[test]
    fn an_unanswered_link_lost_again_is_sought() {
        let t0 = Instant::now();
        let mut sets = opened(0..3);
        sets.found(0, t0);
        assert_eq!(sets.lost(&[0, 1, 2]), Vec::<u32>::new());
        sets.unanswered(1);
        assert_eq!(sets.found(0, t0), ask(&[1, 2], &[]));
    }

    /// Twenty circuits lost at once: what the client has to do for the others
    /// is no silence of this one, nor does it cut it short.
    #[test]
    fn a_set_may_hold_for_the_links_of_all() {
        const LINKS: u32 = 40_000;
        let t0 = Instant::now();
        let mut sets = opened(0..LINKS);
        (0..LINKS).for_each(|cid| drop(sets.connected(cid, t0)));
        let cids: Vec<u32> = (0..LINKS).collect();
        for circuit in cids.chunks(2000) {
            assert_eq!(sets.lost(circuit), Vec::<u32>::new());
        }
        for cid in 0..2000 {
            let now = at(t0, u64::from(cid) * 2);
            assert_eq!(sets.expire(now, false), Vec::<u32>::new(), "{cid}");
            sets.found(cid, now);
            let held = sets.connected(cid, now).len();
            assert_eq!(held, if cid + 1 < 2000 { 0 } else { 2000 });
        }
    }

    #[test]
    fn a_set_ends_though_its_links_are_heard_of() {
        let t0 = Instant::now();
        ends_at(others_unanswered(t0, 10, 150), at(t0, 1500));
        ends_at(others_unanswered(t0, 400, 4), at(t0, 1500));
    }

    /// The hold runs from the first answer, once: a link lost again leaves for
    /// a set of its circuit, and what comes and goes there renews no other's.
    #[test]
    fn links_that_come_and_go_for_ever_hold_no_set_for_ever() {
        let t0 = Instant::now();
        let mut sets = answered_every(t0, 0, 1);
        for ms in 1..=5000 {
            let now = at(t0, ms);
            let pair = [1, 2].map(|k| 10 * (ms as u32 % 100) + k);
            let mut released = sets.expire(now, false);
            for cid in pair {
                sets.found(cid, now);
                released.extend(sets.connected(cid, now));
            }
            released.extend(sets.lost(&pair));
            assert_eq!(released.contains(&0), ms == 1500, "{ms}");
            assert_eq!(sets.holds(0), ms < 1500, "{ms}");
        }
        assert_eq!(sets.deadline(false), None);
    }

    /// Answers the coordinator has yet to read are no silence, and extend the
    /// longest hold no more than the others.
    #[test]
    fn an_unread_answer_holds_a_set_to_its_longest() {
        let t0 = Instant::now();
        let mut sets = others_unanswered(t0, 0, 1);
        let longest = at(t0, 1500);
        assert_eq!(sets.deadline(true), Some(longest));
        assert_eq!(sets.expire(at(t0, 450), true), Vec::<u32>::new());
        assert_eq!(
            sets.expire(longest.checked_sub(JUST).unwrap(), true),
            Vec::<u32>::new()
        );
        assert_eq!(sets.expire(longest, true), [0]);
    }

    /// A pass still opening is asked for as a whole when it ends, and one that
    /// outlives the limit adds to no set.
    #[test]
    fn a_pass_answered_while_it_opens_seeks_the_rest_at_its_end() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        (0..3).for_each(|cid| sets.opened(cid, Some(PASS), t0));
        assert_eq!(sets.found(0, t0), Ask::default());
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.end_pass(PASS), (vec![], ask(&[1, 2], &[])));

        let mut sets = LinkSets::default();
        sets.opened(0, Some(PASS), t0);
        assert_eq!(sets.found(0, t0), Ask::default());
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.expire(deadline_after(t0, LIMIT), false), [0]);
        sets.opened(1, Some(PASS), t0);
        assert!(!sets.holds(1));
        assert_eq!(sets.end_pass(PASS), Default::default());
    }

    #[test]
    fn the_first_answer_after_a_loss_asks_for_the_rest_once() {
        let t0 = Instant::now();
        let mut sets = LinkSets::default();
        assert_eq!(sets.lost(&[1, 2, 3, 4]), Vec::<u32>::new());
        assert_eq!(sets.deadline(false), None);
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
        (0..3).for_each(|cid| drop(sets.connected(cid, t0)));
        sets.lost(&[0, 1, 2, 7, 8]);
        assert_eq!(sets.found(8, t0), ask(&[], &[7, 0, 1, 2]));
        assert_eq!(sets.deadline(false), None);
        assert_eq!(sets.found(1, later), ask(&[0, 2], &[]));
        assert_eq!(sets.connected(1, t0), Vec::<u32>::new());
        assert_eq!(
            sets.deadline(false),
            Some(deadline_after(later, LIMIT + 3 * PER_LINK))
        );

        sets.lost(&[0, 1, 2, 7, 8]);
        assert_eq!(sets.found(1, t0), ask(&[0, 2], &[7, 8]));
        assert_eq!(sets.connected(1, t0), Vec::<u32>::new());
        assert_eq!(sets.found(7, t0), Ask::default());
        assert_eq!(sets.connected(0, t0), Vec::<u32>::new());
        assert_eq!(sets.connected(2, t0), [0, 1, 2]);
        assert!(sets.sets.is_empty());
    }

    /// With every link gone the group still waits for its answer.
    #[test]
    fn a_group_outlives_its_links() {
        let t0 = Instant::now();
        let mut sets = opened(0..2);
        (0..2).for_each(|cid| drop(sets.connected(cid, t0)));
        sets.lost(&[0, 1, 7, 8]);
        assert_eq!(sets.dropped(0), Vec::<u32>::new());
        assert_eq!(sets.dropped(1), Vec::<u32>::new());
        assert_eq!(sets.found(7, t0), ask(&[], &[8]));
        assert!(is_empty(&sets));
    }
}
