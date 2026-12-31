//! The names of a SEARCH its source still looks up, each kept until the
//! source claims it or gives it up, or the SEARCH is too old.

use std::cell::LazyCell;
use std::collections::HashMap;
use std::future::ready;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::task::{Reactor, timeout};
use epics_base_rs::types::RecordName;
use futures_util::future::{AbortHandle, Abortable, BoxFuture};
use futures_util::stream::FuturesUnordered;
use futures_util::{FutureExt, StreamExt};
use parking_lot::Mutex;

use super::SEARCH_WORK_TIME_LIMIT;
use super::search::{Again, Claim, Claims, Open, SearchRequest};
use super::search_room::Places;

/// The bytes of a name that one place of [`Claims::room`] stands for.
const NAME_BYTES: usize = 256;

/// How often a source is asked again for one name of one SEARCH.
const ASKS: usize = 8;

/// What the SEARCHes of one listener or circuit left open: for each requester
/// and CID one question, for the name the latest SEARCH gave that CID: an
/// answer gives the CID alone, which the requester takes for the name it asked
/// last. All are dropped with this.
#[derive(Default)]
pub(crate) struct Kept(Arc<Mutex<Questions>>);

#[derive(Default)]
struct Questions(HashMap<(SocketAddr, u32), (RecordName, AbortHandle)>);

impl Questions {
    fn end(&mut self, requester: SocketAddr, cid: u32) {
        if let Some((_, wait)) = self.0.remove(&(requester, cid)) {
            wait.abort();
        }
    }
}

/// A question while it is open. `wait` is aborted under the lock of `kept`
/// as `kept` lets go of it, so while it is not, the entry there is this one:
/// who takes it out, and no other, may answer it. It has its places of
/// [`Claims::room`] until it is dropped, which is after it ended, and if it is
/// answered after its answer is sent.
struct Asked {
    kept: Arc<Mutex<Questions>>,
    requester: SocketAddr,
    cid: u32,
    name: RecordName,
    wait: AbortHandle,
    _room: Places,
}

impl Drop for Asked {
    fn drop(&mut self) {
        self.end();
    }
}

impl Drop for Kept {
    fn drop(&mut self) {
        for (_, (_, wait)) in self.0.lock().0.drain() {
            wait.abort();
        }
    }
}

impl Kept {
    /// Keep `open`, the names `req` of `requester` left open, as far as there
    /// is room, in place of what its earlier SEARCHes left open under the CIDs
    /// of `req`. A name there is no room to ask anew stays as it was.
    pub(crate) fn keep(
        &self,
        claims: &Arc<Claims>,
        reactor: &Reactor,
        requester: SocketAddr,
        req: &SearchRequest,
        open: Vec<Open>,
    ) -> Option<Waiting> {
        let mut kept = self.0.lock();
        if open.is_empty() && kept.0.is_empty() {
            return None;
        }
        let client = LazyCell::new(|| claims.room.client(requester));
        let waits = FuturesUnordered::new();
        let mut open = open.into_iter().peekable();
        for (cid, name) in &req.queries {
            let Some(Open { cid, name, again }) =
                open.next_if(|o| o.cid == *cid && o.name == *name)
            else {
                kept.end(requester, *cid);
                continue;
            };
            let earlier = kept.0.get(&(requester, cid));
            if earlier.is_some_and(|(earlier, _)| *earlier != name) {
                kept.end(requester, cid);
            }
            let places = 1 + name.as_bytes().len() / NAME_BYTES;
            let Some(room) = client.take(places) else {
                continue;
            };
            let (wait, registration) = AbortHandle::new_pair();
            let question = (name.clone(), wait.clone());
            if let Some((_, wait)) = kept.0.insert((requester, cid), question) {
                wait.abort();
            }
            let asked = Asked {
                kept: Arc::clone(&self.0),
                requester,
                cid,
                name,
                wait,
                _room: room,
            };
            let claimed = asked.claimed(again, Arc::clone(claims), reactor.clone());
            waits.push(Abortable::new(claimed.boxed(), registration));
        }
        (!waits.is_empty()).then_some(Waiting(waits))
    }

    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.0.lock().0.len()
    }
}

impl Asked {
    /// End this question; whether it was still open.
    fn end(&self) -> bool {
        let mut kept = self.kept.lock();
        let open = !self.wait.is_aborted();
        if open {
            kept.end(self.requester, self.cid);
        }
        open
    }

    /// This question, ended, once the source claims the name, `None` once it
    /// gives it up or has been asked [`ASKS`] times more.
    async fn claimed(
        self,
        mut again: Again,
        claims: Arc<Claims>,
        reactor: Reactor,
    ) -> Option<Self> {
        for _ in 0..ASKS {
            if !again.await {
                return None;
            }
            again = match claims.ask(&self.name, self.requester, &reactor) {
                Claim::Yes => return self.end().then_some(self),
                Claim::No => return None,
                Claim::Later(again) => again,
            };
        }
        None
    }
}

/// The names one SEARCH left open.
pub(crate) struct Waiting(FuturesUnordered<Abortable<BoxFuture<'static, Option<Asked>>>>);

impl Waiting {
    /// `answer` the CIDs of the names as they are claimed, those claimed
    /// together in one.
    pub(crate) async fn answered<F: Future<Output = ()>>(self, answer: impl Fn(Vec<u32>) -> F) {
        let names = self.0.len();
        let claimed = self.0.filter_map(|ended| ready(ended.ok().flatten()));
        let answering = claimed.ready_chunks(names).for_each(|asked| {
            let answer = answer(asked.iter().map(|asked| asked.cid).collect());
            answer.map(|()| drop(asked))
        });
        let _ = timeout(SEARCH_WORK_TIME_LIMIT, answering).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::ByteOrder;
    use crate::server_native::CompositeSource;
    use crate::server_native::search::SearchRequest;
    use crate::server_native::search::held::HeldSource;
    use crate::server_native::search_room::PLACES;
    use epics_base_rs::runtime::sync::mpsc;
    use fact_budget::FACT_BUDGET;

    fn asker(port: u16) -> SocketAddr {
        SocketAddr::from(([127, 0, 0, 1], port))
    }

    /// A listener's questions and the answers to them, with the asker each
    /// went to.
    struct Rig {
        source: Arc<HeldSource>,
        claims: Arc<Claims>,
        kept: Kept,
        answered: mpsc::UnboundedSender<(SocketAddr, Vec<u32>)>,
        answers: mpsc::UnboundedReceiver<(SocketAddr, Vec<u32>)>,
    }

    impl Rig {
        fn new() -> Self {
            let source = Arc::new(HeldSource::default());
            let (answered, answers) = mpsc::unbounded_channel();
            Self {
                claims: Arc::new(Claims::new(source.clone())),
                source,
                kept: Kept::default(),
                answered,
                answers,
            }
        }

        /// What a SEARCH leaves open, and the CIDs it is answered at once.
        fn asked(
            &self,
            requester: SocketAddr,
            names: &[(u32, &str)],
        ) -> (Vec<u32>, Option<Waiting>) {
            let reactor = crate::test_reactor();
            let req = SearchRequest {
                seq: 1,
                byte_order: ByteOrder::Little,
                queries: names
                    .iter()
                    .map(|&(cid, name)| (cid, name.into()))
                    .collect(),
                reply_addr: None,
                reply_port: 0,
                must_reply: false,
                protocols: vec![b"tcp".to_vec()],
                consumed: 0,
            };
            let (now, open) = self.claims.decide(&req, requester, &reactor);
            let open = self
                .kept
                .keep(&self.claims, &reactor, requester, &req, open);
            (now, open)
        }

        fn search(&self, requester: SocketAddr, names: &[(u32, &str)]) -> Vec<u32> {
            let (now, open) = self.asked(requester, names);
            if let Some(open) = open {
                let answered = self.answered.clone();
                crate::test_reactor().spawn(open.answered(move |cids| {
                    let _ = answered.send((requester, cids));
                    ready(())
                }));
            }
            now
        }

        async fn answer(&mut self) -> (SocketAddr, Vec<u32>) {
            let answer = timeout(FACT_BUDGET, self.answers.recv()).await;
            answer
                .expect("no answer came")
                .expect("the rig holds a sender")
        }

        /// No question is open and all of their room is given back, by the
        /// work of the ended ones too.
        async fn nothing_is_left(&mut self) {
            self.claims.room.is_whole().await;
            assert_eq!(self.kept.len(), 0);
            assert!(self.answers.try_recv().is_err(), "an answer too many");
        }
    }

    /// Each name of a SEARCH is answered when its source claims it, asked for
    /// it as for a new SEARCH.
    #[epics_macros_rs::epics_test]
    async fn a_kept_name_is_answered_when_its_source_claims_it() {
        let mut rig = Rig::new();
        let names = [(1, "A"), (2, "LATER:x"), (3, "LATER:y"), (4, "LATER:z")];
        assert_eq!(rig.search(asker(1), &names), [1]);
        assert_eq!(rig.kept.len(), 3);
        rig.source.looked_up(&["LATER:x", "LATER:z"], true);
        let (to, mut cids) = rig.answer().await;
        if cids.len() == 1 {
            cids.extend(rig.answer().await.1);
        }
        cids.sort_unstable();
        assert_eq!((to, cids), (asker(1), vec![2, 4]));
        rig.source.looked_up(&["LATER:y"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![3]));
        rig.nothing_is_left().await;
    }

    /// Names claimed together have one answer.
    #[epics_macros_rs::epics_test]
    async fn names_claimed_together_are_answered_in_one() {
        let mut rig = Rig::new();
        let names = [(1, "LATER:x"), (2, "LATER:y"), (3, "LATER:z")];
        let (_, open) = rig.asked(asker(1), &names);
        rig.source
            .looked_up(&["LATER:x", "LATER:y", "LATER:z"], true);
        let answers = Mutex::new(Vec::new());
        let answer = |cids: Vec<u32>| {
            answers.lock().push(cids.len());
            ready(())
        };
        open.expect("three names are open").answered(answer).await;
        assert_eq!(*answers.lock(), [3]);
        rig.nothing_is_left().await;
    }

    /// A repeated SEARCH is the same question, which has one answer.
    #[epics_macros_rs::epics_test]
    async fn a_repeated_search_is_one_question() {
        let mut rig = Rig::new();
        for _ in 0..5 {
            assert!(rig.search(asker(1), &[(1, "LATER:x")]).is_empty());
            assert_eq!(rig.kept.len(), 1);
        }
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// A source ready to be asked again each time is asked [`ASKS`] times.
    #[epics_macros_rs::epics_test]
    async fn a_source_always_ready_is_asked_a_bounded_number_of_times() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "READY:x")]);
        rig.nothing_is_left().await;
        assert_eq!(rig.source.asks(b"READY:"), 1 + ASKS);
    }

    /// A CID searched under another name is answered for that name alone.
    #[epics_macros_rs::epics_test]
    async fn a_cid_is_answered_for_the_name_it_was_searched_for_last() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x")]);
        rig.search(asker(1), &[(1, "LATER:y"), (2, "LATER:x")]);
        assert_eq!(rig.kept.len(), 2);
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![2]));
        rig.source.looked_up(&["LATER:y"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// So it is when one SEARCH has the CID twice.
    #[epics_macros_rs::epics_test]
    async fn a_cid_twice_in_a_search_is_answered_for_its_last_name() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x"), (1, "LATER:y")]);
        assert_eq!(rig.kept.len(), 1);
        rig.source.looked_up(&["LATER:x"], true);
        rig.source.looked_up(&["LATER:y"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// A question ended while its source is asked again has no answer.
    #[epics_macros_rs::epics_test]
    async fn a_question_ended_as_its_source_claims_it_is_not_answered() {
        let mut rig = Rig::new();
        let (_, open) = rig.asked(asker(1), &[(1, "LATER:x"), (2, "LATER:y")]);
        rig.source.looked_up(&["LATER:x", "LATER:y"], true);
        rig.source.at_ask(b"LATER:x", {
            let kept = Arc::clone(&rig.kept.0);
            move || {
                assert_eq!(kept.lock().0.len(), 2);
                kept.lock().end(asker(1), 1);
            }
        });
        let answers = Mutex::new(Vec::new());
        let answer = |cids: Vec<u32>| {
            answers.lock().extend(cids);
            ready(())
        };
        open.expect("two names are open").answered(answer).await;
        assert_eq!(*answers.lock(), [2]);
        rig.nothing_is_left().await;
    }

    /// A question that ended lets the next one of its CID be.
    #[epics_macros_rs::epics_test]
    async fn a_question_that_ended_leaves_its_successor() {
        let mut rig = Rig::new();
        let (_, first) = rig.asked(asker(1), &[(1, "LATER:x")]);
        let ended = Asked {
            kept: Arc::clone(&rig.kept.0),
            requester: asker(1),
            cid: 1,
            name: "LATER:x".into(),
            wait: rig.kept.0.lock().0[&(asker(1), 1)].1.clone(),
            _room: rig.claims.room.client(asker(1)).take(1).unwrap(),
        };
        assert!(ended.end());
        rig.search(asker(1), &[(1, "LATER:y")]);
        drop((ended, first));
        assert_eq!(rig.kept.len(), 1);
        rig.source.looked_up(&["LATER:y"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// A CID searched anew for a name answered or refused at once has no
    /// earlier question left.
    #[epics_macros_rs::epics_test]
    async fn a_cid_answered_at_once_ends_its_earlier_question() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x"), (2, "LATER:x"), (3, "LATER:x")]);
        rig.source.looked_up(&["LATER:no"], false);
        assert_eq!(rig.search(asker(1), &[(1, "A"), (2, "LATER:no")]), [1]);
        assert_eq!(rig.kept.len(), 1);
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![3]));
        rig.nothing_is_left().await;
    }

    /// A name searched again in a full room is asked on for as it was, and a
    /// CID given another name is not.
    #[epics_macros_rs::epics_test]
    async fn a_name_searched_again_in_a_full_room_stays_open() {
        let mut rig = Rig::new();
        let taken = rig.claims.room.taken_but(3);
        let names = [(1, "LATER:x"), (2, "LATER:y"), (3, "LATER:x")];
        rig.search(asker(1), &names);
        let again = [
            (4, "LATER:z"),
            (3, "LATER:z"),
            (1, "LATER:x"),
            (2, "LATER:y"),
        ];
        rig.search(asker(1), &again);
        assert_eq!(rig.kept.len(), 2);
        rig.source
            .looked_up(&["LATER:x", "LATER:y", "LATER:z"], true);
        let mut cids = Vec::new();
        while cids.len() < 2 {
            cids.extend(rig.answer().await.1);
        }
        cids.sort_unstable();
        assert_eq!(cids, [1, 2]);
        drop(taken);
        rig.nothing_is_left().await;
    }

    /// A question that ended has its places until its wait is gone.
    #[epics_macros_rs::epics_test]
    async fn a_question_that_ended_has_its_places_until_it_is_dropped() {
        let mut rig = Rig::new();
        let (_, waiting) = rig.asked(asker(1), &[(1, "LATER:x")]);
        assert_eq!(rig.search(asker(1), &[(1, "A")]), [1]);
        assert_eq!(rig.kept.len(), 0);
        assert_eq!(rig.claims.room.free(), PLACES - 1);
        drop(waiting);
        rig.nothing_is_left().await;
    }

    /// An answer the asker does not take yet holds the places of its names.
    #[epics_macros_rs::epics_test]
    async fn an_answer_has_its_places_until_it_is_sent() {
        let mut rig = Rig::new();
        let (_, waiting) = rig.asked(asker(1), &[(1, "READY:x"), (2, "LATER:x")]);
        rig.source.looked_up(&["LATER:x"], true);
        let sent = Arc::new(tokio::sync::Notify::new());
        let (answered, sending) = (rig.answered.clone(), sent.clone());
        crate::test_reactor().spawn(waiting.unwrap().answered(move |cids| {
            answered.send((asker(1), cids)).unwrap();
            let sending = sending.clone();
            async move { sending.notified().await }
        }));
        assert_eq!(rig.answer().await, (asker(1), vec![2]));
        assert_eq!(rig.kept.len(), 0);
        assert_eq!(rig.claims.room.free(), PLACES - 1);
        sent.notify_one();
        rig.nothing_is_left().await;
    }

    /// Another asker and another CID are other questions.
    #[epics_macros_rs::epics_test]
    async fn each_asker_and_cid_has_its_own_answer() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x"), (2, "LATER:x")]);
        rig.search(asker(2), &[(1, "LATER:x")]);
        assert_eq!(rig.kept.len(), 3);
        rig.source.looked_up(&["LATER:x"], true);
        let mut answers = Vec::new();
        while answers.len() < 3 {
            let (to, cids) = rig.answer().await;
            answers.extend(cids.into_iter().map(|cid| (to, cid)));
        }
        answers.sort_unstable();
        assert_eq!(answers, [(asker(1), 1), (asker(1), 2), (asker(2), 1)]);
        rig.nothing_is_left().await;
    }

    /// A panic of the source over one name leaves the others of its SEARCH
    /// open.
    #[epics_macros_rs::epics_test]
    async fn a_panic_over_one_name_gives_up_that_name_alone() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "PANIC:x"), (2, "LATER:y")]);
        while rig.kept.len() > 1 {
            epics_base_rs::runtime::task::yield_now().await;
        }
        rig.source.looked_up(&["LATER:y"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![2]));
        rig.nothing_is_left().await;
    }

    /// A name one source finds is answered while another still looks it up.
    #[epics_macros_rs::epics_test]
    async fn a_name_found_by_one_of_two_sources_is_answered() {
        let mut rig = Rig::new();
        let both = CompositeSource::new();
        let slow = Arc::new(HeldSource::default());
        both.add_source("slow", slow, 0).unwrap();
        both.add_source("quick", rig.source.clone(), 1).unwrap();
        rig.claims = Arc::new(Claims::new(both));
        rig.search(asker(1), &[(1, "LATER:x")]);
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// So it is when the other panics over it.
    #[epics_macros_rs::epics_test]
    async fn a_name_found_beside_a_source_that_panics_is_answered() {
        let mut rig = Rig::new();
        let both = CompositeSource::new();
        let faulty = Arc::new(HeldSource::panicking());
        both.add_source("faulty", faulty.clone(), 0).unwrap();
        both.add_source("sound", rig.source.clone(), 1).unwrap();
        rig.claims = Arc::new(Claims::new(both));
        rig.search(asker(1), &[(1, "LATER:x")]);
        while faulty.waiting() > 0 {
            epics_base_rs::runtime::task::yield_now().await;
        }
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        rig.nothing_is_left().await;
    }

    /// A name its source gives up has no answer and is asked no more, and one
    /// it refuses when asked again has none either.
    #[epics_macros_rs::epics_test]
    async fn a_name_given_up_is_not_answered() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x"), (2, "GONE:y")]);
        rig.source.looked_up(&["LATER:x"], false);
        rig.nothing_is_left().await;
        assert_eq!(rig.source.asks(b"LATER:"), 2);
        assert_eq!(rig.source.asks(b"GONE:"), 1);
    }

    /// The questions of a listener end with it.
    #[epics_macros_rs::epics_test]
    async fn questions_end_with_their_listener() {
        let mut rig = Rig::new();
        rig.search(asker(1), &[(1, "LATER:x"), (2, "LATER:y")]);
        rig.kept = Kept::default();
        rig.nothing_is_left().await;
        rig.source.looked_up(&["LATER:x", "LATER:y"], true);
        assert_eq!(rig.source.asks(b"LATER:"), 2);
    }

    /// Past the room for names a question is not kept; those that are keep
    /// their place, and a place given back is taken anew.
    #[epics_macros_rs::epics_test]
    async fn a_question_past_the_room_is_dropped() {
        let mut rig = Rig::new();
        let room = Arc::clone(&rig.claims.room);
        let taken = room.taken_but(3);
        let long = format!("LATER:{}", "l".repeat(NAME_BYTES));
        rig.search(asker(1), &[(1, "LATER:x"), (2, "LATER:y")]);
        rig.search(asker(1), &[(3, &long), (4, "LATER:z"), (5, "LATER:late")]);
        assert_eq!(rig.kept.len(), 3);
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![1]));
        let given_back = async {
            while room.free() == 0 {
                epics_base_rs::runtime::task::yield_now().await;
            }
        };
        let given_back = timeout(FACT_BUDGET, given_back).await;
        given_back.expect("the answered name gives its place back");
        rig.search(asker(1), &[(5, "LATER:late")]);
        assert_eq!(rig.kept.len(), 3);
        rig.source
            .looked_up(&["LATER:y", "LATER:z", "LATER:late"], true);
        let mut cids = Vec::new();
        while cids.len() < 3 {
            cids.extend(rig.answer().await.1);
        }
        cids.sort_unstable();
        assert_eq!(cids, [2, 4, 5]);
        drop(taken);
        rig.nothing_is_left().await;
    }

    /// An asker with more names than it gets places for leaves room for the
    /// names of others, on its listener and on circuits, and keeps the names
    /// it has places for when it asks again.
    #[epics_macros_rs::epics_test]
    async fn an_asker_with_many_names_leaves_room_for_others() {
        let mut rig = Rig::new();
        let names: Vec<_> = (0..20_000).map(|n| format!("LATER:{n}")).collect();
        let names: Vec<_> = (0..).zip(names.iter().map(String::as_str)).collect();
        for names in names.chunks(1_000) {
            rig.search(asker(1), names);
        }
        assert_eq!(rig.kept.len(), 16_384);
        rig.search(asker(2), &[(1, "LATER:x")]);
        assert_eq!(rig.kept.len(), 16_385);
        let listener = std::mem::take(&mut rig.kept);
        rig.search(asker(3), &names[..200]);
        assert_eq!(rig.kept.len(), 200);
        let circuit = std::mem::replace(&mut rig.kept, listener);
        rig.search(asker(1), &names[..2]);
        rig.source.looked_up(&["LATER:x"], true);
        assert_eq!(rig.answer().await, (asker(2), vec![1]));
        drop(circuit);
        rig.source.looked_up(&["LATER:0"], true);
        assert_eq!(rig.answer().await, (asker(1), vec![0]));
        rig.kept = Kept::default();
        rig.nothing_is_left().await;
    }

    /// Names searched again are all asked anew, beside an asker with many
    /// names no one has too.
    #[epics_macros_rs::epics_test]
    async fn names_searched_again_are_asked_anew() {
        for dead in [0, 20_000] {
            let mut rig = Rig::new();
            let names: Vec<_> = (0..dead).map(|cid| (cid, "LATER:no")).collect();
            let dead = rig.asked(asker(1), &names);
            let names: Vec<_> = (0..3_000).map(|cid| (cid, "LATER:x")).collect();
            let first = rig.asked(asker(2), &names);
            let (_, again) = rig.asked(asker(2), &names);
            assert_eq!(again.as_ref().map(|again| again.0.len()), Some(3_000));
            drop((dead, first, again));
            rig.nothing_is_left().await;
        }
    }

    /// A name searched again takes a place more until its earlier question is
    /// gone. Where the asker may hold no more, that question stays open.
    #[epics_macros_rs::epics_test]
    async fn an_asker_at_its_bound_keeps_all_its_names() {
        for (count, anew) in [(100, 100), (101, 99), (200, 0)] {
            let mut rig = Rig::new();
            let names: Vec<_> = (0..count).map(|cid| (cid, "LATER:x")).collect();
            let (_, first) = rig.asked(asker(1), &names);
            let taken = rig.claims.room.taken_but(6_000);
            let (_, again) = rig.asked(asker(1), &names);
            assert_eq!(again.as_ref().map_or(0, |again| again.0.len()), anew);
            rig.source.looked_up(&["LATER:x"], true);
            let answers = Mutex::new(Vec::new());
            for waiting in [first, again].into_iter().flatten() {
                let answer = |cids: Vec<u32>| {
                    answers.lock().extend(cids);
                    ready(())
                };
                waiting.answered(answer).await;
            }
            let mut answers = answers.into_inner();
            answers.sort_unstable();
            assert_eq!(answers, (0..count).collect::<Vec<_>>());
            drop(taken);
            rig.nothing_is_left().await;
        }
    }

    /// Questions that ended count while their places are held, so an asker
    /// that takes no answer and searches the same CIDs for ever new names
    /// leaves room for others.
    #[epics_macros_rs::epics_test]
    async fn an_asker_that_reads_nothing_leaves_room_for_others() {
        let mut rig = Rig::new();
        let names: Vec<_> = (0..40_000).map(|n| format!("LATER:{n}")).collect();
        let ask = |names: &[String]| {
            let names: Vec<_> = (0..).zip(names.iter().map(String::as_str)).collect();
            rig.asked(asker(1), &names).1
        };
        let held: Vec<_> = names.chunks(100).map(ask).collect();
        assert_eq!(rig.claims.room.free(), PLACES - 16_384);
        let names: Vec<_> = (0..200).map(|cid| (cid, "LATER:x")).collect();
        let (_, other) = rig.asked(asker(2), &names);
        assert_eq!(other.as_ref().map(|other| other.0.len()), Some(200));
        drop((held, other));
        rig.nothing_is_left().await;
    }

    /// A question ends [`SEARCH_WORK_TIME_LIMIT`] after its SEARCH.
    #[cfg(tokio_backend)]
    #[tokio::test(start_paused = true)]
    async fn a_question_ends_at_its_age() {
        let mut rig = Rig::new();
        let (_, open) = rig.asked(asker(1), &[(1, "LATER:x")]);
        let asked = tokio::time::Instant::now();
        let open = open.expect("the name is open");
        open.answered(|_| std::future::ready(())).await;
        assert_eq!(asked.elapsed().as_secs(), SEARCH_WORK_TIME_LIMIT.as_secs());
        rig.nothing_is_left().await;
    }
}
