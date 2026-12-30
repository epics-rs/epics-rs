//! The compiled `pf4.st` on `pf4common.db`/`pf4bank.db` and four `bo`
//! hardware bits: the `{BP}{Bn}` monitors, `displayBit` as a NoMon output,
//! and the `bankctl` 3→2→1 cascade through its own posts
//! (`pf4.st:386-450`). The hand port's cases, on C's states.

#[cfg(tokio_backend)]
use crate::guarded_motor;
use epics_base_rs::runtime::{select, sync, task};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::event_queue::events_per_que;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::{EpicsValue, WallTime};
#[cfg(tokio_backend)]
use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_SEARCH, CaHeader, ECA_NORMAL};
#[cfg(tokio_backend)]
use epics_ca_rs::server::CaServer;
use epics_seq_rs::c::CSrc;
use epics_seq_rs::{
    ActionFn, ChId, ChanCell, EfId, EventFn, NOEVFLAG, PrimType, ProgOptions, ProgramVars,
    SEQ_MAGIC, SeqChan, SeqProgram, SeqSs, SeqState, SeqThreadId, SeqVar, SsFn, StateOptions,
    StateSet, VarModel, bit_set, nwords, seq, seq_current_state, seq_stop,
};
use fact_budget::FACT_BUDGET;
use optics_rs::snl::pf4::{RecalcFilters, numInArray, pf4};
use raw_ca::scripted::Server;
use std::cell::Cell;
use std::collections::{BTreeMap, HashMap};
#[cfg(tokio_backend)]
use std::io::{Read, Write};
#[cfg(tokio_backend)]
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, LazyLock, Mutex};
use std::task::Poll;
use std::time::{Duration, SystemTime};

const DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/");
const HW: &str = r#"
record(bo, "PF:A1") {}
record(bo, "PF:A2") {}
record(bo, "PF:A3") {}
record(bo, "PF:A4") {}
record(ao, "PF:mono") { field(VAL, "10") }
"#;

fn macros(kv: &[(&str, &str)]) -> HashMap<String, String> {
    kv.iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

/// `pf4` with `args`, its state `links` keeping [`KNOWN`], and its looks,
/// there and as `idle` begins, only when [`LOOK`] lets them. That is told of
/// the events it takes of blade 1 and gets of its [`MARK`].
fn seq_pf4(args: &str, ioc: &Arc<PvDatabase>) -> SeqThreadId {
    macro_rules! told {
        ($var:literal, $tells:ident) => {
            ($var, |vars| {
                $tells();
                let mut chans = pf4.chan.iter();
                (chans.find(|ch| ch.var_name == $var).unwrap().var)(vars)
            })
        };
    }
    macro_rules! state {
        ($name:literal) => {{
            let mut states = pf4.ss.iter().flat_map(|ss| ss.states);
            states.find(|st| st.state_name == $name).unwrap()
        }};
    }
    let arg = |name| args.split(',').find_map(|arg| arg.strip_prefix(name));
    let [p, h, b] = ["P=", "H=", "B="].map(|name| arg(name).unwrap());
    let mark = format!("{p}{h}mark{b}");
    KNOWN.lock().unwrap().insert(mark, Known::default());
    let prog = with_looks(
        &pf4,
        |env, trn, next| {
            let links = state!("links").event_func;
            links_looks(pf4.chan, links, |vars| vars.linked.get(), env, trn, next)
        },
        |env, trn, pnst| {
            let _turn = TURN.lock().unwrap();
            (state!("links").action_func)(env, trn, pnst)
        },
        |env, trn, next| {
            let mut chans = pf4.chan.iter();
            let mono = chans.find(|ch| ch.var_name == "monoenergy").unwrap().ef_id;
            let turn = TURN.lock().unwrap();
            let steps = env.ef_test(mono);
            let fires = (state!("idle").event_func)(env, trn, next);
            drop(turn);
            if steps && !env.ef_test(mono) {
                FOLLOWS.comes();
            }
            fires
        },
        |env| {
            let vars = env.var();
            let puts = vars.bankTo.get() != 0 || vars.energytimeout.get() > 0.0;
            idle_begins(env, vars.monoenergy.get(), puts || vars.bankctl.get() > 1);
            let held = FOLLOWS.holds_one();
            if held {
                FOLLOWS.comes();
            }
            look(|| state!("idle").entry_func.unwrap()(env));
            idle_has_looked(pf4.chan, |vars| vars.linked.get(), env);
            if held {
                FOLLOWS.comes();
            }
        },
        [
            told!("b1", takes_blade_1),
            ("selectenergy", |vars| {
                if *SELECT_WAITS.lock().unwrap() {
                    return &*SELECT_TO_COME;
                }
                let mut chans = pf4.chan.iter();
                (chans.find(|ch| ch.var_name == "selectenergy").unwrap().var)(vars)
            }),
        ],
    );
    seq(prog, args, 0, ioc).expect("pf4 starts")
}

/// `links` takes no inputs while `idle` goes through its clauses. pf4.st has no
/// such lock: it can see one of two there, behind the clause that serves the
/// other first, and then serves the later one first.
static TURN: Mutex<()> = Mutex::new(());

/// While it is set, the program's wait of 10 s for blade 4 has no end.
static WAITS_FOR_BLADE_4: AtomicBool = AtomicBool::new(false);

/// While it is set, what comes for `selectenergy` is not seen by the program.
static SELECT_WAITS: Mutex<bool> = Mutex::new(false);
static SELECT_TO_COME: LazyLock<SeqVar<i32>> = LazyLock::new(|| SeqVar::new(0));

type CellOf<V> = fn(&V) -> &dyn ChanCell;

fn with_looks<V>(
    prog: &'static SeqProgram<V>,
    links: EventFn<V>,
    links_takes: ActionFn<V>,
    idle: EventFn<V>,
    idle_begins: SsFn<V>,
    cells: [(&str, CellOf<V>); 2],
) -> &'static SeqProgram<V> {
    let mark = SeqChan {
        ch_name: Some("{P}{H}mark{B}"),
        var: |_| {
            the_mark_comes();
            &*MARK_IS
        },
        var_name: "mark",
        var_type: PrimType::Double,
        count: 1,
        event_num: prog.num_ev_flags + 1 + prog.chan.len() as u32,
        ef_id: NOEVFLAG,
        monitored: true,
        queue_size: 0,
        queue_index: 0,
    };
    let mask = |st: &'static SeqState<V>| {
        let mut mask = st.event_mask.to_vec();
        mask.resize(nwords(mark.event_num), 0);
        if st.state_name == "links" {
            bit_set(&mut mask, mark.event_num);
        }
        mask.leak()
    };
    let chan = |ch: &'static SeqChan<V>| SeqChan {
        var: cells
            .iter()
            .find(|(name, _)| *name == ch.var_name)
            .map_or(ch.var, |(_, cell)| *cell),
        ..*ch
    };
    let state = |st: &'static SeqState<V>| SeqState {
        event_func: match st.state_name {
            "links" => links,
            "idle" => idle,
            _ => st.event_func,
        },
        action_func: match st.state_name {
            "links" => links_takes,
            _ => st.action_func,
        },
        entry_func: match st.state_name {
            "idle" => Some(idle_begins),
            _ => st.entry_func,
        },
        event_mask: mask(st),
        ..*st
    };
    let ss = |ss: &'static SeqSs<V>| SeqSs {
        states: ss.states.iter().map(state).collect::<Vec<_>>().leak(),
        ..*ss
    };
    let states = prog.ss.iter().map(ss).collect::<Vec<_>>().leak();
    let chans = prog.chan.iter().map(chan).chain([mark]);
    Box::leak(Box::new(SeqProgram {
        chan: chans.collect::<Vec<_>>().leak(),
        ss: states,
        vars: match prog.vars {
            VarModel::Static(vars) => VarModel::Static(vars),
            VarModel::Reentrant => VarModel::Reentrant,
            VarModel::Safe => VarModel::Safe,
        },
        ..*prog
    }))
}

/// A place where a thread waits while a test holds it there: how often it has
/// come, and how many times it may go on.
struct Stop(Mutex<(u32, u32)>, Condvar);

/// The program before it follows the mono, and then before and after its look
/// as `idle` begins again.
static FOLLOWS: Stop = Stop::new();
/// The events of all programs, at one of [`start_other`].
static EVENTS: Stop = Stop::new();

impl Stop {
    const fn new() -> Self {
        Stop(Mutex::new((0, u32::MAX)), Condvar::new())
    }

    fn comes(&self) {
        let mut at = self.0.lock().unwrap();
        at.0 += 1;
        let n = at.0;
        drop(self.1.wait_while(at, |at| n > at.1).unwrap());
    }

    fn holds(&self) {
        *self.0.lock().unwrap() = (0, 0);
    }

    fn holds_one(&self) -> bool {
        let at = self.0.lock().unwrap();
        at.0 > 0 && at.1 < u32::MAX
    }

    fn lets(&self, times: u32) {
        self.0.lock().unwrap().1 = times;
        self.1.notify_all();
    }

    async fn has_come(&self, times: u32) {
        let come = async || self.0.lock().unwrap().0 >= times;
        assert!(once(come, true).await);
    }
}

#[derive(Clone)]
struct OtherVars(SeqVar<f64>);

impl ProgramVars for OtherVars {
    fn zeroed() -> Self {
        OtherVars(SeqVar::new(0.0))
    }
}

/// Another program of the IOC, once its monitors of `PF:other0` to the `n`th
/// have come.
async fn start_other(ioc: &Arc<PvDatabase>, n: u32) -> SeqThreadId {
    static HEARD: Mutex<bool> = Mutex::new(false);
    let chan = |i: u32| SeqChan::<OtherVars> {
        ch_name: Some(format!("PF:other{i}").leak()),
        var: |vars| {
            EVENTS.comes();
            &vars.0
        },
        var_name: "other",
        var_type: PrimType::Double,
        count: 1,
        event_num: n + 1 + i,
        ef_id: EfId(1 + i),
        monitored: true,
        queue_size: 0,
        queue_index: 0,
    };
    let state = SeqState {
        state_name: "watches",
        action_func: |_, _, _| (),
        event_func: |env, _, _| {
            let mut flags = (1..=env.pv_channel_count()).map(EfId);
            *HEARD.lock().unwrap() = flags.all(|ef| env.ef_test(ef));
            false
        },
        entry_func: None,
        exit_func: None,
        event_mask: vec![!0; nwords(2 * n)].leak(),
        options: StateOptions::new(0),
    };
    let ss = SeqSs {
        ss_name: "other",
        states: vec![state].leak(),
    };
    let prog = SeqProgram {
        magic: SEQ_MAGIC,
        prog_name: "other",
        chan: (0..n).map(chan).collect::<Vec<_>>().leak(),
        ss: vec![ss].leak(),
        vars: VarModel::Reentrant,
        params: "",
        num_ev_flags: n,
        options: ProgOptions::new(0),
        init_func: |_| (),
        entry_func: None,
        exit_func: None,
        num_queues: 0,
    };
    let tid = seq(Box::leak(Box::new(prog)), "", 0, ioc).expect("the other program starts");
    assert!(once(async || *HEARD.lock().unwrap(), true).await);
    tid
}

/// An event of this record comes behind those of all that was put before it,
/// in whichever queue of the program they are.
/// Nothing in the program is for it, so only its event brings its time.
const MARK: &str = "PF:pf:markA";
const MARKS: &str = r#"
record(ao, "PF:pf:markA") {}
record(ao, "PF:pf:markB") {}
"#;
static MARK_IS: LazyLock<SeqVar<f64>> = LazyLock::new(|| SeqVar::new(0.0));

#[derive(Clone, Copy, PartialEq)]
enum Link {
    Away,
    /// And its first event, which is no request, not taken yet.
    Up,
    Heard,
}

/// What a program knew as `links` last looked and had nothing to do.
#[derive(Default)]
struct Known {
    pvs: Vec<(String, Link)>,
    /// The time of the mark behind which `links` is to look.
    mark: Option<WallTime>,
    /// That of the last mark, behind which it has.
    told: Option<WallTime>,
}

/// By the mark of the program.
static KNOWN: Mutex<BTreeMap<String, Known>> = Mutex::new(BTreeMap::new());

/// `linked`'s bit for each operator's input; the others have none.
const INPUTS: [(&str, i32); 8] = [
    ("b1", 1),
    ("b2", 2),
    ("b3", 4),
    ("b4", 8),
    ("filpos", 16),
    ("localPosted", 32),
    ("monoPosted", 64),
    ("bankctl", 128),
];

fn has_come(var: &str, linked: i32) -> bool {
    let input = INPUTS.iter().find(|(name, _)| *name == var);
    input.is_none_or(|(_, bit)| linked & bit != 0)
}

fn pv_name<V: ProgramVars>(env: &StateSet<V>, ch: ChId) -> String {
    let name = env.pv_name(ch);
    name.with_c_bytes(|n| String::from_utf8_lossy(n).into())
}

/// The program has taken all that was put to `ioc` before this: also in a put
/// that is held, with its bank off, or while it waits for another IOC.
async fn is_told(ioc: &PvDatabase, mark: &str) {
    let at = WallTime::now();
    KNOWN.lock().unwrap().get_mut(mark).unwrap().mark = Some(at);
    event(ioc, mark, EpicsValue::Double(0.0), at);
    let told = async || KNOWN.lock().unwrap()[mark].told;
    assert_eq!(once(told, Some(at)).await, Some(at), "{mark}");
}

/// By pv, what the program's variable had as `links` last looked and had
/// nothing to do: from an event, or from a put of the program itself.
static HEARD: Mutex<BTreeMap<String, f64>> = Mutex::new(BTreeMap::new());

async fn is_heard(pv: &str, v: &EpicsValue) {
    let heard = async || HEARD.lock().unwrap().get(pv).copied();
    assert_eq!(once(heard, v.to_f64()).await, v.to_f64(), "{pv}");
}

fn links_looks<V: ProgramVars>(
    chan: &[SeqChan<V>],
    links: EventFn<V>,
    linked: fn(&V) -> i32,
    env: &StateSet<V>,
    trn: &mut usize,
    next: &mut usize,
) -> bool {
    // Before `links` compares: one lost since then wakes it again.
    let up = (0..).map(ChId).zip(chan);
    let up: Vec<_> = up.map(|(ch, _)| env.pv_connected(ch)).collect();
    let mark = ChId(chan.len() as u32);
    let told = env.pv_time_stamp(mark);
    if look(|| links(env, trn, next)) {
        let ends_the_wait = *trn == 1 && !has_come("b4", linked(env.var()));
        if !(ends_the_wait && WAITS_FOR_BLADE_4.load(Ordering::Relaxed)) {
            return true;
        }
    }
    {
        let mut heard = HEARD.lock().unwrap();
        for (ch, chan) in (0..).map(ChId).zip(chan) {
            let v = (chan.var)(env.var()).load(1).to_f64();
            // With its flag set there is an event to take, which wakes `links`.
            if let Some(v) = v
                && chan.ef_id != NOEVFLAG
                && !env.ef_test(chan.ef_id)
            {
                heard.insert(pv_name(env, ch), v);
            }
        }
    }
    let mut known = KNOWN.lock().unwrap();
    let known = known.get_mut(&pv_name(env, mark)).unwrap();
    if known.mark == Some(told) {
        known.mark = None;
        // Its first `when`, which looks: the look of the other state set that
        // may be under way has ended then.
        (*trn, *next) = (0, 1);
        return true;
    }
    let linked = linked(env.var());
    let pvs = (0..).map(ChId).zip(chan).zip(up);
    let pvs = pvs.map(|((ch, chan), up)| {
        let link = match up {
            false => Link::Away,
            true if has_come(chan.var_name, linked) => Link::Heard,
            true => Link::Up,
        };
        (pv_name(env, ch), link)
    });
    known.pvs = pvs.collect();
    known.told = Some(told);
    false
}

/// It may have taken a first event before `links` found it.
fn idle_has_looked<V: ProgramVars>(chan: &[SeqChan<V>], linked: fn(&V) -> i32, env: &StateSet<V>) {
    let mark = pv_name(env, ChId(chan.len() as u32));
    let mut known = KNOWN.lock().unwrap();
    let linked = linked(env.var());
    for ((_, link), chan) in known.get_mut(&mark).unwrap().pvs.iter_mut().zip(chan) {
        if *link == Link::Up && has_come(chan.var_name, linked) {
            *link = Link::Heard;
        }
    }
}

/// The look of the program that a test holds. The mark is behind all that the
/// look is to find.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Look {
    Free,
    /// Not begun, until so many marks have come.
    Waits(usize),
    /// The same, until one has, for a look that is held at blade 1.
    Fills,
    /// The mark has come.
    Begins,
    /// It takes blade 1's events: E:local and fPos are behind it, the other
    /// blades, `useMono` and the bank before it.
    AtBlade1,
    /// It goes on there, and what was put meanwhile comes between two events.
    Lets(u32),
    /// The mark has come behind that,
    Come,
    /// and the look is still at blade 1.
    Held,
}

/// And how many looks are under way.
static LOOK: (Mutex<(Look, u32)>, Condvar) = (Mutex::new((Look::Free, 0)), Condvar::new());

/// `takes` the program's events, once they may be looked at.
fn look<T>(takes: impl FnOnce() -> T) -> T {
    let shut = |look: &mut (Look, u32)| matches!(look.0, Look::Waits(_) | Look::Fills);
    let look = LOOK.0.lock().unwrap();
    LOOK.1.wait_while(look, shut).unwrap().1 += 1;
    let taken = takes();
    LOOK.0.lock().unwrap().1 -= 1;
    taken
}

#[derive(Default)]
struct Idle {
    /// The program's event flags as `idle` last began.
    flags: Vec<bool>,
    /// How often it has begun with these, one time after the other, and owed
    /// nothing.
    rests: u32,
    begun: u32,
    /// The mono's value then.
    mono: f64,
}

/// By the bank of the program.
static IDLE: Mutex<BTreeMap<String, Idle>> = Mutex::new(BTreeMap::new());

fn idle_begins<V: ProgramVars>(env: &StateSet<V>, mono: f64, owes: bool) {
    let bank = pf4.chan.iter().position(|ch| ch.var_name == "bankctl");
    let bank = pv_name(env, ChId(bank.unwrap() as u32));
    let flags = (1..=pf4.num_ev_flags).map(|n| env.ef_test(EfId(n)));
    let flags: Vec<_> = flags.collect();
    let mut idle = IDLE.lock().unwrap();
    let idle = idle.entry(bank).or_default();
    idle.rests = match owes {
        true => 0,
        false if idle.flags == flags => idle.rests + 1,
        false => 1,
    };
    idle.flags = flags;
    idle.begun += 1;
    idle.mono = mono;
}

/// `bank`'s program has served all it has heard of, and will not put the bank
/// of itself. Each time `idle` begins it looks, and then serves one flag.
async fn rests(bank: &str) {
    if let Some(idle) = IDLE.lock().unwrap().get_mut(bank) {
        idle.rests = 0;
    }
    let times = || IDLE.lock().unwrap().get(bank).map_or(0, |idle| idle.rests);
    let rests = once(async || times() >= 3, true).await;
    assert!(rests, "{bank} is not at rest in {FACT_BUDGET:?}");
}

/// All that was put before this.
async fn is_served(ioc: &PvDatabase) {
    is_told(ioc, MARK).await;
    rests(BANK_ON.0).await;
}

/// Bank `b` is on and has answered the energies put before this, also while the
/// mono moves on: `idle` serves nothing before an energy but the bank's own put
/// and `debug`.
async fn has_answered(ioc: &PvDatabase, b: &str) {
    is_told(ioc, &format!("PF:pf:mark{b}")).await;
    let begun = || IDLE.lock().unwrap()[&format!("PF:pf:bank{b}")].begun;
    let served = begun() + 4;
    assert!(once(async || begun() >= served, true).await, "bank {b}");
}

/// The program gets the mark.
fn the_mark_comes() {
    let look = &mut LOOK.0.lock().unwrap().0;
    *look = match *look {
        Look::Waits(1) => Look::Free,
        Look::Waits(n) => Look::Waits(n - 1),
        Look::Fills => Look::Begins,
        Look::Lets(_) => Look::Come,
        look => look,
    };
    LOOK.1.notify_all();
}

/// The program takes an event of blade 1. It has its lock here, and no other
/// event can come before it has let it go.
fn takes_blade_1() {
    let mut look = LOOK.0.lock().unwrap();
    if look.0 == Look::Begins {
        look.0 = Look::AtBlade1;
        let held = |look: &mut (Look, u32)| look.0 == Look::AtBlade1;
        look = LOOK.1.wait_while(look, held).unwrap();
    }
    match look.0 {
        Look::Lets(n) => {
            look.0 = Look::Lets(n + 1);
            drop(look);
            // not-a-wait: whoever brings the events comes to the lock in it,
            // and is the next to have it.
            std::thread::sleep(Duration::from_millis(1 << n.min(8)));
        }
        Look::Come => look.0 = Look::Held,
        _ => {}
    }
}

/// Where [`KNOWN`] has the channels `pvs` names. With 48 programs a wait
/// that looks for them each time takes the thread that serves their IOCs.
#[cfg(tokio_backend)]
async fn channels(pvs: impl Fn(&str) -> bool) -> Vec<(String, usize)> {
    let looked = async || {
        let known = KNOWN.lock().unwrap();
        known.values().all(|known| !known.pvs.is_empty())
    };
    assert!(once(looked, true).await, "a program has not looked");
    let mut its = Vec::new();
    for (mark, known) in KNOWN.lock().unwrap().iter() {
        let named = known.pvs.iter().enumerate().filter(|(_, (pv, _))| pvs(pv));
        its.extend(named.map(|(at, _)| (mark.clone(), at)));
    }
    its
}

/// `goes` takes the IOC that serves `pvs` away. `links` knows an outage only
/// by finding them disconnected, so nothing brings the IOC back before that.
#[cfg(tokio_backend)]
async fn seen_to_go(pvs: impl Fn(&str) -> bool, goes: impl AsyncFnOnce()) {
    let its = channels(pvs).await;
    let linked = || -> Vec<String> {
        let known = KNOWN.lock().unwrap();
        let its = its.iter().map(|(mark, at)| &known[mark].pvs[*at]);
        let linked = its.filter(|(_, link)| *link != Link::Away);
        linked.map(|(pv, _)| pv.clone()).collect()
    };
    assert!(
        once(async || !linked().is_empty(), true).await,
        "`links` has not seen the IOC come in {FACT_BUDGET:?}"
    );
    goes().await;
    assert!(
        once(async || linked().is_empty(), true).await,
        "`links` has not seen the loss of {:?} in {FACT_BUDGET:?}",
        linked()
    );
}

/// The program on the IOC; the scan owner keeps the scan threads up.
struct Pf4 {
    ioc: Arc<PvDatabase>,
    _scan: ScanOwner,
    tid: SeqThreadId,
}

/// Bank A with Al 0.2 mm and Ti 0.02 mm, the other two empty, switched on.
async fn boot() -> Pf4 {
    boot_with("").await
}

/// [`boot`], with `extra` loaded after the bank.
async fn boot_with(extra: &str) -> Pf4 {
    boot_on(HW, extra).await
}

/// [`boot_with`] on the hardware records `hw`.
async fn boot_on(hw: &str, extra: &str) -> Pf4 {
    let (ioc, scan) = pf4_ioc(IocBuilder::new(), hw, extra).await;
    let tid = start(&ioc, "A");
    assert!(is_off(tid).await);
    put(&ioc, "PF:pf:f1A", EpicsValue::Double(0.2)).await;
    put(&ioc, "PF:pf:f2A", EpicsValue::Double(0.02)).await;
    put(&ioc, "PF:pf:f3A", EpicsValue::Double(0.0)).await;
    put(&ioc, "PF:pf:f4A", EpicsValue::Double(0.0)).await;
    put(&ioc, "PF:pf:Z2A", EpicsValue::Enum(1)).await;
    put(&ioc, "PF:pf:bankA", EpicsValue::Enum(1)).await;
    is_served(&ioc).await;
    Pf4 {
        ioc,
        _scan: scan,
        tid,
    }
}

/// Bank `b`'s program, on the hardware bits `PF:{b}1`..`PF:{b}4`.
fn start(ioc: &Arc<PvDatabase>, b: &str) -> SeqThreadId {
    start_on(ioc, b, "PF:mono")
}

/// [`start`], with the energy of `mono`.
fn start_on(ioc: &Arc<PvDatabase>, b: &str, mono: &str) -> SeqThreadId {
    let args = format!("P=PF:,H=pf:,B={b},BP=PF:,B1={b}1,B2={b}2,B3={b}3,B4={b}4,M={mono}");
    seq_pf4(&args, ioc)
}

/// The records of both banks on `builder`, no program running.
async fn pf4_ioc(builder: IocBuilder, hw: &str, extra: &str) -> (Arc<PvDatabase>, ScanOwner) {
    let ioc = with_banks(builder, "PF:", hw, extra)
        .build_served()
        .await
        .unwrap()
        .0;
    let scan = ScanOwner::start(ioc.clone());
    (ioc, scan)
}

/// `builder` with `hw`, both banks and `extra`, all under `p`.
fn with_banks(builder: IocBuilder, p: &str, hw: &str, extra: &str) -> IocBuilder {
    let of = |more: &[(&str, &str)]| macros(&[&[("P", p), ("H", "pf:")], more].concat());
    let at_p = |records: &str| records.replace("PF:", p);
    builder
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(&at_p(hw), &macros(&[]))
        .unwrap()
        .db_file(&format!("{DB}pf4common.db"), &of(&[("A", "A"), ("B", "B")]))
        .unwrap()
        .db_file(&format!("{DB}pf4bank.db"), &of(&[("B", "A")]))
        .unwrap()
        .db_file(&format!("{DB}pf4bank.db"), &of(&[("B", "B")]))
        .unwrap()
        .db_string(&at_p(&(MARKS.to_owned() + extra)), &macros(&[]))
        .unwrap()
}

/// What is not to be has had its time.
async fn nothing_comes() {
    // absence-window: ten rounds of the program's `idle`.
    task::sleep(Duration::from_secs(1)).await;
}

/// The program is in `bankOff`, where it waits for its bank to go on.
async fn is_off(tid: SeqThreadId) -> bool {
    once(async || seq_current_state(tid) == Some("bankOff"), true).await
}

async fn put(ioc: &PvDatabase, pv: &str, v: EpicsValue) {
    let (rec, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    ioc.put_record_field_from_ca(rec, field, v).await.unwrap();
}

async fn f64_of(ioc: &PvDatabase, pv: &str) -> f64 {
    ioc.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn string_of(ioc: &PvDatabase, pv: &str) -> String {
    match ioc.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.to_string(),
        v => format!("{v:?}"),
    }
}

/// `RecalcFilters` as `bankControl` calls it for the booted bank: the
/// transmissions, and the bit patterns for `numInArray`.
fn bank() -> ([f64; 16], SeqVar<[i16; 16]>) {
    let (bits, xmit) = (SeqVar::new([0i16; 16]), SeqVar::new([0.0; 16]));
    RecalcFilters(
        10.0, &bits, &xmit, 0, 3, 0, 1, 0, 0, 0.2, 0.02, 0.0, 0.0, "", "", "", "",
    );
    (xmit.get(), bits)
}

/// Switching the bank on goes `bankOff` → `recalcBank` → 3 (labels) → 2
/// (`trans`) → 1, each step taken from the `bankctl` post of the one before.
#[epics_base_rs::epics_test]
async fn switching_the_bank_on_runs_3_2_1() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    assert_eq!(f64_of(&f.ioc, "PF:pf:bankA").await, 1.0);
    assert_eq!(string_of(&f.ioc, "PF:pf:fPosA.ZRST").await, "1.000e+00");
    // Al 0.2 mm and Ti 0.02 mm both in, C's `%.3e`.
    assert_eq!(string_of(&f.ioc, "PF:pf:fPosA.FFST").await, "9.263e-02");
    assert_eq!(f64_of(&f.ioc, "PF:pf:transA").await, 1.0);
    seq_stop(f.tid);
}

/// `{BP}{Bn}` is monitored: a hardware bit set from outside shows on
/// `displayBit` and moves `fPos` to the position holding its pattern.
///
/// With the bank on, C runs `filterPos` without end (every label write posts
/// `fPos`), and a bit put landing in its 0.2 s sleep is written back and its
/// flag cleared. `recalcBank`'s `bankctl` 3 runs past that clear, so the bit
/// is set from `bankA`'s forward link there.
#[epics_base_rs::epics_test]
async fn a_hardware_bit_sets_display_bit_and_fpos() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(KICK_A2).await;
    let (xmit, bits) = bank();
    let pos = numInArray(16, &bits, 2) as usize;
    // `trans` is put by bankControl 2, after filterBits puts `fPos`.
    let want = (pos as f64, 1.0, 1.0, xmit[pos]);
    let mut got = (0.0, 0.0, 0.0, 0.0);
    for _ in 0..100 {
        got = (
            f64_of(&f.ioc, "PF:pf:fPosA").await,
            f64_of(&f.ioc, "PF:pf:displayBit2A").await,
            f64_of(&f.ioc, "PF:A2").await,
            f64_of(&f.ioc, "PF:pf:transA").await,
        );
        if got == want {
            break;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
    assert_eq!(got, want, "fPosA, displayBit2A, A2, transA");
    seq_stop(f.tid);
}

/// `PF:A2` 1 whenever `bankA` is written 3.
const KICK_A2: &str = r#"
record(mbbo, "PF:pf:bankA") { field(FLNK, "PF:kick") }
record(calcout, "PF:kick") {
    field(INPA, "PF:pf:bankA NPP")
    field(CALC, "A=3")
    field(OOPT, "When Non-zero")
    field(OUT, "PF:A2 PP")
}
"#;

/// An `fPos` past 15, which the mbbo takes with an INVALID alarm, selects
/// nothing in `filterPos` or `bankControl` 2, and a later position still
/// moves the blades.
///
/// C defect fixed: C read `bits[16]`/`xmit[16]` and put `1 << 16`.
#[epics_base_rs::epics_test]
async fn an_fpos_past_15_selects_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(16)).await;
    is_served(&f.ioc).await;
    for b in ["PF:A1", "PF:A2", "PF:A3", "PF:A4"] {
        assert_eq!(f64_of(&f.ioc, b).await, 0.0, "{b}");
    }
    put(&f.ioc, "PF:pf:bankA", EpicsValue::Enum(2)).await;
    is_served(&f.ioc).await;
    assert_eq!(f64_of(&f.ioc, "PF:pf:bankA").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "PF:pf:transA").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "PF:pf:bitFlagA").await, 1.0);
    let (xmit, bits) = bank();
    let pos = numInArray(16, &bits, 2);
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(pos as u16)).await;
    is_served(&f.ioc).await;
    assert_eq!(f64_of(&f.ioc, "PF:A2").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "PF:pf:transA").await, xmit[pos as usize]);
    seq_stop(f.tid);
}

/// The hardware bits as a pattern, `PF:A1` the low bit.
async fn blades(ioc: &PvDatabase) -> i16 {
    let mut b = 0;
    for i in 0..4 {
        b |= (f64_of(ioc, &format!("PF:A{}", i + 1)).await as i16) << i;
    }
    b
}

/// An `fPos` past 15 landing in `filterPos`'s `FILTER_WAIT` sleep: the pass
/// in progress finishes on the position it started with, and a later
/// position still moves the blades.
#[epics_base_rs::epics_test]
async fn an_fpos_past_15_during_the_sleep_leaves_the_pass_whole() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    let (_, bits) = bank();
    let p1 = numInArray(16, &bits, 3);
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(p1 as u16)).await;
    assert_eq!(once(async || blades(&f.ioc).await, 3).await, 3);
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(16)).await;
    is_served(&f.ioc).await;
    let after_p1 = blades(&f.ioc).await;
    let p2 = numInArray(16, &bits, 2);
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(p2 as u16)).await;
    is_served(&f.ioc).await;
    let after_p2 = blades(&f.ioc).await;
    seq_stop(f.tid);
    assert_eq!(after_p1, 3, "the pass for p1 {p1} finished whole");
    assert_eq!(after_p2, 2, "p2 {p2} still moves the blades");
}

/// `OtherShow` fills `E`/`T` with the species' table padded by its last
/// entry; an `E` of NELM 400 takes the 300 the arrays hold.
///
/// C defects fixed: C passed NELM as the count, past `showEnergy[300]`; and
/// with the bank on C never reached the clause (see
/// [`a_repost_of_the_current_position_no_longer_reputs_the_blades`]).
#[epics_base_rs::epics_test]
async fn other_show_fills_at_most_the_300_entry_arrays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(r#"record(waveform, "PF:pf:E") { field(NELM, "400") }"#).await;
    put(&f.ioc, "PF:pf:OtherShow", EpicsValue::String("Cu".into())).await;
    is_served(&f.ioc).await;
    let cu = optics_rs::data::chantler::find_material("Cu").unwrap();
    let EpicsValue::FloatArray(e) = f.ioc.get_pv("PF:pf:E").unwrap() else {
        panic!("E is FTVL FLOAT");
    };
    assert_eq!(e.len(), 300);
    assert_eq!(&e[..cu.kev.len()], cu.kev);
    assert!(
        e[cu.kev.len()..]
            .iter()
            .all(|&v| v == cu.kev[cu.kev.len() - 1])
    );
    seq_stop(f.tid);
}

/// Each hardware bit counts its processings, so a put of the value it
/// already holds still shows. `useMono` 0, so the boot's first `monoenergy`
/// event starts no `ENERGY_WAIT`, whose `recalcBank` would rewrite the
/// labels during the case.
const COUNT_BITS: &str = r#"
record(bo, "PF:pf:useMono") { field(VAL, "0") }
record(bo, "PF:A1") { field(FLNK, "PF:n1") }
record(bo, "PF:A2") { field(FLNK, "PF:n2") }
record(bo, "PF:A3") { field(FLNK, "PF:n3") }
record(bo, "PF:A4") { field(FLNK, "PF:n4") }
record(calc, "PF:n1") { field(INPA, "PF:n1 NPP") field(CALC, "A+1") }
record(calc, "PF:n2") { field(INPA, "PF:n2 NPP") field(CALC, "A+1") }
record(calc, "PF:n3") { field(INPA, "PF:n3 NPP") field(CALC, "A+1") }
record(calc, "PF:n4") { field(INPA, "PF:n4 NPP") field(CALC, "A+1") }
"#;

async fn bit_puts(ioc: &PvDatabase) -> [f64; 4] {
    let mut n = [0.0; 4];
    for (i, c) in n.iter_mut().enumerate() {
        *c = f64_of(ioc, &format!("PF:n{}", i + 1)).await;
    }
    n
}

/// A position whose bits differ from the blades moves them as C does,
/// each bit put once (`filterPos`), then `recalcBank` takes the bank
/// through 3 again, whose label writes restore `FFST`.
#[epics_base_rs::epics_test]
async fn a_new_position_puts_every_bit_and_recalculates() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(COUNT_BITS).await;
    let (xmit, bits) = bank();
    let pos = numInArray(16, &bits, 1);
    let before = bit_puts(&f.ioc).await;
    // Not the current position's label, so it posts no fPos.
    put(&f.ioc, "PF:pf:fPosA.FFST", EpicsValue::String("x".into())).await;
    put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(pos as u16)).await;
    is_served(&f.ioc).await;
    let after = bit_puts(&f.ioc).await;
    for i in 0..4 {
        assert_eq!(after[i] - before[i], 1.0, "PF:A{}", i + 1);
    }
    assert_eq!(f64_of(&f.ioc, "PF:A1").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "PF:pf:transA").await, xmit[pos as usize]);
    assert_eq!(string_of(&f.ioc, "PF:pf:fPosA.FFST").await, "9.263e-02");
    assert_eq!(f64_of(&f.ioc, "PF:pf:bankA").await, 1.0);
    seq_stop(f.tid);
}

/// Deviation from C: a write of the current position's label posts `fPos`
/// (`mbboRecord.c:288-290`), and with the blades already there `filterPos`
/// puts no bit and runs no `recalcBank`. C re-put all four and took the
/// bank through 3, whose label writes posted `fPos` again, without end.
#[epics_base_rs::epics_test]
async fn a_repost_of_the_current_position_no_longer_reputs_the_blades() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(COUNT_BITS).await;
    let before = bit_puts(&f.ioc).await;
    put(&f.ioc, "PF:pf:fPosA.ZRST", EpicsValue::String("x".into())).await;
    is_served(&f.ioc).await;
    assert_eq!(bit_puts(&f.ioc).await, before);
    // No bankControl 3 rewrote the label.
    assert_eq!(string_of(&f.ioc, "PF:pf:fPosA.ZRST").await, "x");
    seq_stop(f.tid);
}

/// `displayBit` is an unmonitored output (`pf4.st:53`): a put to it is not
/// read back, and the hardware bit stays where it was.
#[epics_base_rs::epics_test]
async fn a_display_bit_put_leaves_the_hardware_bit() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    put(&f.ioc, "PF:pf:displayBit1A", EpicsValue::Enum(1)).await;
    is_served(&f.ioc).await;
    assert_eq!(f64_of(&f.ioc, "PF:A1").await, 0.0);
    assert_eq!(f64_of(&f.ioc, "PF:pf:fPosA").await, 0.0);
    seq_stop(f.tid);
}

/// `PVPUT` is `pvPut(var, SYNC)` (`seqPVmacros.h:167-171`): `filterPos` puts
/// `b1` and waits for it before `displayBit1` (`pf4.st:350`): with the put
/// held, `displayBit1` stays 0.
#[epics_base_rs::epics_test]
async fn filter_pos_waits_for_a_bit_put_before_its_display_bit() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(HELD, BANKCTL).await;
    hold(&f.ioc).await;
    nothing_comes().await;
    assert_eq!(f64_of(&f.ioc, "PF:pf:displayBit1A").await, 0.0);
    put_all(&f.ioc, &[RELEASE]).await;
    let shown = async || f64_of(&f.ioc, "PF:pf:displayBit1A").await;
    assert_eq!(once(shown, 1.0).await, 1.0);
    seq_stop(f.tid);
}

/// `useMono` and `E:local`.
async fn energy(ioc: &PvDatabase) -> (f64, f64) {
    (
        f64_of(ioc, "PF:pf:useMono").await,
        f64_of(ioc, "PF:pf:E:local").await,
    )
}

/// What `read` gives once it is `want`, or after [`FACT_BUDGET`].
async fn once<T: PartialEq>(mut read: impl AsyncFnMut() -> T, want: T) -> T {
    let deadline = task::deadline_from_now(FACT_BUDGET);
    loop {
        let got = read().await;
        if got == want || task::Instant::now() >= deadline {
            return got;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
}

const BANK_B: &str = r#"
record(bo, "PF:B1") {}
record(bo, "PF:B2") {}
record(bo, "PF:B3") {}
record(bo, "PF:B4") {}
"#;

/// C defect fixed: the echo of `init`'s own put to `E:local` was taken for
/// an operator's change, so `useMono` went to "local E" at every start that
/// changed `E:local`, and the bank stayed at that energy.
#[epics_base_rs::epics_test]
async fn a_start_keeps_following_the_mono() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    assert_eq!(energy(&f.ioc).await, (1.0, 10.0));
    put(&f.ioc, "PF:mono", EpicsValue::Double(12.0)).await;
    // The bank is calculated for 12 keV: Al 0.2 mm and Ti 0.02 mm.
    let (bits, xmit) = (SeqVar::new([0i16; 16]), SeqVar::new([0.0; 16]));
    RecalcFilters(
        12.0, &bits, &xmit, 0, 3, 0, 1, 0, 0, 0.2, 0.02, 0.0, 0.0, "", "", "", "",
    );
    let at_12 = format!("{:.3}e-01", xmit.get()[15] * 10.0);
    let label = async || string_of(&f.ioc, "PF:pf:fPosA.FFST").await;
    assert_eq!(once(label, at_12.clone()).await, at_12);
    assert_eq!(energy(&f.ioc).await, (1.0, 12.0));
    seq_stop(f.tid);
}

/// A bank saved on is calculated for the mono's energy soon after the start.
#[epics_base_rs::epics_test]
async fn a_bank_saved_on_is_calculated_at_the_start() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let saved = r#"
record(ao, "PF:pf:f1A") { field(VAL, "0.2") }
record(ao, "PF:pf:f2A") { field(VAL, "0.02") }
record(ao, "PF:pf:f3A") { field(VAL, "0") }
record(ao, "PF:pf:f4A") { field(VAL, "0") }
record(mbbo, "PF:pf:Z2A") { field(VAL, "1") }
record(mbbo, "PF:pf:bankA") { field(VAL, "1") }
"#;
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, saved).await;
    let tid = start(&ioc, "A");
    let label = async || string_of(&ioc, "PF:pf:fPosA.FFST").await;
    assert_eq!(once(label, "9.263e-02".into()).await, "9.263e-02");
    assert_eq!(energy(&ioc).await, (1.0, 10.0));
    seq_stop(tid);
}

/// The label of the position without a blade, once it is calculated.
const OPEN: &str = "1.000e+00";

/// A put to `rec` is held while `PF:hold` is 1, as at the start; `PF:puts`
/// counts them.
fn holding(rec: &str) -> String {
    format!(
        r#"
record({rec}) {{ field(FLNK, "PF:held") }}
record(fanout, "PF:held") {{ field(LNK1, "PF:hold") field(LNK2, "PF:puts") }}
record(busy, "PF:hold") {{ field(VAL, "1") }}
record(calc, "PF:puts") {{ field(INPA, "PF:puts NPP") field(CALC, "A+1") }}
"#
    )
}

/// The records of a bank saved on, and its program held in its first put to
/// `rec`.
async fn held_in_its_put(rec: &str) -> (Arc<PvDatabase>, ScanOwner, SeqThreadId) {
    let held = format!(
        r#"record(mbbo, "PF:pf:bankA") {{ field(VAL, "1") }}{}"#,
        holding(rec)
    );
    let (ioc, scan) = pf4_ioc(IocBuilder::new(), HW, &held).await;
    let tid = start(&ioc, "A");
    let puts = async || f64_of(&ioc, "PF:puts").await;
    assert_eq!(once(puts, 1.0).await, 1.0);
    (ioc, scan, tid)
}

/// Put by `init`.
const DISPLAY_BIT: &str = r#"bo, "PF:pf:displayBit1A""#;
/// Put as the mono is followed.
const LOCAL: &str = r#"ao, "PF:pf:E:local""#;

async fn put_all(ioc: &PvDatabase, puts: &[(&str, EpicsValue)]) {
    for (pv, v) in puts {
        let (rec, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
        ioc.put_record_field_from_ca_no_notify(rec, field, v.clone())
            .await
            .unwrap();
    }
}

const RELEASE: (&str, EpicsValue) = ("PF:hold", EpicsValue::Enum(0));

/// C defect fixed: a mono step that came during the puts of `init` was
/// forgotten, and the bank stayed at the energy of before until the next one.
#[epics_base_rs::epics_test]
async fn a_mono_step_while_the_program_starts_is_followed() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = held_in_its_put(DISPLAY_BIT).await;
    put_all(&ioc, &[("PF:mono", EpicsValue::Double(12.0)), RELEASE]).await;
    let read = async || energy(&ioc).await;
    assert_eq!(once(read, (1.0, 12.0)).await, (1.0, 12.0));
    seq_stop(tid);
}

/// As a mono step, a blade moved in that time: C moved it back.
#[epics_base_rs::epics_test]
async fn a_hardware_bit_while_the_program_starts_is_shown() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = held_in_its_put(DISPLAY_BIT).await;
    put_all(&ioc, &[("PF:A1", EpicsValue::Enum(1)), RELEASE]).await;
    let read = async || {
        is_served(&ioc).await;
        let shown = f64_of(&ioc, "PF:pf:displayBit1A").await;
        (f64_of(&ioc, "PF:A1").await, shown)
    };
    assert_eq!(once(read, (1.0, 1.0)).await, (1.0, 1.0));
    seq_stop(tid);
}

/// As a mono step, an energy an operator types in that time.
#[epics_base_rs::epics_test]
async fn an_operators_energy_while_the_program_starts_stays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = held_in_its_put(DISPLAY_BIT).await;
    put_all(
        &ioc,
        &[("PF:pf:E:local", EpicsValue::Double(20.0)), RELEASE],
    )
    .await;
    let read = async || energy(&ioc).await;
    assert_eq!(once(read, (0.0, 20.0)).await, (0.0, 20.0));
    seq_stop(tid);
}

/// As in `init`, an energy typed while `bankOff` follows the mono.
#[epics_base_rs::epics_test]
async fn an_operators_energy_while_the_bank_goes_on_stays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = held_in_its_put(LOCAL).await;
    put_all(&ioc, &[RELEASE, ("PF:hold", EpicsValue::Enum(1))]).await;
    let bank = async |on| put_all(&ioc, &[("PF:pf:bankA", EpicsValue::Enum(on))]).await;
    let off = async || {
        bank(0).await;
        seq_current_state(tid) == Some("bankOff")
    };
    assert!(once(off, true).await);
    bank(1).await;
    let puts = async || f64_of(&ioc, "PF:puts").await;
    assert_eq!(once(puts, 2.0).await, 2.0);
    put_all(
        &ioc,
        &[("PF:pf:E:local", EpicsValue::Double(20.0)), RELEASE],
    )
    .await;
    let read = async || energy(&ioc).await;
    assert_eq!(once(read, (0.0, 20.0)).await, (0.0, 20.0));
    seq_stop(tid);
}

/// The two banks of a PF4 share `E:local` and `useMono`: neither takes the
/// other's put for an operator's, also when it comes in `filterPos`'s 0.2 s
/// sleep.
#[epics_base_rs::epics_test]
async fn two_banks_keep_following_the_mono() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(BANK_B).await;
    let b = start(&f.ioc, "B");
    assert!(is_off(b).await);
    assert_eq!(energy(&f.ioc).await, (1.0, 10.0));
    let (_, bits) = bank();
    for (kev, pattern) in [(11.0, 1), (12.0, 2), (13.0, 3)] {
        let pos = numInArray(16, &bits, pattern) as u16;
        put(&f.ioc, "PF:pf:fPosA", EpicsValue::Enum(pos)).await;
        // not-a-wait: the mono moves within filterPos's 0.2 s.
        task::sleep(Duration::from_millis(50)).await;
        put(&f.ioc, "PF:mono", EpicsValue::Double(kev)).await;
        is_served(&f.ioc).await;
        assert_eq!(energy(&f.ioc).await, (1.0, kev));
    }
    seq_stop(f.tid);
    seq_stop(b);
}

/// An operator's put to `E:local` selects "local E", as in C, and is kept
/// from the mono until `useMono` is set again. With "local E" a put of the
/// mono's own energy is the operator's too, and recalculates the bank.
#[epics_base_rs::epics_test]
async fn an_operators_energy_selects_local() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    let at_10 = string_of(&f.ioc, "PF:pf:fPosA.FFST").await;
    put(&f.ioc, "PF:pf:E:local", EpicsValue::Double(20.0)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (0.0, 20.0));
    assert_ne!(string_of(&f.ioc, "PF:pf:fPosA.FFST").await, at_10);
    put(&f.ioc, "PF:mono", EpicsValue::Double(12.0)).await;
    is_served(&f.ioc).await;
    put(&f.ioc, "PF:mono", EpicsValue::Double(10.0)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (0.0, 20.0));
    put(&f.ioc, "PF:pf:E:local", EpicsValue::Double(10.0)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (0.0, 10.0));
    assert_eq!(string_of(&f.ioc, "PF:pf:fPosA.FFST").await, at_10);
    put(&f.ioc, "PF:mono", EpicsValue::Double(12.0)).await;
    put(&f.ioc, "PF:pf:useMono", EpicsValue::Enum(1)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (1.0, 12.0));
    seq_stop(f.tid);
}

/// A mono energy that is NaN for a while is followed like any other.
#[epics_base_rs::epics_test]
async fn a_nan_from_the_mono_keeps_it_followed() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    put(&f.ioc, "PF:mono", EpicsValue::Double(f64::NAN)).await;
    is_served(&f.ioc).await;
    let (use_mono, local) = energy(&f.ioc).await;
    assert_eq!((use_mono, local.is_nan()), (1.0, true));
    put(&f.ioc, "PF:mono", EpicsValue::Double(12.0)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (1.0, 12.0));
    seq_stop(f.tid);
}

/// A position with blade 1 of bank A in holds the program in its put until
/// [`let_go`].
const HELD: &str = r#"
record(bo, "PF:A1") { field(OUT, "PF:hold PP") }
record(busy, "PF:hold") {}
record(bo, "PF:A2") {}
record(bo, "PF:A3") {}
record(bo, "PF:A4") {}
record(ao, "PF:mono") { field(VAL, "10") }
"#;

/// Bank A's control in a `calc`, whose monitor queues every value: that of an
/// mbbo's VAL reads the field when it delivers, so 3, 2, 1 may come as a 1.
const BANKCTL: &str = r#"
record(mbbo, "PF:pf:bankA") { field(FLNK, "PF:bankctl") }
record(calc, "PF:bankctl") { field(INPA, "PF:pf:bankA NPP") field(CALC, "A") }
"#;

/// Holds bank A's program; its [`BANKCTL`]'s posts from here on.
async fn hold(ioc: &Arc<PvDatabase>) -> DbSubscription {
    let (_, bits) = bank();
    let pos = numInArray(16, &bits, 1) as u16;
    put(ioc, "PF:pf:fPosA", EpicsValue::Enum(pos)).await;
    let held = async || f64_of(ioc, "PF:A1").await;
    assert_eq!(once(held, 1.0).await, 1.0);
    DbSubscription::subscribe(ioc, "PF:bankctl").await.unwrap()
}

/// Bank A's program goes on, and has looked at all that was put before.
async fn let_go(ioc: &PvDatabase, bankctl: &mut DbSubscription) {
    put_all(ioc, &[RELEASE]).await;
    calculated(bankctl).await;
}

/// The bank is calculated anew: its control goes to 3, and back to 1.
async fn calculated(bankctl: &mut DbSubscription) {
    for want in [3.0, 1.0] {
        while task::timeout(FACT_BUDGET, bankctl.recv_f64())
            .await
            .expect("the bank is calculated")
            .unwrap()
            != want
        {}
    }
}

async fn show(ioc: &PvDatabase, kev: f64) {
    put(ioc, "PF:pf:displayEnergy", EpicsValue::Double(kev)).await;
}

async fn local(ioc: &PvDatabase, kev: f64) {
    put(ioc, "PF:pf:E:local", EpicsValue::Double(kev)).await;
}

/// Between the other bank's two puts of a mono step this program sees the
/// `E:local` of the step before beside the `displayEnergy` of the new one.
#[epics_base_rs::epics_test]
async fn a_look_between_the_other_banks_two_puts_follows_the_mono() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(HELD, BANKCTL).await;
    let mut bankctl = hold(&f.ioc).await;
    show(&f.ioc, 10.001).await;
    local(&f.ioc, 10.001).await;
    show(&f.ioc, 10.002).await;
    let_go(&f.ioc, &mut bankctl).await;
    assert_eq!(energy(&f.ioc).await, (1.0, 10.001));
    local(&f.ioc, 10.002).await;
    calculated(&mut bankctl).await;
    assert_eq!(energy(&f.ioc).await, (1.0, 10.002));
    seq_stop(f.tid);
}

/// Back on the mono, which stood still, the other bank's `displayEnergy` is
/// no news: only its `E:local` comes, then the next step's `displayEnergy`.
#[epics_base_rs::epics_test]
async fn an_energy_shown_before_the_switch_to_the_mono_follows_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_on(HELD, BANKCTL).await;
    local(&f.ioc, 20.0).await;
    let read = async || energy(&f.ioc).await;
    assert_eq!(once(read, (0.0, 20.0)).await, (0.0, 20.0));
    let mut bankctl = hold(&f.ioc).await;
    put(&f.ioc, "PF:pf:useMono", EpicsValue::Enum(1)).await;
    show(&f.ioc, 10.0).await;
    local(&f.ioc, 10.0).await;
    put(&f.ioc, "PF:mono", EpicsValue::Double(10.001)).await;
    show(&f.ioc, 10.001).await;
    let_go(&f.ioc, &mut bankctl).await;
    assert_eq!(once(read, (1.0, 10.001)).await, (1.0, 10.001));
    seq_stop(f.tid);
}

/// While bank A's program is held come mono steps, put by the other bank's,
/// and an operator's energies. The last of the operator's stays.
async fn an_operators_energy_among(steps: &[(bool, f64)], want: f64) {
    let f = boot_on(HELD, BANKCTL).await;
    let mut bankctl = hold(&f.ioc).await;
    for &(mono, kev) in steps {
        if mono {
            show(&f.ioc, kev).await;
        }
        local(&f.ioc, kev).await;
    }
    let_go(&f.ioc, &mut bankctl).await;
    let read = async || energy(&f.ioc).await;
    assert_eq!(once(read, (0.0, want)).await, (0.0, want));
    put(&f.ioc, "PF:mono", EpicsValue::Double(11.0)).await;
    let shown = async || f64_of(&f.ioc, "PF:pf:displayEnergy").await;
    assert_eq!(once(shown, 11.0).await, 11.0);
    assert_eq!(read().await, (0.0, want));
    seq_stop(f.tid);
}

macro_rules! an_operators_energy_among {
    ($($name:ident: $steps:expr => $want:literal,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            an_operators_energy_among(&$steps, $want).await;
        }
    )*};
}
const MONO: bool = true;
const TYPED: bool = false;
an_operators_energy_among! {
    an_operators_energy_before_a_mono_step_stays:
        [(TYPED, 20.0), (MONO, 10.001), (MONO, 10.002)] => 20.0,
    the_last_of_two_operators_energies_stays:
        [(TYPED, 20.0), (MONO, 10.001), (TYPED, 21.0), (MONO, 10.002)] => 21.0,
    an_operators_energy_the_mono_reaches_later_stays:
        [(MONO, 10.001), (TYPED, 10.003), (MONO, 10.002), (MONO, 10.003)] => 10.003,
    an_operators_energy_the_mono_has_left_stays:
        [(MONO, 10.001), (MONO, 10.002), (TYPED, 10.001), (MONO, 10.003)] => 10.001,
}

/// More of them at once than the program's queues hold: an `E:local` whose
/// `displayEnergy` it has lost follows the mono, and the next one is judged as
/// ever.
#[epics_base_rs::epics_test]
async fn many_steps_of_the_mono_at_once_are_followed() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot().await;
    let kev = |n: i32| 10.0 + f64::from(n) * 0.001;
    let step = |pv, n| (pv, EpicsValue::Double(kev(n)));
    // One is shown alone, so that the queues do not lose the same steps.
    let mut steps = vec![step("PF:pf:displayEnergy", 1)];
    for n in 2..=150 {
        steps.push(step("PF:pf:displayEnergy", n));
        steps.push(step("PF:pf:E:local", n));
    }
    before_a_look(&f.ioc, steps.chunks(50)).await;
    is_served(&f.ioc).await;
    assert_eq!(energy(&f.ioc).await, (1.0, kev(150)));
    local(&f.ioc, 20.0).await;
    let read = async || energy(&f.ioc).await;
    assert_eq!(once(read, (0.0, 20.0)).await, (0.0, 20.0));
    seq_stop(f.tid);
}

/// The energy the mono showed a step ago is an operator's when typed; the one
/// it shows now changes nothing, and the mono is followed on.
#[epics_base_rs::epics_test]
async fn an_operators_energy_may_be_the_monos_last() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let count = r#"
record(ao, "PF:pf:E:local") { field(FLNK, "PF:puts") }
record(calc, "PF:puts") { field(INPA, "PF:puts NPP") field(CALC, "A+1") }
"#;
    let f = boot_with(&(BANK_B.to_string() + count)).await;
    let puts = async || f64_of(&f.ioc, "PF:puts").await;
    let before = puts().await;
    let b = start(&f.ioc, "B");
    // `init` puts E:local whatever an operator has typed, in C as here.
    assert!(once(async || puts().await > before, true).await);
    let read = async || energy(&f.ioc).await;
    put(&f.ioc, "PF:mono", EpicsValue::Double(10.001)).await;
    assert_eq!(once(read, (1.0, 10.001)).await, (1.0, 10.001));
    local(&f.ioc, 10.0).await;
    assert_eq!(once(read, (0.0, 10.0)).await, (0.0, 10.0));
    put(&f.ioc, "PF:pf:useMono", EpicsValue::Enum(1)).await;
    assert_eq!(once(read, (1.0, 10.001)).await, (1.0, 10.001));
    local(&f.ioc, 10.001).await;
    put(&f.ioc, "PF:mono", EpicsValue::Double(10.002)).await;
    assert_eq!(once(read, (1.0, 10.002)).await, (1.0, 10.002));
    seq_stop(f.tid);
    seq_stop(b);
}

/// Both banks on, saved so.
async fn both_banks() -> (Arc<PvDatabase>, ScanOwner, [SeqThreadId; 2]) {
    let extra = BANK_B.to_string() + &saved_on("A") + &saved_on("B");
    let (ioc, scan) = pf4_ioc(IocBuilder::new(), HW, &extra).await;
    let programs = [start(&ioc, "A"), start(&ioc, "B")];
    // E:local is 10 once one program is up, and the other's init puts it again.
    for last_label in ["PF:pf:fPosA.FFST", "PF:pf:fPosB.FFST"] {
        let label = async || string_of(&ioc, last_label).await;
        assert_eq!(once(label, "9.263e-02".into()).await, "9.263e-02");
    }
    assert_eq!(energy(&ioc).await, (1.0, 10.0));
    (ioc, scan, programs)
}

/// While the mono moves on, an operator's energy selects "local E" and stays,
/// "mono E" follows the mono again until the next, and a bank switched off
/// and on in between changes neither. "mono E" waits until each bank that is
/// on has answered the energy: both put "local E".
#[epics_base_rs::epics_test]
async fn an_operators_energy_wins_while_the_mono_moves() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, programs) = both_banks().await;
    // In a nearly full event queue a step takes the place of the energy typed
    // before it.
    let heard = |kev| {
        let idle = IDLE.lock().unwrap();
        let mut banks = programs.iter().zip(["PF:pf:bankA", "PF:pf:bankB"]);
        banks.all(|(&tid, bank)| {
            idle.get(bank).is_some_and(|idle| idle.mono == kev)
                || seq_current_state(tid) == Some("bankOff")
        })
    };
    let steps = Cell::new(0);
    let mono = async {
        loop {
            steps.set(steps.get() + 1);
            let kev = 10.0 + f64::from(steps.get() % 1000) * 0.001;
            put(&ioc, "PF:mono", EpicsValue::Double(kev)).await;
            loop {
                // not-a-wait: the mono's own pace.
                task::sleep(Duration::from_millis(2)).await;
                if heard(kev) {
                    break;
                }
            }
        }
    };
    let moved_on = async || {
        let from = steps.get();
        assert!(once(async || steps.get() >= from + 20, true).await);
    };
    let read = async || energy(&ioc).await;
    let followed = async || {
        let (use_mono, kev) = energy(&ioc).await;
        use_mono == 1.0 && kev < 12.0
    };
    let operator = async {
        for n in 0..ROUNDS {
            let nth = n as usize % 2;
            let bank = ["PF:pf:bankA", "PF:pf:bankB"][nth];
            let typed = (0.0, 20.0 + f64::from(n));
            let stays_on = n % 3 == 0;
            if stays_on {
                put(&ioc, bank, EpicsValue::Enum(1)).await;
            } else {
                goes_off(&ioc, bank, programs[nth]).await;
            }
            local(&ioc, typed.1).await;
            assert_eq!(once(read, typed).await, typed, "round {n}");
            has_answered(&ioc, ["B", "A"][nth]).await;
            if stays_on {
                has_answered(&ioc, ["A", "B"][nth]).await;
            }
            moved_on().await;
            assert_eq!(read().await, typed, "round {n}");
            put(&ioc, bank, EpicsValue::Enum(1)).await;
            put(&ioc, "PF:pf:useMono", EpicsValue::Enum(1)).await;
            assert!(once(followed, true).await, "round {n}");
            moved_on().await;
            assert!(followed().await, "round {n}");
        }
    };
    select! {
        () = mono => unreachable!(),
        () = operator => {}
    }
    for tid in programs {
        seq_stop(tid);
    }
}

const ROUNDS: u32 = 20;

/// The other bank's program shows the next energy while this one has not
/// heard its own `E:local` yet. The two PVs are in two event queues of the
/// IOC, as with other programs before this one.
#[epics_base_rs::epics_test]
async fn use_mono_stays_on_with_the_energies_in_two_event_queues() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mut monitored = pf4.chan.iter().filter(|ch| ch.monitored);
    let shown = monitored.position(|ch| ch.var_name == "displayPosted");
    // It has the last place of the first queue.
    let others = events_per_que() - 2 - shown.unwrap();
    let records = |i| format!("record(ao, \"PF:other{i}\") {{}}\n");
    let extra = saved_on("A") + &(0..others).map(records).collect::<String>();
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, &extra).await;
    let other = start_other(&ioc, others as u32).await;
    let tid = start(&ioc, "A");
    let label = async || string_of(&ioc, "PF:pf:fPosA.FFST").await;
    assert_eq!(once(label, "9.263e-02".into()).await, "9.263e-02");
    is_served(&ioc).await;

    let kev = |pv, kev| (pv, EpicsValue::Double(kev));
    FOLLOWS.holds();
    EVENTS.holds();
    put_all(&ioc, &[kev("PF:mono", 11.0)]).await;
    FOLLOWS.has_come(1).await;
    put_all(&ioc, &[kev("PF:other0", 1.0)]).await;
    EVENTS.has_come(1).await;
    FOLLOWS.lets(1);
    FOLLOWS.has_come(2).await;
    let next = ["PF:mono", "PF:pf:displayEnergy", "PF:pf:E:local"].map(|pv| kev(pv, 12.0));
    put_all(&ioc, &next).await;
    put_all(&ioc, &[kev("PF:other0", 2.0)]).await;
    EVENTS.lets(1);
    EVENTS.has_come(2).await;
    FOLLOWS.lets(2);
    FOLLOWS.has_come(3).await;
    FOLLOWS.lets(u32::MAX);
    EVENTS.lets(u32::MAX);
    is_served(&ioc).await;
    assert_eq!(energy(&ioc).await, (1.0, 12.0));
    seq_stop(tid);
    seq_stop(other);
}

/// One program's put of a mono step is held while the other comes with the
/// next: the other's two puts do not fall between the one's.
#[epics_base_rs::epics_test]
async fn two_banks_at_different_steps_follow_the_mono() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let extra = r#"
record(ao, "PF:pf:displayEnergy") { field(FLNK, "PF:hold") }
record(busy, "PF:hold") {}
record(busy, "PF:B1") {}
record(bo, "PF:B2") { field(VAL, "0") field(PINI, "YES") }
record(bo, "PF:B3") { field(VAL, "0") field(PINI, "YES") }
record(bo, "PF:B4") { field(VAL, "0") field(PINI, "YES") }
"#;
    let f = boot_with(&(extra.to_string() + BANKCTL + &saved_on("B"))).await;
    let b = start(&f.ioc, "B");
    let ioc = &f.ioc;
    let set = async |pv: &str, val| {
        ioc.put_record_field_from_ca_no_notify(pv, "VAL", EpicsValue::Enum(val))
            .await
            .unwrap();
    };
    let is = async |pv: &str, want: f64| {
        assert_eq!(once(async || f64_of(ioc, pv).await, want).await, want);
    };
    let (_, bits) = bank();
    let pos = numInArray(16, &bits, 1) as u16;
    put(ioc, "PF:pf:fPosB", EpicsValue::Enum(pos)).await;
    is("PF:B1", 1.0).await;
    set("PF:hold", 1).await;
    put(ioc, "PF:mono", EpicsValue::Double(10.001)).await;
    is("PF:pf:displayEnergy", 10.001).await;
    put(ioc, "PF:mono", EpicsValue::Double(10.002)).await;
    let mut bank_a = DbSubscription::subscribe(ioc, "PF:bankctl").await.unwrap();
    let mut bank_b = DbSubscription::subscribe(ioc, "PF:pf:bankB").await.unwrap();
    set("PF:B1", 0).await;
    // Bank B's program looks at the mono next.
    while bank_b.recv_f64().await.unwrap() != 3.0 {}
    // not-a-wait: time for the two puts nothing would hold.
    task::sleep(Duration::from_millis(100)).await;
    set("PF:hold", 0).await;
    calculated(&mut bank_a).await;
    assert_eq!(energy(ioc).await, (1.0, 10.002));
    seq_stop(f.tid);
    seq_stop(b);
}

/// Bank `b` with Al 0.2 mm and Ti 0.02 mm, on.
fn saved_on(b: &str) -> String {
    format!(
        r#"
record(ao, "PF:pf:f1{b}") {{ field(VAL, "0.2") }}
record(ao, "PF:pf:f2{b}") {{ field(VAL, "0.02") }}
record(ao, "PF:pf:f3{b}") {{ field(VAL, "0") }}
record(ao, "PF:pf:f4{b}") {{ field(VAL, "0") }}
record(mbbo, "PF:pf:Z2{b}") {{ field(VAL, "1") }}
record(mbbo, "PF:pf:bank{b}") {{ field(VAL, "1") }}
"#
    )
}

/// The mono steps, and `after` ms behind each second step a position is asked
/// of one of the banks. The mono is followed throughout.
async fn positions_while_the_mono_moves(after: u64) {
    let (ioc, _scan, programs) = both_banks().await;
    let (_, bits) = bank();
    let (mut lost, mut kev) = (0, 10.0);
    for n in 0..POSITIONS {
        kev += 0.001;
        put(&ioc, "PF:mono", EpicsValue::Double(kev)).await;
        // not-a-wait: where in the step the position comes.
        task::sleep(Duration::from_millis(after)).await;
        let bank = ["A", "B"][n as usize % 2];
        let pos = numInArray(16, &bits, (n / 2 % 4) as i16) as u16;
        put(&ioc, &format!("PF:pf:fPos{bank}"), EpicsValue::Enum(pos)).await;
        // not-a-wait: the mono's own pace.
        task::sleep(Duration::from_millis(100)).await;
        kev += 0.001;
        put(&ioc, "PF:mono", EpicsValue::Double(kev)).await;
        // not-a-wait: the mono's own pace.
        task::sleep(Duration::from_millis(100)).await;
        if f64_of(&ioc, "PF:pf:useMono").await != 1.0 {
            lost += 1;
            put(&ioc, "PF:pf:useMono", EpicsValue::Enum(1)).await;
        }
    }
    let read = async || energy(&ioc).await;
    assert_eq!((lost, once(read, (1.0, kev)).await), (0, (1.0, kev)));
    for tid in programs {
        seq_stop(tid);
    }
}

const POSITIONS: u32 = 60;

macro_rules! positions_while_the_mono_moves {
    ($($name:ident: $after:literal,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            positions_while_the_mono_moves($after).await;
        }
    )*};
}
positions_while_the_mono_moves! {
    a_position_0_ms_after_a_mono_step: 0,
    a_position_1_ms_after_a_mono_step: 1,
    a_position_3_ms_after_a_mono_step: 3,
    a_position_15_ms_after_a_mono_step: 15,
}

/// Both banks started and switched on while the mono's IOC is down: they keep
/// the saved energy, and follow the mono once it is there. C put 0 and
/// calculated with it.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_mono_away_at_the_start_is_followed_when_it_comes() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let hw = HW.replace(r#"record(ao, "PF:mono") { field(VAL, "10") }"#, BANK_B);
    let saved = r#"record(ao, "PF:pf:E:local") { field(VAL, "8") }"#;
    let (ioc, _scan) = pf4_ioc(guarded_motor::client(), &hw, saved).await;
    let programs = [start(&ioc, "A"), start(&ioc, "B")];
    for tid in programs {
        assert!(is_off(tid).await);
    }
    put(&ioc, "PF:pf:bankA", EpicsValue::Enum(1)).await;
    put(&ioc, "PF:pf:bankB", EpicsValue::Enum(1)).await;
    let label = async || string_of(&ioc, "PF:pf:fPosB.ZRST").await;
    assert_eq!(once(label, OPEN.into()).await, OPEN);
    assert_eq!(energy(&ioc).await, (1.0, 8.0));

    let server = epics_ca_rs::server::CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(ao, "PF:mono") { field(VAL, "12") field(PINI, "YES") }"#,
            &macros(&[]),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let mono = server.database().clone();
    let serving = tokio::spawn(async move { server.run().await });
    assert_eq!(
        once(async || energy(&ioc).await, (1.0, 12.0)).await,
        (1.0, 12.0)
    );
    nothing_comes().await;
    assert_eq!(energy(&ioc).await, (1.0, 12.0));
    put(&mono, "PF:mono", EpicsValue::Double(13.0)).await;
    assert_eq!(
        once(async || energy(&ioc).await, (1.0, 13.0)).await,
        (1.0, 13.0)
    );
    for tid in programs {
        seq_stop(tid);
    }
    serving.abort();
}

/// Bank A saved on. Each blade is twice as thick as the one before, so a
/// position is its blades at any energy.
const SAVED_ON: &str = r#"
record(ao, "PF:pf:f1A") { field(VAL, "0.02") }
record(ao, "PF:pf:f2A") { field(VAL, "0.04") }
record(ao, "PF:pf:f3A") { field(VAL, "0.08") }
record(ao, "PF:pf:f4A") { field(VAL, "0.16") }
record(mbbo, "PF:pf:bankA") { field(VAL, "1") }
"#;

/// The mono's IOC as the program starts, or as its bank goes on.
#[derive(Clone, Copy, PartialEq)]
enum Mono {
    /// Away for good. An `E:local` of 8 keV is saved.
    Away,
    /// Connected, but it answers no get. An `E:local` of 8 keV is saved.
    Mute,
    /// Away until the puts are made, then at 12 keV. No energy is saved.
    Late,
}

const SAVED_5: &str = r#"record(mbbo, "PF:pf:fPosA") { field(VAL, "5") }"#;
#[cfg(tokio_backend)]
const SAVED_1: &str = r#"record(mbbo, "PF:pf:fPosA") { field(VAL, "1") }"#;
#[cfg(tokio_backend)]
const SAVED_3: &str = r#"record(mbbo, "PF:pf:fPosA") { field(VAL, "3") }"#;
#[cfg(tokio_backend)]
const SAVED_OFF: &str = r#"record(mbbo, "PF:pf:bankA") { field(VAL, "0") }"#;
const SAVED_LOCAL: &str = r#"record(ao, "PF:pf:E:local") { field(VAL, "8") }"#;

/// Its `useMono` and `E:local`, `fPosA`, and its [`blades`].
type Bank = ((f64, f64), f64, i16);

async fn bank_a(ioc: &PvDatabase) -> Bank {
    let pos = f64_of(ioc, "PF:pf:fPosA").await;
    (energy(ioc).await, pos, blades(ioc).await)
}

/// The bank goes off. A step of the program that has read the bank as on just
/// before puts it on again, as in C: then once more.
async fn bank_off(ioc: &PvDatabase, tid: SeqThreadId) {
    goes_off(ioc, BANK_OFF.0, tid).await;
}

async fn goes_off(ioc: &PvDatabase, bank: &str, tid: SeqThreadId) {
    let is_off = async || {
        put_all(ioc, &[(bank, BANK_OFF.1)]).await;
        seq_current_state(tid) == Some("bankOff")
    };
    assert!(once(is_off, true).await);
}

/// An operator makes `puts` one by one before the mono's first value: from
/// the start on, or once the bank `goes_on`. The bank ends with `want`.
///
/// C defect fixed: C waited for the mono there, in a get. Its `init` forgot
/// what was put in that time, and of two puts nobody knew the later one.
async fn before_the_mono(goes_on: bool, mono: Mono, puts: &[(&str, EpicsValue)], want: Bank) {
    let Some(server) = Server::start(None) else {
        return;
    };
    let mut stall = Some(server.stall('m'));
    if mono == Mono::Mute {
        stall = None;
    }
    let reactor = task::Reactor::current().unwrap();
    let client = IocBuilder::new().register_link_type("ca", move |db| {
        epics_ca_rs::calink::calink_link_set_install(db, reactor)
    });
    let local = if mono == Mono::Late { "" } else { SAVED_LOCAL };
    let (ioc, _scan) = pf4_ioc(client, HW, &format!("{SAVED_ON}{local}")).await;
    let tid = start_on(&ioc, "A", "m");
    let state = async || seq_current_state(tid);
    if goes_on {
        bank_off(&ioc, tid).await;
        put_all(&ioc, &[BANK_ON]).await;
    }
    if mono == Mono::Mute {
        drop(server.monitored("m").await);
    }
    for (pv, v) in puts {
        match mono {
            Mono::Away | Mono::Late => is_served(&ioc).await,
            Mono::Mute => is_told(&ioc, MARK).await,
        }
        put(&ioc, pv, v.clone()).await;
    }
    if mono == Mono::Late {
        is_served(&ioc).await;
        drop(stall.take());
        let mono = server.monitored("m").await;
        mono.segment([mono.event("m", 12.0)]);
    }
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    let read = async || bank_a(&ioc).await;
    assert_eq!(once(read, want).await, want);
    nothing_comes().await;
    assert_eq!(read().await, want);
    seq_stop(tid);
}

const BLADE_1: (&str, EpicsValue) = ("PF:A1", EpicsValue::Enum(1));
const BLADE_1_OUT: (&str, EpicsValue) = ("PF:A1", EpicsValue::Enum(0));
const BLADE_2: (&str, EpicsValue) = ("PF:A2", EpicsValue::Enum(1));
const BLADE_3: (&str, EpicsValue) = ("PF:A3", EpicsValue::Enum(1));
const POSITION_0: (&str, EpicsValue) = ("PF:pf:fPosA", EpicsValue::Enum(0));
const POSITION_5: (&str, EpicsValue) = ("PF:pf:fPosA", EpicsValue::Enum(5));
const fn position(n: u16) -> (&'static str, EpicsValue) {
    (POSITION_5.0, EpicsValue::Enum(n))
}
const ENERGY_20: (&str, EpicsValue) = ("PF:pf:E:local", EpicsValue::Double(20.0));
const MONO_ON: (&str, EpicsValue) = ("PF:pf:useMono", EpicsValue::Enum(1));
const MONO_OFF: (&str, EpicsValue) = ("PF:pf:useMono", EpicsValue::Enum(0));
const BANK_ON: (&str, EpicsValue) = ("PF:pf:bankA", EpicsValue::Enum(1));
const BANK_OFF: (&str, EpicsValue) = ("PF:pf:bankA", EpicsValue::Enum(0));

/// An alarm on a record whose value stays, as after a hardware fault: its
/// monitors get the value once more. So they do as its IOC comes back before
/// the program sees that it was gone.
const fn alarm(sevr: &str) -> (&str, EpicsValue) {
    (sevr, EpicsValue::Enum(1))
}

macro_rules! before_the_mono {
    ($goes_on:literal: $($name:ident: $mono:ident, $puts:expr => $want:expr,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            before_the_mono($goes_on, Mono::$mono, &$puts, $want).await;
        }
    )*};
}
before_the_mono! { false:
    a_blade_before_a_late_mono_stays: Late, [BLADE_1] => ((1.0, 12.0), 1.0, 0b0001),
    a_blade_with_the_mono_away_stays: Away, [BLADE_1] => ((1.0, 8.0), 1.0, 0b0001),
    a_position_before_a_late_mono_is_taken: Late, [POSITION_5] => ((1.0, 12.0), 5.0, 0b0101),
    a_position_with_the_mono_away_is_taken: Away, [POSITION_5] => ((1.0, 8.0), 5.0, 0b0101),
    an_energy_typed_before_a_late_mono_stays: Late, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    an_energy_typed_with_the_mono_away_stays: Away, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_position_behind_a_blade_before_a_late_mono_is_taken:
        Late, [BLADE_1, POSITION_5] => ((1.0, 12.0), 5.0, 0b0101),
    a_position_behind_a_blade_with_the_mono_away_is_taken:
        Away, [BLADE_1, POSITION_5] => ((1.0, 8.0), 5.0, 0b0101),
    a_position_behind_a_blade_with_a_mute_mono_is_taken:
        Mute, [BLADE_1, POSITION_5] => ((1.0, 8.0), 5.0, 0b0101),
    a_blade_behind_a_position_before_a_late_mono_stays:
        Late, [POSITION_5, BLADE_2] => ((1.0, 12.0), 2.0, 0b0010),
    a_blade_behind_a_position_with_the_mono_away_stays:
        Away, [POSITION_5, BLADE_2] => ((1.0, 8.0), 7.0, 0b0111),
    an_energy_behind_use_mono_off_and_on_before_a_late_mono_stays:
        Late, [MONO_OFF, MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    an_energy_behind_use_mono_off_and_on_with_the_mono_away_stays:
        Away, [MONO_OFF, MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    an_energy_with_use_mono_off_before_a_late_mono_stays:
        Late, [MONO_OFF, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    an_energy_with_use_mono_off_and_the_mono_away_stays:
        Away, [MONO_OFF, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    use_mono_on_behind_an_energy_before_a_late_mono_follows_it:
        Late, [ENERGY_20, MONO_ON] => ((1.0, 12.0), 0.0, 0),
    a_position_with_use_mono_off_and_no_energy_takes_the_late_monos:
        Late, [MONO_OFF, POSITION_5] => ((0.0, 0.0), 5.0, 0b0101),
    an_alarm_of_a_blade_before_a_late_mono_leaves_the_position:
        Late, [BLADE_2, POSITION_5, alarm("PF:A2.OSV")] => ((1.0, 12.0), 5.0, 0b0101),
    an_alarm_of_the_position_before_a_late_mono_leaves_the_blades:
        Late, [POSITION_5, BLADE_2, alarm("PF:pf:fPosA.FVSV")] => ((1.0, 12.0), 2.0, 0b0010),
    an_alarm_of_the_energy_before_a_late_mono_leaves_use_mono:
        Late, [ENERGY_20, MONO_ON, alarm("PF:pf:E:local.HSV")] => ((1.0, 12.0), 0.0, 0),
}
before_the_mono! { true:
    an_energy_typed_in_a_bank_that_goes_on_before_a_late_mono_stays:
        Late, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    an_energy_typed_in_a_bank_that_goes_on_with_the_mono_away_stays:
        Away, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_position_behind_a_blade_in_a_bank_that_goes_on_with_the_mono_away_is_taken:
        Away, [BLADE_1, POSITION_5] => ((1.0, 8.0), 5.0, 0b0101),
}

/// The bank follows the mono at position 5, with an alarm on each of its
/// records in turn.
#[epics_base_rs::epics_test]
async fn an_alarm_of_a_record_moves_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, &format!("{SAVED_ON}{SAVED_5}")).await;
    let tid = start(&ioc, "A");
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
    for sevr in [
        "PF:A1.OSV",
        "PF:A2.ZSV",
        "PF:pf:fPosA.FVSV",
        "PF:pf:useMono.OSV",
        "PF:pf:E:local.HSV",
        "PF:pf:displayEnergy.HSV",
        "PF:pf:bankA.ONSV",
    ] {
        put_all(&ioc, &[alarm(sevr)]).await;
        is_served(&ioc).await;
        let (rec, _) = sevr.split_once('.').unwrap();
        assert_eq!(f64_of(&ioc, &format!("{rec}.SEVR")).await, 1.0, "{sevr}");
        assert_eq!(bank_a(&ioc).await, ((1.0, 10.0), 5.0, 0b0101), "{sevr}");
    }
    seq_stop(tid);
}

/// The bank is on and nobody has given an energy, as before the mono's first
/// value: nothing is calculated, and the position asked is driven once there
/// is one. C calculated for 0 keV, and drove what that gave.
#[epics_base_rs::epics_test]
async fn a_bank_without_an_energy_drives_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let hw = HW.replace("10", "0");
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), &hw, SAVED_ON).await;
    let label = async || string_of(&ioc, "PF:pf:fPosA.FFST").await;
    let unlabelled = label().await;
    let tid = start(&ioc, "A");
    is_served(&ioc).await;
    let (pv, v) = POSITION_5;
    put(&ioc, pv, v).await;
    // absence-window: twice the time the program lets an energy settle.
    task::sleep(Duration::from_secs(3)).await;
    assert_eq!(
        (bank_a(&ioc).await, label().await),
        (((1.0, 0.0), 5.0, 0), unlabelled)
    );
    put(&ioc, "PF:mono", EpicsValue::Double(12.0)).await;
    let want = ((1.0, 12.0), 5.0, 0b0101);
    assert_eq!(once(async || bank_a(&ioc).await, want).await, want);
    seq_stop(tid);
}

/// C defect fixed: a start put the mono's energy over the saved one with
/// `useMono` off.
#[epics_base_rs::epics_test]
async fn a_start_with_use_mono_off_keeps_the_saved_energy() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let off = r#"record(bo, "PF:pf:useMono") { field(VAL, "0") }"#;
    let saved = format!("{SAVED_ON}{SAVED_LOCAL}{off}");
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, &saved).await;
    let tid = start(&ioc, "A");
    let shown = async || f64_of(&ioc, "PF:pf:displayEnergy").await;
    assert_eq!(once(shown, 10.0).await, 10.0);
    let label = async || string_of(&ioc, "PF:pf:fPosA.ZRST").await;
    assert_eq!(once(label, OPEN.into()).await, OPEN);
    assert_eq!(energy(&ioc).await, (0.0, 8.0));
    seq_stop(tid);
}

/// A step of [`with_use_mono_off`]: a put, or a look once the bank is still.
enum Off {
    Put((&'static str, EpicsValue)),
    Look,
}

/// Bank A, `useMono` off and no `E:local`, at position 1 with the mono at
/// 4.9 keV: that is blade 1 (Ti), and at 10 keV it would be blade 2 (Al). The
/// blades and `E:local` at each look.
async fn with_use_mono_off(steps: &[Off]) -> Vec<(i16, f64)> {
    let hw = HW.replace("10", "4.9");
    let saved = r#"
record(ao, "PF:pf:f1A") { field(VAL, "0.05") }
record(ao, "PF:pf:f2A") { field(VAL, "0.1") }
record(ao, "PF:pf:f3A") { field(VAL, "0.5") }
record(ao, "PF:pf:f4A") { field(VAL, "0.5") }
record(mbbo, "PF:pf:Z1A") { field(VAL, "1") }
record(mbbo, "PF:pf:bankA") { field(VAL, "1") }
record(mbbo, "PF:pf:fPosA") { field(VAL, "1") }
record(bo, "PF:pf:useMono") { field(VAL, "0") }
"#;
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), &hw, saved).await;
    let tid = start(&ioc, "A");
    let is_still = async || {
        is_told(&ioc, MARK).await;
        if f64_of(&ioc, BANK_OFF.0).await == 0.0 {
            assert!(is_off(tid).await);
        } else {
            rests(BANK_ON.0).await;
        }
    };
    assert_eq!(once(async || blades(&ioc).await, 0b0001).await, 0b0001);
    is_still().await;
    let mut looks = Vec::new();
    for step in steps {
        match step {
            Off::Put((pv, v)) => put(&ioc, pv, v.clone()).await,
            Off::Look => {
                is_still().await;
                nothing_comes().await;
                looks.push((blades(&ioc).await, energy(&ioc).await.1));
            }
        }
    }
    seq_stop(tid);
    looks
}

const fn mono(kev: f64) -> Off {
    Off::Put(("PF:mono", EpicsValue::Double(kev)))
}

const fn bank_put(v: u16) -> Off {
    Off::Put(("PF:pf:bankA", EpicsValue::Enum(v)))
}

#[epics_base_rs::epics_test]
async fn a_bank_with_use_mono_off_does_not_follow_the_mono() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let steps = [mono(10.0), Off::Look, mono(4.9), Off::Look];
    assert_eq!(with_use_mono_off(&steps).await, [(0b0001, 0.0); 2]);
}

#[epics_base_rs::epics_test]
async fn an_energy_stands_as_the_bank_goes_off_and_on() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let steps = [
        bank_put(0),
        Off::Look,
        mono(10.0),
        bank_put(1),
        Off::Look,
        bank_put(3),
        Off::Look,
    ];
    assert_eq!(with_use_mono_off(&steps).await, [(0b0001, 0.0); 3]);
}

/// As in C, whose `E:local` keeps the mono's last energy too.
#[epics_base_rs::epics_test]
async fn the_monos_energy_stands_as_use_mono_goes_off() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let steps = [
        mono(10.0),
        Off::Look,
        Off::Put(MONO_ON),
        Off::Look,
        Off::Put(MONO_OFF),
        Off::Look,
        mono(4.9),
        Off::Look,
    ];
    let (first, then) = ((0b0001, 0.0), (0b0010, 10.0));
    assert_eq!(with_use_mono_off(&steps).await, [first, then, then, then]);
}

#[epics_base_rs::epics_test]
async fn an_energy_typed_later_is_taken_with_use_mono_off() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let steps = [
        Off::Put(("PF:pf:E:local", EpicsValue::Double(10.0))),
        Off::Look,
        mono(5.0),
        Off::Look,
        Off::Put(("PF:pf:E:local", EpicsValue::Double(0.0))),
        Off::Look,
    ];
    let want = [(0b0010, 10.0), (0b0010, 10.0), (0b0010, 0.0)];
    assert_eq!(with_use_mono_off(&steps).await, want);
}

/// The bank's program, no energy given, on records [`holding`] `rec`.
async fn without_an_energy(rec: &str) -> (Arc<PvDatabase>, ScanOwner, SeqThreadId) {
    let hw = HW.replace("10", "0");
    let held = format!("{SAVED_ON}{}", holding(rec));
    let (ioc, scan) = pf4_ioc(IocBuilder::new(), &hw, &held).await;
    let tid = start(&ioc, "A");
    (ioc, scan, tid)
}

const HOLD: (&str, EpicsValue) = ("PF:hold", EpicsValue::Enum(1));
const MONO_12: (&str, EpicsValue) = ("PF:mono", EpicsValue::Double(12.0));

/// The bank ends with `want`, and stays there.
async fn ends_with(ioc: &PvDatabase, want: Bank) {
    let read = async || bank_a(ioc).await;
    assert_eq!(once(read, want).await, want);
    nothing_comes().await;
    assert_eq!(read().await, want);
}

/// `puts` made while the program is held in a put of `init`.
async fn puts_during_init(puts: &[(&str, EpicsValue)], want: Bank) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = without_an_energy(DISPLAY_BIT).await;
    let held = async || f64_of(&ioc, "PF:puts").await;
    assert_eq!(once(held, 1.0).await, 1.0);
    assert_eq!(seq_current_state(tid), Some("init"));
    for put in puts {
        put_all(&ioc, std::slice::from_ref(put)).await;
        is_told(&ioc, MARK).await;
    }
    put_all(&ioc, &[RELEASE]).await;
    is_served(&ioc).await;
    put_all(&ioc, &[MONO_12]).await;
    ends_with(&ioc, want).await;
    seq_stop(tid);
}

/// Its display bit is written behind the put that holds.
#[epics_base_rs::epics_test]
async fn a_blade_that_init_itself_shows_stays() {
    puts_during_init(&[BLADE_2], ((1.0, 12.0), 2.0, 0b0010)).await;
}

/// The program finds both at once.
#[epics_base_rs::epics_test]
async fn a_blade_right_behind_a_position_stays() {
    puts_during_init(&[POSITION_5, BLADE_2], ((1.0, 12.0), 2.0, 0b0010)).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_put_in_and_out_during_init_stays_out() {
    puts_during_init(&[POSITION_5, BLADE_1, BLADE_1_OUT], ((1.0, 12.0), 0.0, 0)).await;
}

#[epics_base_rs::epics_test]
async fn an_alarm_of_a_blade_during_init_leaves_the_position() {
    let puts = [BLADE_2, POSITION_5, alarm("PF:A2.OSV")];
    puts_during_init(&puts, ((1.0, 12.0), 5.0, 0b0101)).await;
}

#[epics_base_rs::epics_test]
async fn an_alarm_of_use_mono_during_init_leaves_the_energy() {
    let puts = [MONO_OFF, MONO_ON, ENERGY_20, alarm("PF:pf:useMono.OSV")];
    puts_during_init(&puts, ((0.0, 20.0), 0.0, 0)).await;
}

/// `puts` made with the bank off, before it ever calculated.
async fn puts_with_the_bank_off(saved: &str, puts: &[Put], want: Bank) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let hw = HW.replace("10", "0");
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), &hw, &format!("{SAVED_ON}{saved}")).await;
    let tid = start(&ioc, "A");
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    one_by_one(
        &ioc,
        tid,
        &[&[BANK_OFF], puts, &[MONO_12, BANK_ON]].concat(),
    )
    .await;
    ends_with(&ioc, want).await;
    for i in 0..4 {
        let shown = f64_of(&ioc, &format!("PF:pf:displayBit{}A", i + 1)).await;
        assert_eq!(shown as i16, want.2 >> i & 1, "blade {}", i + 1);
    }
    seq_stop(tid);
}

#[epics_base_rs::epics_test]
async fn a_blade_with_the_bank_off_stays() {
    puts_with_the_bank_off("", &[POSITION_5, BLADE_2], ((1.0, 12.0), 2.0, 0b0010)).await;
}

#[epics_base_rs::epics_test]
async fn a_position_behind_a_blade_with_the_bank_off_is_taken() {
    puts_with_the_bank_off("", &[BLADE_1, POSITION_5], ((1.0, 12.0), 5.0, 0b0101)).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_put_in_and_out_with_the_bank_off_stays_out() {
    puts_with_the_bank_off(SAVED_5, &[BLADE_1, BLADE_1_OUT], ((1.0, 12.0), 0.0, 0)).await;
}

macro_rules! an_alarm_with_the_bank_off {
    ($($name:ident: $saved:expr, $puts:expr => $want:expr,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            puts_with_the_bank_off($saved, &$puts, $want).await;
        }
    )*};
}
an_alarm_with_the_bank_off! {
    an_alarm_of_blade_1_with_the_bank_off_leaves_the_position:
        r#"record(bo, "PF:A1") { field(VAL, "1") }"#,
        [POSITION_5, alarm("PF:A1.OSV")] => ((1.0, 12.0), 5.0, 0b0101),
    an_alarm_of_blade_2_with_the_bank_off_leaves_the_position:
        r#"record(bo, "PF:A2") { field(VAL, "1") }"#,
        [POSITION_5, alarm("PF:A2.OSV")] => ((1.0, 12.0), 5.0, 0b0101),
    an_alarm_of_blade_3_with_the_bank_off_leaves_the_position:
        r#"record(bo, "PF:A3") { field(VAL, "1") }"#,
        [POSITION_5, alarm("PF:A3.OSV")] => ((1.0, 12.0), 5.0, 0b0101),
    an_alarm_of_blade_4_with_the_bank_off_leaves_the_position:
        r#"record(bo, "PF:A4") { field(VAL, "1") }"#,
        [POSITION_5, alarm("PF:A4.OSV")] => ((1.0, 12.0), 5.0, 0b0101),
    an_alarm_of_the_position_with_the_bank_off_leaves_the_blades:
        "", [POSITION_5, BLADE_2, alarm("PF:pf:fPosA.FVSV")] => ((1.0, 12.0), 2.0, 0b0010),
    an_alarm_of_a_bank_that_is_off_leaves_the_position:
        "", [POSITION_5, alarm("PF:pf:bankA.ZRSV")] => ((1.0, 12.0), 5.0, 0b0101),
}

/// [`SAVED_ON`] at `mono` keV and the bank's program, each blade of `away` on
/// an IOC of its own that is away: a [`Blade`] on its port.
#[cfg(tokio_backend)]
async fn blades_away<const N: usize>(
    away: [u8; N],
    mono: &str,
    extra: &str,
) -> Option<([u16; N], Arc<PvDatabase>, ScanOwner, SeqThreadId)> {
    let hold: fn() -> named_port::HeldPort = named_port::HeldPort::udp;
    let ports = named_port::rerun_holding_ports([hold; N], own_process::ca_search)?;
    let hw = HW.replace("10", mono);
    let records = format!("{SAVED_ON}{extra}");
    let (ioc, scan) = pf4_ioc(guarded_motor::client(), &hw, &records).await;
    let mut args = String::from("P=PF:,H=pf:,B=A,BP=PF:,M=PF:mono");
    for n in 1..=4 {
        let on = if away.contains(&n) { "away" } else { "A" };
        args.push_str(&format!(",B{n}={on}{n}"));
    }
    let tid = seq_pf4(&args, &ioc);
    Some((ports, ioc, scan, tid))
}

/// A database on a CA server, for the program that runs beside it and has
/// heard the first event of each of its inputs there: a later one is asked for.
#[cfg(tokio_backend)]
struct Served {
    db: Arc<PvDatabase>,
    port: u16,
    serving: tokio::task::JoinHandle<()>,
}

#[cfg(tokio_backend)]
impl Served {
    async fn start(db: Arc<PvDatabase>, port: u16) -> Self {
        let server = CaServer::from_parts(db.clone(), port, Some(0), None, None)
            .await
            .unwrap();
        let serving = tokio::spawn(async move {
            let _ = server.run().await;
        });
        let its = channels(|pv| db.get_pv(pv).is_ok()).await;
        assert!(!its.is_empty());
        let heard = async || {
            let known = KNOWN.lock().unwrap();
            let mut its = its.iter().map(|(mark, at)| known[mark].pvs[*at].1);
            its.all(|link| link == Link::Heard)
        };
        assert!(
            once(heard, true).await,
            "not all of the IOC is heard in {FACT_BUDGET:?}"
        );
        Self { db, port, serving }
    }

    /// The IOC goes, and comes back with `db`.
    async fn restart(&mut self, db: Arc<PvDatabase>) {
        self.go().await;
        *self = Self::start(db, self.port).await;
    }

    /// The IOC goes, to come back later.
    async fn go(&mut self) {
        let db = self.db.clone();
        seen_to_go(|pv| db.get_pv(pv).is_ok(), async || self.stop().await).await;
    }

    async fn stop(&mut self) {
        self.serving.abort();
        let _ = (&mut self.serving).await;
    }
}

/// The IOC of blade `n`.
#[cfg(tokio_backend)]
struct Blade(Served, u8);

#[cfg(tokio_backend)]
impl Blade {
    async fn start(port: u16, n: u8, val: u8) -> Self {
        Self(Served::start(Self::db(n, val).await, port).await, n)
    }

    async fn restart(&mut self, val: u8) {
        self.0.restart(Self::db(self.1, val).await).await;
    }

    async fn db(n: u8, val: u8) -> Arc<PvDatabase> {
        let record = format!(r#"record(bo, "PF:away{n}") {{ field(VAL, "{val}") }}"#);
        let builder = IocBuilder::new().db_string(&record, &macros(&[])).unwrap();
        builder.build_served().await.unwrap().0
    }

    async fn is_in(&self) -> bool {
        f64_of(&self.0.db, &format!("PF:away{}", self.1)).await == 1.0
    }

    async fn stop(mut self) {
        self.0.stop().await;
    }
}

/// `puts` made while the program waits for the IOC of blade 4.
#[cfg(tokio_backend)]
async fn puts_with_blade_4_away(saved: &str, puts: &[(&str, EpicsValue)], want: Bank) {
    WAITS_FOR_BLADE_4.store(true, Ordering::Relaxed);
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "10", saved).await else {
        return;
    };
    for (pv, v) in puts {
        is_told(&ioc, MARK).await;
        put(&ioc, pv, v.clone()).await;
    }
    is_told(&ioc, MARK).await;
    assert_ne!(seq_current_state(tid), Some("idle"));
    let blade = Blade::start(port, 4, 0).await;
    ends_with(&ioc, want).await;
    seq_stop(tid);
    blade.stop().await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_while_another_ones_ioc_is_away_stays() {
    puts_with_blade_4_away("", &[BLADE_1], ((1.0, 10.0), 1.0, 0b0001)).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_behind_a_blade_while_another_ones_ioc_is_away_is_taken() {
    puts_with_blade_4_away("", &[BLADE_1, POSITION_5], ((1.0, 10.0), 5.0, 0b0101)).await;
}

#[cfg(tokio_backend)]
const SAVED_MONO_OFF: &str = r#"record(bo, "PF:pf:useMono") { field(VAL, "0") }"#;

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn use_mono_on_behind_an_energy_while_a_blades_ioc_is_away_follows_the_mono() {
    let puts = [ENERGY_20, MONO_ON];
    puts_with_blade_4_away(SAVED_MONO_OFF, &puts, ((1.0, 10.0), 0.0, 0)).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_energy_behind_use_mono_on_while_a_blades_ioc_is_away_stays() {
    let puts = [MONO_ON, ENERGY_20];
    puts_with_blade_4_away(SAVED_MONO_OFF, &puts, ((0.0, 20.0), 0.0, 0)).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_alarm_of_a_blade_while_another_ones_ioc_is_away_leaves_the_position() {
    let puts = [BLADE_2, POSITION_5, alarm("PF:A2.OSV")];
    puts_with_blade_4_away("", &puts, ((1.0, 10.0), 5.0, 0b0101)).await;
}

/// Nobody moved it: the saved position counts.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_that_is_in_as_its_ioc_comes_late_is_no_move() {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "0", SAVED_5).await else {
        return;
    };
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    let blade = Blade::start(port, 4, 1).await;
    let shown = async || f64_of(&ioc, "PF:pf:displayBit4A").await;
    assert_eq!(once(shown, 1.0).await, 1.0);
    put_all(&ioc, &[MONO_12]).await;
    ends_with(&ioc, ((1.0, 12.0), 5.0, 0b0101)).await;
    assert!(!blade.is_in().await);
    seq_stop(tid);
    blade.stop().await;
}

/// The blades' IOC comes back, before the bank ever calculated: the client
/// delivers `events` of blade 1 in one go. Then the mono comes.
#[cfg(tokio_backend)]
async fn behind_a_reconnect(
    events: &[f64],
) -> Option<(&'static Server, Arc<PvDatabase>, ScanOwner, SeqThreadId)> {
    let server: &'static Server = Box::leak(Box::new(Server::start(None)?));
    let stall = server.stall('m');
    let reactor = task::Reactor::current().unwrap();
    let client = IocBuilder::new().register_link_type("ca", move |db| {
        epics_ca_rs::calink::calink_link_set_install(db, reactor)
    });
    let (ioc, scan) = pf4_ioc(client, HW, &format!("{SAVED_ON}{SAVED_5}")).await;
    let args = "P=PF:,H=pf:,B=A,BP=,B1=A,B2=B,B3=C,B4=D,M=m";
    let tid = seq_pf4(args, &ioc);
    let mut away = None;
    let close = async || {
        drop(server.monitored("ABCD").await);
        away = Some(server.stall('A'));
        server.monitored("ABCD").await.close();
    };
    seen_to_go(|pv| "ABCD".contains(pv), close).await;
    drop(away);
    {
        let blades = server.reconnected("ABCD").await;
        blades.segment(["B", "C", "D"].map(|name| blades.event(name, 0.0)));
        blades.segment(events.iter().map(|&val| blades.event("A", val)));
    }
    let last = events.last().unwrap();
    is_heard("A", &EpicsValue::Double(*last)).await;
    drop(stall);
    {
        let mono = server.monitored("m").await;
        mono.segment([mono.event("m", 12.0)]);
    }
    Some((server, ioc, scan, tid))
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_put_right_behind_its_reconnect_stays() {
    let Some((_server, ioc, _scan, tid)) = behind_a_reconnect(&[0.0, 1.0]).await else {
        return;
    };
    let pos = async || f64_of(&ioc, "PF:pf:fPosA").await;
    assert_eq!(once(pos, 1.0).await, 1.0);
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    seq_stop(tid);
}

/// An alarm posts it once more: the saved position is driven.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_alarm_right_behind_a_blades_reconnect_leaves_the_position() {
    let Some((server, ioc, _scan, tid)) = behind_a_reconnect(&[1.0, 1.0]).await else {
        return;
    };
    for name in ["A", "C", "B", "D"] {
        let mut blades = server.written(name).await;
        let done = blades.written(name, ECA_NORMAL);
        blades.segment([done]);
    }
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    assert_eq!(f64_of(&ioc, "PF:pf:fPosA").await, 5.0);
    seq_stop(tid);
}

/// The bank follows the mono at `before`, `puts` are made while blade 4's IOC
/// is away, and it comes back with the blade at each of `vals` in turn.
#[cfg(tokio_backend)]
async fn puts_while_blade_4_is_gone(
    before: &[Put],
    puts: &[Put],
    vals: &[u8],
    want: Bank,
    in_: bool,
) {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "10", "").await else {
        return;
    };
    let mut blade = Blade::start(port, 4, 0).await;
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    one_by_one(&ioc, tid, before).await;
    blade.0.go().await;
    is_told(&ioc, MARK).await;
    one_by_one(&ioc, tid, puts).await;
    blade = Blade::start(port, 4, vals[0]).await;
    for &val in &vals[1..] {
        blade.restart(val).await;
    }
    if puts.contains(&BANK_OFF) {
        put_all(&ioc, &[BANK_ON]).await;
    }
    ends_with(&ioc, want).await;
    assert_eq!(once(async || blade.is_in().await, in_).await, in_);
    seq_stop(tid);
    blade.stop().await;
}

macro_rules! while_blade_4_is_gone {
    ($($name:ident: $before:expr, $puts:expr, $vals:expr => $want:expr, $in:expr;)*) => {$(
        #[cfg(tokio_backend)]
        #[epics_base_rs::epics_test]
        async fn $name() {
            puts_while_blade_4_is_gone(&$before, &$puts, &$vals, $want, $in).await;
        }
    )*};
}
while_blade_4_is_gone! {
    a_position_asked_for_while_a_blades_ioc_is_away_puts_it_in:
        [position(1)], [position(12)], [0] => ((1.0, 10.0), 12.0, 0b0100), true;
    a_position_asked_for_while_a_blades_ioc_is_away_takes_it_out:
        [position(12)], [POSITION_5], [1] => ((1.0, 10.0), 5.0, 0b0101), false;
    a_position_asked_for_while_a_blades_ioc_is_away_waits_for_the_bank:
        [position(1)], [position(12), BANK_OFF], [0] => ((1.0, 10.0), 12.0, 0b0100), true;
    a_position_asked_for_with_the_bank_off_goes_over_a_blade_that_comes_back:
        [position(1)], [BANK_OFF, POSITION_5], [1] => ((1.0, 10.0), 5.0, 0b0101), false;
    a_blade_moved_behind_a_position_that_did_not_reach_another_stays:
        [POSITION_5], [position(12), BLADE_1], [0] => ((1.0, 10.0), 5.0, 0b0101), false;
    a_blade_that_comes_back_elsewhere_from_a_position_is_shown:
        [position(12)], [], [0] => ((1.0, 10.0), 4.0, 0b0100), false;
    a_blade_that_a_position_left_where_it_was_is_shown_as_it_comes_back:
        [position(1), POSITION_5], [], [1] => ((1.0, 10.0), 13.0, 0b0101), true;
    a_blade_that_came_back_to_its_position_is_shown_where_it_is_next:
        [position(1)], [position(12)], [1, 0] => ((1.0, 10.0), 4.0, 0b0100), false;
    a_position_the_other_blades_have_is_owed_to_the_one_that_is_away:
        [], [BANK_OFF, BLADE_3, position(4), BANK_ON], [1] => ((1.0, 10.0), 4.0, 0b0100), false;
    a_position_the_blades_have_already_is_owed_to_none:
        [BANK_OFF, BLADE_3, position(4), BANK_ON], [], [1] => ((1.0, 10.0), 12.0, 0b0100), true;
    a_label_written_while_a_blades_ioc_is_away_asks_for_no_position:
        [position(4)], [("PF:pf:fPosA.FRST", EpicsValue::String("x".into()))], [1] => ((1.0, 10.0), 12.0, 0b0100), true;
}

/// The bank waited its time for the IOC and has gone to its position.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_that_comes_late_to_a_position_is_put_there() {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "10", SAVED_5).await else {
        return;
    };
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
    let blade = Blade::start(port, 4, 1).await;
    assert!(!once(async || blade.is_in().await, false).await);
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
    seq_stop(tid);
    blade.stop().await;
}

/// All out is what the blades heard so far have.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_that_comes_in_late_to_all_out_is_taken_out() {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "10", "").await else {
        return;
    };
    let label = async || string_of(&ioc, "PF:pf:fPosA.ZRST").await;
    assert_eq!(once(label, OPEN.into()).await, OPEN);
    is_served(&ioc).await;
    let blade = Blade::start(port, 4, 1).await;
    assert!(!once(async || blade.is_in().await, false).await);
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    seq_stop(tid);
    blade.stop().await;
}

/// The bank's restarted IOC shows another position, and nobody asked for it.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_that_did_not_reach_a_blade_goes_as_the_banks_ioc_restarts() {
    let hold: fn() -> named_port::HeldPort = named_port::HeldPort::udp;
    let ports = named_port::rerun_holding_ports([hold; 2], own_process::ca_search);
    let Some([banks, blades]) = ports else {
        return;
    };
    let builder = guarded_motor::client().db_string(HW, &macros(&[])).unwrap();
    let (ioc, _) = builder.build_served().await.unwrap();
    let _scan = ScanOwner::start(ioc.clone());
    let (bank, _) = pf4_ioc(IocBuilder::new(), "", &format!("{SAVED_ON}{SAVED_5}")).await;
    let args = "P=PF:,H=pf:,B=A,BP=PF:,M=PF:mono,B1=A1,B2=A2,B3=A3,B4=away4";
    let tid = seq_pf4(args, &ioc);
    let mut bank = Served::start(bank, banks).await;
    let at = async |bank: &Served, bit: u8| {
        let shown = f64_of(&bank.db, &format!("PF:pf:displayBit{bit}A")).await;
        (f64_of(&bank.db, "PF:pf:fPosA").await, shown)
    };
    assert_eq!(
        once(async || at(&bank, 3).await, (5.0, 1.0)).await,
        (5.0, 1.0)
    );
    is_served(&bank.db).await;
    let (restarted, _) = pf4_ioc(IocBuilder::new(), "", &format!("{SAVED_ON}{SAVED_3}")).await;
    bank.restart(restarted).await;
    assert_eq!(
        once(async || at(&bank, 3).await, (5.0, 1.0)).await,
        (5.0, 1.0)
    );
    let blade = Blade::start(blades, 4, 1).await;
    assert_eq!(
        once(async || at(&bank, 4).await, (13.0, 1.0)).await,
        (13.0, 1.0)
    );
    nothing_comes().await;
    assert!(blade.is_in().await);
    seq_stop(tid);
    blade.stop().await;
    bank.stop().await;
}

/// What is done around a restart of blade 4's IOC, before the bank ever
/// calculated.
#[cfg(tokio_backend)]
enum Step {
    Put((&'static str, EpicsValue)),
    /// The blade by hand, at its own IOC.
    Hand(u8),
    /// The IOC comes back with the blade as it was.
    Restart,
}

/// `steps`, the mono's first energy, then the bank on: it ends with `want`,
/// and blade 4 `in_` or out.
#[cfg(tokio_backend)]
async fn around_a_restart(steps: &[Step], want: Bank, in_: bool) {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "0", "").await else {
        return;
    };
    let mut blade = Blade::start(port, 4, 1).await;
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    for step in steps
        .iter()
        .chain(&[Step::Put(MONO_12), Step::Put(BANK_ON)])
    {
        let of_blade_4 = |val: u8| ("PF:away4", EpicsValue::Enum(val.into()));
        let put = match step {
            Step::Put(put) => {
                one_by_one(&ioc, tid, std::slice::from_ref(put)).await;
                continue;
            }
            Step::Hand(val) => {
                let (pv, val) = of_blade_4(*val);
                put(&blade.0.db, pv, val.clone()).await;
                is_heard(pv, &val).await;
                (pv, val)
            }
            Step::Restart => {
                let val = u8::from(blade.is_in().await);
                blade.restart(val).await;
                of_blade_4(val)
            }
        };
        is_taken(&ioc, tid, &put).await;
    }
    ends_with(&ioc, want).await;
    assert_eq!(blade.is_in().await, in_);
    seq_stop(tid);
    blade.stop().await;
}

/// The IOC sends where its blade is once more: nobody moved it.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_asked_for_before_a_blades_ioc_restarts_is_taken() {
    let steps = [Step::Put(POSITION_5), Step::Restart];
    around_a_restart(&steps, ((1.0, 12.0), 5.0, 0b0101), false).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_asked_for_before_a_restart_with_the_bank_off_is_taken() {
    let off = ("PF:pf:bankA", EpicsValue::Enum(0));
    let steps = [Step::Put(off), Step::Put(POSITION_5), Step::Restart];
    around_a_restart(&steps, ((1.0, 12.0), 5.0, 0b0101), false).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_moved_before_its_ioc_restarts_stays() {
    let steps = [
        Step::Hand(0),
        Step::Put(POSITION_5),
        Step::Hand(1),
        Step::Restart,
    ];
    around_a_restart(&steps, ((1.0, 12.0), 8.0, 0), true).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_moved_after_its_ioc_restarted_stays() {
    let steps = [
        Step::Hand(0),
        Step::Put(POSITION_5),
        Step::Restart,
        Step::Hand(1),
    ];
    around_a_restart(&steps, ((1.0, 12.0), 8.0, 0), true).await;
}

/// Blade 1's IOC restarts while the program waits for that of blade 4.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_asked_for_before_a_restart_with_another_blade_away_is_taken() {
    WAITS_FOR_BLADE_4.store(true, Ordering::Relaxed);
    let Some((ports, ioc, _scan, tid)) = blades_away([1, 4], "10", "").await else {
        return;
    };
    let mut first = Blade::start(ports[0], 1, 0).await;
    put_all(&ioc, &[POSITION_5]).await;
    is_told(&ioc, MARK).await;
    first.restart(0).await;
    assert_ne!(seq_current_state(tid), Some("idle"));
    let last = Blade::start(ports[1], 4, 0).await;
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0100)).await;
    assert!(first.is_in().await);
    seq_stop(tid);
    first.stop().await;
    last.stop().await;
}

/// The program is in a put as the IOC goes and as it comes.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_asked_for_before_a_restart_nobody_waits_for_is_taken() {
    let held = holding(DISPLAY_BIT);
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "0", &held).await else {
        return;
    };
    let mut blade = Blade::start(port, 4, 1).await;
    let puts = async || f64_of(&ioc, "PF:puts").await;
    assert_eq!(once(puts, 1.0).await, 1.0);
    put_all(&ioc, &[POSITION_5]).await;
    blade.restart(1).await;
    assert_eq!(puts().await, 1.0);
    put_all(&ioc, &[RELEASE]).await;
    is_served(&ioc).await;
    put_all(&ioc, &[MONO_12]).await;
    ends_with(&ioc, ((1.0, 12.0), 5.0, 0b0101)).await;
    assert!(!blade.is_in().await);
    seq_stop(tid);
    blade.stop().await;
}

/// The program and the blades on one IOC at `mono` keV, the bank on another:
/// it restarts with `saved` once `before` is put at the program's. With the
/// blades it ends with `want` after `then` is put there. Gives `bankA`.
#[cfg(tokio_backend)]
async fn the_banks_ioc_restarts(
    mono: &str,
    before: &[(&str, EpicsValue)],
    saved: &str,
    then: &[(&str, EpicsValue)],
    want: Bank,
) -> Option<f64> {
    let port = guarded_motor::rerun()?;
    let hw = HW.replace("10", mono);
    let builder = guarded_motor::client()
        .db_string(&hw, &macros(&[]))
        .unwrap();
    let (ioc, _) = builder.build_served().await.unwrap();
    let _scan = ScanOwner::start(ioc.clone());
    let tid = start(&ioc, "A");
    let (bank, _) = pf4_ioc(IocBuilder::new(), "", SAVED_ON).await;
    let mut bank = Served::start(bank, port).await;
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    is_served(&bank.db).await;
    let put = async |(pv, v): &(&str, EpicsValue), bank: &PvDatabase| {
        let db = if pv.starts_with("PF:pf:") {
            bank
        } else {
            &*ioc
        };
        put_all(db, &[(*pv, v.clone())]).await;
    };
    for one in before {
        put(one, &bank.db).await;
        is_heard(one.0, &one.1).await;
        is_taken(&bank.db, tid, one).await;
    }
    let (restarted, _scan) = pf4_ioc(IocBuilder::new(), "", &format!("{SAVED_ON}{saved}")).await;
    bank.restart(restarted).await;
    for one in then {
        put(one, &bank.db).await;
    }
    let now = async || {
        let pos = f64_of(&bank.db, "PF:pf:fPosA").await;
        let mut shown = 0;
        for i in 0..4 {
            let bit = format!("PF:pf:displayBit{}A", i + 1);
            shown |= (f64_of(&bank.db, &bit).await as i16) << i;
        }
        let bank = (energy(&bank.db).await, pos, blades(&ioc).await);
        (bank, shown)
    };
    let want = (want, want.2);
    assert_eq!(once(now, want).await, want);
    nothing_comes().await;
    assert_eq!(now().await, want);
    let on = f64_of(&bank.db, "PF:pf:bankA").await;
    seq_stop(tid);
    bank.stop().await;
    Some(on)
}

/// Its saved position is where it was, and nobody asked for it again.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_moved_before_the_banks_ioc_restarts_stays() {
    let want = ((1.0, 12.0), 1.0, 0b0001);
    the_banks_ioc_restarts("0", &[BLADE_1], SAVED_5, &[MONO_12], want).await;
}

/// It has not saved what its buttons showed.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_is_shown_again_as_the_banks_ioc_restarts() {
    let want = ((1.0, 10.0), 1.0, 0b0001);
    the_banks_ioc_restarts("10", &[BLADE_1], SAVED_1, &[], want).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_is_shown_again_as_the_banks_ioc_restarts_with_the_bank_off() {
    let saved = format!("{SAVED_1}{SAVED_OFF}{SAVED_LOCAL}{SAVED_MONO_OFF}");
    let want = ((0.0, 8.0), 1.0, 0b0001);
    the_banks_ioc_restarts("10", &[BLADE_1], &saved, &[], want).await;
}

/// The position asked for with the bank off is lost with the IOC, and nobody
/// asked for the one it has saved.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_that_waits_for_the_bank_is_dropped_as_its_ioc_restarts() {
    let before = [BLADE_1, BANK_OFF, POSITION_5];
    let saved = format!("{SAVED_3}{SAVED_OFF}");
    let want = ((1.0, 10.0), 1.0, 0b0001);
    the_banks_ioc_restarts("10", &before, &saved, &[BANK_ON], want).await;
}

/// What waits is still what its IOC shows, so it was never taken back.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_that_waits_for_the_bank_and_comes_back_is_taken() {
    let before = [BLADE_1, BANK_OFF, POSITION_5];
    let saved = format!("{SAVED_5}{SAVED_OFF}");
    let want = ((1.0, 10.0), 5.0, 0b0101);
    the_banks_ioc_restarts("10", &before, &saved, &[BANK_ON], want).await;
}

/// It shows the blades that are in, and is not put on for that.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_bank_saved_off_stays_off_as_its_ioc_restarts() {
    let saved = format!("{SAVED_3}{SAVED_OFF}");
    let want = ((1.0, 10.0), 3.0, 0b0001);
    let on = the_banks_ioc_restarts("10", &[BLADE_1], &saved, &[], want).await;
    assert!(on.is_none_or(|on| on == 0.0));
}

/// What stands between a client and the IOC of `bankA`.
#[cfg(tokio_backend)]
#[derive(Default)]
struct Relay {
    line: Mutex<Line>,
    changed: Condvar,
}

#[cfg(tokio_backend)]
#[derive(Default)]
struct Line {
    circuits: Vec<TcpStream>,
    cut: bool,
    holds: Option<u16>,
    held: bool,
}

#[cfg(tokio_backend)]
impl Relay {
    fn start(port: u16, server: u16) -> Arc<Self> {
        let relay = Arc::new(Self::default());
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
        let accepting = relay.clone();
        std::thread::spawn(move || {
            for client in listener.incoming() {
                let client = client.unwrap();
                let mut line = accepting.line.lock().unwrap();
                if line.cut {
                    continue;
                }
                let server = TcpStream::connect((Ipv4Addr::LOCALHOST, server)).unwrap();
                let mut from = client.try_clone().unwrap();
                let mut to = server.try_clone().unwrap();
                line.circuits
                    .extend([client.try_clone().unwrap(), server.try_clone().unwrap()]);
                std::thread::spawn(move || std::io::copy(&mut from, &mut to));
                let relay = accepting.clone();
                std::thread::spawn(move || relay.replies(server, client, port));
            }
        });
        relay
    }

    fn replies(&self, mut server: TcpStream, mut client: TcpStream, port: u16) {
        let mut head = [0; CaHeader::SIZE];
        while server.read_exact(&mut head).is_ok() {
            let mut reply = CaHeader::from_bytes(&head).unwrap();
            let mut body = vec![0; reply.postsize.into()];
            if server.read_exact(&mut body).is_err() {
                return;
            }
            match reply.cmmd {
                CA_PROTO_SEARCH => reply.data_type = port,
                CA_PROTO_EVENT_ADD => {
                    let mut line = self.line.lock().unwrap();
                    if line.holds == Some(u16::from_be_bytes([body[14], body[15]])) {
                        line.held = true;
                        drop(self.changed.wait_while(line, |line| line.held).unwrap());
                    }
                }
                _ => {}
            }
            let frame = [&reply.to_bytes()[..], &body].concat();
            if client.write_all(&frame).is_err() {
                return;
            }
        }
    }

    /// The next event of `value`, and all behind it, waits for `pass`.
    fn hold(&self, value: u16) {
        self.line.lock().unwrap().holds = Some(value);
    }

    async fn holds(&self) {
        let held = async || self.line.lock().unwrap().held;
        assert!(once(held, true).await);
    }

    fn pass(&self) {
        let mut line = self.line.lock().unwrap();
        (line.holds, line.held) = (None, false);
        self.changed.notify_all();
    }

    fn cut(&self) {
        {
            let mut line = self.line.lock().unwrap();
            line.cut = true;
            for circuit in line.circuits.drain(..) {
                let _ = circuit.shutdown(Shutdown::Both);
            }
        }
        self.pass();
    }

    fn mend(&self) {
        self.line.lock().unwrap().cut = false;
    }
}

/// `bankA` on an IOC of its own behind `relay`, the rest beside the program.
#[cfg(tokio_backend)]
struct BankApart {
    relay: Arc<Relay>,
    bank: Arc<PvDatabase>,
    ioc: Arc<PvDatabase>,
    _scan: ScanOwner,
    tid: SeqThreadId,
}

#[cfg(tokio_backend)]
impl BankApart {
    /// On at 8 keV with `useMono` off, so that no mono asks for a calculation
    /// later on, and with blade 1 in.
    async fn start() -> Option<Self> {
        let [port, server] = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp, named_port::HeldPort::tcp_and_udp],
            |[port, _]| own_process::ca_name_servers([port]),
        )?;
        let record = r#"record(mbbo, "PF:pf:bankA") { field(VAL, "1") }"#;
        let builder = IocBuilder::new().db_string(record, &macros(&[])).unwrap();
        let bank = builder.build_served().await.unwrap().0;
        let serving = CaServer::from_parts(bank.clone(), server, None, None, None)
            .await
            .unwrap();
        tokio::spawn(async move {
            let _ = serving.run().await;
        });
        let relay = Relay::start(port, server);

        let elsewhere = |db: &str| db.replace("bank$(B)", "notTheBank$(B)");
        let of_a = macros(&[("P", "PF:"), ("H", "pf:"), ("A", "A"), ("B", "A")]);
        let off = r#"record(bo, "PF:pf:useMono") { field(VAL, "0") }"#;
        let file = |name| std::fs::read_to_string(format!("{DB}{name}")).unwrap();
        let ioc = guarded_motor::client()
            .register_record_type("transform", || Box::new(TransformRecord::default()))
            .register_record_type("busy", || Box::new(BusyRecord::default()))
            .db_string(&(HW.to_owned() + &file("pf4common.db")), &of_a)
            .unwrap()
            .db_string(&elsewhere(&file("pf4bank.db")), &of_a)
            .unwrap()
            .db_string(&elsewhere(&SAVED_ON.replace("bankA", "bank$(B)")), &of_a)
            .unwrap()
            .db_string(&format!("{SAVED_LOCAL}{off}{MARKS}"), &macros(&[]))
            .unwrap()
            .build_served()
            .await
            .unwrap()
            .0;
        let _scan = ScanOwner::start(ioc.clone());
        let tid = start(&ioc, "A");
        ends_with(&ioc, ((0.0, 8.0), 0.0, 0)).await;
        put_all(&ioc, &[BLADE_1]).await;
        ends_with(&ioc, ((0.0, 8.0), 1.0, 0b0001)).await;
        is_served(&ioc).await;
        Some(Self {
            relay,
            bank,
            ioc,
            _scan,
            tid,
        })
    }

    async fn goes(&self) {
        let cut = async || self.relay.cut();
        seen_to_go(|pv| self.bank.get_pv(pv).is_ok(), cut).await;
    }

    /// Its IOC restarts with `saved`, and is connected but not heard yet.
    async fn restarts(&self, saved: u16) {
        self.goes().await;
        self.put(saved).await;
        self.relay.hold(saved);
        self.relay.mend();
        self.relay.holds().await;
    }

    async fn put(&self, bank: u16) {
        put_all(&self.bank, &[("PF:pf:bankA", EpicsValue::Enum(bank))]).await;
    }

    /// Blade 1 is the thickest from here on: position 1 is blade 2, 3 is 2 and 3.
    async fn blade_1_gets_thicker(&self) {
        put_all(&self.ioc, &[("PF:pf:f1A", EpicsValue::Double(1.0))]).await;
    }

    async fn on(&self) -> f64 {
        f64_of(&self.bank, "PF:pf:bankA").await
    }
}

/// The blade is shown, and the bank is not put on for that.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_blade_moved_before_the_restarted_bank_is_heard_leaves_it_off() {
    let Some(pf) = BankApart::start().await else {
        return;
    };
    pf.restarts(0).await;
    put_all(&pf.ioc, &[BLADE_2]).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 3.0, 0b0011)).await;
    assert_eq!(pf.on().await, 0.0);
    pf.relay.pass();
    let state = async || seq_current_state(pf.tid);
    assert_eq!(once(state, Some("bankOff")).await, Some("bankOff"));
    nothing_comes().await;
    assert_eq!(pf.on().await, 0.0);
    seq_stop(pf.tid);
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_position_asked_for_before_the_restarted_bank_is_heard_waits_for_it() {
    let Some(pf) = BankApart::start().await else {
        return;
    };
    pf.restarts(0).await;
    put_all(&pf.ioc, &[POSITION_5]).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 5.0, 0b0001)).await;
    pf.relay.pass();
    ends_with(&pf.ioc, ((0.0, 8.0), 5.0, 0b0001)).await;
    assert_eq!(pf.on().await, 0.0);
    pf.put(1).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 5.0, 0b0101)).await;
    seq_stop(pf.tid);
}

/// The bank is known as off, and on as its IOC comes back.
#[cfg(tokio_backend)]
async fn puts_while_the_banks_ioc_is_away(puts: &[Put], want: Bank) {
    let Some(pf) = BankApart::start().await else {
        return;
    };
    pf.put(0).await;
    let state = async || seq_current_state(pf.tid);
    assert_eq!(once(state, Some("bankOff")).await, Some("bankOff"));
    pf.goes().await;
    for put in puts {
        put_all(&pf.ioc, std::slice::from_ref(put)).await;
        is_told(&pf.ioc, MARK).await;
    }
    pf.put(1).await;
    pf.relay.mend();
    ends_with(&pf.ioc, want).await;
    seq_stop(pf.tid);
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_energy_typed_while_the_banks_ioc_is_away_counts() {
    let want = ((0.0, 20.0), 1.0, 0b0001);
    puts_while_the_banks_ioc_is_away(&[MONO_ON, ENERGY_20], want).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn use_mono_on_behind_an_energy_while_the_banks_ioc_is_away_counts() {
    let want = ((1.0, 10.0), 1.0, 0b0001);
    puts_while_the_banks_ioc_is_away(&[ENERGY_20, MONO_ON], want).await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn use_mono_off_and_on_behind_an_energy_while_the_banks_ioc_is_away_counts() {
    let puts = [MONO_ON, ENERGY_20, MONO_OFF, MONO_ON];
    let want = ((1.0, 10.0), 1.0, 0b0001);
    puts_while_the_banks_ioc_is_away(&puts, want).await;
}

/// The calculation's labels post the position, and the bank's IOC restarts
/// before the program can go on.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_calculated_position_waits_for_the_restarted_bank() {
    let Some(pf) = BankApart::start().await else {
        return;
    };
    pf.relay.hold(2);
    pf.blade_1_gets_thicker().await;
    pf.relay.holds().await;
    pf.restarts(0).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 1.0, 0b0001)).await;
    pf.relay.pass();
    ends_with(&pf.ioc, ((0.0, 8.0), 1.0, 0b0001)).await;
    assert_eq!(pf.on().await, 0.0);
    pf.put(1).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 1.0, 0b0010)).await;
    seq_stop(pf.tid);
}

/// The blade moved behind it asks for less than a new calculation.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_thickness_changed_while_the_banks_ioc_is_away_counts_as_it_returns() {
    let Some(pf) = BankApart::start().await else {
        return;
    };
    pf.goes().await;
    is_told(&pf.ioc, MARK).await;
    pf.blade_1_gets_thicker().await;
    is_told(&pf.ioc, MARK).await;
    put_all(&pf.ioc, &[BLADE_2]).await;
    ends_with(&pf.ioc, ((0.0, 8.0), 3.0, 0b0011)).await;
    pf.relay.mend();
    ends_with(&pf.ioc, ((0.0, 8.0), 3.0, 0b0110)).await;
    seq_stop(pf.tid);
}

/// The display bits are on an IOC of their own, so that they connect without
/// `fPosA`. It restarts with the bank on, and with it off.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn display_bits_that_connect_alone_show_the_blades() {
    let hold: fn() -> named_port::HeldPort = named_port::HeldPort::udp;
    let Some([port]) = named_port::rerun_holding_ports([hold], own_process::ca_search) else {
        return;
    };
    let bit = |n| format!("PF:pf:displayBit{n}A");
    let records = |of: &str| -> String {
        (1..=4)
            .map(|n| format!("record({of}, \"{}\") {{}}\n", bit(n)))
            .collect()
    };
    let displays = async || {
        let builder = IocBuilder::new().db_string(&records("bo"), &macros(&[]));
        builder.unwrap().build_served().await.unwrap().0
    };
    let without = format!("{SAVED_ON}{}", records("\"#\""));
    let (ioc, _scan) = pf4_ioc(guarded_motor::client(), HW, &without).await;
    let tid = start(&ioc, "A");
    let mut bits = Served::start(displays().await, port).await;
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("idle")).await, Some("idle"));
    put_all(&ioc, &[BLADE_1]).await;
    let shown = async |db: &PvDatabase| f64_of(db, &bit(1)).await;
    assert_eq!(once(async || shown(&bits.db).await, 1.0).await, 1.0);
    is_served(&ioc).await;
    bits.restart(displays().await).await;
    assert_eq!(once(async || shown(&bits.db).await, 1.0).await, 1.0);
    bank_off(&ioc, tid).await;
    bits.restart(displays().await).await;
    assert_eq!(once(async || shown(&bits.db).await, 1.0).await, 1.0);
    seq_stop(tid);
    bits.stop().await;
}

/// The energy a restarted IOC has saved is no operator's.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn use_mono_stays_on_as_the_banks_ioc_restarts() {
    let want = ((1.0, 10.0), 0.0, 0);
    the_banks_ioc_restarts("10", &[], SAVED_LOCAL, &[], want).await;
}

async fn a_position_in_the_first_calculation(rec: &str, position: u16, want: Bank) {
    let position = ("PF:pf:fPosA", EpicsValue::Enum(position));
    in_the_first_calculation(rec, position, want, true).await;
}

/// `asked` for behind a blade, as the first calculation begins: in the
/// program's put to `rec`. The bank is `on` in the end.
async fn in_the_first_calculation(rec: &str, asked: (&str, EpicsValue), want: Bank, on: bool) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = without_an_energy(rec).await;
    is_told(&ioc, MARK).await;
    put_all(&ioc, &[RELEASE, BLADE_1]).await;
    is_served(&ioc).await;
    put_all(&ioc, &[HOLD]).await;
    let puts = async || f64_of(&ioc, "PF:puts").await;
    let held = puts().await + 1.0;
    put_all(&ioc, &[MONO_12]).await;
    assert_eq!(once(puts, held).await, held);
    put_all(&ioc, &[asked]).await;
    is_told(&ioc, MARK).await;
    put_all(&ioc, &[RELEASE]).await;
    ends_with(&ioc, want).await;
    if on {
        rests(BANK_ON.0).await;
    }
    assert_eq!(f64_of(&ioc, BANK_ON.0).await, f64::from(on));
    seq_stop(tid);
}

const BANK: &str = r#"mbbo, "PF:pf:bankA""#;

#[epics_base_rs::epics_test]
async fn a_position_just_before_the_first_calculation_is_taken() {
    a_position_in_the_first_calculation(BANK, 5, ((1.0, 12.0), 5.0, 0b0101)).await;
}

/// It is none, so the blades are shown.
#[epics_base_rs::epics_test]
async fn a_position_past_15_just_before_the_first_calculation_is_passed_over() {
    a_position_in_the_first_calculation(BANK, 20, ((1.0, 12.0), 1.0, 0b0001)).await;
}

#[epics_base_rs::epics_test]
async fn a_position_during_the_first_calculation_is_taken() {
    let rec = r#"mbbo, "PF:pf:fPosA""#;
    a_position_in_the_first_calculation(rec, 5, ((1.0, 12.0), 5.0, 0b0101)).await;
}

#[epics_base_rs::epics_test]
async fn a_bank_put_off_during_the_first_calculation_stays_off() {
    let rec = r#"mbbo, "PF:pf:fPosA""#;
    let want = ((1.0, 12.0), 1.0, 0b0001);
    in_the_first_calculation(rec, BANK_OFF, want, false).await;
}

/// `fPosA` has shown the blade by then: a put of what it is already posts
/// nothing.
#[epics_base_rs::epics_test]
async fn the_saved_position_during_the_first_calculation_is_taken() {
    let rec = r#"mbbo, "PF:pf:fPosA""#;
    a_position_in_the_first_calculation(rec, 0, ((1.0, 12.0), 0.0, 0)).await;
}

/// A bank as its records and its blades are to be, its mono at 10 keV. The
/// newest counts of a position and a move of the blades, and of an energy and
/// the mono; a PV that connects asks for nothing.
struct Asked {
    seed: u64,
    use_mono: bool,
    /// An energy, by an operator: `useMono` goes off for it.
    typed: bool,
    local: f64,
    bank: bool,
    pos: u8,
    blades: u8,
    by_hand: bool,
    log: String,
}

/// What comes next, `Restart` that of blade 4's IOC.
enum Input {
    Put(&'static str, EpicsValue),
    Blade4,
    Restart,
}

impl Asked {
    fn new(seed: u64) -> Self {
        let mut new = Self {
            seed,
            use_mono: true,
            typed: false,
            local: 0.0,
            bank: true,
            pos: 0,
            blades: 0,
            by_hand: false,
            log: format!("seed {seed}:"),
        };
        new.use_mono = new.pick(2) == 1;
        new.pos = new.pick(16);
        new
    }

    fn saved(&self) -> String {
        let (on, pos) = (u8::from(self.use_mono), self.pos);
        format!(
            r#"{SAVED_ON}
record(bo, "PF:pf:useMono") {{ field(VAL, "{on}") }}
record(mbbo, "PF:pf:fPosA") {{ field(VAL, "{pos}") }}
"#
        )
    }

    fn pick(&mut self, of: u8) -> u8 {
        self.seed = self
            .seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.seed >> 33) % u64::from(of)) as u8
    }

    /// An input, blade 4 and its IOC only while that is `up`.
    fn next(&mut self, up: bool) -> Input {
        let input = match self.pick(if up { 6 } else { 5 }) {
            0 => {
                let n = self.pick(if up { 4 } else { 3 });
                self.blades ^= 1 << n;
                self.by_hand = true;
                let val = EpicsValue::Enum(u16::from(self.blades >> n & 1));
                match n {
                    0 => Input::Put("PF:A1", val),
                    1 => Input::Put("PF:A2", val),
                    2 => Input::Put("PF:A3", val),
                    _ => Input::Blade4,
                }
            }
            1 => {
                self.pos = (self.pos + 1 + self.pick(15)) % 16;
                self.by_hand = false;
                Input::Put("PF:pf:fPosA", EpicsValue::Enum(self.pos.into()))
            }
            2 => {
                self.local = self.local.max(10.0) + 1.0;
                self.typed |= self.use_mono && self.bank;
                Input::Put("PF:pf:E:local", EpicsValue::Double(self.local))
            }
            3 => {
                self.use_mono = !self.use_mono;
                self.typed &= !self.use_mono;
                Input::Put("PF:pf:useMono", EpicsValue::Enum(self.use_mono.into()))
            }
            4 => {
                self.bank = !self.bank;
                Input::Put("PF:pf:bankA", EpicsValue::Enum(self.bank.into()))
            }
            _ => Input::Restart,
        };
        let name = match &input {
            Input::Put(pv, v) => format!(" {pv}={}", v.to_f64().unwrap()),
            Input::Blade4 => format!(" blade 4={}", self.blades >> 3),
            Input::Restart => " restart".into(),
        };
        self.log.push_str(&name);
        input
    }

    /// The energy, once the program has done what is asked. It does so at its
    /// start with the bank off too.
    fn energy_done(&mut self) {
        if self.typed {
            self.use_mono = false;
            self.typed = false;
        } else if self.use_mono {
            self.local = 10.0;
        }
    }

    /// The bank, once its program has done what is asked.
    fn done(&mut self) -> Bank {
        self.energy_done();
        if self.by_hand {
            self.pos = self.blades;
        } else {
            self.blades = self.pos;
        }
        self.by_hand = false;
        let energy = (self.use_mono.into(), self.local);
        (energy, self.pos.into(), self.blades.into())
    }
}

/// Some inputs while the program waits in its start, the rest after it goes
/// on: `fourth` lets it, puts blade 4 in or out, and restarts its IOC. An input
/// that is not `timed` counts as the later one when the one before it is heard.
async fn inputs_in_any_order(
    mut asked: Asked,
    ioc: &PvDatabase,
    p: &str,
    tid: SeqThreadId,
    timed: bool,
    mut fourth: impl AsyncFnMut(Fourth) -> bool,
) {
    let at_p = |pv: &str| pv.replace("PF:", p);
    let early = 2 + asked.pick(5);
    for n in 0..early + 6 {
        if n == early {
            assert_eq!(seq_current_state(tid), Some("init"), "{}", asked.log);
            if fourth(Fourth::GoesOn).await {
                asked.blades |= 1 << 3;
            }
            asked
                .log
                .push_str(&format!(" goes on={}", asked.blades >> 3));
            asked.energy_done();
            if !asked.bank {
                assert!(is_off(tid).await, "{}", asked.log);
            }
        } else {
            match asked.next(n > early) {
                Input::Put(pv, v) => {
                    // An mbbo's event has the time of the first put it tells
                    // of, and the value of the last.
                    if [POSITION_5.0, BANK_ON.0].contains(&pv) {
                        let (last, _) = value_of(ioc, &at_p(pv));
                        is_heard(&at_p(pv), &last).await;
                    }
                    let bank_goes_off = n > early && pv == BANK_OFF.0 && !asked.bank;
                    let is_put = async || {
                        put_all(ioc, &[(&at_p(pv), v.clone())]).await;
                        !bank_goes_off || seq_current_state(tid) == Some("bankOff")
                    };
                    assert!(once(is_put, true).await, "{}", asked.log);
                    if !timed && (n < early || !asked.bank) {
                        is_heard(&at_p(pv), &v).await;
                    }
                }
                Input::Blade4 => {
                    fourth(Fourth::Hand(asked.blades >> 3)).await;
                }
                Input::Restart => {
                    fourth(Fourth::Restart).await;
                }
            }
        }
        if n < early {
            // not-a-wait: a put holds the program for 10 s at the most.
            task::sleep(Duration::from_millis(100)).await;
            continue;
        }
        is_told(ioc, &at_p(MARK)).await;
        if asked.bank {
            let want = asked.done();
            let mut read = async || {
                let is = async |pv: &str| f64_of(ioc, &at_p(pv)).await;
                let mut blades = i16::from(fourth(Fourth::Look).await) << 3;
                for (n, pv) in ["PF:A1", "PF:A2", "PF:A3"].into_iter().enumerate() {
                    blades |= (is(pv).await as i16) << n;
                }
                let energy = (is("PF:pf:useMono").await, is("PF:pf:E:local").await);
                (energy, is("PF:pf:fPosA").await, blades)
            };
            // The blades are where they are to be before the last of them is
            // put there.
            let served = async || {
                let now = read().await;
                if now != want {
                    return now;
                }
                rests(&at_p(BANK_ON.0)).await;
                read().await
            };
            assert_eq!(once(served, want).await, want, "{}", asked.log);
        }
    }
    seq_stop(tid);
}

enum Fourth {
    GoesOn,
    Hand(u8),
    Restart,
    Look,
}

/// All of `runs`, side by side.
async fn all(mut runs: Vec<Pin<Box<dyn Future<Output = ()> + '_>>>) {
    std::future::poll_fn(|cx| {
        runs.retain_mut(|run| run.as_mut().poll(cx).is_pending());
        if runs.is_empty() {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await
}

const ORDERS: usize = 48;

fn prefix(n: usize) -> String {
    format!("PF{n}:")
}

/// The records of all [`ORDERS`] on `builder`, and what each has saved.
async fn orders(builder: IocBuilder, extra: &str) -> (Arc<PvDatabase>, ScanOwner, Vec<Asked>) {
    let asked: Vec<_> = (0..ORDERS).map(|n| Asked::new(n as u64)).collect();
    let records = asked
        .iter()
        .enumerate()
        .fold(builder, |builder, (n, asked)| {
            with_banks(builder, &prefix(n), HW, &(asked.saved() + extra))
        });
    let ioc = records.build_served().await.unwrap().0;
    let scan = ScanOwner::start(ioc.clone());
    (ioc, scan, asked)
}

/// A program waits 10 s in `init`: only so many are there at once that the
/// inputs of each come in that time.
type Turns = [sync::Mutex<()>; 8];

fn start_order(ioc: &Arc<PvDatabase>, n: usize, blade_4: &str) -> SeqThreadId {
    let p = prefix(n);
    let args = format!("P={p},H=pf:,B=A,BP=,M={p}mono,B1={p}A1,B2={p}A2,B3={p}A3,B4={blade_4}");
    seq_pf4(&args, ioc)
}

/// The program waits in a put of `init`.
#[epics_base_rs::epics_test]
async fn the_newest_input_counts_in_any_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, asked) = orders(IocBuilder::new(), &holding(DISPLAY_BIT)).await;
    let ioc = &ioc;
    let turns = Turns::default();
    let run = async |(n, asked): (usize, Asked)| {
        let mut turn = Some(turns[n % turns.len()].lock().await);
        let p = &prefix(n);
        let blade_4 = &format!("{p}A4");
        let tid = start_order(ioc, n, blade_4);
        let puts = async || f64_of(ioc, &format!("{p}puts")).await;
        assert_eq!(once(puts, 1.0).await, 1.0);
        let fourth = async |what| {
            match what {
                Fourth::GoesOn => {
                    let hold = format!("{p}hold");
                    put_all(ioc, &[(&hold, RELEASE.1)]).await;
                    drop(turn.take());
                }
                Fourth::Hand(v) => put_all(ioc, &[(blade_4, EpicsValue::Enum(v.into()))]).await,
                Fourth::Restart | Fourth::Look => {}
            }
            f64_of(ioc, blade_4).await == 1.0
        };
        inputs_in_any_order(asked, ioc, p, tid, true, fourth).await;
    };
    all(asked
        .into_iter()
        .enumerate()
        .map(|of| Box::pin(run(of)) as _)
        .collect())
    .await;
}

/// The energy is put about when the program's channels come: `useMono`'s first
/// event tells where it is, and the put behind it has one of its own.
#[epics_base_rs::epics_test]
async fn use_mono_on_right_behind_an_energy_at_the_start_follows_the_mono() {
    let saved = |n| {
        format!(
            r#"{SAVED_ON}
record(bo, "PF:pf:useMono") {{ field(VAL, "0") }}
record(ai, "PF:n") {{ field(VAL, "{n}") }}
"#
        )
    };
    let records = (0..ORDERS).fold(IocBuilder::new(), |builder, n| {
        with_banks(builder, &prefix(n), HW, &saved(n))
    });
    let ioc = &records.build_served().await.unwrap().0;
    let _scan = ScanOwner::start(ioc.clone());
    let tids: Vec<_> = (0..ORDERS)
        .map(|n| start_order(ioc, n, &format!("{}A4", prefix(n))))
        .collect();
    let pvs = |n| ["pf:useMono", "pf:E:local"].map(|pv| prefix(n) + pv);
    for n in 0..ORDERS {
        let [use_mono, local] = pvs(n);
        let typed = (&*local, EpicsValue::Double(20.0));
        put_all(ioc, &[typed, (&use_mono, EpicsValue::Enum(1))]).await;
    }
    for n in 0..ORDERS {
        is_told(ioc, &MARK.replace("PF:", &prefix(n))).await;
    }
    for (n, tid) in tids.into_iter().enumerate() {
        let [use_mono, local] = pvs(n);
        let read = async || (f64_of(ioc, &use_mono).await, f64_of(ioc, &local).await);
        assert_eq!(once(read, (1.0, 10.0)).await, (1.0, 10.0), "{n}");
        seq_stop(tid);
    }
}

/// The events of all programs of an IOC wait in several queues, which do not
/// keep the order of two PVs.
#[epics_base_rs::epics_test]
async fn the_last_of_two_energies_counts_in_each_of_many_programs() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const PAIRS: [([Put; 2], (f64, f64)); 2] = [
        ([ENERGY_20, MONO_ON], (1.0, 10.0)),
        ([MONO_ON, ENERGY_20], (0.0, 20.0)),
    ];
    let records = (0..ORDERS).fold(IocBuilder::new(), |builder, n| {
        with_banks(builder, &prefix(n), HW, SAVED_ON)
    });
    let ioc = &records.build_served().await.unwrap().0;
    let _scan = ScanOwner::start(ioc.clone());
    let at = |n, pv: &str| pv.replacen("PF:", &prefix(n), 1);
    let put_to = async |n, (pv, v): &Put| put_all(ioc, &[(&at(n, pv), v.clone())]).await;
    let are_told = async || {
        for n in 0..ORDERS {
            is_told(ioc, &at(n, MARK)).await;
        }
    };
    let ends = async |n, want| {
        let is = |pv: &str| ioc.get_pv(at(n, pv)).unwrap().to_f64().unwrap();
        let read = async || (is("PF:pf:useMono"), is("PF:pf:E:local"));
        assert_eq!(once(read, want).await, want, "{n}");
    };
    let tids: Vec<_> = (0..ORDERS)
        .map(|n| start_order(ioc, n, &at(n, "PF:A4")))
        .collect();
    for n in 0..ORDERS {
        ends(n, (1.0, 10.0)).await;
        put_to(n, &MONO_OFF).await;
    }
    are_told().await;
    for n in 0..ORDERS {
        for put in &PAIRS[n % 2].0 {
            put_to(n, put).await;
        }
    }
    are_told().await;
    for (n, tid) in tids.into_iter().enumerate() {
        ends(n, PAIRS[n % 2].1).await;
        seq_stop(tid);
    }
}

/// The program waits for blade 4's IOC, which restarts later.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn the_newest_input_counts_in_any_order_with_a_blades_ioc_away() {
    let hold: fn() -> named_port::HeldPort = named_port::HeldPort::udp;
    let ports = named_port::rerun_holding_ports([hold; ORDERS], own_process::ca_search);
    let Some(ports) = ports else {
        return;
    };
    WAITS_FOR_BLADE_4.store(true, Ordering::Relaxed);
    let (ioc, _scan, asked) = orders(guarded_motor::client(), "").await;
    let ioc = &ioc;
    let run = async |(n, mut asked): (usize, Asked)| {
        let blade_4 = &format!("PF:away{n}");
        let tid = start_order(ioc, n, blade_4);
        is_told(ioc, &MARK.replace("PF:", &prefix(n))).await;
        let comes_in = asked.pick(2);
        let mut blade = None;
        let fourth = async |what| {
            match (what, &mut blade) {
                (Fourth::GoesOn, _) => {
                    blade = Some(Blade::start(ports[n], n as u8, comes_in).await);
                }
                (Fourth::Hand(v), Some(blade)) => {
                    let v = EpicsValue::Enum(v.into());
                    put(&blade.0.db, blade_4, v.clone()).await;
                    is_heard(blade_4, &v).await;
                }
                (Fourth::Restart, Some(blade)) => {
                    blade.restart(u8::from(blade.is_in().await)).await;
                }
                _ => {}
            }
            blade.as_ref().expect("up").is_in().await
        };
        inputs_in_any_order(asked, ioc, &prefix(n), tid, false, fourth).await;
        blade.expect("up").stop().await;
    };
    all(asked
        .into_iter()
        .enumerate()
        .map(|of| Box::pin(run(of)) as _)
        .collect())
    .await;
}

/// Another event of `pv`, with `v` put at `at`.
fn event(ioc: &PvDatabase, pv: &str, v: EpicsValue, at: WallTime) {
    let rec = ioc.get_record(pv).unwrap();
    let mut inst = rec.write();
    inst.record.put_field("VAL", v).unwrap();
    inst.common.time = at;
    inst.notify_field("VAL", EventMask::VALUE | EventMask::LOG);
}

/// The value of `pv` as it is, and when it was put.
fn value_of(ioc: &PvDatabase, pv: &str) -> (EpicsValue, WallTime) {
    let rec = ioc.get_record(pv).unwrap();
    let inst = rec.read();
    (inst.record.get_field("VAL").unwrap(), inst.common.time)
}

fn again(ioc: &PvDatabase, pv: &str) {
    let (v, at) = value_of(ioc, pv);
    event(ioc, pv, v, at);
}

fn from_now<const N: usize>(seconds: [i64; N]) -> [WallTime; N] {
    let now = SystemTime::now();
    seconds.map(|seconds| {
        let by = Duration::from_secs(seconds.unsigned_abs());
        if seconds < 0 { now - by } else { now + by }.into()
    })
}

type Put = (&'static str, EpicsValue);

/// The program has done all that was put to `ioc` up to `put`, or taken it if
/// its bank is off behind that.
async fn is_taken(ioc: &PvDatabase, tid: SeqThreadId, put: &(&str, EpicsValue)) {
    let off = seq_current_state(tid) == Some("bankOff");
    is_told(ioc, MARK).await;
    if *put == BANK_OFF {
        assert!(is_off(tid).await);
    } else if *put == BANK_ON || !off {
        rests(BANK_ON.0).await;
    }
}

async fn one_by_one(ioc: &PvDatabase, tid: SeqThreadId, puts: &[Put]) {
    for put in puts {
        if *put == BANK_OFF {
            bank_off(ioc, tid).await;
        } else {
            put_all(ioc, std::slice::from_ref(put)).await;
        }
        is_taken(ioc, tid, put).await;
    }
}

/// A bank that is on and follows the mono at 10 keV without a blade, and then
/// has got `before`.
async fn idle_after(saved: &str, before: &[Put]) -> (Arc<PvDatabase>, ScanOwner, SeqThreadId) {
    let (ioc, scan) = pf4_ioc(IocBuilder::new(), HW, &format!("{SAVED_ON}{saved}")).await;
    let tid = start(&ioc, "A");
    is_served(&ioc).await;
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    one_by_one(&ioc, tid, before).await;
    (ioc, scan, tid)
}

async fn look_is(want: Look) {
    let look = async || LOOK.0.lock().unwrap().0;
    assert_eq!(once(look, want).await, want);
}

async fn look_is_shut(to: Look) {
    let none_is_under_way = async || {
        let look = &mut *LOOK.0.lock().unwrap();
        if look.1 == 0 {
            look.0 = to;
        }
        look.1 == 0
    };
    assert!(once(none_is_under_way, true).await);
}

/// All of `parts` come to the program before a look, each when the one before
/// it has: the database's event queue would lose some of too many at once.
async fn before_a_look<'a>(ioc: &PvDatabase, parts: impl ExactSizeIterator<Item = &'a [Put]>) {
    is_told(ioc, MARK).await;
    look_is_shut(Look::Waits(parts.len())).await;
    for (left, part) in (0..parts.len()).rev().zip(parts) {
        put_all(ioc, part).await;
        again(ioc, MARK);
        look_is(match left {
            0 => Look::Free,
            left => Look::Waits(left),
        })
        .await;
    }
    is_told(ioc, MARK).await;
}

/// What `inputs` does comes to the program before a look, or `within` one.
/// Then `links` has found nothing more to do.
async fn in_a_look(ioc: &PvDatabase, within: bool, inputs: impl AsyncFnOnce()) {
    let goes = |look| {
        LOOK.0.lock().unwrap().0 = look;
        LOOK.1.notify_all();
    };
    let mark = || again(ioc, MARK);
    is_told(ioc, MARK).await;
    if within {
        look_is_shut(Look::Fills).await;
        for _ in 0..60 {
            again(ioc, BLADE_1.0);
        }
        mark();
        look_is(Look::AtBlade1).await;
        inputs().await;
        mark();
        goes(Look::Lets(0));
        look_is(Look::Held).await;
        goes(Look::Free);
    } else {
        look_is_shut(Look::Waits(1)).await;
        inputs().await;
        mark();
        look_is(Look::Free).await;
    }
    is_told(ioc, MARK).await;
}

async fn inputs_in_a_look(within: bool, before: &[Put], inputs: &[Put], want: Bank) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", before).await;
    in_a_look(&ioc, within, async || put_all(&ioc, inputs).await).await;
    ends_with(&ioc, want).await;
    seq_stop(tid);
}

macro_rules! inputs_in_a_look {
    ($($name:ident: $before:expr, $inputs:expr => $want:expr,)*) => {$(
        mod $name {
            use super::*;

            #[epics_base_rs::epics_test]
            async fn before_the_look() {
                inputs_in_a_look(false, &$before, &$inputs, $want).await;
            }

            #[epics_base_rs::epics_test]
            async fn within_the_look() {
                inputs_in_a_look(true, &$before, &$inputs, $want).await;
            }
        }
    )*};
}
inputs_in_a_look! {
    use_mono_on_behind_an_energy_counts:
        [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
    an_energy_behind_use_mono_on_counts:
        [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_blade_behind_a_position_counts:
        [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 2.0, 0b0010),
    a_position_behind_a_blade_counts:
        [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    an_energy_before_the_bank_goes_off_counts:
        [], [ENERGY_20, BANK_OFF] => ((0.0, 20.0), 0.0, 0),
    an_energy_behind_the_bank_off_leaves_use_mono:
        [], [BANK_OFF, ENERGY_20] => ((1.0, 20.0), 0.0, 0),
    an_energy_before_the_bank_goes_on_leaves_use_mono:
        [BANK_OFF], [ENERGY_20, BANK_ON] => ((1.0, 10.0), 0.0, 0),
    an_energy_behind_the_bank_on_counts:
        [BANK_OFF], [BANK_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_bank_on_and_off_leaves_use_mono:
        [BANK_OFF], [BANK_ON, BANK_OFF] => ((1.0, 10.0), 0.0, 0),
    // The mono's energy from the program of another bank.
    an_energy_is_as_old_as_it_was_put:
        [MONO_OFF], [ENERGY_20, MONO_ON, SHOWN_12, LOCAL_12] => ((1.0, 10.0), 0.0, 0),
    a_blade_is_as_old_as_it_was_put:
        [], [BLADE_2, POSITION_5, alarm("PF:A2.OSV")] => ((1.0, 10.0), 5.0, 0b0101),
    the_later_of_two_blades_counts:
        [], [BLADE_3, POSITION_5, BLADE_2] => ((1.0, 10.0), 6.0, 0b0110),
    // The program puts an energy again when the mono's went over it.
    the_energy_of_before_put_again_leaves_use_mono_on:
        [ENERGY_20], [SHOWN_12, LOCAL_12, MONO_ON, ENERGY_20] => ((1.0, 10.0), 0.0, 0),
}
const SHOWN_12: Put = ("PF:pf:displayEnergy", EpicsValue::Double(12.0));
const LOCAL_12: Put = ("PF:pf:E:local", EpicsValue::Double(12.0));

/// The event of `v`, which was put `at` that time, comes now that the record
/// has something else.
async fn the_late_event_comes(ioc: &PvDatabase, tid: SeqThreadId, late: Put, at: WallTime) {
    let (pv, v) = late.clone();
    let rec = ioc.get_record(pv).unwrap();
    let (now, its) = {
        let mut inst = rec.write();
        let has = (inst.record.get_field("VAL").unwrap(), inst.common.time);
        inst.record.put_field("VAL", v).unwrap();
        inst.common.time = at;
        inst.notify_field("VAL", EventMask::VALUE | EventMask::LOG);
        // An mbbo's event brings what the record has as it is taken.
        if inst.record.record_type() != "mbbo" {
            inst.record.put_field("VAL", has.0.clone()).unwrap();
            inst.common.time = has.1;
        }
        has
    };
    is_taken(ioc, tid, &late).await;
    let mut inst = rec.write();
    if inst.common.time == at {
        inst.record.put_field("VAL", now).unwrap();
        inst.common.time = its;
    }
}

/// `late` is put before `then`, and its event comes once the program has done
/// what `then` asks: a queue of the IOC's events has room for 35 PVs, and
/// between two of them the order is lost. Then an alarm brings the same again,
/// and the bank is on at the end.
async fn comes_late(before: &[Put], late: Put, then: &[Put], want: Bank) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", before).await;
    let (pv, v) = late.clone();
    let [at] = from_now([0]);
    let rec = ioc.get_record(pv).unwrap();
    {
        let mut inst = rec.write();
        inst.record.put_field("VAL", v).unwrap();
        inst.common.time = at;
    }
    one_by_one(&ioc, tid, then).await;
    let blades = || ["PF:A1", "PF:A2", "PF:A3", "PF:A4"].map(|blade| value_of(&ioc, blade));
    let stand = blades();
    the_late_event_comes(&ioc, tid, late, at).await;
    let now = (pv, value_of(&ioc, pv).0);
    event(&ioc, pv, now.1.clone(), from_now([0])[0]);
    is_taken(&ioc, tid, &now).await;
    if pv != BLADE_2.0 {
        assert_eq!(blades(), stand);
    }
    put_all(&ioc, &[BANK_ON]).await;
    ends_with(&ioc, want).await;
    again(&ioc, pv);
    ends_with(&ioc, want).await;
    seq_stop(tid);
}

#[epics_base_rs::epics_test]
async fn use_mono_on_behind_an_energy_counts_before_selectenergy_has_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", &[MONO_OFF, ENERGY_20]).await;
    *SELECT_WAITS.lock().unwrap() = true;
    one_by_one(&ioc, tid, &[MONO_ON]).await;
    *SELECT_WAITS.lock().unwrap() = false;
    again(&ioc, MONO_ON.0);
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    seq_stop(tid);
}

macro_rules! comes_late {
    ($($name:ident: $before:expr, $late:expr, $then:expr => $want:expr,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            comes_late(&$before, $late, &$then, $want).await;
        }
    )*};
}
comes_late! {
    an_energy_from_before_use_mono_on_comes_late:
        [MONO_OFF], ENERGY_20, [MONO_ON] => ((1.0, 10.0), 0.0, 0),
    use_mono_on_from_before_an_energy_comes_late:
        [MONO_OFF], MONO_ON, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_blade_from_before_a_position_comes_late_behind_its_alarm:
        [position(20)], BLADE_2, [POSITION_0, alarm("PF:pf:fPosA.ZRSV")] =>
        ((1.0, 10.0), 0.0, 0),
    // It is none, and nobody asks for the one before it any more.
    a_blade_from_before_a_position_comes_late_behind_one_past_15:
        [position(20)], BLADE_2, [POSITION_0, position(21)] => ((1.0, 10.0), 2.0, 0b0010),
    a_position_from_before_a_blade_comes_late:
        [], POSITION_5, [BLADE_2] => ((1.0, 10.0), 2.0, 0b0010),
    a_blade_from_before_a_position_comes_late:
        [], BLADE_2, [POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    an_energy_from_before_the_bank_off_comes_late:
        [], ENERGY_20, [BANK_OFF] => ((0.0, 20.0), 0.0, 0),
    an_energy_from_before_the_bank_on_comes_late:
        [BANK_OFF], ENERGY_20, [BANK_ON] => ((1.0, 10.0), 0.0, 0),
    the_bank_on_from_before_an_energy_comes_late:
        [BANK_OFF], BANK_ON, [ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    a_position_from_before_a_blade_comes_late_with_the_bank_off:
        [BANK_OFF], POSITION_5, [BLADE_2] => ((1.0, 10.0), 2.0, 0b0010),
    a_blade_from_before_a_position_comes_late_with_the_bank_off:
        [BANK_OFF], BLADE_2, [POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    // The blades held it already, as far as the program knew.
    a_blade_from_before_a_position_that_moved_none_comes_late:
        [BANK_OFF, POSITION_5], BLADE_2, [POSITION_0, BANK_ON] => ((1.0, 10.0), 0.0, 0),
    an_energy_from_before_the_bank_off_and_on_comes_late:
        [], ENERGY_20, [BANK_OFF, BANK_ON] => ((0.0, 20.0), 0.0, 0),
    an_energy_from_before_the_bank_on_and_off_comes_late:
        [BANK_OFF], ENERGY_20, [BANK_ON, BANK_OFF] => ((1.0, 10.0), 0.0, 0),
}

/// Of one time, the later look tells: the energy came behind the bank's last
/// switch, and before the next.
#[epics_base_rs::epics_test]
async fn an_energy_of_the_time_of_the_bank_off_comes_late_with_the_bank_on() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", &[]).await;
    let [at] = from_now([0]);
    event(&ioc, BANK_OFF.0, BANK_OFF.1, at);
    let state = async || seq_current_state(tid);
    assert_eq!(once(state, Some("bankOff")).await, Some("bankOff"));
    event(&ioc, BANK_ON.0, BANK_ON.1, from_now([0])[0]);
    is_taken(&ioc, tid, &BANK_ON).await;
    the_late_event_comes(&ioc, tid, ENERGY_20, at).await;
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    seq_stop(tid);
}

/// The bank is off and on again, with `ENERGY_20` between, while the program
/// is held in a put for blade 1: `looks` is what each look finds of it.
async fn typed_with_the_bank_off_unseen(looks: &[&[Put]]) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let held = format!("{SAVED_ON}{}", holding(DISPLAY_BIT));
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, &held).await;
    let tid = start(&ioc, "A");
    put_all(&ioc, &[RELEASE]).await;
    is_served(&ioc).await;
    put_all(&ioc, &[HOLD]).await;
    let puts = async || f64_of(&ioc, "PF:puts").await;
    let held = puts().await + 1.0;
    put_all(&ioc, &[BLADE_1]).await;
    assert_eq!(once(puts, held).await, held);
    for inputs in looks {
        in_a_look(&ioc, true, async || put_all(&ioc, inputs).await).await;
    }
    put_all(&ioc, &[RELEASE]).await;
    ends_with(&ioc, ((1.0, 10.0), 1.0, 0b0001)).await;
    seq_stop(tid);
}

#[epics_base_rs::epics_test]
async fn an_energy_with_the_bank_off_unseen_leaves_use_mono_on() {
    typed_with_the_bank_off_unseen(&[&[BANK_OFF], &[ENERGY_20, BANK_ON]]).await;
}

/// C defect fixed: the bank stood at that energy, with `useMono` on.
#[epics_base_rs::epics_test]
async fn the_mono_is_followed_behind_an_energy_with_the_bank_off_unseen() {
    typed_with_the_bank_off_unseen(&[&[BANK_OFF], &[ENERGY_20], &[BANK_ON]]).await;
}

/// It asks for the position of before the one that a blade has taken back.
#[epics_base_rs::epics_test]
async fn a_position_behind_a_blade_behind_another_position_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", &[BLADE_1, BANK_OFF]).await;
    let inputs = async || put_all(&ioc, &[POSITION_5, BLADE_2]).await;
    in_a_look(&ioc, false, inputs).await;
    one_by_one(&ioc, tid, &[position(1), BANK_ON]).await;
    ends_with(&ioc, ((1.0, 10.0), 1.0, 0b0001)).await;
    seq_stop(tid);
}

/// Two puts of a position have one event until it is taken: the value of the
/// last, the time of the first.
#[epics_base_rs::epics_test]
async fn a_position_put_again_before_its_event_came_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", &[]).await;
    let [at] = from_now([0]);
    put_all(&ioc, &[BLADE_2]).await;
    is_served(&ioc).await;
    let (pv, v) = POSITION_5;
    {
        let rec = ioc.get_record(pv).unwrap();
        let mut inst = rec.write();
        inst.record.put_field("VAL", v).unwrap();
        inst.common.time = at;
        inst.notify_field("VAL", EventMask::VALUE | EventMask::LOG);
        inst.common.time = from_now([0])[0];
    }
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
    seq_stop(tid);
}

/// The late position is not what the program shows, so its own put of fPos is
/// no request, and a blade put just before that stays.
#[epics_base_rs::epics_test]
async fn a_blade_behind_a_position_that_came_late_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after("", &[]).await;
    let [at] = from_now([0]);
    put_all(&ioc, &[BLADE_2]).await;
    is_served(&ioc).await;
    the_late_event_comes(&ioc, tid, POSITION_5, at).await;
    let (_, by_hand) = value_of(&ioc, BLADE_2.0);
    in_a_look(&ioc, false, async || {
        event(&ioc, BLADE_3.0, BLADE_3.1, by_hand);
        again(&ioc, POSITION_5.0);
    })
    .await;
    ends_with(&ioc, ((1.0, 10.0), 6.0, 0b0110)).await;
    seq_stop(tid);
}

/// The second input counts, once the first has been served, though the times
/// of the two do not say so: they are `at` seconds from now.
async fn in_two_looks(saved: &str, before: &[Put], at: [i64; 2], puts: [Put; 2], want: Bank) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after(saved, before).await;
    for (put, at) in puts.into_iter().zip(from_now(at)) {
        event(&ioc, put.0, put.1.clone(), at);
        is_taken(&ioc, tid, &put).await;
    }
    ends_with(&ioc, want).await;
    seq_stop(tid);
}

macro_rules! in_two_looks {
    ($($at:ident: $name:ident: $saved:expr, $before:expr, $puts:expr => $want:expr,)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            in_two_looks($saved, &$before, $at, $puts, $want).await;
        }
    )*};
}
/// The clock is set back after the first put.
const SET_BACK: [i64; 2] = [3600, 0];
/// It is set back between the second put and the program's look.
const AHEAD: [i64; 2] = [0, 3600];
const ONE_TIME: [i64; 2] = [0, 0];
/// The records have not the times of their puts.
const OTHERS: [i64; 2] = [0, -3600];
in_two_looks! {
    SET_BACK: a_position_behind_a_clock_set_back_counts:
        "", [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    SET_BACK: a_blade_behind_a_clock_set_back_counts:
        "", [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 7.0, 0b0111),
    SET_BACK: use_mono_on_behind_a_clock_set_back_counts:
        "", [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
    SET_BACK: an_energy_behind_a_clock_set_back_counts:
        "", [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    SET_BACK: an_energy_behind_the_bank_on_and_a_clock_set_back_counts:
        "", [BANK_OFF], [BANK_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    SET_BACK: the_bank_on_behind_an_energy_and_a_clock_set_back_leaves_use_mono:
        "", [BANK_OFF], [ENERGY_20, BANK_ON] => ((1.0, 10.0), 0.0, 0),
    AHEAD: a_position_right_before_the_clock_is_set_back_counts:
        "", [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    AHEAD: a_blade_right_before_the_clock_is_set_back_counts:
        "", [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 7.0, 0b0111),
    AHEAD: use_mono_on_right_before_the_clock_is_set_back_counts:
        "", [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
    AHEAD: an_energy_right_before_the_clock_is_set_back_counts:
        "", [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    ONE_TIME: a_position_of_the_time_of_a_blade_before_it_counts:
        "", [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    ONE_TIME: a_blade_of_the_time_of_a_position_before_it_counts:
        "", [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 7.0, 0b0111),
    ONE_TIME: an_energy_of_the_time_of_use_mono_on_before_it_counts:
        "", [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    ONE_TIME: use_mono_on_of_the_time_of_an_energy_before_it_counts:
        "", [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
    ONE_TIME: an_energy_of_the_time_of_the_bank_on_before_it_counts:
        "", [BANK_OFF], [BANK_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    ONE_TIME: the_bank_on_of_the_time_of_an_energy_before_it_leaves_use_mono:
        "", [BANK_OFF], [ENERGY_20, BANK_ON] => ((1.0, 10.0), 0.0, 0),
    OTHERS: a_position_beside_a_blade_with_the_time_of_an_event_counts:
        r#"record(bo, "PF:A3") { field(TSE, "7") }"#,
        [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    OTHERS: a_position_beside_a_blade_with_the_time_of_a_record_counts:
        r#"record(bo, "PF:A1") { field(TSEL, "PF:mono.TIME") }"#,
        [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    OTHERS: a_blade_beside_a_position_with_the_time_of_its_device_counts:
        r#"record(mbbo, "PF:pf:fPosA") { field(TSE, "-2") }"#,
        [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 7.0, 0b0111),
    OTHERS: an_energy_with_the_time_of_its_device_counts:
        r#"record(ao, "PF:pf:E:local") { field(TSE, "-2") }"#,
        [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    OTHERS: an_energy_beside_use_mono_with_the_time_of_its_device_counts:
        r#"record(bo, "PF:pf:useMono") { field(TSE, "-2") }"#,
        [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    OTHERS: an_energy_beside_a_bank_with_the_time_of_its_device_counts:
        r#"record(mbbo, "PF:pf:bankA") { field(TSE, "-2") }"#,
        [MONO_OFF], [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
    OTHERS: a_position_given_the_time_of_its_device_later_counts:
        "", [("PF:pf:fPosA.TSE", EpicsValue::Short(-2))],
        [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    OTHERS: a_position_beside_a_blade_given_the_time_of_a_record_later_counts:
        "", [("PF:A3.TSEL", EpicsValue::String("PF:mono.TIME".into()))],
        [BLADE_2, POSITION_5] => ((1.0, 10.0), 5.0, 0b0101),
    OTHERS: an_energy_given_the_time_of_its_device_later_counts:
        "", [MONO_OFF, ("PF:pf:E:local.TSE", EpicsValue::Short(-2))],
        [MONO_ON, ENERGY_20] => ((0.0, 20.0), 0.0, 0),
}

/// Two inputs of one time, or with times that are not those of their puts, in
/// one look: the blades count, and the mono.
async fn without_an_order(
    within: bool,
    saved: &str,
    before: &[Put],
    at: [i64; 2],
    puts: [Put; 2],
    want: Bank,
) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (ioc, _scan, tid) = idle_after(saved, before).await;
    let inputs = async || {
        for ((pv, v), at) in puts.into_iter().zip(from_now(at)) {
            event(&ioc, pv, v, at);
        }
    };
    in_a_look(&ioc, within, inputs).await;
    ends_with(&ioc, want).await;
    seq_stop(tid);
}

macro_rules! without_an_order {
    ($($at:ident: $name:ident: $saved:expr, $before:expr, $puts:expr => $want:expr,)*) => {$(
        mod $name {
            use super::*;

            #[epics_base_rs::epics_test]
            async fn before_the_look() {
                without_an_order(false, $saved, &$before, $at, $puts, $want).await;
            }

            #[epics_base_rs::epics_test]
            async fn within_the_look() {
                without_an_order(true, $saved, &$before, $at, $puts, $want).await;
            }
        }
    )*};
}
/// The times are the turned order of the puts.
const TURNED: [i64; 2] = [0, -1];
const AS_PUT: [i64; 2] = [-1, 0];
without_an_order! {
    ONE_TIME: a_blade_and_a_position_of_one_time:
        "", [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 2.0, 0b0010),
    ONE_TIME: a_position_and_a_blade_of_one_time:
        "", [], [POSITION_5, BLADE_2] => ((1.0, 10.0), 2.0, 0b0010),
    ONE_TIME: use_mono_on_and_an_energy_of_one_time:
        "", [MONO_OFF], [MONO_ON, ENERGY_20] => ((1.0, 10.0), 0.0, 0),
    ONE_TIME: an_energy_and_use_mono_on_of_one_time:
        "", [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
    AS_PUT: a_blade_with_the_time_of_an_event_and_a_position:
        r#"record(bo, "PF:A2") { field(TSE, "7") }"#,
        [], [BLADE_2, POSITION_5] => ((1.0, 10.0), 2.0, 0b0010),
    TURNED: use_mono_on_with_the_time_of_its_device_behind_an_energy:
        r#"record(bo, "PF:pf:useMono") { field(TSE, "-2") }"#,
        [MONO_OFF], [ENERGY_20, MONO_ON] => ((1.0, 10.0), 0.0, 0),
}

/// The blades are fields of the records `hw` that a put posts before it
/// processes the record, if it does: their events have the time of the
/// processing before. Then the input of the later look counts, and in one look
/// the blade.
async fn blades_without_the_times_of_their_puts(
    (hw, [b1, b2, b3, b4], is_in): (&str, [&'static str; 4], EpicsValue),
    bank_is_on: bool,
    looks: impl FnOnce(Put) -> Vec<Vec<Put>>,
    want: (f64, [bool; 4]),
) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let hw = format!(r#"{hw} record(ao, "PF:mono") {{ field(VAL, "10") }}"#);
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), &hw, SAVED_ON).await;
    let args = format!("P=PF:,H=pf:,B=A,BP=,B1={b1},B2={b2},B3={b3},B4={b4},M=PF:mono");
    let tid = seq_pf4(&args, &ioc);
    let shown = async || {
        let mut blades = [false; 4];
        for (blade, pv) in blades.iter_mut().zip([b1, b2, b3, b4]) {
            *blade = f64_of(&ioc, pv).await != 0.0;
        }
        (f64_of(&ioc, POSITION_5.0).await, blades)
    };
    is_served(&ioc).await;
    if !bank_is_on {
        bank_off(&ioc, tid).await;
    }
    for puts in looks((b2, is_in)) {
        in_a_look(&ioc, false, async || put_all(&ioc, &puts).await).await;
    }
    put_all(&ioc, &[BANK_ON]).await;
    assert_eq!(once(shown, want).await, want);
    is_served(&ioc).await;
    assert_eq!(shown().await, want);
    seq_stop(tid);
}

const BLADE_2_ALONE: (f64, [bool; 4]) = (2.0, [false, true, false, false]);
const BLADES_1_AND_3: (f64, [bool; 4]) = (5.0, [true, false, true, false]);

macro_rules! blades_without_the_times_of_their_puts {
    ($($name:ident: $blades:expr,)*) => {$(
        mod $name {
            use super::*;

            #[epics_base_rs::epics_test]
            async fn a_blade_behind_a_position_with_the_bank_off() {
                let looks = |blade_2| vec![vec![POSITION_5], vec![blade_2]];
                blades_without_the_times_of_their_puts($blades, false, looks, BLADE_2_ALONE).await;
            }

            #[epics_base_rs::epics_test]
            async fn a_position_behind_a_blade_with_the_bank_off() {
                let looks = |blade_2| vec![vec![blade_2], vec![POSITION_5]];
                blades_without_the_times_of_their_puts($blades, false, looks, BLADES_1_AND_3).await;
            }

            #[epics_base_rs::epics_test]
            async fn a_blade_right_behind_a_position() {
                let looks = |blade_2| vec![vec![POSITION_5, blade_2]];
                blades_without_the_times_of_their_puts($blades, true, looks, BLADE_2_ALONE).await;
            }
        }
    )*};
}
blades_without_the_times_of_their_puts! {
    fields_of_a_transform: (
        r#"record(transform, "PF:hw") {}"#,
        ["PF:hw.A", "PF:hw.B", "PF:hw.C", "PF:hw.D"],
        EpicsValue::Double(1.0),
    ),
    bits_of_an_mbbo_direct: (
        r#"record(mbboDirect, "PF:hw") {}"#,
        ["PF:hw.B0", "PF:hw.B1", "PF:hw.B2", "PF:hw.B3"],
        EpicsValue::Char(1),
    ),
    values_a_put_does_not_process: (
        r#"record(calc, "PF:c1") {} record(calc, "PF:c2") {}
           record(calc, "PF:c3") {} record(calc, "PF:c4") {}"#,
        ["PF:c1", "PF:c2", "PF:c3", "PF:c4"],
        EpicsValue::Double(1.0),
    ),
}

/// The records have times from before the start: none, an hour ago, and still
/// to come, the first of them `first`. What they have then is no input.
async fn a_start_with_the_times(first: usize) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let records = ["PF:pf:fPosA", "PF:A1", "PF:A2", "PF:A3", "PF:A4"];
    let records = [
        &records[..],
        &["PF:pf:useMono", "PF:pf:E:local", "PF:pf:bankA"],
    ]
    .concat();
    let saved = format!("{SAVED_ON}{SAVED_5}");
    let (ioc, _scan) = pf4_ioc(IocBuilder::new(), HW, &saved).await;
    let [past, to_come] = from_now([-3600, 3600]);
    let times = [SystemTime::UNIX_EPOCH.into(), past, to_come];
    for (n, pv) in records.iter().enumerate() {
        ioc.get_record(pv).unwrap().write().common.time = times[(n + first) % 3];
    }
    let tid = start(&ioc, "A");
    ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
    for (put, want) in [
        (BLADE_2, ((1.0, 10.0), 7.0, 0b0111)),
        (POSITION_5, ((1.0, 10.0), 5.0, 0b0101)),
        (ENERGY_20, ((0.0, 20.0), 5.0, 0b0101)),
        (MONO_ON, ((1.0, 10.0), 5.0, 0b0101)),
    ] {
        put_all(&ioc, &[put]).await;
        ends_with(&ioc, want).await;
    }
    seq_stop(tid);
}

#[epics_base_rs::epics_test]
async fn a_position_without_a_time_is_no_input_at_the_start() {
    a_start_with_the_times(0).await;
}

#[epics_base_rs::epics_test]
async fn a_position_of_an_hour_ago_is_no_input_at_the_start() {
    a_start_with_the_times(1).await;
}

#[epics_base_rs::epics_test]
async fn a_position_of_a_time_to_come_is_no_input_at_the_start() {
    a_start_with_the_times(2).await;
}

/// The clock of blade 4's IOC is an hour off: neither it nor the position wins
/// by that, and it is no input as it comes back.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn the_clock_of_a_blades_ioc_does_not_count() {
    let Some(([port], ioc, _scan, tid)) = blades_away([4], "10", "").await else {
        return;
    };
    let mut blade = Blade::start(port, 4, 0).await;
    ends_with(&ioc, ((1.0, 10.0), 0.0, 0)).await;
    let at = |blade: &Blade, v, off| {
        event(
            &blade.0.db,
            "PF:away4",
            EpicsValue::Enum(v),
            from_now([off])[0],
        );
    };
    for off in [3600, -3600] {
        put_all(&ioc, &[POSITION_5]).await;
        is_served(&ioc).await;
        at(&blade, 1, off);
        let bits = async || bank_a(&ioc).await.1;
        assert_eq!(once(bits, 13.0).await, 13.0, "{off}");
        is_served(&ioc).await;
        put_all(&ioc, &[POSITION_5]).await;
        assert_eq!(once(bits, 5.0).await, 5.0, "{off}");
        assert!(!once(async || blade.is_in().await, false).await, "{off}");
        is_served(&ioc).await;
        let db = Blade::db(4, 0).await;
        db.get_record("PF:away4").unwrap().write().common.time = from_now([off])[0];
        blade.0.restart(db).await;
        ends_with(&ioc, ((1.0, 10.0), 5.0, 0b0101)).await;
        assert!(!blade.is_in().await, "{off}");
    }
    seq_stop(tid);
    blade.stop().await;
}
