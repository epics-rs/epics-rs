//! Puts through CA links reach the server in the order staged, also past
//! libca's send-backlog bound: C's `dbCaTask` sends them one after another
//! and blocks in `ca_array_put` while the circuit drains
//! (`tcpiiu.cpp:1710-1744`).

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::server::database::{
    LinkDbfType, LinkForward, LinkMetadata, LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::calink_link_set_install;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_READ_NOTIFY,
    CA_PROTO_SEARCH, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use epics_libcom_rs::runtime::sync::oneshot;
use epics_libcom_rs::runtime::task::{Instant, deadline_from_now, sleep, timeout};
use fact_budget::FACT_BUDGET;

const MINOR: u16 = 13;
const DBR_DOUBLE: u16 = 6;
/// One put of these is past the bound.
const ELEMENTS: u32 = 100_000;
const FILL: &str = "FILL";
/// The names a second server has begin with this.
const OTHER: &str = "OTHER";
/// What finds each link open, before the server stops reading.
const OPENED: f64 = -1.0;
/// The last put to `FILL` in [`Server::past_the_bound`].
const LAST: f64 = 2.0;
/// The put to `FILL` behind everything before it is made again.
const REPEAT: f64 = 3.0;

/// A write as the server read it: its channel, whether it asks for a
/// completion, and the first element.
type Put = (String, bool, f64);

/// A server of one DOUBLE per name, `ELEMENTS` for `FILL`, which reads
/// nothing while `held`.
struct Server {
    held: Arc<AtomicBool>,
    writes: Arc<parking_lot::Mutex<Vec<Put>>>,
    circuits: Arc<parking_lot::Mutex<Vec<TcpStream>>>,
}

impl Server {
    /// With `other`, of the names of [`OTHER`].
    fn start(port: u16, other: bool) -> Self {
        let server = Server {
            held: Arc::default(),
            writes: Arc::default(),
            circuits: Arc::default(),
        };
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).expect("bind TCP");
        let (held, writes) = (server.held.clone(), server.writes.clone());
        let circuits = server.circuits.clone();
        std::thread::spawn(move || {
            for socket in tcp.incoming() {
                let (held, writes) = (held.clone(), writes.clone());
                let socket = socket.expect("a circuit");
                circuits
                    .lock()
                    .push(socket.try_clone().expect("its handle"));
                std::thread::spawn(move || serve(socket, port, other, &held, &writes));
            }
        });
        server
    }
}

/// The server's end of a circuit, not read while `held`: an echo a second
/// then keeps the client from taking the server for dead.
struct Circuit<'a> {
    socket: TcpStream,
    held: &'a AtomicBool,
}

impl Read for Circuit<'_> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let mut waits = 0u32;
        while self.held.load(Ordering::SeqCst) {
            if waits.is_multiple_of(200) {
                let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
                self.socket.write_all(&echo)?;
            }
            waits += 1;
            std::thread::sleep(Duration::from_millis(5));
        }
        self.socket.read(buf)
    }
}

fn serve(
    socket: TcpStream,
    port: u16,
    other: bool,
    held: &AtomicBool,
    writes: &parking_lot::Mutex<Vec<Put>>,
) {
    let mut names = Vec::new();
    let mut circuit = Circuit { socket, held };
    loop {
        let mut head = [0u8; CaHeader::SIZE];
        if circuit.read_exact(&mut head).is_err() {
            return;
        }
        let req = CaHeader::from_bytes(&head).expect("a header");
        let mut size = usize::from(req.postsize);
        if req.postsize == 0xffff {
            let mut long = [0u8; 8];
            circuit.read_exact(&mut long).expect("the long header");
            size = u32::from_be_bytes(long[..4].try_into().unwrap()) as usize;
        }
        let mut body = vec![0u8; size];
        circuit.read_exact(&mut body).expect("the body");
        let text = || {
            let name = body.split(|b| *b == 0).next().unwrap_or_default();
            String::from_utf8(name.to_vec()).expect("a name")
        };
        let mut reply = Vec::new();
        match req.cmmd {
            CA_PROTO_VERSION => {
                let mut version = CaHeader::new(CA_PROTO_VERSION);
                version.count = MINOR;
                reply.extend_from_slice(&version.to_bytes());
            }
            CA_PROTO_ECHO => reply.extend_from_slice(&CaHeader::new(CA_PROTO_ECHO).to_bytes()),
            CA_PROTO_SEARCH if text().starts_with(OTHER) == other => {
                let mut found = CaHeader::new(CA_PROTO_SEARCH);
                found.postsize = 8;
                found.data_type = port;
                found.cid = u32::MAX;
                found.available = req.available;
                reply.extend_from_slice(&found.to_bytes());
                reply.extend_from_slice(&MINOR.to_be_bytes());
                reply.extend_from_slice(&[0; 6]);
            }
            CA_PROTO_CREATE_CHAN => {
                let name = text();
                let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                rights.cid = req.cid;
                rights.available = 3;
                reply.extend_from_slice(&rights.to_bytes());
                let mut done = CaHeader::new(CA_PROTO_CREATE_CHAN);
                let elements = if name == FILL { ELEMENTS } else { 1 };
                done.set_payload_size(0, elements, MINOR).expect("V4.13");
                done.data_type = DBR_DOUBLE;
                done.cid = req.cid;
                done.available = names.len() as u32;
                reply.extend_from_slice(&done.to_bytes_extended());
                names.push(name);
            }
            CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
                let notify = req.cmmd == CA_PROTO_WRITE_NOTIFY;
                let value = f64::from_be_bytes(body[..8].try_into().unwrap());
                let name = names[req.cid as usize].clone();
                writes.lock().push((name, notify, value));
                if notify {
                    let mut done = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
                    done.data_type = req.data_type;
                    done.cid = 1;
                    done.available = req.available;
                    reply.extend_from_slice(&done.to_bytes());
                }
            }
            // The control values an output link reads: refused.
            CA_PROTO_READ_NOTIFY => {
                let mut refused = CaHeader::new(CA_PROTO_READ_NOTIFY);
                refused.data_type = req.data_type;
                refused.cid = 152;
                refused.available = req.available;
                reply.extend_from_slice(&refused.to_bytes());
            }
            _ => {}
        }
        if circuit.socket.write_all(&reply).is_err() {
            return;
        }
    }
}

/// What left through `pva` links, by target.
static PVA: parking_lot::Mutex<Vec<String>> = parking_lot::Mutex::new(Vec::new());

/// A `pva` link set whose puts and forwards end in [`PVA`].
struct Pva;

fn leaves(target: &[u8]) {
    PVA.lock().push(String::from_utf8_lossy(target).into());
}

#[epics_base_rs::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        _: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        leaves(link.name);
        Ok(())
    }
    fn link_metadata(&self, _: LinkRef<'_>) -> Option<LinkMetadata> {
        Some(LinkMetadata {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
            ..Default::default()
        })
    }
    fn forward_handle(&self, link: LinkRef<'_>) -> Box<dyn LinkForward> {
        Box::new(PvaForward(link.name.to_vec()))
    }
}

struct PvaForward(Vec<u8>);

impl LinkForward for PvaForward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Connected
    }
    fn forward(&self) {
        leaves(&self.0);
    }
}

async fn until(what: &str, mut holds: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !holds() {
        assert!(Instant::now() < deadline, "{what}");
        sleep(Duration::from_millis(5)).await;
    }
}

/// The record whose `OUT` names `target`.
fn holder(target: &str) -> String {
    target.replace(['.', '$', '{', '}'], "-") + "_"
}

/// An IOC with a [`holder`] of each target, every link open, and
/// `LOCAL_`, whose target `LOCAL` waits 10 s as it processes.
async fn ioc_of(servers: &[&Server], targets: &[String]) -> Arc<PvDatabase> {
    ioc_with(servers, targets, "").await
}

async fn ioc_with(servers: &[&Server], targets: &[String], more: &str) -> Arc<PvDatabase> {
    own_process::assert_alone("an IOC");
    let mut records = format!(
        "record(aao, \"{FILL}_\") {{ field(NELM, \"{ELEMENTS}\") field(FTVL, \"DOUBLE\") \
         field(OUT, \"{FILL} CA\") }}\n\
         record(calcout, \"LOCAL\") {{ field(ODLY, \"10\") }}\n\
         record(ao, \"LOCAL_\") {{ field(OUT, \"LOCAL.PROC CA\") }}\n\
         record(ao, \"NEAR\") {{ }}\n\
         record(ao, \"PASS\") {{ field(OUT, \"NEAR.LOPR CA\") field(FLNK, \"FAR.PROC CA\") }}\n"
    );
    for name in targets {
        let holder = holder(name);
        records += &format!("record(ao, \"{holder}\") {{ field(OUT, \"{name} CA\") }}\n");
    }
    records += more;
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let ioc = IocBuilder::new()
        .register_link_type("ca", move |db| calink_link_set_install(db, reactor))
        .register_link_type("pva", |db| async move {
            db.register_link_set("pva", Arc::new(Pva)).await;
            Vec::new()
        })
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    let one = EpicsValue::DoubleArray(vec![OPENED].into());
    for (name, value) in targets
        .iter()
        .map(|name| (name.as_str(), EpicsValue::Double(OPENED)))
        .chain([(FILL, one)])
    {
        let read = |server: &&Server| server.writes.lock().iter().any(|(read, ..)| read == name);
        let deadline = deadline_from_now(FACT_BUDGET);
        while !servers.iter().any(read) {
            assert!(Instant::now() < deadline, "{name} takes no put");
            put(&db, name, value.clone()).await;
            sleep(Duration::from_millis(5)).await;
        }
    }
    db.sync_external_link_puts().await;
    db
}

async fn put(db: &PvDatabase, name: &str, value: EpicsValue) {
    db.put_record_field_from_ca(holder(name), "VAL", value)
        .await
        .expect("put");
}

impl Server {
    /// `puts`, made while it reads nothing and its circuit is full: a put to
    /// `FILL` waits before them, and one after them still finds it unsent.
    /// Where that one had only not been taken yet, all is read and made
    /// again, with a longer pause for the link to take a put.
    async fn past_the_bound<T>(&self, db: &PvDatabase, mut puts: impl AsyncFnMut() -> T) -> T {
        let fill = |value| EpicsValue::DoubleArray(vec![value; ELEMENTS as usize].into());
        let mut pause = Duration::from_millis(50);
        loop {
            self.held.store(true, Ordering::SeqCst);
            let mut sent = true;
            while sent {
                let before = db.external_link_puts_completed();
                put(db, FILL, fill(1.0)).await;
                let one_more = async {
                    while db.external_link_puts_completed() == before {
                        sleep(Duration::from_millis(1)).await;
                    }
                };
                sent = timeout(pause, one_more).await.is_ok();
            }
            let made = puts().await;
            let replaced = db.external_link_puts_coalesced();
            put(db, FILL, fill(LAST)).await;
            if db.external_link_puts_coalesced() > replaced {
                return made;
            }
            assert!(pause < Duration::from_secs(2), "no put to {FILL} waits");
            self.held.store(false, Ordering::SeqCst);
            db.sync_external_link_puts().await;
            put(db, FILL, fill(REPEAT)).await;
            until("all is read", || {
                let writes = self.writes.lock();
                writes.iter().any(|(n, _, v)| n == FILL && *v == REPEAT)
            })
            .await;
            self.writes.lock().clear();
            pause *= 2;
        }
    }

    /// What it reads of the links' puts once it reads again.
    async fn reads(&self, last: &[(&str, f64)]) -> Vec<Put> {
        self.held.store(false, Ordering::SeqCst);
        until("the last puts are read", || {
            let writes = self.writes.lock();
            let read = |(name, value): &(&str, f64)| {
                writes.iter().any(|(n, _, v)| n == name && v == value)
            };
            last.iter().all(read)
        })
        .await;
        let writes = std::mem::take(&mut *self.writes.lock());
        writes
            .into_iter()
            .filter(|(name, _, value)| name != FILL && *value != OPENED)
            .collect()
    }
}

/// Where a circuit's drain wakes its waiting requests on several threads; the
/// test runtime of the hosted build has one.
fn on_the_runtime_of_an_ioc(test: impl Future<Output = ()>) {
    #[cfg(tokio_backend)]
    epics_libcom_rs::runtime::task::ioc_runtime_builder()
        .build()
        .expect("the runtime")
        .block_on(test);
    #[cfg(not(tokio_backend))]
    epics_libcom_rs::runtime::task::test_block_on(test);
}

/// Setpoint before GO, for each of many pairs.
#[test]
fn puts_through_two_links_are_read_in_the_order_made() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let targets: Vec<_> = (0..20)
            .flat_map(|n| [format!("SP{n}"), format!("GO{n}")])
            .collect();
        let server = Server::start(port, false);
        let db = ioc_of(&[&server], &targets).await;
        let puts = async || {
            for (n, name) in targets.iter().enumerate() {
                put(&db, name, EpicsValue::Double(n as f64)).await;
            }
        };
        server.past_the_bound(&db, puts).await;
        let read = server.reads(&[("GO19", 39.0)]).await;
        let made = targets.into_iter().zip(0..);
        let made: Vec<_> = made.map(|(name, n)| (name, false, f64::from(n))).collect();
        assert_eq!(read, made);
    });
}

/// Puts to one server, by link, each of its number from 1.
type Staged = Vec<&'static str>;

async fn stage(db: &PvDatabase, puts: &Staged) {
    for (n, name) in (1..).zip(puts) {
        put(db, name, EpicsValue::Double(f64::from(n))).await;
        // not-a-wait: pacing, so that a put may be issued before the next
        sleep(Duration::from_millis(2)).await;
    }
}

/// The last put to each link.
fn newest(puts: &Staged) -> Vec<(&'static str, f64)> {
    let last = |name: &str| puts.iter().rposition(|put| *put == name).unwrap() + 1;
    ["SP", "GO"].map(|name| (name, last(name) as f64)).to_vec()
}

/// A link is sent in the place of its first unsent put, with its newest value:
/// the orders `dbCaTask` sends these in, a link's own repeat of a value aside.
#[test]
fn a_link_put_again_keeps_its_place_and_sends_its_newest_value() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    let again: Staged = ["SP", "GO"].into_iter().chain(["SP"; 20]).collect();
    let cases: [(Staged, [(&str, f64); 2]); 5] = [
        (vec!["SP", "SP", "GO"], [("SP", 2.0), ("GO", 3.0)]),
        (vec!["SP", "GO", "SP", "GO"], [("SP", 3.0), ("GO", 4.0)]),
        (vec!["SP", "GO", "SP"], [("SP", 3.0), ("GO", 2.0)]),
        (
            vec!["SP", "SP", "SP", "SP", "GO", "GO", "SP", "GO"],
            [("SP", 7.0), ("GO", 8.0)],
        ),
        (again, [("SP", 22.0), ("GO", 2.0)]),
    ];
    on_the_runtime_of_an_ioc(async {
        let targets = ["SP", "GO"].map(String::from);
        let server = Server::start(port, false);
        let db = ioc_of(&[&server], &targets).await;
        for (puts, sent) in cases {
            let staged = async || stage(&db, &puts).await;
            server.past_the_bound(&db, staged).await;
            let read = server.reads(&newest(&puts)).await;
            let sent = sent.map(|(name, value)| (name.to_string(), false, value));
            assert_eq!(read, sent, "{puts:?}, the circuit full");

            stage(&db, &puts).await;
            let read = server.reads(&newest(&puts)).await;
            let mut taken = HashMap::new();
            let mut places = Vec::new();
            for (name, _, value) in &read {
                let before = taken.insert(name, *value).unwrap_or(0.0);
                let unsent = |(n, put): &(i32, &&str)| *put == name && f64::from(*n) > before;
                places.extend((1..).zip(&puts).find(unsent).map(|(n, _)| n));
            }
            assert!(
                places.len() == read.len() && places.is_sorted_by(|a, b| a < b),
                "{puts:?}: {read:?} at {places:?}"
            );
        }
    });
}

/// A server that reads nothing holds up the puts to it alone, where C's one
/// `dbCaTask` waits for it with every other link behind.
#[test]
fn a_full_circuit_holds_up_no_put_to_another_server() {
    let Some([port, other]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp, named_port::HeldPort::tcp],
        own_process::ca_name_servers,
    ) else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let targets = ["SP", "GO", OTHER].map(String::from);
        let server = Server::start(port, false);
        let free = Server::start(other, true);
        let db = ioc_of(&[&server, &free], &targets).await;
        let puts = async || {
            stage(&db, &vec!["SP", "SP", OTHER, "GO", OTHER]).await;
            free.reads(&[(OTHER, 5.0)]).await
        };
        let read = server.past_the_bound(&db, puts).await;
        assert_eq!(read.last(), Some(&(OTHER.to_string(), false, 5.0)));
        let opening = |(name, _, value): &Put| name == FILL || *value == OPENED;
        assert!(server.writes.lock().iter().all(opening));
        let read = server.reads(&[("SP", 2.0), ("GO", 4.0)]).await;
        let sent = [("SP", 2.0), ("GO", 4.0)];
        assert_eq!(
            read,
            sent.map(|(name, value)| (name.to_string(), false, value))
        );
    });
}

/// The CA put before a PVA value and forward goes to a server that reads
/// nothing, or to one that is not there.
#[test]
fn a_ca_put_its_server_does_not_take_holds_up_no_pva_put_behind_it() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let more: String = [("FULL", "SP"), ("AWAY", "NOWHERE")]
            .map(|(source, target)| {
                format!(
                    r#"
record(ao, "{source}") {{ field(OUT, "{target} CA") field(FLNK, "{source}V") }}
record(ao, "{source}V") {{ field(OUT, {{pva:"{source}T"}}) field(FLNK, {{pva:"{source}T"}}) }}"#
                )
            })
            .concat();
        let db = ioc_with(&[&server], &["SP".to_string()], &more).await;
        let puts = async || {
            for source in ["FULL", "AWAY"] {
                PVA.lock().clear();
                db.process_record(source).await.unwrap();
                until("the PVA put and the forward leave", || {
                    PVA.lock()
                        .iter()
                        .filter(|t| **t == format!("{source}T"))
                        .count()
                        == 2
                })
                .await;
            }
        };
        server.past_the_bound(&db, puts).await;
        assert!(
            server
                .writes
                .lock()
                .iter()
                .all(|(name, _, v)| name == FILL || *v == OPENED)
        );
        server.reads(&[("SP", 0.0)]).await;
    });
}

/// A value put to a local record before each forward to a server that reads
/// nothing: two of the forwards wait, however many are made.
#[test]
fn forwards_do_not_add_up_at_a_full_circuit() {
    const PASSES: u32 = 100;
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let db = ioc_of(&[&server], &[]).await;
        let pass = async |value| {
            let value = EpicsValue::Double(value);
            let put = db.put_record_field_from_ca("PASS", "VAL", value);
            put.await.expect("put");
        };
        let far = |(name, ..): &Put| name == "FAR.PROC";
        let deadline = deadline_from_now(FACT_BUDGET);
        while !server.writes.lock().iter().any(far) {
            assert!(Instant::now() < deadline, "FAR.PROC takes no put");
            pass(0.0).await;
            sleep(Duration::from_millis(5)).await;
        }
        db.sync_external_link_puts().await;
        let passes = async || {
            server.writes.lock().retain(|put| !far(put));
            for n in 1..=PASSES {
                pass(f64::from(n)).await;
                until("the value is put", || {
                    db.get_pv("NEAR.LOPR").unwrap().to_f64() == Some(f64::from(n))
                })
                .await;
            }
            db.external_link_puts_completed()
        };
        let completed = server.past_the_bound(&db, passes).await;
        server.held.store(false, Ordering::SeqCst);
        db.sync_external_link_puts().await;
        let waited = db.external_link_puts_completed() - completed;
        assert!(waited <= 5, "{waited} puts waited");
        until("both forwards are read", || {
            server.writes.lock().iter().filter(|put| far(put)).count() == 2
        })
        .await;
    });
}

/// `PROC` behind a dot makes a forward link one that puts
/// (`dbLink.c:129-134`), but only the field `PROC` has no value of its own to
/// be read behind: the server may have any name.
#[test]
fn a_value_under_a_name_with_proc_in_it_keeps_its_place() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    // The name, whether a forward link to it puts, and whether that is the
    // field.
    const NAMES: [(&str, bool, bool); 7] = [
        ("TANK.PROCESS_SP", true, false),
        ("X.PROC_TEMP", true, false),
        ("T.PROC", true, true),
        ("T.PROC$", true, true),
        ("T.PROC{}", true, true),
        ("T.PROCX", true, false),
        ("T:PROC", false, false),
    ];
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let targets: Vec<_> = (NAMES.iter().map(|(name, ..)| *name))
            .chain(["GO"])
            .map(String::from)
            .collect();
        let forwards: String = (NAMES.iter().enumerate())
            .map(|(n, (name, ..))| {
                format!("record(ao, \"F{n}\") {{ field(FLNK, \"{name} CA\") }}\n")
            })
            .collect();
        let db = ioc_with(&[&server], &targets, &forwards).await;
        let forward = async |n: usize| {
            let value = EpicsValue::Double(0.0);
            let put = db.put_record_field_from_ca(format!("F{n}"), "VAL", value);
            put.await.expect("put");
        };
        let deadline = deadline_from_now(FACT_BUDGET);
        for (n, (name, puts, _)) in NAMES.iter().enumerate() {
            let read = |put: &Put| put.0 == *name && put.2 == 1.0;
            while *puts && !server.writes.lock().iter().any(read) {
                assert!(Instant::now() < deadline, "no forward to {name}");
                forward(n).await;
                sleep(Duration::from_millis(5)).await;
            }
        }
        db.sync_external_link_puts().await;
        let puts = async || {
            for pass in [2.0, 3.0] {
                for (n, (name, ..)) in NAMES.iter().enumerate() {
                    forward(n).await;
                    put(&db, name, EpicsValue::Double(pass)).await;
                }
                put(&db, "GO", EpicsValue::Double(pass)).await;
            }
        };
        server.past_the_bound(&db, puts).await;
        server.writes.lock().clear();
        let last: Vec<_> = (NAMES.iter().map(|(name, ..)| (*name, 3.0)))
            .chain([("GO", 3.0)])
            .collect();
        let read = server.reads(&last).await;
        let mut sent = Vec::new();
        for (name, puts, field) in NAMES {
            sent.extend(puts.then_some((name, 1.0)));
            sent.push((name, if field { 2.0 } else { 3.0 }));
        }
        sent.push(("GO", 3.0));
        for (name, ..) in NAMES.iter().filter(|(.., field)| *field) {
            sent.extend([(*name, 1.0), (*name, 3.0)]);
        }
        let sent: Vec<_> = (sent.into_iter())
            .map(|(name, value)| (name.to_string(), false, value))
            .collect();
        assert_eq!(read, sent);
    });
}

/// Local and remote puts are issued in one line, which a target that waits
/// for its device does not hold.
#[test]
fn an_asynchronous_local_target_holds_up_no_put_to_a_server() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let db = ioc_of(&[&server], &["SP".to_string()]).await;
        put(&db, "LOCAL", EpicsValue::Double(1.0)).await;
        put(&db, "SP", EpicsValue::Double(2.0)).await;
        server.reads(&[("SP", 2.0)]).await;
        let waits = db.get_pv("LOCAL.PACT").unwrap();
        assert_eq!(waits.to_f64(), Some(1.0), "LOCAL waits as SP is put");
    });
}

/// A put behind one that holds the line, whose circuit is lost and comes back
/// or not before its turn: it is not sent, and the log names it.
#[test]
fn a_put_dropped_with_its_connection_is_named() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let forward = "record(ao, \"F\") { field(FLNK, \"GO.PROC CA\") }";
        let targets = ["SP", "GO.PROC"].map(String::from);
        let db = ioc_with(&[&server], &targets, forward).await;
        let ca = db.link_set("ca").await.expect("the link set");
        let links = [("SP_", "OUT"), ("F", "FLNK")].map(|(record, field)| {
            let mut links = db.record_link_fields(record).into_iter();
            let link = links.find_map(|(name, _, link)| (name == field).then_some(link));
            link.expect("the link")
        });
        let links_are = async |up: bool, lost: u64| {
            let deadline = deadline_from_now(FACT_BUDGET);
            for link in &links {
                let link = link.external().expect("a CA link");
                let link = LinkRef::new(link.name, link.open);
                loop {
                    let now = ca.link_diagnostics(link).await.expect("its state");
                    if (now.connected, now.n_disconnect) == (up, lost) {
                        break;
                    }
                    assert!(
                        Instant::now() < deadline,
                        "lost {lost} times, up {up}: {now:?}"
                    );
                    sleep(Duration::from_millis(5)).await;
                }
            }
        };
        links_are(true, 0).await;
        for (comes_back, times) in [(true, 1), (false, 2)] {
            let value = times as f64;
            let mut log = ErrlogCapture::start();
            let (locks, locked) = oneshot::channel();
            let (release, released) = std::sync::mpsc::channel::<()>();
            let holds = std::thread::spawn({
                let db = db.clone();
                move || {
                    let _held = db.lock_record("LOCAL");
                    locks.send(()).expect("the test");
                    let _ = released.recv();
                }
            });
            locked.await.expect("the lock");
            put(&db, "LOCAL", EpicsValue::Double(value)).await;
            put(&db, "SP", EpicsValue::Double(value)).await;
            let forward = db.put_record_field_from_ca("F", "VAL", EpicsValue::Double(value));
            forward.await.expect("put");
            server.held.store(!comes_back, Ordering::SeqCst);
            let circuits = std::mem::take(&mut *server.circuits.lock());
            for circuit in circuits {
                let _ = circuit.shutdown(std::net::Shutdown::Both);
            }
            links_are(comes_back, times).await;
            drop(release);
            holds.join().expect("the holder");
            let mut lines = Vec::new();
            until("the puts are named", || {
                lines = log.lines().to_vec();
                lines.len() >= 4
            })
            .await;
            lines.retain(|line| line.contains("CA link") || line.contains("dbCaTask"));
            let named = |record| {
                [
                    "dbCaTask ca_array_put Virtual circuit disconnect\n".to_string(),
                    format!("{record}\n"),
                ]
            };
            let due = ["SP_ has DB CA link to SP", "F has DB CA link to GO.PROC"].map(named);
            assert_eq!(lines, due.concat(), "comes back: {comes_back}");
        }
        server.held.store(false, Ordering::SeqCst);
        links_are(true, 2).await;
        put(&db, "SP", EpicsValue::Double(3.0)).await;
        let read = server.reads(&[("SP", 3.0)]).await;
        assert_eq!(read, [("SP".to_string(), false, 3.0)]);
    });
}

async fn completes((value, done): (f64, oneshot::Receiver<()>)) {
    timeout(FACT_BUDGET, done)
        .await
        .unwrap_or_else(|_| panic!("the put of {value} completes"))
        .expect("its completion");
}

/// Puts with a completion, which do not wait for the one before to complete.
#[test]
fn completion_puts_through_one_link_are_read_in_the_order_made() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_the_runtime_of_an_ioc(async {
        let server = Server::start(port, false);
        let db = ioc_of(&[&server], &["LINK".to_string()]).await;
        let puts = async || {
            let mut made: Vec<(f64, oneshot::Receiver<()>)> = Vec::new();
            let deadline = deadline_from_now(FACT_BUDGET);
            let mut value = 0.0;
            while made.len() < 10 {
                assert!(Instant::now() < deadline, "{} puts wait", made.len());
                value += 1.0;
                let displaced = db.external_link_puts_coalesced();
                let put = db.put_link_notify("LINK_", "OUT", EpicsValue::Double(value));
                let put = put.await.expect("the record");
                if db.external_link_puts_coalesced() > displaced {
                    completes(made.pop().expect("the put before")).await;
                }
                made.push((value, put));
                // not-a-wait: pacing, so that the link may take a put
                sleep(Duration::from_millis(5)).await;
            }
            let unread = made.iter_mut().all(|(_, done)| done.try_recv().is_err());
            assert!(unread, "a put completes unread");
            made
        };
        let made = server.past_the_bound(&db, puts).await;
        let last = made.last().expect("ten").0;
        let read = server.reads(&[("LINK", last)]).await;
        let puts: Vec<_> = made
            .iter()
            .map(|(value, _)| ("LINK".to_string(), true, *value))
            .collect();
        assert_eq!(read, puts);
        for put in made {
            completes(put).await;
        }
    });
}
