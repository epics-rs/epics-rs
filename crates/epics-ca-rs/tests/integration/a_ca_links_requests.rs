//! The events a CA link asks its server for: in its channel's native type
//! (`dbCa.c:989-990`), or in the one its listener takes them in, as
//! `devSoftAux.cc:191-218` asks for its own.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{LinkRef, LinkSet};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};
use epics_base_rs::types::{
    DBR_CHAR, DBR_DOUBLE, DBR_ENUM, DBR_LONG, DBR_TIME_CHAR, DBR_TIME_DOUBLE, DBR_TIME_ENUM,
    DBR_TIME_LONG, DBR_TIME_SHORT, DBR_TIME_STRING, DbFieldType, EpicsValue,
};
use epics_ca_rs::calink::{CaLinkResolver, install_calink_resolver};
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_SEARCH,
    CA_PROTO_VERSION, CaHeader, ECA_ALLOCMEM, ECA_GETFAIL, ECA_NOCONVERT, ECA_NORMAL,
};

/// The type of the server's channels on each connect. One of a name in `E` is
/// an ENUM on all of them, and one in `A` has three elements.
const NATIVE: [u16; 3] = [DBR_CHAR, DBR_LONG, DBR_DOUBLE];

/// DBE_VALUE | DBE_ALARM.
const MASK: u16 = 5;

/// What every channel holds on connect `at`; past 0x7F, as one byte too.
fn value(at: usize) -> u8 {
    200 + at as u8
}

struct Circuit {
    socket: TcpStream,
    names: HashMap<u32, String>,
    monitors: Vec<(CaHeader, u16)>,
}

impl Circuit {
    /// The channel, type, count and mask of each EVENT_ADD, sorted.
    fn asked(&self) -> Vec<(&str, u16, u16, u16)> {
        let of = |(m, mask): &(CaHeader, u16)| {
            let name = self.names[&m.cid].as_str();
            (name, m.data_type, m.count, *mask)
        };
        let mut asked: Vec<_> = self.monitors.iter().map(of).collect();
        asked.sort();
        asked
    }
}

type Circuits = Arc<Mutex<Vec<Circuit>>>;

fn answer_searches(udp: UdpSocket, port: u16) {
    let mut buf = [0u8; 4096];
    while let Ok((n, client)) = udp.recv_from(&mut buf) {
        let mut reply = buf[..CaHeader::SIZE].to_vec();
        let mut rest = &buf[..n];
        while let Ok(request) = CaHeader::from_bytes(rest) {
            rest = &rest[CaHeader::SIZE + usize::from(request.postsize)..];
            if request.cmmd == CA_PROTO_SEARCH {
                let mut found = CaHeader::new(CA_PROTO_SEARCH);
                found.postsize = 8;
                found.data_type = port;
                found.cid = u32::MAX;
                found.available = request.available;
                reply.extend_from_slice(&found.to_bytes());
                reply.extend_from_slice(&[0, 13, 0, 0, 0, 0, 0, 0]);
            }
        }
        let _ = udp.send_to(&reply, client);
    }
}

fn serve(tcp: TcpListener, circuits: Circuits) {
    for (at, native) in NATIVE.into_iter().enumerate() {
        let (mut socket, _) = tcp.accept().unwrap();
        circuits.lock().unwrap().push(Circuit {
            socket: socket.try_clone().unwrap(),
            names: HashMap::new(),
            monitors: Vec::new(),
        });
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = 13;
        socket.write_all(&version.to_bytes()).unwrap();
        let mut head = [0u8; CaHeader::SIZE];
        while socket.read_exact(&mut head).is_ok() {
            let request = CaHeader::from_bytes(&head).unwrap();
            let mut body = vec![0u8; request.postsize.into()];
            socket.read_exact(&mut body).unwrap();
            let mut circuits = circuits.lock().unwrap();
            let circuit = &mut circuits[at];
            let reply = match request.cmmd {
                CA_PROTO_CREATE_CHAN => {
                    let name = String::from_utf8(body).unwrap();
                    let name = name.trim_end_matches('\0').to_string();
                    let native = if name.starts_with('E') {
                        DBR_ENUM
                    } else {
                        native
                    };
                    let created =
                        created(&request, native, if name.starts_with('A') { 3 } else { 1 });
                    circuit.names.insert(request.cid, name);
                    created
                }
                CA_PROTO_EVENT_ADD => {
                    let mask = u16::from_be_bytes([body[12], body[13]]);
                    circuit.monitors.push((request, mask));
                    event(&request, value(at), ECA_NORMAL)
                }
                _ => continue,
            };
            // Written under the lock, so the test's own events come after it.
            if socket.write_all(&reply).is_err() {
                break;
            }
        }
    }
}

fn created(request: &CaHeader, native: u16, count: u16) -> Vec<u8> {
    let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    rights.cid = request.cid;
    rights.available = 3;
    let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
    created.data_type = native;
    created.count = count;
    created.cid = request.cid;
    created.available = request.cid;
    [rights.to_bytes(), created.to_bytes()].concat()
}

/// One element of `value`, converted to the DBR_TIME type of `request`.
fn event(request: &CaHeader, value: u8, status: u32) -> Vec<u8> {
    let mut body = vec![0u8; 12];
    match request.data_type {
        DBR_TIME_CHAR | DBR_TIME_SHORT | DBR_TIME_ENUM => body.extend_from_slice(&[0, 0, 0, value]),
        DBR_TIME_LONG => body.extend_from_slice(&i32::from(value).to_be_bytes()),
        DBR_TIME_DOUBLE => {
            body.extend_from_slice(&[0; 4]);
            body.extend_from_slice(&f64::from(value).to_be_bytes());
        }
        DBR_TIME_STRING => body.extend_from_slice(value.to_string().as_bytes()),
        other => panic!("an event of type {other}"),
    }
    body.resize(body.len().next_multiple_of(8), 0);
    let mut head = *request;
    head.postsize = body.len() as u16;
    head.count = 1;
    head.cid = status;
    [&head.to_bytes()[..], &body].concat()
}

/// The server of a process of its own, the only one its client searches.
fn started() -> Option<Circuits> {
    let [port] =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)?;
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
    let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let circuit_port = tcp.local_addr().unwrap().port();
    let circuits = Circuits::default();
    let serving = circuits.clone();
    std::thread::spawn(move || answer_searches(udp, circuit_port));
    std::thread::spawn(move || serve(tcp, serving));
    Some(circuits)
}

/// Returns once `is` holds.
async fn until(what: impl Fn() -> String, mut is: impl AsyncFnMut() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while !is().await {
        assert!(std::time::Instant::now() < deadline, "{}", what());
        // not-a-wait: pacing of the reads that see the event applied.
        sleep(Duration::from_millis(5)).await;
    }
}

/// `want` is what the client asked for on its connect `at`, and no more.
async fn asks(circuits: &Circuits, at: usize, want: &[(&str, u16, u16, u16)]) {
    let asked = || match circuits.lock().unwrap().get(at) {
        Some(circuit) => format!("connect {at}: {:?}, not {want:?}", circuit.asked()),
        None => format!("no connect {at}"),
    };
    until(asked, async || {
        let circuits = circuits.lock().unwrap();
        circuits
            .get(at)
            .is_some_and(|c| c.monitors.len() >= want.len())
    })
    .await;
    assert_eq!(circuits.lock().unwrap()[at].asked(), want, "connect {at}");
}

fn cut(circuits: &Circuits, at: usize) {
    let socket = &circuits.lock().unwrap()[at].socket;
    socket.shutdown(Shutdown::Both).unwrap();
}

async fn no_listener() {
    let Some(circuits) = started() else {
        return;
    };
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(ai, "R1") { field(INP, "T:ca CA") }
               record(ai, "R2") { field(INP, "T:cp CP") }
               record(stringin, "R3") { field(INP, "E:text CA") }
               record(waveform, "R4") { field(INP, "A:wave CA") field(FTVL, "DOUBLE") field(NELM, "3") }
               record(ao, "R5") { field(OUT, "T:out CA") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let _resolver =
        install_calink_resolver(&db, Reactor::current().expect("the test's reactor")).await;
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.process_cp_links_on_connect().await;

    for (at, native) in [DBR_TIME_CHAR, DBR_TIME_LONG, DBR_TIME_DOUBLE]
        .into_iter()
        .enumerate()
    {
        let text = EpicsValue::String(value(at).to_string().into());
        let what = || format!("connect {at}: R3 is {:?}", db.get_pv("R3.VAL"));
        until(what, async || {
            // R3 asks for the ENUM's label on its first read.
            let _ = db.process_record("R3").await;
            db.get_pv("R3.VAL").unwrap() == text
        })
        .await;
        asks(
            &circuits,
            at,
            &[
                ("A:wave", native, 0, MASK),
                ("E:text", DBR_TIME_STRING, 1, MASK),
                ("E:text", DBR_TIME_ENUM, 0, MASK),
                ("T:ca", native, 0, MASK),
                ("T:cp", native, 0, MASK),
            ],
        )
        .await;
        cut(&circuits, at);
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_link_without_a_listener_asks_for_its_channels_type() {
    no_listener().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn a_link_without_a_listener_asks_for_its_channels_type() {
    no_listener().await;
}

/// Four links to one PV: each has its own channel and its own type, which
/// neither a reconnect nor another native type changes.
async fn listeners() {
    let Some(circuits) = started() else {
        return;
    };
    let resolver = CaLinkResolver::new(Reactor::current().expect("the test's reactor"));
    let links = [
        None,
        Some(DbFieldType::Short),
        Some(DbFieldType::Long),
        Some(DbFieldType::Double),
    ]
    .map(|asked| {
        let open = OpenLatch::ca(LinkProcessPolicy::NoProcess, LinkFieldType::In);
        if let Some(asked) = asked {
            open.events().ask_for(asked);
        }
        let heard = Arc::new(Mutex::new(Vec::new()));
        let hears = heard.clone();
        open.events().listen(Box::new(move |event| {
            hears.lock().unwrap().push(event.value.clone())
        }));
        (open, heard)
    });
    for (open, _) in &links {
        LinkSet::connect_link(&resolver, LinkRef::new(b"T:one", open), None).await;
    }
    let reads = || {
        let read =
            |(open, _): &(OpenLatch, _)| resolver.get_cached_value(LinkRef::new(b"T:one", open));
        links.each_ref().map(read)
    };
    let reach = async |want: &[Option<EpicsValue>; 4]| {
        let what = || format!("{:?}, not {want:?}", reads());
        until(what, async || reads() == *want).await;
    };

    for (at, native) in [DBR_TIME_CHAR, DBR_TIME_LONG, DBR_TIME_DOUBLE]
        .into_iter()
        .enumerate()
    {
        let native_value = |value: u8| match native {
            DBR_TIME_CHAR => EpicsValue::Char(value),
            DBR_TIME_LONG => EpicsValue::Long(value.into()),
            _ => EpicsValue::Double(value.into()),
        };
        let each = |value: u8| {
            [
                Some(native_value(value)),
                Some(EpicsValue::Short(value.into())),
                Some(EpicsValue::Long(value.into())),
                Some(EpicsValue::Double(value.into())),
            ]
        };
        let good = each(value(at));
        reach(&good).await;
        let mut want = [native, DBR_TIME_SHORT, DBR_TIME_LONG, DBR_TIME_DOUBLE]
            .map(|dbr_type| ("T:one", dbr_type, 0, MASK));
        want.sort();
        asks(&circuits, at, &want).await;

        let sends = |value: u8, status: u32| {
            let circuits = circuits.lock().unwrap();
            let circuit = &circuits[at];
            for (request, _) in &circuit.monitors {
                let event = event(request, value, status);
                (&circuit.socket).write_all(&event).unwrap();
            }
        };
        // The one without a type keeps its last value, as dbCa does.
        sends(0, [ECA_GETFAIL, ECA_NOCONVERT, ECA_ALLOCMEM][at]);
        reach(&[good[0].clone(), None, None, None]).await;
        sends(100, ECA_NORMAL);
        reach(&each(100)).await;
        for (link, (_, heard)) in links.iter().enumerate() {
            // A listener is told behind the value a read has.
            let what = || format!("link {link} heard {:?}", heard.lock().unwrap());
            until(what, async || heard.lock().unwrap().len() >= 2).await;
            let heard = std::mem::take(&mut *heard.lock().unwrap());
            let want = [&good, &each(100)].map(|each| each[link].clone().unwrap());
            assert_eq!(heard, want, "connect {at}");
        }
        cut(&circuits, at);
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_listeners_type_is_asked_for_at_each_connect() {
    listeners().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn a_listeners_type_is_asked_for_at_each_connect() {
    listeners().await;
}

/// `CA_DBPROCESS` of a CP link whose listener's type the value has not.
async fn failed_event() {
    let Some(circuits) = started() else {
        return;
    };
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(ai, "R") { field(INP, "T:cp CP MS") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let links = db.record_link_fields("R");
    let (_, _, inp) = links.iter().find(|(field, _, _)| field == "INP").unwrap();
    inp.external()
        .unwrap()
        .open
        .events()
        .ask_for(DbFieldType::Double);
    let _resolver =
        install_calink_resolver(&db, Reactor::current().expect("the test's reactor")).await;
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.process_cp_links_on_connect().await;

    let reaches = async |want: (f64, u16)| {
        let has = || {
            let field = |field: &str| db.get_pv(format!("R.{field}")).unwrap().to_f64().unwrap();
            (field("VAL"), field("STAT") as u16)
        };
        until(
            || format!("{:?}, not {want:?}", has()),
            async || has() == want,
        )
        .await;
    };
    let sends = |value: u8, status: u32| {
        let circuits = circuits.lock().unwrap();
        let (request, _) = &circuits[0].monitors[0];
        let event = event(request, value, status);
        (&circuits[0].socket).write_all(&event).unwrap();
    };
    reaches((200.0, 0)).await;
    for status in [ECA_GETFAIL, ECA_NOCONVERT] {
        sends(0, status);
        reaches((200.0, alarm_status::LINK_ALARM)).await;
        sends(200, ECA_NORMAL);
        reaches((200.0, 0)).await;
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_failed_event_processes_the_record_of_its_cp_link() {
    failed_event().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn a_failed_event_processes_the_record_of_its_cp_link() {
    failed_event().await;
}
