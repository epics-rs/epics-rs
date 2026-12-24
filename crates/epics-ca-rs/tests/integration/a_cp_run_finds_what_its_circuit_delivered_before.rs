//! What a circuit delivers before a CP link's event is in the other links'
//! caches when that event's record runs: libca calls dbCa's
//! `connectionCallback`, `accessRightsCallback` and `eventCallback` on the
//! circuit's thread in the order it reads, each stores into its `caLink`,
//! and only `dbCaTask` processes the record (`dbCa.c:817`, `:958-962`,
//! `:1014`). The server here writes both in one segment.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;

use epics_base_rs::runtime::sync::{Notify, mpsc};
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::DBR_TIME_DOUBLE;
use epics_ca_rs::DbFieldType;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_SERVER_DISCONN, CA_PROTO_VERSION, CaHeader,
    ECA_GETFAIL, ECA_NORMAL,
};
use fact_budget::FACT_BUDGET;

/// The calc's inputs; the last is its CP one.
const INPUTS: &str = "ABCDEFGHIJKL";
const CP: &str = "L";
const ROUNDS: u32 = 50;

#[derive(Default)]
struct Channel {
    cid: u32,
    /// The EVENT_ADD of its link's monitor.
    sub: Option<CaHeader>,
    creates: u32,
}

#[derive(Default)]
struct Circuit {
    socket: Option<TcpStream>,
    channels: HashMap<String, Channel>,
}

/// A name server and IOC in one, of DOUBLE scalars.
#[derive(Default)]
struct Server {
    circuit: Mutex<Circuit>,
    monitored: Notify,
}

fn rights(cid: u32, bits: u32) -> Vec<u8> {
    let mut frame = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    frame.cid = cid;
    frame.available = bits;
    frame.to_bytes().to_vec()
}

fn event(sub: &CaHeader, value: f64) -> Vec<u8> {
    let mut head = *sub;
    head.cid = ECA_NORMAL;
    head.count = 1;
    head.postsize = 24;
    let mut frame = head.to_bytes().to_vec();
    frame.extend_from_slice(&[0; 16]);
    frame.extend_from_slice(&value.to_be_bytes());
    frame
}

impl Server {
    fn serve(&self, mut socket: TcpStream, port: u16) {
        let mut head = [0u8; CaHeader::SIZE];
        while socket.read_exact(&mut head).is_ok() {
            let req = CaHeader::from_bytes(&head).expect("a request header");
            let mut body = vec![0u8; req.postsize.into()];
            socket.read_exact(&mut body).expect("the request's body");
            let mut circuit = self.circuit.lock().unwrap();
            let mut reply = CaHeader::new(req.cmmd);
            let mut frames = Vec::new();
            match req.cmmd {
                CA_PROTO_VERSION => reply.count = 13,
                CA_PROTO_ECHO => {}
                CA_PROTO_SEARCH => {
                    reply.data_type = port;
                    reply.cid = u32::MAX;
                    reply.available = req.available;
                }
                CA_PROTO_READ_NOTIFY => {
                    reply = req;
                    reply.postsize = 0;
                    reply.cid = ECA_GETFAIL;
                }
                CA_PROTO_CREATE_CHAN => {
                    let name = String::from_utf8(body).expect("a channel name");
                    let name = name.trim_end_matches('\0').to_string();
                    let ch = circuit.channels.entry(name.clone()).or_default();
                    ch.cid = req.cid;
                    ch.sub = None;
                    ch.creates += 1;
                    let again = ch.creates > 1;
                    frames.extend(rights(req.cid, 3));
                    reply.data_type = DbFieldType::Double as u16;
                    reply.count = 1;
                    reply.cid = req.cid;
                    reply.available = u32::from(name.as_bytes()[0]);
                    frames.extend_from_slice(&reply.to_bytes());
                    if again {
                        // A reconnect and the CP event in one segment.
                        frames.extend(circuit.event(CP, RECONNECTED));
                    }
                    circuit.socket = Some(socket.try_clone().expect("the circuit"));
                }
                CA_PROTO_EVENT_ADD => {
                    assert_eq!(req.data_type, DBR_TIME_DOUBLE);
                    let sid = u8::try_from(req.cid).expect("a sid this server gave");
                    let name = char::from(sid).to_string();
                    let ch = circuit.channels.get_mut(&name).expect("a channel");
                    ch.sub = Some(req);
                    if ch.creates > 1 {
                        // The test sends a reconnected channel's first event.
                        self.monitored.notify_one();
                        continue;
                    }
                    frames.extend(event(&req, 0.0));
                }
                _ => continue,
            }
            if frames.is_empty() {
                frames.extend_from_slice(&reply.to_bytes());
            }
            // Written under the lock, so the test's segments come after it.
            if socket.write_all(&frames).is_err() {
                return;
            }
            self.monitored.notify_one();
        }
    }

    /// The circuit once every one of `names` is monitored.
    async fn monitored(&self, names: &str) -> MutexGuard<'_, Circuit> {
        let missing = || {
            let circuit = self.circuit.lock().unwrap();
            let sub = |n: &char| circuit.channels.get(&n.to_string())?.sub;
            names
                .chars()
                .filter(|n| sub(n).is_none())
                .collect::<String>()
        };
        timeout(FACT_BUDGET, async {
            while !missing().is_empty() {
                self.monitored.notified().await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("never monitored: {}", missing()));
        self.circuit.lock().unwrap()
    }
}

impl Circuit {
    fn event(&self, name: &str, value: f64) -> Vec<u8> {
        event(self.channels[name].sub.as_ref().expect("monitored"), value)
    }

    fn rights(&self, name: &str, bits: u32) -> Vec<u8> {
        rights(self.channels[name].cid, bits)
    }

    fn disconnect(&self, name: &str) -> Vec<u8> {
        let mut frame = CaHeader::new(CA_PROTO_SERVER_DISCONN);
        frame.cid = self.channels[name].cid;
        frame.to_bytes().to_vec()
    }

    fn segment(&self, frames: impl IntoIterator<Item = Vec<u8>>) {
        let bytes: Vec<u8> = frames.into_iter().flatten().collect();
        let mut socket = self.socket.as_ref().expect("a circuit");
        socket.write_all(&bytes).expect("the circuit is up");
    }
}

/// The CP value sent behind a channel's reconnect.
const RECONNECTED: f64 = 1003.0;
const INVALID: f64 = 3.0;

/// The server of a process of its own, the only one its client searches.
fn server() -> Option<Arc<Server>> {
    let [port, repeater] = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp, named_port::HeldPort::udp],
        |[port, repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", String::new()),
                ("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}")),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        },
    )?;
    // Taken for the process's life, so the client starts no repeater.
    let repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");
    std::mem::forget(repeater);
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).expect("bind the server");
    let server = Arc::new(Server::default());
    let serving = server.clone();
    thread::spawn(move || {
        for socket in listener.incoming() {
            let (server, socket) = (serving.clone(), socket.expect("a circuit"));
            thread::spawn(move || server.serve(socket, port));
        }
    });
    Some(server)
}

/// Runs `body` on an IOC's runtime: on the one thread of `epics_test` the
/// links' work runs in the order it was queued, whoever queued it.
fn on_ioc_threads(body: impl Future<Output = ()>) {
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(body);
}

/// An IOC of `records` with CA links, past iocInit. The subroutine `log`
/// calls `ran` with its record's inputs A to L and U.
async fn ioc(records: &str, ran: impl Fn(Run) + Send + Sync + 'static) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_context_subroutine(
            "log",
            Box::new(move |rec, _| {
                let field = |f: &str| rec.get_field(f).and_then(|v| v.to_f64()).expect("a number");
                ran(Run {
                    inputs: INPUTS.chars().map(|i| field(&i.to_string())).collect(),
                    severity: field("U"),
                });
                Ok(0)
            }),
        )
        .db_string(records, &HashMap::new())
        .expect("records")
        .build()
        .await
        .expect("an IOC");
    install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    db
}

/// One processing of the calc: the inputs it holds after its link reads and
/// the severity they left.
#[derive(Debug)]
struct Run {
    inputs: Vec<f64>,
    severity: f64,
}

/// The calc `CALC`, plain on every input but its CP one, and the log its FLNK
/// runs.
fn holder() -> String {
    let links: String = INPUTS
        .chars()
        .map(|i| {
            let mode = if CP.contains(i) { "CP" } else { "CA" };
            format!("field(INP{i}, \"{i} {mode}\") ")
        })
        .collect();
    let logged: String = INPUTS
        .chars()
        .map(|i| format!("field(INP{i}, \"CALC.{i}\") "))
        .collect();
    format!(
        "record(calc, \"CALC\") {{ {links} field(CALC, \"A\") field(FLNK, \"LOG\") }}\n\
         record(aSub, \"LOG\") {{ {logged} field(INPU, \"CALC.SEVR\") field(SNAM, \"log\") }}\n"
    )
}

#[test]
fn a_cp_run_finds_what_its_circuit_delivered_before() {
    on_ioc_threads(async {
        let Some(server) = server() else {
            return;
        };
        let (tx, mut runs) = mpsc::unbounded_channel();
        let _db = ioc(&holder(), move |run| {
            let _ = tx.send(run);
        })
        .await;
        // Waits for a run of the CP event `value` that is as `expected`. One
        // still owed to an earlier event may read its links while this
        // event's segment comes in; the run of this event follows it.
        let mut run_of = async |value: f64, expected: &dyn Fn(&Run) -> bool| {
            let mut last = None;
            let seen = timeout(FACT_BUDGET, async {
                loop {
                    let run = runs.recv().await.expect("the log");
                    if run.inputs.last() == Some(&value) {
                        if expected(&run) {
                            return;
                        }
                        last = Some(run);
                    }
                }
            });
            if seen.await.is_err() {
                panic!("the last run of the CP event {value}: {last:?}");
            }
        };

        for round in 1..=ROUNDS {
            let value = f64::from(round);
            {
                let circuit = server.monitored(INPUTS).await;
                circuit.segment(INPUTS.chars().map(|i| circuit.event(&i.to_string(), value)));
            }
            let whole = |run: &Run| run.severity == 0.0 && run.inputs == [value; INPUTS.len()];
            run_of(value, &whole).await;
        }

        for (what, value, severity) in [
            ("no rights", 1000.0, INVALID),
            ("rights again", 1001.0, 0.0),
            ("a disconnect", 1002.0, INVALID),
        ] {
            {
                let circuit = server.monitored(INPUTS).await;
                let change = match what {
                    "no rights" => circuit.rights("A", 0),
                    "rights again" => circuit.rights("A", 3),
                    _ => circuit.disconnect("B"),
                };
                circuit.segment([change, circuit.event(CP, value)]);
            }
            run_of(value, &|run| run.severity == severity).await;
        }

        // A connect empties the link (`usedelements = 0`, `dbCa.c:907`): the
        // read fails until the connection's first event.
        run_of(RECONNECTED, &|run| run.severity == INVALID).await;
        let value = RECONNECTED + 1.0;
        {
            let circuit = server.monitored(INPUTS).await;
            circuit.segment([circuit.event("B", value), circuit.event(CP, value)]);
        }
        run_of(value, &|run| run.inputs[1] == value && run.severity == 0.0).await;
    });
}

/// A record stuck on dbCaLink holds neither the circuit nor the caches of
/// the other links.
#[test]
fn a_stuck_cp_run_leaves_the_circuits_links_current() {
    on_ioc_threads(async {
        let Some(server) = server() else {
            return;
        };
        let (running, mut started) = mpsc::unbounded_channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let released = Mutex::new(released);
        let db = ioc(
            "record(aSub, \"STUCK\") { field(INPA, \"A CP\") field(SNAM, \"log\") }\n\
         record(ai, \"READER\") { field(INP, \"B CA\") }\n",
            move |_| {
                let _ = running.send(());
                let _ = released.lock().unwrap().recv();
            },
        )
        .await;
        timeout(FACT_BUDGET, started.recv())
            .await
            .expect("STUCK never ran");

        for value in 1..=ROUNDS {
            let value = f64::from(value);
            {
                let circuit = server.monitored("AB").await;
                circuit.segment([circuit.event("A", value), circuit.event("B", value)]);
            }
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            loop {
                // Fails until its link has a value.
                let _ = db.process_record("READER").await;
                let read = db.get_pv("READER").expect("READER").to_f64();
                if read == Some(value) {
                    break;
                }
                assert!(
                    std::time::Instant::now() < deadline,
                    "READER holds {read:?}, not {value}"
                );
                epics_base_rs::runtime::task::yield_now().await;
            }
        }
        assert!(started.try_recv().is_err(), "STUCK ran again while stuck");
        drop(release);
    });
}
