//! A connection waits for its account's roles, and nothing else does.

use std::sync::Mutex;
use std::sync::mpsc;

use epics_base_rs::server::access_security::{AccessGate, AsgAslResolver, new_acf_cell, parse_acf};
use epics_base_rs::types::PvString;

use super::*;
use crate::auth::staged::{Staged, stage};
use crate::liveness_clock::{LivenessClock, ManualClock};
use crate::server_native::config::ClientCredentials;
use crate::server_native::source::ChannelContext;
use crate::server_native::{SearchContext, SharedPV, SharedSource};

pub(super) type Serve<S> = fn(Arc<S>, PvaServerConfig) -> (Server, TcpStream);

/// A driver, and how a test stops it and counts its connections.
pub(super) struct Driver<S = SharedSource> {
    pub(super) serve: Serve<S>,
    pub(super) stop: fn(&Server),
    pub(super) live: fn(&Server) -> usize,
}

/// What a runtime of these tests has beside its workers.
pub(super) const BLOCKING_THREADS: usize = 8;

/// The runtime of `N` workers.
#[cfg(tokio_backend)]
fn workers<const N: usize>() -> &'static tokio::runtime::Runtime {
    static RTS: Mutex<Vec<(usize, &'static tokio::runtime::Runtime)>> = Mutex::new(Vec::new());
    let mut rts = RTS.lock().unwrap();
    if let Some((_, rt)) = rts.iter().find(|(n, _)| *n == N) {
        return rt;
    }
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(N)
        .max_blocking_threads(BLOCKING_THREADS)
        .enable_all()
        .build()
        .expect("runtime");
    let rt = Box::leak(Box::new(rt));
    rts.push((N, rt));
    rt
}

/// One runtime worker, as an IOC on a small machine has.
#[cfg(tokio_backend)]
fn tokio_on_one_worker<S: ChannelSource + 'static>() -> Driver<S> {
    tokio_on::<1, S>()
}

fn reactor_on_one_worker<S: ChannelSource + 'static>() -> Driver<S> {
    reactor_on::<1, S>()
}

#[cfg(tokio_backend)]
pub(super) fn tokio_on<const N: usize, S: ChannelSource + 'static>() -> Driver<S> {
    fn server(server: &Server) -> &crate::server_native::PvaServer {
        server.downcast_ref().unwrap()
    }
    Driver {
        serve: |source, config| {
            let _in = workers::<N>().enter();
            tokio_serve(source, config)
        },
        stop: |s| server(s).stop(),
        live: tokio_live,
    }
}

pub(super) fn reactor_on<const N: usize, S: ChannelSource + 'static>() -> Driver<S> {
    use crate::server_native::reactor::ReactorPvaServer;
    fn serve<const N: usize, S: ChannelSource + 'static>(
        source: Arc<S>,
        config: PvaServerConfig,
    ) -> (Server, TcpStream) {
        #[cfg(tokio_backend)]
        let _in = workers::<N>().enter();
        let reactor = crate::test_reactor();
        let bound = ReactorPvaServer::bind((Ipv4Addr::LOCALHOST, 0), source, config);
        let server = Arc::new(bound.expect("bind"));
        let serving = server.clone();
        spawn_dedicated_thread(
            "test-PVAR-accept".into(),
            crate::server_native::blocking::PVA_SERVER_PRIORITY,
            StackSizeClass::Medium,
            move || serving.serve(&reactor, || true).expect("accept threads"),
        )
        .expect("accept thread");
        let stream = connect(server.local_addr().expect("addr"));
        (Box::new(ReactorServed(server)), stream)
    }
    Driver {
        serve: serve::<N, S>,
        stop: |s| s.downcast_ref::<ReactorServed>().unwrap().0.shutdown(),
        live: reactor_live,
    }
}

pub(super) fn blocking<S: ChannelSource + 'static>() -> Driver<S> {
    fn server(server: &Server) -> &BlockingPvaServer {
        &server.downcast_ref::<Served>().unwrap().0
    }
    Driver {
        serve: |source, config| {
            let (served, stream) = serve_with(source, config);
            (Box::new(served), stream)
        },
        stop: |s| server(s).shutdown(),
        live: |s| server(s).active_connections(),
    }
}

/// An account whose lookup lasts until the test ends it.
struct Slow {
    asked: mpsc::Receiver<()>,
    answered: Arc<Mutex<bool>>,
    end: Option<mpsc::Sender<()>>,
    _staged: Staged,
}

impl Slow {
    fn stage(account: &str, roles: fn() -> Vec<&'static str>) -> Self {
        let (ask, asked) = mpsc::channel();
        let (end, ended) = mpsc::channel::<()>();
        let ended = Mutex::new(ended);
        let answered = Arc::new(Mutex::new(false));
        let answers = answered.clone();
        let staged = stage(account, move || {
            let _ = ask.send(());
            let _ = ended.lock().unwrap().recv_timeout(fact_budget::FACT_BUDGET);
            *answers.lock().unwrap() = true;
            roles().into_iter().map(Into::into).collect()
        });
        Self {
            asked,
            answered,
            end: Some(end),
            _staged: staged,
        }
    }

    fn wait_asked(&self) {
        self.asked
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the account is looked up");
    }

    fn assert_unanswered(&self, what: &str) {
        assert!(
            !*self.answered.lock().unwrap(),
            "{what} waited for the lookup"
        );
    }

    fn end(&mut self) {
        self.end = None;
    }
}

/// `f` holds before the lookup ends.
fn during(slow: &Slow, what: &str, mut f: impl FnMut() -> bool) {
    while !f() {
        slow.assert_unanswered(what);
        std::thread::sleep(Duration::from_millis(10));
    }
    slow.assert_unanswered(what);
}

/// The client's CONNECTION_VALIDATION as `account` under `method`.
fn validation(method: &str, account: &str) -> Vec<u8> {
    use crate::proto::{WriteExt, encode_string_into};
    use crate::pvdata::encode::{encode_pv_field, encode_type_desc};
    let order = ByteOrder::Little;
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("user".into(), FieldDesc::Scalar(ScalarType::String))].into(),
    };
    let mut auth = PvStructure::new("");
    let user = PvField::Scalar(ScalarValue::String(account.into()));
    auth.fields.push(("user".into(), user));
    let mut p = Vec::new();
    p.put_u32(0x10000, order);
    p.put_u16(32_767, order);
    p.put_u16(0, order);
    encode_string_into(method, order, &mut p);
    encode_type_desc(&desc, order, &mut p);
    encode_pv_field(&PvField::Structure(auth), &desc, order, &mut p).unwrap();
    let mut out = Vec::new();
    let command = Command::ConnectionValidation.code();
    PvaHeader::application(false, order, command, p.len() as u32).write_into(&mut out);
    out.extend(p);
    out
}

/// `dut`, for everybody.
fn dut() -> SharedSource {
    let pv = SharedPV::new();
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    pv.open(desc, nt_scalar(1.0)).expect("open pv");
    pv.on_put(|_, _| Ok(()));
    let source = SharedSource::new();
    source.add("dut", pv);
    source
}

/// `dut`, for the group `op`.
fn dut_for_op() -> SharedSource {
    let acf = parse_acf(r#"UAG(ops) { "role/op" } ASG(DEFAULT) { RULE(1, WRITE) { UAG(ops) } }"#);
    let asg: AsgAslResolver = Arc::new(|_| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
    let source = dut();
    let gate = AccessGate::required(new_acf_cell(Some(acf.expect("acf"))), asg);
    source.set_access_gate(gate).expect("the first gate");
    source
}

/// CREATE_CHANNEL `dut` in one write behind `first`.
fn and_create(first: &[u8]) -> Vec<u8> {
    [first, &PvaCodec::new().build_create_channel(1, "dut")].concat()
}

fn whole_get(sid: u32) -> Vec<u8> {
    let codec = PvaCodec::new();
    let init = codec.build_get_init(sid, 1, &build_pv_request_value_only(false));
    [init, codec.build_get(sid, 1)].concat()
}

fn whole_put(sid: u32) -> Vec<u8> {
    let codec = PvaCodec::new();
    let init = codec.build_put_init(sid, 1, &build_pv_request_value_only(false));
    let value = [1, 0b10, 0, 0, 0, 0, 0, 0, 0, 0];
    [init, codec.build_put(sid, 1, &value)].concat()
}

/// Whether the `command` sent whole is carried out.
fn carried_out(stream: &mut TcpStream, command: Command) -> bool {
    loop {
        let (hdr, body) = next(stream, command);
        match op_reply(&hdr, &body) {
            (_, 1, 0x08, true) => {}
            (_, 1, _, ok) => return ok,
            other => panic!("{other:?}"),
        }
    }
}

fn a_slow_lookup_holds_up_its_own_connection_alone(driver: Driver) {
    let (_server, mut other) = (driver.serve)(Arc::new(dut()), isolated_config());
    let sid = create_channel(&mut other);
    let codec = PvaCodec::new();
    let req = build_pv_request_value_only(false);
    other
        .write_all(&codec.build_get_init(sid, 1, &req))
        .unwrap();
    next(&mut other, Command::Get);

    let mut slow = Slow::stage("slow-alone", || vec!["op"]);
    let addr = other.peer_addr().unwrap();
    let mut asking = connect(addr);
    asking.write_all(&validation("ca", "slow-alone")).unwrap();
    slow.wait_asked();

    other.write_all(&codec.build_get(sid, 1)).unwrap();
    let (hdr, body) = next(&mut other, Command::Get);
    assert_eq!(op_reply(&hdr, &body), (Command::Get.code(), 1, 0, true));
    slow.assert_unanswered("a GET on another connection");
    create_channel(&mut connect(addr));
    slow.assert_unanswered("a new connection");
    next(&mut asking, Command::ConnectionValidated);
    slow.assert_unanswered("the acceptance");
    slow.end();
}

/// The first operation, on a channel asked for together with the identity, is
/// judged by the roles of that identity; a lookup that fails gives none.
fn a_rule_by_group_is_obeyed_on_the_first_operation(driver: Driver) {
    type Case = (&'static str, fn() -> Vec<&'static str>, bool);
    let cases: [Case; 3] = [
        ("first-op", || vec!["users", "op"], true),
        ("first-other", || vec!["users"], false),
        ("first-failed", || panic!("the lookup fails"), false),
    ];
    for (account, roles, allowed) in cases {
        let (_server, mut stream) = (driver.serve)(Arc::new(dut_for_op()), isolated_config());
        let mut slow = Slow::stage(account, roles);
        stream
            .write_all(&and_create(&validation("ca", account)))
            .unwrap();
        slow.wait_asked();
        slow.end();
        let (hdr, body) = next(&mut stream, Command::CreateChannel);
        stream
            .write_all(&whole_get(u32_at(&hdr, &body, 4)))
            .unwrap();
        let read = carried_out(&mut stream, Command::Get);
        assert_eq!(read, allowed, "{account}");
    }
}

/// Gives a server that does not wait the time to carry out what `stream` sent.
fn others_are_served(stream: &TcpStream, slow: &Slow) {
    slow.wait_asked();
    let mut other = connect(stream.peer_addr().unwrap());
    other.write_all(&validation("ca", "bystander")).unwrap();
    create_channel(&mut other);
    slow.assert_unanswered("another client");
}

/// The client is told of its acceptance during the lookup; the put it sends at
/// once is judged by the roles found.
fn a_put_right_behind_the_acceptance_is_judged_by_group(driver: Driver) {
    type Case = (&'static str, fn() -> Vec<&'static str>, bool);
    let cases: [Case; 2] = [
        ("put-op", || vec!["op"], true),
        ("put-other", || vec!["users"], false),
    ];
    for (account, roles, allowed) in cases {
        let (_server, mut stream) = (driver.serve)(Arc::new(dut_for_op()), isolated_config());
        let sid = create_channel(&mut stream);
        let mut slow = Slow::stage(account, roles);
        stream.write_all(&validation("ca", account)).unwrap();
        next(&mut stream, Command::ConnectionValidated);
        slow.assert_unanswered("the acceptance");

        stream.write_all(&whole_put(sid)).unwrap();
        others_are_served(&stream, &slow);
        slow.end();
        let put = carried_out(&mut stream, Command::Put);
        assert_eq!(put, allowed, "{account}");
    }
}

/// So is one whose claim is refused, and it goes on with the identity it had
/// and the roles of that.
fn a_refusal_is_told_during_the_lookup(driver: Driver) {
    let (_server, mut stream) = (driver.serve)(Arc::new(dut_for_op()), isolated_config());
    let mut slow = Slow::stage("anonymous", || vec!["op"]);
    stream.write_all(&validation("bogus", "whoever")).unwrap();
    let (_, body) = next(&mut stream, Command::ConnectionValidated);
    assert_eq!(body, b"\x02\x20Client selects unadvertised auth\x00");
    slow.assert_unanswered("the refusal");

    stream.write_all(&and_create(&[])).unwrap();
    others_are_served(&stream, &slow);
    slow.end();
    let (hdr, body) = next(&mut stream, Command::CreateChannel);
    let sid = u32_at(&hdr, &body, 4);
    stream.write_all(&whole_put(sid)).unwrap();
    assert!(carried_out(&mut stream, Command::Put));
}

/// `dut`, for the group `op`, from the moment `auth_complete` was `told` of
/// roles.
struct FromTheHook {
    told: Arc<Mutex<Vec<PvString>>>,
}

impl FromTheHook {
    fn told(&self) -> bool {
        !self.told.lock().unwrap().is_empty()
    }
}

impl ChannelSource for FromTheHook {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec!["dut".into()]
    }
    fn claims(&self, _: &[u8], _: &SearchContext<'_>) -> bool {
        self.told()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        false
    }
    async fn has_pv_checked(&self, _: &[u8], ctx: ChannelContext) -> bool {
        self.told() && ctx.creds.roles.iter().any(|role| role == "op")
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        None
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err("read-only".into())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

/// What a client over a name server sends first comes behind the lookup and
/// the hook, and reaches the source with the roles.
fn a_search_and_a_create_right_behind_the_acceptance_come_after_the_hook(
    driver: Driver<FromTheHook>,
) {
    type Case = (&'static str, fn() -> Vec<&'static str>, bool);
    let cases: [Case; 2] = [
        ("search-op", || vec!["op"], true),
        ("search-other", || vec!["users"], false),
    ];
    for (account, roles, served) in cases {
        let told = Arc::new(Mutex::new(Vec::new()));
        let hears = told.clone();
        let config = PvaServerConfig {
            auth_complete: Some(Arc::new(move |_, cred: &ClientCredentials| {
                hears.lock().unwrap().clone_from(&cred.roles);
            })),
            ..isolated_config()
        };
        let (_server, mut stream) = (driver.serve)(Arc::new(FromTheHook { told }), config);
        let mut slow = Slow::stage(account, roles);
        stream.write_all(&validation("ca", account)).unwrap();
        next(&mut stream, Command::ConnectionValidated);
        slow.assert_unanswered("the acceptance");

        let search = PvaCodec::new().build_search(1, 1, "dut", [0; 4], 0, true);
        stream.write_all(&and_create(&search)).unwrap();
        others_are_served(&stream, &slow);
        slow.end();
        next(&mut stream, Command::SearchResponse);
        let (_, body) = next(&mut stream, Command::CreateChannel);
        assert_eq!(body[8] == 0xff, served, "{account}");
    }
}

fn a_stop_during_the_lookup_is_prompt(driver: Driver) {
    let (server, mut asking) = (driver.serve)(Arc::new(dut()), isolated_config());
    let slow = Slow::stage("slow-stop", Vec::new);
    asking.write_all(&validation("ca", "slow-stop")).unwrap();
    slow.wait_asked();
    assert_eq!((driver.live)(&server), 1);
    (driver.stop)(&server);
    during(&slow, "the stop", || (driver.live)(&server) == 0);
    drop(server);
    slow.assert_unanswered("the drop of the server");
}

fn a_peer_that_leaves_during_the_lookup_is_let_go(driver: Driver) {
    let (server, mut asking) = (driver.serve)(Arc::new(dut()), isolated_config());
    let slow = Slow::stage("slow-left", Vec::new);
    // Frames past the identity are read, not answered, meanwhile.
    asking
        .write_all(&and_create(&validation("ca", "slow-left")))
        .unwrap();
    slow.wait_asked();
    drop(asking);
    during(&slow, "the end of a connection whose peer left", || {
        (driver.live)(&server) == 0
    });
}

fn a_peer_silent_during_the_lookup_is_let_go(driver: Driver) {
    const IDLE: Duration = Duration::from_millis(500);
    let clock = Arc::new(ManualClock::default());
    let config = PvaServerConfig {
        idle_timeout: IDLE,
        liveness_clock: LivenessClock::Manual(clock.clone()),
        ..isolated_config()
    };
    let (server, mut asking) = (driver.serve)(Arc::new(dut()), config);
    let slow = Slow::stage("slow-silent", Vec::new);
    asking.write_all(&validation("ca", "slow-silent")).unwrap();
    slow.wait_asked();
    clock.wait_timed();
    clock.advance(IDLE);
    during(
        &slow,
        "the end of a connection whose peer is silent",
        || (driver.live)(&server) == 0,
    );
}

/// An identity kept through a re-authentication, one that is refused or an
/// anonymous one, keeps the roles it was given.
#[test]
fn an_identity_that_is_kept_keeps_its_roles() {
    let (_server, mut stream) =
        (reactor_on_one_worker().serve)(Arc::new(dut_for_op()), isolated_config());
    let roles = Mutex::new(vec!["op"]);
    let _staged = stage("kept", move || {
        let roles = std::mem::take(&mut *roles.lock().unwrap());
        roles.into_iter().map(Into::into).collect()
    });
    for (method, account, accepted) in [
        ("ca", "kept", true),
        ("unadvertised", "other", false),
        ("anonymous", "other", true),
    ] {
        stream.write_all(&validation(method, account)).unwrap();
        let (_, body) = next(&mut stream, Command::ConnectionValidated);
        assert_eq!(body[0] == 0xff, accepted, "{method}");
        let create = PvaCodec::new().build_create_channel(1, "dut");
        stream.write_all(&create).unwrap();
        let (hdr, body) = next(&mut stream, Command::CreateChannel);
        let sid = u32_at(&hdr, &body, 4);
        stream.write_all(&whole_get(sid)).unwrap();
        for subcmd in [0x08, 0] {
            let (hdr, body) = next(&mut stream, Command::Get);
            let read = (Command::Get.code(), 1, subcmd, true);
            assert_eq!(op_reply(&hdr, &body), read, "after {method}");
        }
        let destroy = PvaCodec::new().build_destroy_channel(sid, 1);
        stream.write_all(&destroy).unwrap();
        next(&mut stream, Command::DestroyChannel);
    }
}

/// The certificate's identity waits as the claimed one does, whether or not
/// the client sends a CONNECTION_VALIDATION before its first operation.
#[epics_macros_rs::epics_test]
async fn a_certificates_roles_are_there_on_the_first_operation() {
    use tokio::io::AsyncWriteExt;

    use crate::server_native::peers::PeerEntry;
    use crate::server_native::tcp::{Claims, ConnInit, handle_connection_io};

    for (first, account, held_until) in [
        (
            validation("x509", "ignored"),
            "cert-validated",
            Command::ConnectionValidated,
        ),
        (Vec::new(), "cert-direct", Command::ConnectionValidation),
    ] {
        let mut slow = Slow::stage(account, || vec!["op"]);
        let source: DynSource = Arc::new(dut_for_op());
        let init = ConnInit {
            peer_entry: PeerEntry::new(true),
            x509_identity: Some(crate::auth::X509Credentials {
                account: account.into(),
                authority: "test-ca".into(),
            }),
            channel_invalidator: ChannelInvalidator::new(),
            tx_limit: crate::server_native::accepted::TxLimit::without_socket(),
            writer_reactor: crate::test_reactor(),
            liveness_clock: LivenessClock::System,
            tcp_port: 1,
            claims: Arc::new(Claims::new(source.clone())),
        };
        let (client, server) = tokio::io::duplex(1 << 16);
        let (reader, writer) = tokio::io::split(server);
        let conn = crate::test_reactor().spawn(handle_connection_io(
            crate::test_reactor(),
            source,
            Box::new(reader),
            Box::new(writer),
            (Ipv4Addr::LOCALHOST, 1).into(),
            isolated_config(),
            init,
        ));
        let (mut from_server, mut to_server) = tokio::io::split(client);
        to_server.write_all(&and_create(&first)).await.unwrap();
        let mut rx = crate::frame_rx::FrameRx::new(crate::decode::PeerRole::Client, None);
        let mut end = Some(());
        let read = loop {
            let Some(frame) = rx.next_frame().unwrap() else {
                rx.read_from(&mut from_server)
                    .await
                    .unwrap()
                    .expect("the connection stays");
                continue;
            };
            if frame.header.command == held_until.code() && end.take().is_some() {
                slow.assert_unanswered("the server's part of the handshake");
                slow.end();
            }
            if frame.header.command == Command::CreateChannel.code() {
                let sid = u32_at(&frame.header, &frame.payload, 4);
                to_server.write_all(&whole_get(sid)).await.unwrap();
            }
            if frame.header.command == Command::Get.code() && !frame.header.flags.is_control() {
                match op_reply(&frame.header, &frame.payload) {
                    (_, 1, 0x08, true) => {}
                    (_, 1, _, ok) => break ok,
                    other => panic!("{account}: {other:?}"),
                }
            }
        };
        assert!(read, "{account}");
        drop((from_server, to_server));
        let _ = conn.await;
    }
}

/// pvxs asks a name server for a name about 10 ms and 200 ms after it was
/// accepted, and then not for 7 s. Runs in the interop profile only.
fn pvxput_over_a_name_server_gets_its_answer_behind_a_slow_lookup(driver: Driver) {
    use epics_base_rs::reference::{ReferenceTree, reference_path};

    let source = dut();
    let refusing = SharedPV::new();
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    refusing.open(desc, nt_scalar(1.0)).expect("open pv");
    refusing.on_put(|_, _| Err("not allowed by test policy".into()));
    source.add("refusing", refusing);
    let (_server, stream) = (driver.serve)(Arc::new(source), isolated_config());

    let user = epics_base_rs::runtime::env::user_name().expect("the test's own account");
    let _staged = stage(std::str::from_utf8(&user).unwrap(), || {
        // not-a-wait: how long the lookup takes is what is tested
        std::thread::sleep(Duration::from_millis(300));
        Vec::new()
    });
    let pvxput = reference_path(ReferenceTree::Pvxs, "bin/linux-x86_64/pvxput");
    let said = loop {
        let out = std::process::Command::new(&pvxput)
            .args(["-w", "3", "refusing", "42"])
            .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
            .env(
                "EPICS_PVA_NAME_SERVERS",
                stream.peer_addr().unwrap().to_string(),
            )
            .output()
            .expect("pvxput runs");
        let said = String::from_utf8_lossy(&out.stderr).into_owned();
        // Its UDP port was taken; it sent nothing.
        if !said.contains("Unable to bind random UDP") {
            break said;
        }
    };
    assert!(said.contains("not allowed by test policy"), "{said}");
}

macro_rules! on_every_driver {
    ($($case:ident: $blocking:ident $reactor:ident $tokio:ident;)*) => {$(
        #[test]
        fn $blocking() {
            $case(blocking());
        }

        #[test]
        fn $reactor() {
            $case(reactor_on_one_worker());
        }

        #[cfg(tokio_backend)]
        #[test]
        fn $tokio() {
            $case(tokio_on_one_worker());
        }
    )*};
}

on_every_driver! {
    a_slow_lookup_holds_up_its_own_connection_alone:
        a_slow_lookup_holds_up_its_own_connection_alone_on_the_blocking_driver
        a_slow_lookup_holds_up_its_own_connection_alone_on_the_reactor_driver
        a_slow_lookup_holds_up_its_own_connection_alone_on_the_tokio_driver;
    a_rule_by_group_is_obeyed_on_the_first_operation:
        a_rule_by_group_is_obeyed_on_the_first_operation_on_the_blocking_driver
        a_rule_by_group_is_obeyed_on_the_first_operation_on_the_reactor_driver
        a_rule_by_group_is_obeyed_on_the_first_operation_on_the_tokio_driver;
    a_put_right_behind_the_acceptance_is_judged_by_group:
        a_put_right_behind_the_acceptance_is_judged_by_group_on_the_blocking_driver
        a_put_right_behind_the_acceptance_is_judged_by_group_on_the_reactor_driver
        a_put_right_behind_the_acceptance_is_judged_by_group_on_the_tokio_driver;
    a_refusal_is_told_during_the_lookup:
        a_refusal_is_told_during_the_lookup_on_the_blocking_driver
        a_refusal_is_told_during_the_lookup_on_the_reactor_driver
        a_refusal_is_told_during_the_lookup_on_the_tokio_driver;
    a_search_and_a_create_right_behind_the_acceptance_come_after_the_hook:
        a_search_and_a_create_right_behind_the_acceptance_come_after_the_hook_on_the_blocking_driver
        a_search_and_a_create_right_behind_the_acceptance_come_after_the_hook_on_the_reactor_driver
        a_search_and_a_create_right_behind_the_acceptance_come_after_the_hook_on_the_tokio_driver;
    pvxput_over_a_name_server_gets_its_answer_behind_a_slow_lookup:
        pvxput_over_a_name_server_gets_its_answer_behind_a_slow_lookup_on_the_blocking_driver
        pvxput_over_a_name_server_gets_its_answer_behind_a_slow_lookup_on_the_reactor_driver
        pvxput_over_a_name_server_gets_its_answer_behind_a_slow_lookup_on_the_tokio_driver;
    a_stop_during_the_lookup_is_prompt:
        a_stop_during_the_lookup_is_prompt_on_the_blocking_driver
        a_stop_during_the_lookup_is_prompt_on_the_reactor_driver
        a_stop_during_the_lookup_is_prompt_on_the_tokio_driver;
    a_peer_that_leaves_during_the_lookup_is_let_go:
        a_peer_that_leaves_during_the_lookup_is_let_go_on_the_blocking_driver
        a_peer_that_leaves_during_the_lookup_is_let_go_on_the_reactor_driver
        a_peer_that_leaves_during_the_lookup_is_let_go_on_the_tokio_driver;
    a_peer_silent_during_the_lookup_is_let_go:
        a_peer_silent_during_the_lookup_is_let_go_on_the_blocking_driver
        a_peer_silent_during_the_lookup_is_let_go_on_the_reactor_driver
        a_peer_silent_during_the_lookup_is_let_go_on_the_tokio_driver;
}
