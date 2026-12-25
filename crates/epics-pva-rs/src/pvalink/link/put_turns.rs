//! The puts of several channels on one circuit, each put's task run when the
//! test says, on a server that answers what the test says.

use super::tests::new_link;
use super::*;

use std::collections::HashMap;
use std::io::{Read as _, Write as _};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::pin::Pin;
use std::task::{Context, Wake, Waker};
use tokio::sync::mpsc;

use crate::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use crate::pvalink::LinkDirection;
use fact_budget::FACT_BUDGET;

const ORDER: ByteOrder = ByteOrder::Little;
const A: usize = 0;
const B: usize = 1;

fn pv_name(pv: usize) -> String {
    format!("T{pv}")
}

/// A bound no test waits out: a request a place holds back is not read
/// within [`FACT_BUDGET`].
const NEVER: Duration = Duration::from_secs(24 * 3600);

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd)]
enum Step {
    Init,
    Get,
    Data,
    Destroy,
}

const STEPS: [Step; 3] = [Step::Init, Step::Get, Step::Data];

/// A request the server read.
#[derive(Debug, Clone, Copy)]
struct Request {
    circuit: usize,
    pv: usize,
    step: Step,
    ioid: u32,
    subcmd: u8,
}

struct Circuit {
    writes: TcpStream,
    /// The channel each live SID is of, and its CID.
    channels: HashMap<u32, (usize, u32)>,
    created: u32,
}

impl Circuit {
    fn write(&mut self, command: Command, payload: &[u8]) {
        let _ = self.writes.write_all(&app_frame(command, payload));
    }
}

fn app_frame(command: Command, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::new();
    PvaHeader::application(true, ORDER, command.code(), payload.len() as u32)
        .write_into(&mut frame);
    frame.extend_from_slice(payload);
    frame
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}

fn serve(
    mut reads: TcpStream,
    at: usize,
    circuits: &Mutex<Vec<Circuit>>,
    requests: &mpsc::UnboundedSender<Request>,
) -> std::io::Result<()> {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut login = Vec::new();
    login.put_u32(0x10000, ORDER);
    login.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut login);
    encode_string_into("anonymous", ORDER, &mut login);
    hello.extend(app_frame(Command::ConnectionValidation, &login));
    reads.write_all(&hello)?;
    loop {
        let mut header = [0; 8];
        reads.read_exact(&mut header)?;
        if header[2] & 1 != 0 {
            continue;
        }
        let mut p = vec![0; u32_at(&header, 4) as usize];
        reads.read_exact(&mut p)?;
        let mut circuits = circuits.lock();
        let circuit = &mut circuits[at];
        let request = |step, subcmd| {
            let (sid, ioid) = (u32_at(&p, 0), u32_at(&p, 4));
            let pv = circuit.channels.get(&sid).map(|c| c.0);
            let _ = requests.send(Request {
                circuit: at,
                pv: pv.unwrap_or(usize::MAX),
                step,
                ioid,
                subcmd,
            });
        };
        match Command::from_code(header[3]) {
            Some(Command::ConnectionValidation) => {
                circuit.write(Command::ConnectionValidated, &[0xFF]);
            }
            Some(Command::CreateChannel) => {
                let cid = u32_at(&p, 2);
                let name = std::str::from_utf8(&p[7..]).unwrap();
                let pv = name.strip_prefix('T').unwrap().parse().unwrap();
                circuit.created += 1;
                let sid = 100 + circuit.created;
                circuit.channels.insert(sid, (pv, cid));
                let mut created = Vec::new();
                created.put_u32(cid, ORDER);
                created.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut created);
                circuit.write(Command::CreateChannel, &created);
            }
            Some(Command::Put) if p[8] & 0x08 != 0 => request(Step::Init, p[8]),
            Some(Command::Put) if p[8] & 0x40 != 0 => request(Step::Get, p[8]),
            Some(Command::Put) => request(Step::Data, p[8]),
            Some(Command::DestroyRequest) => request(Step::Destroy, 0),
            _ => {}
        }
    }
}

/// `f`'s output, or a failure at [`FACT_BUDGET`].
#[track_caller]
fn within<F: Future>(what: &str, f: F) -> impl Future<Output = F::Output> {
    let at = std::panic::Location::caller();
    async move {
        (epics_base_rs::runtime::task::timeout(FACT_BUDGET, f).await)
            .unwrap_or_else(|_| panic!("{at}: no {what}"))
    }
}

struct Server {
    addr: SocketAddr,
    circuits: Arc<Mutex<Vec<Circuit>>>,
    requests: mpsc::UnboundedReceiver<Request>,
}

impl Server {
    fn start() -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let circuits = Arc::<Mutex<Vec<Circuit>>>::default();
        let (tx, requests) = mpsc::unbounded_channel();
        let served = circuits.clone();
        std::thread::spawn(move || {
            for (at, stream) in listener.incoming().enumerate() {
                let stream = stream.unwrap();
                served.lock().push(Circuit {
                    writes: stream.try_clone().unwrap(),
                    channels: HashMap::new(),
                    created: 0,
                });
                let (served, tx) = (served.clone(), tx.clone());
                std::thread::spawn(move || serve(stream, at, &served, &tx));
            }
        });
        Self {
            addr,
            circuits,
            requests,
        }
    }

    async fn read(&mut self) -> Request {
        within("request", self.requests.recv()).await.unwrap()
    }

    /// The next requests, which must be `expected`.
    #[track_caller]
    fn read_of<const N: usize>(
        &mut self,
        expected: [(usize, Step); N],
    ) -> impl Future<Output = [Request; N]> {
        let at = std::panic::Location::caller();
        async move {
            let mut read = Vec::new();
            let all = async {
                while read.len() < N {
                    read.extend(self.requests.recv().await);
                }
            };
            let _ = epics_base_rs::runtime::task::timeout(FACT_BUDGET, all).await;
            let got: Vec<_> = read.iter().map(|r| (r.pv, r.step)).collect();
            assert_eq!(got, expected, "{at}: the requests in the order read");
            read.try_into().unwrap()
        }
    }

    fn answer(&self, to: &Request) {
        let mut reply = Vec::new();
        Status::ok().write_into(ORDER, &mut reply);
        match to.step {
            Step::Init => {
                let intro = FieldDesc::Structure {
                    struct_id: "epics:nt/NTScalar:1.0".into(),
                    fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
                };
                crate::pvdata::encode::encode_type_desc(&intro, ORDER, &mut reply);
            }
            Step::Get => {
                reply.extend([1, 2]);
                reply.extend(1.0f64.to_le_bytes());
            }
            Step::Data => {}
            Step::Destroy => panic!("a DESTROY_REQUEST has no reply"),
        }
        self.reply(to, &reply);
    }

    fn refuse(&self, to: &Request) {
        let mut reply = Vec::new();
        Status::error("refused").write_into(ORDER, &mut reply);
        self.reply(to, &reply);
    }

    fn reply(&self, to: &Request, rest: &[u8]) {
        let mut reply = Vec::new();
        reply.put_u32(to.ioid, ORDER);
        reply.put_u8(to.subcmd);
        reply.extend_from_slice(rest);
        self.circuits.lock()[to.circuit].write(Command::Put, &reply);
    }

    fn lose(&self, circuit: usize) {
        let _ = (self.circuits.lock()[circuit].writes).shutdown(Shutdown::Both);
    }

    /// Ends channel `pv` on the first circuit.
    fn destroy(&self, pv: usize) {
        let circuit = &mut self.circuits.lock()[0];
        let (&sid, &(_, cid)) = (circuit.channels.iter())
            .find(|(_, channel)| channel.0 == pv)
            .unwrap();
        circuit.channels.remove(&sid);
        let mut destroy = Vec::new();
        destroy.put_u32(sid, ORDER);
        destroy.put_u32(cid, ORDER);
        circuit.write(Command::DestroyChannel, &destroy);
    }
}

struct Woken(watch::Sender<bool>);

impl Wake for Woken {
    fn wake(self: Arc<Self>) {
        self.0.send_replace(true);
    }
}

/// A put's task, run by [`Self::run`] alone.
struct Task {
    task: Pin<Box<dyn Future<Output = ()> + Send>>,
    woken: Arc<Woken>,
    /// The write's result.
    result: oneshot::Receiver<PvaResult<()>>,
}

impl Task {
    fn run(&mut self) {
        self.woken.0.send_replace(false);
        let waker = Waker::from(self.woken.clone());
        let _ = self.task.as_mut().poll(&mut Context::from_waker(&waker));
    }

    /// Until something woke the task since its last [`Self::run`].
    #[track_caller]
    fn woken(&self) -> impl Future<Output = ()> {
        let mut woken = self.woken.0.subscribe();
        let woken = within("wake", async move {
            woken.wait_for(|woken| *woken).await.map(drop)
        });
        async { woken.await.unwrap() }
    }

    /// Leaves the task to the reactor: the write's result.
    fn let_go(self) -> oneshot::Receiver<PvaResult<()>> {
        crate::test_reactor().spawn(self.task);
        self.result
    }
}

struct Bench {
    server: Server,
    client: PvaClient,
    links: Vec<PvaLink>,
}

/// `channels` up on one circuit of a client whose timeout is `bound`.
async fn up(channels: usize, bound: Duration) -> Bench {
    let server = Server::start();
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(bound)
        .build();
    let mut links = Vec::new();
    for pv in (0..channels).map(pv_name) {
        let channel = client.channel(&pv).await.unwrap();
        within("channel", channel.ensure_active()).await.unwrap();
        let config = PvaLinkConfig::defaults_for(&pv, LinkDirection::Out);
        links.push(PvaLink::for_test_with_client(config, client.clone()));
    }
    Bench {
        server,
        client,
        links,
    }
}

impl Bench {
    /// Starts a put on channel `pv`.
    fn start(&self, pv: usize) -> Task {
        let staged = StagedPut {
            value: QueuedPut::Str("5".into()),
            proc: ProcMode::Pp,
            block: true,
            retry: true,
        };
        let written = (self.links[pv])
            .hand_over(Writer::Link(new_link()), "", staged, false)
            .unwrap_or_else(|_| panic!("the channel is up"));
        let sending = written.sending.expect("no put of the channel is out");
        Task {
            task: Box::pin(put_task(&self.client, &pv_name(pv), sending)),
            woken: Arc::new(Woken(watch::Sender::new(false))),
            result: written.waited.expect("a block write is waited for"),
        }
    }

    /// Both puts started, A's first, and run up to A's place for `step`,
    /// which it has yet to use, and B's request for it, which waits behind.
    async fn waiting_at(&mut self, step: Step) -> (Task, Task) {
        let (mut a, mut b) = (self.start(A), self.start(B));
        for before in STEPS.into_iter().take_while(|s| *s < step) {
            b.run();
            a.run();
            for request in self.server.read_of([(A, before), (B, before)]).await {
                self.server.answer(&request);
            }
            a.woken().await;
            b.woken().await;
        }
        b.run();
        (a, b)
    }

    /// Reads and answers the requests of `pv`'s put from `step` on, up to its
    /// DESTROY_REQUEST.
    async fn finish(&mut self, pv: usize, step: Step) {
        for step in STEPS.into_iter().skip_while(|s| *s < step) {
            let [request] = self.server.read_of([(pv, step)]).await;
            self.server.answer(&request);
        }
        self.server.read_of([(pv, Step::Destroy)]).await;
    }

    /// [`Self::finish`] of each put from its step in `next`, in whatever order
    /// they reach the server: the circuits they were read on.
    async fn finish_each<const N: usize>(&mut self, mut next: [Option<Step>; N]) -> [usize; N] {
        let (mut ops, mut circuits) = ([None; N], [0; N]);
        while next != [None; N] {
            let request = self.server.read().await;
            let pv = request.pv;
            assert_eq!(Some(request.step), next[pv], "{}'s requests", pv_name(pv));
            let op = (request.ioid, request.circuit);
            assert_eq!(*ops[pv].get_or_insert(op), op);
            circuits[pv] = request.circuit;
            next[pv] = match request.step {
                Step::Init => Some(Step::Get),
                Step::Get => Some(Step::Data),
                Step::Data => Some(Step::Destroy),
                Step::Destroy => None,
            };
            if request.step != Step::Destroy {
                self.server.answer(&request);
            }
        }
        circuits
    }
}

async fn done(result: oneshot::Receiver<PvaResult<()>>) {
    within("result", result).await.unwrap().unwrap();
}

#[epics_macros_rs::epics_test]
async fn puts_of_two_channels_reach_the_server_in_the_order_they_started() {
    let mut bench = up(2, NEVER).await;
    let (mut a, mut b) = (bench.start(A), bench.start(B));
    for step in STEPS {
        b.run();
        a.run();
        for request in bench.server.read_of([(A, step), (B, step)]).await {
            bench.server.answer(&request);
        }
        a.woken().await;
        b.woken().await;
    }
    let (a, b) = (a.let_go(), b.let_go());
    done(a).await;
    done(b).await;
}

/// The put behind it is not failed by that wait, and it goes on itself once
/// its task runs.
#[epics_macros_rs::epics_test]
async fn a_task_that_stands_still_holds_other_puts_back_for_the_timeout() {
    for step in STEPS {
        let mut bench = up(2, Duration::from_millis(50)).await;
        let (a, b) = bench.waiting_at(step).await;
        let b = b.let_go();
        bench.finish(B, step).await;
        done(b).await;
        let a = a.let_go();
        bench.finish(A, step).await;
        done(a).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_that_goes_gives_its_place_back() {
    for step in STEPS {
        for panics in [false, true] {
            let mut bench = up(2, NEVER).await;
            let (a, b) = bench.waiting_at(step).await;
            let gone = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
                let _a = a;
                assert!(!panics, "the task's panic");
            }));
            assert_eq!(gone.is_err(), panics);
            if step != Step::Init {
                bench.server.read_of([(A, Step::Destroy)]).await;
            }
            let b = b.let_go();
            bench.finish(B, step).await;
            done(b).await;
        }
    }
}

/// The puts behind one that makes no request wait once for all together: in
/// turn, each for its own timeout, they would take longer than the test has.
#[epics_macros_rs::epics_test]
async fn a_put_that_makes_no_request_holds_a_thousand_others_once() {
    const HELD: std::ops::RangeInclusive<usize> = 1..=1000;
    let bound = Duration::from_millis(100);
    assert!(bound * 1000 > FACT_BUDGET);
    for (why, bound) in [
        ("stands still", bound),
        ("refused", NEVER),
        ("ended", NEVER),
    ] {
        let mut bench = up(1 + HELD.count(), bound).await;
        let mut a = bench.start(A);
        let held: Vec<_> = HELD.map(|pv| bench.start(pv)).collect();
        let mut results = Vec::new();
        for mut put in held.into_iter().rev() {
            put.run();
            results.push(put.let_go());
        }
        match why {
            "refused" => {
                a.run();
                let [refused] = bench.server.read_of([(A, Step::Init)]).await;
                bench.server.refuse(&refused);
            }
            "ended" => bench.server.destroy(A),
            _ => {}
        }
        let mut inits = Vec::new();
        for pv in HELD {
            let [init] = bench.server.read_of([(pv, Step::Init)]).await;
            inits.push(init);
        }
        inits.iter().for_each(|init| bench.server.answer(init));
        let mut next = [Some(Step::Get); 1001];
        next[A] = None;
        bench.finish_each(next).await;
        for result in results {
            done(result).await;
        }
    }
}

/// A's put waits for the reply to the forward before it on its own channel.
#[epics_macros_rs::epics_test]
async fn a_put_that_waits_for_a_reply_keeps_its_place() {
    let mut bench = up(2, NEVER).await;
    (bench.links[A].scan_forward(LinkSerial::new(), false).await).unwrap();
    for step in [Step::Init, Step::Get] {
        let [request] = bench.server.read_of([(A, step)]).await;
        bench.server.answer(&request);
    }
    let [forward] = bench.server.read_of([(A, Step::Data)]).await;
    let (mut a, mut b) = (bench.start(A), bench.start(B));
    a.run();
    b.run();
    bench.server.answer(&forward);
    bench.server.read_of([(A, Step::Destroy)]).await;
    a.woken().await;
    a.run();
    for init in bench
        .server
        .read_of([(A, Step::Init), (B, Step::Init)])
        .await
    {
        bench.server.answer(&init);
    }
    let (a, b) = (a.let_go(), b.let_go());
    bench.finish_each([Some(Step::Get); 2]).await;
    done(a).await;
    done(b).await;
}

/// B's own request goes out in its place, its end right behind it, though
/// nobody waits for either.
#[epics_macros_rs::epics_test]
async fn a_put_cancelled_while_its_request_waits_ends_behind_it() {
    for step in STEPS {
        let mut bench = up(2, NEVER).await;
        let (mut a, b) = bench.waiting_at(step).await;
        drop(b);
        a.run();
        let [request, ..] = bench
            .server
            .read_of([(A, step), (B, step), (B, Step::Destroy)])
            .await;
        bench.server.answer(&request);
        let a = a.let_go();
        match step {
            Step::Init => bench.finish(A, Step::Get).await,
            Step::Get => bench.finish(A, Step::Data).await,
            _ => drop(bench.server.read_of([(A, Step::Destroy)]).await),
        }
        done(a).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_cancelled_while_its_request_waits_goes_out_at_the_timeout() {
    for step in STEPS {
        let mut bench = up(2, Duration::from_millis(50)).await;
        let (a, b) = bench.waiting_at(step).await;
        drop(b);
        bench.server.read_of([(B, step), (B, Step::Destroy)]).await;
        let a = a.let_go();
        bench.finish(A, step).await;
        done(a).await;
    }
}

/// A's task does not run: the reply that refused it left it no place.
#[epics_macros_rs::epics_test]
async fn a_put_the_server_refuses_holds_no_other_back() {
    for step in STEPS {
        let mut bench = up(2, NEVER).await;
        let (mut a, b) = bench.waiting_at(step).await;
        a.run();
        let [refused, request] = bench.server.read_of([(A, step), (B, step)]).await;
        bench.server.refuse(&refused);
        bench.server.answer(&request);
        let b = b.let_go();
        match step {
            Step::Init => bench.finish(B, Step::Get).await,
            Step::Get => bench.finish(B, Step::Data).await,
            _ => drop(bench.server.read_of([(B, Step::Destroy)]).await),
        }
        done(b).await;
        let a = a.let_go();
        bench.server.read_of([(A, Step::Destroy)]).await;
        let failed = within("result", a).await.unwrap();
        assert!(
            matches!(failed, Err(PvaError::RemoteError(_))),
            "{failed:?}"
        );
    }
}

/// Each put begins again on the new circuit, where nothing made for the old
/// one goes out.
#[epics_macros_rs::epics_test]
async fn a_lost_circuit_takes_its_places_and_what_waits_behind_them() {
    let lost_at = |step| async move {
        let mut bench = up(2, NEVER).await;
        let (a, b) = bench.waiting_at(step).await;
        bench.server.lose(0);
        b.woken().await;
        let (b, a) = (b.let_go(), a.let_go());
        assert_eq!(
            bench.finish_each([Some(Step::Init); 2]).await,
            [1, 1],
            "the circuits"
        );
        done(a).await;
        done(b).await;
    };
    tokio::join!(lost_at(Step::Init), lost_at(Step::Get), lost_at(Step::Data));
}

#[epics_macros_rs::epics_test]
async fn a_channel_the_server_ends_takes_its_place_and_no_other() {
    for step in STEPS {
        let mut bench = up(2, NEVER).await;
        let (a, b) = bench.waiting_at(step).await;
        bench.server.destroy(A);
        let b = b.let_go();
        bench.finish(B, step).await;
        done(b).await;
        let a = a.let_go();
        bench.finish(A, Step::Init).await;
        done(a).await;
    }
}

/// What B's put made for the SID that ended is not sent.
#[epics_macros_rs::epics_test]
async fn a_channel_the_server_ends_takes_the_request_that_waits() {
    for step in STEPS {
        let mut bench = up(2, NEVER).await;
        let (a, b) = bench.waiting_at(step).await;
        bench.server.destroy(B);
        b.woken().await;
        let a = a.let_go();
        bench.finish(A, step).await;
        done(a).await;
        let b = b.let_go();
        bench.finish(B, Step::Init).await;
        done(b).await;
    }
}
