//! The puts of several channels on one circuit, each put's task run when the
//! test says, on a server that answers what the test says.

use super::tests::new_link;
use super::*;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::database::{LinkHolder, LinkPutOp, LinkRef, LinkSet};
use epics_base_rs::types::EpicsValue;

use std::collections::HashMap;
use std::io::{Read as _, Write as _};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream};
use std::pin::Pin;
use std::task::{Context, Poll, Wake, Waker};
use std::time::Instant;

use crate::client_native::ops_v2::REQUESTS_MADE;
use crate::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use crate::pvalink::{LinkDirection, PvaLinkResolver};
use crate::pvdata::encode::encode_type_desc;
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
    /// The client's login, of no channel.
    Login,
    Create,
    Init,
    Get,
    Data,
    Destroy,
}

const STEPS: [Step; 3] = [Step::Init, Step::Get, Step::Data];
const NO_PV: usize = usize::MAX;

/// A request the server read.
#[derive(Debug, Clone, Copy)]
struct Request {
    circuit: usize,
    pv: usize,
    step: Step,
    /// The CID of a CREATE_CHANNEL.
    ioid: u32,
    subcmd: u8,
    /// An INIT asks for the target to be processed.
    processes: bool,
    /// The fields of a DATA, as bits, and the values of them.
    fields: u8,
    values: [f64; 3],
    /// The first of them in an NTEnum.
    index: i32,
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

    /// Accepts a login or a CREATE_CHANNEL.
    fn open(&mut self, to: &Request) {
        if to.step == Step::Login {
            return self.write(Command::ConnectionValidated, &[0xFF]);
        }
        let (&sid, _) = (self.channels.iter())
            .find(|(_, (_, cid))| *cid == to.ioid)
            .unwrap();
        self.created(to, sid, Status::ok());
    }

    fn created(&mut self, to: &Request, sid: u32, status: Status) {
        let mut created = Vec::new();
        created.put_u32(to.ioid, ORDER);
        created.put_u32(sid, ORDER);
        status.write_into(ORDER, &mut created);
        self.write(Command::CreateChannel, &created);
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
    held: bool,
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
                processes: step == Step::Init && p.windows(5).any(|w| w == b"\x04true"),
                fields: if step == Step::Data { p[10] } else { 0 },
                values: std::array::from_fn(|at| {
                    let value = p.get(11 + 8 * at..19 + 8 * at);
                    let value = value.filter(|_| step == Step::Data);
                    value.map_or(0.0, |v| f64::from_le_bytes(v.try_into().unwrap()))
                }),
                index: (p.get(11..15).filter(|_| step == Step::Data))
                    .map_or(0, |v| i32::from_le_bytes(v.try_into().unwrap())),
            });
        };
        let opening = |pv, step, ioid| Request {
            circuit: at,
            pv,
            step,
            ioid,
            subcmd: 0,
            processes: false,
            fields: 0,
            values: [0.0; 3],
            index: 0,
        };
        let answered = match Command::from_code(header[3]) {
            Some(Command::ConnectionValidation) => opening(NO_PV, Step::Login, 0),
            Some(Command::CreateChannel) => {
                let cid = u32_at(&p, 2);
                let name = std::str::from_utf8(&p[7..]).unwrap();
                let pv = name.strip_prefix('T').unwrap().parse().unwrap();
                circuit.created += 1;
                let sid = 100 + circuit.created;
                circuit.channels.insert(sid, (pv, cid));
                opening(pv, Step::Create, cid)
            }
            other => {
                match other {
                    Some(Command::Put) if p[8] & 0x08 != 0 => request(Step::Init, p[8]),
                    Some(Command::Put) if p[8] & 0x40 != 0 => request(Step::Get, p[8]),
                    Some(Command::Put) => request(Step::Data, p[8]),
                    Some(Command::DestroyRequest) => request(Step::Destroy, 0),
                    _ => {}
                }
                continue;
            }
        };
        if held {
            let _ = requests.send(answered);
        } else {
            circuit.open(&answered);
        }
    }
}

fn nt(id: &str, fields: Vec<(String, FieldDesc)>) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: id.into(),
        fields: fields.into(),
    }
}

const TURNED: [&str; 3] = ["c", "value", "b"];

fn bytes(values: &[f64]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

/// A target whose `fields` are doubles.
fn doubles(fields: &[&str]) -> FieldDesc {
    let double = |name: &&str| ((*name).into(), FieldDesc::Scalar(ScalarType::Double));
    nt("epics:nt/NTScalar:1.0", fields.iter().map(double).collect())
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
    /// A `held` one tells of each login and CREATE_CHANNEL and leaves the
    /// answer to the test.
    fn start(held: bool) -> Self {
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
                std::thread::spawn(move || serve(stream, at, &served, held, &tx));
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

    /// The next request that ends no op.
    async fn read_live(&mut self) -> Request {
        loop {
            let request = self.read().await;
            if request.step != Step::Destroy {
                return request;
            }
        }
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

    /// A readback has 1.0 for the value.
    fn answer(&self, to: &Request) {
        match to.step {
            Step::Login | Step::Create => self.circuits.lock()[to.circuit].open(to),
            _ => self.answer_with(to, 1.0),
        }
    }

    fn answer_with(&self, to: &Request, value: f64) {
        let mut reply = Vec::new();
        Status::ok().write_into(ORDER, &mut reply);
        match to.step {
            Step::Init => encode_type_desc(&doubles(&["value", "b", "c"]), ORDER, &mut reply),
            Step::Get => {
                reply.extend([1, 2]);
                reply.extend(value.to_le_bytes());
            }
            Step::Data => {}
            other => panic!("no {other:?} is answered here"),
        }
        self.reply(to, &reply);
    }

    /// [`Self::answer`] of a target of type `intro`, whose leaves in `marks`
    /// have the bytes `values`.
    fn answer_as(&self, to: &Request, intro: &FieldDesc, marks: u8, values: &[u8]) {
        let mut reply = Vec::new();
        Status::ok().write_into(ORDER, &mut reply);
        if to.step == Step::Init {
            encode_type_desc(intro, ORDER, &mut reply);
        } else {
            reply.extend([1, marks]);
            reply.extend(values);
        }
        self.reply(to, &reply);
    }

    /// [`Self::answer`] of a target whose fields, in the order c, value, b,
    /// have `values`.
    fn answer_turned(&self, to: &Request, values: [f64; 3]) {
        self.answer_as(to, &doubles(&TURNED), 0b1110, &bytes(&values));
    }

    fn refuse(&self, to: &Request) {
        if to.step == Step::Create {
            let circuit = &mut self.circuits.lock()[to.circuit];
            circuit.channels.retain(|_, (_, cid)| *cid != to.ioid);
            return circuit.created(to, u32::MAX, Status::error("refused"));
        }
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

/// A put's task, run by [`Self::poll`] alone.
struct Task {
    task: Pin<Box<dyn Future<Output = ()> + Send>>,
    woken: Arc<Woken>,
    /// The write's result, if it asked for it.
    result: oneshot::Receiver<Told>,
}

impl Task {
    /// Runs the task once it is woken, as a runtime does: one run without a wake
    /// may take a reply whose own wake is still to come, and that wake would
    /// pass for the next reply's.
    #[track_caller]
    fn poll(&mut self) -> impl Future<Output = Poll<()>> {
        let woken = self.woken();
        async {
            woken.await;
            self.woken.0.send_replace(false);
            let waker = Waker::from(self.woken.clone());
            self.task.as_mut().poll(&mut Context::from_waker(&waker))
        }
    }

    #[track_caller]
    fn run(&mut self) -> impl Future<Output = ()> {
        let polled = self.poll();
        async {
            let _ = polled.await;
        }
    }

    /// For a put that another may have replaced, which has then woken it.
    async fn run_if_woken(&mut self) {
        if *self.woken.0.borrow() {
            self.run().await;
        }
    }

    /// Runs the task at each wake until it has made its next request: its
    /// timer and the channel's other puts wake it as well as the reply.
    async fn ask(&mut self) {
        loop {
            let made = REQUESTS_MADE.get();
            let polled = self.poll().await;
            if REQUESTS_MADE.get() > made {
                return;
            }
            assert!(polled.is_pending(), "over, no request made");
        }
    }

    /// Runs the task at each wake until it is over: one that waits for its
    /// DATA's reply is woken by the channel's other puts as well.
    async fn over(&mut self) {
        while self.poll().await.is_pending() {}
    }

    /// Until something woke the task since its last [`Self::poll`].
    #[track_caller]
    fn woken(&self) -> impl Future<Output = ()> + use<> {
        let mut woken = self.woken.0.subscribe();
        let woken = within("wake", async move {
            woken.wait_for(|woken| *woken).await.map(drop)
        });
        async { woken.await.unwrap() }
    }

    /// Leaves the task to the reactor: the write's result.
    fn let_go(self) -> oneshot::Receiver<Told> {
        crate::test_reactor().spawn(self.task);
        self.result
    }
}

struct Bench {
    server: Server,
    client: PvaClient,
    links: Vec<PvaLink>,
    /// Held as each link's monitor holds its own: the client sweeps a channel
    /// that nobody has used for 10 to 20 s from its cache.
    _channels: Vec<Arc<crate::client_native::channel::Channel>>,
}

/// `channels` up on one circuit of a client whose timeout is `bound`.
async fn up(channels: usize, bound: Duration) -> Bench {
    let bench = on(Server::start(false), channels, bound).await;
    for pv in 0..channels {
        within("channel", bench.channel(pv).await.ensure_active())
            .await
            .unwrap();
    }
    bench
}

/// `channels` of a client that has yet to ask for its server, which is held.
async fn away(channels: usize, bound: Duration) -> Bench {
    let bench = on(Server::start(true), channels, bound).await;
    for (pv, link) in bench.links.iter().enumerate() {
        link.channel.down(&pv_name(pv));
    }
    bench
}

async fn on(server: Server, channels: usize, bound: Duration) -> Bench {
    let client = PvaClient::builder().server_addr(server.addr);
    of(server, client.timeout(bound).build(), channels).await
}

/// `channels` of a client that searches at `nobody`, for the test to answer.
async fn searching(nobody: &std::net::UdpSocket, bound: Duration, channels: usize) -> Bench {
    let client = PvaClient::builder()
        .auto_addr_list(false)
        .addr_list(vec![nobody.local_addr().unwrap().into()]);
    let client = client.timeout(bound).build();
    of(Server::start(true), client, channels).await
}

async fn of(server: Server, client: PvaClient, channels: usize) -> Bench {
    let (mut links, mut held) = (Vec::new(), Vec::new());
    for pv in (0..channels).map(pv_name) {
        held.push(client.channel(&pv).await.unwrap());
        let config = PvaLinkConfig::defaults_for(&pv, LinkDirection::Out);
        links.push(PvaLink::for_test_with_client(config, client.clone()));
    }
    Bench {
        server,
        client,
        links,
        _channels: held,
    }
}

/// Waits for `holds`, which the client's own tasks bring about.
#[track_caller]
fn until(what: &str, holds: impl Fn() -> bool) -> impl Future<Output = ()> {
    within(what, async move {
        while !holds() {
            epics_base_rs::runtime::task::sleep_background(Duration::from_millis(1)).await;
        }
    })
}

fn staged(value: QueuedPut, proc: ProcMode, block: bool) -> StagedPut {
    StagedPut {
        value,
        proc,
        block,
        retry: true,
    }
}

fn five(proc: ProcMode, block: bool) -> StagedPut {
    staged(QueuedPut::Str("5".into()), proc, block)
}

fn valued(value: u32, proc: ProcMode) -> StagedPut {
    StagedPut {
        value: QueuedPut::Str(value.to_string()),
        ..five(proc, false)
    }
}

fn forward() -> StagedPut {
    staged(QueuedPut::Forward, ProcMode::Pp, false)
}

impl Bench {
    async fn channel(&self, pv: usize) -> Arc<crate::client_native::channel::Channel> {
        self.client.channel(&pv_name(pv)).await.unwrap()
    }

    /// Has `pv` ask for its server, as its monitor does.
    async fn connect(&self, pv: usize) -> Arc<crate::client_native::channel::Channel> {
        let channel = self.channel(pv).await;
        let connects = channel.clone();
        crate::test_reactor().spawn(async move { connects.ensure_active().await.map(drop) });
        channel
    }

    /// Has `pvs` find their server in that order. None makes its
    /// CREATE_CHANNEL before the login is answered.
    async fn find(&self, pvs: impl IntoIterator<Item = usize>) {
        for pv in pvs {
            let channel = self.connect(pv).await;
            until("server found", || channel.is_to_create()).await;
        }
    }

    /// Answers `pv`'s search with the server, once it searches.
    async fn found(&self, pv: usize) {
        let channel = self.channel(pv).await;
        let hit = crate::client_native::search_engine::SearchHit {
            server: self.server.addr,
            guid: [7; 12],
            proto: "tcp".into(),
            peer_version: 2,
        };
        until("search", || channel.answer_search(&hit)).await;
    }

    /// The channels A and B, which were away.
    async fn comes_up(&mut self) {
        self.find([B, A]).await;
        self.log_in().await;
        self.answer_each(Step::Create, &[A, B]).await;
        for pv in [A, B] {
            let channel = self.channel(pv).await;
            until("channel", || channel.is_active()).await;
        }
    }

    async fn log_in(&mut self) {
        let [login] = self.server.read_of([(NO_PV, Step::Login)]).await;
        self.server.answer(&login);
    }

    /// Reads the `step` of each of `pvs`, in that order, and answers it.
    async fn answer_each(&mut self, step: Step, pvs: &[usize]) {
        let mut read = Vec::new();
        while read.len() < pvs.len() {
            read.push(self.server.read().await);
        }
        let got: Vec<_> = read.iter().map(|r| (r.pv, r.step)).collect();
        let expected: Vec<_> = pvs.iter().map(|&pv| (pv, step)).collect();
        assert_eq!(got, expected, "the requests in the order read");
        read.iter().for_each(|request| self.server.answer(request));
    }

    /// [`Self::answer_each`] where a DATA may end the op of the one it
    /// replaces.
    async fn answer_all(&mut self, step: Step, pvs: &[usize]) {
        let mut read = Vec::new();
        while read.len() < pvs.len() {
            let request = self.server.read().await;
            read.extend((request.step != Step::Destroy).then_some(request));
        }
        let got: Vec<_> = read.iter().map(|r| (r.pv, r.step)).collect();
        let expected: Vec<_> = pvs.iter().map(|&pv| (pv, step)).collect();
        assert_eq!(got, expected, "the requests in the order read");
        read.iter().for_each(|request| self.server.answer(request));
    }

    /// Starts a put on channel `pv` that waits for its result.
    fn start(&self, pv: usize) -> Task {
        self.start_with(pv, "", five(ProcMode::Pp, true))
    }

    fn start_with(&self, pv: usize, field: &str, staged: StagedPut) -> Task {
        let link = Writer::Link(new_link());
        self.hand_over(pv, link, field, staged, false).unwrap()
    }

    /// Starts one put of two `fields` of channel `pv`, each written by its
    /// link.
    fn start_of(&self, pv: usize, fields: [(LinkRef<'static>, &str); 2]) -> Task {
        self.start_of_so(pv, fields, || five(ProcMode::Pp, false))
    }

    /// [`Self::start_of`] of what `staged` gives. The second alone waits.
    fn start_of_so(
        &self,
        pv: usize,
        fields: [(LinkRef<'static>, &str); 2],
        staged: impl Fn() -> StagedPut,
    ) -> Task {
        let [_, put] = [(0, true), (1, false)].map(|(at, defer)| {
            let (link, field) = fields[at];
            self.hand_over(pv, Writer::Link(link), field, staged(), defer)
        });
        put.unwrap()
    }

    fn hand_over(
        &self,
        pv: usize,
        link: Writer<'_>,
        field: &str,
        staged: StagedPut,
        defer: bool,
    ) -> Option<Task> {
        let written = (self.links[pv].hand_over(link, field, staged, defer))
            .unwrap_or_else(|_| panic!("the channel is up"));
        Some(Task {
            result: written.waited.unwrap_or_else(|| oneshot::channel().1),
            ..self.task(pv, written.sending.one_put()?)
        })
    }

    fn task(&self, pv: usize, sending: Sending) -> Task {
        Task {
            task: Box::pin(put_task(&self.client, &pv_name(pv), sending)),
            woken: Arc::new(Woken(watch::Sender::new(true))),
            result: oneshot::channel().1,
        }
    }

    /// Those of `links`' `writes`.
    fn write(&self, links: &[LinkRef<'_>], writes: &[Written], retry: bool) -> Vec<Task> {
        let write = |&(link, pv, staged): &Written| {
            let staged = StagedPut { retry, ..staged() };
            self.tasks(pv, |to| {
                let written = to.hand_over(Writer::Link(links[link]), "", staged, false);
                written.expect("the write is taken").sending
            })
        };
        writes.iter().flat_map(write).collect()
    }

    /// Those `starts` has the link of `pv` start.
    fn tasks(&self, pv: usize, starts: impl FnOnce(&PvaLink) -> Sendings) -> Vec<Task> {
        let sendings = starts(&self.links[pv]).into_iter().flatten();
        sendings.map(|sending| self.task(pv, sending)).collect()
    }

    /// Runs the tasks of `puts`, the last first, for their `step`, read in
    /// their order and answered.
    async fn step<const N: usize>(&mut self, step: Step, mut puts: [(usize, &mut Task); N]) {
        for (_, put) in puts.iter_mut().rev() {
            put.ask().await;
        }
        let expected: [_; N] = std::array::from_fn(|at| (puts[at].0, step));
        for request in self.server.read_of(expected).await {
            self.server.answer(&request);
        }
    }

    /// Both puts started, A's first, and run up to A's place for `step`,
    /// which it has yet to use, and B's request for it, which waits behind.
    /// None waits before that: the bench's bound may be over by then.
    async fn waiting_at(&mut self, step: Step) -> (Task, Task) {
        let (mut a, mut b) = (self.start(A), self.start(B));
        for before in STEPS.into_iter().take_while(|s| *s < step) {
            self.step(before, [(A, &mut a)]).await;
            self.step(before, [(B, &mut b)]).await;
        }
        b.ask().await;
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
                opening => panic!("{opening:?} is no step of a put"),
            };
            if request.step != Step::Destroy {
                self.server.answer(&request);
            }
        }
        circuits
    }
}

async fn done(result: oneshot::Receiver<Told>) {
    within("result", result).await.unwrap().0.unwrap();
}

#[epics_macros_rs::epics_test]
async fn puts_of_two_channels_reach_the_server_in_the_order_they_started() {
    let mut bench = up(2, NEVER).await;
    let (mut a, mut b) = (bench.start(A), bench.start(B));
    for step in STEPS {
        bench.step(step, [(A, &mut a), (B, &mut b)]).await;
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
        let mut held: Vec<_> = HELD.map(|pv| bench.start(pv)).collect();
        if bound == NEVER {
            // Else one made after the bound goes out behind those that waited.
            held.reverse();
        }
        let mut results = Vec::new();
        for mut put in held {
            put.run().await;
            results.push(put.let_go());
        }
        match why {
            "refused" => {
                a.ask().await;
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

/// Nor does it end with the next one, which does not replace it.
#[epics_macros_rs::epics_test]
async fn an_unanswered_put_holds_no_other_back() {
    for (first, (field, next)) in [
        (forward(), ("", five(ProcMode::Pp, false))),
        (forward(), ("", five(ProcMode::Npp, false))),
        (five(ProcMode::Pp, true), ("b", five(ProcMode::Pp, true))),
    ] {
        let case = format!("{first:?}, then {next:?} to {field:?}");
        let mut bench = up(2, NEVER).await;
        let mut first = bench.start_with(A, "", first);
        for step in [Step::Init, Step::Get] {
            bench.step(step, [(A, &mut first)]).await;
        }
        first.let_go();
        let [unanswered] = bench.server.read_of([(A, Step::Data)]).await;
        let (mut a, mut b) = (bench.start_with(A, field, next), bench.start(B));
        for step in [Step::Init, Step::Get] {
            bench.step(step, [(A, &mut a), (B, &mut b)]).await;
        }
        b.ask().await;
        a.ask().await;
        let datas = [(A, Step::Data), (B, Step::Data)];
        let [data, _] = bench.server.read_of(datas).await;
        a.let_go();
        for data in [data, unanswered] {
            bench.server.answer(&data);
            let [end] = bench.server.read_of([(A, Step::Destroy)]).await;
            assert_eq!(end.ioid, data.ioid, "{case}");
        }
    }
}

/// `value` was in the first put too, whose `b` the next one does not write.
#[epics_macros_rs::epics_test]
async fn a_put_that_replaces_another_in_part_goes_out_whole_beside_it() {
    let mut bench = up(2, NEVER).await;
    let link = new_link();
    let mut first = bench.start_of(A, [(link, ""), (new_link(), "b")]);
    for step in [Step::Init, Step::Get] {
        bench.step(step, [(A, &mut first)]).await;
    }
    first.ask().await;
    bench.server.read_of([(A, Step::Data)]).await;
    let mut a = bench.start_of(A, [(link, ""), (new_link(), "c")]);
    let mut b = bench.start(B);
    for step in [Step::Init, Step::Get] {
        bench.step(step, [(A, &mut a), (B, &mut b)]).await;
    }
    b.ask().await;
    a.ask().await;
    let datas = [(A, Step::Data), (B, Step::Data)];
    let [data, _] = bench.server.read_of(datas).await;
    assert_eq!(data.fields, 0b1010, "value and c");
}

/// The channel still waits for a reply, so the put stays when its link goes.
#[epics_macros_rs::epics_test]
async fn a_put_left_with_nothing_to_send_gives_its_place_back() {
    let mut bench = up(2, NEVER).await;
    let mut waited = bench.start(A);
    for step in [Step::Init, Step::Get] {
        bench.step(step, [(A, &mut waited)]).await;
    }
    waited.ask().await;
    bench.server.read_of([(A, Step::Data)]).await;
    let link = new_link();
    let mut left = bench
        .hand_over(A, Writer::Link(link), "b", five(ProcMode::Pp, false), false)
        .unwrap();
    bench.links[A].detach(link.serial(), &crate::test_reactor());
    left.run().await;
    let b = bench.start(B).let_go();
    let circuits = bench.finish_each([None, Some(Step::Init)]).await;
    assert_eq!(circuits, [0, 0], "held back until its circuit was given up");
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
        a.ask().await;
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
        a.ask().await;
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
        let (failed, _) = within("result", a).await.unwrap();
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
        let (server, _) = bench.channel(B).await.try_get_active().unwrap();
        let places = server.places();
        bench.server.destroy(B);
        // A wake may be a late one of the reply before.
        until("end", || server.places() < places).await;
        let a = a.let_go();
        bench.finish(A, step).await;
        done(a).await;
        let b = b.let_go();
        bench.finish(B, Step::Init).await;
        done(b).await;
    }
}

/// The put of a link that wrote `staged` to channel A, its DATA sent, and that
/// DATA.
async fn sent(bench: &mut Bench, staged: StagedPut) -> (Task, Request) {
    let put = bench.start_with(A, "", staged);
    run_to_data(bench, put).await
}

/// [`sent`] of [`six`] to `field`.
async fn sent_to(bench: &mut Bench, field: &str) -> (Task, Request) {
    let put = bench.start_with(A, field, six());
    run_to_data(bench, put).await
}

async fn run_to_data(bench: &mut Bench, mut put: Task) -> (Task, Request) {
    for step in [Step::Init, Step::Get] {
        bench.step(step, [(A, &mut put)]).await;
    }
    put.ask().await;
    let [data] = bench.server.read_of([(A, Step::Data)]).await;
    (put, data)
}

/// Answers `data`, whose put another may have replaced.
async fn answered(bench: &mut Bench, (mut put, data): (Task, Request)) {
    put.run_if_woken().await;
    bench.server.answer(&data);
    put.over().await;
    bench.server.read_of([(A, Step::Destroy)]).await;
}

/// A readback the target gave after it answered the value is as new, whatever
/// the target made of the value; one that has the value is as new too.
#[epics_macros_rs::epics_test]
async fn a_forward_with_a_readback_as_new_as_the_value_before_it_asks_once() {
    for (value, before_its_get, readback) in [
        ("5", true, 5.0),
        ("5", true, 4.0),
        ("5", false, 5.0),
        ("nan", false, f64::NAN),
    ] {
        let mut bench = up(1, NEVER).await;
        let value = staged(QueuedPut::Str(value.into()), ProcMode::Npp, false);
        let value = sent(&mut bench, value).await;
        let mut a = bench.start_with(A, "", forward());
        bench.step(Step::Init, [(A, &mut a)]).await;
        if before_its_get {
            answered(&mut bench, value).await;
            a.ask().await;
            let [get] = bench.server.read_of([(A, Step::Get)]).await;
            bench.server.answer_with(&get, readback);
        } else {
            a.ask().await;
            let [get] = bench.server.read_of([(A, Step::Get)]).await;
            answered(&mut bench, value).await;
            bench.server.answer_with(&get, readback);
        }
        a.let_go();
        bench.finish(A, Step::Data).await;
    }
}

/// A target that alters what is written to it differs from it on every pass.
#[epics_macros_rs::epics_test]
async fn a_forward_to_a_target_that_alters_each_value_asks_once_a_pass() {
    let mut bench = up(1, NEVER).await;
    for value in ["6", "7", "8"] {
        let value = staged(QueuedPut::Str(value.into()), ProcMode::Npp, false);
        let value = sent(&mut bench, value).await;
        let mut a = bench.start_with(A, "", forward());
        bench.step(Step::Init, [(A, &mut a)]).await;
        answered(&mut bench, value).await;
        a.ask().await;
        let [get] = bench.server.read_of([(A, Step::Get)]).await;
        bench.server.answer_with(&get, 5.0);
        a.let_go();
        bench.finish(A, Step::Data).await;
    }
}

/// A readback that differs from a value answered since it was asked for by a
/// newer one of ours is as new, be that answered before, since or not yet.
#[epics_macros_rs::epics_test]
async fn a_forward_with_a_readback_of_a_newer_write_asks_once() {
    let cases: [(&[usize], &[usize]); 3] = [(&[1], &[0]), (&[], &[0, 1]), (&[], &[0])];
    for (before_its_get, since) in cases {
        let mut bench = up(1, NEVER).await;
        let older = sent(&mut bench, five(ProcMode::Pp, false)).await;
        let newer = staged(QueuedPut::Str("6".into()), ProcMode::Npp, false);
        let mut values = [Some(older), Some(sent(&mut bench, newer).await)];
        let mut a = bench.start_with(A, "", forward());
        bench.step(Step::Init, [(A, &mut a)]).await;
        for &at in before_its_get {
            answered(&mut bench, values[at].take().unwrap()).await;
        }
        a.ask().await;
        let [get] = bench.server.read_of([(A, Step::Get)]).await;
        for &at in since {
            answered(&mut bench, values[at].take().unwrap()).await;
        }
        bench.server.answer_with(&get, 6.0);
        a.let_go();
        bench.finish(A, Step::Data).await;
    }
}

/// The forward's reply tells of the value as well, which went out in it a
/// second time.
#[epics_macros_rs::epics_test]
async fn a_forward_with_a_readback_older_than_the_forward_before_it_asks_again() {
    let mut bench = up(1, NEVER).await;
    let (mut value, data) = sent(&mut bench, five(ProcMode::Npp, false)).await;
    let before = sent(&mut bench, forward()).await;
    value.run().await;
    bench.server.refuse(&data);
    value.over().await;
    bench.server.read_of([(A, Step::Destroy)]).await;
    let mut a = bench.start_with(A, "", forward());
    bench.step(Step::Init, [(A, &mut a)]).await;
    a.ask().await;
    let [get] = bench.server.read_of([(A, Step::Get)]).await;
    answered(&mut bench, before).await;
    bench.server.answer(&get);
    a.let_go();
    let again = [(A, Step::Destroy), (A, Step::Init)];
    bench.server.read_of(again).await;
}

/// [`sent`] to `field` of a target of type `intro` by now, whose leaves in
/// `marks` have the bytes `values`.
async fn sent_as(
    bench: &mut Bench,
    field: &str,
    staged: StagedPut,
    (intro, marks, values): (&FieldDesc, u8, &[u8]),
) -> (Task, Request) {
    let mut put = bench.start_with(A, field, staged);
    for step in [Step::Init, Step::Get] {
        put.ask().await;
        let [request] = bench.server.read_of([(A, step)]).await;
        bench.server.answer_as(&request, intro, marks, values);
    }
    put.ask().await;
    let [data] = bench.server.read_of([(A, Step::Data)]).await;
    (put, data)
}

/// [`sent_as`] of [`Server::answer_turned`]'s target.
async fn sent_turned(
    bench: &mut Bench,
    field: &str,
    staged: StagedPut,
    values: [f64; 3],
) -> (Task, Request) {
    let target = (&doubles(&TURNED), 0b1110, &*bytes(&values));
    sent_as(bench, field, staged, target).await
}

fn six() -> StagedPut {
    staged(QueuedPut::Str("6".into()), ProcMode::Npp, false)
}

#[epics_macros_rs::epics_test]
async fn a_forward_leaves_a_newer_value_there_that_was_put_to_another_type() {
    let mut bench = up(1, NEVER).await;
    let _older = sent(&mut bench, five(ProcMode::Pp, false)).await;
    let newer = sent_turned(&mut bench, "", six(), [0.0, 5.0, 0.0]).await;
    answered(&mut bench, newer).await;
    let (_forward, data) = sent_turned(&mut bench, "", forward(), [1.0, 6.0, 2.0]).await;
    assert_eq!((data.fields, data.values), (0b1110, [1.0, 6.0, 2.0]));
}

#[epics_macros_rs::epics_test]
async fn a_forward_with_a_readback_as_new_as_puts_to_two_types_asks_once() {
    let mut bench = up(1, NEVER).await;
    let older = sent(&mut bench, five(ProcMode::Pp, false)).await;
    let newer = sent_turned(&mut bench, "", six(), [0.0, 5.0, 0.0]).await;
    let mut a = bench.start_with(A, "", forward());
    a.ask().await;
    let [init] = bench.server.read_of([(A, Step::Init)]).await;
    bench.server.answer_turned(&init, [0.0; 3]);
    a.ask().await;
    let [get] = bench.server.read_of([(A, Step::Get)]).await;
    answered(&mut bench, older).await;
    answered(&mut bench, newer).await;
    bench.server.answer_turned(&get, [1.0, 6.0, 2.0]);
    a.let_go();
    bench.finish(A, Step::Data).await;
}

/// Its field has the place the other field had.
#[epics_macros_rs::epics_test]
async fn a_put_ends_no_unanswered_one_to_another_field_of_another_type() {
    let mut bench = up(1, NEVER).await;
    let _b = sent_to(&mut bench, "b").await;
    sent_turned(&mut bench, "value", six(), [0.0; 3]).await;
}

#[epics_macros_rs::epics_test]
async fn a_put_ends_no_unanswered_one_to_either_field_its_type_lacks() {
    let mut bench = up(1, NEVER).await;
    let _puts = [
        sent_to(&mut bench, "b").await,
        sent_to(&mut bench, "c").await,
    ];
    let less = (&doubles(&["value"]), 0b10, &*bytes(&[0.0]));
    sent_as(&mut bench, "value", six(), less).await;
}

#[epics_macros_rs::epics_test]
async fn a_forward_leaves_a_value_there_whose_field_a_type_lacked_meanwhile() {
    let mut bench = up(1, NEVER).await;
    let _b = sent_to(&mut bench, "b").await;
    let less = (&doubles(&["c", "value"]), 0b110, &*bytes(&[0.0; 2]));
    let _value = sent_as(&mut bench, "value", six(), less).await;
    let (_forward, data) = sent_turned(&mut bench, "", forward(), [1.0, 0.0, 0.0]).await;
    assert_eq!((data.fields, data.values), (0b1110, [1.0, 6.0, 6.0]));
}

fn states() -> FieldDesc {
    let index = ("index".into(), FieldDesc::Scalar(ScalarType::Int));
    let choices = ("choices".into(), FieldDesc::ScalarArray(ScalarType::String));
    let value = ("value".into(), nt("enum_t", vec![index, choices]));
    nt("epics:nt/NTEnum:1.0", vec![value])
}

/// Its default field, an NTEnum's index, is its value by then, whether or not
/// the target had a type with neither in between.
#[epics_macros_rs::epics_test]
async fn a_forward_leaves_a_state_there_that_is_a_number_now() {
    for neither_between in [false, true] {
        let mut bench = up(1, NEVER).await;
        let _state = sent_as(&mut bench, "", six(), (&states(), 0b100, &[0; 4])).await;
        let mut between = Vec::new();
        if neither_between {
            let less = (&doubles(&["c"]), 0b10, &*bytes(&[0.0]));
            between.push(sent_as(&mut bench, "c", six(), less).await);
        }
        let (_forward, data) = sent_turned(&mut bench, "", forward(), [1.0, 0.0, 2.0]).await;
        let c = if neither_between { 6.0 } else { 1.0 };
        assert_eq!((data.fields, data.values), (0b1110, [c, 6.0, 2.0]));
    }
}

/// [`a_forward_leaves_a_state_there_that_is_a_number_now`] the other way.
#[epics_macros_rs::epics_test]
async fn a_forward_leaves_a_number_there_that_is_a_state_now() {
    for neither_between in [false, true] {
        let mut bench = up(1, NEVER).await;
        let _number = sent_to(&mut bench, "").await;
        let mut between = Vec::new();
        if neither_between {
            let less = (&doubles(&["c"]), 0b10, &*bytes(&[0.0]));
            between.push(sent_as(&mut bench, "c", six(), less).await);
        }
        let (_forward, data) =
            sent_as(&mut bench, "", forward(), (&states(), 0b100, &[0; 4])).await;
        assert_eq!((data.fields, data.index), (0b100, 6));
    }
}

/// Its INIT asked `block` for the writer of the value it was to replace, which
/// the server answered first.
#[epics_macros_rs::epics_test]
async fn a_put_whose_block_nobody_waits_for_any_longer_goes_out_as_it_asked() {
    let mut bench = up(1, NEVER).await;
    let waited = sent(&mut bench, five(ProcMode::Pp, true)).await;
    let mut a = bench.start_with(A, "", five(ProcMode::Npp, false));
    bench.step(Step::Init, [(A, &mut a)]).await;
    answered(&mut bench, waited).await;
    a.let_go();
    bench.finish(A, Step::Get).await;
}

/// A forward that asks again: what it read back has another value than the one
/// a reply to it answered since it asked for it.
struct AskingAgain {
    bench: Bench,
    link: LinkRef<'static>,
    a: Task,
    /// Its new INIT, not answered yet.
    init: Request,
    /// Started behind it. Its DATA waits behind A's place.
    b: Task,
}

async fn asking_again(bound: Duration) -> AskingAgain {
    let bench = up(2, bound).await;
    let value = bench.start_with(A, "", five(ProcMode::Npp, false));
    behind_value(bench, value, true).await
}

/// A forward started behind the `value` put, which is just started. The put
/// that asks it again has the place `kept`, or B's DATA goes out before it.
async fn behind_value(mut bench: Bench, value: Task, kept: bool) -> AskingAgain {
    let value = run_to_data(&mut bench, value).await;
    let link = new_link();
    let mut a = bench
        .hand_over(A, Writer::Link(link), "", forward(), false)
        .unwrap();
    let mut b = bench.start(B);
    bench.step(Step::Init, [(A, &mut a), (B, &mut b)]).await;
    b.ask().await;
    a.ask().await;
    let gets = [(A, Step::Get), (B, Step::Get)];
    let gets = bench.server.read_of(gets).await;
    answered(&mut bench, value).await;
    gets.iter().for_each(|get| bench.server.answer(get));
    b.ask().await;
    a.ask().await;
    bench.server.read_of([(A, Step::Destroy)]).await;
    if !kept {
        let [data] = bench.server.read_of([(B, Step::Data)]).await;
        bench.server.answer(&data);
    }
    let [init] = bench.server.read_of([(A, Step::Init)]).await;
    AskingAgain {
        bench,
        link,
        a,
        init,
        b,
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_that_asks_again_keeps_its_place() {
    let mut again = asking_again(NEVER).await;
    again.a.let_go();
    let server = &mut again.bench.server;
    server.answer(&again.init);
    let [get] = server.read_of([(A, Step::Get)]).await;
    server.answer(&get);
    let datas = [(A, Step::Data), (B, Step::Data)];
    let [_, data] = server.read_of(datas).await;
    server.answer(&data);
    done(again.b.let_go()).await;
}

#[epics_macros_rs::epics_test]
async fn a_put_that_asks_again_and_ends_gives_its_place_back() {
    for end in ["INIT refused", "readback refused", "link removed"] {
        let mut again = asking_again(NEVER).await;
        again.a.let_go();
        let server = &mut again.bench.server;
        match end {
            "INIT refused" => server.refuse(&again.init),
            "readback refused" => {
                server.answer(&again.init);
                let [get] = server.read_of([(A, Step::Get)]).await;
                server.refuse(&get);
            }
            _ => {
                again.bench.links[A].detach(again.link.serial(), &crate::test_reactor());
            }
        }
        let next = [(A, Step::Destroy), (B, Step::Data)];
        let [_, data] = again.bench.server.read_of(next).await;
        again.bench.server.answer(&data);
        done(again.b.let_go()).await;
    }
}

/// B's task does not run until then: the place is given back, not passed. The
/// answer that comes too late for it earns the next put none.
#[epics_macros_rs::epics_test]
async fn a_put_that_asks_again_holds_other_puts_back_for_a_tenth_of_the_timeout() {
    const BOUND: Duration = Duration::from_secs(20);
    for left in [Step::Init, Step::Get] {
        let mut again = asking_again(BOUND).await;
        let asked = Instant::now();
        let mut late = again.init;
        let server = &mut again.bench.server;
        if left == Step::Get {
            server.answer(&late);
            again.a.ask().await;
            [late] = server.read_of([(A, Step::Get)]).await;
        }
        again.a.let_go();
        let [data] = server.read_of([(B, Step::Data)]).await;
        assert!(asked.elapsed() < BOUND / 2, "{left:?}");
        server.answer(&data);
        done(again.b.let_go()).await;
        server.read_of([(B, Step::Destroy)]).await;
        server.answer(&late);
        let next = STEPS.into_iter().find(|step| *step > left).unwrap();
        again.bench.finish(A, next).await;

        let value = again.bench.start_with(A, "", five(ProcMode::Npp, false));
        behind_value(again.bench, value, false).await;
    }
}

/// The second put sends the first's writes once that has lost its place, and
/// an answer to the first changes nothing then.
#[epics_macros_rs::epics_test]
async fn a_second_put_waits_for_one_that_asks_again_a_tenth_of_the_timeout() {
    const BOUND: Duration = Duration::from_secs(20);
    let AskingAgain {
        mut bench,
        link,
        a,
        init,
        b,
    } = asking_again(BOUND).await;
    let asked = Instant::now();
    let second = bench.hand_over(A, Writer::Link(link), "", forward(), false);
    let results = [a, b, second.unwrap()].map(Task::let_go);
    let mut datas = Vec::new();
    while datas.len() < 3 {
        let request = bench.server.read().await;
        if request.step == Step::Destroy {
            continue;
        }
        if request.step == Step::Data {
            datas.push(request.pv);
        }
        bench.server.answer(&request);
        if datas == [B, A] {
            assert!(asked.elapsed() < BOUND / 2);
            bench.server.answer(&init);
        }
    }
    assert_eq!(datas, [B, A, A]);
    owes_nothing(&bench, A).await;
    drop(results);
}

/// The place the first hands to its new op is still its own.
#[epics_macros_rs::epics_test]
async fn a_second_put_read_back_with_one_that_asks_again_stays_behind_it() {
    let mut bench = up(2, NEVER).await;
    let value = bench.start_with(A, "", five(ProcMode::Npp, false));
    let value = run_to_data(&mut bench, value).await;
    let links = [(); 2].map(|()| new_link());
    let to_a: Written = (0, A, forward);
    let puts = bench.write(&links, &[to_a, FORWARD, to_a], true);
    let [mut first, mut other, mut second] = puts.try_into().ok().expect("each starts a put");
    let puts = [(A, &mut first), (B, &mut other), (A, &mut second)];
    bench.step(Step::Init, puts).await;
    for put in [&mut second, &mut other, &mut first] {
        put.ask().await;
    }
    let gets = [A, B, A].map(|pv| (pv, Step::Get));
    let gets = bench.server.read_of(gets).await;
    answered(&mut bench, value).await;
    // It was woken at the value's end.
    second.run().await;
    for get in &gets {
        bench.server.answer(get);
    }
    second.woken().await;
    let again = [(A, Step::Destroy), (A, Step::Init)];
    let [_, init] = tokio::select! {
        biased;
        again = bench.server.read_of(again) => again,
        () = first.over() => panic!("the first is over unanswered"),
    };
    second.run().await;
    let results = [first, other, second].map(Task::let_go);
    bench.server.answer(&init);
    let sent = datas(&mut bench).await.map(|(pv, _)| pv);
    assert_eq!(sent, [A, B, A]);
    drop(results);
}

/// The value answered before that asked for its readback is in it.
#[epics_macros_rs::epics_test]
async fn a_second_put_asks_again_for_nothing_answered_before_its_readback() {
    let mut bench = up(2, NEVER).await;
    let value = bench.start_with(A, "", five(ProcMode::Npp, false));
    let value = run_to_data(&mut bench, value).await;
    let links = [(); 2].map(|()| new_link());
    let to_a: Written = (0, A, forward);
    let puts = bench.write(&links, &[to_a, FORWARD, to_a], true);
    let [mut first, mut other, mut second] = puts.try_into().ok().expect("each starts a put");
    let puts = [(A, &mut first), (B, &mut other), (A, &mut second)];
    bench.step(Step::Init, puts).await;
    answered(&mut bench, value).await;
    let results = [first, other, second].map(Task::let_go);
    let mut sent = 0;
    while sent < 3 {
        let request = bench.server.read().await;
        assert_ne!(request.step, Step::Init);
        sent += usize::from(request.step == Step::Data);
        if request.step != Step::Destroy {
            bench.server.answer(&request);
        }
    }
    drop(results);
}

/// What the server does with a put that asks again.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Asked {
    Answered,
    /// Not answered until its link is removed.
    Left(Step),
    Refused(Step),
}

/// [`behind_value`] with the server doing `asked`, then the next value's put.
async fn asked_again(bench: Bench, value: Task, asked: Asked, kept: bool) -> (Bench, Task) {
    let AskingAgain {
        mut bench,
        link,
        mut a,
        init: mut request,
        b,
    } = behind_value(bench, value, kept).await;
    let mut b = b.let_go();
    if !kept {
        bench.server.read_of([(B, Step::Destroy)]).await;
        done(b).await;
        // Nor does one started behind it wait.
        b = bench.start(B).let_go();
        bench.finish(B, Step::Init).await;
    }
    while request.step != Step::Data {
        if asked == Asked::Left(request.step) {
            bench.links[A].detach(link.serial(), &crate::test_reactor());
            a.over().await;
            break;
        }
        let refused = asked == Asked::Refused(request.step);
        if refused {
            bench.server.refuse(&request);
            a.over().await;
            break;
        }
        bench.server.answer(&request);
        a.ask().await;
        let next = STEPS.into_iter().find(|s| *s > request.step).unwrap();
        [request] = bench.server.read_of([(A, next)]).await;
    }
    if asked != Asked::Answered {
        bench.server.read_of([(A, Step::Destroy)]).await;
    }
    if kept {
        bench.finish(B, Step::Data).await;
    }
    done(b).await;
    if asked == Asked::Answered {
        bench.server.answer(&request);
        a.over().await;
        bench.server.read_of([(A, Step::Destroy)]).await;
    }
    let value = bench.start_with(A, "", five(ProcMode::Pp, false));
    (bench, value)
}

/// Every order of what a server can do with three such puts: one keeps its
/// place if it is the channel's first, or the one before it was answered.
#[epics_macros_rs::epics_test]
async fn a_put_that_asks_again_behind_an_unanswered_one_keeps_no_place() {
    const ASKED: [Asked; 5] = [
        Asked::Answered,
        Asked::Left(Step::Init),
        Asked::Left(Step::Get),
        Asked::Refused(Step::Init),
        Asked::Refused(Step::Get),
    ];
    for (first, second) in ASKED.iter().flat_map(|a| ASKED.map(|b| (*a, b))) {
        let mut bench = up(2, NEVER).await;
        let mut value = bench.start_with(A, "", five(ProcMode::Npp, false));
        let mut kept = true;
        for asked in [first, second, Asked::Answered] {
            println!("{first:?}, {second:?}: {asked:?}, kept: {kept}");
            (bench, value) = asked_again(bench, value, asked, kept).await;
            kept = asked == Asked::Answered;
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_channel_or_a_circuit_that_ends_takes_the_place_of_a_put_that_asks_again() {
    let mut again = asking_again(NEVER).await;
    again.bench.server.destroy(A);
    let b = again.b.let_go();
    again.bench.finish(B, Step::Data).await;
    done(b).await;
    again.a.let_go();
    again.bench.finish(A, Step::Init).await;

    let mut again = asking_again(NEVER).await;
    again.bench.server.lose(0);
    again.a.let_go();
    let b = again.b.let_go();
    let circuits = again.bench.finish_each([Some(Step::Init); 2]).await;
    assert_eq!(circuits, [1, 1]);
    done(b).await;
}

/// It opens the second put, which takes none either once the first's DATA is
/// out: a put that each write of a fast writer joins stores only the last. A
/// write opens the next then, and the one after it goes along.
#[epics_macros_rs::epics_test]
async fn a_write_joins_no_put_that_asks_again() {
    let AskingAgain {
        mut bench,
        mut a,
        init: mut request,
        b: _b,
        ..
    } = asking_again(NEVER).await;
    let mut second = bench.start_with(A, "", forward());
    second.ask().await;
    for step in [Step::Get, Step::Data] {
        bench.server.answer(&request);
        a.ask().await;
        [request] = bench.server.read_of([(A, step)]).await;
    }
    let next = [(B, Step::Data), (A, Step::Init)];
    let [_, init] = bench.server.read_of(next).await;
    let mut third = bench.start_with(A, "", forward());
    third.ask().await;
    bench.server.read_of([(A, Step::Init)]).await;
    let mut fourth = bench.start_with(A, "", forward());
    fourth.ask().await;
    bench.server.read_of([(A, Step::Init)]).await;
    third.over().await;
    bench.server.read_of([(A, Step::Destroy)]).await;
    bench.server.answer(&init);
    second.ask().await;
    let [get] = bench.server.read_of([(A, Step::Get)]).await;
    assert_eq!(get.ioid, init.ioid);
}

/// The 5 a forward reads is the one from before an accepted 7, not the one the
/// server refused after it: none of the two may go back over the 7.
#[epics_macros_rs::epics_test]
async fn a_refused_write_of_the_value_read_hides_no_accepted_one_from_a_forward() {
    let mut bench = up(1, NEVER).await;
    let seven = staged(QueuedPut::Str("7".into()), ProcMode::Pp, false);
    let seven = sent(&mut bench, seven).await;
    let (mut refused, data) = sent(&mut bench, five(ProcMode::Npp, false)).await;
    let mut a = bench.start_with(A, "", forward());
    bench.step(Step::Init, [(A, &mut a)]).await;
    a.ask().await;
    let [get] = bench.server.read_of([(A, Step::Get)]).await;
    answered(&mut bench, seven).await;
    refused.run().await;
    bench.server.refuse(&data);
    refused.over().await;
    bench.server.read_of([(A, Step::Destroy)]).await;
    bench.server.answer_with(&get, 5.0);
    a.let_go();
    let again = [(A, Step::Destroy), (A, Step::Init)];
    bench.server.read_of(again).await;
}

/// Answers `data`: its put, whose task stands still from then on.
async fn come(bench: &mut Bench, (mut put, data): (Task, Request), refused: bool) -> Task {
    put.run_if_woken().await;
    match refused {
        true => bench.server.refuse(&data),
        false => bench.server.answer(&data),
    }
    put.woken().await;
    put
}

/// Whether `result` is here already, and what the reply said.
fn told(result: &mut oneshot::Receiver<Told>, refused: bool) -> bool {
    match result.try_recv() {
        Ok((Ok(()), _)) => !refused,
        Ok((Err(PvaError::RemoteError(_)), _)) => refused,
        _ => false,
    }
}

const BOTH: [bool; 2] = [false, true];

/// Of a DATA of two values one is written over. The other is done where the
/// reply came before the next DATA's readback, or even before its build only,
/// though the older put's task has not run since: it does not go again.
#[epics_macros_rs::epics_test]
async fn a_put_takes_nothing_along_from_a_data_whose_reply_has_come() {
    let runs = |proc, retry| async move {
        for block in BOTH {
            for refused in BOTH {
                for at in [Step::Init, Step::Get, Step::Data] {
                    let mut bench = up(1, NEVER).await;
                    let staged = |value: &str| StagedPut {
                        retry,
                        ..staged(QueuedPut::Str(value.into()), proc, block)
                    };
                    let link = new_link();
                    let first = [(link, ""), (new_link(), "b")];
                    let first = bench.start_of_so(A, first, || staged("5"));
                    let mut first = Some(run_to_data(&mut bench, first).await);
                    let mut held = None;
                    let mut put = bench
                        .hand_over(A, Writer::Link(link), "", staged("7"), false)
                        .unwrap();
                    for step in [Step::Init, Step::Get] {
                        if step == at {
                            held = Some(come(&mut bench, first.take().unwrap(), refused).await);
                        }
                        bench.step(step, [(A, &mut put)]).await;
                    }
                    if let Some(first) = first {
                        held = Some(come(&mut bench, first, refused).await);
                    }
                    put.ask().await;
                    let [data] = bench.server.read_of([(A, Step::Data)]).await;
                    let case = format!("{proc:?} {retry} {block} {refused} {at:?}");
                    assert_eq!((data.fields, data.values[0]), (0b10, 7.0), "{case}");
                    let mut held = held.unwrap();
                    assert!(!block || told(&mut held.result, refused), "{case}");
                }
            }
        }
    };
    tokio::join!(
        runs(ProcMode::Pp, false),
        runs(ProcMode::Pp, true),
        runs(ProcMode::Npp, false),
        runs(ProcMode::Npp, true),
    );
}

/// The target made a 4 of the 5 it accepted, or refused it: the 4 of the
/// readback asked for since goes back, though the 5's task has not run.
#[epics_macros_rs::epics_test]
async fn a_forward_sends_back_no_value_whose_reply_has_come() {
    for proc in [ProcMode::Pp, ProcMode::Npp] {
        for (block, refused) in BOTH.map(|b| BOTH.map(|r| (b, r))).concat() {
            let mut bench = up(1, NEVER).await;
            let value = sent(&mut bench, five(proc, block)).await;
            let mut held = come(&mut bench, value, refused).await;
            let mut put = bench.start_with(A, "", forward());
            bench.step(Step::Init, [(A, &mut put)]).await;
            put.ask().await;
            let [get] = bench.server.read_of([(A, Step::Get)]).await;
            bench.server.answer_with(&get, 4.0);
            put.ask().await;
            let [data] = bench.server.read_of([(A, Step::Data)]).await;
            let case = format!("{proc:?} {block} {refused}");
            assert_eq!((data.fields, data.values[0]), (0b10, 4.0), "{case}");
            assert!(!block || told(&mut held.result, refused), "{case}");
        }
    }
}

/// The monitor tells of the circuit's end before the put's task runs.
#[epics_macros_rs::epics_test]
async fn a_reply_that_came_before_its_circuit_ended_counts() {
    let ends = |proc, retry, refused, block| async move {
        let mut bench = up(1, NEVER).await;
        let channel = bench.links[A].channel.clone();
        channel.up();
        let value = StagedPut {
            retry,
            ..five(proc, block)
        };
        let value = sent(&mut bench, value).await;
        let mut held = come(&mut bench, value, refused).await;
        bench.server.lose(0);
        let up = bench.channel(A).await;
        until("the circuit's end", || !up.is_active()).await;
        let case = format!("{proc:?} {retry} {refused} {block}");
        let left = channel.down(&pv_name(A)).expect("it was up");
        assert!(left.one_put().is_none(), "{case}");
        assert!(!block || told(&mut held.result, refused), "{case}");
        assert!(channel.connect().one_put().is_none(), "{case}");
        held.run().await;
        // All the next circuit gets is what is written on it.
        let next = bench.start_with(A, "b", five(ProcMode::Npp, true));
        let next = next.let_go();
        for step in STEPS {
            let [request] = bench.server.read_of([(A, step)]).await;
            assert_eq!(request.circuit, 1, "{case}");
            assert!(request.fields & 0b10 == 0, "{case}");
            bench.server.answer(&request);
        }
        done(next).await;
    };
    // Each waits for its next circuit: all at once.
    let runs = |proc, retry| async move {
        tokio::join!(
            ends(proc, retry, false, false),
            ends(proc, retry, false, true),
            ends(proc, retry, true, false),
            ends(proc, retry, true, true),
        )
    };
    tokio::join!(
        runs(ProcMode::Pp, false),
        runs(ProcMode::Pp, true),
        runs(ProcMode::Npp, false),
        runs(ProcMode::Npp, true),
    );
}

/// The target's answer to a value was read behind an update that is not handed
/// on yet, and the circuit ends: the value is not sent again, and what the put
/// is told has its place behind the update.
#[epics_macros_rs::epics_test]
async fn a_reply_read_behind_a_held_update_counts_at_the_circuits_end() {
    for refused in BOTH {
        let mut bench = up(1, NEVER).await;
        let channel = bench.links[A].channel.clone();
        channel.up();
        let value = sent(&mut bench, five(ProcMode::Pp, true)).await;
        let up = bench.channel(A).await;
        let (conn, _) = within("circuit", up.ensure_active()).await.unwrap();
        let _monitor = conn.fence().hold_an_update();
        let mut held = come(&mut bench, value, refused).await;
        bench.server.lose(0);
        until("the circuit's end", || !up.is_active()).await;
        let left = channel.down(&pv_name(A)).expect("it was up");
        assert!(left.one_put().is_none(), "{refused}");
        let (result, after) = held.result.try_recv().expect("told by the reply");
        assert_eq!(result.is_err(), refused);
        assert!(!after.is_reached(), "{refused}");
        conn.fence().hand_on_ready();
        assert!(after.is_reached(), "{refused}");
    }
}

/// A 7 went out behind a 5 whose reply never came, and the 7's did: refused, the
/// 5 goes again on the next circuit; accepted, only its processing does. The
/// 5's task is the first to run.
#[epics_macros_rs::epics_test]
async fn a_lost_write_goes_by_the_reply_that_came_to_a_newer_one() {
    let goes = |refused, value| async move {
        let mut bench = up(1, NEVER).await;
        let (mut lost, _) = sent(&mut bench, five(ProcMode::Pp, false)).await;
        let seven = staged(QueuedPut::Str("7".into()), ProcMode::Npp, false);
        let seven = sent(&mut bench, seven).await;
        lost.run().await;
        let held = come(&mut bench, seven, refused).await;
        bench.server.lose(0);
        lost.run().await;
        lost.let_go();
        held.let_go();
        for step in STEPS {
            let [request] = bench.server.read_of([(A, step)]).await;
            assert_eq!(request.circuit, 1);
            bench.server.answer(&request);
            if step == Step::Data {
                assert_eq!((request.fields, request.values[0]), (0b10, value));
            }
        }
        bench.server.read_of([(A, Step::Destroy)]).await;
    };
    tokio::join!(goes(true, 5.0), goes(false, 1.0));
}

/// A write of a test: its link, its channel, and what it stages.
type Written = (usize, usize, fn() -> StagedPut);

const C: usize = 2;
const VALUE: Written = (0, A, || five(ProcMode::Pp, false));
/// Its target is processed by the forward alone.
const NPP: Written = (0, A, || five(ProcMode::Npp, false));
const FORWARD: Written = (1, B, forward);
/// Those of another record, to a field of the same target or the same one.
const VALUE_2: Written = (2, C, || five(ProcMode::Pp, false));
const SAME_2: Written = (2, A, || five(ProcMode::Pp, false));
const PASSIVE_2: Written = (2, A, || five(ProcMode::Default, false));
const SAME_3: Written = (3, A, || five(ProcMode::Pp, false));
const FORWARD_2: Written = (3, B, forward);
const NPP_3: Written = (3, A, || five(ProcMode::Npp, false));

/// Writes made while the server is away, and their channels in the order the
/// server is to read each step of their puts.
const OWED: [(&[Written], &[usize]); 21] = [
    (&[VALUE, FORWARD], &[A, B]),
    (&[FORWARD, VALUE], &[B, A]),
    (&[NPP, FORWARD], &[A, B]),
    (&[FORWARD, NPP], &[B, A]),
    (&[VALUE, VALUE, FORWARD], &[A, B]),
    (&[FORWARD, VALUE, FORWARD], &[A, B]),
    // The newest value's own write processes the target after the forward ...
    (&[VALUE, FORWARD, VALUE], &[B, A]),
    // ... or nothing does, and the forward needs the value.
    (&[NPP, FORWARD, NPP], &[A, B]),
    // What a write processes may read all written before it, and what is only
    // stored is there for all processed after: no DATA of both kinds.
    (&[NPP, VALUE_2, SAME_2], &[A, C, A]),
    (&[NPP, FORWARD, SAME_2], &[A, B, A]),
    // With one that does not process, an unmarked write does not either.
    (&[NPP, FORWARD, PASSIVE_2], &[A, B]),
    (&[VALUE, FORWARD, SAME_2, FORWARD_2], &[A, B]),
    (&[VALUE, FORWARD, VALUE_2, FORWARD_2], &[A, C, B]),
    (&[VALUE_2, FORWARD_2, VALUE, FORWARD], &[C, A, B]),
    (&[NPP, FORWARD, NPP_3, SAME_2], &[A, B, A]),
    (&[VALUE, NPP_3, FORWARD, SAME_2], &[A, B, A]),
    // A newer value of its link takes a stored one's place, if it need not
    // pass another write to its target for that.
    (&[NPP, FORWARD, VALUE], &[A, B, A]),
    (&[NPP, FORWARD, SAME_2, NPP], &[A, B, A]),
    (&[NPP, FORWARD, SAME_2, NPP, FORWARD, SAME_2], &[A, B, A]),
    (&[SAME_2, NPP, FORWARD, SAME_2], &[A, B, A]),
    (&[NPP, FORWARD, SAME_2, NPP, FORWARD], &[A, A, B]),
];

/// Those a link makes while its last one has yet to go, its channel up.
const AGAIN: [(&[Written], &[usize]); 9] = [
    (&[VALUE, VALUE, FORWARD], &[A, A, B]),
    (&[VALUE, FORWARD, VALUE], &[A, B, A]),
    (&[NPP, FORWARD, NPP], &[A, B, A]),
    (&[FORWARD, VALUE, FORWARD], &[B, A, B]),
    // The last replaces the second, or joins it.
    (&[NPP, NPP, FORWARD, NPP], &[A, A, B]),
    (&[VALUE, VALUE, FORWARD, VALUE], &[A, B, A]),
    (&[VALUE, VALUE, FORWARD, SAME_2], &[A, B, A]),
    (&[VALUE, FORWARD, VALUE, FORWARD], &[A, B, A, B]),
    // Of another link, to a put that stores what the forward needs.
    (&[VALUE, NPP_3, FORWARD, SAME_2], &[A, B, A]),
];

/// When the server is back.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Back {
    /// It is found, and no channel created yet.
    Found,
    /// The CREATE_CHANNELs are out, made in the order of the oldest puts.
    Creating,
    Created,
}

/// Each step of what is owed is read in the order written, whichever channel
/// was first to find the server and however many of the writes were made by
/// then.
#[epics_macros_rs::epics_test]
async fn what_is_written_while_the_server_is_away_goes_out_in_the_order_written() {
    for (writes, order) in OWED {
        for back in [Back::Found, Back::Creating, Back::Created] {
            for before in 0..=writes.len() {
                owed_goes_out(writes, order, back, before, true).await;
            }
        }
        // What is not kept is taken once the channel is there.
        owed_goes_out(writes, order, Back::Created, 0, false).await;
    }
}

#[epics_macros_rs::epics_test]
async fn what_a_link_writes_again_goes_out_in_the_order_written() {
    for (writes, order) in AGAIN {
        let mut bench = up(2, NEVER).await;
        let links: [_; 4] = std::array::from_fn(|_| new_link());
        let puts = bench.write(&links, writes, true);
        puts.into_iter().rev().for_each(|put| drop(put.let_go()));
        for step in STEPS {
            bench.answer_all(step, order).await;
        }
    }
}

/// Whichever the server answers first, for their INITs or their readbacks.
#[epics_macros_rs::epics_test]
async fn what_a_link_writes_again_goes_out_once_in_whatever_order_it_is_answered() {
    const REPLIES: [[usize; 3]; 6] = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    for (turned, replies) in [Step::Init, Step::Get]
        .into_iter()
        .flat_map(|step| REPLIES.map(|replies| (step, replies)))
    {
        let mut bench = up(2, NEVER).await;
        let links = [(); 4].map(|()| new_link());
        let first: Written = (0, A, || StagedPut {
            value: QueuedPut::Str("4".into()),
            ..five(ProcMode::Pp, false)
        });
        for put in bench.write(&links, &[first, FORWARD, VALUE], true) {
            put.let_go();
        }
        for step in [Step::Init, Step::Get] {
            let asked = bench.server.read_of([A, B, A].map(|pv| (pv, step))).await;
            let replies = if step == turned { replies } else { REPLIES[0] };
            for at in replies {
                bench.server.answer(&asked[at]);
            }
            if step == turned {
                break;
            }
        }
        let mut datas = Vec::new();
        while datas.len() < 3 {
            let request = bench.server.read().await;
            if request.step == Step::Destroy {
                continue;
            }
            if request.step == Step::Data {
                let value = (request.pv == A).then(|| request.values[0]);
                datas.push(value);
            }
            bench.server.answer(&request);
        }
        let of = |value| datas.iter().position(|data| *data == value).unwrap();
        let (first, forward, newest) = (of(Some(4.0)), of(None), of(Some(5.0)));
        let case = format!("{turned:?} answered as {replies:?}: {datas:?}");
        assert!(first < newest, "{case}");
        assert!(first < forward || replies[0] == 1, "{case}");
        assert!(
            forward < newest || replies == [0, 2, 1] || replies[0] == 2,
            "{case}"
        );
        for pv in [A, B] {
            owes_nothing(&bench, pv).await;
        }
    }
}

/// The second put, asked to process, does not send what the first is to store
/// only: it waits for that, and the forward does not wait for it.
/// Though the first's DATA gets its place after it.
#[epics_macros_rs::epics_test]
async fn a_second_puts_readback_keeps_its_place() {
    let mut bench = up(2, NEVER).await;
    let links = [(); 4].map(|()| new_link());
    let puts = bench.write(&links, &[VALUE, VALUE, FORWARD], true);
    let [mut first, mut second, mut forward] = puts.try_into().ok().expect("each starts a put");
    for put in [&mut first, &mut second, &mut forward] {
        put.ask().await;
    }
    let inits = [A, A, B].map(|pv| (pv, Step::Init));
    let [asked, inits @ ..] = bench.server.read_of(inits).await;
    bench.server.answer(&asked);
    first.ask().await;
    let [asked] = bench.server.read_of([(A, Step::Get)]).await;
    for request in inits.iter().chain([&asked]) {
        bench.server.answer(request);
    }
    first.ask().await;
    for put in [first, second, forward] {
        put.let_go();
    }
    let mut sent = Vec::new();
    while sent.len() < 3 {
        let request = bench.server.read().await;
        if request.step == Step::Data {
            sent.push(request.pv);
        }
        if request.step != Step::Destroy {
            bench.server.answer(&request);
        }
    }
    assert_eq!(sent, [A, A, B]);
}

/// A channel's two puts, of the values 1 and 2.
fn two_puts(bench: &Bench) -> [Task; 2] {
    let writes: [Written; 2] = [
        (0, A, || valued(1, ProcMode::Pp)),
        (0, A, || valued(2, ProcMode::Pp)),
    ];
    let puts = bench.write(&[new_link()], &writes, true);
    puts.try_into().ok().expect("each starts a put")
}

#[epics_macros_rs::epics_test]
async fn a_second_put_read_back_before_the_first_stays_behind_it() {
    let mut bench = up(1, NEVER).await;
    let [mut first, mut second] = two_puts(&bench);
    for step in [Step::Init, Step::Get] {
        first.ask().await;
        second.ask().await;
        let mut asked = bench.server.read_of([(A, step); 2]).await;
        if step == Step::Get {
            asked.reverse();
        }
        for request in &asked {
            bench.server.answer(request);
        }
    }
    first.ask().await;
    first.let_go();
    second.let_go();
    assert_eq!(datas(&mut bench).await, [(A, 1.0), (A, 2.0)]);
}

/// Another channel's newer DATA waits in line behind the two.
#[epics_macros_rs::epics_test]
async fn a_second_put_keeps_its_place_while_it_waits_for_the_first_to_go() {
    let mut bench = up(2, NEVER).await;
    let [mut first, mut second] = two_puts(&bench);
    let mut other = bench.start(B);
    for step in [Step::Init, Step::Get] {
        let puts = [(A, &mut first), (A, &mut second), (B, &mut other)];
        bench.step(step, puts).await;
    }
    for put in [&mut other, &mut second] {
        put.run().await;
    }
    for put in [first, second, other] {
        put.let_go();
    }
    let sent = datas(&mut bench).await;
    assert_eq!(sent, [(A, 1.0), (A, 2.0), (B, 5.0)]);
}

/// Its own place holds other puts back, which an unanswered request must not.
#[epics_macros_rs::epics_test]
async fn a_second_put_waits_for_the_firsts_request_to_go_and_not_for_its_answer() {
    let mut bench = up(2, NEVER).await;
    let [mut first, mut second] = two_puts(&bench);
    let mut other = bench.start(B);
    for put in [&mut first, &mut second, &mut other] {
        put.ask().await;
    }
    let asked = [A, A, B].map(|pv| (pv, Step::Init));
    let [older, newer, others] = bench.server.read_of(asked).await;
    bench.server.answer(&newer);
    second.ask().await;
    let [readback] = bench.server.read_of([(A, Step::Get)]).await;
    for request in [&others, &older, &readback] {
        bench.server.answer(request);
    }
    second.run().await;
    first.ask().await;
    other.ask().await;
    bench.server.read_of([B, A].map(|pv| (pv, Step::Get))).await;
    second.woken().await;
    second.let_go();
    assert_eq!(datas(&mut bench).await, [(A, 1.0), (A, 2.0)]);
}

/// The first's readback would wait for its DATA to go.
#[epics_macros_rs::epics_test]
async fn a_second_put_waits_for_no_place_of_the_first_behind_its_own() {
    let mut bench = up(1, NEVER).await;
    let [mut first, mut second] = two_puts(&bench);
    first.ask().await;
    second.ask().await;
    let [older, newer] = bench.server.read_of([(A, Step::Init); 2]).await;
    bench.server.answer(&newer);
    bench.step(Step::Get, [(A, &mut second)]).await;
    second.woken().await;
    bench.server.answer(&older);
    first.ask().await;
    second.let_go();
    let [oldest] = bench.server.read_of([(A, Step::Data)]).await;
    assert_eq!((oldest.ioid, oldest.values[0]), (newer.ioid, 1.0));
    first.let_go();
    bench.server.answer(&oldest);
    assert_eq!(datas(&mut bench).await, [(A, 2.0)]);
}

/// The second's place was given up for a request that waited its time, before
/// the first had one for its DATA.
#[epics_macros_rs::epics_test]
async fn a_second_put_without_a_place_goes_behind_the_firsts_data() {
    let mut bench = up(3, Duration::from_millis(50)).await;
    let [mut first, mut second] = two_puts(&bench);
    let puts = [(A, &mut first), (A, &mut second)];
    bench.step(Step::Init, puts).await;
    first.ask().await;
    second.ask().await;
    let [older, newer] = bench.server.read_of([(A, Step::Get); 2]).await;
    bench.server.answer(&newer);
    second.woken().await;
    let mut passes = bench.start(B);
    passes.ask().await;
    passes.run().await;
    bench.server.read_of([(B, Step::Init)]).await;
    let open = bench.start(C);
    bench.server.answer(&older);
    first.ask().await;
    second.run().await;
    for put in [first, second, open] {
        put.let_go();
    }
    let sent: [_; 3] = datas(&mut bench).await;
    let sent: Vec<_> = sent.into_iter().filter(|(pv, _)| *pv == A).collect();
    assert_eq!(sent, [(A, 1.0), (A, 2.0)]);
}

#[epics_macros_rs::epics_test]
async fn a_second_put_of_another_kind_waits_for_the_first() {
    for is_answered in [true, false] {
        let mut bench = up(2, Duration::from_secs(1)).await;
        let links = [(); 4].map(|()| new_link());
        for put in bench.write(&links, &[NPP, FORWARD, VALUE], true) {
            put.let_go();
        }
        let asked = [A, B, A].map(|pv| (pv, Step::Init));
        let [first, forward, newest] = bench.server.read_of(asked).await;
        bench.server.answer(&newest);
        bench.server.answer(&forward);
        for request in bench.server.read_of([A, B].map(|pv| (pv, Step::Get))).await {
            bench.server.answer(&request);
        }
        let mut sent = vec![bench.server.read().await];
        if is_answered {
            bench.server.answer(&first);
        }
        while sent.len() < 3 {
            let request = bench.server.read().await;
            match request.step {
                Step::Get => bench.server.answer(&request),
                Step::Destroy if is_answered => {}
                _ => sent.push(request),
            }
        }
        let sent = [0, 1, 2].map(|at| (sent[at].pv, sent[at].step, sent[at].ioid == first.ioid));
        let end = if is_answered {
            Step::Data
        } else {
            Step::Destroy
        };
        let newest = (A, Step::Data, false);
        assert_eq!(sent, [(B, Step::Data, false), (A, end, true), newest]);
    }
}

const STORED: [fn() -> StagedPut; 3] = [
    || valued(1, ProcMode::Npp),
    || valued(2, ProcMode::Npp),
    || valued(3, ProcMode::Npp),
];

/// The request the server does not answer, and of how many puts of the channel.
const OWES: [(Step, usize); 4] = [
    (Step::Init, 1),
    (Step::Init, 2),
    (Step::Get, 1),
    (Step::Get, 2),
];

/// The puts, their results and what the server owes them. The first link writes
/// again for the second put; the other's write is the last and joins.
async fn owes_answers(
    links: &[LinkRef<'_>],
    lost: Step,
    puts: usize,
) -> (Bench, Vec<oneshot::Receiver<Told>>, Vec<Request>) {
    let mut bench = up(1, Duration::from_millis(50)).await;
    let mut results = Vec::new();
    let mut owed = Vec::new();
    for staged in &STORED[..puts] {
        for put in bench.write(links, &[(0, A, *staged)], true) {
            results.push(put.let_go());
        }
        owed.extend(bench.server.read_of([(A, Step::Init)]).await);
    }
    if lost == Step::Get {
        owed.iter().for_each(|init| bench.server.answer(init));
        for owes in &mut owed {
            [*owes] = bench.server.read_of([(A, Step::Get)]).await;
        }
    }
    assert!(bench.write(links, &[(1, A, STORED[2])], true).is_empty());
    (bench, results, owed)
}

#[test]
fn a_request_holds_what_is_behind_it_until_it_is_the_timeout_old() {
    let asked = task::Instant::now();
    let owed = OwedPut::new(1);
    owed.asks(Some(asked));
    let lasts = |timeout| owed.holds(timeout).map(|until| until - asked);
    assert_eq!(lasts(NEVER), Some(NEVER));
    assert_eq!(lasts(Duration::ZERO), None);
}

/// The server answers no INIT, or no readback, of the channel's one put or of
/// its two: the last write goes out once the client's timeout is over, though
/// none follows it, where pvxs's `put()` begins a new op with each.
#[epics_macros_rs::epics_test]
async fn a_write_waits_for_no_put_the_server_does_not_answer() {
    for (lost, puts) in OWES {
        let links = [new_link(), new_link()];
        let (mut bench, results, owed) = owes_answers(&links, lost, puts).await;
        let mut newest = 0.0;
        while newest < 3.0 {
            let request = bench.server.read_live().await;
            let is_new = owed.iter().all(|owes| owes.ioid != request.ioid);
            assert!(is_new, "{lost:?} of {puts}: a put given up");
            bench.server.answer(&request);
            if request.step == Step::Data {
                assert!(request.values[0] > newest, "{lost:?} of {puts}: older");
                newest = request.values[0];
            }
        }
        owes_nothing(&bench, A).await;
        drop(results);
    }
}

/// The server answers no INIT, or no readback, of a write only stored: that
/// write goes out once its request is the client's timeout old, however often
/// a newer one begins the channel's second put anew.
#[epics_macros_rs::epics_test]
async fn a_put_the_server_does_not_answer_is_left_while_writes_go_on() {
    for lost in [Step::Init, Step::Get] {
        let mut bench = up(1, Duration::from_millis(50)).await;
        let links = [new_link(), new_link()];
        let store = |bench: &mut Bench, value: fn() -> StagedPut| {
            let link = Writer::Link(links[0]);
            bench.hand_over(A, link, "b", value(), false).unwrap()
        };
        let stored = store(&mut bench, STORED[0]).let_go();
        let [init] = bench.server.read_of([(A, Step::Init)]).await;
        if lost == Step::Get {
            bench.server.answer(&init);
            bench.server.read_of([(A, Step::Get)]).await;
        }
        let mut second = store(&mut bench, STORED[1]);
        let data = within("the DATA while the writes go on", async {
            loop {
                let written = bench.write(&links, &[(1, A, || valued(3, ProcMode::Pp))], true);
                second = written.into_iter().next().unwrap();
                for step in [Step::Init, Step::Get] {
                    second.ask().await;
                    let request = bench.server.read_live().await;
                    assert_eq!(request.step, step, "{lost:?}");
                    bench.server.answer(&request);
                }
                second.woken().await;
                let made = REQUESTS_MADE.get();
                second.run().await;
                if REQUESTS_MADE.get() > made {
                    break bench.server.read_live().await;
                }
            }
        });
        let data = data.await;
        assert_eq!((data.step, data.values), (Step::Data, [3.0, 2.0, 0.0]));
        bench.server.answer(&data);
        second.over().await;
        owes_nothing(&bench, A).await;
        drop(stored);
    }
}

/// The newer write leaves with its link while the put's answer is still out:
/// the put asks anew once, and what it carries goes once.
#[epics_macros_rs::epics_test]
async fn a_put_asks_anew_once_for_a_write_whose_link_left() {
    for (lost, puts) in OWES {
        let links = [new_link(), new_link()];
        let (mut bench, mut results, owed) = owes_answers(&links, lost, puts).await;
        bench.links[A].detach(links[1].serial(), &crate::test_reactor());
        let mut asked = 0;
        let mut stored = Vec::new();
        while stored.len() <= puts {
            let request = bench.server.read_live().await;
            bench.server.answer(&request);
            if request.step == Step::Init {
                asked += 1;
                // Of the put given up, late.
                bench.server.answer(&owed[puts - 1]);
            }
            if request.step == Step::Data {
                stored.push(request.values[0] as usize);
                if stored.len() == puts {
                    owes_nothing(&bench, A).await;
                    for put in bench.write(&links, &[(0, A, STORED[puts])], true) {
                        results.push(put.let_go());
                    }
                }
            }
        }
        let each_once: Vec<_> = (1..=puts + 1).collect();
        assert_eq!((stored, asked), (each_once, puts + 1), "{lost:?} of {puts}");
        drop(results);
    }
}

/// Its request is its place among the channels' puts: B is processed after A
/// has the first of its values, also when more join that.
#[epics_macros_rs::epics_test]
async fn a_put_that_others_join_keeps_its_place_before_another_channels() {
    for asked in [Step::Init, Step::Get] {
        let mut bench = up(2, NEVER).await;
        let links = [(); 3].map(|()| new_link());
        let writes: [Written; 2] = [(0, A, STORED[0]), FORWARD];
        let mut results = Vec::new();
        for put in bench.write(&links, &writes, true) {
            results.push(put.let_go());
        }
        let mut out = bench
            .server
            .read_of([(A, Step::Init), (B, Step::Init)])
            .await;
        if asked == Step::Get {
            bench.server.answer(&out[0]);
            [out[0]] = bench.server.read_of([(A, Step::Get)]).await;
        }
        let joins: Written = (2, A, STORED[1]);
        assert!(bench.write(&links, &[joins], true).is_empty(), "{asked:?}");
        out.iter().for_each(|request| bench.server.answer(request));
        let sent: [_; 2] = datas(&mut bench).await;
        assert_eq!(sent.map(|(pv, _)| pv), [A, B], "{asked:?}");
        drop(results);
    }
}

/// pvxs's `~pvaLinkChannel` ends the op it has: here both.
#[epics_macros_rs::epics_test]
async fn a_channel_that_closes_ends_its_second_put_with_the_first() {
    let mut bench = up(1, NEVER).await;
    let results = two_puts(&bench).map(Task::let_go);
    let ioids = |mut requests: [Request; 2]| {
        requests.sort_by_key(|request| request.ioid);
        requests.map(|request| request.ioid)
    };
    let asked = ioids(bench.server.read_of([(A, Step::Init); 2]).await);
    bench.links[A].channel.outbox.lock().close();
    let ended = ioids(bench.server.read_of([(A, Step::Destroy); 2]).await);
    assert_eq!(ended, asked);
    owes_nothing(&bench, A).await;
    drop(results);
}

/// It was to be processed after a forward whose DATA is yet to go.
#[epics_macros_rs::epics_test]
async fn a_second_put_that_waited_for_the_first_passes_no_other() {
    let mut bench = up(2, NEVER).await;
    let links = [(); 4].map(|()| new_link());
    let puts = bench.write(&links, &[NPP, FORWARD, VALUE], true);
    let [mut first, mut other, mut second] = puts.try_into().ok().expect("each starts a put");
    for put in [&mut second, &mut other, &mut first] {
        put.ask().await;
    }
    let asked = [A, B, A].map(|pv| (pv, Step::Init));
    let [older, others, newer] = bench.server.read_of(asked).await;
    bench.server.answer(&newer);
    bench.step(Step::Get, [(A, &mut second)]).await;
    second.run().await;
    bench.server.answer(&older);
    bench.server.answer(&others);
    let puts = [(A, &mut first), (B, &mut other)];
    bench.step(Step::Get, puts).await;
    other.woken().await;
    for put in [&mut first, &mut second, &mut other] {
        put.ask().await;
    }
    let sent = datas(&mut bench).await.map(|(pv, _)| pv);
    assert_eq!(sent, [A, B, A]);
}

/// The first's DATA is out by the time another begins behind it, whose readback
/// is there before it runs again.
#[epics_macros_rs::epics_test]
async fn a_second_put_that_waited_for_the_first_stays_ahead_of_the_next() {
    let mut bench = up(1, NEVER).await;
    let links = [new_link()];
    let puts = bench.write(&links, &[NPP, VALUE], true);
    let [mut first, mut second] = puts.try_into().ok().expect("each starts a put");
    second.ask().await;
    first.ask().await;
    let [older, newer] = bench.server.read_of([(A, Step::Init); 2]).await;
    bench.server.answer(&newer);
    bench.step(Step::Get, [(A, &mut second)]).await;
    second.run().await;
    bench.server.answer(&older);
    bench.step(Step::Get, [(A, &mut first)]).await;
    first.ask().await;
    bench.server.read_of([(A, Step::Data)]).await;
    let newest: Written = (0, A, || valued(7, ProcMode::Pp));
    let puts = bench.write(&links, &[newest], true);
    let [mut third] = puts.try_into().ok().expect("it starts a put");
    for step in [Step::Init, Step::Get] {
        bench.step(step, [(A, &mut third)]).await;
    }
    third.woken().await;
    second.ask().await;
    third.ask().await;
    assert_eq!(datas(&mut bench).await, [(A, 5.0), (A, 7.0)]);
}

/// One that is only stored joins the channel's put or the second, whose request
/// the server may have answered by then.
#[epics_macros_rs::epics_test]
async fn a_write_made_since_a_put_was_asked_for_is_not_refused_with_it() {
    for (before, since) in [(&[NPP][..], NPP_3), (&[NPP, NPP], NPP)] {
        let mut bench = up(1, NEVER).await;
        let links = [(); 4].map(|()| new_link());
        for put in bench.write(&links, before, true) {
            put.let_go();
        }
        let mut inits = Vec::new();
        for _ in before {
            inits.push(bench.server.read().await);
        }
        assert!(bench.write(&links, &[since], true).is_empty());
        bench.server.refuse(&inits.pop().expect("one was asked"));
        for init in &inits {
            bench.server.answer(init);
        }
        let mut datas = 0;
        while datas < before.len() {
            let request = bench.server.read().await;
            datas += usize::from(request.step == Step::Data);
            if request.step != Step::Destroy {
                bench.server.answer(&request);
            }
        }
    }
}

/// Behind a forward too, and with another between its writes.
#[epics_macros_rs::epics_test]
async fn what_is_deferred_goes_out_in_one_data() {
    for between in [false, true] {
        let mut bench = up(2, NEVER).await;
        let write = |pv, field, staged, defer| {
            let put = bench.hand_over(pv, Writer::Link(new_link()), field, staged, defer);
            drop(put.map(Task::let_go));
        };
        let npp = || five(ProcMode::Npp, false);
        write(A, "", npp(), false);
        write(B, "", forward(), false);
        write(A, "b", npp(), true);
        if between {
            write(B, "", forward(), false);
        }
        write(A, "c", five(ProcMode::Pp, false), false);
        let mut datas = Vec::new();
        while datas.len() < 3 {
            let request = bench.server.read().await;
            if request.step == Step::Destroy {
                continue;
            }
            if request.step == Step::Data {
                datas.push((request.pv, (request.pv == A).then_some(request.fields)));
            }
            bench.server.answer(&request);
        }
        assert_eq!(datas, [(A, Some(0b10)), (B, None), (A, Some(0b1100))]);
        owes_nothing(&bench, A).await;
    }
}

async fn owed_goes_out(
    writes: &[Written],
    order: &[usize],
    back: Back,
    before: usize,
    retry: bool,
) {
    let channels = 1 + order.iter().max().unwrap();
    let mut bench = away(channels, NEVER).await;
    let links: [_; 4] = std::array::from_fn(|_| new_link());
    let mut puts = bench.write(&links, &writes[..before], retry);
    // Each channel once, a second put of it aside.
    let first = |at: &usize| !order[..*at].contains(&order[*at]);
    let created: Vec<_> = (0..order.len()).filter(first).map(|at| order[at]).collect();
    // All are out before one is answered: a reply opens the place of a put
    // that no task here fills yet, and a later CREATE_CHANNEL waits behind
    // that.
    let mut creates = Vec::new();
    match back {
        Back::Found => bench.find(created.iter().rev().copied()).await,
        Back::Creating => {
            for (at, &pv) in created.iter().enumerate() {
                bench.connect(pv).await;
                if at == 0 {
                    bench.log_in().await;
                }
                creates.push(bench.server.read().await);
            }
        }
        Back::Created => {
            bench.find(created.iter().rev().copied()).await;
            bench.log_in().await;
            for _ in &created {
                creates.push(bench.server.read().await);
            }
        }
    }
    let create = |bench: &Bench| {
        for create in &creates {
            assert_eq!(create.step, Step::Create);
            bench.server.answer(create);
        }
    };
    if back == Back::Created {
        create(&bench);
        for &pv in &created {
            let channel = bench.channel(pv).await;
            until("channel", || channel.is_active()).await;
        }
    }
    puts.extend(bench.write(&links, &writes[before..], retry));
    match back {
        Back::Found => {
            bench.log_in().await;
            bench.answer_each(Step::Create, &created).await;
        }
        Back::Creating => create(&bench),
        Back::Created => {}
    }
    puts.into_iter().rev().for_each(|put| drop(put.let_go()));
    for step in STEPS {
        bench.answer_all(step, order).await;
    }
    let circuits = bench.server.circuits.lock().len();
    assert_eq!(circuits, 1, "held back until its circuit was given up");
}

/// What a lost circuit left and what is written after it go out on the next as
/// they do on the first, and then what was `kept` back.
#[epics_macros_rs::epics_test]
async fn what_is_written_around_a_lost_circuit_goes_out_in_the_order_written() {
    const ROUND: [Written; 3] = [NPP, FORWARD, SAME_2];
    type Writes = &'static [Written];
    let goes = |lost: Writes, writes: Writes, puts: [usize; 3], kept: &'static [usize]| async move {
        let mut bench = away(2, NEVER).await;
        bench.find([A, B]).await;
        bench.log_in().await;
        bench.answer_each(Step::Create, &[A, B]).await;
        for pv in [A, B] {
            let channel = bench.channel(pv).await;
            until("channel", || channel.is_active()).await;
            bench.links[pv].channel.up();
        }
        let links: [_; 4] = std::array::from_fn(|_| new_link());
        let let_go = |puts: Vec<Task>| puts.into_iter().for_each(|put| drop(put.let_go()));
        let_go(bench.write(&links, &ROUND, true));
        for step in STEPS {
            bench.answer_all(step, &[A, B, A]).await;
        }
        for pv in [A, B] {
            let channel = &bench.links[pv].channel;
            until("the answers", || !channel.outbox.lock().owes()).await;
        }
        let before = bench.write(&links, lost, true);
        bench.server.lose(0);
        for pv in [A, B] {
            let channel = bench.channel(pv).await;
            until("the loss", || !channel.is_active()).await;
            let_go(bench.tasks(pv, |link| {
                link.channel.down(&pv_name(pv)).expect("it was up")
            }));
        }
        let_go(before);
        let_go(bench.write(&links, writes, true));
        bench.answer_all(Step::Login, &[NO_PV]).await;
        bench.answer_all(Step::Create, &[A, B]).await;
        for step in [Step::Init, Step::Get] {
            bench.answer_all(step, &puts).await;
        }
        let mut datas = Vec::new();
        while datas.len() < puts.len() + kept.len() {
            let request = bench.server.read().await;
            match request.step {
                Step::Destroy => continue,
                Step::Data => datas.push(request.pv),
                _ => {}
            }
            bench.server.answer(&request);
        }
        assert_eq!(datas, [&puts, kept].concat());
    };
    tokio::join!(
        goes(&[], &ROUND, [A, B, A], &[]),
        goes(&ROUND, &[], [A, B, A], &[]),
        goes(&ROUND, &ROUND, [A, B, A], &[]),
        goes(
            &[NPP, FORWARD, SAME_2, NPP, FORWARD, SAME_2],
            &[],
            [A, A, B],
            &[A],
        ),
        // What is written on both sides of the forward was in the second put.
        goes(&[NPP, SAME_2, NPP, FORWARD, SAME_2], &[], [A, B, A], &[]),
    );
}

/// A value to A and then a forward to B, whose server is away.
fn value_and_forward(bench: &Bench) -> [Task; 2] {
    [
        bench.start(A),
        bench.start_with(B, "", staged(QueuedPut::Forward, ProcMode::Pp, true)),
    ]
}

/// Both put again, whatever their requests on the lost circuit had come to:
/// the value's last was its DATA where `sent`.
#[epics_macros_rs::epics_test]
async fn what_a_lost_circuit_owed_goes_out_on_the_next_in_the_order_written() {
    let lost_at = |step, sent| async move {
        let mut bench = away(2, NEVER).await;
        let puts = value_and_forward(&bench);
        bench.find([B, A]).await;
        bench.log_in().await;
        let results = puts.map(Task::let_go);
        for before in [Step::Create, Step::Init, Step::Get] {
            if before == step {
                break;
            }
            bench.answer_each(before, &[A, B]).await;
        }
        let [value, _] = bench.server.read_of([(A, step), (B, step)]).await;
        if sent {
            bench.server.answer(&value);
            bench.server.read_of([(A, Step::Data)]).await;
        }
        bench.server.lose(0);
        for pv in [A, B] {
            let channel = bench.channel(pv).await;
            until("server found again", || channel.is_to_create()).await;
        }
        bench.log_in().await;
        for step in [Step::Create, Step::Init, Step::Get, Step::Data] {
            bench.answer_each(step, &[A, B]).await;
        }
        for result in results {
            done(result).await;
        }
    };
    tokio::join!(
        lost_at(Step::Create, false),
        lost_at(Step::Init, false),
        lost_at(Step::Get, false),
        lost_at(Step::Get, true),
    );
}

/// Nobody waits for the reply to another's CREATE_CHANNEL.
#[epics_macros_rs::epics_test]
async fn a_channel_that_is_not_created_holds_no_other_back() {
    for refused in [true, false] {
        let mut bench = away(2, NEVER).await;
        let [a, b] = value_and_forward(&bench).map(Task::let_go);
        bench.find([B, A]).await;
        bench.log_in().await;
        let creates = [(A, Step::Create), (B, Step::Create)];
        let [first, second] = bench.server.read_of(creates).await;
        if refused {
            bench.server.refuse(&first);
        }
        bench.server.answer(&second);
        bench.finish(B, Step::Init).await;
        done(b).await;
        if !refused {
            bench.server.answer(&first);
            bench.finish(A, Step::Init).await;
            done(a).await;
        }
    }
}

/// But a second put, up to its bound: the place of an older one whose channel
/// is not created is not open yet.
#[epics_macros_rs::epics_test]
async fn a_second_put_waits_for_an_older_ones_channel_to_be_created() {
    for refused in [false, true] {
        let (mut bench, c) = second_put_behind(C, NEVER).await;
        // absence-window: A's second INIT must not be out before C's reply.
        epics_base_rs::runtime::task::sleep(Duration::from_millis(400)).await;
        if refused {
            bench.server.refuse(&c);
        } else {
            bench.server.answer(&c);
            bench.server.read_of([(C, Step::Init)]).await;
        }
        bench.server.read_of([(A, Step::Init)]).await;
    }
}

/// A put stored to A goes out behind A's CREATE_CHANNEL, one to `older` and one
/// to be processed at A after it: `older`'s CREATE_CHANNEL, which has no reply.
async fn second_put_behind(older: usize, bound: Duration) -> (Bench, Request) {
    let mut bench = away(3, bound).await;
    let links: [_; 4] = std::array::from_fn(|_| new_link());
    let writes = [NPP, (VALUE_2.0, older, VALUE_2.2), SAME_3];
    for put in bench.write(&links, &writes, true) {
        put.let_go();
    }
    bench.find([older, A]).await;
    bench.log_in().await;
    let creates = [(A, Step::Create), (older, Step::Create)];
    let [a, create] = bench.server.read_of(creates).await;
    bench.server.answer(&a);
    bench.server.read_of([(A, Step::Init)]).await;
    (bench, create)
}

/// The bound is a tenth of the time a request waits its turn, and for each
/// CREATE_CHANNEL once.
#[epics_macros_rs::epics_test]
async fn a_second_put_waits_once_for_a_channel_that_is_never_created() {
    let start = Instant::now();
    let (mut bench, _) = second_put_behind(C, Duration::from_secs(5)).await;
    bench.server.read_of([(A, Step::Init)]).await;
    assert!(start.elapsed() >= Duration::from_millis(500));

    let went = Instant::now();
    let link = new_link();
    for _ in 0..8 {
        bench
            .write(&[link; 4], &[VALUE_2, SAME_3], true)
            .into_iter()
            .for_each(|put| drop(put.let_go()));
        // The end of the replaced put's op is its own task's to send.
        let init = bench.server.read_live().await;
        assert_eq!((init.pv, init.step), (A, Step::Init));
    }
    assert!(
        went.elapsed() < Duration::from_secs(2),
        "{:?}",
        went.elapsed()
    );
}

#[epics_macros_rs::epics_test]
async fn a_second_put_waits_for_no_channel_whose_server_is_away() {
    let nobody = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let mut bench = searching(&nobody, NEVER, 3).await;
    let links: [_; 4] = std::array::from_fn(|_| new_link());
    for put in bench.write(&links, &[NPP, VALUE_2, SAME_3], true) {
        drop(put.let_go());
    }
    bench.found(A).await;
    bench.log_in().await;
    bench.answer_each(Step::Create, &[A]).await;
    bench.answer_all(Step::Init, &[A, A]).await;
}

#[epics_macros_rs::epics_test]
async fn a_second_puts_wait_is_no_longer_for_a_channel_found_meanwhile() {
    const LATE: Duration = Duration::from_secs(4);
    let nobody = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let mut bench = searching(&nobody, LATE * 10, 3).await;
    let links: [_; 4] = std::array::from_fn(|_| new_link());
    for put in bench.write(&links, &[NPP, VALUE_2, FORWARD_2, (1, A, VALUE.2)], true) {
        drop(put.let_go());
    }
    bench.found(A).await;
    bench.log_in().await;
    bench.found(C).await;
    let creates = [(A, Step::Create), (C, Step::Create)];
    let [a, _] = bench.server.read_of(creates).await;
    // not-a-wait: most of the time A's second put has for C is to be over.
    epics_base_rs::runtime::task::sleep(LATE * 3 / 4).await;
    let found = Instant::now();
    bench.found(B).await;
    bench.server.read_of([(B, Step::Create)]).await;
    bench.server.answer(&a);
    bench.server.read_of([(A, Step::Init); 2]).await;
    assert!(found.elapsed() < LATE, "{:?}", found.elapsed());
}

/// A link that comes to a PV whose CREATE_CHANNEL has no reply has it search
/// again, and the same server answers, or another one.
#[epics_macros_rs::epics_test]
async fn a_channel_found_twice_holds_no_other_back() {
    for (elsewhere, refused) in [(false, false), (false, true), (true, false), (true, true)] {
        let nobody = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let mut bench = searching(&nobody, NEVER, 2).await;
        let [a, b] = value_and_forward(&bench).map(Task::let_go);
        bench.found(A).await;
        bench.log_in().await;
        let [create] = bench.server.read_of([(A, Step::Create)]).await;
        let mut first = elsewhere.then(|| {
            let other = Server::start(true);
            std::mem::replace(&mut bench.server, other)
        });
        let link = bench.client.connect(&pv_name(A)).exec().await.unwrap();
        bench.found(A).await;
        bench.found(B).await;
        if elsewhere {
            bench.log_in().await;
        }
        bench.answer_each(Step::Create, &[B]).await;
        bench.finish(B, Step::Init).await;
        done(b).await;

        let asked = first.as_ref().unwrap_or(&bench.server);
        if refused {
            asked.refuse(&create);
            bench.answer_each(Step::Create, &[A]).await;
        } else {
            asked.answer(&create);
            if let Some(first) = &mut first {
                std::mem::swap(first, &mut bench.server);
            }
        }
        bench.finish(A, Step::Init).await;
        done(a).await;
        drop(link);
    }
}

/// The first put is gone before any request of its channel is made, or right
/// after its CREATE_CHANNEL was.
#[epics_macros_rs::epics_test]
async fn a_put_dropped_while_the_server_is_away_holds_no_other_back() {
    for created in [true, false] {
        let mut bench = away(2, NEVER).await;
        let [value, forward] = value_and_forward(&bench);
        bench.find([B, A]).await;
        let forward = forward.let_go();
        if created {
            bench.log_in().await;
            bench.answer_each(Step::Create, &[A, B]).await;
            drop(value);
        } else {
            drop(value);
            bench.log_in().await;
            for _ in [A, B] {
                let create = bench.server.read().await;
                assert_eq!(create.step, Step::Create);
                bench.server.answer(&create);
            }
        }
        bench.finish(B, Step::Init).await;
        done(forward).await;
    }
}

/// The circuit stays, and the other channel on it.
#[epics_macros_rs::epics_test]
async fn a_put_to_a_channel_the_server_ended_holds_no_other_back() {
    let mut bench = up(2, NEVER).await;
    let channel = bench.channel(A).await;
    bench.server.destroy(A);
    until("end", || !channel.is_active()).await;
    let [_value, forward] = value_and_forward(&bench);
    let forward = forward.let_go();
    let circuits = bench.finish_each([None, Some(Step::Init)]).await;
    assert_eq!(circuits, [0, 0], "held back until its circuit was given up");
    done(forward).await;
}

/// It stays for the reply its channel waits for. The channel's end is that
/// reply, and with `retry` leaves it a value to send again.
#[epics_macros_rs::epics_test]
async fn a_put_with_nothing_to_send_holds_no_other_back_once_its_channel_is_back() {
    for (ended_first, retry) in [(true, true), (true, false), (false, true), (false, false)] {
        let mut bench = up(2, NEVER).await;
        let value = StagedPut {
            retry,
            ..five(ProcMode::Pp, false)
        };
        let mut waited = bench.start_with(A, "", value);
        for step in [Step::Init, Step::Get] {
            bench.step(step, [(A, &mut waited)]).await;
        }
        waited.ask().await;
        bench.server.read_of([(A, Step::Data)]).await;
        let channel = bench.channel(A).await;
        let end = async || {
            bench.server.destroy(A);
            until("end", || !channel.is_active()).await;
        };
        if ended_first {
            end().await;
        }
        let link = new_link();
        let left = bench
            .hand_over(A, Writer::Link(link), "b", five(ProcMode::Pp, false), false)
            .unwrap();
        bench.links[A].detach(link.serial(), &crate::test_reactor());
        let left = left.let_go();
        if !ended_first {
            end().await;
        }
        bench.connect(A).await;
        until("channel", || channel.is_active()).await;
        let b = bench.start(B).let_go();
        let waited = waited.let_go();
        let again = retry.then_some(Step::Init);
        let circuits = bench.finish_each([again, Some(Step::Init)]).await;
        assert_eq!(circuits, [0, 0], "held back until its circuit was given up");
        done(b).await;
        drop((left, waited));
    }
}

/// A put that takes in what a second link stores goes on in its own place.
#[epics_macros_rs::epics_test]
async fn a_put_keeps_its_place_as_it_takes_a_value_in() {
    for claimed in [true, false] {
        let mut bench = match claimed {
            true => up(2, NEVER).await,
            false => away(2, NEVER).await,
        };
        let link = new_link();
        let value = || five(ProcMode::Npp, false);
        let put = bench.start_with(A, "", value());
        let mut forward = bench.start_with(B, "", forward());
        if !claimed {
            bench.comes_up().await;
        }
        let another = bench.hand_over(A, Writer::Link(link), "b", value(), false);
        assert!(another.is_none());
        forward.ask().await;
        let _results = (forward.let_go(), put.let_go());
        for step in STEPS {
            bench.answer_each(step, &[A, B]).await;
        }
    }
}

/// The place of a put begun anew, as its oldest write goes, is there before
/// its task is.
#[epics_macros_rs::epics_test]
async fn a_put_begun_anew_has_its_place_at_once() {
    for claimed in [true, false] {
        let mut bench = match claimed {
            true => up(2, NEVER).await,
            false => away(2, NEVER).await,
        };
        let link = new_link();
        let value = || five(ProcMode::Npp, false);
        let older = bench.hand_over(A, Writer::Link(link), "", value(), false);
        let joins = bench.hand_over(A, Writer::Link(new_link()), "b", value(), false);
        assert!(joins.is_none());
        let mut forward = bench.start_with(B, "", forward());
        if !claimed {
            bench.comes_up().await;
        }
        let anew = bench.links[A].channel.detach(link.serial());
        drop(older);
        forward.ask().await;
        let anew = bench.tasks(A, |_| anew).into_iter();
        let _results = (forward.let_go(), Vec::from_iter(anew.map(Task::let_go)));
        for step in STEPS {
            bench.answer_each(step, &[A, B]).await;
        }
    }
}

/// The value's put is claimed, and its task stands still.
#[epics_macros_rs::epics_test]
async fn a_create_waits_for_an_older_put_of_another_channel_for_the_timeout() {
    for stands_still in [true, false] {
        let bound = match stands_still {
            true => Duration::from_millis(50),
            false => NEVER,
        };
        let mut bench = away(2, bound).await;
        let channel = bench.connect(A).await;
        bench.log_in().await;
        bench.answer_each(Step::Create, &[A]).await;
        until("channel", || channel.is_active()).await;
        let [mut value, forward] = value_and_forward(&bench);
        let forward = forward.let_go();
        let channel = bench.connect(B).await;
        until("CREATE_CHANNEL", || channel.has_made_create()).await;
        if stands_still {
            bench.answer_each(Step::Create, &[B]).await;
            bench.finish(B, Step::Init).await;
            done(forward).await;
        } else {
            value.ask().await;
            let expected = [(A, Step::Init), (B, Step::Create)];
            bench.server.read_of(expected).await;
        }
    }
}

/// Reads and answers until `circuit`'s DATAs are `N`: the channel of each and
/// its value.
async fn datas<const N: usize>(bench: &mut Bench) -> [(usize, f64); N] {
    let mut datas = Vec::new();
    while datas.len() < N {
        let request = bench.server.read().await;
        match request.step {
            Step::Destroy => continue,
            Step::Data => datas.push((request.pv, request.values[0])),
            _ => {}
        }
        bench.server.answer(&request);
    }
    datas.try_into().unwrap()
}

/// Its link goes, its put `answered` steps old, and the newer write in that put
/// was made after the other channel's.
#[epics_macros_rs::epics_test]
async fn a_write_that_goes_leaves_its_place_to_no_newer_one() {
    // Of the channel's put, or of the one behind it.
    for (behind, answered) in [(false, 0), (false, 1), (false, 2), (true, 0)] {
        let mut bench = up(2, NEVER).await;
        let link = new_link();
        let write = |bench: &Bench| {
            let npp = five(ProcMode::Npp, false);
            bench.hand_over(A, Writer::Link(link), "", npp, false)
        };
        let first = behind.then(|| write(&bench).unwrap());
        let mut put = write(&bench).unwrap();
        let mut b = bench.start(B);
        let npp = five(ProcMode::Npp, false);
        let joins = bench.hand_over(A, Writer::Link(new_link()), "b", npp, false);
        assert!(joins.is_none());
        for &step in &STEPS[..answered] {
            bench.step(step, [(A, &mut put), (B, &mut b)]).await;
        }
        bench.links[A].detach(link.serial(), &crate::test_reactor());
        let _results = (first.map(Task::let_go), put.let_go(), b.let_go());
        let order = datas::<2>(&mut bench).await.map(|(pv, _)| pv);
        assert_eq!(order, [B, A], "behind {behind}, {answered} answered");
    }
}

/// A link that writes again before each reply of the server still has its
/// values stored while it goes on, and the newest once it stops.
#[epics_macros_rs::epics_test]
async fn a_writer_faster_than_the_round_trip_has_its_values_stored() {
    for proc in [ProcMode::Pp, ProcMode::Npp] {
        let mut bench = up(1, NEVER).await;
        bench.links[A].channel.up();
        let link = new_link();
        let mut wrote = 0;
        let mut write = |bench: &Bench| {
            wrote += 1;
            let value = StagedPut {
                value: QueuedPut::Str(wrote.to_string()),
                ..five(proc, false)
            };
            let put = bench.hand_over(A, Writer::Link(link), "", value, false);
            drop(put.map(Task::let_go));
            f64::from(wrote)
        };
        write(&bench);
        let mut stored = Vec::new();
        while stored.len() < 5 {
            let request = bench.server.read().await;
            if request.step == Step::Destroy {
                continue;
            }
            if request.step == Step::Data {
                stored.push(request.values[0]);
            }
            write(&bench);
            bench.server.answer(&request);
        }
        assert!(stored.is_sorted_by(|a, b| a < b), "{proc:?}: {stored:?}");
        let newest = write(&bench);
        while stored.last() != Some(&newest) {
            let [(_, value)] = datas(&mut bench).await;
            stored.push(value);
        }
    }
}

/// A record's run: `value` is stored in A by the first link, forwarded to B by
/// the second and processed in A by the third.
fn run_of(bench: &Bench, links: &[LinkRef<'static>; 3], value: u32, retry: bool) {
    let writes = [
        (A, valued(value, ProcMode::Npp)),
        (B, forward()),
        (A, valued(value, ProcMode::Pp)),
    ];
    for (&link, (pv, staged)) in links.iter().zip(writes) {
        let staged = StagedPut { retry, ..staged };
        let puts = bench.tasks(pv, |to| {
            let written = to.hand_over(Writer::Link(link), "", staged, false);
            written.expect("the write is taken").sending
        });
        puts.into_iter().for_each(|put| drop(put.let_go()));
    }
}

/// The server's side of [`run_of`]: each DATA's channel and value and whether
/// it processes, and the puts begun, with that, that have neither sent one nor
/// ended.
#[derive(Default)]
struct Ran {
    datas: Vec<(usize, f64, bool)>,
    open: HashMap<u32, bool>,
    /// The DATAs whose replies are held back, where they are.
    held: Option<Vec<Request>>,
}

impl Ran {
    /// Reads one request, and answers it if it asks for that.
    async fn step(&mut self, bench: &mut Bench) -> bool {
        let request = bench.server.read().await;
        let ioid = request.ioid;
        let began = match request.step {
            Step::Init => self.open.insert(ioid, request.processes),
            Step::Data | Step::Destroy => self.open.remove(&ioid),
            _ => None,
        };
        if request.step == Step::Data {
            let processes = began.expect("its INIT came");
            self.datas.push((request.pv, request.values[0], processes));
        }
        match (request.step, &mut self.held) {
            (Step::Destroy, _) => return false,
            (Step::Data, Some(held)) => held.push(request),
            _ => bench.server.answer(&request),
        }
        true
    }

    /// Until the last run's, of `value`, is in: B had its value in between.
    async fn ends(&mut self, bench: &mut Bench, value: u32) {
        let value = f64::from(value);
        let stored = |data: &(usize, f64, bool)| (data.0, data.1) == (A, value);
        while self.datas.iter().filter(|data| stored(data)).count() < 2 {
            self.step(bench).await;
        }
        let first = self.datas.iter().position(stored).unwrap();
        let after = &self.datas[first..];
        assert_eq!(after.last(), Some(&(A, value, true)), "{:?}", self.datas);
        assert!(after.iter().any(|data| data.0 == B), "{:?}", self.datas);
        for data in self.held.take().into_iter().flatten() {
            bench.server.answer(&data);
        }
        while !self.open.is_empty() {
            self.step(bench).await;
        }
        for pv in [A, B] {
            owes_nothing(bench, pv).await;
        }
    }
}

fn owes_nothing(bench: &Bench, pv: usize) -> impl Future<Output = ()> {
    until("the outbox empty", move || {
        let out = bench.links[pv].channel.outbox.lock();
        out.writes.is_empty() && out.put.is_none() && out.second.is_none()
    })
}

/// However many replies come between two runs of the record, also if none is
/// one to a DATA.
#[epics_macros_rs::epics_test]
async fn a_record_that_runs_faster_than_the_round_trip_ends_in_the_order_written() {
    for (runs, answered, held) in [1, 2, 3, 20]
        .into_iter()
        .flat_map(|n| (0..6).flat_map(move |a| [(n, a, None), (n, a, Some(Vec::new()))]))
    {
        let mut bench = up(2, NEVER).await;
        let links = std::array::from_fn(|_| new_link());
        let mut ran = Ran {
            held,
            ..Ran::default()
        };
        for run in 1..=runs {
            run_of(&bench, &links, run, true);
            for _ in 0..answered {
                while !ran.step(&mut bench).await {}
            }
        }
        // It does not wait for the record to stop.
        let processed = ran.datas.iter().any(|data| data.0 == A && data.2);
        assert!(runs < 20 || answered < 2 || processed, "{:?}", ran.datas);
        ran.ends(&mut bench, runs).await;
    }
}

/// The value a forward is to read is not processed before it for a newer one
/// of its link that is itself kept back, by another value's forward.
#[epics_macros_rs::epics_test]
async fn a_newer_write_that_is_kept_back_replaces_none() {
    use ProcMode::{Npp, Pp};
    let writes: [Written; 10] = [
        (0, A, || valued(1, Pp)),
        (0, A, || valued(2, Pp)),
        (1, A, || valued(3, Npp)),
        FORWARD,
        (2, A, || valued(5, Pp)),
        FORWARD,
        (3, A, || valued(7, Npp)),
        FORWARD,
        (4, A, || valued(9, Pp)),
        (1, A, || valued(10, Npp)),
    ];
    let mut bench = up(2, NEVER).await;
    let (links, mut ran) = ([(); 5].map(|()| new_link()), Ran::default());
    for put in bench.write(&links, &writes, false) {
        drop(put.let_go());
    }
    while ran.datas.last().is_none_or(|data| data.1 != 10.0) {
        ran.step(&mut bench).await;
    }
    let mut datas = ran.datas.iter().skip_while(|data| data.1 != 3.0);
    assert!(datas.next().is_some(), "{:?}", ran.datas);
    assert_eq!(datas.next().unwrap().0, B, "{:?}", ran.datas);
}

/// What a link writes over what is kept back goes when that would have, though
/// the write itself starts no put.
#[epics_macros_rs::epics_test]
async fn a_deferred_write_over_what_is_kept_back_goes_out() {
    let mut bench = up(2, NEVER).await;
    let (links, mut ran) = (std::array::from_fn(|_| new_link()), Ran::default());
    for run in [1, 2] {
        run_of(&bench, &links, run, false);
    }
    assert!(bench.links[A].channel.outbox.lock().is_kept_back());
    let newer = valued(3, ProcMode::Pp);
    let put = bench.hand_over(A, Writer::Link(links[2]), "", newer, true);
    assert!(put.is_none());
    while ran.datas.last() != Some(&(A, 3.0, true)) {
        ran.step(&mut bench).await;
    }
    owes_nothing(&bench, A).await;
}

/// Nor does it leave behind what another link deferred before it.
#[epics_macros_rs::epics_test]
async fn a_deferred_write_over_what_is_kept_back_passes_no_older_one() {
    use ProcMode::{Npp, Pp};
    let mut bench = up(2, NEVER).await;
    let links = std::array::from_fn(|_| new_link());
    for run in [1, 2] {
        run_of(&bench, &links, run, false);
    }
    assert!(bench.links[A].channel.outbox.lock().is_kept_back());
    for (link, value) in [(new_link(), 3), (links[2], 4)] {
        let put = bench.hand_over(A, Writer::Link(link), "", valued(value, Npp), true);
        assert!(put.is_none());
    }
    for (pv, field, staged) in [(B, "", forward()), (A, "b", five(Pp, false))] {
        let put = bench.hand_over(pv, Writer::Link(new_link()), field, staged, false);
        drop(put.map(Task::let_go));
    }
    let (mut stored, mut is_last) = (Vec::new(), false);
    while !is_last {
        let request = bench.server.read().await;
        if (request.pv, request.step) == (A, Step::Data) {
            if request.fields & 0b10 != 0 {
                stored.push(request.values[0]);
            }
            is_last = request.fields & 0b100 != 0;
        }
        if request.step != Step::Destroy {
            bench.server.answer(&request);
        }
    }
    owes_nothing(&bench, A).await;
    assert_eq!(stored.last(), Some(&4.0), "{stored:?}");
}

/// Not even where the write it replaced makes it older than the put before it,
/// which is out.
#[epics_macros_rs::epics_test]
async fn what_is_kept_back_waits_for_no_answer() {
    let mut bench = away(2, Duration::from_secs(1)).await;
    let links: [_; 6] = std::array::from_fn(|_| new_link());
    let writes: [Written; 8] = [
        NPP,
        FORWARD,
        (2, A, || valued(2, ProcMode::Default)),
        (3, A, || valued(3, ProcMode::Pp)),
        (4, A, || valued(4, ProcMode::Npp)),
        FORWARD,
        (2, A, || valued(6, ProcMode::Default)),
        (5, A, || valued(7, ProcMode::Npp)),
    ];
    for put in bench.write(&links, &writes, true) {
        put.let_go();
    }
    assert!(bench.links[A].channel.outbox.lock().is_kept_back());
    bench.find([A]).await;
    bench.log_in().await;
    let (mut asked, mut stored) = (0, Vec::new());
    while stored.len() < 2 {
        let request = bench.server.read().await;
        match (request.pv, request.step) {
            (A, Step::Init) => {
                asked += 1;
                assert_eq!((asked, request.processes), (asked, asked == 2));
                if asked == 1 {
                    continue;
                }
            }
            (A, Step::Data) => stored.push(request.values[0]),
            _ => {}
        }
        if !matches!(request.step, Step::Data | Step::Destroy) {
            bench.server.answer(&request);
        }
    }
    assert_eq!(stored, [4.0, 7.0]);
}

/// The last run's processed value is staged still.
#[epics_macros_rs::epics_test]
async fn what_is_kept_back_goes_with_its_link_and_with_its_channel() {
    #[derive(Debug, PartialEq)]
    enum Gone {
        Link,
        Circuit,
        Channel,
    }
    for gone in [Gone::Link, Gone::Circuit, Gone::Channel] {
        let mut bench = up(2, NEVER).await;
        let (links, mut ran) = (std::array::from_fn(|_| new_link()), Ran::default());
        for run in [1, 2] {
            run_of(&bench, &links, run, false);
        }
        let channel = bench.links[A].channel.clone();
        assert!(channel.outbox.lock().is_kept_back());
        match gone {
            Gone::Link => {
                bench.links[A].detach(links[2].serial(), &crate::test_reactor());
                let of = |ran: &Ran, pv| {
                    let of = ran.datas.iter().filter(|data| data.0 == pv);
                    of.map(|data| (data.1, data.2)).collect::<Vec<_>>()
                };
                while of(&ran, A).len() < 2 || ran.datas.last().unwrap().0 != B {
                    ran.step(&mut bench).await;
                }
                owes_nothing(&bench, B).await;
                assert_eq!(of(&ran, A), [(1.0, false), (2.0, false)]);
            }
            Gone::Circuit => {
                let puts = bench.tasks(A, |link| link.channel.down("A").expect("it was up"));
                assert!(puts.is_empty());
            }
            Gone::Channel => channel.outbox.lock().close(),
        }
        owes_nothing(&bench, A).await;
    }
}

/// The client's second sweep takes a channel that nobody holds. A link that
/// only puts holds its own between its puts, however far apart they are.
#[epics_macros_rs::epics_test]
async fn a_link_keeps_its_channel_between_its_puts() {
    let mut server = Server::start(true);
    let client = PvaClient::builder().server_addr(server.addr);
    let client = client.timeout(NEVER).build();
    let links = PvaLinkResolver::on_client(crate::test_reactor(), client.clone());
    let link = LinkRef::new(b"T0?retry=true", Box::leak(Box::default()));
    links.ioc_building();
    LinkSet::open_link(&links, LinkHolder::new("ao", b"SRC", "OUT"), link);
    links.ioc_built();
    let first = [(NO_PV, Step::Login), (A, Step::Create)];
    for (value, opens) in [(1.0, &first[..]), (2.0, &[])] {
        let put = links.put_value(link, EpicsValue::Double(value), LinkPutOp::Plain);
        put.await.unwrap();
        for step in opens.iter().copied().chain(STEPS.map(|step| (A, step))) {
            let [request] = server.read_of([step]).await;
            server.answer(&request);
        }
        server.read_of([(A, Step::Destroy)]).await;
        client.cache_clear("").await;
    }
}
