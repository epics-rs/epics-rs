//! A pvxs client sends a put or RPC again when its channel closes ahead of
//! the answer. A gateway that ends a channel itself, on a pvlist reload or an
//! operator's flush or drop, has what runs upstream answered first and starts
//! nothing more on the channel, so each put and RPC runs once. So does one
//! whose upstream is lost while it runs: its client is told.
#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::SocketAddr;
use std::sync::{Arc, Mutex};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Period, Reactor};
use epics_base_rs::server::access_security::AccessChecked;
use epics_base_rs::types::RecordName;
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_bridge_rs::pvlist::{PvListSyntax, parse_pvlist};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::ConnectHandle;
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorStream, OpError, PvaServer,
    PvaServerConfig,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::oneshot;

use super::pva_gateway::CuttableProxy;

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn value(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(v)));
    PvField::Structure(s)
}

/// An operation running upstream, until the test answers it.
struct Running {
    what: String,
    channel: ChannelControl,
    answer: oneshot::Sender<f64>,
}

/// An upstream that serves every `US:` name and runs each PUT and RPC until
/// the test answers it.
struct Held {
    running: mpsc::UnboundedSender<Running>,
    /// The channel opened last: an operation's own, as its gateway's hold of
    /// the name is there before it.
    newest: Mutex<Option<ChannelControl>>,
}

impl Held {
    fn start() -> (PvaServer, mpsc::UnboundedReceiver<Running>) {
        let (tx, running) = mpsc::unbounded_channel();
        let held = Self {
            running: tx,
            newest: Mutex::default(),
        };
        let server = PvaServer::start(Arc::new(held), PvaServerConfig::isolated());
        (server.expect("upstream"), running)
    }

    async fn run(&self, op: &str, checked: &AccessChecked) -> Result<f64, OpError> {
        let (answer, answered) = oneshot::channel();
        let what = format!("{op} {}", checked.pv_name());
        let channel = self.newest.lock().unwrap().clone().expect("its channel");
        let running = Running {
            what,
            channel,
            answer,
        };
        self.running.send(running).expect("a test");
        answered
            .await
            .map_err(|_| OpError::failed("the test is over"))
    }
}

impl ChannelSource for Held {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name.starts_with(b"US:")
    }
    fn notify_channel_open(&self, _: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        *self.newest.lock().unwrap() = Some(channel.clone());
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(value(0.0))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("unchecked"))
    }
    async fn put_value_checked(
        &self,
        checked: AccessChecked,
        _: PvField,
        _: ChannelContext,
    ) -> Result<(), OpError> {
        self.run("PUT", &checked).await.map(drop)
    }
    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        _: FieldDesc,
        _: PvField,
        _: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        let v = self.run("RPC", &checked).await?;
        Ok(RpcReply::from((desc(), value(v))))
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

const NAME: &str = "GW:N";
const TO_OLD: &str = "GW:N ALIAS US:OLD\n";
const TO_NEW: &str = "GW:N ALIAS US:NEW\n";

fn reload(gw: &PvaGateway, text: &str) {
    let list = parse_pvlist(text, PvListSyntax::P4P).expect("pvlist parses");
    gw.source().set_pvlist(Some(Arc::new(list)));
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    Reload,
    Flush,
    Drop,
}

impl End {
    const ALL: [Self; 3] = [Self::Reload, Self::Flush, Self::Drop];

    async fn of(self, gw: &PvaGateway) {
        match self {
            Self::Reload => reload(gw, TO_NEW),
            Self::Flush => assert_eq!(gw.cache().flush().await, 1),
            Self::Drop => assert!(gw.cache().drop_entry("US:OLD").await),
        }
    }

    /// The upstream name of what the client asks for next.
    fn then_on(self) -> &'static str {
        if self == Self::Reload {
            "US:NEW"
        } else {
            "US:OLD"
        }
    }
}

fn client(addr: SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .user("alice")
        .timeout(FACT_BUDGET)
        .build()
}

struct Case {
    _upstream: PvaServer,
    gw: PvaGateway,
    ds: PvaClient,
    running: mpsc::UnboundedReceiver<Running>,
}

impl Case {
    fn new() -> Self {
        let (upstream, running) = Held::start();
        let addr = upstream.tcp_addr();
        Self::to(addr, upstream, running)
    }

    /// The gateway's upstream is reached at `addr`.
    fn to(
        addr: SocketAddr,
        upstream: PvaServer,
        running: mpsc::UnboundedReceiver<Running>,
    ) -> Self {
        let cfg = PvaGatewayConfig {
            upstream_client: Some(Arc::new(client(addr))),
            server_config: PvaServerConfig::isolated(),
            cleanup_interval: Period::new(FACT_BUDGET).unwrap(),
            connect_timeout: FACT_BUDGET,
            max_cache_entries: 1024,
            max_subscribers: 1024,
            control_prefix: None,
            read_only: false,
            acl: None,
            audit: None,
            control_acf_path: None,
            control_reload_acf_path: None,
            policy: Default::default(),
            putlog: None,
            inp_client: None,
        };
        let gw = PvaGateway::start(&Reactor::current().expect("a runtime"), cfg).expect("gateway");
        reload(&gw, TO_OLD);
        let ds = client(SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)));
        Self {
            _upstream: upstream,
            gw,
            ds,
            running,
        }
    }

    /// The next operation the upstream runs.
    async fn next(&mut self) -> Running {
        tokio::time::timeout(FACT_BUDGET, self.running.recv())
            .await
            .expect("nothing ran upstream")
            .expect("the upstream is there")
    }

    /// Until the client's channel, which `down` watches, has closed.
    async fn end_and_close(&self, end: End, down: &mut mpsc::UnboundedReceiver<()>) {
        end.of(&self.gw).await;
        tokio::time::timeout(FACT_BUDGET, down.recv())
            .await
            .expect("the gateway left the channel open");
    }

    /// A channel of its own on [`NAME`] with nothing running, reported to the
    /// receiver as it closes.
    async fn idle_channel(&self) -> ((PvaClient, ConnectHandle), mpsc::UnboundedReceiver<()>) {
        let ds = client(SocketAddr::from((
            [127, 0, 0, 1],
            self.gw.report().tcp_port,
        )));
        let (up_tx, mut up) = mpsc::unbounded_channel();
        let (down_tx, down) = mpsc::unbounded_channel();
        let handle = ds
            .connect(NAME)
            .on_connect(move || {
                let _ = up_tx.send(());
            })
            .on_disconnect(move || {
                let _ = down_tx.send(());
            })
            .exec()
            .await
            .expect("connect");
        tokio::time::timeout(FACT_BUDGET, up.recv())
            .await
            .expect("the idle channel never connected");
        ((ds, handle), down)
    }
}

fn number(reply: &PvField) -> Option<f64> {
    let PvField::Structure(s) = reply else {
        return None;
    };
    match s.get_field("value")? {
        PvField::Scalar(ScalarValue::Double(v)) => Some(*v),
        _ => None,
    }
}

/// The client gets the answer of the one run, and what it asks for after the
/// gateway ended its channel runs once too, on the name's present upstream.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_or_rpc_running_upstream_runs_once() {
    for end in End::ALL {
        for op in ["PUT", "RPC"] {
            let mut case = Case::new();
            let ds = case.ds.clone();
            let start = |v: f64| {
                let ds = ds.clone();
                tokio::spawn(async move {
                    if op == "PUT" {
                        ds.pvput(NAME, &v.to_string()).await.map(|_| None)
                    } else {
                        let reply = ds.pvrpc(NAME, &desc(), &value(v)).await;
                        reply.map(|r| number(&r.into_value()?.1))
                    }
                })
            };
            let (_idle, mut down) = case.idle_channel().await;
            let first = start(1.0);
            let ran = case.next().await;
            assert_eq!(ran.what, format!("{op} US:OLD"), "{end:?}");

            case.end_and_close(end, &mut down).await;
            let mut second = start(2.0);
            ran.answer.send(10.0).expect("the first is still running");
            let answer = first.await.unwrap();
            let own = (op == "RPC").then_some(10.0);
            assert_eq!(answer.expect("the first"), own, "{end:?} {op}");

            let ran = tokio::select! {
                ran = case.next() => ran,
                // An RPC opened on the old channel ahead of its end: it was
                // sent there, and not run.
                told = &mut second, if op == "RPC" && end == End::Reload => {
                    let told = told.unwrap();
                    assert!(matches!(told, Err(PvaError::Disconnected)), "{told:?}");
                    second = start(2.0);
                    case.next().await
                }
            };
            assert_eq!(ran.what, format!("{op} {}", end.then_on()), "{end:?}");
            ran.answer.send(20.0).expect("the second is still running");
            let answer = second.await.unwrap();
            let own = (op == "RPC").then_some(20.0);
            assert_eq!(answer.expect("the second"), own, "{end:?} {op}");
            assert!(case.running.try_recv().is_err(), "{end:?} {op} ran again");
        }
    }
}

/// A put on a held session is answered; the session is spent once its channel
/// has closed, and says of the next put that nothing went out.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_running_on_a_held_session_is_answered() {
    use epics_pva_rs::client_native::ops_v2::PutError;
    for end in End::ALL {
        let mut case = Case::new();
        let (_idle, mut down) = case.idle_channel().await;
        let mut session = case.ds.pvput_open(NAME, None).await.expect("session");
        let mut leaf = BitSet::new();
        leaf.set(1);
        let put = tokio::spawn(async move {
            let first = session.put(&value(1.0), &leaf).await;
            let second = session.put(&value(2.0), &leaf).await;
            (first, second)
        });
        let ran = case.next().await;
        assert_eq!(ran.what, "PUT US:OLD", "{end:?}");
        case.end_and_close(end, &mut down).await;
        ran.answer.send(0.0).expect("the put is still running");
        let (first, second) = tokio::time::timeout(FACT_BUDGET, put)
            .await
            .expect("the session got no answer")
            .unwrap();
        first.unwrap_or_else(|e| panic!("{end:?}: {e:?}"));
        assert!(
            matches!(second, Err(PutError::NotSent(_) | PutError::Sent(_))),
            "{end:?}: {second:?}"
        );
        assert!(case.running.try_recv().is_err(), "{end:?} ran again");
    }
}

/// The client is told, by the gateway unless the loss ended its channel first.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_or_rpc_whose_upstream_is_lost_runs_once() {
    const TOLD: &str = "remote error: Error: channel disconnected after the command was sent; \
                        it is not known whether it was executed";
    for (op, circuit) in [("PUT", false), ("RPC", false), ("PUT", true), ("RPC", true)] {
        let (upstream, running) = Held::start();
        let proxy = CuttableProxy::start(upstream.tcp_addr()).await;
        let mut case = Case::to(proxy.addr, upstream, running);
        let ds = case.ds.clone();
        let start = |v: f64| {
            let ds = ds.clone();
            tokio::spawn(async move {
                if op == "PUT" {
                    ds.pvput(NAME, &v.to_string()).await
                } else {
                    ds.pvrpc(NAME, &desc(), &value(v)).await.map(drop)
                }
            })
        };
        let first = start(1.0);
        let lost = case.next().await;
        assert_eq!(lost.what, format!("{op} US:OLD"));
        if circuit {
            proxy.cut();
        } else {
            lost.channel.close();
        }
        let told = first.await.unwrap().expect_err("nobody answered it");
        let ended_first = circuit && matches!(told, PvaError::Disconnected);
        assert!(ended_first || told.to_string() == TOLD, "{op}: {told}");

        let mut second = start(2.0);
        let ran = tokio::select! {
            ran = case.next() => ran,
            // The gateway may tell the loss before it closes the channel for
            // it: an RPC sent in between ends with the channel.
            told = &mut second, if op == "RPC" && circuit => {
                let told = told.unwrap();
                assert!(matches!(told, Err(PvaError::Disconnected)), "{told:?}");
                second = start(2.0);
                case.next().await
            }
        };
        ran.answer.send(2.0).expect("still running");
        second.await.unwrap().expect("the second");
        assert!(case.running.try_recv().is_err(), "{op} ran again");
    }
}
