//! A source that closes a channel ends its monitors with everything they had
//! queued: each update, then FINISH if the source had ended the subscription,
//! then DESTROY_CHANNEL. A subscription it drops after the close has not ended:
//! a client takes a FINISH for good, and searches again after a
//! DESTROY_CHANNEL alone.
//!
//! pvxs sends the one reply it had scheduled and drops the rest with the
//! channel (`servermon.cpp:115-127`), so its client can lose the last values
//! and take the end of a stream for a lost connection.
//!
//! What it still has to send does not keep the op for ever: a client that
//! spent its window without acknowledging it, one that stopped reading, and
//! the end of the connection each end it.
#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::access_security::{AccessChecked, AccessGate};
use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pv_request::{build_pv_request, build_pv_request_pipeline};
use epics_pva_rs::pvdata::encode::encode_pv_field;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, TypedScalarArray};
use epics_pva_rs::server_native::source::{MonitorOpen, RightsChanges, SubscriptionSeed};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorOptions, MonitorOutbox, MonitorRing,
    MonitorStream, MonitorUpdate, OpError, PvaServer, PvaServerConfig, RawMonitorEvent, SharedPV,
    SharedSource, SquashTail,
};
use fact_budget::FACT_BUDGET;

use crate::interop_helpers_raw_client::{INIT, ORDER, RawClient, message};

const RUNS: usize = 25;
/// A channel its source closes while it opens a monitor on it, whose producer
/// it then drops.
const CLOSES_AS_IT_OPENS: &str = "CLOSES";
/// A PV whose monitors take its updates as an upstream's bytes.
const RAW: &str = "RAW";
/// Room for every update a case posts.
const RING: usize = 64;

fn nt(value: FieldDesc) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![("value".into(), value)].into(),
    }
}

fn array_type() -> FieldDesc {
    nt(FieldDesc::ScalarArray(ScalarType::Double))
}

/// An array of `len` doubles whose first is `mark`.
fn array(mark: usize, len: usize) -> PvField {
    let mut data = vec![0.0; len.max(1)];
    data[0] = mark as f64;
    let mut s = PvStructure::new("epics:nt/NTScalarArray:1.0");
    s.fields.push((
        "value".into(),
        PvField::ScalarArrayTyped(TypedScalarArray::Double(data.into())),
    ));
    PvField::Structure(s)
}

enum Outbox {
    Decoded(MonitorOutbox<MonitorUpdate>),
    Raw(MonitorOutbox<RawMonitorEvent>),
}

impl Outbox {
    fn post(&self, value: PvField) {
        match self {
            Self::Decoded(outbox) => outbox.post(value.into(), false),
            Self::Raw(outbox) => outbox.post(raw(Some(value)), false),
        };
    }

    fn is_closed(&self) -> bool {
        match self {
            Self::Decoded(outbox) => outbox.is_closed(),
            Self::Raw(outbox) => outbox.is_closed(),
        }
    }

    /// The upstream's stream ended, or came back with another type.
    fn post_boundary(&self) {
        match self {
            Self::Decoded(outbox) => outbox.post(MonitorUpdate::type_change(), false),
            Self::Raw(outbox) => outbox.post(raw(None), false),
        };
    }
}

/// An update of an array as an upstream sent it, or its stream's boundary.
fn raw(value: Option<PvField>) -> RawMonitorEvent {
    let mut body = vec![1, 1];
    if let Some(value) = &value {
        encode_pv_field(value, &array_type(), ORDER, &mut body).unwrap();
        body.push(0);
    }
    RawMonitorEvent {
        body_bytes: body.into(),
        byte_order: ORDER,
        type_changed: value.is_none(),
        rights_changed: false,
        intro: None,
    }
}

/// One channel's monitor as its source holds it.
struct Open {
    outbox: Outbox,
    /// Held by the subscription; gone once the server drops it.
    alive: std::sync::Weak<()>,
}

struct Rings {
    controls: Mutex<HashMap<Vec<u8>, ChannelControl>>,
    monitors: Mutex<HashMap<Vec<u8>, Open>>,
    gate: AccessGate,
}

impl Rings {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            controls: Mutex::default(),
            monitors: Mutex::default(),
            gate: AccessGate::open(),
        })
    }

    fn monitor(&self, pv: &str) -> Open {
        let mut monitors = self.monitors.lock().unwrap();
        monitors.remove(pv.as_bytes()).expect("a monitor")
    }

    fn close(&self, pv: &str) {
        self.controls.lock().unwrap()[pv.as_bytes()].close();
    }

    /// A new monitor of `name`, kept for the case unless its channel closes
    /// as it opens.
    fn open<T: SquashTail + Send + 'static>(
        &self,
        name: &[u8],
        outbox: fn(MonitorOutbox<T>) -> Outbox,
    ) -> MonitorStream<T> {
        let (sender, ring) = MonitorRing::bounded(RING);
        let held = Arc::new(());
        let open = Open {
            outbox: outbox(sender),
            alive: Arc::downgrade(&held),
        };
        if name == CLOSES_AS_IT_OPENS.as_bytes() {
            self.close(CLOSES_AS_IT_OPENS);
        } else {
            self.monitors.lock().unwrap().insert(name.to_vec(), open);
        }
        MonitorStream::Ring(ring.holding(held))
    }
}

impl ChannelSource for Rings {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(array_type())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(array(0, 1))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        Ok(Some(SubscriptionSeed {
            initial: Some(array(0, 1).into()),
            updates: self.open(checked.pv_name().as_bytes(), Outbox::Decoded),
            on_start: None,
            rights: RightsChanges::InStream { stale_check: false },
            judge: None,
        }))
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        (name == RAW.as_bytes()).then(|| self.open(name, Outbox::Raw))
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        let mut controls = self.controls.lock().unwrap();
        controls.insert(name.to_vec(), channel.clone());
    }
}

/// One frame a client reads of its channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Update(usize),
    Finish,
    Destroyed,
    Echo,
    /// The reply to a monitor's INIT.
    Opened,
}

struct Client {
    raw: RawClient,
    codec: PvaCodec,
}

impl Client {
    async fn connect(server: &PvaServer) -> Self {
        Self {
            raw: RawClient::connect(server.tcp_addr()).await,
            codec: PvaCodec::new(),
        }
    }

    /// Open `pv` as channel `id` with a started monitor of ioid `id`, and read
    /// its first update. `window` is the monitor's, if it has one.
    async fn monitor(&mut self, id: u32, pv: &str, window: Option<u32>) {
        let sid = self.raw.create_channel(id, pv).await;
        let request = match window {
            Some(window) => build_pv_request_pipeline(&["value"], window, false),
            None => build_pv_request(false),
        };
        let init = self.codec.build_monitor_init(sid, id, &request, window);
        self.raw.write(&init).await;
        while self.next().await != (id, Seen::Opened) {}
        let start = self.codec.build_monitor_start(sid, id);
        self.raw.write(&start).await;
        while self.next().await != (id, Seen::Update(0)) {}
    }

    /// The next frame and the channel it is of.
    async fn next(&mut self) -> (u32, Seen) {
        loop {
            let frame = self.raw.poll(FACT_BUDGET).await.expect("a live circuit");
            let (cmd, p) = frame.expect("a frame");
            let word = |at: usize| p.get(at..at + 4).map(|b| b.try_into().unwrap());
            let id = |at| u32::from_le_bytes(word(at).unwrap());
            return match Command::from_code(cmd) {
                Some(Command::Monitor) if p[4] & INIT != 0 => (id(0), Seen::Opened),
                Some(Command::Monitor) if p[4] & 0x10 != 0 => (id(0), Seen::Finish),
                Some(Command::Monitor) => {
                    let array = 6 + usize::from(p[5]);
                    let data = array + if p[array] == 0xFE { 5 } else { 1 };
                    let mark = f64::from_le_bytes(p[data..data + 8].try_into().unwrap());
                    (id(0), Seen::Update(mark as usize))
                }
                Some(Command::DestroyChannel) => (id(4), Seen::Destroyed),
                Some(Command::Echo) => (0, Seen::Echo),
                _ => continue,
            };
        }
    }

    /// What channel `id` gets through its DESTROY_CHANNEL, and after it up to
    /// the reply of an ECHO sent then.
    async fn read_to_the_end_of(&mut self, id: u32) -> Vec<Seen> {
        let mut seen = Vec::new();
        while seen.last() != Some(&Seen::Destroyed) {
            let (of, frame) = self.next().await;
            if of == id {
                seen.push(frame);
            }
        }
        let echo = message(Command::Echo, &[]);
        self.raw.write(&echo).await;
        loop {
            match self.next().await {
                (_, Seen::Echo) => return seen,
                (of, frame) if of == id => seen.push(frame),
                _ => {}
            }
        }
    }
}

/// Run `case` with a server of its own, on one worker and on four.
fn at_each_worker_count<F: Future<Output = ()>>(case: impl Fn(Arc<Rings>, PvaServer) -> F) {
    for workers in [1, 4] {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(workers)
            .enable_all()
            .build()
            .expect("runtime");
        let source = Rings::new();
        rt.block_on(async {
            let server = PvaServer::isolated(source.clone()).expect("server");
            case(source, server).await;
        });
    }
}

/// When a source drops the subscription of a channel it closes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dropped {
    BeforeTheClose,
    /// After the close, but the source had queued the stream's boundary.
    BehindABoundary,
    AfterTheClose,
    /// Handed to the case, which outlives the channel.
    Kept,
}

/// `count` updates of `len` doubles queued at once and the channel closed, from
/// a task of the server's runtime.
async fn post_and_close(
    source: &Arc<Rings>,
    pv: &'static str,
    count: usize,
    len: usize,
    dropped: Dropped,
) -> Option<Open> {
    let source = source.clone();
    let act = move || {
        let open = source.monitor(pv);
        for mark in 1..=count {
            open.outbox.post(array(mark, len));
        }
        if dropped == Dropped::BehindABoundary {
            open.outbox.post_boundary();
        }
        let open = (dropped != Dropped::BeforeTheClose).then_some(open);
        source.close(pv);
        open.filter(|_| dropped == Dropped::Kept)
    };
    tokio::spawn(async move { act() })
        .await
        .expect("the source")
}

fn posted(count: usize, dropped: Dropped) -> Vec<Seen> {
    let mut seen: Vec<_> = (1..=count).map(Seen::Update).collect();
    let ended = matches!(dropped, Dropped::BeforeTheClose | Dropped::BehindABoundary);
    seen.extend(ended.then_some(Seen::Finish));
    seen.push(Seen::Destroyed);
    seen
}

#[test]
fn every_queued_update_and_the_finish_go_out_ahead_of_the_close() {
    at_each_worker_count(|source, server| async move {
        let mut client = Client::connect(&server).await;
        let mut id = 0;
        for (pv, dropped) in [
            ("DUT", Dropped::BeforeTheClose),
            ("DUT", Dropped::BehindABoundary),
            (RAW, Dropped::BehindABoundary),
            ("DUT", Dropped::AfterTheClose),
            ("DUT", Dropped::Kept),
        ] {
            for (count, run) in [0, 1, 3]
                .iter()
                .flat_map(|&n| (0..RUNS).map(move |r| (n, r)))
            {
                id += 1;
                client.monitor(id, pv, None).await;
                let _open = post_and_close(&source, pv, count, 1, dropped).await;
                assert_eq!(
                    client.read_to_the_end_of(id).await,
                    posted(count, dropped),
                    "{pv} {dropped:?}, run {run}"
                );
            }
        }
    });
}

/// The client reads no error for the monitor either, which it would take for
/// good as well.
#[test]
fn a_monitor_that_opens_on_a_closed_channel_goes_with_it() {
    at_each_worker_count(|_source, server| async move {
        let mut client = Client::connect(&server).await;
        for id in 1..=RUNS as u32 {
            let sid = client.raw.create_channel(id, CLOSES_AS_IT_OPENS).await;
            let request = build_pv_request(false);
            let init = client.codec.build_monitor_init(sid, id, &request, None);
            client.raw.write(&init).await;
            assert_eq!(client.read_to_the_end_of(id).await, [Seen::Destroyed]);
        }
    });
}

/// The clients of a removed PV come back once its name does, also if whoever
/// removed it then closes the PV.
#[test]
fn a_removed_pv_that_is_then_closed_ends_no_monitor() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(4)
        .enable_all()
        .build()
        .expect("runtime");
    rt.block_on(async {
        let desc = nt(FieldDesc::ScalarArray(ScalarType::Double));
        let source = Arc::new(SharedSource::new());
        let server = PvaServer::isolated(source.clone()).expect("server");
        let mut client = Client::connect(&server).await;
        for id in 1..=RUNS as u32 {
            let pv = SharedPV::new();
            pv.open(desc.clone(), array(0, 1)).expect("the PV opens");
            source.add("DUT", pv);
            client.monitor(id, "DUT", None).await;
            let source = source.clone();
            tokio::spawn(async move { source.remove("DUT").expect("the PV").close() })
                .await
                .expect("the owner");
            assert_eq!(client.read_to_the_end_of(id).await, [Seen::Destroyed]);
        }
    });
}

/// Eight updates of 256 KiB are more than the writer takes in one pass, and a
/// neighbour on the connection always has another one ready.
#[test]
fn a_long_queue_goes_out_beside_a_monitor_that_is_never_idle() {
    at_each_worker_count(|source, server| async move {
        let mut client = Client::connect(&server).await;
        client.monitor(1, "NEIGHBOUR", None).await;
        let neighbour = source.monitor("NEIGHBOUR");
        let flood = tokio::spawn(async move {
            while !neighbour.outbox.is_closed() {
                neighbour.outbox.post(array(9, 32 * 1024));
                tokio::task::yield_now().await;
            }
        });
        for id in 2..=5 {
            client.monitor(id, "DUT", None).await;
            let dropped = Dropped::BeforeTheClose;
            post_and_close(&source, "DUT", 8, 32 * 1024, dropped).await;
            assert_eq!(client.read_to_the_end_of(id).await, posted(8, dropped));
        }
        while client.next().await != (1, Seen::Update(9)) {}
        drop(client);
        flood.await.expect("the neighbour's source");
    });
}

/// What is queued past a window the client has spent goes with the channel, as
/// no acknowledgement will come for it.
#[test]
fn a_close_past_a_spent_window_waits_for_no_acknowledgement() {
    at_each_worker_count(|source, server| async move {
        let mut client = Client::connect(&server).await;
        for id in 1..=RUNS as u32 {
            client.monitor(id, "DUT", Some(2)).await;
            let alive = source.monitors.lock().unwrap()[&b"DUT"[..]].alive.clone();
            let _open = post_and_close(&source, "DUT", 3, 1, Dropped::Kept).await;
            assert_eq!(
                client.read_to_the_end_of(id).await,
                [Seen::Update(1), Seen::Destroyed]
            );
            assert!(alive.upgrade().is_none(), "the subscription is gone");
        }
    });
}

#[derive(Debug, Clone, Copy)]
enum Stuck {
    StopsReading,
    Leaves,
    ServerGone,
}

#[test]
fn a_connection_that_ends_takes_a_monitor_still_sending_with_it() {
    for stuck in [Stuck::StopsReading, Stuck::Leaves, Stuck::ServerGone] {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("runtime");
        rt.block_on(async {
            let source = Rings::new();
            let hour = Duration::from_secs(3600);
            let config = PvaServerConfig {
                idle_timeout: hour,
                send_timeout: match stuck {
                    Stuck::StopsReading => Duration::from_millis(200),
                    Stuck::Leaves | Stuck::ServerGone => hour,
                },
                ..PvaServerConfig::isolated()
            };
            let server = PvaServer::start(source.clone(), config).expect("server");
            let mut client = Client::connect(&server).await;
            client.monitor(1, "DUT", None).await;
            let alive = source.monitors.lock().unwrap()[&b"DUT"[..]].alive.clone();
            // More than the sockets between them hold.
            post_and_close(&source, "DUT", RING, 256 * 1024, Dropped::BeforeTheClose).await;
            // What stops reading may be given up before this task runs again.
            if !matches!(stuck, Stuck::StopsReading) {
                assert_eq!(client.next().await, (1, Seen::Update(1)));
                assert!(alive.upgrade().is_some(), "there is more to send");
            }
            let (client, server) = match stuck {
                Stuck::StopsReading => (Some(client), Some(server)),
                Stuck::Leaves => {
                    drop(client);
                    (None, Some(server))
                }
                Stuck::ServerGone => {
                    drop(server);
                    (Some(client), None)
                }
            };
            let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
            while alive.upgrade().is_some() {
                assert!(
                    tokio::time::Instant::now() < deadline,
                    "{stuck:?}: it stayed"
                );
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            drop((client, server));
        });
    }
}
