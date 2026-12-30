//! A PV that takes another type while a client creates its channel, or opens
//! a monitor on it: what the client reads, writes or monitors through the
//! channel it ends up with is of the new type. pvxs keeps no type on a
//! channel, so an op gets the one of the opening its channel is attached to
//! (`sharedpv.cpp:285-313,392-416`).
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{
    AccessChecked, MonitorOpen, RightsChanges, SourceRead, SubscriptionSeed,
};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorOptions, MonitorStream, MonitorUpdate,
    OpError, PvaServer, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

pub(crate) const PV: &str = "TYPE:CHANGES";
pub(crate) const NEW: &str = "second";

fn nt(value: ScalarValue) -> (FieldDesc, PvField) {
    let desc = NTScalar::new(match value {
        ScalarValue::String(_) => ScalarType::String,
        _ => ScalarType::Double,
    })
    .build();
    let mut nt = default_value_for(&desc);
    let PvField::Structure(s) = &mut nt else {
        panic!("NTScalar is a structure");
    };
    s.set("value", PvField::Scalar(value));
    (desc, nt)
}

fn value_of(nt: &PvField) -> ScalarValue {
    match nt {
        PvField::Structure(s) => match s.get_field("value") {
            Some(PvField::Scalar(v)) => v.clone(),
            other => panic!("no scalar value: {other:?}"),
        },
        other => panic!("not a structure: {other:?}"),
    }
}

fn mailbox(value: ScalarValue) -> SharedPV {
    let pv = SharedPV::build_mailbox();
    let (desc, value) = nt(value);
    pv.open(desc, value).expect("open");
    pv
}

/// When the PV changes type.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum During {
    /// The channel is found and not attached yet.
    Create,
    /// The type is read for the monitor's INIT: the old PV goes before, the
    /// new one comes after.
    AroundTypeRead,
    /// The monitor's INIT is read and its subscription not opened yet.
    BeforeOpen,
    /// The old PV goes before the subscription opens, the new one comes after.
    AroundOpen,
    /// The monitor has delivered its first value.
    Running,
}

/// How the PV changes from [`ScalarType::Double`] to [`ScalarType::String`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum How {
    Reopened,
    Replaced,
}

/// A [`SharedSource`] whose PV changes type once.
pub(crate) struct Changing {
    pvs: SharedSource,
    during: During,
    change: Mutex<Option<How>>,
}

impl Changing {
    pub(crate) fn new(during: During, how: How) -> Self {
        let pvs = SharedSource::new();
        pvs.add(PV, mailbox(ScalarValue::Double(1.0)));
        Self {
            pvs,
            during,
            change: Mutex::new(Some(how)),
        }
    }

    fn take_old(&self, step: During) -> Option<How> {
        if step != self.during {
            return None;
        }
        let how = self.change.lock().take()?;
        match how {
            How::Reopened => self.pvs.get(PV).expect("the PV is served").close(),
            How::Replaced => drop(self.pvs.remove(PV).expect("the PV is served")),
        }
        Some(how)
    }

    fn serve_new(&self, how: How) {
        let new = ScalarValue::String(NEW.into());
        match how {
            How::Reopened => {
                let (desc, value) = nt(new);
                let pv = self.pvs.get(PV).expect("the PV is served");
                pv.open(desc, value).expect("open again");
            }
            How::Replaced => self.pvs.add(PV, mailbox(new)),
        }
    }
}

impl ChannelSource for Changing {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.pvs.list_pvs()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.pvs.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.pvs.get_introspection(name).await
    }
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        let old = self.take_old(During::AroundTypeRead);
        let read = self.pvs.await_introspection(name, ctx);
        if let Some(how) = old {
            self.serve_new(how);
        }
        read.await
    }
    /// The last call CREATE_CHANNEL makes before it attaches the channel.
    async fn channel_report_info(&self, _: &[u8], _: ChannelContext) -> Option<String> {
        if let Some(how) = self.take_old(During::Create) {
            self.serve_new(how);
        }
        None
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pvs.get_value(name).await
    }
    async fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.pvs.read_checked(checked, ctx).await
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        self.pvs.put_value(name, value).await
    }
    async fn put_delta_checked(
        &self,
        checked: AccessChecked,
        desc: Arc<FieldDesc>,
        changed: BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        self.pvs
            .put_delta_checked(checked, desc, changed, delta, ctx)
            .await
    }
    async fn is_writable(&self, name: &[u8]) -> bool {
        self.pvs.is_writable(name).await
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.pvs.subscribe(name).await
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        if let Some(how) = self.take_old(During::BeforeOpen) {
            self.serve_new(how);
        }
        let old = self.take_old(During::AroundOpen);
        let open = self.pvs.subscribe_seeded(checked, ctx, opts).await;
        if let Some(how) = old {
            self.serve_new(how);
        }
        open
    }
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        self.pvs.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        self.pvs.notify_channel_close(name, ctx, channel);
    }
}

/// The value of each of the first `n` updates a monitor of `source` delivers.
async fn monitored<S: ChannelSource + 'static>(source: Arc<S>, n: usize) -> Vec<ScalarValue> {
    let server = PvaServer::isolated(source).expect("isolated server");
    let client = server.client_config();
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor = client.pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
        if let MonitorEvent::Data { value, .. } = event {
            let _ = tx.send(value_of(&value));
        }
    });
    let updates = async {
        let mut seen = Vec::new();
        while seen.len() < n {
            seen.push(rx.recv().await.expect("the monitor runs"));
        }
        seen
    };
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("the monitor ended: {end:?}"),
            seen = updates => seen,
        }
    })
    .await
    .expect("the monitor's updates")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_get_and_a_put_follow_a_type_changed_during_the_create() {
    for how in [How::Reopened, How::Replaced] {
        let source = Arc::new(Changing::new(During::Create, how));
        let server = PvaServer::isolated(source.clone()).expect("isolated server");
        let client = server.client_config();
        let got = tokio::time::timeout(FACT_BUDGET, client.pvget(PV))
            .await
            .unwrap_or_else(|_| panic!("{how:?}: the GET timed out"))
            .unwrap_or_else(|e| panic!("{how:?}: GET: {e}"));
        assert_eq!(value_of(&got), ScalarValue::String(NEW.into()), "{how:?}");

        tokio::time::timeout(FACT_BUDGET, client.pvput(PV, "third"))
            .await
            .unwrap_or_else(|_| panic!("{how:?}: the PUT timed out"))
            .unwrap_or_else(|e| panic!("{how:?}: PUT: {e}"));
        let held = source.pvs.get(PV).and_then(|pv| pv.current());
        assert_eq!(
            held.as_ref().map(value_of),
            Some(ScalarValue::String("third".into())),
            "{how:?}"
        );
    }
}

async fn a_monitor_shows_only_the_new_type(during: During) {
    for how in [How::Reopened, How::Replaced] {
        let seen = monitored(Arc::new(Changing::new(during, how)), 1).await;
        assert_eq!(seen, [ScalarValue::String(NEW.into())], "{how:?}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_follows_a_type_changed_during_the_create() {
    a_monitor_shows_only_the_new_type(During::Create).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_follows_a_type_changed_around_its_type_read() {
    a_monitor_shows_only_the_new_type(During::AroundTypeRead).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_follows_a_type_changed_before_its_open() {
    a_monitor_shows_only_the_new_type(During::BeforeOpen).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_follows_a_type_changed_around_its_open() {
    a_monitor_shows_only_the_new_type(During::AroundOpen).await;
}

/// A Double PV whose source hands out Int values.
struct IntForDouble;

impl ChannelSource for IntForDouble {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt(ScalarValue::Double(0.0)).0)
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt(ScalarValue::Int(1)).1)
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("read-only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        _: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        tx.try_send(nt(ScalarValue::Int(2)).1.into()).expect("post");
        tokio::spawn(async move { tx.closed().await });
        Ok(Some(SubscriptionSeed {
            initial: Some(nt(ScalarValue::Int(1)).1.into()),
            updates: rx.into(),
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }))
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_source_value_that_converts_is_sent_as_its_channels_type() {
    assert_eq!(
        monitored(Arc::new(IntForDouble), 2).await,
        [ScalarValue::Double(1.0), ScalarValue::Double(2.0)]
    );
}

/// A running monitor gets the new type too: the PV that goes does not end it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_running_monitor_follows_a_changed_type() {
    for how in [How::Reopened, How::Replaced] {
        for run in 0..10 {
            let source = Arc::new(Changing::new(During::Running, how));
            let server = PvaServer::isolated(source.clone()).expect("isolated server");
            let client = server.client_config();
            let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let monitor =
                client.pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
                    if let MonitorEvent::Data { value, .. } = event {
                        let _ = tx.send(value_of(&value));
                    }
                });
            let updates = async {
                let first = rx.recv().await.expect("the monitor runs");
                assert_eq!(first, ScalarValue::Double(1.0));
                let how = source.take_old(During::Running).expect("one change");
                source.serve_new(how);
                rx.recv().await.expect("the monitor runs")
            };
            let seen = tokio::time::timeout(FACT_BUDGET, async {
                tokio::select! {
                    end = monitor => panic!("{how:?}, run {run}: the monitor ended: {end:?}"),
                    seen = updates => seen,
                }
            })
            .await
            .unwrap_or_else(|_| panic!("{how:?}, run {run}: timed out"));
            assert_eq!(seen, ScalarValue::String(NEW.into()), "{how:?}, run {run}");
        }
    }
}
