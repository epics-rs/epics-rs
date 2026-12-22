//! A PV that takes another type while a client creates its channel, found and
//! not attached yet: what the client reads, writes or monitors through it is
//! of the new type. pvxs keeps no type on a channel, so an op gets the one of
//! the opening its channel is attached to (`sharedpv.cpp:285-313,392-416`).
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{AccessChecked, MonitorOpen, SourceRead};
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

/// How the PV changes from [`ScalarType::Double`] to [`ScalarType::String`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum How {
    Reopened,
    Replaced,
}

/// A [`SharedSource`] whose PV changes type once, between the resolution of
/// its first channel and the attach.
pub(crate) struct Changing {
    pvs: SharedSource,
    change: Mutex<Option<How>>,
}

impl Changing {
    pub(crate) fn new(how: How) -> Self {
        let pvs = SharedSource::new();
        pvs.add(PV, mailbox(ScalarValue::Double(1.0)));
        Self {
            pvs,
            change: Mutex::new(Some(how)),
        }
    }

    fn change(&self) {
        let new = || ScalarValue::String(NEW.into());
        match self.change.lock().take() {
            None => {}
            Some(How::Reopened) => {
                let pv = self.pvs.get(PV).expect("the PV is served");
                pv.close();
                let (desc, value) = nt(new());
                pv.open(desc, value).expect("open again");
            }
            Some(How::Replaced) => {
                self.pvs.remove(PV).expect("the PV is served");
                self.pvs.add(PV, mailbox(new()));
            }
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
        self.pvs.await_introspection(name, ctx).await
    }
    /// The last call CREATE_CHANNEL makes before it attaches the channel.
    async fn channel_report_info(&self, _: &[u8], _: ChannelContext) -> Option<String> {
        self.change();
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
        self.pvs.subscribe_seeded(checked, ctx, opts).await
    }
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        self.pvs.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        self.pvs.notify_channel_close(name, ctx, channel);
    }
}

/// The value of the first update a monitor of `source` delivers.
async fn monitored<S: ChannelSource + 'static>(source: Arc<S>) -> ScalarValue {
    let server = PvaServer::isolated(source).expect("isolated server");
    let client = server.client_config();
    let (tx, mut rx) = tokio::sync::mpsc::unbounded_channel();
    let monitor = client.pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
        if let MonitorEvent::Data { value, .. } = event {
            let _ = tx.send(value_of(&value));
        }
    });
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("the monitor ended: {end:?}"),
            seen = rx.recv() => seen.expect("the monitor runs"),
        }
    })
    .await
    .expect("the monitor's first update")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_get_and_a_put_follow_a_type_changed_during_the_create() {
    for how in [How::Reopened, How::Replaced] {
        let source = Arc::new(Changing::new(how));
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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_follows_a_type_changed_during_the_create() {
    for how in [How::Reopened, How::Replaced] {
        let seen = monitored(Arc::new(Changing::new(how))).await;
        assert_eq!(seen, ScalarValue::String(NEW.into()), "{how:?}");
    }
}
