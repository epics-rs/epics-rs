//! The wait of a scan for the answers of its CA gets: every get that was
//! sent is answered once, no second one goes out on a link before that, no
//! answer is lost to a pause or an abort, and the arrays are recorded once,
//! from complete answers.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientSubscription, Connect, Connection, GetSlot,
    InProcessEvents, IssuedGet, LinkRef, LinkSet, PutCompletion, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use tokio::sync::watch;

type ConnectionHandler = Box<dyn Fn(Connection) + Send + Sync>;

/// A PV of another IOC, three doubles, that answers while it is open.
struct Remote {
    value: Mutex<[f64; 3]>,
    open: watch::Sender<bool>,
    /// The element counts of the gets not answered yet.
    out: Arc<Mutex<Vec<u32>>>,
    fails: Mutex<usize>,
    puts: Mutex<usize>,
    connection: Mutex<Option<ConnectionHandler>>,
}

impl Remote {
    fn new() -> Self {
        Self {
            value: Mutex::new(W),
            open: watch::channel(true).0,
            out: Arc::default(),
            fails: Mutex::new(0),
            puts: Mutex::new(0),
            connection: Mutex::new(None),
        }
    }

    fn opened(&self) -> impl Future<Output = ()> + Send + 'static {
        let mut open = self.open.subscribe();
        async move {
            let _ = open.wait_for(|open| *open).await;
        }
    }

    fn connects(&self) {
        self.is(Connection::Connected(Connect {
            native_type: DbFieldType::Double,
            element_count: 3,
            access: (true, true),
        }));
    }

    /// What is out fails with it.
    fn disconnects(&self, out: usize) {
        *self.fails.lock().unwrap() = out;
        self.is(Connection::Disconnected);
        self.release();
    }

    fn is(&self, connection: Connection) {
        self.connection.lock().unwrap().as_ref().unwrap()(connection);
    }

    fn fails(&self) -> bool {
        let mut fails = self.fails.lock().unwrap();
        let failed = *fails > 0;
        *fails -= usize::from(failed);
        failed
    }

    fn hold(&self) {
        self.open.send_replace(false);
    }

    fn release(&self) {
        self.open.send_replace(true);
    }

    fn out(&self) -> Vec<u32> {
        self.out.lock().unwrap().clone()
    }
}

struct Channel(Arc<Remote>);

#[async_trait::async_trait]
impl ClientChannel for Channel {
    fn native_type(&self) -> Option<DbFieldType> {
        Some(DbFieldType::Double)
    }

    fn element_count(&self) -> Option<u32> {
        Some(3)
    }

    fn access(&self) -> (bool, bool) {
        (true, true)
    }

    fn subscribe_connection(
        &self,
        handler: ConnectionHandler,
    ) -> Result<ClientSubscription, String> {
        *self.0.connection.lock().unwrap() = Some(handler);
        self.0.connects();
        Ok(ClientSubscription::new(()))
    }

    async fn issue_get<'s>(&self, _: u16, count: u32, _: &'s mut GetSlot) -> IssuedGet<'s> {
        let remote = self.0.clone();
        let out = {
            let mut out = remote.out.lock().unwrap();
            out.push(count);
            out.len()
        };
        assert_eq!(out, 1, "a get goes out while one is unanswered");
        let value = remote.value.lock().unwrap()[..count as usize].to_vec();
        let opened = remote.opened();
        IssuedGet::Pending(Box::pin(async move {
            opened.await;
            remote.out.lock().unwrap().clear();
            if remote.fails() {
                return Err("ECA_GETFAIL".into());
            }
            Ok(Snapshot::new(
                EpicsValue::DoubleArray(value.into()),
                0,
                0,
                SystemTime::UNIX_EPOCH,
            ))
        }))
    }

    async fn subscribe(
        &self,
        _: u16,
        _: u32,
        _: u16,
        _: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        Ok(ClientSubscription::new(()))
    }

    async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
        let remote = self.0.clone();
        *remote.puts.lock().unwrap() += 1;
        let opened = remote.opened();
        Ok(Some(Box::pin(async move {
            opened.await;
            if remote.fails() {
                return Err(CaError::Disconnected.to_string());
            }
            Ok(())
        })))
    }
}

/// The other IOC, by PV name.
#[derive(Clone)]
struct Network(Arc<HashMap<String, Arc<Remote>>>);

#[async_trait::async_trait]
impl LinkSet for Network {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }

    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }

    fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
        Some(Arc::new(self.clone()))
    }
}

#[async_trait::async_trait]
impl CaClientService for Network {
    async fn create_channel(
        &self,
        name: &[u8],
        _: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let remote = self.0.get(std::str::from_utf8(name).unwrap())?;
        Some(Arc::new(Channel(remote.clone())))
    }
}

/// Every way to scan, with one array detector and with four.
const SCANS: [(&str, usize); 8] = [
    (r#"field(P1SM, "LINEAR")"#, 1),
    (r#"field(P1SM, "LINEAR")"#, 4),
    (r#"field(P1SM, "TABLE")"#, 1),
    (r#"field(P1SM, "TABLE")"#, 4),
    (r#"field(P1SM, "FLY")"#, 1),
    (r#"field(P1SM, "FLY")"#, 4),
    (r#"field(ACQT, "1D ARRAY")"#, 1),
    (r#"field(ACQT, "1D ARRAY")"#, 4),
];

/// Choices of `sscanDSTATE` and `sscanFAZE`.
const UNPACKED: f64 = 0.0;
const ARRAY_READ_WAIT: f64 = 2.0;
const ARRAY_GET_CALLBACK_WAIT: f64 = 3.0;
const SAVE_DATA_WAIT: f64 = 5.0;
const RECORD_SCALAR_DATA: f64 = 15.0;

/// `A1NV` of a link that names no PV.
const NO_PV: f64 = 1.0;
/// `D01NV` of a lost link.
const PV_NO_READ: f64 = 2.0;

const W: [f64; 3] = [7.0, 6.0, 5.0];
const NOTHING: [f64; 3] = [0.0; 3];

/// What an operator does to a scan while an answer it waits for is out.
#[derive(Clone, Copy, Debug)]
enum Act {
    Pause,
    Resume,
    Abort,
    Process,
}
use Act::*;

struct Ioc {
    db: Arc<PvDatabase>,
    remote: Network,
    detectors: usize,
    data: DbSubscription,
}

impl Ioc {
    /// Scan `S` of the remote arrays `D1`.. with the remote array-read
    /// trigger `A`.
    async fn new((mode, detectors): (&str, usize)) -> Ioc {
        let names = (1..=detectors).map(|n| format!("D{n}"));
        let remotes = names.chain(["A".into(), "E".into(), "R".into()]);
        let remote = Network(Arc::new(
            remotes.map(|n| (n, Arc::new(Remote::new()))).collect(),
        ));
        let network = remote.clone();
        let links: String = (1..=detectors)
            .map(|n| format!(r#"field(D0{n}PV, "D{n}") "#))
            .collect();
        let (name, factory) = sscan_rs::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type(name, factory)
            .register_link_type("ca", move |db| async move {
                db.register_link_set("ca", Arc::new(network)).await;
                Vec::new()
            })
            .db_string(
                &format!(
                    r#"record(ao, "M") {{ field(DRVH, "9") field(DRVL, "-9") }}
record(ao, "B") {{ field(OUT, "S.P1HR") }}
record(sscan, "S") {{
  field(NPTS, "3") {mode} field(PASM, "PRIOR POS")
  field(P1PV, "M") field(P1SP, "1") field(A1PV, "A") {links}
}}"#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let data = DbSubscription::subscribe(&db, "S.DATA").await.unwrap();
        let ioc = Ioc {
            db,
            remote,
            detectors,
            data,
        };
        for n in 1..=detectors {
            ioc.reached(&format!("D0{n}NV"), 0.0).await;
        }
        ioc.reached("P1NV", 0.0).await;
        ioc.reached("A1NV", 0.0).await;
        ioc.scan_up_to(3.0).await;
        ioc
    }

    async fn scan_up_to(&self, end: f64) {
        self.put("P1EP", EpicsValue::Double(end)).await;
        let table = vec![1.0, 2.0, end];
        self.put("P1PA", EpicsValue::DoubleArray(table.into()))
            .await;
    }

    fn remote(&self, name: &str) -> &Remote {
        &self.remote.0[name]
    }

    /// The last detector, the one the tests hold.
    fn detector(&self) -> &Remote {
        self.remote(&format!("D{}", self.detectors))
    }

    fn number(&self, field: &str) -> f64 {
        let v = self.db.get_pv(format!("S.{field}")).unwrap();
        v.to_f64().unwrap()
    }

    fn message(&self) -> String {
        self.db.get_pv("S.SMSG").unwrap().text_g().to_string()
    }

    fn read<const N: usize>(&self, field: &str) -> [f64; N] {
        match self.db.get_pv(format!("S.{field}")).unwrap() {
            EpicsValue::FloatArray(v) => std::array::from_fn(|i| f64::from(v[i])),
            EpicsValue::DoubleArray(v) => std::array::from_fn(|i| v[i]),
            other => panic!("{other:?}"),
        }
    }

    fn array(&self, detector: usize) -> [f64; 3] {
        self.read(&format!("D0{detector}DA"))
    }

    async fn until(&self, what: &str, mut holds: impl FnMut() -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !holds() {
            assert!(
                Instant::now() < deadline,
                "never {what}: FAZE {} DSTATE {} BUSY {} SMSG {}",
                self.number("FAZE"),
                self.number("DSTATE"),
                self.number("BUSY"),
                self.message(),
            );
            sleep(Duration::from_millis(2)).await;
        }
    }

    async fn reached(&self, field: &str, value: f64) {
        let what = format!("{field} {value}");
        self.until(&what, || self.number(field) == value).await;
    }

    async fn put(&self, field: &str, v: EpicsValue) {
        self.db
            .put_record_field_from_ca_no_notify("S", field, v)
            .await
            .unwrap();
    }

    async fn act(&self, acts: &[Act]) {
        for act in acts {
            match act {
                Pause => self.put("PAUS", EpicsValue::Enum(1)).await,
                Resume => self.put("PAUS", EpicsValue::Enum(0)).await,
                Abort => self.put("EXSC", EpicsValue::Short(0)).await,
                Process => self.db.process_record("S").await.unwrap(),
            }
        }
    }

    async fn waits_for(&self, link: &str) {
        let waits = format!("Waiting for {link} to connect");
        self.until(&waits, || self.message() == waits).await;
    }

    /// A client's put-callback of 1 to EXSC.
    async fn scan(&mut self) -> ProcessCompletion {
        self.announced();
        self.db
            .put_record_field_from_ca("S", "EXSC", EpicsValue::Short(1))
            .await
            .unwrap()
    }

    /// Starts a scan and holds the answer to the last detector's array get.
    async fn scan_to_the_final_get(&mut self) -> ProcessCompletion {
        let client = self.scan_to_the_array_trigger().await;
        self.detector().hold();
        self.remote("A").release();
        self.asked_for_the_arrays(3).await;
        client
    }

    async fn scan_to_the_array_trigger(&mut self) -> ProcessCompletion {
        self.remote("A").hold();
        let client = self.scan().await;
        self.reached("DSTATE", ARRAY_READ_WAIT).await;
        client
    }

    async fn asked_for_the_arrays(&self, elements: u32) {
        self.reached("DSTATE", ARRAY_GET_CALLBACK_WAIT).await;
        self.until("asked for the array", || {
            self.detector().out() == [elements]
        })
        .await;
    }

    /// Starts a scan and holds the answer to the last detector's get of the
    /// first point.
    async fn scan_to_the_first_get(&mut self) -> ProcessCompletion {
        self.detector().hold();
        let client = self.scan().await;
        self.reached("FAZE", RECORD_SCALAR_DATA).await;
        self.until("asked for the point", || self.detector().out() == [1])
            .await;
        client
    }

    /// How often the arrays were announced since the last call.
    fn announced(&mut self) -> usize {
        std::iter::from_fn(|| self.data.try_recv_event().ok())
            .filter(|e| e.value().as_value().and_then(|v| v.to_f64()) == Some(1.0))
            .count()
    }

    async fn answered(&self, client: ProcessCompletion) {
        if let ProcessCompletion::Async(done) = client {
            timeout(fact_budget::FACT_BUDGET, done)
                .await
                .expect("the client of EXSC is answered")
                .unwrap();
        }
    }

    /// The scan ends, its client is answered, and the arrays were announced
    /// once.
    async fn ends(&mut self, client: ProcessCompletion) {
        self.reached("BUSY", 0.0).await;
        self.answered(client).await;
        assert_eq!(self.announced(), 1);
    }

    /// The scan `client` asked for is refused, and ends with an abort.
    async fn refused(&mut self, client: ProcessCompletion) {
        self.reached("XSC", 0.0).await;
        self.act(&[Process]).await;
        assert_eq!(
            (self.number("BUSY"), self.number("DSTATE")),
            (1.0, UNPACKED)
        );
        self.act(&[Abort]).await;
        self.ends(client).await;
        assert_eq!((self.number("DATA"), self.number("CPT")), (1.0, 0.0));
    }

    fn arrays_are(&self, expected: [f64; 3]) {
        for n in 1..=self.detectors {
            assert_eq!(self.array(n), expected, "D0{n}DA");
        }
    }

    /// The next scan takes nothing from the one before it.
    async fn scans_again(&mut self) {
        let client = self.scan().await;
        self.ends(client).await;
        self.arrays_are(W);
    }
}

async fn in_the_final_get(acts: &[Act]) {
    for scan in SCANS {
        println!("{scan:?} {acts:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_final_get().await;
        ioc.act(acts).await;
        assert_eq!((ioc.number("BUSY"), ioc.announced()), (1.0, 0));
        ioc.detector().release();
        ioc.reached("DATA", 1.0).await;
        ioc.arrays_are(W);
        ioc.act(&[Resume]).await;
        ioc.ends(client).await;
        assert_eq!(ioc.message(), "SCAN Complete");
        ioc.scans_again().await;
    }
}

#[epics_base_rs::epics_test]
async fn a_pause_does_not_hold_the_final_get() {
    in_the_final_get(&[Pause]).await;
    in_the_final_get(&[Pause, Resume]).await;
}

#[epics_base_rs::epics_test]
async fn an_abort_waits_for_the_final_get() {
    in_the_final_get(&[Abort]).await;
    in_the_final_get(&[Pause, Abort]).await;
}

#[epics_base_rs::epics_test]
async fn a_process_does_not_end_the_final_get() {
    in_the_final_get(&[Process, Process]).await;
    in_the_final_get(&[Abort, Process]).await;
}

/// An operator's abort while a point is read: the array get waits for the
/// answer to the point's.
#[epics_base_rs::epics_test]
async fn an_abort_in_a_point_reads_the_arrays_after_it() {
    for acts in [&[Abort][..], &[Pause, Abort], &[Abort, Process]] {
        for scan in SCANS {
            println!("{scan:?} {acts:?}");
            let mut ioc = Ioc::new(scan).await;
            let client = ioc.scan_to_the_first_get().await;
            ioc.act(acts).await;
            assert_eq!((ioc.number("BUSY"), ioc.announced()), (1.0, 0));
            ioc.detector().release();
            ioc.reached("DATA", 1.0).await;
            ioc.act(&[Resume]).await;
            ioc.ends(client).await;
            let points = scan.0.contains("P1SM");
            ioc.arrays_are(if points { [W[0]; 3] } else { W });
            ioc.scans_again().await;
        }
    }
}

/// A pause while a point is read holds the scan at that point.
#[epics_base_rs::epics_test]
async fn a_pause_in_a_point_holds_the_scan() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_first_get().await;
        ioc.act(&[Pause, Process]).await;
        ioc.detector().release();
        ioc.until("answered", || ioc.detector().out().is_empty())
            .await;
        ioc.until("held", || ioc.message().contains("pause")).await;
        assert_eq!((ioc.number("BUSY"), ioc.number("CPT")), (1.0, 0.0));
        ioc.act(&[Resume]).await;
        ioc.ends(client).await;
        ioc.arrays_are(W);
        ioc.scans_again().await;
    }
}

/// `AWAIT` holds the packing of the next scan's arrays, not what a pause
/// held: a point, or the retrace of an aborted scan.
#[epics_base_rs::epics_test]
async fn a_client_saving_the_arrays_holds_only_the_next_ones() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        ioc.put("AAWAIT", EpicsValue::Enum(1)).await;
        let client = ioc.scan_to_the_final_get().await;
        ioc.act(&[Pause, Abort]).await;
        ioc.detector().release();
        ioc.reached("AWAIT", 1.0).await;
        ioc.act(&[Resume]).await;
        ioc.ends(client).await;

        let client = ioc.scan_to_the_first_get().await;
        ioc.act(&[Pause]).await;
        ioc.detector().release();
        ioc.until("held", || ioc.message().contains("pause")).await;
        ioc.act(&[Resume]).await;
        ioc.reached("DSTATE", SAVE_DATA_WAIT).await;
        ioc.act(&[Pause, Resume, Process]).await;
        assert_eq!((ioc.number("BUSY"), ioc.announced()), (1.0, 0));
        ioc.put("AWAIT", EpicsValue::Short(0)).await;
        ioc.ends(client).await;
        ioc.arrays_are(W);
    }
}

/// A second abort does not wait: the scan ends without the array that is
/// out, whose late answer is none of the next scan's.
#[epics_base_rs::epics_test]
async fn a_second_abort_ends_the_scan_without_the_array() {
    for (scan, out) in SCANS.iter().flat_map(|scan| [(*scan, 1), (*scan, 3)]) {
        println!("{scan:?} {out}");
        let mut ioc = Ioc::new(scan).await;
        let client = match out {
            1 => ioc.scan_to_the_first_get().await,
            _ => ioc.scan_to_the_final_get().await,
        };
        ioc.act(&[Abort, Abort]).await;
        ioc.ends(client).await;
        assert_eq!(ioc.array(ioc.detectors), NOTHING);
        assert_eq!(ioc.detector().out(), [out]);

        let client = ioc.scan().await;
        ioc.reached("FAZE", RECORD_SCALAR_DATA).await;
        assert_eq!(ioc.number("CPT"), 0.0);
        ioc.detector().release();
        ioc.ends(client).await;
        ioc.arrays_are(W);
    }
}

/// A scan killed before its array-read trigger is done counts the points it
/// took, none of a `1D ARRAY` scan's.
#[epics_base_rs::epics_test]
async fn a_second_abort_before_the_trigger_takes_no_array() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        ioc.remote("A").hold();
        let client = ioc.scan_to_the_first_get().await;
        ioc.act(&[Abort]).await;
        ioc.reached("DSTATE", ARRAY_READ_WAIT).await;
        ioc.act(&[Abort]).await;
        ioc.ends(client).await;
        assert_eq!(ioc.number("CPT"), 0.0);
        ioc.remote("A").release();
        ioc.detector().release();
        ioc.scans_again().await;
    }
}

/// A scan its limits refused took nothing: it is BUSY until the abort that
/// clears it, which leaves the array-read trigger alone.
#[epics_base_rs::epics_test]
async fn an_abort_of_a_refused_scan_ends_it() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        ioc.scan_up_to(99.0).await;
        ioc.remote("A").hold();
        let client = ioc.scan().await;
        ioc.refused(client).await;
        ioc.scan_up_to(3.0).await;
        ioc.remote("A").release();
        ioc.scans_again().await;
    }
}

/// The before-scan action a scan waits for can lower a limit.
#[epics_base_rs::epics_test]
async fn an_abort_of_a_scan_refused_after_its_before_scan_action_ends_it() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        ioc.put("BSCD", EpicsValue::Float(0.5)).await;
        ioc.put("BSPV", EpicsValue::String("B".into())).await;
        ioc.reached("BSNV", 0.0).await;
        ioc.remote("A").hold();
        let client = ioc.scan().await;
        ioc.refused(client).await;
        ioc.put("BSCD", EpicsValue::Float(9.0)).await;
        ioc.put("P1HR", EpicsValue::Double(9.0)).await;
        ioc.remote("A").release();
        ioc.scans_again().await;
    }
}

/// A scan asked for while the last one's arrays are out does not disturb
/// them: a plain put is refused, a put-callback runs its scan after.
#[epics_base_rs::epics_test]
async fn a_scan_asked_for_in_the_final_get_runs_after_it() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_final_get().await;
        let put = ioc
            .db
            .put_record_field_from_ca_no_notify("S", "EXSC", EpicsValue::Short(1));
        assert!(put.await.is_err());
        let next = ioc.scan().await;
        assert_eq!((ioc.number("BUSY"), ioc.announced()), (1.0, 0));
        ioc.detector().release();
        ioc.answered(client).await;
        ioc.arrays_are(W);
        ioc.answered(next).await;
        ioc.arrays_are(W);
        assert_eq!(ioc.announced(), 2);
    }
}

/// The arrays are asked for once the array-read trigger is done, whatever
/// the operator does before.
#[epics_base_rs::epics_test]
async fn the_arrays_are_read_after_their_trigger() {
    for acts in [&[Abort][..], &[Pause, Abort], &[Pause, Resume], &[Process]] {
        for scan in SCANS {
            println!("{scan:?} {acts:?}");
            let mut ioc = Ioc::new(scan).await;
            ioc.remote("A").hold();
            let client = ioc.scan().await;
            ioc.reached("DSTATE", ARRAY_READ_WAIT).await;
            ioc.act(acts).await;
            let new = [3.0, 2.0, 1.0];
            *ioc.detector().value.lock().unwrap() = new;
            ioc.remote("A").release();
            ioc.reached("DATA", 1.0).await;
            assert_eq!(ioc.array(ioc.detectors), new);
            ioc.act(&[Resume]).await;
            ioc.ends(client).await;
        }
    }
}

/// A client may prepare the next scan while this one waits for its arrays or
/// for `AWAIT`. As in C, arrays not in yet go by the new points: `NPTS` of
/// each, and the places of a scan that has them from no point of its own.
#[epics_base_rs::epics_test]
async fn the_next_scans_points_are_taken_behind_the_last_point() {
    for held in [ARRAY_READ_WAIT, ARRAY_GET_CALLBACK_WAIT, SAVE_DATA_WAIT] {
        for scan in SCANS {
            println!("{scan:?} {held}");
            let mut ioc = Ioc::new(scan).await;
            let client = if held == ARRAY_GET_CALLBACK_WAIT {
                ioc.scan_to_the_final_get().await
            } else {
                ioc.remote("A").hold();
                ioc.put("AWAIT", EpicsValue::Short(1)).await;
                let client = ioc.scan().await;
                ioc.reached("DSTATE", ARRAY_READ_WAIT).await;
                client
            };
            if held == SAVE_DATA_WAIT {
                ioc.remote("A").release();
                ioc.reached("DSTATE", SAVE_DATA_WAIT).await;
            }
            assert_eq!(ioc.number("FAZE"), RECORD_SCALAR_DATA);
            ioc.put("NPTS", EpicsValue::Long(2)).await;
            ioc.put("P1SP", EpicsValue::Double(-1.0)).await;
            ioc.scan_up_to(5.0).await;
            assert_eq!(ioc.number("DSTATE"), held);
            ioc.remote("A").release();
            ioc.detector().release();
            ioc.put("AWAIT", EpicsValue::Short(0)).await;
            ioc.ends(client).await;
            let (places, read) = match scan.0.contains("1D ARRAY") {
                _ if held == SAVE_DATA_WAIT => ([1.0, 2.0, 3.0], W),
                false => ([1.0, 2.0, 3.0], [7.0, 6.0, 7.0]),
                true => ([-1.0, 5.0, 5.0], [7.0, 6.0, 6.0]),
            };
            ioc.arrays_are(read);
            assert_eq!(ioc.read("P1RA"), places);
        }
    }
}

/// The late answer to a killed scan's get is none of the PV's that took the
/// detector's place.
#[epics_base_rs::epics_test]
async fn a_renamed_detector_takes_no_late_answer() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_final_get().await;
        ioc.act(&[Abort, Abort]).await;
        ioc.ends(client).await;
        let field = format!("D0{}", ioc.detectors);
        ioc.put(&format!("{field}PV"), EpicsValue::String("E".into()))
            .await;
        ioc.reached(&format!("{field}NV"), 0.0).await;
        let new = [3.0, 2.0, 1.0];
        *ioc.remote("E").value.lock().unwrap() = new;

        ioc.remote("E").hold();
        let client = ioc.scan().await;
        ioc.until("asked for E", || ioc.remote("E").out() == [1])
            .await;
        ioc.detector().release();
        ioc.until("answered late", || ioc.detector().out().is_empty())
            .await;
        ioc.act(&[Process]).await;
        assert_eq!((ioc.number("BUSY"), ioc.announced()), (1.0, 0));
        ioc.remote("E").release();
        ioc.ends(client).await;
        assert_eq!(ioc.array(ioc.detectors), new);
    }
}

/// A detector that disconnects while its array is out and is not back in time
/// does not hold the scan any longer, nor the other detectors' arrays.
#[epics_base_rs::epics_test]
async fn a_detector_lost_in_the_final_get_does_not_hold_the_scan() {
    if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", "1")]) {
        return;
    }
    let mut held = Vec::new();
    for scan in SCANS {
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_final_get().await;
        ioc.detector().disconnects(1);
        held.push((scan, ioc, client));
    }
    for (scan, mut ioc, client) in held {
        println!("{scan:?}");
        ioc.ends(client).await;
        assert_eq!(ioc.number("ALRT"), 1.0);
        for n in 1..ioc.detectors {
            assert_eq!(ioc.array(n), W);
        }
        assert_eq!(ioc.array(ioc.detectors), NOTHING);
    }
}

/// An array detector lost in a point is waited for where its array is read.
#[epics_base_rs::epics_test]
async fn an_array_detector_lost_in_a_point_holds_only_its_array() {
    if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", "1")]) {
        return;
    }
    let mut held = Vec::new();
    for back in [true, false] {
        for scan in SCANS {
            let mut ioc = Ioc::new(scan).await;
            let client = ioc.scan_to_the_first_get().await;
            ioc.detector().disconnects(1);
            ioc.waits_for(&format!("D0{}PV", ioc.detectors)).await;
            assert_ne!(ioc.number("CPT"), 0.0);
            if back {
                ioc.detector().connects();
            }
            held.push((back, scan, ioc, client));
        }
    }
    for (back, scan, mut ioc, client) in held {
        println!("{scan:?} {back}");
        ioc.ends(client).await;
        assert_eq!(ioc.message(), "SCAN Complete");
        assert_eq!(ioc.number("ALRT") == 0.0, back);
        for n in 1..ioc.detectors {
            assert_eq!(ioc.array(n), W);
        }
        let last = if back { W } else { NOTHING };
        assert_eq!(ioc.array(ioc.detectors), last);
        assert_eq!(*ioc.remote("A").puts.lock().unwrap(), 1);
    }
}

/// The arrays are read behind a lost trigger too, which is put again when it
/// is back.
#[epics_base_rs::epics_test]
async fn a_lost_array_trigger_leaves_the_arrays_to_be_read() {
    if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", "1")]) {
        return;
    }
    let mut held = Vec::new();
    for (put, back) in [(0, true), (0, false), (1, true), (1, false)] {
        for scan in SCANS {
            let mut ioc = Ioc::new(scan).await;
            let client = if put == 0 {
                let client = ioc.scan_to_the_first_get().await;
                ioc.remote("A").disconnects(0);
                ioc.detector().release();
                client
            } else {
                ioc.remote("A").hold();
                let client = ioc.scan().await;
                ioc.reached("DSTATE", ARRAY_READ_WAIT).await;
                ioc.remote("A").disconnects(1);
                client
            };
            ioc.waits_for("A1PV").await;
            if back {
                ioc.remote("A").connects();
            }
            held.push((put, back, scan, ioc, client));
        }
    }
    for (put, back, scan, mut ioc, client) in held {
        println!("{scan:?} {put} {back}");
        ioc.ends(client).await;
        let end = if back {
            ("SCAN Complete", 0.0)
        } else {
            ("Array trigger A1PV lost", 1.0)
        };
        assert_eq!((&*ioc.message(), ioc.number("ALRT")), end);
        ioc.arrays_are(W);
        assert_eq!(
            *ioc.remote("A").puts.lock().unwrap(),
            put + usize::from(back)
        );
    }
}

/// A failed get is asked again, for as many elements.
#[epics_base_rs::epics_test]
async fn a_failed_array_get_is_asked_again() {
    for scan in SCANS {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan_to_the_final_get().await;
        *ioc.detector().fails.lock().unwrap() = 2;
        ioc.detector().release();
        ioc.ends(client).await;
        ioc.arrays_are(W);
    }
}

/// An array on its way as `NPTS` changes keeps what came of it, and is 0
/// beyond that.
#[epics_base_rs::epics_test]
async fn an_array_asked_for_other_points_keeps_what_came() {
    for (asked, npts, point_scan, array_scan) in [
        (3, 5, [7.0, 6.0, 5.0, 5.0, 5.0], [7.0, 6.0, 5.0, 0.0, 0.0]),
        (1, 3, [7.0, 7.0, 7.0, 7.0, 7.0], [7.0, 0.0, 0.0, 0.0, 0.0]),
        (3, 3, [7.0, 6.0, 5.0, 5.0, 5.0], [7.0, 6.0, 5.0, 5.0, 5.0]),
        (5, 3, [7.0, 6.0, 5.0, 7.0, 7.0], [7.0, 6.0, 5.0, 5.0, 5.0]),
        (3, 2, [7.0, 6.0, 7.0, 7.0, 7.0], [7.0, 6.0, 6.0, 6.0, 6.0]),
    ] {
        for (mode, detectors) in SCANS {
            println!("{mode} {detectors} {asked} {npts}");
            let of_points = mode.contains("P1SM");
            let mode = format!(r#"{mode} field(R1PV, "R")"#);
            let mut ioc = Ioc::new((&mode, detectors)).await;
            ioc.reached("R1NV", 0.0).await;
            let table = [1.0, 2.0, 3.0, 4.0, 5.0].to_vec();
            ioc.put("P1PA", EpicsValue::DoubleArray(table.into())).await;
            ioc.put("NPTS", EpicsValue::Long(asked)).await;
            let client = ioc.scan_to_the_array_trigger().await;
            ioc.detector().hold();
            ioc.remote("R").hold();
            ioc.remote("A").release();
            let elements = asked.min(3) as u32;
            ioc.asked_for_the_arrays(elements).await;
            ioc.until("asked for R", || ioc.remote("R").out() == [elements])
                .await;
            ioc.put("NPTS", EpicsValue::Long(npts)).await;
            assert_eq!(ioc.number("DSTATE"), ARRAY_GET_CALLBACK_WAIT);
            ioc.remote("R").release();
            ioc.detector().release();
            ioc.ends(client).await;
            let (points, came) = if of_points {
                (asked, point_scan)
            } else {
                (npts, array_scan)
            };
            assert_eq!(ioc.number("CPT"), f64::from(points));
            assert_eq!(ioc.read("P1RA"), came, "P1RA");
            for n in 1..=detectors {
                assert_eq!(ioc.read(&format!("D0{n}DA")), came, "D0{n}DA");
            }
        }
    }
}

/// The answer still out as the arrays are asked for, to the read of a point
/// or to the array of the scan before, is not the array's.
#[epics_base_rs::epics_test]
async fn an_answer_still_out_is_not_the_arrays() {
    let new = [3.0, 2.0, 1.0];
    for before in [false, true] {
        for scan in SCANS {
            println!("{scan:?} {before}");
            let mut ioc = Ioc::new(scan).await;
            let client = if before {
                let client = ioc.scan_to_the_final_get().await;
                ioc.act(&[Abort, Abort]).await;
                ioc.ends(client).await;
                let client = ioc.scan().await;
                ioc.reached("FAZE", RECORD_SCALAR_DATA).await;
                client
            } else {
                ioc.scan_to_the_first_get().await
            };
            for n in 1..=ioc.detectors {
                *ioc.remote(&format!("D{n}")).value.lock().unwrap() = new;
            }
            ioc.act(&[Abort]).await;
            ioc.reached("DSTATE", ARRAY_GET_CALLBACK_WAIT).await;
            ioc.put("NPTS", EpicsValue::Long(5)).await;
            ioc.detector().release();
            ioc.ends(client).await;
            let points = scan.0.contains("P1SM");
            let expected = if points { [new[0]; 3] } else { new };
            ioc.arrays_are(expected);
        }
    }
}

/// A scan killed in a point, its aborts seen by no pass of the record, asked
/// for no array: what its detectors gave for the point is not one.
#[epics_base_rs::epics_test]
async fn a_points_answer_is_not_the_array_of_a_killed_scan() {
    for (npts, scan) in SCANS.iter().flat_map(|scan| [(3, *scan), (1, *scan)]) {
        println!("{scan:?} {npts}");
        let mut ioc = Ioc::new(scan).await;
        ioc.put("NPTS", EpicsValue::Long(npts)).await;
        ioc.put("A1PV", EpicsValue::String("".into())).await;
        ioc.reached("A1NV", NO_PV).await;
        let client = ioc.scan_to_the_first_get().await;
        ioc.put("DISA", EpicsValue::Short(1)).await;
        ioc.detector().release();
        ioc.until("answered", || ioc.detector().out().is_empty())
            .await;
        ioc.act(&[Abort, Abort]).await;
        ioc.put("DISA", EpicsValue::Short(0)).await;
        ioc.act(&[Process]).await;
        ioc.ends(client).await;
        ioc.arrays_are(NOTHING);
    }
}

/// Nor is the rest of a longer array read before, which its link has once it
/// is back from a loss that an aborted scan does not track.
#[epics_base_rs::epics_test]
async fn an_answered_array_grows_by_no_reconnect() {
    for scan in SCANS.into_iter().filter(|(_, detectors)| *detectors > 1) {
        println!("{scan:?}");
        let mut ioc = Ioc::new(scan).await;
        let client = ioc.scan().await;
        ioc.ends(client).await;
        ioc.arrays_are(W);

        ioc.put("NPTS", EpicsValue::Long(2)).await;
        let client = ioc.scan_to_the_array_trigger().await;
        ioc.detector().hold();
        ioc.remote("A").release();
        ioc.asked_for_the_arrays(2).await;
        ioc.until("D1 answered", || ioc.remote("D1").out().is_empty())
            .await;
        ioc.act(&[Abort]).await;
        ioc.put("NPTS", EpicsValue::Long(3)).await;
        ioc.remote("D1").disconnects(0);
        ioc.reached("D01NV", PV_NO_READ).await;
        ioc.remote("D1").connects();
        ioc.reached("D01NV", 0.0).await;
        ioc.detector().release();
        ioc.ends(client).await;
        let past = match scan.0.contains("1D ARRAY") {
            true => 0.0,
            false => W[1],
        };
        ioc.arrays_are([W[0], W[1], past]);
    }
}

/// A detector the scan gave up waiting for has no array, though it is back
/// before the others' are in: not a point's answer, nor the array from before
/// it was lost.
#[epics_base_rs::epics_test]
async fn a_detector_back_too_late_gives_no_array() {
    if own_process::rerun_with_env(&[("EPICS_CA_CONN_TMO", "1")]) {
        return;
    }
    let mut held = Vec::new();
    for npts in [3, 1] {
        for array_was_in in [false, true] {
            for scan in SCANS.into_iter().filter(|(_, detectors)| *detectors > 1) {
                let mut ioc = Ioc::new(scan).await;
                ioc.put("NPTS", EpicsValue::Long(npts)).await;
                let client = ioc.scan_to_the_array_trigger().await;
                if array_was_in {
                    ioc.detector().hold();
                    ioc.remote("A").release();
                    ioc.asked_for_the_arrays(npts as u32).await;
                    ioc.until("D1 answered", || ioc.remote("D1").out().is_empty())
                        .await;
                    ioc.remote("D2").disconnects(0);
                }
                ioc.remote("D1").disconnects(0);
                ioc.detector().release();
                ioc.remote("A").release();
                ioc.waits_for("D01PV").await;
                ioc.detector().hold();
                if array_was_in {
                    ioc.remote("D2").connects();
                }
                held.push((npts, array_was_in, scan, ioc, client));
            }
        }
    }
    for (npts, array_was_in, scan, mut ioc, client) in held {
        println!("{scan:?} {npts} {array_was_in}");
        ioc.asked_for_the_arrays(npts as u32).await;
        ioc.remote("D1").connects();
        ioc.reached("D01NV", 0.0).await;
        ioc.detector().release();
        ioc.ends(client).await;
        assert_eq!(ioc.array(1), NOTHING);
        for n in 2..=ioc.detectors {
            assert_eq!(ioc.array(n)[0], W[0], "D0{n}DA");
        }
    }
}
