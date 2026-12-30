//! Monitors under a 10 µs post loop keep delivering squashed updates, and a GET
//! on the same connection answers meanwhile: the server takes from the source
//! only the frame it sends next, so the overload squashes in the source's queue,
//! and its writer gives the runtime's one worker, as in an IOC, back after each
//! batch.
//! The NTScalar carries display, control, valueAlarm and form, so the server
//! takes longer to send an update than the loop takes to post one.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "FLOOD:PV";
const POST_PERIOD: Duration = Duration::from_micros(10);
const MONITORS: u64 = 8;
const UPDATES: usize = 2_000;

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_flooded_monitor_keeps_delivering_beside_a_get() {
    let desc = {
        let mut nt = NTScalar::new(ScalarType::Double);
        nt.display = true;
        nt.control = true;
        nt.value_alarm = true;
        nt.form = true;
        nt.build()
    };
    let mut value = epics_pva_rs::pvdata::encode::default_value_for(&desc);
    set(
        &mut value,
        &["display", "description"],
        text("a flooded readback"),
    );
    set(&mut value, &["display", "units"], text("mm"));
    set(
        &mut value,
        &["display", "form", "choices"],
        PvField::ScalarArray(
            ["Default", "String", "Binary", "Decimal", "Hex"]
                .map(text_value)
                .into(),
        ),
    );
    let pv = SharedPV::build_mailbox();
    pv.open(desc.clone(), value.clone()).expect("open the PV");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::start(
        Arc::new(source),
        PvaServerConfig {
            tcp_port: 0,
            udp_port: 0,
            ..PvaServerConfig::isolated()
        },
    );
    let server = server.expect("the server starts");
    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(std::net::SocketAddr::from((
            [127, 0, 0, 1],
            server.report().tcp_port,
        )))
        .build();

    let written = {
        let server = server.report_handle();
        move || -> u64 {
            let peers = server.report().peers;
            peers.iter().map(|(_, peer)| peer.bytes_out).sum()
        }
    };
    // What the first monitor saw: each value, with the bytes written as it came.
    let seen: Arc<Mutex<Vec<(u64, u64)>>> = Arc::default();
    let update = {
        let (seen, written) = (seen.clone(), written.clone());
        move |_: &_, value: &_| {
            let update = (number(value), written());
            seen.lock().unwrap().push(update);
        }
    };
    let monitor = client.pvmonitor_handle(PV, update, |_| {}).await;
    let mut monitors = vec![monitor.expect("the monitor opens")];
    let beside = Arc::new(Mutex::new(vec![Vec::new(); MONITORS as usize - 1]));
    for n in 0..MONITORS as usize - 1 {
        let beside = beside.clone();
        let update = move |_: &_, value: &_| beside.lock().unwrap()[n].push(number(value));
        let monitor = client.pvmonitor_handle(PV, update, |_| {}).await;
        monitors.push(monitor.expect("the monitor opens"));
    }
    let until = async |what, fact: &dyn Fn() -> bool| {
        tokio::time::timeout(FACT_BUDGET, async {
            while !fact() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect(what);
    };
    let last_is = |n| {
        seen.lock().unwrap().last().is_some_and(|u| u.0 == n)
            && beside.lock().unwrap().iter().all(|m| m.last() == Some(&n))
    };
    until("every monitor's first value", &|| last_is(0)).await;
    let before = written();

    let over = Arc::new(AtomicBool::new(false));
    let producer = tokio::task::spawn_blocking({
        let over = over.clone();
        let marks = {
            let mut m = epics_pva_rs::proto::BitSet::new();
            m.set(0);
            m
        };
        move || {
            let begun = Instant::now();
            let (mut next, mut posts) = (begun, 0);
            while !over.load(Ordering::Relaxed) && begun.elapsed() < FACT_BUDGET {
                posts += 1;
                set(
                    &mut value,
                    &["value"],
                    PvField::Scalar(ScalarValue::Double(posts as f64)),
                );
                pv.post_delta(&marks, &value).expect("post");
                next = epics_libcom_rs::runtime::time::deadline_after(next, POST_PERIOD);
                while Instant::now() < next {
                    std::hint::spin_loop();
                }
            }
            posts
        }
    });
    let updates_are = |n| seen.lock().unwrap().len() >= n;
    until("updates in the flood", &|| updates_are(UPDATES / 2)).await;
    client.pvget(PV).await.expect("GET during the flood");
    until("updates after the GET", &|| updates_are(UPDATES)).await;
    over.store(true, Ordering::Relaxed);
    let posts = producer.await.expect("the producer");
    until("every monitor's last value", &|| last_is(posts)).await;
    let sent = written();
    let squashed: u64 = server
        .report()
        .peers
        .iter()
        .flat_map(|(_, p)| &p.channels_detail)
        .filter(|c| c.name == PV)
        .flat_map(|c| &c.monitors)
        .map(|m| m.n_squash)
        .sum();
    let merged: u64 = monitors.iter().map(|m| m.stats(false).n_cli_squash).sum();
    monitors.into_iter().for_each(|m| m.stop());
    server.stop();
    let seen = seen.lock().unwrap();
    let beside = beside.lock().unwrap();
    let ordered = |m: &[u64]| m.is_sorted_by(|a, b| a < b);
    let values: Vec<u64> = seen.iter().map(|u| u.0).collect();
    let updates = (values.len() + beside.iter().map(Vec::len).sum::<usize>()) as u64 - MONITORS;
    let of_one = (sent - before) / (updates + merged);
    let most = seen.windows(2).map(|w| w[1].1 - w[0].1).max();
    let most = most.expect("updates") / of_one;

    assert!(
        most <= 1000,
        "the server wrote {most} updates between two that the monitor delivered"
    );
    assert!(ordered(&values) && beside.iter().all(|m| ordered(m)));
    assert!(squashed > 0, "the flood is an overload");
    assert_eq!(
        updates + squashed + merged,
        MONITORS * posts,
        "a post goes out or is squashed in the source's queue, where the op \
         counts it: {updates} updates, {squashed} squashed there, {merged} in \
         the client's queue"
    );
}

fn number(value: &PvField) -> u64 {
    let PvField::Structure(s) = value else {
        panic!("an NTScalar is a structure")
    };
    match s.get_field("value") {
        Some(PvField::Scalar(ScalarValue::Double(n))) => *n as u64,
        other => panic!("a double, not {other:?}"),
    }
}

fn text_value(s: &str) -> ScalarValue {
    ScalarValue::String(s.into())
}

fn text(s: &str) -> PvField {
    PvField::Scalar(text_value(s))
}

fn set(value: &mut PvField, path: &[&str], leaf: PvField) {
    let mut at = value;
    for name in path {
        let PvField::Structure(s) = at else {
            panic!("{name} is under a structure")
        };
        at = s.get_field_mut(name).expect("an NTScalar field");
    }
    *at = leaf;
}
