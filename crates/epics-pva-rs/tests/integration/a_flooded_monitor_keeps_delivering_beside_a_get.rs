//! A monitor under a 10 µs post loop keeps delivering squashed updates, and a
//! GET on the same connection answers meanwhile: the server takes from the
//! source only the frame it sends next, so the overload squashes in the
//! source's queue and never holds the connection.
//! The NTScalar carries display, control, valueAlarm and form, so the server
//! takes longer to send an update than the loop takes to post one.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "FLOOD:PV";
const POST_PERIOD: Duration = Duration::from_micros(10);
const POSTS: u64 = 100_000;

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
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
    )
    .expect("the server starts");
    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(std::net::SocketAddr::from((
            [127, 0, 0, 1],
            server.report().tcp_port,
        )))
        .build();

    let posted = Arc::new(AtomicU64::new(0));
    // Each update by its value, with the posts done as it came, and when.
    let seen: Arc<Mutex<Vec<(u64, u64, Instant)>>> = Arc::default();
    let monitor = client
        .pvmonitor_handle(
            PV,
            {
                let (posted, seen) = (posted.clone(), seen.clone());
                move |_, value| {
                    let posts = posted.load(Ordering::Relaxed);
                    let update = (number(value), posts, Instant::now());
                    seen.lock().unwrap().push(update);
                }
            },
            |_| {},
        )
        .await
        .expect("the monitor opens");
    let reaches = async |n| {
        tokio::time::timeout(FACT_BUDGET, async {
            while seen.lock().unwrap().last().is_none_or(|u| u.0 < n) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the monitor's first and last value")
    };
    reaches(0).await;

    let producer = tokio::task::spawn_blocking({
        let posted = posted.clone();
        let marks = {
            let mut m = epics_pva_rs::proto::BitSet::new();
            m.set(desc.bit_for_path("value").expect("NTScalar value"));
            m
        };
        move || {
            let mut next = Instant::now();
            for n in 1..=POSTS {
                set(
                    &mut value,
                    &["value"],
                    PvField::Scalar(ScalarValue::Double(n as f64)),
                );
                pv.post_delta(&marks, &value).expect("post");
                posted.store(n, Ordering::Relaxed);
                next = epics_libcom_rs::runtime::time::deadline_after(next, POST_PERIOD);
                while Instant::now() < next {
                    std::hint::spin_loop();
                }
            }
        }
    });

    tokio::time::timeout(FACT_BUDGET, async {
        while posted.load(Ordering::Relaxed) < POSTS / 2 {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the flood reaches its middle");
    client.pvget(PV).await.expect("GET during the flood");
    let answered_at = posted.load(Ordering::Relaxed);
    tokio::time::timeout(FACT_BUDGET, producer)
        .await
        .expect("the flood ends")
        .expect("the producer");
    reaches(POSTS).await;
    let squashed: u64 = server
        .report()
        .peers
        .iter()
        .flat_map(|(_, p)| &p.channels_detail)
        .filter(|c| c.name == PV)
        .flat_map(|c| &c.monitors)
        .map(|m| m.n_squash)
        .sum();
    let merged = monitor.stats(false).n_cli_squash;
    monitor.stop();
    server.stop();
    let seen = seen.lock().unwrap();
    let updates = seen.len() as u64 - 1;
    let mut tenths = [0; 10];
    for &(_, posts, _) in &seen[1..] {
        if posts < POSTS {
            tenths[(posts * 10 / POSTS) as usize] += 1;
        }
    }
    let gap = seen.windows(2).map(|w| w[1].2 - w[0].2).max();
    let longest = gap.expect("the last value is an update of its own");

    assert!(
        answered_at < POSTS,
        "the GET must answer while the flood runs, not after its {POSTS} posts"
    );
    assert!(
        !tenths.contains(&0),
        "the monitor must deliver in every tenth of the flood: {tenths:?} \
         updates, the longest gap {longest:?}"
    );
    assert!(squashed > 0, "the flood is an overload");
    assert_eq!(
        updates + squashed + merged,
        POSTS,
        "a post goes out or is squashed in the source's queue, where the op \
         counts it: {updates} updates, {squashed} squashed there, {merged} in \
         the client's queue; {tenths:?} in the flood's tenths, the longest gap \
         {longest:?}"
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
