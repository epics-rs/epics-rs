//! The channels of iocInit's CA links are created, and so searched for, in the
//! order C's `iterateRecords(doResolveLinks)` adds the links
//! (`iocInit.c:483-507`, `:534-558`). The names here fill many datagrams, so
//! some end between a record's `OUT` and its `DOL ... CP`: in that order the
//! record has its first event with `OUT` connected, or has none yet.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::net::{Ipv4Addr, UdpSocket};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};

const RECORDS: usize = 150;

/// The names searched for in each datagram, each name at its first search,
/// until `want` are.
fn searches(udp: &UdpSocket, want: usize) -> Vec<Vec<String>> {
    udp.set_read_timeout(Some(fact_budget::FACT_BUDGET))
        .unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let mut seen = std::collections::HashSet::new();
    let mut datagrams = Vec::new();
    let mut buf = [0u8; 4096];
    while seen.len() < want && Instant::now() < deadline {
        let Ok(n) = udp.recv(&mut buf) else { continue };
        let mut names = Vec::new();
        let mut rest = &buf[..n];
        while let Some((header, body)) = rest.split_at_checked(CaHeader::SIZE) {
            let word = |at: usize| u16::from_be_bytes([header[at], header[at + 1]]);
            let (body, next) = body.split_at(usize::from(word(2)));
            if word(0) == CA_PROTO_SEARCH {
                let name = body.split(|b| *b == 0).next().unwrap();
                let name = String::from_utf8(name.to_vec()).unwrap();
                if seen.insert(name.clone()) {
                    names.push(name);
                }
            }
            rest = next;
        }
        datagrams.push(names);
    }
    datagrams
}

async fn searched_in_order() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
    let records: String = (0..RECORDS)
        .map(|n| {
            format!(
                r#"record(longout, "L{n}") {{
    field(OMSL, "closed_loop")
    field(DOL, "REMOTE:SEARCH:ORDER:DOL{n} CP") field(OUT, "REMOTE:SEARCH:ORDER:OUT{n} CA")
}}
"#
            )
        })
        .collect();
    let (db, _) = IocBuilder::new()
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let _resolver =
        install_calink_resolver(&db, Reactor::current().expect("the test's reactor")).await;
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    let reader = std::thread::spawn(move || searches(&udp, 2 * RECORDS));
    db.process_cp_links_on_connect().await;
    while !reader.is_finished() {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    let datagrams = reader.join().unwrap();

    let split = |names: &Vec<String>| names.last().is_some_and(|name| name.contains(":OUT"));
    assert!(
        datagrams.iter().any(split),
        "no datagram ended inside a record: {datagrams:?}"
    );
    let want: Vec<_> = (0..RECORDS)
        .flat_map(|n| ["OUT", "DOL"].map(|field| format!("REMOTE:SEARCH:ORDER:{field}{n}")))
        .collect();
    assert_eq!(datagrams.concat(), want);
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn links_are_searched_in_ioc_init_order() {
    searched_in_order().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn links_are_searched_in_ioc_init_order() {
    searched_in_order().await;
}
