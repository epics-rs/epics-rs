//! The IOC an `EPICS_PV` attribute is fed in: its `dbCaLinkInit` installs
//! its database as the default CA service, whose context `PVAttribute`
//! monitors on.
#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use named_port::HeldPort;

/// Reruns the calling test in a process of its own whose CA clients search
/// only `N` UDP numbers, held in the parent for the child's servers to bind,
/// and returns them in the child; `None` in the parent, once the child
/// passed. The child is given the numbers when it starts, so nothing in it
/// sets its environment.
pub fn rerun_serving_ca<const N: usize>() -> Option<[u16; N]> {
    let in_parent = own_process::rerun_holding(|| {
        let held: [HeldPort; N] = std::array::from_fn(|_| HeldPort::udp());
        let list: Vec<_> = held
            .iter()
            .map(|held| format!("127.0.0.1:{}", held.port))
            .collect();
        let vars = vec![
            ("EPICS_CA_ADDR_LIST", list.join(" ")),
            ("EPICS_CA_SERVER_PORT", held[0].port.to_string()),
        ];
        (held, vars)
    });
    if in_parent {
        return None;
    }
    let list = std::env::var("EPICS_CA_ADDR_LIST").expect("the numbers the parent held");
    let ports: Vec<u16> = list
        .split(' ')
        .map(|addr| {
            addr.strip_prefix("127.0.0.1:")
                .and_then(|port| port.parse().ok())
                .unwrap_or_else(|| panic!("{addr} is no held number"))
        })
        .collect();
    Some(ports.try_into().expect("a number for each server"))
}

/// An initialised, running IOC of `db`, reaching names it does not serve
/// over CA as the environment's `EPICS_CA_*` say. Its attributes are fed
/// while the returned database lives.
pub async fn ioc(db: &str) -> Arc<PvDatabase> {
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let ioc = IocBuilder::new()
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        .db_string(db, &HashMap::new())
        .expect("load the database")
        .build_ioc()
        .await
        .expect("iocBuild");
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await, "iocRun");
    db
}
