//! A name `ca_create_channel` refuses — empty (`cac.cpp:523-525`) or too long
//! for a search datagram (`nciu.cpp:53-58`) — gets ECA_BADSTR at once from
//! every request and is never searched for.

#![cfg(feature = "client-core")]

use std::time::Duration;

use epics_base_rs::error::eca::ECA_BADSTR;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::CaError;
use epics_ca_rs::client::CaClient;

#[epics_macros_rs::epics_test]
async fn a_bad_channel_name_is_refused_at_create() {
    if own_process::rerun_with_env(&[
        ("EPICS_CA_AUTO_ADDR_LIST", Some("NO")),
        ("EPICS_CA_ADDR_LIST", Some("127.0.0.1:1")),
        ("EPICS_CA_NAME_SERVERS", None),
    ]) {
        return;
    }
    let client = CaClient::new().await.expect("CA client");
    let long = "X".repeat(1008);
    let mut refused_channels = Vec::new();
    for name in ["", long.as_str()] {
        let ch = client.create_channel(name);
        let refused = |r: Result<(), CaError>| matches!(r, Err(CaError::ServerError(ECA_BADSTR)));
        let len = name.len();
        assert!(
            refused(ch.wait_connected(fact_budget::FACT_BUDGET).await),
            "wait_connected, {len}-byte name"
        );
        assert!(
            refused(
                ch.get_with_timeout(fact_budget::FACT_BUDGET)
                    .await
                    .map(|_| ())
            ),
            "get, {len}-byte name"
        );
        assert!(
            refused(ch.put_no_callback(&EpicsValue::Double(1.0))),
            "put, {len}-byte name"
        );
        assert!(
            refused(ch.subscribe().await.map(|_| ())),
            "subscribe, {len}-byte name"
        );
        refused_channels.push((len, ch));
    }

    // The longest name that fits is creatable, and searched for.
    let ch = client.create_channel("X".repeat(1007));
    let put = ch.put_no_callback(&EpicsValue::Double(1.0));
    assert!(
        matches!(put, Err(CaError::Disconnected)),
        "a 1007-byte name is creatable: {put:?}"
    );
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while ch.search_attempts() == 0 && epics_libcom_rs::runtime::task::Instant::now() < deadline {
        epics_libcom_rs::runtime::task::sleep(Duration::from_millis(20)).await;
    }
    assert!(ch.search_attempts() > 0, "a 1007-byte name is searched for");
    // Searches go out in the order they were asked for, so a refused name
    // sent to search would have been searched by now.
    for (len, refused) in &refused_channels {
        assert_eq!(refused.search_attempts(), 0, "{len}-byte name was searched");
    }
    drop(refused_channels);
    drop(ch);
    client.shutdown().await;
}
