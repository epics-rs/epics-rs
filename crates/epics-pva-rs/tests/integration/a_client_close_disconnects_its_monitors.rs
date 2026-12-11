//! `PvaClient::close` hands every connected monitor its Disconnect before it
//! returns, as pvxs `ContextImpl::close` disconnects each circuit's channels,
//! whose monitors queue a `Disconnect` (`client.cpp:713-719`,
//! `clientconn.cpp:203-205`, `client.cpp:198-203`, `clientmon.cpp:396-423`),
//! and then syncs its loop and worker (`client.cpp:730-733`).

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_client_close_disconnects_its_monitors() {
    use epics_pva_rs::client_native::ops_v2::{MonitorConnEvent, MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
    use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
    use fact_budget::FACT_BUDGET;
    use std::sync::{Arc, Mutex};

    let pv = SharedPV::build_mailbox();
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        },
        PvField::Structure(PvStructure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
        }),
    )
    .unwrap();
    let source = SharedSource::new();
    source.add("CLOSE:MON", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
    let client = server.client_config();

    let cached = Arc::new(Mutex::new(Vec::new()));
    let forced = Arc::new(Mutex::new(Vec::new()));
    let events = Arc::new(Mutex::new(Vec::new()));
    let _cached_handle = client
        .pvmonitor_handle("CLOSE:MON", |_, _| {}, {
            let log = cached.clone();
            move |e: MonitorConnEvent| log.lock().unwrap().push(format!("{e:?}"))
        })
        .await
        .expect("subscribe on the cached channel");
    let _forced_handle = client
        .pvmonitor_handle_from("CLOSE:MON", server.tcp_addr(), |_, _| {}, {
            let log = forced.clone();
            move |e: MonitorConnEvent| log.lock().unwrap().push(format!("{e:?}"))
        })
        .await
        .expect("subscribe on a forced-server channel");
    let session = tokio::spawn({
        let client = client.clone();
        let log = events.clone();
        async move {
            client
                .pvmonitor_events(
                    "CLOSE:MON",
                    None,
                    MonitorEventMask {
                        mask_connected: false,
                        mask_disconnected: false,
                    },
                    move |e| {
                        if !matches!(e, MonitorEvent::Data { .. }) {
                            log.lock().unwrap().push(format!("{e:?}"));
                        }
                    },
                )
                .await
        }
    });
    // A handle monitor is up once its INIT is answered, the events monitor
    // once it announces Connected.
    let up = [(&cached, 2), (&forced, 2), (&events, 1)];
    tokio::time::timeout(FACT_BUDGET, async {
        while up.iter().any(|(log, len)| log.lock().unwrap().len() < *len) {
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("a monitor never connected");

    client.close();
    for (kind, (log, len)) in ["cached", "forced", "events"].into_iter().zip(up) {
        let log = log.lock().unwrap().clone();
        assert!(
            log.len() == len + 1 && log[len] == "Disconnected",
            "{kind} monitor: the close's Disconnect must be delivered before close() returns, got {log:?}"
        );
    }
    tokio::time::timeout(FACT_BUDGET, session)
        .await
        .expect("the events monitor outlived the close")
        .expect("the events monitor panicked")
        .expect("a closed channel ends the events monitor Ok");
}
