//! A monitor whose circuit was lost ends `Ok` when its client closes while it
//! waits to reconnect: in the pause after the loss, or in the forced server's
//! holdoff.

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_waiting_to_reconnect_ends_at_close() {
    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
    use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
    use fact_budget::FACT_BUDGET;
    use std::sync::Arc;
    use std::time::Duration;

    for after_loss in [0, 700] {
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
        source.add("RECONNECT:MON", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();

        let (tx, mut events) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let session = tokio::spawn({
            let client = client.clone();
            async move {
                client
                    .pvmonitor_events(
                        "RECONNECT:MON",
                        None,
                        MonitorEventMask::default(),
                        move |e| {
                            let _ = tx.send(e);
                        },
                    )
                    .await
            }
        });
        let mut until = async |want: fn(&MonitorEvent) -> bool| {
            tokio::time::timeout(FACT_BUDGET, async {
                while !want(&events.recv().await.expect("the monitor ended")) {}
            })
            .await
            .expect("no such monitor event");
        };
        until(|e| matches!(e, MonitorEvent::Data { .. })).await;
        server.stop();
        tokio::time::timeout(FACT_BUDGET, server.wait())
            .await
            .expect("the server did not stop")
            .expect("the server failed");
        until(|e| matches!(e, MonitorEvent::Disconnected)).await;

        // not-a-wait: where the close lands, in the 200 ms pause after the
        // loss or past it in the reconnect, is the value under test.
        tokio::time::sleep(Duration::from_millis(after_loss)).await;
        client.close();
        let end = tokio::time::timeout(FACT_BUDGET, session)
            .await
            .expect("the monitor outlived the close")
            .expect("the monitor panicked");
        assert!(
            end.is_ok(),
            "closed {after_loss} ms after the loss: {end:?}"
        );
    }
}
