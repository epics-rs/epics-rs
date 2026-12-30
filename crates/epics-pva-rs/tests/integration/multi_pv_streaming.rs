//! Gated at file scope: `PvaServer` exists on the tokio backend alone.
#![cfg(tokio_backend)]
#![cfg(feature = "client")]

//! pvxs `pvxget` / `pvxinfo` install a per-operation `.result()` callback
//! that fires the instant *that* op completes (tools/get.cpp:107-119,
//! tools/info.cpp:86-94), so a fast PV is visible before a slow or missing
//! sibling's timeout expires. The Rust multi-PV helpers used to drain the
//! whole `JoinSet` and only then return an ordered `Vec`, so every
//! completed PV was buffered behind the slowest sibling.
//!
//! The server of these tests describes its `"slow"` PV only once the
//! `"fast"` one has been reported, so `"slow"` can succeed only where a
//! result is reported while its sibling is still under way.
//!
//! FAIL-proof: reverting `pvget_many_full_streaming` /
//! `pvinfo_many_full_streaming` to collect-then-callback leaves `"slow"`
//! without its describe until the client's limit ends it with an error.

use std::sync::Arc;

use tokio::sync::watch;

use crate::served_client::client_of;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::PvaResult;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{ChannelSource, OpError, PvaServer};

/// Neither helper may report by the order of the names.
const NAMES: [&str; 2] = ["slow", "fast"];

/// Describes `"fast"` at once and `"slow"` when `fast_reported` turns true.
/// The describe is what both CREATE_CHANNEL resolution and `pvinfo`'s
/// GET_FIELD wait on, so it holds the GET and the INFO path alike. The
/// server spawns CREATE_CHANNEL resolvers, so the slow describe does not
/// head-of-line block the fast sibling's channel from opening.
struct TwoSpeedSource {
    fast_reported: watch::Receiver<bool>,
}

impl ChannelSource for TwoSpeedSource {
    fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
        vec!["fast".into(), "slow".into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == b"fast" || name == b"slow"
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        if name == b"slow" {
            let mut fast_reported = self.fast_reported.clone();
            fast_reported.wait_for(|reported| *reported).await.ok()?;
        }
        Some(FieldDesc::Scalar(ScalarType::Double))
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        let v = if name == b"slow" { 2.0 } else { 1.0 };
        Some(PvField::Scalar(ScalarValue::Double(v)))
    }
    async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _name: &[u8]) -> bool {
        false
    }
    async fn subscribe(
        &self,
        _name: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// What the callback was given, in the order it came.
struct Reports {
    fast_reported: watch::Sender<bool>,
    seen: Vec<(&'static str, Result<(), String>)>,
}

impl Reports {
    fn take<T>(&mut self, idx: usize, result: PvaResult<T>) {
        let name = NAMES[idx];
        self.seen
            .push((name, result.map(drop).map_err(|e| e.to_string())));
        if name == "fast" {
            self.fast_reported.send_replace(true);
        }
    }

    fn assert_each_came_as_it_completed(&self) {
        assert_eq!(self.seen, [("fast", Ok(())), ("slow", Ok(()))]);
    }
}

fn serve() -> (PvaServer, PvaClient, Reports) {
    let (fast_reported, reported) = watch::channel(false);
    let source = TwoSpeedSource {
        fast_reported: reported,
    };
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = client_of(&server);
    let reports = Reports {
        fast_reported,
        seen: Vec::new(),
    };
    (server, client, reports)
}

/// `pvget_many_full_streaming` must deliver the fast PV's result while the
/// slow sibling is still under way, not after the whole batch joins.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvget_streaming_reports_fast_before_slow_sibling() {
    let (_server, client, mut reports) = serve();
    client
        .pvget_many_full_streaming(&NAMES, None, |idx, result| reports.take(idx, result))
        .await;
    reports.assert_each_came_as_it_completed();
}

/// `pvinfo_many_full_streaming` has the same contract: the fast PV's
/// describe is reported before the slow sibling's.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvinfo_streaming_reports_fast_before_slow_sibling() {
    let (_server, client, mut reports) = serve();
    client
        .pvinfo_many_full_streaming(&NAMES, |idx, result| reports.take(idx, result))
        .await;
    reports.assert_each_came_as_it_completed();
}
