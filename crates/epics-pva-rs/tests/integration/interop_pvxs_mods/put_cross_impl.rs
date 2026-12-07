//! PUT cross-impl interop — direction A (pvxs → Rust server) and
//! direction B (Rust client → pvxs server). Both round-trip via
//! GET to assert the PUT actually applied.
//!
//! Pre-existing tests covered:
//!   - Rust↔Rust PUT (unit + parity tests)
//!   - GET cross-impl (forward + reverse goldens)
//!   - PUT bounds + PUTFAIL semantics
//!
//! Missing until this batch:
//!   - The PUT wire path itself across implementations. A bug in
//!     either side's PUT request encoder / response decoder would
//!     silently desync without this check.
// The tests that drive a live server are `tokio_backend`-only, so on
// `exec_backend` the fixtures and imports they share go unreferenced while the
// rest of this file still runs. The default build lints it in full.

// RTEMS-EXEC-MODEL-ALLOW(1): not run by the default nextest profile - this file is a module of `interop_pvxs` in the `integration` binary, whose tests `.config/nextest.toml`'s default-filter excludes.

use super::interop_helpers::PvxsOutput;
#[cfg(tokio_backend)]
use super::interop_helpers::{LogCapture, PVXPUT};
use super::interop_helpers::{PVXGET, pvxs_command, require_pvxs};

#[cfg(tokio_backend)]
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
#[cfg(tokio_backend)]
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

use std::process::Stdio;
#[cfg(tokio_backend)]
use std::sync::Arc;
use std::time::Duration;

fn pvxs_lib_dir_str() -> std::ffi::OsString {
    super::interop_helpers::pvxs_lib_dir().into_os_string()
}

#[cfg(tokio_backend)]
/// Direction A: pvxput → Rust SharedPV → readback via Rust SharedPV::current().
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_put_a_pvxput_writes_into_rust_server() {
    let pvxput = require_pvxs(PVXPUT);

    // Captures the Rust server's debug output for the failure message
    // below. This test only decorates a panic with it, so losing the
    // capture cost it nothing — but the install it used to do was the one
    // that blinded `pipeline_r20`, whose assertion is ON the output.
    let log = LogCapture::start();

    // Rust server hosting two writable PVs. pvxs has no implicit-writable
    // SharedPV, and neither does the Rust port: a plain SharedPV::new()
    // rejects client PUTs with "PUT not supported by this PV". Use
    // build_mailbox() so an inbound PUT stores the value and lands in
    // current() — mirrors pvxs SharedPV::buildMailbox.
    let str_pv = SharedPV::build_mailbox();
    str_pv
        .open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::String))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![(
                    "value".into(),
                    PvField::Scalar(ScalarValue::String("initial".into())),
                )],
            }),
        )
        .unwrap();
    let int_pv = SharedPV::build_mailbox();
    int_pv
        .open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Int(0)))],
            }),
        )
        .unwrap();

    let src = SharedSource::new();
    src.add("W:A:STR", str_pv.clone());
    src.add("W:A:INT", int_pv.clone());
    let server = PvaServer::isolated(Arc::new(src)).expect("server start");
    let addr = server.tcp_addr();
    let server_str = format!("127.0.0.1:{}", addr.port());

    // Fire pvxput for each PV in spawn_blocking so the synchronous
    // wait_with_output doesn't park the runtime worker.
    for (pv, val) in [("W:A:STR", "written-by-pvxput"), ("W:A:INT", "9991")] {
        let pvxput = pvxput.clone();
        let server_str = server_str.clone();
        let pv_s = pv.to_string();
        let val_s = val.to_string();
        let lib = pvxs_lib_dir_str();
        let env_key = if cfg!(target_os = "macos") {
            "DYLD_LIBRARY_PATH"
        } else {
            "LD_LIBRARY_PATH"
        };
        let out = tokio::task::spawn_blocking(move || {
            pvxs_command(&pvxput)
                .arg("-w")
                .arg("3")
                .arg(&pv_s)
                .arg(&val_s)
                .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
                .env("EPICS_PVA_NAME_SERVERS", &server_str)
                .env(env_key, lib)
                .stdout(Stdio::piped())
                .stderr(Stdio::piped())
                .pvxs_output()
                .expect("pvxput exec")
        })
        .await
        .expect("join");
        if !out.status.success() {
            let server_log = log.text();
            panic!(
                "pvxput {pv} {val} exit={:?}\npvxput stderr: {}\n--- Rust server log ---\n{server_log}",
                out.status,
                String::from_utf8_lossy(&out.stderr),
            );
        }
    }

    // Settle: SharedPV.put runs on the connection's read task, the
    // pvxput exit returns when the server ACK'd the PUT_EXEC, which
    // happens *after* the apply. Small breathing room for the
    // post() that follows.
    tokio::time::sleep(Duration::from_millis(50)).await;

    let str_val = str_pv.current().expect("W:A:STR current");
    let int_val = int_pv.current().expect("W:A:INT current");

    fn value_field(pv: &PvField) -> Option<&PvField> {
        let PvField::Structure(s) = pv else {
            return None;
        };
        s.fields.iter().find(|(n, _)| n == "value").map(|(_, v)| v)
    }
    assert_eq!(
        value_field(&str_val),
        Some(&PvField::Scalar(ScalarValue::String(
            "written-by-pvxput".into()
        ))),
        "W:A:STR did not apply pvxput value: got {str_val:?}",
    );
    assert_eq!(
        value_field(&int_val),
        Some(&PvField::Scalar(ScalarValue::Int(9991))),
        "W:A:INT did not apply pvxput value: got {int_val:?}",
    );

    server.stop();
}

#[cfg(tokio_backend)]
/// pvxput assigns the PUT's fetch into its put value before it builds the
/// put (`clientget.cpp:561`). A read-only PV opened on an unmarked
/// NTNDArray, as NDPluginPvxs's, fetches no field, so the put reaches the
/// server and is refused; a fetch marking the unselected `value` union
/// throws in the client instead, which then times out.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_put_to_an_unmarked_readonly_pv_is_refused() {
    let pvxput = require_pvxs(PVXPUT);
    let pv = SharedPV::build_readonly();
    pv.open_value(epics_pva_rs::pvdata::Value::create_from(
        epics_pva_rs::nt::nd_array::nt_nd_array_desc(),
    ))
    .unwrap();
    let src = SharedSource::new();
    src.add("RO:NDA", pv);
    let server = PvaServer::isolated(Arc::new(src)).expect("server start");
    let server_str = format!("127.0.0.1:{}", server.tcp_addr().port());
    let out = tokio::task::spawn_blocking(move || {
        pvxs_command(&pvxput)
            .args(["-w", "3", "RO:NDA", "uniqueId=7"])
            .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_PVA_NAME_SERVERS", &server_str)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .pvxs_output()
            .expect("pvxput exec")
    })
    .await
    .expect("join");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        !out.status.success() && stderr.contains("Read-only PV"),
        "exit={:?}\nstderr: {stderr}",
        out.status
    );
    server.stop();
}

/// Direction B: Rust client → pvxs writable server (reverse_server
/// --writable) → readback via pvxget.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_put_b_rust_client_writes_into_pvxs_server() {
    let pvxget = require_pvxs(PVXGET);
    // Build reverse_server (re-uses batch-1 helper compile pipeline).
    super::interop_helpers::require_cxx();
    let helper = super::interop_helpers::cpp_helper("reverse_server");

    let ready = super::interop_helpers::ReadyFile::new("rev_ready_w");

    let env_key = if cfg!(target_os = "macos") {
        "DYLD_LIBRARY_PATH"
    } else {
        "LD_LIBRARY_PATH"
    };

    let (srv, port) = super::interop_helpers::start_cpp_server(&helper, &ready, &["--writable"]);

    let addr: std::net::SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
    let client = epics_pva_rs::client_native::PvaClient::builder()
        .timeout(Duration::from_secs(5))
        .name_servers(vec![addr])
        .build();

    client
        .pvput("W:STR", "written-by-rust-client")
        .await
        .expect("Rust client PUT to W:STR");
    client
        .pvput("W:INT", "7777")
        .await
        .expect("Rust client PUT to W:INT");

    // Read back via pvxget.
    let server_str = format!("127.0.0.1:{port}");
    let server_str_c = server_str.clone();
    let pvxget_c = pvxget.clone();
    let env_key_c = env_key;
    let out = tokio::task::spawn_blocking(move || {
        pvxs_command(&pvxget_c)
            .arg("-w")
            .arg("3")
            .arg("W:STR")
            .arg("W:INT")
            .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_PVA_NAME_SERVERS", &server_str_c)
            .env(env_key_c, pvxs_lib_dir_str())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .pvxs_output()
            .expect("pvxget exec")
    })
    .await
    .expect("join");

    drop(srv);

    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    assert!(
        out.status.success(),
        "pvxget exit={:?}\nstdout: {stdout}\nstderr: {stderr}",
        out.status,
    );
    assert!(
        stdout.contains(r#"value string = "written-by-rust-client""#),
        "W:STR readback missing expected value.\nstdout: {stdout}",
    );
    assert!(
        stdout.contains("value int32_t = 7777"),
        "W:INT readback missing expected value.\nstdout: {stdout}",
    );
}

// ------------------------------------------------------------------
// Reuse the batch-1 build pipeline for reverse_server. Kept private
// here so we don't pull the whole reverse module just to share one
// function.
