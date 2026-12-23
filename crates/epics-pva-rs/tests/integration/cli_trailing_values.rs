//! Everything after `pvput`'s PV name is a value, whatever it begins with:
//! `pvput.cpp:274` sets `POSIXLY_CORRECT`, so getopt stops at the name.
#![cfg(all(feature = "client", tokio_backend))]

use std::ffi::OsString;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::types::PvString;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

fn string_value(text: impl Into<PvString>) -> PvField {
    let mut s = PvStructure::new("");
    s.fields = vec![(
        "value".to_string(),
        PvField::Scalar(ScalarValue::String(text.into())),
    )];
    PvField::Structure(s)
}

pub(super) async fn pvput(server: SocketAddr, args: Vec<OsString>) -> (String, String, i32) {
    let out = tokio::task::spawn_blocking(move || {
        own_process::command(env!("CARGO_BIN_EXE_pvput-rs"))
            .args(&args)
            .env("EPICS_PVA_NAME_SERVERS", server.to_string())
            .env("EPICS_PVA_ADDR_LIST", "")
            .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
            .output()
            .expect("spawn pvput-rs")
    })
    .await
    .expect("pvput-rs child joined");
    (
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        out.status.code().unwrap_or(-1),
    )
}

fn string_pv(name: &str) -> (SharedPV, PvaServer) {
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), FieldDesc::Scalar(ScalarType::String))].into(),
    };
    let pv = SharedPV::build_mailbox();
    pv.open(desc, string_value("")).unwrap();
    let source = SharedSource::new();
    source.add(name, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    (pv, server)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn every_argument_after_the_pv_name_is_a_value() {
    let (pv, server) = string_pv("TRAIL:S");
    let budget = fact_budget::FACT_BUDGET.as_secs().to_string();
    for value in ["-q", "-V", "-h", "--read-back", "-w5", "-5", "--"] {
        let args = ["-w", &budget, "TRAIL:S", value].map(OsString::from);
        let ran = pvput(server.tcp_addr(), args.into()).await;
        assert_eq!(ran, (String::new(), String::new(), 0), "pvput {value}");
        assert_eq!(pv.current(), Some(string_value(value)), "pvput {value}");
    }
}

#[cfg(unix)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_argument_that_is_not_utf_8_is_put_as_it_is() {
    use std::os::unix::ffi::OsStringExt;

    let (pv, server) = string_pv("LATIN1:S");
    let budget = fact_budget::FACT_BUDGET.as_secs().to_string();
    let mut args: Vec<_> = ["-w", &budget, "LATIN1:S"].map(OsString::from).into();
    args.push(OsString::from_vec(b"caf\xe9".to_vec()));
    let ran = pvput(server.tcp_addr(), args).await;
    assert_eq!(ran, (String::new(), String::new(), 0));
    assert_eq!(pv.current(), Some(string_value(&b"caf\xe9"[..])));
}
