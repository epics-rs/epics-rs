//! The save task's thread enters no runtime, so a dead file server does not
//! keep a `#[tokio::main]` from returning (`ca_signal_exit`). What the task
//! does must then need none: its timers and monitors, the status PVs, and the
//! CA channels `asVerify` opens to the PVs its file names (`verify.c:143`).
//!
//! A save list's own members are names of this IOC's database: one of another
//! IOC is saved as not connected, where C reads it through CA.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::server::{CaServer, CaServerBuilder};
use fact_budget::FACT_BUDGET;

const DB: &str = r#"
record(ao, "HERE") { field(VAL, "1") field(PINI, "YES") }
record(mbbo, "S:SR_0_Status") {}
record(stringout, "S:SR_0_Name") {}
record(longout, "S:SR_0_State") {}
record(stringout, "S:SR_0_StatusStr") {}
record(stringout, "S:SR_0_Time") {}
"#;

/// The lines of `file` below its heading, once they contain `line`.
async fn lines_with(file: &Path, line: &str) -> Vec<String> {
    let deadline = deadline_from_now(FACT_BUDGET);
    loop {
        let text = std::fs::read_to_string(file).unwrap_or_default();
        let lines: Vec<String> = text.lines().skip(1).map(str::to_owned).collect();
        if lines.iter().any(|l| l == line) && text.ends_with("<END>\n") {
            return lines;
        }
        assert!(Instant::now() < deadline, "{}: {text:?}", file.display());
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

async fn what_the_task_did(db: &PvDatabase, dir: &Path) {
    let sav = dir.join("x.sav");
    let first = lines_with(&sav, "HERE 1").await;
    assert_eq!(
        first,
        [
            "! 1 channel(s) not connected - or not all gets were successful",
            "HERE 1",
            "#FAR:ONE Search Issued",
            "<END>"
        ]
    );

    let status = |field: &str| db.get_pv(format!("S:SR_0_{field}")).unwrap().text_g();
    let deadline = deadline_from_now(FACT_BUDGET);
    while status("Name") != "x" {
        assert!(Instant::now() < deadline, "no status of the list");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // The trigger is a monitor, and the pass that takes it a timer.
    let two = EpicsValue::Double(2.0);
    db.put_pv_and_post("HERE", two).await.unwrap();
    lines_with(&sav, "HERE 2").await;

    lines_with(&dir.join("far.asVerify"), "FAR:ONE 1.5").await;
}

#[tokio::main]
async fn ioc(dir: &Path) {
    let reactor = Reactor::current().unwrap();
    let here = dir.to_owned();
    IocApplication::new()
        .port(0)
        .autosave_startup(Arc::new(Mutex::new(AutosaveStartupConfig::new())))
        .register_link_type("ca", |db| {
            epics_ca_rs::calink::calink_link_set_install(db, reactor)
        })
        .startup_script(dir.join("st.cmd").to_str().unwrap())
        .run(|config| async move {
            let db = config.db.clone();
            let server = CaServerBuilder::serving(
                config.db,
                config.autosave_config,
                config.autosave_manager,
            );
            let server = server.port(0).tcp_port(0).build().await?;
            tokio::select! {
                ended = server.run() => panic!("{ended:?}"),
                () = what_the_task_did(&db, &here) => Ok(()),
            }
        })
        .await
        .unwrap();
}

#[test]
fn a_list_and_a_file_name_a_pv_of_another_ioc() {
    let ports =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search);
    let Some([port]) = ports else { return };
    let far = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv("FAR:ONE", EpicsValue::Double(1.5));
    let server = far.block_on(server.build()).unwrap();
    far.spawn(async move { server.run().await });

    let dir = tempfile::tempdir().unwrap();
    let d = dir.path().display();
    let write = |name: &str, text: String| std::fs::write(dir.path().join(name), text).unwrap();
    write("x.db", DB.into());
    write("x.req", "HERE\nFAR:ONE\n".into());
    write("far.sav", "# far.sav\nFAR:ONE 1\nHERE 2\n<END>\n".into());
    write(
        "st.cmd",
        format!(
            "dbLoadRecords(\"{d}/x.db\")\n\
             save_restoreSet_status_prefix(\"S:\")\n\
             set_requestfile_path(\"{d}\")\n\
             set_savefile_path(\"{d}\")\n\
             iocInit\n\
             create_triggered_set(\"x.req\", \"HERE\")\n\
             asVerify(\"far.sav\", 1, \"{d}/far.asVerify\")\n"
        ),
    );
    ioc(dir.path());
}
