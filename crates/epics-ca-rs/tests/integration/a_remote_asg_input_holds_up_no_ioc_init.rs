//! `asCaStart` waits for the `ca_create_channel` calls of an ASG's inputs, not
//! for a channel (`asCa.c:178-207`), so an `iocInit` returns whether or not
//! another IOC serves them. Ours must also return where the CA client can only
//! start on the thread that runs the `iocInit`.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::{Reactor, sleep, timeout};
use epics_base_rs::server::access_security::AccessLevel;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::calink_link_set_install;
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use tokio::runtime::{Builder, Runtime};

const ACF: &str = r#"ASG(DEFAULT) { INPA("FAR:ONE") INPB("FAR:NOBODY")
    RULE(1,READ) { CALC("A=1") } RULE(1,WRITE) { CALC("B=1") } }"#;

/// The server of `FAR:ONE` and the path of [`ACF`]. `None` in the parent of
/// the process the test runs in.
fn far() -> Option<(Runtime, tempfile::TempDir, String)> {
    let [port] =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)?;
    let far = Builder::new_multi_thread().enable_all().build().unwrap();
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv("FAR:ONE", EpicsValue::Double(1.0))
        .build();
    let server = far.block_on(server).expect("CA server");
    far.spawn(async move { server.run().await });
    let dir = tempfile::tempdir().expect("temp dir");
    let acf = dir.path().join("far.acf");
    std::fs::write(&acf, ACF).expect("write acf");
    let acf = acf.to_str().unwrap().to_owned();
    Some((far, dir, acf))
}

/// `ioc` to its end on `runtime`, on a thread this one can give up on.
fn within_budget<F>(runtime: Runtime, ioc: impl FnOnce() -> F + Send + 'static)
where
    F: Future<Output = ()>,
{
    let (done, ended) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        runtime.block_on(ioc());
        done.send(()).unwrap();
    });
    ended
        .recv_timeout(2 * FACT_BUDGET)
        .expect("the iocInit did not return, or its IOC failed");
}

fn one_thread() -> Runtime {
    Builder::new_current_thread().enable_all().build().unwrap()
}

/// `FAR:ONE` comes to grant READ; `FAR:NOBODY`, which nobody serves, grants
/// nothing.
async fn reads_far_one(db: &Arc<PvDatabase>) {
    let level = || {
        let policy = db.acf().load_full().expect("the ACF is in force");
        policy.check_access("DEFAULT", "host", "user")
    };
    let read = async {
        while level() != AccessLevel::Read {
            sleep(Duration::from_millis(5)).await;
        }
    };
    let read = timeout(FACT_BUDGET, read).await;
    read.expect("the input of FAR:ONE never became good");
}

async fn build_and_read(acf: String) {
    let reactor = Reactor::current().expect("the IOC's runtime");
    let ioc = IocBuilder::new()
        .register_link_type("ca", move |db| calink_link_set_install(db, reactor))
        .as_set_filename(&acf)
        .build_ioc()
        .await
        .expect("the IOC builds");
    reads_far_one(ioc.database()).await;
}

#[test]
fn a_build_on_the_only_thread_returns() {
    let Some((_far, _dir, acf)) = far() else {
        return;
    };
    within_budget(one_thread(), move || build_and_read(acf));
}

#[test]
fn a_build_on_the_only_worker_returns() {
    let Some((_far, _dir, acf)) = far() else {
        return;
    };
    let runtime = Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    within_budget(runtime, move || async {
        tokio::spawn(build_and_read(acf)).await.unwrap();
    });
}

#[test]
fn an_application_on_the_only_thread_returns() {
    let Some((_far, dir, acf)) = far() else {
        return;
    };
    let script = dir.path().join("st.cmd");
    std::fs::write(&script, format!("asSetFilename(\"{acf}\")\niocInit\n")).expect("write st.cmd");
    within_budget(one_thread(), move || async move {
        let reactor = Reactor::current().expect("the IOC's runtime");
        let outcome = IocApplication::new()
            .startup_script(script.to_str().unwrap())
            .register_link_type("ca", move |db| async move {
                calink_link_set_install(db, reactor).await
            })
            .run_outcome(|config| async move {
                reads_far_one(&config.db).await;
                Ok(())
            })
            .await
            .expect("IOC run");
        assert_eq!(outcome, RunOutcome::Served);
    });
}
