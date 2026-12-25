//! `GatewayServer::run` as a part of a program: SIGTERM and SIGINT end the
//! process, once the gateway has stopped, beside whatever else it does and
//! after the run has gone, on the runtime it was on, or while its caller holds
//! it and does not poll it. The one a caller dropped the run for is that
//! caller's, and so is the one `run_to_end` returned for.
//!
//! Linux only: whether the child has a handler yet is read from
//! `/proc/self/status`.
#![cfg(all(feature = "ca-gateway", tokio_backend, target_os = "linux"))]

use std::future::pending;
use std::io::{BufRead, BufReader};
use std::os::unix::process::ExitStatusExt;
use std::process::Stdio;
use std::time::Duration;

use epics_base_rs::server::shutdown_signal::TAKES_UP;
use epics_bridge_rs::ca_gateway::control::RunEnd;
use epics_bridge_rs::ca_gateway::server::{GatewayConfig, GatewayServer};
use fact_budget::FACT_BUDGET;
use tokio::signal::unix::{SignalKind, signal};

const HOW: &str = "GATEWAY_RUN_HOW";
const READY: &str = "gateway-run: ready";
const GONE: &str = "gateway-run: gone";
const AT_EXIT: &str = "gateway-run: at exit";
const CALLERS: &str = "the caller's";
const SUPERVISORS: &str = "the supervisor's";
const DRAINED: &str = "its main's, with a drain";

async fn caught() {
    loop {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        let mask = status.lines().find_map(|l| l.strip_prefix("SigCgt:"));
        let mask = u64::from_str_radix(mask.unwrap().trim(), 16).unwrap();
        if [libc::SIGTERM, libc::SIGINT]
            .iter()
            .all(|sig| mask & (1 << (sig - 1)) != 0)
        {
            return;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

/// Poll `run` until it catches both signals, and hold it from there on.
async fn hold<T: std::fmt::Debug>(run: impl Future<Output = T>) {
    let mut run = std::pin::pin!(run);
    tokio::select! {
        ended = &mut run => panic!("{ended:?}"),
        () = caught() => println!("{READY}"),
    }
    pending().await
}

async fn run(gateway: GatewayServer) {
    let mut run = Box::pin(gateway.run());
    tokio::select! {
        biased;
        ended = &mut run => panic!("{ended:?}"),
        () = caught() => println!("{READY}"),
    }
    println!("{GONE}: {:?}", run.await);
}

async fn program(how: &str) {
    let gateway = GatewayServer::build(GatewayConfig {
        server_port: Some(0),
        report_path: None,
        pvlist_content: Some(".* ALLOW\n".to_string()),
        preload_path: (how == "failed").then(|| "no such file".into()),
        ..Default::default()
    })
    .await
    .unwrap();
    let stop = gateway.shutdown_handle();
    match how {
        "beside other work" => {
            tokio::spawn(run(gateway));
            return pending().await;
        }
        DRAINED => return run(gateway).await,
        "aborted" => {
            let run = tokio::spawn(gateway.run());
            caught().await;
            run.abort();
            assert!(run.await.unwrap_err().is_cancelled());
        }
        "asked to stop" => {
            stop.request();
            gateway.run().await.unwrap();
        }
        "failed" => drop(gateway.run().await.unwrap_err()),
        "held" => return hold(gateway.run()).await,
        "held by a supervisor" => return hold(gateway.run_to_end()).await,
        SUPERVISORS => {
            let mut run = Box::pin(gateway.run_to_end());
            tokio::select! {
                ended = &mut run => panic!("{ended:?}"),
                () = caught() => println!("{READY}"),
            }
            assert_eq!(run.await.unwrap(), RunEnd::QuitServer);
            println!("{GONE}");
            // absence-window: nothing of ours ends the process after that.
            tokio::time::sleep(TAKES_UP + Duration::from_millis(400)).await;
            return;
        }
        CALLERS => {
            let mut run = Box::pin(gateway.run());
            tokio::select! {
                ended = &mut run => panic!("{ended:?}"),
                () = caught() => {}
            }
            #[expect(clippy::disallowed_methods, reason = "a program's own listeners")]
            let (mut terminate, mut interrupt) = (
                signal(SignalKind::terminate()).unwrap(),
                signal(SignalKind::interrupt()).unwrap(),
            );
            println!("{READY}");
            tokio::select! {
                ended = run => panic!("{ended:?}"),
                _ = terminate.recv() => {}
                _ = interrupt.recv() => {}
            }
            println!("{GONE}");
            // absence-window: a save, longer than any turn of ours.
            tokio::time::sleep(Duration::from_millis(400)).await;
            return;
        }
        how => unreachable!("{how}"),
    }
    println!("{READY}");
    pending().await
}

#[test]
fn a_signal_ends_the_process() {
    if own_process::is_child() {
        epics_base_rs::runtime::exit::at_exit("gateway_run", || println!("{AT_EXIT}"));
        tokio::runtime::Runtime::new()
            .unwrap()
            .block_on(program(&std::env::var(HOW).unwrap()));
        std::process::exit(0);
    }
    std::thread::scope(|all| {
        for how in [
            "beside other work",
            "aborted",
            "asked to stop",
            "failed",
            "held",
            "held by a supervisor",
            DRAINED,
            CALLERS,
            SUPERVISORS,
        ] {
            for sig in [libc::SIGTERM, libc::SIGINT] {
                all.spawn(move || ends(how, sig));
            }
        }
    });
}

fn ends(how: &str, sig: i32) {
    let test = "a_gateway_run_ends_the_process::a_signal_ends_the_process";
    let mut child = own_process::Child::new(test);
    let command = child.command();
    command.env(HOW, how).stderr(Stdio::inherit());
    if how == DRAINED {
        command.env("EPICS_CAS_DRAIN_GRACE_SECS", "1");
    }
    let mut child = child.spawn();
    let (told, lines) = std::sync::mpsc::channel();
    let out = BufReader::new(child.stdout());
    std::thread::spawn(move || {
        for line in out.lines() {
            let _ = told.send(line.unwrap());
        }
    });
    let mut seen = Vec::new();
    while seen.last().is_none_or(|line| line != READY) {
        seen.push(lines.recv_timeout(FACT_BUDGET).expect(how));
    }
    // SAFETY: a signal to our own child, which has not been waited on.
    assert_eq!(unsafe { libc::kill(child.process().id() as i32, sig) }, 0);
    loop {
        match lines.recv_timeout(FACT_BUDGET) {
            Ok(line) => seen.push(line),
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
            Err(e) => panic!("{how} {sig}: it outlived the signal ({e}): {seen:?}"),
        }
    }
    let status = child.process().wait().unwrap();
    if [CALLERS, SUPERVISORS].contains(&how) {
        assert_eq!(status.code(), Some(0), "{how} {sig}: {seen:?}");
    } else {
        assert_eq!(status.signal(), Some(sig), "{how} {sig}: {seen:?}");
        // A start that fails at once may have caught neither.
        let ran = seen.iter().any(|l| l == AT_EXIT);
        assert!(ran || how == "failed", "{how} {sig}: {seen:?}");
        assert!(
            !seen.iter().any(|l| l.contains(GONE)),
            "{how} {sig}: {seen:?}"
        );
    }
}
