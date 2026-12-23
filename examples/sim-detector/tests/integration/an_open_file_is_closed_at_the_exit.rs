//! An NDFileHDF5 stream still open when the IOC ends is closed, with every
//! frame NumCaptured counted in it, whatever ends the IOC.

#![cfg(all(unix, feature = "ioc", tokio_backend))]

use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::time::Instant;

use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use rust_hdf5::H5File;

struct Reaped(Child);

impl Drop for Reaped {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Ioc {
    process: Reaped,
    shell: ChildStdin,
    output: Receiver<String>,
}

impl Ioc {
    /// Streaming to `dir`/t.h5 while the detector goes on acquiring.
    fn streaming(dir: &Path) -> Self {
        let st_cmd = format!(
            r#"epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(ADCORE)/db")
simDetectorConfig("SIM1", 8, 8, 1, 0, 1000000)
dbLoadRecords("$(ADSIMDETECTOR)/db/simDetector.template", "P=T:,R=cam:,PORT=SIM1,ADDR=0,TIMEOUT=1")
NDFileHDF5Configure("H", 100, 0, "SIM1", 0)
dbLoadRecords("NDFileHDF5.template", "P=T:,R=H:,PORT=H,NDARRAY_PORT=SIM1")
iocInit
dbpf T:H:EnableCallbacks 1
dbpf T:H:FilePath {}/
dbpf T:H:FileName t
dbpf T:H:FileTemplate %s%s.h5
dbpf T:H:FileWriteMode 2
dbpf T:H:NumCapture 0
dbpf T:cam:ArrayCallbacks 1
dbpf T:cam:AcquirePeriod 0.01
dbpf T:cam:AcquireTime 0.001
dbpf T:cam:ImageMode 2
dbpf T:cam:Acquire 1
"#,
            dir.display()
        );
        std::fs::write(dir.join("st.cmd"), st_cmd).unwrap();
        let (ca, pva) = (named_port::HeldPort::udp(), named_port::HeldPort::udp());
        let mut process = Command::new(env!("CARGO_BIN_EXE_sim-ioc"))
            .arg("st.cmd")
            .current_dir(dir)
            .env("EPICS_CAS_SERVER_PORT", ca.port.to_string())
            .env("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1:1")
            .env("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO")
            .env("EPICS_PVAS_SERVER_PORT", pva.port.to_string())
            .env("EPICS_PVAS_BROADCAST_PORT", pva.port.to_string())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .expect("spawn sim-ioc");
        let lines = BufReader::new(process.stdout.take().unwrap()).lines();
        let (tx, output) = channel();
        std::thread::spawn(move || {
            for line in lines.map_while(Result::ok) {
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        let mut ioc = Self {
            shell: process.stdin.take().unwrap(),
            process: Reaped(process),
            output,
        };
        // A capture takes its dimensions from an earlier array.
        ioc.wait_for("T:H:ArraySize0_RBV", 8);
        writeln!(ioc.shell, "dbpf T:H:Capture 1").unwrap();
        ioc
    }

    /// Ask the shell for `pv` until it is `least` or more, and return it.
    fn wait_for(&mut self, pv: &str, least: i32) -> i32 {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            writeln!(self.shell, "dbgf {pv}").unwrap();
            let value: i32 = loop {
                let left = deadline.saturating_duration_since(Instant::now());
                let line = self
                    .output
                    .recv_timeout(left)
                    .unwrap_or_else(|e| panic!("{pv} never {least}: {e}"));
                if let Some((_, value)) = line.split_once("DBF_LONG:") {
                    break value.split_whitespace().next().unwrap().parse().unwrap();
                }
            };
            if value >= least {
                return value;
            }
        }
    }
}

/// Every frame counted before `end` is in the file it leaves. What `end`
/// returns is held until the IOC is gone.
fn an_end_closes_the_file<H>(end: impl FnOnce(&Child, ChildStdin) -> H) {
    let dir = tempfile::tempdir().unwrap();
    let mut ioc = Ioc::streaming(dir.path());
    let counted = ioc.wait_for("T:H:NumCaptured_RBV", 20);
    let Ioc {
        mut process,
        shell,
        output,
    } = ioc;
    let _held = end(&process.0, shell);
    for _ in output {}
    process.0.wait().unwrap();
    let data = H5File::open(dir.path().join("t.h5"))
        .unwrap()
        .dataset("entry/instrument/detector/data")
        .unwrap();
    let frames = data.shape().unwrap()[0] as i32;
    assert!(frames >= counted, "{frames} frames of {counted} counted");
}

fn signal(ioc: &Child, name: &str) {
    let sent = Command::new("kill")
        .args([name, &ioc.id().to_string()])
        .status()
        .unwrap();
    assert!(sent.success());
}

#[test]
fn an_exit_command_closes_it() {
    an_end_closes_the_file(|_, mut shell| writeln!(shell, "exit").unwrap());
}

#[test]
fn the_end_of_the_input_closes_it() {
    an_end_closes_the_file(|_, shell| drop(shell));
}

#[test]
fn a_sigterm_closes_it() {
    an_end_closes_the_file(|ioc, shell| {
        signal(ioc, "-TERM");
        shell
    });
}

#[test]
fn a_sigint_closes_it() {
    an_end_closes_the_file(|ioc, shell| {
        signal(ioc, "-INT");
        shell
    });
}
