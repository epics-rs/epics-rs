//! `epicsEnvSet("ZSTD", "")` ahead of commonPlugins.cmd gives its HDF5 writer
//! and its codec plugins the names of the zstd codecs, which C's menus and
//! ours without it do not have.

#![cfg(all(unix, feature = "ioc", tokio_backend))]

use std::process::{Command, Stdio};

/// What each menu record holds at the end of an IOC that puts ours by name.
fn held_after_puts(site: &str) -> [String; 3] {
    let records = [
        "T:HDF1:Compression",
        "T:Codec1:Compressor",
        "T:Codec2:Compressor",
    ];
    let dir = tempfile::tempdir().unwrap();
    let st_cmd = format!(
        r#"epicsEnvSet("PREFIX", "T:")
epicsEnvSet("PORT", "SIM1")
epicsEnvSet("QSIZE", "20")
epicsEnvSet("XSIZE", "8")
epicsEnvSet("YSIZE", "8")
epicsEnvSet("NCHANS", "16")
epicsEnvSet("CBUFFS", "10")
epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(ADCORE)/db")
{site}
simDetectorConfig("SIM1", 8, 8, 1, 0, 1000000)
< $(ADCORE)/iocBoot/commonPlugins.cmd
iocInit
dbpf {} BSZSTD
dbpf {} BSZstd
dbpf {} Zstd
"#,
        records[0], records[1], records[2]
    );
    let gets: String = records.iter().map(|r| format!("dbgf {r}\n")).collect();
    std::fs::write(dir.path().join("st.cmd"), st_cmd + &gets).unwrap();
    let (ca, pva) = (named_port::HeldPort::udp(), named_port::HeldPort::udp());
    let ioc = Command::new(env!("CARGO_BIN_EXE_sim-ioc"))
        .arg("st.cmd")
        .current_dir(dir.path())
        .env("EPICS_CAS_SERVER_PORT", ca.port.to_string())
        .env("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1:1")
        .env("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_PVAS_SERVER_PORT", pva.port.to_string())
        .env("EPICS_PVAS_BROADCAST_PORT", pva.port.to_string())
        .stdin(Stdio::null())
        .output()
        .expect("run sim-ioc");
    let text = String::from_utf8_lossy(&ioc.stdout);
    println!("{text}{}", String::from_utf8_lossy(&ioc.stderr));
    let held: Vec<String> = text
        .lines()
        .filter_map(|l| l.split_once("DBF_STRING:"))
        .map(|(_, v)| v.trim().trim_matches('"').to_owned())
        .collect();
    held[held.len() - 3..].to_vec().try_into().unwrap()
}

#[test]
fn a_site_that_sets_zstd_empty_puts_them_by_name() {
    assert_eq!(
        held_after_puts(r#"epicsEnvSet("ZSTD", "")"#),
        ["BSZSTD", "BSZstd", "Zstd"]
    );
}

#[test]
fn a_site_that_does_not_has_c_s_menus() {
    assert_eq!(held_after_puts(""), ["None"; 3]);
}
