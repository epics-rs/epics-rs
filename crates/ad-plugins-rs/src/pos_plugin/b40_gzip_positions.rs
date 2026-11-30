//! A gzip-compressed positions file is refused (NDPos_FileValid 0); C
//! decompresses and loads it.
//!
//! C (ADCore 6c53844e): NDPosPluginFileReader::validateXML opens a filename
//! without `<pos_layout>` with `xmlReaderForFile(filename.c_str(), NULL, 0)`
//! (NDPosPluginFileReader.cpp:37), and loadXML the same way (:68); a valid
//! file sets NDPos_FileValid 1 (NDPosPlugin.cpp:301-302). ADSupport's
//! libxml2 2.9.4 reads every file through `gzopen` on Linux (see B39:
//! os/Linux/config_64.h:267, xmlIO.c:1198, :2327-2330, :2641-2650), which
//! inflates a gzip file.
//!
//! Rust at 5709ce4632: `PosPluginState::load_filename` reads the file with
//! `std::fs::read_to_string` (`crates/ad-plugins-rs/src/pos_plugin.rs:200`),
//! so the gzip bytes fail as UTF-8. At fix/ad-replan b847f6d342 it reads them
//! with `std::fs::read` (:200) and the XML reader refuses them.
//!
//! Fails at 5709ce4632 and at b847f6d342 (NDPos_FileValid 0, no positions).
//!
//! Drop in as `crates/ad-plugins-rs/src/pos_plugin/b40_gzip_positions.rs`
//! (a child of pos_plugin, for its private state), and add
//!
//!     #[cfg(test)]
//!     mod b40_gzip_positions;
//!
//! to `crates/ad-plugins-rs/src/pos_plugin.rs`. Run with
//! `cargo nextest run -p ad-plugins-rs -E 'test(b40_)'`.

use std::io::Write;

use ad_core_rs::plugin::runtime::{NDPluginProcess, SideParam, WriteVerdict};

use super::{PosMode, PosPluginProcessor};

#[test]
fn b40_a_gzip_positions_file_loads_as_c_xml_reader_for_file_does() {
    let path = std::env::temp_dir().join(format!("b40_{}.xml.gz", std::process::id()));
    let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    gz.write_all(
        br#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="1"/><position x="2"/></positions></pos_layout>"#,
    )
    .unwrap();
    std::fs::write(&path, gz.finish().unwrap()).unwrap();

    let mut proc = PosPluginProcessor::new(PosMode::Discard);
    let mut base = asyn_rs::port::PortDriverBase::new(
        "B40",
        1,
        Default::default(),
        asyn_rs::port::InterfaceMask::NONE,
        asyn_rs::port::InterfaceMask::NONE,
    );
    proc.register_params(&mut base).unwrap();
    let (file, valid, qty) = {
        let p = &proc.state.lock().params;
        (
            p.filename.unwrap(),
            p.file_valid.unwrap(),
            p.current_qty.unwrap(),
        )
    };
    let v = path.to_str().unwrap();
    let out = proc.validate_octet(file, 0, v.as_bytes(), WriteVerdict::Accept(v.into()), &base);
    std::fs::remove_file(&path).ok();
    let side = |i: usize, v: i32| SideParam::Int32 {
        reason: i,
        addr: 0,
        value: v,
    };
    assert_eq!(out.side, vec![side(valid, 1), side(qty, 2)]);
    assert_eq!(proc.remaining_positions(), 2);
}
