//! A gzip-compressed HDF5 layout file is refused (HDF5_layoutValid 0) and
//! cannot be loaded at open; C decompresses and accepts it.
//!
//! C (ADCore 6c53844e): verifyLayoutXMLFile (NDFileHDF5.cpp:2136) runs
//! `layout.verify_xml` (:2165), which for a filename without `<?xml` reads the
//! file with `xmlParseFile` (NDFileHDF5LayoutXML.cpp:186) and then
//! `xmlReaderForFile` (:194), and sets HDF5_layoutValid 1 (NDFileHDF5.cpp:2175);
//! createFileLayout loads it with `layout.load_xml(strLayoutFile)` (:3913),
//! again through `xmlReaderForFile` (NDFileHDF5LayoutXML.cpp:133). ADSupport's
//! libxml2 2.9.4 reads every file through `gzopen` on Linux (see B39:
//! os/Linux/config_64.h:267, xmlIO.c:1198, :2327-2330, :2641-2650), which
//! inflates a gzip file.
//!
//! Rust at 5709ce4632: `Hdf5Layout::read_spec` and `Hdf5Layout::from_file` read
//! the file with `std::fs::read` (`crates/ad-plugins-rs/src/hdf5_layout.rs:242`,
//! :249) and parse the bytes as XML, so `verify_layout`
//! (`crates/ad-plugins-rs/src/file_hdf5.rs:4941`) refuses the write as a parser
//! error and `Hdf5Layout::load` (hdf5_layout.rs:228) fails at open. Unchanged
//! at fix/ad-replan b847f6d342 (hdf5_layout.rs:248, :255; file_hdf5.rs:5084).
//!
//! Fails at 5709ce4632 and at b847f6d342 (HDF5_layoutValid 0).
//!
//! Drop in as `crates/ad-plugins-rs/src/file_hdf5/b41_gzip_layout.rs`
//! (a child of file_hdf5, for its private write rule), and add
//!
//!     #[cfg(test)]
//!     mod b41_gzip_layout;
//!
//! to `crates/ad-plugins-rs/src/file_hdf5.rs`. Run with
//! `cargo nextest run -p ad-plugins-rs -E 'test(b41_)'`.

use std::io::Write;

use ad_core_rs::plugin::runtime::{NDPluginProcess, SideParam, WriteVerdict};

use super::Hdf5FileProcessor;
use crate::hdf5_layout::Hdf5Layout;

#[test]
fn b41_a_gzip_layout_file_verifies_and_loads_as_c_xml_read_file_does() {
    let path = std::env::temp_dir().join(format!("b41_{}.xml.gz", std::process::id()));
    let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    gz.write_all(
        br#"<?xml version="1.0"?><hdf5_layout><group name="fromgz"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#,
    )
    .unwrap();
    std::fs::write(&path, gz.finish().unwrap()).unwrap();
    let v = path.to_str().unwrap();

    let mut proc = Hdf5FileProcessor::new();
    let mut base = asyn_rs::port::PortDriverBase::new(
        "B41",
        1,
        Default::default(),
        asyn_rs::port::InterfaceMask::NONE,
        asyn_rs::port::InterfaceMask::NONE,
    );
    ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
    proc.register_params(&mut base).unwrap();
    let file = base.find_param("HDF5_layoutFilename").unwrap();
    let valid = base.find_param("HDF5_layoutValid").unwrap();

    let out = proc.validate_octet(file, 0, v.as_bytes(), WriteVerdict::Accept(v.into()), &base);
    let loaded = Hdf5Layout::load(v).map(|l| l.groups[0].name.clone());
    std::fs::remove_file(&path).ok();
    let layout_valid = out.side.iter().find_map(|s| match s {
        SideParam::Int32 { reason, value, .. } if *reason == valid => Some(*value),
        _ => None,
    });
    assert_eq!(layout_valid, Some(1));
    assert_eq!(loaded.ok().as_deref(), Some("fromgz"));
}
