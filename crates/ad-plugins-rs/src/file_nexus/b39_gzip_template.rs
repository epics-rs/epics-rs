//! A gzip-compressed NeXus template file is refused (TemplateFileValid 0);
//! C decompresses and loads it.
//!
//! C (ADCore 6c53844e): NDFileNexus::loadTemplateFile reads the template with
//! `xmlReadFile(fullFilename, NULL, 0)` (NDFileNexus.cpp:829) and sets
//! NDFileNexusTemplateValid from its result (:835, :843). ADSupport's libxml2
//! 2.9.4 defines HAVE_ZLIB_H on Linux unconditionally
//! (supportApp/xml2Src/os/Linux/config_64.h:267; the Makefile links its zlib,
//! :7-12), so xmlRegisterDefaultInputCallbacks registers the gzip reader last
//! (xmlIO.c:2327-2330), the lookup tries it first (:2641-2650), and
//! xmlGzfileOpen opens the file with `gzopen` (:1198), which inflates a gzip
//! file and passes any other file through.
//!
//! Rust at 5709ce4632: `NexusFileProcessor::load_template` reads the file with
//! `std::fs::read_to_string` (`crates/ad-plugins-rs/src/file_nexus.rs:1043`),
//! so the gzip bytes fail as UTF-8. At fix/ad-replan b847f6d342 it reads them
//! with `std::fs::read` (:916) and `parse_nexus_template` (:94) refuses them as
//! XML. `flate2` is already a dependency of ad-plugins-rs.
//!
//! Fails at 5709ce4632 and at b847f6d342 (TemplateFileValid 0).
//!
//! Drop in as `crates/ad-plugins-rs/src/file_nexus/b39_gzip_template.rs`
//! (a child of file_nexus, for `crate::test_util`), and add
//!
//!     #[cfg(test)]
//!     mod b39_gzip_template;
//!
//! to `crates/ad-plugins-rs/src/file_nexus.rs`. Run with
//! `cargo nextest run -p ad-plugins-rs -E 'test(b39_)'`.

use std::io::Write;

use super::NexusFileProcessor;

#[test]
fn b39_a_gzip_template_file_loads_as_c_xml_read_file_does() {
    let path = std::env::temp_dir().join(format!("b39_{}.xml.gz", std::process::id()));
    let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    gz.write_all(
        br#"<NXroot><NXentry name="e"><NXdata name="d"><x type="pArray"/></NXdata></NXentry></NXroot>"#,
    )
    .unwrap();
    std::fs::write(&path, gz.finish().unwrap()).unwrap();

    let (handle, _rx, _jh) = crate::test_util::running("B39_GZIP", NexusFileProcessor::new());
    let port = handle.port_runtime().port_handle();
    let reason = |name: &str| {
        port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
            .unwrap()
            .reason
    };
    port.submit_blocking(
        asyn_rs::request::RequestOp::OctetWrite {
            data: path.to_str().unwrap().as_bytes().to_vec(),
        },
        asyn_rs::user::AsynUser::new(reason("TEMPLATE_FILE_NAME")),
    )
    .unwrap();
    assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
    let valid = port
        .read_int32_blocking(reason("TEMPLATE_FILE_VALID"), 0)
        .unwrap();
    std::fs::remove_file(&path).ok();
    assert_eq!(valid, 1);
}
