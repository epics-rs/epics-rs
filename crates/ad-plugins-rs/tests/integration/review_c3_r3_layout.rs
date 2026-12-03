//! Third review of c3: a UTF-16 layout file whose surrogate pair straddles
//! byte 90. C NDFileHDF5LayoutXML::load_xml (NDFileHDF5LayoutXML.cpp:133,
//! :142-154) fails the big-endian file, where UTF16BEToUTF8 returns -2 on
//! the high surrogate that ends libxml2's first 90 bytes; the byte order
//! mark decides here and both byte orders load.

use ad_plugins_rs::hdf5_layout::Hdf5Layout;

/// `<hdf5_layout><group name="x…x𐀀"/></hdf5_layout>` with a BOM, the pair
/// at bytes 88-91.
fn layout(le: bool) -> Vec<u8> {
    let head = r#"<hdf5_layout><group name=""#;
    let pad = (88 - 2 - 2 * head.len()) / 2;
    let text = format!("{head}{}\u{10000}\"/></hdf5_layout>", "x".repeat(pad));
    let mut b = if le {
        vec![0xFF, 0xFE]
    } else {
        vec![0xFE, 0xFF]
    };
    for u in text.encode_utf16() {
        b.extend(if le { u.to_le_bytes() } else { u.to_be_bytes() });
    }
    b
}

fn load(le: bool) -> bool {
    let path = std::env::temp_dir().join(format!("r3_layout_{le}_{}.xml", std::process::id()));
    std::fs::write(&path, layout(le)).unwrap();
    let ok = Hdf5Layout::from_file(&path).is_ok();
    std::fs::remove_file(&path).ok();
    ok
}

#[test]
fn review_r3_layout_loads_a_big_endian_surrogate_pair_across_byte_90() {
    assert!(load(false));
}

#[test]
fn review_r3_layout_loads_the_little_endian_twin() {
    assert!(load(true));
}
