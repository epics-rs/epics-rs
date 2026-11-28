//! An uncompressed frame written into an open HDF5 file stages its bytes in
//! the buffer the frame before grew, so it allocates nothing a frame long.

use std::sync::Arc;

use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_plugins_rs::file_hdf5::Hdf5Writer;
use alloc_count::thread;

const SIDE: usize = 64;

#[test]
fn a_second_frame_allocates_no_frame_buffer() {
    let frame = Arc::new(NDArray::new(
        vec![NDDimension::new(SIDE), NDDimension::new(SIDE)],
        NDDataType::UInt16,
    ));
    for swmr in [false, true] {
        let path = std::env::temp_dir().join(format!(
            "ad_alloc_hdf5_steady_{}_{swmr}.h5",
            std::process::id()
        ));
        let mut w = Hdf5Writer::new();
        w.set_swmr_mode(swmr);
        w.set_num_capture(3);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &frame,
        )
        .unwrap();
        w.write_file(&frame).unwrap();
        let (written, counts) = thread::counted(|| w.write_file(&frame));
        written.unwrap();
        w.close_file().unwrap();
        std::fs::remove_file(&path).ok();
        let largest = counts.largest;
        assert!(
            largest < SIDE * SIDE * size_of::<u16>(),
            "swmr {swmr}: a {largest}-byte allocation"
        );
    }
}
