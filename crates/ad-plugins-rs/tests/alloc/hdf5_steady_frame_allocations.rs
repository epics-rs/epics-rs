//! An uncompressed frame that is one whole chunk is written from the
//! NDArray's own bytes, so no write, the first included, allocates anything a
//! frame long; a band of two frames does stage its frames. What is held of the
//! attribute values and performance rows is a chunk of them, however many
//! frames the file has.

use std::sync::Arc;

use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_plugins_rs::file_hdf5::Hdf5Writer;
use alloc_count::thread;

const SIDE: usize = 64;
const FRAME_BYTES: usize = SIDE * SIDE * size_of::<u16>();

fn frame() -> Arc<NDArray> {
    Arc::new(NDArray::new(
        vec![NDDimension::new(SIDE), NDDimension::new(SIDE)],
        NDDataType::UInt16,
    ))
}

/// The largest allocation of each of the first two writes into a file
/// `configure` set up.
fn largest_per_write(name: &str, configure: impl FnOnce(&mut Hdf5Writer)) -> [usize; 2] {
    let frame = frame();
    let path = std::env::temp_dir().join(format!("ad_alloc_hdf5_{name}_{}.h5", std::process::id()));
    let mut w = Hdf5Writer::new();
    w.set_num_capture(4);
    configure(&mut w);
    w.open_file(
        &path,
        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
        &frame,
    )
    .unwrap();
    let largest = [(); 2].map(|()| {
        let (written, counts) = thread::counted(|| w.write_file(&frame));
        written.unwrap();
        counts.largest
    });
    w.close_file().unwrap();
    std::fs::remove_file(&path).ok();
    largest
}

#[test]
fn a_whole_chunk_frame_allocates_no_frame_buffer() {
    for swmr in [false, true] {
        let largest = largest_per_write(&format!("whole_{swmr}"), |w| w.set_swmr_mode(swmr));
        assert!(
            largest.iter().all(|&l| l < FRAME_BYTES),
            "swmr {swmr}: writes allocated {largest:?} bytes at most"
        );
    }
}

#[test]
fn a_two_frame_band_stages_its_first_frame() {
    let largest = largest_per_write("band", |w| w.set_n_frames_chunks(2));
    assert!(largest[0] >= FRAME_BYTES, "{largest:?}");
}

#[test]
fn a_long_capture_holds_few_of_its_rows() {
    for swmr in [false, true] {
        let path = std::env::temp_dir().join(format!(
            "ad_alloc_hdf5_rows_{swmr}_{}.h5",
            std::process::id()
        ));
        let frame = Arc::new(NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt16));
        let mut w = Hdf5Writer::new();
        w.set_swmr_mode(swmr);
        w.set_store_attributes(true);
        // A SWMR file's performance rows are held until its close, as C's are.
        w.set_store_performance(!swmr);
        w.set_ndattr_chunk(4);
        w.set_num_capture(0);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &frame,
        )
        .unwrap();
        let ((), counts) = thread::counted(|| {
            for _ in 0..4096 {
                w.write_file(&frame).unwrap();
            }
        });
        w.close_file().unwrap();
        std::fs::remove_file(&path).ok();
        // The file's chunk index grows too, by 8 bytes a chunk, and without
        // SWMR rust-hdf5 notes a dataset's last chunks for its close, 48 bytes
        // each and 1024 of them here; the rows of these frames are 160 KiB.
        let most = if swmr { 32 } else { 64 } * 1024;
        assert!(counts.largest <= most, "swmr {swmr}: {counts:?}");
    }
}
