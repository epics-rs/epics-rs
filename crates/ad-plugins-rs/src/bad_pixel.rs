//! NDPluginBadPixel: replaces bad pixels using one of three correction modes.
//!
//! Bad pixel definitions are loaded from JSON in the AreaDetector C++ format:
//!
//! ```json
//! {"Bad pixels": [
//!   {"Pixel": [x, y], "Set": value},
//!   {"Pixel": [x, y], "Replace": [dx, dy]},
//!   {"Pixel": [x, y], "Median": [mx, my]}
//! ]}
//! ```
//!
//! Each bad pixel specifies its sensor-space `Pixel` `[x, y]` coordinate and
//! exactly one correction key:
//! - **Set**: replace with a fixed value.
//! - **Replace**: copy from a neighbor at relative offset `[dx, dy]`.
//! - **Median**: median of a `(2*mx+1) x (2*my+1)` kernel around the pixel
//!   (the `Median` values are half-extents, matching C++ `medianCoordinate`).

use asyn_rs::port::InterfaceMask;
use std::collections::{BTreeMap, HashSet};
use std::path::Path;
use std::sync::Arc;

use ad_core_rs::convert::CCastF64;
use ad_core_rs::ndarray::NDArray;
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::pixel_cast::PixelCast;
use ad_core_rs::plugin::runtime::{NDPluginProcess, ProcessResult};
use parking_lot::Mutex;
use serde::Deserialize;
use serde::de::{self, Deserializer, IgnoredAny, SeqAccess, Visitor};

use crate::named_file;

/// The correction mode for a bad pixel.
#[derive(Debug, Clone, PartialEq)]
pub enum BadPixelMode {
    /// Replace the pixel with a fixed value.
    Set { value: f64 },
    /// Replace the pixel by copying from a neighbor at relative offset (dx, dy).
    Replace { dx: i32, dy: i32 },
    /// Replace the pixel with the median of a kernel. `half_x`/`half_y` are the
    /// kernel half-extents (C++ `medianCoordinate`); the kernel spans
    /// `(2*half_x+1) x (2*half_y+1)` pixels.
    Median { half_x: i64, half_y: i64 },
}

/// A single bad pixel definition (sensor-space coordinate + correction mode).
#[derive(Debug, Clone, PartialEq)]
pub struct BadPixel {
    pub x: i64,
    pub y: i64,
    pub mode: BadPixelMode,
}

/// A coordinate pair as C reads it, `j[0]` and `j[1]` each converted to
/// `epicsInt64` (NDPluginBadPixel.cpp:265-282): a decimal truncates toward
/// zero, an element past the second is never read.
#[derive(Debug)]
struct CPair([i64; 2]);

impl<'de> Deserialize<'de> for CPair {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct CInt(i64);
        impl<'de> Deserialize<'de> for CInt {
            fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
                struct V;
                impl Visitor<'_> for V {
                    type Value = CInt;
                    fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                        f.write_str("a number")
                    }
                    fn visit_i64<E>(self, v: i64) -> Result<CInt, E> {
                        Ok(CInt(v))
                    }
                    fn visit_u64<E>(self, v: u64) -> Result<CInt, E> {
                        Ok(CInt(v as i64))
                    }
                    fn visit_f64<E>(self, v: f64) -> Result<CInt, E> {
                        Ok(CInt(v as i64))
                    }
                }
                d.deserialize_any(V)
            }
        }
        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = CPair;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("an array of two numbers")
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<CPair, A::Error> {
                let mut pair = [0; 2];
                for (i, v) in pair.iter_mut().enumerate() {
                    let CInt(n) = seq
                        .next_element()?
                        .ok_or_else(|| de::Error::invalid_length(i, &self))?;
                    *v = n;
                }
                while seq.next_element::<IgnoredAny>()?.is_some() {}
                Ok(CPair(pair))
            }
        }
        d.deserialize_seq(V)
    }
}

/// Raw JSON shape of a single bad-pixel entry, matching the C++
/// `readBadPixelFile` schema. `Pixel` is required; exactly one of `Set` /
/// `Replace` / `Median` selects the correction mode.
#[derive(Debug, Deserialize)]
struct BadPixelJson {
    #[serde(rename = "Pixel")]
    pixel: CPair,
    #[serde(rename = "Set", default)]
    set: Option<f64>,
    #[serde(rename = "Replace", default)]
    replace: Option<CPair>,
    #[serde(rename = "Median", default)]
    median: Option<CPair>,
}

/// The bad pixel list, C's `std::set<badPixel>`: keyed and ordered by the
/// sensor coordinate (y, x), the first entry for a coordinate kept
/// (NDPluginBadPixel.h:25-30, .cpp:284).
struct BadPixelList {
    ordered: BTreeMap<(i64, i64), BadPixel>,
    /// The coordinates of `ordered`, for the per-neighbour lookups.
    coordinates: HashSet<(i64, i64)>,
}

impl BadPixelList {
    fn new(pixels: Vec<BadPixel>) -> Self {
        let mut ordered = BTreeMap::new();
        for p in pixels {
            ordered.entry((p.y, p.x)).or_insert(p);
        }
        let coordinates = ordered.keys().copied().collect();
        Self {
            ordered,
            coordinates,
        }
    }

    /// Check if a sensor-space coordinate is a registered bad pixel.
    fn is_bad(&self, x: i64, y: i64) -> bool {
        self.coordinates.contains(&(y, x))
    }
}

/// Processor that corrects bad pixels in incoming arrays.
pub struct BadPixelProcessor {
    /// Behind an `Arc` so a frame can take the list out of the lock in O(1)
    /// and correct with the lock released, as C does at
    /// `NDPluginBadPixel.cpp:233`. The list is replaced wholesale, never
    /// mutated in place, so a frame that started with the previous list keeps
    /// a consistent one.
    list: Mutex<Arc<BadPixelList>>,
    file_name_idx: Option<usize>,
}

impl BadPixelProcessor {
    /// Create a new processor from a list of bad pixels.
    pub fn new(pixels: Vec<BadPixel>) -> Self {
        Self {
            list: Mutex::new(Arc::new(BadPixelList::new(pixels))),
            file_name_idx: None,
        }
    }

    /// Parse a bad pixel list from a JSON string in the C++ AreaDetector
    /// `{"Bad pixels": [...]}` format.
    ///
    /// As in C++ `readBadPixelFile`, when multiple correction keys are present
    /// the precedence is Median, then Set, then Replace (the later key wins).
    /// An entry with no correction key defaults to `Set { value: 0.0 }`.
    ///
    /// Only the first JSON value is read, as C's `file >> j` stops there. A
    /// file of `null`, an object without the key or with it null is an empty
    /// list, as C's `j["Bad pixels"]` iterates nothing there
    /// (NDPluginBadPixel.cpp:262-264).
    pub fn load_from_json(json_str: &str) -> Result<Vec<BadPixel>, serde_json::Error> {
        use serde_json::{Map, Value};
        let root: Value = serde_json::Deserializer::from_str(json_str)
            .into_iter()
            .next()
            .unwrap_or_else(|| serde_json::from_str(json_str))?;
        let list = match root {
            Value::Null => Value::Null,
            root => serde_json::from_value::<Map<String, Value>>(root)?
                .remove("Bad pixels")
                .unwrap_or(Value::Null),
        };
        let list: Option<Vec<BadPixelJson>> = serde_json::from_value(list)?;
        Ok(list
            .unwrap_or_default()
            .into_iter()
            .map(|e| {
                // C++ checks Median, then Set, then Replace; the last present
                // key wins.
                let mut mode = BadPixelMode::Set { value: 0.0 };
                if let Some(CPair(m)) = e.median {
                    mode = BadPixelMode::Median {
                        half_x: m[0],
                        half_y: m[1],
                    };
                }
                if let Some(v) = e.set {
                    mode = BadPixelMode::Set { value: v };
                }
                if let Some(CPair(r)) = e.replace {
                    mode = BadPixelMode::Replace {
                        dx: r[0] as i32,
                        dy: r[1] as i32,
                    };
                }
                BadPixel {
                    x: e.pixel.0[0],
                    y: e.pixel.0[1],
                    mode,
                }
            })
            .collect())
    }

    fn load_file(path: &Path) -> Result<Vec<BadPixel>, String> {
        let json = named_file::open(path)
            .and_then(named_file::read_text)
            .map_err(|e| e.to_string())?;
        Self::load_from_json(&json).map_err(|e| e.to_string())
    }

    /// Replace the bad pixel list.
    pub fn set_pixels(&self, pixels: Vec<BadPixel>) {
        *self.list.lock() = Arc::new(BadPixelList::new(pixels));
    }

    /// Get the current bad pixel list, in (y, x) order.
    pub fn pixels(&self) -> Vec<BadPixel> {
        self.list.lock().ordered.values().cloned().collect()
    }

    /// Apply corrections to a mutable data buffer.
    ///
    /// Mirrors C++ `fixBadPixelsT`: bad-pixel coordinates and Replace/Median
    /// neighbor coordinates are all expressed in sensor space and converted to
    /// an array offset via `pixel_offset` (C++ `computePixelOffset`).
    /// Replace/Median offsets are scaled by the array binning (`scaleX`,
    /// `scaleY`), and the "is the neighbor also bad" test queries the bad set
    /// in sensor space. Pixels are corrected in place in the list's order, so
    /// on a binned frame a later entry reads and overwrites what an earlier
    /// one wrote, as C's loop does (NDPluginBadPixel.cpp:113-131). Replace
    /// copies the element; Set and Median go through `cast`.
    #[allow(clippy::too_many_arguments)]
    fn apply_corrections<T: PixelCast + CCastF64>(
        list: &BadPixelList,
        data: &mut [T],
        width: usize,
        height: usize,
        offset_x: i64,
        offset_y: i64,
        binning_x: i64,
        binning_y: i64,
    ) {
        let scale_x = binning_x.max(1);
        let scale_y = binning_y.max(1);

        // Convert a sensor-space coordinate to a flat array offset, or None if
        // it falls outside the readout window (C++ computePixelOffset).
        //
        // The division must FLOOR, not truncate toward zero: with binning > 1
        // a sensor coordinate just left/above the readout window has a
        // negative numerator (`sx - offset_x`). Plain `/` truncates e.g.
        // `-1 / 2` to `0`, which would alias an out-of-window pixel onto array
        // index 0. `div_euclid` with a positive divisor floors, so the result
        // stays negative and is correctly rejected by the `>= 0` bounds test.
        let pixel_offset = |sx: i64, sy: i64| -> Option<usize> {
            let x = (sx - offset_x).div_euclid(binning_x.max(1));
            let y = (sy - offset_y).div_euclid(binning_y.max(1));
            if x >= 0 && y >= 0 && x < width as i64 && y < height as i64 {
                Some(y as usize * width + x as usize)
            } else {
                None
            }
        };

        for bp in list.ordered.values() {
            let Some(offset) = pixel_offset(bp.x, bp.y) else {
                continue;
            };

            let value = match &bp.mode {
                // C's `(epicsType)bp.setValue` (NDPluginBadPixel.cpp:118).
                BadPixelMode::Set { value } => T::c_cast_f64(*value),

                BadPixelMode::Replace { dx, dy } => {
                    // Neighbor coordinate in SENSOR space, scaled by binning.
                    let nx = bp.x + (*dx as i64) * scale_x;
                    let ny = bp.y + (*dy as i64) * scale_y;
                    // Skip if the replacement pixel is also a bad pixel.
                    if list.is_bad(nx, ny) {
                        continue;
                    }
                    let Some(replace_offset) = pixel_offset(nx, ny) else {
                        continue;
                    };
                    match data.get(replace_offset) {
                        Some(&v) => v,
                        None => continue,
                    }
                }

                BadPixelMode::Median { half_x, half_y } => {
                    // Kernel half-extents: spans (2*half_x+1) x (2*half_y+1).
                    let mut neighbors = Vec::new();
                    for i in -*half_y..=*half_y {
                        let cy = bp.y + i * scale_y;
                        for j in -*half_x..=*half_x {
                            if i == 0 && j == 0 {
                                continue; // skip the bad pixel itself
                            }
                            let cx = bp.x + j * scale_x;
                            // Skip other bad pixels (sensor-space lookup).
                            if list.is_bad(cx, cy) {
                                continue;
                            }
                            let Some(idx) = pixel_offset(cx, cy) else {
                                continue;
                            };
                            if let Some(&v) = data.get(idx) {
                                neighbors.push(v.to_f64());
                            }
                        }
                    }

                    if neighbors.is_empty() {
                        continue; // no valid neighbors
                    }

                    neighbors.sort_by(|a, b| {
                        a.partial_cmp(b)
                            .unwrap_or_else(|| a.is_nan().cmp(&b.is_nan()))
                    });
                    let mid = neighbors.len() / 2;
                    // C's `(epicsType)replaceValue` (NDPluginBadPixel.cpp:163).
                    T::c_cast_f64(if neighbors.len() % 2 == 0 {
                        (neighbors[mid - 1] + neighbors[mid]) / 2.0
                    } else {
                        neighbors[mid]
                    })
                }
            };

            if let Some(e) = data.get_mut(offset) {
                *e = value;
            }
        }
    }
}

impl NDPluginProcess for BadPixelProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_NONE;
    // NDPluginBadPixel.cpp:52-53, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::OCTET.or(InterfaceMask::GENERIC_POINTER);
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    /// C `NDPluginBadPixel::writeOctet` reads the file inside the write and
    /// returns `readBadPixelFile`'s status (NDPluginBadPixel.cpp:319-322),
    /// or NDPluginDriver's under its own errorMessage (:334).
    fn validate_octet(
        &self,
        reason: usize,
        _addr: i32,
        raw: &[u8],
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<Vec<u8>>,
        _params: &asyn_rs::port::PortDriverBase,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<Vec<u8>> {
        let text = String::from_utf8_lossy(raw);
        let value: &str = &text;
        use ad_core_rs::plugin::runtime::{WriteOutcome, WriteVerdict};
        let verdict = match verdict {
            WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                keep,
                message: format!(
                    "NDPluginBadPixel:writeOctet: status=3, function={reason}, value={value}"
                ),
            },
            accepted => accepted,
        };
        if Some(reason) != self.file_name_idx || value.is_empty() {
            return verdict.into();
        }
        let loaded = Self::load_file(Path::new(value));
        match loaded {
            Ok(pixels) => {
                self.set_pixels(pixels);
                WriteOutcome::from(verdict)
            }
            Err(e) => WriteOutcome::from(WriteVerdict::Refuse {
                keep: raw.to_vec(),
                message: format!(
                    "NDPluginBadPixel:writeOctet: status=3, function={reason}, value={value}"
                ),
            })
            .print(
                asyn_rs::trace::TraceMask::ERROR,
                format!(
                    "NDPluginBadPixel::readBadPixelFile JSON error parsing bad pixel file: {e}\n"
                ),
            ),
        }
        .settled()
    }
    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        let info = array.info();
        let width = info.x_size;

        let list = Arc::clone(&self.list.lock());

        // C `NDPluginBadPixel.cpp:99-109` reads the detector offset/binning from
        // the axis the image info names — `pArray->dims[pArrayInfo->xDim]` and
        // `[pArrayInfo->yDim]` — not from the physical dims[0]/dims[1]. They
        // differ for every non-RGB3 color layout (RGB1 keeps X in dims[1]).
        // Y falls back to height 1, offset 0, binning 1 when `ndims <= 1`
        // (`:105-108`).
        let [x_dim, y_dim, _] = info.user_dims();
        let offset_x = array.dims.get(x_dim).map_or(0, |d| d.offset as i64);
        let binning_x = array.dims.get(x_dim).map_or(1, |d| d.binning.max(1) as i64);
        let (height, offset_y, binning_y) = if array.dims.len() > 1 {
            let d = &array.dims[y_dim];
            (info.y_size, d.offset as i64, d.binning.max(1) as i64)
        } else {
            (1, 0, 1)
        };

        // C copies the input through the pool before correcting it, an empty
        // list included (NDPluginBadPixel.cpp:236).
        let mut out = match pool.alloc_copy(array) {
            Ok(out) => out,
            Err(e) => {
                tracing::warn!(error = %e, "bad pixel output allocation failed; dropping frame");
                return ProcessResult::empty();
            }
        };
        ad_core_rs::with_buffer_mut_typed!(out.data_mut(), |v: T| Self::apply_corrections(
            &list, v, width, height, offset_x, offset_y, binning_x, binning_y,
        ));
        ProcessResult::arrays(vec![Arc::new(out)])
    }

    fn plugin_type(&self) -> &str {
        "NDPluginBadPixel"
    }

    /// NDPluginBadPixel.cpp:66
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(true)
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        use asyn_rs::param::ParamType;
        base.create_param("BAD_PIXEL_FILE_NAME", ParamType::Octet)?;
        self.file_name_idx = base.find_param("BAD_PIXEL_FILE_NAME");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NDPluginDriver's FilePath refusal fails the write under this
    /// plugin's errorMessage.
    #[test]
    fn a_refused_file_path_write_fails() {
        let (message, function, value) = crate::test_util::refused_file_path_write(
            "BADPIX_PATH",
            BadPixelProcessor::new(vec![]),
        );
        assert_eq!(
            message,
            format!("NDPluginBadPixel:writeOctet: status=3, function={function}, value={value}")
        );
    }

    /// NDPluginBadPixel.cpp:321 `status = this->readBadPixelFile(value);`
    /// and :290 `return asynError;` on a file that does not parse.
    #[test]
    fn file_name_reads_inside_the_write_as_c_write_octet_does() {
        use ad_core_rs::plugin::runtime::{NDPluginProcess, WriteVerdict};
        let mut proc = BadPixelProcessor::new(vec![]);
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        let file = proc.file_name_idx.unwrap();
        let dir = std::env::temp_dir().join(format!("badpix-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let good = dir.join("good.json");
        std::fs::write(&good, r#"{"Bad pixels": [{"Pixel": [1, 2]}]}"#).unwrap();
        let write = |v: &str| {
            proc.validate_octet(file, 0, v.as_bytes(), WriteVerdict::Accept(v.into()), &base)
        };

        let out = write(good.to_str().unwrap());
        assert!(matches!(out.verdict, WriteVerdict::Accept(_)) && out.settled);
        assert_eq!(proc.pixels().len(), 1);

        let bad = dir.join("missing.json");
        let bad = bad.to_str().unwrap();
        let out = write(bad);
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(
            out.verdict,
            WriteVerdict::Refuse {
                keep: bad.into(),
                message: format!(
                    "NDPluginBadPixel:writeOctet: status=3, function={file}, value={bad}"
                ),
            }
        );
        assert_eq!(out.trace.len(), 1);
        assert_eq!(proc.pixels().len(), 1);
    }

    #[cfg(unix)]
    #[test]
    fn a_bad_pixel_file_is_a_regular_file() {
        let json = br#"{"Bad pixels": [{"Pixel": [1, 2]}]}"#;
        crate::test_util::with_irregular_files(json, |path| {
            let loaded = BadPixelProcessor::load_file(path);
            assert_eq!(loaded, Err("not a regular file".into()), "{path:?}");
        });
    }

    #[test]
    fn a_byte_order_mark_before_the_list_is_not_part_of_it() {
        const JSON: &[u8] = br#"{"Bad pixels": [{"Pixel": [1, 2], "Set": 3}]}"#;
        const MARK: &[u8] = b"\xEF\xBB\xBF";
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("bad.json");
        for (name, parts, loads) in [
            ("no mark", &[JSON][..], true),
            ("mark", &[MARK, JSON], true),
            ("mark alone", &[MARK], false),
            ("two marks", &[MARK, MARK, JSON], false),
            ("one byte of three", &[&MARK[..1], JSON], false),
            ("two bytes of three", &[&MARK[..2], JSON], false),
            ("mark inside", &[&JSON[..1], MARK, &JSON[1..]], false),
        ] {
            std::fs::write(&path, parts.concat()).unwrap();
            let loaded = BadPixelProcessor::load_file(&path);
            assert_eq!(loaded.ok(), loads.then(|| vec![set(1, 2, 3.0)]), "{name}");
        }
    }

    use ad_core_rs::ndarray::{NDDataType, NDDataView, NDDataViewMut, NDDimension};

    fn make_2d_array(x: usize, y: usize, fill: impl Fn(usize, usize) -> f64) -> NDArray {
        let mut arr = NDArray::new(
            vec![NDDimension::new(x), NDDimension::new(y)],
            NDDataType::Float64,
        );
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            for iy in 0..y {
                for ix in 0..x {
                    v[iy * x + ix] = fill(ix, iy);
                }
            }
        }
        arr
    }

    fn get_pixel(arr: &NDArray, x: usize, y: usize, width: usize) -> f64 {
        arr.data().get_as_f64(y * width + x).unwrap()
    }

    fn set(x: i64, y: i64, value: f64) -> BadPixel {
        BadPixel {
            x,
            y,
            mode: BadPixelMode::Set { value },
        }
    }

    #[test]
    fn test_set_mode() {
        let arr = make_2d_array(4, 4, |_, _| 100.0);
        let pixels = vec![set(1, 1, 0.0), set(3, 2, 42.0)];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        assert_eq!(result.output_arrays.len(), 1);
        let out = &result.output_arrays[0];
        assert!((get_pixel(out, 1, 1, 4) - 0.0).abs() < 1e-10);
        assert!((get_pixel(out, 3, 2, 4) - 42.0).abs() < 1e-10);
        assert!((get_pixel(out, 0, 0, 4) - 100.0).abs() < 1e-10);
    }

    #[test]
    fn test_r9_67_readout_offset_comes_from_the_user_dims_axis() {
        // R9-67 family. C takes the detector readout offset/binning from the axis
        // the image info names — `pArray->dims[pArrayInfo->xDim]` /
        // `[pArrayInfo->yDim]` (NDPluginBadPixel.cpp:99-104) — while the port read
        // the physical dims[0]/dims[1]. On RGB1 (`[color, x, y]`) dims[0] is the
        // COLOUR axis, so the port used the colour axis's offset as the X readout
        // offset and corrected the wrong pixel.
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        // RGB1: dims = [color=3, x=4, y=2]. The X axis (dims[1]) carries a
        // readout offset of 2; the colour axis carries none.
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(2),
            ],
            NDDataType::Float64,
        );
        arr.dims[1].offset = 2;
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            v.iter_mut().for_each(|x| *x = 100.0);
        }

        // Sensor coordinate (3, 0). C: x = 3 - offsetX(2) = 1, y = 0
        //   → buffer offset y * xSize + x = 1.
        // Pre-fix the port took offsetX from dims[0] (the colour axis, offset 0)
        //   → x = 3, buffer offset 3.
        let proc = BadPixelProcessor::new(vec![set(3, 0, 7.0)]);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);
        let out = &result.output_arrays[0];

        assert_eq!(out.data().get_as_f64(1), Some(7.0), "corrected element 1");
        assert_eq!(
            out.data().get_as_f64(3),
            Some(100.0),
            "element 3 must be untouched — that is where the physical-index bug wrote"
        );
    }

    #[test]
    fn test_replace_mode() {
        let arr = make_2d_array(4, 4, |x, y| (x + y * 4) as f64);
        // Replace pixel (2,2) with value from (3,2)
        let pixels = vec![BadPixel {
            x: 2,
            y: 2,
            mode: BadPixelMode::Replace { dx: 1, dy: 0 },
        }];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        // (3,2) = 3 + 2*4 = 11
        assert!((get_pixel(out, 2, 2, 4) - 11.0).abs() < 1e-10);
    }

    #[test]
    fn test_replace_skip_bad_neighbor() {
        let arr = make_2d_array(4, 4, |_, _| 50.0);
        // Both (1,1) and (2,1) are bad. (1,1) tries to replace from (2,1), also bad.
        let pixels = vec![
            BadPixel {
                x: 1,
                y: 1,
                mode: BadPixelMode::Replace { dx: 1, dy: 0 },
            },
            set(2, 1, 0.0),
        ];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        // (1,1) unchanged (50.0) since replacement source is bad
        assert!((get_pixel(out, 1, 1, 4) - 50.0).abs() < 1e-10);
        // (2,1) set to 0.0
        assert!((get_pixel(out, 2, 1, 4) - 0.0).abs() < 1e-10);
    }

    #[test]
    fn test_median_mode() {
        // 7x7 image with one hot pixel at center; half-extent 1 => 3x3 kernel.
        let arr = make_2d_array(7, 7, |x, y| if x == 3 && y == 3 { 1000.0 } else { 10.0 });

        let pixels = vec![BadPixel {
            x: 3,
            y: 3,
            mode: BadPixelMode::Median {
                half_x: 1,
                half_y: 1,
            },
        }];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        // All 8 neighbors have value 10.0, so median = 10.0
        assert!((get_pixel(out, 3, 3, 7) - 10.0).abs() < 1e-10);
    }

    #[test]
    fn test_median_half_extent_kernel_size() {
        // Regression: Median[mx,my] is a HALF-EXTENT; half_x=3 must sample a
        // 7x7 neighborhood, not 3x3. A 9x9 image with a ring of hot pixels at
        // radius 3 (only reachable by a 7x7 kernel) shifts the median.
        let arr = make_2d_array(9, 9, |x, y| {
            let dx = x as i64 - 4;
            let dy = y as i64 - 4;
            // Hot pixels on the kernel boundary at distance 3.
            if dx.abs() == 3 || dy.abs() == 3 {
                100.0
            } else {
                10.0
            }
        });

        // half extent 3 => 7x7 kernel reaches the radius-3 ring.
        let pixels = vec![BadPixel {
            x: 4,
            y: 4,
            mode: BadPixelMode::Median {
                half_x: 3,
                half_y: 3,
            },
        }];
        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);
        let out = &result.output_arrays[0];
        // 7x7 kernel minus center = 48 pixels. The radius-3 ring contributes
        // 24 hot (100.0) pixels and the interior 24 are 10.0; sorted median of
        // 48 values lands at the 10.0/100.0 boundary => (10+100)/2 = 55.0.
        assert!((get_pixel(out, 4, 4, 9) - 55.0).abs() < 1e-10);

        // With a half-extent of 1 (3x3 kernel) the ring is NOT sampled and
        // the median stays at 10.0 — proving the kernel size depends on the
        // half-extent.
        let pixels = vec![BadPixel {
            x: 4,
            y: 4,
            mode: BadPixelMode::Median {
                half_x: 1,
                half_y: 1,
            },
        }];
        let proc = BadPixelProcessor::new(pixels);
        let result = proc.process_array(&arr, &pool);
        let out = &result.output_arrays[0];
        assert!((get_pixel(out, 4, 4, 9) - 10.0).abs() < 1e-10);
    }

    #[test]
    fn test_median_skips_bad_neighbors() {
        let arr = make_2d_array(7, 7, |_, _| 10.0);
        // Center and one neighbor are both bad
        let pixels = vec![
            BadPixel {
                x: 3,
                y: 3,
                mode: BadPixelMode::Median {
                    half_x: 1,
                    half_y: 1,
                },
            },
            set(2, 3, 999.0),
        ];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        // 7 valid neighbors (excluding center and (2,3)), all 10.0
        assert!((get_pixel(out, 3, 3, 7) - 10.0).abs() < 1e-10);
    }

    #[test]
    fn test_boundary_pixel() {
        let arr = make_2d_array(4, 4, |_, _| 20.0);
        let pixels = vec![BadPixel {
            x: 0,
            y: 0,
            mode: BadPixelMode::Median {
                half_x: 1,
                half_y: 1,
            },
        }];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        // Only 3 valid neighbors: (1,0), (0,1), (1,1)
        assert!((get_pixel(out, 0, 0, 4) - 20.0).abs() < 1e-10);
    }

    #[test]
    fn test_replace_out_of_bounds() {
        let arr = make_2d_array(4, 4, |_, _| 50.0);
        // Replace (0,0) from (-1,0) - out of bounds
        let pixels = vec![BadPixel {
            x: 0,
            y: 0,
            mode: BadPixelMode::Replace { dx: -1, dy: 0 },
        }];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        assert!((get_pixel(out, 0, 0, 4) - 50.0).abs() < 1e-10);
    }

    #[test]
    fn test_load_from_json_cpp_schema() {
        // C++ AreaDetector bad-pixel file format.
        let json = r#"{"Bad pixels": [
            {"Pixel": [10, 20], "Set": 0},
            {"Pixel": [5, 3], "Replace": [1, 0]},
            {"Pixel": [7, 8], "Median": [3, 3]}
        ]}"#;

        let pixels = BadPixelProcessor::load_from_json(json).unwrap();
        assert_eq!(pixels.len(), 3);
        assert_eq!(pixels[0].x, 10);
        assert_eq!(pixels[0].y, 20);
        assert_eq!(pixels[0].mode, BadPixelMode::Set { value: 0.0 });
        assert_eq!(pixels[1].mode, BadPixelMode::Replace { dx: 1, dy: 0 });
        assert_eq!(
            pixels[2].mode,
            BadPixelMode::Median {
                half_x: 3,
                half_y: 3
            }
        );
    }

    #[test]
    fn test_load_from_json_no_key_defaults_to_set_zero() {
        // An entry with only "Pixel" defaults to Set { value: 0.0 } (C++ leaves
        // the mode at its default badPixelModeSet with setValue 0).
        let json = r#"{"Bad pixels": [{"Pixel": [1, 2]}]}"#;
        let pixels = BadPixelProcessor::load_from_json(json).unwrap();
        assert_eq!(pixels.len(), 1);
        assert_eq!(pixels[0].mode, BadPixelMode::Set { value: 0.0 });
    }

    /// C's reader (NDPluginBadPixel.cpp:257-285) takes an empty or null
    /// list as no pixels, truncates decimal coordinates, reads two elements
    /// of a pair and stops after the first JSON value; it still refuses an
    /// empty file, a pair short of two numbers and an entry without Pixel.
    #[test]
    fn load_from_json_accepts_what_c_reads() {
        for empty in ["{}", r#"{"Bad pixels": null}"#, "null", "{} trailing"] {
            assert_eq!(
                BadPixelProcessor::load_from_json(empty).unwrap(),
                [],
                "{empty}"
            );
        }
        let json = r#"{"Bad pixels": [{"Pixel": [1.9, -2.7], "Median": [1.0, 2, 3]}]} x"#;
        assert_eq!(
            BadPixelProcessor::load_from_json(json).unwrap(),
            [BadPixel {
                x: 1,
                y: -2,
                mode: BadPixelMode::Median {
                    half_x: 1,
                    half_y: 2
                },
            }]
        );
        for refused in [
            "",
            "[]",
            r#"{"Bad pixels": [{"Pixel": [1]}]}"#,
            r#"{"Bad pixels": [{"Pixel": [1, "a"]}]}"#,
            r#"{"Bad pixels": [{"Set": 1}]}"#,
        ] {
            assert!(
                BadPixelProcessor::load_from_json(refused).is_err(),
                "{refused}"
            );
        }
    }

    #[test]
    fn test_no_bad_pixels_passthrough() {
        let arr = make_2d_array(4, 4, |x, y| (x + y * 4) as f64);
        let proc = BadPixelProcessor::new(vec![]);
        let pool = NDArrayPool::new(1_000_000);
        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);

        assert_eq!(result.output_arrays.len(), 1);
        // C copies the input into its own pool with or without bad pixels
        // (:236), which is the buffer an AC0 plugin keeps cached.
        assert!(!Arc::ptr_eq(&result.output_arrays[0], &arr));
        assert_eq!(result.output_arrays[0].pool_id(), pool.id());
        for iy in 0..4 {
            for ix in 0..4 {
                let expected = (ix + iy * 4) as f64;
                let actual = get_pixel(&result.output_arrays[0], ix, iy, 4);
                assert!((actual - expected).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn test_bad_pixel_outside_image() {
        let arr = make_2d_array(4, 4, |_, _| 10.0);
        let pixels = vec![set(100, 100, 999.0)];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        assert!((get_pixel(out, 0, 0, 4) - 10.0).abs() < 1e-10);
    }

    #[test]
    fn test_u8_data() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for val in v.iter_mut() {
                *val = 100;
            }
        }

        let pixels = vec![set(1, 1, 0.0)];

        let proc = BadPixelProcessor::new(pixels);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);

        let out = &result.output_arrays[0];
        assert!((get_pixel(out, 1, 1, 4) - 0.0).abs() < 1e-10);
        assert!((get_pixel(out, 0, 0, 4) - 100.0).abs() < 1e-10);
    }

    /// A 1-D frame is one row: C sizes Y as 1 (NDPluginBadPixel.cpp:105-108).
    #[test]
    fn a_1d_frame_is_corrected_as_one_row() {
        let mut arr = NDArray::new(vec![NDDimension::new(8)], NDDataType::Float64);
        arr.data_mut()
            .fill_from_f64(&[0.0, 1.0, 1000.0, 3.0, 4.0, 5.0, 1000.0, 7.0]);
        let pixels = vec![
            set(2, 0, 99.0),
            BadPixel {
                x: 6,
                y: 0,
                mode: BadPixelMode::Median {
                    half_x: 1,
                    half_y: 1,
                },
            },
        ];
        let proc = BadPixelProcessor::new(pixels);
        let out = proc.process_array(&Arc::new(arr), &NDArrayPool::new(1_000_000));
        let v = out.output_arrays[0]
            .data()
            .as_slice::<f64>()
            .unwrap()
            .to_vec();
        assert_eq!(v, [0.0, 1.0, 99.0, 3.0, 4.0, 5.0, 6.0, 7.0]);
    }

    /// C keeps the first entry for a coordinate and corrects in (y, x)
    /// order in place (NDPluginBadPixel.h:25-30, .cpp:113-131, :284).
    #[test]
    fn entries_follow_c_set_order_and_correct_in_place() {
        let correct = |pixels: Vec<BadPixel>, bin_x: usize| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::Float64);
            arr.dims[0].binning = bin_x;
            arr.data_mut().fill_from_f64(&[1.0, 2.0, 3.0, 4.0]);
            let proc = BadPixelProcessor::new(pixels);
            let out = proc.process_array(&Arc::new(arr), &NDArrayPool::new(1_000_000));
            out.output_arrays[0]
                .data()
                .as_slice::<f64>()
                .unwrap()
                .to_vec()
        };
        let replace = BadPixel {
            x: 2,
            y: 0,
            mode: BadPixelMode::Replace { dx: -1, dy: 0 },
        };
        let duplicate = correct(vec![set(1, 0, 5.0), set(1, 0, 9.0)], 1)[1];
        let binned = correct(vec![set(1, 0, 7.0), set(0, 0, 5.0)], 2)[0];
        let reread = correct(vec![replace, set(1, 0, 7.0)], 2)[1];
        assert_eq!((duplicate, binned, reread), (5.0, 7.0, 7.0));
    }

    /// Replace copies the element, `pData[offset] = pData[replaceOffset]`
    /// (NDPluginBadPixel.cpp:131): a 64-bit value keeps every bit.
    #[test]
    fn replace_copies_a_64_bit_element_exactly() {
        let big = (1i64 << 60) + 1;
        let arr = NDArray::with_data(
            vec![NDDimension::new(2)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec(vec![big, 0]),
        );
        let replace = BadPixel {
            x: 1,
            y: 0,
            mode: BadPixelMode::Replace { dx: -1, dy: 0 },
        };
        let proc = BadPixelProcessor::new(vec![replace]);
        let out = proc.process_array(&Arc::new(arr), &NDArrayPool::new(1_000_000));
        assert_eq!(
            out.output_arrays[0].data().as_slice::<i64>(),
            Some(&[big, big][..])
        );
    }

    /// C stores a Set value with a plain cast (NDPluginBadPixel.cpp:118):
    /// 300 into UInt8 is 44 and -1 is 255, 70000 into Int16 is 4464.
    #[test]
    fn set_values_take_c_cast() {
        let proc = BadPixelProcessor::new(vec![set(0, 0, 300.0), set(1, 0, -1.0)]);
        let arr = NDArray::with_data(
            vec![NDDimension::new(2)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec(vec![7u8, 7]),
        );
        let out = proc.process_array(&Arc::new(arr), &NDArrayPool::new(0));
        assert_eq!(
            out.output_arrays[0].data().as_slice::<u8>(),
            Some(&[44, 255][..])
        );
        let proc = BadPixelProcessor::new(vec![set(0, 0, 70000.0)]);
        let arr = NDArray::with_data(
            vec![NDDimension::new(1)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec(vec![7i16]),
        );
        let out = proc.process_array(&Arc::new(arr), &NDArrayPool::new(0));
        assert_eq!(
            out.output_arrays[0].data().as_slice::<i16>(),
            Some(&[4464][..])
        );
    }

    #[test]
    fn test_set_pixels() {
        let proc = BadPixelProcessor::new(vec![]);
        assert!(proc.pixels().is_empty());

        proc.set_pixels(vec![set(0, 0, 0.0)]);
        assert_eq!(proc.pixels().len(), 1);
    }

    #[test]
    fn bad_pixel_output_comes_from_the_pool_and_is_reused() {
        let arr = make_2d_array(4, 4, |_, _| 100.0);
        let proc = BadPixelProcessor::new(vec![set(1, 1, 0.0)]);
        let pool = NDArrayPool::new(0);

        let arr = Arc::new(arr);
        let first = proc.process_array(&arr, &pool).output_arrays.remove(0);
        assert_eq!(first.pool_id(), pool.id());
        assert!((get_pixel(&first, 1, 1, 4) - 0.0).abs() < 1e-10);
        assert!((get_pixel(&first, 0, 0, 4) - 100.0).abs() < 1e-10);
        let NDDataView::F64(v) = first.data().view() else {
            panic!("expected F64 buffer");
        };
        let ptr = v.as_ptr();
        drop(first);

        let second = proc.process_array(&arr, &pool).output_arrays.remove(0);
        let NDDataView::F64(v) = second.data().view() else {
            panic!("expected F64 buffer");
        };
        assert_eq!(v.as_ptr(), ptr, "the second frame reuses the freed buffer");
        assert_eq!(pool.num_alloc_buffers(), 1);
    }

    /// `sort_by` may panic on an order that is not total, above 20 elements.
    #[test]
    fn test_median_sorts_nans_after_every_number() {
        let median = |fill: &dyn Fn(usize) -> f64| {
            let arr = make_2d_array(7, 7, |x, y| fill(y * 7 + x));
            let proc = BadPixelProcessor::new(vec![BadPixel {
                x: 3,
                y: 3,
                mode: BadPixelMode::Median {
                    half_x: 3,
                    half_y: 3,
                },
            }]);
            let result = proc.process_array(&Arc::new(arr), &NDArrayPool::new(1_000_000));
            get_pixel(&result.output_arrays[0], 3, 3, 7)
        };
        let number = |i: usize| ((i * 37) % 49) as f64;
        for nan_every in [3, 7, 48] {
            let fill = |i: usize| match i {
                _ if i % nan_every != 0 => number(i),
                _ if i % 2 == 0 => f64::NAN,
                _ => -f64::NAN,
            };
            // The kernel is the image without its centre, element 24.
            let mut numbers: Vec<f64> = (0..49)
                .filter(|&i| i != 24)
                .map(fill)
                .filter(|v| !v.is_nan())
                .collect();
            numbers.sort_by(f64::total_cmp);
            let want = (numbers[23] + numbers[24]) / 2.0;
            assert_eq!(median(&fill), want, "one NaN in {nan_every}");
        }
        assert!(median(&|i| if i < 30 { f64::NAN } else { 1.0 }).is_nan());
    }
}
