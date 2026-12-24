use asyn_rs::port::InterfaceMask;
use std::collections::{HashMap, VecDeque};
use std::fmt::Write as _;
use std::sync::Arc;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
use ad_core_rs::ndarray::NDArray;
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::port_state::PortState;
use ad_core_rs::plugin::runtime::{NDPluginProcess, ParamUpdate, ProcessResult};
use ad_core_rs::xml::{self, Front, Token};
use asyn_rs::trace::TraceMask;
use epics_base_rs::types::c_cast;
use epics_libcom_rs::cfmt::CFloat;
use serde::Deserialize;

/// Position mode: Discard consumes positions, Keep cycles through them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosMode {
    Discard,
    Keep,
}

/// JSON-deserializable position list.
#[derive(Debug, Deserialize)]
pub struct PositionList {
    pub positions: Vec<HashMap<String, f64>>,
}

/// Asyn param indices for the 17 NDPosPlugin params (resolved in
/// `register_params`). Names match the C `str_NDPos_*` drvInfo strings
/// (`NDPosPlugin.h:39-55`) so the `NDPosPlugin.template` records bind.
#[derive(Default, Clone, Copy)]
struct PosParamIndices {
    filename: Option<usize>,
    file_valid: Option<usize>,
    clear: Option<usize>,
    running: Option<usize>,
    restart: Option<usize>,
    delete: Option<usize>,
    mode: Option<usize>,
    append: Option<usize>,
    current_qty: Option<usize>,
    current_index: Option<usize>,
    current_pos: Option<usize>,
    missing_frames: Option<usize>,
    duplicate_frames: Option<usize>,
    expected_id: Option<usize>,
    id_name: Option<usize>,
    id_difference: Option<usize>,
    id_start: Option<usize>,
}

/// NDPosPlugin processor: attaches position metadata to arrays from a position list.
pub struct PosPluginProcessor {
    state: PortState<PosPluginState>,
    attributes: Option<ad_core_rs::plugin::runtime::PluginAttributes>,
}

/// The position cursor and the frame-ID tracking counters. One frame consumes
/// a position, advances the cursor and posts the counters together.
struct PosPluginState {
    /// C `positionArray`: one list for both modes, read at `index`.
    positions: VecDeque<HashMap<String, f64>>,
    mode: PosMode,
    index: usize,
    running: bool,
    expected_id: i32,
    /// C `NDPos_IDStart` (default 1): the value `ExpectedID` is reset to on
    /// every Running write (NDPosPlugin.cpp:420,232-234).
    id_start: i32,
    /// C `NDPos_IDDifference` (default 1): the step `ExpectedID` advances by
    /// per frame and per dropped frame (NDPosPlugin.cpp:103,115,193).
    id_difference: i32,
    missing_frames: i32,
    duplicate_frames: i32,
    /// C `NDPos_IDName`: empty reads the frame ID from uniqueId.
    id_name: String,
    params: PosParamIndices,
}

impl PosPluginProcessor {
    pub fn new(mode: PosMode) -> Self {
        Self {
            state: PortState::new(PosPluginState::new(mode)),
            attributes: None,
        }
    }

    /// Load positions from a JSON string.
    pub fn load_positions_json(&self, json_str: &str) -> Result<usize, serde_json::Error> {
        self.state.lock().load_positions_json(json_str)
    }

    /// Load positions from an XML string (C++ NDPosPlugin `pos_layout` format).
    pub fn load_positions_xml(&self, xml_str: &str) -> Result<usize, String> {
        self.state.lock().load_positions_xml(xml_str.as_bytes())
    }

    /// Load positions from a string, auto-detecting format.
    pub fn load_positions_auto(&self, content: &str) -> Result<usize, String> {
        self.state.lock().load_positions_auto(content.as_bytes())
    }

    /// Load positions directly.
    pub fn load_positions(&self, positions: Vec<HashMap<String, f64>>) {
        self.state.lock().load_positions(positions);
    }

    /// Start processing.
    pub fn start(&self) {
        self.state.lock().start();
    }

    /// Stop processing.
    pub fn stop(&self) {
        self.state.lock().stop();
    }

    /// Clear all positions.
    pub fn clear(&self) {
        self.state.lock().clear();
    }

    pub fn missing_frames(&self) -> i32 {
        self.state.lock().missing_frames
    }

    pub fn duplicate_frames(&self) -> i32 {
        self.state.lock().duplicate_frames
    }

    pub fn remaining_positions(&self) -> usize {
        self.state.lock().remaining_positions()
    }
}

impl PosPluginState {
    fn new(mode: PosMode) -> Self {
        Self {
            positions: VecDeque::new(),
            mode,
            index: 0,
            running: false,
            expected_id: 0,
            id_start: 1,
            id_difference: 1,
            missing_frames: 0,
            duplicate_frames: 0,
            id_name: String::new(),
            params: PosParamIndices::default(),
        }
    }

    /// Load positions from a JSON string.
    fn load_positions_json(&mut self, json_str: &str) -> Result<usize, serde_json::Error> {
        let list: PositionList = serde_json::from_str(json_str)?;
        Ok(self.append(list.positions))
    }

    /// Load positions from an XML string (C++ NDPosPlugin `pos_layout` format).
    ///
    /// Expected XML format (matching `NDPosPluginFileReader`):
    /// ```xml
    /// <pos_layout>
    ///   <dimensions>
    ///     <dimension name="x"/>
    ///     <dimension name="y"/>
    ///   </dimensions>
    ///   <positions>
    ///     <position x="1" y="2"/>
    ///     <position x="3" y="4"/>
    ///   </positions>
    /// </pos_layout>
    /// ```
    ///
    /// Each `<dimension name="N"/>` declares an ordered dimension; each
    /// `<position .../>` carries one attribute per dimension, and the attribute
    /// value (parsed as f64) is stored under the dimension name. A position
    /// missing any declared dimension's attribute is rejected (matching C
    /// `addPosition` returning `asynError`).
    fn load_positions_xml(&mut self, xml: &[u8]) -> Result<usize, String> {
        Ok(self.append(parse_positions_xml(xml)?))
    }

    /// Load positions from a JSON object, this port's format, or from
    /// `pos_layout` XML, which C reads from every file.
    ///
    /// C refuses a JSON file: libxml cannot read it, so `validateXML` fails,
    /// FileValid goes 0 and the write fails (NDPosPluginFileReader.cpp:45-55,
    /// NDPosPlugin.cpp:312-314). JSON stays an extension of this port.
    fn load_positions_auto(&mut self, content: &[u8]) -> Result<usize, String> {
        if !content.trim_ascii_start().starts_with(b"{") {
            return self.load_positions_xml(content);
        }
        std::str::from_utf8(content)
            .map_err(|e| e.to_string())
            .and_then(|json| self.load_positions_json(json).map_err(|e| e.to_string()))
            .map_err(|e| format!("JSON parse error: {e}"))
    }

    /// Load the positions `NDPos_Filename` names. C reads a value holding
    /// `<pos_layout>` as the XML itself and anything else as a file path
    /// (NDPosPluginFileReader.cpp:34-38).
    fn load_filename(&mut self, value: &str) -> Result<usize, String> {
        if value.contains("<pos_layout>") {
            return self.load_positions_xml(value.as_bytes());
        }
        let bytes = crate::xml_file::read(value).map_err(|e| format!("{value}: {e}"))?;
        self.load_positions_auto(&bytes)
    }

    /// Load positions directly.
    fn load_positions(&mut self, positions: Vec<HashMap<String, f64>>) {
        self.append(positions);
    }

    /// C appends a load to the list, leaving the cursor where it is
    /// (`positionArray.insert(positionArray.end(), ...)`, NDPosPlugin.cpp:309).
    fn append(&mut self, positions: Vec<HashMap<String, f64>>) -> usize {
        let count = positions.len();
        self.positions.extend(positions);
        count
    }

    /// Start processing.
    ///
    /// C `writeInt32(NDPos_Running)` resets `ExpectedID` to `IDStart` and does
    /// nothing else (NDPosPlugin.cpp:230-235) — in particular it does *not*
    /// clear MissingFrames/DuplicateFrames, which persist across runs until a
    /// client writes them (they are zeroed only in the constructor).
    fn start(&mut self) {
        self.running = true;
        self.expected_id = self.id_start;
    }

    /// Stop processing.
    fn stop(&mut self) {
        self.running = false;
    }

    /// Clear all positions.
    fn clear(&mut self) {
        self.positions.clear();
        self.index = 0;
    }

    /// C `NDPos_CurrentQty`, `positionArray.size()` in both modes.
    fn remaining_positions(&self) -> usize {
        self.positions.len()
    }

    /// C `std::advance(it, index)` in both modes (NDPosPlugin.cpp:145-148).
    fn current_position(&self) -> Option<&HashMap<String, f64>> {
        self.positions.get(self.index)
    }

    /// Whether a position remains to be consumed at the current cursor — C's
    /// `size > 0` (Discard) / `index < size` (Keep) guard
    /// (NDPosPlugin.cpp:99,113).
    fn has_position(&self) -> bool {
        match self.mode {
            PosMode::Discard => !self.positions.is_empty(),
            PosMode::Keep => self.index < self.positions.len(),
        }
    }

    fn advance(&mut self) {
        match self.mode {
            PosMode::Discard => {
                self.positions.pop_front();
            }
            PosMode::Keep => {
                self.index += 1;
            }
        }
    }

    /// The frame's ID: uniqueId, or the Int32 value of the attribute IDName
    /// names (NDPosPlugin.cpp:62-86). The error is C's trace text.
    fn frame_id(&self, array: &NDArray) -> Result<i32, String> {
        if self.id_name.is_empty() {
            return Ok(array.unique_id);
        }
        match array.attributes.get(&self.id_name) {
            // C's `epicsInt32 IDValue` at :69 shadows the ID it compares,
            // which stays 0 and drops every frame as a duplicate; not copied.
            Some(attr) => attribute_int32(&attr.value).ok_or_else(|| {
                format!(
                    "could not retrieve expected ID from attribute [{}]",
                    self.id_name
                )
            }),
            None => Err(format!("could not find attribute [{}]", self.id_name)),
        }
    }

    /// C `setIntegerParam(NDPos_Running, NDPOS_IDLE)` from the frame path
    /// (NDPosPlugin.cpp:58, :108, :120, :199): the next frame finds the
    /// plugin idle.
    fn set_idle(&mut self, updates: &mut Vec<ParamUpdate>) {
        if self.running {
            self.running = false;
            push_int(updates, self.params.running, 0);
        }
    }

    /// C `NDPos_CurrentQty` (Discard) or `NDPos_CurrentIndex` (Keep), the
    /// one of the two C sets after moving through the list (:111, :123,
    /// :187, :190).
    fn push_cursor(&self, updates: &mut Vec<ParamUpdate>) {
        match self.mode {
            PosMode::Discard => push_int(
                updates,
                self.params.current_qty,
                self.remaining_positions() as i32,
            ),
            PosMode::Keep => push_int(updates, self.params.current_index, self.index as i32),
        }
    }

    /// The parameters this state shows, for a frame that evaluates its
    /// attributes once the state is unlocked: a put may have moved on by then.
    /// Mode is not among them, whose number as written is only the port's.
    fn shown(&self) -> Vec<ParamUpdate> {
        let p = &self.params;
        let mut shown = Vec::new();
        self.push_cursor(&mut shown);
        for (param, value) in [
            (p.running, i32::from(self.running)),
            (p.expected_id, self.expected_id),
            (p.missing_frames, self.missing_frames),
            (p.duplicate_frames, self.duplicate_frames),
            (p.id_start, self.id_start),
            (p.id_difference, self.id_difference),
        ] {
            push_int(&mut shown, param, value);
        }
        push_str(&mut shown, p.id_name, self.id_name.clone());
        shown
    }
}

/// Push an `Int32` param update only when the param index is resolved.
fn push_int(updates: &mut Vec<ParamUpdate>, idx: Option<usize>, value: i32) {
    if let Some(i) = idx {
        updates.push(ParamUpdate::int32(i, value));
    }
}

/// Push an `Octet` param update only when the param index is resolved.
fn push_str(updates: &mut Vec<ParamUpdate>, idx: Option<usize>, value: String) {
    if let Some(i) = idx {
        updates.push(ParamUpdate::octet(i, value));
    }
}

/// Parse positions from the C++ NDPosPlugin `pos_layout` XML format.
///
/// Mirrors `NDPosPluginFileReader::loadXML` over a document libxml accepts
/// (`validateXML` refuses any other): each `<dimension name="N"/>` appends a
/// dimension, and each `<position .../>` with attributes builds a
/// `map<dimension, value>` over the dimensions declared before it. A position
/// missing a dimension's attribute, or whose value has no number for
/// [`stream_double`], is dropped (C `addPosition` returns `asynError` and
/// pushes nothing).
fn parse_positions_xml(xml: &[u8]) -> Result<Vec<HashMap<String, f64>>, String> {
    let doc = xml::parse(xml, Front::Reader).map_err(|e| e.0)?;
    let mut dimensions: Vec<&str> = Vec::new();
    let mut positions = Vec::new();
    for token in doc.tokens() {
        let Token::Open(e) = token else { continue };
        match e.name() {
            // addDimension and addPosition both stop at
            // `!xmlTextReaderHasAttributes`, which counts a defaulted
            // namespace declaration but no other DTD default.
            "dimension" if e.attrs().next().is_some() => dimensions.extend(e.attr("name")),
            "position" if e.attrs().next().is_some() => positions.extend(
                dimensions
                    .iter()
                    .map(|&d| Some((d.to_string(), stream_double(e.attr(d)?)?)))
                    .collect::<Option<HashMap<_, _>>>(),
            ),
            _ => {}
        }
    }
    Ok(positions)
}

/// C's `std::stringstream(value) >> index` (NDPosPluginFileReader.cpp:196-198):
/// skips C-locale whitespace, then reads the longest number and ignores the
/// rest, so `" 3"` reads 3 and `"4abc"` 4. A value that is one finite
/// number whole reads as that number in both, so only the rest is scanned.
fn stream_double(value: &str) -> Option<f64> {
    value
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .or_else(|| {
            let value = value.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
            crate::file_hdf5::read_double(value).map(|(v, _)| v)
        })
}

/// A line C's processCallbacks prints with `"%s::%s ..."`, driverName and
/// functionName.
fn trace_line(mask: TraceMask, text: std::fmt::Arguments) -> (TraceMask, String) {
    (
        mask,
        format!("NDPosPlugin::NDPosPlugin::processCallbacks {text}\n"),
    )
}

/// C `NDAttribute::getValue(NDAttrInt32, ...)` (NDAttribute.cpp:349-387):
/// the C cast of a number, an error for a string or undefined value.
fn attribute_int32(value: &NDAttrValue) -> Option<i32> {
    Some(match *value {
        NDAttrValue::Int8(v) => v.into(),
        NDAttrValue::UInt8(v) => v.into(),
        NDAttrValue::Int16(v) => v.into(),
        NDAttrValue::UInt16(v) => v.into(),
        NDAttrValue::Int32(v) => v,
        NDAttrValue::UInt32(v) => v as i32,
        NDAttrValue::Int64(v) => v as i32,
        NDAttrValue::UInt64(v) => v as i32,
        NDAttrValue::Float32(v) => c_cast::f64_to_i32(v.into()),
        NDAttrValue::Float64(v) => c_cast::f64_to_i32(v),
        NDAttrValue::String(_) | NDAttrValue::Undefined => return None,
    })
}

/// C's loop over the position's `std::map` (NDPosPlugin.cpp:149-166): one
/// Float64 attribute per dimension in key order, described "Position of
/// NDArray", and the `[k=v,...]` CurrentPos text.
fn position_attributes(position: &HashMap<String, f64>) -> (String, Vec<NDAttribute>) {
    let mut keys: Vec<&String> = position.keys().collect();
    keys.sort();
    let mut attributes = Vec::with_capacity(keys.len());
    let mut current_pos = String::from("[");
    for (n, key) in keys.into_iter().enumerate() {
        let value = position[key];
        if n > 0 {
            current_pos.push(',');
        }
        current_pos.push_str(key);
        current_pos.push('=');
        // `ostream << double` is `%g` (:159).
        let _ = write!(current_pos, "{}", CFloat(value).g());
        attributes.push(NDAttribute::new_static(
            key.clone(),
            "Position of NDArray",
            NDAttrSource::Driver,
            NDAttrValue::Float64(value),
        ));
    }
    current_pos.push(']');
    (current_pos, attributes)
}

impl NDPluginProcess for PosPluginProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_MULTIDEVICE;
    // NDPosPlugin.cpp:372-373, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::INT32_ARRAY
        .or(InterfaceMask::FLOAT64)
        .or(InterfaceMask::FLOAT64_ARRAY)
        .or(InterfaceMask::GENERIC_POINTER);
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;
    // NDPosPlugin.cpp:260; no writeFloat64 override.
    const WRITE_INT32_EPILOGUE: ad_core_rs::plugin::runtime::WriteEpilogue =
        ad_core_rs::plugin::runtime::WriteEpilogue::Zero;
    /// NDPosPlugin.cpp:203.
    const READ_ATTRIBUTES: bool = false;

    fn bind_attributes(&mut self, attributes: ad_core_rs::plugin::runtime::PluginAttributes) {
        self.attributes = Some(attributes);
    }

    /// C `NDPosPlugin::writeInt32` drops the base refusal (NDPosPlugin.cpp:260);
    /// not copied. A kept refusal carries the errorMessage C's `if (status)`
    /// sets (:262-265). Running/Mode/Restart/Delete set their side
    /// params inside the write (:230-250); every NDPos param C reads per
    /// frame is mirrored here, before the next write can read it.
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        _params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        use ad_core_rs::plugin::runtime::{WriteOutcome, WriteVerdict};
        let out = WriteOutcome::from(match verdict {
            WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                keep,
                message: format!(
                    "NDPosPlugin::writeInt32: status=3, function={reason}, value={value}"
                ),
            },
            accepted => accepted,
        });
        self.state.write(reason, 0, |s| {
            let p = s.params;
            let is = |i: Option<usize>| i == Some(reason);
            let int = |out: WriteOutcome<i32>, i: Option<usize>, v: i32| match i {
                Some(i) => out.set_int32(i, 0, v),
                None => out,
            };
            let empty = |out: WriteOutcome<i32>, i: Option<usize>| match i {
                Some(i) => out.set_octet(i, 0, ""),
                None => out,
            };
            let out = if is(p.running) {
                // :54 `running == NDPOS_RUNNING`; ExpectedID resets on any write.
                s.running = value == 1;
                s.expected_id = s.id_start;
                int(out, p.expected_id, s.id_start)
            } else if is(p.mode) {
                s.mode = match value {
                    1 => PosMode::Keep,
                    _ => PosMode::Discard,
                };
                s.index = 0;
                int(out, p.current_index, 0)
            } else if is(p.restart) {
                s.index = 0;
                empty(int(out, p.current_index, 0), p.current_pos)
            } else if is(p.delete) {
                s.clear();
                int(
                    empty(int(out, p.current_index, 0), p.current_pos),
                    p.current_qty,
                    0,
                )
            } else if is(p.id_start) {
                s.id_start = value;
                out
            } else if is(p.id_difference) {
                s.id_difference = value;
                out
            } else if is(p.expected_id) {
                s.expected_id = value;
                out
            } else if is(p.missing_frames) {
                s.missing_frames = value;
                out
            } else if is(p.duplicate_frames) {
                s.duplicate_frames = value;
                out
            } else {
                return out;
            };
            out.settled()
        })
    }

    /// C `NDPosPlugin::writeOctet(NDPos_Filename)` loads the positions inside
    /// the write and fails it on invalid XML (NDPosPlugin.cpp:295-315).
    /// NDPluginDriver's failure carries the same errorMessage (:326).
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
        let refused =
            || format!("NDPosPlugin:writeOctet: status=3, function={reason}, value={value}");
        self.state.write(reason, 0, |state| {
            if Some(reason) == state.params.id_name {
                state.id_name = String::from_utf8_lossy(&verdict.kept()).into_owned();
            }
            if Some(reason) != state.params.filename {
                return match verdict {
                    WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                        keep,
                        message: refused(),
                    },
                    accepted => accepted,
                }
                .into();
            }
            let set = |out: WriteOutcome<Vec<u8>>, i: Option<usize>, v: i32| match i {
                Some(i) => out.set_int32(i, 0, v),
                None => out,
            };
            let (valid, qty) = (state.params.file_valid, state.params.current_qty);
            match state.load_filename(value) {
                Ok(_) => {
                    let n = state.remaining_positions() as i32;
                    set(
                        set(WriteVerdict::Accept(raw.to_vec()).into(), valid, 1),
                        qty,
                        n,
                    )
                }
                Err(_) => set(
                    WriteVerdict::Refuse {
                        keep: raw.to_vec(),
                        message: refused(),
                    }
                    .into(),
                    valid,
                    0,
                ),
            }
            .settled()
        })
    }

    /// C `NDPosPlugin::processCallbacks` (NDPosPlugin.cpp:30-206) in its
    /// order: every set C makes on a path is posted, and the frame goes on
    /// only when it got a position.
    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        let attributes = self.attributes.as_ref().filter(|a| !a.is_empty());
        let mut updates = Vec::new();
        let (mut state, _) = self.state.frame(&mut updates);
        let s = &mut *state;
        if !s.running {
            // C only reaches callParamCallbacks and endProcessCallbacks
            // inside `if (running == NDPOS_RUNNING)` (:54, :201-204).
            return ProcessResult::empty();
        }
        let p = s.params;
        let mut trace = Vec::new();
        let mut out = None;
        if !s.has_position() {
            // :56-59
            s.set_idle(&mut updates);
        } else {
            let mut skip = false;
            match s.frame_id(array) {
                Err(e) => {
                    trace.push(trace_line(TraceMask::ERROR, format_args!("ERROR: {e}")));
                    s.set_idle(&mut updates);
                }
                // :91-126: drop a position per missing frame, stepping
                // ExpectedID by IDDifference, until caught up or out.
                Ok(id) if s.expected_id < id => {
                    trace.push(trace_line(
                        TraceMask::WARNING,
                        format_args!(
                            "WARNING: possible frame drop detected: expected ID [{}] received ID [{id}]",
                            s.expected_id
                        ),
                    ));
                    while s.expected_id < id && s.has_position() {
                        s.advance();
                        s.expected_id = s.expected_id.wrapping_add(s.id_difference);
                        s.missing_frames = s.missing_frames.wrapping_add(1);
                    }
                    if !s.has_position() {
                        s.set_idle(&mut updates);
                    }
                    s.push_cursor(&mut updates);
                    push_int(&mut updates, p.expected_id, s.expected_id);
                    push_int(&mut updates, p.missing_frames, s.missing_frames);
                }
                // :127-135
                Ok(id) if s.expected_id > id => {
                    trace.push(trace_line(
                        TraceMask::ERROR,
                        format_args!(
                            "ERROR: dropping frame! possible duplicate detected: expected ID [{}] received ID [{id}]",
                            s.expected_id
                        ),
                    ));
                    s.duplicate_frames = s.duplicate_frames.wrapping_add(1);
                    push_int(&mut updates, p.duplicate_frames, s.duplicate_frames);
                    skip = true;
                }
                Ok(_) => {}
            }
            if !skip && s.running {
                let position = s.current_position().cloned().unwrap_or_default();
                match pool.alloc_copy(array) {
                    Ok(copy) => {
                        let shown = attributes.map(|a| (a, s.shown()));
                        let (current_pos, position) = position_attributes(&position);
                        push_str(&mut updates, p.current_pos, current_pos);
                        out = Some((copy, shown, position));
                    }
                    // :168-179; C dereferences the NULL copy at :143 before
                    // this check, not copied. The frame still takes its
                    // position below.
                    Err(_) => trace.push(trace_line(
                        TraceMask::ERROR,
                        format_args!(
                            "ERROR: dropped frame! Could not allocate the required buffer"
                        ),
                    )),
                }
                // :181-194
                s.advance();
                s.push_cursor(&mut updates);
                s.expected_id = s.expected_id.wrapping_add(s.id_difference);
                push_int(&mut updates, p.expected_id, s.expected_id);
            }
        }
        // :197-200: C sets Running idle when the list is empty, after the
        // frame took the last position, which still goes on (:202).
        if s.positions.is_empty() {
            s.set_idle(&mut updates);
        }
        drop(state);
        let out = out.map(|(mut copy, shown, position)| {
            // C `getAttributes` on the copy (:143), before the positions. It
            // waits for the port, where a put may be waiting for the state.
            if let Some((attributes, shown)) = shown {
                attributes.get_attributes(&mut copy.attributes, &shown);
            }
            for attribute in position {
                copy.attributes.append(attribute);
            }
            Arc::new(copy)
        });
        let mut result = ProcessResult::sink(updates);
        result.output_arrays.extend(out);
        result.trace = trace;
        result
    }

    fn plugin_type(&self) -> &str {
        // C sets PluginType to "NDPositionPlugin" (NDPosPlugin.cpp:402), not the
        // class name.
        "NDPositionPlugin"
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        use asyn_rs::param::ParamType;
        let state = self.state.get_mut();
        // 17 params in C createParam order (NDPosPlugin.cpp:383-399).
        base.create_param("NDPos_Filename", ParamType::Octet)?;
        base.create_param("NDPos_FileValid", ParamType::Int32)?;
        base.create_param("NDPos_Clear", ParamType::Int32)?;
        base.create_param("NDPos_Running", ParamType::Int32)?;
        base.create_param("NDPos_Restart", ParamType::Int32)?;
        base.create_param("NDPos_Delete", ParamType::Int32)?;
        base.create_param("NDPos_Mode", ParamType::Int32)?;
        base.create_param("NDPos_Append", ParamType::Int32)?;
        base.create_param("NDPos_CurrentQty", ParamType::Int32)?;
        base.create_param("NDPos_CurrentIndex", ParamType::Int32)?;
        base.create_param("NDPos_CurrentPos", ParamType::Octet)?;
        base.create_param("NDPos_MissingFrames", ParamType::Int32)?;
        base.create_param("NDPos_DuplicateFrames", ParamType::Int32)?;
        base.create_param("NDPos_ExpectedID", ParamType::Int32)?;
        base.create_param("NDPos_IDName", ParamType::Octet)?;
        base.create_param("NDPos_IDDifference", ParamType::Int32)?;
        base.create_param("NDPos_IDStart", ParamType::Int32)?;

        state.params.filename = base.find_param("NDPos_Filename");
        state.params.file_valid = base.find_param("NDPos_FileValid");
        state.params.clear = base.find_param("NDPos_Clear");
        state.params.running = base.find_param("NDPos_Running");
        state.params.restart = base.find_param("NDPos_Restart");
        state.params.delete = base.find_param("NDPos_Delete");
        state.params.mode = base.find_param("NDPos_Mode");
        state.params.append = base.find_param("NDPos_Append");
        state.params.current_qty = base.find_param("NDPos_CurrentQty");
        state.params.current_index = base.find_param("NDPos_CurrentIndex");
        state.params.current_pos = base.find_param("NDPos_CurrentPos");
        state.params.missing_frames = base.find_param("NDPos_MissingFrames");
        state.params.duplicate_frames = base.find_param("NDPos_DuplicateFrames");
        state.params.expected_id = base.find_param("NDPos_ExpectedID");
        state.params.id_name = base.find_param("NDPos_IDName");
        state.params.id_difference = base.find_param("NDPos_IDDifference");
        state.params.id_start = base.find_param("NDPos_IDStart");

        // C constructor defaults (NDPosPlugin.cpp:402-426).
        if let Some(i) = state.params.mode {
            base.set_int32_param(i, 0, state.mode as i32)?;
        }
        if let Some(i) = state.params.file_valid {
            base.set_int32_param(i, 0, 0)?;
        }
        if let Some(i) = state.params.current_index {
            base.set_int32_param(i, 0, 0)?;
        }
        if let Some(i) = state.params.current_qty {
            base.set_int32_param(i, 0, state.remaining_positions() as i32)?;
        }
        if let Some(i) = state.params.current_pos {
            base.set_string_param(i, 0, String::new())?;
        }
        if let Some(i) = state.params.running {
            base.set_int32_param(i, 0, 0)?;
        }
        if let Some(i) = state.params.id_name {
            base.set_string_param(i, 0, String::new())?;
        }
        if let Some(i) = state.params.id_difference {
            base.set_int32_param(i, 0, 1)?;
        }
        if let Some(i) = state.params.id_start {
            base.set_int32_param(i, 0, 1)?;
        }
        if let Some(i) = state.params.expected_id {
            base.set_int32_param(i, 0, 1)?;
        }
        if let Some(i) = state.params.missing_frames {
            base.set_int32_param(i, 0, 0)?;
        }
        if let Some(i) = state.params.duplicate_frames {
            base.set_int32_param(i, 0, 0)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod b35_reader_nsdef;

#[cfg(test)]
mod b40_gzip_positions;

#[cfg(test)]
mod tests {
    use super::*;

    /// NDPluginDriver's FilePath refusal fails the write under this
    /// plugin's errorMessage.
    #[test]
    fn a_refused_file_path_write_fails() {
        let (message, function, value) = crate::test_util::refused_file_path_write(
            "POS_PATH",
            PosPluginProcessor::new(PosMode::Discard),
        );
        assert_eq!(
            message,
            format!("NDPosPlugin:writeOctet: status=3, function={function}, value={value}")
        );
    }

    /// NDPosPlugin.cpp:260 drops the base refusal; a Pos port returns it.
    #[test]
    fn a_refused_base_write_fails() {
        let (message, function, value) = crate::test_util::refused_base_write(
            "POS_REFUSED",
            PosPluginProcessor::new(PosMode::Discard),
        );
        assert_eq!(
            message,
            format!("NDPosPlugin::writeInt32: status=3, function={function}, value={value}")
        );
    }
    use ad_core_rs::ndarray::{NDDataType, NDDimension};

    fn make_array(id: i32) -> NDArray {
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.unique_id = id;
        arr
    }

    #[test]
    fn test_discard_mode() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut pos1 = HashMap::new();
        pos1.insert("X".into(), 1.5);
        pos1.insert("Y".into(), 2.3);
        let mut pos2 = HashMap::new();
        pos2.insert("X".into(), 3.1);
        pos2.insert("Y".into(), 4.2);

        proc.load_positions(vec![pos1, pos2]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);

        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        let x = result.output_arrays[0]
            .attributes
            .get("X")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 1.5).abs() < 1e-10);

        let result = proc.process_array(&Arc::new(make_array(2)), &pool);
        let x = result.output_arrays[0]
            .attributes
            .get("X")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 3.1).abs() < 1e-10);

        assert_eq!(proc.remaining_positions(), 0);
    }

    /// C `getAttributes` on the copy (NDPosPlugin.cpp:143) comes before the
    /// position attributes (:161-162) and the CurrentIndex step (:190): a
    /// position overrides a file attribute of its name, and a PARAM reads the
    /// index the frame was taken at.
    #[test]
    fn the_plugin_attributes_precede_the_position() {
        use crate::test_util::{publish, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let proc = PosPluginProcessor::new(PosMode::Keep);
        let positions = [10.0, 20.0].map(|x| HashMap::from([("X".to_string(), x)]));
        proc.load_positions(positions.to_vec());
        proc.start();
        let xml = r#"<Attributes>
            <Attribute name="X" type="CONST" source="file"/>
            <Attribute name="Index" type="PARAM" source="NDPos_CurrentIndex" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) = with_attributes_file("POS_ATTRS", proc, xml);
        let value = |a: &NDArray, name: &str| a.attributes.get(name).map(|a| a.value.clone());
        for (id, x) in [(1, 10.0), (2, 20.0)] {
            publish(&handle, &make_array(id));
            let out = rx.blocking_recv().unwrap();
            assert_eq!(value(&out, "X"), Some(NDAttrValue::Float64(x)));
            assert_eq!(value(&out, "Index"), Some(NDAttrValue::Int32(id - 1)));
        }
    }

    #[test]
    fn test_attribute_description() {
        // C NDPosPlugin.cpp:161 sets the attribute description "Position of NDArray".
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut pos = HashMap::new();
        pos.insert("X".into(), 1.5);
        proc.load_positions(vec![pos]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        let attr = result.output_arrays[0].attributes.get("X").unwrap();
        assert_eq!(attr.description, "Position of NDArray");
    }

    #[test]
    fn test_keep_mode() {
        let proc = PosPluginProcessor::new(PosMode::Keep);
        let mut pos1 = HashMap::new();
        pos1.insert("X".into(), 10.0);
        let mut pos2 = HashMap::new();
        pos2.insert("X".into(), 20.0);

        proc.load_positions(vec![pos1, pos2]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);

        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        let x = result.output_arrays[0]
            .attributes
            .get("X")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 10.0).abs() < 1e-10);

        let result = proc.process_array(&Arc::new(make_array(2)), &pool);
        let x = result.output_arrays[0]
            .attributes
            .get("X")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 20.0).abs() < 1e-10);

        // Stops at end of list (no wrapping): the exhausted frame is dropped and
        // the plugin goes idle (ADP-38).
        let result = proc.process_array(&Arc::new(make_array(3)), &pool);
        assert!(result.output_arrays.is_empty());
        assert!(!proc.state.lock().running);
    }

    #[test]
    fn test_exhaustion_stops_and_drops() {
        // ADP-38: when positions run out, C sets Running=IDLE and emits no
        // downstream callback (no bare frame forwarded). Keep mode reaches
        // the end only at the next frame (NDPosPlugin.cpp:56-59).
        let proc = PosPluginProcessor::new(PosMode::Keep);
        proc.state.lock().params.running = Some(5);
        let mut p1 = HashMap::new();
        p1.insert("x".into(), 1.0);
        proc.load_positions(vec![p1]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        // Frame 1 consumes the only position.
        let r1 = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(r1.output_arrays.len(), 1);
        // Frame 2 finds no positions: dropped, Running posted IDLE, plugin idle.
        let r2 = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert!(r2.output_arrays.is_empty());
        assert!(!proc.state.lock().running);
        use ad_core_rs::plugin::runtime::ParamUpdate;
        assert!(r2.param_updates.iter().any(|u| matches!(
            u,
            ParamUpdate::Int32 {
                reason: 5,
                value: 0,
                ..
            }
        )));
    }

    /// The Int32 values a frame posts to `reason`, in order.
    fn posted(result: &ProcessResult, reason: usize) -> Vec<i32> {
        result
            .param_updates
            .iter()
            .filter_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: r, value, ..
                } if *r == reason => Some(*value),
                _ => None,
            })
            .collect()
    }

    fn x_positions(n: usize) -> Vec<HashMap<String, f64>> {
        (0..n)
            .map(|i| HashMap::from([("X".into(), i as f64)]))
            .collect()
    }

    /// NDPosPlugin.cpp:197-202: the frame that takes the last Discard
    /// position goes on and posts Running idle with it.
    #[test]
    fn the_last_discard_position_posts_running_idle_with_its_frame() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().params.running = Some(5);
        proc.load_positions(x_positions(2));
        proc.start();
        let pool = NDArrayPool::new(1_000_000);
        let r1 = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert!(posted(&r1, 5).is_empty());
        let r2 = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert_eq!(r2.output_arrays.len(), 1);
        assert_eq!(posted(&r2, 5), [0]);
    }

    /// C is idle after the last Discard position, so a load before the next
    /// frame does not resume it without a Running write.
    #[test]
    fn a_load_after_the_last_discard_position_does_not_resume() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.load_positions(x_positions(1));
        proc.start();
        let pool = NDArrayPool::new(1_000_000);
        proc.process_array(&Arc::new(make_array(1)), &pool);
        proc.load_positions(x_positions(1));
        let r = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert!(r.output_arrays.is_empty());
    }

    /// NDPosPlugin.cpp:194: every frame that gets a position posts the next
    /// ExpectedID.
    #[test]
    fn expected_id_is_posted_per_frame() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().params.expected_id = Some(7);
        proc.load_positions(x_positions(3));
        proc.start();
        let pool = NDArrayPool::new(1_000_000);
        let r = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(posted(&r, 7), [2]);
        let r = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert_eq!(posted(&r, 7), [3]);
    }

    /// NDPosPlugin.cpp:107-126, :201: a gap that uses up the list posts the
    /// counters it moved as well as Running idle.
    #[test]
    fn a_gap_that_uses_up_the_list_posts_the_counters() {
        for (mode, cursor) in [(PosMode::Discard, 0), (PosMode::Keep, 2)] {
            let proc = PosPluginProcessor::new(mode);
            {
                let p = &mut proc.state.lock().params;
                p.running = Some(5);
                p.current_qty = Some(6);
                p.current_index = Some(8);
                p.expected_id = Some(7);
                p.missing_frames = Some(9);
            }
            proc.load_positions(x_positions(2));
            proc.start();
            let pool = NDArrayPool::new(1_000_000);
            let r = proc.process_array(&Arc::new(make_array(5)), &pool);
            assert!(r.output_arrays.is_empty());
            let cursor_reason = if mode == PosMode::Discard { 6 } else { 8 };
            assert_eq!(posted(&r, cursor_reason), [cursor], "{mode:?}");
            assert_eq!(posted(&r, 7), [3], "{mode:?}");
            assert_eq!(posted(&r, 9), [2], "{mode:?}");
            assert_eq!(posted(&r, 5), [0], "{mode:?}");
        }
    }

    /// C's int counters wrap; a client can write IDDifference and the
    /// frame counters up to i32::MAX.
    #[test]
    fn the_id_counters_wrap_as_c_ints_do() {
        let proc = PosPluginProcessor::new(PosMode::Keep);
        proc.load_positions(x_positions(3));
        proc.start();
        let pool = NDArrayPool::new(1_000_000);
        let state = || proc.state.lock();
        state().id_difference = i32::MAX;
        proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(state().expected_id, i32::MIN);
        *state() = PosPluginState {
            missing_frames: i32::MAX,
            duplicate_frames: i32::MAX,
            positions: x_positions(3).into(),
            running: true,
            expected_id: 1,
            ..PosPluginState::new(PosMode::Keep)
        };
        proc.process_array(&Arc::new(make_array(2)), &pool);
        assert_eq!(proc.missing_frames(), i32::MIN);
        proc.process_array(&Arc::new(make_array(0)), &pool);
        assert_eq!(proc.duplicate_frames(), i32::MIN);
    }

    /// NDPosPlugin.cpp:168-194: a frame whose copy cannot be allocated is
    /// dropped but still takes its position and ExpectedID step, so the
    /// next frame is not counted missing.
    #[test]
    fn a_frame_without_a_buffer_still_takes_its_position() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().params.expected_id = Some(7);
        proc.load_positions(x_positions(2));
        proc.start();
        let r = proc.process_array(&Arc::new(make_array(1)), &NDArrayPool::new(1));
        assert!(r.output_arrays.is_empty());
        assert_eq!(posted(&r, 7), [2]);
        assert_eq!(
            r.trace,
            [(
                TraceMask::ERROR,
                "NDPosPlugin::NDPosPlugin::processCallbacks ERROR: dropped frame! Could not allocate the required buffer\n".to_string()
            )]
        );
        let r = proc.process_array(&Arc::new(make_array(2)), &NDArrayPool::new(1_000_000));
        let x = r.output_arrays[0].attributes.get("X").unwrap();
        assert_eq!(x.value, NDAttrValue::Float64(1.0));
        assert_eq!(proc.missing_frames(), 0);
    }

    /// NDPosPlugin.cpp:92-94, :128-130: a gap prints a warning and a
    /// duplicate an error.
    #[test]
    fn missing_and_duplicate_frames_print_c_s_lines() {
        let proc = PosPluginProcessor::new(PosMode::Keep);
        proc.load_positions(x_positions(3));
        proc.start();
        let pool = NDArrayPool::new(1_000_000);
        let line = |mask, text: &str| {
            vec![(
                mask,
                format!("NDPosPlugin::NDPosPlugin::processCallbacks {text}\n"),
            )]
        };
        let r = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert_eq!(
            r.trace,
            line(
                TraceMask::WARNING,
                "WARNING: possible frame drop detected: expected ID [1] received ID [2]"
            )
        );
        let r = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(
            r.trace,
            line(
                TraceMask::ERROR,
                "ERROR: dropping frame! possible duplicate detected: expected ID [3] received ID [1]"
            )
        );
    }

    #[test]
    fn test_missing_frames() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut pos1 = HashMap::new();
        pos1.insert("X".into(), 1.0);
        let mut pos2 = HashMap::new();
        pos2.insert("X".into(), 2.0);
        let mut pos3 = HashMap::new();
        pos3.insert("X".into(), 3.0);

        proc.load_positions(vec![pos1, pos2, pos3]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);

        proc.process_array(&Arc::new(make_array(1)), &pool);

        // Frame 3 (skip frame 2)
        let result = proc.process_array(&Arc::new(make_array(3)), &pool);
        assert_eq!(proc.missing_frames(), 1);
        let x = result.output_arrays[0]
            .attributes
            .get("X")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 3.0).abs() < 1e-10);
    }

    #[test]
    fn test_duplicate_frames() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut pos1 = HashMap::new();
        pos1.insert("X".into(), 1.0);
        let mut pos2 = HashMap::new();
        pos2.insert("X".into(), 2.0);

        proc.load_positions(vec![pos1, pos2]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);

        proc.process_array(&Arc::new(make_array(1)), &pool);

        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert_eq!(proc.duplicate_frames(), 1);
        assert!(result.output_arrays.is_empty());
    }

    #[test]
    fn test_load_json() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let json = r#"{"positions": [{"X": 1.5, "Y": 2.3}, {"X": 3.1, "Y": 4.2}]}"#;
        let count = proc.load_positions_json(json).unwrap();
        assert_eq!(count, 2);
        assert_eq!(proc.remaining_positions(), 2);
    }

    #[test]
    fn test_idle_drops_frame() {
        // ADP-35: when idle (not running) C emits no downstream callback; the
        // frame is dropped, not passed through.
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        assert!(result.output_arrays.is_empty());
    }

    #[test]
    fn test_load_xml() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let xml = r#"<pos_layout>
  <dimensions>
    <dimension name="x"/>
  </dimensions>
  <positions>
    <position x="1.5"/>
    <position x="2.3"/>
    <position x="3.7"/>
  </positions>
</pos_layout>"#;
        let count = proc.load_positions_xml(xml).unwrap();
        assert_eq!(count, 3);
        assert_eq!(proc.remaining_positions(), 3);
    }

    #[test]
    fn test_load_xml_dimension_keyed() {
        // C NDPosPluginFileReader keys each position attribute by dimension name
        // and keeps positions in document order (no index sort).
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let xml = r#"<pos_layout>
  <dimensions>
    <dimension name="x"/>
    <dimension name="y"/>
  </dimensions>
  <positions>
    <position x="10" y="100"/>
    <position x="20" y="200"/>
  </positions>
</pos_layout>"#;
        let count = proc.load_positions_xml(xml).unwrap();
        assert_eq!(count, 2);

        proc.start();
        let pool = NDArrayPool::new(1_000_000);

        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        let attrs = &result.output_arrays[0].attributes;
        assert!((attrs.get("x").unwrap().value.as_f64().unwrap() - 10.0).abs() < 1e-10);
        assert!((attrs.get("y").unwrap().value.as_f64().unwrap() - 100.0).abs() < 1e-10);

        let result = proc.process_array(&Arc::new(make_array(2)), &pool);
        let attrs = &result.output_arrays[0].attributes;
        assert!((attrs.get("x").unwrap().value.as_f64().unwrap() - 20.0).abs() < 1e-10);
        assert!((attrs.get("y").unwrap().value.as_f64().unwrap() - 200.0).abs() < 1e-10);
    }

    #[test]
    fn test_load_xml_rejects_incomplete_position() {
        // A position missing a declared dimension's attribute is rejected whole
        // (C addPosition returns asynError), matching the per-position drop.
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let xml = r#"<pos_layout>
  <dimensions>
    <dimension name="x"/>
    <dimension name="y"/>
  </dimensions>
  <positions>
    <position x="1" y="2"/>
    <position x="3"/>
    <position x="5" y="6"/>
  </positions>
</pos_layout>"#;
        let count = proc.load_positions_xml(xml).unwrap();
        assert_eq!(count, 2);
    }

    #[test]
    fn test_load_auto_json() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let json = r#"{"positions": [{"X": 1.5}]}"#;
        let count = proc.load_positions_auto(json).unwrap();
        assert_eq!(count, 1);
    }

    #[test]
    fn test_load_auto_xml() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="99.9"/></positions></pos_layout>"#;
        let count = proc.load_positions_auto(xml).unwrap();
        assert_eq!(count, 1);
    }

    #[test]
    fn test_load_xml_empty() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions></positions></pos_layout>"#;
        let count = proc.load_positions_xml(xml).unwrap();
        assert_eq!(count, 0);
    }

    #[test]
    fn test_param_posts_to_registered_indices() {
        // ADP-33: posts land on the registered MissingFrames/DuplicateFrames/
        // CurrentQty indices, never the old hardcoded 0/1.
        use ad_core_rs::plugin::runtime::ParamUpdate;
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().params.missing_frames = Some(20);
        proc.state.lock().params.duplicate_frames = Some(21);
        proc.state.lock().params.current_qty = Some(22);

        proc.load_positions(x_positions(3));
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        // Frame 1 is missing: the gap drops a position, the frame takes one.
        let result = proc.process_array(&Arc::new(make_array(2)), &pool);
        assert_eq!(posted(&result, 20), [1]);
        assert_eq!(posted(&result, 22), [2, 1]);
        assert!(
            !result
                .param_updates
                .iter()
                .any(|u| matches!(u, ParamUpdate::Int32 { reason: 0, .. }))
        );
    }

    /// NDPosPlugin.cpp:301-313: a valid file sets `NDPos_FileValid` 1 and
    /// `NDPos_CurrentQty`, an invalid one `NDPos_FileValid` 0 and
    /// `status = asynError`.
    #[test]
    fn filename_loads_inside_the_write_as_c_write_octet_does() {
        use ad_core_rs::plugin::runtime::{SideParam, WriteVerdict};
        let mut proc = PosPluginProcessor::new(PosMode::Discard);
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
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
        let write = |v: &str| {
            proc.validate_octet(file, 0, v.as_bytes(), WriteVerdict::Accept(v.into()), &base)
        };
        let side = |i: usize, v: i32| SideParam::Int32 {
            reason: i,
            addr: 0,
            value: v,
        };

        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="1"/><position x="2"/></positions></pos_layout>"#;
        let out = write(xml);
        assert_eq!(out.verdict, WriteVerdict::Accept(xml.into()));
        assert_eq!(out.side, vec![side(valid, 1), side(qty, 2)]);
        assert!(out.settled);
        assert_eq!(proc.remaining_positions(), 2);

        let bad = "/nonexistent/positions.xml";
        let out = write(bad);
        assert_eq!(
            out.verdict,
            WriteVerdict::Refuse {
                keep: bad.into(),
                message: format!("NDPosPlugin:writeOctet: status=3, function={file}, value={bad}"),
            }
        );
        assert_eq!(out.side, vec![side(valid, 0)]);
        assert_eq!(proc.remaining_positions(), 2);
    }

    /// NDPosPlugin.cpp:309 `positionArray.insert(positionArray.end(), ...)`
    /// and :185 `positionArray.erase(positionArray.begin())`: one list, so a
    /// load appends and Keep never sees what Discard consumed.
    #[test]
    fn positions_are_one_list_as_c_position_array_is() {
        let at = |x: f64| HashMap::from([("x".to_string(), x)]);
        let mut state = PosPluginState::new(PosMode::Discard);
        state.load_positions(vec![at(1.0), at(2.0)]);
        state.load_positions(vec![at(3.0)]);
        assert_eq!(state.remaining_positions(), 3);
        state.advance();
        state.mode = PosMode::Keep;
        assert_eq!(state.remaining_positions(), 2);
        assert_eq!(state.current_position(), Some(&at(2.0)));
        state.advance();
        state.load_positions(vec![at(4.0)]);
        assert_eq!(state.current_position(), Some(&at(3.0)));
    }

    /// NDPosPluginFileReader.cpp:34-38: `if (filename.find("<pos_layout>") !=
    /// std::string::npos)` reads from memory, else `xmlReaderForFile`.
    #[test]
    fn filename_without_pos_layout_names_a_file_as_c_validate_xml_does() {
        let dir = std::env::temp_dir().join(format!("ndpos-file-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("positions.xml");
        std::fs::write(
            &path,
            r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="1"/><position x="2"/><position x="3"/></positions></pos_layout>"#,
        )
        .unwrap();
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let loaded = proc.state.lock().load_filename(path.to_str().unwrap());
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(loaded, Ok(3));
        assert_eq!(proc.remaining_positions(), 3);
    }

    fn loaded_xml(xml: &str) -> Result<Vec<HashMap<String, f64>>, String> {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.load_positions_xml(xml)?;
        Ok(proc.state.lock().positions.iter().cloned().collect())
    }

    fn x(v: f64) -> HashMap<String, f64> {
        HashMap::from([("x".to_string(), v)])
    }

    #[test]
    fn xml_libxml_refuses_loads_nothing() {
        // C validateXML runs the reader to the end first; "Extra content at
        // the end of the document" fails it.
        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="1"/></positions></pos_layout><position x="2"/>"#;
        assert!(loaded_xml(xml).is_err());
    }

    #[test]
    fn a_commented_out_position_is_not_loaded() {
        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><!-- <position x="9"/> --><position x="1"/></positions></pos_layout>"#;
        assert_eq!(loaded_xml(xml), Ok(vec![x(1.0)]));
    }

    #[test]
    fn a_position_value_reads_through_its_references() {
        let xml = r#"<pos_layout><dimensions><dimension name="&#120;"/></dimensions><positions><position x="&#49;.5"/></positions></pos_layout>"#;
        assert_eq!(loaded_xml(xml), Ok(vec![x(1.5)]));
    }

    #[test]
    fn a_position_value_reads_as_c_stringstream_does() {
        // libstdc++ `>> double`: leading whitespace skipped, trailing text
        // ignored; no number, an exponent without digits, inf or nan, or an
        // overflow fails the read and drops the position.
        let doc = |values: &[&str]| {
            let positions: String = values
                .iter()
                .map(|v| format!(r#"<position x="{v}"/>"#))
                .collect();
            format!(
                r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions>{positions}</positions></pos_layout>"#
            )
        };
        assert_eq!(loaded_xml(&doc(&[" 3", "4abc"])), Ok(vec![x(3.0), x(4.0)]));
        let read = [
            ("&#9;&#10;&#13; +7", 7.0),
            ("-.5e2x", -50.0),
            ("5.", 5.0),
            ("1.5e+3.2", 1500.0),
            ("1..2", 1.0),
            ("3,4", 3.0),
            ("0x1p3", 0.0),
            ("1e-400", 0.0),
            ("1.7976931348623157e308", f64::MAX),
        ];
        for (v, want) in read {
            assert_eq!(loaded_xml(&doc(&[v])), Ok(vec![x(want)]), "{v:?}");
        }
        for v in [
            "", " ", ".", "-", "+-3", "e5", ".e5", "1e", "1e+", "inf", "nan", "1e400", "-1e400",
        ] {
            assert_eq!(loaded_xml(&doc(&[v])), Ok(vec![]), "{v:?}");
        }
    }

    #[test]
    fn a_position_uses_the_dimensions_declared_before_it() {
        // C processNode handles each element as the reader reaches it; with
        // no dimension yet, addPosition pushes an empty map.
        let xml = r#"<pos_layout><positions><position x="1"/></positions><dimensions><dimension name="x"/></dimensions><positions><position x="2"/></positions></pos_layout>"#;
        assert_eq!(loaded_xml(xml), Ok(vec![HashMap::new(), x(2.0)]));
    }

    #[test]
    fn a_dtd_default_fills_a_position_but_never_makes_an_element_count() {
        // xmlTextReaderGetAttribute falls back to the DTD default;
        // xmlTextReaderHasAttributes does not count one, so the bare
        // <dimension/> and <position/> are skipped (libxml2 2.9.4).
        let xml = r#"<!DOCTYPE pos_layout [<!ATTLIST position x CDATA "5"><!ATTLIST dimension name CDATA "y">]><pos_layout><dimensions><dimension name="x"/><dimension/></dimensions><positions><position x="1"/><position y="2"/><position/></positions></pos_layout>"#;
        assert_eq!(loaded_xml(xml), Ok(vec![x(1.0), x(5.0)]));
    }

    #[test]
    fn a_position_file_loads_in_any_encoding_libxml_reads() {
        let dir = std::env::temp_dir().join(format!("ndpos-enc-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let xml = r#"<pos_layout><dimensions><dimension name="x"/></dimensions><positions><position x="1"/></positions></pos_layout>"#;
        let utf8_bom = [&b"\xef\xbb\xbf"[..], xml.as_bytes()].concat();
        let utf16 = [0xfeff_u16]
            .into_iter()
            .chain(xml.encode_utf16())
            .flat_map(u16::to_le_bytes)
            .collect::<Vec<u8>>();
        let mut loaded = Vec::new();
        for (name, bytes) in [("bom.xml", utf8_bom), ("utf16.xml", utf16)] {
            let path = dir.join(name);
            std::fs::write(&path, bytes).unwrap();
            let proc = PosPluginProcessor::new(PosMode::Discard);
            loaded.push(proc.state.lock().load_filename(path.to_str().unwrap()));
        }
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(loaded, [Ok(1), Ok(1)]);
    }

    /// A UTF-16 positions file whose surrogate pair straddles byte 90, at
    /// bytes 88-91. C validateXML (NDPosPluginFileReader.cpp:37, :46-56)
    /// fails the big-endian one, where UTF16BEToUTF8 returns -2 on the high
    /// surrogate that ends libxml2's first 90 bytes; the byte order mark
    /// decides here and both byte orders load.
    fn load_pair_across_byte_90(le: bool) -> Result<usize, String> {
        let text = format!(
            "<!--{}\u{10000}--><pos_layout><dimensions><dimension name=\"x\"/></dimensions>\
             <positions><position x=\"1\"/></positions></pos_layout>",
            "x".repeat(39)
        );
        let mut b = if le {
            vec![0xFF, 0xFE]
        } else {
            vec![0xFE, 0xFF]
        };
        for u in text.encode_utf16() {
            b.extend(if le { u.to_le_bytes() } else { u.to_be_bytes() });
        }
        let path = std::env::temp_dir().join(format!("r3_pos_{le}_{}.xml", std::process::id()));
        std::fs::write(&path, b).unwrap();
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let loaded = proc.state.lock().load_filename(path.to_str().unwrap());
        std::fs::remove_file(&path).ok();
        loaded
    }

    #[test]
    fn review_r3_positions_load_a_big_endian_surrogate_pair_across_byte_90() {
        assert_eq!(load_pair_across_byte_90(false), Ok(1));
    }

    #[test]
    fn review_r3_positions_load_the_little_endian_twin() {
        assert_eq!(load_pair_across_byte_90(true), Ok(1));
    }

    fn pos_port() -> (PosPluginProcessor, asyn_rs::port::PortDriverBase) {
        let mut proc = PosPluginProcessor::new(PosMode::Keep);
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        (proc, base)
    }

    fn pos_write(
        proc: &PosPluginProcessor,
        base: &mut asyn_rs::port::PortDriverBase,
        name: &str,
        value: i32,
    ) -> Vec<ad_core_rs::plugin::runtime::SideParam> {
        use ad_core_rs::plugin::runtime::WriteVerdict;
        let reason = base.find_param(name).unwrap();
        let out = proc.validate_int32(
            reason,
            0,
            value,
            WriteVerdict::Accept(value),
            &mut ad_core_rs::plugin::runtime::WritePort::new(base),
        );
        assert!(out.settled);
        out.side
    }

    /// NDPosPlugin.cpp:230-250: each write sets its side params inside the
    /// write, and Running resets ExpectedID to IDStart on stop as well.
    #[test]
    fn writes_set_their_params_inside_the_write_as_c_write_int32_does() {
        use ad_core_rs::plugin::runtime::SideParam;
        let (proc, mut base) = pos_port();
        let ids = [
            "NDPos_CurrentPos",
            "NDPos_CurrentIndex",
            "NDPos_CurrentQty",
            "NDPos_ExpectedID",
        ]
        .map(|n| (n, base.find_param(n).unwrap()));
        let id = |n: &str| ids.iter().find(|(m, _)| *m == n).unwrap().1;
        let int = |n: &str, value| SideParam::Int32 {
            reason: id(n),
            addr: 0,
            value,
        };
        let pos = SideParam::Octet {
            reason: id("NDPos_CurrentPos"),
            addr: 0,
            value: Vec::new(),
        };
        assert!(pos_write(&proc, &mut base, "NDPos_IDStart", 7).is_empty());
        assert_eq!(
            pos_write(&proc, &mut base, "NDPos_Running", 1),
            [int("NDPos_ExpectedID", 7)]
        );
        assert!(proc.state.lock().running);
        assert_eq!(
            pos_write(&proc, &mut base, "NDPos_Running", 0),
            [int("NDPos_ExpectedID", 7)]
        );
        assert!(!proc.state.lock().running);
        pos_write(&proc, &mut base, "NDPos_Running", 2);
        assert!(!proc.state.lock().running, ":54 runs only on NDPOS_RUNNING");
        assert_eq!(
            pos_write(&proc, &mut base, "NDPos_Mode", 1),
            [int("NDPos_CurrentIndex", 0)]
        );
        assert_eq!(
            pos_write(&proc, &mut base, "NDPos_Restart", 1),
            [int("NDPos_CurrentIndex", 0), pos.clone()]
        );
        proc.load_positions(vec![HashMap::new()]);
        assert_eq!(
            pos_write(&proc, &mut base, "NDPos_Delete", 1),
            [
                int("NDPos_CurrentIndex", 0),
                pos,
                int("NDPos_CurrentQty", 0)
            ]
        );
        assert_eq!(proc.remaining_positions(), 0);
        pos_write(&proc, &mut base, "NDPos_MissingFrames", 0);
        assert_eq!(proc.missing_frames(), 0);
    }

    /// A Keep-mode port with `NDPos_IDName` written as `name`.
    fn id_name_port(name: &str) -> (PosPluginProcessor, asyn_rs::port::PortDriverBase) {
        use ad_core_rs::plugin::runtime::WriteVerdict;
        let (proc, base) = pos_port();
        let reason = base.find_param("NDPos_IDName").unwrap();
        let raw = name.as_bytes();
        proc.validate_octet(reason, 0, raw, WriteVerdict::Accept(raw.to_vec()), &base);
        proc.load_positions(x_positions(3));
        proc.start();
        (proc, base)
    }

    fn frame_with(id: i32, attr: Option<NDAttrValue>) -> Arc<NDArray> {
        let mut array = make_array(id);
        if let Some(value) = attr {
            array.attributes.add(NDAttribute::new_static(
                "MyID",
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        Arc::new(array)
    }

    /// NDPosPlugin.cpp:62-70: a non-empty IDName takes the frame ID from
    /// that attribute, cast to Int32, not from uniqueId.
    #[test]
    fn an_id_name_takes_the_frame_id_from_its_attribute() {
        let (proc, _base) = id_name_port("MyID");
        let pool = NDArrayPool::new(1_000_000);
        for (n, value) in [NDAttrValue::Int32(1), NDAttrValue::Float64(2.7)]
            .into_iter()
            .enumerate()
        {
            let r = proc.process_array(&frame_with(100, Some(value)), &pool);
            let x = r.output_arrays[0].attributes.get("X").unwrap();
            assert_eq!(x.value, NDAttrValue::Float64(n as f64));
        }
        assert_eq!(proc.missing_frames(), 0);
        assert_eq!(proc.duplicate_frames(), 0);
    }

    /// NDPosPlugin.cpp:70-85: an IDName attribute that is missing or not a
    /// number prints an error, stops the plugin and drops the frame.
    #[test]
    fn an_id_name_without_a_number_stops_and_drops_the_frame() {
        for (attr, error) in [
            (None, "could not find attribute [MyID]"),
            (
                Some(NDAttrValue::String("1".into())),
                "could not retrieve expected ID from attribute [MyID]",
            ),
        ] {
            let (proc, base) = id_name_port("MyID");
            let running = base.find_param("NDPos_Running").unwrap();
            let pool = NDArrayPool::new(1_000_000);
            let r = proc.process_array(&frame_with(1, attr), &pool);
            assert!(r.output_arrays.is_empty());
            assert_eq!(posted(&r, running), [0]);
            assert_eq!(
                r.trace,
                [(
                    TraceMask::ERROR,
                    format!("NDPosPlugin::NDPosPlugin::processCallbacks ERROR: {error}\n")
                )]
            );
        }
    }

    /// NDPosPlugin.cpp:163 adds with `add(NDAttribute *)`
    /// (NDAttributeList.cpp:41-42): a position named as an attribute the
    /// frame carries replaces it and goes last.
    #[test]
    fn a_position_named_as_a_frame_attribute_goes_last() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.load_positions(x_positions(1));
        proc.start();
        let mut array = make_array(1);
        for name in ["X", "Z"] {
            array.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(7),
            ));
        }
        let r = proc.process_array(&Arc::new(array), &NDArrayPool::new(1_000_000));
        let names: Vec<_> = r.output_arrays[0]
            .attributes
            .iter()
            .map(|a| (a.name.as_str(), a.value.clone()))
            .collect();
        assert_eq!(
            names,
            [
                ("Z", NDAttrValue::Int32(7)),
                ("X", NDAttrValue::Float64(0.0))
            ]
        );
    }

    #[test]
    fn test_current_pos_string_posted() {
        // ADP-32: process_array posts NDPos_CurrentPos as "[k=v,...]" in sorted
        // key order (C std::map), C++ %g(6) value formatting.
        use ad_core_rs::plugin::runtime::ParamUpdate;
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().params.current_pos = Some(30);

        let mut p = HashMap::new();
        p.insert("y".into(), 2.0);
        p.insert("x".into(), 1.5);
        // libstdc++ formats through `%.*g`, which prints a NaN's sign bit.
        p.insert("z".into(), -f64::NAN);
        proc.load_positions(vec![p]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(make_array(1)), &pool);
        let s = result.param_updates.iter().find_map(|u| match u {
            ParamUpdate::Octet {
                reason: 30, value, ..
            } => Some(value.clone()),
            _ => None,
        });
        assert_eq!(s.as_deref(), Some(&b"[x=1.5,y=2,z=-nan]"[..]));
    }

    #[test]
    fn test_first_frame_id_checked() {
        // ADP-37: ExpectedID starts at IDStart (1); a first running frame whose
        // uniqueId != IDStart is classified immediately (here frames 1,2 are
        // missing), not silently accepted.
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut p1 = HashMap::new();
        p1.insert("x".into(), 1.0);
        let mut p2 = HashMap::new();
        p2.insert("x".into(), 2.0);
        let mut p3 = HashMap::new();
        p3.insert("x".into(), 3.0);
        proc.load_positions(vec![p1, p2, p3]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        // First frame arrives as uniqueId 3 → frames 1 and 2 counted missing.
        let result = proc.process_array(&Arc::new(make_array(3)), &pool);
        assert_eq!(proc.missing_frames(), 2);
        let x = result.output_arrays[0]
            .attributes
            .get("x")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 3.0).abs() < 1e-10);
    }

    #[test]
    fn test_id_difference_stepping() {
        // ADP-36: ExpectedID steps by IDDifference and is never re-anchored to
        // uniqueId. With step 2, frames 1/3/5 are all on-sequence (no missing).
        let proc = PosPluginProcessor::new(PosMode::Discard);
        proc.state.lock().id_difference = 2;
        let mut p1 = HashMap::new();
        p1.insert("x".into(), 1.0);
        let mut p2 = HashMap::new();
        p2.insert("x".into(), 2.0);
        let mut p3 = HashMap::new();
        p3.insert("x".into(), 3.0);
        proc.load_positions(vec![p1, p2, p3]);
        proc.start();

        let pool = NDArrayPool::new(1_000_000);
        proc.process_array(&Arc::new(make_array(1)), &pool);
        proc.process_array(&Arc::new(make_array(3)), &pool);
        let r = proc.process_array(&Arc::new(make_array(5)), &pool);
        assert_eq!(proc.missing_frames(), 0);
        let x = r.output_arrays[0]
            .attributes
            .get("x")
            .unwrap()
            .value
            .as_f64()
            .unwrap();
        assert!((x - 3.0).abs() < 1e-10);
    }

    #[test]
    fn pos_output_comes_from_the_pool_and_is_reused() {
        let proc = PosPluginProcessor::new(PosMode::Discard);
        let mut pos = HashMap::new();
        pos.insert("X".into(), 1.5);
        proc.load_positions(vec![pos.clone(), pos]);
        proc.start();
        let pool = NDArrayPool::new(0);

        let first = proc
            .process_array(&Arc::new(make_array(1)), &pool)
            .output_arrays
            .remove(0);
        assert_eq!(first.pool_id(), pool.id());
        assert!(first.attributes.get("X").is_some());
        let ptr = first.data().as_u8_slice().as_ptr();
        drop(first);

        let second = proc
            .process_array(&Arc::new(make_array(2)), &pool)
            .output_arrays
            .remove(0);
        assert_eq!(
            second.data().as_u8_slice().as_ptr(),
            ptr,
            "the second frame reuses the freed buffer"
        );
        assert_eq!(pool.num_alloc_buffers(), 1);
    }
}
