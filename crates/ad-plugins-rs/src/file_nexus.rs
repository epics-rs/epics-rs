//! NeXus file writer plugin.
//!
//! Writes NDArray data in NeXus/HDF5 format using the rust-hdf5 library.
//! Follows the simplified NXdata convention:
//!
//! ```text
//! /entry (NX_class=NXentry)
//!   /instrument (NX_class=NXinstrument)
//!     /detector (NX_class=NXdetector)
//!       /data → dataset [frames × Y × X]
//!   /data (NX_class=NXdata)
//!     /data → same dataset
//! ```

use asyn_rs::port::InterfaceMask;
use std::cell::Cell;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ad_core_rs::attributes::{NDAttrValue, NDAttributeList};
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDataType, NDDataView};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::held_files::{self, HeldFile};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{
    FileControl, FileEnd, FilePluginController, SettingsStore, WriterSettings,
};
use ad_core_rs::plugin::runtime::{NDPluginProcess, PluginAttributes, PluginPool, ProcessResult};
use ad_core_rs::xml::{self, Content, Front, Token};
use epics_libcom_rs::runtime::scanf::{ScanNum, sscanf};
use parking_lot::Mutex;

use rust_hdf5::format::messages::datatype::DatatypeMessage;
use rust_hdf5::{H5Dataset, H5File, H5Type};

use crate::file_hdf5::{AttrTarget, c_s1_nullterm, write_ndattr_value};

/// Serialize an NDArray data buffer to **little-endian** bytes. `rust-hdf5`
/// 0.2.15 records every numeric datatype message as little-endian and copies
/// the `&[u8]` passed to `write_chunk` verbatim, so a typed dataset fed
/// host-endian `as_u8_slice()` bytes is only correct on a little-endian host.
/// This makes the on-disk bytes match the declared LE datatype on every host.
fn nd_buffer_to_le_bytes(buf: &NDDataBuffer) -> Vec<u8> {
    match buf.view() {
        NDDataView::I8(v) => v.iter().map(|&x| x as u8).collect(),
        NDDataView::U8(v) => v.to_vec(),
        NDDataView::I16(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::U16(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::I32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::U32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::I64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::U64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::F32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        NDDataView::F64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
    }
}

// ===========================================================================
// NeXus XML template parser
// ===========================================================================

/// A parsed XML element of a NeXus template (C++ `NDFileNexus` `loadTemplateFile`).
/// Text content of leaf elements is preserved (CONST nodes need it).
#[derive(Debug, Clone)]
pub struct XmlElement {
    pub name: String,
    /// The written attributes, then the DTD defaults: the first named `k`
    /// is what `xmlGetProp(k)` returns.
    pub attrs: Vec<(String, String)>,
    pub children: Vec<XmlElement>,
    /// Concatenated direct text content (trimmed).
    pub text: String,
}

impl XmlElement {
    fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }
}

/// Error from NeXus XML template parsing.
#[derive(Debug)]
pub struct NexusTemplateError(pub String);

impl std::fmt::Display for NexusTemplateError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "NeXus template error: {}", self.0)
    }
}

/// Parse a NeXus XML template into its root element's tree, from the bytes
/// C `loadTemplateFile` hands `xmlReadFile(..., 0)` (NDFileNexus.cpp:829).
pub fn parse_nexus_template(xml: impl AsRef<[u8]>) -> Result<XmlElement, NexusTemplateError> {
    let doc =
        xml::parse_with_text(xml.as_ref(), Front::Tree).map_err(|e| NexusTemplateError(e.0))?;
    let mut open: Vec<XmlElement> = Vec::new();
    for item in doc.content() {
        let done = match item {
            Content::Tag(Token::Open(e)) => {
                let el = XmlElement {
                    name: e.name().to_string(),
                    attrs: e
                        .attrs_and_defaults()
                        .map(|(k, v)| (k.to_string(), v.to_string()))
                        .collect(),
                    children: Vec::new(),
                    text: String::new(),
                };
                if !e.self_closing() {
                    open.push(el);
                    continue;
                }
                el
            }
            // Trimmed as it is built: leading whitespace is never pushed,
            // so a container's indentation allocates nothing.
            Content::Text(text) => {
                if let Some(el) = open.last_mut() {
                    let text = if el.text.is_empty() {
                        text.trim_start()
                    } else {
                        text
                    };
                    el.text.push_str(text);
                }
                continue;
            }
            Content::Tag(Token::Close(_)) => {
                let mut el = open.pop().expect("a close tag ends an open element");
                el.text.truncate(el.text.trim_end().len());
                el
            }
        };
        match open.last_mut() {
            Some(parent) => parent.children.push(done),
            None => return Ok(done),
        }
    }
    Err(NexusTemplateError("no root element".into()))
}

/// The set of NeXus base-class names recognised as group nodes
/// (NDFileNexus.cpp:205-247). A node whose tag is one of these, or whose
/// `type` attribute is `UserGroup`, becomes an HDF5 group.
const NEXUS_GROUP_CLASSES: &[&str] = &[
    "NXentry",
    "NXinstrument",
    "NXsample",
    "NXmonitor",
    "NXsource",
    "NXuser",
    "NXdata",
    "NXdetector",
    "NXaperature",
    "NXattenuator",
    "NXbeam_stop",
    "NXbending_magnet",
    "NXcollimator",
    "NXcrystal",
    "NXdisk_chopper",
    "NXfermi_chopper",
    "NXfilter",
    "NXflipper",
    "NXguide",
    "NXinsertion_device",
    "NXmirror",
    "NXmoderator",
    "NXmonochromator",
    "NXpolarizer",
    "NXpositioner",
    "NXvelocity_selector",
    "NXevent_data",
    "NXprocess",
    "NXcharacterization",
    "NXlog",
    "NXnote",
    "NXbeam",
    "NXgeometry",
    "NXtranslation",
    "NXshape",
    "NXorientation",
    "NXenvironment",
    "NXsensor",
    "NXcapillary",
    "NXcollection",
    "NXdetector_group",
    "NXparameters",
    "NXsubentry",
    "NXxraylens",
];

/// Classify an XML element as a NeXus group node.
fn is_nexus_group(el: &XmlElement) -> bool {
    NEXUS_GROUP_CLASSES.contains(&el.name.as_str()) || el.attr("type") == Some("UserGroup")
}

/// The writer's file, closed before its hold on the file is let go: a
/// dataset handle still alive keeps a dropped `H5File` open.
struct NexusFile {
    file: Option<H5File>,
    _held: HeldFile,
}

impl std::ops::Deref for NexusFile {
    type Target = H5File;

    fn deref(&self) -> &H5File {
        self.file.as_ref().expect("only the drop takes the file")
    }
}

impl NexusFile {
    /// Writes the headers and the superblock; a second call does nothing.
    fn close(&mut self) -> rust_hdf5::Result<()> {
        self.file.take().map_or(Ok(()), H5File::close)
    }
}

impl Drop for NexusFile {
    fn drop(&mut self) {
        if let Err(e) = self.close() {
            epics_base_rs::stderr_println!("NDFileNexus: closing the file failed: {e}");
        }
    }
}

/// NeXus file writer using HDF5 with NeXus group structure.
pub struct NexusWriter {
    current_path: Option<PathBuf>,
    file: Option<NexusFile>,
    /// Opened without NDFileModeMultiple: C's Single write mode, whose data
    /// has no frame axis (NDFileNexus.cpp:400-401).
    single: bool,
    frame_count: usize,
    /// Reusable dataset handle for the main array data, multi-frame writes.
    dataset: Option<H5Dataset>,
    /// Per-frame `uniqueId` dataset (proper 1-D resizable dataset).
    uid_dataset: Option<H5Dataset>,
    /// Per-frame `timeStamp` dataset.
    ts_dataset: Option<H5Dataset>,
    /// Parsed NeXus XML template tree, if a valid template was loaded; read
    /// at open, where C's `openFile` walks `configDoc`.
    template: WriterSettings<Option<XmlElement>>,
    /// HDF5 path of the group that contains the main array dataset (template
    /// mode); the dataset itself is named by the template's `pArray` node.
    data_group_path: String,
    data_node_name: String,
    /// The `pArray` node's `Attr` children, resolved at open and written on
    /// the main array dataset when the first frame creates it.
    data_attrs: Vec<AttrNode>,
    /// HDF5 path of the NXdata group that receives the image-data copy
    /// (built-in hierarchy only — `Some("entry/data")`). `None` in template
    /// mode, where the template controls all dataset placement.
    nxdata_group_path: Option<String>,
    /// The plugin's own set, C `getAttributes` in `openFile`.
    plugin_attributes: NDAttributeList,
}

impl NexusWriter {
    pub fn new() -> Self {
        Self {
            current_path: None,
            file: None,
            single: false,
            frame_count: 0,
            dataset: None,
            uid_dataset: None,
            ts_dataset: None,
            template: WriterSettings::new(None),
            data_group_path: "entry/instrument/detector".to_string(),
            data_node_name: "data".to_string(),
            data_attrs: Vec::new(),
            nxdata_group_path: None,
            plugin_attributes: NDAttributeList::new(),
        }
    }

    pub fn frame_count(&self) -> usize {
        self.frame_count
    }

    /// Whether a NeXus XML template is currently loaded.
    pub fn has_template(&self) -> bool {
        self.template.store().get(Option::is_some)
    }

    /// Load (parse and validate) a NeXus XML template. On success the template
    /// drives the file structure; on parse failure the last good template
    /// stays. Returns whether the template parsed successfully (C++
    /// `NDFileNexusTemplateValid`).
    pub fn load_template(&mut self, xml: &str) -> bool {
        store_template(&self.template.store(), xml.as_bytes())
    }

    /// Clear any loaded template (revert to the built-in hierarchy).
    pub fn clear_template(&mut self) {
        self.template.store().update(|t| *t = None);
    }

    /// NX5makegroup's `NX_class`: an H5T_C_S1 as long as the class name
    /// (napi5.c:524-534).
    fn write_nx_class(mut group: &rust_hdf5::H5Group, class_name: &str) -> ADResult<()> {
        NxValue::Char(class_name.into())
            .write_attr(&mut group, "NX_class")
            .map_err(|e| {
                ADError::UnsupportedConversion(format!("NX_class group attr error: {}", e))
            })
    }

    /// The root's attributes as C's file has them: NXopen's NeXus_version,
    /// file_name, HDF5_Version and file_time (napi5.c:338-440), then
    /// openFile's `creator` (NDFileNexus.cpp:69); no NX_class.
    fn write_root_attrs(file: &H5File, path: &Path) -> ADResult<()> {
        // C prints the offset as ±hh:mm (NXIformatNeXusTime, napi.c:2012).
        let mut time = epics_base_rs::server::builtin_devices::timestamp::epics_time_to_strftime(
            "%Y-%m-%dT%H:%M:%S%z",
            std::time::SystemTime::now().into(),
        );
        if time.len() == "YYYY-MM-DDThh:mm:ss+hhmm".len() {
            time.insert(time.len() - 2, ':');
        }
        let root = file.root_group();
        for (name, value) in [
            // ADSupport's NeXus API (napi.h:60).
            ("NeXus_version", &b"4.4.2"[..]),
            ("file_name", path.as_os_str().as_encoded_bytes()),
            // C names the libhdf5 it links; here that library is rust-hdf5.
            ("HDF5_Version", env!("RUST_HDF5_PIN").as_bytes()),
            ("file_time", time.as_bytes()),
            ("creator", b"areaDetector NDFileNexus plugin v0.2"),
        ] {
            NxValue::Char(value.to_vec())
                .write_attr(&mut &root, name)
                .map_err(|e| ADError::UnsupportedConversion(format!("NeXus root {name}: {e}")))?;
        }
        Ok(())
    }

    /// Process the NeXus XML template to build the file's group/dataset tree
    /// (port of C++ `NDFileNexus::processNode` / `iterateNodes`).
    ///
    /// Returns the HDF5 path of the group that should contain the main array
    /// dataset and the dataset name, identified by the template's `pArray`
    /// node. If the template contains no `pArray` node the built-in default
    /// (`entry/instrument/detector` / `data`) is kept.
    fn process_template(
        h5file: &H5File,
        template: &XmlElement,
        attributes: &NDAttributeList,
    ) -> ADResult<DataNode> {
        let mut data = DataNode::default();
        // The root template node is typically NXroot — iterate its children.
        let top_children: &[XmlElement] = if template.name == "NXroot" {
            &template.children
        } else {
            std::slice::from_ref(template)
        };
        for child in top_children {
            Self::process_node(h5file, None, "", child, attributes, &mut data)?;
        }
        if data.name.is_empty() {
            data.group = "entry/instrument/detector".to_string();
            data.name = "data".to_string();
        }
        Ok(data)
    }

    /// Recursively process one template node. `parent` is the HDF5 group to
    /// create children in (None = file root); `parent_path` is its HDF5 path.
    fn process_node(
        h5file: &H5File,
        parent: Option<&rust_hdf5::H5Group>,
        parent_path: &str,
        node: &XmlElement,
        attributes: &NDAttributeList,
        data: &mut DataNode,
    ) -> ADResult<()> {
        let node_type = node.attr("type").map(|s| s.to_string());

        if is_nexus_group(node) {
            // Group node: HDF5 group named by `name` attr or the tag itself,
            // NX_class = the tag.
            let group_name = node.attr("name").unwrap_or(&node.name).to_string();
            let root;
            let parent_group = match parent {
                Some(p) => p,
                None => {
                    root = h5file.root_group();
                    &root
                }
            };
            let group = match parent_group.create_group(&group_name) {
                // A UserGroup's class is its element name as well
                // (NDFileNexus.cpp:254).
                Ok(group) => {
                    Self::write_nx_class(&group, &node.name)?;
                    Some(group)
                }
                // NXmakegroup refuses a name in use and NXopengroup opens
                // the group that holds it, so a repeated group merges into
                // the first (NDFileNexus.cpp:254-255). Where that open fails
                // (a dataset's name, or another class), C then closes the
                // group it is in as well (:262), moving every later sibling
                // up a level; that close is not copied.
                Err(_) => {
                    epics_base_rs::stderr_println!("ERROR: could not create Group");
                    let opened = parent_group.group(&group_name).ok();
                    if opened.is_none() {
                        epics_base_rs::stderr_println!(
                            "NDFileNexus:processNode Error creating group {group_name} {}",
                            node.name
                        );
                    }
                    opened
                }
            };
            let Some(group) = group else {
                for child in &node.children {
                    Self::process_node(h5file, parent, parent_path, child, attributes, data)?;
                }
                return Ok(());
            };
            let child_path = if parent_path.is_empty() {
                group_name.clone()
            } else {
                format!("{}/{}", parent_path, group_name)
            };
            for child in &node.children {
                Self::process_node(h5file, Some(&group), &child_path, child, attributes, data)?;
            }
            return Ok(());
        }

        // C takes an `Attr` element by its name before its type
        // (NDFileNexus.cpp:269), so it is never a dataset.
        if node.name == "Attr" {
            if let Some(attr) = AttrNode::resolve(node, attributes) {
                match parent {
                    Some(group) => attr.write(group)?,
                    None => attr.write(&h5file.root_group())?,
                }
            }
            return Ok(());
        }

        // Non-group node.
        match node_type.as_deref() {
            Some("pArray") => {
                // The main NDArray dataset is created lazily in write_file;
                // here we only record where it goes.
                data.group = parent_path.to_string();
                data.name = node.name.clone();
                data.attrs = AttrNode::children(node, attributes);
            }
            Some("CONST") => {
                if let (Some(parent), Some(value)) =
                    (parent, NxValue::constant(node.attr("outtype"), &node.text))
                {
                    if let Some(ds) = value.write_dataset(parent, &node.name)? {
                        AttrNode::write_all(&AttrNode::children(node, attributes), &ds)?;
                    }
                }
            }
            Some("ND_ATTR") => {
                if let Some(parent) = parent {
                    let source = node.attr("source").unwrap_or(&node.name);
                    if let Some(value) = attributes
                        .get(source)
                        .and_then(|a| NxValue::attribute(&a.value))
                    {
                        if let Some(ds) = value.write_dataset(parent, &node.name)? {
                            AttrNode::write_all(&AttrNode::children(node, attributes), &ds)?;
                        }
                    }
                }
            }
            // C :451-455: any other type is invalid and writes nothing.
            Some(_) => {}
            None => {
                // Untyped leaf → constant char dataset of its text content.
                if let Some(parent) = parent {
                    let text = if node.text.is_empty() {
                        "LEFT BLANK"
                    } else {
                        &node.text
                    };
                    if let Some(ds) =
                        NxValue::Char(text.into()).write_dataset(parent, &node.name)?
                    {
                        AttrNode::write_all(&AttrNode::children(node, attributes), &ds)?;
                    }
                }
            }
        }
        Ok(())
    }
}

/// Where the template's `pArray` node puts the frames.
#[derive(Default)]
struct DataNode {
    group: String,
    name: String,
    attrs: Vec<AttrNode>,
}

/// A template `Attr` node resolved against the file's attribute list, as
/// NDFileNexus.cpp:269-310 hands it to `NXputattr` on the group or dataset
/// open at that point.
enum AttrNode {
    /// `ND_ATTR`: the NDAttribute in its own type (getAttrTypeNSize, :552).
    NdAttr { name: String, value: NDAttrValue },
    /// `CONST`: the node text in its `outtype`.
    Const { name: String, value: NxValue },
}

impl AttrNode {
    /// `None` where C writes nothing: an unknown source, or a type other
    /// than ND_ATTR and CONST.
    fn resolve(node: &XmlElement, attributes: &NDAttributeList) -> Option<Self> {
        let name = node.attr("name").unwrap_or(&node.name).to_string();
        match node.attr("type")? {
            "ND_ATTR" => {
                let value = attributes.get(node.attr("source")?)?.value.clone();
                Some(Self::NdAttr { name, value })
            }
            "CONST" => Some(Self::Const {
                name,
                value: NxValue::constant(node.attr("outtype"), &node.text)?,
            }),
            _ => None,
        }
    }

    /// The `Attr` children of a dataset node, which C writes on that dataset
    /// (iterateNodes while it is open, :336, :424, :448, :473).
    fn children(node: &XmlElement, attributes: &NDAttributeList) -> Vec<Self> {
        node.children
            .iter()
            .filter(|c| c.name == "Attr")
            .filter_map(|c| Self::resolve(c, attributes))
            .collect()
    }

    fn write(&self, mut target: impl AttrTarget) -> ADResult<()> {
        match self {
            Self::NdAttr { name, value } => write_ndattr_value(&mut target, name, value),
            Self::Const { name, value } => value.write_attr(&mut target, name),
        }
        .map_err(|e| ADError::UnsupportedConversion(format!("NeXus attribute error: {e}")))
    }

    fn write_all(attrs: &[Self], dataset: &H5Dataset) -> ADResult<()> {
        attrs.iter().try_for_each(|a| a.write(dataset))
    }
}

/// A value as NDFileNexus passes it to `NXputattr` or `NXputdata`, in the NX
/// type it is written as.
#[derive(Debug, Clone, PartialEq)]
enum NxValue {
    Int8(i8),
    UInt8(u8),
    Int16(i16),
    UInt16(u16),
    Int32(i32),
    UInt32(u32),
    Int64(i64),
    UInt64(u64),
    Float32(f32),
    Float64(f64),
    /// `NX_CHAR`: as many bytes as the length C passes with them.
    Char(Vec<u8>),
}

impl NxValue {
    /// A `CONST` node's text in its `outtype`, NX_CHAR when absent, read as
    /// constTextToDataType does (NDFileNexus.cpp:293-308, :427-443, :670-768).
    /// `None` for an outtype typeStringToVal does not name: nxToHDF5Type
    /// refuses it, so C creates nothing.
    fn constant(outtype: Option<&str>, text: &str) -> Option<Self> {
        // C leaves its `sscanf` target indeterminate when the text holds no
        // number; this reads that as 0.
        fn scan<T: ScanNum + Default>(text: &str, format: &str) -> T {
            let value = Cell::new(T::default());
            sscanf(text, format, &[&value]);
            value.get()
        }
        let int = || scan::<i32>(text, "%d");
        Some(match outtype.unwrap_or("NX_CHAR") {
            "NX_CHAR" => Self::Char(text.into()),
            "NX_INT8" => Self::Int8(int() as i8),
            "NX_UINT8" => Self::UInt8(int() as u8),
            "NX_INT16" => Self::Int16(int() as i16),
            "NX_UINT16" => Self::UInt16(int() as u16),
            "NX_INT32" => Self::Int32(int()),
            "NX_UINT32" => Self::UInt32(int() as u32),
            "NX_INT64" => Self::Int64(scan(text, "%lld")),
            "NX_UINT64" => Self::UInt64(scan(text, "%llu")),
            "NX_FLOAT32" => Self::Float32(scan::<f64>(text, "%lf") as f32),
            "NX_FLOAT64" => Self::Float64(scan(text, "%lf")),
            _ => return None,
        })
    }

    /// An `ND_ATTR` dataset's value as getAttrTypeNSize types it
    /// (NDFileNexus.cpp:319-333, :552-613): a string with its terminator, as
    /// getValueInfo sizes it; `None` for an undefined one, which C skips.
    fn attribute(value: &NDAttrValue) -> Option<Self> {
        Some(match value {
            NDAttrValue::Int8(v) => Self::Int8(*v),
            NDAttrValue::UInt8(v) => Self::UInt8(*v),
            NDAttrValue::Int16(v) => Self::Int16(*v),
            NDAttrValue::UInt16(v) => Self::UInt16(*v),
            NDAttrValue::Int32(v) => Self::Int32(*v),
            NDAttrValue::UInt32(v) => Self::UInt32(*v),
            NDAttrValue::Int64(v) => Self::Int64(*v),
            NDAttrValue::UInt64(v) => Self::UInt64(*v),
            NDAttrValue::Float32(v) => Self::Float32(*v),
            NDAttrValue::Float64(v) => Self::Float64(*v),
            NDAttrValue::String(s) => Self::Char([s.as_bytes(), b"\0"].concat()),
            NDAttrValue::Undefined => return None,
        })
    }

    /// The string type `H5Tset_size(len)` leaves (napi5.c NX5putattr,
    /// NX5compmakedata64): HDF5 refuses a size of 0, so H5T_C_S1 keeps its
    /// one byte, written from C's zeroed buffer.
    fn char_type(bytes: &[u8]) -> (DatatypeMessage, Vec<u8>) {
        let bytes = if bytes.is_empty() {
            vec![0]
        } else {
            bytes.to_vec()
        };
        (c_s1_nullterm(bytes.len()), bytes)
    }

    /// NX5putattr: a scalar attribute.
    fn write_attr(&self, target: &mut impl AttrTarget, name: &str) -> rust_hdf5::Result<()> {
        match self {
            Self::Int8(v) => target.scalar(name, v),
            Self::UInt8(v) => target.scalar(name, v),
            Self::Int16(v) => target.scalar(name, v),
            Self::UInt16(v) => target.scalar(name, v),
            Self::Int32(v) => target.scalar(name, v),
            Self::UInt32(v) => target.scalar(name, v),
            Self::Int64(v) => target.scalar(name, v),
            Self::UInt64(v) => target.scalar(name, v),
            Self::Float32(v) => target.scalar(name, v),
            Self::Float64(v) => target.scalar(name, v),
            Self::Char(bytes) => {
                let (datatype, bytes) = Self::char_type(bytes);
                target.typed(name, datatype, bytes)
            }
        }
    }

    /// The NX type and little-endian bytes NXputdata stores for this value.
    fn stored(&self) -> (DatatypeMessage, Vec<u8>) {
        match self {
            Self::Int8(v) => (i8::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::UInt8(v) => (u8::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Int16(v) => (i16::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::UInt16(v) => (u16::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Int32(v) => (i32::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::UInt32(v) => (u32::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Int64(v) => (i64::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::UInt64(v) => (u64::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Float32(v) => (f32::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Float64(v) => (f64::hdf5_type(), v.to_le_bytes().to_vec()),
            Self::Char(text) => Self::char_type(text),
        }
    }

    /// NXmakedata with rank 1 and NXputdata: one element, a string being one
    /// element of its length. A length of 0 is an unlimited dimension, which
    /// napi5 chunks by one. A name in use is the dataset NXopendata opens
    /// after NXmakedata refuses it, which NXputdata fills from this value's
    /// bytes in that dataset's own type (NDFileNexus.cpp:444-446); `None`
    /// where no dataset holds the name.
    fn write_dataset(&self, group: &rust_hdf5::H5Group, name: &str) -> ADResult<Option<H5Dataset>> {
        let err = |e| ADError::UnsupportedConversion(format!("NeXus dataset '{name}': {e}"));
        let (datatype, bytes) = self.stored();
        let mut builder = group.new_dataset::<u8>().datatype(datatype).shape([1]);
        if matches!(self, Self::Char(text) if text.is_empty()) {
            builder = builder.max_shape(&[None]).chunk(&[1]);
        }
        let ds = match builder.create(name) {
            Ok(ds) => ds,
            Err(_) => {
                epics_base_rs::stderr_println!("ERROR: creating chunked dataset failed");
                match group.dataset_writer(name) {
                    Ok(ds) => ds,
                    Err(_) => return Ok(None),
                }
            }
        };
        let size = ds.shape().map_err(err)?.iter().product::<u64>() as usize * ds.element_size();
        // H5Dwrite reads the dataset's size from the value; C reads past a
        // shorter one, so that one leaves the dataset as it was.
        if let Some(bytes) = bytes.get(..size) {
            ds.write_raw_bytes(bytes).map_err(err)?;
        }
        Ok(Some(ds))
    }
}

/// The data dataset of a frame of `frame` shape (slowest axis first): the
/// frame itself, contiguous, in Single mode (NDFileNexus.cpp:400-401), and
/// otherwise one frame on an unlimited leading frame axis that each later
/// frame extends. C sizes that axis to NumCapture at the open (:402-410),
/// so a stream stopped early keeps its unwritten frames as zeros; here the
/// axis holds the frames written.
fn new_data<T: H5Type>(
    group: &rust_hdf5::H5Group,
    name: &str,
    frame: &[u64],
    single: bool,
) -> rust_hdf5::Result<H5Dataset> {
    let builder = group.new_dataset::<T>();
    if single {
        return builder.shape(frame).create(name);
    }
    let shape: Vec<u64> = std::iter::once(1).chain(frame.iter().copied()).collect();
    // Only the leading frame axis is unlimited. rust-hdf5 picks the chunk
    // index from the unlimited-dimension count: one unlimited dim →
    // extensible array (linear `write_chunk`); two or more → v2 B-tree
    // (which requires `write_chunk_at`).
    let max_shape: Vec<Option<u64>> = std::iter::once(None)
        .chain(frame.iter().map(|&d| Some(d)))
        .collect();
    builder
        .shape(&shape[..])
        .chunk(&shape)
        .max_shape(&max_shape)
        .create(name)
}

impl Default for NexusWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl NDFileWriter for NexusWriter {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        // NDFileNexus.cpp:45-48
        mode.refuse_read_or_append("NDFileNexus")?;
        self.current_path = Some(path.to_path_buf());
        self.single = !mode.contains(NDFileOpenMode::MULTIPLE);
        self.frame_count = 0;
        self.dataset = None;
        self.uid_dataset = None;
        self.ts_dataset = None;

        // C's NXopen creates through libhdf5, whose shared-file list refuses
        // a file the process holds open, an HDF5 plugin's included.
        let h5file = held_files::create(path, |p| H5File::create(p).map_err(|e| e.to_string()))
            .map(|(file, held)| NexusFile {
                file: Some(file),
                _held: held,
            })
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus create error: {}", e)))?;

        Self::write_root_attrs(&h5file, path)?;

        self.dataset = None;
        self.uid_dataset = None;
        self.ts_dataset = None;
        self.nxdata_group_path = None;

        self.template.refresh();
        if let Some(template) = (*self.template).clone() {
            // Template mode: build the group/dataset tree from the user's
            // NeXus XML template (C++ NDFileNexus::loadTemplateFile).
            // C walks the template against `pFileAttributes`: the plugin's
            // set with the frame's list on top (NDFileNexus.cpp:53-71).
            let mut attributes = self.plugin_attributes.clone();
            attributes.copy_from(&array.attributes);
            let data = Self::process_template(&h5file, &template, &attributes)?;
            self.data_group_path = data.group;
            self.data_node_name = data.name;
            self.data_attrs = data.attrs;
        } else {
            // Built-in NXentry/NXdata hierarchy. NX_class on every group is a
            // true HDF5 group attribute (rust-hdf5 0.2.15).
            let entry = h5file
                .create_group("entry")
                .map_err(|e| ADError::UnsupportedConversion(format!("NeXus group error: {}", e)))?;
            Self::write_nx_class(&entry, "NXentry")?;
            let instrument = entry
                .create_group("instrument")
                .map_err(|e| ADError::UnsupportedConversion(format!("NeXus group error: {}", e)))?;
            Self::write_nx_class(&instrument, "NXinstrument")?;
            let detector = instrument
                .create_group("detector")
                .map_err(|e| ADError::UnsupportedConversion(format!("NeXus group error: {}", e)))?;
            Self::write_nx_class(&detector, "NXdetector")?;
            let data_group = entry
                .create_group("data")
                .map_err(|e| ADError::UnsupportedConversion(format!("NeXus group error: {}", e)))?;
            Self::write_nx_class(&data_group, "NXdata")?;
            self.data_group_path = "entry/instrument/detector".to_string();
            self.data_node_name = "data".to_string();
            self.data_attrs.clear();
            // The image data must appear inside the NXdata group so NeXus
            // readers locate the signal. write_file hard-links the detector
            // dataset into this group (rust-hdf5 0.2.15 `H5Group::link`).
            self.nxdata_group_path = Some("entry/data".to_string());
        }

        self.file = Some(h5file);
        Ok(())
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        let h5file = self
            .file
            .as_deref()
            .ok_or_else(|| ADError::UnsupportedConversion("no NeXus file open".into()))?;

        let frame_shape: Vec<u64> = array.dims.iter().rev().map(|d| d.size as u64).collect();
        let data_node_name = self.data_node_name.clone();
        let nxdata_group_path = self.nxdata_group_path.clone();

        // Resolve a group from its slash-separated HDF5 path.
        let resolve_group = |path: &str| -> ADResult<rust_hdf5::H5Group> {
            let mut group = h5file.root_group();
            for component in path.split('/') {
                if component.is_empty() {
                    continue;
                }
                group = group
                    .group(component)
                    .map_err(|e| ADError::UnsupportedConversion(e.to_string()))?;
            }
            Ok(group)
        };
        let data_group = resolve_group(&self.data_group_path)?;

        // The frame bytes serialized explicitly little-endian (rust-hdf5
        // 0.2.15 records LE datatypes and copies write_chunk bytes verbatim).
        let frame_bytes = nd_buffer_to_le_bytes(array.data());

        let Some(ds) = self.dataset.as_ref() else {
            type NewData =
                fn(&rust_hdf5::H5Group, &str, &[u64], bool) -> rust_hdf5::Result<H5Dataset>;
            let new_data: NewData = match array.data().data_type() {
                NDDataType::Int8 => new_data::<i8>,
                NDDataType::UInt8 => new_data::<u8>,
                NDDataType::Int16 => new_data::<i16>,
                NDDataType::UInt16 => new_data::<u16>,
                NDDataType::Int32 => new_data::<i32>,
                NDDataType::UInt32 => new_data::<u32>,
                NDDataType::Int64 => new_data::<i64>,
                NDDataType::UInt64 => new_data::<u64>,
                NDDataType::Float32 => new_data::<f32>,
                NDDataType::Float64 => new_data::<f64>,
            };
            let ds =
                new_data(&data_group, &data_node_name, &frame_shape, self.single).map_err(|e| {
                    ADError::UnsupportedConversion(format!("NeXus dataset error: {}", e))
                })?;
            if self.single {
                ds.write_raw_bytes(&frame_bytes)
            } else {
                ds.write_chunk(0, &frame_bytes)
            }
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus write error: {}", e)))?;
            // Counted once its data has landed: what fails after this leaves
            // later frames extending the dataset, never recreating it.
            let ds = self.dataset.insert(ds);
            self.frame_count = 1;
            AttrNode::write_all(&self.data_attrs, ds)?;

            // Built-in hierarchy: also place the image data inside the
            // NXdata group so a NeXus reader can locate the signal there.
            if let Some(ref nxpath) = nxdata_group_path {
                let nxdata_group = resolve_group(nxpath)?;
                // Hard-link the detector dataset into the NXdata group: one
                // physical dataset, two names (rust-hdf5 0.2.15 H5Group::link).
                // Extending the detector dataset per frame is automatically
                // visible through the link — no duplicate copy.
                let target = format!("/{}/{}", self.data_group_path, data_node_name);
                nxdata_group.link("data", &target).map_err(|e| {
                    ADError::UnsupportedConversion(format!("NeXus NXdata link error: {}", e))
                })?;

                // The built-in layout's own per-frame uniqueId / timeStamp.
                // C writes neither, so a template's file has none.
                let uid = data_group
                    .new_dataset::<i32>()
                    .shape([1])
                    .chunk(&[1])
                    .resizable()
                    .create("uniqueId")
                    .map_err(|e| {
                        ADError::UnsupportedConversion(format!("NeXus uniqueId dataset: {}", e))
                    })?;
                uid.write_chunk(0, &array.unique_id.to_le_bytes())
                    .map_err(|e| {
                        ADError::UnsupportedConversion(format!("NeXus uniqueId write: {}", e))
                    })?;
                self.uid_dataset = Some(uid);

                let ts = data_group
                    .new_dataset::<f64>()
                    .shape([1])
                    .chunk(&[1])
                    .resizable()
                    .create("timeStamp")
                    .map_err(|e| {
                        ADError::UnsupportedConversion(format!("NeXus timeStamp dataset: {}", e))
                    })?;
                ts.write_chunk(0, &array.time_stamp.to_le_bytes())
                    .map_err(|e| {
                        ADError::UnsupportedConversion(format!("NeXus timeStamp write: {}", e))
                    })?;
                self.ts_dataset = Some(ts);
            }
            return Ok(());
        };
        // Subsequent frames: extend dataset and write new chunk.
        // `extend` keeps an axis a smaller frame would shrink, so a frame
        // of another shape is refused before the dataset grows.
        let shape = ds
            .shape()
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus dataset shape: {}", e)))?;
        if shape[1..] != frame_shape[..] {
            return Err(ADError::UnsupportedConversion(format!(
                "NeXus frame of shape {frame_shape:?} into a dataset of frames {:?}",
                &shape[1..]
            )));
        }
        let frame = self.frame_count as u64;
        let new_frame_count = frame + 1;
        let mut new_shape = vec![new_frame_count];
        new_shape.extend_from_slice(&frame_shape);
        ds.extend(&new_shape)
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus extend error: {}", e)))?;
        ds.write_chunk(frame, &frame_bytes)
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus write error: {}", e)))?;
        self.frame_count += 1;

        // The NXdata-group `data` is a hard link to this same dataset, so
        // the extension above is already visible there — no separate copy.

        // Extend the per-frame metadata datasets and append this frame.
        if let Some(uid) = self.uid_dataset.as_ref() {
            uid.extend(&[new_frame_count]).map_err(|e| {
                ADError::UnsupportedConversion(format!("NeXus uniqueId extend: {}", e))
            })?;
            uid.write_chunk(frame, &array.unique_id.to_le_bytes())
                .map_err(|e| {
                    ADError::UnsupportedConversion(format!("NeXus uniqueId write: {}", e))
                })?;
        }
        if let Some(ts) = self.ts_dataset.as_ref() {
            ts.extend(&[new_frame_count]).map_err(|e| {
                ADError::UnsupportedConversion(format!("NeXus timeStamp extend: {}", e))
            })?;
            ts.write_chunk(frame, &array.time_stamp.to_le_bytes())
                .map_err(|e| {
                    ADError::UnsupportedConversion(format!("NeXus timeStamp write: {}", e))
                })?;
        }
        Ok(())
    }

    /// Unreachable through `readFileBase`, whose open is refused first; C's
    /// `readFile` is a stub that fails (NDFileNexus.cpp:115-130).
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion(
            "NDFileNexus cannot read".into(),
        ))
    }

    fn close_file(&mut self) -> ADResult<()> {
        self.dataset = None;
        self.uid_dataset = None;
        self.ts_dataset = None;
        self.current_path = None;
        let Some(mut file) = self.file.take() else {
            return Ok(());
        };
        file.close()
            .map_err(|e| ADError::UnsupportedConversion(format!("NeXus close error: {e}")))
    }

    fn set_plugin_attributes(&mut self, attributes: &NDAttributeList) {
        self.plugin_attributes.clone_from(attributes);
    }

    fn supports_multiple_arrays(&self) -> bool {
        true
    }
}

// ============================================================
// Processor
// ============================================================

/// Parse `xml` into `store`; whether it parsed. One that does not leaves the
/// last good template, as C sets `rootNode` only on a load that succeeds
/// (NDFileNexus.cpp:829-847).
fn store_template(store: &SettingsStore<Option<XmlElement>>, xml: &[u8]) -> bool {
    match parse_nexus_template(xml) {
        Ok(root) => {
            store.update(|t| *t = Some(root));
            true
        }
        Err(_) => false,
    }
}

pub struct NexusFileProcessor {
    ctrl: Mutex<FilePluginController<NexusWriter>>,
    template: SettingsStore<Option<XmlElement>>,
    template_path_idx: Option<usize>,
    template_file_idx: Option<usize>,
    template_valid_idx: Option<usize>,
    attributes: Option<PluginAttributes>,
}

impl NexusFileProcessor {
    pub fn new() -> Self {
        let writer = NexusWriter::new();
        Self {
            template: writer.template.store(),
            ctrl: Mutex::new(FilePluginController::new(writer)),
            template_path_idx: None,
            template_file_idx: None,
            template_valid_idx: None,
            attributes: None,
        }
    }

    /// Load the NeXus XML template at `full` (C++
    /// NDFileNexus::loadTemplateFile); a file that cannot be read or parsed
    /// leaves the last good template in use.
    fn load_template(&self, full: &str) -> bool {
        crate::xml_file::read_external(full).is_ok_and(|xml| store_template(&self.template, &xml))
    }
}

impl Default for NexusFileProcessor {
    fn default() -> Self {
        Self::new()
    }
}

impl NDPluginProcess for NexusFileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileNexus.cpp:873, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.ctrl.lock().posts_before_write(reason, value)
    }

    fn processing_required(&self, array: &NDArray) -> bool {
        self.ctrl.lock().processing_required(array)
    }

    /// C NDPluginFile::writeInt32 (NDPluginFile.cpp:799-870).
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        let mut ctrl = self.ctrl.lock();
        ctrl.write_int32(reason, value, verdict, params)
    }

    fn off_port_writes(&self) -> Vec<usize> {
        self.ctrl.lock().off_port_writes()
    }

    fn int32_off_port(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        port: ad_core_rs::plugin::runtime::OffPort,
    ) -> ad_core_rs::plugin::runtime::SettledWrite {
        self.ctrl
            .lock()
            .int32_off_port(reason, value, verdict, port)
    }

    /// C `NDFileNexus::writeOctet` (NDFileNexus.cpp:776-813) loads the
    /// template inside the write, from the path and file in the param
    /// library, so a capture opened next uses it; a file write in progress
    /// does not hold the write up. NDPluginFile's failure carries Nexus's
    /// errorMessage: C overwrites that status with callParamCallbacks'
    /// (:801), so the write succeeds; not copied.
    fn validate_octet(
        &self,
        reason: usize,
        _addr: i32,
        raw: &[u8],
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<Vec<u8>>,
        params: &asyn_rs::port::PortDriverBase,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<Vec<u8>> {
        let value = String::from_utf8_lossy(raw);
        use ad_core_rs::plugin::runtime::WriteVerdict;
        let verdict = match verdict {
            WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                keep,
                message: format!(
                    "NDFileNexus:writeOctet: status=3, function={reason}, value={value}"
                ),
            },
            accepted => accepted,
        };
        let out = ad_core_rs::plugin::runtime::WriteOutcome::from(verdict);
        let stored = |idx: Option<usize>| {
            if Some(reason) == idx {
                return String::from_utf8_lossy(&out.verdict.kept()).into_owned();
            }
            idx.and_then(|i| params.get_string_param(i, 0).ok())
                .map(|b| String::from_utf8_lossy(b).into_owned())
                .unwrap_or_default()
        };
        if Some(reason) != self.template_path_idx && Some(reason) != self.template_file_idx {
            return self.ctrl.lock().write_octet(reason, out.verdict);
        }
        let file = stored(self.template_file_idx);
        // C returns before touching the template or its flag (:825).
        if file.is_empty() {
            return out;
        }
        let full = format!("{}{file}", stored(self.template_path_idx));
        let valid = self.load_template(&full);
        let out = match self.template_valid_idx {
            Some(i) => out.set_int32(i, 0, valid as i32),
            None => out,
        };
        if valid {
            return out;
        }
        out.print(
            asyn_rs::trace::TraceMask::ERROR,
            format!("NDFileNexus:loadTemplateFile: Parameter file {full} is invalid\n"),
        )
    }
    fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        // Made before the controller lock: its reads wait on the actor,
        // which takes that lock in its writes.
        let mut post = ad_core_rs::plugin::runtime::PortPost::of(self.attributes.as_ref());
        let mut ctrl = self.ctrl.lock();
        ctrl.process_array(array, &mut post)
    }

    fn file_end(&self) -> Option<&dyn FileEnd> {
        Some(&self.ctrl)
    }

    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn bind_pool(&mut self, pool: PluginPool) {
        self.ctrl.get_mut().bind_pool(pool);
    }

    fn plugin_type(&self) -> &str {
        "NDFileNexus"
    }

    /// C `NDPluginFile.cpp:948` (base of every file writer) sets
    /// `NDArrayCallbacks = 0`: file plugins write to disk, not downstream.
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(false)
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        self.ctrl.lock().register_params(base)?;
        use asyn_rs::param::ParamType;
        // NDFileNexus.h:20-22.
        let path_idx = base.create_param("TEMPLATE_FILE_PATH", ParamType::Octet)?;
        let file_idx = base.create_param("TEMPLATE_FILE_NAME", ParamType::Octet)?;
        let valid_idx = base.create_param("TEMPLATE_FILE_VALID", ParamType::Int32)?;
        // C++ NDFileNexus.cpp:883 seeds NDFileNexusTemplateValid = 0.
        base.set_int32_param(valid_idx, 0, 0)?;
        self.template_path_idx = Some(path_idx);
        self.template_file_idx = Some(file_idx);
        self.template_valid_idx = Some(valid_idx);
        Ok(())
    }
}

#[cfg(test)]
mod b39_gzip_template;

#[cfg(test)]
mod tests {
    use super::*;

    /// NDPluginDriver's FilePath refusal fails the write under this
    /// plugin's errorMessage.
    #[test]
    fn a_refused_file_path_write_fails() {
        let (message, function, value) =
            crate::test_util::refused_file_path_write("NEXUS_PATH", NexusFileProcessor::new());
        assert_eq!(
            message,
            format!("NDFileNexus:writeOctet: status=3, function={function}, value={value}")
        );
    }
    use ad_core_rs::ndarray::{NDDataViewMut, NDDimension};

    fn temp_path(prefix: &str) -> PathBuf {
        use std::sync::atomic::{AtomicU32, Ordering};
        static COUNTER: AtomicU32 = AtomicU32::new(0);
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_{}_{}_{}.nxs",
            std::process::id(),
            prefix,
            n
        ))
    }

    /// C's NXopen and NDFileHDF5's create both go through libhdf5's
    /// shared-file list, so each refuses a file the other holds.
    #[test]
    fn a_file_an_hdf5_writer_holds_is_refused_and_the_reverse() {
        use crate::file_hdf5::Hdf5Writer;
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        let frame = |v: u8| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            if let NDDataViewMut::U8(d) = arr.data_mut().view_mut() {
                d.fill(v);
            }
            arr
        };
        let kept = |path: &Path| -> Vec<u8> {
            H5File::open(path)
                .unwrap()
                .dataset("entry/instrument/detector/data")
                .unwrap()
                .read_raw()
                .unwrap()
        };
        for swmr in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("held.h5");
            let mut hdf5 = Hdf5Writer::new();
            hdf5.set_swmr_mode(swmr);
            hdf5.set_num_capture(0);
            hdf5.open_file(&path, multi, &frame(0)).unwrap();
            hdf5.write_file(&Arc::new(frame(1))).unwrap();
            let err = NexusWriter::new()
                .open_file(&path, NDFileOpenMode::WRITE, &frame(9))
                .unwrap_err();
            assert_eq!(
                err.to_string(),
                "unsupported conversion: NeXus create error: \
                 unable to truncate a file which is already open",
                "swmr={swmr}"
            );
            hdf5.close_file().unwrap();
            assert_eq!(kept(&path), [1; 16], "swmr={swmr}");

            let path = dir.path().join("held.nxs");
            let mut nexus = NexusWriter::new();
            nexus.open_file(&path, multi, &frame(0)).unwrap();
            nexus.write_file(&Arc::new(frame(2))).unwrap();
            let mut hdf5 = Hdf5Writer::new();
            hdf5.set_swmr_mode(swmr);
            let err = hdf5.open_file(&path, multi, &frame(9)).unwrap_err();
            assert_eq!(
                err.to_string(),
                "HDF5 create error: unable to truncate a file which is already open",
                "swmr={swmr}"
            );
            nexus.close_file().unwrap();
            assert_eq!(kept(&path), [2; 16], "swmr={swmr}");
            hdf5.open_file(&path, multi, &frame(9)).unwrap();
            hdf5.close_file().unwrap();
        }
    }

    /// C `openFile` refuses NDFileModeRead (NDFileNexus.cpp:45), so ReadFile
    /// fails at the open.
    #[test]
    fn read_file_is_refused_at_the_open() {
        let path = temp_path("nexus_read_refused");
        let mut writer = NexusWriter::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let mut proc = NexusFileProcessor::new();
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        assert_eq!(
            out.trace,
            crate::test_util::read_refused_lines(&path, &_base)
        );
        assert_eq!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_nexus_write_read() {
        let path = temp_path("nexus_basic");
        let mut writer = NexusWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = i as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        // Verify NeXus structure
        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 16);
        assert_eq!(data[0], 0);
        assert_eq!(data[15], 15);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_nexus_multiple_frames() {
        let path = temp_path("nexus_multi");
        let mut writer = NexusWriter::new();

        let mut arr1 = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr1.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = i as u8;
            }
        }

        let mut arr2 = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr2.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = (i + 100) as u8;
            }
        }

        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr1,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr1)).unwrap();
        writer.write_file(&Arc::new(arr2)).unwrap();
        writer.close_file().unwrap();

        assert_eq!(writer.frame_count(), 2);

        // Verify single dataset with leading frame dimension [2, 4, 4]
        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let shape = ds.shape().unwrap();
        assert_eq!(shape, vec![2, 4, 4]);

        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 32);
        // First frame
        assert_eq!(data[0], 0);
        assert_eq!(data[15], 15);
        // Second frame
        assert_eq!(data[16], 100);
        assert_eq!(data[31], 115);

        std::fs::remove_file(&path).ok();
    }

    /// `extend` keeps an axis a frame of another shape would shrink, so that
    /// frame is refused before the frame axis grows.
    #[test]
    fn a_frame_of_another_shape_leaves_the_dataset_alone() {
        let path = temp_path("nexus_shape_change");
        let mut writer = NexusWriter::new();
        let frame = |n| {
            NDArray::new(
                vec![NDDimension::new(n), NDDimension::new(n)],
                NDDataType::UInt8,
            )
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &frame(4),
            )
            .unwrap();
        writer.write_file(&Arc::new(frame(4))).unwrap();
        assert!(writer.write_file(&Arc::new(frame(2))).is_err());
        writer.close_file().unwrap();
        assert_eq!(writer.frame_count(), 1);
        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![1, 4, 4]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_per_frame_metadata_are_datasets_not_attributes() {
        let path = temp_path("nexus_meta");
        let mut writer = NexusWriter::new();

        let mut a1 = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        a1.unique_id = 10;
        a1.time_stamp = 1.5;
        let mut a2 = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        a2.unique_id = 11;
        a2.time_stamp = 2.5;

        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a1)
            .unwrap();
        writer.write_file(&Arc::new(a1)).unwrap();
        writer.write_file(&Arc::new(a2)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        // uniqueId / timeStamp are proper datasets with a leading frame dim,
        // not N numbered attributes on the data dataset.
        let uid = h5file
            .dataset("entry/instrument/detector/uniqueId")
            .unwrap();
        assert_eq!(uid.shape().unwrap(), vec![2]);
        let uid_data: Vec<i32> = uid.read_raw().unwrap();
        assert_eq!(uid_data, vec![10, 11]);

        let ts = h5file
            .dataset("entry/instrument/detector/timeStamp")
            .unwrap();
        assert_eq!(ts.shape().unwrap(), vec![2]);
        let ts_data: Vec<f64> = ts.read_raw().unwrap();
        assert_eq!(ts_data, vec![1.5, 2.5]);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_xml_template_parser() {
        let xml = r#"<?xml version="1.0"?>
            <NXroot>
              <NXentry name="entry">
                <NXdata name="data">
                  <data type="pArray"/>
                </NXdata>
                <title>My Experiment</title>
              </NXentry>
            </NXroot>"#;
        let root = parse_nexus_template(xml).unwrap();
        assert_eq!(root.name, "NXroot");
        assert_eq!(root.children.len(), 1);
        let entry = &root.children[0];
        assert_eq!(entry.name, "NXentry");
        assert_eq!(entry.attr("name"), Some("entry"));
        assert_eq!(entry.children.len(), 2);
        assert_eq!(entry.children[1].name, "title");
        assert_eq!(entry.children[1].text, "My Experiment");
        let data = &entry.children[0].children[0];
        assert_eq!(data.attr("type"), Some("pArray"));
    }

    #[test]
    fn a_template_attr_falls_back_to_the_dtd_default_as_xmlgetprop() {
        // libxml2 2.9.4 xmlGetProp returns the default as declared, its
        // references unexpanded.
        let xml = r#"<!DOCTYPE NXroot [<!ATTLIST data type CDATA "CONST" source CDATA "&amp;s">]><NXroot><NXentry name="entry"><data/></NXentry></NXroot>"#;
        let root = parse_nexus_template(xml).unwrap();
        let data = &root.children[0].children[0];
        assert_eq!(data.attr("type"), Some("CONST"));
        assert_eq!(data.attr("source"), Some("&#38;s"));
    }

    #[test]
    fn test_template_drives_file_structure() {
        // Template places the array dataset at a non-default path.
        let xml = r#"<NXroot>
              <NXentry name="scan">
                <NXdata name="measurement">
                  <frames type="pArray"/>
                  <title>const-title</title>
                </NXdata>
              </NXentry>
            </NXroot>"#;
        let mut writer = NexusWriter::new();
        assert!(writer.load_template(xml));
        assert!(writer.has_template());

        let path = temp_path("nexus_tmpl");
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u8;
            }
        }
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        // Array dataset lives at the template-specified path, in Single mode
        // the frame alone and contiguous (NDFileNexus.cpp:400-401).
        let ds = h5file.dataset("scan/measurement/frames").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 3]);
        assert_eq!(ds.max_shape().unwrap(), [Some(2), Some(3)]);
        assert!(!ds.is_chunked());
        // Constant title dataset created from the template node text.
        let title = h5file.dataset("scan/measurement/title").unwrap();
        assert_eq!(title.read_strings().unwrap(), ["const-title"]);

        std::fs::remove_file(&path).ok();
    }

    /// C walks the template against `pFileAttributes`, the plugin's
    /// `getAttributes` set with the frame's list on top (NDFileNexus.cpp:
    /// 53-71, :322).
    #[test]
    fn template_nd_attr_nodes_read_the_plugin_attributes_under_the_frame() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let template = r#"<NXroot>
              <NXentry name="entry">
                <NXdata name="data">
                  <frames type="pArray"/>
                  <model type="ND_ATTR" source="Model"/>
                  <make type="ND_ATTR" source="Manufacturer"/>
                </NXdata>
              </NXentry>
            </NXroot>"#;
        let proc = NexusFileProcessor::new();
        assert!(proc.ctrl.lock().writer.lock().load_template(template));
        let xml = r#"<Attributes>
            <Attribute name="Model" type="CONST" source="PluginModel"/>
            <Attribute name="Manufacturer" type="CONST" source="PluginMake"/>
        </Attributes>"#;
        let (handle, _rx, _jh) = with_attributes_file("NEXUS_ATTRS", proc, xml);
        let path = temp_path("plugin_attrs");
        auto_save_to(&handle, &path);
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.attributes
            .add(ad_core_rs::attributes::NDAttribute::new_static(
                "Manufacturer",
                "",
                ad_core_rs::attributes::NDAttrSource::Driver,
                ad_core_rs::attributes::NDAttrValue::String("FrameMake".into()),
            ));
        publish(&handle, &arr);
        wait_saved(&handle, 1);
        let h5file = H5File::open(&path).unwrap();
        let text = |name: &str| {
            h5file
                .dataset(&format!("entry/data/{name}"))
                .unwrap()
                .read_strings()
                .unwrap()
        };
        assert_eq!(text("model"), ["PluginModel"]);
        assert_eq!(text("make"), ["FrameMake"]);
        std::fs::remove_file(&path).ok();
    }

    use ad_core_rs::attributes::NDAttribute;
    use rust_hdf5::format::messages::datatype::DatatypeMessage;

    fn attribute(name: &str, value: NDAttrValue) -> NDAttribute {
        NDAttribute::new_static(
            name,
            "",
            ad_core_rs::attributes::NDAttrSource::Driver,
            value,
        )
    }

    fn write_one_frame(template: &str, name: &str, attrs: Vec<NDAttribute>) -> PathBuf {
        let path = temp_path(name);
        let mut writer = NexusWriter::new();
        assert!(writer.load_template(template));
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        for a in attrs {
            arr.attributes.add(a);
        }
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        path
    }

    /// The data dataset carries the `pArray` node's `ND_ATTR` children, each
    /// in its attribute's own type, and no other NDArray attribute
    /// (NDFileNexus.cpp:269-283, :552-610).
    #[test]
    fn the_data_carries_only_the_template_attributes_in_their_own_types() {
        let template = r#"<NXroot><NXentry name="entry"><NXdata name="data">
              <frames type="pArray">
                <Attr name="make" type="ND_ATTR" source="Manufacturer"/>
                <Attr name="gain" type="ND_ATTR" source="Gain"/>
                <Attr name="count" type="ND_ATTR" source="Count"/>
              </frames>
            </NXdata></NXentry></NXroot>"#;
        let path = write_one_frame(
            template,
            "nexus_data_attrs",
            vec![
                attribute("Manufacturer", NDAttrValue::String("FrameMake".into())),
                attribute("Gain", NDAttrValue::Float64(2.5)),
                attribute("Count", NDAttrValue::Int32(7)),
                attribute("Extra", NDAttrValue::String("not in template".into())),
            ],
        );
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/data/frames").unwrap();
        let mut names = ds.attr_names().unwrap();
        names.sort();
        assert_eq!(names, ["count", "gain", "make"]);
        assert_eq!(ds.attr("gain").unwrap().read_numeric::<f64>().unwrap(), 2.5);
        assert_eq!(ds.attr("count").unwrap().read_numeric::<i32>().unwrap(), 7);
        let make = ds.attr("make").unwrap();
        // NX_CHAR sized as getValueInfo reports a string: its length + 1.
        assert!(matches!(
            make.datatype().unwrap(),
            DatatypeMessage::FixedString { size: 10, .. }
        ));
        assert_eq!(make.read_string().unwrap(), "FrameMake");
        std::fs::remove_file(&path).ok();
    }

    /// An `Attr` element is an attribute of the group or dataset it sits in,
    /// never a dataset of its own (NDFileNexus.cpp:269).
    #[test]
    fn an_nd_attr_attr_node_types_the_attribute_of_its_owner() {
        let template = r#"<NXroot>
              <Attr name="origin" type="ND_ATTR" source="Count"/>
              <NXentry name="entry"><NXdata name="data">
                <Attr name="units" type="ND_ATTR" source="Count"/>
                <energy type="ND_ATTR" source="Gain">
                  <Attr name="scale" type="ND_ATTR" source="Gain"/>
                </energy>
                <frames type="pArray"/>
              </NXdata></NXentry>
            </NXroot>"#;
        let path = write_one_frame(
            template,
            "nexus_group_attrs",
            vec![
                attribute("Gain", NDAttrValue::Float64(2.5)),
                attribute("Count", NDAttrValue::Int32(7)),
            ],
        );
        let h5 = H5File::open(&path).unwrap();
        let group = h5
            .root_group()
            .group("entry")
            .unwrap()
            .group("data")
            .unwrap();
        let mut datasets = group.dataset_names().unwrap();
        datasets.sort();
        assert_eq!(datasets, ["energy", "frames"]);
        assert_eq!(
            group.attr("units").unwrap().read_numeric::<i32>().unwrap(),
            7
        );
        let energy = h5.dataset("entry/data/energy").unwrap();
        assert_eq!(
            energy.attr("scale").unwrap().read_numeric::<f64>().unwrap(),
            2.5
        );
        assert_eq!(
            h5.root_group()
                .attr("origin")
                .unwrap()
                .read_numeric::<i32>()
                .unwrap(),
            7
        );
        std::fs::remove_file(&path).ok();
    }

    /// A `CONST` node is written in its `outtype`, NX_CHAR when it has none,
    /// the text read as `sscanf` reads it; an outtype NeXus does not name
    /// writes nothing (NDFileNexus.cpp:293-310, :427-447, :670-768).
    #[test]
    fn const_nodes_are_written_in_their_outtype() {
        let template = r#"<NXroot><NXentry name="entry"><NXdata name="data">
              <Attr name="ratio" type="CONST" outtype="NX_FLOAT64">2.5</Attr>
              <Attr name="offset" type="CONST" outtype="NX_INT16">-5 mm</Attr>
              <Attr name="wrapped" type="CONST" outtype="NX_UINT8">300</Attr>
              <Attr name="signal" type="CONST">1</Attr>
              <Attr name="blank" type="CONST" outtype="NX_CHAR"></Attr>
              <Attr name="bogus" type="CONST" outtype="NX_COMPLEX">1</Attr>
              <count type="CONST" outtype="NX_INT32">12 counts</count>
              <pi type="CONST" outtype="NX_FLOAT32">3.1415</pi>
              <big type="CONST" outtype="NX_UINT64">-1</big>
              <bogus type="CONST" outtype="NX_COMPLEX">1</bogus>
              <frames type="pArray"/>
            </NXdata></NXentry></NXroot>"#;
        let path = write_one_frame(template, "nexus_const_outtype", vec![]);
        let h5 = H5File::open(&path).unwrap();
        let group = h5
            .root_group()
            .group("entry")
            .unwrap()
            .group("data")
            .unwrap();
        let mut attrs = group.attr_names().unwrap();
        attrs.sort();
        assert_eq!(
            attrs,
            ["NX_class", "blank", "offset", "ratio", "signal", "wrapped"]
        );
        let attr = |name: &str| group.attr(name).unwrap();
        assert_eq!(attr("ratio").read_numeric::<f64>().unwrap(), 2.5);
        assert_eq!(attr("offset").read_numeric::<i16>().unwrap(), -5);
        assert_eq!(attr("wrapped").read_numeric::<u8>().unwrap(), 44);
        // NX_CHAR is as long as its text; an empty one is HDF5's one byte.
        for (name, text) in [("signal", "1"), ("blank", "")] {
            assert!(matches!(
                attr(name).datatype().unwrap(),
                DatatypeMessage::FixedString { size: 1, .. }
            ));
            assert_eq!(attr(name).read_string().unwrap(), text);
        }

        let mut datasets = group.dataset_names().unwrap();
        datasets.sort();
        assert_eq!(datasets, ["big", "count", "frames", "pi"]);
        let one = |name: &str| {
            let ds = h5.dataset(&format!("entry/data/{name}")).unwrap();
            assert_eq!(ds.shape().unwrap(), [1]);
            ds
        };
        assert_eq!(one("count").read_raw::<i32>().unwrap(), [12]);
        assert_eq!(one("pi").read_raw::<f32>().unwrap(), [3.1415f32]);
        assert_eq!(one("big").read_raw::<u64>().unwrap(), [u64::MAX]);
        std::fs::remove_file(&path).ok();
    }

    /// An NX_CHAR dataset holds one string as long as the length C gives
    /// NXmakedata: a `CONST` or untyped node's text, an `ND_ATTR` string
    /// with its terminator. An empty one is HDF5's one-byte string in an
    /// unlimited dimension, and an undefined `ND_ATTR` writes nothing
    /// (NDFileNexus.cpp:319-333, :427-475; napi5.c NX5compmakedata64).
    #[test]
    fn nx_char_datasets_hold_one_string_of_the_c_length() {
        let template = r#"<NXroot><NXentry name="entry"><NXdata name="data">
              <title type="CONST">const-title</title>
              <empty type="CONST" outtype="NX_CHAR"></empty>
              <note>free text</note>
              <make type="ND_ATTR" source="Manufacturer"/>
              <unset type="ND_ATTR" source="Unset"/>
              <frames type="pArray"/>
            </NXdata></NXentry></NXroot>"#;
        let path = write_one_frame(
            template,
            "nexus_nx_char",
            vec![
                attribute("Manufacturer", NDAttrValue::String("FrameMake".into())),
                attribute("Unset", NDAttrValue::Undefined),
            ],
        );
        let h5 = H5File::open(&path).unwrap();
        for (name, size, text) in [
            ("title", 11, "const-title"),
            ("empty", 1, ""),
            ("note", 9, "free text"),
            ("make", 10, "FrameMake"),
        ] {
            let ds = h5.dataset(&format!("entry/data/{name}")).unwrap();
            assert_eq!(ds.shape().unwrap(), [1], "{name}");
            match ds.datatype().unwrap() {
                DatatypeMessage::FixedString { size: s, .. } => assert_eq!(s, size, "{name}"),
                other => panic!("{name} is {other:?}"),
            }
            assert_eq!(ds.read_strings().unwrap(), [text], "{name}");
        }
        assert_eq!(
            h5.dataset("entry/data/empty").unwrap().max_shape().unwrap(),
            [None]
        );
        assert!(h5.dataset("entry/data/unset").is_err());
        std::fs::remove_file(&path).ok();
    }

    /// NXmakegroup classes every group by its element name, a UserGroup too
    /// (NDFileNexus.cpp:254).
    #[test]
    fn a_user_group_is_classed_by_its_element_name() {
        let template = r#"<NXroot>
              <Facility type="UserGroup"><name type="CONST">APS</name></Facility>
              <NXentry name="entry"><NXdata name="data"><frames type="pArray"/></NXdata></NXentry>
            </NXroot>"#;
        let path = write_one_frame(template, "nexus_user_group", vec![]);
        let h5 = H5File::open(&path).unwrap();
        let facility = h5.root_group().group("Facility").unwrap();
        assert_eq!(
            facility.attr("NX_class").unwrap().read_string().unwrap(),
            "Facility"
        );
        std::fs::remove_file(&path).ok();
    }

    /// The root carries NXopen's attributes and openFile's `creator`, each a
    /// string as long as its text, and no NX_class (NDFileNexus.cpp:63-69,
    /// napi5.c:338-440).
    #[test]
    fn the_root_carries_c_attributes_and_no_nx_class() {
        let template = r#"<NXroot><NXentry name="entry"><NXdata name="data">
              <frames type="pArray"/>
            </NXdata></NXentry></NXroot>"#;
        let path = write_one_frame(template, "nexus_root_attrs", vec![]);
        let root = H5File::open(&path).unwrap().root_group();
        let mut names = root.attr_names().unwrap();
        names.sort();
        assert_eq!(
            names,
            [
                "HDF5_Version",
                "NeXus_version",
                "creator",
                "file_name",
                "file_time"
            ]
        );
        let text = |name: &str| {
            let attr = root.attr(name).unwrap();
            let value = attr.read_string().unwrap();
            assert!(
                matches!(attr.datatype().unwrap(), DatatypeMessage::FixedString { size, .. } if size as usize == value.len()),
                "{name}"
            );
            value
        };
        assert_eq!(text("creator"), "areaDetector NDFileNexus plugin v0.2");
        assert_eq!(text("NeXus_version"), "4.4.2");
        assert_eq!(text("HDF5_Version"), env!("RUST_HDF5_PIN"));
        assert_eq!(text("file_name"), path.to_str().unwrap());
        let time = text("file_time");
        let (date, offset) = time.split_at(19);
        assert!(
            date.as_bytes()[10] == b'T' && offset.len() == 6 && offset.as_bytes()[3] == b':',
            "{time}"
        );
        std::fs::remove_file(&path).ok();
    }

    /// A repeated group merges into the first, also one of another class,
    /// and a group named like a dataset leaves its children where it is
    /// (NDFileNexus.cpp:254-262). A repeated dataset is the first, filled
    /// from the next value's bytes in its own type, as far as that value
    /// reaches (:444-446).
    #[test]
    fn a_repeated_name_merges_or_overwrites_as_c() {
        let template = r#"<NXroot>
              <NXentry><a type="CONST" outtype="NX_INT32">1</a></NXentry>
              <NXentry>
                <NXdata name="d"><b type="CONST" outtype="NX_INT32">2</b></NXdata>
                <NXcollection name="d"><c type="CONST" outtype="NX_INT32">3</c></NXcollection>
                <x type="CONST" outtype="NX_INT32">4</x>
                <NXdata name="x"><y type="CONST" outtype="NX_INT32">5</y></NXdata>
                <NXdata name="data">
                  <t type="CONST">abc</t>
                  <t type="CONST">abcdef</t>
                  <u type="CONST">abcdef</u>
                  <u type="CONST">xy</u>
                  <n type="CONST" outtype="NX_INT32">1</n>
                  <n type="CONST" outtype="NX_FLOAT64">2.5</n>
                  <m type="CONST" outtype="NX_INT32">3</m>
                  <m type="CONST" outtype="NX_INT32">6<Attr name="unit" type="CONST">mm</Attr></m>
                  <frames type="pArray"/>
                </NXdata>
              </NXentry>
            </NXroot>"#;
        let path = write_one_frame(template, "nexus_repeats", vec![]);
        let h5 = H5File::open(&path).unwrap();
        let int = |p: &str| h5.dataset(p).unwrap().read_raw::<i32>().unwrap();
        assert_eq!(int("NXentry/a"), [1]);
        let mut d = h5
            .root_group()
            .group("NXentry")
            .unwrap()
            .group("d")
            .unwrap()
            .dataset_names()
            .unwrap();
        d.sort();
        assert_eq!(d, ["b", "c"]);
        assert_eq!(int("NXentry/x"), [4]);
        assert_eq!(int("NXentry/y"), [5]);
        let text = |p: &str| h5.dataset(p).unwrap().read_strings().unwrap();
        assert_eq!(text("NXentry/data/t"), ["abc"]);
        assert_eq!(text("NXentry/data/u"), ["abcdef"]);
        // The low four bytes of 2.5f64.
        assert_eq!(int("NXentry/data/n"), [0]);
        let m = h5.dataset("NXentry/data/m").unwrap();
        assert_eq!(m.read_raw::<i32>().unwrap(), [6]);
        assert_eq!(m.attr("unit").unwrap().read_string().unwrap(), "mm");
        assert_eq!(
            h5.dataset("NXentry/data/frames").unwrap().shape().unwrap(),
            [4]
        );
        std::fs::remove_file(&path).ok();
    }

    /// A template file holds what the template names and nothing else, so a
    /// template's own `timeStamp` beside the data takes every frame as C's
    /// does.
    #[test]
    fn a_template_file_has_only_the_template_datasets() {
        let template = r#"<NXroot><NXentry name="entry"><NXdata name="data">
              <timeStamp type="ND_ATTR" source="TS"/>
              <frames type="pArray"/>
            </NXdata></NXentry></NXroot>"#;
        let path = temp_path("nexus_template_only");
        let mut writer = NexusWriter::new();
        assert!(writer.load_template(template));
        let frame = || {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes
                .add(attribute("TS", NDAttrValue::Float64(1.5)));
            Arc::new(arr)
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &frame(),
            )
            .unwrap();
        writer.write_file(&frame()).unwrap();
        writer.write_file(&frame()).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let group = h5
            .root_group()
            .group("entry")
            .unwrap()
            .group("data")
            .unwrap();
        let mut datasets = group.dataset_names().unwrap();
        datasets.sort();
        assert_eq!(datasets, ["frames", "timeStamp"]);
        assert_eq!(
            h5.dataset("entry/data/frames").unwrap().shape().unwrap(),
            [2, 4]
        );
        assert_eq!(
            h5.dataset("entry/data/timeStamp")
                .unwrap()
                .read_raw::<f64>()
                .unwrap(),
            [1.5]
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_load_template_invalid_xml_returns_false() {
        let mut writer = NexusWriter::new();
        assert!(!writer.load_template("<NXroot><unclosed>"));
        assert!(!writer.has_template());
    }

    #[test]
    fn a_template_libxml_refuses_does_not_load() {
        // xmlReadFile returns NULL on "Extra content at the end of the
        // document" (NDFileNexus.cpp:829-831).
        let mut writer = NexusWriter::new();
        assert!(!writer.load_template("<NXroot/><NXroot/>"));
        assert!(!writer.has_template());
    }

    #[test]
    fn a_template_reads_through_cdata_and_references() {
        let xml = r#"<NXroot><t type="CONST" v="&lt;&#65;"> <![CDATA[a<b]]> &amp; c </t><u>&#x26;</u></NXroot>"#;
        let root = parse_nexus_template(xml).unwrap();
        let [t, u] = &root.children[..] else {
            panic!("{root:?}");
        };
        assert_eq!(t.attr("v"), Some("<A"));
        assert_eq!(t.text, "a<b & c");
        assert_eq!(u.text, "&");
    }

    #[test]
    fn a_template_file_loads_in_any_encoding_libxml_reads() {
        let xml = r#"<NXroot><NXentry name="e"/></NXroot>"#;
        let utf16 = [0xfeff_u16]
            .into_iter()
            .chain(xml.encode_utf16())
            .flat_map(u16::to_le_bytes)
            .collect::<Vec<u8>>();
        let path = temp_path("utf16_template");
        std::fs::write(&path, utf16).unwrap();
        let proc = NexusFileProcessor::new();
        let loaded = proc.load_template(path.to_str().unwrap());
        std::fs::remove_file(&path).ok();
        assert!(loaded);
        assert!(proc.template.get(Option::is_some));
    }

    /// C loads the template with `xmlReadFile`, which canonicalises a name
    /// that is not there before it opens it.
    #[test]
    fn a_template_name_opens_as_xml_read_file_opens_it() {
        let dir = tempfile::tempdir().unwrap();
        let xml = r#"<NXroot><NXentry name="e"/></NXroot>"#;
        for name in ["my%20b.xml", "c%zzA.xml", "my aA.xml"] {
            std::fs::write(dir.path().join(name), xml).unwrap();
        }
        let root = if cfg!(windows) { "/" } else { "" };
        let d = format!("file://{root}{}/", dir.path().display()).replace('\\', "/");
        let proc = NexusFileProcessor::new();
        for name in ["c%zz%41.xml", "my a%41.xml"] {
            assert!(!proc.load_template(&format!("{d}{name}")), "{name}");
        }
        assert!(proc.load_template(&format!("{d}my b.xml")));
    }

    #[test]
    fn a_template_write_stores_it_without_waiting_on_a_file_write() {
        use ad_core_rs::plugin::runtime::SideParam;
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};

        let dir = std::env::temp_dir();
        let tmpl_path = dir.join(format!(
            "adcore_nexus_template_test_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &tmpl_path,
            r#"<NXroot><NXentry name="e"><NXdata name="d"><x type="pArray"/></NXdata></NXentry></NXroot>"#,
        )
        .unwrap();

        let mut base = PortDriverBase::new(
            "nexus_tmpl_test",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = NexusFileProcessor::new();
        proc.register_params(&mut base).unwrap();

        // The NDFileNexus.template records address these names.
        let file_idx = base.find_param("TEMPLATE_FILE_NAME").unwrap();
        let valid_idx = base.find_param("TEMPLATE_FILE_VALID").unwrap();
        assert_eq!(base.get_int32_param(valid_idx, 0).unwrap(), 0);

        let path = tmpl_path.to_string_lossy().into_owned();
        // A file write in progress does not hold the template write up; the
        // writer takes the template at its next open.
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        let mut out = None;
        assert!(crate::test_util::returns_while_busy(&writer, || {
            out = Some(proc.validate_octet(
                file_idx,
                0,
                path.as_bytes(),
                ad_core_rs::plugin::runtime::WriteVerdict::Accept(path.clone().into_bytes()),
                &base,
            ));
        }));
        assert!(out.unwrap().side.iter().any(|u| matches!(
            u,
            SideParam::Int32 { reason, value: 1, .. } if *reason == valid_idx
        )));
        assert!(proc.template.get(Option::is_some));
        assert!(
            writer.lock().template.is_none(),
            "not read before the next open"
        );

        std::fs::remove_file(&tmpl_path).ok();

        // :825 returns on an empty file; a bad one prints and keeps the last
        // good one (:830-836, :847).
        let write = |v: &str| {
            proc.validate_octet(
                file_idx,
                0,
                v.as_bytes(),
                ad_core_rs::plugin::runtime::WriteVerdict::Accept(v.into()),
                &base,
            )
        };
        let out = write("");
        assert!(out.side.is_empty() && out.trace.is_empty());
        assert!(proc.template.get(Option::is_some));
        let out = write(&path);
        assert!(out.side.iter().any(|u| matches!(
            u,
            SideParam::Int32 { reason, value: 0, .. } if *reason == valid_idx
        )));
        assert_eq!(
            out.trace[0].1,
            format!("NDFileNexus:loadTemplateFile: Parameter file {path} is invalid\n")
        );
        assert!(proc.template.get(Option::is_some));
    }

    #[test]
    fn a_capture_put_during_a_stream_starts_the_next_file() {
        crate::test_util::capture_again_while_streaming(
            "NEXUS_AGAIN",
            NexusFileProcessor::new,
            |f| {
                let h5 = H5File::open(f).unwrap();
                h5.dataset("entry/instrument/detector/data")
                    .unwrap()
                    .shape()
                    .unwrap()[0] as usize
            },
        );
    }

    /// The headers and the superblock go out at the close, so a disk that
    /// fills up there is seen by the close alone (NDFileNexus.cpp:143-148,
    /// NDPluginFile.cpp:83-131).
    #[cfg(unix)]
    #[test]
    fn a_disk_full_at_the_write_or_at_the_close_sets_write_status() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        use ad_core_rs::plugin::file_base::NDFileMode;

        // The size limit stands for the full disk, and it is the process's.
        if own_process::rerun_on_loopback() {
            return;
        }
        // SAFETY: plain libc calls on this process's own limit and signal.
        let limit = |bytes: Option<u64>| unsafe {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            let mut lim: libc::rlimit = std::mem::zeroed();
            assert_eq!(libc::getrlimit(libc::RLIMIT_FSIZE, &mut lim), 0);
            lim.rlim_cur = bytes.map_or(lim.rlim_max, |b| b as libc::rlim_t);
            assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &lim), 0);
        };
        let mut frame = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(d) = frame.data_mut().view_mut() {
            d.fill(7);
        }

        let dir = tempfile::tempdir().unwrap();
        for (case, (mode, suffix)) in [
            (NDFileMode::Single, ""),
            (NDFileMode::Single, ".tmp"),
            (NDFileMode::Stream, ""),
            (NDFileMode::Stream, ".tmp"),
        ]
        .into_iter()
        .enumerate()
        {
            let frames = if mode == NDFileMode::Stream { 3 } else { 1 };
            let (handle, _rx, _jh) =
                running(&format!("NEXUS_FULL_{case}"), NexusFileProcessor::new());
            let port = handle.port_runtime().port_handle();
            let p = &handle.ndarray_params;
            // A Single save leaves the frame a Stream capture opens on.
            auto_save_to(&handle, &dir.path().join("single"));
            publish(&handle, &frame);
            wait_saved(&handle, 1);
            let mut published = 1;
            let mut save = |name: &str| {
                let path = dir.path().join(format!("{case}_{name}"));
                auto_save_to(&handle, &path);
                port.submit_blocking(
                    asyn_rs::request::RequestOp::OctetWrite {
                        data: suffix.as_bytes().to_vec(),
                    },
                    asyn_rs::user::AsynUser::new(p.temp_suffix),
                )
                .unwrap();
                let put = |reason, value| port.write_int32_blocking(reason, 0, value).unwrap();
                put(p.file_write_mode, mode as i32);
                if mode == NDFileMode::Stream {
                    put(p.num_capture, frames);
                    put(p.capture, 1);
                }
                for _ in 0..frames {
                    publish(&handle, &frame);
                    published += 1;
                    wait_saved(&handle, published);
                }
                let message = port
                    .get_string_param_blocking(p.file_write_message, 0, 256)
                    .unwrap();
                (
                    path,
                    port.read_int32_blocking(p.file_write_status, 0).unwrap(),
                    String::from_utf8(message).unwrap(),
                )
            };
            let holds = |path: &Path| -> Vec<u8> {
                H5File::open(path)
                    .unwrap()
                    .dataset("entry/instrument/detector/data")
                    .unwrap()
                    .read_raw()
                    .unwrap()
            };
            let want = vec![7u8; 64 * 64 * frames as usize];

            let (path, status, message) = save("first");
            assert_eq!((status, &*message), (0, ""), "{mode:?} {suffix:?}");
            assert_eq!(holds(&path), want);
            let full = std::fs::metadata(&path).unwrap().len();
            // The file holds its own name, so names of one length make files of
            // one length.
            for (name, bytes, failed, renamed) in [
                ("close", full - 1, "Error closing file, status=3", true),
                (
                    "write",
                    64 * 64,
                    "Error writing file, status=3",
                    suffix.is_empty(),
                ),
            ] {
                let what = format!("{mode:?} {suffix:?} {bytes} of {full}");
                limit(Some(bytes));
                let (path, status, message) = save(name);
                limit(None);
                assert_eq!((status, &*message), (1, failed), "{what}");
                assert_eq!(path.exists(), renamed, "{what}");
                let (path, status, message) = save("after");
                assert_eq!((status, &*message), (0, ""), "{what}");
                assert_eq!(holds(&path), want, "{what}");
            }
        }
    }

    /// A template file that does not load leaves the last good one laying out
    /// the next file (NDFileNexus.cpp:71, :829-847).
    #[test]
    fn a_bad_template_file_keeps_the_last_good_layout() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let good = temp_path("template_good").with_extension("xml");
        std::fs::write(
            &good,
            r#"<NXroot><NXentry name="e"><NXdata name="d"><x type="pArray"/></NXdata></NXentry></NXroot>"#,
        )
        .unwrap();
        let bad = temp_path("template_bad").with_extension("xml");
        std::fs::write(&bad, "<NXroot><unclosed>").unwrap();

        let (handle, _rx, _jh) = running("NEXUS_KEEP_TEMPLATE", NexusFileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let load = |file: &Path| {
            port.submit_blocking(
                asyn_rs::request::RequestOp::OctetWrite {
                    data: file.to_str().unwrap().as_bytes().to_vec(),
                },
                asyn_rs::user::AsynUser::new(reason("TEMPLATE_FILE_NAME")),
            )
            .unwrap();
            assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
            port.read_int32_blocking(reason("TEMPLATE_FILE_VALID"), 0)
                .unwrap()
        };
        assert_eq!(load(&good), 1);
        assert_eq!(load(&bad), 0);

        let path = temp_path("kept_template");
        auto_save_to(&handle, &path);
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        let h5 = H5File::open(&path).unwrap();
        assert_eq!(h5.dataset("e/d/x").unwrap().shape().unwrap(), vec![4]);
        assert!(h5.dataset("entry/instrument/detector/data").is_err());
        for f in [&path, &good, &bad] {
            std::fs::remove_file(f).ok();
        }
    }

    #[test]
    fn test_nxdata_group_contains_image_data() {
        // N2: the built-in NXdata group `/entry/data` must actually contain
        // the image dataset, not be an empty group.
        let path = temp_path("nexus_nxdata");
        let mut writer = NexusWriter::new();

        let mk = |base: u8| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(3), NDDimension::new(2)],
                NDDataType::UInt8,
            );
            if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = base + i as u8;
                }
            }
            arr
        };

        let a0 = mk(0);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(100))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // The NXdata group dataset exists and carries the data.
        let nx = h5
            .dataset("entry/data/data")
            .expect("NXdata group must contain the `data` dataset");
        assert_eq!(nx.shape().unwrap(), vec![2, 2, 3]);
        let nx_vals: Vec<u8> = nx.read_raw().unwrap();
        assert_eq!(nx_vals.len(), 2 * 6);
        assert_eq!(nx_vals[0], 0);
        assert_eq!(nx_vals[6], 100);
        // It mirrors the detector dataset content.
        let det: Vec<u8> = h5
            .dataset("entry/instrument/detector/data")
            .unwrap()
            .read_raw()
            .unwrap();
        assert_eq!(nx_vals, det);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_nx_class_is_true_group_attribute() {
        // NeXus requires NX_class to be an HDF5 group attribute, not a child
        // dataset. rust-hdf5 0.2.15 supports group attributes on every group.
        let path = temp_path("nexus_nxclass");
        let mut writer = NexusWriter::new();
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().enumerate().for_each(|(i, x)| *x = i as u8);
        }
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // Non-root groups carry NX_class as a real group attribute.
        for (group, class) in [
            ("entry", "NXentry"),
            ("entry/instrument", "NXinstrument"),
            ("entry/instrument/detector", "NXdetector"),
            ("entry/data", "NXdata"),
        ] {
            let g = h5.root_group().group(group).expect("group exists");
            let attr = g
                .attr("NX_class")
                .unwrap_or_else(|_| panic!("{} must have NX_class group attribute", group));
            // A fixed-length string as long as the class (napi5.c:524-534).
            assert!(
                matches!(attr.datatype().unwrap(), DatatypeMessage::FixedString { size, .. } if size as usize == class.len()),
                "{group} NX_class type"
            );
            assert_eq!(attr.read_string().unwrap(), class, "{} NX_class", group);
        }
        // No child `NX_class` dataset (the old workaround) anywhere.
        assert!(h5.dataset("entry/NX_class").is_err());

        std::fs::remove_file(&path).ok();
    }

    /// C records no NDArray data type attribute on the data (NDFileNexus.cpp
    /// writes only the template's attributes).
    #[test]
    fn the_data_carries_no_data_type_attribute() {
        let path = temp_path("nexus_no_dtype");
        let mut writer = NexusWriter::new();
        let arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataType::Int16,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        let data_path = format!("{}/{}", writer.data_group_path, writer.data_node_name);
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let names = h5.dataset(&data_path).unwrap().attr_names().unwrap();
        assert!(!names.iter().any(|n| n == "NDArrayDataType"), "{names:?}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn every_data_type_is_stored_as_its_native_type() {
        // N4: every NDArray data type must round-trip, not just u8/u16/f64.
        use ad_core_rs::ndarray::NDDataType::*;
        for dt in [
            Int8, UInt8, Int16, UInt16, Int32, UInt32, Int64, UInt64, Float32, Float64,
        ] {
            let path = temp_path(&format!("nexus_type_{:?}", dt));
            let mut writer = NexusWriter::new();
            let mut arr = NDArray::new(vec![NDDimension::new(2), NDDimension::new(2)], dt);
            // Distinct, type-revealing values: negatives for signed types.
            match arr.data_mut().view_mut() {
                NDDataViewMut::I8(v) => v.copy_from_slice(&[-1, 2, -3, 4]),
                NDDataViewMut::U8(v) => v.copy_from_slice(&[1, 2, 3, 4]),
                NDDataViewMut::I16(v) => v.copy_from_slice(&[-1, 2, -3, 4]),
                NDDataViewMut::U16(v) => v.copy_from_slice(&[1, 2, 3, 4]),
                NDDataViewMut::I32(v) => v.copy_from_slice(&[-1, 2, -3, 4]),
                NDDataViewMut::U32(v) => v.copy_from_slice(&[1, 2, 3, 4]),
                NDDataViewMut::I64(v) => v.copy_from_slice(&[-1, 2, -3, 4]),
                NDDataViewMut::U64(v) => v.copy_from_slice(&[1, 2, 3, 4]),
                NDDataViewMut::F32(v) => v.copy_from_slice(&[-1.5, 2.5, -3.5, 4.5]),
                NDDataViewMut::F64(v) => v.copy_from_slice(&[-1.5, 2.5, -3.5, 4.5]),
            }

            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr.clone())).unwrap();
            let data_path = format!("{}/{}", writer.data_group_path, writer.data_node_name);
            writer.close_file().unwrap();

            let h5 = H5File::open(&path).unwrap();
            let read = crate::test_util::read_native(&h5.dataset(&data_path).unwrap(), None);
            assert_eq!(read.data_type(), dt, "{:?}: type must round-trip", dt);
            assert_eq!(read.len(), 4, "{:?}: element count", dt);
            for i in 0..4 {
                assert_eq!(
                    arr.data().get_as_f64(i),
                    read.get_as_f64(i),
                    "{:?}: element {} must round-trip",
                    dt,
                    i
                );
            }

            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn an_exit_closes_a_stream_file() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("t.nxs");
        let _plugin = crate::test_util::exit_while_streaming(
            "NEXUS_EXIT",
            NexusFileProcessor::new(),
            &file,
            &[],
        );
        let data = H5File::open(&file)
            .unwrap()
            .dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.shape().unwrap(), [3, 4, 4]);
    }
}
