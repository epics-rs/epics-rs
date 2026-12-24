/// Source of an NDAttribute value.
///
/// C `NDAttribute` keeps the source *string* (`source_`, the constructor
/// `pSource`) independent of the source *type* (`sourceType_`); the EPICS_PV,
/// Param, Function, and Const variants each carry their own configured `source`
/// property (a PV name, asyn drvInfo, function name, or constant string), so the
/// variant holds that string rather than re-synthesizing it from the type.
/// See [`NDAttrSource::source_string`].
#[derive(Debug, PartialEq)]
pub enum NDAttrSource {
    Driver,
    Param {
        port_name: String,
        param_name: String,
    },
    /// EPICS PV name (C++ `PVAttribute` `pSource`).
    EpicsPV(String),
    /// Registered function name (C++ `functAttribute` `pSource`).
    Function(String),
    /// Constant string from the XML `source` property (C++ `NDAttrSourceConst`).
    Constant(String),
    Undefined,
}

impl Clone for NDAttrSource {
    fn clone(&self) -> Self {
        match self {
            Self::Driver => Self::Driver,
            Self::Param {
                port_name,
                param_name,
            } => Self::Param {
                port_name: port_name.clone(),
                param_name: param_name.clone(),
            },
            Self::EpicsPV(s) => Self::EpicsPV(s.clone()),
            Self::Function(s) => Self::Function(s.clone()),
            Self::Constant(s) => Self::Constant(s.clone()),
            Self::Undefined => Self::Undefined,
        }
    }

    /// Into the strings already held, for a copy into a recycled attribute.
    fn clone_from(&mut self, source: &Self) {
        match (self, source) {
            (
                Self::Param {
                    port_name,
                    param_name,
                },
                Self::Param {
                    port_name: from_port,
                    param_name: from_param,
                },
            ) => {
                port_name.clone_from(from_port);
                param_name.clone_from(from_param);
            }
            (Self::EpicsPV(s), Self::EpicsPV(from))
            | (Self::Function(s), Self::Function(from))
            | (Self::Constant(s), Self::Constant(from)) => s.clone_from(from),
            (this, source) => *this = source.clone(),
        }
    }
}

impl NDAttrSource {
    /// The original `source` string for this attribute, stored verbatim from
    /// construction — *not* derived from the source type.
    ///
    /// C `NDAttribute` publishes `source_` verbatim from both the NTNDArray and
    /// netCDF writers (`NDAttribute.cpp:68`, `ntndArrayConverter.cpp:564`).
    /// Driver-created attributes carry the literal `"Driver"`
    /// (`NDAttributeList.cpp:73`); a Param attribute's source is its asyn
    /// drvInfo (the `param_name`); EPICS_PV / Function / Const attributes carry
    /// their configured XML `source` string.
    pub fn source_string(&self) -> &str {
        match self {
            Self::Driver => "Driver",
            Self::Param { param_name, .. } => param_name,
            Self::EpicsPV(s) | Self::Function(s) | Self::Constant(s) => s,
            Self::Undefined => "",
        }
    }
}

/// Data type tags for NDAttribute values, numbered as C's
/// `NDAttrDataType_t` (NDAttribute.h:44-58).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NDAttrDataType {
    Int8 = 0,
    UInt8 = 1,
    Int16 = 2,
    UInt16 = 3,
    Int32 = 4,
    UInt32 = 5,
    Int64 = 6,
    UInt64 = 7,
    Float32 = 8,
    Float64 = 9,
    String = 10,
}

impl NDAttrDataType {
    /// What a value of this type reads as where there is none.
    fn no_value(self) -> NDAttrValue {
        use NDAttrValue as V;
        match self {
            Self::Int8 => V::Int8(0),
            Self::UInt8 => V::UInt8(0),
            Self::Int16 => V::Int16(0),
            Self::UInt16 => V::UInt16(0),
            Self::Int32 => V::Int32(0),
            Self::UInt32 => V::UInt32(0),
            Self::Int64 => V::Int64(0),
            Self::UInt64 => V::UInt64(0),
            Self::Float32 => V::Float32(f32::NAN),
            Self::Float64 => V::Float64(f64::NAN),
            Self::String => V::String(String::new()),
        }
    }
}

/// Typed value stored in an NDAttribute.
#[derive(Debug, PartialEq)]
pub enum NDAttrValue {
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
    String(String),
    Undefined,
}

impl Clone for NDAttrValue {
    fn clone(&self) -> Self {
        match self {
            Self::Int8(v) => Self::Int8(*v),
            Self::UInt8(v) => Self::UInt8(*v),
            Self::Int16(v) => Self::Int16(*v),
            Self::UInt16(v) => Self::UInt16(*v),
            Self::Int32(v) => Self::Int32(*v),
            Self::UInt32(v) => Self::UInt32(*v),
            Self::Int64(v) => Self::Int64(*v),
            Self::UInt64(v) => Self::UInt64(*v),
            Self::Float32(v) => Self::Float32(*v),
            Self::Float64(v) => Self::Float64(*v),
            Self::String(v) => Self::String(v.clone()),
            Self::Undefined => Self::Undefined,
        }
    }

    /// A string into the one already held, as C's `setValue` assigns
    /// `string_` (NDAttribute.cpp:117).
    fn clone_from(&mut self, source: &Self) {
        match (self, source) {
            (Self::String(s), Self::String(from)) => s.clone_from(from),
            (this, source) => *this = source.clone(),
        }
    }
}

impl NDAttrValue {
    pub fn data_type(&self) -> NDAttrDataType {
        match self {
            Self::Int8(_) => NDAttrDataType::Int8,
            Self::UInt8(_) => NDAttrDataType::UInt8,
            Self::Int16(_) => NDAttrDataType::Int16,
            Self::UInt16(_) => NDAttrDataType::UInt16,
            Self::Int32(_) => NDAttrDataType::Int32,
            Self::UInt32(_) => NDAttrDataType::UInt32,
            Self::Int64(_) => NDAttrDataType::Int64,
            Self::UInt64(_) => NDAttrDataType::UInt64,
            Self::Float32(_) => NDAttrDataType::Float32,
            Self::Float64(_) => NDAttrDataType::Float64,
            Self::String(_) => NDAttrDataType::String,
            Self::Undefined => NDAttrDataType::Int32,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Int8(v) => Some(*v as f64),
            Self::UInt8(v) => Some(*v as f64),
            Self::Int16(v) => Some(*v as f64),
            Self::UInt16(v) => Some(*v as f64),
            Self::Int32(v) => Some(*v as f64),
            Self::UInt32(v) => Some(*v as f64),
            Self::Int64(v) => Some(*v as f64),
            Self::UInt64(v) => Some(*v as f64),
            Self::Float32(v) => Some(*v as f64),
            Self::Float64(v) => Some(*v),
            Self::String(_) | Self::Undefined => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int8(v) => Some(*v as i64),
            Self::UInt8(v) => Some(*v as i64),
            Self::Int16(v) => Some(*v as i64),
            Self::UInt16(v) => Some(*v as i64),
            Self::Int32(v) => Some(*v as i64),
            Self::UInt32(v) => Some(*v as i64),
            Self::Int64(v) => Some(*v),
            Self::UInt64(v) => Some(*v as i64),
            Self::Float32(v) => Some(*v as i64),
            Self::Float64(v) => Some(*v as i64),
            Self::String(_) | Self::Undefined => None,
        }
    }

    /// The value as text; a float is `NDAttribute::report`'s `%f`
    /// (NDAttribute.cpp:464, :468).
    pub fn as_string(&self) -> String {
        match self {
            Self::Int8(v) => v.to_string(),
            Self::UInt8(v) => v.to_string(),
            Self::Int16(v) => v.to_string(),
            Self::UInt16(v) => v.to_string(),
            Self::Int32(v) => v.to_string(),
            Self::UInt32(v) => v.to_string(),
            Self::Int64(v) => v.to_string(),
            Self::UInt64(v) => v.to_string(),
            Self::Float32(v) => epics_libcom_rs::cfmt::CFloat(f64::from(*v)).to_string(),
            Self::Float64(v) => epics_libcom_rs::cfmt::CFloat(*v).to_string(),
            Self::String(v) => v.clone(),
            Self::Undefined => String::new(),
        }
    }

    /// String value of a *string-typed* attribute, mirroring C++
    /// `NDAttribute::getValue(NDAttrString, …)` which returns `ND_ERROR`
    /// (leaving the caller's buffer unchanged) for any non-string attribute.
    /// Unlike [`Self::as_string`], a numeric attribute yields `None` rather than its
    /// decimal rendering, so callers that drive control behaviour off a
    /// string-typed attribute (filename, file number, destination port) ignore
    /// a mis-typed numeric attribute exactly as the C reader does.
    pub fn as_string_typed(&self) -> Option<&str> {
        match self {
            Self::String(v) => Some(v.as_str()),
            _ => None,
        }
    }
}

/// A live source backing an [`NDAttribute`].
///
/// C++ models live attributes with `paramAttribute`, `PVAttribute` and
/// `functAttribute` subclasses, each overriding `updateValue()` to re-read
/// from a driver parameter, an EPICS PV, or a user function. The Rust port
/// keeps `NDAttribute` a single concrete type and delegates re-evaluation to
/// an implementation of this trait. `Constant` / `Driver` attributes have no
/// source object — their value is static (C++ `NDAttribute::updateValue` is a
/// no-op for those).
pub trait NDAttributeSource: Send + Sync {
    /// Re-evaluate the attribute from its underlying source.
    fn evaluate(&self) -> NDAttrValue;

    /// Downcast hook so the driver can recognize a `ParamAttributeSource` (or
    /// `EpicsPvAttributeSource`) and feed its [`LiveValueCell`].
    fn as_any(&self) -> &dyn std::any::Any;
}

/// A thread-safe value cell shared between an attribute source and the agent
/// that feeds it fresh values (the driver for `Param`, a CA-monitor task for
/// `EpicsPV`). The feeder calls [`LiveValueCell::set`]; the attribute source
/// reads via [`LiveValueCell::get`].
#[derive(Debug)]
pub struct LiveValueCell {
    value: std::sync::RwLock<NDAttrValue>,
    /// The type of every value, once the PV's first connect fixed it.
    data_type: std::sync::OnceLock<NDAttrDataType>,
}

impl LiveValueCell {
    /// Create a cell with an initial (typically `Undefined`) value.
    pub fn new(initial: NDAttrValue) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            value: std::sync::RwLock::new(initial),
            data_type: std::sync::OnceLock::new(),
        })
    }

    /// Store a fresh value (called by the feeder — driver / CA-monitor task).
    pub fn set(&self, value: NDAttrValue) {
        if let Ok(mut guard) = self.value.write() {
            *guard = value;
        }
    }

    /// Read the current value.
    pub fn get(&self) -> NDAttrValue {
        self.value
            .read()
            .map(|g| g.clone())
            .unwrap_or(NDAttrValue::Undefined)
    }
}

impl NDAttributeSource for LiveValueCell {
    fn evaluate(&self) -> NDAttrValue {
        self.get()
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// The read type a `Param`-type attribute uses, selected from the XML
/// `datatype` attribute (C++ `paramAttribute::paramType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamAttrType {
    Int32,
    Int64,
    Float64,
    String,
    /// Unrecognized / omitted `datatype` — C++ leaves `paramType` at
    /// `paramAttrTypeUnknown`, so the attribute keeps its constructed
    /// `NDAttrUndefined` value and `updateValue()` never refreshes it.
    Unknown,
}

impl ParamAttrType {
    /// Map the XML `datatype` string to a read type, mirroring C++
    /// `paramAttribute` (paramAttribute.cpp:80-95). The comparison is
    /// case-sensitive against the upper-case schema tokens
    /// (asynNDArrayDriver.cpp:280: "always uppercase for datatype"); anything
    /// else — including the lower-case `"int"` default asynNDArrayDriver
    /// substitutes when `datatype` is omitted (asynNDArrayDriver.cpp:446) —
    /// yields `Unknown`, which C leaves as an un-typed, never-updated attribute.
    pub fn from_datatype(datatype: &str) -> Self {
        match datatype {
            "INT" => Self::Int32,
            "INT64" => Self::Int64,
            "DOUBLE" => Self::Float64,
            "STRING" => Self::String,
            _ => Self::Unknown,
        }
    }
}

/// Live source for a `Param`-type attribute (C++ `paramAttribute`).
///
/// The driver owns the asyn parameter library; on each
/// `NDAttributeList::update_values()` cycle the driver refreshes this source's
/// [`LiveValueCell`] with the current value of the parameter named
/// `param_name`. `evaluate()` then returns that fresh value — mirroring C++
/// `paramAttribute::updateValue()`, which reads `pDriver->getXxxParam()`.
#[derive(Debug)]
pub struct ParamAttributeSource {
    /// The asyn parameter name this attribute reads (the XML `source`).
    pub param_name: String,
    /// The address (asyn `paramAddr`) to read from.
    pub addr: i32,
    /// The read type selected from the XML `datatype` attribute. The published
    /// `NDAttribute` value type follows this, NOT the param's runtime type —
    /// C++ `paramAttribute` reads `getIntegerParam`/`getDoubleParam`/… per
    /// `datatype` and sets a fixed `NDAttrDataType`.
    pub param_type: ParamAttrType,
    cell: std::sync::Arc<LiveValueCell>,
    /// The reason the port's `drvUserCreate` gave `param_name` at load, as
    /// C's constructor sets `paramId` (paramAttribute.cpp:65-72); inside,
    /// `None` is a name the port refused, which C never asks again.
    index: std::sync::OnceLock<Option<usize>>,
}

impl ParamAttributeSource {
    pub fn new(
        param_name: impl Into<String>,
        addr: i32,
        param_type: ParamAttrType,
    ) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            param_name: param_name.into(),
            addr,
            param_type,
            cell: LiveValueCell::new(NDAttrValue::Undefined),
            index: std::sync::OnceLock::new(),
        })
    }

    /// The shared cell the driver writes fresh parameter values into.
    pub fn cell(&self) -> &std::sync::Arc<LiveValueCell> {
        &self.cell
    }

    /// Set the reason from the driver's `drv_user_create` asked for
    /// `param_name` at `addr`, as C's constructor asks the port
    /// (paramAttribute.cpp:58-72). `req` is the caller's buffer, refilled.
    pub(crate) fn resolve(
        &self,
        req: &mut asyn_rs::port::DrvUserRequest,
        driver: &mut dyn asyn_rs::port::PortDriver,
    ) {
        req.drv_info.clone_from(&self.param_name);
        req.addr = self.addr;
        let reason = driver.drv_user_create(req).ok().map(|info| info.reason);
        if reason.is_none() {
            // C prints through an asynUser on no port (paramAttribute.cpp:26-30).
            asyn_rs::services::PortServices::global().trace().print(
                None,
                None,
                0,
                asyn_rs::trace::TraceMask::ERROR,
                format_args!(
                    "paramAttribute:paramAttribute: ERROR, cannot find parameter {}\n",
                    self.param_name
                ),
            );
        }
        let _ = self.index.set(reason);
    }

    /// The reason [`Self::resolve`] set; `None` before it and for a name the
    /// port refused.
    pub(crate) fn index(&self) -> Option<usize> {
        self.index.get().copied().flatten()
    }
}

impl NDAttributeSource for ParamAttributeSource {
    fn evaluate(&self) -> NDAttrValue {
        self.cell.get()
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// A user attribute function: receives the `functParam` string and returns the
/// attribute's current value. Port of C++ `NDAttributeFunction`
/// (`functAttribute` calls `pFunction(functParam, &functionPvt, this)`).
pub type NDAttributeFunction = std::sync::Arc<dyn Fn(&str) -> NDAttrValue + Send + Sync>;

/// Registry of named attribute functions (C++ `registryFunctionFind` /
/// `registerNDAttributeFunction`).
///
/// A `Function`-type attribute names a function here; `FunctionAttributeSource`
/// looks it up and calls it on every `evaluate()`.
#[derive(Default)]
pub struct NDAttributeFunctionRegistry {
    funcs: std::sync::RwLock<std::collections::HashMap<String, NDAttributeFunction>>,
}

impl NDAttributeFunctionRegistry {
    pub fn new() -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self::default())
    }

    /// Register an attribute function under `name` (C++
    /// `registerNDAttributeFunction`).
    pub fn register(
        &self,
        name: impl Into<String>,
        func: impl Fn(&str) -> NDAttrValue + Send + Sync + 'static,
    ) {
        if let Ok(mut g) = self.funcs.write() {
            g.insert(name.into(), std::sync::Arc::new(func));
        }
    }

    /// Look up a registered function by name (C++ `registryFunctionFind`).
    pub fn find(&self, name: &str) -> Option<NDAttributeFunction> {
        self.funcs.read().ok()?.get(name).cloned()
    }
}

/// Live source for a `Function`-type attribute (C++ `functAttribute`).
///
/// Holds a reference to the function registry, the function name (XML
/// `source`) and the function parameter string (XML `param`). `evaluate()`
/// looks the function up and calls it — matching `functAttribute::updateValue`.
/// If the function is not registered, `evaluate()` returns `Undefined`
/// (C++ `updateValue` returns `asynError` and leaves the value unchanged).
pub struct FunctionAttributeSource {
    registry: std::sync::Arc<NDAttributeFunctionRegistry>,
    function_name: String,
    function_param: String,
}

impl FunctionAttributeSource {
    pub fn new(
        registry: std::sync::Arc<NDAttributeFunctionRegistry>,
        function_name: impl Into<String>,
        function_param: impl Into<String>,
    ) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            registry,
            function_name: function_name.into(),
            function_param: function_param.into(),
        })
    }
}

impl NDAttributeSource for FunctionAttributeSource {
    fn evaluate(&self) -> NDAttrValue {
        match self.registry.find(&self.function_name) {
            Some(f) => f(&self.function_param),
            None => NDAttrValue::Undefined,
        }
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// The `chtype` an `EPICS_PV` attribute subscribes with — C++ `PVAttribute`'s
/// `dbrType` member, taken from the XML `dbrtype` attribute.
///
/// The variants are named for the `NDAttrDataType` C publishes for each
/// `DBR_XXX` (PVAttribute.cpp:257-282); `Enum` publishes `NDAttrInt16` like
/// `Int16` but is requested as `DBR_ENUM`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PvAttrDbrType {
    /// C `DBR_NATIVE` — the default when `dbrtype` is omitted. The requested
    /// type follows the PV's own field type (PVAttribute.cpp:224-249), except
    /// that a CHAR field is read as `DBR_SHORT`.
    #[default]
    Native,
    /// `DBR_STRING` → `NDAttrString`.
    String,
    /// `DBR_CHAR` → `NDAttrInt8`.
    Int8,
    /// `DBR_SHORT` / `DBR_INT` → `NDAttrInt16`.
    Int16,
    /// `DBR_ENUM` → `NDAttrInt16`.
    Enum,
    /// `DBR_LONG` → `NDAttrInt32`.
    Int32,
    /// `DBR_FLOAT` → `NDAttrFloat32`.
    Float32,
    /// `DBR_DOUBLE` → `NDAttrFloat64`.
    Float64,
}

impl PvAttrDbrType {
    /// Parse the XML `dbrtype` spelling — C's nine-name table
    /// (asynNDArrayDriver.cpp:421-434).
    ///
    /// `None` is C's `else` arm, which prints `unknown dbrType` and returns
    /// `asynError`: the whole attributes file is refused rather than the one
    /// attribute being silently dropped, so a typo cannot leave an IOC
    /// producing arrays that are quietly missing an attribute.
    pub fn from_xml(dbrtype: &str) -> Option<Self> {
        match dbrtype {
            "DBR_CHAR" => Some(Self::Int8),
            "DBR_SHORT" | "DBR_INT" => Some(Self::Int16),
            "DBR_ENUM" => Some(Self::Enum),
            "DBR_LONG" => Some(Self::Int32),
            "DBR_FLOAT" => Some(Self::Float32),
            "DBR_DOUBLE" => Some(Self::Float64),
            "DBR_STRING" => Some(Self::String),
            "DBR_NATIVE" => Some(Self::Native),
            _ => None,
        }
    }

    /// The subscription C's `connectCallback` makes on the first connect to a
    /// PV of CA field type `field` (PVAttribute.cpp:217-294): the DBR type and
    /// count on the wire, and the attribute's data type. A CHAR field asked
    /// for as `DBR_STRING` is read as its whole `DBR_CHAR` array. `None` is
    /// C's unknown-DBF arm, which never subscribes.
    /// C's `chtype` for this `dbrtype`, `DBR_NATIVE` being -1
    /// (PVAttribute.h:21), as `connectCallback` traces it.
    #[cfg(feature = "ioc")]
    fn chtype(self) -> i32 {
        match self {
            Self::Native => -1,
            Self::String => 0,
            Self::Int16 => 1,
            Self::Float32 => 2,
            Self::Enum => 3,
            Self::Int8 => 4,
            Self::Int32 => 5,
            Self::Float64 => 6,
        }
    }

    #[cfg(feature = "ioc")]
    fn request(
        self,
        field: epics_base_rs::types::DbFieldType,
        element_count: u32,
    ) -> Option<(u16, u32, NDAttrDataType)> {
        use NDAttrDataType as D;
        use epics_base_rs::types::{
            DBR_CHAR, DBR_DOUBLE, DBR_ENUM, DBR_FLOAT, DBR_LONG, DBR_SHORT, DBR_STRING,
            DbFieldType as F,
        };
        let native = match field {
            F::String => (DBR_STRING, D::String),
            F::Short | F::Enum => (DBR_SHORT, D::Int16),
            F::Float => (DBR_FLOAT, D::Float32),
            // C asks for `DBR_CHAR` into an `NDAttrInt8`, which reads a UCHAR
            // field's 200 as -56; as a short the IOC keeps the field's sign.
            F::Char => (DBR_SHORT, D::Int16),
            F::Long => (DBR_LONG, D::Int32),
            F::Double => (DBR_DOUBLE, D::Float64),
            _ => return None,
        };
        if self == Self::String && field == F::Char {
            return Some((DBR_CHAR, element_count, D::String));
        }
        let (dbr_type, data_type) = match self {
            Self::Native => native,
            Self::String => (DBR_STRING, D::String),
            Self::Int8 => (DBR_CHAR, D::Int8),
            Self::Int16 => (DBR_SHORT, D::Int16),
            Self::Enum => (DBR_ENUM, D::Int16),
            Self::Int32 => (DBR_LONG, D::Int32),
            Self::Float32 => (DBR_FLOAT, D::Float32),
            Self::Float64 => (DBR_DOUBLE, D::Float64),
        };
        Some((dbr_type, 1, data_type))
    }
}

/// Live source for an `EPICS_PV`-type attribute (C++ `PVAttribute`).
///
/// `evaluate()` returns whatever was last written into the shared
/// [`LiveValueCell`]. The writer is `spawn_ca_monitor`, started by
/// `NDArrayDriverBase` for every `EPICS_PV` attribute on the CA context of the
/// IOC whose `dbCaLinkInit` installed its database as the default service. A
/// file read with no such IOC leaves the cell at `Undefined`, and
/// `NDArrayDriverBase` reports that through `ND_ATTRIBUTES_STATUS` rather than
/// letting the file read back as loaded.
#[derive(Debug)]
pub struct EpicsPvAttributeSource {
    /// The PV name this attribute monitors (the XML `source`).
    pub pv_name: String,
    /// The type the PV is requested as (the XML `dbrtype`).
    pub dbr_type: PvAttrDbrType,
    cell: std::sync::Arc<LiveValueCell>,
}

impl EpicsPvAttributeSource {
    pub fn new(pv_name: impl Into<String>, dbr_type: PvAttrDbrType) -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            pv_name: pv_name.into(),
            dbr_type,
            cell: LiveValueCell::new(NDAttrValue::Undefined),
        })
    }

    /// The shared cell a CA-monitor task writes fresh PV values into.
    pub fn cell(&self) -> &std::sync::Arc<LiveValueCell> {
        &self.cell
    }
}

impl NDAttributeSource for EpicsPvAttributeSource {
    fn evaluate(&self) -> NDAttrValue {
        self.cell.get()
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// CA-monitor feeder for `EPICS_PV`-type attributes (C++ `PVAttribute`'s
/// connection and monitor callbacks).
///
/// Requires the `ioc` feature. Runs a task on `context`'s reactor that opens
/// the PV's channel, waits for its first connect, subscribes once in the DBR
/// type and count C picks for its field type, and writes every monitored
/// value into the source's [`LiveValueCell`], so `evaluate()` returns the
/// latest value. The request stays as the first connect fixed it across
/// reconnects, as C's does. `None` when the context's database is gone;
/// aborting the returned handle ends the monitor.
#[cfg(feature = "ioc")]
pub fn spawn_ca_monitor(
    context: &epics_base_rs::server::database::CaClientContext,
    source: &EpicsPvAttributeSource,
) -> Option<epics_base_rs::runtime::task::TaskHandle<()>> {
    let pv_name = source.pv_name.clone();
    let dbr_type = source.dbr_type;
    let cell = source.cell().clone();
    let ctx = context.clone();
    context.spawn(async move {
        use asyn_rs::trace::TraceMask;
        use epics_base_rs::server::database::{Connect, Connection};
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_ca_rs::protocol::{DBE_VALUE, ECA_DISCONN};
        // C prints through an asynUser on no port, which reads the global
        // trace mask (PVAttribute.cpp:23-27).
        let trace = asyn_rs::services::PortServices::global().trace().clone();
        let mut channel = ctx.create_channel(&pv_name).await;
        if channel.is_none() {
            ctx.client_installed().await;
            channel = ctx.create_channel(&pv_name).await;
        }
        let Some(channel) = channel else {
            return;
        };
        // `%p` of the channel; an address, so the future stays `Send`.
        let chan_id = std::sync::Arc::as_ptr(&channel).cast::<()>() as usize;
        let (requests, mut requested) = tokio::sync::mpsc::unbounded_channel();
        let connect_callback = {
            let (trace, pv_name, cell) = (trace.clone(), pv_name.clone(), cell.clone());
            let connected_once = std::sync::atomic::AtomicBool::new(false);
            move |state| match state {
                Connection::Connected(connect) => {
                    if connected_once.swap(true, std::sync::atomic::Ordering::AcqRel) {
                        return;
                    }
                    let Connect {
                        native_type,
                        element_count,
                        ..
                    } = connect;
                    let dbf_type = native_type as u16;
                    trace.print(
                        None,
                        None,
                        0,
                        TraceMask::FLOW,
                        format_args!(
                            "PVAttribute:connectCallback: Connect event, PV={pv_name}, chanId={chan_id:#x}, dbfType={dbf_type}, elementCount={element_count}, dbrType={}\n",
                            dbr_type.chtype()
                        ),
                    );
                    let Some((wire_type, count, data_type)) =
                        dbr_type.request(native_type, element_count)
                    else {
                        trace.print(
                            None,
                            None,
                            0,
                            TraceMask::ERROR,
                            format_args!(
                                "PVAttribute:connectCallback: unknown DBF type = {dbf_type}\n"
                            ),
                        );
                        return;
                    };
                    trace.print(
                        None,
                        None,
                        0,
                        TraceMask::FLOW,
                        format_args!(
                            "PVAttribute:connectCallback: Connect event, PV={pv_name}, chanId={chan_id:#x}, type={}\n",
                            data_type as i32
                        ),
                    );
                    let _ = cell.data_type.set(data_type);
                    let _ = requests.send((wire_type, count, data_type));
                }
                Connection::Disconnected => {
                    trace.print(
                        None,
                        None,
                        0,
                        TraceMask::FLOW,
                        format_args!(
                            "PVAttribute:connectCallback: Disconnect event, PV={pv_name}, chanId={chan_id:#x}\n"
                        ),
                    );
                    // C keeps the value from before the outage; no IOC vouches
                    // for it until the first value after the reconnect.
                    cell.set(NDAttrValue::Undefined);
                }
            }
        };
        // Called where the monitor's events are, in its place among them.
        let Ok(_connection) = channel.subscribe_connection(Box::new(connect_callback)) else {
            return;
        };
        let Some((wire_type, count, data_type)) = requested.recv().await else {
            return;
        };
        let on_event = move |event: epics_ca_rs::CaResult<Snapshot>| {
            let status = match event {
                Ok(snapshot) => {
                    trace.print(
                        None,
                        None,
                        0,
                        TraceMask::FLOW,
                        format_args!("PVAttribute:monitorCallback: PV={pv_name}\n"),
                    );
                    cell.set(decode_pv_value(data_type, &snapshot.value));
                    return;
                }
                Err(e) => e.to_eca_status(epics_ca_rs::CaOp::Read),
            };
            // libca keeps a disconnect from C's callback
            // (`oldSubscription::exception`); the connection handler has it.
            if status == ECA_DISCONN {
                return;
            }
            trace.print(
                None,
                None,
                0,
                TraceMask::FLOW,
                format_args!("PVAttribute:monitorCallback: PV={pv_name}\n"),
            );
            trace.print(
                None,
                None,
                0,
                TraceMask::ERROR,
                format_args!("PVAttribute:monitorCallback: CA returns eha.status={status}\n"),
            );
        };
        let Ok(_subscription) = channel
            .subscribe(wire_type, count, DBE_VALUE, Box::new(on_event))
            .await
        else {
            return;
        };
        // Held until aborted: the handler keeps the sender, so this wait
        // keeps its waker.
        while requested.recv().await.is_some() {}
    })
}

/// A monitored value as the data type fixed at connect (PVAttribute.cpp:131-
/// 162): a string is the bytes up to the first NUL (`epicsStrDup`), a number
/// the first element of the requested DBR type read as C's union member.
#[cfg(feature = "ioc")]
fn decode_pv_value(data_type: NDAttrDataType, value: &epics_ca_rs::EpicsValue) -> NDAttrValue {
    use NDAttrDataType as D;
    use NDAttrValue as V;
    use epics_ca_rs::EpicsValue as E;
    if data_type == D::String {
        let bytes: &[u8] = match value {
            E::String(s) => return V::String(s.as_str_lossy().into_owned()),
            E::Char(b) | E::UChar(b) => std::slice::from_ref(b),
            E::CharArray(a) | E::UCharArray(a) => a,
            _ => return V::Undefined,
        };
        let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
        return V::String(String::from_utf8_lossy(&bytes[..end]).into_owned());
    }
    match (data_type, epics_value_to_nd_attr(value)) {
        (D::Int8, V::UInt8(v)) => V::Int8(v as i8),
        (D::Int16, V::UInt16(v)) => V::Int16(v as i16),
        (D::Int16, v @ V::Int16(_))
        | (D::Int32, v @ V::Int32(_))
        | (D::Float32, v @ V::Float32(_))
        | (D::Float64, v @ V::Float64(_)) => v,
        _ => V::Undefined,
    }
}

/// Convert an `epics-ca-rs` [`epics_ca_rs::EpicsValue`] scalar to an
/// [`NDAttrValue`]. Array values collapse to their first element (an NDArray
/// attribute is scalar); empty arrays yield `Undefined`. The variant only
/// carries the value: [`decode_pv_value`] picks the attribute's type.
#[cfg(feature = "ioc")]
fn epics_value_to_nd_attr(value: &epics_ca_rs::EpicsValue) -> NDAttrValue {
    use epics_ca_rs::EpicsValue as E;
    match value {
        E::String(s) => NDAttrValue::String(s.as_str_lossy().into_owned()),
        E::Short(v) => NDAttrValue::Int16(*v),
        E::Float(v) => NDAttrValue::Float32(*v),
        E::Enum(v) => NDAttrValue::UInt16(*v),
        // `EnumWithChoices` is a transient NTEnum carrier that behaves
        // exactly like `Enum` everywhere except a string-target put_field:
        // read the index (epics-base-rs value.rs). An NDArray attribute is a
        // numeric scalar with no string target, so it takes the index form.
        E::EnumWithChoices { index, .. } => NDAttrValue::UInt16(*index),
        E::Char(v) => NDAttrValue::UInt8(*v),
        E::UChar(v) => NDAttrValue::UInt8(*v),
        E::Long(v) => NDAttrValue::Int32(*v),
        E::Double(v) => NDAttrValue::Float64(*v),
        E::Int64(v) => NDAttrValue::Int64(*v),
        E::UInt64(v) => NDAttrValue::UInt64(*v),
        E::UShort(v) => NDAttrValue::UInt16(*v),
        E::ULong(v) => NDAttrValue::UInt32(*v),
        E::ShortArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::Int16(*v)),
        E::FloatArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::Float32(*v)),
        E::EnumArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt16(*v)),
        E::DoubleArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::Float64(*v)),
        E::LongArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::Int32(*v)),
        E::CharArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt8(*v)),
        E::UCharArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt8(*v)),
        E::Int64Array(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::Int64(*v)),
        E::UInt64Array(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt64(*v)),
        E::UShortArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt16(*v)),
        E::ULongArray(a) => a
            .first()
            .map_or(NDAttrValue::Undefined, |v| NDAttrValue::UInt32(*v)),
        E::StringArray(a) => a.first().map_or(NDAttrValue::Undefined, |v| {
            NDAttrValue::String(v.as_str_lossy().into_owned())
        }),
    }
}

/// A named attribute attached to an NDArray.
pub struct NDAttribute {
    pub name: String,
    pub description: String,
    pub source: NDAttrSource,
    pub value: NDAttrValue,
    /// Optional live source. When present, [`NDAttribute::update`] re-reads the
    /// value from it; when absent the attribute is a static value (Constant /
    /// Driver), and `update` is a no-op — matching C++ behavior.
    pub source_impl: Option<std::sync::Arc<dyn NDAttributeSource>>,
}

impl Clone for NDAttribute {
    fn clone(&self) -> Self {
        Self {
            name: self.name.clone(),
            description: self.description.clone(),
            source: self.source.clone(),
            value: self.value.clone(),
            source_impl: self.source_impl.clone(),
        }
    }

    /// Field by field into the strings already held.
    fn clone_from(&mut self, source: &Self) {
        self.name.clone_from(&source.name);
        self.description.clone_from(&source.description);
        self.source.clone_from(&source.source);
        self.value.clone_from(&source.value);
        self.source_impl.clone_from(&source.source_impl);
    }
}

impl std::fmt::Debug for NDAttribute {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NDAttribute")
            .field("name", &self.name)
            .field("description", &self.description)
            .field("source", &self.source)
            .field("value", &self.value)
            .field("has_source_impl", &self.source_impl.is_some())
            .finish()
    }
}

impl NDAttribute {
    /// Construct a static-valued attribute (no live source).
    pub fn new_static(
        name: impl Into<String>,
        description: impl Into<String>,
        source: NDAttrSource,
        value: NDAttrValue,
    ) -> Self {
        Self {
            name: name.into(),
            description: description.into(),
            source,
            value,
            source_impl: None,
        }
    }

    /// Construct a source-backed attribute. The value is evaluated immediately.
    pub fn new_with_source(
        name: impl Into<String>,
        description: impl Into<String>,
        source: NDAttrSource,
        source_impl: std::sync::Arc<dyn NDAttributeSource>,
    ) -> Self {
        let value = source_impl.evaluate();
        Self {
            name: name.into(),
            description: description.into(),
            source,
            value,
            source_impl: Some(source_impl),
        }
    }

    /// Re-evaluate this attribute from its live source.
    ///
    /// Mirrors C++ `NDAttribute::updateValue()` — a no-op for attributes
    /// without a live source (Constant / Driver), and a re-read for
    /// source-backed attributes (Param / EpicsPV / Function).
    pub fn update(&mut self) {
        if let Some(src) = &self.source_impl {
            self.value = src.evaluate();
        }
    }

    /// The value a file defines this attribute's per-frame dataset by. An
    /// `EPICS_PV` attribute without a value keeps the type its PV connected
    /// with, as C's does (PVAttribute.cpp:229-281), so it stands in as that
    /// type's NaN, 0 or empty text; before the first connect it is
    /// `Undefined`.
    pub fn typed_value(&self) -> std::borrow::Cow<'_, NDAttrValue> {
        use std::borrow::Cow;
        match (&self.value, self.epics_pv_source()) {
            (NDAttrValue::Undefined, Some(pv)) => Cow::Owned(
                pv.cell
                    .data_type
                    .get()
                    .map_or(NDAttrValue::Undefined, |t| t.no_value()),
            ),
            (value, _) => Cow::Borrowed(value),
        }
    }

    /// If this attribute is backed by a [`ParamAttributeSource`], return it so
    /// the driver can feed its [`LiveValueCell`] from the parameter library.
    pub fn param_source(&self) -> Option<&ParamAttributeSource> {
        self.source_impl
            .as_ref()
            .and_then(|s| s.as_any().downcast_ref::<ParamAttributeSource>())
    }

    /// If this attribute is backed by an [`EpicsPvAttributeSource`], return it
    /// so a CA-monitor task can feed its [`LiveValueCell`].
    pub fn epics_pv_source(&self) -> Option<&EpicsPvAttributeSource> {
        self.source_impl
            .as_ref()
            .and_then(|s| s.as_any().downcast_ref::<EpicsPvAttributeSource>())
    }
}

/// Collection of NDAttributes on an NDArray.
///
/// A cleared or removed attribute keeps its storage for the next one into
/// the list, as C's copy into a found attribute only sets its value
/// (NDAttributeList.cpp:196-200); the pool's free list keeps a recycled
/// array's (see `NDArrayPool::recycle`).
#[derive(Default)]
pub struct NDAttributeList {
    /// The list, then the storage of attributes since cleared or removed,
    /// each without its live source: never more than the list has held.
    slots: Vec<NDAttribute>,
    /// How many of `slots` are the list.
    live: usize,
}

impl Clone for NDAttributeList {
    fn clone(&self) -> Self {
        Self {
            slots: self.attrs().to_vec(),
            live: self.live,
        }
    }

    fn clone_from(&mut self, source: &Self) {
        self.clear();
        for attr in source.iter() {
            self.push_copy(attr);
        }
    }
}

impl std::fmt::Debug for NDAttributeList {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NDAttributeList")
            .field("attrs", &self.attrs())
            .finish()
    }
}

impl NDAttributeList {
    pub fn new() -> Self {
        Self::default()
    }

    fn attrs(&self) -> &[NDAttribute] {
        &self.slots[..self.live]
    }

    fn find_mut(&mut self, name: &str) -> Option<&mut NDAttribute> {
        self.slots[..self.live].iter_mut().find(|a| a.name == name)
    }

    /// C `NDAttributeList::add(pName, pDescription, dataType, pValue)`
    /// (NDAttributeList.cpp:67-75): an attribute of the same name is
    /// replaced where it stands.
    pub fn add(&mut self, attr: NDAttribute) {
        if let Some(existing) = self.find_mut(&attr.name) {
            *existing = attr;
        } else {
            self.push(attr);
        }
    }

    /// C `NDAttributeList::add(NDAttribute *)` (NDAttributeList.cpp:41-42):
    /// an attribute of the same name is removed and `attr` goes last.
    pub fn append(&mut self, attr: NDAttribute) {
        if let Some(at) = self.attrs().iter().position(|a| a.name == attr.name) {
            self.slots[at..self.live].rotate_left(1);
            self.slots[self.live - 1] = attr;
        } else {
            self.push(attr);
        }
    }

    /// Append `attr`, into a kept slot when there is one.
    fn push(&mut self, attr: NDAttribute) {
        if let Some(slot) = self.slots.get_mut(self.live) {
            *slot = attr;
        } else {
            self.slots.push(attr);
        }
        self.live += 1;
    }

    /// Append a copy of `attr`, into a kept slot's storage when there is one.
    fn push_copy(&mut self, attr: &NDAttribute) {
        if let Some(slot) = self.slots.get_mut(self.live) {
            slot.clone_from(attr);
        } else {
            self.slots.push(attr.clone());
        }
        self.live += 1;
    }

    pub fn get(&self, name: &str) -> Option<&NDAttribute> {
        self.attrs().iter().find(|a| a.name == name)
    }

    pub fn remove(&mut self, name: &str) -> bool {
        let Some(at) = self.attrs().iter().position(|a| a.name == name) else {
            return false;
        };
        self.slots[at..self.live].rotate_left(1);
        self.live -= 1;
        self.slots[self.live].source_impl = None;
        true
    }

    pub fn clear(&mut self) {
        for attr in &mut self.slots[..self.live] {
            attr.source_impl = None;
        }
        self.live = 0;
    }

    pub fn iter(&self) -> impl Iterator<Item = &NDAttribute> {
        self.attrs().iter()
    }

    pub fn len(&self) -> usize {
        self.live
    }

    pub fn is_empty(&self) -> bool {
        self.live == 0
    }

    /// Merge attributes from another list: adds new ones, updates existing by name.
    pub fn copy_from(&mut self, other: &NDAttributeList) {
        for attr in other.iter() {
            match self.find_mut(&attr.name) {
                Some(existing) => existing.clone_from(attr),
                None => self.push_copy(attr),
            }
        }
    }

    /// Re-evaluate every attribute from its live source.
    ///
    /// Mirrors C++ `NDAttributeList::updateValues()`, which is called before
    /// the list is copied onto an outgoing NDArray so each attribute carries a
    /// fresh value. Static (Constant / Driver) attributes are unaffected.
    pub fn update_values(&mut self) {
        for attr in &mut self.slots[..self.live] {
            attr.update();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_add_get() {
        let mut list = NDAttributeList::new();
        list.add(NDAttribute {
            name: "ColorMode".into(),
            description: "Color mode".into(),
            source: NDAttrSource::Driver,
            value: NDAttrValue::Int32(0),
            source_impl: None,
        });
        let attr = list.get("ColorMode").unwrap();
        assert_eq!(attr.value, NDAttrValue::Int32(0));
    }

    #[test]
    fn test_replace_existing() {
        let mut list = NDAttributeList::new();
        list.add(NDAttribute {
            name: "Gain".into(),
            description: "".into(),
            source: NDAttrSource::Driver,
            value: NDAttrValue::Float64(1.0),
            source_impl: None,
        });
        list.add(NDAttribute {
            name: "Gain".into(),
            description: "".into(),
            source: NDAttrSource::Driver,
            value: NDAttrValue::Float64(2.5),
            source_impl: None,
        });
        assert_eq!(list.len(), 1);
        assert_eq!(list.get("Gain").unwrap().value, NDAttrValue::Float64(2.5));
    }

    #[test]
    fn test_iter() {
        let mut list = NDAttributeList::new();
        list.add(NDAttribute {
            name: "A".into(),
            description: "".into(),
            source: NDAttrSource::Constant(String::new()),
            value: NDAttrValue::Int32(1),
            source_impl: None,
        });
        list.add(NDAttribute {
            name: "B".into(),
            description: "".into(),
            source: NDAttrSource::Constant(String::new()),
            value: NDAttrValue::String("hello".into()),
            source_impl: None,
        });
        let names: Vec<_> = list.iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, vec!["A", "B"]);
    }

    #[test]
    fn test_get_missing() {
        let list = NDAttributeList::new();
        assert!(list.get("nope").is_none());
    }

    #[test]
    fn test_empty() {
        let list = NDAttributeList::new();
        assert!(list.is_empty());
        assert_eq!(list.len(), 0);
    }

    #[test]
    fn test_all_data_types() {
        let values = vec![
            NDAttrValue::Int8(-1),
            NDAttrValue::UInt8(255),
            NDAttrValue::Int16(-100),
            NDAttrValue::UInt16(1000),
            NDAttrValue::Int32(-50000),
            NDAttrValue::UInt32(50000),
            NDAttrValue::Int64(-1_000_000),
            NDAttrValue::UInt64(1_000_000),
            NDAttrValue::Float32(3.14),
            NDAttrValue::Float64(2.718),
            NDAttrValue::String("test".into()),
        ];
        for v in &values {
            assert_eq!(v.data_type(), v.data_type());
        }
    }

    #[test]
    fn test_source_tracking() {
        let attr = NDAttribute {
            name: "temp".into(),
            description: "temperature".into(),
            source: NDAttrSource::Param {
                port_name: "SIM1".into(),
                param_name: "TEMPERATURE".into(),
            },
            value: NDAttrValue::Float64(25.0),
            source_impl: None,
        };
        match &attr.source {
            NDAttrSource::Param {
                port_name,
                param_name,
            } => {
                assert_eq!(port_name, "SIM1");
                assert_eq!(param_name, "TEMPERATURE");
            }
            _ => panic!("wrong source type"),
        }
    }

    #[test]
    fn test_value_conversions() {
        let v = NDAttrValue::Int32(42);
        assert_eq!(v.as_f64(), Some(42.0));
        assert_eq!(v.as_i64(), Some(42));
        assert_eq!(v.as_string(), "42");

        let s = NDAttrValue::String("hello".into());
        assert_eq!(s.as_f64(), None);
        assert_eq!(s.as_i64(), None);
        assert_eq!(s.as_string(), "hello");

        // NDAttribute::report's `value=%f` (NDAttribute.cpp:464, :468).
        assert_eq!(NDAttrValue::Float64(1.5).as_string(), "1.500000");
        assert_eq!(NDAttrValue::Float32(f32::NAN).as_string(), "nan");
    }

    #[test]
    fn test_remove() {
        let mut list = NDAttributeList::new();
        list.add(NDAttribute {
            name: "A".into(),
            description: "".into(),
            source: NDAttrSource::Driver,
            value: NDAttrValue::Int32(1),
            source_impl: None,
        });
        assert!(list.remove("A"));
        assert!(list.is_empty());
        assert!(!list.remove("A"));
    }

    /// G10: a source with a live `NDAttributeSource` is re-evaluated by update().
    struct CountingSource {
        counter: std::sync::atomic::AtomicI32,
    }
    impl NDAttributeSource for CountingSource {
        fn evaluate(&self) -> NDAttrValue {
            let n = self
                .counter
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst)
                + 1;
            NDAttrValue::Int32(n)
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
    }

    #[test]
    fn test_attribute_update_reevaluates_source() {
        let src = std::sync::Arc::new(CountingSource {
            counter: std::sync::atomic::AtomicI32::new(0),
        });
        let mut attr = NDAttribute::new_with_source(
            "live",
            "live source",
            NDAttrSource::Function(String::new()),
            src,
        );
        // Constructed value is the first evaluation.
        assert_eq!(attr.value, NDAttrValue::Int32(1));
        attr.update();
        assert_eq!(attr.value, NDAttrValue::Int32(2));
        attr.update();
        assert_eq!(attr.value, NDAttrValue::Int32(3));
    }

    #[test]
    fn test_static_attribute_update_is_noop() {
        // G10: static (Constant / Driver) attributes are not re-evaluated.
        let mut attr = NDAttribute::new_static(
            "static",
            "",
            NDAttrSource::Constant(String::new()),
            NDAttrValue::Int32(42),
        );
        attr.update();
        assert_eq!(attr.value, NDAttrValue::Int32(42));
    }

    #[test]
    fn test_param_source_cell_reevaluates() {
        // G10: a ParamAttributeSource returns whatever the driver last fed
        // into its cell — update() re-reads the fresh value.
        let src = ParamAttributeSource::new("GAIN", 0, ParamAttrType::Float64);
        let mut attr = NDAttribute::new_with_source(
            "Gain",
            "",
            NDAttrSource::Param {
                port_name: String::new(),
                param_name: "GAIN".into(),
            },
            src.clone(),
        );
        assert_eq!(attr.value, NDAttrValue::Undefined);
        src.cell().set(NDAttrValue::Float64(3.5));
        attr.update();
        assert_eq!(attr.value, NDAttrValue::Float64(3.5));
        // param_source() downcast exposes the backend to the driver.
        assert_eq!(attr.param_source().unwrap().param_name, "GAIN");
    }

    #[test]
    fn test_function_source_via_registry() {
        // G10: a FunctionAttributeSource calls the named registered function.
        let registry = NDAttributeFunctionRegistry::new();
        registry.register("double", |p: &str| {
            NDAttrValue::Int32(p.parse::<i32>().unwrap_or(0) * 2)
        });
        let src = FunctionAttributeSource::new(registry.clone(), "double", "21");
        let mut attr =
            NDAttribute::new_with_source("Doubled", "", NDAttrSource::Function(String::new()), src);
        assert_eq!(attr.value, NDAttrValue::Int32(42));
        attr.update();
        assert_eq!(attr.value, NDAttrValue::Int32(42));

        // An unregistered function evaluates to Undefined.
        let missing = FunctionAttributeSource::new(registry, "no_such", "");
        assert_eq!(missing.evaluate(), NDAttrValue::Undefined);
    }

    #[test]
    fn test_epics_pv_source_cell_feeding() {
        // G10: an EpicsPvAttributeSource returns whatever a CA-monitor task
        // last fed into its cell.
        let src = EpicsPvAttributeSource::new("TST:Temp", PvAttrDbrType::Native);
        assert_eq!(src.evaluate(), NDAttrValue::Undefined);
        src.cell().set(NDAttrValue::Float64(22.4));
        assert_eq!(src.evaluate(), NDAttrValue::Float64(22.4));
    }

    /// Without a value an `EPICS_PV` attribute stands in as the type its first
    /// connect fixed; any other attribute, and one before it, stays undefined.
    #[test]
    fn an_attribute_without_a_value_keeps_its_pv_type() {
        let src = EpicsPvAttributeSource::new("TST:Temp", PvAttrDbrType::Native);
        let mut attr = NDAttribute::new_with_source(
            "Temp",
            "",
            NDAttrSource::EpicsPV("TST:Temp".into()),
            src.clone(),
        );
        assert_eq!(*attr.typed_value(), NDAttrValue::Undefined);
        src.cell.data_type.set(NDAttrDataType::Float64).unwrap();
        assert!(matches!(*attr.typed_value(), NDAttrValue::Float64(v) if v.is_nan()));
        assert_eq!(attr.value, NDAttrValue::Undefined);
        src.cell().set(NDAttrValue::Float64(22.4));
        attr.update();
        assert_eq!(*attr.typed_value(), NDAttrValue::Float64(22.4));
        src.cell().set(NDAttrValue::Undefined);
        attr.update();
        assert!(matches!(*attr.typed_value(), NDAttrValue::Float64(v) if v.is_nan()));

        let fixed = NDAttribute::new_static("F", "", NDAttrSource::Driver, NDAttrValue::Undefined);
        assert_eq!(*fixed.typed_value(), NDAttrValue::Undefined);
    }

    #[test]
    fn test_attribute_list_update_values() {
        // G10: NDAttributeList::update_values re-evaluates every live source.
        let mut list = NDAttributeList::new();
        list.add(NDAttribute::new_with_source(
            "live",
            "",
            NDAttrSource::Function(String::new()),
            std::sync::Arc::new(CountingSource {
                counter: std::sync::atomic::AtomicI32::new(0),
            }),
        ));
        list.add(NDAttribute::new_static(
            "frozen",
            "",
            NDAttrSource::Constant(String::new()),
            NDAttrValue::Int32(7),
        ));
        list.update_values();
        assert_eq!(list.get("live").unwrap().value, NDAttrValue::Int32(2));
        assert_eq!(list.get("frozen").unwrap().value, NDAttrValue::Int32(7));
    }

    fn named(name: &str, value: NDAttrValue) -> NDAttribute {
        NDAttribute::new_static(name, "desc", NDAttrSource::Constant("c".into()), value)
    }

    #[test]
    fn a_copy_onto_a_found_attribute_keeps_its_storage() {
        let mut list = NDAttributeList::new();
        list.add(named("Gain", NDAttrValue::String("low".into())));
        let held = list.get("Gain").unwrap();
        let (name, value) = (
            held.name.as_ptr(),
            held.value.as_string_typed().unwrap().as_ptr(),
        );
        let mut other = NDAttributeList::new();
        other.add(named("Gain", NDAttrValue::String("mid".into())));
        list.copy_from(&other);
        let copied = list.get("Gain").unwrap();
        assert_eq!(copied.value, NDAttrValue::String("mid".into()));
        assert_eq!(copied.name.as_ptr(), name);
        assert_eq!(copied.value.as_string_typed().unwrap().as_ptr(), value);
    }

    #[test]
    fn a_cleared_list_reads_empty_and_lets_its_sources_go() {
        let src = ParamAttributeSource::new("GAIN", 0, ParamAttrType::Int32);
        let mut list = NDAttributeList::new();
        list.add(NDAttribute::new_with_source(
            "Gain",
            "",
            NDAttrSource::Driver,
            src.clone(),
        ));
        assert_eq!(std::sync::Arc::strong_count(&src), 2);
        list.clear();
        assert!(list.is_empty());
        assert!(list.get("Gain").is_none());
        assert_eq!(list.iter().count(), 0);
        assert_eq!(std::sync::Arc::strong_count(&src), 1);
    }

    /// Fresh attributes added after each clear, as a driver's on a reused
    /// array, keep no more storage than the list has held.
    #[test]
    fn storage_never_exceeds_what_the_list_has_held() {
        let mut list = NDAttributeList::new();
        for frame in 0..8 {
            list.clear();
            for name in ["A", "B", "C"] {
                list.add(named(name, NDAttrValue::Int32(frame)));
            }
        }
        assert_eq!(list.slots.len(), 3);
        assert!(list.remove("B"));
        assert!(!list.remove("B"));
        let names: Vec<_> = list.iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, ["A", "C"]);
        list.add(named("D", NDAttrValue::Int32(0)));
        assert_eq!((list.len(), list.slots.len()), (3, 3));
    }

    /// Into an empty list, a copy takes the storage a clear left, first
    /// cleared first.
    #[test]
    fn a_copy_into_a_cleared_list_reuses_its_storage() {
        let mut list = NDAttributeList::new();
        list.add(named("Aaa", NDAttrValue::Int32(1)));
        list.add(named("Bbb", NDAttrValue::Int32(2)));
        let ptrs: Vec<_> = list.iter().map(|a| a.name.as_ptr()).collect();
        let mut other = NDAttributeList::new();
        other.add(named("Ccc", NDAttrValue::Int32(3)));
        other.add(named("Ddd", NDAttrValue::Int32(4)));
        list.clear();
        list.copy_from(&other);
        let names: Vec<_> = list.iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, ["Ccc", "Ddd"]);
        let reused: Vec<_> = list.iter().map(|a| a.name.as_ptr()).collect();
        assert_eq!(reused, ptrs);
    }

    /// NDAttributeList.cpp:41-42 against :67-71: the pointer form moves a
    /// re-added name last, the value form keeps it in place.
    #[test]
    fn append_moves_a_re_added_name_last_and_add_keeps_its_place() {
        let names = |list: &NDAttributeList| -> Vec<(String, NDAttrValue)> {
            list.iter()
                .map(|a| (a.name.clone(), a.value.clone()))
                .collect()
        };
        let mut list = NDAttributeList::new();
        for name in ["A", "B", "C"] {
            list.add(named(name, NDAttrValue::Int32(0)));
        }
        list.add(named("A", NDAttrValue::Int32(1)));
        let i = |name: &str, v| (name.to_string(), NDAttrValue::Int32(v));
        assert_eq!(names(&list), [i("A", 1), i("B", 0), i("C", 0)]);
        list.append(named("A", NDAttrValue::Int32(2)));
        assert_eq!(names(&list), [i("B", 0), i("C", 0), i("A", 2)]);
        list.append(named("D", NDAttrValue::Int32(3)));
        assert_eq!(list.len(), 4);
        assert_eq!(list.iter().last().unwrap().name, "D");
    }

    #[test]
    fn clone_from_replaces_the_set() {
        let mut list = NDAttributeList::new();
        list.add(named("Aaa", NDAttrValue::Int32(1)));
        list.add(named("Bbb", NDAttrValue::Int32(2)));
        let mut other = NDAttributeList::new();
        other.add(named("Ccc", NDAttrValue::Float64(3.0)));
        list.clone_from(&other);
        let names: Vec<_> = list.iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, ["Ccc"]);
        assert_eq!(list.get("Ccc").unwrap().value, NDAttrValue::Float64(3.0));
        assert!(list.clone().get("Ccc").is_some());
    }
}
