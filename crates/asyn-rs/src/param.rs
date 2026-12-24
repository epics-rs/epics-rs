use std::any::Any;
use std::collections::HashMap;
use std::fmt;
use std::sync::Arc;

use crate::error::{AsynError, AsynResult, AsynStatus};
use epics_libcom_rs::cfmt::CFloat;

/// A single entry in an enumeration parameter's choice list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EnumEntry {
    pub string: String,
    pub value: i32,
    pub severity: u16,
}

/// UInt32Digital interrupt-reason selector — C parity for
/// `interruptReason` (`interfaces/asynUInt32Digital.h:25-27`).
///
/// `ZeroToOne` (rising) and `OneToZero` (falling) configure each
/// mask in isolation; `Both` overwrites them together on set and
/// returns `rising | falling` on get (matching
/// `asynPortDriver.cpp:480-535`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterruptReason {
    ZeroToOne,
    OneToZero,
    Both,
}

/// Parameter data types.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamType {
    Int32,
    Int64,
    UInt64,
    Float64,
    Octet,
    UInt32Digital,
    Int8Array,
    Int16Array,
    Int32Array,
    Int64Array,
    UInt64Array,
    Float32Array,
    Float64Array,
    Enum,
    GenericPointer,
}

/// Parameter value. Arrays use `Arc<[T]>` for cheap cloning during interrupt broadcast.
/// [`Octet`](Self::Octet) is a byte string — C's `char *` — and holds any byte
/// a device sends, a lone `0x80..=0xff` or an embedded NUL included.
#[derive(Clone)]
pub enum ParamValue {
    Int32(i32),
    Int64(i64),
    /// Unsigned 64-bit integer (asyn upstream issue #231).
    UInt64(u64),
    Float64(f64),
    /// C `paramVal`'s `sval` — a `char *` the driver fills from the device.
    /// It is a byte string, not text: `doCallbacksOctet` hands the subscriber
    /// `val.c_str()` and a device answer may carry any byte, so a `String` here
    /// could not hold one (`0x80..=0xff` alone is not UTF-8) and replaced it
    /// with U+FFFD on the way in.
    ///
    /// Shared, like the array variants: cloning an `InterruptValue` for a
    /// subscriber is a reference count, not a copy under the record's hold.
    Octet(Arc<[u8]>),
    UInt32Digital(u32),
    Int8Array(Arc<[i8]>),
    Int16Array(Arc<[i16]>),
    Int32Array(Arc<[i32]>),
    Int64Array(Arc<[i64]>),
    /// Unsigned 64-bit integer array (asyn upstream issue #231).
    UInt64Array(Arc<[u64]>),
    Float32Array(Arc<[f32]>),
    Float64Array(Arc<[f64]>),
    Enum {
        index: usize,
        choices: Arc<[EnumEntry]>,
    },
    GenericPointer(Arc<dyn Any + Send + Sync>),
    Undefined,
}

impl fmt::Debug for ParamValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Int32(v) => write!(f, "Int32({v:?})"),
            Self::Int64(v) => write!(f, "Int64({v:?})"),
            Self::UInt64(v) => write!(f, "UInt64({v:?})"),
            Self::Float64(v) => write!(f, "Float64({v:?})"),
            // Printed as text, since that is what an octet parameter almost
            // always holds; a byte outside UTF-8 shows as U+FFFD here and is
            // untouched in the value itself.
            Self::Octet(v) => write!(f, "Octet({:?})", String::from_utf8_lossy(v)),
            Self::UInt32Digital(v) => write!(f, "UInt32Digital({v:?})"),
            Self::Int8Array(v) => write!(f, "Int8Array({v:?})"),
            Self::Int16Array(v) => write!(f, "Int16Array({v:?})"),
            Self::Int32Array(v) => write!(f, "Int32Array({v:?})"),
            Self::Int64Array(v) => write!(f, "Int64Array({v:?})"),
            Self::UInt64Array(v) => write!(f, "UInt64Array({v:?})"),
            Self::Float32Array(v) => write!(f, "Float32Array({v:?})"),
            Self::Float64Array(v) => write!(f, "Float64Array({v:?})"),
            Self::Enum { index, choices } => write!(f, "Enum(index={index}, choices={choices:?})"),
            Self::GenericPointer(v) => write!(f, "GenericPointer(<{:?}>)", (*v).type_id()),
            Self::Undefined => write!(f, "Undefined"),
        }
    }
}

impl ParamValue {
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Int32(_) => "Int32",
            Self::Int64(_) => "Int64",
            Self::UInt64(_) => "UInt64",
            Self::Float64(_) => "Float64",
            Self::Octet(_) => "Octet",
            Self::UInt32Digital(_) => "UInt32Digital",
            Self::Int8Array(_) => "Int8Array",
            Self::Int16Array(_) => "Int16Array",
            Self::Int32Array(_) => "Int32Array",
            Self::Int64Array(_) => "Int64Array",
            Self::UInt64Array(_) => "UInt64Array",
            Self::Float32Array(_) => "Float32Array",
            Self::Float64Array(_) => "Float64Array",
            Self::Enum { .. } => "Enum",
            Self::GenericPointer(_) => "GenericPointer",
            Self::Undefined => "Undefined",
        }
    }

    /// Read this value through the **asynInt32** interface — the single owner
    /// of that interface's read rule, shared by the parameter-store getters
    /// ([`crate::port::PortDriverBase::get_int32_param`]) and the
    /// device-support I/O-Intr path, so a value delivered to a record cannot
    /// be typed differently from the same value read by a poll.
    ///
    /// A parameter whose type the interface cannot read is an
    /// [`AsynError::TypeMismatch`], never a coercion: C keeps one interrupt
    /// list per interface, so a record on `asynInt32` is only ever handed an
    /// int32 (an enum's index included — asynInt32 reads an enum's index
    /// transparently).
    pub fn as_int32(&self) -> AsynResult<i32> {
        match self {
            Self::Int32(v) => Ok(*v),
            Self::Enum { index, .. } => Ok(*index as i32),
            other => Err(AsynError::TypeMismatch {
                expected: "Int32",
                actual: other.type_name(),
            }),
        }
    }

    /// Read this value through the **asynInt64** interface. See [`Self::as_int32`].
    pub fn as_int64(&self) -> AsynResult<i64> {
        match self {
            Self::Int64(v) => Ok(*v),
            other => Err(AsynError::TypeMismatch {
                expected: "Int64",
                actual: other.type_name(),
            }),
        }
    }

    /// Read this value through the **asynFloat64** interface. See [`Self::as_int32`].
    pub fn as_float64(&self) -> AsynResult<f64> {
        match self {
            Self::Float64(v) => Ok(*v),
            other => Err(AsynError::TypeMismatch {
                expected: "Float64",
                actual: other.type_name(),
            }),
        }
    }

    /// Read this value through the **asynOctet** interface. See [`Self::as_int32`].
    pub fn as_octet(&self) -> AsynResult<&[u8]> {
        match self {
            Self::Octet(s) => Ok(s),
            other => Err(AsynError::TypeMismatch {
                expected: "Octet",
                actual: other.type_name(),
            }),
        }
    }

    /// Read this value through the **asynUInt32Digital** interface. See
    /// [`Self::as_int32`].
    pub fn as_uint32(&self) -> AsynResult<u32> {
        match self {
            Self::UInt32Digital(v) => Ok(*v),
            other => Err(AsynError::TypeMismatch {
                expected: "UInt32Digital",
                actual: other.type_name(),
            }),
        }
    }

    /// Read this value through the **asynEnum** interface. See [`Self::as_int32`].
    pub fn as_enum(&self) -> AsynResult<(usize, Arc<[EnumEntry]>)> {
        match self {
            Self::Enum { index, choices } => Ok((*index, choices.clone())),
            other => Err(AsynError::TypeMismatch {
                expected: "Enum",
                actual: other.type_name(),
            }),
        }
    }

    /// Whether this is an array or generic-pointer value. C asynPortDriver
    /// fires interrupts for these through the per-type doCallbacks*Array /
    /// doCallbacksGenericPointer paths, NOT `paramList::callCallbacks`
    /// (whose switch at asynPortDriver.cpp:846-865 handles only scalars), so
    /// a flush posts none of them.
    pub fn is_array(&self) -> bool {
        matches!(
            self,
            Self::Int8Array(_)
                | Self::Int16Array(_)
                | Self::Int32Array(_)
                | Self::Int64Array(_)
                | Self::UInt64Array(_)
                | Self::Float32Array(_)
                | Self::Float64Array(_)
                | Self::GenericPointer(_)
        )
    }
}

#[derive(Debug, Clone)]
struct ParamEntry {
    name: String,
    param_type: ParamType,
    value: ParamValue,
    /// Whether the value has been explicitly set (C parity: valueDefined).
    defined: bool,
    status: AsynStatus,
    alarm_status: u16,
    alarm_severity: u16,
    /// UInt32Digital: bitmask of bits that changed (for interrupt filtering).
    /// C parity: uInt32CallbackMask in paramVal.
    uint32_interrupt_mask: u32,
    /// UInt32Digital: bits the driver wants to fire callbacks on when
    /// they transition `0 → 1`. C parity: `paramVal::uInt32RisingMask`
    /// (`asynPortDriver/paramVal.h:45`) — written by
    /// `paramList::setUInt32Interrupt(idx, mask, interruptOnZeroToOne)`
    /// (`asynPortDriver.cpp:480-497`), read by `report`/`getInterrupt`.
    uint32_rising_mask: u32,
    /// UInt32Digital: bits the driver wants to fire callbacks on when
    /// they transition `1 → 0`. C parity: `paramVal::uInt32FallingMask`
    /// (`asynPortDriver/paramVal.h:46`).
    uint32_falling_mask: u32,
}

impl ParamEntry {
    fn new(name: String, param_type: ParamType) -> Self {
        // C parity: parameters start with default values but are marked as
        // "not yet defined" (valueDefined=false in C). In C, getters still
        // return the default value but also return asynParamUndefined status.
        // In Rust, we keep the values accessible but track the defined flag.
        let value = match param_type {
            ParamType::Int32 => ParamValue::Int32(0),
            ParamType::Int64 => ParamValue::Int64(0),
            ParamType::UInt64 => ParamValue::UInt64(0),
            ParamType::Float64 => ParamValue::Float64(0.0),
            ParamType::Octet => ParamValue::Octet(Arc::from([])),
            ParamType::UInt32Digital => ParamValue::UInt32Digital(0),
            ParamType::Int8Array => ParamValue::Int8Array(Arc::from([] as [i8; 0])),
            ParamType::Int16Array => ParamValue::Int16Array(Arc::from([] as [i16; 0])),
            ParamType::Int32Array => ParamValue::Int32Array(Arc::from([] as [i32; 0])),
            ParamType::Int64Array => ParamValue::Int64Array(Arc::from([] as [i64; 0])),
            ParamType::UInt64Array => ParamValue::UInt64Array(Arc::from([] as [u64; 0])),
            ParamType::Float32Array => ParamValue::Float32Array(Arc::from([] as [f32; 0])),
            ParamType::Float64Array => ParamValue::Float64Array(Arc::from([] as [f64; 0])),
            ParamType::Enum => ParamValue::Enum {
                index: 0,
                choices: Arc::from([EnumEntry {
                    string: String::new(),
                    value: 0,
                    severity: 0,
                }]),
            },
            ParamType::GenericPointer => ParamValue::GenericPointer(Arc::new(())),
        };
        Self {
            name,
            param_type,
            value,
            defined: false,
            status: AsynStatus::Success,
            alarm_status: 0,
            alarm_severity: 0,
            uint32_interrupt_mask: 0,
            uint32_rising_mask: 0,
            uint32_falling_mask: 0,
        }
    }
}

/// C `paramList::flags`: indices in first-set order, each at most once.
#[derive(Default)]
struct FlagList(Vec<usize>);

impl FlagList {
    /// C `paramList::setFlag` (asynPortDriver.cpp:107-116): a second set of
    /// the same parameter keeps its first position (:112).
    fn set(&mut self, index: usize) {
        if !self.0.contains(&index) {
            self.0.push(index);
        }
    }
}

/// The list a driver's own `addr` names, to read, set or post at. Its
/// `-1 → 0` stands in for the `getAddress` (asynPortDriver.cpp:1906-1907) a C
/// driver calls before it posts: every request on a single-device port
/// carries -1. A post compares the result raw with each client's resolved
/// list (`address == addr`, :1848-1852), so one at -2 reaches no client.
pub fn driver_list(addr: i32) -> i32 {
    if addr == -1 { 0 } else { addr }
}

/// Parameter library managing named parameters indexed by integer.
/// Supports multiple addresses (addr 0..max_addr).
pub struct ParamList {
    max_addr: usize,
    /// `params[addr][index] = ParamEntry`: C's one `paramList` per address,
    /// each indexed by its own creation order.
    params: Vec<Vec<ParamEntry>>,
    /// C `paramList::flags` (asynPortDriver.cpp): per address, the indices of
    /// the parameters changed since the last flush, in the order they were
    /// first set. It is the only record of "changed" — there is no per-entry
    /// flag to disagree with it. Capacity is reserved to the parameter count
    /// at creation (`createParam`, :135) so a set never allocates.
    flags: Vec<FlagList>,
    /// Per address, the first parameter of each [`name_key`].
    names: Vec<HashMap<String, usize>>,
}

/// C `paramVal::nameEquals` (paramVal.cpp:119-122) compares with
/// `epicsStrCaseCmp`: two names are one when their keys are.
fn name_key(name: &str) -> String {
    name.to_ascii_uppercase()
}

impl ParamList {
    pub fn new(max_addr: usize) -> Self {
        let max_addr = max_addr.max(1);
        Self {
            max_addr,
            params: (0..max_addr).map(|_| Vec::new()).collect(),
            flags: (0..max_addr).map(|_| FlagList::default()).collect(),
            names: (0..max_addr).map(|_| HashMap::new()).collect(),
        }
    }

    /// C `asynPortDriver::getAddress` (asynPortDriver.cpp:1901-1913): `-1` is
    /// the asynManager sentinel for a user carrying no device, so it becomes
    /// list 0 *before* the range check, and the same check then runs whatever
    /// the port is. C reads no `ASYN_MULTIDEVICE` flag here — a single-device
    /// port is simply one with `maxAddr == 1`, so every other address fails
    /// the one test. Selecting the rule on the flag instead gave `-1` two
    /// meanings, and a statistics parameter read through a default
    /// [`crate::user::AsynUser`] was refused on exactly the multi-device ports C
    /// serves it on.
    fn validate_addr(&self, addr: i32) -> AsynResult<usize> {
        let addr = driver_list(addr);
        if addr < 0 || (addr as usize) >= self.max_addr {
            return Err(AsynError::ParamInvalidList(addr));
        }
        Ok(addr as usize)
    }

    /// Whether list `a` has parameter `index`: C's per-list `paramList`
    /// bounds check (asynParamBadIndex).
    fn in_list(&self, index: usize, a: usize) -> bool {
        index < self.params[a].len()
    }

    /// [`Self::validate_addr`], then the list's own parameter count.
    fn validate_entry(&self, index: usize, addr: i32) -> AsynResult<usize> {
        let a = self.validate_addr(addr)?;
        if !self.in_list(index, a) {
            return Err(AsynError::ParamIndexOutOfRange(index));
        }
        Ok(a)
    }

    fn get_entry(&self, index: usize, addr: i32) -> AsynResult<&ParamEntry> {
        let a = self.validate_entry(index, addr)?;
        self.params[a]
            .get(index)
            .ok_or(AsynError::ParamIndexOutOfRange(index))
    }

    /// The entry and its address's changed-flag list, borrowed together so a
    /// setter marks the change where it makes it.
    fn entry_flags_mut(
        &mut self,
        index: usize,
        addr: i32,
    ) -> AsynResult<(&mut ParamEntry, &mut FlagList)> {
        let a = self.validate_entry(index, addr)?;
        let entry = self.params[a]
            .get_mut(index)
            .ok_or(AsynError::ParamIndexOutOfRange(index))?;
        Ok((entry, &mut self.flags[a]))
    }

    fn get_entry_mut(&mut self, index: usize, addr: i32) -> AsynResult<&mut ParamEntry> {
        let a = self.validate_entry(index, addr)?;
        self.params[a]
            .get_mut(index)
            .ok_or(AsynError::ParamIndexOutOfRange(index))
    }

    /// C `asynPortDriver::createParam(name, ...)` (asynPortDriver.cpp:972-982):
    /// a parameter of every list. A name a list already has is refused with
    /// [`AsynError::ParamAlreadyExists`], C's `asynParamAlreadyExists`.
    pub fn create_param(&mut self, name: &str, param_type: ParamType) -> AsynResult<usize> {
        self.create_in_every_list(name, param_type)
            .map_err(|(_, e)| e)
    }

    /// [`Self::create_param`]: `createParam(list, ...)` on every list in turn,
    /// stopping at the first refusal, which is returned with its list; the
    /// index is the last list's.
    pub(crate) fn create_in_every_list(
        &mut self,
        name: &str,
        param_type: ParamType,
    ) -> Result<usize, (i32, AsynError)> {
        let mut index = 0;
        for list in 0..self.max_addr as i32 {
            index = self
                .create_param_in_list(list, name, param_type)
                .map_err(|e| (list, e))?;
        }
        Ok(index)
    }

    /// C `paramList::createParam` (asynPortDriver.cpp:126-138) on list
    /// `list` alone: appended at that list's end, so its index is its place
    /// in that list. A name the list has is refused; another list may hold
    /// the same name at another index and type (omsMAXvEncFunc.cpp:71-72).
    /// Unlike C, a name the list has only in another case is a parameter of
    /// its own: MQTT topics are case-sensitive.
    pub fn create_param_in_list(
        &mut self,
        list: i32,
        name: &str,
        param_type: ParamType,
    ) -> AsynResult<usize> {
        let a = self.validate_addr(list)?;
        if self
            .find_in_list(a, name)
            .is_some_and(|i| self.params[a][i].name == name)
        {
            return Err(AsynError::ParamAlreadyExists(name.to_string()));
        }
        let index = self.params[a].len();
        self.params[a].push(ParamEntry::new(name.to_string(), param_type));
        // C `createParam` (:135): flags.reserve(vals.size()) — a set never grows
        // the list, so it never allocates.
        let flags = &mut self.flags[a].0;
        flags.reserve((index + 1).saturating_sub(flags.len()));
        self.names[a].entry(name_key(name)).or_insert(index);
        Ok(index)
    }

    /// The parameter of list `a` spelled `name`, else the first that differs
    /// from it in case only.
    fn find_in_list(&self, a: usize, name: &str) -> Option<usize> {
        let first = *self.names[a].get(&name_key(name))?;
        let spelled = self.params[a][first..].iter().position(|e| e.name == name);
        Some(first + spelled.unwrap_or(0))
    }

    /// C `findParam(name)` (asynPortDriver.cpp:1036-1039): list 0's index.
    /// Case is ignored, but the exact spelling comes first.
    pub fn find_param(&self, name: &str) -> Option<usize> {
        self.find_in_list(0, name)
    }

    /// C `findParam(list, name)` (asynPortDriver.cpp:1046-1051): the index
    /// only where list `addr` has the parameter.
    pub fn find_param_in(&self, addr: i32, name: &str) -> Option<usize> {
        let a = self.validate_addr(addr).ok()?;
        self.find_in_list(a, name)
    }

    /// Get parameter name by index.
    pub fn param_name(&self, index: usize) -> Option<&str> {
        self.params[0].get(index).map(|e| e.name.as_str())
    }

    /// Get parameter type by index.
    pub fn param_type(&self, index: usize) -> Option<ParamType> {
        self.params[0].get(index).map(|e| e.param_type)
    }

    /// Get the raw ParamValue.
    pub fn get_value(&self, index: usize, addr: i32) -> AsynResult<&ParamValue> {
        Ok(&self.get_entry(index, addr)?.value)
    }

    // --- Scalar getters/setters ---

    /// [`AsynError::ParamUndefined`] when the entry has never been set.
    ///
    /// C parity: `paramVal::getInteger` (`paramVal.cpp:147-154`) checks
    /// `WrongType` first then `NotDefined`; the wrapping
    /// `paramList::getInteger` (`asynPortDriver.cpp:301-321`) translates
    /// `ParamValNotDefined` to `asynParamUndefined`.
    pub(crate) fn get_int32(&self, index: usize, addr: i32) -> AsynResult<i32> {
        let entry = self.get_entry(index, addr)?;
        // C order: WrongType first (`as_int32`), then NotDefined.
        let value = entry.value.as_int32()?;
        if !entry.defined {
            return Err(AsynError::ParamUndefined(index));
        }
        Ok(value)
    }

    pub(crate) fn set_int32(&mut self, index: usize, addr: i32, value: i32) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        match entry.value {
            ParamValue::Int32(ref old) => {
                // C parity: paramVal::setInteger gates on
                // `!isDefined() || (data.ival != value)` (paramVal.cpp:131-141);
                // a first set with `value == default` still flips `defined`.
                if !entry.defined || *old != value {
                    entry.value = ParamValue::Int32(value);
                    flags.set(index);
                    entry.defined = true;
                }
            }
            // C EPICS asyn: asynInt32 interface writes enum index transparently
            ParamValue::Enum {
                ref choices,
                index: ref mut enum_index,
            } => {
                let new_idx = value as usize;
                if new_idx >= choices.len() {
                    return Err(AsynError::Status {
                        status: AsynStatus::Error,
                        message: format!(
                            "enum index {new_idx} out of range (0..{})",
                            choices.len()
                        ),
                    });
                }
                if !entry.defined || *enum_index != new_idx {
                    *enum_index = new_idx;
                    flags.set(index);
                    entry.defined = true;
                }
            }
            _ => {
                return Err(AsynError::TypeMismatch {
                    expected: "Int32",
                    actual: entry.value.type_name(),
                });
            }
        }
        Ok(())
    }

    /// [`AsynError::ParamUndefined`] when the entry has never been set.
    /// C parity:
    /// `paramVal::getDouble` (`paramVal.cpp:259-266`) +
    /// `paramList::getDouble` (`asynPortDriver.cpp:383-403`).
    pub(crate) fn get_float64(&self, index: usize, addr: i32) -> AsynResult<f64> {
        let entry = self.get_entry(index, addr)?;
        let value = entry.value.as_float64()?;
        if !entry.defined {
            return Err(AsynError::ParamUndefined(index));
        }
        Ok(value)
    }

    pub(crate) fn set_float64(&mut self, index: usize, addr: i32, value: f64) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::Float64(ref old) = entry.value {
            // C parity: paramVal::setDouble (paramVal.cpp:243-253) —
            // `!isDefined() || data.dval != value` flips defined on the
            // first set even when `value` equals the type default.
            if !entry.defined || *old != value {
                entry.value = ParamValue::Float64(value);
                flags.set(index);
                entry.defined = true;
            }
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "Float64",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    /// [`AsynError::ParamUndefined`] when the entry has never been set.
    /// C parity: `paramVal::getInteger64`
    /// (`paramVal.cpp:176-183`) + `paramList::getInteger64`
    /// (`asynPortDriver.cpp:328-348`).
    pub(crate) fn get_int64(&self, index: usize, addr: i32) -> AsynResult<i64> {
        let entry = self.get_entry(index, addr)?;
        let value = entry.value.as_int64()?;
        if !entry.defined {
            return Err(AsynError::ParamUndefined(index));
        }
        Ok(value)
    }

    pub(crate) fn set_int64(&mut self, index: usize, addr: i32, value: i64) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::Int64(ref old) = entry.value {
            // C parity: paramVal::setInteger64 (paramVal.cpp:160-170).
            if !entry.defined || *old != value {
                entry.value = ParamValue::Int64(value);
                flags.set(index);
                entry.defined = true;
            }
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "Int64",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    /// [`AsynError::ParamUndefined`] when the entry has never been set.
    /// C parity: `paramVal::getString`
    /// (`paramVal.cpp:287-294`) + `paramList::getString`
    /// (`asynPortDriver.cpp:543-565`).
    pub(crate) fn get_string(&self, index: usize, addr: i32) -> AsynResult<&[u8]> {
        let entry = self.get_entry(index, addr)?;
        let value = entry.value.as_octet()?;
        if !entry.defined {
            return Err(AsynError::ParamUndefined(index));
        }
        Ok(value)
    }

    /// `value` is taken as bytes — C's `setStringParam(int, const char *)`
    /// copies whatever the driver points at, and a device answer is not
    /// required to be UTF-8. `String`/`&str` callers are unaffected.
    ///
    /// The bytes are compared in place and copied once, into the shared
    /// buffer, only when they differ — C's `sval != value` then
    /// `sval = value` (paramVal.cpp:271-281). An unchanged value allocates
    /// nothing.
    pub(crate) fn set_string(
        &mut self,
        index: usize,
        addr: i32,
        value: impl AsRef<[u8]>,
    ) -> AsynResult<()> {
        self.store_octet(index, addr, value.as_ref(), None)
    }

    /// The one owner of an octet store. `shared` is the value's buffer when
    /// the caller already holds one; otherwise `bytes` is copied into a new
    /// one, and only when the stored value differs.
    fn store_octet(
        &mut self,
        index: usize,
        addr: i32,
        bytes: &[u8],
        shared: Option<Arc<[u8]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::Octet(ref old) = entry.value {
            // C parity: paramVal::setString (paramVal.cpp:271-281) —
            // `!isDefined() || sval != value`.
            if !entry.defined || **old != *bytes {
                entry.value = ParamValue::Octet(shared.unwrap_or_else(|| Arc::from(bytes)));
                flags.set(index);
                entry.defined = true;
            }
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "Octet",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    /// [`AsynError::ParamUndefined`] when the entry has never been set.
    /// C parity: `paramVal::getUInt32`
    /// (`paramVal.cpp:230-237`) + `paramList::getUInt32`
    /// (`asynPortDriver.cpp:356-376`).
    pub(crate) fn get_uint32(&self, index: usize, addr: i32) -> AsynResult<u32> {
        let entry = self.get_entry(index, addr)?;
        let value = entry.value.as_uint32()?;
        if !entry.defined {
            return Err(AsynError::ParamUndefined(index));
        }
        Ok(value)
    }

    pub(crate) fn set_uint32(
        &mut self,
        index: usize,
        addr: i32,
        value: u32,
        mask: u32,
        interrupt_mask: u32,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::UInt32Digital(ref old) = entry.value {
            // C parity: paramVal::setUInt32 (paramVal.cpp:197-225).
            //   if (!isDefined()) { uival = 0; setDefined(true); setValueChanged(); }
            //   newValue = (uival & ~mask) | (value & mask);
            //   if (uival != newValue) { callbackMask |= (uival ^ newValue); ... }
            // The first write must flip `defined` and mark `value_changed`
            // BEFORE any merge, even if `value & mask == 0` — otherwise
            // the equivalent of `setUIntDigitalParam(idx, 0, mask)` on a
            // fresh param leaves the entry undefined and never notifies.
            let was_defined = entry.defined;
            let starting = if was_defined { *old } else { 0 };
            let new_val = (starting & !mask) | (value & mask);
            let changed_bits = if was_defined {
                starting ^ new_val
            } else {
                new_val
            };
            if !was_defined || starting != new_val {
                // C parity: `uInt32CallbackMask |= (data.uival ^ newValue)`
                // (paramVal.cpp:215) — accumulate the union of changed bits
                // across every setUInt32 before one callParamCallbacks, not
                // just the last set's bits. The flush owner resets the mask
                // to 0 after firing (see take_uint32_interrupt_mask).
                entry.uint32_interrupt_mask |= changed_bits;
                entry.value = ParamValue::UInt32Digital(new_val);
                flags.set(index);
                entry.defined = true;
            }
            // C parity: paramVal.cpp:220-224 — a non-zero `interruptMask`
            // forces those bits into the callback mask and marks the value
            // changed EVEN when the stored value is unchanged, so I/O Intr
            // callbacks gated on those bits still fire. This is the
            // `setUIntDigitalParam(.., interruptMask)` overload path; the
            // first-write `defined` flip above already ran when needed.
            if interrupt_mask != 0 {
                entry.uint32_interrupt_mask |= interrupt_mask;
                flags.set(index);
            }
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "UInt32Digital",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    /// Get the UInt32Digital interrupt mask (accumulated changed bits).
    pub fn get_uint32_interrupt_mask(&self, index: usize, addr: i32) -> AsynResult<u32> {
        Ok(self.get_entry(index, addr)?.uint32_interrupt_mask)
    }

    /// Read the accumulated UInt32Digital callback mask AND reset it to 0.
    ///
    /// C parity: `uint32Callback` clears `uInt32CallbackMask = 0`
    /// immediately after firing (`asynPortDriver.cpp:855`). The flush is
    /// the single owner of this transition — it consumes the mask so the
    /// next flush starts clean and accumulated bits do not leak forward.
    /// A no-op returning 0 for non-UInt32 params, whose mask is always 0.
    pub fn take_uint32_interrupt_mask(&mut self, index: usize, addr: i32) -> AsynResult<u32> {
        let entry = self.get_entry_mut(index, addr)?;
        let mask = entry.uint32_interrupt_mask;
        entry.uint32_interrupt_mask = 0;
        Ok(mask)
    }

    /// Configure which bits of a UInt32Digital parameter should fire
    /// interrupts on transition.
    ///
    /// C parity: `paramList::setUInt32Interrupt`
    /// (`asynPortDriver/asynPortDriver.cpp:480-497`). The reason
    /// argument decides which mask (rising-only, falling-only, or
    /// both) is overwritten.
    pub fn set_uint32_interrupt(
        &mut self,
        index: usize,
        addr: i32,
        mask: u32,
        reason: InterruptReason,
    ) -> AsynResult<()> {
        let entry = self.get_entry_mut(index, addr)?;
        if entry.param_type != ParamType::UInt32Digital {
            return Err(AsynError::TypeMismatch {
                expected: "UInt32Digital",
                actual: entry.value.type_name(),
            });
        }
        match reason {
            InterruptReason::ZeroToOne => entry.uint32_rising_mask = mask,
            InterruptReason::OneToZero => entry.uint32_falling_mask = mask,
            InterruptReason::Both => {
                entry.uint32_rising_mask = mask;
                entry.uint32_falling_mask = mask;
            }
        }
        Ok(())
    }

    /// Clear bits from BOTH rising and falling masks for a
    /// UInt32Digital parameter — C parity:
    /// `paramList::clearUInt32Interrupt`
    /// (`asynPortDriver.cpp:504-511`). The C function does not
    /// accept an `interruptReason`; rising and falling masks are
    /// always cleared together.
    pub fn clear_uint32_interrupt(&mut self, index: usize, addr: i32, mask: u32) -> AsynResult<()> {
        let entry = self.get_entry_mut(index, addr)?;
        if entry.param_type != ParamType::UInt32Digital {
            return Err(AsynError::TypeMismatch {
                expected: "UInt32Digital",
                actual: entry.value.type_name(),
            });
        }
        entry.uint32_rising_mask &= !mask;
        entry.uint32_falling_mask &= !mask;
        Ok(())
    }

    /// Read the configured rising / falling / combined mask.
    ///
    /// C parity: `paramList::getUInt32Interrupt`
    /// (`asynPortDriver.cpp:519-535`). For `Both`, the combined mask
    /// is `rising | falling` (matching the C semantics).
    pub fn get_uint32_interrupt(
        &self,
        index: usize,
        addr: i32,
        reason: InterruptReason,
    ) -> AsynResult<u32> {
        let entry = self.get_entry(index, addr)?;
        if entry.param_type != ParamType::UInt32Digital {
            return Err(AsynError::TypeMismatch {
                expected: "UInt32Digital",
                actual: entry.value.type_name(),
            });
        }
        Ok(match reason {
            InterruptReason::ZeroToOne => entry.uint32_rising_mask,
            InterruptReason::OneToZero => entry.uint32_falling_mask,
            InterruptReason::Both => entry.uint32_rising_mask | entry.uint32_falling_mask,
        })
    }

    // --- Array getters/setters ---

    pub fn get_float64_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[f64]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Float64Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Float64Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_float64_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[f64]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Float64Array(_)) {
            entry.value = ParamValue::Float64Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Float64Array",
                actual: entry.value.type_name(),
            })
        }
    }

    pub fn get_int32_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[i32]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Int32Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Int32Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_int32_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[i32]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Int32Array(_)) {
            entry.value = ParamValue::Int32Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Int32Array",
                actual: entry.value.type_name(),
            })
        }
    }

    pub fn get_int8_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[i8]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Int8Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Int8Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_int8_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[i8]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Int8Array(_)) {
            entry.value = ParamValue::Int8Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Int8Array",
                actual: entry.value.type_name(),
            })
        }
    }

    pub fn get_int16_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[i16]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Int16Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Int16Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_int16_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[i16]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Int16Array(_)) {
            entry.value = ParamValue::Int16Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Int16Array",
                actual: entry.value.type_name(),
            })
        }
    }

    pub fn get_int64_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[i64]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Int64Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Int64Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_int64_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[i64]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Int64Array(_)) {
            entry.value = ParamValue::Int64Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Int64Array",
                actual: entry.value.type_name(),
            })
        }
    }

    pub fn get_float32_array(&self, index: usize, addr: i32) -> AsynResult<Arc<[f32]>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::Float32Array(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "Float32Array",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_float32_array(
        &mut self,
        index: usize,
        addr: i32,
        data: impl Into<Arc<[f32]>>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::Float32Array(_)) {
            entry.value = ParamValue::Float32Array(data.into());
            flags.set(index);
            entry.defined = true;
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "Float32Array",
                actual: entry.value.type_name(),
            })
        }
    }

    // --- Enum getters/setters ---

    pub fn get_enum(&self, index: usize, addr: i32) -> AsynResult<(usize, Arc<[EnumEntry]>)> {
        self.get_entry(index, addr)?.value.as_enum()
    }

    pub fn set_enum_index(&mut self, index: usize, addr: i32, value: usize) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::Enum {
            ref choices,
            index: ref mut idx,
        } = entry.value
        {
            if value >= choices.len() {
                return Err(AsynError::Status {
                    status: AsynStatus::Error,
                    message: format!("enum index {value} out of range (0..{})", choices.len()),
                });
            }
            // C parity: enum index is stored through paramVal::setInteger,
            // which gates on `!isDefined() || data != value` — a first set
            // to index 0 (the default) must still flip `defined`.
            if !entry.defined || *idx != value {
                *idx = value;
                flags.set(index);
                entry.defined = true;
            }
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "Enum",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    pub fn set_enum_choices(
        &mut self,
        index: usize,
        addr: i32,
        choices: Arc<[EnumEntry]>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if let ParamValue::Enum {
            index: ref mut idx,
            choices: ref mut ch,
        } = entry.value
        {
            *ch = choices;
            // Reset index if out of range
            if *idx >= ch.len() {
                *idx = 0;
            }
            flags.set(index);
            entry.defined = true;
        } else {
            return Err(AsynError::TypeMismatch {
                expected: "Enum",
                actual: entry.value.type_name(),
            });
        }
        Ok(())
    }

    // --- GenericPointer getters/setters ---

    pub fn get_generic_pointer(
        &self,
        index: usize,
        addr: i32,
    ) -> AsynResult<Arc<dyn Any + Send + Sync>> {
        match &self.get_entry(index, addr)?.value {
            ParamValue::GenericPointer(v) => Ok(v.clone()),
            other => Err(AsynError::TypeMismatch {
                expected: "GenericPointer",
                actual: other.type_name(),
            }),
        }
    }

    pub fn set_generic_pointer(
        &mut self,
        index: usize,
        addr: i32,
        value: Arc<dyn Any + Send + Sync>,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if matches!(entry.value, ParamValue::GenericPointer(_)) {
            entry.value = ParamValue::GenericPointer(value);
            flags.set(index);
            entry.defined = true; // Any is not comparable
            Ok(())
        } else {
            Err(AsynError::TypeMismatch {
                expected: "GenericPointer",
                actual: entry.value.type_name(),
            })
        }
    }

    /// Store a value of **any** parameter type — the single owner of the
    /// "set a parameter from a `ParamValue`" dispatch.
    ///
    /// Every caller that holds a value whose type is only known at runtime (the
    /// port actor applying a [`crate::request::ParamSetValue`], above all) goes
    /// through this instead of re-enumerating the type set at the call site. The
    /// match is exhaustive, so a new [`ParamValue`] variant is a compile error
    /// here rather than a value that silently never reaches the store.
    ///
    /// `UInt32Digital` is stored with a full write mask and no forced interrupt
    /// bits; use [`Self::set_uint32`] directly for C `setUIntDigitalParam`'s
    /// masked set.
    pub(crate) fn set_value(
        &mut self,
        index: usize,
        addr: i32,
        value: ParamValue,
    ) -> AsynResult<()> {
        let type_name = value.type_name();
        match value {
            ParamValue::Int32(v) => self.set_int32(index, addr, v),
            ParamValue::Int64(v) => self.set_int64(index, addr, v),
            ParamValue::Float64(v) => self.set_float64(index, addr, v),
            ParamValue::Octet(s) => self.store_octet(index, addr, &s, Some(s.clone())),
            ParamValue::UInt32Digital(v) => self.set_uint32(index, addr, v, u32::MAX, 0),
            ParamValue::Int8Array(a) => self.set_int8_array(index, addr, a.to_vec()),
            ParamValue::Int16Array(a) => self.set_int16_array(index, addr, a.to_vec()),
            ParamValue::Int32Array(a) => self.set_int32_array(index, addr, a.to_vec()),
            ParamValue::Int64Array(a) => self.set_int64_array(index, addr, a.to_vec()),
            ParamValue::Float32Array(a) => self.set_float32_array(index, addr, a.to_vec()),
            ParamValue::Float64Array(a) => self.set_float64_array(index, addr, a.to_vec()),
            ParamValue::Enum {
                index: idx,
                choices,
            } => {
                // Choices first — `set_enum_choices` clamps the index to the new
                // table, so setting the index afterwards is what sticks. An empty
                // table means "index only", leaving the parameter's own choices.
                if !choices.is_empty() {
                    self.set_enum_choices(index, addr, choices)?;
                }
                self.set_enum_index(index, addr, idx)
            }
            ParamValue::GenericPointer(p) => self.set_generic_pointer(index, addr, p),
            // `UInt64`/`UInt64Array` are declared in `ParamValue`/`ParamType` but
            // the store has no setter *or* getter for them (they are a Rust
            // extension with no upstream asyn interface — see
            // `interfaces::InterfaceType::UInt64`), so there is no store state a
            // caller could reach through them. Refuse loudly rather than pretend
            // the value landed.
            ParamValue::UInt64(_) | ParamValue::UInt64Array(_) => Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("{type_name} parameters have no store accessor; nothing to set"),
            }),
            ParamValue::Undefined => Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "cannot set a parameter to Undefined".into(),
            }),
        }
    }

    /// Check if a parameter has been explicitly set (C parity: valueDefined).
    pub fn is_param_defined(&self, index: usize, addr: i32) -> AsynResult<bool> {
        Ok(self.get_entry(index, addr)?.defined)
    }

    // --- Status ---

    /// C `paramList::setStatus` (asynPortDriver.cpp:420-426).
    pub(crate) fn set_status(
        &mut self,
        index: usize,
        addr: i32,
        status: AsynStatus,
    ) -> AsynResult<()> {
        self.set_status_field(index, addr, |e| {
            std::mem::replace(&mut e.status, status) != status
        })
    }

    /// C `paramList::setAlarmStatus` (asynPortDriver.cpp:443-449).
    pub(crate) fn set_alarm_status(
        &mut self,
        index: usize,
        addr: i32,
        alarm_status: u16,
    ) -> AsynResult<()> {
        self.set_status_field(index, addr, |e| {
            std::mem::replace(&mut e.alarm_status, alarm_status) != alarm_status
        })
    }

    /// C `paramList::setAlarmSeverity` (asynPortDriver.cpp:466-472).
    pub(crate) fn set_alarm_severity(
        &mut self,
        index: usize,
        addr: i32,
        alarm_severity: u16,
    ) -> AsynResult<()> {
        self.set_status_field(index, addr, |e| {
            std::mem::replace(&mut e.alarm_severity, alarm_severity) != alarm_severity
        })
    }

    /// C paramVal::setStatus / setAlarmStatus / setAlarmSeverity
    /// (paramVal.cpp:71-104): a field that changes marks the param for the
    /// next callParamCallbacks, value untouched, and forces the full
    /// UInt32Digital callback mask so every subscriber bit fires.
    fn set_status_field(
        &mut self,
        index: usize,
        addr: i32,
        set: impl FnOnce(&mut ParamEntry) -> bool,
    ) -> AsynResult<()> {
        let (entry, flags) = self.entry_flags_mut(index, addr)?;
        if set(entry) {
            flags.set(index);
            if entry.param_type == ParamType::UInt32Digital {
                entry.uint32_interrupt_mask = 0xFFFF_FFFF;
            }
        }
        Ok(())
    }

    pub fn get_param_status(&self, index: usize, addr: i32) -> AsynResult<(AsynStatus, u16, u16)> {
        let entry = self.get_entry(index, addr)?;
        Ok((entry.status, entry.alarm_status, entry.alarm_severity))
    }

    // --- Change tracking ---

    /// Clear the changed flag for a single parameter. Returns true if it was changed.
    pub fn take_changed_single(&mut self, index: usize, addr: i32) -> AsynResult<bool> {
        self.get_entry(index, addr)?;
        let a = self.validate_addr(addr)?;
        let list = &mut self.flags[a].0;
        Ok(match list.iter().position(|&i| i == index) {
            Some(at) => {
                list.remove(at);
                true
            }
            None => false,
        })
    }

    /// Mark a parameter as changed without modifying its value.
    /// Useful for triggering I/O Intr on params whose data is served via
    /// read_*_array overrides rather than the param cache.
    pub fn mark_changed(&mut self, index: usize, addr: i32) -> AsynResult<()> {
        let (_, flags) = self.entry_flags_mut(index, addr)?;
        flags.set(index);
        Ok(())
    }

    /// Returns indices of parameters whose values changed since last call, in
    /// the order they were first set, then clears flags.
    ///
    /// Allocates the list; the flush path walks the flags with
    /// [`flush_changed`](Self::flush_changed) instead.
    pub fn take_changed(&mut self, addr: i32) -> AsynResult<Vec<usize>> {
        let a = self.validate_addr(addr)?;
        let list = &mut self.flags[a].0;
        let taken = list.clone();
        list.clear();
        Ok(taken)
    }

    /// C `paramList::callCallbacks` (asynPortDriver.cpp:833-873): call `step`
    /// for every changed parameter at `addr` in the order they were first set
    /// (:841-843 walks `flags`, which `setFlag` appends to once per index,
    /// :107-116), then clear every changed flag (:871). Allocates nothing —
    /// the flush runs under a synchronous port's hold.
    ///
    /// `step` returns `Ok(true)` when it fired a callback, `Ok(false)` when it
    /// skipped the parameter (C's `!isDefined() → continue`, which leaves the
    /// status alone). A callback's error only overwrites the status and the
    /// walk continues (:841-866); the last status is what is returned (:872).
    /// Only a bad parameter index (C `ParamListInvalidIndex`, :868-870)
    /// returns early, and then no flag is cleared.
    pub fn flush_changed(
        &mut self,
        addr: i32,
        mut step: impl FnMut(&mut ParamList, usize) -> AsynResult<bool>,
    ) -> AsynResult<()> {
        let a = self.validate_addr(addr)?;
        let mut status = Ok(());
        // Index-addressed, not iterated: a step may set a parameter, which
        // appends to the list being walked (C's `flags.size()` is re-read).
        let mut k = 0;
        while k < self.flags[a].0.len() {
            let i = self.flags[a].0[k];
            k += 1;
            match step(self, i) {
                Ok(true) => status = Ok(()),
                Ok(false) => {}
                Err(e @ AsynError::ParamIndexOutOfRange(_)) => return Err(e),
                Err(e) => status = Err(e),
            }
        }
        self.flags[a].0.clear();
        status
    }

    /// C `getNumParams()` (asynPortDriver.cpp:1017-1020): list 0's count.
    pub fn len(&self) -> usize {
        self.params[0].len()
    }

    pub fn is_empty(&self) -> bool {
        self.params[0].is_empty()
    }

    /// C `paramList::report` (asynPortDriver.cpp:885-892) — the count line, then
    /// every parameter through `ParamEntry::report`.
    ///
    /// C has one `paramList` per address and reports the one it was handed; here
    /// one `ParamList` holds every address's, so the address is the argument. It takes no
    /// detail level because C's does not use it: `paramVal::report` prints the
    /// same line whatever `details` says (paramVal.cpp:296-372), and the only
    /// thing the level decides is *how many* lists are printed — which is
    /// [`crate::port::PortDriverBase::report_params`]'s decision, and stays there.
    pub fn report(&self, out: &mut dyn std::fmt::Write, addr: i32) {
        use std::fmt::Write as _;
        // A port whose `max_addr` outruns its list count (single-device, so every
        // addr collapses onto list 0) reports list 0 again, exactly as C does with
        // its `maxAddr` copies of the same values.
        let a = self.validate_addr(addr).unwrap_or(0);
        let _ = writeln!(out, "Number of parameters is: {}", self.params[a].len());
        for (i, entry) in self.params[a].iter().enumerate() {
            entry.report(out, i);
        }
    }
}

impl ParamEntry {
    /// C `paramVal::report` (paramVal.cpp:296-372) — one line per parameter,
    /// name + type + value + status, *whatever* the detail level. C passes
    /// `details` in and never reads it; the only branch is defined vs undefined.
    fn report(&self, out: &mut dyn std::fmt::Write, id: usize) {
        use std::fmt::Write as _;
        let name = &self.name;
        // C's `asynStatus` is an unadorned enum and `%d` prints its ordinal;
        // [`AsynStatus`] declares the same six in the same order (asynDriver.h:48).
        let status = self.status as i32;

        // C's `switch(type)` has no case for `asynParamGenericPointer`, so it
        // lands in `default:` (paramVal.cpp:368-370) — a pointer parameter has no
        // printable value, and C says so rather than inventing one.
        if self.param_type == ParamType::GenericPointer {
            let _ = writeln!(out, "Parameter {id} is undefined, name={name}");
            return;
        }
        let type_name = c_param_type_name(self.param_type);
        if !self.defined {
            let _ = writeln!(
                out,
                "Parameter {id} type={type_name}, name={name}, value is undefined"
            );
            return;
        }
        match &self.value {
            ParamValue::Int32(v) => {
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value={v}, status={status}"
                );
            }
            ParamValue::Int64(v) => {
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value={v}, status={status}"
                );
            }
            ParamValue::UInt64(v) => {
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value={v}, status={status}"
                );
            }
            // C prints the three masks alongside the value (paramVal.cpp:314-316):
            // a UInt32Digital parameter's callback behaviour is half its state.
            ParamValue::UInt32Digital(v) => {
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value=0x{v:x}, \
                     status={status}, risingMask=0x{:x}, fallingMask=0x{:x}, callbackMask=0x{:x}",
                    self.uint32_rising_mask, self.uint32_falling_mask, self.uint32_interrupt_mask
                );
            }
            ParamValue::Float64(v) => {
                let _ = writeln!(
                    out,
                    // paramVal::report prints a Float64 with `%g` (paramVal.cpp:322).
                    "Parameter {id} type={type_name}, name={name}, value={}, status={status}",
                    CFloat(*v).g()
                );
            }
            ParamValue::Octet(v) => {
                // C prints it with `%s` (asynPortDriver.cpp:2159) — the bytes as
                // text, stopping at nothing this port stores.
                let v = String::from_utf8_lossy(v);
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value={v}, status={status}"
                );
            }
            // C prints the array's data pointer (`%p` over `data.pi8` &c.), not its
            // contents — the report says *that* there is an array and where, and
            // leaves the elements to the record that reads them.
            ParamValue::Int8Array(v) => report_array(out, id, type_name, name, v.as_ptr(), status),
            ParamValue::Int16Array(v) => report_array(out, id, type_name, name, v.as_ptr(), status),
            ParamValue::Int32Array(v) => report_array(out, id, type_name, name, v.as_ptr(), status),
            ParamValue::Int64Array(v) => report_array(out, id, type_name, name, v.as_ptr(), status),
            ParamValue::UInt64Array(v) => {
                report_array(out, id, type_name, name, v.as_ptr(), status)
            }
            ParamValue::Float32Array(v) => {
                report_array(out, id, type_name, name, v.as_ptr(), status)
            }
            ParamValue::Float64Array(v) => {
                report_array(out, id, type_name, name, v.as_ptr(), status)
            }
            ParamValue::Enum { index, .. } => {
                let _ = writeln!(
                    out,
                    "Parameter {id} type={type_name}, name={name}, value={index}, status={status}"
                );
            }
            // C's `asynParamNotDefined` — the type itself is unset, so the
            // `switch` falls to the same `default:` a generic pointer does
            // (paramVal.cpp:368-370).
            ParamValue::Undefined | ParamValue::GenericPointer(_) => {
                let _ = writeln!(out, "Parameter {id} is undefined, name={name}");
            }
        }
    }
}

fn report_array<T>(
    out: &mut dyn std::fmt::Write,
    id: usize,
    type_name: &str,
    name: &str,
    ptr: *const T,
    status: i32,
) {
    use std::fmt::Write as _;
    let _ = writeln!(
        out,
        "Parameter {id} type={type_name}, name={name}, value={ptr:p}, status={status}"
    );
}

/// The type name C's `paramVal::report` prints — note it is *not*
/// `paramVal::typeNames` (`asynParamInt32`, …): the report writes the interface
/// name (`asynInt32`), and calls octet `string` (paramVal.cpp:302-330).
///
/// `UInt64`, `UInt64Array` and `Enum` have no C `paramVal` case — they are this
/// port's extensions (upstream asyn issue #231 for the 64-bit unsigned pair) — so
/// they take the name C would have given them in the same scheme.
fn c_param_type_name(t: ParamType) -> &'static str {
    match t {
        ParamType::Int32 => "asynInt32",
        ParamType::Int64 => "asynInt64",
        ParamType::UInt64 => "asynUInt64",
        ParamType::Float64 => "asynFloat64",
        ParamType::Octet => "string",
        ParamType::UInt32Digital => "asynUInt32Digital",
        ParamType::Int8Array => "asynInt8Array",
        ParamType::Int16Array => "asynInt16Array",
        ParamType::Int32Array => "asynInt32Array",
        ParamType::Int64Array => "asynInt64Array",
        ParamType::UInt64Array => "asynUInt64Array",
        ParamType::Float32Array => "asynFloat32Array",
        ParamType::Float64Array => "asynFloat64Array",
        ParamType::Enum => "asynEnum",
        ParamType::GenericPointer => "asynGenericPointer",
    }
}

/// Flat parameter-group helper — C++ `asynParamSet` equivalent.
///
/// C asyn (`asynPortDriver/asynParamSet.h`) defines:
///
/// ```cpp
/// struct asynParam {
///     const char* name;
///     asynParamType type;
///     int* index;
/// };
/// class asynParamSet {
/// protected:
///     void add(const char* name, asynParamType type, int* index);
/// public:
///     std::vector<asynParam> getParamDefinitions();
/// };
/// ```
///
/// and `asynPortDriver::createParams` (asynPortDriver.cpp:4116-4126)
/// iterates the vector calling `createParam(name, type, index)` so the
/// driver subclass gets its int member back-filled.
///
/// In Rust we cannot stash a `&mut i32` for the duration of the build,
/// so the idiomatic equivalent is "register names + types, then run
/// `create_all` and read back the assigned indices as a Vec keyed by
/// add-order." Callers persist the returned `Vec<usize>` (or wrap it
/// in a domain-specific struct) the same way C++ drivers persist
/// their `int paramIdx` members.
///
/// The structure is intentionally a **flat list** — C asyn has no
/// tree / topology layer for parameter groups; a PVI-style topology
/// layer would be invention rather than compatibility.
#[derive(Default, Debug, Clone)]
pub struct AsynParamSet {
    defs: Vec<(String, ParamType)>,
}

impl AsynParamSet {
    pub fn new() -> Self {
        Self { defs: Vec::new() }
    }

    /// Append a parameter definition. Mirrors C++ `asynParamSet::add`.
    /// Returns the slot index — the position the param will occupy in
    /// the `Vec<usize>` returned by [`Self::create_all`].
    pub fn add(&mut self, name: &str, ty: ParamType) -> usize {
        let slot = self.defs.len();
        self.defs.push((name.to_string(), ty));
        slot
    }

    /// C++ `asynPortDriver::createParams` (asynPortDriver.cpp:4116-4126):
    /// iterate the definitions in registration order, call
    /// `createParam` for each, abort with `asynError` on the first
    /// failure. Returns the assigned indices in the same order as
    /// [`Self::add`] calls so the caller can recover slot→index
    /// without name lookup.
    pub fn create_all(&self, params: &mut ParamList) -> AsynResult<Vec<usize>> {
        let mut indices = Vec::with_capacity(self.defs.len());
        for (name, ty) in &self.defs {
            indices.push(params.create_param(name, *ty)?);
        }
        Ok(indices)
    }

    /// Number of definitions registered. Cheap inspector for tests.
    pub fn len(&self) -> usize {
        self.defs.len()
    }

    pub fn is_empty(&self) -> bool {
        self.defs.is_empty()
    }

    /// Iterate definitions in registration order — read-only view.
    pub fn iter(&self) -> impl Iterator<Item = (&str, ParamType)> {
        self.defs.iter().map(|(n, t)| (n.as_str(), *t))
    }
}

/// `paramVal::report`'s `%g` against glibc's `snprintf("%.*g")`, byte for
/// byte, over raw bit patterns, a full decade sweep and the style boundaries.
///
/// Gated on `target_env = "gnu"`: the assertion is glibc's exact output,
/// and newlib (RTEMS) / musl are not that reference.
#[cfg(all(test, unix, target_env = "gnu"))]
mod libc_g_differential {
    use epics_libcom_rs::cfmt::CFloat;

    /// glibc `printf("%.*g", prec, v)`.
    pub(super) fn libc_g(v: f64, prec: usize) -> String {
        let mut buf = [0u8; 512];
        // SAFETY: `buf` is 512 bytes and `snprintf` is given that length,
        // so it always NUL-terminates within bounds. `%.*g` of an f64 with
        // precision <= 17 never needs more than ~330 bytes.
        let n = unsafe {
            libc::snprintf(
                buf.as_mut_ptr().cast(),
                buf.len(),
                c"%.*g".as_ptr(),
                prec as libc::c_int,
                v,
            )
        };
        assert!(n >= 0 && (n as usize) < buf.len(), "snprintf overflow");
        String::from_utf8(buf[..n as usize].to_vec()).expect("glibc writes ASCII")
    }

    /// xorshift64*, so the sample is identical on every run and every host
    /// without pulling in a PRNG crate.
    pub(super) struct XorShift64(u64);
    impl XorShift64 {
        pub(super) fn new(seed: u64) -> Self {
            Self(seed)
        }
        pub(super) fn next(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            self.0 = x;
            x.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }
    }

    /// Raw bit patterns (so NaN, infinities and subnormals arrive on their
    /// own), a decade sweep across the whole exponent range, and the
    /// boundary values `%g`'s style decision turns on.
    pub(super) fn sample() -> Vec<f64> {
        let mut out = vec![
            0.0,
            -0.0,
            f64::NAN,
            -f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::MIN_POSITIVE,
            f64::from_bits(1),
            f64::MAX,
            f64::MIN,
            1.0 / 3.0,
            0.1 + 0.2,
            // the rounded-exponent boundary: 9.999995 must print as C does
            9.999_995,
            99_999.5,
            999_999.5,
            0.000_099_999_95,
        ];
        for e in -320i32..=308 {
            for m in [1.0_f64, 1.5, 3.3333333, 9.999999, 9.9999995] {
                let v = m * 10f64.powi(e);
                if v.is_finite() {
                    out.push(v);
                    out.push(-v);
                }
            }
        }
        let mut rng = XorShift64::new(0x5EED_1234_ABCD_0001);
        for _ in 0..50_000 {
            out.push(f64::from_bits(rng.next()));
        }
        out
    }

    #[test]
    fn cfloat_g_is_byte_identical_to_glibc() {
        let values = sample();
        let mut checked = 0usize;
        let mut mismatches: Vec<String> = Vec::new();
        // `paramVal::report` prints with plain `%g`, i.e. precision 6.
        for prec in [6usize] {
            for &v in &values {
                let ours = CFloat(v).g().to_string();
                let theirs = libc_g(v, prec);
                checked += 1;
                if ours != theirs && mismatches.len() < 20 {
                    mismatches.push(format!(
                        "%.{prec}g of {v:?} (bits {:#018x}): ours {ours:?} != glibc {theirs:?}",
                        v.to_bits()
                    ));
                }
            }
        }
        assert!(
            mismatches.is_empty(),
            "{} of {checked} samples disagree with glibc:\n{}",
            mismatches.len(),
            mismatches.join("\n")
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// C `createParam(0, ...)` puts the parameter in list 0 alone: other
    /// lists neither find, set nor read it (asynPortDriver.cpp:991-1012,
    /// 1046-1051). A later every-list parameter is appended to each list and
    /// its index is the last list's (:972-982).
    #[test]
    fn a_list_only_parameter_exists_in_its_list_alone() {
        let mut list = ParamList::new(2);
        let own = list
            .create_param_in_list(0, "OWN", ParamType::Int32)
            .unwrap();
        list.set_int32(own, 0, 5).unwrap();
        assert_eq!(list.get_int32(own, 0).unwrap(), 5);
        assert!(matches!(
            list.set_int32(own, 1, 5),
            Err(AsynError::ParamIndexOutOfRange(_))
        ));
        assert!(list.get_int32(own, 1).is_err());
        assert_eq!(list.find_param_in(0, "OWN"), Some(own));
        assert_eq!(list.find_param_in(1, "OWN"), None);
        let all = list.create_param("ALL", ParamType::Int32).unwrap();
        assert_eq!(all, 0);
        assert_eq!(list.find_param_in(0, "ALL"), Some(1));
        assert_eq!(list.find_param_in(1, "ALL"), Some(0));
        assert!(matches!(
            list.create_param_in_list(0, "OWN", ParamType::Int32),
            Err(AsynError::ParamAlreadyExists(_))
        ));
        assert!(matches!(
            list.create_param_in_list(1, "ALL", ParamType::Int32),
            Err(AsynError::ParamAlreadyExists(_))
        ));
        assert!(list.create_param_in_list(2, "X", ParamType::Int32).is_err());
        let mut out = String::new();
        list.report(&mut out, 1);
        assert!(out.starts_with("Number of parameters is: 1\n"), "{out}");
        assert!(!out.contains("OWN"), "{out}");
        assert!(
            out.contains("Parameter 0 type=asynInt32, name=ALL"),
            "{out}"
        );
    }

    /// C's lists are independent (asynPortDriver.cpp:126-138): a name joins a
    /// second list at that list's end, with its own type, and that list's
    /// report numbers it there (:888-891).
    #[test]
    fn a_name_joins_another_list_at_its_end_with_its_own_type() {
        let mut list = ParamList::new(2);
        list.create_param_in_list(0, "X", ParamType::Int32).unwrap();
        list.create_param("Y", ParamType::Int32).unwrap();
        let x1 = list
            .create_param_in_list(1, "X", ParamType::Float64)
            .unwrap();
        assert_eq!(list.find_param_in(0, "X"), Some(0));
        assert_eq!(list.find_param_in(1, "X"), Some(x1));
        assert_eq!(x1, 1);
        list.set_int32(0, 0, 3).unwrap();
        list.set_float64(x1, 1, 2.5).unwrap();
        assert_eq!(list.get_float64(x1, 1).unwrap(), 2.5);
        let mut out = String::new();
        list.report(&mut out, 1);
        assert!(out.starts_with("Number of parameters is: 2\n"), "{out}");
        assert!(out.contains("Parameter 0 type=asynInt32, name=Y"), "{out}");
        assert!(
            out.contains("Parameter 1 type=asynFloat64, name=X"),
            "{out}"
        );
    }

    /// C repeats `createParam(list, ...)` for several lists
    /// (omsMAXvEncFunc.cpp:71-72); each named list then has the parameter.
    #[test]
    fn a_name_created_in_two_lists_exists_in_both_alone() {
        let mut list = ParamList::new(3);
        let a = list
            .create_param_in_list(0, "AUX_ENC_POSITION", ParamType::Float64)
            .unwrap();
        let b = list
            .create_param_in_list(1, "AUX_ENC_POSITION", ParamType::Float64)
            .unwrap();
        assert_eq!(list.find_param_in(0, "AUX_ENC_POSITION"), Some(a));
        assert_eq!(list.find_param_in(1, "AUX_ENC_POSITION"), Some(b));
        assert_eq!(list.find_param_in(2, "AUX_ENC_POSITION"), None);
    }

    /// C `%g` (paramVal.cpp:322 prints a Float64 with it): six significant
    /// digits, `%e` form when the decimal exponent is < -4 or >= 6, trailing
    /// zeros stripped, two-digit signed exponent. One case per boundary of that
    /// rule — Rust's own `{}` matches none of them.
    #[test]
    fn format_g_matches_c_printf_g() {
        for (v, expect) in [
            (0.0f64, "0"),
            (7.0, "7"),
            (0.1 + 0.2, "0.3"),
            (1.5, "1.5"),
            // Six significant digits, then the trailing zeros go.
            (1.0 / 3.0, "0.333333"),
            (123456.0, "123456"),
            // exp == 6 → the %e form starts here.
            (1234567.0, "1.23457e+06"),
            // exp == -4 is still the %f form; -5 is not.
            (0.000123456789, "0.000123457"),
            (0.0000123456789, "1.23457e-05"),
            (-2.5e-9, "-2.5e-09"),
            (f64::INFINITY, "inf"),
            (f64::NAN, "nan"),
        ] {
            assert_eq!(CFloat(v).g().to_string(), expect, "%g of {v}");
        }
    }

    #[test]
    fn test_create_and_find() {
        let mut pl = ParamList::new(1);
        let i0 = pl.create_param("TEMP", ParamType::Float64).unwrap();
        let i1 = pl.create_param("COUNT", ParamType::Int32).unwrap();
        assert_eq!(i0, 0);
        assert_eq!(i1, 1);
        assert_eq!(pl.find_param("TEMP"), Some(0));
        assert_eq!(pl.find_param("COUNT"), Some(1));
        assert_eq!(pl.find_param("NOPE"), None);
        assert!(matches!(
            pl.create_param("TEMP", ParamType::Float64),
            Err(AsynError::ParamAlreadyExists(_))
        ));
    }

    #[test]
    fn test_create_param_duplicate_returns_already_exists() {
        // C parity: paramList::createParam (asynPortDriver.cpp:130) refuses a
        // name the list has with `asynParamAlreadyExists`.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        assert_eq!(idx, 0);
        match pl.create_param("VAL", ParamType::Int32) {
            Err(AsynError::ParamAlreadyExists(name)) => assert_eq!(name, "VAL"),
            other => panic!("expected ParamAlreadyExists, got {other:?}"),
        }
    }

    #[test]
    fn test_create_param_distinct_names_succeed() {
        let mut pl = ParamList::new(1);
        let a = pl.create_param("A", ParamType::Int32).unwrap();
        let b = pl.create_param("B", ParamType::Float64).unwrap();
        assert_eq!(a, 0);
        assert_eq!(b, 1);
        assert_eq!(pl.find_param("A"), Some(0));
        assert_eq!(pl.find_param("B"), Some(1));
    }

    /// C `findParam` compares with `epicsStrCaseCmp`: ASCII case only.
    #[test]
    fn a_name_is_found_in_any_ascii_case_and_keeps_its_spelling() {
        let mut pl = ParamList::new(2);
        pl.create_param_in_list(1, "Only_One", ParamType::Int32)
            .unwrap();
        let i = pl
            .create_param_in_list(0, "Motor_É", ParamType::Int32)
            .unwrap();
        for name in ["Motor_É", "MOTOR_É", "motor_É"] {
            assert_eq!(pl.find_param(name), Some(i), "{name}");
            assert_eq!(pl.find_param_in(0, name), Some(i), "{name}");
            assert_eq!(pl.find_param_in(1, name), None, "{name}");
        }
        assert_eq!(pl.find_param("Motor_é"), None);
        assert_eq!(pl.find_param("Motor-É"), None);
        assert_eq!(pl.find_param("ONLY_ONE"), None);
        assert_eq!(pl.find_param_in(1, "ONLY_ONE"), Some(0));
        assert_eq!(pl.param_name(i), Some("Motor_É"));
        let mut out = String::new();
        pl.report(&mut out, 0);
        assert!(out.contains("name=Motor_É"), "{out}");
    }

    #[test]
    fn of_names_that_differ_in_case_the_exact_one_is_found_then_the_first() {
        let mut pl = ParamList::new(1);
        let ids = ["Other", "Topic", "TOPIC", "topic"]
            .map(|n| pl.create_param(n, ParamType::Int32).unwrap());
        assert_eq!(ids, [0, 1, 2, 3]);
        for (name, index) in [("Topic", 1), ("TOPIC", 2), ("topic", 3), ("tOPIC", 1)] {
            assert_eq!(pl.find_param(name), Some(index), "{name}");
        }
        for name in ["Topic", "TOPIC", "topic"] {
            match pl.create_param(name, ParamType::Int32) {
                Err(AsynError::ParamAlreadyExists(refused)) => assert_eq!(refused, name),
                other => panic!("{name}: {other:?}"),
            }
        }
    }

    #[test]
    fn test_uint32_set_get_clear_interrupt_masks() {
        // C parity: paramList::setUInt32Interrupt /
        // paramList::clearUInt32Interrupt / paramList::getUInt32Interrupt
        // at asynPortDriver.cpp:480-535. ZeroToOne writes the rising
        // mask only; OneToZero writes the falling mask only; Both
        // overwrites them together. clear strips bits from BOTH
        // masks. get(Both) returns rising | falling.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("BITS", ParamType::UInt32Digital).unwrap();

        pl.set_uint32_interrupt(idx, 0, 0xF0, InterruptReason::ZeroToOne)
            .unwrap();
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::ZeroToOne)
                .unwrap(),
            0xF0
        );
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::OneToZero)
                .unwrap(),
            0x00
        );

        pl.set_uint32_interrupt(idx, 0, 0x0F, InterruptReason::OneToZero)
            .unwrap();
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::Both)
                .unwrap(),
            0xFF
        );

        // clear strips from both masks.
        pl.clear_uint32_interrupt(idx, 0, 0x10).unwrap();
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::ZeroToOne)
                .unwrap(),
            0xE0
        );
        // No falling bit at 0x10 to begin with; clear is a no-op there.
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::OneToZero)
                .unwrap(),
            0x0F
        );

        // Both overwrites symmetric.
        pl.set_uint32_interrupt(idx, 0, 0xAA, InterruptReason::Both)
            .unwrap();
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::ZeroToOne)
                .unwrap(),
            0xAA
        );
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::OneToZero)
                .unwrap(),
            0xAA
        );
        assert_eq!(
            pl.get_uint32_interrupt(idx, 0, InterruptReason::Both)
                .unwrap(),
            0xAA
        );
    }

    #[test]
    fn test_uint32_interrupt_type_mismatch_rejects_non_uint32() {
        // C parity: setUInt32Interrupt/getUInt32Interrupt/clearUInt32Interrupt
        // return `asynParamWrongType` when called on a non-UInt32Digital
        // param (asynPortDriver.cpp:483/507/522).
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        match pl.set_uint32_interrupt(idx, 0, 0xFF, InterruptReason::Both) {
            Err(AsynError::TypeMismatch { expected, .. }) => {
                assert_eq!(expected, "UInt32Digital")
            }
            other => panic!("expected TypeMismatch, got {other:?}"),
        }
        match pl.clear_uint32_interrupt(idx, 0, 0xFF) {
            Err(AsynError::TypeMismatch { .. }) => {}
            other => panic!("expected TypeMismatch, got {other:?}"),
        }
        match pl.get_uint32_interrupt(idx, 0, InterruptReason::Both) {
            Err(AsynError::TypeMismatch { .. }) => {}
            other => panic!("expected TypeMismatch, got {other:?}"),
        }
    }

    #[test]
    fn test_get_set_int32() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        pl.set_int32(idx, 0, 42).unwrap();
        assert_eq!(pl.get_int32(idx, 0).unwrap(), 42);
    }

    #[test]
    fn test_get_set_float64() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("TEMP", ParamType::Float64).unwrap();
        pl.set_float64(idx, 0, 3.14).unwrap();
        assert!((pl.get_float64(idx, 0).unwrap() - 3.14).abs() < 1e-10);
    }

    /// C stores an octet parameter as `char *sval` (`paramVal.h`), so the byte
    /// a device sent is the byte `getStringParam` returns. Nothing in that path
    /// is text, and an embedded NUL or a lone `0x80` has to survive it.
    #[test]
    fn an_octet_parameter_round_trips_a_non_utf8_byte() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MSG", ParamType::Octet).unwrap();
        pl.set_string(idx, 0, vec![0x80, 0x00, 0xfe, 0xff]).unwrap();
        assert_eq!(pl.get_string(idx, 0).unwrap(), &[0x80, 0x00, 0xfe, 0xff]);
    }

    #[test]
    fn test_get_set_string() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MSG", ParamType::Octet).unwrap();
        pl.set_string(idx, 0, "hello").unwrap();
        assert_eq!(pl.get_string(idx, 0).unwrap(), b"hello");
    }

    #[test]
    fn test_get_set_uint32_mask() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("BITS", ParamType::UInt32Digital).unwrap();
        pl.set_uint32(idx, 0, 0xFF, 0x0F, 0).unwrap();
        assert_eq!(pl.get_uint32(idx, 0).unwrap(), 0x0F);
        pl.set_uint32(idx, 0, 0xFF, 0xF0, 0).unwrap();
        assert_eq!(pl.get_uint32(idx, 0).unwrap(), 0xFF);
    }

    #[test]
    fn test_multi_addr_isolation() {
        let mut pl = ParamList::new(3);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        pl.set_int32(idx, 0, 10).unwrap();
        pl.set_int32(idx, 1, 20).unwrap();
        pl.set_int32(idx, 2, 30).unwrap();
        assert_eq!(pl.get_int32(idx, 0).unwrap(), 10);
        assert_eq!(pl.get_int32(idx, 1).unwrap(), 20);
        assert_eq!(pl.get_int32(idx, 2).unwrap(), 30);
    }

    /// One case per boundary of C's `getAddress` rule
    /// (asynPortDriver.cpp:1905-1913), on a port with more than one list so
    /// the sentinel and the range check are separable.
    #[test]
    fn test_addr_out_of_range() {
        let pl = ParamList::new(2);
        // -1 is the asynManager "no device" sentinel and becomes list 0; C
        // rewrites it before the range check, so it is not out of range.
        assert_eq!(pl.validate_addr(-1).unwrap(), 0);
        // Only -1 is rewritten. Any other negative fails the same check.
        assert!(pl.validate_addr(-2).is_err());
        assert_eq!(pl.validate_addr(0).unwrap(), 0);
        assert_eq!(pl.validate_addr(1).unwrap(), 1);
        assert!(pl.validate_addr(2).is_err());
    }

    /// The same rule on a one-list port: C gives it `maxAddr == 1` rather than
    /// a second rule, so 0 and the sentinel reach the list and everything else
    /// is refused — where the flag-selected rule silently served list 0.
    #[test]
    fn test_addr_normalize_single_device() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int32).unwrap();
        pl.set_int32(idx, 0, 99).unwrap();
        assert_eq!(pl.get_int32(idx, -1).unwrap(), 99);
        assert_eq!(pl.get_int32(idx, 0).unwrap(), 99);
        let e = pl.get_int32(idx, 5).unwrap_err();
        assert!(matches!(e, AsynError::ParamInvalidList(5)));
        // C `getParamList` returns asynParamInvalidList (asynDriver.h:61).
        assert_eq!(e.c_status_code(), 11);
    }

    #[test]
    fn test_index_out_of_range() {
        let pl = ParamList::new(1);
        assert!(pl.get_int32(999, 0).is_err());
    }

    #[test]
    fn test_type_mismatch() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        assert!(pl.get_float64(idx, 0).is_err());
        assert!(pl.set_float64(idx, 0, 1.0).is_err());
    }

    #[test]
    fn test_change_tracking() {
        let mut pl = ParamList::new(1);
        let i0 = pl.create_param("A", ParamType::Int32).unwrap();
        let i1 = pl.create_param("B", ParamType::Float64).unwrap();

        pl.set_int32(i0, 0, 1).unwrap();
        pl.set_float64(i1, 0, 2.0).unwrap();

        let changed = pl.take_changed(0).unwrap();
        assert_eq!(changed.len(), 2);
        assert_eq!(changed[0], 0);
        assert_eq!(changed[1], 1);

        // Second call returns empty
        let changed2 = pl.take_changed(0).unwrap();
        assert!(changed2.is_empty());
    }

    #[test]
    fn test_same_value_no_change() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int32).unwrap();
        pl.set_int32(idx, 0, 42).unwrap();
        let _ = pl.take_changed(0).unwrap(); // clear

        // Set same value
        pl.set_int32(idx, 0, 42).unwrap();
        let changed = pl.take_changed(0).unwrap();
        assert!(changed.is_empty());
    }

    #[test]
    fn test_array_params() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("WF", ParamType::Float64Array).unwrap();
        pl.set_float64_array(idx, 0, vec![1.0, 2.0, 3.0]).unwrap();
        let arr = pl.get_float64_array(idx, 0).unwrap();
        assert_eq!(&*arr, &[1.0, 2.0, 3.0]);
    }

    #[test]
    fn test_param_status() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int32).unwrap();
        pl.set_status(idx, 0, AsynStatus::Timeout).unwrap();
        pl.set_alarm_status(idx, 0, 1).unwrap();
        pl.set_alarm_severity(idx, 0, 2).unwrap();
        let (st, as_, sev) = pl.get_param_status(idx, 0).unwrap();
        assert_eq!(st, AsynStatus::Timeout);
        assert_eq!(as_, 1);
        assert_eq!(sev, 2);
    }

    #[test]
    fn test_param_name_and_type() {
        let mut pl = ParamList::new(1);
        pl.create_param("TEMP", ParamType::Float64).unwrap();
        assert_eq!(pl.param_name(0), Some("TEMP"));
        assert_eq!(pl.param_type(0), Some(ParamType::Float64));
        assert_eq!(pl.param_name(99), None);
    }

    #[test]
    fn test_take_changed_returns_indices() {
        let mut pl = ParamList::new(1);
        pl.create_param("A", ParamType::Int32).unwrap();
        pl.create_param("B", ParamType::Float64).unwrap();
        pl.create_param("C", ParamType::Octet).unwrap();

        pl.set_int32(0, 0, 1).unwrap();
        pl.set_string(2, 0, "x").unwrap();

        let changed = pl.take_changed(0).unwrap();
        assert_eq!(changed, vec![0, 2]);
    }

    // --- Enum tests ---

    #[test]
    fn test_enum_default_sentinel() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        let (index, choices) = pl.get_enum(idx, 0).unwrap();
        assert_eq!(index, 0);
        assert_eq!(choices.len(), 1);
        assert_eq!(choices[0].string, "");
        assert_eq!(choices[0].value, 0);
        assert_eq!(choices[0].severity, 0);
    }

    #[test]
    fn test_enum_set_get_index() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        let choices: Arc<[EnumEntry]> = Arc::from(vec![
            EnumEntry {
                string: "Off".into(),
                value: 0,
                severity: 0,
            },
            EnumEntry {
                string: "On".into(),
                value: 1,
                severity: 0,
            },
        ]);
        pl.set_enum_choices(idx, 0, choices).unwrap();
        pl.set_enum_index(idx, 0, 1).unwrap();
        let (index, _) = pl.get_enum(idx, 0).unwrap();
        assert_eq!(index, 1);
    }

    #[test]
    fn test_enum_index_out_of_range() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        // Default has 1 choice (sentinel), so index=1 is out of range
        assert!(pl.set_enum_index(idx, 0, 1).is_err());
    }

    #[test]
    fn test_enum_type_mismatch() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        assert!(pl.get_enum(idx, 0).is_err());
    }

    #[test]
    fn test_enum_choices_update_resets_index() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        let choices: Arc<[EnumEntry]> = Arc::from(vec![
            EnumEntry {
                string: "A".into(),
                value: 0,
                severity: 0,
            },
            EnumEntry {
                string: "B".into(),
                value: 1,
                severity: 0,
            },
            EnumEntry {
                string: "C".into(),
                value: 2,
                severity: 0,
            },
        ]);
        pl.set_enum_choices(idx, 0, choices).unwrap();
        pl.set_enum_index(idx, 0, 2).unwrap();
        // Now shrink choices — index 2 is out of range, should reset to 0
        let new_choices: Arc<[EnumEntry]> = Arc::from(vec![EnumEntry {
            string: "X".into(),
            value: 0,
            severity: 0,
        }]);
        pl.set_enum_choices(idx, 0, new_choices).unwrap();
        let (index, choices) = pl.get_enum(idx, 0).unwrap();
        assert_eq!(index, 0);
        assert_eq!(choices.len(), 1);
    }

    #[test]
    fn test_enum_set_choices_marks_changed() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        let _ = pl.take_changed(0).unwrap(); // clear initial
        let choices: Arc<[EnumEntry]> = Arc::from(vec![EnumEntry {
            string: "A".into(),
            value: 0,
            severity: 0,
        }]);
        pl.set_enum_choices(idx, 0, choices).unwrap();
        let changed = pl.take_changed(0).unwrap();
        assert!(changed.contains(&idx));
    }

    // --- GenericPointer tests ---

    #[test]
    fn test_generic_pointer_default() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("PTR", ParamType::GenericPointer).unwrap();
        let val = pl.get_generic_pointer(idx, 0).unwrap();
        assert!(val.downcast_ref::<()>().is_some());
    }

    #[test]
    fn test_generic_pointer_set_get_downcast() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("PTR", ParamType::GenericPointer).unwrap();
        let data: Arc<dyn Any + Send + Sync> = Arc::new(42i32);
        pl.set_generic_pointer(idx, 0, data).unwrap();
        let val = pl.get_generic_pointer(idx, 0).unwrap();
        assert_eq!(*val.downcast_ref::<i32>().unwrap(), 42);
    }

    #[test]
    fn test_generic_pointer_downcast_wrong_type() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("PTR", ParamType::GenericPointer).unwrap();
        let data: Arc<dyn Any + Send + Sync> = Arc::new(42i32);
        pl.set_generic_pointer(idx, 0, data).unwrap();
        let val = pl.get_generic_pointer(idx, 0).unwrap();
        assert!(val.downcast_ref::<String>().is_none());
    }

    #[test]
    fn test_generic_pointer_type_mismatch() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("VAL", ParamType::Int32).unwrap();
        assert!(pl.get_generic_pointer(idx, 0).is_err());
    }

    #[test]
    fn test_generic_pointer_debug_shows_type_id() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("PTR", ParamType::GenericPointer).unwrap();
        let data: Arc<dyn Any + Send + Sync> = Arc::new(vec![1, 2, 3]);
        pl.set_generic_pointer(idx, 0, data).unwrap();
        let val = pl.get_value(idx, 0).unwrap();
        let s = format!("{val:?}");
        assert!(s.contains("GenericPointer"));
        assert!(s.contains("TypeId"));
    }

    // --- Int64 tests ---

    #[test]
    fn test_get_set_int64() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("BIG", ParamType::Int64).unwrap();
        pl.set_int64(idx, 0, i64::MAX).unwrap();
        assert_eq!(pl.get_int64(idx, 0).unwrap(), i64::MAX);
    }

    #[test]
    fn test_int64_type_mismatch() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int32).unwrap();
        assert!(pl.get_int64(idx, 0).is_err());
        assert!(pl.set_int64(idx, 0, 1).is_err());
    }

    #[test]
    fn test_int64_same_value_no_change() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int64).unwrap();
        pl.set_int64(idx, 0, 42).unwrap();
        let _ = pl.take_changed(0).unwrap();
        pl.set_int64(idx, 0, 42).unwrap();
        let changed = pl.take_changed(0).unwrap();
        assert!(changed.is_empty());
    }

    #[test]
    fn test_int64_change_tracking() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int64).unwrap();
        pl.set_int64(idx, 0, 100).unwrap();
        let changed = pl.take_changed(0).unwrap();
        assert_eq!(changed, vec![idx]);
    }

    // --- AsynParamSet (C++ asynParamSet equivalent) ---

    #[test]
    fn asyn_param_set_add_returns_slot_index_in_order() {
        let mut set = AsynParamSet::new();
        // C++ `add()` returns void; we expose the slot index so a
        // Rust caller can recover indices via the Vec returned by
        // create_all(). Order matters: registration order == slot
        // order == result-Vec order.
        assert_eq!(set.add("Temperature", ParamType::Float64), 0);
        assert_eq!(set.add("Status", ParamType::Int32), 1);
        assert_eq!(set.add("Tag", ParamType::Octet), 2);
        assert_eq!(set.len(), 3);
    }

    #[test]
    fn asyn_param_set_create_all_assigns_indices_in_order() {
        let mut set = AsynParamSet::new();
        let temp_slot = set.add("Temperature", ParamType::Float64);
        let status_slot = set.add("Status", ParamType::Int32);
        let tag_slot = set.add("Tag", ParamType::Octet);

        let mut pl = ParamList::new(1);
        let indices = set.create_all(&mut pl).unwrap();
        assert_eq!(indices.len(), 3);
        assert_eq!(indices[temp_slot], 0);
        assert_eq!(indices[status_slot], 1);
        assert_eq!(indices[tag_slot], 2);
        // ParamList agrees on the names.
        assert_eq!(pl.find_param("Temperature"), Some(0));
        assert_eq!(pl.find_param("Status"), Some(1));
        assert_eq!(pl.find_param("Tag"), Some(2));
    }

    #[test]
    fn asyn_param_set_iter_preserves_registration_order() {
        let mut set = AsynParamSet::new();
        set.add("A", ParamType::Int32);
        set.add("B", ParamType::Float64);
        set.add("C", ParamType::Octet);
        let names: Vec<&str> = set.iter().map(|(n, _)| n).collect();
        assert_eq!(names, vec!["A", "B", "C"]);
    }

    #[test]
    fn asyn_param_set_empty_create_all_is_noop() {
        let set = AsynParamSet::new();
        let mut pl = ParamList::new(1);
        let idx = set.create_all(&mut pl).unwrap();
        assert!(idx.is_empty());
        assert!(pl.is_empty());
    }

    #[test]
    fn asyn_param_set_duplicate_name_aborts() {
        // C createParams stops at the first refused createParam
        // (asynPortDriver.cpp:4116-4126).
        let mut set = AsynParamSet::new();
        set.add("X", ParamType::Int32);
        set.add("X", ParamType::Int32);
        let mut pl = ParamList::new(1);
        assert!(matches!(
            set.create_all(&mut pl),
            Err(AsynError::ParamAlreadyExists(_))
        ));
    }

    // ------------------------------------------------------------------
    // C-parity tests for asynParamUndefined. The setters flip `defined` on
    // a first set even when the value equals the type default
    // (C `paramVal::setInteger/setDouble/setString/setUInt32`).
    // ------------------------------------------------------------------

    #[test]
    fn get_int32_undefined_returns_param_undefined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::Int32).unwrap();
        let err = pl.get_int32(idx, 0).unwrap_err();
        assert!(matches!(err, AsynError::ParamUndefined(i) if i == idx));
        pl.set_int32(idx, 0, 7).unwrap();
        assert_eq!(pl.get_int32(idx, 0).unwrap(), 7);
    }

    #[test]
    fn get_float64_undefined_returns_param_undefined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::Float64).unwrap();
        assert!(matches!(
            pl.get_float64(idx, 0).unwrap_err(),
            AsynError::ParamUndefined(i) if i == idx
        ));
    }

    #[test]
    fn get_int64_undefined_returns_param_undefined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::Int64).unwrap();
        assert!(matches!(
            pl.get_int64(idx, 0).unwrap_err(),
            AsynError::ParamUndefined(i) if i == idx
        ));
    }

    #[test]
    fn get_uint32_undefined_returns_param_undefined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::UInt32Digital).unwrap();
        assert!(matches!(
            pl.get_uint32(idx, 0).unwrap_err(),
            AsynError::ParamUndefined(i) if i == idx
        ));
    }

    #[test]
    fn get_string_undefined_returns_param_undefined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::Octet).unwrap();
        assert!(matches!(
            pl.get_string(idx, 0).unwrap_err(),
            AsynError::ParamUndefined(i) if i == idx
        ));
    }

    #[test]
    fn get_checks_type_before_undefined_c_parity() {
        // C parity: paramVal::getInteger throws ParamValWrongType before
        // ParamValNotDefined (paramVal.cpp:147-154). Reading a Float64
        // param via get_int32 on a never-set entry must surface
        // TypeMismatch, not ParamUndefined.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("F", ParamType::Float64).unwrap();
        assert!(matches!(
            pl.get_int32(idx, 0).unwrap_err(),
            AsynError::TypeMismatch {
                expected: "Int32",
                ..
            }
        ));
    }

    #[test]
    fn set_int32_first_write_with_default_value_flips_defined() {
        // C parity: paramVal::setInteger checks `!isDefined() || value != old`
        // so writing `0` to a fresh Int32 still flips defined+value_changed.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Int32).unwrap();
        assert!(!pl.is_param_defined(idx, 0).unwrap());
        pl.set_int32(idx, 0, 0).unwrap();
        assert!(pl.is_param_defined(idx, 0).unwrap());
        assert!(pl.take_changed_single(idx, 0).unwrap());
        assert_eq!(pl.get_int32(idx, 0).unwrap(), 0);
    }

    #[test]
    fn set_float64_first_write_with_default_value_flips_defined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Float64).unwrap();
        pl.set_float64(idx, 0, 0.0).unwrap();
        assert!(pl.is_param_defined(idx, 0).unwrap());
        assert_eq!(pl.get_float64(idx, 0).unwrap(), 0.0);
    }

    #[test]
    fn set_uint32_first_write_zero_mask_zero_flips_defined() {
        // C parity: paramVal::setUInt32 (paramVal.cpp:200-208) flips
        // defined+value_changed on the first set even when the resulting
        // value is 0 — driver code commonly does `setUIntDigitalParam(idx, 0, mask)`
        // to publish an initial zero state and expects the callback to fire.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::UInt32Digital).unwrap();
        pl.set_uint32(idx, 0, 0, 0xFFFF, 0).unwrap();
        assert!(pl.is_param_defined(idx, 0).unwrap());
        assert!(pl.take_changed_single(idx, 0).unwrap());
        assert_eq!(pl.get_uint32(idx, 0).unwrap(), 0);
    }

    #[test]
    fn set_string_first_write_empty_flips_defined() {
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("V", ParamType::Octet).unwrap();
        pl.set_string(idx, 0, Vec::new()).unwrap();
        assert!(pl.is_param_defined(idx, 0).unwrap());
        assert_eq!(pl.get_string(idx, 0).unwrap(), b"");
    }

    #[test]
    fn set_enum_index_first_write_to_default_index_flips_defined() {
        // C parity: enum index is stored through paramVal::setInteger,
        // which gates on `!isDefined() || data != value` — a first set
        // to index 0 (the type default) must still flip defined and
        // value_changed so the initial selection fires its I/O Intr.
        // A freshly created Enum param carries one sentinel choice and
        // is undefined; set_enum_index(.., 0) must define it.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("MODE", ParamType::Enum).unwrap();
        assert!(!pl.is_param_defined(idx, 0).unwrap());
        pl.set_enum_index(idx, 0, 0).unwrap();
        assert!(pl.is_param_defined(idx, 0).unwrap());
        assert!(pl.take_changed_single(idx, 0).unwrap());
    }

    #[test]
    fn set_param_status_only_change_marks_value_changed() {
        // C paramVal::setStatus (paramVal.cpp:71-78) calls setValueChanged()
        // on a status transition with no value change, so the standard
        // setParamStatus() + callParamCallbacks() alarm-push delivers an
        // I/O Intr. The param value itself is never touched here.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("S", ParamType::Int32).unwrap();
        let _ = pl.take_changed(0).unwrap();
        pl.set_status(idx, 0, AsynStatus::Timeout).unwrap();
        let changed = pl.take_changed(0).unwrap();
        assert!(
            changed.contains(&idx),
            "a status-only transition must mark the param value_changed"
        );
    }

    #[test]
    fn set_param_alarm_only_change_marks_value_changed() {
        // C setAlarmStatus / setAlarmSeverity (paramVal.cpp:84-91,97-104)
        // also call setValueChanged() on change — status can stay Success.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("S", ParamType::Float64).unwrap();
        let _ = pl.take_changed(0).unwrap();
        pl.set_alarm_status(idx, 0, 7).unwrap();
        assert!(
            pl.take_changed_single(idx, 0).unwrap(),
            "an alarm-status-only transition must mark the param value_changed"
        );
        pl.set_alarm_severity(idx, 0, 2).unwrap();
        assert!(
            pl.take_changed_single(idx, 0).unwrap(),
            "an alarm-severity-only transition must mark the param value_changed"
        );
    }

    #[test]
    fn set_param_status_change_forces_full_uint32_mask() {
        // C setStatus on a UInt32Digital param forces uInt32CallbackMask =
        // 0xFFFFFFFF (paramVal.cpp:76) so every subscriber bit fires.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::UInt32Digital).unwrap();
        let _ = pl.take_changed(0).unwrap();
        pl.set_status(idx, 0, AsynStatus::Error).unwrap();
        assert!(pl.take_changed_single(idx, 0).unwrap());
        assert_eq!(
            pl.get_uint32_interrupt_mask(idx, 0).unwrap(),
            0xFFFF_FFFF,
            "a UInt32Digital status change must force the full callback mask"
        );
    }

    #[test]
    fn set_uint32_force_interrupt_mask_on_unchanged_value_notifies() {
        // C paramVal::setUInt32 (paramVal.cpp:220-224): a non-zero
        // `interruptMask` ORs those bits into uInt32CallbackMask AND calls
        // setValueChanged() UNCONDITIONALLY — even when the merged value is
        // identical to the stored value. This is the setUIntDigitalParam
        // interruptMask overload (asynPortDriver.cpp:1381): a driver forces
        // an I/O Intr on specific bits without changing the value.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::UInt32Digital).unwrap();
        // Define the param at 0x05 and drain the resulting change + mask.
        pl.set_uint32(idx, 0, 0x05, 0x0F, 0).unwrap();
        let _ = pl.take_changed(0).unwrap();
        let _ = pl.take_uint32_interrupt_mask(idx, 0).unwrap();
        // Re-set the SAME value (no value-bit change) but force bit 0x02.
        pl.set_uint32(idx, 0, 0x05, 0x0F, 0x02).unwrap();
        assert_eq!(
            pl.get_uint32(idx, 0).unwrap(),
            0x05,
            "a forced-interrupt-only set must not change the stored value"
        );
        assert!(
            pl.take_changed(0).unwrap().contains(&idx),
            "a forced interruptMask must mark value_changed even on an unchanged value"
        );
        assert_eq!(
            pl.take_uint32_interrupt_mask(idx, 0).unwrap(),
            0x02,
            "the forced interruptMask bits must land in the callback mask"
        );
    }

    #[test]
    fn set_uint32_accumulates_callback_mask_across_sets() {
        // C `uInt32CallbackMask |= (uival ^ newValue)` (paramVal.cpp:215):
        // two setUInt32 calls before one callParamCallbacks must accumulate
        // the union of changed bits, not keep only the last set's bits.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::UInt32Digital).unwrap();
        pl.set_uint32(idx, 0, 0x01, 0x01, 0).unwrap(); // define + change bit 0
        pl.set_uint32(idx, 0, 0x02, 0x02, 0).unwrap(); // change bit 1
        assert_eq!(
            pl.get_uint32_interrupt_mask(idx, 0).unwrap(),
            0x03,
            "callback mask must accumulate the union of changed bits since the last flush"
        );
    }

    #[test]
    fn take_uint32_interrupt_mask_reads_and_resets() {
        // C uint32Callback resets uInt32CallbackMask = 0 after firing
        // (asynPortDriver.cpp:855).
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("U", ParamType::UInt32Digital).unwrap();
        pl.set_uint32(idx, 0, 0x05, 0x0F, 0).unwrap();
        assert_eq!(pl.take_uint32_interrupt_mask(idx, 0).unwrap(), 0x05);
        assert_eq!(
            pl.get_uint32_interrupt_mask(idx, 0).unwrap(),
            0,
            "callback mask must be reset to 0 after take"
        );
    }

    #[test]
    fn set_param_status_no_change_does_not_mark_value_changed() {
        // C gates on `status_ != status` etc., so re-asserting the
        // existing status/alarm (the fresh-param default Success/0/0) is a
        // no-op and must NOT mark the param dirty.
        let mut pl = ParamList::new(1);
        let idx = pl.create_param("S", ParamType::Int32).unwrap();
        let _ = pl.take_changed(0).unwrap();
        pl.set_status(idx, 0, AsynStatus::Success).unwrap();
        pl.set_alarm_status(idx, 0, 0).unwrap();
        pl.set_alarm_severity(idx, 0, 0).unwrap();
        assert!(
            !pl.take_changed_single(idx, 0).unwrap(),
            "re-asserting the same status/alarm must not mark the param value_changed"
        );
    }

    fn three_changed() -> ParamList {
        let mut pl = ParamList::new(1);
        for n in ["A", "B", "C"] {
            let i = pl.create_param(n, ParamType::Int32).unwrap();
            pl.set_int32(i, 0, 1).unwrap();
        }
        pl
    }

    fn flags(pl: &mut ParamList) -> Vec<bool> {
        (0..3)
            .map(|i| {
                let was = pl.take_changed_single(i, 0).unwrap();
                if was {
                    pl.mark_changed(i, 0).unwrap();
                }
                was
            })
            .collect()
    }

    /// C `callCallbacks` (asynPortDriver.cpp:841-872): a callback's error
    /// overwrites the status and the walk goes on; all flags are cleared at
    /// the end; the status of the last callback is returned.
    #[test]
    fn flush_changed_continues_past_a_callback_error_and_clears_every_flag() {
        let mut pl = three_changed();
        let mut called = Vec::new();
        let r = pl.flush_changed(0, |_, i| {
            called.push(i);
            if i == 1 {
                Err(AsynError::ParamNotFound("B".into()))
            } else {
                Ok(true)
            }
        });
        assert_eq!(called, vec![0, 1, 2], "the third still fires");
        assert!(r.is_ok(), "the last callback's status is returned");
        assert_eq!(flags(&mut pl), vec![false; 3], "all flags cleared");
    }

    #[test]
    fn flush_changed_returns_the_last_status_and_a_skip_leaves_it_alone() {
        let mut pl = three_changed();
        let r = pl.flush_changed(0, |_, i| match i {
            1 => Err(AsynError::ParamNotFound("B".into())),
            2 => Ok(false),
            _ => Ok(true),
        });
        assert!(
            matches!(r, Err(AsynError::ParamNotFound(_))),
            "an undefined param's `continue` (:845) does not touch status: {r:?}"
        );
        assert_eq!(flags(&mut pl), vec![false; 3]);

        let mut pl = three_changed();
        let r = pl.flush_changed(0, |_, i| {
            if i == 2 {
                Err(AsynError::ParamNotFound("C".into()))
            } else {
                Ok(true)
            }
        });
        assert!(matches!(r, Err(AsynError::ParamNotFound(_))));
        assert_eq!(flags(&mut pl), vec![false; 3]);
    }

    /// C `ParamListInvalidIndex` (:868-870) returns before `flags.clear()`:
    /// the walk stops and every flag, the ones already walked included, stays.
    #[test]
    fn flush_changed_stops_on_a_bad_index_and_keeps_every_flag() {
        let mut pl = three_changed();
        let mut called = Vec::new();
        let r = pl.flush_changed(0, |_, i| {
            called.push(i);
            if i == 1 {
                Err(AsynError::ParamIndexOutOfRange(99))
            } else {
                Ok(true)
            }
        });
        assert!(matches!(r, Err(AsynError::ParamIndexOutOfRange(99))));
        assert_eq!(called, vec![0, 1], "the third is not reached");
        assert_eq!(flags(&mut pl), vec![true; 3], "no flag was cleared");
    }

    fn flush_order(pl: &mut ParamList) -> Vec<usize> {
        let mut seen = Vec::new();
        pl.flush_changed(0, |_, i| {
            seen.push(i);
            Ok(true)
        })
        .unwrap();
        seen
    }

    fn fresh_abc() -> (ParamList, [usize; 3]) {
        let mut pl = ParamList::new(1);
        let ids = ["A", "B", "C"].map(|n| pl.create_param(n, ParamType::Int32).unwrap());
        (pl, ids)
    }

    /// C `paramList::setFlag` appends the index once (asynPortDriver.cpp:107-116)
    /// and `callCallbacks` walks that vector (:841-843): callbacks fire in
    /// first-set order, not index order.
    #[test]
    fn callbacks_fire_in_the_order_the_params_were_first_set() {
        let (mut pl, [a, b, c]) = fresh_abc();
        pl.set_int32(c, 0, 1).unwrap();
        pl.set_int32(a, 0, 1).unwrap();
        pl.set_int32(b, 0, 1).unwrap();
        assert_eq!(flush_order(&mut pl), vec![2, 0, 1]);

        let (mut pl, [_, b, c]) = fresh_abc();
        pl.set_int32(b, 0, 1).unwrap();
        pl.set_int32(c, 0, 1).unwrap();
        assert_eq!(flush_order(&mut pl), vec![1, 2]);
    }

    /// `if (flags[i] == index) return` (:112): a second set keeps its position.
    #[test]
    fn a_second_set_of_a_param_keeps_its_first_position() {
        let (mut pl, [a, b, _]) = fresh_abc();
        pl.set_int32(a, 0, 1).unwrap();
        pl.set_int32(a, 0, 2).unwrap();
        pl.set_int32(b, 0, 1).unwrap();
        assert_eq!(flush_order(&mut pl), vec![0, 1]);
        assert_eq!(flush_order(&mut pl), Vec::<usize>::new(), "cleared");

        let (mut pl, [a, b, _]) = fresh_abc();
        pl.set_int32(b, 0, 1).unwrap();
        pl.set_int32(a, 0, 1).unwrap();
        pl.set_int32(b, 0, 2).unwrap();
        assert_eq!(flush_order(&mut pl), vec![1, 0]);
    }
}
