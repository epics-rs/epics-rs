//! pvData runtime model: scalar tags/values, structures, and field
//! descriptors. Wire encoding/decoding lives in [`encode`].

pub(crate) mod cpp_cast;
mod field;
#[cfg(test)]
pub(crate) mod made_up_types;
pub(crate) mod monitor_squash;
mod own_type;
mod pv_array;
mod rpc_reply;
mod scalar;
mod shared_array;
mod structure;
mod typed_array;
mod value;
mod value_check;

pub mod convert;
pub mod encode;
pub mod flat;
pub mod fmt;

pub use convert::{Kind, NoConvert};
pub use field::{FieldDesc, Member, StructFields, TypeDef};
#[cfg(feature = "client")]
pub(crate) use field::{TextParts, member_bit, member_of_text, member_with_bit};
pub use fmt::{render_value, render_value_limited};
pub use pv_array::PvArray;
pub use rpc_reply::RpcReply;
pub use scalar::{ScalarType, ScalarValue};
pub use shared_array::SharedArray;
pub use structure::{PvField, PvStructure, UnionItem, VariantValue};
pub use typed_array::TypedScalarArray;
pub(crate) use value::field_copy::copied_in;
#[cfg(feature = "client")]
pub(crate) use value::field_copy::copy_in_field;
pub use value::{FromScalarValue, IntoScalarValue, Value, ValueError};
#[cfg(feature = "client")]
pub(crate) use value::{ScalarCopy, coerce_scalar, holds_cast, is_empty_array};
#[cfg(feature = "client")]
pub(crate) use value_check::copy_marked;
pub(crate) use value_check::{Pairing, Renumber, value_goes_as};
pub use value_check::{ValueDescMismatch, apply_marked_delta, value_matches_descriptor};
