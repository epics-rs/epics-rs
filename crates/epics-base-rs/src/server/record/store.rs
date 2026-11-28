//! The storage class a record type's `.dbd` gives each of its own fields, and
//! the member types `#[derive(EpicsRecord)]` may hold one in.
//!
//! `dbd_generated::slots::<rtype>::<FIELD>`, as a type, is one of the classes
//! here, generated from the field's declared `DBF_*`; the derive reads and
//! writes a member through that class's [`FieldStore`] impl. A member whose
//! Rust type the class does not hold, or one the `.dbd` does not declare, does
//! not compile.

use super::{CycleCell, CycleRead, CycleValue, DeclaredStore, SimmCells, SlotMut, SlotRef};
use crate::error::{CaError, CaResult};
use crate::types::{EpicsValue, PvString};

macro_rules! classes {
    ($($(#[$doc:meta])* $class:ident),* $(,)?) => {
        $(
            $(#[$doc])*
            pub enum $class {}
        )*
    };
}

classes! {
    /// `DBF_STRING`.
    String,
    /// `DBF_CHAR`.
    Char,
    /// `DBF_UCHAR`.
    UChar,
    /// `DBF_SHORT`.
    Short,
    /// `DBF_USHORT`.
    UShort,
    /// `DBF_LONG`.
    Long,
    /// `DBF_ULONG`.
    ULong,
    /// `DBF_INT64`.
    Int64,
    /// `DBF_UINT64`.
    UInt64,
    /// `DBF_FLOAT`.
    Float,
    /// `DBF_DOUBLE`.
    Double,
    /// `DBF_ENUM`.
    Enum,
    /// `DBF_MENU`: the menu index, served as `DBR_ENUM` with the `.dbd`'s
    /// `menu()` choices.
    Menu,
    /// `DBF_DEVICE`.
    Device,
    /// `DBF_INLINK`, `DBF_OUTLINK` or `DBF_FWDLINK`: the link's text.
    Link,
    /// A `DBF_NOACCESS` internal the table keeps.
    NoAccess,
    /// A `special(SPC_DBADDR)` field, whose type C's `cvt_dbaddr` decides.
    Dbaddr,
}

/// How a member of type `T` holds a field of this storage class.
#[diagnostic::on_unimplemented(
    message = "a `{Self}` field cannot be stored in a `{T}` member",
    label = "the record type's `.dbd` declares this field `{Self}`"
)]
pub trait FieldStore<T> {
    /// The member as `get_field` serves it.
    fn get(member: &T) -> EpicsValue;

    /// `put_field` of `value` into the member; any other carrier is refused
    /// as a mismatch on `field`.
    fn put(member: &mut T, value: EpicsValue, field: &str) -> CaResult<()>;

    /// Where a `.db` `field()` of the member is stored at load.
    #[inline(always)]
    fn declared_store(_member: &T) -> DeclaredStore {
        DeclaredStore::Custom
    }

    /// The member as a slot, or `None` when its class stores no slot value.
    #[inline(always)]
    fn slot_ref(_member: &T) -> Option<SlotRef<'_>> {
        None
    }

    /// [`Self::slot_ref`], writable.
    #[inline(always)]
    fn slot_mut(_member: &mut T) -> Option<SlotMut<'_>> {
        None
    }

    /// The member as a scan-cycle cell; a class that is no number is read by
    /// name.
    #[inline(always)]
    fn cycle_read(_member: &T) -> CycleRead {
        CycleRead::ByName
    }

    /// `value` as the member stores it, when it is in the member's own
    /// carrier.
    #[inline(always)]
    fn from_cycle(_value: &CycleValue) -> Option<T> {
        None
    }

    /// The link text, lent; `None` for a class that is no link.
    #[inline(always)]
    fn link_text(_member: &T) -> Option<&[u8]> {
        None
    }

    /// The bytes [`Self::get`] serves as `EpicsValue::String`, lent; `None`
    /// for a class that serves no text. An accessor copies every member's text
    /// at one site, which LLVM inlines where it leaves a copy in each arm of a
    /// large match out of line.
    #[inline(always)]
    fn text(_member: &T) -> Option<&[u8]> {
        None
    }
}

/// A record type's own fields as its members hold them, which
/// `#[derive(RecordFields)]` writes from the `.dbd`: the answers a hand
/// `impl Record` under `#[record_impl]` gives for every field it does not
/// serve itself.
pub trait RecordFields {
    /// `get_field` of a member field; `None` for a name no member holds.
    fn get_member(&self, name: &str) -> Option<EpicsValue>;

    /// `put_field` into a member field; `FieldNotFound` for a name no member
    /// holds.
    fn put_member(&mut self, name: &str, value: EpicsValue) -> CaResult<()>;

    /// `link_text_ref` of a link member.
    fn member_link_text(&self, link_field: &str) -> Option<&[u8]>;

    /// `simm_cells` from the SIMM/SIMS/SDLY members.
    fn member_simm_cells(&self) -> Option<SimmCells>;

    /// `cycle_cell` from the members storing the cells.
    fn member_cycle_cell(&self, cell: CycleCell) -> CycleRead;
}

#[inline(always)]
fn mismatch(field: &str) -> CaError {
    CaError::TypeMismatch(field.to_string())
}

/// A number held in its own `EpicsValue` and `CycleValue` variant, `put`
/// accepting that variant and, after it, `$accept` cast with `as`.
macro_rules! numeric {
    ($class:ident: $ty:ty => $variant:ident $(| $accept:ident)*; slotted) => {
        numeric!(@impl $class: $ty => $variant $(| $accept)*;
            #[inline(always)]
            fn declared_store(_member: &$ty) -> DeclaredStore {
                DeclaredStore::Member
            }

            #[inline(always)]
            fn slot_ref(member: &$ty) -> Option<SlotRef<'_>> {
                Some(member.into())
            }

            #[inline(always)]
            fn slot_mut(member: &mut $ty) -> Option<SlotMut<'_>> {
                Some(member.into())
            }
        );
    };
    ($class:ident: $ty:ty => $variant:ident $(| $accept:ident)*) => {
        numeric!(@impl $class: $ty => $variant $(| $accept)*;);
    };
    (@impl $class:ident: $ty:ty => $variant:ident $(| $accept:ident)*; $($slot:tt)*) => {
        impl FieldStore<$ty> for $class {
            #[inline(always)]
            fn get(member: &$ty) -> EpicsValue {
                EpicsValue::$variant(*member)
            }

            #[inline(always)]
            fn put(member: &mut $ty, value: EpicsValue, field: &str) -> CaResult<()> {
                *member = match value {
                    EpicsValue::$variant(v) => v,
                    $(EpicsValue::$accept(v) => v as $ty,)*
                    _ => return Err(mismatch(field)),
                };
                Ok(())
            }

            #[inline(always)]
            fn cycle_read(member: &$ty) -> CycleRead {
                CycleRead::Value(CycleValue::$variant(*member))
            }

            #[inline(always)]
            fn from_cycle(value: &CycleValue) -> Option<$ty> {
                match *value {
                    CycleValue::$variant(v) => Some(v),
                    _ => None,
                }
            }

            $($slot)*
        }
    };
}

numeric!(Double: f64 => Double; slotted);
numeric!(Float: f32 => Float; slotted);
numeric!(Long: i32 => Long; slotted);
numeric!(Int64: i64 => Int64; slotted);
numeric!(ULong: u32 => ULong);
// A `DBF_USHORT` or `DBF_ENUM` member takes a Short or Long too: C `dbPut`
// converts any source into the field, and link reads such as SELL into SELN
// still hand a Short.
numeric!(UShort: u16 => UShort | Long | Short; slotted);
numeric!(Enum: u16 => Enum | Long | Short; slotted);
numeric!(Short: i16 => Short);
// `DBF_CHAR` is signed in C; the member keeps the byte `EpicsValue::Char` does.
numeric!(Char: u8 => Char);
numeric!(UChar: u8 => UChar);
// The index, as a Short or, kept unsigned, an Enum: the framework serves it as
// `DBR_ENUM` with the `.dbd`'s `menu()` choices either way.
numeric!(Menu: i16 => Short);
numeric!(Menu: u16 => Enum | Long | Short);

/// A `DBF_STRING` member kept byte-for-byte.
impl FieldStore<PvString> for String {
    #[inline(always)]
    fn get(member: &PvString) -> EpicsValue {
        EpicsValue::String(member.clone())
    }

    #[inline(always)]
    fn text(member: &PvString) -> Option<&[u8]> {
        Some(member.as_bytes())
    }

    /// The member keeps its buffer, so a reserve made at load holds.
    #[inline(always)]
    fn put(member: &mut PvString, value: EpicsValue, field: &str) -> CaResult<()> {
        match value {
            EpicsValue::String(v) => member.set_bytes(v.as_bytes()),
            _ => return Err(mismatch(field)),
        }
        Ok(())
    }

    #[inline(always)]
    fn declared_store(_member: &PvString) -> DeclaredStore {
        DeclaredStore::Member
    }

    #[inline(always)]
    fn slot_ref(member: &PvString) -> Option<SlotRef<'_>> {
        Some(member.into())
    }

    #[inline(always)]
    fn slot_mut(member: &mut PvString) -> Option<SlotMut<'_>> {
        Some(member.into())
    }
}

/// A `DBF_STRING` member kept as text: a value that is not UTF-8 is stored
/// lossily.
impl FieldStore<std::string::String> for String {
    #[inline(always)]
    fn get(member: &std::string::String) -> EpicsValue {
        EpicsValue::String(member.clone().into())
    }

    #[inline(always)]
    fn text(member: &std::string::String) -> Option<&[u8]> {
        Some(member.as_bytes())
    }

    #[inline(always)]
    fn put(member: &mut std::string::String, value: EpicsValue, field: &str) -> CaResult<()> {
        match value {
            EpicsValue::String(v) => *member = v.as_str_lossy().into_owned(),
            _ => return Err(mismatch(field)),
        }
        Ok(())
    }
}

/// A link member: its text is lent, never a slot value.
impl FieldStore<PvString> for Link {
    #[inline(always)]
    fn get(member: &PvString) -> EpicsValue {
        EpicsValue::String(member.clone())
    }

    #[inline(always)]
    fn put(member: &mut PvString, value: EpicsValue, field: &str) -> CaResult<()> {
        match value {
            EpicsValue::String(v) => member.set_bytes(v.as_bytes()),
            _ => return Err(mismatch(field)),
        }
        Ok(())
    }

    #[inline(always)]
    fn link_text(member: &PvString) -> Option<&[u8]> {
        Some(member.as_bytes())
    }

    #[inline(always)]
    fn text(member: &PvString) -> Option<&[u8]> {
        Some(member.as_bytes())
    }
}
