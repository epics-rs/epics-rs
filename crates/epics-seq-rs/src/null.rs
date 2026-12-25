//! C's `NULL`, which the headers of C snc's output bring every program.

use std::borrow::Cow;
use std::ffi::c_char;

use crate::arith::{AsIs, Pair, Usual};
use crate::c::{CArg, CDst, CSrc};
use crate::{CharPtr, Ptr};

/// C's null pointer constant: null where a pointer stands, 0 where an
/// integer does. A companion function called with `NULL` takes a `Null`, or
/// an `impl Into<Ptr<T>>`, a [`CSrc`] or a [`CDst`] if it takes a pointer
/// too.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Null {
    #[default]
    NULL,
}

/// `NULL` in generated code: the companion's own item of that name, or
/// [`Null`]. An import in a block hides one in the block around it.
#[doc(hidden)]
#[macro_export]
macro_rules! seqg_null {
    () => {{
        use $crate::Null::NULL;
        {
            use super::*;
            NULL
        }
    }};
}

impl<T> From<Null> for Ptr<T> {
    fn from(_: Null) -> Self {
        Ptr::default()
    }
}

impl<T> PartialEq<Null> for Ptr<T> {
    fn eq(&self, _: &Null) -> bool {
        self.is_null()
    }
}

impl<T> PartialEq<Ptr<T>> for Null {
    fn eq(&self, p: &Ptr<T>) -> bool {
        p.is_null()
    }
}

impl AsIs for Null {}

macro_rules! pointer_pair {
    ($([$($g:tt)*] $p:ty => $t:ty),* $(,)?) => {$(
        impl<$($g)*> Pair<Null> for $p {
            type T = $t;
            fn left(self) -> $t {
                self.into()
            }
            fn right(_: Null) -> $t {
                <$t>::default()
            }
        }

        impl<$($g)*> Pair<$p> for Null {
            type T = $t;
            fn left(self) -> $t {
                <$t>::default()
            }
            fn right(p: $p) -> $t {
                p.into()
            }
        }
    )*};
}

pointer_pair!([T: 'static] Ptr<T> => Ptr<T>, [] &str => CharPtr, [] &[u8] => CharPtr);

macro_rules! integer {
    ($($t:ty),*) => {$(
        impl From<Null> for $t {
            fn from(_: Null) -> Self {
                0
            }
        }

        impl Pair<Null> for $t {
            type T = <$t as Usual<$t>>::T;
            fn left(self) -> Self::T {
                <$t as Usual<$t>>::left(self)
            }
            fn right(_: Null) -> Self::T {
                0
            }
        }

        impl Pair<$t> for Null {
            type T = <$t as Usual<$t>>::T;
            fn left(self) -> Self::T {
                0
            }
            fn right(n: $t) -> Self::T {
                <$t as Usual<$t>>::right(n)
            }
        }
    )*};
}

integer!(i8, u8, i16, u16, i32, u32, i64, u64, isize, usize);

impl From<Null> for CArg<'_> {
    fn from(_: Null) -> Self {
        CArg::Str(None::<Cow<'_, [u8]>>)
    }
}

/// As the null [`CharPtr`]'s.
impl CSrc for Null {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        Ptr::<c_char>::from(*self).with_c_buffer(f)
    }

    fn is_null(&self) -> bool {
        true
    }
}

/// As the null [`CharPtr`]'s.
impl CDst for Null {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        Ptr::<c_char>::from(*self).with_c_dst(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arith::{eq, ne, select};
    use crate::c::{sprintf, truth};
    use crate::{SeqString, SeqVar};

    #[test]
    fn it_is_the_null_pointer() {
        let p = CharPtr::from("text");
        assert!(p != Null::NULL && Null::NULL != p);
        assert!(CharPtr::default() == Null::NULL && Null::NULL == Ptr::<f64>::default());
        assert!(Ptr::<f64>::from(Null::NULL).is_null());
        assert!(!truth(Null::NULL));
        assert!(eq(Null::NULL, Null::NULL));
        assert!(CSrc::is_null(&Null::NULL));
    }

    #[test]
    fn it_is_an_integer_0() {
        assert!(eq(0u8, Null::NULL) && ne(Null::NULL, -1i64));
        assert!(eq(0.0f64 as i32, Null::NULL));
        assert_eq!(usize::from(Null::NULL) + Null::NULL as usize, 0);
        let v = select(true, || 0x80u8, || Null::NULL);
        assert_eq!(v << 4, 2048);
        assert_eq!(select(false, || 7i64, || Null::NULL), 0);
    }

    #[test]
    fn a_conditional_beside_it_is_the_other_pointer() {
        let p = CharPtr::from("text");
        assert_eq!(select(true, || p.clone(), || Null::NULL), p);
        assert!(select(false, || p.clone(), || Null::NULL).is_null());
        assert!(select(true, || Null::NULL, || "lit").is_null());
        assert_eq!(
            select(false, || Null::NULL, || &b"\xb0"[..]).to_c_vec(),
            b"\xb0"
        );
    }

    #[test]
    fn printf_prints_it_as_a_null_pointer() {
        let s = SeqVar::new(SeqString::default());
        sprintf(&s, "%s %p", &[Null::NULL.into(), Null::NULL.into()]);
        let null = CArg::from(CharPtr::default());
        let t = SeqVar::new(SeqString::default());
        sprintf(&t, "%s %p", &[null.clone(), null]);
        assert_eq!(s.to_c_vec(), t.to_c_vec());
        assert!(s.to_c_vec().starts_with(b"(null) "));
    }
}
