//! The C library as SNL code calls it. A companion brings it into scope
//! with `use epics_seq_rs::c::*;`, and an item of its own with the same
//! name shadows the one here.
//!
//! snc-rs passes an argument by C's own rule, without a prototype: an
//! array (decayed to a pointer) or `&x` is the place itself (`&seqg_var.x`,
//! `&seqg_var.a.at(i)`); anything else is its value (`x.get()`), `as _`
//! when numeric. So a string argument is a [`CSrc`] that may be a
//! variable, and a destination is a [`CDst`], which may also be a `char *`
//! into one; a character's place (`&seqg_var.s.at(i)`) is that `char *`
//! for both. A shim copies each source out before it takes the
//! destination's lock, so no call holds two variables' locks at once, and
//! `strcpy(x, x)` does not deadlock.
//!
//! Where C writes past the end of the destination, the copy stops one
//! byte short of it and keeps the terminator.

use std::borrow::Cow;
use std::collections::VecDeque;
use std::ffi::{c_char, c_int, c_long};
use std::io;
use std::slice;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::{crt_errno, stdio, stdlib};
use epics_libcom_rs::cfmt::{self, Bounded, Directive, Length, Sink, Spec};

use crate::prog::seq_find_state_set;
use crate::seq::SeqThreadId;
use crate::types::{CharPtr, MAX_STRING_SIZE, SeqString};
use crate::var::{Addr, At, Indexed, Place, Ptr, SeqVar, Zeroed};

/// A variadic argument of `printf` / `sprintf`, after C's default argument
/// promotions.
#[derive(Debug, Clone)]
pub enum CArg<'a> {
    Int(i64),
    UInt(u64),
    Double(f64),
    /// `%s`; `None` is the null pointer.
    Str(Option<Cow<'a, [u8]>>),
}

macro_rules! carg_from {
    ($($t:ty => $v:ident as $w:ty),* $(,)?) => {
        $(impl From<$t> for CArg<'_> {
            fn from(v: $t) -> Self {
                CArg::$v(v as $w)
            }
        })*
    };
}

carg_from!(
    i8 => Int as i64, i16 => Int as i64, i32 => Int as i64, i64 => Int as i64, isize => Int as i64,
    u8 => UInt as u64, u16 => UInt as u64, u32 => UInt as u64, u64 => UInt as u64,
    usize => UInt as u64,
    f32 => Double as f64, f64 => Double as f64,
);

impl From<bool> for CArg<'_> {
    fn from(v: bool) -> Self {
        CArg::Int(v.into())
    }
}

/// A string literal (`&b"..."[..]` when it is not UTF-8) borrows.
impl<'a> From<&'a str> for CArg<'a> {
    fn from(v: &'a str) -> Self {
        CArg::Str(Some(Cow::Borrowed(before_nul(v.as_bytes()))))
    }
}

impl<'a> From<&'a [u8]> for CArg<'a> {
    fn from(v: &'a [u8]) -> Self {
        CArg::Str(Some(Cow::Borrowed(before_nul(v))))
    }
}

impl From<CharPtr> for CArg<'_> {
    fn from(v: CharPtr) -> Self {
        CArg::Str((!v.is_null()).then(|| Cow::Owned(v.to_c_vec())))
    }
}

/// A string variable or element is copied out under its lock.
impl<B: CSrc> From<&SeqVar<B>> for CArg<'_> {
    fn from(v: &SeqVar<B>) -> Self {
        CArg::Str(Some(Cow::Owned(v.with_c_bytes(<[u8]>::to_vec))))
    }
}

impl<B: CSrc, const N: usize, P: Place<[B; N]> + ?Sized> From<&At<'_, P, [B; N]>> for CArg<'_> {
    fn from(v: &At<'_, P, [B; N]>) -> Self {
        CArg::Str(Some(Cow::Owned(v.with_c_bytes(<[u8]>::to_vec))))
    }
}

impl<A: Indexed<Elem = c_char> + 'static, P: Addr<A> + ?Sized> From<&At<'_, P, A>> for CArg<'_> {
    fn from(v: &At<'_, P, A>) -> Self {
        v.ptr().into()
    }
}

/// A C string read as a source: the bytes before the first NUL.
pub trait CSrc {
    /// Run `f` on the whole buffer, the NUL and the bytes after it
    /// included, under the lock when `self` is a variable; `f` must not
    /// touch another program variable.
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R;

    /// Run `f` on the bytes before the first NUL, as `with_c_buffer`.
    fn with_c_bytes<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        self.with_c_buffer(|b| f(before_nul(b)))
    }

    /// Whether `self` is C's null pointer, which only a [`CharPtr`] can be:
    /// a callee that tests `!s` as C asks this before reading the bytes
    /// (`seq_pvAssign`'s `if (!pvName) pvName = "";`, `seq_if.c:684`).
    fn is_null(&self) -> bool {
        false
    }

    /// Whether it initializes as its characters in braces do, not as a text:
    /// an array itself, not a reference to one, which is a `b"..."` too.
    #[doc(hidden)]
    fn is_row(&self) -> bool {
        false
    }

    /// The bytes, copied out of any lock.
    fn to_c_vec(&self) -> Vec<u8> {
        self.with_c_bytes(<[u8]>::to_vec)
    }
}

fn before_nul(b: &[u8]) -> &[u8] {
    &b[..b.iter().position(|&c| c == 0).unwrap_or(b.len())]
}

impl CSrc for str {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        f(self.as_bytes())
    }
}

impl CSrc for [u8] {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        f(self)
    }
}

impl CSrc for SeqString {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        f(self.as_buffer())
    }
}

impl CSrc for Arc<[u8]> {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        f(self)
    }
}

/// The buffer runs from the pointer to the end of what it points into,
/// read under that variable's lock. The null pointer panics where C would
/// dereference it.
impl CSrc for CharPtr {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        assert!(!self.is_null(), "null pointer passed as a C string");
        self.with_rest(|s| f(char_bytes(s)))
    }

    fn is_null(&self) -> bool {
        CharPtr::is_null(self)
    }
}

fn char_bytes(s: &[c_char]) -> &[u8] {
    bytemuck::cast_slice(s)
}

// the one array: rustc takes the element type of a `[0; 8]` from it
impl<const N: usize> CSrc for [c_char; N] {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        f(char_bytes(self))
    }

    fn is_row(&self) -> bool {
        true
    }
}

impl<T: CSrc + ?Sized> CSrc for &T {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        (**self).with_c_buffer(f)
    }

    fn is_null(&self) -> bool {
        (**self).is_null()
    }
}

impl<B: CSrc> CSrc for SeqVar<B> {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        self.modify(|b| b.with_c_buffer(f))
    }

    fn is_null(&self) -> bool {
        self.modify(|b| b.is_null())
    }
}

impl<B: CSrc, const N: usize, P: Place<[B; N]> + ?Sized> CSrc for At<'_, P, [B; N]> {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        self.modify(|b| b.with_c_buffer(f))
    }

    fn is_null(&self) -> bool {
        self.modify(|b| b.is_null())
    }
}

/// A character's place, `&a[i]` or `&s[i]`, is C's `char *` to it.
impl<A: Indexed<Elem = c_char> + 'static, P: Addr<A> + ?Sized> CSrc for At<'_, P, A> {
    fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
        self.ptr().with_c_buffer(f)
    }
}

/// A C character buffer written as a destination.
pub trait CBuf {
    fn bytes_mut(&mut self) -> &mut [u8];
}

impl CBuf for SeqString {
    fn bytes_mut(&mut self) -> &mut [u8] {
        self.as_buffer_mut()
    }
}

impl<const N: usize> CBuf for [c_char; N] {
    fn bytes_mut(&mut self) -> &mut [u8] {
        char_bytes_mut(self)
    }
}

fn char_bytes_mut(s: &mut [c_char]) -> &mut [u8] {
    bytemuck::cast_slice_mut(s)
}

/// A C string written as a destination: a character buffer variable or
/// element, or a `char *`, which writes from where it points to the end of
/// what it points into.
pub trait CDst {
    /// Run `f` on the buffer under its variable's lock; `f` must not touch
    /// another program variable.
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R;
}

impl<T: CDst + ?Sized> CDst for &T {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        (**self).with_c_dst(f)
    }
}

impl<B: CBuf> CDst for SeqVar<B> {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        self.modify(|b| f(b.bytes_mut()))
    }
}

impl<B: CBuf, const N: usize, P: Place<[B; N]> + ?Sized> CDst for At<'_, P, [B; N]> {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        self.modify(|b| f(b.bytes_mut()))
    }
}

/// As its [`CSrc`].
impl<A: Indexed<Elem = c_char> + 'static, P: Addr<A> + ?Sized> CDst for At<'_, P, A> {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        self.ptr().with_c_dst(f)
    }
}

/// The null pointer panics where C would write through it.
impl CDst for CharPtr {
    fn with_c_dst<R>(&self, f: impl FnOnce(&mut [u8]) -> R) -> R {
        assert!(!self.is_null(), "null pointer passed as a C destination");
        self.with_rest_mut(|s| f(char_bytes_mut(s)))
    }
}

/// Copy `src` and a terminator to `buf[at..]`, bounded by the buffer.
fn put_terminated(buf: &mut [u8], at: usize, src: &[u8]) {
    let Some(room) = buf.len().checked_sub(at + 1) else {
        return;
    };
    let n = src.len().min(room);
    buf[at..at + n].copy_from_slice(&src[..n]);
    buf[at + n] = 0;
}

/// `strcpy`: the bytes after the terminator keep what they held.
pub fn strcpy(dst: impl CDst, src: impl CSrc) {
    let src = src.to_c_vec();
    dst.with_c_dst(|b| put_terminated(b, 0, &src))
}

/// What a string literal initializes: a character array or a `string`.
pub trait InitText {
    /// How many characters C's array has.
    const LEN: usize;

    /// Every byte of `src` that fits, those after a NUL too, then zeros; a
    /// `string` keeps its terminator.
    fn init_text(src: &[u8]) -> Self;
}

impl InitText for SeqString {
    const LEN: usize = MAX_STRING_SIZE;

    fn init_text(src: &[u8]) -> Self {
        let mut s = SeqString::new();
        let n = src.len().min(MAX_STRING_SIZE - 1);
        s.as_buffer_mut()[..n].copy_from_slice(&src[..n]);
        s
    }
}

impl<const N: usize> InitText for [u8; N] {
    const LEN: usize = N;

    fn init_text(src: &[u8]) -> Self {
        let mut a = [0; N];
        let n = src.len().min(N);
        a[..n].copy_from_slice(&src[..n]);
        a
    }
}

impl<const N: usize> InitText for [i8; N] {
    const LEN: usize = N;

    fn init_text(src: &[u8]) -> Self {
        <[u8; N]>::init_text(src).map(|b| b as i8)
    }
}

/// `char dst[N] = src;` of a text or, where only its Rust type tells, an
/// array of characters.
pub fn init_text<T: InitText>(src: impl InitValue<Char>) -> T {
    let mut dst = T::init_text(&[]);
    InitList::new().with(src).text(&mut dst);
    dst
}

/// C's initializers of an array of `T` ([`Char`] for texts), with a value
/// whose C type snc-rs does not know: its Rust type tells an array or a text
/// from one element.
pub struct InitList<T> {
    items: VecDeque<Init<T>>,
}

enum Init<T> {
    Value(T),
    Text(Vec<u8>),
    Braces(InitList<T>),
}

impl<T> Default for InitList<T> {
    fn default() -> Self {
        InitList {
            items: VecDeque::new(),
        }
    }
}

impl<T> InitList<T> {
    pub fn new() -> Self {
        Self::default()
    }

    /// Append `v`.
    pub fn with(mut self, v: impl InitValue<T>) -> Self {
        v.push_to(&mut self);
        self
    }

    /// The next array: its elements, each stored by `each`, take what is in
    /// its own braces or, without them, what they hold of this list. An
    /// element past the end of the list keeps its value.
    pub fn array<E>(&mut self, elems: impl IntoIterator<Item = E>, each: impl Fn(&mut Self, E)) {
        let mut own = self.braces();
        let list = own.as_mut().unwrap_or(self);
        for e in elems {
            if list.items.is_empty() {
                break;
            }
            each(list, e);
        }
    }

    /// The next element.
    pub fn value(&mut self, dst: &mut T) {
        if let Some(v) = self.scalar() {
            *dst = v;
        }
    }

    fn braces(&mut self) -> Option<Self> {
        match self.items.pop_front()? {
            Init::Braces(l) => Some(l),
            v => {
                self.items.push_front(v);
                None
            }
        }
    }

    /// The next element, whose own braces C lets hold more than it takes. A
    /// text stays for the array after this one.
    fn scalar(&mut self) -> Option<T> {
        match self.items.pop_front()? {
            Init::Value(v) => Some(v),
            Init::Braces(mut l) => l.scalar(),
            text => {
                self.items.push_front(text);
                None
            }
        }
    }
}

impl<T> InitList<Exact<T>> {
    /// The next element, a companion's struct or union.
    pub fn exact(&mut self, dst: &mut T) {
        if let Some(Exact(v)) = self.scalar() {
            *dst = v;
        }
    }
}

impl InitList<Char> {
    /// The next character array or `string`: a text, or its characters.
    pub fn text<T: InitText>(&mut self, dst: &mut T) {
        let mut own = self.braces();
        let list = own.as_mut().unwrap_or(self);
        if let Some(Init::Text(t)) = list.items.front() {
            *dst = T::init_text(t);
            list.items.pop_front();
            return;
        }
        let chars = (0..T::LEN).map(|_| list.scalar().map_or(0, |Char(c)| c));
        *dst = T::init_text(&chars.collect::<Vec<_>>());
    }
}

/// An element of a text in an [`InitList`].
pub struct Char(u8);

/// An element of an [`InitList`] C converts nothing to.
pub struct Exact<T>(T);

/// A number C converts an initializer to.
pub trait InitNum {
    #[doc(hidden)]
    fn from_int(i: i128) -> Self;
    #[doc(hidden)]
    fn from_float(f: f64) -> Self;
}

macro_rules! init_num {
    ($($t:ty)*) => {$(
        impl InitNum for $t {
            fn from_int(i: i128) -> Self {
                i as $t
            }
            fn from_float(f: f64) -> Self {
                f as $t
            }
        }

        impl InitElem for $t {}
    )*};
}

init_num!(i8 u8 i16 u16 i32 u32 i64 u64 f32 f64);

impl InitNum for Char {
    fn from_int(i: i128) -> Self {
        Char(i as u8)
    }
    fn from_float(f: f64) -> Self {
        Char(f as i64 as u8)
    }
}

/// An element an array in an [`InitList`] converts its own to; not
/// [`Char`], since `[c_char; N]` is a [`CSrc`].
pub trait InitElem {}

impl<T> InitElem for Ptr<T> {}

/// An initializer of a `T` or of an array of them in an [`InitList`].
#[diagnostic::on_unimplemented(
    message = "C does not initialize a `{T}` or an array of them with a `{Self}`",
    note = "a character array or a `string` takes a text, a number or an array of numbers",
    note = "an enum's constant that could be an array too needs a cast, `(int)RED`"
)]
pub trait InitValue<T> {
    #[doc(hidden)]
    fn push_to(self, list: &mut InitList<T>);
}

/// `elems` in braces.
fn row<T>(elems: impl IntoIterator<Item = impl InitValue<T>>) -> InitList<T> {
    elems.into_iter().fold(InitList::new(), InitList::with)
}

impl<T> InitValue<T> for InitList<T> {
    fn push_to(self, list: &mut InitList<T>) {
        list.items.push_back(Init::Braces(self));
    }
}

impl<T: InitElem, V: InitValue<T>, const N: usize> InitValue<T> for [V; N] {
    fn push_to(self, list: &mut InitList<T>) {
        row(self).push_to(list);
    }
}

impl<T, V> InitValue<Ptr<T>> for V
where
    Ptr<T>: From<V>,
{
    fn push_to(self, list: &mut InitList<Ptr<T>>) {
        list.items.push_back(Init::Value(self.into()));
    }
}

macro_rules! init_from_number {
    ($($t:ty)* => $from:ident as $as:ty) => {$(
        impl<T: InitNum> InitValue<T> for $t {
            fn push_to(self, list: &mut InitList<T>) {
                list.items.push_back(Init::Value(T::$from(self as $as)));
            }
        }
    )*};
}

init_from_number!(i8 u8 i16 u16 i32 u32 i64 u64 isize usize bool char => from_int as i128);
init_from_number!(f32 f64 => from_float as f64);

impl<S: CSrc> InitValue<Char> for S {
    fn push_to(self, list: &mut InitList<Char>) {
        let bytes = self.with_c_buffer(<[u8]>::to_vec);
        if self.is_row() {
            row(bytes).push_to(list);
        } else {
            list.items.push_back(Init::Text(bytes));
        }
    }
}

// each element by name: `[V; N]` for any `V` could be a `CSrc`
macro_rules! init_from_row {
    ($([$($g:tt)*] $v:ty),* $(,)?) => {$(
        impl<$($g)* const N: usize> InitValue<Char> for [$v; N] {
            fn push_to(self, list: &mut InitList<Char>) {
                row(self).push_to(list);
            }
        }
    )*};
}

/// The byte of the sign `c_char` does not have.
#[doc(hidden)]
pub trait OtherSign {
    type Byte;
}

impl OtherSign for i8 {
    type Byte = u8;
}

impl OtherSign for u8 {
    type Byte = i8;
}

init_from_row!([] <c_char as OtherSign>::Byte);
init_from_row!([] i16, [] u16, [] i32, [] u32, [] i64, [] u64, [] isize, [] usize);
init_from_row!([] bool, [] char, [] f32, [] f64);
init_from_row!([] SeqString, [] Arc<[u8]>, [] CharPtr, [S: CSrc + ?Sized,] &S);

impl<V, const M: usize, const N: usize> InitValue<Char> for [[V; M]; N]
where
    [V; M]: InitValue<Char>,
{
    fn push_to(self, list: &mut InitList<Char>) {
        row(self).push_to(list);
    }
}

impl<T> InitValue<Exact<T>> for T {
    fn push_to(self, list: &mut InitList<Exact<T>>) {
        list.items.push_back(Init::Value(Exact(self)));
    }
}

// each depth by name: `[V; N]` for any `V` could be the `T` above
macro_rules! init_from_exact {
    ($([$($n:ident)*] $t:ty),* $(,)?) => {$(
        impl<T, $(const $n: usize),*> InitValue<Exact<T>> for $t {
            fn push_to(self, list: &mut InitList<Exact<T>>) {
                row(self).push_to(list);
            }
        }
    )*};
}

init_from_exact!([A] [T; A], [A B] [[T; A]; B], [A B C] [[[T; A]; B]; C]);

/// `strncpy`: at most `n` bytes, NUL-padded to `n`, unterminated when
/// `src` has `n` or more.
pub fn strncpy(dst: impl CDst, src: impl CSrc, n: usize) {
    let s = src.to_c_vec();
    dst.with_c_dst(|buf| {
        let n = n.min(buf.len());
        let k = s.len().min(n);
        buf[..k].copy_from_slice(&s[..k]);
        buf[k..n].fill(0);
    })
}

/// `strcat`.
pub fn strcat(dst: impl CDst, src: impl CSrc) {
    let src = src.to_c_vec();
    dst.with_c_dst(|buf| {
        let end = before_nul(buf).len();
        put_terminated(buf, end, &src)
    })
}

/// `strcmp`: the difference of the first differing bytes, as unsigned
/// char.
pub fn strcmp(a: impl CSrc, b: impl CSrc) -> c_int {
    let a = a.to_c_vec();
    b.with_c_bytes(|b| {
        let n = a.len().min(b.len());
        match a[..n].iter().zip(&b[..n]).find(|(x, y)| x != y) {
            Some((x, y)) => c_int::from(*x) - c_int::from(*y),
            None => c_int::from(*a.get(n).unwrap_or(&0)) - c_int::from(*b.get(n).unwrap_or(&0)),
        }
    })
}

/// `strlen`.
pub fn strlen(s: impl CSrc) -> usize {
    s.with_c_bytes(<[u8]>::len)
}

/// `epicsStrtok_r`. As C's, it ends the token by writing a NUL over the
/// delimiter after it, in what `s` points into, and leaves `*lasts` past
/// that NUL.
#[allow(non_snake_case)]
pub fn epicsStrtok_r(
    s: impl Into<CharPtr>,
    delim: impl CSrc,
    lasts: &impl Place<CharPtr>,
) -> CharPtr {
    let delim = delim.to_c_vec();
    let s = s.into();
    let s = if s.is_null() { lasts.get() } else { s };
    if s.is_null() {
        return s;
    }
    let token = s.with_c_bytes(|b| {
        let start = b.iter().take_while(|c| delim.contains(c)).count();
        let end = b[start..].iter().position(|c| delim.contains(c));
        (start < b.len()).then(|| (start, end.map(|e| start + e)))
    });
    let Some((start, end)) = token else {
        lasts.set(CharPtr::default());
        return CharPtr::default();
    };
    lasts.set(match end {
        Some(e) => {
            let d = s.offset(e as isize);
            d.set(0);
            d.offset(1)
        }
        None => CharPtr::default(),
    });
    s.offset(start as isize)
}

/// `malloc`, as the `T *` the result is stored in: `bytes / sizeof(T)`
/// elements, zeroed where C's are indeterminate. The memory lives while a
/// pointer into it does, so SNL code has no `free` to call.
pub fn malloc<T: Zeroed + Send + 'static>(bytes: usize) -> Ptr<T> {
    Ptr::alloc(bytes / std::mem::size_of::<T>().max(1))
}

/// `strchr`: a pointer into `s` at its first `c`, at its terminator for 0.
pub fn strchr(s: impl Into<CharPtr>, c: c_int) -> CharPtr {
    let s = s.into();
    // C converts `c` to `char`.
    let c = c as u8;
    let at = s.with_c_bytes(|b| match c {
        0 => Some(b.len()),
        c => b.iter().position(|&x| x == c),
    });
    at.map_or_else(CharPtr::default, |i| s.offset(i as isize))
}

/// `strstr`: a pointer into `s` at the first `needle`, `s` itself for an
/// empty one.
pub fn strstr(s: impl Into<CharPtr>, needle: impl CSrc) -> CharPtr {
    let needle = needle.to_c_vec();
    let s = s.into();
    let at = s.with_c_bytes(|b| match needle.len() {
        0 => Some(0),
        n => b.windows(n).position(|w| w == needle),
    });
    at.map_or_else(CharPtr::default, |i| s.offset(i as isize))
}

impl CArg<'_> {
    /// The argument as C reads an integer-class one; a pointer is its
    /// address.
    fn int(&self) -> Option<i64> {
        match self {
            CArg::Int(v) => Some(*v),
            CArg::UInt(v) => Some(*v as i64),
            CArg::Double(_) => None,
            CArg::Str(s) => Some(s.as_ref().map_or(0, |s| s.as_ptr() as i64)),
        }
    }
}

/// Why a directive printed nothing of its own.
enum Refused {
    /// An argument is missing, or of a class C would misread: the directive
    /// is printed back as written.
    Verbatim,
    /// glibc's `EILSEQ`: the call returns -1.
    Error,
}

/// One directive of `printf`, its arguments taken from `args`.
fn convert(
    out: &mut impl Sink,
    d: &Directive,
    args: &mut slice::Iter<'_, CArg<'_>>,
    errno: &io::Error,
) -> Result<(), Refused> {
    use Refused::*;
    let mut misread = false;
    let s = d.spec(|| match args.next().and_then(CArg::int) {
        Some(v) => v as c_int,
        None => {
            misread = true;
            0
        }
    });
    let takes_arg = b"diouxXcCsSpnfFeEgGaA".contains(&s.conv);
    let arg = takes_arg.then(|| args.next());
    if misread {
        return Err(Verbatim);
    }
    let arg = || arg.flatten().ok_or(Verbatim);
    let int = || arg()?.int().ok_or(Verbatim);
    // glibc reads `%c` and `%s` as wide under every length but `h`, `hh`.
    let wide =
        matches!(s.conv, b'C' | b'S') || !matches!(d.length, Length::None | Length::H | Length::Hh);
    let narrow = Spec {
        conv: s.conv.to_ascii_lowercase(),
        ..s
    };
    match s.conv {
        b'%' => out.put(b"%"),
        b'm' => {
            let text = crt_errno::strerror(errno);
            cfmt::print_str(out, &Spec { conv: b's', ..s }, text.as_bytes());
        }
        b'n' => {
            arg()?;
        }
        b'd' | b'i' | b'o' | b'u' | b'x' | b'X' => {
            cfmt::print_int(out, &s, d.int_arg(int()?));
        }
        b'c' | b'C' => {
            let v = int()?;
            // A wide character converts through the C locale, ASCII only.
            if wide && !(0..0x80).contains(&(v as u32)) {
                return Err(Error);
            }
            cfmt::print_char(out, &narrow, v as u8);
        }
        b's' | b'S' => match arg()? {
            CArg::Str(Some(_)) if wide => return Err(Verbatim),
            CArg::Str(v) => {
                cfmt::print_c_str(out, &narrow, v.as_deref());
            }
            CArg::Int(0) | CArg::UInt(0) => {
                cfmt::print_c_str(out, &narrow, None);
            }
            _ => return Err(Verbatim),
        },
        b'p' => cfmt::print_pointer(out, &s, int()? as usize),
        _ if takes_arg => match arg()? {
            // `ll`, `q` and `L` make it a `long double`.
            CArg::Double(v) if !matches!(d.length, Length::Ll | Length::BigL) => {
                cfmt::print_double(out, &s, *v);
            }
            _ => return Err(Verbatim),
        },
        _ => cfmt::print_unknown(out, &s),
    }
    Ok(())
}

/// `fmt` formatted with `args` into `out` as glibc's printf formats it, and
/// what C returns: its length, or -1, where a directive failed with the text
/// before it.
///
/// glibc's undefined behaviour is not copied: a directive whose argument is
/// missing or of a class C would misread (a double under `%d`, an integer
/// under `%f`, a nonzero one under `%s`) is printed back as written; it
/// takes the argument all the same. Positional `%n$` is not supported and
/// prints back the same way. `%n` stores nothing.
fn format(out: &mut Bounded<impl Sink>, fmt: &[u8], args: &[CArg<'_>], errno: &io::Error) -> c_int {
    let mut args = args.iter();
    let mut i = 0;
    while let Some(n) = fmt[i..].iter().position(|&c| c == b'%') {
        out.put(&fmt[i..i + n]);
        let d = Directive::parse(fmt, i + n);
        if d.base.conv == 0 {
            return -1;
        }
        match convert(out, &d, &mut args, errno) {
            Ok(()) => {}
            Err(Refused::Verbatim) => out.put(&fmt[i + n..d.end]),
            Err(Refused::Error) => return -1,
        }
        i = d.end;
    }
    out.put(&fmt[i..]);
    out.c_len()
}

/// C's `s + n` read as a string, copied: from offset `n` of the buffer to
/// the next NUL, so past the terminator it reads what `strcpy` left
/// there. An offset outside the buffer panics where C would read outside
/// the variable.
pub fn tail(s: impl CSrc, n: isize) -> CharPtr {
    let n = usize::try_from(n).ok();
    let rest = s.with_c_buffer(|b| {
        n.and_then(|n| b.get(n..))
            .map(|r| CharPtr::from_bytes(before_nul(r)))
    });
    rest.expect("string offset outside the buffer")
}

/// C's `s[n]` of a C string: byte `n` of the buffer, read as `tail` reads.
/// A literal or a copy ends at its last byte, so its end is the terminator.
pub fn char_at(s: impl CSrc, n: isize) -> c_char {
    let n = usize::try_from(n).ok();
    let b = s.with_c_buffer(|b| n.and_then(|n| b.get(n).copied().or((n == b.len()).then_some(0))));
    b.expect("string offset outside the buffer") as c_char
}

/// The IOC's stdout, in one write unless the text is past `BLOCK`.
#[derive(Default)]
struct Stdout(Vec<u8>);

impl Stdout {
    const BLOCK: usize = 64 * 1024;

    fn flush(&mut self) {
        stdio::stdout_bytes(&self.0);
        self.0.clear();
    }
}

impl Sink for Stdout {
    fn put(&mut self, text: &[u8]) {
        self.0.extend_from_slice(text);
        if self.0.len() > Self::BLOCK {
            self.flush();
        }
    }
}

/// `printf`, through the IOC's stdout.
pub fn printf(fmt: impl CSrc, args: &[CArg<'_>]) -> c_int {
    let errno = io::Error::last_os_error();
    let mut out = Bounded::new(Stdout::default(), usize::MAX);
    let len = format(&mut out, &fmt.to_c_vec(), args, &errno);
    out.out.flush();
    len
}

/// `sprintf`, bounded by the destination; the length returned is C's, the
/// text's whole length.
pub fn sprintf(dst: impl CDst, fmt: impl CSrc, args: &[CArg<'_>]) -> c_int {
    epicsSnprintf(dst, usize::MAX, fmt, args)
}

/// `epicsSnprintf`, C99's `snprintf`: at most `size - 1` bytes and the
/// terminator, nothing for a `size` of 0, and bounded by the destination
/// as `sprintf` is; the length returned is the whole text's.
#[allow(non_snake_case)]
pub fn epicsSnprintf(dst: impl CDst, size: usize, fmt: impl CSrc, args: &[CArg<'_>]) -> c_int {
    let errno = io::Error::last_os_error();
    let fmt = fmt.to_c_vec();
    let text = |room| {
        let mut out = Bounded::new(Vec::new(), room);
        let len = format(&mut out, &fmt, args, &errno);
        (out.out, len)
    };
    let Some(room) = size.checked_sub(1) else {
        return text(0).1;
    };
    dst.with_c_dst(|b| {
        let (text, len) = text(room.min(b.len()));
        put_terminated(b, 0, &text);
        len
    })
}

use epics_libcom_rs::runtime::scanf::{self, ScanNum};
pub use epics_libcom_rs::runtime::scanf::{ScanTarget, Scanned};

/// A variable type `sscanf` stores into: a conversion writes its own type's
/// bytes over the variable's, whatever the variable's type, and those past
/// its end are dropped where C writes on.
pub trait ScanStore {
    fn store(&mut self, value: Scanned<'_>);
}

macro_rules! scan_store_num {
    ($($t:ty),*) => {
        $(impl ScanStore for $t {
            fn store(&mut self, value: Scanned<'_>) {
                *self = self.stored(&value);
            }
        })*
    };
}

scan_store_num!(i8, u8, i16, u16, i32, u32, i64, u64, f32, f64);

impl ScanStore for SeqString {
    fn store(&mut self, value: Scanned<'_>) {
        value.write_over(self.bytes_mut())
    }
}

impl<const N: usize> ScanStore for [c_char; N] {
    fn store(&mut self, value: Scanned<'_>) {
        value.write_over(self.bytes_mut())
    }
}

impl<T: ScanStore> ScanTarget for SeqVar<T> {
    fn store(&self, value: Scanned<'_>) {
        self.modify(|v| v.store(value))
    }
}

impl<T: ScanStore, const N: usize, P: Place<[T; N]> + ?Sized> ScanTarget for At<'_, P, [T; N]> {
    fn store(&self, value: Scanned<'_>) {
        self.modify(|v| v.store(value))
    }
}

/// glibc's `sscanf` ([`scanf::sscanf`]), each destination taking its value
/// as [`ScanStore`] converts it.
pub fn sscanf(src: impl CSrc, fmt: impl CSrc, out: &[&dyn ScanTarget]) -> c_int {
    scanf::sscanf(src.to_c_vec(), fmt.to_c_vec(), out)
}

/// `atof`: the longest prefix `strtod` takes, 0 if none.
pub fn atof(s: impl CSrc) -> f64 {
    s.with_c_bytes(|b| stdlib::strtod(b).value)
}

/// `atoi`: glibc's `(int) strtol(s, NULL, 10)`.
pub fn atoi(s: impl CSrc) -> c_int {
    s.with_c_bytes(|b| stdlib::atoi(b))
}

/// `atol`: glibc's `strtol(s, NULL, 10)`.
pub fn atol(s: impl CSrc) -> c_long {
    s.with_c_bytes(|b| stdlib::strtol(b, 10).0)
}

/// `epicsThreadSleep`; `secs` in seconds. A state set's sleep is a block
/// point of its program's [`EventGate`](crate::pv::EventGate), and one that
/// returns at once a pass, as its `when` waits are; under a record's lock it
/// is neither.
#[allow(non_snake_case)]
pub fn epicsThreadSleep(secs: f64) {
    let sleep = || epics_base_rs::runtime::time::sleep_secs(secs);
    let Some((prog, ss)) = seq_find_state_set(SeqThreadId::current()) else {
        return sleep();
    };
    if Duration::try_from_secs_f64(secs).is_ok_and(|d| !d.is_zero()) {
        prog.gate().block(ss, sleep)
    } else {
        prog.gate().pass(ss)
    }
}

macro_rules! math1 {
    ($($c:ident => $m:ident),* $(,)?) => {
        $(#[doc = concat!("`", stringify!($c), "`.")]
        pub fn $c(x: f64) -> f64 {
            x.$m()
        })*
    };
}

math1!(
    fabs => abs, sin => sin, cos => cos, tan => tan, asin => asin, acos => acos,
    atan => atan, sqrt => sqrt, floor => floor, ceil => ceil, exp => exp,
    log => ln, log10 => log10,
);

/// `atan2`.
pub fn atan2(y: f64, x: f64) -> f64 {
    y.atan2(x)
}

/// `pow`.
pub fn pow(x: f64, y: f64) -> f64 {
    x.powf(y)
}

/// C's truth test of a value whose type only its expression knows (a
/// foreign call's result): `v != 0`. The argument fixes `T`, which a bare
/// `v != Default::default()` leaves to inference, and a second
/// `PartialEq` impl for the type anywhere in the crate graph (serde_json's
/// for `i32`) makes that ambiguous.
pub fn truth<T: Default + PartialEq>(v: T) -> bool {
    v != T::default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::var::Zeroed;

    /// Zero is false, anything else true, `-0.0` and NaN as C compares
    /// them; and it type-checks beside another `PartialEq` impl for `i32`.
    #[test]
    fn truth_is_c_s_test_against_zero() {
        struct Other;
        impl PartialEq<Other> for i32 {
            fn eq(&self, _: &Other) -> bool {
                false
            }
        }
        let call = |v: c_int| v;
        assert!(!truth(call(0)));
        assert!(truth(call(-3)));
        assert!(!truth(0.0f64));
        assert!(!truth(-0.0f64));
        assert!(truth(f64::NAN));
        assert!(truth(0.5f32));
        assert!(!truth(0u16));
        assert!(truth(true));
    }

    fn text<const N: usize>(v: &SeqVar<[c_char; N]>) -> Vec<u8> {
        v.to_c_vec()
    }

    /// The bytes that fit, one shorter, as long and one longer than the
    /// destination, zeros after them, and those past a NUL.
    #[test]
    fn init_text_fills_an_array_and_keeps_a_string_s_terminator() {
        assert_eq!(init_text::<[u8; 4]>("abc"), *b"abc\0");
        assert_eq!(init_text::<[u8; 4]>("abcd"), *b"abcd");
        assert_eq!(init_text::<[u8; 4]>("abcde"), *b"abcd");
        assert_eq!(init_text::<[i8; 3]>(&b"\xff"[..]), [-1, 0, 0]);
        assert_eq!(init_text::<[u8; 6]>("a\0bc"), *b"a\0bc\0\0");
        let s: SeqString = init_text("a\0bc");
        assert_eq!(s.as_buffer()[..5], *b"a\0bc\0");
        let long = [b'x'; MAX_STRING_SIZE + 1];
        let s: SeqString = init_text(std::str::from_utf8(&long).unwrap());
        assert_eq!(s.as_buffer()[MAX_STRING_SIZE - 2..], *b"x\0");
    }

    fn next_text<T: InitText>(l: &mut InitList<Char>) -> T {
        let mut dst = T::init_text(&[]);
        l.text(&mut dst);
        dst
    }

    #[test]
    fn init_list_gives_a_row_a_text_or_its_characters() {
        let mut l = InitList::new().with(b'a').with(98).with('c').with("de");
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"ab");
        assert_eq!(next_text::<[i8; 2]>(&mut l), [b'c' as i8, 0]);
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"de");
        assert_eq!(next_text::<[u8; 2]>(&mut l), [0; 2]);
        let l = InitList::new().with(InitList::new().with(b'a')).with(b'b');
        assert_eq!(init_text::<[u8; 3]>(l), *b"ab\0");
        let mut l = InitList::new().with("abc").with(b'd');
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"ab");
        assert_eq!(next_text::<SeqString>(&mut l).as_buffer()[..2], *b"d\0");
        let mut l = (0..=MAX_STRING_SIZE).fold(InitList::new(), |l, _| l.with(b'x'));
        let s: SeqString = next_text(&mut l);
        assert_eq!(s.as_bytes().len(), MAX_STRING_SIZE - 1);
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"x\0");
    }

    /// A companion's type is a text by its `CSrc` alone, in a variable, a row
    /// and braces.
    #[test]
    fn every_c_src_initializes_a_text() {
        struct Label(&'static str);
        impl CSrc for Label {
            fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
                self.0.with_c_buffer(f)
            }
        }
        assert_eq!(init_text::<[u8; 4]>(Label("abc")), *b"abc\0");
        let braces = InitList::new().with(Label("cd"));
        let mut l = InitList::new().with(b'a').with(Label("b")).with(braces);
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"a\0");
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"b\0");
        assert_eq!(next_text::<[u8; 2]>(&mut l), *b"cd");
    }

    /// As C's `{2, 3}`: a whole text, a row of it, and in the place of one
    /// character the first, whatever their sign.
    #[test]
    fn an_array_of_characters_initializes_as_braces_do() {
        fn check<B: Copy>(b: [B; 2])
        where
            [B; 2]: InitValue<Char>,
        {
            assert_eq!(init_text::<[u8; 3]>(b), [2, 3, 0]);
            let mut rows = [[0u8; 2]; 2];
            let mut l = InitList::new().with([b, b]);
            l.array(rows.iter_mut(), |l, r| l.text(r));
            assert_eq!(rows, [[2, 3]; 2]);
            let mut l = InitList::new().with("a").with(b'c').with(b).with(b);
            assert_eq!(next_text::<[u8; 2]>(&mut l), *b"a\0");
            assert_eq!(next_text::<[u8; 2]>(&mut l), [b'c', 2]);
            assert_eq!(next_text::<[u8; 2]>(&mut l), [2, 3]);
        }
        check::<u8>([2, 3]);
        check::<i8>([2, 3]);
        assert_eq!(init_text::<[u8; 2]>([-1i8, 5]), [255, 5]);
        let pointer: &[c_char; 2] = &[2, 3];
        let braces = InitList::new().with(pointer);
        assert_eq!(init_text::<[u8; 3]>(braces), [2, 3, 0]);
    }

    /// A companion's `let mut buf = [0; 8];` is C's `char buf[8]`.
    #[test]
    fn a_c_function_tells_the_element_type_of_a_buffer() {
        let mut buf = [0; 8];
        buf[0] = 97;
        let text = &buf;
        assert_eq!((strcmp(text, "a"), strlen(buf)), (0, 1));
    }

    /// A value a row short, as long, one longer than the row, and one that
    /// is an element; braces end with their row.
    #[test]
    fn init_list_gives_a_row_an_array_or_its_elements() {
        fn fill(braces: InitList<i32>) -> [[i32; 2]; 3] {
            let mut m = [[0; 2]; 3];
            let mut l = InitList::new().with(braces);
            l.array(&mut m, |l, row| l.array(row, InitList::value));
            m
        }
        let l = || InitList::new();
        assert_eq!(
            fill(l().with([1u8]).with([2.9, 3.0])),
            [[1, 0], [2, 3], [0; 2]]
        );
        assert_eq!(fill(l().with([1, 2, 3]).with(4)), [[1, 2], [4, 0], [0; 2]]);
        assert_eq!(
            fill(l().with(1).with(2).with([3, 4])),
            [[1, 2], [3, 4], [0; 2]]
        );
        assert_eq!(
            fill(l().with(1).with([2, 9]).with(3)),
            [[1, 2], [3, 0], [0; 2]]
        );
        assert_eq!(
            fill(l().with(l().with([[1, 2], [3, 4]]).with([5, 6]))),
            [[1, 5], [0; 2], [0; 2]],
        );
        assert_eq!(fill(l().with([[1, 2], [3, 4]])), [[1, 3], [0; 2], [0; 2]]);
    }

    /// C's characters of a whole array, those after a 0 too.
    #[test]
    fn init_text_takes_an_array_of_characters() {
        assert_eq!(init_text::<[u8; 4]>([1, 0, 3]), [1, 0, 3, 0]);
        assert_eq!(init_text::<[i8; 2]>([255u8, 0, 7]), [-1, 0]);
    }

    #[test]
    fn strcpy_leaves_the_bytes_past_the_terminator() {
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        strcpy(&v, "abcdef");
        strcpy(&v, "xy");
        let raw = v.get().map(|c| c as u8);
        assert_eq!(&raw, b"xy\0def\0\0");
    }

    #[test]
    fn a_char_pointer_writes_from_where_it_points_to_its_variable_s_end() {
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        strcpy(&v, "abcdef");
        strcpy(v.at(2).ptr(), "XY");
        assert_eq!(&v.get().map(|c| c as u8), b"abXY\0f\0\0");
        assert_eq!(sprintf(v.at(6).ptr(), "%d", &[123.into()]), 3);
        assert_eq!(&v.get().map(|c| c as u8), b"abXY\0f1\0");
        strcat(v.at(0).ptr(), "Z");
        strncpy(v.at(5).ptr(), "q", 3);
        assert_eq!(&v.get().map(|c| c as u8), b"abXYZq\0\0");
    }

    /// EnsembleTrajectoryScan.st:396, MM4005_trajectoryScan.st:417:
    /// `&a[i]` passed with no prototype is the element's place,
    /// `&seqg_var.a.at(i)`.
    #[test]
    fn a_character_s_place_is_a_char_pointer_to_it() {
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        strcpy(&v, "ab");
        assert_eq!(sprintf(v.at(2), "%d", &[45.into()]), 2);
        assert_eq!(atoi(v.at(1)), 0);
        assert_eq!(atoi(v.at(2)), 45);
        let s = <SeqVar<SeqString>>::zeroed();
        strcpy(&s, "xyz");
        strcpy(s.at(1), "Q");
        assert_eq!(s.to_c_vec(), b"xQ");
        assert_eq!(strcmp(s.at(0), "xQ"), 0);
        sprintf(&v, "<%s>", &[(&s.at(1)).into()]);
        assert_eq!(text(&v), b"<Q>");
    }

    #[test]
    fn a_source_inside_the_destination_is_read_first() {
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        strcpy(&v, "abc");
        strcat(v.at(0).ptr(), &v);
        assert_eq!(text(&v), b"abcabc");
    }

    #[test]
    #[should_panic(expected = "null pointer passed as a C destination")]
    fn a_null_destination_panics() {
        strcpy(CharPtr::default(), "x");
    }

    #[test]
    #[should_panic(expected = "write through a pointer to a string literal")]
    fn a_literal_destination_panics() {
        strcpy(CharPtr::from("ab"), "x");
    }

    /// MM4005_trajectoryScan.st:495-502: tokens of `stringIn`, which
    /// `p` points into.
    #[test]
    fn epics_strtok_r_cuts_its_string_in_place() {
        let string_in = <SeqVar<[c_char; 32]>>::zeroed();
        strcpy(&string_in, ",15TQ,,1TH2.7,1TP2.65");
        let tok_save = <SeqVar<CharPtr>>::zeroed();
        let p = epicsStrtok_r(&string_in, ",", &tok_save);
        assert_eq!(p, string_in.at(1).ptr());
        assert_eq!(p.to_c_vec(), b"15TQ");
        assert_eq!(text(&string_in), b",15TQ");
        assert_eq!(tok_save.get(), string_in.at(6).ptr());
        let p = epicsStrtok_r(CharPtr::default(), ",", &tok_save);
        assert_eq!(atof(p.offset(3)), 2.7);
        let p = epicsStrtok_r(CharPtr::default(), ",", &tok_save);
        assert_eq!(p.to_c_vec(), b"1TP2.65");
        assert!(tok_save.get().is_null());
        assert!(epicsStrtok_r(CharPtr::default(), ",", &tok_save).is_null());
        // only delimiters left: no token, and `*lasts` is cleared
        strcpy(&string_in, "a,,");
        assert_eq!(epicsStrtok_r(&string_in, ",", &tok_save).to_c_vec(), b"a");
        assert!(!tok_save.get().is_null());
        assert!(epicsStrtok_r(CharPtr::default(), ",", &tok_save).is_null());
        assert!(tok_save.get().is_null());
    }

    /// XPS_trajectoryScan.st:163-165: `axisName[i] = malloc(NAME_LEN);`
    /// then `sprintf(axisName[i], "%s.%s", ...)`.
    #[test]
    fn malloc_is_a_zeroed_run_its_pointers_share() {
        let axis_name = <SeqVar<[CharPtr; 2]>>::zeroed();
        axis_name.at(1).set(malloc(64));
        let n = sprintf(axis_name.at(1).get(), "%s.%s", &["G1".into(), "P1".into()]);
        assert_eq!(n, 5);
        assert_eq!(axis_name.get()[1].to_c_vec(), b"G1.P1");
        assert!(axis_name.at(0).get().is_null());
        let d: Ptr<f64> = malloc(3 * 8);
        d.offset(2).set(1.5);
        assert_eq!((d.get(), d.offset(2).get()), (0.0, 1.5));
    }

    #[test]
    #[should_panic(expected = "pointer past its object")]
    fn past_a_malloc_panics() {
        malloc::<i32>(8).offset(2).get();
    }

    /// editSseq.st:159-161: `s = strchr(recordName, '.'); *s = '\0';`.
    #[test]
    fn strchr_points_into_its_string() {
        let v = <SeqVar<SeqString>>::zeroed();
        strcpy(&v, "rec.VAL");
        let s = strchr(&v, '.' as c_int);
        assert_eq!(s, v.at(3).ptr());
        s.set(0);
        assert_eq!(v.get().as_bytes(), b"rec");
        assert!(strchr(&v, '/' as c_int).is_null());
        assert_eq!(strchr(&v, 0), v.at(3).ptr());
        assert_eq!(strchr("a/b", '/' as c_int).to_c_vec(), b"/b");
    }

    #[test]
    fn strstr_points_into_its_string() {
        let w = <SeqVar<[SeqString; 2]>>::zeroed();
        strcpy(w.at(1), "x:m1.VAL");
        assert_eq!(strstr(&w.at(1), "m1"), w.at(1).at(2).ptr());
        assert_eq!(strstr(&w.at(1), ""), w.at(1).at(0).ptr());
        assert!(strstr(&w.at(1), "m2").is_null());
        assert!(strstr(&w.at(0), "m1").is_null());
    }

    #[test]
    fn strcpy_into_a_too_small_buffer_keeps_its_terminator() {
        let v = <SeqVar<[c_char; 4]>>::zeroed();
        strcpy(&v, "abcdef");
        assert_eq!(text(&v), b"abc");
    }

    #[test]
    fn strcat_appends_at_the_terminator_and_stops_at_the_end() {
        let v = <SeqVar<SeqString>>::zeroed();
        strcpy(&v, "xxx:m1");
        strcat(&v, ".RBV");
        assert_eq!(v.get().as_bytes(), b"xxx:m1.RBV");
        strcat(&v, [b'y'; 64].as_slice());
        assert_eq!(v.get().as_bytes().len(), 39);
    }

    #[test]
    fn strncpy_pads_short_and_leaves_long_unterminated() {
        let v = <SeqVar<[c_char; 6]>>::zeroed();
        strcpy(&v, "zzzzz");
        strncpy(&v, "ab", 4);
        assert_eq!(v.get().map(|c| c as u8), *b"ab\0\0z\0");
        strncpy(&v, "123456", 6);
        assert_eq!(v.get().map(|c| c as u8), *b"123456");
    }

    #[test]
    fn strcmp_orders_as_unsigned_char() {
        assert_eq!(strcmp("abc", "abc"), 0);
        assert!(strcmp("ab", "abc") < 0);
        assert!(strcmp("\u{e9}", "z") > 0);
    }

    #[test]
    fn a_variable_copies_into_itself_and_its_neighbours() {
        let v = <SeqVar<[SeqString; 2]>>::zeroed();
        let w = <SeqVar<SeqString>>::zeroed();
        strcpy(&w, "m1");
        strcat(&w, &w);
        assert_eq!(w.to_c_vec(), b"m1m1");
        strcpy(v.at(0), &w);
        strcpy(v.at(1), v.at(0));
        assert_eq!(strcmp(v.at(1), &w), 0);
        assert_eq!(strlen(v.at(1)), 4);
        let CArg::Str(Some(s)) = CArg::from(&v.at(1)) else {
            panic!("a string")
        };
        assert_eq!(&*s, b"m1m1");
    }

    fn formatted(fmt: &str, args: &[CArg<'_>], errno: i32) -> (Vec<u8>, c_int) {
        let mut out = Bounded::new(Vec::new(), usize::MAX);
        let errno = io::Error::from_raw_os_error(errno);
        let n = format(&mut out, fmt.as_bytes(), args, &errno);
        (out.out, n)
    }

    /// `format` against glibc's `snprintf`, each argument given as C passes
    /// it and as the port does.
    #[cfg(all(unix, target_env = "gnu"))]
    macro_rules! same_as_glibc {
        ($errno:expr, $fmt:expr $(, $c:expr => $rs:expr)* $(,)?) => {{
            let fmt = std::ffi::CString::new($fmt).unwrap();
            let mut buf = vec![0u8; 512];
            // SAFETY: errno is this thread's; each conversion in `fmt` takes
            // the argument passed for it, and `buf` is writable for its
            // whole length, the size passed.
            let n = unsafe {
                *libc::__errno_location() = $errno;
                libc::snprintf(buf.as_mut_ptr().cast(), buf.len(), fmt.as_ptr() $(, $c)*)
            };
            let len = buf.iter().position(|&b| b == 0).unwrap();
            let want = if n < 0 { &buf[..len] } else { &buf[..n as usize] };
            let got = formatted($fmt, &[$(CArg::from($rs)),*], $errno);
            assert_eq!((&got.0[..], got.1), (want, n), "{}", $fmt);
        }};
    }

    #[cfg(all(unix, target_env = "gnu"))]
    #[test]
    fn printf_matches_glibc() {
        use std::ffi::c_void;
        let s = std::ffi::CString::new("ab").unwrap();
        let null = std::ptr::null::<c_char>();
        same_as_glibc!(0, "%s %d %% %g %f|", s.as_ptr() => "ab", 42 => 42, 1.5 => 1.5, 2.25 => 2.25);
        same_as_glibc!(0, "%*s|%-*d|%.*f", 5 => 5, s.as_ptr() => "ab", -4 => -4, 7 => 7, -1 => -1, 0.5 => 0.5);
        same_as_glibc!(
            0,
            "%.3e %8.4f %c %.4e %e %u %.3f %1.1d %02d %x %ld %i %.4f %3d %1d",
            1234.5 => 1234.5, -0.25 => -0.25, b'q' as c_int => b'q', 1e-7 => 1e-7, 6.0 => 6.0,
            3000000000u32 => 3000000000u32, 2.0f64 / 3.0 => 2.0f64 / 3.0, 0 => 0, 5 => 5,
            255 => 255, -9i64 => -9i64, -3 => -3, 0.1 => 0.1, 7 => 7, 1 => 1,
        );
        // C narrows an int argument to the length modifier.
        same_as_glibc!(0, "%hhd %hd %hu %d %hhx|", 300 => 300, 70000 => 70000, -1 => -1,
            5 => 0x1_0000_0005i64, -1 => -1);
        same_as_glibc!(0, "%s|%.3s|%8s|%ls", null => CArg::Str(None), null => CArg::Str(None),
            null => 0, std::ptr::null::<libc::wchar_t>() => CArg::Str(None));
        same_as_glibc!(0, "%5%|%-08%|%*y|%-+08.3hy", 4 => 4);
        same_as_glibc!(libc::ENOENT, "[%-30m|%.5m]");
        same_as_glibc!(0, "%p|%-8p|%08p|%+p", std::ptr::null::<c_void>() => 0,
            0x1234 as *const c_void => 0x1234, 0x1234 as *const c_void => 0x1234u32,
            0x1234 as *const c_void => 0x1234);
        same_as_glibc!(0, "%lc|%5C|%lc|%hc", b'A' as std::ffi::c_uint => b'A', b'z' as std::ffi::c_uint => b'z',
            0 as std::ffi::c_uint => 0, 0x141 => 0x141);
        let mut count: c_int = -1;
        same_as_glibc!(0, "x%n%d", &raw mut count => 0, 7 => 7);
        assert_eq!(count, 1);
        // glibc's -1, with the text up to the failing directive.
        same_as_glibc!(0, "ab%-5");
        same_as_glibc!(0, "ab%d%", 3 => 3);
        same_as_glibc!(0, "a%lc|", 0xe9 as std::ffi::c_uint => 0xe9);
        same_as_glibc!(0, "ab%2147483648d|", 3 => 3);
        same_as_glibc!(0, "ab%.99999999999999999999999d|", 3 => 3);
    }

    #[test]
    fn a_misread_or_missing_argument_prints_the_directive_back() {
        let cases: [(&str, Vec<CArg<'_>>, &str); 7] = [
            (
                "%d|%f|%s|",
                vec![1.5.into(), 2.into(), 5.into()],
                "%d|%f|%s|",
            ),
            ("%5.1f %d", vec![1.0.into()], "  1.0 %d"),
            ("%*d|%s", vec![1.5.into(), 3.into(), "x".into()], "%*d|x"),
            (
                "%ls|%Lf|%llf",
                vec!["ab".into(), 1.0.into(), 1.0.into()],
                "%ls|%Lf|%llf",
            ),
            ("%c%c", vec![b'o'.into(), b'k'.into()], "ok"),
            ("%1$d", vec![4.into()], "%1$d"),
            ("%p %x", vec![2.5.into(), (-1).into()], "%p ffffffff"),
        ];
        for (fmt, args, want) in cases {
            let (out, n) = formatted(fmt, &args, 0);
            assert_eq!(
                (&out[..], n),
                (want.as_bytes(), want.len() as c_int),
                "{fmt}"
            );
        }
    }

    #[test]
    fn epics_snprintf_keeps_size_less_one_and_returns_the_whole_length() {
        // EnsembleTrajectoryScan.st:418 epicsSnprintf(buildMessage, MSGSIZE, ...)
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        assert_eq!(epicsSnprintf(&v, 4, "m%d at %d", &[1.into(), 23.into()]), 8);
        assert_eq!(text(&v), b"m1 ");
        strcpy(&v, "keep");
        assert_eq!(epicsSnprintf(&v, 0, "x", &[]), 1);
        assert_eq!(text(&v), b"keep");
        assert_eq!(epicsSnprintf(&v, 1, "x", &[]), 1);
        assert_eq!(text(&v), b"");
        assert_eq!(epicsSnprintf(&v, 40, "%s", &["abcdefghij".into()]), 10);
        assert_eq!(text(&v), b"abcdefg");
    }

    /// The counts are the program's own or an operator's, by a `*`.
    #[test]
    fn a_huge_count_fills_only_the_destination() {
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        let max = c_int::MAX;
        for (fmt, args, len, want) in [
            (
                "a%*d",
                vec![2_000_000_000.into(), 7.into()],
                2_000_000_001,
                "a      ",
            ),
            ("%.*d", vec![max.into(), 7.into()], max, "0000000"),
            (
                "%.*f",
                vec![2_000_000_000.into(), 1.5.into()],
                2_000_000_002,
                "1.50000",
            ),
            ("a%*d", vec![max.into(), 7.into()], -1, "a      "),
            ("a%2147483648d", vec![7.into()], -1, "a"),
        ] {
            assert_eq!(epicsSnprintf(&v, 8, fmt, &args), len, "{fmt}");
            assert_eq!(text(&v), want.as_bytes(), "{fmt}");
        }
    }

    #[test]
    fn sprintf_stops_at_the_destination_and_returns_the_whole_length() {
        let v = <SeqVar<[c_char; 4]>>::zeroed();
        assert_eq!(sprintf(&v, "%d", &[12345.into()]), 5);
        assert_eq!(text(&v), b"123");
        let w = <SeqVar<[SeqString; 2]>>::zeroed();
        strcpy(w.at(0), "m1");
        let n = sprintf(w.at(1), "%s.%s", &[(&w.at(0)).into(), "RBV".into()]);
        assert_eq!((n, w.at(1).to_c_vec()), (6, b"m1.RBV".to_vec()));
        // The format and the arguments are read before the destination.
        assert_eq!(sprintf(w.at(0), w.at(0), &[]), 2);
        assert_eq!(w.at(0).to_c_vec(), b"m1");
        assert_eq!(sprintf(&v, "ab%", &[]), -1);
        assert_eq!(text(&v), b"ab");
    }

    #[test]
    fn printf_writes_the_thread_stdout() {
        #[derive(Clone, Default)]
        struct Sink(std::rc::Rc<std::cell::RefCell<Vec<u8>>>);
        impl io::Write for Sink {
            fn write(&mut self, b: &[u8]) -> io::Result<usize> {
                self.0.borrow_mut().extend_from_slice(b);
                Ok(b.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let sink = Sink::default();
        let n = stdio::redirect_stdout(sink.clone(), || {
            printf("%s=%.2f\n", &["x".into(), 0.5.into()])
        });
        assert_eq!(n, 7);
        assert_eq!(&*sink.0.borrow(), b"x=0.50\n");
    }

    #[cfg(all(unix, target_env = "gnu"))]
    unsafe extern "C" {
        /// What C99 code calls as `sscanf`; the `sscanf` symbol is the
        /// pre-C99 one, where `%a` is the allocation modifier.
        fn __isoc99_sscanf(s: *const c_char, fmt: *const c_char, ...) -> c_int;
    }

    /// A destination of the comparison with glibc.
    trait Checked {
        fn target(&self) -> &dyn ScanTarget;
        fn bytes(&self) -> Vec<u8>;
    }

    impl<T: ScanStore + Copy> Checked for SeqVar<T> {
        fn target(&self) -> &dyn ScanTarget {
            self
        }
        fn bytes(&self) -> Vec<u8> {
            let v = self.get();
            // SAFETY: `v` is a plain number or byte array, every byte of
            // which is initialised.
            unsafe { std::slice::from_raw_parts((&raw const v).cast::<u8>(), size_of::<T>()) }
                .to_vec()
        }
    }

    /// `sscanf` against glibc's `sscanf` into zeroed destinations of the
    /// types given, compared byte for byte.
    #[cfg(all(unix, target_env = "gnu"))]
    macro_rules! same_as_glibc_scan {
        ($input:expr, $fmt:expr $(, $t:ty)* $(,)?) => {{
            let (input, fmt): (&str, &str) = ($input, $fmt);
            let mut c_bufs = [[0u64; 8]; 4];
            let p: Vec<*mut std::ffi::c_void> = c_bufs.iter_mut().map(|b| b.as_mut_ptr().cast()).collect();
            let (ci, cf) = (std::ffi::CString::new(input).unwrap(), std::ffi::CString::new(fmt).unwrap());
            // SAFETY: each destination is 64 writable, aligned bytes, more
            // than any conversion in these formats stores.
            let c_n = unsafe { __isoc99_sscanf(ci.as_ptr(), cf.as_ptr(), p[0], p[1], p[2], p[3]) };
            let vars: Vec<Box<dyn Checked>> = vec![$(Box::new(<SeqVar<$t>>::zeroed())),*];
            let targets: Vec<&dyn ScanTarget> = vars.iter().map(|v| v.target()).collect();
            let n = scanf::sscanf(input, fmt, &targets);
            assert_eq!(n, c_n, "{input:?} {fmt:?}");
            for (i, v) in vars.iter().enumerate() {
                let b = v.bytes();
                let c = &bytemuck::cast_slice::<u64, u8>(&c_bufs[i])[..b.len()];
                assert_eq!(b, c, "{input:?} {fmt:?} destination {i}");
            }
        }};
    }

    #[cfg(all(unix, target_env = "gnu"))]
    #[test]
    fn sscanf_matches_glibc() {
        use std::ffi::{c_long, c_ulong};
        type S = [c_char; 16];
        // The 16 programs' formats.
        same_as_glibc_scan!("7", "%d", i32);
        same_as_glibc_scan!("1 2 3 4294967295", "%u%u%u%u", u32, u32, u32, u32);
        same_as_glibc_scan!("XIAHSC-A-12", "XIAHSC-%c-%d%s", c_char, i32, S);
        same_as_glibc_scan!("B-3 x", "%c-%d%s", c_char, i32, S);
        same_as_glibc_scan!("!ID %R 123", "%*s %*s %d", i32);
        same_as_glibc_scan!("2.5e-3", "%lg", f64);
        // Integers, their prefixes, widths and narrowing.
        for input in [
            "0x1A",
            "017",
            "0x",
            "0xg",
            "-0x10",
            "+",
            "-",
            " -12abc",
            "99999999999",
            "1e5",
        ] {
            // Pinned in `sscanf_follows_c11_where_older_glibc_did_not`.
            if !matches!(input, "0x" | "0xg") {
                same_as_glibc_scan!(input, "%i", i32);
                same_as_glibc_scan!(input, "%x%n", u32, i32);
            }
            same_as_glibc_scan!(input, "%2d%n", i32, i32);
            same_as_glibc_scan!(input, "%o", u32);
        }
        same_as_glibc_scan!("12345", "%2d%3d", i32, i32);
        same_as_glibc_scan!("-5", "%1d%d", i32, i32);
        same_as_glibc_scan!("0x1f", "%3x", u32);
        same_as_glibc_scan!("300 70000 -1", "%hhd %hd %hu", i8, i16, u16);
        same_as_glibc_scan!("-1 9223372036854775807", "%ld %lld", c_long, i64);
        same_as_glibc_scan!("-1 4294967296", "%lu %llx", c_ulong, u64);
        same_as_glibc_scan!("(nil) (NIL) 0x1234 (ni", "%p %p %p %p", u64, u64, u64, u64);
        same_as_glibc_scan!("(nil)", "%4p", u64);
        // A conversion stores its own width, whatever the variable's type.
        same_as_glibc_scan!("200 -1 1ff", "%hhd %hhi %hhx", i16, i32, u16);
        same_as_glibc_scan!("-1 70000", "%hd %hu", i32, i64);
        same_as_glibc_scan!("-1 -1", "%d %u", i64, f64);
        same_as_glibc_scan!("1.5 2.5", "%f %lf", f64, i32);
        same_as_glibc_scan!("ab 7", "%s %d", i32, S);
        same_as_glibc_scan!("abcdef", "%s", [c_char; 4]);
        same_as_glibc_scan!("xyz", "%2c", i32);
        // Floats.
        for input in [
            "1.5",
            "-2e3",
            "0x1p-2",
            "0X1.8P+1",
            "inf",
            "-INFINITY",
            "infinx",
            "info",
            "nan",
            "nax",
            ".5",
            "-.",
            ".",
            "0x",
            "0xp1",
            "1.2.3",
            "+",
            "1e5.5",
            "3.4028236e38",
            "1.00000005960464477539",
            // Rounds to a double halfway between two floats.
            "1.000000059604644775390625001",
            "7e-46",
        ] {
            same_as_glibc_scan!(input, "%f%n", f32, i32);
            same_as_glibc_scan!(input, "%lf%n", f64, i32);
            // Pinned in `sscanf_follows_c11_where_older_glibc_did_not`.
            if !matches!(input, "-2e3" | "7e-46") {
                same_as_glibc_scan!(input, "%3le%n", f64, i32);
            }
        }
        same_as_glibc_scan!("1.5 2", "%a %lA", f32, f64);
        // Strings, characters and sets.
        same_as_glibc_scan!("abcdef ghi", "%3c|%s", S, S);
        same_as_glibc_scan!("abcdef ghi", "%3c%s %2s%n", S, S, S, i32);
        same_as_glibc_scan!("x,y,z", "%[^,],%[a-y],%n", S, S, i32);
        same_as_glibc_scan!("]-a-q", "%[]-a]%n", S, i32);
        same_as_glibc_scan!("--9", "%[-0-9]", S);
        same_as_glibc_scan!("abc", "%[0-9]", S);
        same_as_glibc_scan!("abc", "%2[a-z]%c", S, c_char);
        same_as_glibc_scan!("abc", "%[a-z", S);
        // Wide characters in the C locale.
        type W = [c_char; 32];
        same_as_glibc_scan!("abc", "%lc", i32);
        same_as_glibc_scan!(" a", "%lc", i32);
        same_as_glibc_scan!("abc", "%3lc", W);
        same_as_glibc_scan!(" ab cd", "%ls%n", W, i32);
        same_as_glibc_scan!("abcdef", "%3ls %S", W, W);
        same_as_glibc_scan!("ab", "%C%Lc", i32, i32);
        same_as_glibc_scan!(" a  b", "%C%S", i32, W);
        same_as_glibc_scan!("abc1", "%l[a-z]%n", W, i32);
        same_as_glibc_scan!("1", "%l[a-z]", W);
        same_as_glibc_scan!("abc", "%2l[a-z]", W);
        same_as_glibc_scan!("", "%lc", i32);
        same_as_glibc_scan!("", "%ls", W);
        same_as_glibc_scan!("abc", "%*ls%n", i32);
        same_as_glibc_scan!("ab", "%hlc", i32);
        same_as_glibc_scan!("\u{e9}", "%lc", i32);
        same_as_glibc_scan!("a\u{e9}", "%2lc", W);
        same_as_glibc_scan!("a\u{e9}b", "%ls", W);
        same_as_glibc_scan!("a\u{e9}b,", "%l[^,]%n", W, i32);
        same_as_glibc_scan!("\u{e9}a", "%l[^a]", W);
        // Literals, whitespace, `%%`, `%n` and the end of input.
        same_as_glibc_scan!("a  %  b", "a %% %c%n", c_char, i32);
        same_as_glibc_scan!("a b", "a%c", c_char);
        same_as_glibc_scan!("a b", "a %c", c_char);
        same_as_glibc_scan!("12", "%d%n %n", i32, i32, i32);
        same_as_glibc_scan!("", "%d", i32);
        same_as_glibc_scan!("   ", "%s", S);
        same_as_glibc_scan!("   ", " x", i32);
        same_as_glibc_scan!("abc", "%d", i32);
        same_as_glibc_scan!("5", "%d x", i32);
        same_as_glibc_scan!("5", "%d%", i32);
        same_as_glibc_scan!("5 6", "%*d %d %2$d", i32, i32);
        same_as_glibc_scan!("ab", "%b", S);
    }

    /// `sscanf` into zeroed destinations of the types given, against the
    /// values given.
    macro_rules! scans_as {
        ($input:expr, $fmt:expr, $n:expr $(, $t:ty = $want:expr)* $(,)?) => {{
            let (input, fmt): (&str, &str) = ($input, $fmt);
            let vars: Vec<Box<dyn Checked>> = vec![$(Box::new(<SeqVar<$t>>::zeroed())),*];
            let wants: Vec<Box<dyn Checked>> = vec![$(Box::new(<SeqVar<$t>>::new($want))),*];
            let targets: Vec<&dyn ScanTarget> = vars.iter().map(|v| v.target()).collect();
            let n = scanf::sscanf(input, fmt, &targets);
            assert_eq!(n, $n, "{input:?} {fmt:?}");
            for (i, (v, want)) in vars.iter().zip(&wants).enumerate() {
                assert_eq!(v.bytes(), want.bytes(), "{input:?} {fmt:?} destination {i}");
            }
        }};
    }

    /// The C11 7.21.6.2p10 matching failures glibc 2.42 adopted (BZ #12701)
    /// and the NaN `(n-char-sequence)` 2.41 reads (BZ #30647), as glibc 2.43
    /// scans them; a host with an older glibc scans them otherwise, so
    /// `sscanf_matches_glibc` leaves them out.
    #[test]
    fn sscanf_follows_c11_where_older_glibc_did_not() {
        type S = [c_char; 16];
        let s = |b: &[u8]| {
            let mut a: S = [0; 16];
            a.iter_mut().zip(b).for_each(|(a, &b)| *a = b as c_char);
            a
        };
        // A `0x` with no digit after it.
        for (input, fmt) in [
            ("0x", "%i%n"),
            ("0x", "%x%n"),
            ("0X", "%X%n"),
            ("-0x", "%i%n"),
            ("+0x", "%x%n"),
            ("0xg", "%i%n"),
            ("0xg", "%x%n"),
            ("0xg", "%p%n"),
            ("0x", "%p%n"),
            ("0x1f", "%2x%n"),
            ("0x1f", "%2i%n"),
            ("-0x1", "%3i%n"),
        ] {
            scans_as!(input, fmt, 0, u64 = 0, i32 = 0);
        }
        scans_as!("0x(nil)", "%p%n", 1, u64 = 0, i32 = 7);
        // No digit in the significand or after the exponent character.
        for input in ["1e", "1e+", "1e+x"] {
            scans_as!(input, "%f%n", 0, f32 = 0.0, i32 = 0);
            scans_as!(input, "%lf%n", 0, f64 = 0.0, i32 = 0);
            scans_as!(input, "%3le%n", 0, f64 = 0.0, i32 = 0);
        }
        for (input, fmt) in [
            ("-2e3", "%3le%n"),
            ("7e-46", "%3le%n"),
            ("0x5", "%2f%n"),
            ("-0x5", "%3f%n"),
            ("0x.", "%lf%n"),
            ("0x.p1", "%lf%n"),
            ("-0x.", "%lf%n"),
            ("0x1p", "%lf%n"),
            ("0x1p+", "%lf%n"),
            ("0x1p-x", "%lf%n"),
            ("1.e", "%lf%n"),
            ("1e5", "%2lf%n"),
            ("1e+5", "%3lf%n"),
            ("0e", "%lf%n"),
            ("0x0p", "%lf%n"),
            ("1E", "%lf%n"),
            ("1e-", "%f%n"),
        ] {
            scans_as!(input, fmt, 0, f64 = 0.0, i32 = 0);
        }
        // `nan(n-char-sequence)`, the sequence `strtod`'s payload.
        for (input, fmt) in [
            ("nan(", "%lf%n"),
            ("nan(1-2)", "%lf%n"),
            ("nan(12)", "%4lf%n"),
            ("nan(12)", "%5lf%n"),
            ("nan(12)", "%6lf%n"),
        ] {
            scans_as!(input, fmt, 0, f64 = 0.0, i32 = 0);
        }
        for (input, fmt, bits, end) in [
            ("nan()", "%lf%n", 0x7ff8_0000_0000_0000, 5),
            ("nan(12)", "%lf%n", 0x7ff8_0000_0000_000c, 7),
            ("nan(a_B9)", "%lf%n", 0x7ff8_0000_0000_0000, 9),
            ("nan(12)", "%7lf%n", 0x7ff8_0000_0000_000c, 7),
            ("-nan(5)", "%lf%n", 0xfff8_0000_0000_0005, 7),
            ("nan(0x7b)", "%lf%n", 0x7ff8_0000_0000_007b, 9),
            (
                "nan(99999999999999999999999)",
                "%lf%n",
                0x7fff_ffff_ffff_ffff,
                28,
            ),
            ("nan(12)x", "%lf%n", 0x7ff8_0000_0000_000c, 7),
        ] {
            scans_as!(input, fmt, 1, f64 = f64::from_bits(bits), i32 = end);
        }
        scans_as!(
            "NAN(7)",
            "%f%n",
            1,
            f32 = f32::from_bits(0x7fc0_0007),
            i32 = 6
        );
        // `%c` short of its width stores what it read and fails the input.
        scans_as!("ab", "%3c%n", -1, S = s(b"ab"), i32 = 0);
        scans_as!("ab", "%*3c%n", -1, i32 = 0);
        scans_as!(
            "x ab",
            "%c %3c%n",
            1,
            c_char = b'x' as c_char,
            S = s(b"ab"),
            i32 = 0
        );
        scans_as!("a", "%2c%n", -1, S = s(b"a"), i32 = 0);
    }

    /// EPICS builds with `-D_GNU_SOURCE`, under which glibc 2.43's `sscanf`
    /// is `__isoc23_sscanf`: `%b` and a `0b` prefix read base 2.
    #[test]
    fn sscanf_reads_c23_binary_like_glibc_with_gnu_source() {
        use std::ffi::c_long;
        for (input, fmt, n, v, end) in [
            ("0b11", "%li%n", 1, 3, 4),
            ("-0b11", "%li%n", 1, -3, 5),
            ("0b2", "%li%n", 0, 0, 0),
            ("0b", "%li%n", 0, 0, 0),
            ("0b1", "%3i%n", 1, 1, 3),
            ("0b1", "%2i%n", 0, 0, 0),
            ("0b1", "%ld%n", 1, 0, 1),
            ("0b1", "%lx%n", 1, 0xb1, 3),
            ("-101", "%lb%n", 1, -5, 4),
            ("0B101", "%lb%n", 1, 5, 5),
            ("0x1", "%lb%n", 1, 0, 1),
            ("0b1", "%1b%n", 1, 0, 1),
            ("2", "%lb%n", 0, 0, 0),
        ] {
            scans_as!(input, fmt, n, c_long = v, i32 = end);
        }
    }

    #[test]
    fn sscanf_reads_variables_and_stops_without_a_destination() {
        let reply = <SeqVar<SeqString>>::zeroed();
        strcpy(&reply, "HSC-B-7 rest");
        let (c, n) = (<SeqVar<c_char>>::zeroed(), <SeqVar<[i32; 2]>>::zeroed());
        assert_eq!(sscanf(&reply, "HSC-%c-%d", &[&c, &n.at(1)]), 2);
        assert_eq!((c.get() as u8, n.get()), (b'B', [0, 7]));
        assert_eq!(sscanf("1 2", "%d %d", &[&c]), 1);
        assert_eq!(c.get(), 1);
        assert_eq!(sscanf("1", "%d %d", &[]), 0);
        // glibc allocates for `%ms`; the port has no `char **` to give it.
        assert_eq!(sscanf("ab", "%ms", &[&reply]), 0);
        // The source is read before the destination is locked.
        assert_eq!(sscanf(&reply, "%s", &[&reply]), 1);
        assert_eq!(reply.get().as_bytes(), b"HSC-B-7");
    }

    #[test]
    fn a_conversion_writes_its_bytes_over_the_variable() {
        let n = <SeqVar<[i16; 2]>>::zeroed();
        assert_eq!(sscanf("70000 AB", "%d %2c", &[&n.at(1), &n.at(0)]), 2);
        let low = |v: i32| i16::from_ne_bytes([v.to_ne_bytes()[0], v.to_ne_bytes()[1]]);
        assert_eq!(n.get(), [i16::from_ne_bytes(*b"AB"), low(70000)]);
        assert_eq!(sscanf("9", "%s", &[&n.at(0)]), 1);
        assert_eq!(n.get()[0], i16::from_ne_bytes(*b"9\0"));
        let x = <SeqVar<f32>>::zeroed();
        assert_eq!(sscanf("0.1", "%f", &[&x]), 1);
        assert_eq!(x.get(), 0.1f32);
        let s = <SeqVar<[c_char; 4]>>::zeroed();
        assert_eq!(sscanf("abcdef", "%s", &[&s]), 1);
        assert_eq!(text(&s), b"abcd");
        assert_eq!(sscanf("xy", "%2c", &[&s]), 1);
        assert_eq!(text(&s), b"xycd");
        assert_eq!(sscanf("7", "%d", &[&s]), 1);
        assert_eq!(text(&s), b"\x07");
        let t = <SeqVar<[SeqString; 2]>>::zeroed();
        assert_eq!(sscanf("m1", "%s", &[&t.at(1)]), 1);
        assert_eq!(t.at(1).to_c_vec(), b"m1");
    }

    /// array.st:46 `testDiag("a4ps[%d]=%p", i, a4ps[i])`.
    #[test]
    fn a_pointer_prints_its_address_with_p() {
        let v = <SeqVar<[c_char; 24]>>::zeroed();
        sprintf(&v, "%p", &[Ptr::<i32>::default().addr().into()]);
        assert_eq!(text(&v), b"(nil)");
        let x = SeqVar::new(1i32);
        sprintf(&v, "%p", &[x.ptr().addr().into()]);
        assert_eq!(text(&v), format!("{:#x}", x.ptr().addr()).as_bytes());
    }

    /// EnsembleTrajectoryScan.st:963 `atol(&reply[1])`.
    #[test]
    fn atol_is_strtol() {
        assert_eq!(atol(" -42abc"), -42);
        assert_eq!(atol("x1"), 0);
        assert_eq!(
            atol("2147483648"),
            c_long::try_from(2147483648_i64).unwrap_or(c_long::MAX)
        );
        let v = <SeqVar<[c_char; 8]>>::zeroed();
        strcpy(&v, "#12");
        assert_eq!(atol(v.at(1)), 12);
    }

    #[test]
    fn atoi_is_strtol_cut_to_int() {
        assert_eq!(atoi(" -42abc"), -42);
        assert_eq!(atoi("x1"), 0);
        // A 64-bit `long` wraps when cut to int; a 32-bit one saturates.
        let past_int = if c_long::BITS == 64 {
            i32::MIN
        } else {
            i32::MAX
        };
        assert_eq!(atoi("2147483648"), past_int);
        let v = <SeqVar<SeqString>>::zeroed();
        strcpy(&v, "4");
        assert_eq!(atoi(&v), 4);
    }

    #[test]
    fn atof_takes_the_strtod_prefix() {
        assert_eq!(atof("  1.5e3xyz"), 1500.0);
        assert_eq!(atof("0x10"), 16.0);
        assert_eq!(atof("-inf"), f64::NEG_INFINITY);
        assert_eq!(atof("e5"), 0.0);
        let v = <SeqVar<[SeqString; 2]>>::zeroed();
        strcpy(v.at(1), "R-2.25");
        assert_eq!(atof(&b"R-2.25"[1..]), -2.25);
        assert_eq!(atof(v.at(1)), 0.0);
    }

    #[test]
    fn epics_thread_sleep_sleeps_only_a_delay_nanosleep_takes() {
        let t = std::time::Instant::now();
        epicsThreadSleep(0.02);
        assert!(t.elapsed().as_secs_f64() >= 0.02);
        let t = std::time::Instant::now();
        for refused in [-1.0, f64::NAN, f64::INFINITY, 1e300] {
            epicsThreadSleep(refused);
        }
        assert!(t.elapsed().as_secs_f64() < 1.0);
    }

    #[test]
    fn a_string_element_of_an_array_is_a_destination() {
        let v = <SeqVar<[SeqString; 3]>>::zeroed();
        strcpy(v.at(2), "Al");
        assert_eq!(v.get()[2].as_bytes(), b"Al");
    }

    #[test]
    fn a_tail_reads_from_the_offset_to_the_next_nul() {
        let v = <SeqVar<SeqString>>::zeroed();
        strcpy(&v, "abcdef");
        strcpy(&v, "xy");
        let t = |n| tail(&v, n).to_c_vec();
        assert_eq!(t(1), b"y");
        assert_eq!(t(2), b"");
        // past the terminator, what the longer copy left
        assert_eq!(t(3), b"def");
        assert_eq!(t(40), b"");
        assert_eq!(tail("abc", 3).to_c_vec(), b"");
        assert_eq!(tail(CharPtr::from_bytes(b"a\0bc"), 2).to_c_vec(), b"bc");
    }

    #[test]
    fn a_char_at_reads_the_buffer_past_the_terminator() {
        // reviewer4's tailc.c: s[3] after "abcdef" then "xy"
        let v = <SeqVar<SeqString>>::zeroed();
        strcpy(&v, "abcdef");
        strcpy(&v, "xy");
        assert_eq!(char_at(&v, 3), b'd' as c_char);
        assert_eq!(char_at(&v, 2), 0);
        // C's s+1+2 reads on past the terminator at s+1, as s+3 does
        assert_eq!(tail(&v, 1 + 2).to_c_vec(), b"def");
        strcpy(&v, "abcdef");
        assert_eq!(tail(&v, 1 + 6).to_c_vec(), b"");
        // the terminator a literal or a copy has after its bytes
        assert_eq!(char_at("abc", 3), 0);
        assert_eq!(char_at(tail("abc", 1), 2), 0);
    }

    #[test]
    #[should_panic(expected = "string offset outside the buffer")]
    fn a_char_at_past_the_terminator_of_a_literal_panics() {
        char_at("abc", 4);
    }

    #[test]
    #[should_panic(expected = "string offset outside the buffer")]
    fn a_tail_past_the_buffer_panics() {
        tail("abc", 4);
    }

    #[test]
    #[should_panic(expected = "string offset outside the buffer")]
    fn a_tail_before_the_buffer_panics() {
        tail("abc", -1);
    }

    #[test]
    fn only_a_null_char_ptr_is_null_through_every_forward() {
        let null = CharPtr::default();
        let set = CharPtr::from_bytes(b"");
        assert!(null.is_null());
        assert!(!set.is_null());
        assert!(<&CharPtr as CSrc>::is_null(&&null));
        assert!(SeqVar::new(null.clone()).is_null());
        let v = SeqVar::new([set, null]);
        assert!(!v.at(0).is_null());
        assert!(v.at(1).is_null());
        assert!(!"".is_null());
        assert!(!<SeqVar<SeqString>>::zeroed().is_null());
    }
}
