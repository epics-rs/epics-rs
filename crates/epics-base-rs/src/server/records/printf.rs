use super::lsi::LongStringVal;
use crate::calc::engine::cvt::format_float_conv;
use crate::error::{CaError, CaResult};
use crate::server::record::{
    FieldDeclaration, InputLinkRequest, LinkReadAs, ProcessOutcome, Record,
};
use crate::server::record::{RecordFields, record_impl};
use crate::types::{EpicsValue, PvString};

// printf record (EPICS 7).
// Evaluates FMT as a printf format string with up to 10 inputs (INP0-INP9, values A-J).
// Each format specifier in FMT consumes the next input in order. A `*`
// (variable width/precision) also consumes one input. VAL holds the
// resulting string (capped by SIZV).
//
// C `printfRecord.c::doPrintf` reads each input link with the DBR type
// implied by the conversion + length modifier: `%s`/`%ls` read a
// string, the numeric conversions read a number. The Rust framework
// pre-fetches every INPn link into the matching value field A..J; we
// therefore store the raw `EpicsValue` per slot so a `%s` conversion
// can recover the string content instead of stringifying a
// coerced f64.
#[derive(RecordFields)]
#[record(type = "printf", link_else = Self::link_other_text, get_else = Self::get_other_field, put_else = Self::put_other_field)]
pub struct PrintfRecord {
    /// VAL's `LEN` elements. Shared, so the cycle's readers (`val`, the
    /// monitor post, the OUT write) take a reference to it instead of a copy.
    #[field(hand, get = Self::val, put = Self::put_val)]
    pub val: LongStringVal,
    #[field(put = Self::put_sizv)]
    pub sizv: u16,
    /// Private with `inp_links`: [`Record::put_field`] is their one writer,
    /// and it moves `links_generation`.
    #[field(put = Self::put_fmt)]
    fmt: PvString,
    /// INP0-INP9: input link strings.
    #[state]
    inp_links: [PvString; 10],
    /// A-J: current values from the input links, kept in their native
    /// type. `%s` reads the string form, numeric conversions read the
    /// numeric form.
    #[state]
    pub vals: [EpicsValue; 10],
    /// IVLS: the "Invalid Link String" emitted in place of any format
    /// directive whose input link did not resolve this cycle. C
    /// `printfRecord.c:306-307` `flags & F_BADLNK ? prec->ivls : format`;
    /// DBF_STRING `size(16)`, `initial("LNK")`.
    #[field(put = Self::put_ivls)]
    pub ivls: PvString,
    /// Per-cycle scratch: which of INP0..INP9 produced a value this
    /// cycle (link configured AND fetch succeeded). Set by the
    /// framework via [`Record::set_resolved_input_links`] before
    /// `process()`. `apply_fmt` treats a consumed slot that is not
    /// resolved as a bad link — the framework analogue of C
    /// `RTN_SUCCESS(dbGetLink(...))` / `recGblInitConstantLink` failing.
    #[state]
    resolved: [bool; 10],
    /// `process`'s format buffer, kept so a cycle formats without allocating.
    #[state]
    fmt_buf: Vec<u8>,
    /// `fmt` compiled by [`Self::set_fmt`], its one writer, so a cycle
    /// formats without parsing it again.
    #[state]
    prog: Vec<FmtOp>,
    /// [`Self::slot_requests`] of `prog`, written with it by [`Self::set_fmt`]
    /// so the per-cycle [`Record::input_link_request`] is a lookup.
    #[state]
    requests: [InputLinkRequest; 10],
    /// [`Record::input_links_generation`]: moved on by every write of an
    /// `INPn` text or of the `FMT` that [`Record::input_link_request`] reads.
    #[state]
    links_generation: u64,
    /// `prec->pact` as this pass entered `process()`.
    #[state]
    pact: bool,
    /// This pass reached the `recGblGetTimeStamp` at `printfRecord.c:382`.
    #[state]
    stamp_asked: bool,
}

impl Default for PrintfRecord {
    fn default() -> Self {
        Self {
            val: LongStringVal::default(),
            // Intentional deviation from C `printfRecord.dbd.pod`
            // `field(SIZV,DBF_USHORT){ initial("41") }`: the port defaults to a
            // larger 256-byte result buffer rather than C's 41. Kept by design
            // (a .db that needs C's size sets SIZV explicitly); not a parity
            // bug.
            sizv: 256,
            fmt: PvString::new(),
            inp_links: Default::default(),
            vals: std::array::from_fn(|_| EpicsValue::Double(0.0)),
            ivls: PvString::from("LNK"),
            resolved: [false; 10],
            prog: Vec::new(),
            requests: [InputLinkRequest::NotRead; 10],
            links_generation: 0,
            fmt_buf: Vec::new(),
            pact: false,
            stamp_asked: false,
        }
    }
}

/// The most SIZV can be once the record is initialised.
const MAX_SIZV: u16 = 0x7fff;

/// One step of a compiled FMT.
enum FmtOp {
    /// `fmt[start..end]` copied verbatim: literal text or the `%` of `%%`.
    Text(usize, usize),
    /// A directive: its `*` slots are read whatever follows, as C reads them
    /// while parsing (`printfRecord.c:119-138`).
    Dir(Directive, Then),
}

/// What a directive does once its `*` slots are read.
enum Then {
    /// Convert its own slot, read with this request.
    Conv(LinkReadAs),
    /// A bad directive: echo `fmt[start..end]`, each read `*` written as its
    /// number, or IVLS when a `*` read failed (`printfRecord.c:304-307`).
    Echo(usize, usize),
    /// Cut off by the end of FMT: C's `if (!ch) break;` (`:164-165`) ends
    /// formatting with nothing emitted.
    Stop,
}

/// One parsed printf conversion directive.
struct Directive {
    /// Width; `None` when given as `*` (read from the next input).
    width: Option<usize>,
    star_width: bool,
    /// Precision; `None` when absent, `Some(*)` flag handled separately.
    precision: Option<usize>,
    star_prec: bool,
    left_align: bool,
    zero_pad: bool,
    alt_form: bool, // '#'
    /// The `+` or ` ` flag: the sign a signed conversion of a non-negative
    /// value carries. `+` wins when both are given, as in C.
    sign: Option<u8>,
    /// Final conversion character.
    conv: u8,
    /// `l` (and only `l`) present — C's `F_LONG`, which selects the `%ls`
    /// long-string read. `ll` clears it for `F_LONGLONG`, so `%lls` reads
    /// `DBR_STRING` in C exactly as `%s` does.
    long: bool,
    /// The length modifier, as C's `F_CHAR`/`F_SHORT`/`F_LONG`/`F_LONGLONG`
    /// flag pair (`printfRecord.c:38-41`, parsed at `:141-156`). It picks the
    /// DBR type of the link read, and therefore the width the value is
    /// narrowed to before it is ever formatted (`:186-227`).
    length: LengthMod,
    bad: bool,
}

/// C's length-modifier flags (`printfRecord.c:38-41`) as one state.
///
/// They are mutually exclusive in C — `h` after `l` (or a third `h`) sets
/// `F_BADFMT` (`:142-155`) — so one enum says what four flag bits said, and
/// the illegal combinations are unrepresentable rather than rejected twice.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
enum LengthMod {
    /// No modifier — C's `DBR_LONG` / `DBR_ULONG` default.
    #[default]
    None,
    /// `hh` — `F_CHAR`, `DBR_CHAR` / `DBR_UCHAR`.
    Char,
    /// `h` — `F_SHORT`, `DBR_SHORT` / `DBR_USHORT` (and `DBR_FLOAT` for the
    /// float conversions, `printfRecord.c:220-222`).
    Short,
    /// `l` — `F_LONG`, which C notes "has no real effect" on the numeric DBR
    /// read (`:198`, `:212`); printf still reads the `epicsInt32` as a long.
    Long,
    /// `ll` — `F_LONGLONG`, `DBR_INT64` / `DBR_UINT64`.
    LongLong,
}

impl PrintfRecord {
    /// The link fields no member stores.
    #[inline(always)]
    fn link_other_text(&self, link_field: &str) -> Option<&[u8]> {
        let [b'I', b'N', b'P', slot] = *link_field.as_bytes() else {
            return None;
        };
        let slot = usize::from(slot.checked_sub(b'0')?);
        self.inp_links.get(slot).map(PvString::as_bytes)
    }

    /// The bytes `%s` / `%ls` print: the `DBR_STRING` text, or the char
    /// array up to its NUL.
    fn val_as_bytes(v: &EpicsValue) -> std::borrow::Cow<'_, [u8]> {
        use std::borrow::Cow;
        match v {
            EpicsValue::String(s) => Cow::Borrowed(s.as_bytes()),
            EpicsValue::CharArray(bytes) | EpicsValue::UCharArray(bytes) => {
                let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
                Cow::Borrowed(&bytes[..end])
            }
            // `dbGetLink(DBR_STRING)` asks for one element.
            EpicsValue::StringArray(a) => {
                Cow::Owned(a.first().map(|s| s.as_bytes().to_vec()).unwrap_or_default())
            }
            other => Cow::Owned(
                crate::server::record::record_instance::value_as_dbr_string(other)
                    .map(|s| s.as_bytes().to_vec())
                    .unwrap_or_default(),
            ),
        }
    }

    /// The `dbGetLink` request C's `doPrintf` makes for a directive's own
    /// slot (`printfRecord.c:186-292`, `GET_PRINT` at `:47-57`); a `*` reads
    /// `DBR_SHORT` (`:121-124`).
    fn directive_read(d: &Directive) -> LinkReadAs {
        use LengthMod as L;
        match d.conv {
            b'c' => LinkReadAs::Char,
            b'd' | b'i' => match d.length {
                L::Char => LinkReadAs::Char,
                L::Short => LinkReadAs::Short,
                L::LongLong => LinkReadAs::Int64,
                L::None | L::Long => LinkReadAs::Long,
            },
            b'o' | b'x' | b'X' | b'u' => match d.length {
                L::Char => LinkReadAs::UChar,
                L::Short => LinkReadAs::UShort,
                L::LongLong => LinkReadAs::UInt64,
                L::None | L::Long => LinkReadAs::ULong,
            },
            // A `*` precision's cap is its slot's value, which the fetch
            // settles (`input_link_read_as_from_earlier_links`).
            b's' if d.long => Self::ls_read(if d.star_prec {
                0
            } else {
                d.precision.unwrap_or(0)
            }),
            b's' => LinkReadAs::String,
            _ if d.length == L::Short => LinkReadAs::Float,
            _ => LinkReadAs::Double,
        }
    }

    /// `%ls` at `precision` reads `precision + 1` chars, 0 no cap
    /// (`printfRecord.c:231-235`).
    fn ls_read(precision: usize) -> LinkReadAs {
        LinkReadAs::CharArrayAsString {
            max_elements: match precision {
                0 => usize::MAX,
                p => p + 1,
            },
        }
    }

    /// A slot's value at the type its directive reads. The framework
    /// delivers it at that type already; a constant or a test slot takes the
    /// one `get_convert` rule. `None` is C's failed `dbGetLink` (F_BADLNK).
    fn typed(v: &EpicsValue, read: LinkReadAs) -> Option<std::borrow::Cow<'_, EpicsValue>> {
        use std::borrow::Cow;
        match read.dbr_type() {
            Some(t) if v.db_field_type() != t => v.get_convert(t).ok().map(Cow::Owned),
            _ => Some(Cow::Borrowed(v)),
        }
    }

    /// The request of each INP0..INP9 slot FMT consumes, per
    /// [`Self::directive_read`]; C's `doPrintf` never calls `dbGetLink` on
    /// an unconsumed slot, so it is [`InputLinkRequest::NotRead`]. A `%ls`
    /// after a `*` precision is [`InputLinkRequest::FromEarlierLinks`]: C
    /// reads the `*` first and asks for that many chars plus one.
    ///
    /// Deliberate deviation, stated precisely: this map is computed at
    /// FETCH time under the no-failure slot pairing. When a `*` width
    /// link fails at read time, C's `goto bad_format`
    /// (`printfRecord.c:167-168`) skips the conversion's own `plink++`,
    /// so C's LATER directives consume shifted slots with fresh
    /// format-time reads under their own DBR types — a pairing this
    /// fetch-time request cannot see. `apply_fmt` reproduces the slot
    /// SHIFT itself; only the shifted slot's fetch conversion stays as
    /// requested here. Closing that would need either a corrective
    /// second fetch (a PP link source would process twice — a real
    /// semantic break C does not have) or C's lazy read-during-format
    /// model, which the async-read/sync-format phase split rules out.
    /// The failed-`*` directive itself emits IVLS in both
    /// implementations.
    fn set_fmt(&mut self, fmt: PvString) {
        self.prog = Self::compile(fmt.as_bytes());
        self.fmt = fmt;
        self.requests = self.slot_requests();
        self.links_generation += 1;
    }

    fn slot_requests(&self) -> [InputLinkRequest; 10] {
        let mut out = [InputLinkRequest::NotRead; 10];
        let mut slot = 0usize;
        for op in &self.prog {
            let FmtOp::Dir(d, then) = op else {
                continue;
            };
            // Consumption order mirrors `apply_fmt`: `*` width, then `*`
            // precision, then the conversion's own slot.
            for star in [d.star_width, d.star_prec] {
                if star && slot < out.len() {
                    out[slot] = InputLinkRequest::As(LinkReadAs::Short);
                    slot += 1;
                }
            }
            let Then::Conv(read) = then else {
                continue;
            };
            if slot >= out.len() {
                break;
            }
            out[slot] = if d.star_prec && d.conv == b's' && d.long {
                InputLinkRequest::FromEarlierLinks
            } else {
                InputLinkRequest::As(*read)
            };
            slot += 1;
        }
        out
    }

    fn compile(bytes: &[u8]) -> Vec<FmtOp> {
        let mut prog = Vec::new();
        let mut i = 0;
        while i < bytes.len() {
            let start = i;
            if bytes[i] != b'%' {
                while i < bytes.len() && bytes[i] != b'%' {
                    i += 1;
                }
                prog.push(FmtOp::Text(start, i));
            } else if bytes.get(i + 1) == Some(&b'%') {
                prog.push(FmtOp::Text(i + 1, i + 2));
                i += 2;
            } else {
                let (d, next) = Self::parse_directive(bytes, i);
                let Some(next) = next else {
                    prog.push(FmtOp::Dir(d, Then::Stop));
                    break;
                };
                i = next;
                let then = if d.bad {
                    Then::Echo(start, i)
                } else {
                    Then::Conv(Self::directive_read(&d))
                };
                prog.push(FmtOp::Dir(d, then));
            }
        }
        prog
    }

    /// Parse one `%...` directive starting at `bytes[i]` (which is `%`).
    /// Returns the directive and the index just past the conversion
    /// char, `None` when FMT ends first.
    fn parse_directive(bytes: &[u8], mut i: usize) -> (Directive, Option<usize>) {
        let mut d = Directive {
            width: None,
            star_width: false,
            precision: None,
            star_prec: false,
            left_align: false,
            zero_pad: false,
            alt_form: false,
            sign: None,
            conv: b's',
            long: false,
            length: LengthMod::None,
            bad: false,
        };
        i += 1; // skip '%'
        // Flags.
        loop {
            match bytes.get(i) {
                Some(b'-') => d.left_align = true,
                Some(b'+') => d.sign = Some(b'+'),
                Some(b' ') => d.sign = d.sign.or(Some(b' ')),
                Some(b'#') => d.alt_form = true,
                Some(b'0') => d.zero_pad = true,
                _ => break,
            }
            i += 1;
        }
        // Width.
        if bytes.get(i) == Some(&b'*') {
            d.star_width = true;
            i += 1;
        } else {
            d.width = parse_number(bytes, &mut i);
        }
        // Precision.
        if bytes.get(i) == Some(&b'.') {
            i += 1;
            if bytes.get(i) == Some(&b'*') {
                d.star_prec = true;
                i += 1;
            } else {
                d.precision = Some(parse_number(bytes, &mut i).unwrap_or(0));
            }
        }
        // Length modifiers: h, hh, l, ll.
        // C `printfRecord.c:141-156`, transcribed: `h` promotes
        // none->Short->Char, `l` promotes none->Long->LongLong, and mixing
        // the two families (or a third of either) is `F_BADFMT`.
        loop {
            match bytes.get(i) {
                Some(b'h') => {
                    d.length = match d.length {
                        LengthMod::None => LengthMod::Short,
                        LengthMod::Short => LengthMod::Char,
                        _ => {
                            d.bad = true;
                            d.length
                        }
                    };
                    i += 1;
                }
                Some(b'l') => {
                    d.length = match d.length {
                        LengthMod::None => LengthMod::Long,
                        LengthMod::Long => LengthMod::LongLong,
                        _ => {
                            d.bad = true;
                            d.length
                        }
                    };
                    i += 1;
                }
                _ => break,
            }
        }
        // `F_LONG` alone is what `case 's'` tests (`printfRecord.c:228`).
        d.long = d.length == LengthMod::Long;
        // Conversion character.
        match bytes.get(i) {
            Some(&c) if b"diouxXeEfFgGcs".contains(&c) => {
                d.conv = c;
                i += 1;
            }
            Some(_) => {
                d.bad = true;
                i += 1;
            }
            None => return (d, None),
        }
        (d, Some(i))
    }

    /// C `doPrintf` into `out`, which the caller clears — the record's own
    /// buffer, as C formats into `prec->val`. It is bytes, as C's is: `%c`
    /// writes the `epicsInt8` byte, and widths, `%.Ns` and SIZV count bytes.
    fn apply_fmt(&self, out: &mut Vec<u8>) {
        use std::io::Write;
        let result = out;
        let bytes = self.fmt.as_bytes();
        let mut inp_idx = 0usize;
        let max = (self.sizv as usize).saturating_sub(1);

        // Consume the next input link slot, advancing the cursor (C
        // `linkn++`). Returns the value only when the slot is in range
        // AND its INPn link actually resolved this cycle; otherwise the
        // consumption is a failed link read (C `dbGetLink` /
        // `recGblInitConstantLink` returning non-success → F_BADLNK).
        let take = |idx: &mut usize| -> Option<&EpicsValue> {
            let cur = *idx;
            *idx += 1;
            if cur < 10 && self.resolved[cur] {
                Some(&self.vals[cur])
            } else {
                None
            }
        };

        for op in &self.prog {
            // C's `while (vspace > 0 && ...)` (`printfRecord.c:77`).
            if result.len() >= max {
                break;
            }
            let (d, then) = match op {
                FmtOp::Text(start, end) => {
                    result.extend_from_slice(&bytes[*start..*end]);
                    continue;
                }
                FmtOp::Dir(d, then) => (d, then),
            };

            // Track a failed link read across the directive's consumed
            // slots. C sets F_BADLNK on the first failure and emits IVLS
            // for the whole directive (printfRecord.c:306-307).
            let mut bad_link = false;

            // Resolve `*` width / precision from the next input(s). A
            // `*` consumes a link slot even when it fails to resolve.
            let mut star = |idx: &mut usize| -> i64 {
                let v = take(idx).and_then(|v| Self::typed(v, LinkReadAs::Short));
                match v.and_then(|v| v.as_int_i64()) {
                    Some(n) => n,
                    None => {
                        bad_link = true;
                        0
                    }
                }
            };
            let star_width = d.star_width.then(|| star(&mut inp_idx));
            let star_prec = d.star_prec.then(|| star(&mut inp_idx));
            let read = match *then {
                Then::Conv(read) => read,
                Then::Stop => break,
                Then::Echo(start, end) => {
                    if bad_link {
                        result.extend_from_slice(self.ivls.as_bytes());
                        continue;
                    }
                    // C overwrites each `*` it read with the number
                    // (`printfRecord.c:130-131`); a `*` it did not read
                    // ends the directive here, so it is never one of them.
                    let mut stars = [star_width, star_prec].into_iter().flatten();
                    for &b in &bytes[start..end] {
                        match (b == b'*').then(|| stars.next()).flatten() {
                            Some(n) => {
                                let _ = write!(result, "{n}");
                            }
                            None => result.push(b),
                        }
                    }
                    continue;
                }
            };
            let width = star_width.unwrap_or(d.width.unwrap_or(0) as i64);
            let precision = match star_prec {
                Some(p) => p.max(0) as usize,
                None => d.precision.unwrap_or(usize::MAX),
            };
            let (width, left_align) = if width < 0 {
                ((-width) as usize, true)
            } else {
                (width as usize, d.left_align)
            };

            // C `goto bad_format` (printfRecord.c:167-168) jumps out
            // BEFORE consuming the conversion's link when a `*` already
            // failed, so a failed star does NOT consume the conversion's
            // INP slot — the next directive inherits it. Only consume the
            // conversion arg when no star failed; an arg that is exhausted
            // or unresolved is itself a bad link.
            let arg = if bad_link {
                None
            } else {
                take(&mut inp_idx).and_then(|v| Self::typed(v, read))
            };
            let Some(arg) = arg else {
                // F_BADLNK: emit the Invalid Link String once for the
                // whole directive (printfRecord.c:307).
                result.extend_from_slice(self.ivls.as_bytes());
                continue;
            };
            let arg = &*arg;

            let conv_prec = if precision == usize::MAX {
                6
            } else {
                precision
            };

            // Every conversion appends its text, then pads what it appended.
            // `write!` into a `String` cannot fail.
            let start = result.len();
            let room = max - start;
            let mut left_out = 0;
            // C ignores the `0` flag for an integer conversion given a
            // precision, and for a non-finite float.
            let mut zero_pad = d.zero_pad;
            let mut pad = true;
            match d.conv {
                b'd' | b'i' => {
                    // `%ld` prints the `epicsInt32` C passes as the
                    // zero-extended long printf reads (softIoc: -200 ->
                    // 4294967096).
                    let v = arg.as_int_i64().unwrap_or(0);
                    let v = if d.length == LengthMod::Long {
                        v as u32 as i64
                    } else {
                        v
                    };
                    if v < 0 {
                        result.push(b'-');
                    }
                    let digits = result.len();
                    let _ = write!(result, "{}", v.unsigned_abs());
                    left_out = int_precision(result, digits, precision, room);
                    zero_pad &= precision == usize::MAX;
                    push_sign(result, start, d.sign);
                }
                b'u' | b'o' | b'x' | b'X' => {
                    let v = arg.as_int_i64().unwrap_or(0) as u64;
                    let _ = match d.conv {
                        b'u' => write!(result, "{v}"),
                        b'o' => write!(result, "{v:o}"),
                        b'x' => write!(result, "{v:x}"),
                        _ => write!(result, "{v:X}"),
                    };
                    left_out = int_precision(result, start, precision, room);
                    zero_pad &= precision == usize::MAX;
                    if d.alt_form {
                        match d.conv {
                            b'o' if result.get(start) != Some(&b'0') => result.insert(start, b'0'),
                            b'x' if v != 0 => drop(result.splice(start..start, *b"0x")),
                            b'X' if v != 0 => drop(result.splice(start..start, *b"0X")),
                            _ => {}
                        }
                    }
                }
                b'e' | b'E' | b'f' | b'F' | b'g' | b'G' => {
                    let v = arg.to_f64().unwrap_or(0.0);
                    // Past MAX_SIZV a double's digits are zeros VAL never
                    // shows, and only `%g` without `#` drops them.
                    let shown = conv_prec.min(usize::from(MAX_SIZV));
                    result.extend_from_slice(
                        format_float_conv(d.conv, v, shown, d.alt_form).as_bytes(),
                    );
                    if v.is_finite() && (d.alt_form || !matches!(d.conv, b'g' | b'G')) {
                        left_out = conv_prec - shown;
                    }
                    push_sign(result, start, d.sign);
                    zero_pad &= v.is_finite();
                }
                b'c' => {
                    // %c: C reads DBR_CHAR and writes that `epicsInt8` as one
                    // byte (softIoc: 300 -> ',', -1 -> 0xff, 3e9 -> NUL).
                    result.push(arg.as_int_i64().unwrap_or(0) as u8);
                    zero_pad = false;
                }
                b's' => {
                    // %s / %ls: print the link's STRING content.
                    let s = Self::val_as_bytes(arg);
                    // Precision caps the bytes printed. `%ls` reads
                    // `precision + 1` of them and takes 0 as no cap
                    // (`printfRecord.c:237-238`; softIoc `%.3ls` prints 4).
                    let max = match (d.long, precision) {
                        (true, 0 | usize::MAX) => usize::MAX,
                        (true, p) => p + 1,
                        (false, p) => p,
                    };
                    result.extend_from_slice(&s[..s.len().min(max)]);
                    zero_pad = false;
                }
                _ => pad = false,
            }
            if pad {
                let width = width.saturating_sub(left_out);
                pad_tail(result, start, width, left_align, zero_pad, room);
            }
        }

        result.truncate(max);
    }

    fn inp_index(name: &str) -> Option<usize> {
        // INP0-INP9
        let bytes = name.as_bytes();
        if bytes.len() == 4 && &bytes[0..3] == b"INP" {
            let digit = bytes[3];
            if digit.is_ascii_digit() {
                return Some((digit - b'0') as usize);
            }
        }
        None
    }

    fn val_index(name: &str) -> Option<usize> {
        // A-J
        if name.len() == 1 {
            let c = name.as_bytes()[0];
            if (b'A'..=b'J').contains(&c) {
                return Some((c - b'A') as usize);
            }
        }
        None
    }
}

/// The decimal number at `bytes[*i..]`, at most the largest `int`, which C
/// keeps it in.
fn parse_number(bytes: &[u8], i: &mut usize) -> Option<usize> {
    let mut n = None;
    while let Some(c) = bytes.get(*i).filter(|c| c.is_ascii_digit()) {
        let next = n
            .unwrap_or(0usize)
            .saturating_mul(10)
            .saturating_add(usize::from(c - b'0'));
        n = Some(next.min(i32::MAX as usize));
        *i += 1;
    }
    n
}

/// C's integer precision on the digits at `out[digits..]`: at least
/// `precision` of them, and none at all for a zero value at precision 0.
/// Returns how many zeros it left out because VAL has only `room` for them.
#[inline]
fn int_precision(out: &mut Vec<u8>, digits: usize, precision: usize, room: usize) -> usize {
    if precision == usize::MAX {
        return 0;
    }
    if precision == 0 && out[digits..] == *b"0" {
        out.truncate(digits);
    }
    let zeros = precision.saturating_sub(out.len() - digits);
    let shown = zeros.min(room);
    out.splice(digits..digits, std::iter::repeat_n(b'0', shown));
    zeros - shown
}

/// Give a signed conversion's non-negative text the sign its `+`/` ` flag asks
/// for; the unsigned conversions ignore both flags, as C's do.
fn push_sign(out: &mut Vec<u8>, start: usize, sign: Option<u8>) {
    if let Some(sign) = sign
        && out.get(start) != Some(&b'-')
    {
        out.insert(start, sign);
    }
}

/// Pad `out[start..]` — the text one conversion just appended — to `width`
/// characters, as far as VAL has `room` to show them: spaces after it when
/// left-aligned, zeros between the sign or `0x` and the digits when
/// zero-filled, spaces before it otherwise.
fn pad_tail(
    out: &mut Vec<u8>,
    start: usize,
    width: usize,
    left_align: bool,
    zero_pad: bool,
    room: usize,
) {
    let fill = width.saturating_sub(out.len() - start).min(room);
    if fill == 0 {
        return;
    }
    if left_align {
        out.resize(out.len() + fill, b' ');
        return;
    }
    let (at, ch) = if zero_pad {
        let head = match out[start..] {
            [b'-' | b'+' | b' ', ..] => 1,
            [b'0', b'x' | b'X', ..] => 2,
            _ => 0,
        };
        (start + head, b'0')
    } else {
        (start, b' ')
    };
    out.splice(at..at, std::iter::repeat_n(ch, fill));
}

impl PrintfRecord {
    #[inline(always)]
    fn put_sizv(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        // SIZV is DBF_USHORT (printfRecord.dbd.pod:202): a client put
        // arrives as UShort, internal callers may still pass Short.
        match value {
            EpicsValue::UShort(v) => self.sizv = v,
            EpicsValue::Short(v) => self.sizv = v as u16,
            _ => {}
        }
        Ok(())
    }

    #[inline(always)]
    fn put_fmt(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(s) = value {
            self.set_fmt(s);
        } else {
            return Err(CaError::TypeMismatch("FMT".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_ivls(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(s) = value {
            // C dbd `field(IVLS,DBF_STRING) size(16)`: a 16-byte
            // buffer holds at most 15 bytes plus the NUL.
            self.ivls.set_bytes(&s.as_bytes()[..s.len().min(15)]);
        } else {
            return Err(CaError::TypeMismatch("IVLS".into()));
        }
        Ok(())
    }

    // C `cvt_dbaddr` (`printfRecord.c:410-421`) types VAL `DBF_STRING` over a
    // `SIZV`-wide buffer, so a client put is `putStringString` — a byte copy,
    // capped at the field size. `pp(TRUE)` then reprocesses and `apply_fmt`
    // overwrites what was stored, which is why the compiled softIoc accepts
    // `caput PRF.VAL 7` and still reads back the formatted result; refusing the
    // put was the divergence. Same shape as the `lsi`/`lso` VAL hooks: SIZV
    // bounds a DBR_STRING and a DBR_CHAR source alike.
    #[inline(always)]
    fn put_val(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.val.put(value, (self.sizv as usize).saturating_sub(1))
    }

    /// The fields no member stores.
    #[inline(always)]
    fn get_other_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "LEN" => Some(EpicsValue::ULong(self.val.len())),
            _ => {
                if let Some(idx) = Self::inp_index(name) {
                    return Some(EpicsValue::String(self.inp_links[idx].clone().into()));
                }
                if let Some(idx) = Self::val_index(name) {
                    return Some(self.vals[idx].clone());
                }
                None
            }
        }
    }

    /// The fields no member stores.
    #[inline(always)]
    fn put_other_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if let Some(idx) = Self::inp_index(name) {
            if let EpicsValue::String(s) = value {
                self.inp_links[idx] = s;
                self.links_generation += 1;
            } else {
                return Err(CaError::TypeMismatch(name.into()));
            }
        } else if let Some(idx) = Self::val_index(name) {
            // Store the raw value so `%s` can recover the
            // string form of a string-typed input link.
            self.vals[idx] = value;
        } else {
            return Err(CaError::FieldNotFound(name.to_string()));
        }
        Ok(())
    }
}

#[record_impl]
impl Record for PrintfRecord {
    /// `printfRecord.c:428-435`: LEN, for any field.
    fn get_array_info(&self, _field: &str) -> Option<i64> {
        Some(i64::from(self.val.len()))
    }

    // FMT recompiles on put and LEN is VAL's length, so neither maps.
    crate::slot_map!(crate::server::record::dbd_generated::slots::printf;
        fields:
        IVLS => ivls,
        SIZV => sizv;
        custom: VAL, LEN, FMT, INP0, INP1, INP2, INP3, INP4, INP5, INP6, INP7, INP8, INP9;
        spill: OUT);

    fn acts_before_process(&self) -> bool {
        false
    }

    /// C stamps only inside `if (!pact)` (`printfRecord.c:378-383`), so the
    /// pass an asynchronous `write_string` completes keeps TIME.
    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::INPUT_FETCH
            .union(crate::server::record::CycleHooks::CONTINUATION)
            .union(crate::server::record::CycleHooks::STAMP_REQUEST)
    }

    fn set_process_continuation(
        &mut self,
        _continuation: bool,
        pact: crate::server::record::Pact<'_>,
    ) {
        self.pact = pact.held();
    }

    fn take_time_stamp_request(&mut self) -> bool {
        std::mem::take(&mut self.stamp_asked)
    }

    /// C `printfRecord.c:398-401`: VAL and LEN, on every pass that reaches it.
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::EventMask;
        use crate::server::record::dbd_generated::slots::printf;
        let events = m.alarm_mask() | EventMask::VALUE | EventMask::LOG;
        m.post(printf::VAL, events);
        m.post(printf::LEN, events);
    }

    fn record_type(&self) -> &'static str {
        "printf"
    }

    /// devPrintfSoft.c and devPrintfSoftCallback.c return `dbPutLinkLS`'s status.
    fn process_status_rule(&self) -> crate::server::record::ProcessStatusRule {
        crate::server::record::ProcessStatusRule::io(crate::server::record::SoftStatus {
            plain: true,
            raw: false,
            async_: true,
        })
        .ls()
    }

    /// printf is THE exception to "a constant link delivers nothing at
    /// process". Its `GET_PRINT` macro (`printfRecord.c:49-52`) is
    ///
    /// ```c
    /// if (dbLinkIsConstant(plink))
    ///     ok = recGblInitConstantLink(plink++, DBRTYPE, &val);
    /// else
    ///     ok = ! dbGetLink(plink++, DBRTYPE, &val, 0, 0);
    /// ```
    ///
    /// — it re-loads the constant on EVERY `doPrintf`, into a local, and never
    /// seeds a value field at init (printf has no A..J storage in C; the port's
    /// A..J are the framework's fetch sink). So its INP0..9 constants must keep
    /// delivering every cycle, and it declares no `constant_init_links`.
    fn constant_inputs_deliver_at_process(&self) -> bool {
        true
    }

    /// C `cvt_dbaddr` serves each as one `DBF_STRING` (`no_elements = 1`,
    /// `printfRecord.c:416`), whatever LEN holds.
    fn dbaddr_capacity(&self, field: &str) -> Option<u32> {
        self.field_is_long_string(field).then_some(1)
    }

    /// `cvt_dbaddr` stores `field_size = prec->sizv`.
    fn dbaddr_element_size(&self, field: &str) -> Option<u16> {
        self.field_is_long_string(field).then_some(self.sizv)
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if !self.pact {
            let mut out = std::mem::take(&mut self.fmt_buf);
            out.clear();
            self.apply_fmt(&mut out);
            // C `printfRecord.c:321-322`: `*pval++ = 0; prec->len = pval - prec->val`
            // — LEN counts the formatted bytes plus the terminating NUL.
            self.val.set_text(&out);
            self.fmt_buf = out;
            self.stamp_asked = true;
        }
        Ok(ProcessOutcome::complete())
    }

    fn val(&self) -> Option<EpicsValue> {
        Some(EpicsValue::CharArray(self.val.elements().clone()))
    }

    /// `devPrintfSoft.c::write_string` puts VAL; printf has no OVAL stage.
    fn output_link_value(&self) -> Option<EpicsValue> {
        self.val()
    }

    fn output_view(&self) -> Option<crate::server::record::OutView<'_>> {
        Some(crate::server::record::OutView::Chars(
            &self.val.elements()[..],
        ))
    }

    fn monitor_value_view(&self) -> Option<crate::server::record::ValueView<'_>> {
        Some(crate::server::record::ValueView::Char(self.val.elements()))
    }

    /// C `printfRecord.c:335-344`: SIZV clamps to [16, 0x7fff].
    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 0 {
            self.sizv = self.sizv.clamp(16, MAX_SIZV);
            // C callocs VAL here, with `len = 0`.
            self.val = LongStringVal::default();
        }
        Ok(())
    }

    /// LEN is the length of VAL; `put_field` refuses the `SPC_NOMOD` field,
    /// and a `.db` value is stored as C stores it.
    fn load_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("LEN", EpicsValue::ULong(n)) => self.val.set_len(n),
            (name, value) => return self.put_field(name, value),
        }
        Ok(())
    }

    /// A..J are C locals (`GET_PRINT`'s per-directive `val` buffer,
    /// `printfRecord.c:47`), not DBF-typed fields: each cycle stores
    /// whatever type the directive's request delivered — `%s` a string,
    /// numerics a number. The default's coercion types the slot by its
    /// PREVIOUS value (initially `Double`), which turned every string
    /// delivery into `atof()` = 0.0 before `%s` could read it.
    fn put_field_internal(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if let Some(idx) = Self::val_index(name) {
            self.vals[idx] = value;
            return Ok(());
        }
        crate::server::record::put_field_internal_default(self, name, value)
    }

    /// C `GET_PRINT` reads each link with the conversion's own `dbrType`, so
    /// `%s` of an ENUM/MENU source delivers its state label (epics-base#183),
    /// `%ld` of an Int64 its `epicsInt32` truncation, and a source C cannot
    /// convert (`%d` of "abc") fails the read: LINK alarm and IVLS.
    fn input_link_request(&self, link_field: &str) -> crate::server::record::InputLinkRequest {
        match Self::inp_index(link_field) {
            Some(idx) => self.requests[idx],
            None => InputLinkRequest::As(LinkReadAs::Native),
        }
    }

    /// `%.*ls`: the `*` slot just before this one, landed this cycle, at
    /// the `DBR_SHORT` C reads it at; negative is 0 (`printfRecord.c:176-177`).
    fn input_link_read_as_from_earlier_links(&self, link_field: &str) -> Option<LinkReadAs> {
        let star = Self::inp_index(link_field)?.checked_sub(1)?;
        let precision = Self::typed(&self.vals[star], LinkReadAs::Short)
            .and_then(|v| v.as_int_i64())
            .unwrap_or(0);
        Some(Self::ls_read(usize::try_from(precision).unwrap_or(0)))
    }

    fn input_links_generation(&self) -> Option<u64> {
        Some(self.links_generation)
    }

    /// `FMT` is a field, so the request above is the instance's.
    fn input_link_answers_fixed_at_type(&self) -> bool {
        false
    }

    /// The `INP0..INP9` texts read straight off the record's own array, not
    /// through the default body's one name match per link.
    /// See [`Record::set_input_link_slots`].
    fn set_input_link_slots(&self) -> Option<(u64, u64)> {
        crate::server::record::input_link_slots_of(&self.inp_links)
    }

    fn multi_input_links(&self) -> &'static [(&'static str, &'static str)] {
        &[
            ("INP0", "A"),
            ("INP1", "B"),
            ("INP2", "C"),
            ("INP3", "D"),
            ("INP4", "E"),
            ("INP5", "F"),
            ("INP6", "G"),
            ("INP7", "H"),
            ("INP8", "I"),
            ("INP9", "J"),
        ]
    }

    fn set_resolved_input_links(
        &mut self,
        resolved: crate::server::record::ResolvedInputLinks<'_>,
    ) {
        // Record which INPn links produced a value this cycle so
        // `apply_fmt` can emit IVLS for the directives whose link read
        // failed (C `printfRecord.c` F_BADLNK). The framework passes the
        // `link_field` names ("INP0".."INP9") that resolved; any slot not
        // listed is a failed/unconfigured link this cycle.
        self.resolved = [false; 10];
        for lf in resolved.names() {
            if let Some(idx) = Self::inp_index(lf) {
                self.resolved[idx] = true;
            }
        }
    }
}

/// Every assertion in this file whose reference is glibc itself.
///
/// One home and one gate: `libc` is a `cfg(unix)` dependency of this
/// crate, so a glibc differential written anywhere else in the file
/// fails to build on Windows.
///
/// Gated on `target_env = "gnu"`: the assertion is glibc's exact output,
/// and newlib (RTEMS) / musl are not that reference.
#[cfg(all(test, unix, target_env = "gnu"))]
mod libc_differential {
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

    /// The printf RECORD's float conversions, pinned the same way.
    ///
    /// `printfRecord.c:56` hands the user's whole conversion straight to
    /// `epicsSnprintf`, and on POSIX `epicsVsnprintf` IS `vsnprintf`
    /// (`osdStdio.c:29`) — so for `%e %E %f %F %g %G` the record's output
    /// is glibc's, exactly, including the two-digit signed exponent, the
    /// `#` alternate form and the spelling of the non-finites.
    #[test]
    fn format_float_conv_is_byte_identical_to_glibc() {
        let values = sample();
        let mut checked = 0usize;
        let mut mismatches: Vec<String> = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        let mut exempted = 0usize;
        for &conv in b"eEfFgG" {
            for prec in [0usize, 1, 3, 6, 17] {
                for alt in [false, true] {
                    for &v in &values {
                        let ours = super::format_float_conv(conv, v, prec, alt);
                        let theirs = libc_conv(conv, prec, alt, v);
                        checked += 1;
                        if ours != theirs && is_glibc_alt_g_carry_quirk(conv, alt, &ours, &theirs) {
                            exempted += 1;
                            continue;
                        }
                        if ours != theirs {
                            // One line per distinct (spec, value class):
                            // 50,000 random doubles would otherwise bury
                            // every class but the first under one.
                            let class = if v.is_nan() {
                                "nan"
                            } else if v.is_infinite() {
                                "inf"
                            } else if v == 0.0 {
                                "zero"
                            } else if v.abs() < f64::MIN_POSITIVE {
                                "subnormal"
                            } else {
                                "normal"
                            };
                            let key = format!(
                                "%{}.{prec}{} {class}{}",
                                if alt { "#" } else { "" },
                                conv as char,
                                if v.is_sign_negative() { "-" } else { "+" }
                            );
                            if seen.insert(key.clone()) {
                                mismatches.push(format!(
                                    "{key}: {v:?} -> ours {ours:?} != glibc {theirs:?}"
                                ));
                            }
                        }
                    }
                }
            }
        }
        assert!(
            mismatches.is_empty(),
            "{} of {checked} samples disagree with glibc:\n{}",
            mismatches.len(),
            mismatches.join("\n")
        );
        // Pinned so the exemption cannot quietly widen to cover a real
        // divergence introduced later.
        assert_eq!(
            exempted, 18,
            "the glibc %#g carry quirk should cover exactly these samples"
        );
    }

    /// The ONE case where this crate deliberately does not reproduce
    /// glibc: `%#g` whose rounding carries into a new decade and lands in
    /// style `e`. Measured on glibc 2.39, `%#.3g` of `999.9999` is
    /// `1.e+03` and of `1000.0` is `1.00e+03` — the `#` flag's "trailing
    /// zeros are not removed" (C99 7.19.6.1p6) is lost exactly when the
    /// carry happens. `%#.3e` of the same value is `1.000e+03`, so it is
    /// specific to `%g`.
    ///
    /// Reproducing it would be wrong beyond this host: the record's text
    /// is whatever `epicsSnprintf` -> `vsnprintf` gives (`osdStdio.c:29`),
    /// which on the RTEMS target is newlib, not glibc. So
    /// `cfmt::CFloat` emits the C99 form and the differential skips these
    /// samples rather than pinning one libc's bug into the port.
    fn is_glibc_alt_g_carry_quirk(conv: u8, alt: bool, ours: &str, theirs: &str) -> bool {
        if !alt || !matches!(conv, b'g' | b'G') {
            return false;
        }
        let sep = if conv == b'G' { 'E' } else { 'e' };
        let (Some((ours_mant, ours_exp)), Some((theirs_mant, theirs_exp))) =
            (ours.split_once(sep), theirs.split_once(sep))
        else {
            return false;
        };
        // Same exponent, and glibc's mantissa is ours with the `#`-kept
        // trailing zeros dropped. Matched on the text so a divergence of
        // any other shape is still a failure.
        ours_exp == theirs_exp
            && ours_mant.ends_with('0')
            && ours_mant.trim_end_matches('0') == theirs_mant
    }

    /// glibc `printf("%[#].<prec><conv>", v)` for one float conversion.
    fn libc_conv(conv: u8, prec: usize, alt: bool, v: f64) -> String {
        let spec = format!("%{}.{prec}{}\0", if alt { "#" } else { "" }, conv as char);
        let mut buf = [0u8; 512];
        // SAFETY: `spec` is NUL-terminated and takes exactly one f64;
        // `buf` is passed with its own length so `snprintf` stays in
        // bounds and NUL-terminates.
        let n =
            unsafe { libc::snprintf(buf.as_mut_ptr().cast(), buf.len(), spec.as_ptr().cast(), v) };
        assert!(n >= 0 && (n as usize) < buf.len(), "snprintf overflow");
        String::from_utf8(buf[..n as usize].to_vec()).expect("glibc writes ASCII")
    }

    /// glibc `printf("%u", (unsigned)v)`.
    fn libc_u32(v: i32) -> String {
        let mut buf = [0u8; 64];
        // SAFETY: the spec is NUL-terminated and takes exactly one
        // `unsigned int`; `buf` is passed with its own length.
        let n = unsafe {
            libc::snprintf(
                buf.as_mut_ptr().cast(),
                buf.len(),
                c"%u".as_ptr().cast(),
                v as libc::c_uint,
            )
        };
        assert!(n >= 0 && (n as usize) < buf.len());
        String::from_utf8(buf[..n as usize].to_vec()).expect("glibc writes ASCII")
    }

    /// The literal `%u` of -1 that
    /// `integer_conversions_narrow_by_dbr_type_not_through_f64` asserts,
    /// pinned to glibc rather than to arithmetic done by hand.
    #[test]
    fn u32_of_minus_one_is_what_glibc_prints() {
        assert_eq!(libc_u32(-1i32), "4294967295");
    }
}

#[cfg(test)]
mod tests {
    /// VAL as text, for comparing against the expected format output.
    fn val(rec: &PrintfRecord) -> String {
        String::from_utf8_lossy(rec.val.text()).into_owned()
    }

    use super::*;

    fn rec_with(fmt: &str) -> PrintfRecord {
        let mut rec = PrintfRecord::default();
        rec.set_fmt(PvString::from(fmt));
        rec
    }

    impl PrintfRecord {
        /// Test helper: simulate INPn resolving to `value` this cycle.
        /// The framework writes the value slot and marks it resolved in
        /// lockstep (processing.rs); a test that only set `vals[idx]`
        /// without this would (correctly) see the slot as a bad link.
        fn set_input(&mut self, idx: usize, value: EpicsValue) {
            self.vals[idx] = value;
            self.resolved[idx] = true;
        }
    }

    /// 08 L-3 — an integer conversion is NOT routed through `f64`, and the
    /// length modifier picks the width.
    ///
    /// C `printfRecord.c:186-227` reads the link with the DBR type the
    /// conversion and modifier select — `hh`->`DBR_CHAR`, `h`->`DBR_SHORT`,
    /// `ll`->`DBR_INT64`, else `DBR_LONG`, and the unsigned family maps to the
    /// `U` twins — then hands that C-typed value to `epicsSnprintf`
    /// (`GET_PRINT`, `:47-56`). The narrowing therefore happens BEFORE any
    /// digit is formatted.
    ///
    /// Both halves of the row were live. `%lld` of an Int64 past 2^53 printed
    /// rounded digits, because the value went through `to_f64` first; and
    /// `h`/`hh` were parsed and then discarded, so `%hd` of 40000 printed
    /// 40000 where C prints the `epicsInt16` conversion.
    /// A double source reaches an integer conversion through the DBR read C
    /// makes for it (`dbFastLinkConv.c` `cvt_d_*`), a cast that is UB once
    /// the value is past its width. The rows are softIoc R7.0.10-146-g8f5015b66
    /// on x86-64 (`cvttsd2si`: INT_MIN for `%d` of 3e9), and `c_cast` is the
    /// one owner of that value. Columns:
    /// `%d %x %u %hd %hhd %ld %lld %llu %hhu %hu %o %X`, then the stars.
    #[test]
    fn double_sources_print_what_softioc_x86_64_prints() {
        const CONVS: [&str; 12] = [
            "%d", "%x", "%u", "%hd", "%hhd", "%ld", "%lld", "%llu", "%hhu", "%hu", "%o", "%X",
        ];
        let rows: [(f64, [&str; 12]); 13] = [
            (
                300.0,
                [
                    "300", "12c", "300", "300", "44", "300", "300", "300", "44", "300", "454",
                    "12C",
                ],
            ),
            (
                -200.0,
                [
                    "-200",
                    "ffffff38",
                    "4294967096",
                    "-200",
                    "56",
                    "4294967096",
                    "-200",
                    "18446744073709551416",
                    "56",
                    "65336",
                    "37777777470",
                    "FFFFFF38",
                ],
            ),
            (
                -1.0,
                [
                    "-1",
                    "ffffffff",
                    "4294967295",
                    "-1",
                    "-1",
                    "4294967295",
                    "-1",
                    "18446744073709551615",
                    "255",
                    "65535",
                    "37777777777",
                    "FFFFFFFF",
                ],
            ),
            (
                -2.7,
                [
                    "-2",
                    "fffffffe",
                    "4294967294",
                    "-2",
                    "-2",
                    "4294967294",
                    "-2",
                    "18446744073709551614",
                    "254",
                    "65534",
                    "37777777776",
                    "FFFFFFFE",
                ],
            ),
            (
                200.0,
                [
                    "200", "c8", "200", "200", "-56", "200", "200", "200", "200", "200", "310",
                    "C8",
                ],
            ),
            (
                3e9,
                [
                    "-2147483648",
                    "b2d05e00",
                    "3000000000",
                    "0",
                    "0",
                    "2147483648",
                    "3000000000",
                    "3000000000",
                    "0",
                    "0",
                    "26264057000",
                    "B2D05E00",
                ],
            ),
            (
                -3e9,
                [
                    "-2147483648",
                    "4d2fa200",
                    "1294967296",
                    "0",
                    "0",
                    "2147483648",
                    "-3000000000",
                    "18446744070709551616",
                    "0",
                    "0",
                    "11513721000",
                    "4D2FA200",
                ],
            ),
            (
                5e9,
                [
                    "-2147483648",
                    "2a05f200",
                    "705032704",
                    "0",
                    "0",
                    "2147483648",
                    "5000000000",
                    "5000000000",
                    "0",
                    "0",
                    "5201371000",
                    "2A05F200",
                ],
            ),
            (
                1e19,
                [
                    "-2147483648",
                    "0",
                    "0",
                    "0",
                    "0",
                    "2147483648",
                    "-9223372036854775808",
                    "10000000000000000000",
                    "0",
                    "0",
                    "0",
                    "0",
                ],
            ),
            (
                -1e19,
                [
                    "-2147483648",
                    "0",
                    "0",
                    "0",
                    "0",
                    "2147483648",
                    "-9223372036854775808",
                    "9223372036854775808",
                    "0",
                    "0",
                    "0",
                    "0",
                ],
            ),
            (
                1e30,
                [
                    "-2147483648",
                    "0",
                    "0",
                    "0",
                    "0",
                    "2147483648",
                    "-9223372036854775808",
                    "0",
                    "0",
                    "0",
                    "0",
                    "0",
                ],
            ),
            (
                f64::INFINITY,
                [
                    "-2147483648",
                    "0",
                    "0",
                    "0",
                    "0",
                    "2147483648",
                    "-9223372036854775808",
                    "0",
                    "0",
                    "0",
                    "0",
                    "0",
                ],
            ),
            (
                f64::NAN,
                [
                    "-2147483648",
                    "0",
                    "0",
                    "0",
                    "0",
                    "2147483648",
                    "-9223372036854775808",
                    "9223372036854775808",
                    "0",
                    "0",
                    "0",
                    "0",
                ],
            ),
        ];
        for (src, want) in rows {
            for (conv, want) in CONVS.iter().zip(want) {
                let mut rec = rec_with(conv);
                rec.set_input(0, EpicsValue::Double(src));
                rec.process().unwrap();
                assert_eq!(val(&rec), want, "{conv} of {src}");
            }
        }
        for (src, want) in [
            (9.3e18, "9300000000000000000"),
            (1.8e19, "18000000000000000000"),
            (2e19, "0"),
            (-9.3e18, "9223372036854775808"),
        ] {
            let mut rec = rec_with("%llu");
            rec.set_input(0, EpicsValue::Double(src));
            rec.process().unwrap();
            assert_eq!(val(&rec), want, "%llu of {src}");
        }
        // A `*` reads DBR_SHORT. A negative star precision is left out: glibc
        // echoes the malformed `%.-5d` C builds as `%.0-5d`.
        let mut rec = rec_with("[%*d]");
        rec.set_input(0, EpicsValue::Double(-5.5));
        rec.set_input(1, EpicsValue::Long(42));
        rec.process().unwrap();
        assert_eq!(val(&rec), "[42   ]", "star width of -5.5");
        // softIoc: 65541 reads DBR_SHORT as 5.
        for (src, want) in [
            (2.9, "[42|42]"),
            (f64::NAN, "[42|42]"),
            (3e9, "[42|42]"),
            (f64::INFINITY, "[42|42]"),
            (65541.0, "[   42|00042]"),
        ] {
            let mut rec = rec_with("[%*d|%.*d]");
            rec.set_input(0, EpicsValue::Double(src));
            rec.set_input(1, EpicsValue::Long(42));
            rec.set_input(2, EpicsValue::Double(src));
            rec.set_input(3, EpicsValue::Long(42));
            rec.process().unwrap();
            assert_eq!(val(&rec), want, "stars of {src}");
        }
    }

    #[test]
    fn integer_conversions_narrow_by_dbr_type_not_through_f64() {
        // Exact past 2^53 — the f64 waypoint is gone. 2^53 + 1 is the
        // smallest integer an f64 cannot represent.
        let big = (1i64 << 53) + 1;
        let mut rec = rec_with("%lld");
        rec.set_input(0, EpicsValue::Int64(big));
        rec.process().unwrap();
        assert_eq!(
            val(&rec),
            format!("{big}"),
            "%lld must not round through f64"
        );

        // Default width is DBR_LONG: 32-bit, so the same value truncates.
        let mut rec = rec_with("%d");
        rec.set_input(0, EpicsValue::Int64(big));
        rec.process().unwrap();
        assert_eq!(val(&rec), format!("{}", big as i32));

        // `h` = DBR_SHORT: 40000 does not fit an epicsInt16.
        let mut rec = rec_with("%hd");
        rec.set_input(0, EpicsValue::Long(40000));
        rec.process().unwrap();
        assert_eq!(val(&rec), "-25536");

        // `hh` = DBR_CHAR: 300 does not fit an epicsInt8.
        let mut rec = rec_with("%hhd");
        rec.set_input(0, EpicsValue::Long(300));
        rec.process().unwrap();
        assert_eq!(val(&rec), "44");

        // The unsigned family is 32-bit by default (DBR_ULONG), so -1 is
        // 4294967295 — not the 64-bit reinterpretation the old
        // `as i64 as u64` produced.
        let mut rec = rec_with("%u");
        rec.set_input(0, EpicsValue::Long(-1));
        rec.process().unwrap();
        assert_eq!(val(&rec), "4294967295");

        let mut rec = rec_with("%hx");
        rec.set_input(0, EpicsValue::Long(-1));
        rec.process().unwrap();
        assert_eq!(val(&rec), "ffff");

        let mut rec = rec_with("%llx");
        rec.set_input(0, EpicsValue::Int64(-1));
        rec.process().unwrap();
        assert_eq!(val(&rec), "ffffffffffffffff");

        let mut rec = rec_with("%hhx");
        rec.set_input(0, EpicsValue::Long(-1));
        rec.process().unwrap();
        assert_eq!(val(&rec), "ff");

        // `%c` always reads DBR_CHAR, whatever the modifier says
        // (`printfRecord.c:189`).
        let mut rec = rec_with("%d/%o");
        rec.set_input(0, EpicsValue::Long(-1));
        rec.set_input(1, EpicsValue::Long(8));
        rec.process().unwrap();
        assert_eq!(val(&rec), "-1/10");
    }

    /// `h` on a float conversion reads `DBR_FLOAT`, so the value is rounded
    /// to single precision before formatting (`printfRecord.c:220-222`).
    #[test]
    fn h_on_a_float_conversion_rounds_through_f32() {
        let v = 0.12345678901234568f64;
        let mut rec = rec_with("%.10f");
        rec.set_input(0, EpicsValue::Double(v));
        rec.process().unwrap();
        let full = val(&rec);

        let mut rec = rec_with("%.10hf");
        rec.set_input(0, EpicsValue::Double(v));
        rec.process().unwrap();
        assert_eq!(val(&rec), format!("{:.10}", v as f32 as f64));
        assert_ne!(
            val(&rec),
            full,
            "h must actually narrow to single precision"
        );
    }

    /// C's modifier state machine rejects a mixed or over-long run
    /// (`printfRecord.c:142-155` set `F_BADFMT`), and `F_BADFMT` prints the
    /// format text itself rather than a converted value (`:306`).
    #[test]
    fn mixed_length_modifiers_are_a_bad_format() {
        for fmt in ["%hld", "%lhd", "%hhhd", "%llld"] {
            let mut rec = rec_with(fmt);
            rec.set_input(0, EpicsValue::Long(7));
            rec.process().unwrap();
            assert_eq!(
                val(&rec),
                fmt,
                "{fmt} must be F_BADFMT, got {:?}",
                val(&rec)
            );
        }
    }

    /// `%s` prints the input link's STRING content, not a number.
    #[test]
    fn percent_s_formats_string_input() {
        let mut rec = rec_with("name=%s");
        rec.set_input(0, EpicsValue::String("motor1".into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "name=motor1");
    }

    /// `%s` of a numeric slot is its `DBR_STRING` form, one element of it.
    #[test]
    fn percent_s_of_a_double_array_is_its_first_element() {
        let mut rec = rec_with("v=%s");
        rec.set_input(0, EpicsValue::DoubleArray(vec![1.5, 2.5].into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "v=1.500000");
    }

    /// a string input survives even when other slots are numeric.
    #[test]
    fn percent_s_with_width_padding() {
        let mut rec = rec_with("[%8s]");
        rec.set_input(0, EpicsValue::String("ab".into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "[      ab]");
    }

    /// `%*d` reads the field width from the next input link.
    #[test]
    fn star_width_consumes_an_input() {
        let mut rec = rec_with("%*d");
        rec.set_input(0, EpicsValue::Long(6)); // width
        rec.set_input(1, EpicsValue::Long(42)); // value
        rec.process().unwrap();
        assert_eq!(val(&rec), "    42");
    }

    /// `%ld` long modifier is consumed, not emitted literally.
    #[test]
    fn long_modifier_consumed() {
        let mut rec = rec_with("%ld");
        rec.set_input(0, EpicsValue::Long(99));
        rec.process().unwrap();
        assert_eq!(val(&rec), "99");
    }

    /// `%ls` long-string conversion prints the string input.
    /// softIoc, `%ls` of a CHAR waveform "hello_world": C's `n =
    /// precision + 1` read prints one byte past the precision, and
    /// precision 0 caps nothing.
    #[test]
    fn ls_precision_reads_one_byte_more_like_softioc() {
        for (fmt, want) in [
            ("[%.3ls]", "[hell]"),
            ("[%.0ls]", "[hello_world]"),
            ("[%-8.1ls]", "[he      ]"),
        ] {
            let mut rec = rec_with(fmt);
            rec.set_input(0, EpicsValue::CharArray(b"hello_world".as_slice().into()));
            rec.process().unwrap();
            assert_eq!(val(&rec), want, "{fmt}");
        }
    }

    #[test]
    fn long_string_conversion() {
        let mut rec = rec_with("%ls");
        rec.set_input(0, EpicsValue::String("hello".into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "hello");
    }

    /// `%c` prints a single character.
    #[test]
    fn percent_c_formats_char() {
        let mut rec = rec_with("%c");
        rec.set_input(0, EpicsValue::Long(65)); // 'A'
        rec.process().unwrap();
        assert_eq!(val(&rec), "A");
    }

    /// A bad conversion echoes the literal directive text (C
    /// `printfRecord.c:306`, F_BADFMT), not an empty string.
    #[test]
    fn bad_format_echoes_directive_text() {
        let mut rec = rec_with("x=%q");
        rec.process().unwrap();
        assert_eq!(val(&rec), "x=%q");
    }

    /// A directive FMT cuts off ends formatting with nothing emitted, its
    /// `*` still read (softIoc: `%` -> "", `abc%` -> "abc", `%5` -> "").
    #[test]
    fn a_directive_cut_off_by_fmt_ends_the_text() {
        for (fmt, want) in [("%", ""), ("v=%", "v="), ("abc%", "abc"), ("%5", "")] {
            let mut rec = rec_with(fmt);
            rec.process().unwrap();
            assert_eq!(val(&rec), want, "{fmt}");
            assert_eq!(rec.val.len(), want.len() as u32 + 1, "{fmt}");
        }
        let mut rec = rec_with("x%*");
        assert_eq!(
            rec.input_link_request("INP0"),
            InputLinkRequest::As(LinkReadAs::Short)
        );
        rec.set_input(0, EpicsValue::Short(5));
        rec.process().unwrap();
        assert_eq!(val(&rec), "x");
    }

    /// A bad directive reads its `*` and echoes it as the number, or IVLS
    /// when that read failed (softIoc: `%*q %d` of 5, 6 -> "%5q 6").
    #[test]
    fn a_bad_directive_reads_its_star() {
        let mut rec = rec_with("%*q %d");
        rec.set_input(0, EpicsValue::Short(5));
        rec.set_input(1, EpicsValue::Long(6));
        rec.process().unwrap();
        assert_eq!(val(&rec), "%5q 6");

        let mut rec = rec_with("%*q %d");
        rec.set_input(1, EpicsValue::Long(6));
        rec.process().unwrap();
        assert_eq!(val(&rec), "LNK 6");
    }

    /// LEN reports the formatted byte count INCLUDING the NUL terminator
    /// (C `printfRecord.c:321-322`), and is exposed via get_field.
    #[test]
    fn len_counts_formatted_bytes_plus_nul() {
        let mut rec = rec_with("name=%s");
        rec.set_input(0, EpicsValue::String("motor1".into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "name=motor1");
        // 11 chars + 1 NUL.
        assert_eq!(rec.val.len(), 12);
        assert_eq!(rec.get_field("LEN"), Some(EpicsValue::ULong(12)));
    }

    /// An empty format still has a NUL, so LEN == 1 (boundary: zero-length
    /// VAL), not 0.
    #[test]
    fn len_of_empty_value_is_one() {
        let mut rec = rec_with("");
        rec.process().unwrap();
        assert_eq!(val(&rec), "");
        assert_eq!(rec.val.len(), 1);
        assert_eq!(rec.get_field("LEN"), Some(EpicsValue::ULong(1)));
    }

    /// L-2: `%#g` of zero keeps trailing zeros; plain `%g` is "0".
    #[test]
    fn g_zero_alt_form() {
        let mut rec = rec_with("%g");
        rec.set_input(0, EpicsValue::Double(0.0));
        rec.process().unwrap();
        assert_eq!(val(&rec), "0");

        let mut rec = rec_with("%#.3g");
        rec.set_input(0, EpicsValue::Double(0.0));
        rec.process().unwrap();
        assert_eq!(val(&rec), "0.00");
    }

    /// C `%g` chooses fixed vs scientific from the exponent of the
    /// value AFTER rounding to the requested significant digits (C99
    /// 7.19.6.1p8). At precision 6, 9.9999995e-05 rounds to 0.0001 and
    /// the exponent carries -5 -> -4, which is no longer < -4, so the
    /// style flips to fixed. Taking `log10` of the raw value emitted the
    /// scientific form instead.
    #[test]
    fn g_style_comes_from_the_rounded_exponent() {
        let mut rec = rec_with("%g");
        rec.set_input(0, EpicsValue::Double(9.9999995e-05));
        rec.process().unwrap();
        assert_eq!(val(&rec), "0.0001");
    }

    /// `%%` escapes a literal percent.
    #[test]
    fn percent_escape() {
        let mut rec = rec_with("100%%");
        rec.process().unwrap();
        assert_eq!(val(&rec), "100%");
    }

    /// A directive whose INPn link did not resolve this cycle emits IVLS
    /// (default "LNK"), not a default zero. C `printfRecord.c:307`
    /// F_BADLNK. Boundary: slot in range (idx < 10) but not resolved.
    #[test]
    fn unresolved_link_emits_ivls() {
        let mut rec = rec_with("v=%d");
        // No set_input → INP0 did not resolve.
        rec.process().unwrap();
        assert_eq!(val(&rec), "v=LNK");
    }

    /// Only the unresolved directive emits IVLS; resolved neighbours
    /// format normally. C consumes one INP slot per directive.
    #[test]
    fn mixed_resolved_and_unresolved() {
        let mut rec = rec_with("%d/%d");
        rec.set_input(0, EpicsValue::Long(7)); // INP0 resolves
        // INP1 (slot 1) unconfigured.
        rec.process().unwrap();
        assert_eq!(val(&rec), "7/LNK");
    }

    /// More directives than the 10 INP slots: the exhausted slot
    /// (idx >= 10) is a bad link. C `linkn >= PRINTF_NLINKS`.
    #[test]
    fn exhausted_links_emit_ivls() {
        let mut rec = rec_with("%d%d%d%d%d%d%d%d%d%d%d"); // 11 directives
        for i in 0..10 {
            rec.set_input(i, EpicsValue::Long(i as i32));
        }
        rec.process().unwrap();
        // First ten format their slot; the 11th is exhausted → IVLS.
        assert_eq!(val(&rec), "0123456789LNK");
    }

    /// IVLS is configurable and is what gets emitted on a bad link.
    #[test]
    fn custom_ivls_is_emitted() {
        let mut rec = rec_with("%d");
        rec.put_field("IVLS", EpicsValue::String("BAD".into()))
            .unwrap();
        rec.process().unwrap();
        assert_eq!(val(&rec), "BAD");
        assert_eq!(
            rec.get_field("IVLS"),
            Some(EpicsValue::String("BAD".into()))
        );
    }

    /// IVLS clamps to the C `size(16)` buffer: 15 chars max.
    #[test]
    fn ivls_clamps_to_fifteen_chars() {
        let mut rec = rec_with("");
        rec.put_field("IVLS", EpicsValue::String("0123456789ABCDEFGHIJ".into()))
            .unwrap();
        assert_eq!(rec.ivls, "0123456789ABCDE");
    }

    /// VAL is bytes, as C's buffer is (softIoc R7.0.10.1): `%c` writes the
    /// `epicsInt8` byte, `%.Ns` and widths count bytes, FMT literals copy
    /// byte for byte, and IVLS keeps 15 bytes even mid-character.
    #[test]
    fn val_is_bytes_like_softioc() {
        let bytes = |fmt: &str, inputs: &[EpicsValue]| {
            let mut rec = rec_with(fmt);
            for (i, v) in inputs.iter().enumerate() {
                rec.set_input(i, v.clone());
            }
            rec.process().unwrap();
            (rec.val.text().to_vec(), rec.val.len())
        };
        let d = EpicsValue::Double;
        assert_eq!(bytes("[%c]", &[d(65.0)]).0, b"[A]");
        // epicsInt8 is the low byte of the 32-bit convert; past it x86-64
        // softIoc writes NUL, which LEN counts.
        assert_eq!(bytes("[%c]", &[d(300.0)]).0, b"[,]");
        assert_eq!(bytes("[%c]", &[d(-1.0)]).0, b"[\xff]");
        assert_eq!(bytes("[%c]", &[d(-2.7)]).0, b"[\xfe]");
        assert_eq!(bytes("[%c]", &[d(200.0)]).0, b"[\xc8]");
        assert_eq!(bytes("[%c]", &[d(3e9)]), (b"[\0]".to_vec(), 4));
        assert_eq!(bytes("%3c|", &[d(-23.0)]).0, b"  \xe9|");
        assert_eq!(
            bytes(
                "[%3c|%-3c|%03c|%.0c|%+c]",
                &[d(65.0), d(65.0), d(65.0), d(65.0), d(65.0)]
            )
            .0,
            b"[  A|A  |  A|A|A]"
        );
        let t = EpicsValue::String("\u{e9}a".into());
        assert_eq!(
            bytes("\u{e9}%.1s|%3s|", &[t.clone(), t]),
            (b"\xc3\xa9\xc3|\xc3\xa9a|".to_vec(), 9)
        );

        let mut rec = rec_with("%d");
        rec.put_field("IVLS", EpicsValue::String("\u{e9}".repeat(9).into()))
            .unwrap();
        assert_eq!(rec.ivls.as_bytes(), &"\u{e9}".repeat(9).as_bytes()[..15]);
        rec.process().unwrap();
        assert_eq!(rec.val.len(), 16);
    }

    /// A failed `*` width link short-circuits BEFORE the conversion arg
    /// is consumed (C `goto bad_format`), so the conversion's INP slot is
    /// inherited by the next directive. FMT "%*d|%d": star width (slot 0)
    /// fails → "LNK"; the `d` of the FIRST directive does NOT consume a
    /// slot, so the SECOND `%d` reads slot 1.
    #[test]
    fn failed_star_width_does_not_consume_conversion_slot() {
        let mut rec = rec_with("%*d|%d");
        // Slot 0 (the star width) unresolved; slot 1 resolves to 42.
        rec.set_input(1, EpicsValue::Long(42));
        rec.process().unwrap();
        assert_eq!(val(&rec), "LNK|42");
    }

    /// softIoc, every slot an ai source of 1 and then of -3.5: the `+` and
    /// ` ` flags sign the signed conversions and are ignored by `%x`.
    #[test]
    fn sign_flags_match_softioc() {
        let cases = [
            (
                "[%+04d|%+d|% d|%+.2f|%-+5d]",
                "[+001|+1| 1|+1.00|+1   ]",
                "[-003|-3|-3|-3.50|-3   ]",
            ),
            (
                "[% 05d|%+5d|% -4d|%+08.3f]",
                "[ 0001|   +1| 1  |+001.000]",
                "[-0003|   -3|-3  |-003.500]",
            ),
            (
                "[% .1f|%+x|%+e|%+g|% 6g]",
                "[ 1.0|1|+1.000000e+00|+1|     1]",
                // `%+x` of -3.5 is C's `(epicsUInt32)` cast through `(long)`.
                "[-3.5|fffffffd|-3.500000e+00|-3.5|  -3.5]",
            ),
        ];
        for (fmt, pos, neg) in cases {
            for (input, want) in [(1.0, pos), (-3.5, neg)] {
                let mut rec = rec_with(fmt);
                for i in 0..5 {
                    rec.set_input(i, EpicsValue::Double(input));
                }
                rec.process().unwrap();
                assert_eq!(val(&rec), want, "{fmt} of {input}");
            }
        }

        // softIoc, calc sources INF/-INF/NAN/-NAN and ai sources 0 and 5: the
        // `0` flag pads neither a non-finite value nor an integer conversion
        // given a precision, and precision 0 prints no digit for a zero.
        let (inf, nan) = (f64::INFINITY, f64::NAN);
        let cases: [(&str, &[f64], &str); 4] = [
            (
                "[%+08.3f|%08.3f|%-+8f|%+08.3f]",
                &[inf, -inf, inf, nan],
                "[    +inf|    -inf|+inf    |    +nan]",
            ),
            (
                "[% 08.3f|%08.3f|%+08e|%08g]",
                &[-nan, -nan, -inf, inf],
                "[    -nan|    -nan|    -inf|     inf]",
            ),
            (
                "[%.0d|%+.0d|% .0d|%.0x|%5.0d|%.0u]",
                &[0.0; 6],
                "[|+| ||     |]",
            ),
            (
                "[%.3d|%08.3d|%+.3d|%-6.2d|%.4x|%#.3o]",
                &[5.0; 6],
                "[005|     005|+005|05    |0005|005]",
            ),
        ];
        for (fmt, inputs, want) in cases {
            let mut rec = rec_with(fmt);
            for (i, &input) in inputs.iter().enumerate() {
                rec.set_input(i, EpicsValue::Double(input));
            }
            rec.process().unwrap();
            assert_eq!(val(&rec), want, "{fmt}");
        }
    }

    /// softIoc, FMT `[%-5d|%05d|%5s]` over a calc source of 1 (the `%s` slot
    /// reads it as DBR_STRING, "1"): VAL `[1    |00001|    1]`, and
    /// FMT `v=%d` gives `v=1` with LEN 4.
    #[test]
    fn padding_and_len_match_softioc() {
        let mut rec = rec_with("[%-5d|%05d|%5s]");
        for i in 0..2 {
            rec.set_input(i, EpicsValue::Double(1.0));
        }
        rec.set_input(2, EpicsValue::String("1".into()));
        rec.process().unwrap();
        assert_eq!(val(&rec), "[1    |00001|    1]");

        let mut rec = rec_with("v=%d");
        rec.set_input(0, EpicsValue::Double(1.0));
        rec.process().unwrap();
        assert_eq!(val(&rec), "v=1");
        assert_eq!(rec.val.len(), 4);
    }

    /// The contract of [`Record::input_links_generation`]: while it stands
    /// still, no `INPn` text and no `input_link_request` answer has moved.
    #[test]
    fn the_links_generation_moves_with_every_text_and_request() {
        let answers = |rec: &PrintfRecord| {
            rec.multi_input_links()
                .iter()
                .map(|&(link, _)| {
                    (
                        rec.link_text_ref(link).map(<[u8]>::to_vec),
                        rec.input_link_request(link),
                    )
                })
                .collect::<Vec<_>>()
        };
        let mut rec = PrintfRecord::default();
        let steps = [
            ("INP0", "SRC"),
            ("FMT", "v=%d"),
            ("A", "x"),
            ("FMT", "v=%s"),
            ("IVLS", "BAD"),
            ("FMT", "v=%s"),
            ("INP9", ""),
        ];
        let mut moved = 0;
        for (field, text) in steps {
            let (before, generation) = (answers(&rec), rec.input_links_generation());
            rec.put_field(field, EpicsValue::String(text.into()))
                .unwrap();
            if rec.input_links_generation() == generation {
                assert_eq!(answers(&rec), before, "{field} changed an answer in place");
            } else {
                moved += 1;
            }
        }
        assert_eq!(moved, 5, "INPn and FMT writes move it; A and IVLS do not");
    }

    /// VAL is reformatted in place only while nothing else holds it: a
    /// snapshot taken before the next cycle keeps the text it was taken with.
    #[test]
    fn a_held_val_snapshot_is_not_rewritten() {
        let mut rec = rec_with("v=%d");
        rec.set_input(0, EpicsValue::Double(1.0));
        rec.process().unwrap();
        let held = rec.val();
        rec.set_input(0, EpicsValue::Double(2.0));
        rec.process().unwrap();
        assert_eq!(
            held,
            Some(EpicsValue::CharArray(b"v=1\0".as_slice().into()))
        );
        assert_eq!(val(&rec), "v=2");
        drop(held);
        rec.set_input(0, EpicsValue::Double(3.0));
        rec.process().unwrap();
        assert_eq!(val(&rec), "v=3");
    }

    /// VAL at SIZV 16, which shows 15 characters, for each (FMT, INP0, VAL);
    /// the values are what softIoc R7.0.10-146-g8f5015b66 prints.
    fn assert_prints(cases: &[(&str, EpicsValue, &str)]) {
        for (fmt, input, want) in cases {
            let mut rec = rec_with(fmt);
            rec.sizv = 16;
            rec.set_input(0, input.clone());
            rec.process().unwrap();
            assert_eq!(val(&rec), *want, "{fmt} of {input:?}");
        }
    }

    #[test]
    fn a_width_or_precision_past_val_fills_it_and_no_more() {
        let long = |fmt, want| (fmt, EpicsValue::Long(42), want);
        let neg = |fmt, want| (fmt, EpicsValue::Long(-42), want);
        let text = |fmt, want| (fmt, EpicsValue::String("abc".into()), want);
        assert_prints(&[
            long("%14d", "            42"),
            long("%15d", "             42"),
            long("%16d", "              4"),
            long("%17d", "               "),
            long("%-16d", "42             "),
            long("%015d", "000000000000042"),
            long("%016d", "000000000000004"),
            neg("%016d", "-00000000000004"),
            long("%.15d", "000000000000042"),
            long("%.16d", "000000000000004"),
            neg("%.15d", "-00000000000004"),
            long("%#.14x", "0x0000000000002"),
            long("12345678901234%5d", "12345678901234 "),
            long("123456789012345%5d", "123456789012345"),
            long("%2000000000d", "               "),
            long("%-2000000000d", "42             "),
            text("%2000000000.2s", "               "),
        ]);
    }

    /// The blanks before the zeros are counted from the whole conversion, the
    /// zeros VAL has no room for among it.
    #[test]
    fn a_precision_past_val_still_counts_against_the_width() {
        let long = |fmt, want| (fmt, EpicsValue::Long(42), want);
        assert_prints(&[
            long("%17.15d", "  0000000000000"),
            long("%30.17d", "             00"),
            long("%32.17d", "               "),
            long("ab%60.50d", "ab          000"),
            long("%100000.99990d", "          00000"),
            long("%100000.99998d", "  0000000000000"),
            long("%99999.99999d", "000000000000000"),
        ]);
    }

    /// Not softIoc's values: its `epicsSnprintf` fails there and VAL is cut.
    #[test]
    fn a_width_or_precision_past_the_largest_int_reads_as_the_largest() {
        let long = |fmt, want| (fmt, EpicsValue::Long(42), want);
        assert_prints(&[
            long("%99999999999999999999d", "               "),
            long("%-99999999999999999999d", "42             "),
            long("%.99999999999999999999d", "000000000000000"),
        ]);
    }

    #[test]
    fn a_float_precision_past_what_format_takes_prints_the_same_digits() {
        let half = |fmt, want| (fmt, EpicsValue::Double(0.5), want);
        let neg = |fmt, want| (fmt, EpicsValue::Double(-0.5), want);
        let inf = |fmt, want| (fmt, EpicsValue::Double(f64::INFINITY), want);
        assert_prints(&[
            half("%.32767f", "0.5000000000000"),
            half("%.32768f", "0.5000000000000"),
            half("%.65535f", "0.5000000000000"),
            half("%.65536f", "0.5000000000000"),
            half("%99999.99999f", "0.5000000000000"),
            half("%100005.99999f", "    0.500000000"),
            neg("%100005.99999f", "   -0.500000000"),
            half("%.65536e", "5.0000000000000"),
            half("%.65535g", "0.5"),
            half("%.99999g", "0.5"),
            half("%20.99999g", "               "),
            half("%#.99999g", "0.5000000000000"),
            half("%#100005.99998g", "     0.50000000"),
            inf("%.99999f", "inf"),
            inf("%20.99999f", "               "),
        ]);
    }

    #[test]
    fn zeros_fill_a_hex_conversion_after_its_0x() {
        let long = |fmt, want| (fmt, EpicsValue::Long(15), want);
        assert_prints(&[
            long("%#08x", "0x00000f"),
            long("%#010X", "0X0000000F"),
            long("%#04x", "0x0f"),
            long("%#03x", "0xf"),
            long("%#8x", "     0xf"),
            long("%#-8x", "0xf     "),
            long("%#018x", "0x0000000000000"),
            long("%#08o", "00000017"),
            ("%#08x", EpicsValue::Long(0), "00000000"),
        ]);
    }
}
