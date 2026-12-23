//! The CALC of a rule in p4p's words, which p4p hands to Python's `eval`.
//!
//! An [`Expr`] is numbers, the inputs A to U, Python's arithmetic, bit,
//! comparison and boolean operators, and `abs`, `min`, `max` and `round`; it
//! has Python's value, or none where Python raises. Whatever else Python could
//! evaluate makes no `Expr`, and the rule that asks for it holds for nobody.

use std::cmp::Ordering;

use super::Inputs;
use crate::calc::CALC_NARGS;

/// How deep an expression may nest: each level is stack frames of the parser
/// and of [`Node::value`].
const MAX_DEPTH: usize = 64;

/// The bytes of the longest text taken. Python nests a sum once per term, and
/// raises for one of some thousands.
const MAX_LENGTH: usize = 4096;

/// Python's float holds every integer up to this one.
const EXACT: u64 = 1 << f64::MANTISSA_DIGITS;

#[derive(Clone, Debug)]
pub(super) struct Expr {
    root: Node,
}

impl Expr {
    pub(super) fn parse(text: &[u8]) -> Result<Self, String> {
        let mut parser = Parser {
            text,
            pos: 0,
            token: Token::End,
            at: 0,
            depth: 0,
        };
        if text.len() > MAX_LENGTH {
            return Err(format!("it is longer than {MAX_LENGTH} bytes"));
        }
        // Python's IndentationError.
        if matches!(text.first(), Some(b' ' | b'\t' | b'\x0c')) {
            return Err(parser.unexpected());
        }
        parser.advance()?;
        let root = parser.or_test()?;
        match parser.token {
            Token::End => Ok(Self { root }),
            _ => Err(parser.unexpected()),
        }
    }

    /// `float(eval(expr, {}, inputs) or 0.0) >= 0.5`, false where that raises
    /// (`asLib/__init__.py:266-271`).
    pub(super) fn holds(&self, inputs: &Inputs) -> bool {
        self.root
            .value(inputs)
            .is_some_and(|value| value.is_true() && value.float() >= 0.5)
    }
}

#[derive(Clone, Debug)]
enum Node {
    Constant(Value),
    Input(u8),
    Not(Box<Node>),
    Unary(Unary, Box<Node>),
    /// `a * b + c`, from the left: each operator takes what is before it.
    Operators(Box<Node>, Vec<(Binary, Node)>),
    Power(Box<[Node; 2]>),
    And(Vec<Node>),
    Or(Vec<Node>),
    /// `a < b == c`: each neighbours' pair, up to the first that fails.
    Chain(Box<Node>, Vec<(Comparison, Node)>),
    Call(Function, Vec<Node>),
}

#[derive(Clone, Copy, Debug)]
enum Unary {
    Plus,
    Minus,
    Invert,
}

#[derive(Clone, Copy, Debug)]
enum Binary {
    BitOr,
    BitXor,
    BitAnd,
    ShiftLeft,
    ShiftRight,
    Add,
    Subtract,
    Multiply,
    Divide,
    FloorDivide,
    Modulo,
    Power,
}

#[derive(Clone, Copy, Debug)]
enum Comparison {
    Less,
    LessEqual,
    Greater,
    GreaterEqual,
    Equal,
    NotEqual,
}

#[derive(Clone, Copy, Debug)]
enum Function {
    Abs,
    Min,
    Max,
    Round,
}

/// A Python number. An `int` past 64 bits is no value here.
#[derive(Clone, Copy, Debug)]
enum Value {
    Bool(bool),
    Int(i64),
    Float(f64),
}

impl Node {
    /// `None` where Python raises.
    fn value(&self, inputs: &Inputs) -> Option<Value> {
        match self {
            Self::Constant(value) => Some(*value),
            Self::Input(index) => inputs.number(*index).map(Value::Float),
            Self::Not(of) => Some(Value::Bool(!of.value(inputs)?.is_true())),
            Self::Unary(op, of) => op.value(of.value(inputs)?),
            Self::Operators(first, rest) => {
                let first = first.value(inputs)?;
                rest.iter().try_fold(first, |left, (op, right)| {
                    op.value(left, right.value(inputs)?)
                })
            }
            Self::Power(of) => {
                let [base, exponent] = &**of;
                Binary::Power.value(base.value(inputs)?, exponent.value(inputs)?)
            }
            Self::And(of) => first_that(of, inputs, |value| !value.is_true()),
            Self::Or(of) => first_that(of, inputs, Value::is_true),
            Self::Chain(first, rest) => {
                let mut left = first.value(inputs)?;
                for (comparison, right) in rest {
                    let right = right.value(inputs)?;
                    if !comparison.holds(left, right) {
                        return Some(Value::Bool(false));
                    }
                    left = right;
                }
                Some(Value::Bool(true))
            }
            Self::Call(function, arguments) => {
                let mut values = arguments.iter().map(|argument| argument.value(inputs));
                let first = values.next()??;
                match function {
                    Function::Abs => match first {
                        Value::Float(x) => Some(Value::Float(x.abs())),
                        _ => first.int()?.checked_abs().map(Value::Int),
                    },
                    Function::Round => match first {
                        Value::Float(x) => int_of(x.round_ties_even()),
                        _ => first.int().map(Value::Int),
                    },
                    Function::Min => pick(first, values, Comparison::Less),
                    Function::Max => pick(first, values, Comparison::Greater),
                }
            }
        }
    }
}

/// `and` and `or` give the operand that decides, and ask none after it.
fn first_that(of: &[Node], inputs: &Inputs, decides: impl Fn(Value) -> bool) -> Option<Value> {
    let (last, before) = of.split_last()?;
    for operand in before {
        let value = operand.value(inputs)?;
        if decides(value) {
            return Some(value);
        }
    }
    last.value(inputs)
}

/// The first of the values that no other `beats`.
fn pick(
    first: Value,
    rest: impl Iterator<Item = Option<Value>>,
    beats: Comparison,
) -> Option<Value> {
    // Python has every argument before it compares any.
    let rest: Vec<Value> = rest.collect::<Option<_>>()?;
    Some(rest.into_iter().fold(first, |best, value| {
        if beats.holds(value, best) {
            value
        } else {
            best
        }
    }))
}

/// The `int` a whole float is; NaN and the infinities have none.
fn int_of(whole: f64) -> Option<Value> {
    let limit = -(i64::MIN as f64);
    (-limit..limit)
        .contains(&whole)
        .then_some(Value::Int(whole as i64))
}

impl Value {
    fn is_true(self) -> bool {
        match self {
            Self::Bool(b) => b,
            Self::Int(n) => n != 0,
            Self::Float(x) => x != 0.0,
        }
    }

    fn float(self) -> f64 {
        match self {
            Self::Bool(b) => f64::from(u8::from(b)),
            Self::Int(n) => n as f64,
            Self::Float(x) => x,
        }
    }

    /// A bool is one of Python's ints; a float is a TypeError where an int is
    /// asked for.
    fn int(self) -> Option<i64> {
        match self {
            Self::Bool(b) => Some(i64::from(b)),
            Self::Int(n) => Some(n),
            Self::Float(_) => None,
        }
    }
}

impl Unary {
    fn value(self, of: Value) -> Option<Value> {
        match (self, of) {
            (Self::Plus, Value::Float(x)) => Some(Value::Float(x)),
            (Self::Minus, Value::Float(x)) => Some(Value::Float(-x)),
            (Self::Plus, _) => of.int().map(Value::Int),
            (Self::Minus, _) => of.int()?.checked_neg().map(Value::Int),
            (Self::Invert, _) => of.int().map(|n| Value::Int(!n)),
        }
    }
}

impl Comparison {
    fn holds(self, left: Value, right: Value) -> bool {
        // As Python does: the numbers themselves, not an int rounded to a float.
        let order = match (left, right) {
            (Value::Float(l), Value::Float(r)) => l.partial_cmp(&r),
            (Value::Float(l), _) => right
                .int()
                .and_then(|r| int_to_float(r, l))
                .map(Ordering::reverse),
            (_, Value::Float(r)) => left.int().and_then(|l| int_to_float(l, r)),
            _ => left.int().partial_cmp(&right.int()),
        };
        match self {
            Self::Less => order == Some(Ordering::Less),
            Self::LessEqual => matches!(order, Some(Ordering::Less | Ordering::Equal)),
            Self::Greater => order == Some(Ordering::Greater),
            Self::GreaterEqual => matches!(order, Some(Ordering::Greater | Ordering::Equal)),
            Self::Equal => order == Some(Ordering::Equal),
            Self::NotEqual => order != Some(Ordering::Equal),
        }
    }
}

fn int_to_float(n: i64, x: f64) -> Option<Ordering> {
    if x.is_nan() {
        return None;
    }
    let Some(Value::Int(whole)) = int_of(x.trunc()) else {
        return Some(if x > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        });
    };
    let past = 0.0_f64.partial_cmp(&x.fract())?;
    Some(n.cmp(&whole).then(past))
}

impl Binary {
    fn value(self, left: Value, right: Value) -> Option<Value> {
        if let (Some(l), Some(r)) = (left.int(), right.int()) {
            return self.of_ints(left, right, l, r);
        }
        let (l, r) = (left.float(), right.float());
        let value = match self {
            Self::Add => l + r,
            Self::Subtract => l - r,
            Self::Multiply => l * r,
            // ZeroDivisionError.
            Self::Divide | Self::FloorDivide | Self::Modulo if r == 0.0 => return None,
            Self::Divide => l / r,
            Self::FloorDivide => floor_divide(l, r).0,
            Self::Modulo => floor_divide(l, r).1,
            Self::Power => return power(l, r).map(Value::Float),
            // TypeError.
            Self::BitOr | Self::BitXor | Self::BitAnd | Self::ShiftLeft | Self::ShiftRight => {
                return None;
            }
        };
        Some(Value::Float(value))
    }

    fn of_ints(self, left: Value, right: Value, l: i64, r: i64) -> Option<Value> {
        if let (Value::Bool(l), Value::Bool(r)) = (left, right) {
            match self {
                Self::BitOr => return Some(Value::Bool(l | r)),
                Self::BitXor => return Some(Value::Bool(l ^ r)),
                Self::BitAnd => return Some(Value::Bool(l & r)),
                _ => {}
            }
        }
        let value = match self {
            Self::BitOr => l | r,
            Self::BitXor => l ^ r,
            Self::BitAnd => l & r,
            Self::ShiftLeft => {
                let shifted = l.checked_shl(u32::try_from(r).ok()?)?;
                if shifted >> r != l {
                    return None;
                }
                shifted
            }
            Self::ShiftRight => l >> u64::try_from(r).ok()?.min(63),
            Self::Add => l.checked_add(r)?,
            Self::Subtract => l.checked_sub(r)?,
            Self::Multiply => l.checked_mul(r)?,
            Self::Divide => {
                // One rounding, as Python's, where both are floats exactly.
                let exact = l.unsigned_abs() <= EXACT && r.unsigned_abs() <= EXACT;
                return (exact && r != 0).then_some(Value::Float(l as f64 / r as f64));
            }
            Self::FloorDivide => {
                let quotient = l.checked_div(r)?;
                let down = l % r != 0 && (l < 0) != (r < 0);
                quotient - i64::from(down)
            }
            Self::Modulo => {
                let rest = l.checked_rem(r)?;
                if rest != 0 && (rest < 0) != (r < 0) {
                    rest + r
                } else {
                    rest
                }
            }
            Self::Power if r < 0 => return power(l as f64, r as f64).map(Value::Float),
            Self::Power => l.checked_pow(u32::try_from(r).ok()?)?,
        };
        Some(Value::Int(value))
    }
}

/// `(l // r, l % r)` of floats, `r` not zero: CPython's `_float_div_mod`.
fn floor_divide(l: f64, r: f64) -> (f64, f64) {
    let mut rest = l % r;
    let mut quotient = (l - rest) / r;
    if rest == 0.0 {
        rest = 0.0_f64.copysign(r);
    } else if (r < 0.0) != (rest < 0.0) {
        rest += r;
        quotient -= 1.0;
    }
    if quotient == 0.0 {
        return (0.0_f64.copysign(l / r), rest);
    }
    let floor = quotient.floor();
    let nearest = if quotient - floor > 0.5 {
        floor + 1.0
    } else {
        floor
    };
    (nearest, rest)
}

/// `l ** r` of floats. CPython raises for a zero to a negative power and for
/// what is past a float, and gives a complex for a negative number to a broken
/// power, which `float` does not take.
fn power(l: f64, r: f64) -> Option<f64> {
    let finite = l.is_finite() && r.is_finite();
    let value = l.powf(r);
    let raises =
        finite && ((l == 0.0 && r < 0.0) || (l < 0.0 && r.fract() != 0.0) || value.is_infinite());
    (!raises).then_some(value)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Symbol {
    Open,
    Close,
    Comma,
    Invert,
    BitOr,
    BitXor,
    BitAnd,
    ShiftLeft,
    ShiftRight,
    Plus,
    Minus,
    Times,
    Divide,
    FloorDivide,
    Modulo,
    Power,
    Less,
    LessEqual,
    Greater,
    GreaterEqual,
    Equal,
    NotEqual,
    And,
    Or,
    Not,
}

/// The longer of two that begin alike first.
const SYMBOLS: [(&[u8], Symbol); 22] = [
    (b"**", Symbol::Power),
    (b"//", Symbol::FloorDivide),
    (b"<<", Symbol::ShiftLeft),
    (b">>", Symbol::ShiftRight),
    (b"<=", Symbol::LessEqual),
    (b">=", Symbol::GreaterEqual),
    (b"==", Symbol::Equal),
    (b"!=", Symbol::NotEqual),
    (b"(", Symbol::Open),
    (b")", Symbol::Close),
    (b",", Symbol::Comma),
    (b"~", Symbol::Invert),
    (b"|", Symbol::BitOr),
    (b"^", Symbol::BitXor),
    (b"&", Symbol::BitAnd),
    (b"+", Symbol::Plus),
    (b"-", Symbol::Minus),
    (b"*", Symbol::Times),
    (b"/", Symbol::Divide),
    (b"%", Symbol::Modulo),
    (b"<", Symbol::Less),
    (b">", Symbol::Greater),
];

#[derive(Clone, Copy, Debug)]
enum Token {
    End,
    Symbol(Symbol),
    Number(Value),
    Input(u8),
    Constant(bool),
    Function(Function),
}

/// Python's grammar for the operators here, one token ahead.
struct Parser<'a> {
    text: &'a [u8],
    /// Behind `token`.
    pos: usize,
    token: Token,
    /// Where `token` begins.
    at: usize,
    depth: usize,
}

type Parsed = Result<Node, String>;

impl<'a> Parser<'a> {
    fn unexpected(&self) -> String {
        if self.at == self.text.len() {
            return "it ends too early".into();
        }
        let rest = String::from_utf8_lossy(&self.text[self.at..]);
        format!("'{rest}' is not understood")
    }

    fn advance(&mut self) -> Result<(), String> {
        while matches!(self.text.get(self.pos), Some(b' ' | b'\t' | b'\x0c')) {
            self.pos += 1;
        }
        self.at = self.pos;
        let rest = &self.text[self.pos..];
        let number = |c: &u8| c.is_ascii_digit();
        let Some(first) = rest.first() else {
            self.token = Token::End;
            return Ok(());
        };
        if number(first) || (*first == b'.' && rest.get(1).is_some_and(number)) {
            self.token = self.number().ok_or_else(|| self.unexpected())?;
            return Ok(());
        }
        let word = self.word();
        self.token = if word.is_empty() {
            let symbol = SYMBOLS.iter().find(|(text, _)| rest.starts_with(text));
            let (text, symbol) = symbol.ok_or_else(|| self.unexpected())?;
            self.pos += text.len();
            Token::Symbol(*symbol)
        } else {
            self.pos += word.len();
            match word {
                b"and" => Token::Symbol(Symbol::And),
                b"or" => Token::Symbol(Symbol::Or),
                b"not" => Token::Symbol(Symbol::Not),
                b"True" => Token::Constant(true),
                b"False" => Token::Constant(false),
                b"abs" => Token::Function(Function::Abs),
                b"min" => Token::Function(Function::Min),
                b"max" => Token::Function(Function::Max),
                b"round" => Token::Function(Function::Round),
                [letter @ b'A'..=b'Z'] if usize::from(letter - b'A') < CALC_NARGS => {
                    Token::Input(letter - b'A')
                }
                _ => return Err(self.unexpected()),
            }
        };
        Ok(())
    }

    /// What is at `pos` of a name: all that Python would take for one.
    fn word(&self) -> &'a [u8] {
        let rest = &self.text[self.pos..];
        let of_a_name = |c: &u8| c.is_ascii_alphanumeric() || *c == b'_' || !c.is_ascii();
        &rest[..rest
            .iter()
            .position(|c| !of_a_name(c))
            .unwrap_or(rest.len())]
    }

    /// `D(_?D)*`, whose underscores go.
    fn digits(&mut self, is_digit: fn(&u8) -> bool, into: &mut String) {
        while let Some(rest) = self.text.get(self.pos..) {
            let skipped = usize::from(rest.first() == Some(&b'_') && !into.is_empty());
            match rest.get(skipped) {
                Some(digit) if is_digit(digit) => into.push(char::from(*digit)),
                _ => return,
            }
            self.pos += skipped + 1;
        }
    }

    fn number(&mut self) -> Option<Token> {
        let decimal: fn(&u8) -> bool = u8::is_ascii_digit;
        let rest = &self.text[self.pos..];
        let radix: Option<(u32, fn(&u8) -> bool)> = match rest {
            [b'0', b'x' | b'X', ..] => Some((16, u8::is_ascii_hexdigit)),
            [b'0', b'o' | b'O', ..] => Some((8, |c| matches!(c, b'0'..=b'7'))),
            [b'0', b'b' | b'B', ..] => Some((2, |c| matches!(c, b'0' | b'1'))),
            _ => None,
        };
        let value = if let Some((radix, is_digit)) = radix {
            // The `0` of the prefix lets an underscore follow it.
            let mut text = String::from("0");
            self.pos += 2;
            self.digits(is_digit, &mut text);
            if text.len() == 1 {
                return None;
            }
            Value::Int(i64::from_str_radix(&text, radix).ok()?)
        } else {
            let mut text = String::new();
            self.digits(decimal, &mut text);
            let mut whole = true;
            if self.text.get(self.pos) == Some(&b'.') {
                whole = false;
                self.pos += 1;
                let mut fraction = String::new();
                self.digits(decimal, &mut fraction);
                text = format!("{text}.{fraction}");
            }
            if matches!(self.text.get(self.pos), Some(b'e' | b'E')) {
                whole = false;
                self.pos += 1;
                let sign = match self.text.get(self.pos) {
                    Some(b'-') => "-",
                    Some(b'+') => "+",
                    _ => "",
                };
                self.pos += sign.len();
                let mut exponent = String::new();
                self.digits(decimal, &mut exponent);
                text = format!("{text}e{sign}{exponent}");
            }
            if whole {
                let value: i64 = text.parse().ok()?;
                // `012` is no number, `00` is.
                if text.starts_with('0') && value != 0 {
                    return None;
                }
                Value::Int(value)
            } else {
                Value::Float(text.parse().ok()?)
            }
        };
        // `1and 2` is `1 and 2`.
        matches!(self.word(), b"" | b"and" | b"or").then_some(Token::Number(value))
    }

    fn eat(&mut self, symbol: Symbol) -> Result<bool, String> {
        let found = matches!(self.token, Token::Symbol(s) if s == symbol);
        if found {
            self.advance()?;
        }
        Ok(found)
    }

    /// `parse` one level further in.
    fn deeper(&mut self, parse: impl FnOnce(&mut Self) -> Parsed) -> Parsed {
        if self.depth == MAX_DEPTH {
            return Err(format!("it nests deeper than {MAX_DEPTH}"));
        }
        self.depth += 1;
        let parsed = parse(self);
        self.depth -= 1;
        parsed
    }

    fn or_test(&mut self) -> Parsed {
        let first = self.and_test()?;
        let mut of = vec![first];
        while self.eat(Symbol::Or)? {
            of.push(self.and_test()?);
        }
        Ok(alone(of, Node::Or))
    }

    fn and_test(&mut self) -> Parsed {
        let first = self.not_test()?;
        let mut of = vec![first];
        while self.eat(Symbol::And)? {
            of.push(self.not_test()?);
        }
        Ok(alone(of, Node::And))
    }

    fn not_test(&mut self) -> Parsed {
        if self.eat(Symbol::Not)? {
            let of = self.deeper(Self::not_test)?;
            return Ok(Node::Not(Box::new(of)));
        }
        let first = self.operators(0)?;
        let mut rest = Vec::new();
        while let Some(comparison) = self.comparison() {
            self.advance()?;
            rest.push((comparison, self.operators(0)?));
        }
        Ok(if rest.is_empty() {
            first
        } else {
            Node::Chain(Box::new(first), rest)
        })
    }

    fn comparison(&self) -> Option<Comparison> {
        let Token::Symbol(symbol) = self.token else {
            return None;
        };
        Some(match symbol {
            Symbol::Less => Comparison::Less,
            Symbol::LessEqual => Comparison::LessEqual,
            Symbol::Greater => Comparison::Greater,
            Symbol::GreaterEqual => Comparison::GreaterEqual,
            Symbol::Equal => Comparison::Equal,
            Symbol::NotEqual => Comparison::NotEqual,
            _ => return None,
        })
    }

    /// The operator ahead that groups from the left, and how tightly it binds.
    fn operator(&self) -> Option<(Binary, u8)> {
        let Token::Symbol(symbol) = self.token else {
            return None;
        };
        Some(match symbol {
            Symbol::BitOr => (Binary::BitOr, 0),
            Symbol::BitXor => (Binary::BitXor, 1),
            Symbol::BitAnd => (Binary::BitAnd, 2),
            Symbol::ShiftLeft => (Binary::ShiftLeft, 3),
            Symbol::ShiftRight => (Binary::ShiftRight, 3),
            Symbol::Plus => (Binary::Add, 4),
            Symbol::Minus => (Binary::Subtract, 4),
            Symbol::Times => (Binary::Multiply, 5),
            Symbol::Divide => (Binary::Divide, 5),
            Symbol::FloorDivide => (Binary::FloorDivide, 5),
            Symbol::Modulo => (Binary::Modulo, 5),
            _ => return None,
        })
    }

    /// Operators that bind at least as tightly as `least`.
    fn operators(&mut self, least: u8) -> Parsed {
        let first = self.factor()?;
        let mut rest = Vec::new();
        while let Some((binary, binds)) = self.operator().filter(|(_, binds)| *binds >= least) {
            self.advance()?;
            rest.push((binary, self.deeper(|parser| parser.operators(binds + 1))?));
        }
        Ok(if rest.is_empty() {
            first
        } else {
            Node::Operators(Box::new(first), rest)
        })
    }

    fn factor(&mut self) -> Parsed {
        for (symbol, unary) in [
            (Symbol::Plus, Unary::Plus),
            (Symbol::Minus, Unary::Minus),
            (Symbol::Invert, Unary::Invert),
        ] {
            if self.eat(symbol)? {
                let of = self.deeper(Self::factor)?;
                return Ok(Node::Unary(unary, Box::new(of)));
            }
        }
        let base = self.atom()?;
        if !self.eat(Symbol::Power)? {
            return Ok(base);
        }
        let exponent = self.deeper(Self::factor)?;
        Ok(Node::Power(Box::new([base, exponent])))
    }

    fn atom(&mut self) -> Parsed {
        let node = match self.token {
            Token::Number(value) => Node::Constant(value),
            Token::Constant(value) => Node::Constant(Value::Bool(value)),
            Token::Input(index) => Node::Input(index),
            Token::Symbol(Symbol::Open) => {
                self.advance()?;
                let inner = self.deeper(Self::or_test)?;
                return self.closed(inner);
            }
            Token::Function(function) => {
                let named = self.unexpected();
                self.advance()?;
                if !self.eat(Symbol::Open)? {
                    return Err(named);
                }
                let mut arguments = Vec::new();
                while !matches!(self.token, Token::Symbol(Symbol::Close)) {
                    arguments.push(self.deeper(Self::or_test)?);
                    if !self.eat(Symbol::Comma)? {
                        break;
                    }
                }
                let taken = match function {
                    Function::Abs | Function::Round => arguments.len() == 1,
                    Function::Min | Function::Max => arguments.len() > 1,
                };
                if !taken {
                    return Err(named);
                }
                return self.closed(Node::Call(function, arguments));
            }
            _ => return Err(self.unexpected()),
        };
        self.advance()?;
        Ok(node)
    }

    fn closed(&mut self, node: Node) -> Parsed {
        if self.eat(Symbol::Close)? {
            Ok(node)
        } else {
            Err(self.unexpected())
        }
    }
}

fn alone(mut of: Vec<Node>, several: fn(Vec<Node>) -> Node) -> Node {
    match of.len() {
        1 => of.remove(0),
        _ => several(of),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn number(text: &str, a: f64, b: f64) -> Option<Value> {
        let mut numbers = [None; CALC_NARGS];
        (numbers[0], numbers[1]) = (Some(a), Some(b));
        let inputs = Inputs {
            declared: 0b11,
            numbers: &numbers,
        };
        Expr::parse(text.as_bytes()).unwrap().root.value(&inputs)
    }

    /// Each with what Python 3.12's `eval` gives for it with A = 2.5, B = -3.0.
    #[test]
    fn an_expression_has_pythons_value() {
        for (text, python) in [
            ("A", 2.5),
            ("C", 0.0),
            ("1_0", 10.0),
            ("00", 0.0),
            ("0x1F + 0B11 + 0o17", 49.0),
            ("1. + .5 + 1.e2 + 012.5 + 1E-1", 114.1),
            ("True + True", 2.0),
            ("A + B * 2", -3.5),
            ("(A + B) * 2", -1.0),
            ("A - B - 1", 4.5),
            ("7 / 2", 3.5),
            ("5 // -2", -3.0),
            ("5 % -2", -1.0),
            ("5.5 // -2", -3.0),
            ("B % 2", 1.0),
            ("-2 ** 2", -4.0),
            ("2 ** -1", 0.5),
            ("2 ** 3 ** 2", 512.0),
            ("2 ** -B", 8.0),
            ("- -1", 1.0),
            ("~(A > 1)", -2.0),
            ("6 & 3 | 8 ^ 1", 11.0),
            ("1 | 2 == 3", 1.0),
            ("1 << 2 + 1", 8.0),
            ("-1 >> 100", -1.0),
            ("1 < 2 < 3 == 3", 1.0),
            ("3 > 2 > 1", 1.0),
            ("1 < A < 2", 0.0),
            ("1 < A != B < 0", 1.0),
            ("not A == B", 1.0),
            ("not 0 and 5", 5.0),
            ("0 or A", 2.5),
            ("A and B", -3.0),
            ("A or 1 / 0", 2.5),
            ("0 and 1 / 0", 0.0),
            ("1 or 0 and 0", 1.0),
            ("2 < 1 < 1 / 0", 0.0),
            ("1and 2", 2.0),
            ("abs(B)", 3.0),
            ("min(A, B, 1)", -3.0),
            ("max(A, B, 1,)", 2.5),
            ("round(2.5) + round(A + 1)", 6.0),
            ("9007199254740993 == 9007199254740992.0", 0.0),
            ("9007199254740993 > 9007199254740992.0", 1.0),
            ("1e999", f64::INFINITY),
            ("1e308 * 10", f64::INFINITY),
        ] {
            let ours = number(text, 2.5, -3.0).map(Value::float);
            assert_eq!(ours, Some(python), "{text}");
        }
    }

    /// Python raises for these, or has an int longer than ours.
    #[test]
    fn an_expression_has_no_value_where_python_raises() {
        for text in [
            "1 / 0",
            "A // 0",
            "A % C",
            "C ** -1",
            "(-8) ** .5",
            "10. ** 400",
            "~A",
            "A & 1",
            "1 << A",
            "1 << -1",
            "1 >> -1",
            "round(1e999)",
            "0 or 1 / 0",
            "max(1, 1 / 0)",
            "9223372036854775807 + 1",
            "1 << 63",
            "2 ** 63",
        ] {
            assert!(number(text, 2.5, -3.0).is_none(), "{text}");
        }
    }

    #[test]
    fn half_is_enough() {
        for (a, holds) in [
            (0.0, false),
            (0.499_999, false),
            (0.5, true),
            (2.0, true),
            (-2.0, false),
            (f64::NAN, false),
            (f64::INFINITY, true),
        ] {
            let numbers = [Some(a); CALC_NARGS];
            let inputs = Inputs {
                declared: 1,
                numbers: &numbers,
            };
            let expr = Expr::parse(b"A").unwrap();
            assert_eq!(expr.holds(&inputs), holds, "{a}");
        }
    }

    #[test]
    fn what_is_no_expression_here_is_refused() {
        for text in [
            "",
            " A",
            "\tA",
            "\n A",
            "A B",
            "A =",
            "A = 1",
            "A && B",
            "!A",
            "A <> B",
            "A == not B",
            "012",
            "0_1",
            "1__0",
            "1e",
            "0xg",
            "1.5.2",
            "9223372036854775808",
            "(A",
            "A)",
            "()",
            "a",
            "V",
            "AB",
            "A.real",
            "A if B else 1",
            "A in B",
            "A is B",
            "None",
            "'1'",
            "[A]",
            "A, B",
            "A # B",
            "A\n",
            "abs",
            "abs()",
            "abs(A, B)",
            "min(A)",
            "round(A, 1)",
            "int(A)",
            "\u{e9}",
        ] {
            assert!(Expr::parse(text.as_bytes()).is_err(), "{text:?}");
        }
    }

    /// However long or deep a file's expression is, reading it, asking it and
    /// dropping it fit a small thread's stack.
    #[test]
    fn no_expression_overflows_a_stack() {
        let run = || {
            for (between, sum) in [("+", 2048.0), (" and ", 1.0), ("==", 1.0), (" or ", 1.0)] {
                let longest = (MAX_LENGTH + between.len()) / (1 + between.len());
                let ones = |n: usize| vec!["1"; n].join(between);
                let value = number(&ones(longest), 0.0, 0.0).unwrap().float();
                assert_eq!(value, sum, "{between}");
                assert!(Expr::parse(ones(longest + 1).as_bytes()).is_err());
                assert!(Expr::parse(ones(200_000).as_bytes()).is_err());
            }
            let nested = |open: &str, close: &str, n: usize| {
                Expr::parse(format!("{}1{}", open.repeat(n), close.repeat(n)).as_bytes())
            };
            for (open, close) in [
                ("(", ")"),
                ("abs(", ")"),
                ("-", ""),
                ("not ", ""),
                ("2**", ""),
                ("1|1^1&1<<1+1*(", ")"),
            ] {
                assert!(nested(open, close, 8).is_ok(), "{open}");
                assert!(nested(open, close, 200).is_err(), "{open}");
                assert!(nested(open, close, 200_000).is_err(), "{open}");
            }
        };
        let small = std::thread::Builder::new().stack_size(512 << 10);
        small.spawn(run).unwrap().join().unwrap();
    }
}
