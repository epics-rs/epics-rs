//! The rules p4p's words make, decided as p4p's `Engine.create` does
//! (`asLib/__init__.py:253-273`): each on its own, whatever C's rules grant.

use super::{AccessSecurityConfig, CredentialClause, Rights, push_all, shown_rule};
use crate::calc::CALC_NARGS;
use crate::types::PvString;

mod calc;

/// What p4p's CALCs have for `INPA` to `INPU`, as its `_var_update` keeps
/// them (`asLib/__init__.py:182-196`): the last value whatever its alarm, and
/// 0 while the input is not connected, for a value that is no number, and for
/// a letter without an INP. None where p4p's number cannot be told.
pub(super) struct Inputs<'a> {
    /// The letters with an INP.
    pub(super) declared: u32,
    /// What was delivered for them; none is an input nobody reads.
    pub(super) numbers: &'a [Option<f64>; CALC_NARGS],
}

impl Inputs<'_> {
    fn number(&self, index: u8) -> Option<f64> {
        if self.declared & 1 << index == 0 {
            return Some(0.0);
        }
        // `val or 0.0`: a negative zero goes too.
        self.numbers[usize::from(index)].map(|x| if x == 0.0 { 0.0 } else { x })
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) enum Word {
    Put,
    Rpc,
    Uncached,
}

impl Word {
    pub(super) fn of(word: &[u8]) -> Option<Self> {
        match word {
            b"PUT" => Some(Self::Put),
            b"RPC" => Some(Self::Rpc),
            b"UNCACHED" => Some(Self::Uncached),
            _ => None,
        }
    }

    fn text(self) -> &'static str {
        match self {
            Self::Put => "PUT",
            Self::Rpc => "RPC",
            Self::Uncached => "UNCACHED",
        }
    }

    /// Who may PUT or RPC may also read.
    pub(super) fn rights(self) -> Rights {
        match self {
            Self::Put => Rights::READ.and(Rights::PUT),
            Self::Rpc => Rights::READ.and(Rights::RPC),
            Self::Uncached => Rights::UNCACHED,
        }
    }
}

/// Who asks, and for a field of which ASL.
pub(super) struct Asker<'a> {
    pub(super) host: &'a [u8],
    pub(super) user: &'a [u8],
    pub(super) roles: &'a [PvString],
    pub(super) asl: u8,
    pub(super) method: &'a str,
    pub(super) authority: &'a str,
}

#[derive(Clone, Debug)]
pub(super) struct Rule {
    pub(super) level: i32,
    pub(super) word: Word,
    pub(super) trap: bool,
    /// One per clause, as the file has them: each must hold, so
    /// `UAG(A) UAG(B)` asks for a user in both, `UAG(A,B)` for one in either.
    pub(super) conditions: Vec<Condition>,
}

#[derive(Clone, Debug)]
pub(super) enum Condition {
    Uag(Vec<Vec<u8>>),
    Hag(Vec<Vec<u8>>),
    /// METHOD and AUTHORITY are this port's; p4p takes no file that has them.
    Method(CredentialClause),
    Authority(CredentialClause),
    Calc(Calc),
    /// A clause that cannot be asked, which holds for nobody.
    Never,
}

#[derive(Clone, Debug)]
pub(super) struct Calc {
    text: Vec<u8>,
    expr: calc::Expr,
}

impl Calc {
    /// `Err` says why the rule grants nothing.
    pub(super) fn parse(text: Vec<u8>) -> Result<Self, String> {
        match calc::Expr::parse(&text) {
            Ok(expr) => Ok(Self { text, expr }),
            Err(why) => {
                let text = String::from_utf8_lossy(&text);
                Err(format!("{why} in CALC expression '{text}'"))
            }
        }
    }
}

impl Rule {
    pub(super) fn new(level: i32, word: Word) -> Self {
        Self {
            level,
            word,
            trap: false,
            conditions: Vec::new(),
        }
    }

    /// Whether the rule holds for nobody, whoever its groups name.
    pub(super) fn is_dead(&self) -> bool {
        self.conditions
            .iter()
            .any(|condition| matches!(condition, Condition::Never))
    }

    pub(super) fn holds(
        &self,
        config: &AccessSecurityConfig,
        inputs: &Inputs,
        asker: &Asker,
    ) -> bool {
        i32::from(asker.asl) <= self.level
            && self.conditions.iter().all(|condition| match condition {
                Condition::Uag(groups) => config.any_has_user(groups, asker.user, asker.roles),
                Condition::Hag(groups) => config.any_has_host(groups, asker.host),
                Condition::Method(methods) => methods.holds(asker.method),
                Condition::Authority(authorities) => authorities.holds(asker.authority),
                Condition::Calc(calc) => calc.expr.holds(inputs),
                Condition::Never => false,
            })
    }

    /// Whether every CALC of the rule holds, its part that `inputs` decide.
    pub(super) fn calcs_hold(&self, inputs: &Inputs) -> bool {
        self.conditions.iter().all(|condition| match condition {
            Condition::Calc(calc) => calc.expr.holds(inputs),
            _ => true,
        })
    }

    /// `RULE(…)` in the form `asDumpRulesFP` gives C's.
    pub(super) fn dump(&self, inputs: &Inputs, out: &mut Vec<u8>) {
        let trap = if self.trap {
            "TRAPWRITE"
        } else {
            "NOTRAPWRITE"
        };
        let head = format!("\tRULE({},{},{trap})", self.level, self.word.text());
        out.extend_from_slice(head.as_bytes());
        if self.conditions.is_empty() {
            out.push(b'\n');
            return;
        }
        out.extend_from_slice(b" {\n");
        for condition in &self.conditions {
            let (keyword, names): (&[u8], &[Vec<u8>]) = match condition {
                Condition::Uag(names) => (b"UAG", names),
                Condition::Hag(names) => (b"HAG", names),
                Condition::Method(clause) => (b"METHOD", clause.names()),
                Condition::Authority(clause) => (b"AUTHORITY", clause.names()),
                Condition::Calc(calc) => {
                    let result: &[u8] = if calc.expr.holds(inputs) {
                        b"TRUE"
                    } else {
                        b"FALSE"
                    };
                    push_all(
                        out,
                        &[b"\t\tCALC(\"", &calc.text, b"\") result=", result, b"\n"],
                    );
                    continue;
                }
                Condition::Never => continue,
            };
            push_all(out, &[b"\t\t", keyword, b"(", &names.join(&b','), b")\n"]);
        }
        out.extend_from_slice(b"\t}\n");
    }

    /// `ASG(…) RULE(…)`, for a line about this rule of `asg`.
    pub(super) fn shown(&self, asg: &[u8]) -> String {
        shown_rule(asg, self.level, self.word.text())
    }
}
