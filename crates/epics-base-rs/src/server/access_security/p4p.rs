//! The rules p4p's words make, decided as p4p's `Engine.create` does
//! (`asLib/__init__.py:253-273`): each on its own, whatever C's rules grant.

use super::{AccessSecurityConfig, AsgState, Rights, calc_result_is_true, push_all};
use crate::calc::CompiledExpr;
use crate::types::PvString;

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
    Method(Vec<Vec<u8>>),
    Authority(Vec<Vec<u8>>),
    Calc(Calc),
    /// A clause that cannot be asked, which holds for nobody.
    Never,
}

#[derive(Clone, Debug)]
pub(super) struct Calc {
    pub(super) text: Vec<u8>,
    pub(super) compiled: CompiledExpr,
    pub(super) used: u32,
}

impl Calc {
    /// `bad`: the inputs without a good value.
    fn holds(&self, state: &AsgState, bad: u32) -> bool {
        bad & self.used == 0
            && crate::calc::eval(&self.compiled, &mut state.values.clone())
                .is_ok_and(calc_result_is_true)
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
        state: &AsgState,
        bad: u32,
        asker: &Asker,
    ) -> bool {
        let named = |names: &[Vec<u8>], name: &str| {
            names
                .iter()
                .any(|n| n.eq_ignore_ascii_case(name.as_bytes()))
        };
        i32::from(asker.asl) <= self.level
            && self.conditions.iter().all(|condition| match condition {
                Condition::Uag(groups) => config.any_has_user(groups, asker.user, asker.roles),
                Condition::Hag(groups) => config.any_has_host(groups, asker.host),
                Condition::Method(methods) => named(methods, asker.method),
                Condition::Authority(authorities) => named(authorities, asker.authority),
                Condition::Calc(calc) => calc.holds(state, bad),
                Condition::Never => false,
            })
    }

    /// `RULE(…)` in the form `asDumpRulesFP` gives C's.
    pub(super) fn dump(&self, state: &AsgState, bad: u32, out: &mut Vec<u8>) {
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
            let (keyword, names): (&[u8], _) = match condition {
                Condition::Uag(names) => (b"UAG", names),
                Condition::Hag(names) => (b"HAG", names),
                Condition::Method(names) => (b"METHOD", names),
                Condition::Authority(names) => (b"AUTHORITY", names),
                Condition::Calc(calc) => {
                    let result: &[u8] = if calc.holds(state, bad) {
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
        format!(
            "ASG({}) RULE({},{})",
            String::from_utf8_lossy(asg),
            self.level,
            self.word.text()
        )
    }
}
