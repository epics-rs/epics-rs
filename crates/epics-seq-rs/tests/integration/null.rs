//! Which `NULL` a program's generated code takes.

use epics_seq_rs::Null;

/// A companion and the modules of its generated code, whose `NULL`s are
/// `Of`s.
macro_rules! companion {
    ($name:ident, $($item:item)*) => {
        mod $name {
            $($item)*

            pub mod seqg {
                use super::*;

                pub fn null() -> Of {
                    epics_seq_rs::seqg_null!()
                }

                pub mod state_set {
                    use super::*;

                    pub fn null() -> Of {
                        epics_seq_rs::seqg_null!()
                    }
                }
            }
        }
    };
}

mod shared {
    pub const NULL: i32 = 7;
}

companion! { without, type Of = epics_seq_rs::Null; }
companion! { with, type Of = i32; const NULL: i32 = 7; }
companion! { imported, type Of = i32; use super::shared::NULL; }
companion! { by_a_glob, type Of = i32; use super::shared::*; }

#[test]
fn a_companion_s_own_comes_first() {
    assert_eq!(without::seqg::null(), Null::NULL);
    assert_eq!(without::seqg::state_set::null(), Null::NULL);
    for own in [
        with::seqg::null(),
        with::seqg::state_set::null(),
        imported::seqg::null(),
        imported::seqg::state_set::null(),
        by_a_glob::seqg::null(),
        by_a_glob::seqg::state_set::null(),
    ] {
        assert_eq!(own, 7);
    }
}
