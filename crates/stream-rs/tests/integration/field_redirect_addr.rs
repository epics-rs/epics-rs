//! StreamEpics.cc `getFieldAddress`: a `%(record.FIELD)`, `%(FIELD)` of the
//! record itself, or `%(record)` (its VAL) format compiles, so the record
//! initializes and its protocol runs.

use crate::redirect;

use redirect::{ioc, process};

#[test]
fn field_formats_compile_and_their_protocols_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(ao, "src") { field(VAL, "7") }
record(ao, "a") { field(DTYP, "stream") field(OUT, "@redirect.proto dotted R") }
record(ao, "b") { field(DTYP, "stream") field(OUT, "@redirect.proto own R") field(PREC, "3") }
record(ao, "c") { field(DTYP, "stream") field(OUT, "@redirect.proto bare R") }
"#)
        .await;
        for r in ["a", "b", "c"] {
            assert_eq!(process(&db, r).await.len(), 1, "{r} wrote nothing");
        }
    });
}

/// `formatValue`'s `dbGet` of a dbCommon field of the record itself reads
/// it through `prec`, as C's does.
#[test]
fn a_format_of_its_own_dbcommon_field_prints_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(ao, "d") { field(DTYP, "stream") field(OUT, "@redirect.proto own_desc R") field(DESC, "beam") }
"#)
        .await;
        assert_eq!(process(&db, "d").await, ["beam"]);
    });
}
