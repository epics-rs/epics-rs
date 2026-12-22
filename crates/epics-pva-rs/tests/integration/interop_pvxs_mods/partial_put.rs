//! A pvxs client's put that sends no `value`: the record keeps its own, and
//! processes when the put's options say so.

// RTEMS-EXEC-MODEL-ALLOW(1): not run by the default nextest profile - this file is a module of `interop_pvxs` in the `integration` binary, whose tests `.config/nextest.toml`'s default-filter excludes.

use std::process::Command;

use crate::a_put_writes_only_what_was_sent::{CASES, OPTIONS, has_processed, held, records};
use crate::a_pv_s_end_ends_its_channels::Driver;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxs_put_without_a_value_writes_none() {
    super::interop_helpers::require_cxx();
    let helper = super::interop_helpers::cpp_helper("partial_put");
    for &(process, block, processes) in OPTIONS {
        let db = records().await;
        let server = Driver::Blocking.serve(&db);
        let before: Vec<_> = CASES.iter().map(|(_, r, _)| held(&db, r)).collect();
        let mut put = Command::new(&helper);
        put.arg(server.addr.to_string())
            .args([process.unwrap_or("-"), &block.to_string()])
            .args(
                CASES
                    .iter()
                    .flat_map(|(channel, _, sent)| [*channel, *sent]),
            );
        let out = tokio::task::block_in_place(|| put.output()).expect("partial_put");
        let options = format!("process {process:?}, block {block}");
        let err = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "{options}: {err}");
        for ((channel, record, sent), before) in CASES.iter().zip(before) {
            let case = format!("{channel} sent {sent}, {options}");
            assert_eq!(held(&db, record), before, "{case}");
            assert_eq!(has_processed(&db, record), processes, "{case}");
        }
    }
}
