//! C `dbNotifyAdd` skips the record the put-callback was issued against
//! (`dbNotify.c:494`), so a chain that comes back to it is over for the
//! client, though the records go on processing each other.

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// The loop only closes through asynchronous records: a synchronous one meets
/// its own PACT.
const DB: &str = r#"
record(calcout, "L1") { field(CALC,"A") field(ODLY,"0.05") field(FLNK,"L2") }
record(calcout, "L2") { field(CALC,"A") field(ODLY,"0.05") field(FLNK,"L1") }
"#;

/// softIoc 7.0.10 answers `caput -c L1.A 1` after the two delays.
#[epics_macros_rs::epics_test]
async fn a_put_callback_into_a_loop_of_asynchronous_records_is_answered() {
    let db = IocBuilder::new()
        .db_string(DB, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let put = db
        .put_record_field_notify("L1", "A", EpicsValue::Double(1.0))
        .await
        .expect("L1 takes the put");
    let put = put.into_handle().expect("L1 waits out its ODLY");
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, put)
        .await
        .expect("the chain is over once it comes back to L1")
        .expect("answered, not dropped");
}
