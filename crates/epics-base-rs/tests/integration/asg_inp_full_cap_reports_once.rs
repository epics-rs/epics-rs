//! An ASG `INP*` link whose record has a full subscriber cap is reported with
//! asCa.c:79's `exceptionCallback` line, once: C's `ca_add_event` is issued
//! once per input, so its `ECA_ALLOCMEM` exception arrives once, while the
//! port retries the attach on every rebuild.

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::access_security::{notify_asg_field_changed, parse_acf, serve_acf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::DbFieldType;

#[epics_macros_rs::epics_test]
async fn a_full_cap_on_an_asg_input_prints_ascas_exception_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = Arc::new(PvDatabase::new());
    db.add_record("CAPR", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();
    let rec = db.get_record("CAPR").unwrap();
    let held: Vec<_> = (1..)
        .map_while(|sid| {
            rec.write()
                .add_subscriber("VAL", sid, DbFieldType::Double, 1)
                .ok()
        })
        .collect();
    assert!(!held.is_empty());

    let errlog = ErrlogCapture::start();
    let acf = parse_acf(
        r#"ASG(DEFAULT) { RULE(1, READ) }
           ASG(G) { INPA("CAPR.VAL") RULE(1, WRITE) { CALC("A") } }"#,
    )
    .unwrap();
    let _cell = serve_acf(&db, Some(acf));
    sleep(Duration::from_millis(200)).await;
    // Each notification is a rebuild, and every rebuild retries the attach.
    for _ in 0..2 {
        notify_asg_field_changed();
        sleep(Duration::from_millis(200)).await;
    }
    let mut heard = errlog.finish();
    heard.retain(|m| m.starts_with("dbCa:"));
    assert_eq!(
        heard,
        [
            "dbCa:exceptionCallback stat \"Unable to allocate additional dynamic memory\" \
             channel \"CAPR.VAL\" context \"subscription install into record CAPR failed\"\n \
             nativeType DBR_DOUBLE requestType DBR_STS_DOUBLE nativeCount 1 requestCount 0 \
             readAccess noWriteAccess\n"
        ]
    );
}
