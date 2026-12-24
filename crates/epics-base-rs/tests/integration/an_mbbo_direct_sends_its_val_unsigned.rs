//! `devMbboDirectSoft.c:25` puts VAL as `DBR_ULONG`, so bit 31 set is a large
//! number in a target wider than 32 bits; `writeValue` puts it to SIOL as
//! `DBR_LONG` (`mbboDirectRecord.c:371`).

use std::collections::HashMap;

use epics_base_rs::server::database::ProcStack;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

async fn sent(way: &str, val: i32) -> [String; 4] {
    let mut got = Vec::new();
    for target in ["ao", "int64out", "stringout", "longout"] {
        let (db, _) = IocBuilder::new()
            .db_string(
                &format!(
                    r#"
record({target}, "T") {{ }}
record(mbboDirect, "R") {{ {way} }}
"#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        db.put_record_field_from_ca("R", "VAL", EpicsValue::Long(val))
            .await
            .unwrap();
        db.process_record_with_links("R", &mut ProcStack::new())
            .await
            .unwrap();
        got.push(match db.get_pv("T").unwrap() {
            EpicsValue::String(s) => s.to_string(),
            v => format!("{}", v.to_f64().unwrap()),
        });
    }
    got.try_into().unwrap()
}

#[epics_base_rs::epics_test]
async fn out_takes_an_unsigned_number() {
    for way in [
        r#"field(OUT, "T")"#,
        r#"field(OUT, "T") field(DTYP, "Async Soft Channel")"#,
        r#"field(OUT, "T") field(DTYP, "Raw Soft Channel")"#,
        r#"field(OUT, "T") field(OMSL, "closed_loop") field(DOL, "GONE.VAL NPP") field(IVOA, "Set output to IVOV") field(IVOV, "-1")"#,
    ] {
        let ivov = way.contains("IVOV");
        let put = if ivov { 3 } else { -1 };
        let all_ones = "4294967295";
        assert_eq!(
            sent(way, put).await,
            [all_ones, all_ones, all_ones, "-1"],
            "{way}"
        );
        if !ivov {
            assert_eq!(sent(way, i32::MAX).await, ["2147483647"; 4], "{way}");
        }
    }
}

#[epics_base_rs::epics_test]
async fn siol_takes_a_signed_one() {
    let way = r#"field(SIMM, "YES") field(SIOL, "T")"#;
    assert_eq!(sent(way, -1).await, ["-1"; 4]);
    assert_eq!(sent(way, 7).await, ["7"; 4]);
}
