//! What pvxs reads from a pvRequest whose `any`s were given a value and no
//! type.

// RTEMS-EXEC-MODEL-ALLOW(1): not run by the default nextest profile - this file is a module of `interop_pvxs` in the `integration` binary, whose tests `.config/nextest.toml`'s default-filter excludes.

use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue, VariantValue};
use fact_budget::FACT_BUDGET;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxs_reads_an_untyped_any_of_a_pv_request() {
    super::interop_helpers::require_cxx();
    let helper = super::interop_helpers::cpp_helper("request_server");
    let ready = super::interop_helpers::ReadyFile::new("request_ready");
    let (_srv, port) = super::interop_helpers::start_cpp_server(&helper, &ready, &[]);
    let client = epics_pva_rs::client_native::PvaClient::builder()
        .timeout(FACT_BUDGET)
        .name_servers(vec![format!("127.0.0.1:{port}").parse().unwrap()])
        .build();

    let any = |n| VariantValue {
        desc: None,
        value: PvField::Scalar(ScalarValue::Int(n)),
    };
    let mut request = PvStructure::new("");
    request.set("one", PvField::Variant(Box::new(any(72))));
    request.set("many", PvField::VariantArray(vec![Some(any(73)), None]));
    let (_, got) = client
        .pvget_pv_field_with_request_value("T:REQ", &PvField::Structure(request))
        .await
        .expect("get");

    let PvField::Structure(nt) = &got else {
        panic!("an NTScalar, not {got:?}");
    };
    let Some(PvField::Scalar(ScalarValue::String(text))) = nt.get_field("value") else {
        panic!("a text, not {got:?}");
    };
    let text = text.to_string();
    for read in ["any one int32_t = 72", "int32_t = 73"] {
        assert!(text.contains(read), "no {read:?} in:\n{text}");
    }
}
