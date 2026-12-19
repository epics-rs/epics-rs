//! A calc link's child is a link of the class its parse was given, not of
//! the field holding the calc link: an argument is an input and `out` an
//! output (`jlif_key_child_inlink`/`_outlink`, `lnkCalc.c:234-237`), so
//! its lset opens and removes it in that direction. `out` precedes `args`
//! because C checks for `out` as each child's map closes
//! (`dbJLink.c:324-329`, `lnkCalc.c:310-314`).

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{LinkHolder, LinkOpen, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbfLinkClass, EpicsValue};

type Calls = Mutex<Vec<(String, Option<DbfLinkClass>)>>;

/// A pva lset recording the class of each link it opens and removes.
#[derive(Default)]
struct Pva {
    opened: Calls,
    removed: Calls,
}

fn call(holder: LinkHolder<'_>, link: LinkRef<'_>) -> (String, Option<DbfLinkClass>) {
    (
        String::from_utf8_lossy(link.name).into_owned(),
        holder.class(),
    )
}

#[async_trait::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn open_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        self.opened.lock().unwrap().push(call(holder, link));
        LinkOpen::Lset
    }
    fn remove_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) {
        self.removed.lock().unwrap().push(call(holder, link));
    }
}

const DB: &str = r#"
record(ao,"R"){field(OUT,{calc:{expr:"A",out:{pva:"Y"},args:[{pva:"X"}]}})}
"#;

async fn build() -> (Arc<PvDatabase>, Arc<Pva>) {
    let pva = Arc::new(Pva::default());
    let lset = pva.clone();
    let ioc = IocBuilder::new()
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    (db, pva)
}

fn by_class() -> Vec<(String, Option<DbfLinkClass>)> {
    vec![
        ("X".into(), Some(DbfLinkClass::InLink)),
        ("Y".into(), Some(DbfLinkClass::OutLink)),
    ]
}

fn sorted(calls: &Calls) -> Vec<(String, Option<DbfLinkClass>)> {
    let mut calls = calls.lock().unwrap().clone();
    calls.sort_by(|a, b| a.0.cmp(&b.0));
    calls
}

#[epics_macros_rs::epics_test]
async fn a_calc_child_is_opened_in_its_own_direction() {
    let (_db, pva) = build().await;
    assert_eq!(sorted(&pva.opened), by_class());
}

#[epics_macros_rs::epics_test]
async fn a_calc_child_is_removed_in_its_own_direction() {
    let (db, pva) = build().await;
    db.put_pv_no_process("R.OUT", EpicsValue::String("".into()))
        .await
        .unwrap();
    assert_eq!(sorted(&pva.removed), by_class());
}
