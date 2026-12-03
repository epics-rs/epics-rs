use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;

/// `builder`'s database with its links open and its scan owner past PINI and
/// `dbCaRun`, without `build_ioc`: that is the process's one `iocBuild`, and
/// these tests share a process. Dropping the owner stops the scan threads.
pub async fn serve(builder: IocBuilder) -> (Arc<PvDatabase>, ScanOwner) {
    let (db, _) = builder.build_served().await.unwrap();
    let scan = ScanOwner::start(db.clone());
    db.wait_for_pini().await;
    (db, scan)
}

/// `text` with every address replaced by `%p`. `(nil)` stays: which slots
/// are NULL is the dset's shape, not an address.
pub fn masked(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(i) = rest.find("0x") {
        out.push_str(&rest[..i]);
        let hex = rest[i + 2..]
            .find(|c: char| !c.is_ascii_hexdigit())
            .unwrap_or(rest.len() - i - 2);
        out.push_str("%p");
        rest = &rest[i + 2 + hex..];
    }
    out.push_str(rest);
    out
}
