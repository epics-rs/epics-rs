//! A put the database refuses inside `dbPutField`, on a field whose address
//! is not `SPC_NOMOD`, passes `rsrvCheckPut`, so C answers it ECA_PUTFAIL:
//! `write_action` folds `dbChannel_put`'s `-1` (`camessage.c:804-821`,
//! `db_access.c:980`) and the put-notify completion folds a non-`notifyOK`
//! status (`camessage.c:1417-1421`).
//!
//! - mbboDirect `B0` with `OMSL=closed_loop`: `special` returns `S_db_noMod`
//!   (`mbboDirectRecord.c:263-269`).
//! - transform `A` whose `INPA` is not CONSTANT: `special` returns 1
//!   (`transformRecord.c:651-660`).
//! - `RTYP`: `dbPutField` returns `S_db_noMod` for `SPC_ATTRIBUTE`
//!   (`dbAccess.c:1254-1255`).

use std::sync::Arc;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::mbbo_direct::MbboDirectRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL};
use raw_ca::*;

fn db() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    block_on_sync(async {
        db.add_record("REFUSE:ai", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.add_record("REFUSE:mbbod", Box::new(MbboDirectRecord::default()))
            .await
            .unwrap();
        db.put_record_field_from_ca_no_notify(
            "REFUSE:mbbod",
            "OMSL",
            EpicsValue::String("closed_loop".into()),
        )
        .await
        .unwrap();
        db.add_record("REFUSE:tr", Box::new(TransformRecord::new()))
            .await
            .unwrap();
        db.put_record_field_from_ca_no_notify(
            "REFUSE:tr",
            "INPA",
            EpicsValue::String("REFUSE:ai".into()),
        )
        .await
        .unwrap();
    })
    .expect("no async runtime entered on this test thread");
    db
}

#[test]
fn an_in_put_refusal_answers_putfail() {
    let db = db();
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let mut got = Vec::new();
    for (cid, pv) in [
        (1, "REFUSE:mbbod.B0"),
        (2, "REFUSE:tr.A"),
        (3, "REFUSE:ai.RTYP"),
    ] {
        let sid = create_channel(&mut c, cid, pv);
        c.send(&write_frame(CA_PROTO_WRITE, sid, 10 + cid, 1.0));
        let write = c.expect_error(&format!("{pv} WRITE"));
        c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 20 + cid, 1.0));
        let wn = c.expect(CA_PROTO_WRITE_NOTIFY, &format!("{pv} WRITE_NOTIFY"));
        let notify = u32::from_be_bytes([wn[8], wn[9], wn[10], wn[11]]);
        got.push((pv, write, notify));
    }
    server.shutdown();
    accept.join().unwrap();
    let want: Vec<_> = got
        .iter()
        .map(|&(pv, ..)| (pv, ECA_PUTFAIL, ECA_PUTFAIL))
        .collect();
    assert_eq!(got, want);
}
