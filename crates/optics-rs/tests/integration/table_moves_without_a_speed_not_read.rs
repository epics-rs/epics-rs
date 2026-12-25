//! A motor whose speed cannot be read is moved as one without speed links: it
//! gets no speed and none back, and the others are scaled and restored as
//! always. C's `SaveMotorSpeeds` returns at the first failed read
//! (`tableRecord.c:978`), and the move then puts the uninitialised rest of
//! `sv0x[]` into the motors' speeds.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::{log::ErrlogCapture, task};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use optics_rs::records::table::TableRecord;

const AXES: [&str; 6] = ["0X", "0Y", "1Y", "2X", "2Y", "2Z"];
/// The motors' own speeds. A put of `X` moves `0X` and `2X` by the same way.
const SPEED: [f64; 6] = [2.0, 3.0, 4.0, 5.0, 6.0, 7.0];
/// What the speed outputs hold until something is put there.
const UNTOUCHED: f64 = 99.0;

struct Rig {
    db: Arc<PvDatabase>,
    errlog: ErrlogCapture,
    _scan: ScanOwner,
}

/// `refused` names the axis whose drive, and the one whose speed, fails its
/// put: `sub` returns -1, so C's `dbPutLink` fails (`dbDbLink.c:387-392`).
async fn rig(refused: [&str; 2]) -> Rig {
    let mut db = String::from("record(table, \"T\") { field(LX, \"100\") field(LZ, \"200\")\n");
    for a in AXES {
        db += &format!(
            "field(M{a}L, \"M{a} PP\") field(R{a}I, \"M{a}\") \
             field(H{a}L, \"M{a}.HOPR\") field(L{a}L, \"M{a}.LOPR\") \
             field(V{a}I, \"I{a}\") field(V{a}L, \"V{a} PP\")\n"
        );
    }
    db += "}\n";
    for (a, speed) in AXES.into_iter().zip(SPEED) {
        let out = |fails| match fails {
            true => "sub",
            false => "ao",
        };
        let [drive, speed_out] = [out(refused[0] == a), out(refused[1] == a)];
        let snam = |rtyp| match rtyp {
            "sub" => "field(SNAM, \"minusOne\")",
            _ => "",
        };
        db += &format!(
            "record({drive}, \"M{a}\") {{ field(HOPR, \"9\") field(LOPR, \"-9\") {} }}\n\
             record({speed_out}, \"V{a}\") {{ field(VAL, \"{UNTOUCHED}\") {} }}\n\
             record(stringin, \"I{a}\") {{ field(VAL, \"{speed}\") }}\n",
            snam(drive),
            snam(speed_out)
        );
    }
    let errlog = ErrlogCapture::start();
    let (db, _) = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .register_subroutine("minusOne", |_| Ok(-1))
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build_served()
        .await
        .unwrap();
    let _scan = ScanOwner::start(db.clone());
    db.wait_for_pini().await;
    Rig { db, errlog, _scan }
}

impl Rig {
    async fn put(&self, pv: &str, field: &str, value: EpicsValue) {
        let put = self.db.put_record_field_from_ca(pv, field, value).await;
        if let Some(answered) = put.unwrap().into_handle() {
            task::timeout(fact_budget::FACT_BUDGET, answered)
                .await
                .expect("the put callback ends")
                .unwrap();
        }
    }
    async fn speed_reads(&self, axis: &str, text: &str) {
        let text = EpicsValue::String(text.into());
        self.put(&format!("I{axis}"), "VAL", text).await;
    }
    async fn put_x(&self, x: f64) {
        self.put("T", "X", EpicsValue::Double(x)).await;
    }
    fn read(&self, pv: &str) -> f64 {
        self.db.get_pv(pv).unwrap().to_f64().unwrap()
    }
    /// The motors' speeds, as the table left them.
    fn speeds(&self) -> [f64; 6] {
        AXES.map(|a| self.read(&format!("V{a}")))
    }
    /// The speeds of the move for `0X` and `2X`.
    fn moved_at(&self) -> [f64; 2] {
        ["T.V0X", "T.V2X"].map(|pv| self.read(pv))
    }
    fn motors(&self) -> [f64; 2] {
        ["M0X", "M2X"].map(|pv| self.read(pv))
    }
    /// The lines on speeds that were not read.
    fn lines(&mut self) -> Vec<String> {
        let lines = self.errlog.lines();
        let unread = lines.iter().filter(|l| l.contains("speed not read"));
        unread.map(|l| l.trim_end().to_string()).collect()
    }
}

fn without(unread: &[usize]) -> [f64; 6] {
    std::array::from_fn(|i| match unread.contains(&i) {
        true => UNTOUCHED,
        false => SPEED[i],
    })
}

/// The first, a middle and the last axis; the speed that is read again counts
/// again at the next move.
#[epics_base_rs::epics_test]
async fn only_the_motor_whose_speed_is_not_read_goes_without() {
    for (unread, moved_at, at_the_next) in [
        (0, [None, Some(5.0)], [2.0, 2.0]),
        (2, [Some(2.0); 2], [2.0, 2.0]),
        (3, [Some(2.0), None], [2.0, 2.0]),
        (5, [Some(2.0); 2], [2.0, 2.0]),
    ] {
        let mut t = rig(["", ""]).await;
        t.speed_reads(AXES[unread], "abc").await;
        t.put_x(1.0).await;
        assert_eq!(t.speeds(), without(&[unread]), "{unread}");
        assert_eq!((t.motors(), t.read("T.SEVR")), ([1.0; 2], 3.0));
        for (got, want) in t.moved_at().into_iter().zip(moved_at) {
            assert_eq!(got, want.unwrap_or(0.0), "{unread}");
        }
        let a = AXES[unread];
        let line = format!("table T: speed not read through V{a}I 'I{a}'");
        assert_eq!(t.lines().len(), 1);
        assert!(t.lines()[0].ends_with(&line), "{:?}", t.lines());

        t.speed_reads(a, &SPEED[unread].to_string()).await;
        t.put_x(2.0).await;
        assert_eq!((t.speeds(), t.moved_at()), (SPEED, at_the_next));
        assert_eq!((t.motors(), t.read("T.SEVR")), ([2.0; 2], 0.0));
        assert_eq!(t.lines().len(), 1);
    }
}

#[epics_base_rs::epics_test]
async fn a_move_without_any_speed_read_puts_none() {
    let mut t = rig(["", ""]).await;
    for a in AXES {
        t.speed_reads(a, "abc").await;
    }
    for (moves, x) in [(1, 1.0), (2, 2.0)] {
        t.put_x(x).await;
        assert_eq!((t.motors(), t.speeds()), ([x; 2], [UNTOUCHED; 6]));
        assert_eq!(t.lines().len(), moves, "one line per move");
    }
}

/// The drive of `0X` fails and ends the move's puts (`tableRecord.c:937-950`).
#[epics_base_rs::epics_test]
async fn a_stopped_move_restores_the_speeds_that_were_read() {
    let t = rig(["0X", ""]).await;
    t.speed_reads("0Y", "abc").await;
    t.put_x(1.0).await;
    assert_eq!(t.read("M2X"), 0.0, "stopped");
    assert_eq!(t.speeds(), without(&[1]));
    assert_eq!(t.read("T.PACT"), 0.0);
}

/// The speed of `0X` is read and its put fails: the move stops there, and
/// what was read is put back all the same. `sub` keeps the refused value.
#[epics_base_rs::epics_test]
async fn a_speed_read_but_refused_is_still_put_back() {
    let mut t = rig(["", "0X"]).await;
    t.speed_reads("2X", "1").await;
    t.put_x(1.0).await;
    assert_eq!((t.motors(), t.moved_at()), ([0.0; 2], [1.0; 2]));
    assert_eq!(t.speeds(), [2.0, 3.0, 4.0, 1.0, 6.0, 7.0]);
    assert_eq!(t.lines(), [""; 0]);
}

#[epics_base_rs::epics_test]
async fn a_move_with_every_speed_read_is_as_always() {
    let mut t = rig(["", ""]).await;
    t.put_x(1.0).await;
    assert_eq!((t.motors(), t.speeds()), ([1.0; 2], SPEED));
    assert_eq!(t.moved_at(), [2.0; 2]);
    assert_eq!((t.read("T.SEVR"), t.lines().len()), (0.0, 0));
}
