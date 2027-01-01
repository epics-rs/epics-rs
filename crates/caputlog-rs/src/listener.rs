//! C `caPutLogAs.c`: the trap-write listener, which reads the field through
//! the put's channel before and after the write and hands the pair on.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::access_security::{
    TrapWriteChannel, TrapWriteListenerHandle, TrapWriteMessage, TrapWriteOp,
    register_queueing_trap_write_listener,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::channel_io::ChannelTarget;
use epics_base_rs::server::snapshot::{EnumInfo, Snapshot};
use epics_base_rs::types::{DbfCode, EpicsValue, WallTime};
use epics_libcom_rs::runtime::log::{ErrlogSevEnum, errlog_printf, errlog_sev_printf};

use crate::task::{
    FieldId, LogData, MAX_ARRAY_SIZE_BYTES, MAX_HOSTID_SIZE, MAX_STRING_SIZE, MAX_USERID_SIZE,
    PVNAME_STRINGSZ, Value,
};
use crate::{CA_PUT_LOG_ERROR, CA_PUT_LOG_SUCCESS};

/// C `S_db_badDbrtype`, the status of the one `dbGetField` failure a channel
/// that exists can meet: a field `dbGet` cannot read (`dbAccess.c:956-965`).
const S_DB_BAD_DBRTYPE: i64 = (511 << 16) | 3;

/// C `caPutLogMaxArraySize` (`caPutLogAs.c:190-213`): how many elements of
/// `t` fit in a `VALUE`.
pub fn max_array_size(t: DbfCode) -> usize {
    MAX_ARRAY_SIZE_BYTES
        / match t {
            DbfCode::String => MAX_STRING_SIZE,
            DbfCode::Char | DbfCode::UChar => 1,
            DbfCode::Short | DbfCode::UShort | DbfCode::Enum => 2,
            DbfCode::Long | DbfCode::ULong | DbfCode::Float => 4,
            _ => 8,
        }
}

type SendCallback = Arc<dyn Fn(Box<LogData>) + Send + Sync>;
type StopCallback = Arc<dyn Fn() + Send + Sync>;

#[derive(Default)]
struct Callbacks {
    send: Option<SendCallback>,
    stop: Option<StopCallback>,
}

#[derive(Default)]
struct Shared {
    /// `psendCallback`, `pstopCallback`.
    callbacks: Mutex<Callbacks>,
}

/// One registration's `userPvt` between a put's two calls: C keeps one per
/// listener per put and frees it with the listener (`asTrapWrite.c:86-110`,
/// :138-150), so it lives in the listener's closure and goes with it.
type Pending = Mutex<HashMap<u64, Box<LogData>>>;

/// C `caPutLogAs.c`'s statics: the listener and the callbacks it feeds.
#[derive(Default)]
pub struct PutLogAs {
    shared: Arc<Shared>,
    /// `listenerId`.
    listener: Mutex<Option<TrapWriteListenerHandle>>,
    /// Listeners a later init displaced from `listenerId`: C leaves them
    /// registered, and so they log on.
    displaced: Mutex<Vec<TrapWriteListenerHandle>>,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl PutLogAs {
    /// C `caPutLogAsInit` (`caPutLogAs.c:74-96`): `db` is the IOC whose
    /// access security must be active. `send` runs on a server's thread and
    /// must not block.
    pub fn init(
        &self,
        db: &PvDatabase,
        send: impl Fn(Box<LogData>) + Send + Sync + 'static,
        stop: impl Fn() + Send + Sync + 'static,
    ) -> i32 {
        *lock(&self.shared.callbacks) = Callbacks {
            send: Some(Arc::new(send)),
            stop: Some(Arc::new(stop)),
        };
        if db.acf().load_full().is_none() {
            errlog_sev_printf(
                ErrlogSevEnum::Fatal,
                "caPutLog: access security is disabled\n",
            );
            return CA_PUT_LOG_ERROR;
        }
        let shared = Arc::clone(&self.shared);
        let pending = Pending::default();
        let handle = register_queueing_trap_write_listener(Arc::new(move |msg| {
            on_trap_write(&shared, &pending, msg)
        }));
        if let Some(old) = lock(&self.listener).replace(handle) {
            lock(&self.displaced).push(old);
        }
        CA_PUT_LOG_SUCCESS
    }

    /// C `caPutLogAsStop` (`caPutLogAs.c:98-109`).
    pub fn stop(&self) {
        let stop = lock(&self.shared.callbacks).stop.clone();
        if let Some(stop) = stop {
            stop();
        }
        if lock(&self.listener).take().is_some() {
            errlog_printf("caPutLog: disabled\n");
        }
    }
}

/// `epicsSnprintf(dst, size, "%s", src)`.
fn c_string(src: &[u8], size: usize) -> Vec<u8> {
    let s = &src[..src.iter().position(|&b| b == 0).unwrap_or(src.len())];
    s[..s.len().min(size - 1)].to_vec()
}

/// What C's `dbChannel` addresses: `paddr->field_type`, `no_elements` and
/// `pfield`.
struct Addr {
    field_type: DbfCode,
    no_elements: usize,
    pfield: FieldId,
    /// A `$` read of a `DBF_STRING` field: its chars.
    chars: bool,
}

fn addr_of(channel: &TrapWriteChannel) -> Option<Addr> {
    match channel.target() {
        ChannelTarget::RecordField { record, field } => {
            let addr = channel.dbaddr()?;
            Some(Addr {
                field_type: addr.field_type,
                no_elements: addr.no_elements as usize,
                pfield: FieldId::record(Arc::clone(record), Arc::clone(field)),
                chars: addr.char_view && addr.field_type == DbfCode::Char,
            })
        }
        // `$` on a string: `DBF_CHAR` of its `field_size` (`dbChannel.c:486-494`).
        ChannelTarget::SimplePv(pv) if channel.char_view() => Some(Addr {
            field_type: DbfCode::Char,
            no_elements: MAX_STRING_SIZE,
            pfield: FieldId::pv(Arc::clone(pv)),
            chars: true,
        }),
        ChannelTarget::SimplePv(pv) => Some(Addr {
            field_type: pv.db_field_type().dbf_code(),
            no_elements: pv.no_elements() as usize,
            pfield: FieldId::pv(Arc::clone(pv)),
            chars: false,
        }),
    }
}

/// How many elements a `DBR_STRING` get of `value` reads: a field read so is
/// a string, menu, device or link.
fn string_count(value: &EpicsValue) -> usize {
    use EpicsValue as V;
    match value {
        V::String(_) | V::Enum(_) | V::EnumWithChoices { .. } | V::Short(_) => 1,
        V::StringArray(a) => a.len(),
        V::EnumArray(a) => a.len(),
        _ => 0,
    }
}

/// The first `n` elements of `value` as a `DBR_STRING` get gives them, one at
/// a time: a menu or device index as its choice.
fn each_string(
    value: &EpicsValue,
    enums: Option<&EnumInfo>,
    n: usize,
    mut f: impl FnMut(usize, &[u8]),
) {
    use EpicsValue as V;
    let mut label = |i: usize, index: u16| match enums {
        Some(e) => f(i, e.string_form.render(index).as_bytes()),
        None => f(i, index.to_string().as_bytes()),
    };
    match value {
        _ if n == 0 => {}
        V::String(s) => f(0, s.as_bytes()),
        V::StringArray(a) => a
            .iter()
            .take(n)
            .enumerate()
            .for_each(|(i, s)| f(i, s.as_bytes())),
        V::Enum(i) | V::EnumWithChoices { index: i, .. } => label(0, *i),
        V::Short(i) => label(0, *i as u16),
        V::EnumArray(a) => a.iter().take(n).enumerate().for_each(|(i, x)| label(i, *x)),
        _ => {}
    }
}

/// A numeric element, as wide as it comes.
#[derive(Clone, Copy)]
enum Num {
    I(i64),
    U(u64),
    F(f64),
}

/// How many numeric elements `value` holds.
fn number_count(value: &EpicsValue) -> usize {
    match value {
        EpicsValue::String(_) | EpicsValue::StringArray(_) => 0,
        v => v.count() as usize,
    }
}

/// The first `n` numeric elements of `value`, one at a time.
fn each_number(value: &EpicsValue, n: usize, mut f: impl FnMut(usize, Num)) {
    use EpicsValue as V;
    macro_rules! each {
        ($a:expr, $num:expr) => {
            for (i, v) in $a.iter().take(n).enumerate() {
                f(i, $num(*v));
            }
        };
    }
    let one = match value {
        _ if n == 0 => return,
        V::Char(v) => Num::I(i64::from(*v as i8)),
        V::UChar(v) => Num::U(u64::from(*v)),
        V::Short(v) => Num::I(i64::from(*v)),
        V::UShort(v) | V::Enum(v) => Num::U(u64::from(*v)),
        V::EnumWithChoices { index, .. } => Num::U(u64::from(*index)),
        V::Long(v) => Num::I(i64::from(*v)),
        V::ULong(v) => Num::U(u64::from(*v)),
        V::Int64(v) => Num::I(*v),
        V::UInt64(v) => Num::U(*v),
        V::Float(v) => Num::F(f64::from(*v)),
        V::Double(v) => Num::F(*v),
        V::CharArray(a) => return each!(a, |v: u8| Num::I(i64::from(v as i8))),
        V::UCharArray(a) => return each!(a, |v: u8| Num::U(u64::from(v))),
        V::ShortArray(a) => return each!(a, |v: i16| Num::I(i64::from(v))),
        V::UShortArray(a) | V::EnumArray(a) => return each!(a, |v: u16| Num::U(u64::from(v))),
        V::LongArray(a) => return each!(a, |v: i32| Num::I(i64::from(v))),
        V::ULongArray(a) => return each!(a, |v: u32| Num::U(u64::from(v))),
        V::Int64Array(a) => return each!(a, Num::I),
        V::UInt64Array(a) => return each!(a, Num::U),
        V::FloatArray(a) => return each!(a, |v: f32| Num::F(f64::from(v))),
        V::DoubleArray(a) => return each!(a, Num::F),
        V::String(_) | V::StringArray(_) => return,
    };
    f(0, one);
}

fn store(v: &mut Value, i: usize, t: DbfCode, n: Num) {
    macro_rules! cast {
        ($t:ty) => {
            match n {
                Num::I(x) => x as $t,
                Num::U(x) => x as $t,
                Num::F(x) => x as $t,
            }
        };
    }
    match t {
        DbfCode::Char => v.set_i8(i, cast!(i8)),
        DbfCode::UChar => v.set_u8(i, cast!(u8)),
        DbfCode::Short => v.set_i16(i, cast!(i16)),
        DbfCode::UShort | DbfCode::Enum => v.set_u16(i, cast!(u16)),
        DbfCode::Long => v.set_i32(i, cast!(i32)),
        DbfCode::ULong => v.set_u32(i, cast!(u32)),
        DbfCode::Int64 => v.set_i64(i, cast!(i64)),
        DbfCode::UInt64 => v.set_u64(i, cast!(u64)),
        DbfCode::Float => v.set_f32(i, cast!(f32)),
        DbfCode::Double => v.set_f64(i, cast!(f64)),
        _ => {}
    }
}

/// C `dbGet`'s `no_elements` for a `$` read (`dbAccess.c:927-937`): an
/// `SPC_DBADDR` field's `get_array_info`, which among string fields is a
/// long string's, else the address's own.
fn char_count(channel: &TrapWriteChannel, addr: &Addr) -> usize {
    if let ChannelTarget::RecordField { record, field } = channel.target()
        && record.field_is_long_string(field)
        && let Some(n) = record.read().record.get_array_info(field)
    {
        return usize::try_from(n).unwrap_or(0);
    }
    addr.no_elements
}

/// `dbGetField(paddr, t, buf, &options, &num_elm, 0)` with `num_elm` at
/// [`max_array_size`]: the image the read leaves, and `num_elm` after it
/// (`dbAccess.c:967-1046`): one for one element, else the fewest of the
/// request, the elements there are and the field's capacity. `chars` is
/// [`char_count`], asked only of a `$` read as `DBR_STRING`.
fn dbr_image(
    snap: &Snapshot,
    t: DbfCode,
    addr: &Addr,
    chars: impl FnOnce() -> usize,
) -> (Value, i64) {
    let mut image = Value::default();
    let request = max_array_size(t);
    let counted = |count: usize| -> usize {
        if count == 1 {
            1
        } else {
            request.min(count).min(addr.no_elements)
        }
    };
    if addr.chars {
        // `$` on a string or link field: at most `nRequest - 1` chars and
        // their NUL, `nRequest` cut first to the address's elements and then
        // to that (`dbAccess.c:842-858`, :996-998, :1037-1045).
        let text: &[u8] = match &snap.value {
            EpicsValue::String(s) => s.as_bytes(),
            EpicsValue::CharArray(a) | EpicsValue::UCharArray(a) => a.as_slice(),
            _ => &[],
        };
        let text = &text[..text.iter().position(|&b| b == 0).unwrap_or(text.len())];
        if t == DbfCode::String {
            // `getCharString` (`dbConvert.c:417-437`): each char, the NULs
            // past the text included, as its decimal.
            let n = counted(chars());
            for i in 0..n {
                let c = text.get(i).map_or(0, |&b| b as i8);
                image.set_string(i, c.to_string().as_bytes());
            }
            return (image, n as i64);
        }
        let len = text
            .len()
            .min(request.min(addr.no_elements).saturating_sub(1));
        image.0[..len].copy_from_slice(&text[..len]);
        return (image, len as i64 + 1);
    }
    if t == DbfCode::String {
        let strings = string_count(&snap.value);
        if strings > 0 {
            let n = counted(strings);
            each_string(&snap.value, snap.enums.as_ref(), n, |i, s| {
                image.set_string(i, s);
            });
            return (image, n as i64);
        }
        // A number read as `DBR_STRING`: `cvt_*_st` and `get*String`, at the
        // record's precision for a float.
        let n = counted(number_count(&snap.value));
        match snap.dbr_string_head(n) {
            Ok(EpicsValue::String(s)) => image.set_string(0, s.as_bytes()),
            Ok(EpicsValue::StringArray(a)) => {
                for (i, s) in a.iter().enumerate() {
                    image.set_string(i, s.as_bytes());
                }
            }
            _ => {}
        }
        return (image, n as i64);
    }
    let n = counted(number_count(&snap.value));
    each_number(&snap.value, n, |i, x| store(&mut image, i, t, x));
    (image, n as i64)
}

/// C `caPutLogActualArraySize` (`caPutLogAs.c:215-228`), which asks the
/// record and not the read. Where the type's `get_array_info` leaves the
/// count unset, C returns an uninitialised `long`; this returns
/// `no_elements`. A simple PV has no record type: its `$` address is
/// `no_elements` as C's is without `get_array_info`, the PV itself counts
/// its value.
fn actual_array_size(channel: &TrapWriteChannel, addr: &Addr) -> i64 {
    let no_elements = addr.no_elements as i64;
    if addr.no_elements <= 1 {
        return no_elements;
    }
    match channel.target() {
        ChannelTarget::RecordField { record, field } => record
            .read()
            .record
            .get_array_info(field)
            .unwrap_or(no_elements),
        ChannelTarget::SimplePv(_) if addr.chars => no_elements,
        ChannelTarget::SimplePv(pv) => i64::from(pv.element_count()),
    }
}

/// The C `epicsTimeStamp` seconds of `t`.
fn sec_past_epoch(t: WallTime) -> u64 {
    const EPICS_EPOCH: u64 = 631_152_000;
    t.unix_secs().saturating_sub(EPICS_EPOCH)
}

/// C `caPutLogAs` (`caPutLogAs.c:111-188`).
fn on_trap_write(shared: &Shared, pending: &Pending, msg: &TrapWriteMessage<'_>) {
    if !msg.rule_was_trap {
        return;
    }
    let channel = msg.channel;
    let addr = channel.and_then(addr_of);
    let read = || channel.and_then(|c| c.read());
    match msg.op {
        TrapWriteOp::BeforeWrite => {
            let (dbr_type, pfield, no_elements) = match &addr {
                Some(a) => (
                    if a.field_type as u8 <= DbfCode::Enum as u8 {
                        a.field_type
                    } else {
                        DbfCode::String
                    },
                    a.pfield.clone(),
                    a.no_elements,
                ),
                None => (DbfCode::String, FieldId::named(Arc::from(msg.pv_name)), 1),
            };
            let mut data = Box::new(LogData {
                userid: c_string(msg.user, MAX_USERID_SIZE),
                hostid: c_string(msg.host, MAX_HOSTID_SIZE),
                pv_name: c_string(msg.pv_name, PVNAME_STRINGSZ),
                pfield,
                dbr_type,
                old_value: Value::default(),
                new_time: WallTime::UNIX_EPOCH,
                new_value: Value::default(),
                is_array: no_elements > 1,
                old_size: no_elements as i64,
                old_log_size: 0,
                new_size: no_elements as i64,
                new_log_size: 0,
            });
            let snap = read();
            if let (Some(a), Some(c)) = (&addr, channel) {
                data.old_size = actual_array_size(c, a);
            }
            match (&addr, &snap) {
                (Some(a), Some(snap)) => {
                    let chars = || channel.map_or(a.no_elements, |c| char_count(c, a));
                    (data.old_value, data.old_log_size) = dbr_image(snap, dbr_type, a, chars);
                }
                _ => {
                    errlog_printf(&format!("caPutLog: dbGetField error={S_DB_BAD_DBRTYPE}\n"));
                    // A failed dbGet leaves the request count as it was.
                    data.old_log_size = max_array_size(dbr_type) as i64;
                    data.dbr_type = DbfCode::String;
                    data.old_value.set_string(0, b"Not Accessible");
                }
            }
            lock(pending).insert(msg.event_id, data);
        }
        TrapWriteOp::AfterWrite => {
            let Some(mut data) = lock(pending).remove(&msg.event_id) else {
                return;
            };
            let snap = read();
            if let (Some(a), Some(c)) = (&addr, channel) {
                data.new_size = actual_array_size(c, a);
                data.is_array |= a.no_elements > 1;
            }
            match (&addr, &snap) {
                (Some(a), Some(snap)) => {
                    let chars = || channel.map_or(a.no_elements, |c| char_count(c, a));
                    (data.new_value, data.new_log_size) = dbr_image(snap, data.dbr_type, a, chars);
                    data.new_time = snap.timestamp;
                }
                _ => {
                    errlog_printf(&format!("caPutLog: dbGetField error={S_DB_BAD_DBRTYPE}.\n"));
                    data.new_log_size = max_array_size(data.dbr_type) as i64;
                    data.dbr_type = DbfCode::String;
                    data.new_value.set_string(0, b"Not Accessible");
                }
            }
            let now = WallTime::now();
            if sec_past_epoch(data.new_time) < sec_past_epoch(now) {
                data.new_time = now;
            }
            let send = lock(&shared.callbacks).send.clone();
            if let Some(send) = send {
                send(data);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::task::log_msg;
    use epics_base_rs::server::access_security::{TrapWriteMeta, parse_acf, put_with_trap};
    use epics_base_rs::server::database::channel_io::channel_create;
    use epics_base_rs::server::pv::ProcessVariable;

    async fn ioc(db: &str) -> Arc<PvDatabase> {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(db, &Default::default())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        db
    }

    fn collector(pa: &PutLogAs, db: &PvDatabase) -> Arc<Mutex<Vec<LogData>>> {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&seen);
        let status = pa.init(db, move |d| sink.lock().unwrap().push(*d), || {});
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        seen
    }

    /// One trapped put through the hook every producer brackets its write
    /// with, opened as `opened` on `record`.`field`.
    async fn trapped_put(
        db: &PvDatabase,
        opened: &[u8],
        record: &str,
        field: &str,
        user: &[u8],
        host: &str,
        value: EpicsValue,
    ) {
        let opened_channel = channel_create(db, opened, None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(db, &c));
        let channel = || opened_channel.clone();
        let meta = TrapWriteMeta {
            pv_name: opened,
            user,
            host,
            peer: host,
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, value, |v| async move {
            db.put_record_field_from_ca_no_notify(record, field, v)
                .await
        })
        .await
        .expect("put");
    }

    fn line(d: &LogData) -> String {
        let v = Value::default();
        let (l, _) = log_msg(&d.old_value, d, 0, &v, &v, 1, b"T").unwrap();
        String::from_utf8(l).unwrap()
    }

    #[epics_base_rs::epics_test]
    async fn the_listener_reads_the_old_value_before_and_the_new_one_after() {
        let db = ioc(r#"record(ao, "CPL:AO") { field(VAL, "1.5") }"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let before = WallTime::now();
        trapped_put(
            &db,
            b"CPL:AO.VAL",
            "CPL:AO",
            "VAL",
            b"op",
            "pc1",
            EpicsValue::Double(2.5),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::Double);
        assert_eq!((d.old_value.f64_at(0), d.new_value.f64_at(0)), (1.5, 2.5));
        assert_eq!(
            (d.userid.as_slice(), d.hostid.as_slice()),
            (&b"op"[..], &b"pc1"[..])
        );
        assert_eq!(d.pv_name, b"CPL:AO.VAL");
        assert!(!d.is_array);
        assert_eq!(
            (d.old_size, d.old_log_size, d.new_size, d.new_log_size),
            (1, 1, 1, 1)
        );
        // caPutLogAs.c:180-185: a stamp older than this second is replaced.
        assert!(sec_past_epoch(d.new_time) >= sec_past_epoch(before));
        assert_eq!(line(d), "T pc1 op CPL:AO.VAL new=2.5 old=1.5");
    }

    #[epics_base_rs::epics_test]
    async fn a_menu_field_is_logged_as_its_choice() {
        // caPutLogAs.c:140-144: DBF_MENU is no DBR type, so DBR_STRING.
        let db = ioc(r#"record(ao, "CPL:MENU") {}"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        trapped_put(
            &db,
            b"CPL:MENU.SCAN",
            "CPL:MENU",
            "SCAN",
            b"u",
            "h",
            EpicsValue::Enum(6),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::String);
        assert_eq!(
            line(d),
            r#"T h u CPL:MENU.SCAN new="1 second" old="Passive""#
        );
    }

    #[epics_base_rs::epics_test]
    async fn a_dollar_channel_is_logged_as_its_first_char() {
        // dbAccess.c:682-691: `$` makes a DBF_STRING field DBF_CHAR, so
        // val_to_string prints v_uint8, the first char (caPutLogTask.c:586-590).
        let db = ioc(r#"record(stringout, "CPL:SO") { field(VAL, "old") }"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        trapped_put(
            &db,
            b"CPL:SO.VAL$",
            "CPL:SO",
            "VAL",
            b"u",
            "h",
            EpicsValue::String("new".into()),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::Char);
        assert_eq!(d.old_value.c_str(0), b"old");
        assert_eq!(d.new_value.c_str(0), b"new");
        // dbAccess.c:1039-1045: the string and its NUL.
        assert_eq!((d.old_log_size, d.new_log_size), (4, 4));
        assert!(d.is_array);
        assert_eq!(line(d), "T h u CPL:SO.VAL$ new=110 old=111");
    }

    /// `$` on a string simple PV is the channel the CA server serves as
    /// `DBR_CHAR[40]`, so it is logged as a record's `VAL$` is.
    #[epics_base_rs::epics_test]
    async fn a_dollar_channel_on_a_simple_pv_is_logged_as_a_records() {
        let db = ioc(r#"record(stringout, "CPL:SO") { field(VAL, "old") }"#).await;
        db.add_pv("CPL:SP", EpicsValue::String("old".into()))
            .await
            .expect("add");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        trapped_put(
            &db,
            b"CPL:SO.VAL$",
            "CPL:SO",
            "VAL",
            b"u",
            "h",
            EpicsValue::String("new".into()),
        )
        .await;
        let opened = channel_create(&db, b"CPL:SP$", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPL:SP$",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(
            true,
            meta,
            EpicsValue::String("new".into()),
            |v| async move { db.put_pv("CPL:SP", v).await },
        )
        .await
        .expect("put");
        let seen = seen.lock().unwrap();
        let [record, pv] = &seen[..] else {
            panic!("{seen:?}")
        };
        let logged = |d: &LogData| {
            (
                d.dbr_type,
                d.old_value.c_str(0).to_vec(),
                d.new_value.c_str(0).to_vec(),
                (d.old_log_size, d.new_log_size),
                (d.old_size, d.new_size),
                d.is_array,
            )
        };
        assert_eq!(logged(pv), logged(record));
        assert_eq!(line(pv), "T h u CPL:SP$ new=110 old=111");
    }

    /// A PV typed by CA is logged in the type its clients were told, whatever
    /// number it held before the put.
    #[epics_base_rs::epics_test]
    async fn a_put_on_a_pv_typed_by_ca_is_logged_whole() {
        let db = ioc("").await;
        let int = ProcessVariable::new("CPL:INT", EpicsValue::Int64(5));
        db.add_simple_pv(int.typed_by_ca()).expect("add");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let opened = channel_create(&db, b"CPL:INT", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPL:INT",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 6,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::Double(4.7), |v| async move {
            db.put_pv("CPL:INT", v).await
        })
        .await
        .expect("put");
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(line(d), "T h u CPL:INT new=4.7 old=5");
    }

    /// `dbGet` cuts `nRequest` to the `DBR_CHAR[40]` address and ends the
    /// chars at its last element (`dbAccess.c:996-998`, :1037-1045).
    #[epics_base_rs::epics_test]
    async fn a_dollar_channel_on_a_long_simple_pv_logs_its_first_39_chars() {
        let db = ioc("").await;
        db.add_pv("CPL:SP", EpicsValue::String("o".repeat(100).into()))
            .await
            .expect("add");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let opened = channel_create(&db, b"CPL:SP$", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPL:SP$",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(
            true,
            meta,
            EpicsValue::String("n".repeat(100).into()),
            |v| async move { db.put_pv("CPL:SP", v).await },
        )
        .await
        .expect("put");
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.old_value.c_str(0), "o".repeat(39).as_bytes());
        assert_eq!(d.new_value.c_str(0), "n".repeat(39).as_bytes());
        assert_eq!((d.old_log_size, d.new_log_size), (40, 40));
    }

    /// A `$` address of no elements: `dbGet` converts nothing and, for
    /// `DBR_CHAR`, counts the zeroed buffer's string and its NUL
    /// (`dbAccess.c:998-1019`, :1037-1045); `DBR_STRING` gets no element.
    #[test]
    fn a_dollar_address_of_no_elements_reads_an_empty_string() {
        let snap = Snapshot::new(
            EpicsValue::String("abc".into()),
            0,
            0,
            std::time::SystemTime::now(),
        );
        let addr = Addr {
            field_type: DbfCode::Char,
            no_elements: 0,
            pfield: FieldId::named(b"CPL:LS.VAL".as_slice().into()),
            chars: true,
        };
        let (image, n) = dbr_image(&snap, DbfCode::Char, &addr, || 0);
        assert_eq!((image.c_str(0), n), (&b""[..], 1));
        let (image, n) = dbr_image(&snap, DbfCode::String, &addr, || 0);
        assert_eq!((image.c_str(0), n), (&b""[..], 0));
    }

    #[epics_base_rs::epics_test]
    async fn an_array_reads_what_fits_and_its_length() {
        let db =
            ioc(r#"record(waveform, "CPL:WF") { field(FTVL, "DOUBLE") field(NELM, "100") }"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let values: Vec<f64> = (0..60).map(f64::from).collect();
        trapped_put(
            &db,
            b"CPL:WF",
            "CPL:WF",
            "VAL",
            b"u",
            "h",
            EpicsValue::DoubleArray(values.into()),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::Double);
        assert!(d.is_array);
        // caPutLogAs.c:149-153 and :168-172: 400/8 = 50 elements read, the
        // length get_array_info gives.
        assert_eq!((d.old_log_size, d.old_size), (0, 0));
        assert_eq!((d.new_log_size, d.new_size), (50, 60));
        assert_eq!((d.new_value.f64_at(1), d.new_value.f64_at(49)), (1.0, 49.0));
    }

    #[epics_base_rs::epics_test]
    async fn a_long_string_sizes_by_its_len() {
        let db = ioc(r#"record(lso, "CPL:LSO") { field(SIZV, "1024") }"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let text = "verylongstring1_12345678901234567890123456789012345678901234567890";
        trapped_put(
            &db,
            b"CPL:LSO.VAL$",
            "CPL:LSO",
            "VAL",
            b"u",
            "h",
            EpicsValue::String(text.into()),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::Char);
        assert!(d.is_array);
        assert_eq!(d.new_value.c_str(0), text.as_bytes());
        // lsoRecord.c:62 leaves LEN 0 until a put sets strlen+1 (:238), and
        // get_array_info gives LEN (:195-196).
        assert_eq!((d.old_log_size, d.old_size), (1, 0));
        let len = text.len() as i64 + 1;
        assert_eq!((d.new_log_size, d.new_size), (len, len));
    }

    /// Without `$`, `cvt_dbaddr` addresses an lso VAL as one `DBF_STRING`
    /// (lsoRecord.c:183-185), so the put logs its text as a string does.
    #[epics_base_rs::epics_test]
    async fn a_long_string_without_dollar_logs_as_a_string() {
        let db = ioc(r#"record(lso, "CPL:LSOS") {}"#).await;
        db.put_record_field_from_ca_no_notify("CPL:LSOS", "VAL", EpicsValue::String("old".into()))
            .await
            .expect("put");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        trapped_put(
            &db,
            b"CPL:LSOS",
            "CPL:LSOS",
            "VAL",
            b"u",
            "h",
            EpicsValue::String("new".into()),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::String);
        assert!(!d.is_array);
        // caPutLogTask.c:614-617 quotes every DBR_STRING.
        assert_eq!(line(d), r#"T h u CPL:LSOS new="new" old="old""#);
    }

    /// pvxs re-views a long string opened without `$` as `DBF_CHAR[SIZV]`
    /// (`ioc/channel.cpp:58-65`), so what caPutLog reads through its put
    /// channel is the text's chars: `DBR_CHAR`, an array, `LEN` of them.
    #[epics_base_rs::epics_test]
    async fn a_pvxs_long_string_without_dollar_logs_its_chars() {
        let db = ioc(r#"record(lso, "CPL:LSOP") { field(SIZV, "64") }"#).await;
        db.put_record_field_from_ca_no_notify("CPL:LSOP", "VAL", EpicsValue::String("old".into()))
            .await
            .expect("put");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let text = "x".repeat(50);
        let channel = || {
            TrapWriteChannel::of_pvxs_channel(
                (*db).clone(),
                db.get_record("CPL:LSOP")?,
                "VAL",
                false,
            )
        };
        let meta = TrapWriteMeta {
            pv_name: b"CPL:LSOP",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::String(text.as_str().into()), |v| {
            let db = &db;
            async move {
                db.put_record_field_from_ca_no_notify("CPL:LSOP", "VAL", v)
                    .await
            }
        })
        .await
        .expect("put");
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::Char);
        assert!(d.is_array);
        assert_eq!((d.old_size, d.old_log_size), (4, 4));
        assert_eq!((d.new_size, d.new_log_size), (51, 51));
        assert_eq!(&d.old_value.0[..4], b"old\0");
        assert_eq!(&d.new_value.0[..51], [text.as_bytes(), b"\0"].concat());
    }

    /// `caPutLogActualArraySize` asks `get_array_info` only where the record
    /// type has one: an ai has none, so its `INP$` counts `PVLINK_STRINGSZ`;
    /// a waveform's counts NORD for any field (`waveformRecord.c:191-199`).
    #[epics_base_rs::epics_test]
    async fn a_link_channel_counts_by_its_record_types_array_info() {
        let db = ioc(r#"record(ai, "CPL:AIL") {}
               record(waveform, "CPL:WFL") { field(NELM, "10") field(FTVL, "DOUBLE") }"#)
        .await;
        db.put_record_field_from_ca_no_notify(
            "CPL:WFL",
            "VAL",
            EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into()),
        )
        .await
        .expect("put");
        // `dbGetString`'s `pvname NPP NMS`, 43 chars.
        let link = format!("CPL:{}", "L".repeat(31));
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        for (opened, record) in [
            (&b"CPL:AIL.INP$"[..], "CPL:AIL"),
            (b"CPL:WFL.INP$", "CPL:WFL"),
        ] {
            trapped_put(
                &db,
                opened,
                record,
                "INP",
                b"u",
                "h",
                EpicsValue::String(link.as_str().into()),
            )
            .await;
        }
        let seen = seen.lock().unwrap();
        let [ai, wf] = &seen[..] else {
            panic!("{seen:?}")
        };
        for d in [ai, wf] {
            assert_eq!(d.dbr_type, DbfCode::String);
            assert!(d.is_array);
            // `getLinkValue`: one string, cut to 39 chars (`dbAccess.c:831-858`).
            assert_eq!(d.old_value.c_str(0), b"");
            assert_eq!(d.new_value.c_str(0), format!("{link} NPP").as_bytes());
            assert_eq!((d.old_log_size, d.new_log_size), (1, 1));
        }
        assert_eq!((ai.old_size, ai.new_size), (1024, 1024));
        assert_eq!((wf.old_size, wf.new_size), (3, 3));
    }

    #[epics_base_rs::epics_test]
    async fn the_size_is_the_count_the_record_types_get_array_info_gives_its_field() {
        use epics_base_rs::server::records::acalcout::AcalcoutRecord;
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
            .db_string(
                r#"record(acalcout, "CPL:AC") { field(NELM, "10") field(NUSE, "4") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        for (opened, field) in [(&b"CPL:AC.INPA$"[..], "INPA"), (b"CPL:AC.DESC$", "DESC")] {
            trapped_put(
                &db,
                opened,
                "CPL:AC",
                field,
                b"u",
                "h",
                EpicsValue::String("CPL:X".into()),
            )
            .await;
        }
        let seen = seen.lock().unwrap();
        let [inpa, desc] = &seen[..] else {
            panic!("{seen:?}")
        };
        // aCalcoutRecord.c:639-675: acalcGetNumElements, NUSE inside NELM,
        // whatever the field.
        assert_eq!((inpa.old_size, inpa.new_size), (4, 4));
        assert_eq!((desc.old_size, desc.new_size), (4, 4));
    }

    #[epics_base_rs::epics_test]
    async fn a_failed_read_does_not_size_the_put() {
        use epics_base_rs::server::pv::ProcessVariable;
        let db = ioc("").await;
        let pv = db
            .add_simple_pv(
                ProcessVariable::new("CPL:PEND", EpicsValue::DoubleArray(vec![1.0; 3].into()))
                    .with_no_elements(10)
                    .pending(),
            )
            .expect("add");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let opened = channel_create(&db, b"CPL:PEND", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPL:PEND",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::Double(1.0), |_| async {
            Ok::<_, ()>(())
        })
        .await
        .unwrap();
        assert!(pv.read_snapshot_local().is_none());
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.new_value.c_str(0), b"Not Accessible");
        // caPutLogAs.c:153, :172 count before checking the read's status.
        assert_eq!((d.old_size, d.new_size), (3, 3));
    }

    /// A put with no channel is known by its name's bytes, so two names
    /// that differ only past UTF-8 are two PVs to the burst filter.
    #[epics_base_rs::epics_test]
    async fn a_named_put_keeps_the_bytes_of_its_name() {
        let db = ioc("").await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        for name in [&b"CPL:\xff"[..], b"CPL:\xfe"] {
            let channel = || None;
            let meta = TrapWriteMeta {
                pv_name: name,
                user: b"u",
                host: "h",
                peer: "h",
                dbr_type: 0,
                channel: &channel,
            };
            put_with_trap(true, meta, EpicsValue::Double(1.0), |_| async {
                Ok::<_, ()>(())
            })
            .await
            .unwrap();
        }
        let seen = seen.lock().unwrap();
        let [a, b] = &seen[..] else {
            panic!("{seen:?}")
        };
        assert_ne!(a.pfield, b.pfield);
    }

    /// A read before the put that fails leaves the entry at `DBR_STRING`
    /// (`caPutLogAs.c:155-159`), and the read after it then renders a number
    /// as `getDoubleString` does, at the default precision of 6.
    #[epics_base_rs::epics_test]
    async fn a_number_read_as_dbr_string_is_logged_as_its_text() {
        use epics_base_rs::server::pv::ProcessVariable;
        let db = ioc("").await;
        let pv = db
            .add_simple_pv(ProcessVariable::new("CPL:LATE", EpicsValue::Double(0.0)).pending())
            .expect("add");
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let opened = channel_create(&db, b"CPL:LATE", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPL:LATE",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        let ready = Snapshot::new(EpicsValue::Double(2.5), 0, 0, std::time::SystemTime::now());
        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("a runtime");
        put_with_trap(true, meta, EpicsValue::Double(2.5), |_| async {
            pv.make_ready(ready, &reactor);
            Ok::<_, ()>(())
        })
        .await
        .unwrap();
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        assert_eq!(d.dbr_type, DbfCode::String);
        assert_eq!(d.old_value.c_str(0), b"Not Accessible");
        assert_eq!(
            (d.new_value.c_str(0), d.new_log_size),
            (&b"2.500000"[..], 1)
        );
    }

    /// A `$` field read as `DBR_STRING` is `getCharString`
    /// (`dbConvert.c:417-437`): each char as its decimal, up to the long
    /// string's `LEN` or the string field's size.
    #[epics_base_rs::epics_test]
    async fn a_dollar_field_read_as_dbr_string_logs_each_char_as_its_decimal() {
        let db = ioc(r#"record(lso, "CPL:LSO") { field(DESC, "hi") }"#).await;
        db.put_record_field_from_ca_no_notify("CPL:LSO", "VAL", EpicsValue::String("hey".into()))
            .await
            .expect("put");
        let read = |name: &'static str| {
            let db = Arc::clone(&db);
            async move {
                let c = channel_create(&db, name.as_bytes(), None)
                    .await
                    .expect(name);
                let c = TrapWriteChannel::of_db_channel(&db, &c);
                let a = addr_of(&c).expect(name);
                let snap = c.read().expect(name);
                let (image, n) = dbr_image(&snap, DbfCode::String, &a, || char_count(&c, &a));
                let text: Vec<_> = (0..n as usize)
                    .map(|i| String::from_utf8(image.c_str(i * MAX_STRING_SIZE).to_vec()).unwrap())
                    .collect();
                text
            }
        };
        assert_eq!(read("CPL:LSO.VAL$").await, ["104", "101", "121", "0"]);
        assert_eq!(
            read("CPL:LSO.DESC$").await,
            ["104", "105", "0", "0", "0", "0", "0", "0", "0", "0"]
        );
    }

    /// A second `caPutLogAsInit` registers another listener and leaves the
    /// first registered (`caPutLogAs.c:89-95`); each keeps its own `userPvt`
    /// for a put (`asTrapWrite.c:110-130`), so one put is logged twice.
    #[epics_base_rs::epics_test]
    async fn a_second_init_logs_each_put_once_per_listener() {
        let db = ioc(r#"record(ao, "CPL:TWICE") { field(VAL, "1") }"#).await;
        let pa = PutLogAs::default();
        let first = collector(&pa, &db);
        let seen = collector(&pa, &db);
        trapped_put(
            &db,
            b"CPL:TWICE",
            "CPL:TWICE",
            "VAL",
            b"u",
            "h",
            EpicsValue::Double(2.0),
        )
        .await;
        assert!(
            first.lock().unwrap().is_empty(),
            "C calls only the last send"
        );
        let seen = seen.lock().unwrap();
        let lines: Vec<_> = seen.iter().map(line).collect();
        assert_eq!(lines, ["T h u CPL:TWICE new=2 old=1"; 2]);
    }

    #[epics_base_rs::epics_test]
    async fn a_failed_read_logs_not_accessible() {
        let db = ioc(r#"record(ao, "CPL:NOREAD") {}"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let channel = || None;
        let meta = TrapWriteMeta {
            pv_name: b"CPL:NOREAD",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::Double(1.0), |v| async {
            db.put_record_field_from_ca_no_notify("CPL:NOREAD", "VAL", v)
                .await
        })
        .await
        .unwrap();
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        // caPutLogAs.c:155-159, :174-178: DBR_STRING "Not Accessible", the
        // request count the failed dbGetField left (:197, 400/40).
        assert_eq!(d.dbr_type, DbfCode::String);
        assert_eq!(
            (d.old_value.c_str(0), d.new_value.c_str(0)),
            (&b"Not Accessible"[..], &b"Not Accessible"[..])
        );
        assert_eq!((d.old_log_size, d.new_log_size), (10, 10));
        assert_eq!((d.old_size, d.new_size), (1, 1));
        assert!(!d.is_array);
    }

    #[epics_base_rs::epics_test]
    async fn the_names_are_cut_to_their_arrays() {
        let db = ioc(r#"record(ao, "CPL:NAMES") {}"#).await;
        let pa = PutLogAs::default();
        let seen = collector(&pa, &db);
        let long_name = [&b"CPL:NAMES.VAL"[..], &[b'x'; 80]].concat();
        let host = "h".repeat(300);
        trapped_put(
            &db,
            &long_name,
            "CPL:NAMES",
            "VAL",
            &[b'u'; 40],
            &host,
            EpicsValue::Double(1.0),
        )
        .await;
        let seen = seen.lock().unwrap();
        let [d] = &seen[..] else { panic!("{seen:?}") };
        // caPutLogAs.c:136-138: epicsSnprintf into 32, 256 and 61 bytes.
        assert_eq!(d.userid, [b'u'; 31]);
        assert_eq!(d.hostid, vec![b'h'; 255]);
        assert_eq!(d.pv_name, long_name[..60]);
    }

    #[epics_base_rs::epics_test]
    async fn init_needs_access_security_and_stop_unhooks() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(r#"record(ao, "CPL:OFF") {}"#, &Default::default())
            .unwrap()
            .build()
            .await
            .unwrap();
        let pa = PutLogAs::default();
        // caPutLogAs.c:79-82.
        assert_eq!(pa.init(&db, |_| {}, || {}), CA_PUT_LOG_ERROR);
        assert!(lock(&pa.listener).is_none());

        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let stops = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counted = Arc::clone(&stops);
        let seen = Arc::new(Mutex::new(0));
        let sink = Arc::clone(&seen);
        let status = pa.init(
            &db,
            move |_| *sink.lock().unwrap() += 1,
            move || {
                counted.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            },
        );
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        trapped_put(
            &db,
            b"CPL:OFF",
            "CPL:OFF",
            "VAL",
            b"u",
            "h",
            EpicsValue::Double(1.0),
        )
        .await;
        assert_eq!(*seen.lock().unwrap(), 1);
        // caPutLogAs.c:98-109: the stop callback, then the listener goes.
        pa.stop();
        assert_eq!(stops.load(std::sync::atomic::Ordering::Relaxed), 1);
        trapped_put(
            &db,
            b"CPL:OFF",
            "CPL:OFF",
            "VAL",
            b"u",
            "h",
            EpicsValue::Double(2.0),
        )
        .await;
        assert_eq!(*seen.lock().unwrap(), 1);
    }

    /// C's `pfield` (`caPutLogAs.c:146`) is an address no live field gives up;
    /// a simple PV here can be removed, and the one made after it is not its
    /// field, wherever the allocator puts it.
    #[epics_base_rs::epics_test]
    async fn a_removed_pv_is_not_the_field_of_the_one_made_after_it() {
        use epics_base_rs::server::pv::ProcessVariable;
        let db = ioc("").await;
        let first = {
            let pv = db
                .add_simple_pv(ProcessVariable::new("CPL:GONE", EpicsValue::Double(0.0)))
                .expect("add");
            let channel = channel_create(&db, b"CPL:GONE", None)
                .await
                .expect("channel");
            let field = addr_of(&TrapWriteChannel::of_db_channel(&db, &channel))
                .expect("addressed")
                .pfield;
            drop(channel);
            assert!(db.remove_this_simple_pv(&pv));
            field
        };
        let _pv = db
            .add_simple_pv(ProcessVariable::new("CPL:GONE", EpicsValue::Double(0.0)))
            .expect("add");
        let channel = channel_create(&db, b"CPL:GONE", None)
            .await
            .expect("channel");
        let second = addr_of(&TrapWriteChannel::of_db_channel(&db, &channel))
            .expect("addressed")
            .pfield;
        assert_ne!(first, second);
    }
}
