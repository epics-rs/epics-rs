//! C `dbChannelCreate` (`dbChannel.c:448-530`): the one place a channel name
//! becomes a resolved `record.FIELD` plus its filter chain.

use super::{
    ChannelName, FilterChain, FilterParseError, parse_channel_name, try_parse_filter_chain,
};
use crate::server::database::{PvDatabase, PvEntry};
use crate::types::{DbFieldType, EpicsValue};

/// A channel `dbChannelCreate` returned non-NULL for.
#[derive(Debug)]
pub struct DbChannel {
    pub name: ChannelName,
    /// As parsed: whoever settles the channel's address
    /// [`open`](FilterChain::open)s it, as pvxs re-views the address between
    /// `dbChannelCreate` and `dbChannelOpen` (`ioc/channel.cpp:29-95`).
    pub chain: FilterChain,
}

impl DbChannel {
    /// `dbChannelFinalFieldType`: the field's own type as the chain's probe
    /// leaves it.
    pub fn final_field_type(&self, native: DbFieldType) -> DbFieldType {
        self.chain.final_field_type(native)
    }

    /// C `dbChannelGet` of the whole value through a read log: the field
    /// through the channel's filters, a `$` channel's chars as the string
    /// they hold. `None` where the read fails. Takes the record's lock; a
    /// caller must hold none.
    pub fn get(&self, db: &PvDatabase) -> Option<EpicsValue> {
        let (no_elements, read) = match db.get_record(&self.name.record) {
            Some(rec) => {
                use crate::server::database::channel_io::{
                    record_channel_read, record_channel_room,
                };
                let field = rec.canonical_field(&self.name.field);
                let (no_elements, mode) =
                    record_channel_room(db, &rec, &field, self.name.string_view)?;
                (no_elements, record_channel_read(db, &rec, &field, mode)?)
            }
            None => {
                let pv = db.simple_pv_bytes(&self.name.record_path)?;
                (pv.no_elements() as usize, pv.snapshot())
            }
        };
        let value = read.value.clone();
        Some(
            self.chain
                .clone()
                .open(no_elements)
                .apply_to_read_snapshot(read)
                .map_or(value, |read| read.value),
        )
    }
}

/// Why `dbChannelCreate` returned NULL.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ChannelCreateError {
    /// `pvNameLookup` / `dbEntryToAddr` / the `$` test failed.
    NotFound,
    /// `chf_parse` stopped.
    Filter(FilterParseError),
}

impl std::fmt::Display for ChannelCreateError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotFound => f.write_str("channel not found"),
            Self::Filter(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for ChannelCreateError {}

impl ChannelCreateError {
    /// The line C's parse printed on the way to this NULL, if any:
    /// `chf_map_key`'s on an unknown filter (`dbChannel.c:179`), or yajl's
    /// block (`:295`), whose own trailing newline leaves C's blank line.
    pub fn report(&self) {
        match self {
            Self::Filter(FilterParseError::UnknownFilter { name }) => {
                crate::runtime::log::errlog_vprintf(format_args!(
                    "dbChannelCreate: Channel filter '{name}' not found\n"
                ));
            }
            Self::Filter(FilterParseError::Syntax { block, .. }) => {
                crate::runtime::log::errlog_vprintf(format_args!("dbChannelCreate: {block}\n"));
            }
            _ => {}
        }
    }
}

/// C `dbChannelCreate`, against the local database only (no search resolver).
///
/// The record and field resolve first, so a name that misses them never
/// reaches the filter parse and prints nothing; a failure is reported as C's
/// parse reports it, once per call. Takes record locks one at a time; a
/// caller must hold none.
pub fn db_channel_create(
    db: &PvDatabase,
    raw: impl AsRef<[u8]>,
) -> Result<DbChannel, ChannelCreateError> {
    let channel = db_channel_create_unreported(db, raw.as_ref());
    if let Err(e) = &channel {
        e.report();
    }
    channel
}

/// [`db_channel_create`] made ahead of the point C makes it, which then owes
/// [`ChannelCreateError::report`] exactly where C would have printed.
pub(crate) fn db_channel_create_unreported(
    db: &PvDatabase,
    raw: &[u8],
) -> Result<DbChannel, ChannelCreateError> {
    let name = parse_channel_name(raw);
    let registered = db.simple_pv_bytes(raw);
    if registered.as_ref().is_some_and(|pv| pv.has_whole_name()) {
        return Ok(DbChannel {
            name: ChannelName {
                record: raw.into(),
                record_path: raw.to_vec(),
                string_view: false,
                json_suffix: None,
                ..name
            },
            chain: FilterChain::new(),
        });
    }
    let resolved = if name.record_path.len() == raw.len() {
        registered.is_some() || db.resolve_record_channel(raw)
    } else if name.string_view && !raw.contains(&b'.') {
        // An undotted `REC$` is the port's record-level long string, which C
        // refuses (see `split_channel_name`); its `$` is the caller's to judge.
        db.resolve_channel_create(&name.record_path)
    } else {
        db.resolve_channel_create(raw)
    };
    if !resolved {
        return Err(ChannelCreateError::NotFound);
    }
    with_filters(name)
}

/// [`db_channel_create`] in all `db` serves, its simple PVs by the names they
/// are registered under: the entry serving `raw`, and the channel to it.
pub fn db_channel_create_served(
    db: &PvDatabase,
    raw: &[u8],
) -> Result<(PvEntry, DbChannel), ChannelCreateError> {
    let (entry, name) = db
        .channel_entry_no_resolve(raw)
        .ok_or(ChannelCreateError::NotFound)?;
    let channel = db_channel_create_at(db, raw, &entry, name)?;
    Ok((entry, channel))
}

/// [`db_channel_create`] of the channel `raw` a server found `entry` for,
/// `name` being `raw` as that lookup read it.
pub(crate) fn db_channel_create_at(
    db: &PvDatabase,
    raw: &[u8],
    entry: &PvEntry,
    name: ChannelName,
) -> Result<DbChannel, ChannelCreateError> {
    let resolved = match entry {
        PvEntry::Simple(_) => true,
        // Without a `$` the lookup read the very path the create resolves.
        PvEntry::Record(rec) if !name.string_view => {
            db.resolve_record_channel_by(&name.record_path, |base| match *base == *name.record {
                true => Some(rec.clone()),
                false => db.record_or_alias(base),
            })
        }
        PvEntry::Record(_) if raw.contains(&b'.') => db.resolve_channel_create(raw),
        // An undotted `REC$` is the port's record-level long string, as above.
        PvEntry::Record(_) => db.resolve_record_channel(&name.record_path),
    };
    let channel = match resolved {
        true => with_filters(name),
        false => Err(ChannelCreateError::NotFound),
    };
    if let Err(e) = &channel {
        e.report();
    }
    channel
}

fn with_filters(name: ChannelName) -> Result<DbChannel, ChannelCreateError> {
    let chain = match name.json_suffix.as_deref() {
        Some(json) => try_parse_filter_chain(json).map_err(ChannelCreateError::Filter)?,
        None => FilterChain::new(),
    };
    Ok(DbChannel { name, chain })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::ioc_builder::IocBuilder;
    use std::collections::HashMap;

    /// Without `$`, `cvt_dbaddr` addresses an lso VAL as one `DBF_STRING`
    /// (lsoRecord.c:183-185), so `dbChannelGet` reads its text as a string;
    /// with `$` it is the chars.
    #[epics_macros_rs::epics_test]
    async fn a_long_string_reads_as_one_string_without_dollar() {
        let (db, _) = IocBuilder::new()
            .db_string(r#"record(lso, "DCG:LSO") {}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.put_record_field_from_ca_no_notify("DCG:LSO", "VAL", EpicsValue::String("abc".into()))
            .await
            .unwrap();
        let get = |name: &[u8]| db_channel_create(&db, name).unwrap().get(&db);
        assert_eq!(get(b"DCG:LSO.VAL"), Some(EpicsValue::String("abc".into())));
        assert_eq!(get(b"DCG:LSO.VAL$"), Some(EpicsValue::String("abc".into())));
    }

    #[epics_macros_rs::epics_test]
    async fn a_served_name_is_a_channel_exactly_when_it_is_one_created() {
        let db_text = r#"record(ai, "CS:AI") {} record(lso, "CS:LSO") {}
            record(waveform, "CS:WF") {}"#;
        let (db, _) = IocBuilder::new()
            .db_string(db_text, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.add_alias("CS:ALIAS", "CS:AI").await.unwrap();
        let mut created = 0;
        for record in ["CS:AI", "CS:LSO", "CS:WF", "CS:ALIAS", "CS:NONE"] {
            for field in [
                "", ".", ".VAL", ".val", ".DESC", ".INP", ".RTYP", ".MLOK", ".TIME", ".NOPE",
                ".VAL.X", ".VAL ", ".T.VAL",
            ] {
                for suffix in ["", "$", "[0:1]", "$[0:1]", "{\"ts\":{}}", ".{}", "{", "$$"] {
                    let name = format!("{record}{field}{suffix}");
                    let own =
                        db_channel_create(&db, &name).map(|c| (c.name.record_path, c.name.field));
                    let served = db_channel_create_served(&db, name.as_bytes());
                    let served = served.map(|(_, c)| (c.name.record_path, c.name.field));
                    assert_eq!(served.is_ok(), own.is_ok(), "{name}");
                    created += usize::from(own.is_ok());
                    if let (Ok(served), Ok(own)) = (served, own) {
                        assert_eq!(served, own, "{name}");
                    }
                }
            }
        }
        assert!(created > 40, "{created}");
    }
}
