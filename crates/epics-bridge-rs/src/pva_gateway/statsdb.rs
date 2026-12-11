//! p4p's `statsdb`: each update's traffic tables in an sqlite file.

// RTEMS-EXEC-MODEL-ALLOW(1): the module is tokio_backend-only
// (pva_gateway/mod.rs), so it never builds on the exec backend.

use std::path::{Path, PathBuf};

use epics_base_rs::runtime::task::Reactor;
use rusqlite::{Connection, params};

use super::error::{GwError, GwResult};
use super::status::Bandwidth;

/// p4p `GWStats.__init__`'s script, byte for byte: `sqlite_master` keeps
/// each `CREATE TABLE` as written, and the schema is what readers rely on,
/// down to `us.usname REAL`.
const SCHEMA: &str = include_str!("statsdb.sql");

/// The file p4p's `GWStats` keeps its tables in, rewritten every status
/// period.
pub(crate) struct StatsDb {
    path: PathBuf,
    reactor: Reactor,
}

impl StatsDb {
    /// Drop and create the tables, as p4p does at startup.
    pub(crate) fn create(path: PathBuf, reactor: Reactor) -> GwResult<Self> {
        Connection::open(&path)
            .and_then(|c| c.execute_batch(SCHEMA))
            .map_err(|e| GwError::Other(format!("statsdb '{}': {e}", path.display())))?;
        Ok(Self { path, reactor })
    }

    /// Replace every table's rows with `bw`'s, in one transaction.
    pub(crate) async fn write(&self, bw: Bandwidth) {
        let path = self.path.clone();
        let written = self
            .reactor
            .spawn_blocking(move || replace(&path, &bw))
            .await;
        match written {
            Ok(Ok(())) => {}
            Ok(Err(e)) => tracing::warn!("statsdb '{}': {e}", self.path.display()),
            Err(e) => tracing::warn!("statsdb '{}': writer failed: {e}", self.path.display()),
        }
    }
}

fn replace(path: &Path, bw: &Bandwidth) -> rusqlite::Result<()> {
    let mut conn = Connection::open(path)?;
    let tx = conn.transaction()?;
    for table in ["us", "ds", "usbyname", "dsbyname", "usbypeer", "dsbypeer"] {
        tx.execute(&format!("DELETE FROM {table}"), [])?;
    }
    {
        let mut us = tx.prepare("INSERT INTO us VALUES (?,?,?,?,?,?)")?;
        for r in &bw.us {
            us.execute(params![r.usname, r.optx, r.oprx, r.peer, r.trtx, r.trrx])?;
        }
        let mut ds = tx.prepare("INSERT INTO ds VALUES (?,?,?,?,?,?,?,?)")?;
        for d in &bw.ds {
            let r = &d.row;
            ds.execute(params![
                r.usname, d.dsname, r.optx, r.oprx, d.account, r.peer, r.trtx, r.trrx
            ])?;
        }
        for (table, groups) in [
            ("usbyname", bw.us_by_name()),
            ("dsbyname", bw.ds_by_name()),
            ("usbypeer", bw.us_by_peer()),
        ] {
            let mut st = tx.prepare(&format!("INSERT INTO {table} VALUES (?,?,?)"))?;
            for g in &groups {
                st.execute(params![g.name, g.tx, g.rx])?;
            }
        }
        let mut st = tx.prepare("INSERT INTO dsbypeer VALUES (?,?,?,?)")?;
        for g in &bw.ds_by_peer() {
            st.execute(params![g.account, g.name, g.tx, g.rx])?;
        }
    }
    tx.commit()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pva_gateway::status::{DsRow, Row};
    use rusqlite::types::Value::{self, Integer, Real};

    fn text(s: &str) -> Value {
        Value::Text(s.into())
    }

    fn rows(conn: &Connection, sql: &str) -> Vec<Vec<Value>> {
        let mut st = conn.prepare(sql).unwrap();
        let n = st.column_count();
        st.query_map([], |r| (0..n).map(|i| r.get(i)).collect())
            .unwrap()
            .collect::<Result<_, _>>()
            .unwrap()
    }

    /// An update leaves exactly its own rows, typed as p4p's file holds
    /// them (`us.optx` is INTEGER affinity): the previous update's rows are
    /// gone, not appended to.
    #[tokio::test]
    async fn an_update_replaces_every_table_with_its_rows() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("stats.db");
        let db = StatsDb::create(path.clone(), Reactor::current().unwrap()).unwrap();
        let row = Row {
            usname: "ST:A".into(),
            peer: "10.0.0.1:5075".into(),
            optx: 4.0,
            oprx: 2.5,
            trtx: 8.0,
            trrx: 6.0,
        };
        let bw = Bandwidth {
            us: vec![row.clone()],
            ds: vec![DsRow {
                row: Row {
                    peer: "10.0.0.2:40000".into(),
                    ..row
                },
                dsname: "AL:A".into(),
                account: "alice".into(),
            }],
        };
        db.write(bw.clone()).await;
        db.write(bw).await;

        let conn = Connection::open(&path).unwrap();
        let r = |sql: &str| rows(&conn, sql);
        assert_eq!(
            r("SELECT * FROM us"),
            [[
                text("ST:A"),
                Integer(4),
                Real(2.5),
                text("10.0.0.1:5075"),
                Real(8.0),
                Real(6.0)
            ]]
        );
        assert_eq!(
            r("SELECT * FROM ds"),
            [[
                text("ST:A"),
                text("AL:A"),
                Real(4.0),
                Real(2.5),
                text("alice"),
                text("10.0.0.2:40000"),
                Real(8.0),
                Real(6.0)
            ]]
        );
        assert_eq!(
            r("SELECT * FROM usbyname"),
            [[text("ST:A"), Real(4.0), Real(2.5)]]
        );
        assert_eq!(
            r("SELECT * FROM dsbyname"),
            [[text("ST:A"), Real(4.0), Real(2.5)]]
        );
        assert_eq!(
            r("SELECT * FROM usbypeer"),
            [[text("10.0.0.1:5075"), Real(8.0), Real(6.0)]]
        );
        assert_eq!(
            r("SELECT * FROM dsbypeer"),
            [[text("alice"), text("10.0.0.2:40000"), Real(8.0), Real(6.0)]]
        );
    }
}
