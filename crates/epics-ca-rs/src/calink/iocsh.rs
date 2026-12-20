//! iocsh command for `calink` — `dbcaxr`.
//!
//! The CA-link counterpart of the bridge `pvalink::iocsh`: dump CA-link
//! state for a record, after C `dbCa.c`'s `dbcar` debug surface. There is
//! no CA pre-warm command: each record link opens its own channel at
//! `dbCaAddLink`, so a channel opened by name would serve no link.

// RTEMS-EXEC-MODEL-ALLOW(1): the flavored test drives the CA client stack,
// which needs a multi-thread tokio runtime. These run and pass in the
// exec-backend suite on the tokio driver.
use epics_base_rs::server::database::{LinkDiagnostics, LinkRef, LinkSet};
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_base_rs::server::record::ParsedLink;
use epics_base_rs::types::RecordName;

use super::resolver::CaLinkResolver;

/// `dbcaxr [<recordName>]` — print CA-link debug info after C `dbcar`
/// (`dbCaTest.c:72-154`): the CA links of the named record, or of every
/// record when the argument is absent, empty or `*` (`dbCaTest.c:72`), each
/// with its connection / value / alarm / time state, then `dbcar`'s totals.
/// The CA-link counterpart of `dbpvxr`.
///
/// Connection state and the counters come from the database's `ca` link set,
/// which answers a local CA link itself and hands the rest to this resolver:
/// C counts both kinds (`dbCaTest.c:92-102`). The value is peeked from the
/// resolver, so the report neither opens nor monitors a link.
///
/// `FLNK` is included, and must be: C `dbcar` walks
/// `pdbRecordType->link_ind[j]` — every link field of the record type, with
/// no `dbfType` filter — and prints each one whose `plink->type` is
/// `CA_LINK` (`dbCaTest.c:88-136`). An `FLNK="OTHER.PROC CA"` is such a
/// link (`dbInitLink` reaches `dbCaAddLink` for `DBF_FWDLINK` too,
/// `dbLink.c:118-142`), so hiding it here would under-report exactly the
/// links `dbcar` exists to show.
pub fn db_dbcaxr_command(resolver: CaLinkResolver) -> CommandDef {
    CommandDef::new(
        "dbcaxr",
        vec![ArgDesc {
            name: "record",
            arg_type: ArgType::String,
        }],
        "dbcaxr [<recordName>]",
        move |args: &[ArgValue], ctx: &CommandContext| {
            let target = match args.first() {
                Some(ArgValue::String(s)) if !s.is_empty() && s != "*" => Some(s),
                _ => None,
            };
            let records = match target {
                Some(rec) => {
                    ctx.println(&format!("CA links in record named '{rec}'\n"));
                    vec![RecordName::from(rec.as_bytes())]
                }
                None => {
                    ctx.println("CA links in all records\n");
                    // Aliases are kept apart from records, so this is C's
                    // walk with `dbIsAlias` skipped (`dbCaTest.c:85`).
                    ctx.db().all_record_names()
                }
            };
            let ca_lset = ctx.block_on(ctx.db().link_set("ca"));
            let mut totals = CaLinkTotals::default();
            let mut listed = false;
            for record in &records {
                listed |= report_record(
                    ctx,
                    &resolver,
                    ca_lset.as_deref(),
                    record,
                    target.is_some(),
                    &mut totals,
                );
            }
            if listed {
                ctx.println("");
            }
            totals.print(ctx);
            Ok(CommandOutcome::Continue)
        },
    )
}

/// Print `record`'s CA links and fold each into `totals`. A record with no
/// CA link is skipped unless it was `named`. Returns whether it printed.
fn report_record(
    ctx: &CommandContext,
    resolver: &CaLinkResolver,
    ca_lset: Option<&dyn LinkSet>,
    record: &RecordName,
    named: bool,
    totals: &mut CaLinkTotals,
) -> bool {
    let links = ctx.db().record_link_fields(record);
    if links.is_empty() {
        if named {
            ctx.println(&format!(
                "  '{record}': no link fields found (or record missing)"
            ));
        }
        return named;
    }
    if !named
        && !links
            .iter()
            .any(|(_, _, parsed)| matches!(parsed, ParsedLink::Ca(_)))
    {
        return false;
    }
    ctx.println(&format!("  '{record}': {} link field(s)", links.len()));
    for (field, raw, parsed) in links {
        let ParsedLink::Ca(ca) = parsed else {
            continue;
        };
        // The record's held parse: its link is the one whose channel is
        // reported.
        let link = LinkRef::new(ca.pv.as_bytes(), &ca.open);
        let name = &ca.pv;
        let diagnostics = ca_lset.and_then(|lset| ctx.block_on(lset.link_diagnostics(link)));
        let connected = diagnostics.as_ref().filter(|d| d.connected);
        totals.add(
            connected,
            ctx.db()
                .external_link_puts_coalesced_for(record, &field, name),
        );
        // A report: the value is peeked, so the link is neither opened nor
        // monitored by reading it.
        let r = resolver;
        let alarm = <CaLinkResolver as LinkSet>::alarm_severity(r, link);
        let ts = <CaLinkResolver as LinkSet>::time_stamp(r, link);
        let value = r.peek_value(link);
        ctx.println(&format!(
            "    {field}={raw:?}  {name}  connected={}",
            connected.is_some()
        ));
        if let Some(v) = value {
            ctx.println(&format!("        value={}", v.text_g()));
        }
        if let Some(sev) = alarm {
            ctx.println(&format!("        alarmSeverity={sev}"));
        }
        if let Some((s, n, _)) = ts {
            ctx.println(&format!("        timeStamp={s}.{n:09}"));
        }
    }
    true
}

/// C `dbcar`'s totals (`dbCaTest.c:93-102`, `:147-154`). The access and
/// event counts sum over connected links only, as C's do.
#[derive(Default)]
struct CaLinkTotals {
    links: u64,
    connected: u64,
    no_read_access: u64,
    no_write_access: u64,
    disconnects: u64,
    writes_prohibited: u64,
}

impl CaLinkTotals {
    fn add(&mut self, connected: Option<&LinkDiagnostics>, writes_prohibited: u64) {
        self.links += 1;
        let Some(d) = connected else {
            return;
        };
        self.connected += 1;
        self.no_read_access += u64::from(!d.read_access);
        self.no_write_access += u64::from(!d.write_access);
        self.disconnects += d.n_disconnect;
        self.writes_prohibited += writes_prohibited;
    }

    fn print(&self, ctx: &CommandContext) {
        ctx.println(&format!(
            "Total {} CA link{}; {} connected, {} not connected.",
            self.links,
            if self.links == 1 { "" } else { "s" },
            self.connected,
            self.links - self.connected,
        ));
        ctx.println(&format!(
            "    {} can't read, {} can't write.  ({} disconnects, {} writes prohibited)\n",
            self.no_read_access, self.no_write_access, self.disconnects, self.writes_prohibited,
        ));
    }
}

/// Convenience: build the full `calink` iocsh command set bound to
/// `resolver`. Drop the result into
/// [`epics_base_rs::server::ioc_app::IocRunConfig::shell_commands`].
pub fn register_calink_commands(resolver: CaLinkResolver) -> Vec<CommandDef> {
    vec![db_dbcaxr_command(resolver)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_resolver() -> CaLinkResolver {
        CaLinkResolver::new(epics_base_rs::runtime::task::Reactor::current().expect("test runtime"))
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn register_calink_commands_returns_dbcaxr() {
        let r = dummy_resolver();
        let cmds = register_calink_commands(r);
        let names: Vec<&str> = cmds.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["dbcaxr"]);
    }

    #[epics_macros_rs::epics_test]
    async fn dbcaxr_star_reports_all_records() {
        use epics_base_rs::server::records::ai::AiRecord;
        let cmd = db_dbcaxr_command(dummy_resolver());
        let db = std::sync::Arc::new(epics_base_rs::server::database::PvDatabase::new());
        for (record, inp) in [("REC:A", "FAR:A CA"), ("REC:B", "FAR:B CA")] {
            db.add_record(record, Box::new(AiRecord::new(0.0)))
                .await
                .unwrap();
            db.put_pv_static(format!("{record}.INP"), inp)
                .await
                .unwrap();
        }
        let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
        // The handler's `block_on` refuses a runtime thread; iocsh's is not one.
        let (star, empty) = std::thread::spawn(move || {
            let ctx = CommandContext::new(db, bridge);
            let report = |arg: &str| {
                let tmp = tempfile::NamedTempFile::new().unwrap();
                epics_base_rs::runtime::stdio::redirect_stdout(
                    std::fs::File::create(tmp.path()).unwrap(),
                    || cmd.handler.call(&[ArgValue::String(arg.into())], &ctx),
                )
                .unwrap();
                std::fs::read_to_string(tmp.path()).unwrap()
            };
            (report("*"), report(""))
        })
        .join()
        .unwrap();
        for shown in ["'REC:A'", "\"FAR:A CA\"", "'REC:B'", "\"FAR:B CA\""] {
            assert!(star.contains(shown), "{shown} missing from:\n{star}");
        }
        assert!(star.contains("Total 2 CA links;"), "{star}");
        assert_eq!(star, empty);
    }
}
