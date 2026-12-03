// RTEMS-EXEC-MODEL-ALLOW(1): a sync test that hand-builds its own tokio runtime; runs and passes in the exec-backend suite.
//! The iocsh *variable* table and the `var` command — C
//! `iocshRegisterVariable` (`iocsh.cpp:715-765`) and `varCallFunc` /
//! `varHandler` (`iocsh.cpp:1388-1471`).
//!
//! C keeps variables in a table separate from the command table: an
//! entry is a name, a type and a pointer straight at a process global,
//! and `var` reads or writes through that pointer. A knob that C
//! registers this way is spelled `var <name> <value>` in a startup
//! script, never as a command of its own.
//!
//! # What a softIoc has here that this table does not
//!
//! Measured on `softIoc` R7.0.10: a bare `var` lists 24 names, and the
//! same command here lists 14, thirteen of which are C's. The 24 arrive by
//! two routes —
//! `registerAllRecordDeviceDrivers.cpp` copies the 22 `variable()` lines
//! of `softIoc.dbd` into the iocsh table, and `libComRegister.c:518-520`
//! adds `asCheckClientIP` and `freeListBypass` directly. The gap is not a
//! registration oversight; it is that a name here must be backed by a
//! settable global, and for most of C's it names something this port
//! either implements with the default hard-wired or does not have at all.
//! Each of the 24, with its reason:
//!
//! **Registered here (13).** `asCheckClientIP`, from
//! `access_commands`; `dbRecordsOnceOnly` and `dbQuietMacroWarnings`,
//! from `commands`; and the ten knobs `seeded_knobs` seeds:
//! `boHIGHlimit`, `boHIGHprecision`, `calcoutODLYlimit`,
//! `calcoutODLYprecision`, `histogramSDELprecision`, `seqDLYlimit`,
//! `seqDLYprecision`, `callbackParallelThreadsDefault`,
//! `dbTemplateMaxVars` and `dbAccessDebugPUTF`. The first nine were a
//! `const` or a computing function until they were registered; a name in this table has to reach a global
//! something actually reads, or `var seqDLYlimit 5000` lists and echoes a
//! value nothing uses, which looks like it worked. Three of them are C
//! `double`s, which is what
//! [`crate::server::iocsh::vars::VarAccess::Double`] is for.
//!
//! **C `printf` debug switches with no counterpart here (6).**
//! `asCaDebug` (`asCa.c:102`), `atExitDebug` (`epicsExit.c:91`),
//! `CASDEBUG` (`camessage.c:328`), `dbJLinkDebug` (`dbJLink.c:33`),
//! `lnkDebug_debug` (`lnkDebug.c:33`), `logClientDebug` (`logClient.c:73`).
//! Every one
//! guards `printf`/`errlogPrintf` statements in its own C file, and this
//! port carries no equivalent statements for the knob to switch on.
//!
//! **Behaviour this port does not have (5).** `dbBptNotMonotonic` — the
//! lax breakpoint-table rules it opts into are not modelled, so the
//! strict ones always apply ([`crate::server::cvt_bpt`]).
//! `dbConvertStrict` — it picks between two string→field parsers
//! (`dbStaticRun.c:409-430`) and there is only one here.
//! `dbRecordsAbcSorted` — it sorts the record list
//! as the database loads (`dbLexRoutines.c:334`).
//! `dbThreadRealtimeLock` —
//! it gates the `mlockall` at `iocInit.c:225`, and nothing in this
//! workspace calls `mlockall`. `freeListBypass` — it turns off the
//! recycling pool in `freeListLib.c:61`, which Rust allocation replaces.
//!
//! # The fourteenth, which C's 24 do not include
//!
//! `scanParallelThreadsDefault`. `dbCore.dbd:33` declares it on the
//! parallel-scan branch this port tracks (epics-base #998) and R7.0.10
//! does not have it at all, so it sits outside the census above;
//! `seeded_knobs` seeds it alongside the nine.

use std::collections::BTreeMap;
use std::sync::{LazyLock, Mutex};

use super::registry::*;

/// How `var` reaches one knob. C's `iocshVarDef` carries a raw `pval`
/// into the global; a Rust port cannot hand out that pointer, so an
/// entry carries the accessor pair for the same global instead. The
/// knob therefore stays the single owner of its value — the table
/// holds no copy that could drift out of step with it.
///
/// C's `varHandler` also has a runtime `default:` arm refusing every
/// `iocshArg*` type that is not int or double; here the type is the
/// enum, so an unhandled type cannot be constructed.
pub enum VarAccess {
    /// C `iocshArgInt`, a knob whose global is a C `int`. The accessors
    /// widen to `i64` so one arm serves every int-shaped knob; the
    /// truncation back to the knob's own width happens in its setter,
    /// as C's `*(int *)v->pval = ltmp` truncates a `long`.
    Int { get: fn() -> i64, set: fn(i64) },
    /// C `iocshArgDouble`.
    Double { get: fn() -> f64, set: fn(f64) },
}

/// One entry of the iocsh variable table.
pub struct VarDef {
    pub name: &'static str,
    pub access: VarAccess,
}

/// C's `iocshVariableHead` is a process global kept sorted by name, and
/// so is this — `var` with no argument lists in name order.
static VARIABLES: LazyLock<Mutex<BTreeMap<&'static str, VarDef>>> = LazyLock::new(|| {
    Mutex::new(
        seeded_knobs()
            .into_iter()
            .map(|def| (def.name, def))
            .collect(),
    )
});

/// The knobs C registers from a `.dbd` `variable()` line rather than from
/// a C file — seven out of the record `.dbd`s via the generated
/// `<app>_registerRecordDeviceDriver` (`registerRecordDeviceDriver.pl:270`)
/// and `dbAccessDebugPUTF`, `dbTemplateMaxVars`,
/// `callbackParallelThreadsDefault` and `scanParallelThreadsDefault` out of
/// `dbCore.dbd:26-33`.
/// This port resolves its vendored `.dbd`s at build time and has no such
/// runtime registrar to hang them off, so the table is born holding them;
/// that is what keeps it and
/// [`crate::server::record::dbd_generated::VARIABLES`] in step by
/// construction instead of by somebody calling a registration function in
/// the right order.
///
/// Each accessor pair reaches the same global its record reads, and reads
/// it where C does — inside the `get_precision` / `get_control_double`
/// equivalent, per request. So `var seqDLYlimit 5000` changes what the
/// NEXT client request reports about `DLYn`, on records that already
/// exist, exactly as C's `seqRecord.c:342-353` does by loading the global
/// on every call rather than caching it at init.
fn seeded_knobs() -> Vec<VarDef> {
    use crate::server::records::{bo, calcout, histogram, seq};
    vec![
        // C `callbackParallelThreadsDefault` — from `dbCore.dbd:32`
        // rather than a record `.dbd`, but the same shape of knob: a
        // process `int` that `callbackParallelThreads(0, ...)` reads at
        // the point of use (`callback.c:170`).
        VarDef {
            name: "callbackParallelThreadsDefault",
            access: VarAccess::Int {
                get: || {
                    crate::runtime::background::callback_executor::parallel_threads_default() as i64
                },
                set: |value| {
                    crate::runtime::background::callback_executor::set_parallel_threads_default(
                        value as i32,
                    )
                },
            },
        },
        // C `scanParallelThreadsDefault` — `dbCore.dbd:33`, the same
        // shape: an `int` global (`dbScan.c:158`) that
        // `scanParallelThreads(0, ...)` reads at the point of use
        // (`dbScan.c:296`), so `var scanParallelThreadsDefault 4` changes
        // what the next `scanParallelThreads 0` resolves to.
        VarDef {
            name: "scanParallelThreadsDefault",
            access: VarAccess::Int {
                get: || crate::server::scan::parallel_threads_default() as i64,
                set: |value| crate::server::scan::set_parallel_threads_default(value as i32),
            },
        },
        // C `dbTemplateMaxVars` — `dbCore.dbd:29`, like
        // `callbackParallelThreadsDefault` above: an `int` global in
        // `dbLoadTemplate.y:45` that `pattern_name` reads at the point of
        // use (`:159`), so `var dbTemplateMaxVars 200` raises the ceiling
        // for the next `dbLoadTemplate` and not only for the next IOC.
        VarDef {
            name: "dbTemplateMaxVars",
            access: VarAccess::Int {
                get: || crate::server::db_loader::db_template_max_vars() as i64,
                set: |value| crate::server::db_loader::set_db_template_max_vars(value as i32),
            },
        },
        // C `dbAccessDebugPUTF` — `dbCore.dbd:26`, an `int` global
        // (`dbAccess.c:69`) that a put-driven process reads when it defers
        // a TPRO record to RPRO.
        VarDef {
            name: "dbAccessDebugPUTF",
            access: VarAccess::Int {
                get: || crate::server::database::db_access_debug_putf() as i64,
                set: |value| crate::server::database::set_db_access_debug_putf(value as i32),
            },
        },
        VarDef {
            name: "boHIGHlimit",
            access: VarAccess::Double {
                get: bo::bo_high_limit,
                set: bo::set_bo_high_limit,
            },
        },
        VarDef {
            name: "boHIGHprecision",
            access: VarAccess::Int {
                get: || bo::bo_high_precision() as i64,
                set: |value| bo::set_bo_high_precision(value as i32),
            },
        },
        VarDef {
            name: "calcoutODLYlimit",
            access: VarAccess::Double {
                get: calcout::calcout_odly_limit,
                set: calcout::set_calcout_odly_limit,
            },
        },
        VarDef {
            name: "calcoutODLYprecision",
            access: VarAccess::Int {
                get: || calcout::calcout_odly_precision() as i64,
                set: |value| calcout::set_calcout_odly_precision(value as i32),
            },
        },
        VarDef {
            name: "histogramSDELprecision",
            access: VarAccess::Int {
                get: || histogram::histogram_sdel_precision() as i64,
                set: |value| histogram::set_histogram_sdel_precision(value as i32),
            },
        },
        VarDef {
            name: "seqDLYlimit",
            access: VarAccess::Double {
                get: seq::seq_dly_limit,
                set: seq::set_seq_dly_limit,
            },
        },
        VarDef {
            name: "seqDLYprecision",
            access: VarAccess::Int {
                get: || seq::seq_dly_precision() as i64,
                set: |value| seq::set_seq_dly_precision(value as i32),
            },
        },
    ]
}

/// The variable half of C `iocshFree` (`iocsh.cpp:796-802`): the table goes
/// back to what it is born holding, the knobs C's next
/// `registerRecordDeviceDriver` registers again.
pub(super) fn free() {
    *VARIABLES.lock().unwrap_or_else(|e| e.into_inner()) = seeded_knobs()
        .into_iter()
        .map(|def| (def.name, def))
        .collect();
}

/// C `iocshRegisterVariable`. Re-registering the same name is a no-op,
/// which is what C's `found` branch amounts to for a table whose entries
/// all point at their own global.
pub fn register_variable(def: VarDef) {
    VARIABLES
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .entry(def.name)
        .or_insert(def);
}

/// Every registered variable name, sorted — C's `iocshVariableHead`
/// walk in `iocsh_complete_variable` (`iocsh.cpp:479-500`), which the
/// completer offers for `var`'s first argument.
pub fn variable_names() -> Vec<&'static str> {
    VARIABLES
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .keys()
        .copied()
        .collect()
}

/// Register the `var` command. C registers it from
/// `iocshRegisterVariable` the first time a variable appears
/// (`iocsh.cpp:725-726`), so a shell with an empty table has no `var`.
/// Kept as C's rule rather than as a live guard: the table here is seeded
/// with [`seeded_knobs`], so it is never empty and `var` is always there,
/// which is also true of any C IOC that loaded a `.dbd` declaring one.
pub(crate) fn register(registry: &mut CommandRegistry) {
    if VARIABLES
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .is_empty()
    {
        return;
    }
    registry.register(cmd_var());
}

/// C `varHandler(v, NULL)` — `int %s = %d` / `double %s = %g` on stdout
/// (`iocsh.cpp:1400-1408`). The `%g` is a bare one, so six significant
/// digits.
fn show(ctx: &CommandContext, def: &VarDef) {
    match &def.access {
        VarAccess::Int { get, .. } => ctx.println(&format!("int {} = {}", def.name, get())),
        VarAccess::Double { get, .. } => ctx.println(&format!(
            "double {} = {}",
            def.name,
            epics_libcom_rs::cfmt::CFloat(get()).g()
        )),
    }
}

fn cmd_var() -> CommandDef {
    CommandDef::new(
        "var",
        vec![
            ArgDesc {
                name: "[variable",
                arg_type: ArgType::String,
            },
            // C `varCmdArg1` (`iocsh.cpp:704`) carries the opening
            // bracket of the nested optional group, so the pair reads
            // `var [variable [value]]`.
            ArgDesc {
                name: "[value]]",
                arg_type: ArgType::String,
            },
        ],
        concat!(
            "Print all, print single variable or set value to single variable\n",
            "  (default) - print all variables and their values defined in database definitions files\n",
            "  variable  - if only parameter print value for this variable\n",
            "  value     - set the value to variable",
        ),
        |args: &[ArgValue], ctx: &CommandContext| {
            let name = match args.first() {
                Some(ArgValue::String(s)) => Some(s),
                _ => None,
            };
            // `strtol`/`epicsStrtod` read bytes; a non-UTF-8 one is no
            // digit to either parser.
            let value = match args.get(1) {
                Some(ArgValue::String(s)) => Some(s.to_str_lossy()),
                _ => None,
            };
            let table = VARIABLES.lock().unwrap_or_else(|e| e.into_inner());

            let Some(value) = value else {
                // No value: the name is an `epicsStrGlobMatch` pattern.
                let mut found = false;
                for def in table.values() {
                    if name.is_none_or(|pattern| {
                        super::commands::epics_strn_glob_match(
                            def.name.as_bytes(),
                            def.name.len(),
                            pattern.as_bytes(),
                        )
                    }) {
                        show(ctx, def);
                        found = true;
                    }
                }
                if !found && let Some(name) = name {
                    // C `varCallFunc` writes both of its refusals straight
                    // to `epicsGetStderr()` and fails the line with a bare
                    // `iocshSetError(1)` (`iocsh.cpp:1460-1464`,
                    // `:1468-1472`) — no `showError`, so no `ERROR <file>
                    // line <n>: ` frame around either sentence. Returning
                    // `Err` here added one.
                    ctx.eprintln(&format!("No known vars match '{name}'."));
                    return Ok(CommandOutcome::Failed);
                }
                return Ok(CommandOutcome::Continue);
            };

            // With a value the name is looked up exactly, not globbed.
            let Some(def) = name
                .and_then(|name| name.to_str().ok())
                .and_then(|name| table.get(name))
            else {
                // The set path's own sentence, unframed for the same
                // reason (`iocsh.cpp:1468-1472`).
                let name = name.map(|n| n.to_str_lossy()).unwrap_or_default();
                ctx.eprintln(&format!("No known var '{name}'."));
                return Ok(CommandOutcome::Failed);
            };
            match &def.access {
                // `strtol(setString, &endp, 0)` taken whole and non-empty,
                // its `long` stored through an `int *` (iocsh.cpp:1420-1428).
                VarAccess::Int { set, .. } => match crate::types::c_parse::strtol(&*value, 0) {
                    (parsed, end) if !value.is_empty() && end == value.len() => {
                        set(i64::from(parsed as i32))
                    }
                    // C leaves the variable alone and prints, but does
                    // not fail the command (`varHandler` never calls
                    // `iocshSetError`).
                    _ => ctx.eprintln(&format!("Invalid integer, var '{}' not changed.", def.name)),
                },
                // C reaches `epicsStrtod` from here and from `cvtArg`
                // alike, so both go through the one port of it.
                VarAccess::Double { set, .. } => {
                    match super::registry::epics_strtod_whole(&value) {
                        Some(parsed) => set(parsed),
                        None => ctx
                            .eprintln(&format!("Invalid double, var '{}' not changed.", def.name)),
                    }
                }
            }
            Ok(CommandOutcome::Continue)
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::access_security::{as_check_client_ip, set_as_check_client_ip};
    use crate::server::database::PvDatabase;
    use std::sync::Arc;

    fn make_ctx() -> CommandContext {
        let rt = tokio::runtime::Runtime::new().unwrap();
        let db = Arc::new(PvDatabase::new());
        let bridge = {
            let _guard = rt.enter();
            crate::runtime::task::BlockingBridge::capture()
        };
        let ctx = CommandContext::new(db, bridge);
        std::mem::forget(rt);
        ctx
    }

    /// The command's stdout when the line succeeds, and the bytes it put
    /// on the DIAGNOSTIC stream when the line fails — C's `var` refusals
    /// are written there and the line is failed by a bare
    /// `iocshSetError(1)`, so the stream is the only place the sentence
    /// exists and there is no shell diagnostic to read instead.
    fn run_var(ctx: &CommandContext, tokens: &[&str]) -> Result<String, String> {
        let mut reg = CommandRegistry::new();
        super::super::commands::register_builtins(&mut reg);
        let cmd = reg.get("var").expect("`var` must be registered").clone();
        let tokens: Vec<IocshString> = tokens.iter().map(|t| IocshString::from(*t)).collect();
        let args = parse_args(&tokens, &cmd.args).unwrap();
        let out_tmp = tempfile::NamedTempFile::new().unwrap();
        let err_tmp = tempfile::NamedTempFile::new().unwrap();
        let (out_path, err_path) = (out_tmp.path().to_path_buf(), err_tmp.path().to_path_buf());
        let mut failed = false;
        ctx.with_error(std::fs::File::create(&err_path).unwrap(), || {
            ctx.with_output(std::fs::File::create(&out_path).unwrap(), || {
                failed = matches!(
                    cmd.handler.call(&args, ctx),
                    Ok(CommandOutcome::Failed) | Err(_)
                );
            });
        });
        if failed {
            Err(std::fs::read_to_string(&err_path).unwrap())
        } else {
            Ok(std::fs::read_to_string(&out_path).unwrap())
        }
    }

    /// `dbTemplateMaxVars` is a `.dbd` `variable()` knob (`dbCore.dbd:29`)
    /// over the `int` at `dbLoadTemplate.y:45`, so C reaches it with `var`
    /// and the substitution parser reads the global at the point of use.
    ///
    /// Measured on softIoc: `var dbTemplateMaxVars 200` then
    /// `var dbTemplateMaxVars` prints `int dbTemplateMaxVars = 200`, and
    /// the next `dbLoadTemplate` accepts 200 pattern names.
    #[test]
    fn var_reads_and_writes_db_template_max_vars() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::server::db_loader::{db_template_max_vars, set_db_template_max_vars};

        let ctx = make_ctx();
        let restore = db_template_max_vars();
        assert_eq!(restore, 100, "C `int dbTemplateMaxVars = 100`");
        assert_eq!(
            run_var(&ctx, &["dbTemplateMaxVars"]).unwrap(),
            "int dbTemplateMaxVars = 100\n"
        );
        assert_eq!(run_var(&ctx, &["dbTemplateMaxVars", "200"]).unwrap(), "");
        assert_eq!(
            db_template_max_vars(),
            200,
            "`var` must reach the global the parser reads, not a copy"
        );
        assert_eq!(
            run_var(&ctx, &["dbTemplateMaxVars"]).unwrap(),
            "int dbTemplateMaxVars = 200\n"
        );
        set_db_template_max_vars(restore);
    }

    /// C keeps `asCheckClientIP` in the iocsh *variable* table
    /// (`libComRegister.c:475-479`, `:518-520` at `R7.0.10`) and reaches it with
    /// `var`, which prints nothing when setting and `int NAME = V` when
    /// reading (`iocsh.cpp:1388-1471`).
    #[test]
    fn var_reads_and_writes_as_check_client_ip() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let ctx = make_ctx();
        let mut reg = CommandRegistry::new();
        super::super::commands::register_builtins(&mut reg);
        assert!(
            reg.get("var").is_some(),
            "C registers `var` (iocsh.cpp:708)"
        );
        assert!(
            reg.get("asCheckClientIP").is_none(),
            "C registers asCheckClientIP as a variable, never as a command"
        );

        let restore = as_check_client_ip();
        assert_eq!(
            run_var(&ctx, &["asCheckClientIP", "1"]).unwrap(),
            "",
            "C `var` prints nothing when it sets"
        );
        assert!(as_check_client_ip(), "`var` must reach the real knob");
        assert_eq!(
            run_var(&ctx, &["asCheckClientIP"]).unwrap(),
            "int asCheckClientIP = 1\n"
        );
        // A bare name is an `epicsStrGlobMatch` pattern, and a bare
        // `var` lists the whole table.
        assert_eq!(
            run_var(&ctx, &["asCheck*"]).unwrap(),
            "int asCheckClientIP = 1\n"
        );
        assert!(
            run_var(&ctx, &[])
                .unwrap()
                .contains("int asCheckClientIP = 1")
        );

        // Measured on `bin/linux-x86_64/softIoc`
        // (R7.0.10-146-g8f5015b663d764ad75df), script `w3.cmd` holding
        // `var nosuchvar 5` then `var nosuchvar`: stderr carried
        // `No known var \'nosuchvar\'.` and `No known vars match
        // \'nosuchvar\'.` and nothing else — neither line wore the
        // `ERROR w3.cmd line <n>: ` frame the shell puts on its own
        // diagnostics.
        assert_eq!(
            run_var(&ctx, &["noSuchVar"]).unwrap_err(),
            "No known vars match 'noSuchVar'.\n"
        );
        assert_eq!(
            run_var(&ctx, &["noSuchVar", "1"]).unwrap_err(),
            "No known var 'noSuchVar'.\n"
        );

        // C parses with `strtol(s, &endp, 0)`, and an unparsable value
        // leaves the variable alone without failing the command.
        assert_eq!(run_var(&ctx, &["asCheckClientIP", "0x0"]).unwrap(), "");
        assert!(!as_check_client_ip());
        assert_eq!(run_var(&ctx, &["asCheckClientIP", "nope"]).unwrap(), "");
        assert!(!as_check_client_ip());

        set_as_check_client_ip(restore);
    }

    /// The invariant that keeps this table honest: every name in it must
    /// reach a real global. C's entries hold a pointer straight at one so
    /// the question cannot arise there; here an entry holds an accessor
    /// pair, and nothing in the type stops a knob being registered with a
    /// getter reading a value no setter feeds. `var` would then list and
    /// echo a setting that changes nothing — worse than an absent name,
    /// because it looks like it worked, and it is exactly the shape the
    /// seven record knobs would take if they were registered while their
    /// values are still `const`. This walks whatever is registered rather
    /// than a fixed list, so a knob added later is covered without
    /// touching the test.
    #[test]
    fn every_registered_variable_round_trips_a_write() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let ctx = make_ctx();
        let mut reg = CommandRegistry::new();
        super::super::commands::register_builtins(&mut reg);
        let names = variable_names();
        assert!(!names.is_empty(), "an empty table makes this vacuous");
        for name in names {
            let before = run_var(&ctx, &[name]).unwrap();
            // 0 and 1 rather than two arbitrary numbers: a knob backed by
            // a bool stores every non-zero value identically.
            run_var(&ctx, &[name, "0"]).unwrap();
            let zero = run_var(&ctx, &[name]).unwrap();
            run_var(&ctx, &[name, "1"]).unwrap();
            let one = run_var(&ctx, &[name]).unwrap();
            assert_ne!(zero, one, "`var {name}` does not reach a real global");

            let original = before
                .rsplit_once(" = ")
                .expect("C prints `<type> <name> = <value>`")
                .1
                .trim();
            run_var(&ctx, &[name, original]).unwrap();
            assert_eq!(run_var(&ctx, &[name]).unwrap(), before, "{name} restored");
        }
    }

    /// The seven record knobs C's softIoc lists are exactly the ones this
    /// port's vendored record `.dbd` declares, with C's types. That is
    /// what makes them the representable group: the names and types are
    /// already right, and only the `const` values behind them stand
    /// between here and a working `var`.
    #[test]
    fn the_vendored_dbd_declares_cs_record_knobs() {
        let got: Vec<(&str, &str)> = crate::server::record::dbd_generated::VARIABLES.to_vec();
        assert_eq!(
            got,
            vec![
                ("boHIGHlimit", "double"),
                ("boHIGHprecision", "int"),
                ("calcoutODLYlimit", "double"),
                ("calcoutODLYprecision", "int"),
                ("histogramSDELprecision", "int"),
                ("seqDLYlimit", "double"),
                ("seqDLYprecision", "int"),
            ]
        );
        // And every one of them is in the table, under the arm its
        // declared type calls for. This is the join that keeps the two
        // lists from drifting: a knob added to the vendored `.dbd`
        // without a `seeded_knobs` entry, or entered with the wrong
        // arm, fails here.
        let table = VARIABLES.lock().unwrap_or_else(|e| e.into_inner());
        for (name, dtype) in &got {
            let def = table
                .get(name)
                .unwrap_or_else(|| panic!("{name} is declared by the .dbd but not registered"));
            let arm = match def.access {
                VarAccess::Int { .. } => "int",
                VarAccess::Double { .. } => "double",
            };
            assert_eq!(&arm, dtype, "{name}");
        }
    }

    /// `callbackParallelThreadsDefault` is one of the two seeded knobs
    /// that are not record `.dbd` variables, so the join above cannot
    /// cover it. Its
    /// default is C's post-registration value — `epicsThreadGetCPUs()`
    /// (`dbIocRegister.c:639`), not the `2` `callback.c:69` declares — and
    /// a write must move it without moving the processor count the
    /// negative arm of `callbackParallelThreads` reads.
    #[test]
    fn the_callback_default_is_the_cpu_count_and_is_settable() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::background::callback_executor as cb;
        let ctx = make_ctx();
        let cpus = cb::cpu_count();
        assert!(cpus >= 1);
        assert_eq!(
            run_var(&ctx, &["callbackParallelThreadsDefault"]).unwrap(),
            format!("int callbackParallelThreadsDefault = {cpus}\n")
        );

        assert_eq!(
            run_var(&ctx, &["callbackParallelThreadsDefault", "7"]).unwrap(),
            ""
        );
        assert_eq!(cb::parallel_threads_default(), 7);
        assert_eq!(
            cb::cpu_count(),
            cpus,
            "the knob and the processor count are two globals, not one"
        );

        // C's `int`, so a negative is writable; `callback.c:171` is what
        // floors it, not the setter.
        assert_eq!(
            run_var(&ctx, &["callbackParallelThreadsDefault", "-2"]).unwrap(),
            ""
        );
        assert_eq!(cb::parallel_threads_default(), -2);
        cb::set_parallel_threads_default(cpus);
    }

    /// The other seeded knob with no record `.dbd` behind it. Registering
    /// it is worth something only if the command reads the same global —
    /// C's header makes that one claim, not two: "Helper count used by
    /// `scanParallelThreads(0)`; also an iocsh variable"
    /// (`dbScan.h:149-150`).
    #[test]
    fn var_scan_parallel_threads_default_is_what_the_command_resolves_zero_to() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::server::scan;
        let ctx = make_ctx();
        let restore = scan::parallel_threads_default();
        assert_eq!(restore, 8, "C `int scanParallelThreadsDefault = 8`");
        assert_eq!(
            run_var(&ctx, &["scanParallelThreadsDefault"]).unwrap(),
            "int scanParallelThreadsDefault = 8\n"
        );

        // The zero arm caps the knob at CPUs - 1 (`dbScan.c:307-314`), so a
        // knob at or above the cap resolves to the cap and the command would
        // pass this test while ignoring the global entirely. Seed it one
        // below the cap instead: then the resolved count can only have come
        // from the knob. Two CPUs or fewer leave no room for that, and there
        // the claim is only the cap — C's own test computes the same min
        // (`dbScanParallelTest.c::runWith`).
        let cap = crate::runtime::background::callback_executor::cpu_count() as i32 - 1;
        let seed = if cap >= 2 { (cap - 1).min(5) } else { 5 };
        let want = seed.min(cap).max(0);
        assert_eq!(
            run_var(&ctx, &["scanParallelThreadsDefault", &seed.to_string()]).unwrap(),
            ""
        );
        // `0 -1`: the count comes from the knob, the reserve from the
        // argument, so nothing else can be what moved the count.
        let mut reg = CommandRegistry::new();
        super::super::commands::register_builtins(&mut reg);
        let cmd = reg
            .get("scanParallelThreads")
            .expect("`scanParallelThreads` must be registered")
            .clone();
        let tokens: Vec<IocshString> = ["0", "-1"].iter().map(|t| IocshString::from(*t)).collect();
        let args = parse_args(&tokens, &cmd.args).unwrap();
        assert!(matches!(
            cmd.handler.call(&args, &ctx),
            Ok(CommandOutcome::Continue)
        ));
        assert_eq!(
            scan::parallel_threads(),
            (want, 0),
            "knob {seed} capped at CPUs - 1 = {cap}"
        );

        scan::set_parallel_threads_default(restore);
        scan::set_parallel_threads(0, 0);
    }

    /// What registering them is for: `var` must move the value the
    /// record serves, on a record that already exists. C reads the
    /// global inside `get_precision` / `get_control_double`
    /// (`boRecord.c:304`, `:314`) rather than caching it at init, so a
    /// knob written after a record was created still reaches it.
    #[test]
    fn a_var_write_moves_what_an_existing_record_serves() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::server::record::Record;
        let ctx = make_ctx();
        let rec = crate::server::records::bo::BoRecord::new(0);

        let before = rec.field_metadata_override("HIGH").expect("bo serves HIGH");
        assert_eq!(before.precision, Some(2));
        assert_eq!(before.ctrl_limits, Some((100000.0, 0.0)));

        assert_eq!(run_var(&ctx, &["boHIGHprecision", "4"]).unwrap(), "");
        assert_eq!(run_var(&ctx, &["boHIGHlimit", "5000.5"]).unwrap(), "");

        let after = rec.field_metadata_override("HIGH").expect("bo serves HIGH");
        assert_eq!(after.precision, Some(4));
        assert_eq!(after.ctrl_limits, Some((5000.5, 0.0)));
        // C prints a bare `%g`, so six significant digits.
        assert_eq!(
            run_var(&ctx, &["boHIGH*"]).unwrap(),
            "double boHIGHlimit = 5000.5\nint boHIGHprecision = 4\n"
        );

        crate::server::records::bo::set_bo_high_precision(2);
        crate::server::records::bo::set_bo_high_limit(100000.0);
    }

    /// C's double arm rejects the same shapes its int arm does and says
    /// so in its own words (`iocsh.cpp:1431-1434`), leaving the value
    /// alone without failing the command.
    ///
    /// `0x1p3` is NOT one of them: `epicsStrtod` is glibc's `strtod`
    /// here, so C takes the C99 hex form — measured, `var seqDLYlimit
    /// 0x1p3` then `var seqDLYlimit` prints `double seqDLYlimit = 8`,
    /// and `0x10` prints `16`.
    #[test]
    fn an_unparsable_double_leaves_the_knob_alone() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let ctx = make_ctx();
        for token in ["nope", "1.0 ", ""] {
            assert_eq!(run_var(&ctx, &["seqDLYlimit", token]).unwrap(), "");
            assert_eq!(
                run_var(&ctx, &["seqDLYlimit"]).unwrap(),
                "double seqDLYlimit = 100000\n",
                "{token:?}"
            );
        }
        // The shapes it does take, including C's leading-whitespace skip.
        for (token, want) in [
            ("1e3", "1000"),
            (" 2.5", "2.5"),
            ("-0.5", "-0.5"),
            ("0x1p3", "8"),
            ("0x10", "16"),
        ] {
            assert_eq!(run_var(&ctx, &["seqDLYlimit", token]).unwrap(), "");
            assert_eq!(
                run_var(&ctx, &["seqDLYlimit"]).unwrap(),
                format!("double seqDLYlimit = {want}\n"),
                "{token:?}"
            );
        }
        crate::server::records::seq::set_seq_dly_limit(100000.0);
    }

    /// C `strtol(setString, &endp, 0)` then the `int` store (`iocsh.cpp:
    /// 1422-1424`): glibc's base-0 prefixes, `ERANGE` saturation truncated to
    /// `int`, and only an `endp` at the end accepted.
    #[test]
    fn an_int_var_takes_c_strtol_into_an_int() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::server::db_loader::{db_template_max_vars, set_db_template_max_vars};
        use crate::types::c_parse::long_to_int;

        let ctx = make_ctx();
        let restore = db_template_max_vars();
        let long64 = std::ffi::c_long::BITS == 64;
        for (token, want) in [
            ("0x10", 16),
            ("010", 8),
            ("0b101", 5),
            ("-3", -3),
            (" 12", 12),
            ("4294967297", if long64 { 1 } else { i32::MAX }),
            ("99999999999999999999", long_to_int(std::ffi::c_long::MAX)),
            ("-99999999999999999999", long_to_int(std::ffi::c_long::MIN)),
            ("", -1),
            ("1 ", -1),
            ("nope", -1),
            ("+-1", -1),
        ] {
            set_db_template_max_vars(-1);
            assert_eq!(run_var(&ctx, &["dbTemplateMaxVars", token]).unwrap(), "");
            assert_eq!(db_template_max_vars(), want, "{token:?}");
        }
        set_db_template_max_vars(restore);
    }
}
