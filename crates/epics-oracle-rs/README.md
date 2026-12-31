# epics-oracle-rs

Test-only, not published: starts the C `softIoc` and the Rust IOC on the same
`.db`, sends both the same requests with the C client tools, and reports every
field on which a client sees a difference.

```bash
cargo run -p epics-oracle-rs --bin oracle -- --phase all --json out.json
cargo run -p epics-oracle-rs --bin oracle -- --phase monitor --record-types calc,ai
```

| Option | |
|---|---|
| `--phase` | `read`, `put`, `monitor`, `array`; `all` (default) is these four; `pva-read`, `pva-monitor` run only by name |
| `--record-types` | only these record types |
| `--max-put-cases` | at most this many puts per record type |
| `--json` | write the report to this file |
| `--dbd` | the record types and fields to compare, default `EPICS_ORACLE_DBD` |
| `--allowlist` | the known differences, default `allowlist/expected-deviations.toml` |

## C programs it needs

None of these has a default. A missing one is an error, never a skip.

| Variable | |
|---|---|
| `EPICS_BASE_BIN` | the bin folder of a built EPICS base, for `caget`, `caput`, `camonitor`, `cainfo` |
| `EPICS_ORACLE_IOC_BIN` | a `softIoc` that also has the `busy`, `transform`, `sseq`, `acalcout`, `scalcout` and `asyn` records |
| `EPICS_ORACLE_DBD` | the expanded `softIoc.dbd` of that program |
| `PVXS_BIN` | PVA phases: the bin folder of pvxs 1.5.3 |
| `EPICS_ORACLE_PVX_IOC_BIN` | PVA phases: a `softIocPVX` with the same records, linked with pvxs 1.5.3 |
| `EPICS_ORACLE_SCALER_IOC_BIN` | the scaler test: a `softIoc` with the scaler record, and `iocBoot/iocOracle/` with `st-scaler.cmd` and `scaler-c8.db` three folders above the program |

`ORACLE_IOC_BIN` replaces the Rust IOC, and `ORACLE_PUT_LANES` sets how many
puts run at the same time. The IOCs take ports from 20000 to 29999; on Linux the
run stops if `net.ipv4.ip_local_port_range` overlaps them.

## Result

| | |
|---|---|
| AGREED | both sides gave the same reading |
| EXPECTED DEVIATION | they differ, and an entry of the allowlist says why |
| DEFECT | they differ and no entry covers it |
| ERROR | there was no reading: no boot, no connection, or a timeout |

The exit code is not 0 after a DEFECT, an ERROR, a record type the Rust IOC does
not have, or an allowlist entry that no longer matches anything.

`cargo nextest run -p epics-oracle-rs` tests the harness itself and needs the
same C programs. [FINDINGS.md](FINDINGS.md) holds the first run, of 2026-07-13.
