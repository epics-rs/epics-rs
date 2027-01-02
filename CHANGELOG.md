# Changelog

## v0.39.0 — unreleased

Minor release after a line-by-line review of the CA and PVA servers,
clients and gateways, access security, TLS, pvalink and procserv-rs
against epics-base, pvxs, p4p and procServ. Puts are no longer lost,
repeated or stored as another value without an error, and a client that
floods a server or does not read from it no longer costs the other
clients their service. TLS and access rules that a site has configured are
now either in force or stop the start, where several were ignored without
a word. mDNS is removed, and some configurations that 0.38.2 accepted no
longer start: read the next section before you install it.

### Before you upgrade

Discovery and network

- mDNS is gone: `EPICS_CA_DISCOVERY=mdns` is ignored with a warning, and IOCs no longer announce themselves. Use `EPICS_CA_ADDR_LIST`, `EPICS_CA_NAME_SERVERS` or `EPICS_CA_DISCOVERY=dnssd:<zone>`, and take `--mdns` and `--mdns-txt` out of softioc-rs command lines, where they are now an error.
- softioc-rs DNS registration: a `--dns-update-*` option without server, zone and instance, an unusable host name (`localhost`, an address, empty), an over-long instance or a bad TTL stops the start. Complete the options or remove them all; a host name without a dot at its end gets the zone added.
- IOCs: server settings that `st.cmd` makes with `epicsEnvSet` before `iocInit` now count, as in C: `EPICS_CAS_SERVER_PORT`, `EPICS_CA_SERVER_PORT`, the `EPICS_PVAS_*` and `EPICS_PVA_*` settings of the PVA server, `PVXS_LOG` and `EPICS_IOC_IGNORE_SERVERS` had no effect there. Look for such lines in your scripts: the IOC moves to the port they name, or a server they name stays off. `qsrv2` there takes only its `dbsr` entry away: QSRV's shell commands follow the environment the IOC was started with. `$(PVXS_SERVER_PORT)` in a line before `iocInit` still gives the port from before the change.
- mshim-rs: the default port is `EPICS_PVAS_BROADCAST_PORT`, then `EPICS_PVA_BROADCAST_PORT`; only the second was read. Unset the first if it names another port. `-L` forwards only what was sent to the address it names.

Access rights

- Field access levels (ASL) come from the `.dbd`, as in C; every field counted as ASL 0. An access file with only `RULE(0,WRITE)` no longer opens ASL 1 fields such as `HOPR`: add `RULE(1,WRITE)` where those puts are wanted.
- An access rule with an empty `METHOD()` or `AUTHORITY()`, also one that a macro left empty, grants nothing, as in C, and a warning names it; it granted to every client. Name the method, or take the clause out.
- An `INP` of an access file may name a PV of another IOC, an array, a subscript, `$` or a filter, as in C. Such an input stayed invalid, so its CALC rules never granted: read the file for rules that can hold now. A server without a CA client names each `INP` it cannot open.
- CA gateway: its own PVs (`quitFlag`, `newAsFlag`, statistics) follow the pvlist's group and level. Without an access file, with a bare `gateway:.* ALLOW`, or with `--read-only`, puts to them are refused: give them a group, as in `gateway:.* ALLOW Operators 1`, that has WRITE in the access file.
- CA gateway: `gateway.access` and `gateway.command` in the working directory are read by default, as `gateway.pvlist` was, and one that cannot be read stops the start. Start the gateway in a directory without stray files, or name the files.
- CA gateway: at a reload, a broken or missing access file or pvlist refuses every client until both are good; the good one alone was served. Check both files before you reload.
- PVA gateway: `RULE(n,PUT)`, `RPC` and `UNCACHED`, which were ignored, now grant what they say, and host names in a HAG are looked up. Read the access file for rules nobody expected to work.
- PVA gateway: a CALC beside PUT, RPC or UNCACHED is read as p4p reads it, in Python: `0<A<10` is a range, a bare `A` holds from 0.5, and a text it cannot read, or one over 4096 bytes, grants nothing. Beside READ and WRITE it stays C's.
- PVA gateway: a host name in a HAG stands for the IPv4 addresses of that host. Give an IPv6 client by its address.
- PVA gateway: PUTs and RPCs of a client without an account go upstream as `anonymous`, not as the gateway. Where an upstream server grants only the gateway's account, grant the users themselves, or `anonymous`.
- PVA gateway: `EPICS_PVA_GW_READONLY` takes YES/TRUE/1 and NO/FALSE/0; anything else, empty included, keeps the configured value with a warning, where it made the gateway writable. Write one of the six.
- QSRV groups: the rights to a group are those to its members, as with pvxs, and no longer what the `DEFAULT` access group says. A client that may not read one member it would be shown gets no group at all, where it got every value; the console names the member. Give those clients READ on that record, or take the member out of the group.
- QSRV groups: a put needs WRITE on the members it writes and on no others. `proc` members are processed by every put to the group, without a check of their records, as with pvxs: a `DEFAULT` without WRITE no longer prevents it. Take a `proc` member out of a group whose clients must not process that record.
- QSRV programs with an `AccessControl` of their own: it is asked about the member records and never about a group's name, so one that guarded a group by its name no longer does. Refuse the members instead. If its answers change while the IOC runs, call `set_access_control` again.
- PVA server and QSRV: an open monitor of a record or a group ends with an error when its client loses the right to read, by `asInit`, a put to `ASG` or a rule's `INP`; it went on.

TLS

- PVA: `EPICS_PVA_TLS_KEYCHAIN` and `EPICS_PVAS_TLS_KEYCHAIN` are now read by servers, clients, tools and gateways; they had no effect. A named file that cannot be loaded stops a server and fails every client operation. Fix the file, unset the variable, or set `EPICS_PVA_TLS_DISABLE=YES`. A changed keychain is read at the next start.
- PVA: an expired server certificate means plaintext with an error on the console, or no start with `client_cert=require` or `disable_plaintext=true`; an option value that cannot be read stops the start. Check the certificate's date and the spelling in `EPICS_PVAS_TLS_OPTIONS`.
- PVA: `client_cert=require` without a keychain, and `require` or `optional` with a keychain that holds no root CA, ask no client for a certificate, and an error on the console says so. With `require` such a server is in plaintext, or with `disable_plaintext=true` does not start. Put the root CA into the server's keychain.
- PVA gateway: before an upstream with `client_cert=require`, reads work and puts and RPCs fail, as the gateway cannot vouch for the user. Use `client_cert=optional` on that server if users write through the gateway.
- CA client (tools, gateways, IOC links): a certificate file that cannot be loaded, a client certificate or `EPICS_CA_TLS_SERVER_NAME` without `EPICS_CA_TLS_ROOTS_FILE`, a certificate without its key, or any of these in a build without TLS is an error; the client went on in plaintext. Complete the set or unset it.
- CA server: a client CA without certificate and key, a certificate without key, or an unreadable file stops the start. softioc-rs takes each file not on its command line from the environment, so `EPICS_CAS_TLS_CLIENT_CA_FILE` beside `--tls-cert` and `--tls-key` now demands client certificates: unset it if you do not want that.
- CA gateway: `--tls-client-ca` without a certificate, and `--upstream-tls-client-cert`, `-key` or `--upstream-tls-server-name` without `--upstream-tls-roots`, are usage errors; they were ignored, in plaintext. Add the missing option, also where the roots are only in the environment.

Start and stop

- IOCs ignore SIGHUP from `iocInit` on, as C does: closing the terminal no longer ends one. Stop it with `exit` or SIGTERM.
- IOC: SIGTERM and SIGINT can take up to about 9 s when device calls hang, and longer while a file plugin writes the arrays still queued (30 s at most), a file closes, the last save is made or a driver shuts down; the last three are not cut. `docker stop` kills after 10 s, so give the service manager's stop timeout room for them. A second signal ends the IOC 8 s after the stop began, or at once if it comes later, and loses what is not saved or closed.
- `iocPause` stops the CA server: no search is answered and connected clients are dropped until `iocRun`. Do not use it on an IOC whose clients must stay connected.
- CA gateway: SIGTERM and SIGINT wait until accepted puts have reached the upstream IOC; a second signal, a second or more later, ends the gateway. Give the service manager's stop timeout room for it.
- CA gateway `--supervised`: `quitFlag` ends the gateway and the supervisor starts the next one; `quitServerFlag`, SIGINT or SIGTERM end both. Change scripts that stop a supervised gateway with `quitFlag`.
- dual-gateway-rs: an unknown or misspelt key in the TOML file stops the start. Correct it; the message names it.
- mqtt: `mqttDriverConfigure` refuses a broker URL whose scheme is not `mqtt://` or `tcp://`, or whose port is no number from 1 to 65535, with an error line, and creates no port; it kept trying an address nobody wrote. A path after the port is ignored; it turned the port into 1883. Look at the URLs in `st.cmd`.
- optics `filterDrive`: an IOC start leaves the blades where they are; C drives them to the saved `FilterMaskSetpoint`. To have that, put the setpoint after `iocInit`, once `Message` reads `OK`: one put before the program runs counts as saved.
- optics `xia_slit`, `xiahsc`: `stop` goes back to 0 at once and drops every put made before it. Wait for `hBusy` and `vBusy` to be 0 for the end of a move.
- optics `xiahsc`: after a stop the targets of a slit that was not at rest show their value 0.000000001 off until its next position is read, and a put of the stopped value that comes before the program has written them, a few ms after the stop, is lost, as in C.
- optics `xia_slit`, `xiahsc`: a slit whose origin or limits were not read does not move and shows error 18; it was moved by default ones. With one module and a dummy `vID`, `xia_slit` shows error 18 all the time, and H still moves.
- optics `xia_slit`, `xiahsc`: a controller whose origin is at or above its outer limit is refused with error 18 and a message with both numbers; its slit moved before, but could not open. Set the right one in the controller, then put 1 to `init`.
- optics mono programs (`kohzuCtl`, `kohzuCtl_soft`, `ml_monoCtl`, `hrCtl`): an energy, wavelength or angle put during a move is carried out behind it, in Auto by itself and in Manual with `Put`; it was thrown away, as in C. Of several the last one counts. A script that puts one while the mono moves now moves it again. `kohzuCtl_soft` can still lose one that comes as a move ends.
- optics mono programs: what waits when a move is stopped, meets a limit or has a motor refuse it is not carried out. It stays shown until `Put` or a new value; after a stop the message reads `Move stopped, new request not done`. A `Put` and a stop less than 1 ms apart can count as one, and then the `Put` drives.
- optics mono programs: a move that would take one motor past its soft limit is sent to none of them, with a message that names the motor, the alert and Manual.

Autosave

- Every set saves under the path of the last `set_savefile_path`, as in C, and no longer under the path that stood before its `create_*_set`. Where a script sets two paths, keep one and name the subfolder with `set_savefile_name`; otherwise a set's saves go where its restore line does not look.
- Backups are named after the whole name of the save file, as in C: `auto.positionsB` and `auto.positions0`, where 0.38.2 wrote `auto.savB` and `auto.sav0`. Files named `*.sav` keep their names. A boot still finds the old backups if no other save file in the folder can have written them, but not on RTEMS. Change scripts that copy or delete backups.

Puts

- CA client and caput-rs: text that is no number is refused for a numeric PV, where 0 was stored and success reported; a number that does not fit the PV's CA type (3e9 to a LONG) is refused, where another number was stored. Scripts that relied on either must send a value that fits.
- caput-rs and pvput-rs: options end at the PV name, as in C. Put `-c`, `-w` and the others before it. pvput-rs refuses a number its PV's type cannot hold, with exit status 1.
- CA client: an array of 410 or more numbers given as text goes out as numbers, as in 0.38.2, because an old IOC refuses so many texts. A field that cannot hold one of them then stores another number, as with C's caput, where a shorter array is refused. Check the values before such a put.
- CA client programs: digits put as text, such as "5", to an ENUM PV without state strings (an mbbo with values alone, a waveform of ENUM) go out as text, which a C IOC refuses; 5 was stored. Put the number, as caput-rs does.
- CA gateway: a plain put that the IOC refuses, such as a word to a numeric PV, is a line in the gateway's log and no error at the client, as with the C gateway. Use `caput -c` where the client has to know.
- PVA client, pvput-rs and pvcall-rs: a put or RPC is sent once. When the connection is lost before its answer comes, it ends with an error (`PvaError::Disconnected`; the tools say that it is not known whether it was executed, with exit status 1), where it was sent again and could run twice, as with pvxs. Read the value back before you repeat it. One that has not been sent yet still waits for the connection, up to its timeout. The same error can come with the connection up, when a server ends the channel just as the command is on its way, as the PVA gateway does when a reloaded pvlist gives the name another upstream PV.
- PVA client: a one-call put (`pvput`, `pvput_field`, `start_put` and the like) ends with an error and sends nothing, whichever fields the two write, once a newer one of the same task to the same PV was sent before it. A newer `start_put` of any task does this to an older `start_put`, never to another task's `pvput`. The newer one, once it is ready to be sent, first waits for it for 1 s, or for half of its time left if that is less, and once more so if the older one is then ready too and waits for a still older one. Before, the older one was sent later and replaced the newer value. Poll every put you begin, and await it.
- PVs a program serves without a record keep their type on every put, and refuse a value that does not convert. Programs that changed the type with a put call `PvDatabase::reopen_simple_pv`.
- An array of CHAR that a local or CA link writes to a STRING field or channel stores one number per element, as in C: "AB" becomes "65" and "66", where the text was stored. To send text, name the target with `$`, as in `REMOTE.VAL$`.
- CA output and forward links: a put that still waits in the IOC when the connection to its target is lost is not sent on the next one, as in C, unless C's connection is back before the put's turn; 0.38.2 sent it later. The record gets no alarm for it; the log names record and target of the first five puts or forwards lost this way and counts those that follow within 10 seconds. A put made while the target is away leaves the record in LINK/INVALID until the next one goes through. Process the record again to write a lost value.
- asyn record, `asynOctetCmdResponse` and `asynOctetWriteRead`: in a text sent to the device or a terminator, an unknown escape such as `\q`, or a backslash at the end of the text, loses its backslash, as in C. Write `\\` for a backslash the device needs.
- asyn record: a put to `PORT`, `ADDR` or `DRVINFO`, or of 1 to `PCNCT`, ends I/O Intr, as in C: `SCAN` becomes Passive. Set `SCAN` again after it.
- modbus: the N of a string type counts the terminating zero, as in C: `STRING_HIGH=6` reads five characters, where it read six, and a ZSTRING type sends its zero as one of the N. Raise an N that is the number of characters by one.
- stream: the bytes 0x01, 0x02 and 0x1b in a `Separator`, such as `STX`, are sent and expected as they stand. In C and in 0.38.2 they stood for nothing, for blanks and for an escape: write `\_` where a protocol means blanks and `\?` where it means any byte.
- stream: a record's `@init` runs after every reconnect of its port, before the record sends or reads anything else. An I/O Intr record never got one, as in C, and a put or scan cut a running one off. Look at `@init` handlers that write a start value or reset the device: one that makes the device drop the link is sent twice for one outage. A connection that a record's own output opens again runs none for that record, as in C. Of an I/O Intr record it takes only its answer; every other line follows as the record's own input, in order, once the `@init` has ended. So a wrong answer does not fail such an `@init` at once: it reads on for `ReplyTimeout` (`ReadTimeout` where that is 0), and the record's values wait until then. A line that fits both goes to the `@init`. Its output waits for `WriteTimeout` and a second at most where the device never pauses. One at iocInit or of a polled record fails at once, as in C.
- stream: a record that is processed or scanned on an IP server port in UDP mode goes TIMEOUT and INVALID when no datagram comes within `ReplyTimeout`, as on every other port. In C and in 0.38.2 it waited until one came, without an alarm, and all other records of the port failed meanwhile. A scanned record so shows the alarm between two datagrams, and with `ReplyTimeout = 0` whenever none is there yet. For a port that only listens set `SCAN` to `I/O Intr`: such a record keeps its value and has no alarm while nothing comes.

Sequencer programs

- seq: a `pvGet` or `pvPut` the server refused, or that was lost with its circuit, gives pvStatERROR or pvStatDISCONN at every complete call until the next request on the variable; it counted as done, as in C. A program that leaves a state only on `pvPutComplete(x) && pvStatus(x) == pvStatOK` waits there until a put succeeds: put again, also after a reconnect.
- snc-rs: the names C's build defines for the target (`linux`, `UNIX`, `__x86_64__`, `__rtems__`, `_WIN32` and others) are defined in `compile_dir` and `compile`, so the part of a .st file behind `#ifdef UNIX` is compiled, where it was left out without a word. Read such parts once.
- snc-rs: two initializers are refused: a text with nothing but a companion's `enum` constants in its braces, as in `char c[10] = {EN_A}`, and a list of a companion's arrays or texts with more values than the array holds. Write `(char)EN_A`, and take the surplus values out.
- snc-rs: a `break` or `continue` of a state program after escaped C that may be a loop is refused. Behind `%{ FOREVER { }%` (`#define FOREVER for (;;)`) or `%{ while (1) if (busy) { }%` the translated `break` left the whole action and not only the loop, without a word at build time; 0.38.2 has the fault. snc-rs does not expand the macros of escaped C, so it now stops and names the text and the line: write the loop in SNL, or the `break` in the escaped C too. Refused now, taken by 0.38.2, also where the text is no loop: the jump after a `{` behind any other text (`FOREVER {`, `LOCK {`, `while (..) if (..) {`, an `else {` whose `if` is a loop's body); after a macro of the program that opens or closes a brace, to the end of the `when` but for SNL loops in it; after a statement without its end (`%{ while (1) }%`, `%%LOCK` without `;`); after a `{` under an `%%#if`, or a block or statement that an `%%#if` cuts. `while (..) {`, `for (..) {`, `do {`, `if (..) {` and `else {` are translated as before only with the `{` on the same `%%` line or in the same `%{ }%`; with the `{` on the next one the jump is refused. A bare `{`, a label and every program that ships with the crates are translated as before. Known limit: a macro from a header that opens a brace (`%%BEGIN_LOOP(1);`) is not seen, and a `break` after it still leaves the action.

QSRV groups

- A group that several records or files define is put together key by key, and the last value of a key wins, files after records, as with pvxs; the first definition of a member won. Look for members defined twice.
- An `any` member on `VAL` of an lsi, lso or printf is a string; it was an array of bytes. Change clients that decode the bytes.

areaDetector

- HDF5 plugin: `RunTime` is the time from a file's open to its close, and `IOSpeed` the Mbit/s over that time, set at the close of every file, as in C. They were the sum of the write times and MB/s, with `StorePerform` only. The speed columns of the file's `timestamp` table are Mbit/s as well, where they were bytes/s. Change scripts that read them.
- A file that a PV names (HDF5 layout, NeXus template, positions, bad pixels, a TIFF to read) must be a regular file, of 1 GiB at most unless it is a TIFF. Where a named pipe delivered it, write it to a file first.
- An IOC that loads its own copy of `NDArrayBase.template`, or C's, must take `ClearAcquireBusy` from the new one: with the old record a put to Acquire with callback can still end before its exposure, or never.
- HDF5 and codec plugins: `Compression` and `Compressor` offer C's choices and no longer `ZSTD`, `BSZSTD`, `Zstd` and `BSZstd`. To pick one of them by name, load `NDFileHDF5.template` and `NDCodec.template` with `ZSTD=`, or write `epicsEnvSet("ZSTD", "")` before `commonPlugins.cmd`. Without it a client still puts them by number (8 and 9, codec 7 and 8), and autosave restores a saved one at the boot; `dbpf` and `fdbrestore` refuse the number.
- A put that a callback of another port makes to a file plugin is refused with an error while a captured series is written, where it waited. A client's put waits its turn.

Command lines

- procserv-rs reads its options as C procServ does: they end at the first word that is none, or at `--`; an unknown one is refused, where it became the child's command; without `-P` or `--unixpath` the first word is the endpoint. Start each unit file's command line by hand once.
- procserv-rs `-e PROG cmd args` runs `PROG cmd args`; `cmd` was given only as the program's own name. Remove a program name you repeated because of that.
- procserv-rs exit status: SIGTERM ends it with the status of the child that ended last, not always 0, and a port in use with the error number (98), not 1. Set `SuccessExitStatus=` in systemd units that need it.
- procserv-rs `-d` alone stays in the foreground without a console: add `-f` for one. Its own messages go to stderr, from warnings up.
- dual-gateway-rs with a CA half: SIGINT ends it with status 0, not 130, as it does without one. SIGTERM still gives 143. A script that looks for 130 must take 0.
- pvlist-rs, pvcall-rs and mshim-rs end with status 1 on a usage error, not 2. softioc-rs ignores what follows `st.cmd`.

### Breaking

- CA client: `MdnsBackend` and `DiscoveryConfig::Mdns` are removed. A number of the wrong size for a channel and text that is no number are errors from every put.
- CA client: `CaChannel::host_name` no longer waits for DNS. Asked right after the connect it gives the address, as `ca_host_name` does, and the name once the lookup has answered.
- CA server: `MdnsAnnouncer`, `CaServerBuilder::announce_mdns` and `announce_txt` are removed. `IntrospectionState` holds `stats: Arc<ServerStats>` in place of `clients_active`, `channels_active` and `peers`. `ServerStats` has a private field: start from `ServerStats::default()`.
- CA client and server: the counters go through `metrics` 0.24. A recorder for 0.23 is accepted as before but sees none of them: move it to 0.24 (`metrics-exporter-prometheus` 0.16). Likewise a counter that the program itself makes with `metrics` 0.23 no longer stands on the page of `observability::serve_prometheus`, and that function returns an error where the program has installed a recorder for 0.24 itself: leave the call out there, the counters are on that recorder's own page.
- Database: `ProcessVariable::set`, `set_with_origin`, `set_snapshot`, `set_snapshot_as`, `post_snapshot` and `post_property` convert a value of another type to the one the PV has (4.7 set on a `Long` PV is 4; it was held as 4.7) and return a `DbResult`. On `Err` the PV keeps what it holds and posts nothing: for a value with no conversion, and on a whole-number PV for NaN, an infinity or a number out of its range, whose element `EpicsValue::first_without_room` finds (`Char` and `UChar` take each other's bytes). `put_pv_and_post` on a simple PV gives `TypeMismatch` for the same. A client's put, `ProcessVariable::put` and `put_pv`, makes C's cast of such a number. The PV's `value` is private; `PvDatabase::reopen_simple_pv` changes the type. `CommonFields::asl` is gone: use `FieldDesc::asl`. `FilteredMonitorEvent` gains `carried`.
- Database: `event_queue::attach_with` takes the monitor's `EventMask`.
- Database: `ReadHook`, `ProcessVariable::read_snapshot` and `channel_io::get_read_snapshot` take the DBR type the client asked for.
- Database: `RecordInstance::device` is a `DeviceSlot`, no longer an `Option<Box<dyn DeviceSupport>>`: write `here()` and `here_mut()` for `as_ref()` and `as_mut()`, `DeviceSlot::Here(dev)` for `Some(dev)`.
- Database: `CommonText`'s `flnk`, `inp`, `out`, `tsel` and `sdis` are methods and only read, and `RecordInstance::install_link_cache` is removed: change a link with a put to its field. `DbLink::new` takes the field's `LinkFieldType`.
- Database: `decode_json_string` and `decode_json_string_token` return bytes, and `json5::Value::String` and `LsLoad::Text` hold a `PvString`.
- Database: `IocBuilder::build` opens every link, as `iocInit` does. A link set registered after it no longer serves a link the build refused: give it to `register_link_type`. `PvDatabase::initialize_link_locality` opens only links no build opened.
- Database: `ProcessCompletion::Async` holds a `PutCallback`, awaited as the receiver was; `DeferredNotify` and `DeferredNotifyPut` hold `notify` in place of `completion`. `PvDatabase::cancel_unanswerable_notify` is removed: dropping the `PutCallback` cancels the put, also one from `put_record_field_from_ca` that waits in a record's queue. A caller that does not wait uses `put_record_field_from_ca_no_notify`.
- Database: `ProcessAction` gains `WriteDbLinkCallback` and `WriteDbLinkByTarget`, and `PutAdmission` gains `Opening`. `CaLinkGet::string` returns a `LinkString`, the text with the alarm and time of its update, and `LinkEventStore::note_string` takes one.
- Database: `CaType` gains `Short` and `Long`.
- Database: `InProcessEvents::network_callback` and `NetworkCalls` replace `subscribe_network`, `subscribe_network_ordered`, `subscribe_network_connection` and `NetworkValues`. `InProcessChannel::subscribe` hands its callback a `CaResult<Snapshot>`: an error is an event whose value could not be read.
- seq: a request of the `pv` module that would have to wait for its server is refused in a task of a current-thread runtime or on a background worker: use a multi-thread runtime or a thread of your own.
- Database: `connected` is a method of the trait `ClientChannel`, not of `dyn ClientChannel`: import the trait to call it.
- Records: the `calc` and `ocal` of `CalcRecord`, `CalcoutRecord`, `ScalcoutRecord` and `AcalcoutRecord`, `SwaitRecord::calc` and `TransformRecord::calcs` are a `PvString`, not a `String`.
- Database: `ProcessAction` also gains `DbPutFields`.
- Database: `ProcessAction::WriteDbLinkOrReturn` has no `pact` and `ReturnPact` is gone: a refused write always ends the cycle.
- Database: `ioc_app::take_group_load_requests` returns `GroupFile`s, each the request with its opened file; `GroupFile::read` gives the text.
- Database: a device given to `register_device_support` serves only the record type it is registered for; it served every type with a choice of that name, and of two registered under one name the last served both. Register it for each type.
- Access security: `InpEvent` gains `Pva { reading, number }`.
- Access security: `AccessRule::method` and `authority` are a `CredentialClause`, and `inp_link_target` is removed.
- libcom: needs tokio 1.55.1 or later: `cargo update -p tokio`. Its `full` no longer switches `parking_lot` on, and neither do we: a CA or PVA client takes 0.6 to 2.0 % more instructions per operation, a CA server 0.6 to 2.6 % fewer. An application that wants the former locks names tokio's feature `parking_lot`, which needs Rust 1.95.
- ad-plugins: needs rust-hdf5 0.8.9 or later. A project that names `rust-hdf5` in its own Cargo.toml and has an older one in its lock file runs `cargo update -p rust-hdf5`; without it cargo finds no version that fits.
- **BREAKING** libcom: `net::SearchUdpSocketV6::bind_search` and `bind_search_on` take the `SearchUdpSocket` they stand beside as their first argument, and bind its port number.
- Motor: `PollCommand::Post` is removed. A driver whose own thread reads the status posts it with `MotorAxis::status_reporter`: `StatusReporter::report` reads under the controller's lock and the axis's, so call it with neither held. `SimMotor::start_task` takes that `StatusReporter`.
- libcom, Database, asyn and motor: `runtime::sync::mpsc` is a module of our own, no longer tokio's. Make the channel that `DeviceSupport::io_intr_receiver`, `QueuedSubscription::new`, `MotorAxis::new`, `MotorDeviceSupport::new` or `AxisSubscribers::attach` takes or gives by `epics_base_rs::runtime::sync::mpsc`, not by tokio's name. `Permit::send` returns the message when the receiver has gone, and `recv_many`, `send_timeout`, `reserve_many`, `reserve_owned`, `same_channel` and `weak_count` are not there. For the `sender_strong_count` of a bounded channel's receiver ask a weak sender's `strong_count`.
- libcom, CA, PVA, mqtt, std, optics and procserv: these take or give the channel of `epics_base_rs::runtime::sync::mpsc` (in mqtt `epics_libcom_rs::runtime::sync::mpsc`, the same module), no longer tokio's: `runtime::blocking_io::ChannelReader::new`, CA's `discovery::Backend::subscribe`, PVA's `RemoteLogger::new` and `util::{mpmc_fifo, MpmcSender, MpmcReceiver}`, `MqttDriver::new` and `mqtt_event_loop`, `EpidFastDeviceSupport::start_callback_loop` and `start_callback_loop_with_port`, `HscPollLoop::new` and `QxbpmPollLoop::new`, and procserv's `ChildHandle::spawn`, `PreboundListener::accept` and `spawn_client`. Make the channel by that module's `channel` or `unbounded_channel`.
- PVA: `udp_collector::UdpManager::on_beacon` takes a `Sender` of `epics_base_rs::runtime::sync::mpsc`, no longer tokio's. Make the channel by that module's `channel`.
- PVA client: `PvaClient::discover`, `SearchEngine::discover` and `ServerConn::register_ioid_stream` give a receiver of `epics_base_rs::runtime::sync::mpsc`, no longer tokio's.
- PVA server: `MonitorStream::Channel` and its `From<Receiver<T>>`, `MonitorControlOp::from_sender` and `ChannelControl::new` take, and `ChannelInvalidator::subscribe` gives, an end of a channel of `epics_base_rs::runtime::sync::mpsc`, no longer tokio's. Make the channel by that module's `channel` or `unbounded_channel`. `MonitorStream::try_recv`, `MonitorRing::try_recv` and `MonitorReceiver::try_recv` give that module's `TryRecvError`.
- PVA data: `encode_pv_request_value`, `EncodePvRequest::encode_pv_request`, `encode_pv_field`, `encode_pv_field_with_bitset` and `RawPvRequest::encode` return a `Result`. On `Err` the buffer of the two `encode_pv_field` functions is as it was, without the value: do not send or store it. `pvdata::encode::TypeCache` is a struct, and `CachedType` has no `height` and `nodes`. `ValueDescMismatch` gains `UntypedAny`.
- PVA data: a field `timestamp` or `time_stamp` of a `#[derive(NTScalar)]` struct is the member `timeStamp`, and `value_alarm` is `valueAlarm`, where they went out under their Rust names. A client built with this version reads time 0, without an error, from a server of an older one with such a field: rebuild the server too. A field that is no member of NTScalar needs `#[nt(meta, rename = "...")]`; an unknown `#[nt(...)]` argument, or an NTTable column that is no `Vec<T>`, does not compile.
- PVA server: `SharedPV::on_put` handlers take a marked `pvdata::Value`: post it with `post_value`. `attach_channel` and `detach_channel` take a `ChannelControl`. After `SharedPV::close` a monitor is told Disconnected and connects again, where it was told Finished; `SharedSource::remove` disconnects clients.
- PVA server: `ChannelSource::resolve_owner` returns `Option<ChannelOwner>`, `ChannelSource::put_value` of a PV that cannot be read gets only the fields sent, and `service::Args::get_named_or` returns a `Result`. `MonitorControlOp::note_consumed` is deprecated.
- PVA server: `SubscriptionSeed` gains `judge`, who says whether a client may still read an open monitor. `None` asks `revalidate_read` by the name, as before; a source that can put something else under a name gives a `ReadJudge`. A source that wraps another and refuses reads by its own changeable rule asks both in the judge it passes on.
- PVA server: `source::Marks` gains `Bits`, a type and the bits of it that a post marks, and no longer derefs to `[String]`. A source that posts `Marks::Owned` changes nothing. A program that reads `MonitorUpdate::marked` calls `paths()`, which is `None` for `Bits`, or `into_vec()`, and a `match` on `Marks` gets an arm.
- PVA server: `MonitorUpdate::value` is defined at the leaves that `marked` names, and everywhere only where `marked` is `None` or the monitor asked for a server filter. Until now an update of a QSRV group also held the group's other members, unmarked. `GroupMonitor::poll` and a subscription to bare values bring the whole group as before.
- PVA server and client: `ignore_addrs`, `server_ignore_addr_list`, `server_ignore_addr_list_opt` and `udp::run_udp_responder_with_config` take a `config::Endpoint`. `Endpoint` gains `scoped` and `scoped_addr`, and its `mcast_iface_v4`, `mcast_iface_v6`, `IfaceMap::index_of` and `address_of_v4` return an `io::Result`; `Iface::v6` is a `Vec<Ipv6Addr>`. `Endpoint::iface` holds the address where the interface was given by address, not its name.
- PVA TLS: `TlsClientConfig` and `TlsServerConfig` gain `trust_roots`, `PvaServerConfig` gains `shared_tls`, `TlsConfigError` gains `OutOfDate`; `peer_credentials` replaces `x509_credentials_from_chain` and its `_with_roots` form.
- PVA TLS: `TlsConfigError` gains `NoRootCa`.
- PVA gateway: `ChannelCache::lookup_with_request`, `subscribe` and `subscribe_raw` take an `Option<&PvRequest>`, and `ChannelContext::pv_request` is an `Option<PvRequest>`. `PvListSyntax` gains `channel_modifiers`.
- CA gateway: a PV put into `GatewayServer::shadow_database()` under the statistics prefix is no longer served.
- CA gateway: SIGTERM or SIGINT ends the process once the gateway has stopped, and `GatewayServer::run` does not return, as it did at SIGINT; a program with work to do after the gateway runs `GatewayServer::run_to_end`, which returns.
- QSRV and seq: `GroupPvDef::atomic_write_lock` is an `Arc<HandOverMutex<UnlistedPriorityInheritanceMutex<()>>>` and `Program::dynamic` a `Dynamic`. Both are locked with `lock()` as before.
- QSRV: `RecordPutKind::decide` takes no descriptor.
- QSRV: `group_config::merge_group_defs` is removed: load the sources through `BridgeProvider`.
- QSRV: `GroupMonitor::poll` returns `None` and ends the monitor when its client may no longer read a member.
- pvalink: `PvaLink`'s writes, `PvaLinkRegistry::attach_link` and `detach_link`, and `PvaLink::scan_forward` take the `LinkSerial` of the link that asks, `put_out_*` its `LinkRef`; `ChannelLink` gains `link`, `PvaLinkError` gains `Removed`.
- pvalink: `LinkForward` has `admission` and `forward` in place of `scan_forward`, and `ForwardSlot::scan_forward` is gone: the database sends a record's forwards and values in one order.
- pvalink: `PvaLinkResolver::open_link_for_record`, `open_json_link_for_record`, `open_out_link` and `open_json_out_link` take the `LinkRef` of the link they attach.
- pvalink: PVA links start to receive when the IOC is built.
- saveData: the texts of `save_data::mda`, and what `ReqFile::read_mac_id` and `read_string` return, are `PvString`. `ReqFile::open`, `mda::file_status` and `task::save_data_init` take `impl AsRef<[u8]>`; no macros are an empty text for `ReqFile::open`.
- saveData: `mda::Scan`, `Positioner`, `Detector` and `Trigger` gain fields. `Scan::first_scan`, `truncate_message` and `write_scan_rec_in_progress` are removed: call `mda::begin` and `mda::write_headers` in place of the last.
- autosave: `AutosaveStartupConfig::save_file_path` and `status_prefix` are removed: use `set_save_file_path` and `set_status_prefix` of its `settings`. `SaveEntry::array_fprintfs` is removed: leave the field out. `save_file::save_text` is removed: `value_to_save_str` returns its text.
- asyn: `AsynRecord::aout`, `ainp`, `ieos` and `oeos` are a `PvString`, not a `String`.
- asyn: `ParamSetValue` gains `ValueAsOf` and `ArrayAsOf`, a value and an array with the moment they were decided.
- asyn: `AsynUser` gains the public field `leave_pass`: set it to `None` in one built field by field. `request::SectionCallbacks` is a struct with private fields, no longer an enum, and `Sections` has no `Default`: a section comes from `PortHandle::callbacks_gate`.
- modbus: `UnwrappedResponse` gains `slave`.
- std: `EpidFastPvt` gains `held` and `held_for`.
- scaler: `CountSource::sample` takes the scaler that reads, if one does. `SoftScalerPorts::deliveries` is removed: the inputs are read when the scaler reads.
- ad-core: `FrameStatus::Ok` carries the `AsOf` at which the frame's close began, and `FlushStep::Frame` an `as_of`; its file name, number and path fields are in the new `FlushStep::Opening`. `ParamUpdate` gains `AsOf`, and `From<ParamUpdate> for SideParam` is replaced by `SideParam::of`, which returns an `Option`.
- ad-core: `FileIo::io` takes a `Leave`, which the new `FileIo::leave` gives. Ask for it before a step changes anything: it is refused to a put that another port's work makes behind the plugin's own flush.
- ad-core: `ADError` gains `OutOfMemory`.
- ad-plugins: `Hdf5Writer::flush_swmr` returns an `ADResult`, and the fields `total_runtime` and `total_bytes` are removed.
- ad-core: `NDPluginFileBase::create_file_name` and `open_file_name` return an `ADResult`: a template that makes no name is an error.
- mqtt: `MqttConfig::parse_broker_url` returns a `MqttResult`, and `MqttError` gains `InvalidBrokerUrl`.
- libcom and stream: `cfmt`'s print functions write to an `impl Sink`, which `Vec<u8>` is, and those of `cprintf` return whether they printed.
- stream: `StreamRecordType::init_record` runs once and returns nothing; the `StreamInitArgs` come from the new `init_args`, which does not get the record. `StreamCoreHooks` gains `put_off`, `StreamCoreLock::dispatch` returns an `isize`, and `core::Dispatch` and `core::Resume` are removed.
- stream: `StreamCoreLock::timer_callback` and `exec_callback` take the `RunId` of the run whose timer or command ended, from `StreamCore::run_id`. `core::Entry` gains `AsyncConnect` and `AsyncDisconnect`.
- procserv: `ChildSpec::args` and `ChildConfig::args` are `Vec<OsString>`; `ProcServError::ListenerBind` has `role`, `endpoint` and `source`; `sidecar::LogFile::new` takes the `LoggingConfig` and replaces `open`, `reopen` is no longer async, and `write_chunk` takes `&mut self`; `WelcomeCtx` has `log` in place of `log_path`, `info_message1` takes an `Option<LogLine>`, and `daemon::fork_and_go` returns a `Launcher` for `ProcServ::with_launcher`.

### Fixed

- CA client: a put accepted before the program ends is sent before it ends; tools that put and exit at once lost it. Text goes to the server as text, so `1.5e3` and `0x10` store what C stores and not 1 and 0. A name server that answers without an address, as the C gateway does, is used.
- CA client: requests that wait because the server reads too slowly go out in the order they were made, and a new one no longer passes them, so a start command cannot arrive before its setpoint. A request made in a callback does not wait and still passes them, as in C.
- CA client: a program held up in the middle of a large put no longer reports the IOC as unresponsive while the put goes on.
- CA client: a read right that went and came back while the callbacks of a channel were behind is told as gone and back. A program that waits for the return, as the CA gateway does, was told nothing.
- CA client: a monitor callback that falls behind has at most `EPICS_CA_MONITOR_QUEUE` updates (256) waiting for it, and the newest after them; the ones between are passed over. Every one waited, an array at its full size each time, so memory grew for as long as the callback was slow, and it then got old values for long. 0.38.2 has the fault. While a callback stands, each answered get or put and each channel cleared or dropped on the same circuit still costs about 0.5 kB for every monitor updated since the one before, whatever the size of its values: 1,000 monitors at 50 values/s beside 100 gets/s grew by 0.64 GB in 25 s, 0.38.2 by 1.24 GB.
- CA client: a PV whose IOC was away for 8 to 16 s is back within 4 s of the IOC's return; it stayed away for up to 17 s. A PV lost alone is searched at least every 4.1 s until 16.4 s after its loss, over a slow link too, and then as before; many lost at once take turns. 10,000 names lost at once still send the most datagrams in their first second, 126.
- CA client: once one PV of a lost IOC is found again, the others lost with it are searched at once and not each at its own next turn. Of 1,000 PVs whose IOC was away for 3 minutes the last was back up to 68 s after the IOC, and is now within 9 s; of 20 IOCs with 1,000 PVs each that came back together the last PV took 4 to 9 s, and now takes 1.3 s at most.
- CA client: when several IOCs come back together and some of their PVs stay gone, the writes that follow at once through `CP` and CA `OUT` links all arrive; about half of them were lost.
- CA client: a search answered late sends every other name still searched for once more, at once, so names that were waiting for an IOC that was never seen come with its first one, as with libca. Of 1,000 PVs whose IOC started 5 minutes after the client the last connected up to 100 s later, and now does within 10 s; with 500 names beside them that nobody has, within 37 s instead of 120 s.
- CA client: when thousands of names come back at once, none waits 4 or 8 s longer because the IOC answered several search datagrams in one reply.
- CA client: PVs made together are opened in the order the client made them, also when the client starts before the IOC or the IOC restarts, as with libca. The first often came last, and with more than 35 monitors a C IOC then sends the updates of a chain of records out of order. This holds for as many names as fit one search datagram, 25 to 40 PVs; more are asked for a datagram at a time, as libca does.
- CA client: an IOC in `EPICS_CA_NAME_SERVERS` that restarts has its PVs back within seconds; they stayed away for 50 s. A lost name server is dialled again after 1, 2, 4 s, up to `EPICS_CA_CONN_TMO`, and from 1 s again once it has answered.
- CA client: a name server that sends without end no longer grows the client without limit (up to 3.9 GB in 30 s).
- PVA: `pvxget` and other pvxs programs no longer end at the start now and then with `Unable to bind random UDP6 port` on a host where PVA clients or gateways of ours run, about 1 start in 28,000 for each of them. The IPv6 search and beacon sockets take the port number of the IPv4 socket beside them.
- PVA client: the first read, write or monitor of a PV through a name server (`EPICS_PVA_NAME_SERVERS`) about 70 ms ping or more away goes through. With 0.38.2 the tools gave up after their 5 s, every time, as pvxs 1.5.4 does; with two name servers it could happen from 40 ms on. A name server is now asked for every PV still waited for as soon as its connection stands; that came up to 7 s later.
- CA client: `EPICS_CA_DISCOVERY=dnssd:<zone>` repeats a lookup that failed, with the host's DNS settings of that time. An IOC whose lookup failed, or every one if the host had no DNS server yet, was not searched until a restart.
- CA client: a DNS server that does not answer no longer holds up `cainfo-rs` (20 s for one PV, 40 s for two IOCs) nor `dbcar` and `dbcaxr` in the IOC shell (118 s with ten links). Each connection looks its server's name up once, on its own, and until the answer the address stands for it, as in C; `cainfo-rs` waits at most 1 s for all its PVs, never longer than `-w`. An IOC whose name could not be found once was shown by its address until the program ended.
- CA server: a client that opens circuits, floods the search port or never reads its replies no longer holds the others or grows the server without limit; a flood of 20,000 searches a second made gets take 3.4 s.
- CA server and gateway: one that ends answers no search any more once it closes its circuits. On a loaded host a client was still told to connect to the IOC that was going, was refused, and passed over that address for 30 s, so its PVs stayed away that long although the IOC had been started again.
- CA server: an access hook that grants write but not read gives no access, where the client could read. Rights that return bring a monitor its value at once. A reload over HTTP or a host-name refresh keeps the policy in force instead of an older one.
- CA server: an access security input (`INP`) that changes fast no longer holds clients off. With 1,000 channels and an input record that posts without pause `caget` took 40 s and lost its circuit; it takes 0.2 s. An input's value that changes no rule costs a client nothing.
- CA server: a read right that goes off and on faster than the server follows no longer leaves a monitor on the wrong last event. Where the right stayed off, the monitor kept a valid value instead of `no read access`; where it came back, it kept `no read access`.
- CA server: when the write right of a channel changes and the read right does not, its monitors get one event, as from a C IOC, so a CP link to that PV processes once more. Nothing was sent.
- CA server: with more than 35 monitors on one connection, updates that come as fast as they are sent no longer keep back the later monitors, put-callback answers, access-rights notices and the notice that a PV is gone. They waited until the updates paused, as they do in C.
- CA server and PVA groups: while updates come faster than they are sent, every monitor of a connection, and every client of the groups, gets an equal share of them. One that changes seldom keeps two updates made at once, such as a pulse of 1 and 0, where the second often took the place of the first; it still can beside a flood of property updates, or of an array read through a filter, on the same connection. A monitor alone on its connection has as many updates waiting as in C. With more of them, C gives the most to those that are posted to first. A string or an array, of which one update waits, takes one place from the others.
- CA server: what a client sent before it went is performed, as a C IOC does. Puts behind a put callback that still waited for its record were dropped; on the thread backend each was written a minute late. On tokio two things differ from C: a request held by a gateway PV ends with the client at once, as in pcas, and replies are sent for `EPICS_CAS_SEND_TMO` (5 s) at most after the client has gone, where C goes on.
- CA server on tokio: a get or monitor of a record that is held for long no longer stops clients that ask for something else. With one record held for 2 s at a time they waited up to 2 s; only the clients that ask for that record wait now, as in C. The same holds for PVA puts to a group with `+atomic` that wait for one another, and for a put of a sequencer program that ends while the program waits for a record. The limit is tokio's 512 blocking threads per process: with more connections than that waiting for held records at once, the others wait too.
- CA server on the thread backend, RTEMS included, and `BlockingCaServer` anywhere: a get of a PV that a program gave a read hook, or that is still `pending()`, is answered when the PV has its value, or with ECA_GETFAIL, as on tokio. Since 0.32.0 such a get ended the client's whole connection: all its channels disconnected, its monitors stopped and its put callbacks failed, and a client that asked every 0.5 s was away nearly all the time. Records and other PVs were not touched. A read hook that needs a tokio runtime gives ECA_GETFAIL there, as there is none.
- CA server: a client that monitors and reads the same PV no longer gets, for its get, a value older than an event it already has. A `caget` beside a monitor could leave the client with the old value.
- CA gateway: with `--no-cache` a get no longer returns a value older than an event the client already has. About one get in ten did while the PV changed fast.
- CA gateway: when the read right of a PV comes back upstream, its clients get only the value of now, and each open or new client gets it also when the upstream is itself a gateway. They could get the value from before the loss first, and a CP record could put it when both rights came back; with `--no-cache` every new monitor that followed the last one got it too. 0.38.2 has the fault. When the read right alone comes back, a CP record can still put the old value first and then the new one, as in C.
- CA gateway: a client that puts and then gets the same PV reads its own put or something newer, and after a put callback what the record made of it, such as an `Acquire` gone back to 0. The cache answered with the value from before. Such a get now costs one get on the IOC; gets of clients that do not put are still served from the cache. It also waits for the IOC, as every get does with `--no-cache`: while the IOC stands still, or another client's put callback holds a slow record, a `caget` with a short timeout can fail where it got the old value before.
- CA gateway: when a client gets the read right of a PV after it has opened it, each of its monitors gets the first value once, as from a C IOC. It could get it twice, and a CP record behind the gateway then ran twice for one value, so a counter counted wrong. The same holds when the right goes and comes back: values from before the loss that still wait to be sent are dropped, and the client gets the value of now once. It comes with the units and limits of now. An IOC sends it at the return; another gateway does not, so there the gateway asks for it and the client has it some 50 ms later.
- CA gateway: units, limits or a precision that come from upstream after the first value are sent at once to each monitor that shows them: a text, a graphic or control type, or `DBE_PROPERTY`. Only `DBE_PROPERTY` monitors got them; the others had to wait for the next change.
- CA gateway: a PV whose read right upstream denies at the connect gets its metadata first and then its value once the right is there. The value came without units and precision, and could come twice; without the cache a control type stayed without them until the next change.
- CA gateway: a value that upstream sends as the read right goes a second time no longer counts as current. Clients could see it as new at the next return, until the next change.
- CA gateway without cache: a monitor opened before upstream has answered gets the first value once. It got it twice, as from C's ca-gateway.
- CA server, CA gateway and QSRV: an array or a string whose event still waits when the next post comes is shown with the alarm and the time of its last post. The client got the newest value with the alarm and time of an older one, so a MAJOR that was over stayed shown until the next post, as in a C IOC. The `sync` filter lets such a value go the same way. Three limits stay as in C: a post that a filter or the monitor's mask drops changes nothing, also not the alarm of an event that waits; an event that is already on its way may show the older alarm once, and the next event follows; the first event of a monitor can be such a one.
- CA server, CA gateway, and the `ca` links and sequencer programs of an IOC: the events of one client leave in the order in which the records posted them, with any number of monitors. From the 36th monitor on a circuit they came by groups of 35, so a client could see a later change of one record before an earlier one of another; a sequencer program that compares two such values could take the wrong branch (pf4 lost "use mono" so). 0.38.2 has it, and so has a C IOC. One limit stays, as within one group in C: when a client is slow and one of its queues is nearly full, or it has switched events off, a waiting event takes over the newer value and keeps its place, so that value can come before another record's event that was posted in between.
- CA server: a stop, SIGTERM or `iocPause` first sends the replies a client is owed, and ends a TLS connection in order; they were lost.
- CA server: the audit file gets each put when it ends, and alarm acknowledgements are in the put log and the audit.
- CA server and client TLS, PVA TLS: a session is never resumed, so a client whose certificate has expired no longer gets back in on an old session.
- IOC, gateways, PVA servers and procserv-rs: a SIGTERM or SIGINT that arrives while the program begins to listen for it is no longer missed. The program ran on.
- IOCs, gateways, CA and PVA servers inside a program of your own: a program that waits for SIGTERM or SIGINT itself, in the task that polls the run of the server or `IocApplication`, and then drops that run has the time to save and end by itself; the run ended the process under it. The run waits until every listener in the process has been told and the program's task has gone through its `select!` 64 times, up to 1 s if a thread is held or messages keep the program busy meanwhile.
- IOC: SIGTERM and SIGINT run the exit callbacks to their end, with autosave stopped in order; no further line of `st.cmd` runs after one. A terminal or log pipe that is gone no longer ends a thread of the CA server or softioc-rs that writes a message, and softioc-rs shows warnings and errors on the console. A log line that another thread raises before a command runs can come after the command's output, as in a C IOC; for the warnings of the servers 0.38.2 kept that order. A `tracing` line that `iocInit` or a shell command raises on its own thread is written by that thread, as in 0.38.2: it does not wait for the thread that writes the other lines, which a full CPU can hold up for seconds, and it stands while ^S has stopped the terminal.
- IOC: device calls and ports that do not return no longer keep `exit`, SIGTERM and SIGINT from ending the process. They wait about 8 s for all such calls together, name each record or port on the console and go on. A record held in a call keeps no other record from closing its links.
- IOC: a second SIGINT or SIGTERM ends a stop that does not get on, as with a stuck exit callback: 8 s after the stop began, or at once if it comes later. What ends sooner, like a callback of 4 s or autosave's last save, is not cut. One within a second of the first counts as the first, and a stop begun by a typed `exit` takes two signals as well. The console says so if the process is still there after 1 s.
- IOC: `exit`, SIGTERM, SIGINT and the return of `main` end the process also when stdout or stderr is a terminal, pipe or socket that is open and that nobody reads. One thread that stood in a print kept it alive for good, until someone read or killed it. At the end, what is still to be printed is dropped once nothing has been read for half a second, the lines for the other stream included. A console that is read gets every line, and a write to a slow file has 5 s.
- IOC, gateways and servers go on when their terminal is gone: saveData stopped saving scans after the first file it could not write.
- Programs that run several IOCs or servers, one after the other: a server started after an IOC ends on a signal of its own, and a second IOC beside a running one is refused and leaves that one alone; it ran its exit callbacks. A signal between two runs ends the next one, or the process at once if a CA server has run before without an IOC. A SIGTERM or SIGINT also ends a program that holds the future of `CaServer::run` or of a gateway's run without polling it, 3 s after the signal (a gateway about 6 s) or 3 s after the end of a drain, also when the program has already taken that signal itself.
- iocsh: of several lines pasted at the prompt, or typed while a command runs, every one is run; only the first was.
- saveData: it reads its file system, directory and base name, which it took for empty, so that it saved no scan. An extra PV that is an array of characters is saved whole.
- saveData: an extra PV that is an array of strings is saved with its first string; it was saved empty.
- saveData: a `[fileSystem]` directory is used by its whole name, up to 254 characters, and a longer name is refused with a message. As in C, the name was cut to 39 characters: refused as "RW permission denied !!!", or the data went into the directory of the cut name.
- saveData: `saveData_Init` takes the whole name of its request file and all of its macros. As in C, both were cut to 39 characters and a macro's value to 19, so the file was not found, or PVs were looked for under a cut name.
- saveData: a finished data file is no longer overwritten. The 100th scan with one number, and each one after it, wrote over `_99`, and a scan that started while its directory was away could empty the file of its name; it takes the next free `_nn` now and says so.
- saveData: a file is reported as written only after its close succeeded, so a full NFS disk or quota is noticed, tried again and named.
- saveData: after a header that could not be written, or a scan that was not saved, the next inner scan no longer goes into the file before it or over another scan's points.
- saveData: a scan that is not saved is answered too; the next one waited on `.AWAIT` for good. Scans linked in a ring no longer hang saveData.
- saveData: NPTS written while its scan runs counts from the next run on; it damaged the file. A detector or positioner whose IOC goes away during a scan keeps the points it had.
- saveData: the descriptions of positioners, read-backs and detectors are in every header; one could be empty. Names, units, descriptions and paths that are not UTF-8, such as a Latin-1 `µ` or `°`, are used and saved as they are.
- saveData: a break of the connection to a scan record in another IOC no longer cuts a 2-D scan into several files, saves it twice or stops the scan, and a scan started during the break is saved with its own settings.
- saveData no longer waits for a connecting PV of another IOC while its own message queue is full.
- sscan: a detector or read-back PV in the scan's own IOC that is an array or a string is recorded with its value; it was recorded as 0 under "SCAN Complete", without an alarm.
- sscan: a pause, an abort or a process pass from outside during the last array read no longer leaves the scan BUSY or ends it with wrong arrays, and a put-callback to EXSC is always answered. A pause right before a step's puts no longer leaves the scan standing.
- sscan: a pause no longer takes PDLY, DDLY or the client wait from the point it ends on, and a pass from outside (PROC, FLNK, a PP put) no longer cuts PDLY, DDLY or RDLY short, where C reads the point at once.
- sscan: GO in `alignParms.db` starts the scan behind the settings it sends. The start could arrive first, as it does in C, and the scan ran with the old ones; an IOC that loads its own copy of the file still does that.
- sscan: a scan started while the IOC of its detectors is away waits for every one of its links, and then runs with all of them; C goes on at the first link that is back, and the scan could record 0 for a whole detector and still say SCAN Complete. A link whose server is up but does not answer the request for its limits and units is waited for `EPICS_CA_CONN_TMO` + 6 s (36 s by default), then used without them. 0.38.2 has the fault.
- sscan: a scan asked for while the IOC of its positioner is away no longer starts from an old position. At the reconnect a relative scan could take the position from before the outage (C: 0) and drive to the wrong place; the limit check and the way back to the start used it as well. The scan now waits until the positioner's value has come on the new connection ("Waiting for P1's position"). If it has not come after about 36 s (EPICS_CA_CONN_TMO + 6 s), a relative scan is refused with "P1's position is not known" and moves nothing: like a scan its limits refuse, it stays busy until it is aborted. An inner scan refused at the limit holds its outer scan until the INNER one is aborted, as any refused start does. An absolute one goes on.
- sscan: a readback PV that is replaced by `time` is let go. Its link stayed open: when that PV's server went away, every later start waited for it, and when it came back the scan read the old PV again instead of the time. One thing differs from C: when R1PV is set to `time` while a start waits for just that readback, the old PV's return no longer starts the scan; EXSC 0 and then 1 starts it.
- sscan: the move after a scan to the peak, valley, edge or centre of mass goes to a place of the motor. With `time` as readback the motor was sent to the seconds of that point (peak at 105: it ended at 0.6); in a relative 1D ARRAY scan the start was left out (2 instead of 52), and in a 1D ARRAY scan by table the motor went to 0. C does the same in all three. What is plotted and saved stays as it was. A readback PV such as an encoder leads the move as before; a point where it could not be read, or that its array does not reach, is told from where the motor was driven to and from the readings next to it, also in a table with uneven steps or one that turns; if it was never read, the place the motor was driven to counts. A table that a client puts for the next scan while a 1D ARRAY scan still waits for its arrays no longer moves the motor to a place of that new table. In a FLY scan with `time` as readback the places are the evenly spaced ones, as without a readback. With `time` as readback the sign of an edge now follows the position, as it does without a readback: in a scan from high to low +EDGE and -EDGE change places. While the first positioner stands still, +EDGE and -EDGE no longer change places at a negative position, and in a scan by table the centre of mass no longer sends that positioner back to where it was before the scan (it stood at -5 and ended at 20); C does both.
- sscan: a detector that cannot be read at one point no longer puts a wrong sum into an ADD TO PREV or ACCUMULATE scan. The sum of the point before was added in place of a reading (10 10 10 10 10 became 20 20 30 20 20; C does the same). Now the last reading is added, which is what a NORMAL scan stores for such a point.
- sscan: a scan follows its links' access rights as they change. A PV that the record could not read or write when it connected can be used as soon as its access rule allows it, where the scan stayed at "Waiting for PV's to connect" until the IOC was restarted; the PV status fields (`P1NV`, `D01NV`, `T1NV` and so on) show a right that is given or taken away, and a scan that waits goes on by itself. A scan holds at a detector or read-back that gives no value, because the right to read it was taken away or the server refuses the get (a text that is no number, an array larger than the server sends): it asks again when the right is back and once a second, where it asked thousands of times a second with a line in the log for each. `SMSG` names the link it waits for ("Waiting for D01's value"), the log has one line, and one abort ends the scan. 0.38.2 has these faults, and so has C, which however sees a right to write that comes later.
- sscan: a linear scan that starts where its motor stands goes on from the start itself. Such a scan sends its motor one last digit beside the start, since some positioners act on a change alone, and that digit was carried into every later point: a scan of 8 points from 113 to a soft limit of 120 asked for 120.00000000000003 at the end, the motor record refused it, and the last point was stored at 119 under SCAN Complete. C does the same.
- sscan: a linear scan whose steps add up to a hair past its end takes that point at the end itself. 113 to a soft limit of 120 in 6 points asked for 120.00000000000003: the motor record refused it, and the last point was stored at 118.6 under SCAN Complete. A scan from 0 to a positioner's own limit of 7 in 26 points was refused before the start, with `> HI_Limit @ point 25`. C does both. All other points stay as they were, also the last one of a scan whose steps add up to a hair less than its end.
- sscan: a running scan waits for a link that it loses, up to about 36 s (`EPICS_CA_CONN_TMO` + 6 s) with SMSG "Waiting for D01PV to connect", and takes the point again once the link is back. C and 0.38.2 went on, stored 0 or the wanted position for each point of the outage and ended with "SCAN Complete". The detectors are triggered once more for that point, so a camera that saves files has one image more than the scan has points; the log names the point. A detector or readback that stays away is left out as before; a positioner, trigger, before-scan link or array trigger that stays away ends the scan ("Scan ended at point 6: P1PV lost"), and what was taken is saved. ALRT is then 1 until the next start.
- sscan: a fly scan does not wait in flight. A lost link sets ALRT to 1, and the scan ends at the first put to a trigger or positioner that is away, so that no point is stored without its trigger.
- sscan: a put to NPTS, P1SI, P1DV or another field of the points is refused also while the detectors are read and while the scan waits for a link; it could end a scan of 10 points at 6 with "SCAN Complete". While the scan waits for its arrays or for AWAIT such a put is taken, as before.
- sscan: a start at work no longer hangs when the right to read a positioner is taken away. After about 36 s a relative scan gives up, BUSY until it is aborted, and an absolute one goes on without the return to the old position.
- sscan: a 1D ARRAY scan no longer hangs when the link of its array trigger is gone at the put, as it does in C. An array that has not come when the scan is aborted twice is stored as 0; C and 0.38.2 show the values of an earlier read.
- autosave: a name that ends at its dot, such as `xxx:saveData_fileSystem.$`, is restored; nothing was, and the next save wrote empty values over the `.sav` file.
- autosave: a write or an fsync that fails, as on a full disk, no longer replaces the last good save, request or `asVerify` file; the save is tried again.
- autosave: a change or a trigger that comes while a set is being saved is in the next save; it was lost until the PV changed again.
- autosave: a `.sav` the IOC may write in a folder closed to new files is saved; it never was. One that is a symbolic link stays a link and its target is written; another account's link in a folder like `/tmp` is refused, as in C. A replaced file keeps its owner, group, mode and access list.
- autosave: a link at the name of a save file's temporary copy is removed and not followed. Whoever could write in the save folder could have an IOC run by root overwrite any file with it.
- autosave: on RTEMS every save replaces the `.sav` and `.savB`; each was written once and never again.
- autosave: a request file's `file sub.req P=$(P) R=$(R)`, with blanks between the macros or one pair of quotes round them, gives them to the included file; none of its PVs was saved.
- autosave: `set_savefile_path` and `save_restoreSet_status_prefix` may follow the `create_*_set` lines, as in C.
- autosave: a priority set with `set_saveTask_priority` right after the first `create_*_set` line is kept.
- autosave: the console names the file, the line and the text that is not read, when a request file does not end with a newline or a line is longer than 198 bytes. As in C, that PV is not saved; nothing said so. End the file with a newline.
- autosave: on RTEMS, where folders cannot be listed, the config menu reports that and fails; it showed an empty list.
- Examples: `sim-detector` and `mini-beamline` restore the settings of their detector and plugins at a restart; their `st.cmd` gave the restore the `.req` file. A `.sav` that an earlier start left is read at the next one.
- Examples: five motors of `mini-beamline`, `ph:mtr`, `edge:mtr`, `slit:mtr`, `dot:mtrx` and `dot:mtry`, keep their positions over a restart; they started at 0. The three of the monochromator start where `st.cmd` puts them, as before. The request file names `DVAL`, the position the motor record gives the controller at `iocInit`, as in C.
- caputlog-rs: a record behind the log PV that runs `caPutJsonLogInit` no longer stops the logger and itself for good.
- asyn: a waveform of UCHAR sends its bytes to the device; it sent the text `[65, 66, ...]`.
- asyn: `\x02` in AOUT, OEOS or IEOS of an asyn record, or in the command of `asynOctetCmdResponse` and `asynOctetWriteRead`, is the byte 2, as in C; it was taken as four characters.
- asyn: an IOC no longer hangs when a driver whose port does not block posts an array, a string or an enum table while a record of the same lock set is processed.
- asyn: a driver that asks for a parameter by name finds it in any case, as in C; the link was refused.
- asyn record on I/O Intr: it goes on after a value that came while it was disabled or the IOC paused, where it stayed silent for good. A put to `PROC` beside a value from the driver is sent; it was lost without an error. A value posted during the record's own transfer no longer starts another one, on some ports without end.
- asyn record on I/O Intr: it no longer gets values from the port it has left, and `UI32INP` has only the bits of `UI32MASK`.
- asyn record: AOUT, AINP, OEOS and IEOS keep bytes that are not UTF-8, such as a Latin-1 `°` or `µ`; the device and the clients got three other bytes for each.
- asyn: a waveform with `asynOctetWrite` or `asynOctetWriteBinary` and `asyn:READBACK` keeps the driver's value; it wrote its old one back, processed without end or stayed busy after a put. Array outputs write every put and keep a callback that comes during a write.
- asyn: an output with `asyn:READBACK` and `TSE` -2 posts each value with the driver's time of that update, not of the one before, and one whose queued write ends in simulation or by `IVOA` follows the driver again at once.
- asyn: an output with `asyn:READBACK` shows the value its driver reports from inside a queued write also with `asyn:FIFO` 1, or with as many updates waiting as `asyn:FIFO` holds; it kept the value put.
- asyn: records that C sets Passive at `SCAN` "I/O Intr" (a scaler, the time-series waveforms, an output with `asyn:READBACK`) hear their driver again, so a count ends and a time series does not stay BUSY.
- asyn IP server port: a broadcast reaches every client, also while one of them is being read or does not read; a write that no client took fails. The next client's first line no longer begins with what the one before it left unfinished.
- asyn: with `asynInterposeEosConfig` on a port that has an EOS layer already, the output terminator is sent once, not twice.
- asyn Prologix: the port goes down with its TCP link and is connected again; every transfer failed until a restart. A reply cut off by the close is an error; a part of it was taken for the whole.
- asyn on Windows: a serial read ends with the bytes that have come; each took its whole timeout.
- asyn IP server port in UDP mode on Windows: a datagram that came as a read ended by its 200 ms timeout could be lost.
- CA `BlockingCaServer` on Windows: a search that came as a read ended by its timeout, 10 or 200 ms, could be lost.
- stream: an I/O Intr record on an IP server port in UDP mode no longer holds the port for good after a datagram; every other request to the port hung, as in C. Nor does a record that is processed or scanned there while nothing comes, and an IOC that ends meanwhile no longer takes 5 s for it.
- asyn: `asynShowOption` and `asynSetOption` with the key `delay` reach the layer of `asynInterposeDelay`, also on a Prologix or USBTMC port.
- asyn: at the end of an IOC a driver's shutdown is waited for until it is done, with a message every 8 s; it was left after 5 s. A file plugin's close and autosave's last save are waited for in the same way. Ports end one after the other as before, and one that does not end in its part of the 8 s goes on ending while the next is asked. A driver, file plugin or save that calls `exit` itself is not waited for.
- modbus: a TCP device that puts a wrong length into the header of its replies works, as with C; each reply was refused.
- modbus: a late reply of another slave on an RTU or ASCII line is skipped. The records of the slave asked next took its registers without an alarm, as they do in C.
- modbus: ports that share a link no longer get into each other's exchange: the link is held over the write delay, the request, the whole reply and a UDP resend, as in C.
- modbus: a read or write of a coil port converts one word for each coil whatever the data type, as in C. With INT32_BE a longin read two coils as one value, and a longout of 1 switched the coil off.
- modbus: a `MODBUS_READ` that runs before `iocInit` ends reaches the I/O Intr records at its end. Without a poll time it never did, and the next one handed out the old block and read nothing.
- modbus: a BCD output given a value below 0 or past 32 bits writes the register C writes; a program built with overflow checks lost the port at a value past four digits.
- stream: an I/O Intr record no longer loses the lines that reach the IOC in one piece, such as an answer and an event behind it, where its protocol has no `InTerminator`. The piece is matched as a whole first, as before and in C; only one that does not match is taken line by line, up to the port's own terminator, or block by block where the format reads over the ends of lines. A protocol slower than its device shows current values and leaves lines out, as in C: once a line has waited 1 s for its turn, the record goes on at the newest. With an `InTerminator` or `MaxInput` it reads every line in order, as in C.
- stream: a line whose first half another record's read has brought is one whole value when its rest comes a while later. Where no poll came within `ReadTimeout` it was cut in two values; C drops the first half and gives the second as a value.
- stream: messages whose end the device tells itself, as over GPIB, stay apart when several come while an I/O Intr record is busy. With an `InTerminator` or `MaxInput` in the protocol, 1, 2 and 3 were read as 123.
- stream: a device that sends without ever ending its line can no longer fill the memory. Past 64 MiB (8 MiB on RTEMS), or past `MaxInput` where that is more, the line is lost with an alarm and a message, and the record goes on at the next one.
- stream: before an output all old input is read away, also what stands behind an empty line. That stayed in the port, as in C, so after one late answer a polled record took each answer for that of the next question, for good.
- stream: an IOC no longer hangs when input, an event or a connection change comes from the driver while a record waits for the port, or while a protocol puts to another record. A device that sends without a pause no longer keeps other records waiting.
- stream: a port is free for the other records again when a protocol ends while it waits for the port; one that was aborted in that moment blocked it until a restart.
- stream: an answer that comes late no longer ends the wait after it: a timeout behind a reply that had come gave "No reply", an event from before an `out` answered the `event` behind it, and a poll the port refused left an I/O Intr record silent for good.
- stream: after a timeout with part of a reply the next cycle reads its own reply; every later one was INVALID, and an I/O Intr record processed without end.
- stream: some thousand polls without a reply, or lines that do not match, no longer end the IOC. Nor do a protocol or variable that refers to itself, now an error with its line, and a regular expression with `\K` in a lookahead or, in a build with overflow checks, one such as `(?>(?:OK|(ERR)))$`.
- stream: waveform, aai and aao work after a client put fewer elements than `NELM` while a monitor was behind; an aao stayed active for good, or a client lost its connection.
- stream: `streamReload` replaces the protocol and leaves the record as it is. An mbbi, mbbo or their Direct types with a `SHFT` read or sent 0 after it, and an aai lost its elements. A record processed during a reload no longer stays active.
- stream: a `Separator` of `\0`, `\?` or `,\0` ends with the input; every read of the array was INVALID with "18446744073709551615 bytes surplus input". `%B\x00\xff` no longer runs without end.
- stream: an `&` in the text that `\U`, `\L`, `\u` or `\l` of a `%#/…/…/` converts stays an `&`; it was replaced by the match, and a reply with ESC U in it could grow without end.
- stream: a `#` after a variable in a quoted string, as in `"\$1#"`, is text; it began a comment. Several blanks there still become one, as in C, with a message at the load.
- stream: input that comes while a record is held, by its `FLNK` chain, a put or a reload, is kept and read in order, up to 1 MiB for each record, some 9000 short lines. What does not fit is lost with one INVALID and one message, and the line it cuts is skipped.
- stream: a protocol starts only after the record has shown how the last one ended. A reload, `iocPause` or `SCAN` change between the two sent an output twice, as in C, or gave a value the last run's alarm.
- stream: a message that only `ReadTimeout` ends does end while the port is busy with other records, or while its record still processes the last one. 0.38.2 kept it and added the next message to it, without an alarm.
- stream: an I/O Intr record without `InTerminator` ends its lines at the terminator of its port. It took one that another record's read had set for itself: a line was then torn in two, or a "34" and a later "78" were read as 3478. What comes in a read without a terminator is a line of its own, as in C.
- stream: the first bytes of a new connection are not added to a line that the last one cut, nor input to a piece from before other input that no `in` took: a "1" and a later "8" were read as 18.
- stream: a request the port refuses, as when it is disabled or disconnected, ends the protocol with an alarm. In its middle the record stayed active for good, and in an `@init` `iocInit` never ended.
- stream: an output to a port the record polls, or that has just answered it, is sent: it was refused as "already queued" or ran into `WriteTimeout`, as in C.
- stream: after a read that a disabled or disconnected port refused, the port has its own input terminator again. Records of a protocol without `InTerminator` timed out from then on.
- stream: `exec` runs its line in the iocsh shell; every one ended its protocol with an error. `streamReload` and `streamReloadSub` work as `SNAM` of a sub or aSub record.
- stream: an I/O Intr record with an `@init` handler takes input again after a `streamReload`, and a reload ends an `@init` that never ends.
- stream: no reply ends the thread of its port, and with it every record there: a `TIME` before 1990 or a checksum behind a `%#/…/…/` that makes the line longer did.
- mqtt: an IOC that ends while it is connecting to its broker sends the DISCONNECT too, so the broker does not take it for lost. If the broker does not answer, the exit takes up to half a second longer for each port.
- mqtt: a message of any size from the broker is taken. One over 10 KiB, or one that took longer than the keep-alive to arrive, ended the connection, and a retained one did so again after every reconnect. The connection is also kept while a message to the broker that is longer than the system's send buffer goes into it, however long that takes.
- mqtt: a broker that goes silent without closing the connection is noticed also while puts go on, two and a half keep-alives after its last sign: the connected PV went on showing 1 and the puts were lost without a word. Puts already handed over then fail with the `onFailCb` error line and are not sent again, as in C.
- mqtt: a session that ends on a DISCONNECT of the broker or an error of the protocol prints its cause before `Connection lost`. An IPv6 address without a port, such as `mqtt://[::1]`, is taken whole.
- seq: `seqChanShow` prints unsigned and long variables; it left the value out.
- seq: `pvPut` and `pvGet` with SYNC or ASYNC return an error at once when the request is refused, for want of access or for too many elements; the program waited for an answer that never came.
- seq: a `pvGet` or `pvPut` that the server refuses returns pvStatERROR with SYNC, where it returned pvStatOK, and `pvStatus`, `pvSeverity` and `pvMessage` tell why; with ASYNC every `pvGetComplete` or `pvPutComplete` that returns TRUE sets them. One lost with its circuit gives pvStatDISCONN, also when the circuit is back by then.
- seq: such a failure is told to the state set that made the request, until its next request on the variable, a cancel or `pvAssign`. An event of the PV sets `pvStatus` as before, and the next complete call tells the failure again.
- seq: a `pvGet` or `pvPut` made right after a circuit came back could end as lost, with the server's answer dropped, when the disconnect was handled late. A request now ends by its own answer or by the loss of its own circuit.
- seq: a program started before `iocInit`, or before the program around it installs its CA client, connects to other IOCs' PVs once the client is there; it never did.
- seq: a slow or stuck CA server no longer holds up a program's requests to other servers, and what waits for it is bounded: `pvPut` waits, as in C, until the circuit drains or is given up.
- seq: a program whose monitor is denied READ, or whose field cannot be read as the variable's type, starts and is woken by the error event, as in C; the error is logged once when it begins.
- seq: a `pvGet` of a PV in the same IOC no longer puts a value back that a monitor event has already replaced; the older value stayed in the variable for good, as in C.
- seq: a state set is woken by every event, also by the answer of a `SYNC` `pvGet` or `pvPut` in its own `when` conditions and by the monitor event such a put causes. In C a `SYNC` call over CA takes those wakes, and any other that comes while it waits, so a program can stand still with a condition true; against a record of the same IOC C tests the conditions without end and uses a whole core. Here no wake the conditions wait for is lost. After its own answer or echo a state set tests its conditions again after a pause of 1 ms that doubles up to 100 ms and starts anew at each state; every other event ends the pause at once.
- seq: a condition that puts with `SYNC` to a record of the same IOC is tested again after its own put.
- seq: a program stopped while a `SYNC` `pvGet` or `pvPut` waits ends after it; it went on for good, as in C.
- seq: `pvAssign` ends the get or put still under way on the old PV, and a `SYNC` call that waits for it returns pvStatDISCONN. Until then every `ASYNC` request on the new PV was refused and every `SYNC` one ran into its timeout, as in C.
- seq: `pvMonitor` or `pvStopMonitor` in one state set beside `pvAssign` of the same variable in another no longer ends the state set with a panic; the last call holds.
- seq: a value that is queued while the program empties the queue with `pvFlushQ` or `pvGetQ` keeps its event flag; it was seen only with the next one, as in C.
- seq: `pvAssignSubst(x, macValueGet("P"))` without `P` on the `seq` line unassigns `x`, as in C; the state set ended with a panic.
- seq: a pointer in a union set to another member of the same struct (`n.u.p = &n.x`) no longer stops the state set for good.
- seq: `seqShow` no longer overwrites the variables of a `+s` program; a value set and not yet put was lost, as in C.
- snc-rs: a `for` whose body declares a variable named like the one its step changes, `for (i = 0; i < 3; i++) { int i = 10; }`, ends; it ran for ever.
- snc-rs: `char s[4] = "abcd"` keeps its last character, `unsigned char` arrays take a text, and a flat brace list fills nested arrays as in C.
- snc-rs: programs that C's snc takes and rustc refused build: names that are Rust keywords (`type`, `match`, `self`), a local or parameter named like an event flag or the program, a `?:` between two kinds of text or in front of a longer expression, `NULL` without a definition of its own, and a companion's text or pointer where C wants a pointer.
- motor: a soft motor whose `DINP` and `RINP` are on another IOC ends at the last position that IOC sent. It could hear that the move was done before that position came, and kept the old one in `VAL`.
- motor: a soft motor reads `DINP`, `RDBL` and `RINP` by the links of its record, no longer by channels of its own. After a restart of the IOC behind `RDBL` it could keep the old `RBV` with LINK and INVALID until the axis moved again, and a move under way was stopped; without a restart `RBV` could stay one value behind with no alarm. A put to one of the three links is followed at once. The server converts what they bring to C's types (`DINP` short, `RDBL` double, `RINP` long). Where it has no value to give, as for a text that is no number, the old number no longer counts as read: with `RDBL` the motor shows LINK and INVALID. C's IOC ends there with a segmentation fault. 0.38.2 has no device for a soft motor.
- optics `pf4`: the filters keep following the mono while it moves. `useMono` went off without an energy typed to `E:local`, with both banks on at any step, and the filters stayed calculated for the old energy.
- optics `pf4`: a mono step, a blade or an operator's energy that comes at the start, or as a bank is switched on, while the program writes its own values counts; it was forgotten until the next change, as in C.
- optics `xia_slit`, `xiahsc`: an ID or `enable` put while the program waits for a PV of an IOC that is away or slow counts; the program undid it.
- optics `pf4`: the program no longer waits for the mono, neither at its start nor as a bank is switched on, so what is put before the mono's first value counts, and so does what is put while the program waits for the IOC of a blade; C lost both. Until the mono's value comes it works with the saved `E:local`; an energy of 0 is none, and without one it calculates nothing and moves no blade, where C did both for 0 keV. With `useMono` off the program never writes `E:local`; C put the mono's energy over it at the start. With `useMono` off and `E:local` 0 it takes the mono's energy for its first calculation and then keeps it. Of a position and a blade, and of an energy and `useMono` on, the one put last counts, also during the start and after the IOC of a blade restarts; C could take the older one. After a restart of the bank's IOC its display bits show the blades again, and no blade moves; C drove the saved position.
- optics `pf4`: a position, a blade, `useMono` or `E:local` that comes once more with the value it had asks for nothing. An alarm that comes or goes on the record posts it again, and so does an IOC that restarts at once; before the bank calculated, and with it off, the blade's value then counted as moved by hand and the position asked for was lost.
- optics `pf4`: a position asked for or saved is carried out on a blade whose IOC is away as that IOC comes back, with the bank on. The program showed in `fPos` where it found the blade, and the position was lost. A blade that comes back elsewhere with no position owed to it is shown where it is, as before.
- optics `pf4`: a bank that was put off stays off when its IOC restarts, or when it is put off during a calculation; the program could put it on again. What asks for a new calculation while that IOC is away is calculated as it comes back.
- optics `pf4`: of two inputs put right behind each other the last one counts: a position and a blade, or an energy, `useMono` and the bank's switch. The program could take them in the wrong order, so `useMono` put to 1 right behind an energy went back to 0, or `E:local` kept that energy. It goes by the times of the records; if one of them is in another IOC, has a `TSE` or `TSEL`, or is a field that a put posts before it processes the record (a transform's `.A`, an mbboDirect's `.B0`), by the order in which it hears of them, as before. As the bank goes on again, the mono's energy goes over one typed while it was off, also if the program was busy meanwhile.
- optics `xiahsc`: a calibration, a stop or a move that a disabled asyn record, or one of an IOC that is away, did not take is no longer taken as sent with `error` 0. The slit shows `communications error: 2`, and the command goes out if the record is back in time: a move within 90 s, a calibration within 2 minutes, a stop within 5. Later it is dropped, as with a dead port.
- optics `xia_slit`: a stop at rest that a disabled asyn record did not take is no longer shown as done with `error` 0, and a stop or a calibration right after a move neither. The slit shows `error` 18; the stop goes out if the record is enabled within 5 minutes, the calibration is dropped, as with a dead port. If the record had been disabled for some time before, `error` stays 0, the button stays on, and either goes out once the record is enabled.
- optics `filterDrive`: a `FilterMaskSetpoint` put while the program runs is carried out, also in its first seconds or while another PV was away; it was dropped.
- optics `filterDrive`: a transmission setpoint or an up or down step put during the start, a calculation or a move is carried out, and `Status` stays Busy until it is; it was forgotten, or stepped from the old blades, as in C. A setpoint saved from the last run still moves no blade.
- optics `filterDrive`: masks, transmissions and steps put during a move are served in the order of their puts, and an absolute one drops those before it; the older one could win. A refused mask leaves the blades where they are.
- optics `filterDrive`: a move that is cut off, as the IOC of a blade or of the wait time goes away or falls silent, is made in full once it answers again, for the blades it was chosen for; it could be lost or leave the blades half moved. `Message` says so or names the silent blade.
- optics `flexCombinedMotion`: a stop pressed while the program answers another one works, and a `caput -c` of a set point given during a move returns when its own move is done. A `busy` or `stop` left at 1 is put back at the start.
- optics `flexCombinedMotion`: `stop` stops the coarse motor at once and no move follows; the move ran to its end and others came after it. A set point put before the stop is dropped, one put after it is carried out; `stop` pressed again while it stands at 1 also drops a set point put between the two presses. A stop during the last fine move still lets that move end, as in C.
- optics `flexCombinedMotion`: a `caput -c` of a set point returns when the move has ended, also after a stop or a refused move; it never did.
- optics `flexCombinedMotion`: the program no longer moves without end when the coarse motor refuses a move, stands at a limit switch or gets no nearer to a home position at a limit; `maxRetries` counts every round. A mode chosen during a move is followed, and a sensor position that is not a number or is infinite, or, where the move needs it, a home position or a limit that is not a number, ends the set point and sends neither axis anything; `busy` stayed at 1 for good, and as in C the axes were sent the NaN.
- optics `flexCombinedMotion`: while the IOC of an axis or of the sensor is away, a set point stays owed with `busy` 1, and a stop with `stop` and `busy` 1; the program makes the move, or the stop, anew when that IOC is back. It put `busy` to 0 short of the set point, or after 10 s with the coarse motor still in its move. When the record of the set point itself comes back, nothing moves; C drives the axes again.
- optics `flexCapSensor.db`: a lost sensor shows as INVALID in `pos`, and `flexCombinedMotion` sends no axis a target from it; a set point of 30 drove the coarse motor to 330, as in C. An IOC that loads a copy of its own needs `MSS` in place of `NMS` in the `INP` of `voltage` and in the `INPA` and `OUT` of `posCalc`.
- optics `Io`: an energy of the monochromator that changes while the program writes its own results is followed, and `ArPcntr` stays ticked; both were lost, as in C. Of a ticked `ArPcntr` and a typed `efficiency` the one put last counts, also one that puts the value the record has.
- optics `Io`: a move of the monochromator while the IOC of `E_using` is away counts once that IOC is back, and a setting typed while the program starts beside a silent scaler or monochromator stays; both were lost, as in C.
- optics `orient`: a `caput -c` to `H`, `K`, `L` or an angle returns also when the matrix is bad; it hung, as in C, and the busy records stayed on.
- optics `orient`: a good A0 typed after a failed one is taken; only writing the lattice again helped. A failed A0 shows nine zeros, where C shows the identity. When it comes good in Auto the mode goes to Manual, so no motor moves before you set Auto again.
- optics `orient`: a good orientation matrix is no longer refused because a rounding made `errAngle` NaN.
- mca `SIS38XX_SNL`: an acquisition started while the program reads the spectra of the one before keeps `Acquiring` at 1. `DoReadAll` set again during the reads reads the arrays once more; it went back to Done unserved, as in C.
- std `femto`: a gain asked for, or a bit changed from outside, while the program writes its bits is taken; it was dropped, and the gain shown was not the amplifier's.
- std `femto`: a gain asked for during the start, or right after a refused one, is taken; the program put its own index over it, as in C.
- std `femto`: with the amplifier's bits in another IOC, the index and `gain` follow the bits at the start, after an outage and when an access rule is lifted, and a gain asked for while the bits are away is driven when they come; it was overwritten, as in C.
- std `delayDo`: a wait cut by a disable is over; the first standby after the next enable ran the action with no activity.
- std `delayDo`: an action put while the line to its records was cut is done when it is back; it was lost, as in C. A line that comes back in standby is no activity, and a disable, a standby or an activity from the cut counts before the action.
- std `delayDo`: `state` is right again when the line is back from a cut; what was put to it in the cut was lost, as in C.
- std `delayDo`: an activity that begins just as a standby ends is followed; it was taken for one that was over, so the action ran during it and not after it, as in C.
- optics mono programs (`kohzuCtl`, `kohzuCtl_soft`, `ml_monoCtl`, `hrCtl`): `Moving` stays 1 until the motors rest, also when their IOC answers late or its line is cut in the move; it could read 0 before they ran, as in C.
- optics mono programs: a motor that ends on its limit switch no longer keeps `Moving` at 1 for good with a stop every second. The message stays until it is acknowledged, and the motor can be driven off the switch.
- optics mono programs: a move that a motor refuses or never gets ends with `A motor refused the move`, the alert and Manual, and the motors already sent are stopped; it read as done.
- optics mono programs: a stop also ends a setpoint that is still on its way to the motor or waits in it, which started the motor again behind the stop, and one that a broken line swallowed is sent again while the motor moves.
- optics mono programs: a typed energy, wavelength or angle is no longer overwritten by the program's own copy of another one, an encoder count or a new limit.
- optics mono programs: `Put` takes along everything typed before it and drives to what is shown, also after a value that a limit refused, a limit that drew a setpoint in, or in `hrCtl` a change of mode or geometry.
- optics mono programs: a new lattice no longer leaves `Moving` at 1 until the next move, and in `hrCtl` and `ml_monoCtl` neither does a setpoint put with the value it has.
- optics mono programs: what a cut line lost of a program's puts is put again when it is back, also after a cut too short for the program to see, and a reconnect asks for no move. A value typed while the line was cut, or later in a move during which it was cut, is shown with `Line was lost, request not done` and waits for `Put`. A program knows a short cut by the record name of its first motor's name PV (`KohzuThetaPvSI`, `ThetaPv`, `ml_monoThetaPv`, `HR1_phi1PvSI`; `.NAME`), which is told anew then: a gateway between the program and these PVs must let `.NAME` through, or the program does not start.
- optics mono programs: in Manual the energy and angle shown no longer stay at an old place when the encoder moves on as a move ends.
- optics `kohzuCtl`, `kohzuCtl_soft`: speed control switched during a move no longer leaves the motors at that move's speeds or overwrites a `VELO` typed meanwhile.
- optics `ml_monoCtl`: Theta2 is driven at its own speed, not at Theta's, and the motors arrive together.
- optics `hrCtl`: in `Theta1 only` the second crystal's limits no longer bound the energy, and its limit switch no longer stops the first crystal. The same value put again keeps a detuned second crystal where it is.
- optics `kohzuCtl_soft`: Auto, Set or `Put` switched on while the IOC starts no longer drives the angle the records came up with, nor makes it the motor's position, and an energy typed at its limit is driven.
- optics `ml_monoCtl`: an energy and a `Put` typed while the IOC starts are carried out; the energy was only shown and `Moving` stayed 1.
- optics `xia_slit`, `xiahsc`: a put made while the slit moves, is read or was just stopped is no longer lost, and in `xiahsc` two axes put together both move.
- optics `xia_slit`, `xiahsc`: a late or doubled reply of the controller no longer gives an axis a wrong origin or limit, with every later move off by it and `error` 0.
- optics `xia_slit`: the busy records end when a move is stopped or refused.
- optics `xia_slit`, `xiahsc`: a stop, move or calibration that the port could not write is no longer taken as sent with `error` 0. It goes out when the port is back, a stop first, or is dropped with `error` 18.
- optics `xia_slit`, `xiahsc`: a stop lost with a dying connection is sent again to a slit that still moves, for up to 5 minutes, and no stop waits 30 s behind an `init` that was put again.
- optics `xia_slit`, `xiahsc`: a client that goes on putting `locate` no longer holds a move back, or fills the program's queue until it shows `error` 18 with the blades still moving.
- optics `xiahsc`: a move, stop or calibration is no longer lost or sent twice while the asyn record is still busy. After a communications error it keeps `error` 18 and tries again every 30 s, also with a port that was dead at the start; it took 10 minutes, or for good.
- optics: `hrCtl` and `orient` no longer stay Busy for good when a motor's answer comes late or the IOC refuses to move it. A refused motor raises the alert and sets the mode to Manual.
- motor: the commands of one controller's axes, a STOP too, run in the order they were sent, in turn with the polls. A STOP could wait without end while two or more other axes of the controller were busy.
- motor: a done that a driver's thread, such as the sim motor's, read before a move started no longer ends the move, with DMOV 1 while the axis runs.
- motor: a command to an axis whose asyn address or port is disabled ends at once with DMOV 1, or when a motion under way ends, and with STAT COMM and SEVR INVALID. It is not sent when the axis is enabled again; C keeps it and sends it then. One disabled axis stopped the commands and polls of its whole controller.
- optics: a table record whose motors are on another IOC checks their limits also at the first move after a start or an outage; it moved past them.
- optics: a table takes commands again after a motor refused to take its own speed back; it ignored every one until a restart, and a put-callback never ended. The alarm stays, a message names the links, and the next move that can puts the speed back.
- optics: a table moves a motor whose speed cannot be read at the speed the motor has, with a message that names the link; it wrote 0 into the speeds of that motor and of those after it and left it there.
- optics: a table whose motors were moved by hand to `AY` = 90 reads back numbers; it read NaN for some of them.
- sscan: a put-callback on a scanparm record ends also when the last of its links refuses the value; it waited for good.
- CA gateway: puts accepted before a stop reach the upstream and the put log, and `--putlog-all` logs refused puts too, as DENIED. A slow name service or a reload no longer holds clients.
- CA gateway: a flood of searches for unknown names no longer grows it without limit (18 GB in a minute); at most 32,768 lookups, 32,768 missed names and 100,000 names no client uses are kept, and a search past that is answered when it is asked again.
- CA gateway: a PV whose client went, or ended its monitor, while an update was still queued is freed; the gateway kept it in memory for good. A program that drops a subscription of its in-process CA client drops the callback at once, on the thread that does it, also with an update still queued.
- CA gateway: without the cache, changed units, limits and state strings upstream reach every client. A real of precision 0 and a number without a state name are shown as the IOC shows them.
- CA gateway: with `-no_cache` a client's first value is the IOC's, however long it takes; after 500 ms it was a 0 of the gateway's own.
- CA gateway: a put goes to the IOC in the type the client sent, and only the IOC converts it, so it stores or refuses what it does without the gateway: "abc" was stored in an array of CHAR that refuses it, and an mbbo took 0 for a state's name.
- CA gateway: a name with a filter or `$`, such as `X.{"arr":{}}` or `X.VAL$`, is a channel of its own upstream, as in C: it is found although no client has asked for `X`, and `""` put to `X.VAL$` no longer stores "0".
- CA gateway: in a pvlist under `EVALUATION ORDER DENY, ALLOW`, a DENY gives way to an ALLOW of the same or a longer spelling, and a rule for `X.VAL$` serves it.
- PVA gateway: the put log has a line only for a put that was sent. Puts and RPCs are not run twice at a reload, are audited when cancelled, and are limited by `rpc_timeout` alone; an access file and its pvlist come into force together. Upstream connections made for one user close 30 s after the last request, so many users no longer use up its file descriptors.
- PVA gateway: every condition of a p4p rule must hold: `UAG(A) UAG(B)` asks for both.
- PVA gateway: a string `INP` that goes from a number to a word no longer keeps for a rule's CALC what the number was.
- PVA gateway: `<prefix>:reload` called without an argument by pvxcall, p4p or pvcall-rs reads the configured files again, with only a pvlist too; it took the PV's name for the ACF's path and failed.
- PVA gateway: a search for a PV it does not hold yet, by UDP or by `EPICS_PVA_NAME_SERVERS`, is answered as soon as the upstream has the PV, up to 30 s later. Since 0.37.0 only the client's next search found it: with the IOC about 40 ms ping or more behind the gateway, or with two gateways in a row, the first read, write or monitor gave up after the tools' 5 s.
- PVA server: updates queued before a close reach the client, and it is told Finished only if the source ended the stream before the close. A monitor's first value comes once, filters apply to whole updates, and a large PUT on a slow line is not cut off. The ports of a server are free when its stop returns.
- PVA server: a client that reads nothing, or a source slow to answer, no longer costs memory without limit or holds other clients. A burst of more than 128 connections is accepted; of 5,000 at once, 619 were never served.
- PVA server: a client that asks for large values and reads no answer no longer makes the server hold one for each request: 1,024 GETs of an 8 MB value took 8.2 GB, now 38 MB. While the answers held for a connection are over a limit, a GET waits and takes its value when its answer has room, the oldest first; everything else goes on, so a PUT sent after such a GET can run before it. pvxs has no such limit; this one is ours on purpose. It does not count values that a source gives later, so a gateway, which asks upstream for each GET, still holds them all.
- PVA server: a client that cancels or destroys a request no longer waits for the answer to it. The server read nothing more until that answer was out: after a cancelled GET on a slow line, the next PUT ran 14 s late. An answer that is not on its way yet is now dropped, as pvxs does.
- PVA server on Windows: a client that does not read for a while no longer gets some bytes twice, which gave it a reply it had not asked for or ended its connection.
- PVA server on RTEMS: it holds at most one send budget for a slow client, at more instructions for GETs above 256 KiB.
- On RTEMS, a PVA client that never stops sending no longer keeps other clients' GETs and connections waiting.
- RTEMS: a boot command line sent as DHCP option 129 arrives, and replaces the whole compiled-in one. The image cannot ask for it, so the server has to send it unasked, as dnsmasq does with `dhcp-option-force`.
- PVA server: when an address of the host moves, replies leave from the new one within 15 s, where they failed until a restart; group and link-local addresses use the interface they name, and a search is answered only from an address the server listens on.
- PVA client: puts to one PV that one task begins together (`join!`, `join_all`), and those of `start_put`, reach the server in the order they were begun in, the first ones to a PV too. The older value could go out last and stay. Tasks that are spawned back to back and each call `pvput` still have no order.
- PVA client: a repeated `pvget` of a server that answers with changes only, as pvDatabase does, no longer reads 0 or empty for the rest. The typed readers read arrays and enums, which failed against every server, and report a member of another type instead of reading 0 (an alarm severity became NO_ALARM). An untyped array of mixed numbers is sent as a type that holds them all: `[1, 2.5]` went out as `1, 2`. A server that refused the first connection is asked again after 2 s.
- PVA: a member whose own name holds a dot, such as the column `X:Y.VAL` of a table, is read, put, requested, posted and linked to like any other. A put to it failed, a link to it read nothing or wrote nothing without an error, and a monitor was not told of its change, also behind the gateway. Where a type has both `a.b` and `a` with `b`, a put or a post of the one no longer reaches the other; the text `a.b` means `b` of `a`.
- PVA client with TLS required: pvxs servers are found by UDP search.
- PVA and CA clients, gateways: a program with a few async layers around a `PvaClient`, a `CaClient` or `GatewayServer::run`, or with its own layers on a `PvaGateway`'s source, no longer gets the warning `recursion_depth_exceeding_limit` from rustc 1.102, which is to become an error. Nor does one that spawns a boxed `GatewayServer::run` or `run_to_end`.
- PVA TLS: a renewed certificate may follow the expired one in a PEM keychain. It takes the place of an expired one if it is valid now, is made for the same use, and comes from a root CA in the file or from the same issuer; the server fell back to plaintext.
- QSRV: a put of an enum index above 65535 is refused, not cut to another state. A put of the alarm alone processes the record and leaves VAL as it is.
- QSRV: a put of a `long[]` keeps its 64-bit integers; 9007199254740993 was stored as 9007199254740992. The same holds for texts put to an INT64 array and for a JSON array of integers and decimals.
- QSRV: of two clients that put to one record with `process=true`, each processes its own value; one could be processed twice and the other never.
- QSRV: a get, monitor or put of a group whose members allow it is no longer refused because `DEFAULT` does not.
- QSRV: a tag or a group file that adds only `+trigger` or `+putorder` to a member defined elsewhere takes effect; it was ignored, and puts to that member were refused. A group with a value of the wrong type is served without that value, which a message names; the whole group was missing.
- QSRV: `*` in a `+trigger` list, as in `"*,b"`, stands for every field; it was looked up as a field's name.
- QSRV: a group with an `any`, `meta` or `proc` member on an input or output link, such as `X.INP`, is served; the whole group was missing. A put to that link through the group is refused.
- QSRV: an `any` member on a string field with `$`, such as `X.DESC$`, carries the whole text as bytes; it carried the first character.
- QSRV: a group monitor no longer grows the IOC without limit while one of its members has not delivered a value, as behind a closed `sync` filter.
- QSRV: a field that changes while its group cannot be read reaches the group's monitors with the next update; it stayed old until it changed again.
- QSRV: a group monitor whose client loses the right to read a member and gets it back at once has the last value; it could stay on the old one until a member changed again.
- QSRV: a get of an atomic group no longer stops for good, and every client of the group's records with it, when the program leads a member's name to another record meanwhile, with `PvDatabase::remove_record` and `add_alias`.
- QSRV: `dbLoadGroup` with a relative name finds its file although a `cd` follows before `iocInit`.
- QSRV: a group file with a character that is not UTF-8 in a comment, such as a Latin-1 `µ`, is loaded; it was skipped. Anywhere else such a character still skips the file, and the message now names the line.
- pvalink: a put to one field no longer writes its neighbours; a put made before the channel is up, or with `retry` over a disconnect, is sent when it is; a value the server has confirmed is not sent again over a later one; a forward link fires once.
- pvalink: a forward link (`FLNK` with `{pva:...}`) no longer reaches the server ahead of the value its record has just put to the same target, which was then processed with the value before; on a busy IOC up to 1 pass in 15. Within one processing chain the same holds for two PVs of one server, as `OUT` to `T.A` and `FLNK` to `T`, and for what was written while the server was away.
- pvalink: with `retry`, a value whose answer was lost with the connection is sent again, so its record may process twice. It is sent also over a value another client wrote meanwhile, but not over a newer put of this IOC.
- pvalink: a write without `retry` is now taken once the target's server is found; it was refused until the first value had come. The record keeps its LINK alarm until then. A write lost because the connection went away prints `<pv> PVA link put ERROR: channel disconnected`.
- pvalink: an array written right after a start or a restart arrives whole, where its first element did, and a long string is no longer lost. The same holds for CA links.
- CA and PVA links: an output link no longer loses its first write when the IOC starts or the target's IOC restarts. A record's links are opened, and searched again after a loss, in the order C's `iocInit` adds them. Above 2,000 PVA links lost at once, or where CA searches are dropped or answered late, some writes can still be lost, as with pvxs and C.
- CA links: the first value of a `CP` or `CPP` link waits until the links opened with it are connected, so that a record it processes no longer loses its write: at most 1 s and 0.25 ms for each CA link of the IOC after the first of them is found. With a PV in the database that no IOC serves, first values come about 0.5 s later than in 0.38.2.
- CA links: a forward link (`FLNK` to a `.PROC` with `CA`) to a record of the same IOC is served after the value its record has just put there. When that record was busy, or another link's put stood between the two, it could be processed with the value before and keep that result. It can now be processed once more than in C where another link's put stands between two such forwards.
- CA and PVA links: a put or forward through a PVA link, to this IOC or another, is served after the values that its record, or one before it in the same processing chain, has just put through CA links; a target in the same IOC could be processed with the value before. A run that such a chain asks for keeps this order too: of a busy record once it is done, through a `CP` link, by an event, or of a scan that it lets go on by `WAIT`; asked for by several chains, it keeps that of each. It waits for such a CA put, however long that takes, where DB links join the two targets, where both are in other IOCs, and where one is a group PV of this IOC and the other in it too; a slow record whose put is served before that one holds it up too. C sends it at once, and the target keeps the old value. The later PVA puts of that chain, and those of the next run of the record that made it, wait with it where both are to this IOC or both to others, so they arrive in the order made. Where no DB link joins the two, or only one of them is a record of this IOC, the other in another IOC, it does not wait, as in C. Where both targets are in other IOCs, a put or forward through a PVA link now starts only after the CA puts made before it in the chain have been issued; in 0.38.2 it could overtake them when many went out at once, and the target was processed with the value before. Values to another IOC over CA and over PVA travel on two circuits, so their order on arrival is not promised, as in C. While a PVA put waits for such a CA put, one that an unrelated record makes later to another PV of the same server can arrive first; C sends the two in the order made. Two PVA puts of a chain also keep their order when it processes again before they are sent: what the second one processes could keep the value the first had replaced; where a server takes longer than 5 s to answer, a put that processes its target can still arrive once before an older one that only stores, as in 0.38.2.
- CA links: the updates of one server reach the records in the order it sent them. After its restart a `CP` link could process its record while another input from it still held the old value, without an alarm.
- CA links: after a reconnect a link's value is invalid until the first new one has come, as in C; the one from before the outage was read as good.
- CA links: when both rights to a PV come back from a C IOC after its value changed, a CP or CPP record that reads it processes with the new value. It could put the value from before and keep it until the next change, as in C; 0.38.2 has the fault. When the read right alone comes back, the record can still put the old value first and then the new one, as in C.
- Database: a record's links are opened, checked and removed as in C when their text changes, calc's inputs included. `transform` sees a value that its own outputs write back: optics' `2slit.db` did not move its blades after a size put. A database with such a loop may show other values at start than under 0.38.2, as C does: in optics' `SGM.db`, the wavelength and the grating angle are no longer 0.
- Database: puts through CA links go out in the order the records made them, as in C; a setpoint and a start command to two records could arrive the other way round. A put to a record of the same IOC holds back the puts through CA links behind it while that record is busy or processes, as in C, but not while the record waits for its device.
- Database: a `CP` link whose source changes faster than its record, with the records behind it, can process is served, and does not hold up the IOC's other link puts; 0.38.2 hardly served it.
- Database: a record that panics while a CA link processes it, in a user subroutine or its device support, no longer ends all CA links of the IOC.
- Database: a CA link refuses a 64-bit or unsigned value that the target's CA type cannot hold; 2147483648 was stored as -2147483648 in a LONG.
- Database: a record that reads a CA or PVA link takes value, alarm and time of one update; an update in between gave the old value the new alarm or time.
- Database: a text of 40 characters or more goes through a CA link to a STRING field as its first 39, as in C; it was not sent, and no alarm said so.
- Database: lso and printf put their text, not the code of its first character, to a state or calc link: "0" set a state to true.
- Database: `VAL` of an lsi, lso or printf read by a sequencer program, by stream's format of another record's field, by `dbtgf` or through `db_get` is its text, or the number the text spells, as in C; it was the code of its first character.
- Database: of two puts to one `CP` link field at the same time, the record follows the link that is stored; it could go on with the other one.
- Database: a link to another IOC written with `.VAL` is searched with it, as in C, so a server or gateway that knows only `X.VAL` is found.
- Database: `\xHH` in a JSON link, a QSRV group or the JSON of pvput-rs is one byte, as in C, so `{const:"\xb0C"}` is a Latin-1 `°C`; it became two bytes.
- Database: two links that are changed at the same time to point at each other, written as an array of characters (`caput -S X.INP$`) or of one string, no longer stop both records for good.
- Database: an array of texts written by a link or through QSRV to a menu or `DTYP` field selects the choice its first text names; it was refused, or taken for a state of the bo or mbbo. Texts beyond the end of an array field no longer refuse the put.
- Database: an empty array put to a `$` name does what it does to the field: an aSub or waveform array of STRING becomes empty, and a plain string such as `DESC$` keeps its text and raises LINK/INVALID.
- Database: a monitor with `{"sync":{"first":"red"}}` opened while the state is set gets its first update, as in C.
- Database: a put-callback, of a client, a link or a program, is answered behind the I/O Intr passes that its write queued, as in C, so a read after the answer has their values; it could return the ones from before the put. A callback that holds up the queue of `PRIO` Low now holds up these answers, as in C.
- CA and PVA servers: the answers to one client's put-callbacks to records leave in the order the puts ended; a later one could pass an earlier one.
- PVA server: the answers of one connection to gets, puts, readbacks and RPCs leave in the order they were ready, also when the client does not read for a while; with the send queue full, or in a burst of requests to a source that waits for a lock, a later answer could pass an earlier one.
- PVA server on the thread backend, RTEMS included: stopping it while clients leave many large replies unread no longer aborts the process with a stack overflow. In a debug build some 1,000 unread 1 MiB gets were enough, and 0.38.2 has the fault at 3,000. A program that joins a task whose destructor panics gets the panic, as on tokio; on this backend it waited for good. On the thread backend a destructor that gives a task to an executor already stopped, and waits for it, never returns.
- PVA server: with a get, or a put's readback, and a monitor on one connection while the value changes, the answer no longer comes behind an event newer than it; a client that shows what it received last was left with the older value. The same holds for a get through the PVA gateway. There, and for a PV that a program posts to, the updates older than the answer also come before it, but for one posted between the moment the answer takes its place and the moment its value is read: that one follows the answer, and the newest value is still the last to come. While an answer waits for them a monitor holds up to 64 updates behind it, in 256 KiB for all monitors of a connection, even with a smaller `queueSize`; past that its updates fold into its last one, as in a full queue. To a client slower than its monitors, the answer to a get, a put, its readback or an RPC lets the events queued before it go first, of whichever PV they are, for up to 256 KiB of them and one that is larger than 256 KiB by itself; then it goes, so an older event may follow it, as with pvxs. That can be the event of the put itself: once one event larger than 256 KiB, or 256 KiB of smaller ones, of the connection was written since the answer was ready, of whichever PV, also of a monitor just closed. The newest value is still the last to come. Beside a monitor, the answer to a put or an RPC may come behind those to later requests, as each operation is told by its request id.
- QSRV: a group monitor whose client is slower than the group brings more of the group's values. With the monitor's queue full, two updates that name different members go out as one before a value is written over. Until now, as in pvxs, the newest post went into the last update, so with `queueSize` 4 a member that posted twice in one scan of a larger group lost its first value. Where the bytes of a connection's queues are the limit (256 MiB) and not `queueSize`, a value can still be lost that the old order kept, one for about 20 that are now saved. Opening a group monitor takes about 1.4 to 1.6 times as long as in 0.38.2. On a link that carries 65 % of the updates, a group in which one member triggers `*` and the others themselves tells its values later than in 0.38.2 and loses fewer (16 members, `queueSize` 4: the newest value after 183 ms, before 58 ms, the oldest member's after 322 ms, before 207 ms, and 9 of about 2,010 values lost, before 61). A program that posts different fields each time through `SharedPV::post_delta` to a client 32 or more posts behind pays for this with up to 2.7 times the CPU instructions per post.
- PVA server: a client that takes longer than the idle timeout, 40 s, for one large reply and sends its ECHOs is no longer dropped, nor one whose requests stood unread while a source held up the server. While the answer to one ECHO waits for the client to read, its further ECHOs get none.
- PVA server: the requests of a client that takes nothing from the server for a while, 15 s or more, are read and run meanwhile, as far as they need no answer sent first. They stood until it read again.
- PVA server: a client that asks for something else while large answers are on their way to it is served at once. The server stopped reading behind them, so the client timed out, reconnected and sent its PUTs and RPCs again, which were then carried out twice.
- PVA server: a client is accepted before the groups of its account are looked up. With a lookup slower than about 200 ms (a slow LDAP or NIS server), pvxs' `pvxget` and `pvxput` over a name server gave up with "Timeout". Rules by group still decide the first operation. A client may now see its acceptance before `PvaServerConfig::auth_complete` has run, which is still before anything it asks for is handled; a client that leaves during the lookup never reaches the hook.
- PVA server, on the tokio backend: a request is no longer left unread while the server writes to a client that reads as fast; beside a monitor of 8 MB arrays that was up to 0.4 s.
- PVA server: on an IOC a client that reads tens of thousands of scanned monitors, or sends small requests without a pause, no longer holds up the other clients: beside two clients with a monitor on each of 20,000 records at 10 Hz the longest get of a run took 0.3 to 1.6 s in 0.38.2 and takes 1 to 38 ms, in one run of sixty-two 191 ms, on an IOC with three CPUs. When a client with 20,000 monitors leaves, the others still wait for up to about a second, as before. In exchange a PVA gateway held to one CPU and offered far more than it can pass, 400,000 updates/s, delivers 149,000 to 164,000/s where 0.38.2 delivered 310,000 to 333,000, for it now reads them all and drops the outdated ones itself, where the IOC was held back and dropped them; the longest get through it takes 0.4 to 0.5 s then, 1.7 to 1.9 s in 0.38.2. On one CPU at 200,000/s it delivers all, and on three CPUs 383,000 to 405,000/s of the 400,000.
- PVA client: with a get and a monitor on one connection, and a callback slower than the updates, the get's answer no longer comes behind an update newer than it, and the updates read before the answer are handed on before the get returns. With gets waiting, one update more than there are gets may stand in a monitor's queue, where its `queueSize` is less.
- PVA server that a program starts itself with `server_native::serving`, on the tokio backend: with a monitor whose events never paused and a client that read them all, the connection's requests could stay unread until its idle timeout closed it. The IOCs, tools and gateways of this repository do not serve this way on tokio.
- Database: a chain stopped at a breakpoint goes on with its records locked although a link was changed meanwhile, and a put to one of its records is processed when it goes on; it never was, and a put-callback was never answered.
- Database: `dbc`, or removing the last breakpoint, right as a record stops at a breakpoint is no longer lost.
- Database: while a breakpoint stops a record, an output with `asyn:READBACK` keeps the value its driver reported, and `dbc` no longer writes the old value to the device again. A put made meanwhile on a blocking port outlasts that value.
- Events posted faster than their records process no longer take memory without limit: beyond the callback queue of a `PRIO` they are dropped with a message, as in C.
- Database: `iocInit` no longer hangs for good when a driver or a callback processes a record with links while it runs.
- iocsh: `dbpf`, `dbgf`, `dbtr`, `dbtgf` and `dbtpf` work while `iocInit` initializes the records, as in C: a StreamDevice `@init` with `exec "dbpf t 5"` failed its record. `dbLoadRecords` is refused from then on, as in C; the links it loaded were not locked together.
- A record processed while its device support is initialized no longer stays active (`PACT` 1) until a restart. The process is refused with an error, a value put stays in the field, and the next process reaches the device.
- A driver that interrupts as fast as its records process no longer stops all other records of that `PRIO`. The same holds for links, swait, sscan, scaler and the puts of sequencer programs.
- IOC with `callbackParallelThreads` of 3 or more, on RTEMS too: a record's processing, or another callback, requested as one thread of its priority woke for an earlier one, could wait without end beside an idle thread while the others were held up. With one thread per priority, the default, or with two it does not happen; 0.38.2 has the fault.
- IOC with real-time priorities, which every one on RTEMS has: an I/O Intr record no longer stops for good, and the callback thread with it, when the thread that wakes it is interrupted half-way on the same CPU. A CA or PVA connection, the frames, monitor values and closes of a PVA server, the searches of a client, a PVA server's answers to searches, a gateway, saveData, a state program's puts, a fast epid and the poll loops of hsc and qxbpm could stop the same way.
- iocsh: `callbackSetQueueSize`, `callbackParallelThreads` and `scanOnceSetQueueSize` take effect after a motor or Modbus port in `st.cmd` too; the first two were refused there and the third did nothing.
- Database: a `TSEL` that names a record's `.TIME` through a CA link (a record on another IOC, or `CA`, `CP` or `CPP`) takes that record's time, and one that names a simple PV of the same IOC takes that PV's; neither ever did.
- Database: a CHAR or UCHAR read through a CA link is signed, as in C: 200 reads as -56, where 0.38.2 read 200. Clients such as caget-rs and the gateway read it as before.
- scalcout: `INAA`..`INLL` read a CHAR or UCHAR waveform of more than one element as text also when it holds one character: "h" over a CA link gave "104", and over a DB link a UCHAR gave nothing. One of NELM 1 still reads as its number, as in C.
- Database: a device support registered with `register_dynamic_device_support` for a choice named "Soft Channel", "Raw Soft Channel" or "Async Soft Channel" is used, as in C, for example mca's; the record took the built-in soft support and read `INP` itself. Where the menu of the record type already has the choice, as ai's has, the built-in one still serves it, as in C.
- Plain PVs without a record: two clients' puts to different fields of one PV no longer undo each other.
- Links to a PV without a record in the same IOC: the PV's own type and element count now decide, as with a record. lso and printf turned a text or number PV into an array of characters; sseq wrote nothing; scalcout wrote a text as its number; acalcout wrote one element and did not read the PV into `INAA`; compress took no sample; lsi, lso, sseq and scalcout read a character array as the number of its first character. sseq, calcout, scalcout and acalcout show such a link as `Local PV`, no longer as `Ext PV NC`.
- Access security: a client's rights under a name end when the record, alias or PV behind it is replaced; it kept the write access it had to the one before.
- Database: `record("#","AL")` and `dbDeleteRecord AL` delete an alias, as in C. They did nothing, and a later `record(ai,"AL")` wrote its fields into the record behind the alias.
- PVA server and QSRV: when an alias is deleted, the channels opened by it end, and so do those of a group when the record or alias of a member goes; a put that runs is answered first, also when it fails. Their monitors stayed on the old record while a put reached the new one. A group with a member that is gone answers no search until the name finds a record again.
- iocsh: `dbLoadTemplate` keeps the quotes in a row's value, so a JSON link with strings in it loads; that row and all rows after it failed.
- iocsh: `epicsEnvSet` with an empty name, or one with `=`, prints an error as in C and the script goes on; it ended the IOC. `iocshRun` uses its macros. ^C and ^\ while `system` runs a command end that command and not the IOC. On Windows, quotes in the line reach the command: `system 'dir "C:\Program Files"'`.
- Sequencer programs and `DbChannel`: `get_i16` of a wider integer keeps its low 16 bits, as in C; 70000 and a USHORT of 0x8001 both gave 32767.
- caputlog-rs and libcom: put log lines keep their order when the log is started anew, and a `scanOnce` request made while the worker stops is no longer lost.
- libcom on Windows (MSVC), where a panic in a destructor during an unwind ends the process at once: the panic hook waits up to 5 s for errlog to write the lines of both panics; they could be lost. Two such panics on errlog's own thread, in a listener, still are.
- libcom on macOS: `readiness::Poller::connect`, by which the CA and PVA clients connect in a build for the thread backend, tells a failed connect by its own error. A refusal or a timeout could come out as "Invalid argument".
- libcom on the thread backend, RTEMS included: a wake or an abort of a task whose executor is shutting down leaves the task to the shutdown. It dropped the task's future in the caller's thread, which hung for good if it held a lock that this drop takes. 0.38.2 has the fault.
- softioc-rs, qsrv-rs and dual-ioc-rs, and any program with `#[epics_main(worker_threads = N)]`: `TOKIO_WORKER_THREADS` goes over the program's own worker count, one in these three; it had no effect. A value that is no positive integer ends the program with status 1, as it does a gateway. For programs: `runtime::task::worker_threads`.
- Tools: camonitor-rs prints the lines of a PV, and those of all PVs of one IOC, in the order the IOC sent them, as in C; PVs that changed together came in any order. A closed stdout ends a tool without a panic; values that are not UTF-8, hexadecimal indexes and rounded times print as in C, and caget-rs and cainfo-rs with a negative `-w` always end as not connected. `softioc-rs -d=x.db` means what it does in C.
- procserv-rs: `--oneshot`, `^T` and the hold-off follow one rule; a child has 0.5 s to act on `--killsig` before SIGKILL; `unix:` socket permissions are as in C; the TCP port is free after a restart although a grandchild lives; a terminal that does not read no longer stops the child's output; SIGHUP reopens the log file; the pid file is written once signals are handled.
- ad-plugins: SWMR frames go to the dataset their `destination` names.
- areaDetector: as the IOC ends, the plugins write the frames still queued and the open files are closed; an HDF5 stream file could not be opened. The frames have up to 10 s and the files 20 s more; what is dropped then is printed with the plugin's name and the number of arrays.
- areaDetector: the `EPICS_PV` attributes of a file read before `iocInit`, by `st.cmd` or autosave, get their values once the IOC runs; they stayed undefined until the file was read again. A line names them until then, and `NDAttributesStatus` is OK, as in C, where it told a syntax error.
- areaDetector file plugins: a put of Capture, WriteFile, a file name or a count keeps its value when a frame is being written at that moment; the frame set the older value again, so Capture could read 1 with the capture ended. The same holds for SWMRActive and the chunk, layout and flush settings of the HDF5 plugin, and for the error of a WriteFile refused meanwhile. ArrayCounter and NumCaptured go on counting while a captured series is written.
- areaDetector file plugins: Capture=1 during a Stream capture closes the running file first; the next frames went on into it. A WriteMode put whose close fails takes effect; it read back as Single and no frame was saved.
- areaDetector file plugins: a put with callback to Capture or `FlushNow` that the plugin refuses ends, and the record shows the value that stands; it stayed at 1 and the client waited for ever.
- areaDetector drivers: a start or stop that arrives as a run ends takes effect; it was lost, so Acquire stood at 0 with images still coming, or at 1 with the detector at rest.
- areaDetector: a put to Acquire with callback ends after its exposure and, with `WaitForPlugins`, after the plugins have posted the values of its frames; it ended early, or never, when the next acquisition started close behind the last.
- areaDetector plugins: a put with callback whose work the plugin does itself (`ProcessPlugin`, a reset, `ReadFile`, `QueueSize`, `NumThreads`, a circular buffer's soft trigger, a file write) ends when that work is done and posted, also by the blocking plugins below, as in C; a client that waited for it read the old values.
- areaDetector file plugins: a blocking plugin below that puts `WriteMode`, `Capture`, `WriteFile` or `ReadFile` back on the plugin above it no longer stops both for good while a stream start waits. While a capture is written, `WriteFile`, `ReadFile` and a stream start from there are refused with an error and a line, `WriteMode` and `Capture` 0 only where they would close the stream that waits.
- areaDetector file plugins: a slow file that a put writes no longer holds up the frames of the source, and a callback may read or write the plugin's port meanwhile; both ports hung.
- areaDetector: a callback of a blocking plugin that reads the plugin's source during a frame gets its value; both ports hung.
- areaDetector: a restart or another put to ROI, ROIStat, Process, Codec, CircularBuff, FFT, TimeSeries, Pos or AttrPlot keeps its value when a frame is processed at that moment; the frame set the older one again, so a restarted acquisition read 0 while it ran.
- areaDetector plugins: a put to `QueueSize` or to one of a plugin's counters is no longer undone by the frame processed beside it.
- areaDetector plugins with several threads: the values that stay are those of the frame that came last, as in C; an older frame that ended later left its `UniqueId`, dimensions, time stamps or statistics.
- areaDetector Pos plugin with an attributes file: a put to one of its parameters during a frame no longer stops the plugin for good.
- areaDetector: the JPEG decompression of the Codec plugin and ColorConvert keep each dimension's offset, binning and reverse, as in C; BadPixel behind them corrected the wrong pixels of a cut or binned frame, and files and NTNDArray gave offset 0 and binning 1.
- areaDetector: a size from a PV, a file or a frame that the system has no memory for is an error of that put or frame; it ended the IOC, or the plugin's thread for good.
- areaDetector: an attribute of an EPICS PV that is disconnected as a file opens keeps its type; HDF5 stored all later values as 32-bit floats, and netCDF refused every frame whose value did not fit a byte.
- areaDetector: a file name that leads to a device or a pipe is refused; `/dev/zero` filled the memory of the IOC, and a pipe without a writer stopped the port. A bad pixel file with a UTF-8 byte order mark is loaded, as in C.
- NeXus plugin: a file that cannot be finished at its close, as on a full disk, shows in `WriteStatus` and `WriteMessage`; the status was 0 over a file nothing can open.
- netCDF plugin: after a frame that could not be written, the image, the times and the attributes of every later frame stand at the same record; the times ran ahead of the images for the rest of the file.
- areaDetector: the detectors of ophyd-async that have an HDF5 writer connect; they refused the whole device over the two zstd choices its `Compression` menu had beside C's, since 0.37.0.
- HDF5 plugin: attribute values that a flush of a SWMR file could not write go out with the next flush or the close; they were lost.
- HDF5 plugin: a long capture no longer grows by some 600 bytes a frame; attribute values and performance rows go to the file as they come. The performance rows of a SWMR file wait for its close, as in C.
- HDF5 plugin: a SWMR capture that runs past the extra dimensions refuses the frame, as a standard file does; it went round and wrote over the first frames.
- HDF5 plugin, on rust-hdf5 0.8.9: more of the files that meet a full disk can be opened afterwards, with the frames written before; some still cannot.
- A width or precision above 65535 in `FileTemplate`, a stream protocol, a seq program's printf or the scaler's PV template no longer ends the IOC; one above 2147483647 is an error, as in C.

### New

- PVA TLS for servers, clients, tools and gateways from pvxs's environment variables, and `PvaServerConfig::with_tls_env` for programs.
- PVA gateway: p4p's PUT, RPC and UNCACHED rules and host names in a HAG. For programs: `access_security::parse_p4p_acf`, and `AccessChecked::allows_put`, `allows_rpc` and `allows_uncached`.
- dual-gateway-rs: TOML keys `mask`, `archive` and `workers`, which were options of the command line only.
- PVA gateway: `AuditSink::audits`, with which a sink asks for GET, MONITOR and RPC as well as PUT.
- PVA client: `PvaClient::pvinfo_timeout`, `pvput_args_bytes`, `pvrpc_open` (whose `CommandError` tells whether the call was sent), `pvrpc_with_request_value` and `with_anonymous_identity`; `PutOp::send_fields_onto_present`; `with_asserted_identity` shares its parent's search engine.
- PVA server: `PvaServerConfig::tcp_listeners`, `ChannelSource::notify_channel_operation` and `ChannelControl::close_when_answered`.
- PVA server: `MonitorRing::whole`, for a subscriber that reads more of an update than the leaves it marks, and `MonitorOutbox::release`, with which a source that shares its value between posts leaves the newest queued one only what it marks.
- PVA server: `SearchContext::ask_again`, with which a source of your own that has to look for a name first has the search answered once it has found it.
- CA server: `CaServer::run_without_signals`, for a program that answers SIGTERM and SIGINT itself.
- CA: `CaClient::shutdown_bound`, `GatewayServer::shutdown_bound` and `DnsUpdater::shutdown`.
- CA: `CaClientContext::client_installed`, which waits until the program's CA client is installed.
- CA: `CaClientContext::on_default_service`, which starts work once the IOC's database is built, and ends it when the `DefaultServiceTask` it returns is dropped.
- seq: `PvEvent::status` of a get or put says how it ended: `Ok`, `Disconn` or `Error`.
- snc-rs: `snc::build::Build` gives a module's own macros and include directories (`USR_CPPFLAGS`, `USR_INCLUDES`) to `compile_dir` and `compile`.
- seq: `Null`, C's `NULL`, which a companion's function can take; `c::InitList` and what belongs to it, for generated code.
- Database: `PvDatabase::reopen_simple_pv` and `set_whole_name_resolver`.
- Database: `ProcessVariable::typed_by_ca` makes a PV of the CA type of its first value: one made of an `Int64`, DOUBLE to CA clients, keeps a 4.7. PVA does not serve such a PV.
- Database: `AsyncDbHandle::db_get_addr` and its `DbGetAddr`, which reads the value of one name again and again, without its metadata.
- Device support: `DeviceSupport::land_callback` with `AsyncDbHandle::owe_landing`, with which a driver's callback leaves its value without the record's lock, and `DeviceSupport::pact_released`.
- Device support: `DeviceSupport::put_off_readback_callback`, called when a breakpoint puts off the pass of a driver's callback. By default the pass counts as given up.
- Database: `SubroutineContext::pend`, with which a subroutine leaves its record active until its work is done, as C's `pact = TRUE` does, and `AsyncDbHandle::iocsh_cmd`.
- Database: `SubroutineContext::scan_once`, with which a subroutine asks for a run of any record, and `PvDatabase::scan_once_behind_no_chain`, for a request that no processing chain has caused.
- Device support: `AsyncDbHandle::db_get_value`, C's `dbGet` without options. It takes the value alone, so it may read a field whose link leads back to the calling record.
- asyn: `OctetInterpose::get_option`, `set_option` and `interfaces`.
- asyn: `SyncIOHandle::queue_lock_port`, with which a driver keeps a port over several calls.
- asyn: `PortDriverBase::leave_port`, with which a driver does the slow work of a write beside its port, `hold_answer`, with which the write is answered when work it left to another thread is done, and `PortHandle::serve`, which marks a thread that works for a port.
- modbus: `OctetTransport::hold` and `read_on`, with which a transport of your own keeps its link over an exchange and skips another slave's reply.
- stream: for a bus of your own, `StreamBusInterface::read_more_request`, which asks for the rest of a message that has begun, `Client::input_ends` and `Client::async_disconnect_callback`; `DriverCallback::holding` counts the input a callback keeps. Without `StreamBusInterface::input_terminator` on it, a piece of several lines is still matched only as a whole; `found_at_once` says that a read found its input waiting, and `Client::keeps_old_input` that what is read away before an output is still wanted.
- stream: for a converter of your own that reads over the ends of lines, `StreamFormatConverter::wants`, which says that it needs more input to match; without it such a value is not found in a piece that holds more than it.
- PVA server: `server::Openings` and `PvDatabase::find_opening`, with which a source of your own ends a channel with the name it was opened by.
- ad-core: `NDAttribute::typed_value`, `color::moved_dims`, which takes the dimensions of a frame along to another colour mode, and the module `memory`, whose allocations return an error.
- ad-core: `NDPluginProcess::off_port_writes` and `int32_off_port`, with which a plugin does the slow work of a write beside its port, and `plugin::port_state::PortState`, for a state that a plugin's frames and writes share: a frame's values never replace those of a later write.
- iocsh: `pvxsi`.
- asyn: `PortHandle::check_enabled`, and `submit_blocking_or_refuse`, which returns an error where `submit_blocking` waits for a disabled address to be enabled.
- asyn: `PortDriver::calls_back_octets` and `PortCalls::calls_back_octets`: whether what a read gives also comes by the octet callback. A driver of your own that calls back octets by itself, without `octet_interrupt_process`, must say so by returning true from `PortDriver::calls_back_octets`; else a stream record on I/O Intr may take a line twice after a reconnect.
- Database: `IocApplication::hand_to_runner_at_init`, which makes what the protocol runner gets when `iocInit` starts, and not before the script.
- Database: `DeviceSupport::link_event_types`, with which a device support of your own names the types in which it wants the events of the links it listens to.
- Database: `Snapshot::place`, which tells of two values of one record or PV the newer.
- `epics_base_rs::server::rec_dyn_link::silence_limit` is public: how long a silent circuit can go unnoticed.
- `epics_base_rs::server::rec_dyn_link::RecDynLink::is_valued` is public: whether the present connection has brought the record a value.
- Database: `ClientChannel::subscribe_access`, which tells a link of each change of its channel's rights. Write it for a CA client of your own whose rights can change: by default nobody is told.
- `epics_base_rs::server::rec_dyn_link::RecDynLink::is_found`: whether the link is connected and its record was told so, whatever its rights.
- scaler: the iocsh command `drvScalerSoftConfigure`, for startup scripts of C's scaler module. A program registers it from `SoftScalerPorts::configure_command`, as the README of scaler-rs shows.
- libcom: `iface_indexes`, `runtime::env::unset`, `Getopt::options` and `install_console_subscriber_from`.
- libcom: `runtime::fs::close`, which gives the error of a file's close.
- libcom: `runtime::readiness::WriteHalf::try_write_vectored`, which is `try_write` for several buffers in one write.
- libcom: `runtime::signal::signal`, tokio's Unix signal listener that also tells of a signal that comes while it is set up. `Seen` tells a program that hears of signals in two ways which of them it has been told.
- libcom: `runtime::socket::DatagramReader`, which reads a datagram socket with a bound on each wait and loses nothing on Windows when a wait ends.
- libcom: `runtime::background::QueueTurns` and `Turn`, which serve a queue without keeping its priority's worker from other callbacks.
- libcom: `runtime::task::SelfSuspension`, which is `suspend_self` in two steps: a resume between them counts.
- libcom: `runtime::task::on_callback_thread` and `OffloadPool::with_stack`. asyn: `RequestCell::unqueue` and `PortHandle::own_input_eos`, the terminator a port has when nobody holds it.
- libcom: `runtime::task::WORKER_BAND`, the priority of `ioc_runtime_builder`'s threads, and `HELPER_BAND`, that of a thread whose answer a client is kept waiting for: one above on Linux's tokio backend, `Low` elsewhere.

### Performance

- PVA: a structure or structure array whose members are in their type's order is written in one walk, a third less work for a structure array; a put or get that needs no wait takes about 1,170 instructions less.
- PVA server: an event takes about 1.5 % fewer instructions for each of its monitors, with 40 monitors on a value.
- stream: the time to read an array of floats no longer grows with the square of its length: 100,000 values in one reply took 15 s.
- CA server: UDP searches are read on a thread of their own, so a search storm takes no time from open circuits.
- PVA: a live monitor takes 5.6 KB in a client, where it took 7.1 KB, and 26.6 KB in the gateway, where it took 28.9 KB.
- pvalink: a put or forward through a PVA link to another IOC takes 1 to 8 % fewer instructions than before, and fewer than 2 writes to the network where it took 4 (about 3 on the thread backend). Of puts through 200 links without a pause each takes from 8 % less to 9 % more CPU time, as more threads keep a record's puts and forwards in order.
- QSRV: a put takes about 4 % fewer instructions than before, a group get 2 to 6 % fewer, and a group put that writes one member as many; one that writes them all takes 3 to 4 % more for 4 members and about 6 % more for 20, mostly to match each value sent to its member. Under an access file a group put that writes one member takes 6 to 11 % fewer.
- CA gateway: a search takes about 7 % fewer instructions than before and a connect about 13 % more, for the limits against floods.
- CA gateway: `--workers` stays at 2 by default and is best left at 4 or fewer: above that, keeping the order of the PVs costs throughput. Ten clients of 10,000 PVs got 3.4 million updates a second with 4 workers and 1.9 to 2.0 million with 8.
- scaler on a soft port: a put to an input takes 38 % fewer instructions, and a pass of a counting record about 800 more for each input it reads.
- sscan: a readback or detector value from a record of the same IOC is read with about 4,300 instructions fewer, and stream's format of another record's field with about 2,400 fewer.
- asyn: a put to a port or a set of its parameters takes 1.4 to 2.9 % more instructions, and an areaDetector frame about 2 % more. A put to `ProcessPlugin` without `BlockingCallbacks` takes 13 % more, as it waits for its frame.
- swait and sscan: a value that a link brings from another IOC over CA takes about 480 instructions more, 6 % with the record's pass, and one from a record of the same IOC 3 % more, to tell it apart from a value of an earlier connection.
- std: a sample that a driver hands to a fast epid with `blocking_send` takes about 20 % fewer instructions.
- motor: a value that a soft motor's link brings from another IOC over CA takes about 20 % fewer instructions, and one of any other record's CA link up to 5 % more.
- Sequencer programs: in a burst of 100 puts each takes 2 to 3 % more instructions in the program's put queue; a single put is level.

### Records

- An IOC adding a record while it runs no longer hangs.
- A record disabled while its delay (`ODLY`, `SDLY`, sseq's `DLYn`) or its asynchronous read runs sends its outputs and can be processed again; it stayed active until a restart.
- A swait with an output whose `FLNK` names itself processes once; it ran without end.
- swait: an "I/O Intr" record no longer writes its output for the first values its inputs get at the start of the IOC, as in C; it wrote a value made of the database file's, before autosave had restored them. With `OOPT` "On Change" the first write then comes when `VAL` changes.
- swait and sscan: a database may have any number of input and output links. At the start of the IOC only the first 256 input links and the first 256 output links of all swait and sscan records together were connected, as in C; the others stayed unconnected until somebody set the link again, with at most a log line that names no record. 0.38.2 has the fault.
- swait: an I/O Intr record takes its input's value again after the input's CA server restarts, as in C. It could stay at the old value with SEVR INVALID until the input changed next, for good on a PV that never changes. 0.38.2 has the fault.
- swait: after the IOC of an input or of DOL has restarted, the record no longer computes with the value from before the restart. A pass between the reconnect and the first new value put a sum with the old value to OUT, without an alarm, and went on doing so for as long as the restarted IOC denied READ. 0.38.2 has the fault. Such a pass now does what it does in the outage: READ alarm, INVALID, VAL stays, and OUT gets what the last good pass had. The same holds for an input that has connected but never had a value; C's swait computes with 0 there, and after every reconnect too. A record with SCAN "I/O Intr" passes again with the first value of the input it was missing, also with that input's INxP at 0; C's stays in alarm until another input changes.
- swait: a record that loses the right to read an input no longer computes with the value from before, as 0.38.2 and C do: the pass has a READ alarm, INVALID, and VAL stays, as when the input's IOC is away. It computes again with the first value that comes with the right.
- swait and sscan: a record that runs behind the completion of a put reads every value that the other IOC sent before it, as in C. A wait record's input or a scan's `P1CV` could still be an older one when it arrived just before the completion and its record had a lower `PRIO` than the one whose put completed, and rarely also with the same `PRIO`.
- swait and sscan: their links are connected once the IOC runs, as in C, no longer during `iocInit` or a pause. `iocInit` and `iocRun` return with the links to records of the same IOC connected, after 1 s at the latest.
- swait and sscan: a link to a PV of another IOC connects also when the program installs its CA client after it built the database; it stayed dead until a restart.
- transform, dfanout, aSub, seq, scaler and scanparm take each output link and its value when that output is put, so an output changed by the one before it goes where C sends it.
- scalcout, acalcout, busy and fanout set TIME after their outputs, and swait's output delay no longer clears its alarm; the inputs of a cycle are read once, before its delay, so what is sent after `ODLY` is of the values before it.
- calcout: `ODLY` with "Async Soft Channel" writes OUT; scalcout and acalcout finish `WAIT`. epid waits until a `TRIG` on another IOC, over CA or PVA, has completed; it computed on the value read before.
- Put-callbacks that wait behind another one on a throttle are applied and answered when its `DLY` ends; the third and all later ones never were. A put-callback over a loop of `OUT PP` or `FLNK` links is answered when the work is done, not before.
- A put-callback queued behind a record that is then disabled is completed; `PUTF`, `RPRO` and `LCNT` are as in C.
- epid reads STPL, INP and OUTL as doubles; a link to a text reads its number.
- epid: a number in INP no longer replaces the setpoint at `iocInit`.
- epid: while INP cannot be read or gives NaN, `I`, `OVAL` and the output stay as they are, and the first good pass gives `I` one interval. In C it adds the whole gap, and the output steps. A NaN raises CALC/INVALID; it stayed in the loop for good, without an alarm.
- epid: the first pass has no interval, so its `D` is 0 and `MDT` does not skip it. It took the time since the database was loaded, and the output jumped.
- "Fast Epid" keeps `I` when feedback goes on and the output cannot be read; the proportional part went out twice.
- scaler on a soft port: each scaler read reads the inputs themselves, as in C. A change inside an input's `MDEL` was not counted, and a count could miss its preset for good. The zeros of an arm are written in its own cycle, so a count written right after it is kept.
- scaler: a count that ends while the record is disabled ends; it stayed counting. A `RATE` or `RAT1` of 0.1 shows the counts every 10 s, as in C.
- waveform, aai, aao and subArray of `FTVL` ENUM, and aSub's ENUM arrays, refuse every text, as C does: a word was stored as 0, and digits, which were taken, are refused too, so a stringout that writes "2" to one gets a LINK alarm. `caput` and `dbpf` send numbers and still work.
- An array of texts with a NaN or infinity, put to a ULONG field, stores the others and leaves that element as it was (0 where a link sends the array to another IOC); it stored none and reported success.
- mbboDirect sends VAL as an unsigned number, and busy sends `IVOV` under INVALID.
- printf: a large width or precision in `FMT` no longer blocks the IOC, takes gigabytes or, as `%.70000f`, ends the record's processing; `%#08x` of 15 is `0x00000f`, not `000000xf`.
- calc expressions: a large width or precision in `PRINTF` no longer hangs or ends the IOC. `NINT` and `INT` of a text such as `v=12.7` give 13, as in C. `READ` and `$R` take the bytes a text is short of as 0, so `05 00` from a device is 5; it gave INVALID.
- `CALC`, `OCAL`, `CLCx` and `CMTx` keep bytes that are not UTF-8, such as a Latin-1 `°`.
- scalcout, acalcout, transform, sseq and throttle show whether a PVA or calc link is connected; a PVA link showed `Ext PV NC` for good, so acalcout never read one in `INAA`..`INLL`, nor throttle one in `SINP`; a state link shows as `Local PV`.
- sseq: a step whose CA or JSON link was up and is lost is tried: under `Wait` it ends the sequence, else, as for a lost `DOL`, it raises LINK/INVALID and the sequence goes on. It was left out in silence. A link that never connected is still left out.
- sseq: an ABORT also drops a processing that waits, so the sequence does not start again. The put of a `Wait` step can no longer be overtaken by a later step's with more than one callback thread.
- acalcout: a PVA or calc array link that is down raises LINK/INVALID. A CA link to a PV whose name begins with `{` stays a CA link while it is down, so the calculation goes on with the array it had. `AA`..`LL` take an array of unsigned bytes from a program.
- aSub: `A`..`U` and `VALA`..`VALU` give every reader (CA, PVA, links, the subroutine) their first `NEx` and `NEVx` elements: an emptied input reads as empty, and a `VALx` of one element stays an array. An empty array put to a channel of one element empties it; it kept the old value.
- compress with N to 1 Median, and the median of the areaDetector bad pixel plugin, take NaN values; one stopped the record or the plugin.
- waveform, aai and aao of `FTVL` UCHAR post under `MPST` and `APST` On Change and set `HASH`.
- The timestamp record shows the time its cycle was stamped with, from an event, `TSEL` or the device, and Soft Timestamp, the time-of-day devices of std and a stream's own `%(TIME)` follow `TSEL`; they took the current time. A time after 2106 from another IOC no longer ends the record's processing.
- table and motor post every field a put derives, the speeds included; table derives nothing while it is active.
- Only the enum field of a record has state strings.
- Record types of your own that name their `CycleHooks` and wait with `ReprocessAfter` read their inputs once, before the wait: add `CycleHooks::DEVICE_INPUTS` to read them again after it, as 0.38.2 did. A type without `cycle_hooks` reads them as before.
- `arr` filters take the length of the channel, and a JSON filter keeps a bare key at the end of its text.
- iocsh: `dbtpn`, `dbtgf`, `gft` and `pft` open names with filters and `$` as `dbChannelCreate` does; `dbpf` keeps the last character of a text that fills the array.

## v0.38.2 — 2026-12-17

Patch release with one fix; the pinned toolchain stays at 1.99.1 and no
public API changes. Since v0.35.0 the CA server, the CA gateway's client
side included, closed any circuit that moved no byte for 600 s. A C client
watching a PV that never changes sends nothing while the server's beacons
reach it, so it was disconnected and reconnected every ten minutes.

### Fixed

- CA server: `EPICS_CAS_INACTIVITY_TMO` is off unless set, as C rsrv has no such cap. An unset value closed a circuit after 600 s with no byte either way, which cut healthy libca clients on static PVs, because `tcpRecvWatchdog` restarts on every normal beacon and sends no echo. A positive value still turns the cap on, raised to 30 s.

## v0.38.1 — 2026-12-14

Patch release; the pinned toolchain stays at 1.99.1. It adds caputlog-rs,
a port of caPutLog and caPutJsonLog R4.2, and brings the areaDetector
plugins in line with ADCore after a file-by-file review against the C
sources, the HDF5 and NeXus writers included. The CA gateway counts
searches as C does, and rust-hdf5 moves to 0.8.5. The public API changes
below are measured against v0.38.0 from the rustdoc of every changed
crate; none is used by epics-rs-iocs, repics, bsrs, rsplot, archiver-rs or
ophyd-epicsrs. A 10,000-PV connect storm and an IOC restart under 100 and
10,000 held monitors, the cases a site reported against v0.37.0, pass on
both gateways at 1, 2, 4 and 12 workers.

### Breaking

- Database: `PvDatabase::add_simple_pv` and `remove_this_simple_pv` are synchronous, where they were `async`.
- Database: `SearchResolver` and `ExistenceGate` take a third argument, the `Lookup` they answer (a search or a create).
- Access security: `TrapWriteFields`, `TrapWriteMessage` and `TrapWriteMeta` gain a pub `channel` field, the `TrapWriteChannel` a listener reads the field through, as C caPutLog reads `serverSpecific`; their `pv_name` is the name the client opened, `$` and filter suffix included, as `dbChannelName` gives it. The three are no longer `UnwindSafe` or `RefUnwindSafe`.
- libcom: `runtime::socket::tcp_connect_nonblocking` returns `TcpConnectError` in place of `ConnectError`.
- QSRV: `MemberChannel::put_field` is removed.
- CA gateway: `Open` (`ca_gateway::Open`, `cache::Open`) gains a pub `log_property` field, the DBE_LOG|DBE_PROPERTY monitors open on the PV.
- optics: `seq_runner::seq_start` returns `Result<Option<SeqThreadId>, String>`, the sequencer thread it started, where it returned `Result<(), String>`.
- ad-core: `color::mono_to_rgb1` and `rgb1_to_mono` are replaced by `mono_to_rgb` and `rgb_to_mono`, which take the RGB layout (`NDColorMode`). `NDPluginFileBase` loses `ensure_directory` and its pub `create_dir` field, and `FileParamIndices` its `create_dir`; `NDPluginFileBase::set_writes_incrementally` is replaced by `set_writer`, which takes the writer. `ADError::Reported` gains a `cause` field and `FlushStep::Frame` gains `auto_increment` and `file_name`.
- ad-plugins: `fft::FFTDirection` and `FFTConfig::direction` are removed, as C's NDPluginFFT never reads FFTDirection. `color_convert::bayer_to_rgb1` is replaced by `convert_bayer`, which takes the pattern and the target mode, and `roi::extract_roi_2d` and `extract_roi_3d` by `extract_roi_with`, which takes a `RoiGeometry`. `stats::compute_stats` takes the `NDArray` and the background width. `OverlayShape::Text`'s `text` and `timestamp_format` are `Vec<u8>`. `CircularBuffer::new`, `CircularBuffProcessor::new` and `CircularBuffer::set_preset_trigger_count` take the post count as `i32`, a negative preset stopping after one sequence as in C. `ProcessState::auto_offset_scale` takes the output type and returns what it armed. `TransformType::from_u8` is replaced by `from_i32`.

### New

- caputlog-rs: caPutLog (`caPutLogInit`, `caPutLogReconf`, `caPutLogShow`, `caPutLogSetTimeFmt`, `caPutLogSetBurstTimeout`, the `caPutLogDebug` variable and the `EPICS_AS_PUT_LOG_PV` record) and caPutJsonLog (`caPutJsonLogInit`, `caPutJsonLogReconf`, `caPutJsonLogShow`, `caPutJsonLogAddMetadata`, `caPutJsonLogSetBurstTimeout`, `caPutLogJsonMsgQueueSize` and `EPICS_AS_PUT_JSON_LOG_PV`), taking their puts from the trap-write hooks of the CA server, QSRV and the native PVA source and sending them to every address in `EPICS_CA_PUT_LOG_ADDR` and `EPICS_CA_JSON_PUT_LOG_ADDR`; `epics-rs` re-exports it as `caputlog` under the `caputlog` feature.
- Database: `PvDatabase::search`, one lookup (`NameSearch`) a CA responder keeps while it pends; `start_put_field_from_client` and `start_notify_unwritten_from_client`, which return a `ClientPutStarted`; `ProcessVariable::db_field_type` and `element_count`; `Snapshot::dbr_string_head`; and the provided `Record::get_array_info`, a record type's `get_array_info`.
- libcom: `log_client::LogClient` is public, with `create`, `send`, `flush` and `show`, as C's `logClientCreate` makes any number of clients; `runtime::socket::set_linger`.
- seq: `seq_idle_state`, the state a state set waits in while no `when` is true and no delay is armed.
- asyn: `CallbacksGate::keep_spares`.
- ad-core: `NDPluginProcess::on_tick` and `tick_period`, a plugin's own posting thread, as AttrPlot's; `NDPluginProcess::report`; `NDAttributeList::append`; `NDArrayPool::convert_f64`; `count_dropped_array`; `color::rgb_dims` and `rgb_strides`; `file_base::held_files`, the files a writer holds open, which NDFileNexus and NDFileHDF5 refuse to open twice, as libhdf5's shared-file list does.

### Fixed

- CA gateway: every search counts once in `exist_count`, before admission, as C's `pvExistTest` counts denied, missed and gate-refused ones; only admitted searches counted. A beacon anomaly is raised on a reconnect and on every access reload, as C raises one, and not on a lazy connect. A shadow PV is registered and recorded in one step, so an abort between them no longer leaves a name blocked. A DBE_LOG|DBE_PROPERTY monitor counts in `log_in_step`, so a log subscription's first event it lacked is no longer dropped as held.
- Database: a `dbPut` of a char value to a plain long-string VAL stores the first char's decimal, as C's `cvt_dbaddr` makes that address a one-element DBF_STRING; it stored the whole text. QSRV puts a group's long-string member through the channel pvxs binds.
- Database: `LinkPutQueue` reserves its coalesced-put room when a link stages, so the first overwrite on a link no longer allocates on the scan thread.
- libcom: a log client tears down at exit as `logClientDestroy` does, with no final flush, and reports a lost connection before it clears it, so a process that exits after `ioc_log_flush` keeps the line. Its socket errors are worded as C's `strerror`, a failed connect is reported once per errno, and the connection takes `logClientConnect`'s socket options.
- libcom: `epics_time_to_strftime` formats with the platform `strftime`, as C does, so `%Z` prints the zone name.
- asyn: a `CallbacksGate` keeps a caller's peak of spare updates ready, so a peak first reached after warm-up no longer allocates.
- ad-core: a write to EnableCallbacks, BlockingCallbacks or MinCallbackTime takes effect before it returns, as NDPluginDriver applies it, so a frame sent right after enabling is no longer dropped as disabled. File plugins name, open, rename and close Single, Capture and Stream files as NDPluginFile does, `FilePluginClose` and `FilePluginFileNumber` included; StdArrays, scatter, throttling, SortBuffer and DroppedArrays follow ADCore.
- ad-plugins: the HDF5 writer decides an open before the file exists, so a refused open leaves no file, reads its file-shaping settings once per open and refuses them while a file is held, and flushes SWMRFlushNow off the port lock. The NeXus writer writes NDFileNexus's layout. ColorConvert, BadPixel, Process, ROI, ROIStat, Stats, Overlay, Attribute, AttrPlot, PosPlugin, FFT, CircularBuff, TimeSeries, Transform, Codec, PVA and the JPEG, TIFF, netCDF and Magick writers match ADCore, each fix tested against the C behaviour; C bugs are not copied, and each departure names the C line.
- optics: kohzuCtl, kohzuCtl_soft, hrCtl and ml_monoCtl no longer signal Done or take an operator ack before `waitForCmndEnter`'s delayed `efClear`, which discarded a move put right after Done; upstream kohzuCtl.st has the same window.

### Other

- ad-plugins builds against rust-hdf5 0.8.5.
- Tests no longer rely on a freed port staying free.

## v0.38.0 — 2026-12-12

Minor release; the pinned toolchain stays at 1.99.1. It fixes what a
site's side-by-side test of v0.37.0 against the C ca-gateway and p4p
turned up: PVA gateway monitors resume after an IOC restart, CA connects
no longer stall after lost searches, the CA gateway gains `-archive`,
pva-gateway-rs loads p4p config files and pvlists and serves p4p's
`statusprefix`, `statsdb` and `getholdoff`, and a large pvlist no longer
slows a connect storm. The gateways default to two workers at IOC thread
priority. The PVA client and server spend fewer instructions per GET,
PUT and monitor update than pvxs 1.5.4, and a QSRV group GET or PUT costs
the server about half what it did, level with pvxs. On the thread backend
the CA and PVA clients dial without blocking on the readiness poller, as
libca and pvxs dial, and the CA client delivers each channel's callbacks
in wire order.

### Breaking

- CA gateway: `PvCache::cleanup` and `UpstreamManager::sweep_orphaned` are replaced by `UpstreamManager::cleanup`, and `PvCache::remove` is crate-private.
- CA gateway: `GatewayConfig` and `upstream::UpstreamManagerConfig` gain a pub `archive` field; build `GatewayConfig` with `..GatewayConfig::default()`.
- CA gateway: `GwPvEntry` loses its `state`, `subscribers`, `monitor_interest` and `prop_interest` fields and `set_state`, `add_subscriber`, `remove_subscriber`, `add_monitor_interest`, `remove_monitor_interest`, `monitor_interest_count`, `add_property_interest`, `remove_property_interest` and `property_interest_count`: it holds the upstream's `UpstreamState` (`upstream`, `set_upstream`) and a pub `attachments: Arc<Attachments>` the server's attach hook counts into (`Attachments::open` gives an `Open`), and `state()` derives the `PvState`, `Active` while a downstream channel is open, as C's vc is. `GwPvEntry::update` returns whether the alarm status or severity changed, as C `setEventData` does, and `set_event_data` and `clear_event_data` are added. `UpstreamManager::ensure_monitor`, `release_monitor`, `ensure_prop_monitor` and `release_prop_monitor` are removed.
- CA gateway: `UpstreamManager::ensure_subscribed`, `unsubscribe` and `update_acl` are no longer pub; `UpstreamManager::subscribe` is the way in from outside, and subscribes a name only as the served pvlist admits it, so no subscription takes a group, level or alias target the served list does not give it.
- CA gateway: a pvlist rule's access-security group is kept as bytes: `PvListMatch::asg`, the `asg` of `PvListEntry::Allow` and `PvListEntry::Alias`, `PvReportEntry::asg` and the group `UpstreamManager::asg_for` returns are `Option<Vec<u8>>`, where they were `Option<String>`, and `AccessConfig::can_read`, `can_write` and `can_write_trap` take the group as `impl AsRef<[u8]>`, so a group that is not UTF-8 keeps its bytes, as C ca-gateway keeps them.
- PVA gateway (`pva-gateway` feature): `GwError` is `#[non_exhaustive]` and gains `UpstreamSetup(OpError)`, the error a downstream monitor's INIT is refused with when its upstream monitor ended before its INIT was accepted.
- PVA gateway (`pva-gateway` feature): `ChannelCache::subscribe` and `subscribe_raw` replace `UpstreamEntry::subscribe` and `subscribe_raw`. They are async, take the PV name, pvRequest, connect timeout and the monitor's queue size (`subscribe` also the function mapping a `MonitorUpdate` to its item), and return a `channel_cache::Subscribed`, the cached seed and the monitor's own `MonitorRing`, into which the upstream's fan-out posts each update and end; `channel_cache::FanoutRx`, `Delivery` and `BROADCAST_CAPACITY` and `source::RawEvent` are removed, the raw path carrying `RawMonitorEvent`.
- PVA gateway (`pva-gateway` feature): `GatewayChannelSource`'s `searchable_from` gives the answer its `claims` gives and holds, pokes and matches nothing, where it opened and held the upstream channel as a SEARCH did, and `ChannelCache::answer_search` is removed. Only `claims` holds a searched name's upstream, so a source wrapping `GatewayChannelSource` must forward `claims`, as `Acl`, `Audited`, `ReadOnly` and `GetHoldoff` do, for a SEARCH through it to open the upstream.
- bridge: `pvlist::parse_pvlist` and `parse_pvlist_file` take a `PvListSyntax`, the dialect the file is read in (`PvListSyntax::CA_GATEWAY` or `PvListSyntax::P4P`); `PvList`'s fields are private, read through `order()` and `entries()`; `PvList::resolve_hosts` returns `BridgeResult<()>`, an error where p4p refuses the file, as for a `DENY FROM` host that does not resolve; the `asl` of `PvListMatch` and of `PvListEntry::Allow` and `Alias` is an `i32` resolved at parse, and `PvListMatch::effective_asl` is removed; `PvListEntry::Alias` holds `target: AliasTarget` (`AliasTarget::template` gives its text) in place of `target_template`.
- PVA server: a SEARCH asks `ChannelSource::claims` once and does not wait, where it awaited `searchable_from`; the default `claims` takes what `searchable_from` (by default `searchable`, then `has_pv`) answers on its first poll. A source whose answer needs async work is never found by SEARCH unless it overrides `claims` to answer from what it already knows and start that work through `SearchWork`.
- PVA server: `MonitorUpdate` and `RawMonitorEvent` gain a pub `rights_changed` field, the place in a monitor's stream at which its source's access rights changed (`MonitorUpdate::rights_change` and `RawMonitorEvent::rights_change` build one), and `source::SubscriptionSeed` gains a pub `rights` field, a `source::RightsChanges`: `Polled`, the server re-checking read access as it takes an update, as before, or `InStream`, the stream carrying those markers. `SquashTail` gains the provided `is_rights_change`.
- PVA server: `blocking::BlockingPvaServer::serve_udp_search` and `reactor::ReactorPvaServer::serve_udp_search` take a `&Reactor`, bound to the server's executor as its connection work is, on which what a SEARCH answer leaves behind runs; `driver::PvaServerDriver` gains the required `bound_reactor`, which binds it.
- PVA server: `ChannelSource::subscribe_seeded` and `subscribe_raw_seeded`, and their `ChannelSourceObj` forms, return `source::MonitorOpen<T>`, `Result<Option<SubscriptionSeed<T>>, OpError>`: the server opens the subscription before it answers the MONITOR INIT, as pvxs answers it from `onSubscribe` through `connect()` or `error()`, and `Err` refuses the op with that error and `Ok(None)` with pvxs's "Monitor Create implied error" (for `subscribe_raw_seeded`, `Ok(None)` opens `subscribe_seeded` instead). INIT OK went out before the open, so no source could refuse a monitor.
- PVA server: `ChannelContext::pv_request` and `ClientCredentials::pv_request` are `Option<Arc<PvField>>`, one request shared by a PUT's INIT and every EXEC, where each context took a deep copy.
- PVA server: `ChannelSource` gains `read_flat_checked` and `try_read_flat_checked`, with default bodies (`read_checked`'s answer as a tree, and that or `OpError::not_found`); `ChannelSourceObj` gains `read_flat_checked` with a default body and the required `try_read_flat_checked`, which a type implementing `ChannelSource` gets from the blanket impl.
- QSRV: `GroupPvDef` gains a pub `record_locks` field and a private one, so it is no longer built by a struct literal.
- PVA client: `MonitorConnEvent` is `#[non_exhaustive]` and no longer `Copy`; it gains `Initialized { introspection }`, sent when the server accepts a cycle's INIT, and `Connected` carries `circuit: CircuitId` beside `peer`.
- PVA client: the `client_native::udp` module (`UdpCollector`, `UdpManager`, `CollectedDatagram`) is removed; use `udp_collector::UdpManager`.
- PVA client: `PvaClient::ignore_server_guids` and `SearchEngine::ignore_server_guids` are synchronous, and `SearchCommand::IgnoreServerGuids` is removed.
- PVA client: `PutError` is `#[non_exhaustive]` and gains `FixValue`, a `PutSession::put` whose value does not convert into the op's type: nothing went out and the session stays open, as pvxs `copyIn` throws `NoConvert` (`data.cpp:442-463`).
- PVA client: `MarkedRead` (`client::MarkedRead`, `ops_v2::MarkedRead`) gains a pub `server_addr`, the server that answered, as pvxs `Result::peerName` (`clientget.cpp:568`).
- PVA client: `ConnectionPool::invalidate` takes the caller's `&Arc<ServerConn>` and evicts it only while the pool still holds that circuit; it took a `SocketAddr` and evicted whatever circuit the pool held there, so a channel still bound to an older circuit evicted the one another channel had rebound to, leaving two live circuits to one server and one unpooled.
- PVA client: `ServerConn::register_ioid_twoshot` and `register_ioid_stream` take no IOID; each claims a free one on its circuit and returns it with its receivers.
- PVA: `decode::flatten_type_cache_markers` returns an INIT's variant-holding descriptor with its IOID (`Option<(u32, FieldDesc)>`), for the caller to store only while the op is registered, as pvxs stores nothing for an IOID with no op (`clientget.cpp:445-456`); it stored every such descriptor itself, so one arriving after its op timed out stayed until the circuit closed.
- CA client: `CaChannel::send_backlog` and `send_backlog_drained` are removed, as each awaiting request now waits out the backlog itself; `CaChannel::get_ordered`, `SyncGroup::get` and `SyncGroup::put` are async, the request sent when they resolve.
- CA client and PVA client (`bringup-probes` feature): `client::dial_pool_probe` and `client_native::server_conn::dial_pool_probe` are replaced by `dial_attempts`, the dial attempts since boot, as no dial pool is left to probe on unix.
- base: `ClientChannel` gains the required `subscribe_connection`, libca's connection handler, called in its place among the channel's subscription events, in place of `next_connection`; `Connection::Connected` carries a `Connect`, the native type, element count and access rights the connect found, and `dyn ClientChannel::connected` awaits it.
- base: `ClientChannel::issue_get` and `put` are async and wait out the channel's send backlog themselves, and `ClientChannel::send_backlog` is removed; `dyn ClientChannel::get` is an `async fn` in place of the `ClientGet` future, `OrderedSubscription::read` returns `Option<ClientFuture<()>>`, the read issued when it resolves, and `OrderedSubscription::new` takes `Option<OrderedReads>`.
- base: `WriteForward` returns a `ForwardSent` future, which may wait for the upstream's send backlog before the write is on its way, and `forward_at_once` makes one from a closure that sends at once; `ProcessVariable::make_ready` takes the `Reactor` that sends the writes the PV held while pending.
- Database: `ProcessVariable::respawn` takes the fresh PV (`fresh: Self`) in place of an initial value and registers it under the name of the PV it replaces, and `PvDatabase::add_simple_pv` returns the `Arc<ProcessVariable>` it registered.
- libcom: `net::search_udp::BeaconUdpSocket`, `SearchUdpSocketV6::bind_beacon` and `bind_beacon_on`, and `net::loopback_mcast::bind_loopback_mcast` are removed.
- libcom: `blocking_io::DialPool::dial`'s receiver yields `Result<TcpStream, socket::ConnectError>`, which tells this host's failure from the peer's, where it yielded `io::Result<TcpStream>`.
- seq: `PvVar::create`'s connection callback takes `Option<u32>`, the element count of the connect it reports and `None` for a disconnect, where it took a `bool`.

### Changed

- PVA gateway: a pvlist rule that names no ASL has level 0, as p4p's does, so it reaches ACF `RULE(0, ...)` grants, where it had ca-gateway's level 1; the CA gateway keeps 1.
- PVA gateway: a pvlist is read as p4p reads it, where it was read as ca-gateway's; the CA gateway keeps ca-gateway's. Patterns are CPython 3.12 `re`, so `$` also matches before a name's final newline, and ALIAS targets expand as p4p's `_sub_add` and `Match.expand`, with `\N` numbered as in the one pattern p4p joins every grant into. The file is read bottom up and a line whose pattern a grant below it already has is skipped unread, so a DENY above an ALLOW of the same pattern denies nothing; `#` starts a comment only as a line's first character and is part of a word elsewhere; lines and words split as Python's `str` splits them; a file of no bytes allows every name; `EVALUATION ORDER DENY, ALLOW` keeps ALLOW, DENY with p4p's warning; and a name its deciding ALIAS expands to nothing is refused, no lower rule tried. A file p4p refuses is refused: an ASL Python's `int` cannot read, `PATTERN` or `PV`, `EVALUATION ORDER` spelled other than in capitals, a `DENY FROM` host `gethostbyname` cannot resolve, a group name two joined patterns define, and a construct the regex crate cannot match as Python does, a `$` followed by a part that can read a newline (`a$b` and `(a$)+` load). An ALIAS target Python's template parser refuses (a bad escape, an octal escape past `\377`, a group name no grant defines) loads, and only the names that ALIAS wins are refused, as p4p raises only on those. A line spelling ca-gateway's `\(`, `\)`, `\|`, `\{`, `\}`, `\+` or `\?`, which Python matches as the characters themselves, loads with a warning. An empty name, or one holding a newline, is refused before the pvlist, with or without one.
- PVA gateway: a full channel cache gives a new name the slot of the hold that has waited longest without connecting, or of one whose open failed, if no monitor or downstream channel is open on it; idle channels are left to the cleaner, where each new name first swept the whole cache under its lock, dropping every hold not asked for since the cleaner's last pass.
- PVA gateway: a p4p pvlist holding a byte that is not UTF-8, even in a comment, is refused at load, as p4p's `open(.., 'r')` fails it before parsing, where the gateway loaded such a file.
- ca-gateway-rs, pva-gateway-rs and dual-gateway-rs run each gateway on two tokio workers unless a worker flag or `TOKIO_WORKER_THREADS` says otherwise, where they ran one: over 10,000 PVs one PVA worker let the p99 delay pass 10 ms from 40k events/s and one CA worker lost events above 160k, while two held 160-240k at 1.5x (PVA) and 1.2x (CA) the CPU per event, and four went no further.
- ca-gateway-rs, pva-gateway-rs and dual-gateway-rs build their runtimes with `ioc_runtime_builder`, so their threads run at CAServerLow as an IOC's do, as pvxs and p4p serve, and stay SCHED_OTHER without rtprio; the pvlist match threads run at the same band. At 2 workers, 1,000 PVs and 80k events/s the governor held SCHED_OTHER at 0.74 GHz and SCHED_FIFO at 2.6 GHz, and the CPU per event went from 22.1 to 14.0 µs and the p99 from 495 to 291 µs.
- PVA server: `PvDatabaseSource` answers a SEARCH from the database on the spot, as pvxs `onSearch` does, and leaves a name only the database's search resolver can make resolvable, or a cached simple PV its existence gate is still deciding, to `SearchWork` on the SEARCH's reactor, so a later SEARCH finds it; the gate's latest answer is kept per path. The SEARCH waited for the resolver and the gate.
- PVA client: an operation started as its client closes fails as every later one does, with `PvaError::Protocol("context closed")`, as pvxs throws "Context close()d", and a client thread or SEARCH socket the client cannot get fails it with `PvaError::ResourceExhausted`; both failed as `PvaError::Io`, which a caller takes for a lost connection.
- PVA client: a circuit hands its monitor updates and cycle ends on from one task per read, then its channel edges, where each update cost a fence ticket and a task wake, and while that task is idle a subscription's queue may pass its queueSize by one read, 16 KiB at most. At 120k updates/s on tokio an update takes 5.05 µs of CPU where it took 6.70 µs (median of 7).
- PVA: `pvxvct-rs` takes its log levels from `PVXS_LOG`, as pvxvct calls `logger_config_env()` (`tools/pvxvct.cpp:176`); it installed no logger.
- CA client: a beacon anomaly moves the ring's searches to the tail of rung 8 in the order the ring would send them, as libca's `beaconAnomalyNotify` moves the channels of its timers above `beaconAnomalyTimerIndex` to that timer (`udpiiu.cpp:1201-1209`), and leaves the searches on the earlier timers, new channels' included, in place, so those go first; it restarted every pending search on the first timer. A search an earlier anomaly moved that nothing has sent since stays where it is, so recurring anomalies cannot keep it from being sent.

### New

- CA gateway: archive mode, C's `-archive` (`GatewayConfig::archive`, `--archive` on ca-gateway-rs, `--ca-archive` on dual-gateway-rs): a downstream monitor selecting DBE_LOG is served from an upstream DBE_LOG monitor the gateway holds while one is open, so the IOC's archive deadband (ADEL) applies, and an upstream value event posts DBE_VALUE, with DBE_ALARM on an alarm change (gatePv.cc:1446). Every upstream log event is stored as the PV's value, posted and counted in the PV's report, as C `logEventCB` does (gatePv.cc:1467-1530), in the order the upstream's value and log updates arrived; a log subscription's first event is not posted when every DBE_LOG monitor already holds its value and time, and a monitor selecting DBE_PROPERTY as well is property-only and opens no log monitor (gateVc.cc:1219-1223).
- CA gateway: `GatewayServer::udp_port` and `tcp_port`, and `DownstreamServer`'s, the ports bound when `GatewayConfig::server_port` asks for port 0.
- PVA gateway (`pva-gateway` feature): p4p's `getholdoff` on a `MultiTenantPvaGateway` downstream (`MultiTenantPvaGatewayBuilder::downstream_get_holdoff`, `middleware::GetHoldoffLayer` over a `HeldUpstream`; pva-gateway-rs reads a server's `getholdoff`). A GET finding an upstream GET of its PV held off or in flight joins it and gets its value or error, as p4p's `onGetCached` does (`pvxs_gw.cpp:431-435`); one finding none issues one at once, or after the hold-off when the last was issued less than the hold-off ago, so at zero, p4p's default, only a GET made while one is in flight joins it. Aliases of one upstream PV share it, the upstream GET is made for no downstream peer and each GET it answers is admitted on its own, and a PUT's read-back is never held off.
- PVA gateway (`pva-gateway` feature): p4p's status PVs. A downstream given a `statusprefix` (`MultiTenantPvaGatewayBuilder::downstream_status_prefix`; pva-gateway-rs reads a server's `statusprefix`) serves p4p `GWStats`' PVs under it, the same set, over the whole gateway, on every such server, posted every 30 s (`MultiTenantPvaGatewayBuilder::status_period`) or on a PUT to `poke`; the byte rates are averaged only over that period, as p4p's come only from `update_stats(period)`. `asTest` and `asDebug` answer from that server's own pvlist and ACF, which a server proxying no upstream reads from its own `access` and `pvlist` keys, as its control PVs do. A PUT to `poke` needs WRITE under the server's ACF and a readOnly server refuses it, where p4p lets any peer poke; a status-only server whose ACF reads INP inputs with no `acf_client` warns that they stay disconnected, as they do in p4p (`gw.py:625-636`).
- PVA gateway (`pva-gateway` feature): p4p's `statsdb` (`MultiTenantPvaGatewayBuilder::statsdb`, under the `pva-gateway-statsdb` feature, which `pva-gateway-bin` enables; pva-gateway-rs reads the top-level `statsdb`) writes the status tables to an sqlite file with p4p `GWStats`' schema verbatim, every status period whether or not a server serves the status PVs. Each update replaces the six tables in one transaction, where p4p leaves them empty between its statements, and the file is reset only once every server listens, where p4p resets it first (`gw.py:527`), so a second gateway that fails to bind leaves the running one's tables.
- ca-gateway-rs and pva-gateway-rs take `--workers`, and dual-gateway-rs `--ca-workers` and `--pva-workers`, the worker count of a gateway's runtime, over `TOKIO_WORKER_THREADS`; a zero is refused and the count is logged. The count comes from `runtime_workers::gateway_workers`.
- PVA server: `ChannelSource::try_read_flat_checked`, a provided method that says why a read failed as an `OpError`, whose `OpError::wire_status` the GET reply sends, as pvxs answers a GET with its source's error; `CompositeSource` and the PVA gateway's layers forward it. `OpError::not_found` is the refusal of a read a source does not make.
- PVA server: `SearchWork`, which runs what a `ChannelSource::claims` answer leaves behind on the SEARCH's reactor, at most one job per key and `limit` at once (`SEARCH_WORK_LIMIT` by default), each dropped after `SEARCH_WORK_TIME_LIMIT` (30 s), and `SearchContext`, the requester and reactor a SEARCH hands `claims`.
- PVA server: `ChannelSource::read_flat_checked`, and its `ChannelSourceObj` form, the read a GET reply takes, whose default wraps `read_checked`'s tree in `source::FlatRead::Tree`; a source with flat storage answers `FlatRead::Flat` with a `pvdata::flat::FlatValue`, pvxs's `data.h` layout of one slot per node over a shared `FlatType`, which the reply frames without building a tree.
- QSRV: `BridgeProvider::load_info_groups` loads every `info(Q:group)` tag in one rebuild.
- PVA client: `ServerConn::id`, the `CircuitId` that `MonitorConnEvent::Connected` names.
- PVA client: `PvaOperation::interrupter` returns an `Interrupter`, which interrupts the operation's current or next `wait` from another task, since `wait` borrows the handle for its whole await.
- PVA client: `ops_v2::op_get_field_info` returns a `FieldInfo`, the GET_FIELD descriptor with the server that answered and, on a `pvas://` circuit, its verified X.509 identity, as pvxs `Result::peerName` (`clientintrospect.cpp:167`).
- PVA client: `channel::ConnectionByteReport` and `ChannelByteReport` name the rows `ConnectionPool::connection_byte_reports` returns.
- PVA: `udp_collector::UdpManager` (`instance`, `on_search`, `on_beacon`), pvxs's `UDPManager`: one socket per address family and port for the process, shared by its clients and servers, read on a thread of its own and handing each datagram to the listeners it was sent to; libcom: `net::CollectorUdpSocket`, `CollectedDatagram` and `COLLECTOR_WAKE`, the blocking socket it reads.
- PVA: `EventMarks::shared`, the one table per `PropertySupport` and value kind in the process, which every record subscription of that kind holds.
- CA client: `CaChannel::get_with_completion` and `put_as_dbr_with_completion`, the awaiting forms of `get_callback` and `put_as_dbr_callback`: each waits out the send backlog, then returns the future of the server's answer.
- CA client: `MonitorHandle::recv_arrival`, `recv` with the update's `Arrival`, which orders the updates of every subscription of a channel as they were read off the circuit, as libca runs their callbacks, so two subscriptions of one channel can be taken in the order their updates arrived.
- base: `AccessChecked::is_current`, whether a gate still decides by the policy a check was made under (its ACL version, ASG generation and ACF config), as the gate's own check cache judges an entry.
- base: `PvDatabase::lock_many` locks a `ManyLock`'s record sets from a plan kept per database and lock-set revision.
- base: `json5::parse` reads a relaxed-JSON text into a `json5::Value` as yajl lexes it, a `Number` keeping `NaN` and the infinities and an object every pair in document order; `json5::ParseError` says why a text was refused.
- base: `InProcessEvents::subscribe_network_connection`, which calls a network channel's connection handler where its subscriptions are called.
- Database: `pv::Attach`, `Attached` and `AttachHook`, installed with `ProcessVariable::set_attach_hook`; a CA server tells it of each channel and monitor it opens on a simple PV through `ProcessVariable::attachment` and closes it by dropping what that returned, as C pcas asks a PV for each channel (`casPV::createChannel`) and tells it of its first and last monitor. Also `ProcessVariable::from_snapshot`, `set_snapshot_as`, `post_snapshot` (a post that leaves the stored value, alarm and time as they are), and `PvDatabase::remove_this_simple_pv`, `search_resolver` and `existence_gate_for`.
- libcom: `net::SearchUdpSocket::try_recv` and `SearchUdpSocketV6::try_recv`, a datagram already queued or `WouldBlock`; `net::AsyncUdpV4::recv_queued_with_drops`; `runtime::readiness::WriteHalf::try_write`, a write that does not arm the poller.
- libcom: `readiness::Poller::connect`, a non-blocking connect on the poller as pvxs connects on its loop, and `ReadyStream::detach`, which hands the socket back once the poll thread has let it go; `readiness::PollerSlot`, a poller started again when it stops (`Poller::stopped`), and `restart::RestartPause`, the pause between such starts; `socket::ConnectError`, which tells a dial's local failure from the remote's, with `tcp_connect_nonblocking`, `tcp_connect_blocking` and `tcp_connect_tokio`.
- libcom (unix, not embedded): `env::nss_entry`, the one reentrant account lookup loop, with `grow_lookup_buffer`, `LOOKUP_BUF_MAX` and the `#[non_exhaustive]` `LookupBufError`.
- libcom: `task::background_timer_scheduled_count`, how many entries the background timer holds now.
- areaDetector: `NDPluginFileBase::set_writes_incrementally`, the answer of the writer a base writes through to `NDFileWriter::writes_incrementally`; a stream is refused until it is stated.
- CI: when a release is published, the `related-projects` workflow opens one issue naming the projects in `.github/related-projects.toml` whose epics-rs pin is below the release.

### Fixed

- CA gateway: a searched name is matched against the pvlist on a `caGwPvlist` thread, off the thread that reads search datagrams, where a long pvlist stalled that socket into drops and re-searches; with 5,040 rules on one worker a connect storm takes 14 s, where it took 39-600 s. A reload's walk over the cached names, the PV report and `GatewayServer::preload_pvs` match there too, where each held a runtime thread for its whole pass.
- CA gateway: a name whose upstream connect timed out keeps its upstream channel searching with its cache entry, as C keeps a dead PV's; the channel was dropped, so the next search for the name waited a new upstream connect, which libca took as the gateway's round trip and backed its searches off past 120 s.
- CA gateway: an upstream value event posts DBE_ALARM only when its status or severity changed, as C `eventCB` does (gatePv.cc:1453-1458); every value event posted it, so a client monitoring DBE_ALARM alone saw every update.
- CA gateway: in no-cache mode a PV's connect and each revival read the upstream value as DBR_TIME, as C's `eventType()` read does (gatePv.cc:976-979), so the shadow PV starts with the IOC's alarm and time; the plain read showed NO_ALARM, and the first monitor event then posted DBE_ALARM against no stored event data.
- CA gateway: a PV's `Active` state and, in no-cache mode, its upstream monitors follow the downstream channels and monitors the server opens and closes, counted through the PV's attach hook as C counts a vc's channels; they followed the connection-event broadcast, which can lose events.
- CA gateway: a searched name is answered once its upstream channel connects, as C's `life()` answers at connect; the answer waited for the connect's control get, and in no-cache mode its connect read, so a backed-up upstream held names unanswered.
- CA gateway: a pvlist reload also reaches names whose search or subscribe is under way, and a name the new list denies is not left served. A reload that points a name at another upstream PV ends its old subscription and retires its cache entry, and subscribes nothing, as C `newAs` does; the name's next search connects to the new target. An existence-gate lookup in flight across a reload waits out its prune, so it no longer hands out a PV the reload pruned. A search matched on the old list that subscribed after the reload's prune walk stayed served, a moved alias stayed on its old upstream PV, and a requester admitted on the new list could take the outcome of a connect begun on the old one.
- CA gateway: each name's create, connect miss and end move through one per-name slot (Creating, Live, Missed or Ending), so a create waits out an end or another upstream's create; split locks on the subscription map, the create claims and the shadow slot let a create in an end's gap reach the old PV, or join or be served by another upstream's.
- CA gateway: the cache cleanup and a reload's prune no longer race channel creates. The reaper judges each PV and retires it in one step under its entry's lock, and an entry leaves the cache only in the step that ends its subscription; the reaper could demote a PV a create had just connected or evict one under a channel opened during its pass, a reload could remove the entry of a name whose create still ran, leaving it served with none, and between an eviction and the subscription's end the existence gate took the missing entry for a stat PV and answered the name as existing, which it now does only under the stats prefix. The CA server refuses with CREATE_CH_FAIL a create whose PV is withdrawn as it attaches, as `claim_ciu_action` does, where the channel lived until the PV was destroyed.
- CA gateway: a PV revived soon after its IOC restarts arms its monitors at once, where each monitor's backoff outlived the life it belonged to, so the revived PV stayed pending, its reads waiting, until the old life's deadline of up to 30 s.
- CA gateway: in no-cache mode a property monitor opened again after the last one closed takes the metadata the upstream changed while none was open, and only the very first property event a PV sees is skipped as already seeded, as C sets `prop_get_state` in the constructor alone, where a reopened monitor's first event was skipped too.
- CA gateway: a revival whose shadow PV fails to register leaves its entry disconnected, where it was marked connected with no PV served, so reports counted it live and the reaper never started its disconnect timer.
- CA gateway: a PV's event count in the PV report (`PvReportEntry::events`) starts over at its first connect, at each revival and at each death, as C `life()` and `death()` zero `event_count` (gatePv.cc:467, 577), where it summed every life of the PV across upstream reconnects.
- CA gateway: in no-cache mode a client read stores what it read as the PV's value, as C `getTimeCB` stores each read with `setEventData` (gatePv.cc:1789-1794), so a put's logged `old=` and the next alarm comparison start from the last value read, where they started from the connect read.
- CA gateway: `UpstreamManager::shutdown` retires each name as an eviction does, withdrawing its shadow PV and cache entry, where it aborted the subscriptions and left their PVs registered, with write hooks to aborted channels, for a server still running over the database to serve.
- CA gateway: a preload name whose upstream does not connect within the connect timeout is logged and skipped, and `GatewayServer::preload_pvs` counts the names subscribed, where one such name made `GatewayServer::run` return before serving anything.
- CA gateway: a put is checked against DENY FROM with the name the client opened, as search and channel admission check it, where the write hook used the upstream name an alias maps to, so a deny on the upstream pattern refused puts through an alias the pvlist admits for that host.
- CA gateway: `<prefix>perHostConnections` counts a host until the last of its circuits closes, where closing one of two circuits from a host, a caget beside a camonitor, dropped the host while the other was still open.
- CA gateway: a `.pvlist` ALIAS target takes the byte after a backslash, `\0`-`\9` being the match and its groups, and a backslash ending the target ends it, as ca-gateway's `getRealName` does (gateAs.cc:127-167), so `PS\.\1` forwards `ps3` to `PS.3` and `A\\1` gives `A\1`, where the backslash was kept and `\\1` read as a backslash then group 1.
- CA gateway: a `.pvlist` DENY FROM host or ASG that is not UTF-8 no longer skips its line: a host `aToIPAddr` cannot resolve is dropped and a rule left with no host denies every host, as in C, and the ASG keeps its bytes, where `DENY FROM caf\xe9host` served the name to every host.
- CA gateway: a `.pvlist` pattern is read by glibc's `regcomp` syntax-0 rules, as C ca-gateway's default build reads it, checked against glibc on 700k patterns, where a leading `*`, a mid-pattern `^` or `$`, `\d`, `\n`, `[[:digit:]]` and `[a&&b]` meant other things to the regex crate and `\)\|\(` matched every name. A pattern a USE_PCRE build reads otherwise, such as `\d`, `[[:digit:]]`, `(?` or a leading `*`, loads with a warning naming its line; `\w`, `\s`, `\b` and GNU's own stay quiet.
- PVA gateway: downstream monitors resume after an upstream IOC restarts. An upstream loss revokes the cached value and closes the downstream channels open on it, where it also sent each monitor a MONITOR FINISH, which a client takes as the end of its stream, so a monitor whose FINISH beat its channel's close never resumed. A downstream monitor's INIT waits for the upstream's through the upstream monitor's retries, as p4p's setups do (`pvxs_gw.cpp:777-781`): an upstream end after that INIT finishes the monitor and one before it refuses the INIT with its error (`GwError::UpstreamSetup`), where a failed upstream start could finish them. Each update and end is posted into the monitor's own queue as it is published, as pvxs posts, where it passed a broadcast and a forwarder task, so under load a channel could close before its MONITOR FINISH was posted and the peer missed it.
- PVA gateway: a pvlist reload or ACF change that denies a downstream monitor's read ends that monitor at once, after the updates its upstream posted before the change; a monitor on an upstream that never posted again outlived the change, and the server's check as it took each update ended a monitor ahead of updates posted before the change.
- PVA gateway: a GET whose upstream GET fails, alone or joined to others, is answered with the upstream's error, as p4p sends `e.what()` (`pvxs_gw.cpp:413-415`); it was answered "PV not found".
- PVA gateway: an upstream frame that fails to decode ends the downstream monitors on its subscription whether or not a value is cached; with none cached they went on to the next subscription's frames with no boundary.
- PVA gateway: an upstream monitor's 250 ms resubscribe floor comes back only once a subscription has outlived its backoff, where any delivered event brought it back, so a source that finished right after its first value was reopened four times a second.
- PVA gateway: a downstream monitor cancelled while it waits for its upstream gives back its place under `GatewayChannelSource::max_subscribers`; it held the place for good.
- PVA gateway: a searched name the pvlist has not decided is matched on a `pvaGwPvlist` thread, off the threads that read search datagrams, and a name it has decided is answered without it; a long pvlist stalled those threads into drops and re-searches, and with 5,040 rules on one worker a connect storm takes 40 s with no upstream reply drops, where it took 43 s. A SEARCH is answered at once, as p4p's `GWSource::test` answers (`pvxs_gw.cpp:849-881`): found when the pvlist has decided the name for the requester and its upstream channel, held from that search on, is connected. A match is queued once per list, name and host, with at most 4 MiB of names waiting, past which the name is answered not found and nothing is left behind, and the upstream the match admits is held for the requester's next SEARCH.
- PVA gateway: its upstream clients drop the search replies of the gateway's own servers, and it forwards none of its own status PV names upstream, as p4p does with `ignoreByGUID` and its banned names (gw.py:674-676, 703-708), where an upstream search that reached the gateway's own server made it proxy itself.
- PVA gateway: at a full cache a new name no longer evicts the upstream hold a channel admission is waiting on, which then found it ended and refused the channel; the last admission to leave offers the hold to a full cache again.
- pva-gateway-rs: a p4p config file loads. Version 2 is accepted, as p4p accepts 1 and 2 (`gw.py:519-521`), and under it an omitted `autoaddrlist` is on for clients and servers and an omitted client port is left to the environment, as p4p does (`gw.py:541`, `:613`); a version 1 file keeps its defaults. A server's `interface` and `ignoreaddr` take a JSON list, joined into one `EPICS_PVAS_INTF_ADDR_LIST` or `EPICS_PVAS_IGNORE_ADDR_LIST` for one server, where p4p starts a server per interface. Each client's and server's `EPICS_PVA*` keys and `ignoreaddr` are read as the pvxs definitions p4p builds (`gw.py:539-550`, `:610-622`): a key that configures nothing warns and an invalid value is refused, where every key the gateway did not name was dropped silently. A server with `"clients": []`, as in p4p's `example.conf`, starts with a warning and serves no proxied PV. A version 2 file failed with a version mis-match, a list failed to parse and an empty `clients` failed validation.
- pva-gateway-rs: `-C` reads every client's and server's settings as startup reads them, so a config it passes starts; it checked the file's shape only.
- PVA server: what a source did before an operation or channel ends reaches the peer ahead of the end, at any worker count, as pvxs runs a queued `doReply` before the close. An update, MONITOR FINISH or PUT reply made before `ChannelControl::close` or `SharedPV::close` was lost at one worker or written after DESTROY_CHANNEL at four; a reply finished before DESTROY_REQUEST, CANCEL_REQUEST or a MONITOR destroy was lost or sent after the next frame (97 of 100 runs at 4 workers); and an update posted before MONITOR STOP or CANCEL_REQUEST was held until the next START (41 of 50 runs at 4 workers).
- PVA server: a SEARCH asks the database's existence gate and search resolver for the requester, as `PvDatabase::has_name_from` asks them for a CA search, and keeps each requester's answer apart, so a host-scoped gate such as the CA gateway's `.pvlist` DENY FROM applies over PVA, where both were asked with no requester and the gate fell back to its global rule.
- PVA server: `ReactorPvaServer` replaces its readiness poller when it stops, each new connection waiting out the restart pause, where it held one poller for its life and once that stopped every later connection failed to register.
- QSRV: an IOC's `info(Q:group)` tags load in one rebuild, as pvxs does; each tagged record re-merged every fragment loaded before it, so a database with 1000 groups took 44.8-46.0 s to serve its first group, and now takes 1.23 s (pvxs softIocPVX: 1.2 s).
- QSRV: a group's meta member at a field merges into that node, as pvxs assigns alarm and timeStamp into its template, where it replaced the node, so a plain member sorted before a meta member with a putorder vanished from the group's type and value.
- PVA client: a 10,000-name search burst no longer overruns the search socket with its replies. A requeue is smoothed as pvxs `tickSearch` smooths every one, so the burst's retries no longer come back as one bucket; replies already queued are read between the burst's datagrams and up to 40 per wakeup, the bound pvxs `onSearchS` reads; a reply no longer costs a pass over every pending search; each datagram is packed once; and the destinations are worked out at bind, as pvxs builds `searchDest`, and read again only when a burst finds the interfaces changed, at most every 15 s as pvxs's IfMapDaemon samples them, keeping the last read when one fails, where every datagram read the interfaces two or three times.
- PVA client: every reply read after `PvaClient::ignore_server_guids` returns is judged by the new list, as pvxs's `ignoreServerGUIDs` stores it before returning, and a client derived through `PvaClient::with_asserted_identity` shares the list, where it reached the search engine through its command queue and a derived client ignored no server.
- PVA client: a search engine whose UDP receive stops for good (`BrokenPipe`) searches on over its other sockets and name servers, as pvxs carries on after a UDP receive error (`client.cpp:961-970`); the engine ended, dropping every pending search, and a channel waited for good on a search that no longer existed.
- PVA client: a server that advertises a wildcard address is dialled at the whole source address of its search reply or beacon, as pvxs copies the source and sets only the port (`client.cpp:865-869`, `udp_collector.cpp:474-477`); the address was rebuilt from the peer's IP and port, which dropped an IPv6 link-local scope (the dial failed with EINVAL) and mapped every 127/8 peer to 127.0.0.1.
- PVA client: `search_engine::BEACON_CLEAN_INTERVAL` is 10 s, as pvxs also runs `tickBeaconClean` from its 10 s channel-cache cleaner (`client.cpp:1379`), so a silent server times out 360-370 s after its last beacon; on the 180 s tick alone it took up to 540 s.
- PVA client: `client_native::search::search` resends only when its backoff elapses, as pvxs resends only on its search tick (`client.cpp:961-970`, `:1143-1160`); a receive error or a datagram that did not answer resent to every target at once, on Windows once per ICMP port-unreachable.
- PVA client: `PvaClient::cache_clear_action` with `CacheAction::Clean` evicts an unused channel in one call, as pvxs `Context::cacheClear` does; one pass only marked a recently used channel, and the next get reused it.
- PVA client: `PvaClient::ping_all` on a client built with `server_addr` returns the error `discover` returns; it returned `Ok` having sent nothing.
- PVA client: dropping the last `PvaClient` clone closes the client, as pvxs `Context::Pvt::~Pvt` calls `ContextImpl::close`; a held `ConnectHandle` or `SubscriptionHandle` kept its channel searching and redialing after the client was gone.
- PVA client: `PvaClient::close` delivers every `ConnectBuilder::on_disconnect`, a server-pinned channel's included, before it returns, as pvxs `ContextImpl::close` syncs its worker; it only queued them, so a `ConnectHandle` dropped right after lost them.
- PVA client: `PvaClient::pvmonitor_typed` ends with `PvaError::InvalidValue` on the first value that does not decode into `T`, as documented; it dropped such values and ran on.
- PVA client: `PvaClient::pvget_many` runs every GET, reply wait and fallback at once under one deadline; it ran them one by one with a fresh timeout each, so a frozen server cost up to N x timeout.
- PVA client: `PvaClient::pvget_full`, `pvget_fields`, `pvget_with_request_full` and `pvinfo_full_with_credentials` report the server that answered the op; they read the channel's state after it, which another actor may have moved.
- PVA client: a channel pinned to one server waits out the 2 s holdoff before redialing a server that reset its circuit, as pvxs's reconnecting `Connection` does (`client.cpp:219-224`, `clientconn.cpp:25-31`); a server that accepted, created and then reset the circuit was redialed in a tight loop.
- PVA client: an operation whose dial is refused waits out the holdoff (the 2 s timer or the search ring) until its channel binds or closes, as pvxs keeps an op on a channel it rebuilds or re-searches; it failed at once with the dial's error.
- PVA client: a CREATE_CHANNEL reply that arrives after the operation waiting on it timed out binds the channel; the dial and the wait ran inside the operation, so the late reply drew DESTROY_CHANNEL and left the channel connecting.
- PVA client: an operation re-queued across a disconnect is bounded by one deadline, as pvxs waits once per op (`client.cpp:288-299`); each attempt gave its phases a fresh timeout of the remaining budget, so an op whose resolve, INIT, readback and exec each answered just in time took up to four times its timeout.
- PVA client: a put whose marked field does not convert into the op's type fails with pvxs `copyIn`'s error (`data.cpp:442-463`); the encoder sent a zero, an empty array or a null and the put returned `Ok`. A typed scalar put into an array field (`ops_v2::op_put_fields_typed`, a pvalink) converts as the one-element array a pvalink's put queue holds, where an element that did not convert went out as zero.
- PVA client: a text put into a union field selects the first member the whole text converts into, as pvxs `copyIn` does (`data.cpp:708-719`); the text was split at `=` or `:` to name a member, and empty text sent a null union.
- PVA client: `pvput-rs` (`ops_v2::op_put_args`, `op_put_tokens`) reads JSON as pvxs `json::Parse` does, lexed by `json5::parse` and applied as pvxs `apply_ast` applies it (`json.cpp:274-431`): keys in order, `any` members typed from the JSON; a lone `[..]` token is parsed as JSON, as pvxs `put.cpp:132-133` does. A number or word is stored in any form it is given in (bare, in brackets, `field=value`, JSON) if the field holds it exactly or, a float, rounded, and refused otherwise; a bool takes `0` and `1`, and an unsigned type a negative number, wrapped as C wraps it. `[1,NaN]` was refused, `[1.5+2]` became 1.52, and `["a,b","c"]` wrote three elements.
- PVA client: a refused warm GET returns the server's error, as pvxs hands a refused re-exec its `RemoteError` and keeps the op idle (`clientget.cpp:520-526`); the GET ran again cold, so the source ran twice.
- PVA client: an open PUT op, such as a `PutSession`, holds its channel, as pvxs's `OperationBase` holds its `chan` (`clientimpl.h:50`); the cache sweep saw the channel unused, removed it and destroyed the op with it 10-20 s after it opened.
- PVA client: a monitor op sends DESTROY_REQUEST however it ends, once, as pvxs `_cancel` and the reply handler do on the op's state; a refused INIT, a dropped monitor future and a stop racing the drain loop's release each ended the IOID without one.
- PVA client: a `SubscriptionHandle::pause` or `resume` racing a connect leaves the server in the state last asked for, and a subscription paused before its START sends no STOP (`clientmon.cpp:133`); the cycle read the pause flag, sent START and then published its op, so a pause or resume between the two left the server in the other state.
- PVA client: `SubscriptionHandle::stop_sync` and `PvaClient::close` end a monitor waiting on a dial or in its reconnect pause; `stop_sync` waited out the dial, and `close` ended a monitor in its reconnect pause with "monitor task cancelled" instead of `Ok`.
- PVA client: a pipelined monitor whose ACK fails delivers the updates and the FINISH it had already read, as pvxs does (`clientmon.cpp:409-421`); it ended as a lost connection and dropped them.
- PVA client: `SubscriptionHandle::stats` reads `n_queue` live, and `stats(true)` resets `n_cli_squash` and `max_queue` for good, as pvxs keeps them on the op (`clientmon.cpp:153-164`); they were copied from each cycle's backlog, so a reset came undone at the next update and the depth went stale.
- PVA client: a MONITOR reply with both INIT and FINISH set (0x18) faults the circuit, as pvxs (`clientmon.cpp:491-546`) and the raw path do; a typed subscription read it as a status-only FINISH and ended cleanly, and the reader dropped the op's introspection on it.
- PVA client: `PvaClientBuilder::pipeline_size(1)` and `MonitorFlow::window(1)` ask for the default depth, the `Q > 1` rule `MonitorFlow::from_record_options` applies; they put a pipelined queueSize of 1 on the wire, which pvxs and this crate's server refuse (`servermon.cpp:533-540`), so the monitor never delivered.
- PVA client: `PvaOperation::interrupt` called while no `wait` runs wakes the next one with `PvaError::Interrupted`, where it was lost, and a `wait` after one that found the op aborted returns that error again, where it panicked with "called after complete".
- PVA client: a server's control ECHO_REQUEST is drained without a reply, as pvxs drains every control message but SetEndian (`conn.cpp:189-191`); each answer queued on the unbounded writer channel, so a server flooding them grew the queue without limit.
- PVA client: a GET, PUT or RPC reply that does not fit its op's state faults the circuit, as pvxs checks it against `GPROp::state` (`clientget.cpp:494-511`); a reply no waiter took was dropped and any other handed on, so an extra PUT-done on a `PutSession` answered its next put and every later put took its predecessor's status.
- PVA client: IOIDs are claimed per circuit and search IDs per engine, each skipping one still live, as pvxs skips `opByIOID`'s and live CIDs (`client.cpp:132-135`, `:369-371`); a process-wide counter that wrapped onto a live monitor's IOID replaced its slot. A channel the server destroys keeps its ops' IOIDs out of reuse until each op lets go, so a stale op's cancel no longer destroys a new op given its IOID, and an op claimed while its channel ends no longer stays bound to a SID nothing ends again.
- PVA client: `ServerConn::close` ends every GET waiter, PUT stream and server-pinned monitor on the circuit before it returns, as pvxs `Connection::cleanup` ends each channel's ops (`clientconn.cpp:203-205`); they were left to the reader task, which ran after `close` returned.
- PVA client: a `pvas://` connect (`ServerConn::connect_tls`) dials through the plain circuit's dial, as pvxs has one connect path for pva and pvas (`clientconn.cpp:58-80`); it called tokio's `TcpStream::connect`, which panics with no reactor on the thread backend.
- PVA client: on a `pvas://` circuit the read and write timeouts time the transport beneath rustls, the TLS handshake's reads included, as pvxs does (`clientconn.cpp:71-72`); they timed plaintext, so a flush draining 64 KiB of ciphertext looked stalled and a read waited for a whole record.
- PVA client: the `ca` AuthZ carries pvxs `buildCAMethod`'s user and host, without groups; every handshake looked the groups up on a runtime worker, where a slow NSS backend stalled it and glibc's MT-Unsafe `getpwuid`/`getgrgid` raced the server's `osd_get_roles`, which now looks accounts up with the `_r` calls.
- PVA client, thread backend: a search engine's UDP search and beacon sockets, and the shared beacon receiver's, are bound again when their poller stops, at most once per restart pause; the engine searched only through name servers until it closed, and the shared receiver, still in its map, handed every later subscriber a socket nothing read.
- PVA client: a dial that fails for this process's own reasons (no socket, poller or pump thread) is a `PvaError::ResourceExhausted` and waits a local holdoff, and a poller's restart pause is waited out before the connect is timed; both were reported as `PvaError::Io`, so the server took the holdoff.
- PVA client: a FINISH on a monitor's INIT reply sends no `MonitorEvent::Finished`, as pvxs queues nothing for a successful INIT reply (`clientmon.cpp:677-681`) and pushes `Finished()` only for a final reply past INIT (`:719-724`), so `MonitorEvent::Connected`, sent as INIT goes out, is then the stream's only event; it sent `Finished`.
- PVA: a process's PVA clients and servers share one UDP socket per address family and port through `udp_collector::UdpManager`, as pvxs's `UDPManager` does, so a unicast SEARCH to a process running both on one port is answered whichever bound it first, over either family; a client socket bound first took the server's unicast IPv6 SEARCHes. The IPv6 socket is IPV6_V6ONLY, so on BSD an IPv4 bind cannot slip onto a port another process holds. pvxvct-rs listens through it and runs on the exec backend, where it refused to start.
- PVA: a pvalink put batch skips a field its target lacks, as pvxs `linkBuildPut` does (`pvalink_channel.cpp:145`); one such link failed the batched put, and its siblings' writes, already taken from the queue, never went out.
- CA server: a monitor update is checked for read access and appended under the send lock, as rsrv's `read_reply` checks `asCheckGet` under SEND_LOCK, so no value follows the no-read ACCESS_RIGHTS of an access change; the check came before the wait for credit and the append after it, and an access change could land between.
- CA server: deferred writes are answered in the order they end, each joining a per-circuit queue from the thread that ends it, as rsrv's `putNotifyQue` and pcas's `ioQue` do, where a plain WRITE and a WRITE_NOTIFY that a pending PV sent together could be answered in reverse.
- CA client: monitor updates are decoded and delivered from the circuit's read loop, which waits for each connection-state change to be applied; they were decoded on one coordinator task behind an unbounded queue, so under load CREATE_CHAN and get replies waited seconds behind monitor data.
- CA client: a failed dial is reported once, naming its circuit's server and no channel, and only when the server failed it; a dial this process failed sends its channels to the disconnect governor instead. Each waiting create reported it, so one failed connect with five channels waiting opened the server's breaker, and a channel that had already found another server put that one in the penalty box.
- CA client: a server's CREATE_CH_FAIL sends only the refused channel to the disconnect governor, as libca does (`cac.cpp:1173-1196`), and a channel refused before it ever connected stays searching; the refusal put the whole server in the search penalty box and dropped its replies for other channels.
- CA client: a circuit whose receive buffer cannot grow ends, as libca's does (`tcpiiu.cpp:580-586`), and a name-server circuit then redials; a buffer still shared with a monitor body was copied by an allocation that aborts the process when it fails, and the name-server reader read on into a buffer with no room.
- CA client: a circuit's writer coalesces at most one batch of queued requests, sends a larger frame without copying it and counts each batch off the send backlog as it is written, as libca counts off each comBuf (`tcpiiu.cpp:1671-1699`), where it copied the whole backlog into one buffer that kept its size and counted it off only once all of it was written.
- CA client: `CaChannel::get_many_with_timeout` sends a read cold when the channel's cached read has lost its waiter, as libca issues a new IO then (`cac.cpp:689-697`), where the first cached call after a recovery failed `Disconnected` unsent; a call dropped before its answers came takes its reads back out of the circuit's table, where they stayed, and no longer empties a cache slot another call filled.
- CA client: a request is queued under the admission that let it past the send backlog, so requests woken together no longer all pass on one reading of the queue; one from a client callback or a thread that cannot block, which does not wait, is refused with `CaError::ServerError(ECA_ALLOCMEM)` once the queue is past twice what a waiting request may find, as libca answers a queue that cannot grow, where it queued without bound (a subscription is never refused); and that bound follows the largest frame still queued, where one 200 MB put raised it for the circuit's life.
- CA client: searches entering the search ring are spread over half of it, up to ceil(ring / 15) to a bucket, and every bucket is capped, a re-sent search spilling past a full one too; the searches the early timers could not take all went into the next tick's bucket, a burst of hundreds of datagrams.
- CA client: a search in line on one of libca's early search timers is sent within the ring's window of joining it, the timer sending as many a round as that takes, and leaves the timer only when sent, as in libca; with nothing answering, a timer sent one datagram an expiry and, as libca's `searchTimer` does, could leave a backlog in line for hours.
- CA client: searches queued for a name server while its circuit is down are dropped, as libca queues a name-server search only over a connected circuit (`tcpiiu.cpp:2163-2187`); they went out on the next circuit, were answered at once and timed from rounds up to a tick old, which lifted the round-trip estimate past the early search timers.
- CA client: a search reply dropped for the penalty box, a breaker or `EPICS_RS_CLIENT_IGNORE` still counts toward its timer's round, once per search, where the timer counted the search lost and fell back to one datagram.
- CA client: `CaChannel::access_rights` and `info` report the rights a rights frame read on an unresponsive circuit announced, where they reported none while the callbacks were told the server's rights.
- CA client: a server exception is raised on the client's callback thread in its place among the callbacks of its circuit's channels, and IO a circuit close fails settles after it; each circuit's reader awaited the handler, so one blocked handler stopped reading on every circuit that drew a CA_PROTO_ERROR. A circuit queues a bounded number of exceptions and folds the rest into a count raised ahead of its next exception or when it ends.
- CA client: each circuit's callbacks take turns with other circuits' on the client's callback thread, one job a turn, as only one libca receive thread at a time calls callbacks (`tcpiiu.cpp:502`), so a reply no longer waits out another circuit's callback backlog.
- CA client: a channel's connection events, rights changes, `get_ordered` answers and subscription updates reach its callbacks through one queue in wire order: an ordered get's answer no longer runs after a newer update merged into a slot queued before it, a connection change keeps its place among the values below the `EPICS_CA_MONITOR_QUEUE` capacity, past which changes merge, bounded, and a reconnect never runs before the old circuit's exception (`cac.cpp:1235-1253`); connection events queued a job each without bound.
- CA client: `CaChannel::wait_connected` returns, and a `MonitorHandle` yields a value read after a connect or disconnect, only once that change has been sent to the channel's callbacks, where both ran ahead of connection events still queued on a busy callback thread; from a callback `wait_connected` answers at once, ECA_EVDISALLOW unless the channel is connected, as libca's `ca_pend_io` refuses a callback.
- CA client: a get or put completion awaited from a client callback takes its reply at once, where it waited for the callbacks of the updates read before the reply, which queue behind the awaiting callback, and so waited for itself until its timeout.
- CA client: a plain write's server exception is raised only while its channel is open, as libca's `cac::writeExcep` looks the channel up (`cac.cpp:1050-1060`), where it was raised naming a channel already gone; `CaClient::caput` reads the channel back before it drops it, as C `caput` does, so a write the server rejects still raises its exception before `caput` returns.
- CA client and PVA client, thread backend: a circuit connects without blocking on the readiness poller, as pvxs connects on its loop (`clientconn.cpp:71-74`) and libca on each circuit's own thread (`tcpiiu.cpp:606-661,677`), where a dial to a host that never answered held one of four dial-pool workers until the OS gave up, so four such hosts queued every other circuit's dial past its own timeout. The dial pool remains only off unix.
- CA client and PVA client, thread backend: the clients' readiness poller is started again when it stops, at most once per pause doubling from 1 s to 64 s, and a dial or bind made during the pause waits it out under its own timeout; each client kept its first poller for the process, so once it stopped every later dial and bind failed.
- base: a `ClientChannel` get or put, and a CA gateway `WriteForward`, waits for the upstream send backlog inside its own future; callers awaited `send_backlog` and then sent through a blocking form, which blocked a runtime thread whenever the queue refilled, in recDynLink under the monitor lock and in `ProcessVariable::make_ready` under the PV's held writes. A pending PV's held writes go out from a sender `make_ready` spawns, each once the one before it is sent, as ca-gateway's `flushAsyncWriteQueue` puts them in order.
- base: a network `ClientChannel`'s connection handler runs in its place among the channel's subscription events and hears every outage, one disconnect and one connect each, as libca calls both from its receive thread; recDynLink took connection changes on a task of its own, so a value after a reconnect could reach the record before its disconnect and connect, and an outage over before the change was read reached the handler as nothing.
- Database: `ProcessVariable::post_property` gives each property monitor's log the value it posts, as C `gatePvData::propEventCB` stores it; a gateway posts an upstream CTRL value through it without storing it, so an array or string PV's property monitor read the stored value at delivery under the posted alarm and time.
- Database: a simple-PV removal that removes nothing, such as `PvDatabase::remove_simple_pv` of an absent name, leaves the name revision alone, where it moved it and made every link resolved against it look stale.
- Database: `add_alias` makes a name an alias only under the lock set it reaches, and `lock_record` and `lock_records` re-check each name as `lock_many` does; a transaction holding that set put through the new alias to a record it had not locked.
- Database: a CA link applies its channel's connection changes and monitor values in one task, in order, so a value read after a reconnect no longer lands before the outage is applied, which left a CP link's record in LINK/INVALID.
- Database: a recDynLink network link sizes its value buffer from the control get after a reconnect instead of zeroing it, as C refills the buffer from the monitor it adds on every connect (`recDynLink.c:635-645`), where the restored first value, which usually lands before that get, was zeroed until the remote posted again: sscan read a positioner as 0 (P1PP) and could drive it there with PASM=PRIOR POS.
- libcom: `runtime::socket::host_to_ip_addr` reads every inet_aton numeric form itself, as glibc's `getaddrinfo` does before any lookup, and sends only names to the resolver, so a pvlist DENY FROM host, `a_to_ip_addr` and the asyn bind host resolve alike on every platform; Windows' resolver refused `127.1` and macOS's read `010.0.0.1` as decimal.
- libcom: `env::user_name` grows its `getpwuid_r` buffer until the entry fits or the allocation fails, as glibc grows the one behind C `osiGetUserName`'s `getpwuid`; it gave up at a 1 MiB buffer.
- libcom: the readiness poller retries a wait that fails with ENOMEM, EAGAIN or EINTR, and a change its backend refuses fails only that socket, where it stopped on any error but EINTR, so one ENOMEM from libbsd's kevent or select failed every later CA and PVA dial; a panic in its thread wakes the tasks parked on it and refuses later arms, where they parked on a set no thread drained.
- libcom: on RTEMS's kqueue an EV_ADD the kernel rejects fails that socket with the kernel's errno; it was reported as readiness, so the task behind it woke, found nothing, re-armed into the same rejection and spun.
- libcom: on RTEMS armv7 the select backend passes newlib's `struct timeval`, 16 bytes with its 64-bit `time_t`, where it passed 8 and select read `tv_usec` past its end on every zero-timeout wait.
- libcom: a socket's arm no longer fails when the poll thread cannot be woken (RTEMS `EVFILT_USER` ENOMEM): the wake is best effort and every wait ends within its bound, where the healthy socket failed with the wake's error.
- libcom: every account lookup, `env::user_name`, PVA's plain credentials and procServ's, grows its buffer within `LOOKUP_BUF_MAX` and refuses past 64 MiB, where glibc grows without limit; an NSS module that kept answering ERANGE grew the zero-filled buffer until the IOC was killed, and procServ's lookups stopped at 1 MiB.
- seq: a get or put that fails as its channel disconnects calls back before the connection handler hears of the disconnect, as libca's cbMutex orders them; a disconnect reported while the failure came in found nothing to fail and called the handler ahead of the put's ECA_DISCONN callback.
- seq: a network channel's `pvCaConnectionHandler` runs where its monitor's events run, in its place among them, so an event after a reconnect no longer reaches the program before the disconnect; it ran on a task of its own.
- areaDetector: a Stream capture clears `capture_active` before `stop_capture` closes the file, so a frame arriving during the close no longer opens the next file and leaves it open into the next capture (15-24 of 500 Capture toggles on the Andor SimCam IOC, none after).
- areaDetector: a Stream ended by a frame, on NumCapture or FilePluginClose, sets WriteFile 0 with the close, as C's `doCapture(0)` does (`NDPluginFile.cpp:486`); WriteFile_RBV stayed at 1.
- areaDetector: an EPICS PV attribute's connectCallback runs among its monitor's events, in its place, as C's does, and traces each disconnect there and marks the value undefined; it took the disconnect from the monitor's ECA_DISCONN event and read the connection on a task of its own.

### Other

- CA gateway: each upstream PV's task polls only the waits whose waker fired, where every event ran its select three times and re-registered every wait (12.2k instructions per event, now 10.2k); its future holds the task and its value event once (1,432 bytes, from 2,056); and an event posts through the PV its life registered, where every event looked its name up in the shadow database's global map, whose lock was contended on 96% of its acquisitions at 12 workers.
- bridge: a pvlist lookup tries only the rules a name can match: a rule is filed under the literal prefixes `regex_syntax` proves every match of it starts with, and rules with none run as `RegexSet`s of 48 in file order, opened only while one could outrank the match found (one set of 5,040 rules thrashed its lazy DFA and ran slower than the scan). A `PvList` remembers each name's decision and its `DENY FROM` hosts for its life, in two generations of 4 MiB each, so a connect storm's repeated lookups skip the rules.
- PVA server: a database channel keeps one NT prototype per shape, as pvxs does (singlesource.cpp:442, :283), and frames a GET reply from a per-channel `FlatValue`, one slot per field like pvxs's `Value`, with the same wire bytes; a record PUT borrows its value leaf from the delta, where it cloned the delta twice and rebuilt it. Under the pvxs client a GET of an ai takes 66.4k instructions where it took 133.2k, of a waveform 62.9k where it took 144.7k, and a PUT of an ao 63.0k where it took 151.6k, of a waveform 76.4k where it took 167.0k.
- PVA server: a monitor under the pvxs client takes 15.8 KB where it took 23.1 KB, as libcom's `contain_future` returns a future no larger than the one it wraps and record subscriptions share one `EventMarks` per kind; the boxed monitor subscriber is 2,240 bytes where it was 4,176. Updates stay at 8.0k instructions.
- QSRV: a group GET fills a copy of the group's type, laid out once with its leaves marked, as pvxs fills a template, and a group PUT reads each member straight from the request's delta under one `ManyLock`, handing its worker off once per transaction. Per operation the qsrv server now spends about half the user-space instructions it did (group GET 261k to 120k, PUT 225k to 113k, median of 3 interleaved rounds), level with pvxs (127k and 110k); NTTable GET and PUT drop to 51k and 74k against pvxs's 76k and 72k.
- PVA client: a monitor update is decoded in place into the subscription's value, as pvxs `cache_sync` keeps its prototype (data.cpp:1206), where it was decoded into a default tree, merged over a clone of the prior and cloned again, and its marked paths are resolved only for `MonitorEvent::Data`. With 1,000 monitors at 10k/s an update takes 9.1k instructions where it took 68.2k (pvxs 1.5.4 9.96k); decoding in place took its CPU from 23.9 to 17.2 µs.
- PVA client: `PvaClient::pvget` and the other value-only GETs leave the op's descriptor uncopied: against softIocPVX an ai GET takes 50.2k instructions where it took 60.3k (pvxs 1.5.4 153k), and a 10k waveform GET 55.2k where it took 73.1k (pvxs 170k). A sender writes its frame to the socket when nothing waits ahead of it, where every send woke the writer task, and a reply is handed to its waiter after the IOID table's shard lock is released, where the woken waiter spun on it.
- PVA: `doc/05-server.md`, `doc/12-auth-tls.md` and the server's doc say the server takes only the user from a `ca` AuthZ, the host from the peer and the roles from `osd_get_roles`; they had it read the host, and in `doc/05-server.md` the roles, from the AuthZ.
- CA server: a circuit's event pass visits only the queues posted to, where it locked every queue on the circuit twice (70k instructions per gateway event with 10,000 monitors on 313 queues); the event task yields before its first flush, as C runs it a priority level below its posters, where it made 0.8 sendto per gateway event against C's 0.003; every frame is appended to one send buffer under one lock, as C appends to `client->send` under SEND_LOCK (at 8,000 events/s, 2.03 allocations and 9.26k instructions per event, from 3.01 and 10.1k); and a frame larger than a send is built in a buffer that keeps its size, as C's `client->send` keeps what `casExpandSendBuffer` gave it, where every update of a multi-MiB waveform regrew the send buffer by doubling.
- CA client: a channel's subscriptions are indexed by channel, so restoring or disconnecting a channel no longer scans every subscription, which made a 10k-PV connect storm O(n^2): through the CA gateway with a 1,040-rule pvlist on 1 worker, the storm takes 2.17 s where it took 2.77 s, on 24% less CPU (5 runs). A monitor update costs the client no allocation, the queue keeping the box of the entry taken last, and a reader waiting on a subscription's queue parks its waker under the queue's lock, where each receive registered two tokio `Notify` waiters.
- epics-bridge-rs depends on rusqlite 0.41 with bundled sqlite behind the new `pva-gateway-statsdb` feature, which `pva-gateway-bin` enables, and names regex-syntax 0.8 directly under `ca-gateway` and `pva-gateway`.
- epics-bridge-rs's `ca-gateway` feature depends on futures-util 0.3 and tokio-util 0.7.

## v0.37.0 — 2026-12-07

Minor release; the pinned toolchain stays at 1.99.1. The CA and PVA
gateways resolve ACF INP inputs through their upstream clients, and the
PVA gateway reads p4p's access, pvlist and putlog files. Both gateways are
reworked under load: a PVA search never waits on the upstream, every
peer's reads share one cached upstream subscription, a PUT op holds one
upstream PUT op, and dual-gateway-rs gives each half its own core. CA and
PVA swap array bytes in fearless_simd kernels. Every dependency moves to
its latest compatible release (tokio 1.54), and areaDetector's HDF5 writer
moves to rust-hdf5 0.8.4 and gains zstd, with the codec plugin able to
compress it on several threads ahead of the write.

### Breaking

- CA gateway: `GatewayServer::access` returns `&Arc<AccessSlot>`, `CommandHandler::new` takes an `Arc<AccessSlot>` and `upstream::UpstreamManagerConfig::access` is an `Arc<AccessSlot>`, in place of `Arc<ArcSwap<AccessConfig>>`; `AccessSlot::store` commits a policy only once its INP inputs have their first readings, as gateAsCa serves no client before them.
- PVA gateway (`pva-gateway` feature): `source::AsgResolver` and `GatewayChannelSource::set_asg_resolver` removed; `GatewayChannelSource::set_pvlist` takes the names a peer is answered, the upstream name each forwards to and the ASG/ASL of the ACF check from one pvlist match, as p4p does, where the resolver applied a fixed ASL 0.
- PVA gateway (`pva-gateway` feature): `PvaGatewayConfig` gains pub `policy`, `putlog` and `inp_client` fields; build it with `..PvaGatewayConfig::default()`.
- areaDetector: `codec::CodecName` gains `Zstd` and `BSZstd`.
- areaDetector: `codec::decompress_blosc` takes the thread count and `codec::BloscConfig` gains a pub `num_threads` field, the codec's BLOSC_NUMTHREADS, which NDPluginCodec hands c-blosc's `blosc_compress_ctx` and `blosc_decompress_ctx` as C does.
- PVA: the raw-frame monitor callbacks (`PvaClient::pvmonitor_raw_frames*`, `ops_v2::op_monitor_raw_frames*`) take `&Arc<FieldDesc>`, the descriptor of the frame's INIT cycle, so a consumer detects a retype by `Arc::ptr_eq`.
- PVA: `client::MarkedRead` carries `desc: Arc<FieldDesc>` and `marked: Option<BitSet>`, the GET reply's bitset (`marked_paths` gives the paths); `server_native::source::SourceRead::marked` is an `Option<ReadMarks>` (`marked_bits` gives the bitset).
- PVA: `decode::Frame::payload` is a `bytes::Bytes`, so a raw MONITOR body is relayed as a slice of the frame it arrived in.
- CA client: every path reports a disconnect as `CaError::Disconnected`, including `MonitorHandle`, `subscribe_callback` and a server's own ECA_DISCONN answer, where a monitor yielded `CaError::ServerError(ECA_DISCONN)`; code that matched the old error must match `Disconnected` (the numeric status is still ECA_DISCONN).
- PVA client: `Channel::ensure_active` takes `self: &Arc<Self>`.
- PVA: `RawMonitorEvent` gains a pub `intro` field, the frame's type description; PVA gateway (`pva-gateway` feature): `GatewayChannelSource::subscriber_queue` is removed and `RawEvent` gains `intro`.
- PVA server: `ChannelSource::notify_channel_open` and `notify_channel_close`, and their `ChannelSourceObj` forms, take a third argument, the channel's `ChannelControl` (pvxs `ServerChannelControl`), whose `close()` ends that one channel from the server side; PVA gateway: `ChannelCache::set_invalidator` is removed.
- PVA client: `MonitorEvent::Data`'s `intro` is an `Arc<FieldDesc>`, shared across updates instead of copied into each, so `pvmonitor_events` costs what `pvmonitor` does per update (77.7k instructions, where it took 106.5k).
- PVA client: `ConnConfig::op_timeout` is removed and `ConnectionPool::get_or_connect` loses its `op_timeout` argument; a circuit's dial, handshake, reads and writes are bounded by `tcp_timeout`.
- PVA: `ChannelSourceObj` gains the required `open_put`; a type implementing `ChannelSource` gets it with a default body.
- PVA gateway (`pva-gateway` feature): the per-credential caches are gone, and with them `GatewayChannelSource`'s `cleanup_interval`, `per_credential_max_entries`, `cache_status`, `drop_entry_all_caches`, `flush_all_caches`, `total_cached_entry_count` and `upstream_cache_count`; `ChannelCache::admit_connection` returns `GwResult<()>`, `UpstreamEntry::introspection` returns `Option<Arc<FieldDesc>>`, and `UpstreamEntry::{subscribe, subscribe_raw}` take `self: &Arc<Self>` and return a `channel_cache::FanoutRx`.
- libcom: `runtime::blocking_io::spawn_writer_pump` takes a `SendStallOwner`, which gains `PumpSinceProgress`: that pump re-arms its deadline on each partial write, as pvxs's write timeout runs only while no byte leaves.
- PVA client: `Channel::new` and `Channel::new_direct` lose their `op_timeout` argument; a channel has no create timeout.
- PVA client: `ops_v2::op_monitor_handle`, `op_monitor_raw_frames_handle` and `op_monitor_raw_frames_handle_with_request` return `PvaResult<SubscriptionHandle>`, an error when the client's callback thread cannot start.
- PVA client: `ConnectHandle` is no longer `UnwindSafe` or `RefUnwindSafe`, as it holds its `Arc<Channel>`.
- PVA client: `ClientSearchConfig` gains a pub `share_udp` field; build it with `..ClientSearchConfig::default()`.
- PVA server: `MonitorStream::Mapped` gains a `seated` field, the connect-time seed it holds in one of the queue's slots, and `MonitorStream<T>` is `Unpin` only when `T` is.

### Changed

- PVA gateway: reads, GETs, introspection and monitors go upstream under the gateway's own identity, from one cache shared by every peer; only PUT and RPC go under the peer's credentials. The IOC's ACF must grant READ to the gateway's account.
- PVA gateway: an upstream loss closes every downstream channel open on that upstream, as p4p does, so a put session no longer outlives an upstream restart; a client reopens and its put reaches the restarted upstream.
- PVA client: the value-only monitors (`PvaClient::pvmonitor`, `pvmonitor_with_request`, `pvmonitor_with_descriptor`, `pvmonitor_typed`, `pvmonitor_raw_frames`, `ops_v2::op_monitor`, `op_monitor_raw`, `op_monitor_raw_frames`) are deprecated: they never report a disconnect, so a caller keeps the last value as if it were current. `pvmonitor_events` (which takes a pvRequest) and the `*_raw_frames_handle` forms report one, as pvxs queues a disconnect by default; each deprecation note names the form to use.
- PVA client: `share_udp` defaults to true, as pvxs's `Config::UDP` does, and shares only beacon receive (one collector per port on a `PVAC-beacon` thread), as pvxs's `UDPManager` does; every client keeps its own search engine, where `share_udp(true)` shared one engine, with its sockets and search ring, across every client in the process.
- PVA client: `ConnectBuilder::sync_cancel` decides only whether dropping the `ConnectHandle` delivers the connect and disconnect events not yet delivered; `ConnectHandle::wait` stays the teardown after which no callback runs.
- PVA: `PvaClient::cache_clear` and a search Cancel drop only searches nobody awaits, as pvxs `cacheClean` keeps a channel in use searching.
- PVA server: a pvRequest made only of empty structures, such as `field(value)`, reaches the source as a request, where it arrived as none, and a GET's request reaches it at all; a QSRV group GET reads only `record._options` from it and lets the wire mask select, as pvxs `onGet` does.
- PVA server: an EXEC on a PUT op whose `open_put` has not finished resets the circuit, as pvxs does.
- PVA server: `PvaServerConfig::send_timeout` and `idle_timeout` both default to pvxs's `tcpTimeout`, 40 s, and both follow `EPICS_PVA_CONN_TMO`, as pvxs arms both bufferevent timeouts with it; `send_timeout` was 5 s, which cut off a reply still draining to a slow reader, and `idle_timeout` was 45 s. `EPICS_PVAS_SEND_TMO` still overrides `send_timeout`.
- CA: a `MonitorHandle` delivers its queue in arrival order and drains it after the channel ends. Once the queue is full, the newest value or error replaces the last entry until the consumer has emptied it, as libca's EVENTS_OFF/ON and rsrv's flow-control mode do; a disconnect is never merged.
- CA client: `ChannelState::is_operational` is false on an unresponsive circuit, as libca's `channelNode::isConnected` is, so the state a caller polls matches the reads and writes such a channel now refuses with Disconnected.
- dual-gateway-rs: Ctrl-C asks each half to stop and waits up to 10 s for both, and the exit code comes from both halves' results.
- PVA client: a client built with `server_addr` starts no search engine, so `discover` returns an error and `start` and `ping_all` do nothing; `hurry_up`, `cache_clear` and the many-PV calls bound search and beacon sockets and dialled every name server for its lifetime.
- PVA gateway: a request holds its upstream identity while it is in flight, so the pool evicts only idle identities and refuses a new identity at once when every slot is busy; `set_max_upstream_identities` trims to the new cap, idle identities at once and busy ones as their request ends, where it cleared the pool and failed requests in flight with "channel closed".
- libcom: a full callback band prints its message and counts one overflow until a slot comes back, as `callback.h` defines `numOverflow` and #996's `queueOverflow` latches it; every refused request did both.
- areaDetector: ad-plugins-rs's `pva` feature turns on `ioc`, the only code that uses the epics-bridge-rs dependency it pulls in.

### New

- CA gateway: ACF INP links are read through `acf_inp::CaInpClient` on the upstream CA context, so a CALC rule grants; a start or reload waits for each input's first reading as gateAsCa does, prints gateAsCa's connection report, and an input change re-sends ACCESS_RIGHTS.
- PVA gateway: `GatewayPolicy` loads a p4p ACF and pvlist (`PvaGatewayConfig::policy`, the multi-tenant `downstream_policy`, the `:reload` RPC, which parses every file before swapping either); `GatewayChannelSource::putlog` writes p4p's audit line for a TRAPWRITE put; ACF INP inputs are read through `acf_inp::PvaInpClient` on the upstream client, or the client an `acf_client` label names, with search and channel creation held until their first readings.
- pva-gateway-rs reads each server's p4p `access`, `pvlist` and `putlog` keys, relative to the config file; dual-gateway-rs takes them in `[pva]` or as `--pva-access`, `--pva-pvlist` and `--pva-putlog`.
- bridge: `acf_inp::spawn_inp_watcher` over the `InpClient` trait; `pvlist` and `putlog` build under either gateway feature at the crate root, and the `ca_gateway` paths still resolve; `PutLog::write_record`, the one framing and rotation point of every put-log line.
- base: `AccessSecurityConfig::inputs`, `deliver_input` and `same_load`, the INP delivery path a gateway shares with the IOC's watcher.
- PVA: `pvdata::render_value_limited`, pvxs's `Fmt::arrayLimit`.
- libcom: `runtime::task::run_blocking`, `block_in_place` on a multi-thread tokio worker and inline elsewhere.
- libcom: `Reactor::spawn_on` runs a future that may block its thread on a `DedicatedExecutor`, with the reactor's runtime entered so its timers and sockets stay on that runtime.
- areaDetector: the HDF5 file plugin's Compression gains ZSTD (9, filter 32015) and BSZSTD (10, bitshuffle with zstd), with a ZstdLevel record (0-22, default 3); C's menu stops at 7 and has zstd only inside Blosc. h5py with hdf5plugin reads both.
- areaDetector: NDPluginCodec compresses and decompresses zstd and bszstd (Compressor 7 and 8, level from a new ZstdCLevel record), framed as the HDF5 filters store a chunk, so the HDF5 plugin stores such a frame by direct chunk write; a codec plugin with NumThreads above 1 and sorted output then compresses ahead while the HDF5 plugin writes, as C's codec route does for blosc.
- areaDetector: a frame that spans several HDF5 chunks has them compressed in parallel through rust-hdf5's `write_chunks_at`, on the standard and SWMR paths.
- PVA: `PvaClient::pvput_open` and `ops_v2::op_put_open` hold one PUT op open across puts (`PutSession::{put, get}`); `PutError::NotSent` tells a put that never left from one that went out (`PutError::Sent`), so a caller can reopen and retry without a double write.
- PVA server: `ChannelSource::open_put` gives a PUT op a `PutSink` for its life, whose `desc` is the op's type and `get` its readback; the open runs off the connection's read loop.
- PVA: `ConnectHandle::closed` and `PvaClient::closed`.
- CA client: `CaChannel::put_with_completion`, the awaiting form of `put_callback`: it waits out the send backlog as libca's `ca_array_put_callback` does, then returns the completion.
- CA gateway: `GatewayServer::shutdown_handle`, the quit path of the control PV.
- base: `copy_byte_reversed` over the sealed `Pod` trait, the SIMD byte-reversing copy CA and PVA share.
- CA client: `CaChannel::send_backlog`, the wait a request made now would take, none under the limit, and `CaChannel::send_backlog_drained`; base: `ClientChannel::send_backlog`, which a CA link, the sequencer and a client get await before they send, and whose default waits for nothing.
- libcom: `DedicatedExecutor::release`, which lets its workers run what is queued and exit without joining them.
- libcom: `ChannelWriter::stall_owner` and `GuardedWriter::stall_owner`, the `SendStallOwner` a writer pump was given, so the protocol above reads whether it must time its own writes.
- PVA client: `SearchEngine::close`, which stops every search, as pvxs `ContextImpl::close` cancels its search timer.

### Fixed

- base: a record put from CA, PVA or a QSRV group runs through `run_blocking`. tokio 1.51.2 stopped sibling workers stealing a worker's LIFO slot (tokio#8100), so a put processed inline held a ready put's reply behind a slow put on the same connection; a CA put-callback also drops from 64 to 45 µs and a PVA put from 174 to 134 µs.
- libcom: `env::user_name` names the Windows user, as WIN32 osiGetUserName does; it returned `None`, so every CA client on Windows sent an empty CLIENT_NAME and a gateway's ACF denied it WRITE.
- procServ: the PTY master registers through `PtyMaster`, which owns its fd for the registration's life, as tokio 1.54's `AsyncFd::register` requires.
- areaDetector: NDPluginCodec's BloscNumThreads sets blosc's thread count, as C's `numThreads` does; it was stored and ignored. Blosc compresses into C's `nbytes + 16`, so a frame under 128 bytes, at level 0 or incompressible is stored as a MEMCPYED frame, as c-blosc stores it.
- areaDetector: on rust-hdf5 0.8 a positioned frame patched into a shared chunk is converted into the dataset's stored type, a layout hard link resolves its target from the file root as C's does, a NeXus frame of another shape is refused before the dataset grows, a JPEG dataset refuses an uncompressed frame where it stored it silently, and szip is an optional filter, as `H5Pset_szip` makes it.
- areaDetector: a frame that is one whole HDF5 chunk is written from the NDArray's own bytes; it was first copied into a staging buffer, which left an uncompressed write about 1.2 times slower than C's `H5Dwrite`.
- areaDetector: the HDF5 file plugin closes a standard or SWMR file without fsync, as C's `H5Fclose` does, on every exit including a failed open, close or write; on SMB the sync cost 0.3-0.7 s a file. `AD_HDF5_FSYNC_ON_CLOSE=1` brings it back.
- areaDetector: blosc zstd frames, from NDPluginCodec and from the HDF5 blosc filter, use the block size of C areaDetector's c-blosc 1.12 (`codec::blosc_forced_blocksize`); c-blosc 1.21.6's 256 KiB block at level 5 cost 20% more CPU for no better ratio. Other blosc compressors keep 1.21.6's automatic size.
- PVA gateway: a search is answered from a held upstream channel and never waits on the upstream inside the serial UDP responder; a miss opens and holds the channel and the client's retry finds it, as p4p and pva2pva do. Every search waited for an upstream connect (10 ms or more a name) and the client's reaper then dropped the channel. A held channel keeps reconnecting until it is dropped or its client closes, and a full cache gives a never-connected hold's slot to a new name. A hold costs 2.18 KB of live heap and 21 allocations, from 3.61 KB and 29 with a connect task and a watch channel per hold, and an admission waits for a reconnect within its window after any outage, not only before the first connect. The gateway keeps each upstream's open downstream channels by their `ChannelControl`: an upstream loss closes them, as p4p does, where a downstream channel stayed connected for good; the cleaner and a full cache keep a hold while one is open, where they dropped it after three passes; and `:drop`/`:flush` close exactly the channels open on that upstream, aliases included, where they published names.
- PVA gateway: each monitor frame is decoded into the cached snapshot in place, its descriptor compared once per upstream INIT cycle, and the decoded update built only for a subscriber that takes one; a frame that fails to decode restarts the upstream monitor, so no partly decoded snapshot is served, and a disconnect right after a retype revokes the snapshot.
- PVA gateway: a lagged subscriber resumes from its re-frame and never receives an event older than it.
- PVA gateway: a PUT op forwards every marked leaf on one upstream PUT op with the upstream's PUT type; a put was a read-merge-write that sent only `value`, so a change to any other leaf never reached the IOC. A put that was not sent after an upstream restart is retried once.
- PVA gateway: a monitor with the default request shares the prefetch's upstream monitor.
- PVA client: a connect handle keeps retrying until it is closed, where it gave up on the first failed connect or cancelled search; one client's search no longer cancels another's on the shared engine; a closed channel stops searching at once.
- PVA: a large frame is read in place into a buffer that grows only with bytes that arrived, a raw MONITOR body is written by writev without copies, and a reassembled message holds only its own bytes; a put dropped while its reply settles no longer stalls the next, and a panic in a PUT open's access check refuses that INIT instead of parking it.
- PVA client: a GET with a pvRequest re-runs a warm op opened with the same request, up to four per channel, where only the default GET did; `ConnectBuilder::exec` registers its connect on the channel, whose own connect and disconnect transitions queue its callbacks, as pvxs `ConnectImpl` does, so it holds no task or cancellation tokens, and a connected channel no longer reserves its connect attempt's state; a queued MONITOR update covered by the next one is squashed without decoding either body.
- PVA client: each client runs its monitor and `ConnectBuilder::exec` connect callbacks on a thread of its own, as pvxs runs a context's on that context's worker, so a client's connect callbacks wait behind its own blocked monitor callback, as in pvxs. On tokio a callback ran on a runtime worker, where one that blocked could leave the runtime's I/O and timers unturned; on the thread backend every client shared one callback thread, so one client's blocked callback held every other client's.
- PVA client, thread backend: each client's circuits, search and heartbeats run on its own task thread (`PVACTASK`), as on pvxs's per-context worker; they ran on the callback pool's Medium band, so a held IOC callback stalled every client's I/O. Circuits and search sockets park on one process-wide readiness poller (`PVACPOLL`) instead of two pump threads per circuit and four UDP threads per search engine, so a circuit costs no thread (512 KiB of stack less on 32-bit RTEMS) and a searching client four fewer (2 MiB less), and a 64 KiB array monitor delivers 45.1k/s where it delivered 10.4k/s. Each client costs one more thread with a Big stack (1 MiB on 32-bit RTEMS).
- PVA client: client threads run at pvxs's bands, the client worker at `CAServerLow` (pvxs `PVXCTCP`) where it ran at the server acceptor's `CAServerLow-2`, and shared beacon receive at `CAServerLow-4` (pvxs `PVXUDP`).
- PVA client: a hung server is dropped `tcp_timeout` after its last byte, 40.0 s by default as in pvxs, where it took up to the next 15 s echo tick (52.1 s measured); a peer that stops reading is dropped `tcp_timeout` after the last write progress, and dial and handshake are bounded by `tcp_timeout` instead of the client's operation timeout, so an IOC slower than 5 s to answer at boot still connects.
- PVA client: a channel's search and its backoff live on the channel, as in pvxs's search ring, so one-shot GETs and PUTs polling a missing PV back off like a monitor (4 searches in 5 s, where a PUT loop sent 30).
- PVA server: a monitor takes an update from a ring source only when it is about to send it, and a pass ends at one write's worth of frames, so overload squashes in the source's bounded queue as pvxs does; a channel source, and a mailbox PV's subscription stream, are moved each pass into the monitor's queueSize queue, which squashes into its tail, and an update outside the request mask never takes a queue slot. A source posted faster than the monitor drained it was drained without end and nothing was sent: a 10 µs post loop delivered 4 updates/s to a Rust client and pvxmonitor, and now delivers 3,081 and 7,893; a GET on the same connection answers in 11-17 ms during that flood. Repeated `post_delta`s with the same marks share one mark set, so the changed-bitset cache hits (10.8% fewer server instructions per update).
- PVA gateway: each downstream monitor forwards through a squashing queue sized by the queueSize it negotiated, as a server monitor queues, where a fixed 64-slot channel handed an overloaded peer up to 64 stale updates (61 measured for queueSize=4); squashes are counted in the server's report.
- PVA client: a channel connects when its search is answered, as pvxs does on the reply, where an answer that came while no operation waited was kept for the next one, which then dialled a server that might have died since and took a 10 s holdoff. A channel waiting for its answer, or kept in the search ring for its connectors, holds no task; a task starts only when an answer arrives, and only the operation that dials a server reserves the dial's state.
- PVA client: `PvaClient::with_asserted_identity` derives its client from the whole builder the parent was made from, so it keeps the address list, auto address list and ports; the PVA gateway's PUT and RPC client, made per peer through it, searched the environment's address list instead of the one `pva-gateway-rs` was configured with. `PvaClientBuilder` is `Clone`.
- PVA client: a lost circuit wakes every channel on it once, as pvxs disconnects each channel of a lost connection, so a `ConnectBuilder::exec` watcher on a channel with no other operation reports the disconnect and reconnects; it saw neither for 300 s.
- PVA client: frames that arrive in the same read as CONNECTION_VALIDATED are handled at once on a server or name-server circuit; they waited for the server's next bytes, up to the 30 s idle timeout on a name-server circuit.
- libcom: a `DedicatedExecutor` dropped by one of its own callbacks joins none of its workers, each exiting when its callback returns; it joined its own worker, which panicked, and joining a sibling that waits on the dropping one would deadlock both.
- libcom: a callback band with several workers no longer strands requests behind a woken worker that is preempted before it runs. A request joining a waiting batch counts the workers out of their park and outside a callback: with none it wakes a spare, with one it does once that worker has left the batch for 20 µs (epics-base PR #996's rule), and it trusts two. With a 100 ms SCHED_FIFO hog on the woken worker's CPU, the worst wait went from 99.7 ms to about 1 ms for requests 1 ms apart, from 99.96 ms to 27–107 µs for 21 at once, and from 100 ms to 60–135 µs for 21 at once beside two workers blocked in callbacks. A woken worker counts as one for only 20 µs after it was woken, as #996's `anyReady` ages it, and a band out of free slots takes back the run slots a worker still holds, as #996's `nodeReclaim` does.
- CA: a circuit reads straight into its receive buffer, which grows only with bytes that arrived, and hands large monitor bodies on as views of it; flow control counts one frame per comBufSize, as C does; a frame length is formed in u64, and a frame no buffer holds is refused and drained, so a 32-bit target no longer overflows.
- CA client: the reads that drain a refused oversize message count toward EVENTS_OFF, as libca counts every buffer it accepts.
- CA client: subscription callbacks, the exception handler and `get_ordered` completions run on the client's own callback thread (`CAC-cb`), in wire order, and a reply still settles after the callbacks read before it; they ran on the client's coordinator, so a callback that blocked held every client's replies. Each client costs one more thread (1 MiB on 32-bit RTEMS) and a callback update about 3.5 µs more CPU; round-trip latency and throughput did not move.
- CA client, thread backend: each client's protocol work runs on its own `CAC-timer` thread at Medium+1, as libca's timer queue does, and so does the IOC's dbCa client, where both ran on the IOC's shared Medium callback band, so a held record callback stalled every CA get and CA link.
- CA client: once a circuit is marked unresponsive, gets and puts are refused with `Disconnected`, as libca's `cs_unrespCircuit` does, and the channel shows no access rights, where libca's polled `ca_read_access` and `ca_write_access` keep the permits; they were accepted, and puts landed late when the IOC resumed.
- CA client: an empty or over-long channel name is refused at create with ECA_BADSTR and never searched, a beacon rescan included; it waited out the connect timeout.
- CA client: the send backlog is counted in bytes, and an async request that finds more than 0x58000 bytes queued waits until 256 KiB remain, failing only if the circuit goes unresponsive or closes, as libca's `eliminateExcessiveSendBacklog` does. The 4096-frame bound is gone; it refused requests with a false `Disconnected` (5,904 of 10,000 reads issued at once) and closed whole circuits. A call that takes a timeout counts that wait against it and fails with `Timeout`, sending nothing, if the backlog does not drain in time. A request that cannot await, such as `put_no_callback`, `put_callback` or `get_callback`, blocks until it drains, as `ca_array_put` does, except on a client callback or a thread that cannot block; `CaChannel::put_with_completion` is the awaiting form of `put_callback`, waiting for the backlog and returning the completion.
- CA client: a client tearing down no longer prints "Virtual circuit disconnect" for its own cancelled circuits (10 of 18 `caget-rs` runs over 10k PVs, now 0 of 30); only a real close reports one.
- CA client: the automatic address list no longer adds 255.255.255.255 beside the interface broadcasts, so a search goes where libca's goes and an IOC answers it once; it doubled every search datagram (48 for one missing PV where libca sends 24). A host with no usable interface uses the loopback address, as libca does.
- CA client: the duplicate-PV warning prints once per channel for each other server, where one IOC answering on two paths printed it twice.
- CA client: a new or reconnecting channel climbs libca's search timers (from 32 ms, doubling) before it joins the 30-bucket ring, so a lost first SEARCH is resent within 0.1 s instead of 20 s, and an IOC that starts late with no beacons connects as fast as with `caget` (1.06 s; it timed out at 14 s). 10k missing PVs send libca's packet count (1,775 against 1,747 over 120 s, both peaking at 63/s; 2,769 and 1,554/s before). The first SEARCH goes out at the first timer tick, within 32 ms of the channel's creation. A beacon anomaly restarts pending searches on the first of those timers, paced as libca paces them, instead of sending whole ring buckets on a 200 ms fast tick: with 10k missing PVs and one IOC's beacon start-up ramp the peak goes from 769 to 63 datagrams/s (libca 63), and an IOC that starts late with beacons connects in 0.65 s (0.94 s before, libca 3.2 s).
- CA client: replies to the ring's searches time the round trip too, as libca times every reply, so a few slow replies no longer move every later search off the early timers for the client's life (three replies 1 s late left the estimate at 2.27 s for good).
- CA client: the repeater daemon `ca-repeater-rs` is started from `PATH` when none sits beside the executable, as libca starts `caRepeater`, so beacons registered through it outlive the client; the in-process repeater is the fallback only when none starts. It is started only when its port is free, as `udpiiu.cpp` does, and leaves no zombie child.
- CA gateway: each upstream PV's lives and monitors run in one task, a value flood no longer starves property, refresh and retry events, and a monitor queues its updates in one `MonitorQueue`, which held a 32-slot channel block and two inline snapshots per PV.
- CA gateway: a downstream channel advertises the upstream channel's element count, as ca-gateway does. One opened after the gateway's copy of a never-written waveform held its empty first value was advertised 0 elements, so a fixed-count subscription got 0 elements, which reads as autosize. A `SimplePv` advertises its declared count (`ProcessVariable::no_elements`, `with_no_elements`) instead of its value's current length, and a fixed-count read past the value is zero-filled, as for a record's NELM.
- dual-gateway-rs: each half runs on its own thread and one-worker runtime, as the separate bins do; since c4dedd6b7e both shared one worker, which capped their combined load at one core.
- PVA client: a channel waits for its CREATE_CHANNEL reply until the reply comes, the circuit drops, the channel closes or an operation's own deadline ends the wait, as pvxs sets no create timeout; a late reply was taken for a refusal, so a server slower than the op timeout never bound.
- PVA client: on a circuit driven by blocking pump threads (`--cfg pva_blocking_client`, or the thread backend off unix), and on a name-server circuit dialled the same way, only the pump ends the circuit when the peer stops reading; the writer task above it also timed its writes, so a frame queued behind a large frame still moving for longer than `tcp_timeout` ended the circuit.
- PVA client: on a `pvas://` circuit every write ends with a flush, so a frame larger than the free send buffer no longer keeps its tail in rustls until the next frame, up to a heartbeat later.
- PVA client: a name-server read holding more than 64 search replies hands every one to the engine; those past 64 were dropped, and their channels waited for the next search bucket.
- PVA client: a monitor on a server-pinned or cache-dropped channel ends when its client closes; it retried the closed client every 500 ms until its handle was dropped.
- PVA: on a 32-bit target a datagram whose header length is near `u32::MAX` is refused; the length sum wrapped and panicked the client search engine's beacon handler.
- PVA server: a connection's writer gives up only after `send_timeout` passes with no byte sent, as pvxs does (`serverconn.cpp:85`), on every driver; a large reply to a slow reader was cut off while it was still moving.
- PVA server: a channel still open when its connection ends gets its `onClose` however the connection ends, including `PvaServer::stop`, `ReactorPvaServer::shutdown` and a panic; only a normal end of the read loop delivered it, so the PVA gateway's downstream detach did not run on the others.
- PVA server: a source or access check that panics before its first await refuses only its operation; on the inline path that runs every GET, PUT and RPC access check, it closed the circuit.
- libcom: outside RTEMS the readiness poller waits with poll(2), so a process holding 4096 fds can still open a PVA circuit or search socket; RTEMS keeps select and kqueue.
- CA gateway: each searched name, over UDP or TCP, resolves on its own and is answered when it resolves, as cas does on `pverAsyncCompletion`; a name the gateway was still connecting upstream held every later search for up to the connect timeout.
- CA gateway: a search that joins an upstream channel create just as it ends no longer hangs; the waiter missed the end's wake-up.
- CA client: a restored subscription forgets its deadband reference, so an unchanged PV delivers rsrv's first value after a reconnect (`camessage.c:1907`); it delivered nothing until the PV moved a full deadband.
- areaDetector: when the SWMR flush after a frame fails, the HDF5 plugin closes the file and drops the capture, as C does (`NDFileHDF5.cpp:1596-1616`); the file stayed open and the next frame took the same slot.
- areaDetector: `NDArray::info` sizes a compressed frame by the type it was compressed from, as C's `getInfo` does (`NDArray.cpp:131-137`), so the HDF5 plugin direct-writes a compressed frame only into a dataset of the same element size; it sized every compressed frame as bytes.

### Other

- Every dependency moves to its latest semver-compatible release (tokio 1.54.1, mio 1.2.4, rustls 0.23.47 and 230 more lock entries); rustls stays below 0.23.48, which deprecates the ring provider the TLS code installs.
- The xrt-beamline example takes xrt-rs 0.2 from crates.io.
- Gateway load against v0.36 and the C gateways (10k-PV connect storm on loopback, median of 5 interleaved runs): the CA gateway connects its last PV 1.37 s after a cold start (v0.36 2.50 s, C 9.98 s) on 1.24 s of gateway CPU (C 0.82 s), and the PVA gateway in 2.12 s (v0.36 167.8 s, p4p 4.10 s). Memory per PV after a cold storm is 8.15 KB on CA (v0.36 29.4 KB, C 2.98 KB) and 7.50 KB on PVA (v0.36 5.68 KB, p4p 3.14 KB). A GET through the PVA gateway takes 199 µs at p50 (v0.36 220 µs, p4p 223 µs) and a PUT 249 µs (v0.36 337 µs, p4p 211 µs).
- areaDetector moves to rust-hdf5 0.8.4. Its `blosc_compress_ctx`, `blosc_decompress_ctx`, `write_chunks_at`, forced blosc block size and `SwmrFileWriter::close_no_sync` were added for this release, and its zstd filter now runs on rust-zstd 0.5, so the workspace builds one fearless_simd (1.3).
- CA's array byte swap and PVA's opposite-endian array copy run fearless_simd kernels on the detected CPU level (AVX2 `vpshufb`, NEON `rev`) behind epics-base-rs's default `simd` feature: a 1 MB DBR_DOUBLE update through the CA gateway costs about 130k user instructions instead of 221k, and encoding a 1M-element f64 array in the other byte order 0.5M instead of 13.6M.

## v0.36.0 — 2026-12-03

Minor release; the pinned toolchain stays at 1.99.1. Each record posts its
monitors through one `Record::monitor`, as C's `monitor()` does, each
database owns its access-security policy, and the PVA client re-queues an
op across a circuit fault and destroys channels as pvxs does.

### Breaking

- PVA client: `client_native::ops_v2::op_get_raw_marked`, `op_get_raw`, `op_put_raw`, `op_put_empty`, `op_put_tokens`, `op_put_args`, `op_put_fields`, `op_put_fields_typed`, `op_put_field_with_request`, `op_put_value_field_with_request` and `op_put_value_raw` take the pvRequest as `&dyn EncodePvRequest` (an `Option` where they took `Option<&[u8]>`), and `op_monitor_raw` and `op_monitor_events` as a `Box<dyn EncodePvRequest>`, in place of encoded bytes; the new `EncodePvRequest` trait, implemented for `PvRequestExpr` and `PvField`, is encoded per INIT in the circuit's byte order.
- PVA client: `ServerConn::register_channel`, `unregister_channel`, `register_sid_close`, `unregister_sid_close` and `register_ioid_reusable` are removed and `register_cid_waiter` is crate-private; the circuit registers a channel's SID, counters and close entry when it reads the CREATE_CHANNEL reply, releases them itself, and keeps the warm-GET reply slot internal.
- PVA client: `client_native::channel::Channel` implements `Drop`, which sends DESTROY_CHANNEL, so a field can no longer be moved out of it.
- PVA client: `decode::SearchResponse` gains a pub `count` field, the id count the server declared, with `ids_cut_short` telling a reply whose body ends early, and `decode_search_response` fills `cids` only from a found "tcp" reply, as pvxs's procSearchReply reads them.
- PVA client: `decode::OpInitResponse::introspection` is `Option<FieldDesc>`, `None` for a reply that carries no type.
- PVA client: `client_native::ops_v2::PutLeaf` gains `Declared(FieldDesc, PvField)`, a typed leaf copied as its declared type, as a pvxs `Value` carries one, so a union member or compound-array element keeps a type its value alone may not name.
- PVA server: `PvaServer::from_parts` drops its ACF argument; `PvDatabaseSource::new_with_acf` removed and `new_with_acf_and_version` becomes `new_with_version`, and `PvDatabaseSource::new(db)` enforces the database's policy.
- PVA: `PvaLink::take_notify_rx` and its `ScanEvent` removed; the resolver queues a link's CP scans itself and no public replacement exists.
- PVA: `NtNdArray` gains `descriptor` and `display: NdDisplay`.
- QSRV: `AcfAccessControl::adopting` and `QsrvMount::acf` removed; `AcfAccessControl::new` takes only the database and `build_qsrv_mount` only the database and group files.
- CA client: `CaChannel::receive_watchdog_delay` returns `Option<Duration>`, the time left before the circuit's receive watchdog acts, and `None` where `ca_receive_watchdog_delay` gives `-DBL_MAX`; it returned the time since the last receive.
- CA server: `BlockingCaServer::serve` returns `CaResult<()>` and refuses with an error when called inside an async runtime; it returned `()`, and the runtime's flavour decided whether a client was served or silently closed.
- CA server: `CaServerBuilder::bound_at_init(&mut InitializedServers)` becomes `bound(RsrvSockets)`, and `RsrvServing::start` takes `RsrvSockets` in place of the port, TCP port, ACF cell and `InitializedServers`; both get the sockets from `take_rsrv_sockets`.
- CA server: `CaServer::from_parts`, `CaServerBuilder::serving`, `RsrvServing::start`, `BlockingCaServer::bind`, `BlockingCaServer::from_listener`, `BlockingCaServing::start`, `BlockingCaServing::serve` and `run_tcp_listener` drop their ACF argument and enforce the database's policy.
- base: `ClientChannel::get` is replaced by the required `ClientChannel::issue_get`, which sends the get when called, takes a `GetSlot` and returns `IssuedGet`, an in-process answer coming back as `IssuedGet::Ready`; `get` is now inherent on `dyn ClientChannel` and returns the `ClientGet` future.
- base: `ClientChannel::put` is synchronous, as `ca_array_put` is; a local put that cannot start at the call, such as one behind the channel's put callback in flight, waits on a plain thread and is otherwise queued in the channel's order, returning its `PutCompletion`.
- base: `Record::monitor`, handed a `Monitor` to post through after the alarms reset, replaces the `Record` methods `alarm_alone_posts_value`, `alarm_cycle_monitored_fields`, `alarm_cycle_posts_value_log`, `answers_own_posts`, `array_monitor_post`, `cycle_marked_fields`, `event_posted_fields`, `fields_posted_only_when_marked`, `fields_posted_with_monitor_mask`, `fields_posted_without_alarm_bits`, `fields_posted_with_value_mask`, `force_posted_fields`, `has_array_monitor_post`, `log_swept_fields`, `monitor_always_post`, `monitor_deadband_cells`, `monitor_deadband_field`, `monitor_deadband_value`, `monitor_value_changed`, `monitor_value_classes`, `prev_compared_inputs`, `process_posted_fields`, `process_posts_value_monitor`, `store_monitor_last_posted`, `take_secondary_value_changes`, `uses_monitor_deadband` and `value_only_change_fields`; a type that does not override it posts VAL against MDEL/ADEL, as C's usual `monitor()` does.
- base: `DeadbandCells`, `MonitorDeadbandCells`, `MonitorValueClasses`, `MonitorValueGate`, `SecondaryTake`, `ValuePostGate`, `monitor_deadband_classes`, `RecordInstance::check_deadband_ext`, `CycleHooks::MONITOR_SETS` and `CycleCell::{Mdel, Mlst, Adel, Alst}` removed; a `monitor` deadbands through `recgbl::check_deadband` and `recgbl::check_delta`. `FanoutRecord` gains a private field, so it no longer builds from a struct literal.
- base: the `EpicsRecord` derive's `no_value_monitor`, `fields_posted_only_when_marked` and `process_posted_fields` attributes are replaced by `monitor = some_fn`, a `fn(&mut Self, &mut Monitor<'_>)`, and a field named `MDEL`, `ADEL`, `MLST` or `ALST` no longer maps to a scan-cycle cell.
- base: `RecordInstance::process_local` and `Record::took_metadata_change` removed; processing goes through `PvDatabase::process_record`, which posts PROPERTY itself.
- base: `Record::skips_forward_convert_when_undefined` and `Record::skips_timestamp_when_undefined` removed; a record whose process jumps past the UDF clear, convert and pre-output stamp (C's goto CONTINUE) overrides `Record::has_goto_continue`.
- base: `Record::apply_raw_readback` returns `RawReadback` (`Declined`, `Applied`, `Rejected`) instead of `bool`; `Declined` is the old `false`.
- base: `RecordInstance::watchdog_generation` removed; the histogram watchdog is a restartable callback cell, which a re-arm restarts instead of leaving the old tick pending.
- base: `DbServer` gains a pub `init: Option<InitFn>` field and `ServerState` an `Initialized` variant. `IocApplication::register_server_init` and `IocBuilder::register_server_init` removed: register with `db_register_server` and an init from `db_server::server_init`, or hand state that is no dbServer layer to the runner with `IocApplication::hand_to_runner`.
- base: each database holds its own access-security cell, `PvDatabase::acf()`. `AcfCell::load`, `IocShell::new_with_acf`, `CommandContext::new_with_acf` and `IocRunConfig::acf` removed; `new_acf_cell_watching(initial, db)` becomes `serve_acf(db, initial)`; `start_acf_watchers` takes only the database, and `AfterInitDatabaseHook` and the closure of `IocApplication::register_after_init_database` take only `Arc<PvDatabase>`.
- base: `CaError` gains `SpecialRefused { field, status }`, a put a record's `special` refused with a `DbStatus`.
- base: `#[derive(EpicsRecord)]` no longer takes `#[field(type = ...)]`, `#[field(link)]` or `#[field(menu_choices = ...)]`; each member is stored as its `.dbd` field's `DBF_*` gives, a `DBF_MENU` as `i16` served as DBR_ENUM with the `.dbd`'s `menu()` choices and a link as `PvString`, and a member whose type disagrees with the `.dbd`, or that the `.dbd` does not declare, no longer compiles.
- base: `CaClientService::create_channel` takes the channel name as `&[u8]`.
- base: `ClientChannel::subscribe`'s callback and `InProcessEvents::subscribe_network`'s callback take `CaResult<Snapshot>`, and `subscribe_network`'s `values` yields `CaResult<Snapshot>`.
- libcom: `runtime::blocking_io::PumpConfig` gains a pub `stall_owner: SendStallOwner` field; build it with `..PumpConfig::default()`. With `SendStallOwner::Caller` the writer pump re-arms while the caller holds its writer, so `send_timeout` bounds only the drain.
- libcom: `runtime::task::adopt_current_runtime` removed; `spawn_blocking` from a thread with no runtime runs on the crate's own `blockingRt` runtime, built by `ioc_runtime_builder`, and `#[epics_main]` and `test_block_on` no longer adopt theirs.
- asyn: `asyn_record::AsynRecord`'s 34 menu fields (`tmod`, `iface`, `baud`, `cnct`, ...) are `u16` and `spr` and `aqr` are `u8`, the types asynRecord.dbd declares, where all were `i32`.
- asyn: `PortRuntimeHandle::client` is removed, with the `InProcessClient` it returned; `PortRuntimeHandle::port_handle` remains.
- asyn: `PortCalls::call` takes `&mut RequestOp`, and `ReadEntry` is no longer `Copy`, `PartialEq` or `Eq`; a clone lends no read buffer.
- StreamDevice: `StreamBusInterface::release`, `ClientBus::bus_release` and `StreamCore::release_bus` return `bus::Released`, the drops that wait for the bus's callbacks in progress, which a bus adds with `Released::keep` and the caller drops holding neither the record nor the core; `StreamCoreLock::attach_bus` returns `(bool, Released)`.
- StreamDevice: `core::Entry` gains `BusTimer(&bus::Expiry)` and is no longer `UnwindSafe` or `RefUnwindSafe`.
- modbus: the read closure of `MbapAccumulator::read_frame` returns `ModbusResult<interpose::LinkRead>`, bytes from a link that is `Open` or `Closed` by the peer, where an empty `Vec<u8>` meant a timeout; a timeout is now `Err(ModbusError::Timeout)`.
- areaDetector: `Codec::compressed_size` removed; `NDArray::compressed_size()` derives it from the array's own bytes.
- areaDetector: the `roi` module and its `crop_roi` removed.
- areaDetector: plugin octet values are bytes: `NDPluginProcess::validate_octet` takes `&[u8]` and `WriteVerdict<Vec<u8>>` and returns `WriteOutcome<Vec<u8>>`; `ParamUpdate::Octet` and `SideParam::Octet` hold `Vec<u8>`, and `WriteOutcome::set_octet` takes `impl Into<Vec<u8>>`; `NDPluginFileBase`'s `file_path`, `file_name`, `file_template` and `temp_suffix` are `Vec<u8>`, its `create_file_name` and `open_file_name` return `Vec<u8>` and `full_file_name` returns `&[u8]`; `FilePluginController::write_octet` takes and returns `Vec<u8>` and `store_octet` takes `&[u8]`; `NDArrayDriverBase::create_file_name` returns `Vec<u8>`.
- areaDetector: `DriverAttributes::set_ca_client` and `NDArrayDriverBase::set_ca_client` removed; `attributes::spawn_ca_monitor` takes a `&CaClientContext` in place of a runtime handle and `CaClient`, and returns `Option<TaskHandle<()>>`.
- motor: `InternalFields::monitor_due` and `monitor_lower_marked`, reached through `MotorRecord::internal()`, removed.
- motor: `SpmgMode`, `MotorDir`, `FreezeOffset`, `RestoreMode`, `AccsUsed` and `RetryMode` are `i16` newtypes holding the raw menu ordinal, with associated consts in place of the variants (`SpmgMode::STOP`, `MotorDir::POS`, `RetryMode::IN_POSITION`, …); every `from_i16` is removed, so construct one as `SpmgMode(v)`, and `FreezeOffset::is_frozen` tests FOFF as C does.
- motor: `flags::MotionPhase`, `MotorError::InvalidStateTransition` and `MotorRecord::compute_dmov` are removed; MIP is the record's one motion state.
- optics: the setpoint fields of `HscParams` (`h_gap`, `h_center`, `v_gap`, `v_center`, `top`, `bottom`, `left`, `right`) are `SetpointParams`, the setpoint's param index with its `lopr` and `hopr`; `HscParams` gains `error` and `err_msg`, and `HscPollLoop::new` takes the port's `HscParams` in place of `poll_reason`.
- seq: `pvt::create_or_attach_pv_system` returns `Result<PvSystem, String>`, refusing a database other than the one the pv system is bound to.
- autosave: `RequestEntry::pv_name` and `expanded_from`, and `SaveEntry::pv_name` and `value`, are `PvString`; `request::pv_names` and `SaveSet::pv_names` return `Vec<PvString>`; `parse_save_value`, `parse_array_value` and the text of `PvDatabase::put_pv_static` take any `AsRef<[u8]>`, so a `&str` reached by deref coercion must be converted; `MalformedLine`, `SaveFileContents::malformed` and `RestoreResult::malformed_lines` are removed, as every line is now an entry.

### New

- PVA: `PvaCodec::build_destroy_channel` builds a CMD_DESTROY_CHANNEL frame for a SID and CID.
- PVA: `NtNdArrayLayout` gives the pvxs and normativeTypesCPP NTNDArray shapes through `desc()` and `value()`; `nt_nd_array_desc()` stays the pvxs one.
- CA client: `CaChannel::get_ordered` answers a get in the circuit's order among a callback subscription's updates, and `CaChannel::subscribe_callback_dbr_type` is `subscribe_callback` in a `DbrType` and count the caller picks.
- CA: `protocol::CA_UKN_MINOR_VERSION`, libca's minor version for a server whose version is not known.
- CA server: `take_rsrv_sockets` takes the sockets RSRV's init bound.
- base: `CaClientContext::create` returns a context on the database of the last `PvDatabase::ca_link_init`, or `None`, as dbServiceIOInit installs dbServiceIO as libca's default service so a `ca_context_create` inside an IOC reaches the loaded database.
- base: `EventUser::with_subscriber_cap` fixes the per-PV subscriber cap when the user is made, `EventUser::subscriber_cap` reads it, and `server::pv::max_subscribers_per_pv` is public; a CA server reads `EPICS_CAS_MAX_SUBSCRIBERS_PER_PV`, `EPICS_CAS_MAX_SUBS_PER_CHAN` and `EPICS_CAS_MAX_CHANNELS` once, when it is built.
- base: `ClientChannel::subscribe_ordered`, `InProcessChannel::subscribe_ordered`, `InProcessChannel::read_in_order` and `InProcessEvents::subscribe_network_ordered` deliver a channel's reads among its subscription's events as `Ordered::Read` and `Ordered::ReadDone`, in the order the target saw them, through `OrderedSubscription`, `InProcessOrderedSubscription` and `NetworkValues`; `EventMask::READ` marks such a read.
- base: `record::Monitor` is the posting side of a record's `monitor()`, and `recgbl::check_deadband` (C `recGblCheckDeadband`), `recgbl::check_delta` (the integer records' deadband) and `recgbl::check_open_coded_deadband` (the synApps records' `fabs(last - val) > del`) are public.
- base: `Record::process_owner`, `record::ProcessOwner` and `record::Cycle` let a record type run its whole C `process()` on a soft-channel cycle with a constant INP.
- base: `CaLinkGet`, `LinkEventStore` and `LinkStamp` in `server::database` model a CA link as `dbCaGetLink` reads it.
- base: `iocsh::registry::ival`, `dval` and `sval` read an argument as C `cvtArg` leaves it, so an omitted Int is 0, an omitted Double 0.0 and an omitted String `None`.
- base: `channel_io::put_alarm_ack` puts DBR_PUT_ACKT/ACKS to the record a channel was opened on.
- base: `IocBuilder::as_set_filename` and `as_set_substitutions` name the ACF and macros `build_ioc`'s asInit loads, as C `asSetFilename` and `asSetSubstitutions` do; `PvDatabase::acf` is the database's policy cell and `serve_acf` starts its INP and HAG watchers.
- base: `db_server::server_init` builds a `DbServer::init`, `IocApplication::hand_to_runner` hands the protocol runner state that is no dbServer layer, and `IocBuilder::server_args` sets the ports `build_ioc` hands each init; `CaError::db_put_message` and `DbStatus::NO_MOD` give dbPut's refusal text.
- base: `#[derive(RecordFields)]` and `#[record_impl]` (`server::record`) fill in a hand-written `impl Record`'s `get_field`, `put_field`, `link_text_ref`, `simm_cells` and `cycle_cell` from the `.dbd`.
- base: `AsyncDbHandle::admits_callback_request` reports whether a callback request made now would run, and `PvDatabase::ptr_eq` tells whether two handles name the same database.
- base: `CaClientContext::of_default_service` returns the context a database's `ca_link_init` installed as the default service, as dbCaLinkInit installs dbContext.
- libcom: `runtime::task::on_plain_thread` says whether the calling thread runs no executor, neither a runtime's nor a background facility's, the only kind that may wait on async work.
- libcom: `runtime::log::ErrlogCapture` (`start`, `lines`, `take`, `finish`) keeps only the errlog lines admitted after it attached, where a listener also hears lines still queued, as C's `errlogAddListener` does; its listener is removed on drop.
- libcom: `runtime::background::facility::contain`, `contain_future` and `resume` are catch boundaries `install_panic_hook` sees.
- libcom: `runtime::task::ParkToken::here` takes `block_on_sync`'s checks once on a thread, and `ParkToken::block_on` parks with no per-call check; the token is neither `Send` nor `Sync`.
- libcom: `runtime::task::start_cell_background` starts a `CallbackCell` on the delayed-callback timer, restarting a pending start in place as `epicsTimerStartDelay` does; `CallbackCell::cancel` drops it as `callbackCancelDelayed` does, `take_due` tells the run the fire requested, and `CallbackBody::admits` judges a request at its fire, as C's `notify` requests are judged.
- libcom: `runtime::socket::os_socket` opens a raw socket close-on-exec, as `epicsSocketCreate` does.
- libcom: `CallbackCell::take_due_unless_restarted` is `take_due` for an owner whose start begins a new wait: it answers `false` once a start has re-armed the cell after the fire.
- asyn: `SyncCallbackSubscription::close` takes the callback off without waiting, and `SyncCallbackSubscription::end` and `ExceptionCallbackGuard::end` take it off and hand the wait back as a `SyncCallbackEnding` or `ExceptionCallbackEnding`, to drop once the caller has let go of what the callback takes.
- asyn: `PortDriverBase::defer_to_driver` queues a step the port runs through the driver once the current driver call returns.
- StreamDevice: a bus runs its timer expiry through `bus::Client::timer_expired`, behind the gate its other callbacks pass, and cancels the timer inside `bus::Client::hold`, so no expiry acts after the cancel; `bus::Expiry` carries the expiry.
- areaDetector: `driver::acquire_task::AcquireTask::run` runs simTask's acquisition loop over a driver's `FrameSource`, walking Acquire, Readout, Waiting and Aborted, reading the readout counters from the params at each frame, and waiting out a refused frame's time.
- areaDetector: `ad_core_rs::xml` parses as libxml2's tree (`Front::Tree`) or xmlTextReader (`Front::Reader`) front, with `Element::attr` falling back to DTD attribute defaults.
- motor: `SimMotor::start_task` runs a `motorSimThread` that posts each step of the sim motor to the poller; `simMotorCreate` starts it.
- optics: `HscHolder::create_sim` does what `simHscCreate` does; the mini-beamline `hsc.template` gains `error` and `errMsg` records, and each setpoint record's LOPR/HOPR reach the driver as its `<NAME>_LOPR` and `<NAME>_HOPR` params.
- autosave: `MacroContext::expand_bytes` expands a line's macros over its bytes, as C does.
- mca: `DEV_MCA_SOFT` is the one `devMCA_soft` row every registration of `SoftMca` passes; the device menu keeps the first row registered for a choice, so a second copy left later `SoftMca` records with no device.

### Fixed

- PVA client: on the thread backend monitor callbacks run on one PVAC-cb thread at PVA_CLIENT_PRIORITY, so a blocking callback no longer stalls every circuit's reads, writes and heartbeats on the cbMedium worker; it still holds back other subscriptions' callbacks.
- PVA client: a name server's SEARCH_RESPONSE that does not decode resets its circuit, as pvxs's handle_SEARCH_RESPONSE does, where it was dropped and the circuit stayed up; a short id list in a reply that is not a found "tcp" one is no longer a fault, and the ids before a cut are used before the reset, as pvxs uses them; UDP still drops a bad reply.
- PVA client: a channel closed, dropped or removed from the cache on a live circuit sends DESTROY_CHANNEL, as pvxs's Channel::disconnect does, where the server kept one channel per reopen; a close during CREATE_CHANNEL destroys the new channel instead of being overwritten by Active, a server's DESTROY_CHANNEL is answered with one so a pvxs server frees it, and one with no CID closes the circuit. `PvaClient::close` sends none, as pvxs closes the connections first.
- PVA client: nothing is sent on a SID after the server's DESTROY_CHANNEL: a destroy landing while the CREATE_CHANNEL reply is handled no longer leaves the channel Active on the dead SID, and no EXEC, DESTROY_REQUEST, pvget_many warm GET or stopped monitor's DESTROY_REQUEST follows it; the SID's ops re-queue, as pvxs's Channel::disconnect spoils the SID first, and a DESTROY_CHANNEL for an unknown SID is ignored.
- PVA client: a channel the server destroyed re-searches and reuses the live circuit to that server, as pvxs reuses connByAddr, where it dialled a second one; only a changed server GUID drops the pooled circuit.
- PVA client: `cache_clear_action` with `CacheAction::Disconnect` disconnects each removed channel instead of closing it, as pvxs's cacheClean does, so its monitors resubscribe and it connects again on next use; a monitor on it ended for good.
- PVA client: every fault exit of a circuit's reader tears the circuit down, where six skipped it and left the ops in flight to their op timeout; frames behind an undecodable one in the same read are no longer routed, and nothing is routed or written once the circuit closes, as pvxs's Connection::cleanup resets the bufferevent.
- PVA client: a GET, PUT, RPC, GET_FIELD or CREATE_CHANNEL reply that does not decode or is of the wrong kind, and an invalid MONITOR frame, fault the circuit and the op runs again on the next one, as pvxs re-queues it; the op failed with Protocol or Decode, a warm GET ran cold on the same circuit and a monitor ended for good. A NULL type after a success status fails only its op and keeps the circuit, and a warm GET that times out returns Timeout instead of starting a cold one.
- PVA client: a GET or GET_FIELD whose circuit or channel goes away before its request is sent or while it waits runs again, as pvxs re-queues it on disconnect; a warm GET waited out its op timeout, and pvget_many and GET_FIELD failed with Protocol.
- PVA client: an op refused at INIT, a GET_FIELD that times out or whose future is dropped, and a cached GET op left behind by a dropped warm GET or pvget_many, or replaced in the cache, send DESTROY_REQUEST, as pvxs's _cancel does; the server kept each op.
- PVA client: a PUT whose present-value readback the server refuses fails with that refusal before its builder runs, as pvxs ends a refused GetOPut, where the builder ran without the value and the PUT went out; a readback reply of the wrong kind resets the circuit.
- PVA client: a caller's pvRequest is encoded per INIT in the byte order of the circuit it goes out on, as pvxs encodes it, where a re-queued op or a reconnected monitor replayed the bytes encoded for the first server. `pvmonitor_with_request` and `pvmonitor_events` make their first connect inside the monitor loop, so a failed connect or exhausted search retries every 500 ms instead of returning Err and a closed channel ends with Ok(()); a direct server's refusal also retries, where pvxs waits for a reconnect.
- PVA client: `PvaClient::report` counts a channel's traffic as pvxs's statTx and statRx do: CREATE_CHANNEL and its reply, pvget_many's warm GETs, the DESTROY of a cold GET or of a PUT whose builder fails, and the channel's DESTROY_CHANNEL are counted, a reply only once it decodes and fits its op, and the counts survive a reconnect; a two-phase PUT's release and a refused warm GET's DESTROY stay uncounted, as pvxs's _cancel leaves them, so pvalink's put, which rides the two-phase API, no longer counts its DESTROY where pvxs's does.
- PVA client: a PUT value the target cannot take is refused, as pvxs's copyIn refuses it: text into a structure, a compound into a scalar field, a structure into an array field, a leaf into an array or union of another kind, and a structure member the target lacks or cannot convert; they went out as defaults, an empty array, a null union or 0.0 (`{value:"abc"}` into a double). A structure goes into a union only as the member of equal type, and a scalar or array fills the first union member it converts into.
- PVA client: a PUT writes only the members it names: a typed structure, a JSON object and a partial structure leave the other members alone, where they went out at their defaults or wiped the readback's, a member given after its partial structure is no longer dropped, and assignments apply in path order, a structure before its members, as pvxs walks its put's map; a path named twice keeps the later value.
- PVA client: a text `pvput` to an NTEnum writes only `value.index`, as the CLI does, where it sent index 0 and empty choices; a choice label is refused, and a structure with no `value` refuses text instead of resetting the whole PV.
- PVA client: a raw monitor's `SubscriptionHandle::stats` updates its queue and ACK-window counters on a final update carried by FINISH, as the typed monitor does.
- PVA server: a pvRequest selecting no field fails INIT with pvxs's "pvRequest must select at least one field", where it sent "invalid pvRequest mask: pvRequest selected no existing fields".
- PVA: a pvalink's CP and CPP scans run on a pvxlink thread, as pvxs runs them on linkGlobal_t's worker, where their blocking record locks held a client reactor worker (on the exec backend, the shared cbMedium band); a monitor event coalesced into a full queue just after it drained no longer loses its scan.
- PVA: `Value::assign` and a typed PUT copy unions, anys and compound arrays as pvxs `copyIn` does: a scalar or an any goes into a union's selected member or the first member it converts into, an any takes a union's selected member, and struct[], union[] and any[] elements convert into another of those kinds; these were refused, and an any stored the union itself.
- PVA: `Value::assign` refuses with `NoConvert` a marked leaf it cannot convert (text that does not parse, an array into a scalar, a scalar into an array), as pvxs rethrows copyIn's NoConvert; it skipped the leaf and returned Ok.
- PVA: a same-type scalar copies as is in `Value::assign`, `set`, `get_as` and a typed PUT, so a string keeps bytes that are not UTF-8, where each became U+FFFD, as pvxs copies a std::string; unlike pvxs, a float32 signalling NaN keeps its bits instead of being quieted.
- PVA, PVA gateway: an `EPICS_PVA*` timeout or period above thirty years (CONN_TMO's heartbeat, `EPICS_PVAS_BEACON_PERIOD`, `EPICS_PVAS_BEACON_PERIOD_LONG`, `EPICS_PVA_GW_CLEANUP_INTERVAL`, `EPICS_PVA_GW_CONNECT_TMO`) caps at thirty years, as every runtime wait does; it converted exactly.
- PVA gateway: a refused PUT or RPC, read-only or by the ACF, answers p4p's "Put permission denied by gateway" or "RPC permission denied by gateway"; the reply named the mode, or the PV, host and account.
- QSRV: a group PUT that writes no member fails "No fields changed" whenever pvxs's `value.isMarked` holds, as groupsource does: a put marking only `alarm.*` or `record._options.*`, and an empty put to a group with a struct-array member such as `dimension[0].size`, which `Field::findIn` marks by walking it; both succeeded writing nothing. A root member counts as marked by any client mark, and a member whose leaf holds a walked array is marked as pvxs marks it.
- QSRV: a put to a DISP=1 record refused inside the put answers pvxs's "Unable to put value: Field Disabled: S_db_putDisabled" through `CaError::db_put_message`, where QSRV and the PVA source sent the Rust error text.
- QSRV: a put the ACF denies answers pvxs's bare "Put not permitted"; the PV, account and host go to the debug log instead of the wire.
- CA client, PVA client: on the thread backend, and with `ca_blocking_client`, a process holding 64 circuits no longer has its next connect refused and held off; the circuit pools have no count limit, as libca and pvxs have none.
- CA client: a server older than CA 4.8 is reached as libca reaches it: a pre-4.8 search reply is dialed at its UDP source and a pre-4.5 one at `EPICS_CA_SERVER_PORT`, a pre-4.4 claim carries the reply's sid and no name, and a pre-4.2 channel connects as its claim is sent, with the reply's type and count and, below 4.1, read and write access; a name server's reply keeps the 4.8 layout.
- CA client: a circuit takes its server's minor version from the search reply until VERSION arrives, as libca's tcpiiu does, so `CaChannel::host_minor_protocol` answers before VERSION and no request is framed for minor 0; a pre-4.3 circuit's READ_SYNC probe is not awaited, which had marked the circuit unresponsive.
- CA client: a circuit's receive watchdog starts distrusting beacons, as libca's does, so a silent circuit behind healthy beacons is probed and marked unresponsive; only an ECHO or READ_SYNC reply ends the probe, where any frame ended it and the unresponsive episode, and an answer after the probe timed out earns another probe.
- CA client: a send stalled past `EPICS_CA_CONN_TMO` marks the circuit unresponsive and probes it, with the deadline on the echo window, as C's `tcpSendWatchdog::expire` and `tcpiiu::sendTimeoutNotify` do, and reports once; the thread backend closed the circuit at the first late frame, and the async backend re-reported every CONN_TMO, taking the channels down after each recovery.
- CA client: the send watchdog spans one whole 16 KiB chunk, libca's comBuf, so a peer taking under 16 KiB per CONN_TMO no longer holds it and the echo window open forever, and the echo window restarts as a backlogged send drains, so an echo queued behind a long put is not timed out.
- CA client: a circuit's close, stall, SERVER_DISCONN, ACCESS_RIGHTS and monitor updates reach only the channels installed on that circuit, and a channel's requests go only on its own circuit, as libca walks one tcpiiu's lists; a late event from a closed circuit tore down, stalled, retired or fed the channels of its same-address successor, and a stale channel could send its sid to the successor, which after an IOC restart may serve another PV. Such a request now fails Disconnected, `put_nowait` included, and a failed dial no longer announces Disconnected.
- CA client: a circuit reports its close once, after both pumps exit, as libca joins its receive thread before destroyIIU; a panicking pump left its channels connected to a dead circuit, a reader that died before its circuit was stored left it stored dead, and a panicked dial lost its queued creates and held its key.
- CA client: a get or put racing a disconnect fails Disconnected, as `nciu::write` and `cac::disconnectAllIO` fail it, instead of waiting out its timeout, and `get_many` on a reconnected channel whose sid came back no longer fails Disconnected at once without sending.
- CA client: a subscription's recovery re-read is answered only by its own circuit; a CA_PROTO_ERROR echo or a failed READ_NOTIFY posts its status to the subscription, as `cac::readExcep` does, where the echo was dropped, and the subscription stays installed, where C drops it and it goes silent.
- CA client: `EPICS_CA_CONN_TMO` and `EPICS_CA_MAX_SEARCH_PERIOD` are read per client, as C reads them per context and per udpiiu; the first client's values held for the whole process, the TLS handshake cap included.
- CA server, PVA server: `BlockingCaServer::serve_udp_search` and `BlockingPvaServer::serve_udp_search` started on a thread inside an async runtime return an error before reading a datagram; they served under a multi-thread runtime and failed at the first datagram under a current-thread one.
- CA server, PVA server: the blocking servers' search sockets, libcom's `search_udp` sockets and the select wake pipe open close-on-exec, as `epicsSocketCreate` opens them with SOCK_CLOEXEC, so a spawned child no longer inherits and holds the port.
- CA server: a ReadOnlyField raised inside a put, as by mbboDirect's B0..B1F under closed loop, transform's A..P or RTYP, is answered ECA_PUTFAIL, as C's write_action and put-notify completion answer it; it was ECA_NOWTACCESS, which C gives only the SPC_NOMOD refusal in rsrvCheckPut.
- CA server: CLEAR_CHANNEL frees the channel's pending put callback, as C's `clear_channel_reply` does, and its reply follows any put-callback reply already made, with nothing read after the clear answered first; the blocking driver still answered the put callback on a busy record, and the async queue could answer it behind the CLEAR_CHANNEL reply.
- base: a recDynLink get's read takes its place among the target's monitor events, so a monitor delivered after it no longer discards a newer read, which had lost changes made inside MDEL; a local link whose search panicked no longer leaves recDynOut blocked forever.
- base: a DBR_STRING read of a double field seeds its precision at 6, as C `getDoubleString` seeds `get_precision`, so bo.SDLY renders "1.500000" while its CTRL precision stays 0, as do the busy, mbbiDirect, mbboDirect and histogram fields their `get_precision` leaves unset; dbtgf, gft and dbtpn read their DBR_STRING rows the same way, where bo.SDLY printed "2", a PREC=-1 ai printed "4" where `cvtDoubleToString` takes 65535, and a float field rendered through `cvtDoubleToString`.
- base: a calc input's DBR_STRING precision comes from its link's target, as C `getDoubleString` → `get_precision` → `dbGetPrecision` does, and a source whose precision links back to the reader renders "1.50" at the reader's PREC where it read "2"; inside calc H, H.A answers AI's PREC and EGU where it answered 0 and none, and a metadata link in dbCommon's INP, OUT, TSEL, SDIS or FLNK is seen from inside the record.
- base: dbtpn renders an enum's choice string and an array's first element, as C `getCallback`'s one DBR_STRING element does; it printed the index and an empty string.
- base: dbcaxr takes "*", NULL or empty as all records and lists each record's CA links and then dbcar's totals, counting local CA links, as C `dbcar` does (`dbCaTest.c:72-154`); it printed only the open-link count.
- base: proving `PvDatabase: Send` in a downstream crate no longer overflows the recursion limit; it took 101 of 128 levels.
- base: an empty record name given to a record-argument command or gft is looked up and prints "Record  not found", as C `dbNameToAddr` does, and dbd, dbc, dbs and dbp resolve it against an empty table.
- base: transform refuses a put to an input whose link is set with status 1, which pvxs reports as "Operation not permitted", as `transformRecord.c` returns 1; it returned S_db_noMod.
- base: a record type contributed by a DBD, such as std's epid, is listed by dbnr and dbl in name order and named unregistered rather than unknown, its declared fields without storage are refused as DBF_NOACCESS, dbDumpRecordType gives its RTYP and VERS with no factory, and its link classes, NOACCESS fields and DTYP list resolve from the DBD, as C's `recordTypeList` does.
- base: a Raw Soft Channel mbboDirect loaded with RVAL 5 while UDF writes 5, as softIoc R7.0.10 does, where it wrote 0; one goto-CONTINUE decision (UDF set or a failed closed-loop DOL read) skips the UDF clear, convert and stamp for mbbo and mbboDirect, as `mbboDirectRecord.c:190-192` jumps.
- base: a `\x00` in a `.db` field value or a `\000` in a restored one ends the value, as C `dbPutString`'s `strlen` and `strncpy` end it.
- base: a put to a removed simple PV with no write hook is refused with ChannelNotFound where it was acknowledged; through a gateway the client's error goes from ECA_DISCONN to ECA_PUTFAIL.
- base: a server named in EPICS_IOC_IGNORE_SERVERS, or refused by `db_register_server` for a space or a duplicate name, no longer binds a port and serves; only the listed servers init, as C `dbInitServers` runs them, and `run_ca_ioc` serves no CA unless rsrv is on the list.
- base: a bare shell's asInit starts the INP and HAG watchers, as C `asCaStart` runs for any IOC, and a CaServer or PvaServer shell script that named its ACF no longer serves with access security off; `IocBuilder::build_ioc` runs asInit after iocBuild and fails with "iocBuild: asInit Failed." when the named ACF does not load, a later asInit on an IOC that never turned access security on is refused, as `asDbLib.c:130-134` refuses it, two IOCs in one process keep their own ACF and asInit state, and storing no policy leaves access security on so the next asInit reloads.
- base: a QSRV put to an SPC_NOMOD field is refused after the ACF check with dbPut's console line and doDbPut's `errSymLookup` text, and a put that writes nothing is no longer refused; CA keeps ECA_NOWTACCESS.
- base: a put to a record attribute is refused with S_db_noMod before the DISP test, including DBR_PUT_ACKT and DBR_PUT_ACKS, as C `dbPutField` refuses it.
- base: `IocBuilder` logs a save set that fails to restore and builds on, as `IocApplication` did and as C autosave drops `reboot_restore`'s status; it failed the build.
- base: an omitted iocsh argument reads as C `cvtArg`'s zero, so asynSetTrace*'s addr is 0, modbusInterpose's linkType is TCP and NDAttrPlotConfigure's count is 0.
- base: a CA put, a DBR_PUT_ACKT/ACKS put or an alarm acknowledge writes the record the channel was opened on, as C writes `paddr->precord`, so a record deleted and re-created under the same name no longer takes the write, and a removed record refuses it with ChannelNotFound.
- base: a compress NUSE stored above NSAM through its pub field or `put_field` reads NSAM samples; FIFO underflowed and LIFO read past the ring.
- base: swait, aCalcout, sCalcout and epid post no VAL value or log event on a change to NaN, as their C `monitor()` open-codes `fabs(mlst - val) > mdel`.
- base: a breakpoint alarm is raised only in the cycle whose conversion failed, as `aiRecord.c:434-436` and `aoRecord.c:497` raise it; a Soft Channel ai cycle or a failed closed-loop DOL read on ao re-raised the last failure, and ao's IVOV re-convert now raises none. An asyn ao readback past its table raises WRITE/INVALID from the asyn adapter with RVAL and VAL untouched, as devAsynInt32 does, and base raises nothing for other device support, as devOpcua raises none.
- base: the disable check reads DISV and DISS after the SDIS read, as `dbAccess.c:566-582` does, so a PP SDIS source that writes either changes the outcome, where both were read before it; a record already in DISABLE_ALARM keeps the LINK/INVALID a failed SDIS read raised for its next enabled cycle, as C skips the NSTA/NSEV clear there.
- base: each record posts what its C `monitor()` posts, so a value C posts unchanged now arrives; posting diffed against the last value sent.
- base: on the exec backend, a task waiting on a local client channel's next connection keeps its waker, so it and its subscription are no longer dropped, which had left the subscription delivering nothing.
- base: a DBF_STRING put is measured in bytes, so a 38-character DESC plus `\xb0` is no longer refused.
- base: a local put callback frees the put-notify blocker when processing ends, as C's `putNotifyCompletion` does, so a held, unpolled completion no longer makes the next put callback wait out PUT_NOTIFY_BLOCK_TIMEOUT, and dropping one no longer frees the blocker mid-processing.
- base: each delayed record callback (calcout ODLY, bo HIGH, throttle, the histogram watchdog) restarts one timer, as C restarts its epicsTimer, where re-arms left one pending task per arm holding database references; `cancel_async_reentry` cancels as `callbackCancelDelayed` does, and an SDEL put to 0 lets a pending tick fire once, as C's `wdogInit` does, where it stopped the watchdog at once.
- base: a `.db` load may set an SPC_NOMOD field, as dbStaticLib does; a runtime put is still refused (dbAccess.c:123).
- base, sscan, mca, asyn: a direct `put_field` with a value type the field does not take returns `TypeMismatch` in longout, scanparm, mca and the asyn record, a call C has no counterpart for; USHORT, ENUM and menu fields take a Short or Long cast with `as`, so an mca menu put of -1 stores 65535, as C's PUT() cast does (dbConvert.c:96).
- libcom: dropping a CA client's search or beacon socket wakes its receive pump at once on Linux, libbsd and macOS; each waited out the pump's 200 ms read timeout on the callback band every client shares, stalling it up to 800 ms per client teardown.
- libcom: a task scheduled on a callback band during shutdown no longer strands; workers exit, and a band seals only once every queued task has run.
- libcom: `spawn_blocking` from a thread with no runtime no longer lands on the last runtime a test or `#[epics_main]` adopted, whose drop cancelled the jobs still queued, so autosave no longer fails with "Can't write .sav file".
- libcom: `install_panic_hook` posts a panic caught by `contain`, `contain_future` or a tokio task at MAJOR as contained, where every caught panic posted FATAL as a lost thread; a bare `catch_unwind` nested in a boundary no longer makes the next panic FATAL.
- libcom: a panicking errlog listener or console stream no longer stops the errlog worker, which hung exit and `errlog_flush`; the listener is removed and the console falls back to stderr, and a panic on a thread holding the errlog console or queue lock writes to stderr instead of deadlocking.
- libcom: errlog lines are no longer emitted as tracing events (target `epics_base_rs::errlog`) and reach only C's two sinks, the console and the listeners (errlog.c:790), so a foreign tracing subscriber no longer stands the console down, reformats lines, or receives errlogPrintfNoConsole or `eltc 0` lines.
- libcom: on the thread backend a parked task whose waker no one holds stays alive until it ends or is aborted, as on tokio; it was dropped at once and its handle resolved cancelled.
- libcom: a `Reactor` bound by `with_executor`, which now takes `&DedicatedExecutor`, holds a `CallbackHandle`, so a future outliving its server no longer keeps the executor alive or drops the last reference on the executor's own worker, which panicked with "Resource deadlock avoided".
- libcom: `AsyncUdpV4::recv_with_meta` and `recv_with_meta_with_drops` receive into the caller's buffer, as pvxs's udp_collector does, where they zeroed 64 KiB per interface per call and silently cut the datagram to the caller's length; a short buffer now gets the platform's `recvfrom` result, truncated on Linux and WSAEMSGSIZE on Windows.
- asyn: an INT64 or UINT64 waveform on asynInt64Array reads 64-bit elements, polled and on I/O Intr; each was cast through i32.
- asyn: an array record whose FTVL is neither the interface's signed nor its unsigned type is refused at init with LINK/INVALID and C's "field type must be SIGNED_TYPE or UNSIGNED_TYPE" line, as devAsynXXXArray refuses it; it loaded and dropped every put. A put through the unsigned FTVL C also takes, or from an INT64 or UINT64 waveform on asynInt64Array, is now written.
- asyn: an aao no longer reads the driver's array at init and boots with NORD 0 and UDF set, as devAsynXXXArray queues no init read.
- asyn: an array output processed by a driver callback takes the callback value instead of writing, with or without asyn:READBACK, as devAsynXXXArray's process does.
- asyn: an I/O Intr output on asynInt32, asynUInt32Digital, asynFloat64, asynInt64 or asynOctet without asyn:READBACK is no longer processed by driver callbacks, as C's callbackRequest refuses the outputCallback only asyn:READBACK sets; the refusal is logged once per record.
- asyn: dropping a `SyncCallbackSubscription` waits for its callback running on another thread, as C's `removeInterruptUser` waits, and returns at once from inside that callback, where C deadlocks; a released StreamDevice bus waits out its callbacks once it holds neither the record nor the core.
- asyn: a serial port opens its tty close-on-exec, so a fork+exec on another thread no longer inherits it and holds the device open past disconnect; C sets the flag by fcntl after the open.
- StreamDevice: iocRun returns once every `@init` handler has posted, so a put made right after it no longer posts ahead of the `@init` value.
- StreamDevice: a bus timeout expiring as its event or reply arrives no longer acts after the bus cancels it, as C's timer cancel waits out an expiry in progress; that wait deadlocks in C when the cancel is made holding the record.
- StreamDevice: re-arming a bus or protocol timer restarts one timer, as C restarts its epicsTimer, where each start left a task pending for its full delay; unlike C, an expiry after iocShutdown's callbackStop is refused, so no stream I/O follows shutdown.
- modbus: a slave closing its TCP connection before a whole reply fails the transaction with asynError, as C's writeRead does, so its records alarm READ instead of TIMEOUT.
- mqtt: at IOC exit the DISCONNECT goes out behind every publish queued before it, as paho appends it, and the socket shuts its write half and reads to EOF within the 3 s teardown, so a PUBACK arriving after the close no longer resets the connection, which on Windows discarded the unread DISCONNECT and sent the Will.
- mqtt: an IOC exiting with no broker session up no longer waits 3 s and prints that it did not get its DISCONNECT out, as C's `~MqttDriver` waits only while connected.
- mqtt: a JSON:STRING record reading a float field, or an object or array holding one, shows it in nlohmann's layout (`1e-07`, `1.5e+300`, `1e+20`), as C's `dump()` writes it; the digits stay Rust's shortest round-trip ones, which for about 0.7% of short decimals are shorter than Grisu2's.
- mqtt: a JSON field holding `-0` reads as the integer 0, as nlohmann's lexer reads it, so a JSON:INT record takes 0 where it kept its old value and a JSON:STRING record shows `0` where it showed `-0.0`.
- areaDetector: NDPluginPva no longer publishes a reused pool buffer's larger size as an uncompressed frame's `compressedSize`.
- areaDetector: NDPluginPva serves NTNDArray in normativeTypesCPP's shape, with descriptor, alarm, timeStamp and display in its member order; NDPluginPvxs keeps the pvxs shape.
- areaDetector: `EPICS_PV` attributes stayed Undefined because nothing in an IOC called `set_ca_client`; they now monitor on the context `ca_link_init` installs, in-process for names the IOC serves and over the CA links' client otherwise. A disconnect arrives in order as ECA_DISCONN, so a reconnect's first value lands after the Undefined, and a refused event prints C's eha.status line. Deviations: the latest database's `ca_link_init` wins, and a file read before any `ca_link_init` stays unfed.
- areaDetector: a `PARAM` attribute resolves its param once at load through the driver's `drv_user_create`, as C's paramAttribute constructor does; a refused name prints once per load and leaves the attribute unread.
- areaDetector: an NDAttributes file matches `type` exactly, so `type="const"` is refused; reads `addr` as strtol base 0, so "0x10" is 16 and "010" is 8; keeps and attaches the attributes read before a bad one, with NDAttributesXMLSyntaxError; fails an undefined macro or empty file with NDAttributesMacroError, as macExpandString does, where it loaded unexpanded; and treats a directory as an XML syntax error, not FileNotFound.
- areaDetector: FilePath, FileName, FileTemplate, NDAttributesFile and NDAttributesMacros stay bytes, as C's char * does; a non-UTF-8 byte became U+FFFD, so checkPath wrote the replaced path back, createFilePath made the replaced directory, the attributes file was not found and a Latin-1 macro reached the XML as "ï¿½", and a plugin refused a non-UTF-8 FilePath. createFilePath joins with C's delimiter.
- areaDetector: attributes, positions and NeXus files read through a libxml2-like reader. A root `<Attributes>` with attributes (ADCore's example_attributes.xml), entries inside comments or CDATA, character references, UTF-16 and BOM files, and dimensions declared after positions were misread; files libxml2 refuses no longer load, DTD ATTLIST defaults apply, and namespace prefixes resolve as libxml2 resolves them. Deviation: a BOM or UTF-16 signature decides the whole document's encoding and a declaration naming another is not applied, where libxml2 converts the first 90 bytes by the signature and the rest by the declaration.
- areaDetector: gzip NeXus templates, positions files and HDF5 layouts load, as libxml2's gzopen reads them; `file:///`, `file://localhost/` and `file:/` URIs and %-escaped names open as libxml2 opens them, and "-" is refused.
- areaDetector: a position value reads as C's stringstream does: " 3" and "4abc" load as 3 and 4, where they were dropped, and 1e400 is refused.
- areaDetector: NDFileHDF5 stores the open-time prefix of a frame that gains an axis, as C's H5Dwrite through the open-time memspace does, on the standard and SWMR paths, where it was refused; a shorter frame is refused and aborts the file, a compressed frame is checked against the open-time chunk by C's rule, and a refused frame prints C's mismatched-chunk line. SWMR no longer direct-writes a mismatched chunk or panics on a rank-4 frame.
- motor: the sim motor posts each 0.1 s step as C motorSimTask's callParamCallbacks does; status reached the record only at poller ticks, up to one step late at DMOV.
- motor: a runtime put the record refuses fails at the client with an invalid-value error, where it reported success and stored nothing: an MRES, UREV or SREV leaving no step, a non-finite OFF, ERES or RRES, a speed put leaving a non-finite speed, a DIR put whose offset would be non-finite, and a SET-mode VAL, DVAL or RVAL put while the position load is blocked, now refused before DMOV blinks. C's special stores an MRES of 0.
- motor: SPMG, LSPG, DIR, FOFF, SET, UEIP, URIP, RSTM, ACCU, RMOD, CNEN and NTM keep the raw ordinal a put stores, out of range included, as dbConvert's putDoubleEnum does, and each reader tests it as motorRecord.cc does; an out-of-range value was folded into a default, read as true when nonzero, or clamped.
- motor: retries follow motorRecord.cc: an In-Position (RMOD_I) settle pass runs the move block, so SET loads the position and a too-small error adopts the last values; a target put during that settle stays parked instead of being refused at a limit and ending the settle; DMOV clears before a retry's move block, so a too-small retry ends done instead of stuck in MIP_RETRY or with DMOV 1 under RMOD_I; a retry leg's moving callback runs do_work, so an overshoot makes an encoder retry non-preferred and a pretarget past a limit ends it; and a close-enough or RTRY 0 retry keeps only MIP_JOG_REQ, so a parked target is refused while a held jog waits.
- motor: a put during motion enters the move block, so a SYNC put during a move posts DIFF and RDIF, a DHLM put below a retry leg's target ends the retry with LVIO 1 and DMOV 1, and a home held back by the DLY wait starts after the delay; a latched SYNC is applied only at the end of do_work's chain, never a pass early, so a riding VAL put moves first, a stop during a retry or a held button keeps the latch, and a pp completion pass applies it; after a too-small retry clear, external-move detection and SYNC go by MIP, and an external move's stop syncs DVAL to the readback instead of re-sending the retry.
- motor: a held jog or home the record refuses no longer requests another forced poll; the record processes when a put read its post, as motordevCom.cc does, so a model-1 jog release stops the motor; and the callback acknowledging a busy STUP no longer runs the stopped branch motorRecord.cc skips.
- motor, sscan: the motor DLY settle delay and the sscan record's delay restart one timer per record, as C's dly_callback and dlyCallback timers do; each request spawned a task that held the record's state pending until its own delay ran out.
- motor, seq: the crates build on nightly rustc, where proving `CONTROLLERS` and seq's `Program` Send and Sync exceeded the trait solver's recursion limit.
- optics: HSC setpoints track as xiahsc.st does: a gap or center write rewrites the axis's blade setpoints and a blade write its gap and center, an idle axis's setpoints follow its readbacks, and an unchanged setpoint moves nothing; the next write moved from stale setpoints.
- optics: an HSC move past the soft limits is refused, the old setpoint is reposted, and `error` reads 15 with "H/V soft limits exceeded" in `errMsg`, where it drove the blades to a width of 1e6; the limits are each setpoint record's LOPR/HOPR, monitored as xiahsc.st does and bound at initHookAfterScanInit, so a move put before polling starts is no longer checked against 0/0. Unlike C, an accepted V move also resets `errMsg`.
- optics: the qxbpm `gain` and `gainRB` records carry sncqxbpm.st's six ranges (350 nA to 700 uA), where four wrong ranges left 70 uA and 700 uA unreachable; a gain outside them is refused.
- seq: `seq` on a second database is refused with a Fatal errlog line, "the pv system is bound to another database", where its pvs silently resolved through the first program's database.
- sseq: a DLYn of NaN, infinity or more than 2^63 ticks reads back as written, where it read -9.22e16, the x86-64 result of C's undefined `(long)` cast (aarch64 saturates); C quantizes only DLY1.
- autosave: a `create_*_set` from an `init_hook_register` callback at AfterInitialProcess, AfterCaServerInit or AfterIocBuilt lands in the build's autosave manager, where `run_shell` started a second; C keeps one save_restore task.
- autosave: record names and values keep their bytes, as C's fgets and sscanf read them: a `.req` with a non-UTF-8 line is read, a record whose name is not UTF-8 is saved, restored and verified, and a value byte such as 0xB0 restores, verifies and round-trips through a one-element array as 0xB0, where it became U+FFFD or C2 B0.
- autosave: boot, manual restore and every other `.sav` reader judge the file by C checkFile's one test, so a file boot trusts (`<END>x`, a header below V1.8, a non-UTF-8 byte) is no longer refused, and `<END>` followed by blank lines is refused.
- autosave: `.sav` lines parse as C's sscanf does: a bare name restores an empty value, the name ends at any C whitespace including a tab, lines trim by C isspace (\v counts, a no-break space does not), `<END>` matches as a prefix, and an array value is read from its first `{` with or without the `@array@` marker.
- Examples: `sim-detector`, `mini-beamline`, `xrt-beamline` and `ophyd-test-ioc` detectors run `AcquireTask::run`: they post Readout, Waiting, "Waiting for acquisition" and Aborted as simTask does, read NDArrayCounter, NumImages, NumImagesCounter and ArrayCallbacks at each readout so a mid-run write counts, wait AcquireTime and AcquirePeriod out on a refused frame for the stop, and post "Acquisition stopped" on a stop while acquiring; Acquire writes leave AcquireBusy and the status to the task.
- Examples: an infinite AcquireTime or AcquirePeriod no longer panics the `sim-detector`, `mini-beamline`, `xrt-beamline` or `ophyd-test-ioc` acquisition task, which left a stop unable to return it to Idle.
- Examples: `sim-detector` bins, reverses and fits the region as computeImage does, honouring BinX/BinY and ReverseX/Y and storing the fixes back, where it was a plain crop; posts its base Float64 params through asynPortDriver with callParamCallbacks; and reads settings fresh each frame, so writes made while acquiring are no longer dropped.
- Examples: `mini-beamline`'s hsc.template readback records get xiahsc.db's HOPR/LOPR, where they read 0/0, and its qxbpm current records have EGU A, where nA misread them by 1e9.
- Examples: `scope-ioc`'s st.cmd registers the asyn record, loads asyn1 and sets the trace I/O mask, as C's does; scopeSimulatorConfig takes C's maxPoints, 100 below 1 and 1000 when omitted; the sim task runs on its own thread under the port lock, removing 1.2–1.7 ms from each Waveform_RBV period; and an infinite, NaN or 1e20 UpdateTime no longer panics it.

## v0.35.0 — 2026-11-27

Minor release; the pinned toolchain stays at 1.99.1. Callback work
requested after scanStop no longer runs, CA link callbacks no longer
deadlock, and every PVA `pvmonitor*` callback must be `'static`.

### Breaking

- PVA client: the callback of every `PvaClient::pvmonitor*` method and of the `client_native::ops_v2::op_monitor*` functions must be `'static`, since callbacks now run on a client-owned task.
- PVA server: `PvaServerDriver::serve`, `BlockingPvaServer::serve` and `ReactorPvaServer::serve` take a `started` closure, run once every accept thread exists and letting the listeners accept only if it returns `true`, and return `io::Result<()>`.
- base: `InProcessEvents::deliver` returns `Result<(), EvDisallow>` and refuses a call made inside a subscription callback, as libca refuses `ca_pend_event` there with ECA_EVDISALLOW.
- base: `CaClientService::create_channel` takes the context's `&InProcessEvents`.
- base: `DeviceDone::complete`, `DeviceDone::reprocess` and `ProcessCallback::request` return nothing; a full callback band queues the request instead of refusing it.
- base: `DeviceSupport::set_callback_priority` and `ProcessContext::callback_priority` removed; device support and records get the record's shared `RecordBand` through `set_record_band` and read the band at each request.
- base: `Record::init_link_reads`, `Record::init_record_with_links` and `InitLinkReads` removed; a record names its init links one at a time through `Record::init_record_step`, and `init_record_own` takes the last link's `Option<LinkFetch>` and returns the next link to read.
- base: `OutTarget::dbr_field_type` is now `final_field_type`, the link's filtered type, and `element_count` splits into `no_elements` and `final_elements`, the counts before and after the link's filters.
- base: `char_view::posted_char_view`, `CharView::nul_at_count`, `dbr_delivery::apply_long_string` and `apply_long_string_mode` removed; `LongStringMode::DollarChar` keeps only `view`, `DollarView::read_request` and `PostStage::read_request` take the reader's `DbFieldType`, and `InputLinkRequest` gains `FromEarlierLinks`.
- base: `LinkCheckSpec` gains a pub `band: CheckBand` field.
- base: `ScanControl` is no longer `UnwindSafe` or `RefUnwindSafe`.
- autosave: `SaveFileContents::not_connected` and `incomplete_at` are replaced by `error_message: Option<ErrorMessageLine>`, `RestoreResult::not_connected_at_save` is an `i32`, and `RestoreResult` gains `error_message_line`.
- libcom: `runtime::background::spawn_future_after` takes an `admit` closure before the future, asked when the delay fires; a `false` cancels the task unrun.
- areaDetector: `PvAttrDbrType::publish` removed, and `PvAttrDbrType` gains `Enum`, requested as DBR_ENUM and published as `NDAttrInt16`.

### New

- CA client: `CaChannel::subscribe_with_mask_dbr_type` subscribes in a `DbrType` the caller picks, and the server converts each event to it, as `ca_create_subscription` does; the type is kept across reconnects.
- base: `QueuedSubscription` and `SubscriptionQueue` give a CA monitor a bounded queue whose drop ends the handler's wait for room, so the thread that drops it may be the queue's only reader; sscan and motor use them.
- base: `DeviceDone::reprocess_now` completes a read on the calling thread, as C devMcaAsyn's port-thread callback does, so a full callback band cannot strand it.
- base: `AsyncDbHandle::spawn_callback`, `spawn_callback_after` and `request_callback` queue callback work that a request made after scanStop does not run.
- libcom: `runtime::socket::AcceptWaker` opens and binds its wake socket when serving starts, dialling loopback for a wildcard listener, so a stop wakes a parked accept even when the process is out of descriptors.
- libcom: `runtime::time::FAR_FUTURE`, thirty years, is the one cap every runtime wait takes.
- libcom: `runtime::task::spawn_background_after_admitted` is `spawn_background_after` with an `admit` closure asked when the delay expires.
- libcom: `ScanOnceQueue::scan_once_record` and `runtime::task::background_scan_once_record` queue a record's scanOnce in C's onceQ order without ever refusing it.
- asyn: `alarm::status_to_alarm` (C `asynStatusToEpicsAlarm`), `READ_ALARM` and `WRITE_ALARM` are public and build without the `epics` feature.
- asyn: `InterruptManager::notify_admitted` delivers a value only to the receivers its `admit` closure accepts, asked once per receiver.
- build: the `debugging` profile keeps full debuginfo in `target/debugging`; `profile.dev` builds without debuginfo, as CI already did.

### Fixed

- PVA client: a `pvput` awaited beside an unpolled `pvmonitor*` future no longer times out; monitor callbacks drain on a client-owned task.
- PVA server: a start that fails leaves no listener bound or serving, and a stop before or during serve opens no search or beacon; accept, search and beacons open together once every thread exists, as pvxs's start enables them.
- PVA server: a stop wakes each parked accept through its `AcceptWaker`, so a full backlog, EMFILE or a wildcard address on Windows no longer leaves the accept parked and the port bound.
- PVA server: the blocking server no longer closes a connection after a pause in its reads, which left requests sent meanwhile unanswered; pvxs bounds only a read in progress.
- PVA: pvalink connection and open-failure lines go through errlog, as pvxs posts them, so `eltc 0` silences them and an iocLog server receives them.
- libcom: a huge timeout (`EPICS_CA_CONN_TMO=1e300`, `pvget -w 1e19`, `EPICS_CAS_BEACON_PERIOD=1e300`) no longer panics; every wait is capped at thirty years, where C caps event waits at ten and fires a huge epicsTimer delay at once.
- libcom: `wait_readable` and `wait_writable` end at their deadline; they ended up to 1 ms early, and a deadline past 24.8 days expired at 24.8 days.
- libcom: a signal during a socket wait retries with the time left, where a read timed out early and a connect failed with EINTR; C's asyn re-polls the full interval, and its connect fails there.
- libcom: a callback request no longer waits on a preempted thread growing the task pool, since the pool publishes its chunks by CAS; C allocates the queue once in `callbackInit`.
- libcom: a macro reference whose name, default or scoped definition holds an escaped `=`, `,` or `)` expands as C macCore expands it.
- asyn: a serial or IP transfer no longer times out before its deadline; the time left rounds up, so Windows `SetCommTimeouts` takes 1.5 ms as 2 ms where C truncates it to 1.
- asyn: the port takes requests in C portThread's order: a disabled device's request is passed over before any autoconnect, the request taken at a holder's release is the first eligible one and runs ahead of a due connect retry with no cancel or queue timeout able to drop it, and a Connect-priority request runs with no connect attempt, so one queued while the port was up still answers once it drops.
- asyn: `RequestCell::cancel` waits for the cell's running callback, as C `cancelRequest` does, so its caller may free what the callback uses; unlike C it does not wait on a callback the calling thread is inside.
- StreamDevice: replacing a bus through `attach_bus` after `reinit_record` no longer deadlocks; the old bus drops at the end of init, once the record is let go, and cancels its interrupts first, as AsynDriverInterface's release does.
- base: after iocShutdown's scanStop, callback work requested later is refused and work requested earlier still runs, as C's callbackStop does: seq DLYn groups, throttle, the histogram watchdog, checkLinks, dbNotify restarts, swait and sscan callbacks, motor DLY and motordevCom posts, with a delay judged at its expiry; `scan_once` refuses requests after scanStop, as dbScan does.
- base: a DeviceDone or ProcessCallback completion, an asyn record's special, a refused motor move and swait or sscan link events wait on a full callback band instead of being lost, which left the record PACT, the special draining or the move pending; C loses a full ring's `callbackRequest` and runs the others on the port or recDynLink thread.
- base: an I/O Intr wake is judged when it is sent, as C `scanIoRequest` judges it, so one sent while running still runs after a pause or stop and one sent while paused no longer runs after `run`.
- base: a record asked to scanOnce faster than the once task runs it no longer crowds out other records' requests; its waiting request absorbs the next, where C drops requests once onceQ is full.
- base: every callback request reads the record's band from PRIO when it is made, so after a PRIO put sscan, asyn, sseq, swait and I/O Intr wakes queue on the new band, as C's asynRecord and per-PRIO ioscan lists do; C's sscan, swait and sseq fix the band at init or in a PRIO special.
- base: the histogram SDEL watchdog runs on the low band as C's `wdogInit` pins it, and throttle, sseq and transform checkLinks run on PRIO's band as C sets them; only the calcouts stay low.
- base: a refused `read_begin` ends its pass with READ/INVALID and keeps VAL, as C aiRecord and devAsynInt32 do; it converted the stale RVAL and raised nothing.
- base: a CA link's network monitors arrive on a CAC-callback thread of the link's context, as libca's receive thread calls them, so on the thread backend a callback waiting for queue room (motorUtil, saveData) no longer drops values.
- base: a CA link subscribes in the caller's DBR type and the server converts, so a DBR_STRING monitor of an enum gets the state string, as seq and saveData get it from `ca_create_subscription`.
- base: a client context's monitor waits only for in-flight puts to its own record, so a put stuck in one record no longer delays monitors of others, and a context put no longer hands its record's monitor the value while still processing.
- base: CA link callbacks no longer deadlock when a put callback's completion delivers events, or when two contexts' callbacks drop or deliver each other's subscriptions, where C deadlocks on the drop; a subscription's drop waits for its running callback except inside a callback, as `db_cancel_event` waits except on its own event task, and a route's last owner no longer drops under the delivery lock, which held off every other delivery.
- base: each dbNotify restart runs in its own low-band callback, as C's `restartCheck` queues one per restart; the whole list ran in one callback ahead of other records.
- base: `CaLink::link_metadata` answers from the live connection's CTRL reply, as C's `connectionCallback` clears `gotAttributes`, so a reconnect no longer serves the old limits, units and count, and the getters answer -1 until the new reply lands.
- base: the read that opens `CaLink::enum_string`'s string monitor reports no value, as C's dbCa decides under the link lock; a first DBR_STRING event landing mid-read made it answer with one.
- base: init links are read one at a time inside init_record, as C reads them, so a PP link C skips no longer processes its target and a self-link no longer reads values from before pass 1.
- base: a record attribute such as `ai.NUM` reads as text through DBR_CHAR or DBR_UCHAR, with or without `$`, and refuses a numeric read with S_db_badDbrtype, as C's `getAttrValue` does; a DB link to one raises LINK/INVALID where it read 5.0, and a link resolved before its attribute existed reads it once added.
- base: a one-element DB link read of a bare link field is refused, as C's fast convert has no link-type row, and compress reads INP at the count `dbGetNelements` gave, so a compress whose INP names `calc.INPB` raises LINK/INVALID, as C does, where it read NaN.
- base: a DBR_CHAR or DBR_UCHAR read of a DBF_STRING field ends with its NUL at the reader's count, as C's getCharChar ends it, and a `$` link reads the zero-padded value C reads.
- base: scalcout's AA..LL keep their values when a numeric input read fails, and aSub reads no input after its SUBL read fails or names an unregistered routine, as C's fetch_values return first.
- sseq: an ABORT = 0 put during a DLYn delay no longer panics the record, an ABORT no longer starts a second sequence behind a queued DLYn fire, and ABORT and ABORTING post whenever C's asyncFinish posts them.
- sseq: a number DOLn with an empty LNKn makes no step, as C tests the link types; a `.db` DOn or STRn loads as written, and DOn takes STRn's strtod prefix, so "12abc" is 12 as with C's atof.
- sseq: a DLYn put is rounded and posted, where C rounds and posts DLY1 instead.
- sseq: DOLn and LNKn reads and writes take the link's filtered type and count, as C's `dbGetLinkDBFtype` and `dbGetNelements` give them, and DTn/LTn report the type opened at iocInit or by the link put, where C reports the unfiltered type, or -1, until checkLinks runs.
- sscan, motor: saveData and motorUtil no longer deadlock dropping a monitor whose callback waits for room in a queue only they read, where C deadlocks.
- sscan: a `.CPT` value the full queue drops under saveData_MessagePolicy 2 no longer holds back later values for cpt_wait_time; C stamps the dropped value too.
- sscan: a PV-name put waiting for its connect returns as the connect lands, where it waited to the end of that second; C polls in whole-second sleeps.
- motor: LVIO is evaluated once per pass, at the point where C's process checks the soft limits, so stopped-status passes take the check and a put riding a status pass no longer re-runs it.
- CA server: draining keeps connected clients through `EPICS_CAS_DRAIN_GRACE_SECS`, where the first accept after drain aborted every one; drain only refuses new connections.
- CA server: the blocking driver re-evaluates channel access on an ACF reload, as C's `casAccessRightsCB` does; its channels kept their old rights.
- CA server: a revoked right takes effect at once: a put checks the live access, and a monitor update posted after a revoke is refused, as C's `asCheckPut` and `read_reply`'s per-event `asCheckGet` do.
- CA server: a blocking server whose start fails shows clients nothing, joins the threads it started and no longer dials a listener that never accepted; C's start cannot fail there.
- CA server: a stop wakes each parked accept through an `AcceptWaker` opened at start and the accept loop reads the run state before every accept, as C's `req_server` does, so a full backlog or EMFILE no longer leaves the port bound.
- CA server: a put-callback reply no longer waits behind a later put still in record processing; a circuit writer task flushes completions, as rsrv's event task does.
- CA server: a circuit that only receives monitor updates is no longer closed as idle, since `EPICS_CAS_INACTIVITY_TMO` restarts on any byte read or written, and an unset or unreadable value defaults to the documented 600 s; C rsrv has no such cap.
- CA server: the blocking driver counts `bytes_in`, `bytes_out`, channels and subscriptions, which read 0 on RTEMS and realtime-ca-ioc.
- CA server, CA client: a NaN or infinite `EPICS_CAS_BEACON_PERIOD` resets to 15 s, and a NaN, infinite, zero or negative `EPICS_CA_MAX_SEARCH_PERIOD` to 300 s, as C does.
- CA client: a read or write is checked for access rights first and then answers ECA_NORDACCESS or ECA_NOWTACCESS, ECA_BADCOUNT for a bad count and ECA_BADSTR for a long string, as libca's nciu does; they answered ECA_GETFAIL or ECA_PUTFAIL, and `get_many` skipped the rights check.
- CA client: `caput-rs` prints C's "ERROR from put operation:", "ERROR occurred writing data:" and "Write callback operation timed out" lines; after a put-callback timeout it exits 1, where C exits 0.
- CA client: the repeater daemon no longer inherits a client's SCHED_FIFO, as C resets it before exec, and the in-process fallback runs as CAC-repeater at the low band, as C creates it; the spawn no longer stalls the client's runtime for about 128 ms.
- CA client: a CREATE_CHAN reply with a bad DBF type refuses and re-searches that channel, where a later subscribe panicked; libca drops the whole circuit.
- CA client: a refused channel searches again on the 10 s governor tick, as C's disconnectGovernorTimer holds it, where a beacon poke re-searched it five times a second.
- CA client: the beacon monitor binds one INADDR_ANY socket, as libca does, so caRepeater no longer reaps a live client and cuts its beacons.
- CA client: circuit keepalive builds on macOS with the thread backend and on Windows with `ca_blocking_client`.
- CA gateway: a put to a stat PV is refused with ECA_PUTFAIL, as C's gateway refuses it; it succeeded and was overwritten at the next refresh.
- areaDetector: an `EPICS_PV` attribute subscribes in C's DBR type with DBE_VALUE only and the IOC converts each event, as PVAttribute does: DBR_STRING on a CHAR array gives text, a native ENUM is `NDAttrInt16`, a change inside MDEL leaves it, and a disconnect no longer ends it; a native CHAR reads as DBR_SHORT into `NDAttrInt16`, where C's `NDAttrInt8` reads a UCHAR 200 as -56.
- areaDetector: an `EPICS_PV` attribute reads Undefined from a disconnect until the next value, written as NaN in a float HDF5 or NetCDF dataset, where C keeps the value from before the outage.
- areaDetector: an `EPICS_PV` attribute's connect, monitor and disconnect lines print on the global asyn trace mask, as C's PVAttribute prints them.
- areaDetector: NDPluginStdArrays posts each waveform as its frame is processed, with the frame's own timestamp, as C does; frames drained from the sort queue were posted late under the port's last stamp.
- areaDetector: NDPluginStdArrays charges its throttle per receiver it delivers to, as C does; unlike C, a record not accepting interrupts is not charged.
- areaDetector: the NeXus writer writes only the template's Attr nodes, in the attribute's own type on the node that holds them, and writes CONST nodes in their outtype, as NDFileNexus does; every attribute was a vlen string on the data dataset.
- areaDetector: a NeXus template that cannot be read or parsed keeps the last good one, as NDFileNexus does, where the next file fell back to the built-in layout.
- areaDetector: HDF5 chunks every frame dimension by its `HDF5_chunkSize` param and gives a multi-frame file at least one frame per chunk, raising `flushNthFrame` to `nFramesChunks`, as C's configureDims does, so a default SWMR stream flushes every frame.
- areaDetector: HDF5 fixes the chunk layout, attribute chunk and extra dims at open, so a change made mid-capture no longer fails the close and frames stay on the file's axes, and a Single file opens with no extra dims, as C opens it.
- areaDetector: `ad-plugins-rs` requires rust-hdf5 0.7.16, so a dataset written with NDFileHDF5's N-bit compression reads as values instead of failing with TypeMismatch, and each virtual dataset source converts from its own datatype.
- autosave: a `.sav` file holding any `!` line restores with WARN, as C's reboot_restore sets it whatever count the line states; `! 0` restored as OK.
- autosave: the `!` count reads as C's atoi and atol read it, at boot and on manual restore: a sign is read, an indented line at boot or `!7` on manual restore counts 0, and an out-of-range count wraps as C's does.
- autosave: a `.sav` line splits at C's isspace, so a `\v` ends the PV name as C's `%s` ends it.
- std: a "Fast Epid" record from fast_pid_control.db gets its device support, `fast_epid_device_factory`, which splits INP and DESC and connects both ports as devEpidFast.c does; unlike C, a failed connect also sets LINK/INVALID.
- build: touching a test file no longer recompiles every dependent of `epics-base-rs` or `epics-seq-rs`, whose build scripts now watch only src/, build.rs and Cargo.toml.

## v0.34.2 — 2026-11-13

Patch release; the pinned toolchain stays at 1.99.1. IOC threads run at
the bands, scheduling policy and priority inheritance C gives them, a
runtime wait wakes at its deadline instead of the next tick, and a
synchronous asyn port runs a request on its caller.

### Changed

- areaDetector: `runtime::run_thread_named(name, make_fut)` → `run_thread_named(name, priority, stack, make_fut)`, with `ThreadPriority` and `StackSizeClass` re-exported beside it; `run_thread` removed.
- asyn: a `RuntimeHook`, and so a `PortDriverBase::on_runtime` hook, takes the port's `&RuntimeConfig` after its `&PortHandle`.
- libcom, base: the `linux-rt` feature is removed; `runtime::sync::PriorityInheritanceMutex` is a `PTHREAD_PRIO_INHERIT` mutex on Linux in every build, as on RTEMS. A build that names the feature must drop it.

### New

- libcom: `runtime::task::ioc_runtime_builder` builds the IOC runtime, whose threads start at C's CAS-client band; `#[epics_main]` uses it and accepts `worker_threads = N`.

### Fixed

- libcom: an `#[epics_main]` IOC's runtime threads run at CAServerLow, the band C serves each CA client at, where they ran time-shared.
- libcom: a CA worker holding a lockset no longer stalls the scan thread waiting on it, since every Linux mutex has priority inheritance, as C's osdMutex does.
- libcom: a runtime thread's timed wait wakes at its deadline; tokio's timer wheel and the epoll timeout each rounded it up to the next millisecond, so a 0.93 ms sleep lasted 2.0 ms.
- libcom: on Windows a wait runs on a high-resolution timer, as C's osdEvent does, where it ended on the 15.6 ms system tick.
- libcom: on macOS IOC threads run under SCHED_FIFO, as C's osdThread runs them there.
- asyn: a synchronous port runs a request on its caller, as C's `queueRequest` does; the hand-off to the port's actor added up to 5 ms per request under CPU contention.
- asyn: a synchronous port makes no autoconnect attempt after registration, re-enable or a waived request; C creates no port thread for it to make one.
- areaDetector: driver threads and the queued-array-count updater run at the priority and stack size C creates them with.
- areaDetector: `ad-plugins-rs` requires rust-hdf5 0.7.13, so the SWMR writer appends past chunk index 131,059, where 0.7.9 refused, and a live reader never finds an index entry for a chunk the file does not hold yet.
- base: a network CA link opens only after `dbCaRun`, as C's `dbCaTask` does, so a link to a name this IOC serves no longer misses and waits out the client's 10 s first retry.
- base: a CA link's local events are delivered on a CAC-event thread of the link's context, as C's `db_start_events` delivers them; on a shared runtime worker a CP link's hand-off lagged by 5.6 ms at p99 under CPU load, against 0.06 ms in C.
- base, std: a put that re-points a calcout, acalcout, scalcout, sseq, transform or throttle link posts the link's status before the put returns, as C's `special()` does; it was posted later from the record-init task.
- CA gateway: a dead first life's monitor is dropped when that life ends; a death landing between the value and property tasks' check of it and their first wait kept it held, and the channel re-installed it on reconnect ahead of the revival.
- Examples: `sim-detector` computes frames in the pixel type, as C simDetector does: integer pixels wrap and casts truncate, where the f64 round trip gave other pixels for every integer type.
- Examples: the detector examples read their config under one hold of the port, as C's simTask reads it under one lock; about 40 round trips kept Acquire busy for 14 ms and a write between two reads could tear the snapshot.

## v0.34.1 — 2026-11-07

Patch release; the pinned toolchain stays at 1.99.1. A get after a waited
CA or PVA put reads the value put: the put's reply now follows the monitor
updates it caused, in the server and in the client.

### Changed

- base: `event_queue::CircuitEvent` gains a `Reply` variant, which an `EventUser` queues with `post_reply` behind the updates already queued and releases with `close_replies`; a `match` on `CircuitEvent` without a wildcard arm needs the new arm. `ReplyHold` is what the reply holds until it is sent.
- PVA client: `ServerConn::register_ioid_twoshot`, `register_ioid_stream` and `register_ioid_reusable` deliver a `Reply` instead of a `Frame`; `Reply::settle` returns the frame once the monitor frames read before it have reached their subscriptions.

### New

- CA client: `CaChannel::subscribe_callback` calls its callback on the client coordinator as each update is read, so the callbacks of every subscription run in wire order and before the reply read after them, as libca runs them. It returns a `CallbackMonitor`; dropping it unsubscribes. The callback must return promptly, since the coordinator waits for it.
- base: `PvDatabase::events_delivered` resolves once every database event drain has delivered what was queued on it before the call (C `db_post_extra_labor`).

### Fixed

- CA server: a record's WRITE_NOTIFY reply is sent from the event consumer behind the record's updates, as rsrv sends it.
- CA client: a get or put reply settles after the monitor callbacks for the updates read before it, as libca runs it.
- PVA server: an op reply is written after the updates posted before it, and a QSRV put replies only after the record and group monitor updates it posted have been delivered; C pvxs still races here.
- PVA client: an op reply settles after the monitor frames read before it.
- PVA client: the monitor callbacks of all subscriptions on one connection run one at a time in wire order, as on pvxs's client loop; a slow callback now delays the other subscriptions' callbacks on that connection.

## v0.34.0 — 2026-11-05

Minor release; the pinned toolchain stays at 1.99.1. The motor record
refuses non-finite and overflowing puts and loads, and its field groups
are read-only outside the crate. A PVA client can send a put and await
its completion separately.

### Breaking

- CA client: `CaDiagnostics::dropped_monitors`, `DiagnosticsSnapshot::dropped_monitors` and the `ca_client_dropped_monitors_total` and `ca_client_monitor_error_drops_total` metrics removed; a full monitor queue coalesces, and an event for a dropped `MonitorHandle` now cancels the subscription instead of counting a drop.
- motor: `MotorRecord`'s field groups (`pos`, `conv`, `vel`, `retry`, `limits`, `ctrl`, `stat`, `pid`, `disp`, `timing`, `internal`, `links`, `alarm`) are crate-private; read them through the getters of the same name, and write a field through `put_field`.
- PVA: `pvdata::encode::TypeCache` maps a slot to `CachedType`, the `FieldDesc` with its tree height and node count, instead of a bare `FieldDesc`.

### New

- PVA: `PutOp::send` and `send_fields_typed` return once DATA is queued and `PutSent::wait` awaits the completion; `PvaClient::pvput_begin_unbounded` is public, its put bounded by no client timeout.
- Examples: `qsrv-ioc` serves ophyd-async's NTTable and NTNDArray group PVs (`DEMO:table`, `DEMO:ntndarray`) and builds group PVs from `info(Q:group)` tags too; `sim-detector` gains a second HDF5 plugin, HDF2.

### Fixed

- PVA: a type-cache `0xFE` reference is bounded by tree depth and node count, so nesting reached through the cache no longer escapes the decoder's depth guard.
- PVA: a scalar, array or text put into a structure field is refused as pvxs `Value::copyIn` refuses it; it used to zero an NTEnum's index.
- CA client: a subscribe cancelled before it built its `MonitorHandle` no longer stays on the server.
- motor: a NaN, infinite or overflowing MRES, UREV, SREV, ERES, RRES, speed, acceleration or offset put is dropped, and such a load takes the field default or the readback, where C stores it unchecked; a move whose step count does not fit an `i32` is refused.
- motor: a too-small move restores DMOV in its own pass, as C does, so a DMOV get after the put callback reads 1; devMotorAsyn's failed-init arm runs init_record's readback tail.
- optics: `xia_slit.st`'s unreachable `comm_error` state is gone, and with it the snc warning on every build.
- Every crate builds and documents without warnings in its own empty feature selection (`epics-ca-rs` without `client-core` did not build), and CI checks it.

## v0.33.0 — 2026-10-29

Minor release; the pinned toolchain stays at 1.99.1. VxWorks is no
longer a target. asyn's ipSNCServer, mca's SIS38XX_SNL and motorUtil
are ported, and pvalink moves into `epics-pva-rs`.

### Breaking

- VxWorks is no longer a target: `epics_embedded_target` is RTEMS alone, and `scripts/vxworks-check.sh` and the `embedded-image.sh vxworks` image are gone.
- libcom: `worker_pool::ObjectArenaExhausted` removed, with the per-thread VxWorks reservation overhead and mutex-object gate it reported.
- `epics-rtems-boot`: `stats::register_task` and the VxWorks stats backend removed.
- libcom: `runtime::socket::poll_ready(socket, want, ms: i32)` → `poll_ready(socket, want, timeout: Option<Duration>)`, `None` waiting forever and a positive timeout polling at least 1 ms.
- `epics-snc-rs` is folded into `epics-seq-rs` as `epics_seq_rs::snc` under feature `snc`, with the `snc-rs` binary; the run-time is the default feature `runtime`. A build script takes `epics-seq-rs = { default-features = false, features = ["snc"] }` and calls `epics_seq_rs::snc::build::compile_dir`.
- Record links: `ca://x` and `pva://x` are CA PV names handed to the CA link verbatim, as C's dbParseLink has no URL scheme; a PVA link is `{pva:...}`.
- `Record`: `delayed_callback_fire(pact)` → `delayed_callback_fire(callback, pact)` beside `ProcessAction::DelayedCallbackAfter(Duration, DelayedCallback)`; `set_out_link_write_status(field, value, failed: bool)` → `(field, value, status: DbResult, dpvt: &Dpvt)`; `input_link_failure_is_inert` removed; `OutTarget::field_type` → `Option<DbfCode>` and its `constant_type`, `is_ca_link` and `puts_as_string` removed; `seed_input_links(pairs)` → `seed_input_links(pairs, SeedGuard)`.
- Links: `ParsedLink::link_type_after_init(raw, ftype)` → `link_type_after_init()`; `ParsedLink::is_db`, `LinkType::Empty`, `link_field_type` and `LinkMetadata::enum_choices` removed; `LinkMetadata::from_ca_attributes` drops `labels`; `ClientMonitor` → `ClientSubscription` and `InProcessChannel::subscribe` returns `InProcessSubscription`, every callback of a `CaClientContext` running on its one event context (`events()`); `InProcessChannel::put_callback` takes an `issued` closure whose result it returns.
- `AsyncDbHandle`: `db_get`, `get_dbr_string` and `name_to_dbaddr` take `Option<OwnRecord<'_>>` for the `(&[u8], &dyn Record)` pair; `has_pv(name, held)` → `has_pv(name)`; `link_target_field_type`, `parsed_link_target_field_type` and `DbAddr::field_type` → `DbfCode`.
- base `char_view`: `plain_re_view`, `PvaDollar::of` and the free `channel_field_type` (now `ChannelAddr::channel_field_type`) removed; `pvxs_form_string(inst, field, view: Option<&CharView>, dollar)` → `pvxs_form_string(field, q_form, view: Option<&CharAddr>, dollar)`; `DollarView::of_text_channel(view, final_elements)` → `of_text_channel(view: Option<&CharAddr>, no_elements, filters)`.
- base: `FilterChain::apply_to_read_value` and `apply_to_event_value` removed, `apply_to_read_log` added; `SubscriptionFilter::final_field_type` removed, `log_type` added; `calc::seed_random_from_time` and `snapshot::apply_nsec_mask` removed; `link_status::post_link_status` returns `Option<i16>` and `LinkCheckTail::pass(statuses: &[i16])` → `pass(db_links: u64)`.
- asyn: `port::OctetWriteRule` returns `AsynResult<()>`; `CallbacksGate::open` takes a `SectionScope`; `SyncIOHandle::timeout()` → `Option<Duration>`, `None` for `waiting_forever`.
- areaDetector arrays: `NDDataBuffer` enum → untyped struct read through `view()`/`view_mut()` (`NDDataView`/`NDDataViewMut`) or `as_slice::<T>()` and built by `from_vec`/`from_slice`; `NDArray`'s `data` and `data_size` fields → `data()`, `data_mut() -> NDDataMut`, `data_size()`; `DriverArray` is no longer `DerefMut` (`fill() -> NDArrayMut`) and `PersistentArray::refill` returns `NDArrayMut`; `NDArrayPool::alloc_with`, `DriverPool::alloc_with`, `color::convert_data_type_into` and `convert::convert_type_into` removed; `NDDataBuffer::copy_from` is crate-private.
- areaDetector attributes: `ADDriverBase::attach_attributes`, `DriverAttributes::attach` and `ArrayOwner::get_attributes` take `&mut NDAttributeList` for `&mut NDArray`; `DriverAttributes::param_reads` and `update_with` fill a caller's `&mut ParamReads` / `&mut NDAttributeList`; `ArrayOwner::evaluate_attributes_blocking(Vec)` → `get_attributes_blocking(&mut list, &[PendingParam]) -> bool` and `param_reads_blocking(Vec) -> Option` → `param_reads_blocking(&[PendingParam], &mut ParamReads) -> bool`; `ArrayOwner::persistent`/`refill` and `NDArrayDriverBase::update_time_stamps` hand `PersistentArrayMut`/`NDArrayMut`; `AttributeView::evaluate` → `with_evaluated(f)`.
- areaDetector plugins: `NDFileWriter::read_file()` → `read_file(&NDArrayPool)` and `set_plugin_attributes(NDAttributeList)` → `set_plugin_attributes(&NDAttributeList)`; `ProcessResult::output_arrays` `Vec` → `Frame` (`SmallVec<[_; 1]>`) and `ProcessResult::arrays` takes `impl Into<Frame<_>>`; `NDArrayOutput::publish` and `ArrayPublisher::publish` return `()`; `WriteVerdict::succeed` removed, a refused write staying refused; `FilePluginController::delete_driver_file` removed, DeleteDriverFile being read live.
- CA client: `CaChannel::get()`, `CaChannel::put(&EpicsValue)`, `CaChannel::get_many` and `CaClient::get_many` removed, every awaitable get and put taking a bound (`get_with_timeout`, `put_with_timeout`); `get_with_dbr_type`, `get_with_metadata`, `get_with_metadata_count`, `put_string` and `put_string_array` take `timeout: Duration`.
- `epics-bridge-rs`: `UpstreamManager::get(name)` → `get(name, timeout)`; `qsrv::pvif::snapshot_to_nt_scalar`, `snapshot_to_nt_enum`, `snapshot_to_nt_scalar_array` and `snapshot_to_pv_structure` take `nsec_mask: u64`; `MemberChannel::value_in` removed.
- PVA: `server::run_pva_ioc(IocRunConfig)` is private, `run_pva_ioc_app(app)` the entry; `iocsh::pvxs_base_registrar_with_enable2` removed, `qsrv2_enabled` added; `channel_shape::channel_final_elements` removed and `ChannelShape`/`ChannelValue::of_channel`/`of_record_channel` → `of_addr(&ChannelAddr, ..)`; `PvaServerDriver::serve_udp_search` removed and `SearchSockets`'s `v4`/`v6` fields private.
- sequencer: `c::strcpy`, `strncpy`, `strcat` and `sprintf` take `impl CDst` for `&impl Place<B>`; `c::Scanned` is libcom's opaque `runtime::scanf::Scanned`, its `Int`/`UInt`/`Double`/`Str`/`Chars` variants gone; `types::CharPtr` `Option<Arc<[u8]>>` → `var::Ptr<c_char>`; `var::Indexed` requires `elems` and `elems_mut`; `EventGate::run`, `stop` and `call` removed and `PvVar::monitor_on` drops its `gate`.
- libcom: `task::interval`, `task::interval_background`, `background::timer_sleep::interval`, the gateway's `cleanup_interval` / `ChannelCache::new` / `DEFAULT_CLEANUP_INTERVAL`, PVA's `BEACON_CLEAN_INTERVAL` and `util::Timer::periodic` take `task::Period`, a non-zero `Duration`, for `Duration`.
- asyn interfaces: `Capability`, `octet_transport_capabilities`, `PortHandle::set_interfaces` and `InterfaceMask::UNMIGRATED_*` removed, `InterfaceMask::capabilities()` → `interfaces()` / `has(iface)`, `InterruptManager::with_sources(sources)` → `with_masks(interfaces, sources)`; `SyncIOHandle::from_handle` refuses an interface the port lacks.
- asyn: `MotorStatus` drops the `position`, `encoder_position` and `velocity` fields for `readbacks: Readbacks`; read them with the getters and write them with `set_*`/`with_*`, because a poll defines only the readbacks it set. `StatusWrite` gains `Velocity`, which breaks exhaustive matches.
- motor: `Model1Motor` no longer extends `AsynMotor`; it is `Send + Sync` with its own `poll`, `poll_failure` and `update_delay`, and a model-1 driver registers through `register_model1_device_disabling_ntm` where C's device support clears NTM.
- StreamDevice: `cstr::c_sscanf_hex(s, width)` → `c_sscanf_hex(s)`.

### New

- asyn-rs `snl::ip_snc_server` (testIPServer's `ipSNCServer.st`, `register_test_ip_server_dbd`); mca-rs `snl::sis38xx_snl` (`SIS38XX_SNL.st`, `register_sis38xx_dbd`).
- motor-rs `motor_util`: `motorUtilInit`, `listMovingMotors` and `printChIDlist`; `MOTOR_DIR`, whose `db/` holds motorApp/Db.
- `epics_pva_rs::pvalink`, the `{pva:}` link that `run_pva_ioc_app` and `pvxs_ioc_builder` register as `pva` (`epics_bridge_rs::pvalink` re-exports it), and `epics_pva_rs::epics_convert`.
- libcom `runtime::scanf`: glibc 2.43's `sscanf`, which every sscanf in the workspace goes through.
- libcom `runtime::task`: `Period`, `Sleep` (`until`, `reset`), `spawn_background_after`, `requeue_background` and `event_wait_timeout`, which clamps a seconds value as `epicsEventWaitWithTimeout` does.
- areaDetector: `WiringRegistry::set_multi_device`, the `ASYN_MULTIDEVICE` flag alone deciding whether a subscription's address selects an output.
- `IocApplication::run_outcome` → `RunOutcome::{Served, NeverInitialised}`; asyn `SyncIOHandle::waiting_forever`, C's negative timeout.
- sequencer: `var::Ptr` (C's `T *`), `Field`, `View` and `UnionBytes`; `arith`, C's usual arithmetic conversions; `c::malloc`, `strchr`, `strstr`, `epicsStrtok_r`, `atol`, `epicsSnprintf` and `truth`; `StateSet::database`.

### Fixed

- pvalink: a channel has one put, ended at `Connection::down`; there is no 5 s client deadline, and a plain write returns at put start.

### Highlights

- An `NDDataBuffer` is untyped storage in 8-byte-aligned chunks, so a pooled buffer serves any element type, and a recycled array keeps its dims and attribute storage on `NDArrayPool`'s free list.
- `par_util` runs one rayon pool per L3 domain, entered only where `pool_wins` says the split beats the serial time.
- JPEG decodes in place with zune-jpeg, and `file_tiff` decode reads as libtiff 4.0.6 does, BigTIFF and big-endian included.

## v0.32.0 — 2026-10-22

Minor release; the pinned toolchain moves 1.99.0 → 1.99.1. The record
cycle, CA, PVA and asyn follow C and pvxs; sscan, StreamDevice and the
sequencer are ported.

### Breaking

- `IocApplication::register_link_set_installer` → `register_link_type(key, installer)`, one link set per JSON link type per database.
- `DeviceSupport`: `WriteCompletion` → `DeviceDone`, which also completes `read_begin`; `add_record(&str)` → `add_record(&mut dyn Record)`; `DeviceInitOutcome::Live` → `Ok(DeviceUdf)` / `DoNotConvert(DeviceUdf)`.
- `Record`: `restamps_time_after_completion`, `stamps_after_write` and `alarms_before_stamp` → `stamp_point()`; `processes_after_put(field)` → `processes_after_put(field, pp)`.
- `CommonFields::time` and `general_time::get_current`: `SystemTime` → `WallTime`; the process-wide `scan_pause`/`scan_run`/`scan_stop` → each database's own interruptAccept gate.
- `RecordInstance::invalidate_metadata_cache` removed, CTRL metadata being read from the fields each time; `PvDatabase::find_pv` and `all_record_names` are no longer async.
- CA client: `CaChannel::on_connection_change`, `on_access_rights_change` and `EventWatcher` → `create_channel_with_events`; CA names are bytes.
- asyn ports: built under a `PortClaim` (`claim_port_driver`, `create_port_runtime(&claim, ..)`, `claim.publish`) that `PortManager::register_port` takes; `PortDriverBase::new`/`new_exact_flags` and `ADDriverBase::new` take C's interface and interrupt masks, and `ADDriverBase::new` no sensor size.
- asyn octet reads: `PortDriver::read_octet`/`io_read_octet` `AsynResult<usize>` → `OctetReadResult` and `SyncIO::read_octet`/`write_read` → `OctetRead`, the bytes beside the status; `io_read_octet_eom` and `PartialOctetRead` removed.
- asyn params: `ParamList`'s value accessors are crate-private, the `*_strict` getters are gone, an unset `get_*_param` → `ParamUndefined`; per-parameter stamps → the port's `update_time_stamp`/`get_time_stamp`/`set_time_stamp`.
- asyn: the `*_blocking` helpers are gone; `subscribe_async` tokio broadcast → per-subscriber ring; `PortDriver::get_option(key)` → `get_option(user, key)`; `AxisRuntime` and `AsynOctet` removed.
- motor: `AsynMotor::poll(user) -> MotorStatus` → `poll(user, &mut MotorStatus)` plus a required `poll_failure()`; `MotorPollLoop::run().await` → `start()`.
- areaDetector: `NDPluginProcess` must declare `INTERFACE_MASK` and `INTERRUPT_MASK`, and `max_addr()` replaces `create_plugin_runtime_multi_addr`; `prepare_array(Arc<NDArray>)` → `prepare_array(DriverArray) -> PublishedArray`; `ADDriver::set_shutter` returns `()`.
- autosave: `AutosaveBuilder::add_set(cfg)` → `add_set(cfg, SaveStrategy)`; `restore_from_file(db, path)` → `restore_from_file(db, path, RestorePass)`; `CompatMode` and `autosave::iocsh` removed.
- libcom: `PriorityInheritanceMutex` is the movable form, `PinnedPriorityInheritanceMutex` beside it; `InterruptGate::on_open` callbacks return `EdgeDone`; `scan_once(cb)` → `scan_once(name, cb)`; calc's `cvt::fmt_*` and `strtod` → `cfmt::CFloat` and `runtime::stdlib::strtod`.
- PVA: `PvaClient`'s `pvput_get*`, `pvget_get`/`pvget_put`, `pvprocess*` and `pvarray_*` removed, as a pvxs 1.5.3 server answers none of them; `config::env`'s list readers and `PvaServerConfig::with_env` return `Result`; `epics-bridge-rs` drops `run_ca_pva_qsrv_ioc`, `BridgeMonitor`, `qsrv::PvaPvHandle` and `install_pvalink`.

### New

- `sscan-rs`: synApps sscan R2-12, with the sscan and scanparm records, saveData's MDA writer and `scanProg.st`.
- `epics-stream-rs` (imported as `stream_rs`; `stream-rs` is taken on crates.io): StreamDevice, with PCRE 8.45 ported to Rust for `%/regexp/`.
- `epics_base_rs::server::rec_dyn_link`: recDynLink, which sscan's and swait's links run on.
- `epics-snc-rs` and `epics-seq-rs`: the sequencer R2-2-9, snc at build time and seq at run time, so an unchanged upstream .st builds from `build.rs`; std's delayDo and femto, optics' twelve programs, sscan's `scanProg.st` and usb-ctr's `USBCTR_SNL.st` now run on it.

### Highlights

- A monitored 2001-record IOC under SCHED_FIFO on PREEMPT_RT wakes late as often as C softIoc: over 35 interleaved 60 s rounds the late-wake count and p99 match C's.
- `PvDatabase::new` resolves a CA, CP or CPP link to a local record with no network, as C keeps dbCa in base; the `ca` link set adds only libca's network half.
- An asyn port registers as `asynPortDriver` registers it: the name is claimed before the driver is built, and a constructor that fails after that leaves a registered, disabled port.
- IOC threads ask for SCHED_FIFO by default under `EPICS_ALLOW_POSIX_THREAD_PRIORITY_SCHEDULING` (unset means YES), and fall back silently where the process may not.

## v0.31.0 — 2026-10-06

Minor release. **The pinned toolchain moves 1.94.0 -> 1.99.0**, which
every consumer inherits: `rust-hdf5` 0.7.2's zstd backend calls
`std::hint::cold_path`, stable since 1.98. The breaking changes:
`EpicsValue`'s twelve array variants carry `SharedArray<T>` (new,
`epics-libcom-rs`) and `TypedScalarArray`'s carry `pvdata::PvArray<T>`;
`NDPluginProcess::process_array` takes `&Arc<NDArray>`;
`NDGatherConfigure` takes `maxPorts`; and the eight example IOC binaries
are kebab-case. `epics-rs` gains an `mca` feature.

### areaDetector: one shared buffer, SIMD kernels

An array payload is shared rather than copied end to end — `EpicsValue`
and `TypedScalarArray` over one buffer, CA and PVA serving it at a fixed
stride, plugins handed the frame's `Arc`, and every plugin output
allocated from the pool it returns to on drop. The kernels run on
`fearless_simd` lanes behind a `simd` feature (on by default, forwarded
from `ad-plugins-rs` to `ad-core-rs`): colour conversion and demosaic,
the rotating transforms, binning, `apply_element_ops`/`run_filter`,
bitshuffle, the FFT row packing, and stats.

### A periodic pass processed by a shared helper pool

C's `scanParallelThreads` arrives: one leader per SCAN rate hands its
record list to a pool of helpers, so a rate whose pass does not fit in
one thread no longer over-runs. The count is an iocsh var, defaulting to
eight and capped at CPUs - 1 the way C's zero arm caps it; slower rates
take a cap rather than a pinned reserve.

### Callback bands

The band's submission path comes off a mutex: its queue is taken whole,
its slot supply is its bound, and the ring decides a full band instead
of an overflow latch. A worker is woken out of its own sleep rather than
out of another signaller's claim. `errlog`'s message queue and the three
convergence locks gain priority inheritance, and `epicsEvent` gains the
PI-guarded half `epicsMutex` already had.

### netCDF-4 through rust-hdf5

`NDFileNetCDF` wrote netCDF-3 one `write(2)` per element, 45x slower
than `file_hdf5`; it now writes the netCDF-4 HDF5 container, whose full
type set also keeps UInt8 and the 64-bit integers intact. Dimensions are
named with `attach_scale`, and the `netcdf3` dependency is gone.

### errlog

`errlogSetConsole` is ported: `pvt.console` and `pvt.ttyConsole` have
one owner behind a lock the writer holds across the write, which is the
guarantee C spends an `errlogSequence()` to get. `ConsoleSubscriber`'s
own lines go to that console, so an application that redirects errlog to
a file no longer gets the CA and PVA diagnostics on stderr. The worker
is a `MandatoryThread`.

## v0.30.2 — 2026-09-23

Patch release. Six fixes, two of them to `universal_asyn_factory`. A
waveform with `DTYP asynXxxArrayOut` and an `@asyn` INP link is an
output, as C binds every `asynXxxArrayWfOut` dset to `&pwf->inp` with
`isOutput=1`; only the two asynOctet write DTYPs were admitted that way,
so a measComp `WaveGen<n>UserWF` was read instead of written. The factory
binds only a (record type, DTYP) pair asyn's `.dbd` declares, the refusal
C makes at db load, where a `calcout` with `DTYP asynInt32` loaded, computed
OVAL and wrote nothing; `DeviceSupportContext` gains `record_type`.
`DeviceSupport::write_begin` returns `WriteStart`, one variant per
outcome, where `Ok(None)` meant both "done synchronously" and "done, skip
the completion". `asynSetTrace*` on a named port write that port's own
trace, not the manager's. `PortServices::new()` builds its own trace and
exception managers; `PortManager::with_trace_manager` is gone.
Workspace, the 18 dependency pins and the `epics-bridge-rs` `epics-pva-rs`
pin move to 0.30.2 in lockstep.

## v0.30.1 — 2026-09-22

Patch release. Seven defects filed against 0.30.0, none introduced by it.
A failed async device write ends its cycle in `WRITE_ALARM`/`INVALID`; the
completion task dropped the outcome of `WriteCompletion::wait`.
`create_monitor_set` after `iocInit` adds a running set to the autosave
manager, as C `create_data_set` does, instead of queuing a definition
nothing reads. A plain `SCAN="I/O Intr"` record rings every driver
callback, overflow counted, where a mailbox kept the latest value per
process. `connectDevice` creates the device on a multi-device port, so its
trace masks and enable state exist before the first request.
`register_port` publishes the trace the driver was bound to, taken from
the `PortHandle`, so `asynSetTraceMask` sets the mask the driver reads;
`PortHandle::new` and `register_port(name, handle)` drop the separate
trace argument. The request path prints C's trace lines: `portThread`'s
FLOW callback line, `asynPortDriver`'s TRACEIO_DRIVER write lines and
device support's TRACEIO_DEVICE process lines, a failing scan reported at
TRACE_ERROR once per status change. `register_asyn_device_support`
registers the asyn iocsh commands on `PortManager::global()`, the way
loading `asyn.dbd` runs `asynRegister`, so an IOC with asyn device support
has `asynSetTraceMask` and `drvAsynIPPortConfigure` without a port manager
of its own. Workspace, the 18 dependency pins and the `epics-bridge-rs`
`epics-pva-rs` pin move to 0.30.1 in lockstep.

## v0.30.0 — 2026-09-21

Minor release. Workspace 0.29.3 -> 0.30.0; the 18
`[workspace.dependencies]` pins and the hand-written `epics-pva-rs` pin
in `epics-bridge-rs` move in lockstep. The breaking changes:
`PvDatabase::get_record` and `get_record_no_resolve` return
`Arc<RecordCell>` rather than `Arc<RwLock<RecordInstance>>`;
`CommonFields::amsg` and `namsg` are `SparseText`, `bkpt` is `BkptFlag`
and `dtyp` is `Dtyp`; `ProcessContext<'a>` carries a lifetime and drops
`tsel` and `changed_fields`; `NDArrayDriverBase::attributes` and
`attr_functions` fold into one `DriverAttributes`. macLib moves to
`epics_libcom_rs::runtime::mac_lib`, with every name re-exported at its
old `epics-base-rs` path.

### Readiness poller and the PVA reactor driver

One poll thread owns a libevent-style changelist over select(2) (kqueue
on RTEMS behind `EPICS_RTEMS_KQUEUE`), `ReadyStream` splits into a reader
and a writer half, and `epics-pva-rs` gains a reactor server driver on it
that is the default on unix; `EPICS_PVA_RS_DRIVER=blocking` keeps the
thread-per-connection driver. The poller is select over raw fds, so
Windows keeps the tokio reactor and refuses `reactor` like any unknown
name. In the blocking pumps the wait owns every park on every target:
Windows never returns a `recv` parked on a socket another thread shut
down, so its socket timeout is armed to at most 100 ms and a shutdown is
seen on the next call, which lets the nine tests gated on the POSIX wake
run there.

### Allocation-free process cycle

The type-static questions a cycle asked the record vtable every pass
(dispatch, input, output, alarm and monitor gates) are settled once in
`ProcessPlan`; one `DataGuard` spans the cycle body, `monitor()` has one
owner in `RecordInstance::monitor_cycle`, the cycle marker is a stack,
and the snapshot, actions and alarm posts travel inline instead of in
`Vec`s. A record's alias, input link texts, multi-input list and lock set
are read once per cycle; each multi-input link's parse and target are
cached in `LinkTargetHandle` and the fetch lands through
`Record::put_slot_f64`. On 2000 calc records at 10 Hz a process cycle
costs 0.65 us of CPU where v0.29.3 spent 7.7 us, against 0.40 us for C
softIoc on the same box. `remove_record` releases every link target
handle, a post-iocInit record's lock set is minted in `Registry::adopt`,
and no lock set is taken under the records-map read guard.

### areaDetector and asyn

`DriverAttributes` (the list, the function registry and the CA monitors)
is owned by `NDArrayDriverBase` and `ADDriverBase` alike, so a detector
driver on `ADDriverBase` can load an attributes file at all;
`DriverAttributes::read_file` expands `NDAttributesMacros` as C
`readNDAttributesFile` does. `PortHandle::with_driver` runs a closure
against the concrete driver outside the actor, where C takes
`lock()`/`unlock()`, which is why `PortDriver` gains `Any` as a
supertrait. `PortDriverBase::do_callbacks_enum` publishes an enum table
for a parameter of any type, and `asynReport` walks the manager's port
list so a hand-registered port prints. A waveform VAL put lands in the
allocated buffer as C copies into `bptr` (a 50M-element image waveform
no longer pays O(NELM) per frame), and an NELM change keeps USHORT and
ULONG elements. `Task::enqueue` no longer takes a callback-ring slot: the
asyn boot flush overflowed the 2000-slot ring about one boot in six and
left I/O Intr records permanently without updates.

## v0.29.3 — 2026-09-16

Patch release. A record's monitor state advances on every value-class post
now, whether or not the field has a subscriber: C `db_post_events` on an
empty `mlis` still leaves `monitor()`'s state advanced, so a move that
finished with no `.DMOV` monitor left `last_posted` holding the move-start
0, and the next subscriber's 1→0 transition compared equal and was
dropped — ophyd `EpicsMotor.mv` never returned. The same pass also stops
change-detecting the deadband field against `last_posted`, which
`deadband_post` never advances: `collect_notify_posts` routes motor RBV
through `value_include_classes`/`deadband_post`, as C `monitor()` does on
the move-start pass (motorRecord.cc:1507, :3468-3507), so a move start no
longer re-posts the previous readback and MLST tracks the readback rather
than the setpoint. A PVA test that asserted a fixed reply order for
concurrent CREATE_CHANNEL resolution matches by cid instead, and the
README links repics and drops the "No C dependencies. No libca. No
libCom." tagline, which the `epics-ca-rs` and `epics-libcom-rs` crates
contradict.

## v0.29.2 — 2026-09-15

Patch release. SNL programs start through `spawn_program`, which awaits
`PvDatabase::wait_for_pini` at the one spawn site, instead of each
program sleeping 3 s in `run()`. A C seq program runs no state until its
PVs connect, which needs rsrv and so iocRun, after initialProcess; the
sleep raced iocInit, so `kohzuCtl` read the unprocessed lattice with
`two_d = 0` and PINI then overwrote its write. The `libc` patch pin
moves off the retired `physwkim` fork to upstream `rust-lang/libc`,
where the RTEMS socket-layout and scalar-width fixes landed as
157b50eeb and f93cde7fd; VxWorks needs nothing from the pin any more,
and the CI VxWorks job floats on nightly again now that
rust-lang/rust#162065 gave `set_perm_nofollow` a VxWorks arm.

## v0.29.1 — 2026-09-14

Patch release. The Kohzu sequencer gains C's `busyChanged` state
(`kohzuCtl.st:865-887`): a put that writes a setpoint's existing value
posts no monitor, yet `BraggEAO`/`BraggLambdaAO`/`BraggThetaAO` all FLNK
to `KohzuPutMoving`, which asserts the busy record, and C treats that
assertion as the command — it falls to `when (kohzuMoving > 0)` and
recomputes lambda and theta from the current E. Without the state the
port never woke and `KohzuMoving` stayed asserted forever. The mini- and
xrt-beamline `st.cmd` files stop issuing `dbpf` before `iocInit`, which
C refuses (`dbTest.c:408-411`): the DCM Y/Z soft limits now ride
`motor.template`'s `HLM`/`LLM` macros at `dbLoadRecords` time, and xrt's
initial-position block runs after an explicit `iocInit()`.

## v0.29.0 — 2026-09-13

Minor release. Workspace 0.28.2 -> 0.29.0; the 18
`[workspace.dependencies]` pins and the hand-written `epics-pva-rs` pin
in `epics-bridge-rs` move in lockstep. Five `epics-base-rs` entries lose
their `depth` argument, the release's only breaking change.

### PVA put and post

The client's `PutOp` (`op_put_begin`) keeps the op open after INIT and
reads back on the put's own ioid, the non-autoExec rule pvxs follows;
the TwoShot route that raced the warm-GET slot replacement beneath it is
gone. The server stops walking the descriptor per update: `post_delta`
copies only the marked fields as pvxs's `current.assign` does, the wire
bitset is computed once at enqueue, and the writer drains its queue into
one write per wake.

### No link-chain depth bound

C's `dbProcess` (`dbAccess.c:485`) has no depth counter — `processTarget`
(`dbDbLink.c:427-436`) recurses until a record is already `pact`, which
is what the port's `visited` set models — so the port's own 16-hop bound
is gone. It had refused the 17th record of synApps' `scaler32.db`
(`scaler` -> `_cts1..8` -> `_calc1..8`), leaving `_calc8` unprocessed.
The `depth` argument nothing read any more goes with it:
`process_record_with_links`, `process_record_with_links_already_locked`,
`process_record_readback`, `process_record_continuation` and
`read_link_value_soft` each take one fewer argument. A FLNK hop is still
one stack frame, as it is under C.

## v0.28.2 — 2026-09-10

Patch release. The PVA server drops the two admission caps pvxs does
not have: `PvaServerConfig::max_ops_per_channel` (64, which refused the
65th monitor a p4p client placed on one PV) and
`max_channels_per_connection` (1024, which failed the next PV of a
client past it), together with `EPICS_PVAS_MAX_OPS_PER_CHANNEL` and
`EPICS_PVAS_MAX_CHANNELS_PER_CONN`. What the caps had bounded is now
bounded the way pvxs bounds it: CREATE_CHANNEL resolution runs on a
fixed per-connection worker pool behind a queue the read loop stops
reading for, SIDs are allocated per connection at admission and refused
only when exhausted, the connection-wide IOID lookups are an index kept
by the channel table rather than a scan over every channel, and the
idle and read-stall watchdogs run only while the loop is reading. The
two removed fields are the release's only public-API change.

## v0.28.1 — 2026-09-03

Patch release. areaDetector read-only RBVs (`MaxSizeX`/`MaxSizeY`,
`Manufacturer`, `Model`) now reach CA clients: `call_param_callbacks`
is gated on `interruptAccept`, so the changed-flags a driver sets
before `iocInit` are held rather than cleared, and the scan facility's
false->true edge flushes every port once records are wired. Record
init likewise defers to the `iocInit` barrier, and the busy/sseq
plugins register through `register_all_plugins`. The `coreRelease`
banner is branded epics-rs without the base-version line, and the
modbus example loads `modbus.db` via `$(MODBUS_IOC)` so `st.cmd` no
longer depends on the launch directory. The CA server's record-field
snapshot reads now take the record's `dbScanLock` analogue, so an
initial subscription event can no longer capture a concurrent put's
new value beside its pre-put timestamp.

## v0.28.0 — 2026-09-02

Minor release. It gathers the owned RTEMS BSP toolchain script and the
2026-08-25 C-parity round (PRs #89–#93) into one version. Workspace
0.27.0 -> 0.28.0; the 18 `[workspace.dependencies]` pins and the
hand-written `epics-pva-rs` pin in `epics-bridge-rs` move in lockstep.

### An owned RTEMS BSP toolchain

`scripts/rtems-bsp.sh` builds the pinned RTEMS toolchain, kernel and
libbsd into a BSP prefix and is now required to produce one; the boot
crate reads its cross target off that prefix, and both RTEMS 6 and 7 are
built and QEMU-verified.

### C-parity round

State is routed through the owner C gives it: `db_loader` holds one
`MacroTable` across an include tree, `dbNotify` frees every put-notify
slot its client abandons, `process` refuses a cycle the record has no
dset for, device support binds before `init_record`, and `qsrv` runs
`dbLoadGroup` through the base `macLib` rather than a fork. `scalcout`
serves PAA..PLL as read-only scalar `DBF_STRING`, and every PUT now
renders in its destination field's shape.

### Build and platform

The exec backend is selected by `EPICS_RS_BUILD_EXEC_BACKEND` rather
than a cargo feature. VxWorks `-Zbuild-std` rows are pinned to
nightly-2026-08-30, the last nightly before rust#160170 dropped std's
`O_NOFOLLOW` guard; rust#162065 is the std-side fix and the pin lifts
when it reaches nightly.

## v0.27.0 — 2026-08-24

Minor release. It lands the 2026-08-23 parallel C-parity round: fifteen
agents ran interleaved review/fix rounds against the EPICS base, asyn,
areaDetector, calc and pvxs originals, and the result is 314 one-per-finding
fixes squashed into nine per-area commits. The public API moves with it — 18
items removed and 24 signatures changed, measured item-by-item, which is why
this is a minor and not a patch. The round also settled four integration
decisions worth auditing and left 160 root causes open. Workspace version
0.26.2 -> 0.27.0; the 18 `[workspace.dependencies]` pins and the hand-written
`epics-pva-rs` pin in `epics-bridge-rs` move to 0.27.0 in lockstep.

### One owner per state transition in the process cycle

The round's largest cluster was state that several callers could move. A
record's process cycle now leaves through `end_process_cycle` on every exit —
early return, error, PACT — rather than each tail unwinding for itself; the
put-notify restart is armed by the cycle a put owes rather than by the put,
so a restart can no longer overtake the `PP` cycle that put still owed; and
`special_after_put` is the single owner of the SNAM rebind. `PactExit`
deliberately carries a hint bit and not a payload, which is what makes the
async-output path safe.

### Record and device support follow their C originals

Link reads and alarm ladders are routed through the owners C gives them, so
`rec_gbl_set_sevr` reports whether it raised and `rec_gbl_check_udf` takes
the severity C passes. Every record delay field converts through
`duration_from_secs`, the iocsh commands are transcribed from their C bodies
rather than approximated, and `ad-core-rs` pairs every writer open with a
close finalizer. asyn bounds every blocking wait by the caller's deadline —
`port_handle::wait_blocking` had been ignoring its `timeout` argument.

### CA and PVA wire paths

Both CA receive loops grow through the one `RecvAccumulator` primitive
instead of two hand-rolled accumulators. On the PVA side a request's
`process` flag and DBE mask are honoured rather than defaulted, and a
channel pinned with `server_addr` now reconnects on the circuit's flat 2 s
timer: it had inherited the search ring's 10-bucket holdoff, which is a
coordinate in a ring a forced-server channel does not have, so a pinned
client slept ~10 s past a server that had already restarted.

### The reference-tree suites stop reporting skips as passes

Four parity suites resolved the C checkouts by reading an environment
variable and returning early when it was unset — nextest reports that as a
pass, so they had been green and vacuous. They now resolve through
`epics_base_rs::reference` and fail loudly when the tree is absent, which
means `EPICS_BASE`, `EPICS_MODULES` and `PVXS_HOME` must be exported to run
them outside the main checkout. Un-silencing them is what exposed the PVA
reconnect defect above. The interop job also builds its reference IOC on
base R7.0.10: under R7.0.8 `dbAllocRecord()` reaches every field through
`&ppvt->common`, so `-D_FORTIFY_SOURCE=3` aborts `dbLoadRecords` for any
DBF_STRING field with an `initial` past `sizeof(dbCommon)` — `calcRecord.CALC`
among them. Base `3d70e7064` (R7.0.9) is the floor.

### Gates

Every workflow's nextest invocation runs on `profile.ci`, the feature-gated
test list is derived from the manifests instead of being hand-maintained, and
the rustdoc gate's 47 broken and private intra-doc links are gone. The oracle
run now fails on a dark type or a stale allowlist row rather than passing over
it.

## v0.26.2 — 2026-08-20

Patch release. aSub channel cells are now allocated and filled by their
declared FTx/NOx and FTVx/NOVx, asyn gains the busy module's devBusyAsyn
device support plus a background-thread route for alarm pushes, and db/acf
macro expansion runs per line so quote state cannot leak across lines.
Additive API only (`ParamSetValue` gains a `Status` variant and busy's DTYP
menu gains asynInt32); workspace version 0.26.1 -> 0.26.2, pins unchanged.

### aSub cells take the shape FTx/NOx declares

The A..U cells all initialised as scalar `Double(0.0)` whatever FTA..FTU
declared, so a link store judged its destination by that stale scalar: an
array source was reduced to its first element and a string source was
dropped by the numeric funnel. Each cell now allocates from FTx/NOx as C
`initFields` does, every value entering A..U is shaped to that declaration,
a STRING channel reads a scalar link as DBR_STRING, and VALA..VALU take the
same rule — a subroutine's write lands in the FTVx-typed NOVx-element
buffer, so an array written without declaring NOVx keeps element 0 only, as
C requires. An empty array source reports NEx 0 rather than claiming an
element that was never delivered.

### asyn: driver-clearable busy records and background alarm pushes

devBusyAsyn is ported: a busy record over asynInt32 follows the driver
parameter with no `asyn:READBACK` tag, mirroring the C device support's
unconditional output interrupt registration, so the driver clears the busy
when the operation completes. And `ParamSetValue::Status` gives a poll
thread the C `setParamStatus` + `callParamCallbacks` route it lacked — a
driver thread can now raise and clear COMM/INVALID on its readback
parameters when the device stops responding.

### Macro expansion is per line, as macLib sees it

C feeds `macExpandString` one line at a time, so its quote tracking resets
at each newline. Expanding a whole db/acf file in one call let an
apostrophe in a comment suppress every `$(...)` below it; `parse_db` and
`asInit` now expand per line.

## v0.26.1 — 2026-08-20

Patch release. `ad-plugins-rs` moves to rust-hdf5 0.5.1, which brings that
crate's 0.4/0.5 read overhaul to the HDF5 file plugin. An asyn parameter batch
now fires an interrupt for every address list it wrote, an NTNDArray frame no
longer boxes its pixels one `ScalarValue` at a time on the PVA path, and the
merged-upstream fix wave for epics-base #853/#856/#871/#934/#944 and asyn #217
is in. Workspace version 0.26.0 -> 0.26.1, internal `[workspace.dependencies]`
pins move to 0.26.1 in lockstep.

### `ad-plugins-rs` reads and writes HDF5 through rust-hdf5 0.5.1

The jump from 0.3.2 picks up that crate's read-path rewrite — a typed full
read landing in the vector it returns rather than a second buffer of the same
size, a hyperslab of an unfiltered chunked dataset reading only the byte
ranges the selection intersects, a per-dataset cache of partly-consumed
filtered chunk images, and `zlib-rs` inflating what `flate2` compressed.
rust-hdf5's own probes against libhdf5 1.14.6 put a 128 MiB contiguous read at
0.89x of its time where it was 1.79x, and opening plus reading 2000 small
datasets at 0.29x where it was 2.52x. Stored bytes are unchanged.

One thing on this side had to move. 0.5.1 resolves a dataset's path against
the groups that already exist — libhdf5's rule with
`H5Pset_create_intermediate_group` off — so `Hdf5Writer::open_swmr` builds the
layout group tree before creating the streaming dataset that carries the
nested layout path as its name. The group that path names is now the dataset's
placement, and the `assign_dataset_to_group` call that used to re-parent it
afterwards is gone: one owner rather than a create followed by a move.

### An asyn parameter batch flushes every address list it wrote

`callParamCallbacks` consumes one address list's changed flags, and a C driver
calls it once per list it wrote. `RequestOp::CallParamCallbacks` bundles the
sets and the flush, so flushing the request address alone stored the other
lists' values while firing no interrupt for them: a multi-device driver
publishing six joint angles at addresses 0..6 in one call left five records at
UDF for the life of the IOC, while the array parameter carrying the same six
numbers updated normally. Found in the ur-robot RTDE receive driver.

### An NTNDArray frame no longer costs 24x its pixels on the PVA path

`NdArrayBuffer::into_scalar_array` boxed every element into a `ScalarValue`,
24 bytes wide because the enum carries a `String(PvString)` variant, so a
640x480 RGB8 frame turned 0.9 MB of pixels into a 22 MB `Vec<ScalarValue>`
that the encoder then walked element by element. It now returns the
`PvField::ScalarArrayTyped` variant the encoder bulk-copies, and
`nt_nd_array_value` borrows the pixel buffer instead of cloning it first. On a
RealSense D405 IOC serving colour and depth at 640x480 @ 15 fps, the two PVA
plugins' CPU increment falls from 135.3% to 14.3% of one core. The wire format
does not change.

### The merged-upstream fix wave

- **CA server:** both write actions clamp `m_count` to the channel's final
  element count and cross-check `dbr_size_n` against the postsize before
  access (epics-base #934), carrying #944's scalar-`DBR_STRING` exemption —
  without it every default-mode `caput` drops, since libca frames a scalar
  string as `ALIGN(strlen+1)` rather than 40 bytes. An `EVENT_ADD` whose
  `mon_info` payload is truncated is now dropped instead of defaulted to a
  `DBE_VALUE|DBE_ALARM` mask C never applies.

- **CA links:** the iocInit link wait is gated on `init_ready` — monitor and
  attribute fetch both complete — instead of `is_connected`, which the first
  monitor event satisfies before the detached CTRL fetch lands, so records
  could init against absent metadata (epics-base #856).

- **Access security:** `dump_report` quotes UAG and HAG members C's
  `asDumpQuoted` way, via `epicsStrPrintEscaped` ported into
  `epics-libcom-rs` (epics-base #871).

- **asyn:** enabling auto-connect while the port or addressed device is down
  arms `connect_retry_at`, so the flip alone brings the link up (asyn #217).

- **QSRV:** `make_monitor_snapshot` applies the `Q:time:tag` nsec split that
  `snapshot_for_field` ends with, so a monitor and a GET of the same channel
  no longer disagree; both producers share one `finish_field_snapshot` tail
  (the same drift as pvxs #189).

- **RTEMS:** an opt-in static-IP arm in the network bring-up — first interface
  through `rtems_bsd_ifconfig`, link-up waited on a `PF_ROUTE` socket opened
  before it, addresses from `EPICS_RTEMS_STATIC_IP`/`_NETMASK`/`_GATEWAY`
  compile-time defines, falling back to DHCP on any failure (epics-base #853).

## v0.26.0 — 2026-08-11

Minor release. The upstream-issue audit lands its fix wave across the CA
client/server, iocsh, db links, and access security; the QSRV PUT path is
measured past pvxs QSRV2 on both server CPU and throughput; and the CA client
no longer silently writes a wrong value on a cross-typed put. Five breaking
API changes (epics-ca-rs, epics-base-rs, epics-pva-rs, epics-bridge-rs).
Workspace version 0.25.4 -> 0.26.0, internal `[workspace.dependencies]` pins
move to 0.26.0 in lockstep.

### Breaking

- **epics-ca-rs: `protocol::check_write_element_count` is renamed
  `check_write_request`** and now owns the DBR-type bound as well as the
  element-count bound, in C's order (`comQueSend.cpp:323/330`): a scalar
  `put_as_dbr_*` with a type past `LAST_BUFFER_TYPE` is refused client-side
  instead of reaching the server, which answers ECA_BADTYPE and drops the
  circuit.

- **epics-base-rs: `AcfCell` is a newtype, and `IocApplication.acf` holds
  one** in place of `Option<AccessSecurityConfig>`. The cell is the IOC's
  single live Access Security policy — every server built from the app must
  share it so a later `asInit`/ACF reload reaches all of them. The old alias
  invited re-wrapping the config in a fresh cell, which left the interactive
  shell storing into a copy the servers never read.

- **epics-base-rs: the record snapshot's `description` is `PvString`, not
  `String`.** A non-UTF-8 DESC must reach the client byte-preserved, the
  same rule `units` already follows.

- **epics-pva-rs: the native server's per-op credential fields
  (`account`/`method`/`host`/`authority`/`roles`) collapse into one shared
  `ClientCreds`,** handed to access checks by reference instead of
  re-cloning five strings per check.

- **epics-bridge-rs: `AccessContext` carries `access` plus
  `creds: Arc<ClientCreds>`** in place of its five owned string fields, for
  the same reason.

### The CA client writes the value you asked for

`put`, `put_with_timeout` and `put_nowait` stamp the channel's native type on
the frame but encoded the caller's variant verbatim, so `Long(1)` to an ENUM
field shipped an ENUM header over i32 bytes and the server decoded the leading
zero bytes as index 0 — a silent wrong-value write with a successful callback,
found live under a sequencer daemon. The value now routes through
`convert_to(native_type)` before encoding, as C's `nciu::write` does.
`CaClient::drop` no longer panics on a thread without a tokio runtime (that
unwind panic was masking the daemon's real bring-up error), and
`EPICS_CA_NAME_SERVERS` entries are re-resolved through DNS on every redial
instead of once at startup, with a nameserver's TLS SNI row keyed by hostname
rather than its startup address.

### QSRV PUT overtakes pvxs QSRV2

Back-to-back on the same host, db and client (20,000 puts, 3 runs each), the
shipped `qsrv-rs` reads 99.0–102.0 µs of server CPU per put at 3,781–3,842
puts/s against pvxs `softIocPVX`'s 103.5–104.0 µs at 3,693–3,724 — every Rust
run beats every pvxs run on both metrics. What got it
there: the server bins serve from one tokio worker (an idle multi-worker pool
costs ~30 µs/put in wake/steal churn while one client's traffic is a single
runnable task); per-peer channel resolution and the ACF grant per
(channel, credential) are cached; a RULE's CALC compiles once at ACF parse; the
INIT reply's inline type encoding is memoized; the negotiated `FieldDesc` and
peer credentials are shared by `Arc`; a PUT delta decodes into the channel's
scratch value; and a ready EXEC body runs inline instead of spawning a task.

### The upstream-issue audit lands its fixes

The 2026-08-09 sweep (115 open epics-base issues triaged) turned into fixes
across the workspace:

- Framework link reads honor the record's declared DBR type, and
  dbPut-analogue writes to DBF link fields are refused, as C refuses them.
- iocsh: `<`/`iocshLoad` nesting is bounded at 32 levels; out-of-quote
  backslash is honored in every line scanner; `db*` and directory-stack
  failures return `Err` instead of printing and continuing;
  `IOCSH_STARTUP_SCRIPT` is recorded on the first script load; `asInit`
  stores into the IOC's live `AcfCell`.
- Access security: HAG hostnames are re-resolved periodically under
  `asCheckClientIP`, so a DHCP-moved client host does not keep its old grant.
- db: SEARCH answers for record-own DBF_NOACCESS names as C does; a
  substitutions-file entry that yields no template loads warns;
  `putStringUlong`'s via-double fallback is ported for DBF_ULONG.
- CA server: a compound DBR put (`DBR_STS_*`, `DBR_TIME_*`, …) no longer
  drops the circuit.
- PVA: the server writer queue is bounded in bytes, not frames; qsrv refuses
  a channel on a field the record does not have and serves
  `display.description` from DESC as pvxs does; a refused CREATE_CHANNEL's
  re-search parks a full ring out; the client emits the member name in the
  `Tree` inline branch.
- procServ: child exec allocations move before `forkpty`, off the
  post-fork async-signal-unsafe window.

The `--all-features` build of epics-ca-rs compiles again (`MdnsAnnouncer` is
re-exported beside `MdnsBackend`, whose `announce_helper` returns it).

## v0.25.4 — 2026-08-04

Patch release. The IPv6 SEARCH socket now builds on the embedded targets too,
completing the half v0.25.3 left out. On the CA server, an out-of-buffers burst
no longer disconnects every client it is serving, and a subscriber that stops
reading no longer grows the server without bound. A default `histogram` record
no longer alarms on its first process. Workspace version 0.25.3 -> 0.25.4.

### The IPv6 SEARCH socket binds on every backend too

v0.25.3 left the IPv6 half out of the embedded targets, on the reading that
`socket2` and `tokio::net` were required to build it. They were an
implementation choice, not a platform limit: `std` covers the bind, the group
join and the loop-back option, and `IPV6_V6ONLY` / `IPV6_MULTICAST_HOPS` are
plain `setsockopt` calls whose constants both target `libc`s carry.

- **`epics_base_rs::net::search_udp::SearchUdpSocketV6`** is a sibling type
  rather than a variant of `SearchUdpSocket`, because the two families differ
  in what a socket *is* here and not only in the address it carries: the v4
  host arm is a per-NIC bundle with `IP_PKTINFO` attribution and a
  `255.255.255.255` fanout, and v6 has none of the three. Folding them into one
  type would give four of its methods a second meaning, "unsupported for this
  variant". The `exec_backend` receive pump, its stop flag and its joining
  `Drop` are address-family neutral and are shared as code.

- `IPV6_V6ONLY` is set on an **unbound** socket, the same ordering constraint
  `SO_REUSEADDR` / `SO_REUSEPORT` have, which is why neither family can go
  through `std::net::UdpSocket::bind` — it binds as it constructs.

- `epics-pva-rs`'s `V6Socket` is gone (153 lines), along with the uninhabited
  `enum V6Socket {}` whose `exec_backend` methods were `match *self {}`.

- Both cross-compile ratchets still read **zero** target errors, now covering
  both address families. Compiling is not running: whether an RTEMS BSP or the
  VxWorks stack has IPv6 enabled is an on-target question, and a failed bind
  degrades the client to IPv4-only by design.

### The CA server rides out an out-of-buffers burst instead of dropping clients

C's `cas_send_bs_msg` (`rsrv/caserverio.c:65-101`) continues its send loop on
both `SOCK_EINTR` and `SOCK_ENOBUFS`, sleeping 15 s for the latter. Both port
drivers wrote frames with `write_all`, whose contract is the opposite — any
`Err` ends the call — so an ENOBUFS burst that C rides out disconnected every
CA client the IOC was serving.

- The policy lives *under* every writer rather than at each call site: the
  hosted driver has three write sites and the blocking driver two, and a retry
  bolted onto the drain would have left the unsolicited `CA_PROTO_VERSION`
  greeting and the out-of-band monitor frame exactly as they were. Resumption
  is exact for the same reason C's is — the adapter sits at the `write` /
  `poll_write` level, where a retry re-offers only the bytes the kernel did not
  take.

### A CA subscriber that stops reading no longer grows the server without bound

The hosted driver's monitor producer pushed into an unbounded `mpsc` decoupled
from the socket, so a subscriber that stopped reading grew the server at a
measured 9.34 kB/s — 32.8 MB/hour — per 100 Hz subscription, with no knee. The
blocking driver that the embedded targets run was never exposed: its event
thread writes the socket directly under the send lock, so back-pressure reaches
the bounded `EvQue` ring and the ring coalesces, which is what C gets from
`event_task` blocking on `SEND_LOCK`.

- Bounding the channel instead would deadlock, because the connection loop is
  both a producer (reply handlers) and the sole drain. A credit rides inside
  the queued frame and is released by the drain owner's `Drop` once the bytes
  are in the socket writer, so the producer stops dequeuing and the backlog
  coalesces in the ring. In-loop reply handlers are exempt and unaffected.
  Re-measured at 0.000 kB/s across five runs, with the drain still provably
  parked.

### A default `histogram` record no longer alarms on its first process

`LLIM` and `ULIM` carry no `initial(...)` in `histogramRecord.dbd`, so a bare
`record(histogram)` loads at `0 == 0` and satisfies C's `llim >= ulim`. Taking
that condition verbatim into the CBUG-F12 refusal made `check_alarms` raise
SOFT/INVALID on the first process of every unconfigured histogram where C
raises NO_ALARM — 14 oracle defects on SCAN/PROC/UDF. `add_count` keeps `>=`:
binning nothing into an empty range is arithmetic, not a judgement.

## v0.25.3 — 2026-07-30

Patch release. The CA and PVA *clients* now bind a UDP SEARCH socket on the
embedded targets, closing a gap that made a broadcast-only PV silently
unreachable from an RTEMS or VxWorks IOC. Both halves are verified on target,
not merely cross-compiled. The CA blocking server's accepted clients get
`SO_KEEPALIVE`, as C's do. Workspace version 0.25.2 -> 0.25.3.

### The clients bind a SEARCH socket on every backend

On `exec_backend` the CA and PVA clients bound no UDP socket **by type**: the
transport was selected by `cfg`, so a target IOC's own `ca://` and `pva://`
record links could resolve only through an explicitly configured
`EPICS_CA_NAME_SERVERS` / `EPICS_PVA_NAME_SERVERS`. A PV reachable only by
broadcast never connected, and did so without a diagnostic. The server side was
already complete; this was the client half alone.

- **`epics_base_rs::net::search_udp::SearchUdpSocket`** is the one type both
  clients bind. On `tokio_backend` it delegates to the existing per-NIC
  `AsyncUdpV4` bundle unchanged. On `exec_backend` it is a single wildcard
  `std::net::UdpSocket` plus a receive-pump thread — libca's own model
  (`udpiiu.cpp:174` creates one socket, not a per-NIC bundle). `Drop` joins the
  pump: the pump co-owns the socket, so a stop flag alone leaves the port held
  for up to the pump's wake interval and the next bind fails `AddrInUse`.

- **`epics_base_rs::net::iface_v4`** enumerates IPv4 interfaces through
  `getifaddrs`, which RTEMS 6 and VxWorks 7 both provide, replacing the
  `if-addrs` dependency that builds for neither. `IfaceV4::search_destination()`
  is C's rule from `osdNetIfAddrs.c:130-151`. The stubs it replaces returned
  nothing on the embedded targets, so `EPICS_CA_AUTO_ADDR_LIST=YES` — C's
  default, and the whole of an unconfigured site's discovery — expanded to an
  empty list there.

- **`fanout_to` takes the operator's egress constraint as a parameter** rather
  than exposing a second entry point, so "which interfaces may this leave
  through" is one question with a default answer instead of one a caller can
  ask on one path and forget on another.

- Two host-visible behaviour changes follow from sourcing everything through
  `iface_v4`, both toward C: interface enumeration now tests `IFF_UP`, and
  point-to-point peer addresses are included.

- The IPv6 half stays out of the embedded targets deliberately. Both its
  binders are `socket2` and its receive is `tokio::net`, so `V6Socket` is an
  uninhabited enum on `exec_backend` — `Option<V6Socket>` is `None` by
  construction and neither crate reaches the target's compiled unit. That is
  why both cross-compile ratchets still read zero target errors with the v4
  transport compiled in.

### Measured on target

- RTEMS 6 (QEMU xilinx-zynq-a9): `realtime-pva-ioc` resolved `RTEMS:PVA:AO` by
  broadcast with **no name server configured** — the SEARCH response carried
  the IOC's own GUID.
- VxWorks 7 (`x86_64-wrs-vxworks`): a probe RTP exercised the bind, the
  interface walk, the pump round-trip, the broadcast fanout and the
  `Drop`-releases-the-port regression. `SO_RCVTIMEO` is accepted here; it is
  `SO_SNDTIMEO` that this target refuses with `ENOPROTOOPT`, and the pump sets
  none.

### A wedged CA client is reaped again on the embedded targets

`handle_client_blocking` had no `SO_KEEPALIVE`. `write_frame_locked` parks in
`write_all` under the send lock, which is C's shape — `cas_send_bs_msg` loops on
a blocking `send()` under `SEND_LOCK` with no bound either — and C survives it
because `create_client` sets the option on every accepted socket. The hosted
driver did so through `socket2`, which builds for neither embedded triple, so
the reactor-free driver had the option nowhere.
`runtime::socket::enable_keepalive` now carries it, and `set_nodelay` stops
being best-effort in the same breath: C refuses the client when either option
fails.

### One flaky executor test closed

`a_yielding_task_releases_the_worker_to_a_queued_task` held its slow task for
a fixed number of yields and asserted the queued task arrived first — true
only if the test thread enqueues that task before the worker exhausts the
count, which under load it does not. The slow task is now gated by the test
thread, so its own stated precondition holds by construction. Measured at
5/400 failures pinned to one CPU before, 0/400 after.

## v0.25.2 — 2026-07-28

Patch release. Three on-target rounds on the VxWorks 7 guest and the armv7
RTEMS 6 board turned the embedded port's open questions into measurements, and
the defects those measurements exposed are fixed here. Thread admission is now
bounded by reserved address space rather than by a heap figure the target
cannot answer; a bounded socket write no longer rests on `MSG_DONTWAIT`, a flag
Darwin ignores and VxWorks was never measured honouring; the CA server frames a
DBR reply in one reused buffer, as C does. `asyn-rs` gains a VxWorks serial
backend and declares the RTEMS termios ABI against the BSP headers instead of
trusting `libc` for it. `cargo doc -D warnings` becomes a gate on the host and
on both embedded targets, private items included. Workspace version 0.25.1 ->
0.25.2.

### Thread admission is bounded by reserved address space

- **The CA connection wall is an address-space ceiling, not a heap one.** On
  VxWorks each admitted client reserves its declared stack plus roughly 1 MiB,
  and the wall moves linearly with guest RAM (0.2058 clients/MB, R² = 0.998,
  ≈ 4.86 MB/client) until the pool's own cap binds — so 1024 MB versus 1280 MB
  is no threshold. No RTP query tracks that ceiling: `sysctl` answers `ENOENT`,
  `memFindMax` sits flat at 256 KiB, and there is no `getrlimit`; an `mmap`
  ladder matches the wall to the byte. `WorkerPool` therefore bounds admission
  against a declared reservation budget — `EPICS_RS_POOL_RESERVATION_MB`,
  defaulting to 160 MiB on both embedded targets — rather than against a number
  the target will not give. On RTEMS, where `malloc_free_space` does answer,
  the boot check confirms or clamps that default instead of taking it on faith.

- **Thread memory is charged per target, not by an `embedded` flag.**
  `ThreadMemoryTarget` replaces the boolean: RTEMS's measured per-thread
  overhead is 0 and VxWorks's is 1 MiB, and the shared flag had been charging
  RTEMS the VxWorks figure, costing it 3× its admission.

- **A set now retires with its worker.** A panicking worker used to leak its
  pool set; the set and its thread handles are retired together. `WorkerPool`
  also asks the target for a set's mutex object before spawning, because a
  VxWorks pthread mutex allocates its semaphore lazily on *first lock* and
  reports exhaustion as `EINVAL`, so `std::sync::Mutex` panics "invalid
  argument" — root-caused on target to `semMCreate` returning NULL at 588
  semaphores.

- Every fixed IOC thread, including the CA and PVA entry points, is charged to
  the pool's account, and a refusal names the admission gate that refused
  rather than an errno. `AcquireError` keeps a full pool and a refused spawn
  distinct.

### A bounded write no longer rests on `MSG_DONTWAIT`

`epics-libcom-rs::runtime::blocking_io::write_frame_deadline` and
`asyn-rs`'s `write_with_retry` both bounded a frame write with `poll(POLLOUT)`
plus a send that could not park, the second half resting on `MSG_DONTWAIT`.
XNU decides whether `sosend` sleeps from the socket's own `SS_NBIO`, so on
macOS the send blocked to completion and the deadline did not hold. VxWorks 7
implements no `SO_SNDTIMEO` to fall back on (`ENOPROTOOPT`, measured on
target), so where this code was written to run the bound rested on an untested
assumption. Both crates now own the socket's blocking mode at the single site
where a socket becomes live, and poll both directions — C's shape under
`USE_POLL`.

### CA server and client

- One send buffer is reused across deliveries and a DBR reply is framed in it
  with C's reserve-in-place, replacing a per-reply allocation; the two
  implementations of `read_reply` sizing are merged into one.
- The CAS-client stack class drops to Medium on two measurements: armv7-RTEMS
  high-water of 24,432 B for CAS-client and 3,816 B for CAS-event against a
  realistic record set, and 65,912 B on VxWorks against C-on-VxWorks's `Big` at
  22,000 B.
- A refused client is announced exactly once. The refusal status is constrained
  by the protocol rather than chosen freely — only `CA_K_WARNING` statuses are
  safe for libca and `ECA_MAXIOC` aborts the client — so the gate that refused
  rides in the diagnostic text.
- Client: a server exception is raised on the circuit's receive path; a write
  exception's identity binds to the request rather than the channel; a
  name-service circuit takes the same liveness rule as a data circuit and
  releases its socket before the backoff.

### asyn-rs on the embedded targets

- The serial backend is one seam with three arms. VxWorks binds `sioLib`
  numbering, and RTEMS declares its own termios ABI against
  `arm-rtems6/include/sys/_termios.h` in the BSP sysroot, because `libc` adds a
  `c_line` member RTEMS does not have and drops the speed fields — 102 errors
  and 0 bound flag constants before the ABI was owned locally.
  `cfset[io]speed` now reports what it refuses instead of dropping it.
- `unix://` is refused on VxWorks at parse time, matching C's `HAS_AF_UNIX`,
  and the serial fd stays non-blocking for its whole life.
- `epics-libcom-rs` gains `runtime::socket`, through which asyn's IP drivers are
  routed, so the two crates no longer carry separate socket surfaces.

### Record processing and the runtime

- A put-notify wait-set is released when a chain entry is refused, and a
  link-chain bound refusal raises an alarm instead of truncating a legal `FLNK`
  chain silently.
- One `Snapshot` is shared across a post's subscribers, and a wide-value
  monitor is capped at one queued entry.
- A dropped `Sleep` cancels its `delayed_timer` entry. The bring-up census and
  the diagnostic threads get band owners in `ioc_role`, the census below client
  service.

### Documentation gate

`cargo doc` runs with `-D warnings` on the host and on both embedded targets,
documenting private items on every row, and `asyn-rs` joins the
`rustdoc-embedded` closure. The intra-doc links that had never resolved are
resolved across every crate; where public documentation cited a crate-private
item, the citation became a code span rather than a link. The citations that
resolve only on an embedded row were censused as part of that pass.

### Removed

`epics-libcom-rs::runtime::blocking_io::SEND_TICKS_PER_DEADLINE` and
`send_tick_for`, which existed to divide a caller's deadline into socket send
timeouts. `write_frame_deadline` now owns its bound, so neither has a caller.

## v0.25.1 — 2026-07-26

Patch release. VxWorks 7 (`x86_64-wrs-vxworks`) joins RTEMS 6 as a supported
embedded target, reached by generalizing the RTEMS cfg into a capability cfg
rather than by adding a second OS special case. Both embedded targets now take
their `libc` fixes from one pinned public fork branch, which is what lets the
VxWorks closure be type-checked in CI instead of only on the bring-up box.
Also: a mandatory IOC thread that cannot start is now process-fatal instead of
silently absent, and the `release-embedded` profile plus
`scripts/embedded-image.sh` give both targets a deployable-image entry point.
Additive API only; no breaking changes. Workspace version 0.25.0 -> 0.25.1.

### VxWorks 7 (x86_64-wrs-vxworks)

- **`epics_embedded_target` replaces `target_os = "rtems"` as the porting
  cfg.** Every arm that meant "this target has no reactor, no ambient OS
  services, one address family" now keys on the capability rather than the OS
  name, in `epics-libcom-rs`, `epics-base-rs`, `epics-ca-rs`, `epics-pva-rs`
  and `epics-bridge-rs`; the arms that are genuinely RTEMS-specific (the boot
  shim, the BSP link contract) deliberately stay on `target_os`. Adding the
  second embedded target touched cfg predicates, not protocol code.

- **The statistics funnel becomes a per-OS backend selection.**
  `epics-rtems-boot` owns it for both targets: `MemUsage` fields are
  individually optional, so a target reports only what its OS can answer, and a
  VxWorks backend binds `taskIdSelf`, `taskInfoGet`, `rtpIoTableSizeGet` and
  mimalloc's `current_commit` for the task, stack, fd and memory census. The fd
  walk is bounded by `rtpIoTableSizeGet` (a `size_t` return, per `ioLib.h:533`)
  rather than `sysconf`. The console census moved into the same funnel, so
  `epics-ca-rs` and `epics-bridge-rs` print one format on both targets.

- **`scripts/vxworks-check.sh`**, the portability gate: a binary census plus
  every target row, on the same bidirectional-census discipline as
  `rtems-check.sh`. VxWorks also gets its own SCHED_FIFO priority mapping in
  `epics-libcom-rs`'s task layer and its own entropy source for the PVA server
  GUID.

- **One libc fork branch for both embedded targets.** The workspace pin moves
  to `physwkim/libc` branch `epics-rs-0.2`, which now carries the VxWorks
  `pread`/`pwrite`/`killpg`/`getentropy` shims alongside the RTEMS
  sockaddr/type-width fixes. A manifest `[patch.crates-io]` never reaches
  `-Zbuild-std`, which resolves std against rust-src's own
  `library/Cargo.lock`, so the new `scripts/libc-std-patch.sh` derives a
  config-level patch from that same pin — a clone of the pinned rev relabelled
  to the libc version the toolchain's lock demands, emitted as an alias entry
  so the workspace graph keeps the committed resolution while the std graph
  takes the relabelled copy. `vxworks-check.sh` and `scripts/embedded-image.sh`
  both call it, leaving the manifest line the single source of truth for what
  libc is compiled.

- **The VxWorks closure is now type-checked in CI.** With the patched libc
  public, the `vxworks-census` job installs the same stock `nightly` +
  `rust-src` as `rtems-closure` and runs the whole gate rather than the census
  alone. Linking stays on the bring-up box, because a `.vxe` needs the
  proprietary Wind River SDK — a gap now stated as a fact rather than left as
  an absent gate.

- The VxWorks target and toolchain contract, the cfg architecture and the
  priority model were written up, together with what was measured on target:
  11/11 gate rows, CA and PVA round-trips over the wire, the census blocks
  verbatim, and a five-row strip/LTO size matrix for both targets and both
  binaries.

### Runtime and asyn

- **A mandatory IOC thread whose spawn fails is now process-fatal.** Such a
  thread resolved its own spawn `Result` with `.expect(..)`, and on a
  `panic = "unwind"` target that kills only the calling thread — measured on a
  VxWorks RTP, an `EAGAIN` from the periodic-scan spawn left the process
  answering CA with zero periodic scanning. `MandatoryThread` makes the failure
  process-fatal, matching C, where a rate that was never created wedges
  `iocInit`; the areaDetector plugin data threads route through it.

- **`asyn-rs` port creation is fallible.** `create_port_runtime` ended in
  `.expect(..)` too, so a `*Configure` line whose port thread failed to start
  unwound iocsh while later st.cmd lines ran against a port that did not exist.
  A port whose runtime thread cannot start is now never registered, matching
  `registerDriver`'s unwind-before-`ellAdd` order in C.

### Embedded images

- **`release-embedded` profile and `scripts/embedded-image.sh`.** Cargo has no
  target-conditional profile, so the "what do we ship" default lives at the
  entry point: `./scripts/embedded-image.sh <rtems|vxworks> <ca|pva>` builds on
  a profile inheriting `release` with `strip = "symbols"`, `lto = "fat"`,
  `codegen-units = 1`. Measured against the dev images the gates build: RTEMS
  CA 122,884,636 B -> 4,604,848 B, VxWorks CA 116,768,688 B -> 4,287,696 B,
  both boot-verified and round-tripped. A plain `cargo build --release` is
  unchanged.

- **The target IOC binaries are renamed `realtime-ca-ioc` and
  `realtime-pva-ioc`** (were `rtems-ca-ioc` / `rtems-pva-ioc`), since they now
  serve two embedded targets.

### Fixes

- `epics-pva-rs`: `SO_SNDTIMEO` is best-effort on the blocking accept path.
  VxWorks returns `ENOPROTOOPT`, which was fatal and closed every accepted
  connection.
- `epics-ca-rs`, `epics-pva-rs`: a failing `peer_addr()` is logged before the
  accepted connection is dropped.

## v0.25.0 — 2026-07-24

Minor release. RTEMS 6 goes from "type-checks" to a verified embedded target —
a reactor-free execution model, blocking CA/PVA drivers, worker-pool thread
accounting, and `pva://`/`ca://` links, all measured on QEMU/BSP hardware — and
Linux PREEMPT_RT gains two opt-in levers: `PTHREAD_PRIO_INHERIT` mutexes for
the record-gate and scan-side lock family behind `--features linux-rt`, and
SCHED_FIFO thread banding behind `EPICS_RS_ALLOW_RT_PRIORITY=YES`. With PI on,
the record-gate inversion collapses to its critical-section bound on the
measured RT guest; no other lock family was converted. The runtime/socket
layer is extracted into the new `epics-libcom-rs` crate, and the async test
suites move onto `#[epics_test]`, whose driver is selected by the build's
backend. Four breaking API changes (epics-ca-rs, epics-pva-rs) plus one on the
iocsh surface. Workspace version 0.24.3 -> 0.25.0, internal
`[workspace.dependencies]` pins move to 0.25.0 in lockstep.

### Breaking

- **epics-ca-rs: the audit and replay writers go through the filesystem
  seam.** File-backed constructors take the seam handle instead of opening
  `std::fs` paths directly, so the RTEMS target and tests control the sink.

- **epics-pva-rs: the ACF host is derived from the peer socket, never from
  the wire.** A client-asserted host name can no longer influence access
  decisions; `with_server_derived(peer)` is the single funnel.

- **epics-pva-rs: `ChannelSource` returns the monitor stream, not an
  `mpsc` receiver.** Custom sources hand back the stream type; the server
  owns queueing/pipelining uniformly (this is what lets one source serve
  both the tokio and the RTEMS blocking drivers).

- **epics-pva-rs: the RTEMS dependency gate moved off `server_native::tcp`
  onto the accept path**, so the module surface compiled for the target no
  longer drags the tokio server in.

- **epics-base-rs: the iocsh surface no longer traffics in
  `tokio::runtime::Handle`.** `CommandContext::runtime_handle()` is gone;
  `CommandContext::bridge()` returns a `runtime::task::BlockingBridge`
  (tokio backend: a captured handle; exec backend: the global executor), and
  `IocShell::new` / `optics-rs::seq_start` take the bridge. Registered
  commands become startable on runtimes without a tokio reactor — RTEMS
  included — and a command that tries to smuggle a raw handle is now a
  compile error.

### RTEMS 6 (armv7-rtems-eabihf)

The workspace cross-compiles and *boots*: `rtems-ca-ioc` and `rtems-pva-ioc`
serve CA and PVA (including QSRV Q:group PVs) from a libbsd BSP, verified on
QEMU xilinx-zynq with live client traffic.

- **Reactor-free execution model** (`rtems-exec-model`): the `runtime::task`
  seam routes `spawn`/timers to a cooperative band-priority background
  executor (release-on-Pending, re-enqueue-on-wake), and connection I/O runs
  on parked blocking threads (`park_on`). No tokio reactor exists on target.
- **Blocking protocol drivers**: sans-io CA server/client and the PVA
  server/client byte paths run on dedicated blocking threads with the same
  wire behavior as the async drivers (refusal parity, recv accumulation
  caps, ECA_TOLARGE/ECA_ALLOCMEM).
- **Thread accounting via worker pools**: CA server clients, PVA connection
  sets, and every protocol dial borrow threads from bounded pools
  (capacity = fd wall − 1, so the refusal path always keeps a descriptor),
  closing the per-thread 128 B RTEMS TLS leak and the per-attempt creation
  residue. A CA circuit is retired the moment either pump dies (per-circuit
  death guard), so a dial broken after establish always reaches the redial
  owner.
- **`pva://` and `ca://` links on target**: pvalink and calink run over
  name-server TCP search (no UDP socket on the target arm), mounted in the
  IOC binaries; on-target two-IOC gates pass for both.
- **Scanning hoisted into the IOC core** (`ScanOwner`), and QSRV group
  drains moved to a dedicated thread — never a shared band worker.
- **Real thread priorities**: every IOC thread is banded
  (`posix = 56 + epics`, a deliberate deviation from base-on-RTEMS-6's
  linear map, recorded in `doc/`), measured on target via SCHED_FIFO.
- **Toolchain**: `epics-rtems-boot` carries the boot shim and link
  contract; the `has-thread-local: true` target-spec deviation is applied
  automatically by a rustc wrapper — plain `cargo build` is the whole
  interface, and `./scripts/rtems-check.sh` type-checks the closure without
  a cross toolchain.

### Linux PREEMPT_RT

- **`epics-base-rs/linux-rt`**: the record-gate and scan-side lock family
  becomes `PTHREAD_PRIO_INHERIT` priority-inheritance mutexes; every gate
  scope was restructured to hold zero awaits (dbProcess parity), external
  link opens are staged at iocInit (dbCaAddLink parity), and link puts go
  through dbCa-parity staging.
- **Opt-in SCHED_FIFO banding** on hosted targets via
  `EPICS_RS_ALLOW_RT_PRIORITY=YES` (default on for RTEMS, off elsewhere).
- **Measured**: on a PREEMPT_RT kernel the record-gate priority inversion
  collapses from 24.9 ms to 10.1 ms worst-case with PI on;
  the scan leg is solved by FIFO
  (84.7×). `examples/rt-probe` is the measurement rig.

### New crate: `epics-libcom-rs`

- **`epics_base_rs::runtime` and `epics_base_rs::net` are now their own
  crate.** They move to `epics-libcom-rs` — named for C's `libCom`, whose
  scope is exactly these two halves (`epicsThread`/`epicsTime`/`errlog`/
  `envDefs` and `osiSock`) — so a consumer that wants the concurrency and
  socket primitives can take them without the record system. (#55)

  **No downstream source change.** `epics-base-rs` re-exports both modules at
  their original paths (`pub use epics_libcom_rs::{net, runtime};`), so
  `epics_base_rs::runtime::…` and `epics_base_rs::net::…` resolve as before.
  `WallTime` moved with its producer and is re-exported at
  `epics_base_rs::types::WallTime`. Both feature levers are forwarded, so
  `--features epics-base-rs/linux-rt` and
  `--features epics-base-rs/rtems-exec-model` are unchanged for callers.

- **Two seams that used to be intra-crate are now pinned at compile time**
  (`const _: () = assert!(…)`): the scanOnce band count against the
  periodic-rate count, and the `exec_backend`/`tokio_backend` predicate both
  build scripts derive against `epics_libcom_rs::EXEC_BACKEND` — a feature
  forward that stops being wired fails the build instead of splitting the
  workspace across two task backends.

### optics-rs (SNL)

- **SNL `pvPut` now translates to put-and-process, not put-and-post.**
  seq's `pvPut` is a CA put — dbPutField semantics: write the field, then
  process through the PP gate. The ports wrote-and-posted without ever
  processing, so every readback the state machines maintain stayed
  UDF/INVALID forever. All 70 sites across the six SNL ports now go through
  the dbPutField fire-and-forget tier, carrying the writer origin (simple-PV
  posts are origin-tagged end to end) so a record's own posts are not
  mistaken for external CA puts. (#57)

### Testing: `#[epics_test]`

- **The backend picks the test driver, not the test.** `#[epics_test]`
  expands to a plain `#[test]` driving the body through
  `runtime::task::test_block_on` — tokio `current_thread` on the default
  backend, `park_on` under `rtems-exec-model` — so the feature-ON suites
  exercise 1,251 migrated test bodies through the exec seam.
  Reactor-bound tests (tokio::net via production code, flavored runtimes,
  tokio-as-subject) stay `#[tokio::test]`, and each crate's
  `rtems_exec_model_gate` census pins their exact count — a new unmarked
  `#[tokio::test]` fails the gate. (#58)

### CI

- New standing gates: the RTEMS closure type-check, `linux-rt`,
  `rtems-exec-model` (plus a 50-iteration exec-backend cancel stress job),
  and `no-default-features`. `cargo fmt` runs in CI
  (thanks @bolinocroustibat, #50; also #51, #53).

### Fixed

- **epics-ca-rs**: the server's per-client worker pool capacity is 141
  (fd wall − 1) — at 142 the wall client's accept fails ENFILE before the
  pool can refuse, so the documented ECA_ALLOCMEM refusal could never
  execute; a refusal that happens after accept needs a descriptor to happen
  on. Also: nameserver recv cap; circuit-retirement redial ownership (see
  RTEMS section).
- **epics-base-rs**: both iocsh threads are banded at
  `ThreadPriority::Iocsh`; CP link holders process on access-rights loss
  (dbCa.c:1076-1102 parity); `cancel()`/`is_done()` terminal state has a
  single owner (`reached_terminal_state`), fixing an exec-backend
  cancel/completion race pre-existing on the seam.
- **epics-pva-rs**: monitor connection transitions are owned by
  `ConnEventOwner`; `SubscriptionHandle::wait` removed; the gateway
  disconnect boundary fires on plain upstream loss.

## v0.24.3 — 2026-07-20

Patch release. Adds the `dbLoadTemplate` iocsh command to `epics-base-rs`,
plus three parity fixes across `epics-base-rs`, `epics-ca-rs`, and `asyn-rs`.
Additive API only; no breaking changes. Workspace version 0.24.2 -> 0.24.3.

### epics-base-rs

- **New `dbLoadTemplate(subFile [, globalMacros])` iocsh command** — the
  counterpart to `dbLoadRecords` for `.substitutions` template files. It
  expands each pattern row and installs the resulting records through the
  *same* routine as `dbLoadRecords` (identical duplicate-name merge,
  `apply_fields`, load-then-init ordering, alias registration, and
  post-load passes), so a template-loaded record is byte-for-byte identical
  to a directly-loaded one. Command-line global macros are the lowest
  precedence and are overridden per row, matching C `dbLoadTemplate`. The
  `dbLoadRecords` install loop and include-path resolution are extracted
  into shared helpers both commands now use. (#47)

- **`histogram` signals inverted limits consistently (CBUG-F12 refused).**
  When `LLIM >= ULIM` the record now raises the alarm through `nsta`/`nsev`
  on *both* the compute and array-read paths, instead of reproducing the C
  bug on one of them.

### epics-ca-rs

- **CA server clamps a request's element count to the channel capacity.**
  A read/subscribe asking for more elements than the channel holds is
  clamped to the channel's max rather than honored as given.

### asyn-rs

- **Both asyn escapers render NUL as `\0` through one shared table
  (CBUG-D4 refused).** The two escape paths previously diverged; a NUL byte
  is now escaped identically on both.

### epics-pva-rs

- **Doc fix:** corrected a stale `ack_at_from` comment that still referenced
  the removed CBUG-B12 sentinel. No behavior change.

## v0.24.2 — 2026-07-19

Patch release. Two DTYP-resolution fixes in `epics-base-rs` (the `dbpf`
device-support path), plus a documentation reclassification (CBUG-B25). Additive
API only; no breaking changes. Workspace version 0.24.1 -> 0.24.2.

### epics-base-rs

- **`dbpf <rec>.DTYP <device-support-name>` in an st.cmd no longer fails
  iocInit.** `cmd_dbpf` took the field type from `declared_field_type_of(DTYP)`
  (reports `Enum`) and parsed the value through the small static menu table, so
  every device-support name (`"Async Soft Channel"`, `"Asyn Scaler"`, …) missed
  the table and returned `Err("invalid enum or menu string")` — and inside an
  st.cmd that aborts iocInit before the CA server binds. DTYP values now route
  straight to the put path (a numeric index → `Enum(i)`, a name → `String`
  validated against `device_choices()`); the generic Enum parse still covers
  every non-DTYP field.

- **DTYP put validation/store now uses the merged device menu, not the
  static-only half.** The read/announce side (`device_choices`) already merged
  the static `device()` declarations with runtime-contributed device support
  (asyn, scaler-rs), but the two write sites (`coerce_put_value` CA-put
  validation, `put_common_field`'s DTYP Enum arm) consulted only the static
  half — so a contributed name failed validation, and for a downstream custom
  record type with no static device menu (scaler) it fell through to
  `S_db_noRSET`. Both write sites now route through a single-source helper
  `device_menu_registry::merged_device_menu` (declared + contributed), so put
  and read stay symmetric: a client can put exactly the DTYP names it can read.

### ad-plugins-rs

- **CBUG-B25 reclassified: the port already matches upstream.** The
  `NDPluginTimeSeries` integer averaging has divided *before* narrowing (the
  correct order) since `d8f27b88`; ADCore #596 (merged upstream 2026-07-16)
  applies the same fix to C, so the port and current upstream C now agree. The
  module header and `averaged_value` doc comment are reframed from a live
  "deliberate deviation / reproduces C's bug" to "matches upstream since #596";
  the worked example now shows the correct `200`, not C's pre-#596 `29`. No
  behaviour change.

### Docs

- The upstream-C-bug catalogue: reconciled the upstream-PR submission status
  against live GitHub (20 PRs by author, was 4 in the stale catalogue), added a single
  authoritative filed-PR table, and reclassified CBUG-B25
  REPRODUCED -> NOT-REPRODUCED (fixed upstream #596).

## v0.24.1 — 2026-07-18

Patch release. Closes the Type3 differential-oracle parity gap: after this
release the `epics-oracle-rs` differential harness is DEFECT 0 across all three
phases (Channel Access, PVA read, PVA monitor). Eight fixes, one per finding,
each grounded in the C reference (`epics-base`, `pvxs`). Additive record-trait
API only; no breaking changes. Workspace version 0.24.0 -> 0.24.1.

### epics-base-rs

- **sseq TIME lags the VAL post by one cycle.** `sseqRecord.c::asyncFinish`
  posts VAL and runs `recGblFwdLink` *before* `recGblGetTimeStamp`, so the VAL
  monitor carries the pre-update timestamp and the restamp advances TIME for the
  BUSY post and the next cycle. New hook `Record::restamps_time_after_completion()`.

- **A sync UDF mbbo/mbboDirect leaves TIME at the EPICS epoch.** C
  `mbboRecord.c` / `mbboDirectRecord.c` take `else if (prec->udf) goto CONTINUE`,
  skipping the pre-output `recGblGetTimeStampSimm`; the only post-`CONTINUE`
  stamp is `if (pact)`-guarded (async completion), so a soft (sync) UDF record
  never stamps until VAL is defined. New hook
  `Record::skips_timestamp_when_undefined()` (mbbo/mbboDirect only). The
  async-completion path still stamps unconditionally, matching C's `if (pact)`.

- **An empty-SNAM aSub resets VAL and stops over-posting on scan.** C
  `aSubRecord.c` short-circuits an empty SNAM `do_sub` to `return 0` before the
  `S_db_BadSub` check, so `process` sets VAL to 0 each cycle and `monitor()`
  posts nothing when unchanged. The port had conflated empty-SNAM with bad-SNAM
  and never wrote VAL, so a `.1 second`-scanned aSub re-posted the stale put
  value on every scan.

### epics-pva-rs, epics-bridge-rs

- **`alarm.message` now serves the record's own `amsg`** (native PVA and
  QSRV/bridge), preferring a non-empty carried amsg over a re-synthesized
  condition string (pvxs `iocsource.cpp:230-236`). Closes the fabricated-amsg
  family: generic UDF records fall back to `"UDF"`, only `mbboDirect` uses
  `"UDFS"`, and the CALC-family literals are corrected to their real C strings.
  New seam `Record::udf_alarm_message()`.

### epics-oracle-rs

- DTYP parity is exercised (asyn device menus registered; asyn device support
  served in the DTYP choice list), the ASYN.BOUT live-length divergence is
  recorded as an intentional design-divergence, and QSRV2 demo device support
  is allowlisted as an instrument superset.

## v0.24.0 — 2026-07-18

Minor release. A full C-parity hardening pass driven by the new differential
oracle (`epics-oracle-rs`), which boots a C `softIoc` and the Rust port on the
same database and diffs their Channel Access and PVA behaviour: roughly 800
fixes landed across asyn, the calc engines, the database/record metadata
surface, Channel Access, and PVA/QSRV2. Two breaking asyn API changes plus new
oracle differential-testing phases. Workspace version 0.23.0 -> 0.24.0,
internal `[workspace.dependencies]` pins move to 0.24.0 in lockstep.

### asyn-rs

- **BREAKING: `ParamSetValue`'s per-type variants are replaced by
  `ParamSetValue::Value { reason, addr, value: ParamValue }`** (plus a
  `UInt32Digital` masked set). The actor-path carrier had enumerated only a
  subset of the parameter types the store supports, so a driver background
  thread pushing e.g. an `Int64` or `Float32Array` through
  `set_params_and_notify` silently lost the update. The carrier now holds a
  `ParamValue` applied through one exhaustive `ParamList::set_value`, so a new
  variant is a compile error rather than a dropped update, and a set the
  parameter cannot hold is now traced (`ASYN_TRACE_ERROR`, as C
  `asynPortDriver::setIntegerParam`) and returned instead of vanishing with a
  success reply. Build values with `ParamSetValue::new` and
  `ParamSetValue::uint32_digital`; `UInt64`/`UInt64Array` are refused with an
  explicit error.

- **BREAKING: `PortDriver::drv_user_create`, `PortHandle::drv_user_create` and
  `PortHandle::drv_user_create_blocking` take `&DrvUserRequest` instead of
  `(&str, i32)`.** A record's bind now carries the interface the record reads
  the parameter through (its DTYP), not just the drvInfo string and addr, so
  an on-demand driver (C Autoparam lazy creation) no longer has to guess the
  parameter type and silently bypass the record's conversions (ai
  ASLO/AOFF/SMOO, asynInt32 ai ESLO/EOFF, bi/mbbi RVAL state tables).
  `DrvUserRequest` is `#[non_exhaustive]` with a `new` + builder; in-tree
  drivers (modbus, mqtt) that name the type in their drvInfo are unaffected.

- **`PortHandle::submit_blocking` no longer panics inside the framework's own
  runtimes.** It reached for `tokio::task::block_in_place`, which panics
  unless the runtime is multi-threaded — but the port actor
  (`PortActor::run_with_shutdown`) and every `ad-core` driver thread
  (`ad_core_rs::runtime::run_thread_named`) build **current-thread** runtimes.
  Any driver doing blocking device I/O from its own task therefore aborted
  that thread on its first transfer: `can call blocking only when running on
  the multi-threaded runtime`. Motor drivers escaped it only because
  `#[epics_main]` happens to build a multi-threaded runtime.

  The predicate "am I inside a runtime?" is replaced by the one that actually
  decides whether blocking is safe: **"am I the thread that would have to
  service this request?"**. Each port actor now carries an identity that it
  publishes on its own thread, and every blocking entry point on `PortHandle`
  (`submit_blocking`, `set_params_and_notify_blocking`,
  `AsyncCompletionHandle::wait_blocking`, and so all of `SyncIOHandle`) goes
  through a single gate:

  - Called from the port's **own actor thread** — a `PortDriver` method
    calling back into its own port — it returns an error naming the port.
    Blocking there can never be woken: the actor is the thread that would have
    to run the request it is waiting on.
  - Called from **anywhere else** — a plain thread, a current-thread runtime,
    a multi-threaded worker — it parks the caller on the actor's reply. The
    actor owns its own OS thread, so the reply arrives regardless of what the
    caller's runtime is doing.

  **Behaviour change:** `set_params_and_notify_blocking` previously returned
  an error whenever it was called from inside *any* tokio runtime. It now
  succeeds there (which is what an acquisition task on an `ad-core` driver
  thread needs) and errors only on the genuinely unserviceable case above.

- ~110 further asyn parity fixes across `CallParamCallbacks`, drv_user
  plumbing, trace/report output, and the interface adapters.

### calc / sCalc / aCalc

- `NINT` and `MODULO` now narrow their operands per dialect, mirroring each
  engine's own C: base `calcPerform` routes through `d2i()` (matching
  epics-base PR #925, which fixes an `INT_MIN % -1` SIGFPE and the raw
  double→int cast), while the sCalc/aCalc engines keep their own conversions.
  ~100 further parity fixes across the calc / transform / swait / sseq /
  acalcout / scalcout record family.

### epics-base-rs — records & database metadata

- **`aai` / `aao` / `subArray` VAL no longer advertise a 0-length Channel
  Access channel.** `field_native_count` returns each record's `cvt_dbaddr`
  capacity (`nelm`, or `malm` for `subArray`), so array puts and gets over CA
  are served instead of refused with "Invalid element count requested".
- The record metadata rsets (`get_graphic_double`, `get_control_double`,
  `get_alarm_double`, units / precision) are now routed per field from each
  record type's own C source, with a single owner per slot, instead of being
  read from the VAL cache. ~100 fixes across `db` / `records` / `base`.
- Ported the `dbDbLink` / `dbConstLink` metadata `lset` slots.

### bi record

- Added the `AFTC` / `AFVL` alarm-range filter fields (EPICS PR #817 parity).

### epics-pva-rs / QSRV2

- Serve `display.precision` that pvxs QSRV2 drops when a field NULLs
  `get_graphic_double` (CBUG-G1; a documented deviation from upstream pvxs).
- An external PUT is routed through `dbPutField`, a monitor update is marked
  by its own DBE class rather than the whole NT, and the double→NT integer
  leaf step uses C++ cast semantics. ~30 further PVA / gateway parity fixes.

### epics-ca-rs

- `ECA_PUTCBINPROG` is 362, not 366. ~40 Channel Access client / server and
  catools parity fixes.

### epics-oracle-rs

- New PVA monitor phase (`--phase pva-monitor`): subscribe, drive, and diff
  the monitor events between the C IOC and the port.
- New array phase measuring the `aai` / `aao` / `subArray` / `waveform` VAL
  seam.
- `pvxput` / `pvxmonitor` added to the PVA instrument.

## v0.23.0 — 2026-07-12

Minor release. The workspace version is bumped to `0.23.0` and the internal
crate dependency requirements move from `0.22.0` to `0.23.0` in lockstep. The
bump is owed by a **breaking** removal in the db loader; the rest is bug
fixes (one commit per finding, PRs #11–#16) plus one additive test-sync API.

### db loader (epics-base-rs) — **BREAKING**

- **`dbLoadRecords` `DTYP=` is a plain macro, not a force-override.** In C,
  `dbLoadRecords` macros are pure text substitution (`dbLexRoutines.c` runs
  them through macLib during lexing) with no DTYP special case. The Rust
  loader additionally rewrote the DTYP field of *every* record in the loaded
  file that had one, corrupting any multi-record file whose helper records
  carry a literal DTYP — the vendored synApps `scaler.db` family is exactly
  that shape: loading with `DTYP=Scaler-rs` silently rebound the two
  `Soft Channel` `bo` helpers to the hardware DTYP. The override is deleted
  rather than gated, restoring the uniform rule: macros substitute only
  where the file writes `$(DTYP)`.

  **Removed:** `db_loader::override_dtyp` (the force-override's only
  consumer was `dbLoadRecords` itself). (#14)

- **Device-support init now receives the link text of record-owned
  INP/OUT.** Record types that declare INP/OUT in their own `field_list`
  (scaler, motor, acalcout, epid, throttle — mirroring their C `.dbd`)
  routed the field to `Record::put_field` only, so the
  `DeviceSupportContext` handed every dynamic device-support factory
  `ctx.out == ""` — a factory that disambiguates hardware by parsing the
  link (C `devScalerAsyn.c` picks its board from `prec->out`) could not
  tell two boards apart. The two meanings the common link fields carried
  are split: `common.inp`/`.out` is always the link *text* the `.db` wrote,
  for every record type; `parsed_inp`/`parsed_out` is the framework's
  dispatch of that link and stays unarmed when the record type owns the
  field (the record drives the link itself — the framework must not drive
  it twice). Ownership is derived from `field_list()`, so a new C-faithful
  record type gets the correct behaviour by construction. (#12)

### areaDetector (ad-core-rs, ad-plugins-rs)

- **`NDFileNumCaptured` is published per frame in stream mode.** C++
  `NDPluginFile::processCallbacks` sets it after every successful stream
  write; the port pushed it only when the NumCapture target was reached, so
  an unbounded stream (`NumCapture=0`, the ophyd-async writer convention)
  reported `NumCaptured_RBV=0` forever and bounded streams showed no
  progress until completion. (#11)

- **`$(ADCORE)` resolves from ad-core-rs itself, not a sibling-directory
  guess.** `AdIoc::new()` built asset paths out of ad-plugins-rs's own
  `CARGO_MANIFEST_DIR` (`"../ad-core-rs"`, `"../calc"`, …) — under a
  registry checkout the sibling is version-suffixed, so `$(ADCORE)` never
  resolved and every AdIoc-based IOC died before `iocInit()` on
  `< $(ADCORE)/ioc/commonPlugins.cmd`. ad-core-rs now exports
  `AD_CORE_DIR` (the convention std-rs/scaler-rs/motor-rs already use) and
  AdIoc, mini_ioc and xrt_ioc consume it. `CALC`/`BUSY`/`AUTOSAVE` pointed
  at crates epics-rs does not ship and are dropped: AdIoc publishes a path
  only for assets it actually owns. (#13)

- **AdIoc st.cmd can now create and configure asyn ports.** AdIoc never
  registered the asyn iocsh command set, and the commands it did have
  resolved port names through a different registry than the one
  `drvAsyn*PortConfigure` published into — so the socket-detector prologue
  (Pilatus/marCCD-style `drvAsynIPPortConfigure` + EOS + trace setup) was
  either an unknown command (fatal before `iocInit()`) or a silent
  "port not found". The full asyn command set is now installed on both the
  startup and interactive shells, and every port publishes into and
  resolves through the one process registry. Additive API: `AdIoc::ports()`,
  `AdIoc::app()`, `IocApplication::startup_commands()`,
  `PortManager::with_trace_manager()`, asyn_record `port_names`/
  `unregister_port`. (#15)

- **Plugin tests no longer synchronize by sleeping.** The control→data
  param channel now carries a `Barrier` message the data thread acks only
  at full quiescence — every previously queued param change applied AND
  the array queue drained — exposed as
  `PluginRuntimeHandle::wait_params_applied(timeout)` (additive API). All
  51 sleep-synchronized test sites across ad-core-rs and ad-plugins-rs are
  converted to the barrier fence or to polling an observable the frame
  flushes — the two tests that flaked on a loaded CI runner
  (`test_rewire_ndarray_port_at_runtime`, `test_driver_to_stats_pipeline`)
  among them. The array-queue condition exists because arrays travel a
  separate channel: a param applied while an older array still waits in
  the queue would retroactively change how that array is processed.
  (#16, #17)

## v0.22.1 — 2026-07-08

Patch release. The workspace version moves to `0.22.1`; the internal crate
dependency requirements stay at `0.22.0` (caret `^0.22.0` resolves the new
`0.22.1` crates). No public API change — a bug fix plus a docs edit.

### CA client (epics-ca-rs)

- **Do not emit `NativeTypeChanged` on first connect.** `NativeTypeChanged`
  is a *transition* signal — a channel's native DBR type changing across
  reconnects (an IOC redefining the record, or a reconnect to a
  differently-typed record). On the first connect there is no prior type:
  `previous_native` is `None`, so `(None, Some) => true` in the
  `native_changed` match made every first connect emit `NativeTypeChanged`
  even though the type was merely *discovered* — the `Connected` event
  already carries it. For consumers that refetch CTRL metadata on
  `NativeTypeChanged` (rsdm's CA plugin, PyDM-style layers) this fired a
  redundant metadata round-trip on every connection, and where the connect
  handler was not idempotent it re-emitted the initial value, leaking a
  duplicate sample. The consumer-facing event is now gated on
  `previous_native.is_some()`, restoring parity with epics-base `168775775`
  (`camonitor`'s `onceConnected`-guarded type-change path — first connect
  never triggers it). The `native_changed` flag is unchanged; it still
  drives the auto-derived decoder reset in `restore_for_channel`.

### docs

- **README Motivation section de-personalized** — the first-person "As a
  controls engineer … I needed" passage is rewritten into a neutral
  project voice; substance and the concrete sim-detector example are
  unchanged.

## v0.22.0 — 2026-07-06

Minor release. The workspace version is bumped to `0.22.0` and the internal
crate dependency requirements move from `0.21.0` to `0.22.0` in lockstep. The
bump is owed by a **breaking** removal in the motor framework; it also adds two
asyn octet iocsh commands.

### motor (motor-rs, asyn-rs, epics-base-rs) — **BREAKING**

- **Removed the position-compare-output (PCO) surface.** The PCO base API had
  been ported as C parity with `epics-modules/motor` commit `05b25c1d`
  (PR #248), which adds `enablePCO` / `PCO_*` params to the base
  `asynMotorAxis` class. That commit lives only on the
  `add_position_compare_output` branch — the PR is **open and not merged** to
  `master`, and `master`'s `asynMotorAxis` has no PCO API. Tracking an unmerged
  PR as if it were upstream base API was wrong. PCO-capable drivers (Aerotech,
  Newport XPS, Galil, ACSMotion) expose PCO driver-privately (e.g. iocsh
  commands) until upstream actually merges a base interface to mirror.

  Removed surface:

  - **asyn-rs**: `AsynMotor::enable_pco` / `set_pco_config` trait hooks (a
    comment at the trait records why PCO is intentionally absent).
  - **motor-rs**: `PcoFields`, `MotorRecord.pco`, `CommandSource::PcoEnable`,
    `MotorCommand::EnablePco` / `SetPcoConfig`, the planner `PcoEnable` arm,
    device-support dispatch, the `PCO_*` record fields (descriptions +
    get/put), `SimMotor` PCO state, and the PCO tests.
  - **epics-base-rs**: `PCO_ENABLE` from the motor `pp(TRUE)` extension list.

  `PCOF` / `ICOF` / `DCOF` (PID coefficients) are unrelated and untouched.

  This removes public API from asyn-rs (trait methods) and motor-rs
  (fields / enums / record fields) shipped since `v0.18.0`, which is why the
  release is a semver-minor bump rather than a `0.21.x` patch.

### asyn (asyn-rs)

- **`asynOctetSetInputEos` / `asynOctetSetOutputEos` iocsh commands** —
  registered in `build_asyn_commands`, matching C `asynShellCommands.c`. Both
  the `IocApplication` and direct-shell registration paths gain the commands.
  The `eos` argument is escape-decoded via `raw_from_escaped` (a port of EPICS
  `epicsStrnRawFromEscaped` in libcom `epicsString.c`), so a literal `"\r\n"`
  typed in `st.cmd` becomes the two bytes CR LF. Routing reuses the existing
  `PortHandle::set_{input,output}_eos_blocking` path, so the driver remains the
  single owner of the 2-byte terminator limit. `addr` is accepted for CLI
  parity but not routed (EOS is port-wide on single-address octet ports). The
  `Get` variants are not included. Fills the long-standing gap where input /
  output EOS could not be set from iocsh.

## v0.21.0 — 2026-07-03

Minor release. The workspace version is bumped to `0.21.0` and the internal
crate dependency requirements move from `0.20.0` to `0.21.0` in lockstep,
alongside an HDF5 dependency bump and one additive HDF5 writer option.

### areaDetector plugins (ad-plugins-rs)

- **rust-hdf5 `0.2.28` → `0.3.2`**, with the `parallel` feature enabled
  (`rayon` + `deflate`) alongside the existing `threadsafe` and
  `all_filters`. The `parallel` feature parallelises HDF5
  compression/IO via `rayon` (pure Rust, no MPI), improving throughput on
  the HDF5/NeXus file writers. The `0.3.x` feature set is otherwise
  identical to `0.2.28`.
- **`AD_HDF5_FSYNC_ON_CLOSE` env var** — opt-in no-fsync fast close for the
  HDF5 plugin's standard (non-SWMR) write path. Unset (or any value outside
  `0`/`false`/`no`/`off`) keeps the durable default. Setting it falsey skips
  the close-time fsync via rust-hdf5 0.3.2's `H5File::close_no_sync`, cutting
  close latency (fsync of a large dataset dominates close — hundreds of ms)
  at the cost of durability against power/OS crash until the OS flushes its
  page cache. The file is still finalized (complete and readable) on close;
  only the fsync is skipped. SWMR is unaffected. Process-global: it applies
  to every HDF5 file the IOC writes.

## v0.20.4 — 2026-07-02

Patch release: 511 commits on top of `v0.20.3`, one commit per finding
(the `fix(...)` / `feat(...)` git log is the ledger) — 261 fixes and 58
additive parity features, plus refactors and tests. No breaking public
API changes (the new trait/method surface is additive). The sweep is
dominated by an asyn device-support port (`asyn-rs`), a `base` record and
device-support parity pass (`epics-base-rs`), and a full `procServ` port
in `epics-tools-rs`, with further module-driver, gateway, and protocol
fixes.

### asyn (asyn-rs)

Large asyn device-support and driver port:

- **Octet family**: `asynOctetCmdResponse` (stringin/waveform/lsi write a
  command then read the reply), `asynOctetWriteBinary` (waveform,
  full-NORD bytes), `write_octet` returns bytes transferred, and a
  per-record octet length cap threaded through `drv_user_create`.
- **EOS interposition**: auto-install the EOS interpose on
  `drvAsynIPPortConfigure` and the FTDI configure path, and route runtime
  EOS through the `OctetInterpose` stack (DRV-2 family).
- **Averaging / TimeSeries**: `asynInt32Average` / `asynFloat64Average`
  device support, Average Mode 1 (I/O Intr SVAL-decimation), and
  `devAsynXXXTimeSeries` waveform device support.
- **Conversions**: `asynFloat64` ao ASLO/AOFF readback + write conversion.
- **Serial / GPIB**: a Win32 serial backend, `drvAsynSerialPortConfigure`
  and serial configure with default EOS, Prologix GPIB
  (`prologixGPIBConfigure`, `AsynGpib`), and serial fd / byte counters in
  `report()`.

### base/db (epics-base-rs)

Record and device-support parity:

- **New records**: `permissive`, `state`, and the array `aCalcout` (with
  ODLY delayed output); `scalcout` ODLY/DLYA output delay.
- **Device support**: "Db State" (`devBiDbState` / `devBoDbState`), "Soft
  Timestamp" (`devTimestamp.c`), and "stdio" (`devStdio.c`).
- **Record fields / behaviour**: aSub EFLG / LFLG / SUBL / PREC / INAM,
  ai SVAL, waveform RARM / BUSY TimeSeries control, aao OMSL=closed_loop
  DOL array pull, LINR>=3 breakpoint-table linearisation for ai/ao, ao
  raw→eng readback back-convert, swait OUT-write / OEVT deferral by ODLY,
  OEVT output events for the calc-output family, and the `Q:form` info tag
  wired into the display form index.

### epics-tools (procServ)

A full `procServ` port: command-key flags with caret notation, the
control-endpoint surface (`-P` specs, interface bind, UNIX-socket
permissions, abstract sockets), C-exact child-lifecycle and
welcome-banner messages, `--coresize` / RLIMIT_CORE, `--killsig` / `-K`,
`--noautorestart` / `--oneshot`, `-e` / `--exec`, `--logfile -` to stdout,
the `PROCSERV_PID` default pidfile, `-d` / `-q` / `PROCSERV_DEBUG`, the
C-faithful `-c` / `-I` / `-n` aliases, and the `-p` / `-P` swap to match C.

### modules (modbus / mqtt / motor / optics / std)

Driver and record parity fixes across `modbus-rs`, `mqtt-rs`, `motor-rs`,
and `optics-rs`; `std-rs` throttle SYNC valueSync with OV/SIV
classification (no spurious process on non-VAL puts).

### bridge / qsrv

QSRV and dual-gateway fixes (CA and PVA gateways, pvalink), including
config-key precedence (CLI vs TOML on `clap` value source) and the
GW-series shadow-metadata / reconnect convergence work.

### pva / ca

The `pvxsr` iocsh server-report command, `$SSLKEYLOGFILE` TLS secret
logging, single-owner `ServerReport` assembly and `EpicsValue`↔PVA
value-leaf mapping, and a v6-beacon loopback test deflake.

### ad-plugins / ad-core

`rust-hdf5` bumped `0.2.23` → `0.2.28`.

## v0.20.3 — 2026-06-22

Patch release: 118 C-parity regression fixes plus 5 additive parity
features on top of `v0.20.2`, one commit per finding (the `fix(...)` /
`feat(...)` git log is the ledger). The sweep is dominated by a full
areaDetector plugin pass (`ad-plugins` / `ad-core` against
`epics-modules/ADCore` and the plugin suite) and the round-5
record-processing field-output review of `base`. No breaking public API
changes — one additive `DeviceSupport` trait-method pair (default no-op)
for the asyn output-callback ring fix.

### ad-plugins (areaDetector)

Round-3 full-plugin parity sweep against the C plugin suite plus an HDF5
file-writer overhaul:

- **HDF5**: the default layout is the C NeXus tree (not flat `/data`);
  multi-extra-dimension datasets build N+1 fixed leading axes on the
  standard and uncompressed-SWMR paths (`configureDims`, via rust-hdf5
  0.2.21→0.2.23 `write_chunk_at`); N-bit packs a reduced-precision
  datatype (degrading to lossless when unrepresentable), SZIP uses the
  nearest-neighbor mask, BLOSC defaults to byte shuffle with the correct
  `cd_values` slot order; every dataset carries its ndattribute
  element-attributes, `NDArrayNumDims` / `NDArrayDim*`, and the four
  self-describing `NDAttr*` attributes; multi-detector frames route by
  `detector_data_destination`; pre-compressed arrays take a direct chunk
  write; performance / attribute datasets chunk at the C targets; string
  attribute datasets are rank-1 fixed-length `H5T_C_S1`.
- **Codec**: `bslz4` rewritten to the canonical bitshuffle+LZ4 byte
  format, Blosc `cd_values` use the standard `H5Zblosc` slot order and
  default clevel 5, and the codec processor is compression-aware so
  Decompress receives compressed input.
- **Plugins**: a full `NDPosPlugin` (17 params, XML position parsing,
  `ExpectedID` stepping, `NDPos_CurrentPos`); ROI / ROIStat color
  collapse, RGB `dataType`, edge clamping, and rank-dispatched stats;
  Stats centroid/profile rank guards and `HIST_*` int32 typing; Process
  auto offset/scale arming the next frame, per-frame flat-field validity,
  and C clip order; Overlay shape ordinals, independent Cross arms,
  inclusive Rectangle bounds, and `>=128` text skip; FFT rank from input
  ndims at padded length; CircularBuff NaN/Inf trigger guard, pre-count
  validation, octet status, and per-frame trigger posts;
  Attribute / AttrPlot reset-on-any-write and missing-attribute skip;
  plus JPEG RGB, Bayer borders, netCDF globals, standalone TimeSeries
  ingest, Scatter rerouting, and false-color LUTs.

### ad-core

`NDArrayPool::convert` sums binning windows in the target type; RGB→mono
is unweighted `(R+G+B)/3` truncated; `NDArrayCallbacks=0` withholds
downstream delivery; plugin output publishes `NDCodec` /
`NDCompressedSize`; `NDDimensions` post at fixed `ND_ARRAY_MAX_DIMS`; a
`MinCallbackTime`- or StdArrays-throttled frame is not counted as
dropped; StdArrays serves its waveform regardless of `NDArrayCallbacks`;
scatter reroutes past full consumers; `destination_matches` replicates
`attrIsProcessingRequired`; file-plugin control attrs honor C
string-typed reads.

### base/db

Round-5 record-processing field-output review, one fix per finding:
`calc` / `calcout` `VAL` token reads the previous result; `ao`
Incremental `DOL` increments from `PVAL`; a constant `DOL` is applied
once at init; a `calcout` `ODLY` delaying cycle defers `FLNK` and
`VAL` / `OVAL` monitors; `sel` Specified mode fetches only the selected
input and freezes on a failed fetch; `seq` reads `DOLn` back into `DOn`
and coerces it; `dfanout` folds an `OUT`-link failure into the same-cycle
`LINK_ALARM`; `ai` `RVAL` posts with `VAL`'s raw monitor mask; analog
`checkAlarms` returns early on `UDF`; `waveform` / `aai` / `aao` post
MPST/APST On-Change with a byte-exact `epicsMemHash`; `fanout` / `seq`
`SHFT` defaults to -1; `sub` / `aSub` run on the main engine. Plus
db-load common-field string coercion, `DBF_MENU` label resolution (load +
runtime), `UTAG` load, array `DBR_GR` / `DBR_CTRL` limit metadata, and
non-`Double` input-link coercion.

### asyn

Array I/O Intr converts to the record's interface element type; an
`asyn:READBACK` output record reads the driver callback back into `VAL`
instead of re-writing it (fixing the AD `Acquire` re-trigger loop), and
its callback ring stays balanced when the readback races the record's own
put so the bo returns to Done after a fast acquire (C
`devAsynInt32.c::outputCallbackCallback`).

### trap-write / std / scaler / bridge

`asTrapWrite` Before/After is owned by an RAII guard that fires AfterWrite
on every exit path; `devTimeOfDay` formats the TSE-resolved timestamp;
scaler value-changes post `DBE_VALUE` only; QSRV `String`→integer PUT
uses C base-0 radix.

### optics / mqtt / procserv (synApps)

`optics`: `Io` flux / absorption-coefficient and scaler-`DESC` parity,
and `table` YANG offset rotation, limit zeroing, speed restore, and
Newport user limits. `mqtt`: octet value terminates at the first NUL,
FLAT STRING stores verbatim, FLAT numeric rejects surrounding whitespace.
`procserv`: RFC1143 telnet negotiation and manage-procs info-file format.

### tests

`examples/regression-ioc` gains the J–S family batch (event-MASK routing,
`.PROC` force-process, MS-link alarm propagation, `DBE_PROPERTY` posting,
duplicate-post suppression, array `DBR_GR` / `DBR_CTRL` limits,
record-specific `DBF_MENU`, `UTAG`→PVA userTag); `examples/sim-detector`
gains an end-to-end `Acquire` readback regression.

## v0.20.2 — 2026-06-15

Patch release: 46 C-parity regression fixes plus 2 additive parity
features (asyn runtime enum re-propagation, kohzu/ml-mono tweak
buttons) on top of `v0.20.1`, one commit per finding (the `fix(...)` /
`feat(...)` git log is the ledger). No public API changes. The
output-form sweep covers asyn device support, base/db monitor +
conversion, CA `READ_NOTIFY` error replies, the native PVA monitor and
the QSRV/gateway, motor readback, and the std / scaler / optics synApps
modules.

### asyn

The round-1 asyn parity batch against `epics-modules/asyn` closed
device-support, conversion, and policy gaps:

- Reads surface driver alarm state: I/O Intr and scalar reads map the
  stored param `asynStatus` to a record alarm (C
  `devAsynInt32.c:561-563/843-847`), `callParamCallbacks` skips
  undefined scalars (C `asynPortDriver.cpp:845`), and the asyn record
  raises READ/WRITE/COMM severities with an overflow `MINOR` (C
  `performIO`).
- Conversion parity: `asynInt32` ai routes raw to `RVAL` and runs
  `convert` (C `processAi`); `asynFloat64` ai applies `ASLO`/`AOFF` +
  `SMOO`; an octet I/O error resets the transfer fields (C
  `1547/1560-1631`).
- Queue/transport policy: strict FIFO within a priority (C
  `asynManager.c:1612-1613`), no abort of a dequeued request on the I/O
  timeout, auto-reconnect throttled to one attempt per 2s window (C
  `autoConnectDevice 712-739`), lifecycle/state ops bypass the block
  divert, and `enable`/`disable` refuses a defunct port.
- Link parsing and enums: `@asynMask` 3rd arg is signed `nbits` for
  `asynInt32`, addr/mask parse with C `strtol` base-0 (hex/octal), the
  driver `asynEnum` table propagates onto record state fields at init
  and re-propagates at runtime posting `DBE_PROPERTY`. The delay
  interpose sleeps after every char including the last; the asyn record
  `DBIT` readback queries `"bits"`, not `"csize"`.

### base/db

- A scalar `DBF_CHAR` renders signed in the `DBR_STRING` conversion.
- `MLST`/`ALST`/`LALM` seed from `VAL` at init, suppressing a spurious
  first-cycle monitor.
- An alarm-ack (`ACKT`/`ACKS`) put posts the `DBE_ALARM` mask plus a
  record-wide alarm event.

### CA

- A `READ_NOTIFY` get-failure ships a `dbr_size_n` zero body at the
  requested element count and preserves the server `ECA` code via
  `ServerError`; bad-SID handlers emit an `ECA_INTERNAL` frame before
  closing (C `logBadId`).

### PVA (native + QSRV/gateway)

- Cooked monitor builders emit an empty overrun bitset, and the monitor
  INIT reply subcommand is the state-derived `0x08`, not echoed (pvxs
  `servermon.cpp 135,174-176`).
- A QSRV plain-array group member advertises a scalar-array leaf (pvxs
  `iocsource.cpp:632-643`); the PVA gateway forwards the upstream
  `changedBitSet` to cooked monitors (pva2pva `moncache.cpp:142,189`).

### motor

- `DIFF`/`RDIF` re-post on every device-callback pass (C `3764-3767`);
  `LOAD_POS` leaves `RBV` in the pre-`LOAD_POS` frame (C `3771-3817`).

### std

- `timestamp` posts `VAL` only when the rendered string changes (C
  `timestampRecord.c:152-163`) and rounds the `%03f` fractional field
  to the nearest ms; `epid` `VAL` deadband is owned solely by
  `check_deadband_ext` (C `epidRecord.c:346-374`), and the `OUTL` write
  is gated on `fbon` with early returns.

### scaler

- The soft driver disarm clears counts unconditionally (C
  `drvScalerSoft.c:315-329`); `S1..Snch` re-post with `DBE_LOG` on
  every idle process (C `scalerRecord.c:770-787`).

### optics (synApps)

- `orient`: the Mode constraint mapping matches the C menu order
  (`orient.h 27-29`), and a singular A0/OMTX recalc publishes identity,
  not a stale matrix.
- `kohzu`/`ml-mono`: implements the E/lambda/theta tweak (inc/dec)
  buttons, writes the forbidden-reflection Alert flag from
  `calc2dSpacing`, reverts setpoints to the prior command on a
  soft-limit violation; a standalone ml-mono Y move retracks `yOffset`
  and the Z setpoint.
- `PF4`: Al/Ti/Glass use the analytic absorption-length fits (not the
  Chantler table); `filterAl/Ti/Gl` post only when a blade uses that
  material and the bank is on; `invTrans` posts only when `trans > 0`,
  via a single emitter.
- `flexCombinedMotion`: a standard-mode give-up no longer writes
  `{FM}.VAL`.
- `QXBPM`: `set_defaults` preserves the calibrated offsets, and
  `pos:x`/`pos:y` divide unguarded to match C `NaN`/`Inf`.

### Tooling

- New `examples/regression-ioc` end-to-end harness boots a real
  in-process CA+PVA IOC and pins recurring bug-fix families
  (v0.15.x–v0.20.x) over the wire (11 tests, `publish = false`).
- Lockfile: `aes` `0.9.0 -> 0.9.1` (`0.9.0` yanked).

## v0.20.1 — 2026-06-13

Patch release: two C-parity regression fixes on top of `v0.20.0`. No API
changes.

### Motor: `caput` to a motor field moves the motor again

`v0.20.0` added `"motor"` to the `dbPutField` pp-field processing gate
(`fix(base)` `750851bd`), so a CA put to a `pp(TRUE)` field re-processes
the record only when `SCAN=="Passive"` (C `dbAccess.c:1263-1268`). But
`motor.template` shipped `SCAN="I/O Intr"` — a Rust-only hack to route
SimMotor poll feedback through `setup_io_intr` — so `SCAN != Passive`
and a `caput` to `VAL`/`DVAL`/`RVAL`/`JOG`/... no longer re-processed:
the motor sat idle. `kohzuCtl`'s coordinated moves write `VAL` through
the same gated put path, so the kohzu DCM was a victim too.

The structural cause was that `setup_io_intr` wired poll feedback *only*
for `SCAN=="I/O Intr"`, forcing a motor to choose between poll feedback
(needs `I/O Intr`) and put re-processing (needs `Passive`) when it needs
both. C has no such conflict: `motorRecord` stays `SCAN="Passive"`
(`dbCommon` default) and its asyn `statusCallback` does
`dbScanLock`+`dbProcess` on every readback regardless of `SCAN`.

Fix (`fix(motor)` `12b666fb`): the device support is now authoritative
over its own callback-driven processing via the new
`DeviceSupport::io_intr_scan_independent()` (default `false`; `motor` →
`true`). The I/O Intr wiring processes a record on every callback pulse
when `SCAN=="I/O Intr"` **or** the device reports independence, and
`motor.template` reverts to `SCAN="Passive"`. Behavior is unchanged for
every device that keeps the default.

### asyn: revive the SCAN-independent readback path

`fix(asyn)` `4507d164`: an asyn record flagged
`info(asyn:READBACK,"1")` on a non-`I/O Intr` scan (upstream PRs
#60/#208 — output records that follow driver-side changes regardless of
`SCAN`) had a working `io_intr_receiver` but was never wired end to end,
because the old `setup_io_intr` SCAN gate dropped it. The asyn adapter
now overrides `io_intr_scan_independent()` to `self.asyn_readback`, so a
readback-flagged record is wired and processed on every interrupt
callback even at `SCAN="Passive"`. Records without the info tag are
unaffected.

## v0.20.0 — 2026-06-13

Minor-major release: the motor record completes a full C-parity sweep
against `epics-modules/motor` `motorRecord.cc`, and the monitor
subsystem gains per-field DBE event masks end to end. The version bumps
to `0.20.0` (not a patch) because the motor driver-forward work adds
variants to the public exhaustive `MotorCommand` enum and methods to the
`AsynMotor` trait — a semver-breaking API change.

### Breaking changes

- `MotorCommand` gained `SetPidGain`, `SetHighLimit`, and `SetLowLimit`
  variants so PID-gain (`PCOF`/`ICOF`/`DCOF`) and soft-limit
  (`HLM`/`LLM`/`DHLM`/`DLLM`) puts forward to the driver, mirroring C
  `special()` (pidcof `3003-3026`, soft-limit `4076-4328`). Matching on
  `MotorCommand` exhaustively now requires handling the new variants;
  `AsynMotor` provides default implementations so existing drivers
  compile unchanged.
- New motor fields: `RHLS`/`RLLS` raw limit-switch readbacks, `VERS`
  driver-version, and the momentary command fields `SSET`/`SUSE`/`FOF`/
  `VOF`.

### Motor record C-parity

The round-3 parity sweep closed the remaining `do_work` / `process` /
`special` divergences (one commit per finding; the `fix(motor):` git log
is the ledger). Highlights:

- Closed-loop DOL read failure drives UDF (C `1999-2005`); the
  `LOAD_POS` block exempts the offset-only `SET` redefinition (C
  `2206-2227`); RDBL-error refusal gates only positional moves (C
  `2418-2453`).
- Retry / MIP timing: `RMOD_I` re-arms the settle watchdog
  unconditionally (C `1432-1438`); post-delay retry evaluation gates on
  MIP motion bits (C `1427`).
- The move-block entry gate (`dval != ldvl || !dmov`, C `2241`) now
  refuses an exact same-target re-put after a MISS give-up, falling to
  the chain-end implicit `GET_INFO` (C `2540-2557`) instead of
  re-dispatching. A consequence: an exact same-target re-put no longer
  pulses `DMOV`; sub-step (`< 1` step) requests still do.
- The `dbPutField` processing gate now models the `motorRecord.dbd`
  `pp(TRUE)` set (plus five `special()`-transport extension fields), so
  a put to a non-`pp` field no longer runs a spurious process pass
  (extra FLNK / monitors / implicit `GET_INFO`).

### Monitor posting — per-field DBE masks (epics-base-rs)

- `MonitorEvent` now carries the per-event DBE mask (C
  `db_field_log.mask`), and `ProcessSnapshot` carries per-field posting
  masks, restoring C `db_post_events(field, mask)` granularity: the
  deadband-tracked field narrows per crossing (MDEL → `DBE_VALUE`,
  ADEL → `DBE_LOG`), and the alarm fields post with their individual C
  masks (`SEVR`=`DBE_VALUE`, `STAT`/`AMSG`=`DBE_ALARM`|`DBE_VALUE`).
- The SIMM (simulation) monitor tail now posts per-field with change
  detection and honors the MDEL/ADEL deadband, instead of re-sending
  `VAL`/`SEVR`/`STAT` on every simulated cycle under one shared mask.
- The `process_local` `LCNT` reentrancy guard raises `SCAN_ALARM`
  exactly once (C `dbAccess.c:544-557`) rather than re-posting the
  unchanged alarm fields on every reentrant attempt past the threshold.

### QSRV group monitor (BRIDGE-79)

- A group monitor now narrows each member's marked leaves to the wire
  fields the event's update type actually assigns: the self-triggered
  field uses the event's own DBE mask intersected with
  `DBE_VALUE|DBE_ALARM|DBE_PROPERTY` (pvxs `groupsource.cpp:331-337`),
  while other triggered targets keep the `Value|Alarm` refresh. An
  alarm-only post no longer re-sends the value leaf, and an
  archive-only post contributes no self leaves.

### Other fixes

- `optics`, `ca`, `asyn`, `server`, and the `mini-beamline` example
  received targeted parity / correctness fixes (see the `fix(...)` git
  log).
- `asyn-rs` now enables the `epics` feature by default.

## v0.19.2 — 2026-06-11

Patch release making the cross-platform CI matrix introduced in `v0.19.1`
fully green. `v0.19.1` fixed the Windows *build*; this release fixes the
Windows and macOS *test and runtime* failures the matrix then surfaced on
the previously-untested cells (Windows × {x86_64, arm64}, macOS arm64).
No API changes; behavior on the already-passing Linux x86_64 path is
unchanged.

- Windows `Instant` panics ("overflow when subtracting duration from
  instant"): `Instant` is QPC-since-boot on Windows, so `Instant -
  Duration` panics whenever machine uptime is shorter than the span.
  Fixed the `IfaceMap::new` `last_refresh` seed (a back-dated `Instant`
  that took down every NIC-enumerating test) and two production
  rolling-window prunes — the CA circuit-breaker failure window and the
  CA UDP rate-limiter GC — by reformulating as
  `saturating_duration_since` instead of subtracting from an `Instant`.
- Windows `SystemTime` precision: `Snapshot` timestamps now hold
  nsec-precise `WallTime` instead of `SystemTime`, which truncates
  sub-100 ns on Windows (FILETIME is 100 ns granularity).
- Loopback NIC enumeration order: Windows does not enumerate the loopback
  at socket index 0. The `recv_*_with_drop_count` tests that read
  `sockets.first()` now bind a single loopback socket so the socket the
  method reads is the one the test sends to on every platform.
- PVA `ORIGIN_TAG`: receive the loopback-multicast forward on the
  `lo_mcast` socket itself and drop the same-port co-bind that failed to
  bind on Windows.
- macOS timing-fragile test: the circuit-breaker half-open cooldown test
  now asserts the doubled-cooldown value directly instead of racing a
  `thread::sleep` lower bound against it, which flaked under macOS CI
  load.
- Detector examples: skip the idle-frame writeback when the asyn port is
  torn down on shutdown, removing a teardown-race error on `exit`.
- Portability hygiene: the `check_path` test uses the platform temp dir
  rather than a hard-coded `/tmp`; the Windows `iocsh` prompt no longer
  pads spaces after `epics>`; dropped an unused `spvirit-server` dev
  dependency that broke the windows-arm64 build; scrubbed inert
  `spvirit` references from comments and test names.

## v0.19.1 — 2026-06-11

Patch release fixing cross-platform builds. `v0.19.0` did not compile on
Windows: the wildcard UDP collector's original-destination recovery in
`epics-pva-rs` referenced the `libc` crate (a `cfg(unix)`-only
dependency) without `#[cfg(unix)]` gating, so a Windows build failed with
`error[E0433]: failed to resolve: use of unresolved module or unlinked
crate 'libc'`. No API changes; Unix behavior is identical to `v0.19.0`
and consumer code builds unchanged.

- Gate the Unix-only UDP orig-dest recovery path behind `#[cfg(unix)]`
  with non-Unix fallbacks, fixing the Windows build break.
- Recover each datagram's original destination on Windows via the
  Winsock `WSARecvMsg` extension function plus `IP_PKTINFO`/
  `IPV6_PKTINFO`, mirroring the Unix `recvmsg`/cmsg path (pvxs
  `os/WIN32/osdSockExt.cpp` parity).
- Select the v4 orig-dest socket option by IP-stack family
  (`linux`/`android` → `IP_PKTINFO`; the BSD/Apple family, including the
  `IP_PKTINFO`-less freebsd/openbsd/dragonfly → `IP_RECVDSTADDR`)
  instead of a `linux`/`not(linux)` split, fixing an `android` build
  break where `libc::IP_RECVDSTADDR` is undefined.
- `epics-bridge-rs`: gate a Unix-only `GatewayCommand` import behind
  `#[cfg(unix)]` to silence a Windows-only unused-import warning.
- CI: add a cross-platform build matrix (macOS / Linux / Windows ×
  arm64 / x86_64) that builds and tests the whole workspace per cell.

## v0.19.0 — 2026-06-11

A large C/C++ parity-hardening release: 761 commits since `v0.18.6`
(integration merges included), dominated by ~557 parity/bug fixes across
the native PVA protocol, the QSRV/bridge gateway and pvalink, CA, asyn,
and base/db, plus ~66 additive features.

Versioned as a minor (`0.19.0`) bump given the breadth of the change,
which includes source-facing trait-contract refinements (e.g. the
`ChannelSource` cluster) accumulated since `v0.18.6`. No commit in the
range carries an explicit breaking-change marker (`feat!`/`fix!`), but
external source/driver authors implementing the affected traits should
review those surfaces before upgrading; consumer code that only uses the
client/server/IOC APIs is expected to build unchanged.

### Native PVA protocol (epics-pva-rs)

- Typed multi-field PUT path (`PutLeaf`, no stringify); GET-with-request-
  value client API; `ChannelArray` (cmd 14) operation surface; `PUT_GET`
  `getGet`/`getPut` subcommands gated behind a `serve_put_get` capability.
- pvRequest: typed record options + a `RawPvRequest` escape hatch;
  effective `Config` with `expand()`; per-client UDP `SEARCH` config; a
  core wildcard UDP collector with orig-dest fanout; requester endpoint
  in `SEARCH` advertisements.
- CLI: `pvget`/`pvmonitor` `Value::format()` `-F tree|delta` and `-#`
  array-limit; `pvput` JSON-value args, NTEnum-by-label, and the legacy
  positional bare-token array form; `pvinfo -D` effective-config report;
  default NTTable rendering via Base `printTable` parity.
- Monitor overrun carried through coalesce into the wire bitset; a
  periodic client channel-cache cleaner.

### QSRV / bridge (epics-bridge-rs)

- pvalink folded into the `qsrv` feature (default-on PVA links); pvalink
  is NOT held by the iocInit external-link wait (pvxs parity — it opens
  in the background); pvxs async shared-channel owner for OUT links;
  alarm split into an ungated snapshot + a gated contribution; remote
  `timeStamp.userTag` adopted on `time=true` links.
- QSRV: group loading wired into the IOC startup lifecycle; `asTrapWrite`
  put-logging on every PUT via `WriteGrant`; EPICS `$` long-string field
  modifier; pvxs-compatible `pvxsl`/`pvxgl` diagnostics; `DbSubscription`s
  gated on PVA monitor `START`/`STOP` (onStart parity).
- CA/PVA gateways: ACF/access enforcement; no-cache forwarding modes;
  C-compatible report files + split downstream/upstream routing and
  cache-timeout knobs; procfs-derived load/CPU and event/post-rate stats;
  control PVs for caput-triggered commands.

### base / db / records (epics-base-rs)

- DBF link-class types + a canonical per-field link classifier; a unified
  `macLib` expander (full macro language in autosave); shadowed
  `DBR_GR`/`DBR_CTRL` metadata + `DBE_PROPERTY` on `ProcessVariable`.
- sseq driven as a per-step async PACT machine with concurrent `WAITn`
  put-callbacks; a PACT async-record re-entry primitive; live
  `DOL`/`LNK`/`checkLinks` diagnostics.
- calcout link-status menus (`INAV`..`OUTV`); simulation blocks for
  `mbbo`/`histogram`/`waveform`/`aai`/`aao`; `lsi`/`lso` `MPST`/`APST`
  menuPost fields.
- iocInit external-link wait gated to the CA facility's local-target
  links (C `dbCaRun`/`dbLink.c` parity) — non-local CA links and
  `pva://` links no longer block startup; `DBF_USHORT`/`DBF_ULONG` are
  first-class field types (signed-literal `strtoul` parity).

### CA (epics-ca-rs) / asyn (asyn-rs) / drivers

- CA: cumulative subscription event posted/processed counters; gateway
  `serverEventRate`/`serverPostRate` from downstream `CaServer` stats.
- asyn: default port trace mask is `ERROR` only (C `asynManager.c`
  parity); immediate trace-readback posts on a trace change; abort an
  in-flight async request on `AQR`; off-scan-thread `performIO` on
  `can_block` ports.
- ad-core: ProcessPlugin "no input array cached" warning gated behind the
  asyn `WARNING` trace mask; `DBF_USHORT`/`DBF_ULONG` → `NDAttr` mapping.
  motor: `DOL`/`RDBL`/`RLNK` link wiring. procserv: read-only log/viewer
  port (`-l`/`--logport`, `--restrict`) and `-F`/`--timefmt` banner.

See the `git log v0.18.6..v0.18.7` history for the full per-commit audit
trail.

## v0.18.6 — 2026-05-27

A parity-hardening release. Multiple rounds of C/C++ parity audit against
EPICS base, libca, and pvxs land fixes across all four core crates;
server/client TLS identity handling is tightened; the two `0.18.5`
breaking API changes are reverted to their `0.18.4` shapes; and a batch
of additive helpers is added for source/client authors.

**API compatibility.** The two breaking changes introduced in `0.18.5`
are reverted to their `0.18.4` shapes — `ArrayFilterConfig.incr` is a
`pub` field again (still held `>= 1`, now via the clamping `incr()` read
accessor), and `ChannelSource::subscribe_checked_opts` returns
`Receiver<PvField>` again. Code written against `0.18.4` builds
unchanged; code that adapted to the `0.18.5` shapes must revert those two
call sites. Everything else new in this release is additive.

### Parity fixes (EPICS base / libca / pvxs)

- **epics-base-rs** — post `DBE_PROPERTY` on metadata-field writes;
  post `VALUE|LOG` for non-VAL writes on Passive-scan records and strip
  `VALUE|LOG` (not only `VALUE`) on deadband bypass; honor CPP vs CP link
  scan-gates; populate control-info limits for `int64in`, `ao`/`longout`/
  `int64out`, and `waveform`/`aai`/`aao`/`compress`; defer CA
  `WRITE_NOTIFY` completion until the whole link chain settles; iocsh
  macro/redirect/`#-` fixes.
- **epics-ca-rs** — implement the `$` long-string channel suffix; reject
  `EVENT_ADD` masks of 0 or above `UCHAR_MAX` (after channel lookup);
  honor record precision and enum state-labels in `DBR_STRING`
  conversion; correct `send_ca_error` payload size for extended-header
  requests.
- **epics-pva-rs** — RPC `INIT` sends type + full value; `GET_FIELD`
  slow path cancels on teardown; `CONNECTION_VALIDATION` buffer size,
  server-derived roles, and anonymous/ca credentials; correct
  `QosFlags` `MONITOR_START`/`STOP`; NT type-ids and
  timeStamp/valueAlarm/display/alarm fields; beacon, SEARCH /
  SEARCH_RESPONSE, and discovery-pong handling; monitor flow-control.
- **epics-bridge-rs (gateway)** — ACF/access enforcement and read-only
  defaults; preserve upstream alarm/timestamp on forwarding; qsrv
  trigger resolution, deterministic group field order, and group-PUT
  validation; pvlist `DENY FROM` fail-closed; RPC gated as WRITE-class.

### TLS hardening

- Reject embedded-NUL and empty CN/SAN/issuer in cert identity mapping.
- Request a client certificate by default, matching pvxs
  `SSL_VERIFY_PEER`.
- Resolve server keychain + options PVAS-first, closing a fail-open gap.
- Populate the x509 authority from the trust store on a partial chain.

### New API surface (additive)

- **epics-pva-rs** — `SharedArray<T>` copy-on-write container; `util`
  module (Escaper / SigInt / Indented / Detailed / Timer / MPMCFIFO
  analogues); `MonitorControlOp` + `PostError` and the op-handle surface
  for source authors; discrete `errors::*` exception types alongside the
  `PvaError` enum; `config::apply_defs` env-override helper;
  `PvaClient::request()` pvRequest-builder entry point.
- **epics-ca-rs** — `ca_version()` version string; `CaChannel::v42_ok()`
  capability check; `MonitorHandle::channel()` / `subid()`; a `CaChannel`
  user-data slot (set/get/clear); runtime client user/host-name override
  (applies to new circuits only).

## v0.18.5 — 2026-05-22

The largest functional-review batch to date, plus a broad CA/PVA
wire-protocol parity sweep against EPICS base and pvxs. CA client
tooling reaches flag parity with the C `caget`/`caput`/`camonitor`/
`cainfo`; the native PVA server/client gain report counters, monitor
pause and `onStart` edge callbacks, and pipeline-window watermarks; the
CA/PVA gateway enforces ACF rules and PVA credentials; and the parity
sweep (BFR / PVXS-SR findings) closes monitor, RPC, and PUT lifecycle
and flow-control divergences.

**Breaking changes (vs `0.18.4`, within the `0.18.x` line):** two public
API shapes changed.

- `epics_base_rs::server::database::filters::arr::ArrayFilterConfig.incr`
  changed from a `pub` field to a private field. Construct via
  `ArrayFilterConfig::new()` / `Default` (both clamp `incr` to `>= 1`);
  read it through the `incr()` accessor. Struct-literal construction of
  this type no longer compiles. The field is private on purpose: the
  slice helpers divide and step by `incr`, so the `>= 1` invariant is
  held by construction rather than re-checked at every use.
- `epics_pva_rs::server_native::ChannelSource::subscribe_checked_opts`
  changed its return type from `Receiver<PvField>` to
  `Receiver<MonitorUpdate>` (BRIDGE-FR-12: the cooked monitor stream now
  carries the trigger `marked` bitset). External `ChannelSource`
  implementations that override this method must update the return type;
  a source that owns its record directly can wrap its `subscribe_checked`
  stream with the new `plain_monitor_updates` helper (`marked: None`).

### epics-ca-rs — client tooling flag parity and circuit accounting

- **CA-FR-1** — the CA server now evaluates CALC-gated ACF rules.
- **CA-FR-2** — channel/operation id allocation (cid/ioid/subid) is
  registry-owned and collision-checked.
- **CA-FR-3** — channels are priority-aware; virtual circuits are keyed
  per `(address, CA priority)`, and `ca_get_ioc_connection_count` now
  counts one circuit per `(addr, priority)` rather than per distinct
  address (matching libca `caServerID` / `cac::circuitCount`).
- **CA-FR-4** — `caget -d` requests the exact DBR type (not a class
  band); `caput -S` writes a NUL-terminated `DBR_CHAR` array, checks
  ENUM type first, and escape-decodes; `camonitor` honors `-m` event
  masks (default `VALUE|ALARM`, invalid letters warn and revert) and
  `-t` timestamp rendering modes (`r`/`i`/`I` baselined on the first
  server stamp); `cainfo -s` emits client-status diagnostics.
- **CA-FR-5** — reusable synchronous group with test/reset/stat.
- **CA-FR-8** — channel filters run on the READ and `SimplePv` paths.
- Monitor delivery hardening: `EVENTS_ON` resume is no longer lost in
  the flow-control gate, and pause coalescing folds the producer
  overflow slot rather than only the receive side.

### epics-pva-rs — server/client features and parity fixes

- **PVA-FR-1** — compound arrays preserve null elements.
- **PVA-FR-2** — per-connection (client) and per-channel (server) report
  counters with credentials and reset.
- **PVA-FR-4** — monitor watermarks fire from the pipeline window;
  composite sources now report the **owning** source's watermark levels
  (resolved through the async `has_pv` owner check) instead of the first
  source returning any levels.
- **PVA-FR-5** — `any` no longer advertises a degraded descriptor.
- **PVA-FR-6** — `pvput-rs` supports `field=value` multi-field
  assignment.
- **PVA-FR-7** — `PvaOperation::wait` is retriable after a timeout.
- **PVA-FR-8** — server monitor pause holds the latest update.
- **PVA-FR-9** — distinct `PvaError::Interrupted` vs `Timeout`.
- **PVA-FR-10** — the MONITOR overrun bitset is carried into the
  server-side squash.
- **PVA-FR-11** — server monitor `onStart(bool)` edge callback.
- **PVA-FR-12** — one-shot operations fail at the op timeout instead of
  hanging.
- Broad parity sweep (BFR-4..15, PVXS-SR-5/9/21): RPC EXEC malformed
  args are fatal rather than coerced to Null (BFR-4); GET/PUT/RPC
  last-request (`0x10`) lifecycle (BFR-5); GET_FIELD on an unknown SID
  replies an error instead of a fabricated Variant (BFR-6); PROCESS INIT
  pvRequest routes through the structured decode boundary (BFR-8); raw
  monitor re-encode errors on a missing/malformed overrun bitset and
  terminates on cross-endian re-encode failure (BFR-9/11/14); MONITOR
  finish routes through the read-loop owner so the op is removed
  (BFR-12); error replies echo the request data subcmd (BFR-13); in-
  flight data-phase EXEC is gated and re-EXEC ignored (BFR-15); `ackAny`
  is a true percentage of the queue (PVXS-SR-5); inbound message size
  defaults to unbounded with an opt-in cap (PVXS-SR-9); a panicking
  source handler becomes an exec error reply (PVXS-SR-21).
- Pipeline/flow-control: malformed MONITOR ACK resets the connection
  instead of fabricating credits; ACK refill saturates the window
  instead of wrapping; the initial monitor snapshot consumes a window
  credit; `ackAny` clamps watermarks at `ackAt-1`.
- Server `_filter` chain applies to the initial monitor snapshot (not
  just updates) and fails closed rather than fabricating a value leaf.
- Bulk-PUT throughput benchmark (in-process + external IOC) and an
  expanded pvxs-captured golden suite (NTTable / NTURI descriptors).

### epics-base-rs — access control, monitor accounting, arr filter

- **CA-FR-1 / PVA-FR-3** — the access gate evaluates CALC via the `INP*`
  resolver and matches role UAG members against the account string or
  the roles slice.
- **CA-FR-6** — `SimplePv` emission honors the `DBE_*` subscriber mask.
- **CA-FR-7** — table-driven `dbr_buffer_size` matching C `dbr_size_n`.
- **BFR-10** — record-field monitor overflow routes through the shared
  drop-accounting owner.
- arr filter: `incr >= 1` holds by construction (private field +
  clamping constructors, not a runtime clamp), and the filter no-ops at
  length `<= 1` so count and value agree on scalars.

### epics-bridge-rs — CA/PVA gateway and QSRV

- **BRIDGE-FR-1/2/10** — CA gateway ACF read/monitor enforcement, ALIAS
  serving, host-scoped `pvlist` `DENY FROM`.
- **BRIDGE-FR-3/4** — CA link alarm severity modifiers and metadata
  getters.
- **BRIDGE-FR-5/8/11/14** — PVA gateway credential preflight,
  credentialed CREATE_CHANNEL, reachable pause watermark, credential-
  scoped flush/drop.
- **BRIDGE-FR-6/7/12** — QSRV group monitors subscribe the configured
  member field, meta value-event mask, explicit trigger target sets.
- **BRIDGE-FR-9/13/15/16** — pvalink legacy suffix parsing, disconnected
  stale-read alarm, `link_names` for `iocInit` wait, `proc` `ProcMode`
  enum.

## v0.18.4 — 2026-05-20

`epics-ca-rs` monitor-delivery hardening + a new client-side
per-subscription pause API, and an `epics-pva-rs` NTNDArray wire-shape
fix.

### epics-ca-rs — monitor delivery no longer drops the latest value

- The CA client used to deliver monitor updates with
  `try_send` into a bounded queue (default 256) and **silently drop**
  on overflow. Under load (full test suite + Python GIL contention)
  that lost terminal transitions — e.g. a motor `DMOV` 1→0 — so an
  ophyd `MoveStatus` could hang forever. Delivery now coalesces: on a
  full queue the latest value is kept in a per-subscription slot
  rather than dropped, mirroring the C IOC `dbEvent.c`
  replace-last-pending behaviour. The terminal value always reaches
  the consumer.
- The per-subscription delivery buffer is a small, single-invariant
  state machine (`error` / `ready` / `gated` cells with
  `gated.is_some() ⇒ paused`). Errors (`ECA_DISCONN`, monitor status)
  bypass pause and are delivered ahead of values; coalescing is
  uniform (latest-wins) including across a pause boundary.
- Flow control is single-owner: only a bounded-channel send/receive
  moves the per-circuit outstanding count, so the coalesce slot can't
  trip the wire-level `EVENTS_OFF` and freeze sibling subscriptions on
  the same circuit. `EPICS_CA_MONITOR_QUEUE` is clamped to at least the
  `EVENTS_OFF` threshold so a lone full channel can still engage flow
  control.
- **New API** (`MonitorHandle`, additive): `pause()` / `resume()` /
  `is_paused()` — client-side per-subscription pause with no CA wire
  message (wire compatibility preserved). While paused, value updates
  coalesce into the slot and are withheld; pre-pause channel backlog
  and connection/terminal errors are still delivered.

### epics-pva-rs — NTNDArray descriptor matches pvxs

- `nt::nd_array::nt_nd_array_desc` drifted from pvxs
  `nt.cpp::NTNDArray::build`: the `value` union enumerated variants in
  ScalarType-enum order and the `dimension` element had an empty
  `struct_id`. Aligned to pvxs (signed-then-unsigned variant order;
  `dimension_t` struct id) and verified with pvxs's own `pvxget`
  against the Rust server. `NdArrayBuffer::selector` indices updated to
  match.
- Expanded the pvxs wire-golden suite to 90 byte-exact cases now
  derived from bytes captured at run time from `libpvxs`
  (`tools/pvxs-golden-capture/`) rather than hand-read from source —
  scalars, scalar arrays, Size boundaries, sub-structure/union/variant,
  Status, headers, BitMask, NT descriptors, floating-point specials,
  UTF-8.

## v0.18.3 — 2026-05-20

Build fix for non-macOS targets. `v0.18.2` is yanked from crates.io.

- `epics-ca-rs` — `addr_list.rs` read the point-to-point destination
  address through `libc::ifaddrs::ifa_dstaddr`, a field that exists
  only on macOS/BSD. The Linux `ifaddrs` struct carries the
  `dstaddr`/`broadaddr` union as a single `ifa_ifu` field, so
  `v0.18.2` failed to compile on Linux. The lookup is now
  `cfg`-selected (`ifa_ifu` on Linux, `ifa_dstaddr` elsewhere); the
  enclosing `ifa_dstaddr_for_ipv4` walk is already `#[cfg(unix)]`, so
  Windows is unaffected. Verified with `cargo check` for
  `x86_64-unknown-linux-gnu` and `x86_64-pc-windows-gnu`.

## v0.18.2 — 2026-05-20

Follow-up to `v0.18.1` (which was tagged but not published to
crates.io). Carries everything in the `v0.18.1` section below plus:

- `epics-pva-rs` — the pvRequest builder no longer flattens dotted
  field paths. `field(a.b.c)` now nests `a { b { c {} } }` in the
  request structure instead of emitting a single literal `a.b.c`
  member, so `request2mask` resolves the intended leaf.

## v0.18.1 — 2026-05-20

Regression-hardening point release on top of `v0.18.0`. Rolls up the
`epics-pva-rs` / `epics-bridge-rs` deferred punchlists, the parallel
gateway/QSRV/pvalink track work, and a full merge-regression review of
the integrated branch.

### Merge-regression review

A merge-regression review audited the integrated
branch for defects introduced while combining the punchlist tracks and
catalogued 37 items — 25 branch-regression candidates (`MR-R1`..`MR-R25`)
and 12 pre-existing defects observed during the review (`EX-R1`..`EX-R12`),
plus two post-fix items (`PF-R1`, `PF-R2`). **38 fixed at root cause; one
(`MR-R18`) verified not-reproduced.** Highlights:

- **CA server** — `WRITE_NOTIFY` busy gate now runs before side effects;
  UDP batch responder no longer reparses a stale datagram under a new
  peer; wildcard multicast responders no longer duplicate ordinary
  search replies; `TRAPWRITE` is reported from the matched ACF rule;
  denied autosize monitors emit a non-zero DBR body; initial/restore
  monitor frames pad an over-requested count.
- **CA client** — a legitimate server migration no longer surfaces as a
  false multiply-defined diagnostic; a write-side timeout closes the
  circuit instead of keeping a desynchronized stream;
  `EPICS_CA_MAX_SEARCH_PERIOD` matches the C default / lower bound.
- **PVA server** — `SharedPV` monitor queues are no longer closed by a
  cloned `MonitorOutbox` drop; role claims reach the QSRV ACF; GET /
  PUT_GET honor INIT pvRequest options; `PUT_GET` / `PROCESS` data
  phases verify the IOID's operation kind; pipeline credit is consumed
  only by emitted frames; an unadvertised auth selection reverts the
  connection credential to anonymous; server-side transformation
  filters' rewritten value reaches the wire.
- **PVA client** — `share_udp(true)` clients keep configured TCP name
  servers; `pvget_many` warm path no longer skips its own responses or
  leaks reusable IOIDs; `CMD_DESTROY_CHANNEL` cleans the `ioid_to_cmd`
  map; the pvRequest string parser can carry a `_filter` JSON value.
- **`DBF_UINT64` round-trip** — native PVA and QSRV `ulong` / `ulong[]`
  PUTs preserve the full unsigned 64-bit range (no `i32`/`f64`
  narrowing); the `arr` channel filter slices `UInt64Array` waveforms;
  pvalink OUT routes `UInt64Array` / `Int64Array` through the typed
  path; pvalink INP no longer truncates remote 64-bit values.
- **Record lock** — every foreign full-processing and record-write
  entry is routed through the advisory `dbScanLock`/`DBManyLock`-
  equivalent gate, closing the atomic-group/direct-write race the
  punchlist opened; transaction owners use `_already_locked` variants.
- **PVA gateway** — per-credential upstream clients inherit the base
  client's upstream address/transport; identity pools are keyed by
  account, method, host, and authority.

### Other fixes

- `motor-rs` — `DHLM`/`DLLM` EGU limits are preserved when a template
  loads `field(DHLM)` before `field(MRES)`.
- `ad-core-rs` / `ad-plugins-rs` — `EpicsValue::UInt64`/`UInt64Array`
  handled in NDAttribute conversion; `NdAttribute` / `NtNdArray`
  construction realigned with the current struct shapes.

Verification on the release commit: `cargo clippy --workspace
--all-targets --all-features -- -D warnings` clean,
`cargo nextest run --workspace` 4707 passed, `cargo test --doc
--workspace` 0 failed.

## v0.18.0 — 2026-05-18

First `main` release rolling up the `review/codebase-hardening-202605`
branch. `main` was at `v0.17.0`; this release encompasses everything
recorded under `v0.17.1` (C-parity hardening, 126 commits across
eleven review rounds) and `v0.17.2` (areaDetector RBV constructor-time
flag-consumption fix), plus the new entries below. See those sections
for the full audit trail.

### modbus-rs — published on crates.io as `epics-modbus-rs`

The bare `modbus-rs` name on crates.io is owned by an unrelated project,
so the workspace crate is now published as `epics-modbus-rs`. The Rust
library name is kept as `modbus_rs` via `[lib] name = "modbus_rs"`, so
consumers continue to write `use modbus_rs::...`; only the `crates.io`
package name changes. The on-disk path (`crates/modbus-rs/`) and the
workspace dep alias (`modbus-rs = { workspace = true }`) are unchanged.

### modbus-rs — absolute-mode array I/O length safety

- **fix(modbus-rs)** `read_int32_array` absolute-mode requests now use
  the record array length, not the driver-wide `modbusLength`, so a
  short waveform record never asks the device for more registers than
  it can buffer (`dac0dd6`).
- **fix(modbus-rs)** Absolute-mode array writes clamp the request
  length to `modbusLength` to prevent overrun on the device side
  (`28160ae`).
- **fix(modbus-rs)** Relative-mode array writes apply the same clamp
  for the `modbusLength`-bounded register window
  (`4b5a38c`).

Workspace: `cargo fmt --all` clean, `cargo clippy --workspace
--all-targets -- -D warnings` clean.

## v0.17.2 — 2026-05-15

Patch release.

### ad-core-rs — areaDetector static RBV records populate at IOC startup

- **fix(ad-core-rs)** Drop the premature `call_param_callbacks(0)` at
  the end of `ADDriverBase::new`. Constructor time has no record
  subscribers (`dbLoadRecords` runs strictly after), so the call
  silently consumed the change flags of every just-set parameter
  (`MAX_SIZE_X/Y`, `SIZE_X/Y`, `BIN_X/Y`, `IMAGE_MODE`,
  `NUM_IMAGES`, `NUM_EXPOSURES`, `ACQUIRE_TIME`, `ACQUIRE_PERIOD`,
  `STATUS`, `DATA_TYPE`, `COLOR_MODE`, ...) and fired
  `InterruptManager.notify` into an empty mailbox list before
  clearing the flags. Records registering during `dbLoadRecords`
  got fresh mailboxes with no buffered value and — for static
  parameters never re-set during operation — waited forever.
  Symptom on synthetic detectors (mini-beamline `MovingDotDetector`):
  `MaxSizeX_RBV` / `MaxSizeY_RBV` / `SizeX_RBV` / `SizeY_RBV` /
  `BinX_RBV` / `BinY_RBV` / `NumImages_RBV` at `VAL=0`,
  `Timestamp=<undefined>` indefinitely. Real cameras masked the
  gap by refreshing these from device polling on first acquire;
  synthetic detectors exposed it. Fix removes the call; pending
  flags now accumulate through construction and flush on the
  first post-iocInit `call_param_callbacks` (acquire start,
  write-driven update, dirty-flag handler). (`870acc3`)

  **Anchor**: `call_param_callbacks` inside an `fn new` body.
  Workspace audit shows ad_driver.rs:92 was the only constructor-time
  site; all other call sites live in operational methods
  (`prepare_array`, `write_int32`, `write_float64`, `write_*`) and
  are correct.

  Verified on a live mini-beamline IOC: after restart, `MaxSizeX_RBV=640`,
  `MaxSizeY_RBV=480`, `SizeX_RBV=640`, `SizeY_RBV=480`, `BinX_RBV=1`,
  `BinY_RBV=1`, `NumImages_RBV=100`, all with concrete timestamps. No
  regression on previously-working RBVs (`Manufacturer_RBV`,
  `Model_RBV`, `DataType_RBV`).

## v0.17.1 — 2026-05-15

C-parity hardening release: 126 commits across eleven review rounds.
Rounds 1-5 ran four parallel sub-agent teams (A: `epics-base-rs`,
B: `asyn-rs`, C: `epics-pva-rs` ↔ pvxs C++, D: `epics-ca-rs`) auditing
each crate against its C reference in worktree isolation, with each
finding gated on the global *Fixes from reported defects* +
*Invariant-driven fixes* rules (anchor → workspace `rg` → classify
every hit → bundle-fix in one commit). Rounds 6-11 focused
exclusively on `epics-ca-rs` server/client wire correctness. Each
fix carries its own audit-trail commit body; this entry is the
summary.

Workspace: `cargo nextest --workspace` 3633/3633 PASS (32 skipped),
`cargo test --doc --workspace` clean, `cargo clippy --workspace
--all-targets -- -D warnings` clean.

No wire-protocol breaking changes. Several rsrv error-emission paths
now match libca byte-for-byte where they previously diverged
silently (see CA server section below); these are bug fixes from
the libca-client perspective, not protocol breaks.

### epics-base-rs — record / processing / iocsh parity

- **fix(record)** `dbProcess` entry-level PACT guard + AsyncPending
  sets pact — closes mid-cycle re-entry hole on FLNK/scan/CA-put
  callers. C `dbAccess.c:537-559` parity (silent bail until
  MAX_LOCK=10). Owner-driven continuations use new
  `process_record_continuation` to bypass the guard
  (`16e0ff6`, `27e0bb0`).
- **fix(record)** PUTF lifecycle — keep through process cycle, clear
  on FLNK end + propagate through DB OUT/FLNK
  (`925b46f`, `7168911`).
- **fix(record)** ReprocessAfter continuation invariant — only the
  async cycle owner bypasses PACT guard; foreign callers always
  routed through `process_record_with_links` (`27e0bb0`).
- **fix(record)** `check_deadband` fires on NaN/infinity transition
  (recGbl.c parity); `rec_gbl_reset_alarms` INVALID_ALARM clamp +
  ACKS auto-raise; AMSG event posting on amsg-only alarm-message
  change; TSE=-1 always overwrites via BestTime; SDIS disable bail
  clears rpro/putf; OMSL=closed_loop honored on `dfanout`; UDF
  cleared synchronously on primary-field CA put
  (`d9aa8ea`, `73880c7`, `334f8ac`, `4d2a007`, `c3f0fdc`,
  `76645cc`, `dd6b9f5`).
- **fix(record)** `ai`/`ao` SPC_LINCONV — LINR/EGUF/EGUL puts rebase
  eoff + reprime SMOO (`544ae66`).
- **feat(record)** TPRO diagnostic on PACT entry guard (`31f57b4`).
- **feat(epics-base-rs)** calc record analog alarm limits + AFTC
  filter (HIHI/HHSV/HIGH/.../LLSV + C `calcRecord.c:339-381`
  hysteresis) (`6dc7293`).
- **fix(iocsh)** `substitute_env_vars` accepts `${NAME}` brace form;
  `substitute_macros` backslash escape blocks `\$` expansion;
  fd-numbered redirect parser (`N>` / `N>>`)
  (`63b4551`, `531ec4f`, `54fc7ac`).

### asyn-rs — paramList / trace / interrupt callback parity

- **fix(asyn-rs)** trace setters fire `asynExceptionTrace*` —
  match C asyn manager (`e3d481d`).
- **fix(asyn-rs)** connect / disconnect edge-only (no duplicate
  announces) (`e7c36fc`).
- **refactor(asyn-rs)** `set_connected` owner-API closes
  Connect-edge invariant (`3766c2c`).
- **fix(asyn-rs)** `OctetWriteRead` flushes input first — match C
  asyn (`6a2b7ca`).
- **fix(asyn-rs)** strict `get_*_strict` variants + setter
  defined-flip on first write — C parity (`ad575cf`).
- **feat(asyn-rs)** `TraceManager::output_device_*` + `asyn_trace_device!`
  macros — match C `tracePrint` device → port → global hierarchy
  (`242a4ce`).
- **fix(asyn-rs)** `InterruptValue` carries `aux_status` +
  `alarmStatus/Severity` — C `asynPortDriver.cpp:633-637` parity
  for callback plumbing (`0b9e8d5`).
- **feat(asyn-rs)** paramList strict `create_param` +
  UInt32Digital rising/falling masks + interrupt config helpers
  (`657d7c4`, `7c31e08`).
- **feat(asyn-rs)** asynOctet `eomReason` plumbing through
  `OctetRead` path (`ae50b6c`).
- **feat(asyn-rs)** asynRecord ENBL/AUCT propagate to port +
  handle exposes `multi_device`; OEOS/IEOS routes through driver
  `setInputEos` hook + DBIT key parity; iocsh trace setters honor
  per-device `addr` (`137672d`, `2e2b5a9`, `7883367`).
- **feat(asyn-rs)** `PortDriver` gains `io_read_octet_eom` + UInt32
  interrupt config (`7c31e08`).
- **feat(asyn-rs)** iocsh module registers six `asynShellCommand`
  entries (`40efa0b`).

### epics-pva-rs — pvxs C++ parity

- **fix(pva)** SEARCH `MustReply` flag honored + emit `found=0` on
  empty reply (pvxs `server.cpp:730-744`) (`3bea633`).
- **fix(pva)** `DESTROY_CHANNEL` on unknown SID silently drops
  (pvxs `serverchan.cpp:382-386`) (`20d0d60`).
- **fix(pva)** echo request `subcmd` in PUT/GET/RPC data response
  (pvxs `serverget.cpp:83`) — fixes PUT_GET readback wire desync
  for pvxs C++ clients (`5a3245a`).
- **fix(pva)** reject `GET_FIELD` when IOID collides with active op
  (pvxs `serverintrospect.cpp:159`) (`80a447b`).
- **fix(pva)** reject zero version byte in frame header (pvxs
  `pvaproto.h:687` `from_wire`) (`a6e63c6`).
- **fix(pva)** role-aware direction-bit check on frame parse (pvxs
  `conn.cpp:160`) (`749de8d`).
- **fix(pva)** consume pipeline nack on MONITOR INIT (pvxs
  `servermon.cpp:493`) (`fd099c1`).
- **fix(pva)** reject unadvertised auth method on ConnValidation
  (pvxs `serverconn.cpp:238`) (`e617f36`).
- **fix(pva)** `CANCEL_REQUEST` preserves subscriber task (pvxs
  `serverconn.cpp:262`) (`0a081bc`).
- **fix(pva)** `CREATE_CHANNEL count > 1` multi-name handling
  (pvxs `serverchan.cpp:269`) (`c0105ca`).
- **fix(pva)** cap `FieldDesc` nesting depth at 20 (pvxs
  `dataencode.cpp:71`) (`7e2e63d`).

### epics-ca-rs — wire / server / client / repeater C parity

CA server `send_ca_error` field-swap fix (★★) — `m_cid` carried ECA
status and `m_available=0`, opposite of C `vsend_err`
(`rsrv/camessage.c:139-224`) and libca decoder (`cac.cpp:1118`).
Every server-emitted `CA_PROTO_ERROR` looked like `ECA_NORMAL` to C
clients, masking real failures (`21240ad`).

- **fix(ca-server)** SEARCH reply `m_cid = ~0U` sentinel + TCP
  `m_postsize = 0` — restores C `camessage.c:2193-2287` semantics;
  multi-NIC routing preserved via per-interface UDP binding +
  client-side "use UDP src addr" decode (`6ea50bd`, doc-only
  follow-up `148c4b7`).
- **fix(ca-server)** EVENT_CANCEL with unknown sub-id replies
  `ECA_BADMONID` + channel-mismatch detection
  (`90c56e8`, `0cbee2d`, `4f532cf`).
- **fix(ca-server)** TCP ECHO echoes back request header + payload
  (`b7e7722`).
- **fix(ca-server)** CREATE_CHAN cap reached emits
  `ERROR/ECA_ALLOCMEM` + per-client cap disconnects + V<9 nElem
  cap at `0xfffe` (`6089b84`, `0f7c949`, `b36d4f4`).
- **fix(ca-server)** CLEAR_CHANNEL aborts pending WRITE_NOTIFY
  tasks for sid + on unknown SID disconnects silently
  (`06ec795`, `24ea874`).
- **fix(ca-server)** drop TCP after `CA_PROTO_ERROR` on unknown
  command / WRITE bad type / READ bad type
  (`5ab609f`, `fdf6ead`, `5bf852e`).
- **fix(ca-server)** enforce `CA_MINIMUM_SUPPORTED_VERSION` on TCP
  VERSION + UDP SEARCH; TCP SEARCH from minor<4 client
  disconnects; non-VERSION command from pre-V4.4 →
  `ECA_DEFUNCT`; SEARCH postsize≤1 reject
  (`dbb4b28`, `7c6af61`, `88d1911`, `773523c`).
- **fix(ca-server)** EVENT_ADD silent-drops on bad type / unknown
  SID; READ + WRITE on unknown SID silent-drop (C `logBadId`
  parity); UDP non-VERSION/non-SEARCH cmd stops parsing
  (`9fdbc37`, `e5d2922`, `a4e5435`).
- **fix(ca-server)** HOST_NAME/CLIENT_NAME 511-byte cap +
  post-claim freeze + null-terminator check
  (`6b4d512`, `f5ec57d`, `5636637`).
- **fix(ca-server)** `ECA_TOLARGE` wire reply for oversized
  payload; bound `CA_PROTO_ERROR` diagnostic at 480 bytes
  (`fb94fb2`, `e0de0fa`).
- **fix(ca-server)** READ_SYNC echoes request header; CA_PROTO_READ
  response carries client cid; NOT_FOUND parity — drop UDP
  DOREPLY, echo request fields on TCP; VERSION reply zero-fill +
  beacon `m_available=0`; WRITE access-denial → `ECA_NOWTACCESS`
  (`c5d9f41`, `f05952b`, `d3312ab`, `7c49850`, `3542f4e`).
- **fix(ca-server,multi-NIC)** bind every `EPICS_CAS_INTF_ADDR_LIST`
  interface + secondary broadcast UDP socket when
  `INTF_ADDR_LIST` is specific IP + `AUTO_BEACON_ADDR_LIST` +
  `BEACON_PERIOD` C parity + drop deprecated `EPICS_CA_ADDR_LIST`
  beacon fallback + honour deprecated `EPICS_CA_BEACON_PERIOD`
  fallback
  (`e21e4c0`, `9c62f61`, `c450499`, `cd5a3db`, `e58b405`).
- **fix(ca-wire)** misaligned `m_postsize` reject — C `& 0x7`
  rule (`f690729`).
- **fix(ca-wire)** extended-header threshold — `>= 0xFFFF`,
  not `> 0xFFFF` (`7fcc26e`).
- **fix(ca-client)** `CA_PROTO_ERROR` status reads `m_available`,
  not `m_cid` (mirror of server-side `21240ad`); MonitorData
  delivery gated on `hdr.cid == ECA_NORMAL`; CREATE_CHAN inherits
  stashed ACCESS_RIGHTS; HOST_NAME / CLIENT_NAME handshake order;
  beacon `m_count=0` fallback honors `EPICS_CA_SERVER_PORT`;
  AUTO_ADDR_LIST loopback fallback when bcast enum empty
  (`d2472cc`, `8616655`, `94e877c`, `50282a3`, `51934ac`,
  `6091794`).
- **fix(ca-client,cap-tokens)** signed-beacon verifier lookup must
  use UDP source IP; lookup uses `hdr.available` (repeater rewrite
  target), not `meta.src`; `cap-tokens` build error (_src typo +
  missing sha2 dep) (`e162924`, `fcd8eca`, `7d6af83`).
- **fix(ca-client)** demote reconnect-restored log from `eprintln`
  to `tracing::debug` (`4a0563a`).
- **fix(ca-repeater)** fanout remainder after stripped REGISTER +
  tighten `m_available` rewrite; reject REPEATER_REGISTER from
  non-loopback peers; honour `EPICS_CA_REPEATER_PORT` for daemon
  bind + REGISTER targets (`9facef5`, `e7bdb4a`, `cf8ae27`).

### Documentation

- **docs(parity)** round 1 multi-team audit log (`5f61621`).
- **docs(parity)** round 2 audit log + tool-level retrospective on
  agent worktree base divergence (`211cf3a`, `148c4b7` correction).
- **docs(ca-proto)** clarify `EPICS_CA_MAX_ARRAY_BYTES` default
  divergence from C (`e73b1c7`).
- **docs(recgbl)** record `check_deadband_ext` NaN-as-sentinel
  design rationale (`82305e5`).

### Internal

- **build** drop accidentally committed sim-detector autosave tmp
  (`db926af`).
- **style** workspace `cargo fmt --all` post round-2 merges
  (`96ce0a7`); `is_multiple_of` for clippy::manual_is_multiple_of
  (`50f5e4c`).

## v0.17.0 — 2026-05-14

Upstream-features release: 192 commits closing out asyn-rs C-source
audit, PVA IPv6 stages 1-6, server-side channel filters, record-layer
processing parity, and a commit-by-commit C-source review pass that
produced 13 targeted fixes.

### Wire-protocol breaking changes

Two enum value tables on the CA/PVA wire have been renumbered to match
the C reference. Mixed Rust-vs-C client/server deployments must update
together; pure-Rust deployments are unaffected internally but observers
attached via `caget` / `pvget` will see the C-correct values.

- **fix(recgbl)** `alarm_status` enum renumbered to match
  `menuAlarmStat.dbd` wire order (e.g. `LINK_ALARM` was 13, now 14).
  Also adds the missing `BAD_SUB`, `READ_ACCESS`, `WRITE_ACCESS`
  values. Commit `da3230c`.
- **fix(compress)** `menuCompressALG` enum renumbered to match
  `menuCompressALG.dbd` wire order: Circular Buffer is alg=4 (was 3),
  Average is alg=3, Median (alg=5) added. Commit `e0cb6c8`.

### asyn-rs — C source audit closure

Full audit of `$EPICS_MODULES/asyn` against `crates/asyn-rs`.
Every one of the audit's 22 items is now verified, ported, or
explicitly skipped with a one-line rationale.

- **feat** `drvAsynIPServerPort` — full TCP child-port model with
  `parent:N` subports and TCP/UDP/UDP* protocol suffixes
  (`598d81b`, `1e2716a`, `cee7d7d`, `9ff5659`).
- **feat** UDP server mode (SOCK_DGRAM) — port of
  `drvAsynIPServerPort.c` UDP path (`cee7d7d`).
- **feat** RS485 — full `struct serial_rs485` with 5 `setOption` keys
  and `getOption` (`38e7743`).
- **feat** Prologix GPIB driver — port of `drvPrologixGPIB.c`
  (`c2a3f6f`).
- **feat** USBTMC + VXI-11 driver scaffolds matching C iocsh
  (`448724e`, `2b67092`).
- **feat** `asyn:FIFO` ring buffer matching C `devAsynInt32
  createRingBuffer` (`04ef574`).
- **feat** `ai` LINEAR ESLO/EOFF from `getBounds` — matches C
  `convertAi` (`614e7eb`).
- **feat** `ASYN_DESTRUCTIBLE` shutdown lifecycle (opt-in) (`a20aede`).
- **feat** `AsynParamSet` flat group helper — matches C++
  `asynParamSet` (`5817fad`).
- **fix** `asynMask` propagates `computeShift(mask)` into record
  `SHFT`/`MASK` (`e96561b`).
- **fix** `asynOctet` buffer size — `SIZV`-driven for `lsi`/`lso`/
  `printf` (`55dc8fd`).
- **fix** `asyn:INITIAL_READBACK` auto-parse + correct READBACK docs;
  removed invented init-readback on input records
  (`f2370af`, `4b6e2f7`).
- **fix** `hostInfo setOption` — full protocol reparse + socket close
  delay (`40fa1d0`).
- **fix** trace mask token parsing — match C asyn, removed invented
  `STATE` bit (`9691605`).
- **fix** `TCP&`/`UDP&`/`UDP*` protocol suffix semantics — match C
  asyn (`9ff5659`).
- **fix** FTDI 9 positional `iocshArg` — match C
  `drvAsynFTDIPortConfigure` (`5d2253c`).
- **fix** `RingAverager` replaced with `SumAverager` — match C
  `devAsynInt32` average (`7befd0e`).

### PVA — IPv6 + filters + autoExec parity

- **feat** PVA IPv6 Stages 1-6 — server/client TCP bind, UDP SEARCH
  emit + recv, multicast beacon emit + recv (PR #205)
  (`835e2c5`, `4cc40a8`, `abf9344`, `312d578`, `e25d281`, `0cd85a5`,
  `a3e7c74`).
- **feat** server-side channel filter wire-through (PR #205
  follow-up) (`69c7999`).
- **feat** `decodeError` carries source `file:line` for diagnostics
  (`d525ace`).
- **fix(pva)** IPv6 UDP responder must set `IPV6_V6ONLY=1` to avoid
  v4 overlap (`9b27f5b`).
- **fix(pva)** server PUT executes immediately; `autoExec` is a
  client-only knob. Removed invented `put_pending` queue/commit
  (`65db161`).
- **fix(pva)** emit first beacon immediately on server start
  (matches pvxs `cc5071cd22c4`) (`763681d`).
- **fix(pva)** skip name-server reconnect during `PvaClient`
  shutdown (matches pvxs `4d12da87205e`) (`809baa9`).
- **feat(net)** UDP RX overflow detection via Linux `SO_RXQ_OVFL`
  (pvxs `a064677e3625`) (`2a9b52a`, `6738aa3`).

### epics-base-rs — record / processing / filter parity

13 fixes from the commit-by-commit review:

- **feat(filters)** `ts` filter — full num/epoch/str modes
  (`Generate`/`Double`/`Seconds`/`Nanoseconds`/`Array`/`StringEpics`,
  Epics vs Unix epoch). C `ts.c` parity (`9a1c324`).
- **feat(filters)** `sync` filter — all 6 modes via `dbState` model
  (`710fe62`).
- **feat(compress)** C-parity closure — `NUSE` clamp via
  `linearise_val`, ILIL/IHIL fields, INX cycle counter,
  `push_array_average` for alg=3, `put_one` LIFO via pre-decrement
  (`d77f7d5`).
- **feat(longout)** OOCH-driven OUT-change force-write — first PR
  `#6c573b4` analog, routed via `Record::special` hook
  (`f823a0f`, `82049f4`).
- **fix(filters)** `dbnd` C-parity — strict `>`, C-style NaN/Inf
  `c_delta` helper, alarm passes update `last_sent`; JSON `r` is C
  percent → fraction (`83ee47a`, `6489ef6`).
- **fix(filters)** `arr` is a transformation filter — alarm bypass
  removed; asymmetric `resolve_start`/`resolve_end` clamps
  (`6a0cc82`).
- **fix(filters)** `decimate` / `sync` — only `DBE_PROPERTY`
  bypasses (not `DBE_ALARM`) (`6a0cc82`, `e26af3e`).
- **fix(processing)** MS-class link propagation matches C
  `recGblInheritSevrMsg` — MS/MSI use LINK_ALARM no msg, MSS keeps
  source stat+msg (`09c4109`).
- **fix(processing)** `SIMM=RAW` float→int floor narrowing — C
  parity (`1cc2629`).
- **fix(processing)** `complete_async_record` subscriber-snapshot
  gated on actual change (`2054ab7`).
- **fix(records)** `subArray` `INDX`/`NELM` clamp to `MALM` — C
  parity (`29199b3`).
- **fix(records)** `longout` `OOPT` first-cycle force only for
  `On_Change` — C parity (`bd9d1c7`).
- **fix(records)** `is_metadata_field` — add `HHSV`/`HSV`/`LSV`/
  `LLSV` + `ZSV`/`OSV`/`COSV` (`cc1c4aa`).
- **fix(iocsh)** `dbLoadRecords` merges same-type duplicates —
  match C `dbLexRoutines::dbloadRecord` (`48e225b`).
- **fix(iocsh)** prompt color is bright green (C `ANSI_GREEN`),
  drop `\x01\x02` brackets that break cursor on some terminals
  (`1be96ec`, `91daa1b`).
- **fix(types)** drop spurious octal parse for Float/Double — C
  parity (`87c645d`).

### CA — server stats + repeater + access control

- **feat(ca-server)** wire `dbServerStats` subscription +
  bytes_in/bytes_out counters (PR #592)
  (`14d0b03`, `f68f17c`).
- **feat(ca-server,acf)** wire mTLS identity into ACF
  `METHOD`/`AUTHORITY` (PR #641) (`23360e6`).
- **feat(ca-server)** split TCP/UDP server ports via
  `EPICS_CAS_SERVER_PORT` (`9d8a34b`).
- **feat(ca-repeater)** `-d`/`-dd` debug switch (closes
  epics-base PR #831) (`d0d59f7`).
- **feat(ca-client)** honor `EPICS_RS_CLIENT_IGNORE` quarantine
  list (renamed from `EPICS_IOC_IGNORE_SERVERS`)
  (`8615bb4`, `f3738ce`).
- **feat(ca-client)** shorten echo probe on suspend wake (Issue
  #190) (`a409311`).
- **fix(ca,pva)** guard CLI timeout against NaN/Inf/non-positive
  (pvxs `1655d68e` analog) (`e77358b`).
- **fix(ca-server)** `EPICS_CAS_SERVER_PORT` — UDP and TCP use the
  same port for C parity (`d20f8b7`).

### Miscellaneous

- **feat** iocsh ANSI color + HAG DNS TTL refresh (closes
  `c0da3dd` + PR #862/#863) (`60188d3`).
- **feat** bulk 9-A archaeology audit closure — 12 high + 13
  medium upstream items (`22fd25d`).
- **feat** `lnkCalc` + `autoExec=false` PUT + filter on read +
  FTDI scaffold (`d545303`).
- **feat** PI mutex + serial break + averaging device +
  camonitor type-change (`e1387d8`).

### Reverts (all on this branch; not on main)

Six reverts in the asyn-rs work — speculative scaffolds that drifted
from the C source were rolled back after audit (`9bae27e`, `2f32958`,
`f589453`, `1eeb5ae`, `b29d7b5`, `c88262a`). Several were
re-implemented properly afterward.

### Internal

- **docs** 161-commit commit-by-commit C-source review log
  producing 13 fixes.
- **docs** 22-item asyn-rs C-source audit refreshed, all items
  resolved.

### Post-tag amendments (re-tagged 2026-05-14)

The v0.17.0 tag was moved forward to include four follow-up commits
that landed in the same day, after CI on Linux surfaced two issues
invisible to our macOS pre-push pass:

- **fix(net)** Linux-only `async_udp_v4.rs` — `try_io` closure
  return is auto-flattened by `UdpSocket::try_io`, so the match arm
  needs `return Ok(out)` not `return out` (E0308). Two raw-pointer
  derefs in `sockaddr_storage_to_socketaddr` now have explicit
  `unsafe { ... }` blocks per edition 2024
  `unsafe-op-in-unsafe-fn`. Both fixes are `#[cfg(target_os =
  "linux")]`-gated, so macOS hosts never compiled them. (`41e3273`)
- **test(ca)** `protocol_tests.rs` — two CaClient tests that
  mutate `EPICS_CA_*` via `std::env::set_var` raced under libtest's
  multi-thread runner. Added `#[serial]` matching the convention
  in `client_server.rs`. nextest sidesteps the race by giving each
  test its own process; libtest does not. (`3dd5961`)
- **ci** Switched the workflow from `cargo test --workspace` to
  `cargo nextest run --workspace` so CI matches our local
  pre-push pass (each test in its own process, no shared env
  state). Added a separate `cargo test --doc --workspace` step
  because nextest does not cover doctests. (`14149f4`)
- **docs(readme)** Version refs in the install / Cargo.toml
  snippets bumped from `0.15` to `0.17`, plus a v0.17.0 release
  blurb. (`70bfcf3`)

## v0.16.2 — 2026-05-12

Wire-faithful introspection for native PVA PVs registered by IOC code
(NDPluginPva, custom benchmark PVs). The qsrv adapter previously
recovered each PV's `FieldDesc` from its current value at every
introspection query — fine for structure-rooted normative types where
every field is exercised, but **lossy** for types whose root variant
cannot be reconstructed from the value alone:

- top-level `UnionArray` → empty `variants` list (item `selector`
  indices would misalign on best-effort recovery),
- `Union` → only the currently-selected variant (sibling variants
  in the original descriptor missing),
- empty `ScalarArray` / `StructureArray` → fall back to `Double` /
  empty struct.

Top-level UnionArray PVs were thus not round-trippable; NTNDArray's
`value` union advertised only the current frame's pixel type rather
than all ten scalar-array variants.

### epics-bridge-rs (qsrv adapter)

- **feat**: `PvaPvHandle` gains an optional `descriptor: Option<FieldDesc>`
  carrying the producer's canonical introspection. `QsrvPvStore::get_introspection`
  prefers it over `PvField::descriptor` recovery; absent, falls back
  to the prior value-derived path (preserving behavior for callers
  that don't populate it).
- **feat**: invariant gate `assert_handle_root_kind` enforced at both
  registration paths (`register_pva_pv_global` for the producer-side
  global registry, `QsrvPvStore::register_pva_pv` for the runner-side
  wire-up). Mismatched root kind (e.g. `FieldDesc::UnionArray` with a
  `PvField::Structure` value) panics at the producer call site rather
  than surfacing as garbled wire frames on a downstream client.
- **fix**: `register_pva_pv` doc — `get_snapshot` → `get_value`.
- **test**: four tests — supplied-descriptor wins, documented lossy
  fallback when `None`, panic on root mismatch at both gates, and
  end-to-end wire round-trip via `PvaServer` + `PvaClient::pvinfo`.

### ad-plugins-rs (NDPluginPva)

- **feat**: `NDPvaConfigure` now passes `nt_nd_array_desc()` as the
  canonical descriptor at registration. Clients introspecting an
  NTNDArray PV see all ten variants of the `value` union instead of
  whichever scalar-array variant the current frame happens to use.

### epics-pva-rs (`PvField::descriptor`)

- **docs**: enumerate the five lossy recovery paths (empty
  `ScalarArray`, empty `StructureArray`, `Union` siblings,
  `UnionArray` variants, `Variant`/`Null` degrade to bare `Variant`)
  and point callers at the plumb-through API
  (`PvaPvHandle::descriptor`) when they need wire-faithful
  introspection.

### examples/mini-beamline

- **feat**: `register_pva_bundle` forwards the bundle's
  type-stability-guard `expected_desc` through to `PvaPvHandle`.

## v0.16.1 — 2026-05-11

Beacon-monitor false-positive fix on the CA client side. Long-lived
CA clients with a mature steady-state EMA were firing a stream of
`PeriodCollapse` warnings — `tracing::warn!("IOC may have restarted")`
+ transport-watchdog sticky flags + search/EchoProbe cascades — every
time an unrelated peer client connected to the same IOC. The
signature (id monotonic + interval suddenly far below the EMA) was
never a real restart: it identifies the IOC's `rsrv online_notify_task`
`beacon_reset` ramp-up cascade kicked off by any peer's TCP
accept/disconnect (`server/beacon.rs:124`, `tcp.rs:450`), not a
server restart. Real restarts reset `beacon_id` to 0 and trip
`IdMismatch` instead, and our own broken circuits already get
`BeaconControl::ResetServer` pre-emptively from the coordinator.

### epics-ca-rs (client)

- **fix**: retire the `PeriodCollapse` classification path in
  `beacon_monitor::handle_beacon`. The branch (id monotonic +
  `actual_interval < period_estimate / 3` past the 50 ms floor)
  now self-resets `period_estimate` + `count` and returns `None`
  instead of emitting `BeaconAnomalyKind::PeriodCollapse`. The
  post-condition mirrors `apply_reset_server`, so the ramp-up
  cascade reseeds the EMA from the live cadence without waking
  search or firing EchoProbes on healthy circuits. `IdMismatch`
  remains the sole real-restart classification; the
  `PeriodCollapse` variant is retained (`#[allow(dead_code)]`) for
  the negative-assertion test surface and future
  distinguishing-signature work.
- **test**: rename
  `period_collapse_classifies_as_period_collapse` →
  `monotonic_id_sub_period_clears_ema_no_anomaly`. The new test
  asserts that no `ForceRescanServer` is emitted on the
  monotonic-id sub-period beacon and that `period_estimate` is
  cleared and `count` zeroed (then +1 for the accepted beacon).
- **test**: add `peer_connect_ramp_up_does_not_fire_period_collapse`
  — drives a mature steady-state EMA (1000 beacons, 15 s estimate)
  through the IOC's documented 20/40/80/…/10240 ms ramp-up cascade
  with monotonic ids and asserts no PeriodCollapse fires on any
  ramp-up step. Captures the exact production symptom that prompted
  the fix.

## v0.16.0 — 2026-05-11

Access-security as a closed invariant: every wire op (CA + PVA) now
flows through a type-state `AccessChecked` token minted by a
per-source `AccessGate`. The unforgeable token replaces ad-hoc
`name: &str + ctx` ACL plumbing and makes "missed an ACF site" a
compile error rather than a runtime audit finding. The release also
absorbs ~30 upstream epics-base / asyn / pva PR-equivalents queued
during v0.13–v0.15 reviews (alias-aware DB lookup, alarm-message
strings, JSON link options, hardware-link parser, asyn UInt64,
asyn:READBACK, dbCreateRecord/dbDeleteRecord/dbglob/dbgrep, calc
A–U inputs, dfanout IVOA, bi/mbbi AFTC, …) and the resulting
50-plus self-review rounds (`upstream-tracking` doc captures
provenance per item).

### epics-base-rs

- **feat**: `AccessChecked` + `AccessGate` type-state foundation.
  `AccessChecked` cannot be constructed outside `AccessGate::check`,
  so any code path that operates on a PV by name must thread it
  through and inspect `allows_read()` / `allows_write()`. Closes
  the "missed an ACF site" pattern that surfaced across review
  rounds 32–39. `AccessLevel::ReadWrite` / `Read` / `NoAccess`
  exposed on the token.
- **feat**: ACF `METHOD` / `AUTHORITY` rule clauses (epics-base
  PR #563 + #618 partial). Rules can now scope on the auth method
  (`anonymous`, `ca`, `x509`, `cap-token`) and the cert authority
  / issuer DN; `check_access_method` extends the legacy
  `check_access_asl` without breaking the empty-`method`/`authority`
  rules (legacy ACFs keep working). `check_access_asl` re-routed
  through the method-aware path so both surfaces apply the same
  semantics.
- **feat**: alarm message `AMSG` / `NAMSG` strings on every record
  (epics-base PR #568 + #566). `AMSG` populated on `UDF` /
  `CALC` / device-support alarm paths; `NAMSG` carries the
  not-acknowledged form so HMI displays can render an audit trail
  per alarm.
- **feat**: record alias parsing + alias-aware lookup (epics-base
  PR #336). `PvDatabase::add_alias` validates names, refuses
  collisions across simple-PV / record / alias namespaces, and
  the `find_entry` / `get_record` / `has_name` family resolves
  aliases transparently. `dbpr` / `dbsr` / `dbgrep` / `dbglob`
  iterate aliases too. Field I/O (`get_pv` / `put_pv`),
  link processing, CP-link registration, and PVA `channelList` /
  qsrv all routed through the alias-aware path so an alias is a
  drop-in replacement for the record name anywhere.
- **feat**: JSON-style inline link options + hardware-link parser
  (epics-base PR #86 + #213). Inputs / outputs accept
  `{"const":42}` / `{"calc":"A*2","args":["@OTHER.VAL"]}`-style
  inline link syntax; the hardware-link grammar carries
  `card`/`signal`/`parm` for VME-style records.
- **feat**: dfanout `IVOA` / `IVOV` invalid-output handling
  (epics-base PR #688). On UDF/INVALID input the record routes
  to "do nothing" / "set to IVOV" / "set to IVOV on every
  out-link" per `IVOA` (0..2). Route 2 fans the IVOV value to
  every per-record output.
- **feat**: bi / mbbi `AFTC` alarm-filter time-constant (epics-base
  PR #817). Suppresses alarm transitions shorter than `AFTC`
  seconds so noisy contacts don't flap STATE / SEVR.
- **feat**: bi / bo / mbbi accept enum-string on VAL writes
  (epics-base PR #183). `caput bi:val "ON"` resolves through
  ZNAM/ONAM (bi/bo) or `OneSTR..FfvlSTR` (mbbi) instead of
  requiring the numeric index.
- **feat**: calc engine inputs A–L extended to A–U (epics-base
  PR #655). Existing CALC / CALCOUT / ACALCOUT / SCALCOUT record
  types grew the new `INP[M..U]` fields and the lexer/parser
  accept the extended identifier set.
- **feat**: db-loader captures `info(tag, value)` directives on
  records, exposes them through `RecordInstance::info_tag` and
  the `dbpr` level-≥2 output. asyn-side consumers
  (`info(asyn:READBACK, …)`) plug into the parameter-callback
  registry through this.
- **feat**: db-loader validates record / alias names per
  epics-base PR #78 (`A-Z 0-9 _ - + : ; [ ] < >` allowed; first
  char alpha-or-underscore; empty/too-long rejected).
- **feat**: iocsh `afterIocRunning <command>` queue (epics-base
  PR #558). Commands queued at parse time run after PINI
  completes, through a fresh IocShell so user shell commands and
  built-ins are both visible.
- **feat**: iocsh `dbCreateRecord <type> <name>` + `dbDeleteRecord
  <name>` (epics-base PR #812 + #505). Record deletion cleans
  every back-reference (scan index, CP links, alias targets,
  device support) under a single registration mutex so the DB
  can shed records at runtime without leaving phantoms.
- **feat**: iocsh `dbglob <pattern>` alias-aware + `dbgrep <pattern>
  [<fields>...]` (epics-base PR #613 / #626). `dbglob` now
  surfaces aliases alongside records; `dbgrep` accepts a
  positional fields list so `dbgrep "*:TEMP" VAL EGU` prints
  exactly the requested fields.
- **feat**: iocsh bound history + `pushd` / `popd` / `dirs`
  (epics-base PR #459 + #497). History capped at 1024 lines;
  directory stack mirrors bash so multi-IOC `iocshLoad`-from-
  subdir setups stay navigable.
- **feat**: `iocsh dbpr` surfaces `info()` tags at level ≥2 and
  record aliases alongside the canonical name. `dbpf` typos
  suggest the nearest field name (Levenshtein within 2) instead
  of just rejecting.
- **feat**: `dbsr` / `dbgrep` / `dbglob` include simple PVs (not
  just records) when iterating, so monitor / audit tooling sees
  the full PV surface.
- **fix**: route record `ASL` through ACF checks for every
  record-aware path (CA + PVA + qsrv). Records previously had
  `asl` parsed but unused by the runtime; the per-record gate
  now disables rules below the record's ASL when checking access,
  matching C-EPICS semantics. Accept `.db` String form (`"ASL0"`
  / `"ASL1"`) as well as the integer in `dbd`-loaded records.
- **fix**: serialize `update_scan_index` + un-block `records.read`
  on PINI scan (review round 35). PINI scans previously held the
  records read-lock across the entire periodic-task spawn,
  blocking interactive `dbpr` / monitor traffic while a large DB
  initialised; the spawn now happens after dropping the lock and
  `update_scan_index` is gated by the registration mutex so
  removals don't race in.
- **fix**: scan + scan_event use a `JoinSet` per scan rate so
  cancellation (DB drop / `dbDeleteRecord`) aborts every
  periodic task instead of leaving orphans (round 45).
- **fix**: reap dead subscriber `Sender`s before the per-PV /
  per-field cap check (round 46). Without the reap, a client
  that connected, subscribed N times, and disconnected would
  burn the N slots until the next non-empty fanout, eventually
  blocking new MONITORs with a stale-cap rejection.
- **fix**: canonicalise `cp_links` registration (round 15) — the
  hash key is now the canonical record name so an alias
  registering as a CP source resolves to the same set the
  canonical name would. Closes the alias-aware-lookup invariant
  (round 12).

### epics-ca-rs (client)

- **feat**: `EPICS_CA_ADDR_LIST` DNS re-resolution wired into the
  search engine (R50-G2). Hostname entries (`my-host` vs.
  `1.2.3.4`) now re-resolve on every retransmit fanout, so an
  IOC that moves IPs is rediscovered without a client restart.
  `AddrEntry::new` preserves the original hostname so the
  resolver loop knows whether to re-query DNS.
- **feat**: hostname-preserving `AddrEntry` for DNS re-resolution
  (Launchpad #488). Replaces the legacy `SocketAddr`-only entry
  shape that lost the original hostname after the first
  resolution.
- **feat**: bound nameserver TCP send queue (Launchpad
  #739789). A nameserver that hangs no longer grows the queue
  unbounded; backpressure surfaces as a connect error after the
  per-entry deadline.
- **feat**: honour `EPICS_CA_AUTO_ADDR_LIST=NO` with empty
  `EPICS_CA_ADDR_LIST` — previously the client fell back to the
  broadcast list even when both flags asked it not to.
- **fix**: per-server beacon EMA reset on TCP (re)connect — a
  reconnect now starts fresh instead of inheriting the previous
  session's beacon-drift estimate.
- **fix**: `CaClient` and `ServerConnection` abort spawned tasks
  on `Drop` so a dropped client doesn't leak the search /
  beacon / read-loop tasks.

### epics-ca-rs (server)

- **feat**: CA type-state ACF gate (round 44). CA server enforces
  the same `AccessGate` → `AccessChecked` flow as PVA, so the
  PUT / READ / EVENT_ADD / PUT_ACKT / PUT_ACKS paths all consult
  one source of truth.
- **fix**: enforce `access_rights` on CA READ + EVENT_ADD
  (round 38) — a peer flagged `NoAccess` on the ASG now gets
  `ECA_NORDACCESS` on `caget` and an `EVENT_CANCEL` -shaped
  teardown on `camonitor` instead of silently receiving values.
  Default flipped to deny-first.
- **fix**: gate `PUT_ACKT` / `PUT_ACKS` on access; tear
  subscriptions on re-eval to `NoAccess` (round 39). An ACF
  reload that demotes a peer mid-monitor closes the existing
  subscription instead of leaving it streaming under the old
  policy.

### epics-pva-rs (server)

- **feat**: `PvaServer::reload_acf_from(&Path)` + `AcfCell`
  runtime swap (round 28). The ACF policy can be hot-swapped
  without restarting the server; an `acl_version` counter bumps
  on every swap so MONITOR loops detect the change and re-check
  on the next event.
- **feat**: per-PV ASG resolver (round 30D) — sources hand back a
  `(ASG, ASL)` tuple per PV name so a single composite gateway
  can serve PVs from multiple ASGs without splitting into
  separate sources.
- **feat**: `AccessChecked` type-state across every PVA op —
  `get_value_checked` (round 41), `put_value_checked` /
  `subscribe_checked` / `subscribe_raw_checked` / `rpc_checked`
  (round 42). Legacy `*_ctx` paths removed (round 43): the
  AccessGate is now the single allowable entry point.
- **fix**: PVA PUT / GET / MONITOR / RPC enforce ACF (rounds 17,
  18, 37). Pre-fix the wire layer pulled an `AccessControl`
  per op but never consulted it; now every op flows through
  `AccessGate::check` before reaching the source.
- **fix**: gateway-side ACF enforcement (round 29). A gateway
  in front of an unguarded IOC now applies its own ACF; the
  downstream peer's credentials are forwarded to the upstream
  client pool through `ChannelContext` (PG-G10).
- **fix**: ctx-aware `get_value` for `PUT_GET` readback and raw
  MONITOR initial snapshot (round 30A). The readback / initial
  paths consulted the legacy ctx-less surface, so a deny-ACL
  source still emitted the readback value; both now go through
  `get_value_checked`.
- **fix**: composite `access()` gate aggregates inner ACL
  versions (R50-G1). The composite previously inherited the
  default `Open` gate (version=0 forever), so the monitor
  reload loop never noticed a child's `set_acf` bump. The
  aggregator surfaces inner bumps via a `wrapping_sum` of every
  inner gate's version — a `max(...)` shape produced false
  negatives when a smaller inner bumped under the existing
  peak (R50 follow-up).
- **fix**: monitor reload re-check routed through
  `ChannelSource::revalidate_read` (R50 audit-3). The composite
  aggregate gate is a change-signal only; allow/deny revalidation
  resolves the matched inner source by name and routes the
  check through THAT inner gate (the same gate
  `subscribe_checked` / `get_value_checked` consult). Pre-fix
  the recv loop called `access_gate().check(...)` on the
  composite — an `Open` gate — and kept forwarding events
  after a child flipped to deny.
- **fix**: include aliases in `channelList` output (round 14) —
  PVA `info` channels now report the alias surface so external
  discovery tooling sees the same PV inventory as `dbpr`.
- **fix**: reject duplicate registrations + route IVOA=2 to per-
  record output (round 30B+C), close ACF/registration invariant
  gaps (round 32), and per-PV ASG resolver (round 30D) — the
  "round 30" set tightened registration single-ownership so a
  re-add of an existing PV is an error rather than a silent
  shadow.
- **fix**: `EPICS_PVAS_AUTO_BEACON_ADDR_LIST=NO` honours the
  empty list — previously the server-side code fell back to the
  broadcast list (parallel to the CA-side round-25 fix).

### epics-bridge-rs (pva_gateway / qsrv / pvalink)

- **fix**: `GatewayChannelSource::set_acf` is the single owner
  of ACL-change visibility (round 49 follow-up). Every external
  ACF swap now bumps `acl_version` through the same call so
  downstream monitor loops can detect the change; no other path
  can mutate ACL state without bumping the counter.
- **fix**: pvalink dedup in-flight registry opens (round 36).
  Concurrent first-callers no longer each spin up their own
  `PvaLink` + monitor task; a `Notify` parks the loser on the
  winner's open future. Eliminates 2× search / connect round-
  trips per concurrent open under DCL.
- **fix**: bridge `AccessControl` to epics-base ACF (round 19).
  qsrv records now consult the same ACF that the native CA / PVA
  servers do — a unified gate across the three surfaces.
- **fix**: 4 external audit findings each in rounds 48, 49 —
  raw-subscribe counter underflow, gateway acf_cell single
  owner, pvalink Notify wake-loss, version capture order
  before-mint, audit details in the round commits.

### asyn-rs

- **feat**: `AsynUInt64` / `AsynUInt64Array` interfaces, plus
  `UInt64` `ParamValue` / `ParamType` plumbing (asyn PR #231).
  Drivers can now register and post `u64`-typed parameters
  end-to-end without truncating to `i32`.
- **feat**: `AsynFloat64::get_limits` (asyn PR #218). Returns
  `(low, high)` for the bound parameter so device-support
  layers can enforce range without a per-driver hack.
- **feat**: `asyn:READBACK` driver-callback path (asyn PR #60 /
  #208). A db `info(asyn:READBACK, "PORT,addr,REASON")`
  directive wires a `paramCallback`-driven readback into the
  bound record without separate `ao` + `ai` plumbing.
- **feat**: `IocBuilder::register_asyn_device_support` companion
  helper so an asyn-backed IOC can register drivers + records in
  one builder chain.
- **fix**: reject duplicate port names instead of silent shadow
  (asyn PR #34).
- **fix**: forward `info()` tags from `wire_device_support` too
  so asyn-side parameter-callback registration sees them.

### Stability / tests

- **test**: regression-guard 3 audit-rated upstream defects
  (stability suite). Pins the wire-format expectation for the
  symptoms that drove these review rounds so a future
  regression fails the test instead of the production server.

### Notes

- `cargo clippy --workspace --all-targets -- -D warnings` clean
  on the release commit. Workspace `nextest run` passes all
  3206 tests.
- `cargo workspaces` is the publish driver — crates are
  published in dependency order. Example crates
  (`examples/*`) and `*-fuzz` crates remain `publish = false`.
- The `feat/upstream-pr-fixes` branch carries a parallel
  `upstream-tracking` doc with per-PR provenance for every
  feature in this release; consult it when wondering "which
  epics-base PR does X track?".

## v0.15.0 — 2026-05-07

Five Layer-2 feature-map gaps closed with audit-driven follow-throughs.
Each feature ships as one logical commit on top of the v0.14.2 patch
line; the public surface grows in a forward-compatible direction
(`#[non_exhaustive]` applied where new variants / fields are likely).

### epics-base-rs

- **feat**: per-variant `DBR_GR_*` (21..27), `DBR_CTRL_*` (28..34),
  `DBR_STS_*` named constants alongside the existing `DBR_TIME_*`,
  plus `DBR_STRING..DBR_DOUBLE` natives and `DBR_INT`/`DBR_STS_INT`/
  `DBR_TIME_INT`/`DBR_GR_INT`/`DBR_CTRL_INT` aliases for `Short`.
  Adds `DbFieldType::sts_dbr_type()` / `gr_dbr_type()` mirroring the
  existing `time_dbr_type()` / `ctrl_dbr_type()`. (CA-263 / CA-264)
- **feat**: `DBR_CLASS_NAME` (38) wire encode/decode in
  `types/codec.rs`. `Snapshot` grows a `class_name: Option<String>`
  field populated by the server before encoding so `caget -d
  CLASS_NAME` returns the actual recordType (`ai`, `bo`, `waveform`,
  …) instead of an empty/garbage response. The encode path
  early-returns CLASS_NAME *before* `convert_and_serialize` —
  otherwise a waveform PV's value is `Display`'d into a throwaway
  joined string. The decode path rejects payloads shorter than 40
  bytes with `CaError::Protocol` instead of silently truncating.
  `LAST_BUFFER_TYPE` follows. (CA-268)
- **feat**: `Snapshot` annotated `#[non_exhaustive]` so future field
  additions don't break external struct-literal construction; bridge
  `qsrv/pvif.rs` test sites migrated to `Snapshot::new` + field
  assignment.

### epics-ca-rs (client)

- **feat**: `CaChannel::search_attempts() -> u32` — libca
  `ca_search_attempts(chid)` parity (CA-035). Counts every UDP
  SEARCH fanout (immediate first SEARCH after `Schedule` AND each
  bucket-tick retransmit). One increment per fanout call regardless
  of how many UDP datagrams the addr-list / nameserver duplication
  produces. Cleared synchronously inside `run_coordinator`'s
  `TransportEvent::ChannelCreated` arm *before* waking
  `connect_waiters` and *before* emitting
  `ConnectionEvent::Connected` so a caller awakened by `Connected`
  cannot observe the pre-connect non-zero count. The shared atomic
  counter uses `fetch_add(1)` so beacon `poke()`'s reset of the
  scheduler's internal backoff counter doesn't make the user-visible
  diagnostic regress.
- **feat**: `CaClient::set_exception_handler` /
  `clear_exception_handler` — libca `ca_add_exception_event`
  (CA-130). Per-client (not process-global) slot dispatched from
  `run_coordinator` for `TransportEvent::ServerError` (server-emitted
  `CA_PROTO_ERROR`) and `TransportEvent::ServerDisconnect`
  (`CA_PROTO_SERVER_DISCONN`). New `CaException` /
  `CaExceptionKind` types, both `#[non_exhaustive]`. `CaException
  .status` carries the ECA code parsed from the response header's
  `hdr.cid` (where the server places `eca_status` per
  `send_ca_error`); the original request's command code is appended
  to `message` text as `(while processing cmd=N)` so the diagnostic
  context survives without confusing it with the ECA.
  `TransportEvent::ServerError` grows an explicit `eca_status: u32`
  field — previously the transport read the first u16 of the
  payload (= original cmd byte) and routed it as `status`, leaving
  handler users matching on `ECA_BADTYPE` to receive
  `CA_PROTO_READ_NOTIFY`-shaped values.

### epics-ca-rs (server)

- **feat**: `DBR_CLASS_NAME` wire-correct emission across **every**
  emission site — `READ` / `READ_NOTIFY`, the `EVENT_ADD`
  per-event encode loop in `server/tcp.rs`,
  `send_monitor_snapshot`, *and* `server/monitor.rs::send_event`
  (the `SimplePv` subscription path that goes through
  `spawn_monitor_sender`). Forces `element_count = 1` regardless of
  the underlying value count and populates `Snapshot.class_name`
  from `record.record_type()` on monitor paths. Without this
  override at every site, a waveform PV with `N` elements emitted
  `count=N` + 40-byte body which makes C clients parse `40*N` body
  bytes and fail.

### epics-pva-rs (client)

- **feat**: `PvaClient::pvput_build(name, |&mut PvField| -> Result)`
  — pvxs `PutBuilder::fetchPresent(true).build(cb)` parity
  (PVA-065). One round-trip read-modify-write — useful for
  "increment a counter", "toggle a bit", "splice into an array"
  workloads where the new value depends on the current. **Scope**:
  closure sees and round-trips the `.value` subfield only.
  Modifications to `alarm` / `timeStamp` / `display` / any other
  structure subfield are **not** persisted — the PUT pvRequest is
  `field(value)` to match pvxs `Put` semantics and avoid silently
  writing back stale alarm/severity. Use `pvput_field` for
  non-value subfields.

### epics-pva-rs (config)

- **feat**: `config::env::expand_dollar_vars(&str) -> String` —
  pvxs `Config::expand()` parity (PVA-466). `$(VAR)` and `${VAR}`
  substitution against the process environment; unset macros
  collapse to empty (matches the C IOC `dbLoadRecords` convention),
  unterminated `$(...` is preserved verbatim so callers fail loudly
  instead of silently swallowing trailing text. Wired into **every**
  path-bearing or addr-bearing PVA env reader: `parse_addr_list_with_port`
  (transitively `EPICS_PVA_ADDR_LIST` /
  `EPICS_PVAS_BEACON_ADDR_LIST` / `EPICS_PVA_NAME_SERVERS` /
  `server_addr_list`), `list_intf_addresses`,
  `server_intf_addr_list`, `server_ignore_addr_list`,
  `search_engine::join_addr_list_multicast` (multicast group join —
  active SEARCH was already covered, but multicast beacon
  discovery / fast-reconnect was silently dropping templated
  groups), the `env_has_dest` emptiness probe, the legacy
  `client_native::search::parse_addr_list` public surface, and the
  three TLS keychain paths (`EPICS_PVAS_TLS_KEYCHAIN`,
  `EPICS_PVA_TLS_CA_KEYCHAIN`, `EPICS_PVA_TLS_KEYCHAIN`).
  `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD` is intentionally skipped
  (passwords should not substitute env refs).

### Notes

- All public types added in this release (`CaException`,
  `CaExceptionKind`, `Snapshot.class_name` carrier, `MonitorEvent`-
  carrying paths) extend their containers with `#[non_exhaustive]`
  where applicable so future field/variant additions are
  forward-compatible.
- `cargo clippy --workspace --all-targets -- -D warnings` clean.
  `Snapshot` growing pushed `caget-rs`'s `GetResult::Time(Snapshot)`
  variant past `clippy::large_enum_variant`; resolved by boxing
  (`Time(Box<Snapshot>)`).

## v0.14.2 — 2026-05-06

Patch follow-up to v0.14.1. The headline fix is a PVA client search
parity bump: a remote peer that claims `0.0.0.0` or `127.0.0.1` as
its server address in the SEARCH_RESPONSE no longer drives the
client into ECONNREFUSED.

### epics-pva-rs (client)

- **fix**: peer-aware `rewrite_loopback` in the search engine. The
  UDP source address (peer) is now plumbed through
  `handle_search_response` and into `rewrite_loopback`, which
  substitutes the peer's IP whenever the wire-supplied server
  address is unspecified **or** loopback and the packet came from
  a non-loopback peer; loopback peers still fall back to
  `127.0.0.1`. Symptom: `pvget` against a remote Soft IOC bound to
  `INADDR_ANY` (or a pvAccessCPP server configured via
  `EPICS_PVAS_INTF_ADDR_LIST=127.0.0.1`) failed with
  `Connection Refused` on the connect because the previous
  `rewrite_loopback(addr)` blindly mapped the unspecified address
  to `127.0.0.1`. This goes beyond pvxs/pvAccessCPP parity:
  pvxs `procSearchReply` (client.cpp:842-843) and pvAccessCPP
  `SearchResponseHandler` (clientContextImpl.cpp:2626-2627) only
  rewrite `INADDR_ANY`; neither overrides explicit-loopback wire
  claims. The Rust client now does, on the assumption that a
  non-loopback peer cannot truthfully claim `127.0.0.1` as its
  reachable address.
- **test**: replace `rewrite_loopback_replaces_unspecified` (which
  asserted the old `→ LOCALHOST` behaviour and would have panicked
  under the new logic) with four targeted tests pinning each
  branch of the rewrite truth table:
  unspecified+remote-peer / unspecified+loopback-peer /
  explicit-loopback+remote-peer / explicit-loopback+loopback-peer.
- **style**: drop a `needless_return` introduced by the parent
  fix; `rewrite_loopback` is now an `if`/`else` expression.
  `cargo clippy --workspace --all-targets -- -D warnings` is
  green again.

### epics-bridge-rs

- **docs**: rephrase `PvaPvHandle` and the `PVA_PV_REGISTRY` doc
  comments. The registry hosts native PVA PVs produced by IOC
  code (NTNDArray, aggregate benchmark bundles, …), not only
  areaDetector NDPluginPva handles. No behaviour change.

### examples/mini-beamline (`publish = false`)

- **add**: native PVA waveform bundle. A 1 Hz publisher emits a
  unified `NTAggregate`-shaped structure (`mb:wfX:bundle`) plus
  per-record CA aliases. Demonstrates the bridge-rs native PVA
  registry path end-to-end.
- **fix**: type-stability + drop counting after a code review
  against pvxs `SharedPV` semantics. Field-name prefix and bundle
  `FieldDesc` are locked via `OnceLock` after the first publish;
  later mismatches are dropped with a log. `dropped_events`
  atomic counts `tx.try_send` failures so bench scripts can
  assert no silent loss. 9 unit tests cover trailing-index
  edges, `mark_processed` cycling, descriptor stability, and
  factory zero-count rejection.

## v0.14.1 — 2026-05-04

Performance follow-up to v0.14.0. Bulk CA reads (`bulk_caget`,
`get_many_with_timeout`, ophyd-epicsrs `bulk_get_pvs`) get a 2-3×
end-to-end speedup at N=100 PVs against the in-process softIoc:
roughly 220 µs → 90 µs. The wins come from two complementary
changes — a warm-GET registry on the CA client side and batched
response flushing on the CA server side — that together close
most of the bulk-read gap to PVA.

### epics-ca-rs (client)

- **perf**: warm-GET cache on `CaChannel`. The first successful
  default GET on a channel populates a `CachedRead { ioid, sid,
  server_addr, data_type, element_count, slot }`; subsequent
  `get_many_with_timeout` calls refill the slot's
  `Sender<ReadReply>` and reuse the persistent ioid, skipping
  per-call `alloc_ioid` + DashMap insert/remove + oneshot
  allocation. The new `ReadWaiter::Warm` registry variant lets
  the per-server `read_loop` dispatcher peek a Warm waiter via a
  read-locked `DashMap::get` (instead of write-locked `remove`)
  and take the response Sender from its `WarmReplySlot`. Mirrors
  `epics-pva-rs` `CachedGet` — see `pvget_many` in
  `client_native/context.rs` for the original design.
- **perf**: `get_many_with_timeout` drains pending oneshots
  sequentially (PVA `pvget_many` pattern). The read_loop fires
  per-server response burst back-to-back, so most rx's are ready
  by the time the await reaches them; sequential await is as
  fast as `FuturesUnordered` for the warm case and saves the
  per-item bookkeeping overhead.
- Cache invalidation: snapshot mismatch on
  `(server_addr, sid, data_type, element_count)` evicts the
  cached entry and removes its registry row; the next call
  falls back to cold and re-populates. `drain_waiters_for_cids`
  treats `Warm` and `OneShot` waiters the same — both reaped on
  disconnect, with the slot-held Sender (if any) signalled
  `Disconnected`.

### epics-ca-rs (server)

- **perf**: batched dispatch flush in `handle_client`. The
  per-message `flush()` calls inside `dispatch_message` and the
  `send_cmd_error` / `send_ca_error` helpers were forcing one TCP
  write per response, capping bulk-read throughput at the
  server-side response rate (~2.2 µs/PV at N=100). They now run
  into a 64 KB `BufWriter` with no inline flush; `handle_client`
  flushes once per outer read iteration after the inner
  message-drain loop, collapsing N responses into a single
  syscall per inbound TCP burst. Subscription delivery, async
  `WRITE_NOTIFY` completion, `send_monitor_snapshot`, and
  `reeval_access_rights` keep their own flushes — they run
  independently of the read loop and need their data pushed
  promptly. `READ_SYNC` becomes a no-op since the outer-loop
  flush fires for any iteration with offset > 0.
- **fix**: dispatch error path now flushes before propagating.
  `handle_client` matches dispatch's three result arms
  separately: `Ok(Ok(()))` is the hot path; `Ok(Err(e))`
  best-effort flushes any responses queued by earlier
  successful handlers in this batch (and any error reply emitted
  by the failing handler via `send_cmd_error`) before returning
  the error; `Err(_)` (send-timeout) intentionally skips the
  flush because the cancelled future may have left a partial
  frame in the buffer.

### bench

- **add**: `e2e_bulk_get_many_scaling` group runs the in-process
  softIoc bulk read at N = 10 / 20 / 50 / 100 PVs from a single
  client. Captures the per-N scaling shape so future server /
  client changes can be compared against it without eyeballing
  single-N numbers.
- **add**: `e2e_bulk_caget_many_cached_100pvs` measures the warm
  by-name `caget_many` path (channel cache hit + batched
  `get_many` underneath). Complements `e2e_bulk_get_many` which
  starts from pre-built channel handles.

### measurements (in-process softIoc, criterion)

| N   | v0.14.0  | v0.14.1 | Δ     |
| --- | -------- | ------- | ----- |
| 10  | 43.9 µs  | 36.6 µs | -17 % |
| 20  | 61.8 µs  | 43.3 µs | -32 % |
| 50  | 115.8 µs | 60.0 µs | -48 % |
| 100 | 223.3 µs | 93.3 µs | -58 % |

Per-PV server dispatch cost: 2.2 µs/PV → 0.9 µs/PV at N=100.

## v0.14.0 — 2026-05-04

Per-op coordinator round-trips removed from the CA client hot path
(Option C). Reads, writes and the channel-info lookups they depend
on now go straight from `CaChannel` to the per-server transport
without traversing the `tokio::select!` coordinator loop. Against a
localhost IOC, parallel `bulk_caget` workloads that previously
serialised through ~25 µs of coordinator-iteration overhead per
touch (3 touches per op) now run at the network round-trip floor.
Lifecycle work — search, connect, disconnect, beacon anomaly,
subscription registration — still flows through the coordinator,
which keeps the wire protocol semantics and reconnect logic
unchanged.

A second small batch of changes (PVA writer-task frame coalescing,
batched `caget_many` / `get_many` helpers, layer-1 reference
feature map covering 177 CA + 174 PVA upstream items) ships in the
same release.

### epics-ca-rs

- **perf (Phase A)**: direct read/write registry. `ch.get` /
  `ch.put` insert reply oneshots into a shared `InFlightOps`
  (DashMap keyed by ioid); the per-server transport `read_loop`
  removes and fulfils them on `CA_PROTO_READ_NOTIFY` /
  `CA_PROTO_WRITE_NOTIFY`. Removes 2 of 3 coordinator touches per
  op. `CoordRequest::ReadNotify` / `WriteNotify` and
  `TransportEvent::ReadResponse` / `ReadError` / `WriteResponse`
  removed (no longer constructed).
- **perf (Phase B)**: per-channel snapshot sidecar. The coordinator
  publishes `ChannelSnapshotPublic { sid, native_type,
  element_count, server_addr, access_rights, state }` into a shared
  `Arc<DashMap<u32, _>>` on every lifecycle change (ChannelCreated,
  AccessRightsChanged, ChannelCreateFailed, ServerDisconnect,
  TcpClosed, DropChannel, CircuitUnresponsive, CircuitResponsive).
  `CaChannel` hot paths read directly via `snapshot()`, eliminating
  the `CoordRequest::GetChannelInfo` round-trip — the third coord
  touch.
- **perf (Phase D)**: transport-shared `ServerLastRxAt` sidecar.
  The transport `read_loop` stamps it on every received TCP frame
  so `ca_receive_watchdog_delay` stays accurate for read-only and
  write-only workloads, whose responses no longer reach the
  coordinator.
- **perf (Phase E)**: per-server `DirectServerWriter` sidecar. Hot
  ops enqueue CA frames straight to the per-server writer task via
  `Arc<DashMap<SocketAddr, DirectServerWriter>>`, bypassing
  `transport::run_transport_manager` once a circuit is operational.
  Backpressure preserved via the existing
  `pending_frames: AtomicUsize` and `SEND_BACKPRESSURE_FRAMES`
  threshold (now public via `types::SEND_BACKPRESSURE_FRAMES`).
- **api**: batched read helpers — `CaClient::caget_many[_with_timeout]`
  and `CaClient::get_many[_with_timeout]`. Spawns N reads in
  parallel and joins; the canonical fast path for "read N PVs at
  once".
- **fix**: `DropChannel` now drains the in-flight registry for the
  cid. Prevents a bounded leak when a caller drops a get/put future
  (cancellation) and then drops the channel before either the
  response arrives or a disconnect drain runs.
- **test**: new `e2e_bulk_caget_parallel_20pvs` and
  `e2e_bulk_get_many_100pvs` benches; `bench_caget` /
  `bench_caput` / `bench_bulk_caget` no longer collide on a fixed
  port (`unused_local_port()`). New
  `response_arrives_before_disconnect_drain` regression pins the
  in-flight-vs-drain race semantics.
- **internal**: `CoordRequest::GetChannelInfo` and the unused
  `ChannelSnapshot` struct removed; coordinator state simplified
  (per-server `last_rx_at` / `read_waiters` / `write_waiters` maps
  gone — moved to the sidecars).

### epics-pva-rs

- **perf**: `ServerConn` writer task now drains queued frames via
  `try_recv` after the first await and issues a single
  `write_all(&batch)` for the combined buffer. Eliminates one
  syscall per frame under bursty workloads (subscribe storms,
  reconnect floods); cancel / backpressure semantics unchanged.

### docs

- **add**: a reference feature map — Layer 1
  stable inventory of the CA and PVA public API and wire protocol
  surfaces, extracted from `epics-base/modules/ca` (libca + rsrv,
  177 entries, pinned at `c9817fa59`) and `pvxs` (174 entries,
  pinned at `9beba6b`). Each entry has a stable ID, symbol,
  upstream `header:line` citation, and a one-line description,
  grouped by functional area. Layer 2 (epics-rs coverage overlay)
  is intentionally left as a future artifact.

## v0.13.6 — 2026-05-03

Fixes a false-positive `PeriodCollapse` cascade against IOCs that
emit standard `online_notify_task` ramp-up beacons (20 ms doubling
to 15 s) — including epics-ca-rs's own server, so an IOC built on
this crate would trip its own client-side beacon monitor on every
fresh run. Symptom in the field: `get_with_metadata(timeout=2.0)`
against the mini-beamline IOC failed for the first ~10 s of the
run, driven by transport watchdog flag → echo probe → 5 s
timeout → spurious channel disconnect.

### epics-ca-rs

- **fix**: `BeaconState::period_estimate` is now `Option<Duration>`
  with `None` initial. The first observed inter-beacon interval is
  adopted as the initial estimate (libca `bhe.cpp:51,199` parity:
  `averagePeriod = -DBL_MAX` until `averagePeriod = currentPeriod`
  on the second beacon), and the EMA blends in from there. The
  prior `Duration::from_secs(15)` placeholder caused every
  ramp-up beacon past the 50 ms `MIN_PERIOD_COLLAPSE_INTERVAL`
  floor to satisfy `actual_interval < period_estimate / 3` and
  classify as `PeriodCollapse`. The PeriodCollapse classification
  now skips when `period_estimate.is_none()`, which is by
  construction true until the second beacon — and after that
  the EMA tracks the actual server cadence rather than a hardcoded
  guess.
- **test**: regression guard
  `rsrv_rampup_beacons_do_not_fire_period_collapse` simulates the
  full 11-beacon ramp-up sequence (20 ms, 40 ms, …, 10.24 s) and
  asserts no `PeriodCollapse` fires past the initial
  `FirstSighting`. Total `epics-ca-rs --lib` is now 96 tests.

## v0.13.5 — 2026-05-03

Doctest-only patch on top of v0.13.4. The `process_bucket` doc
in `epics-ca-rs/src/client/search.rs` had a 4-space-indented
pseudo-code line that rustdoc treated as a Rust code block,
breaking `cargo test -p epics-ca-rs` (doctests). Production
behaviour unchanged from v0.13.4 — only docs.

### epics-ca-rs

- **fix**: wrap the `next = (idx + min(attempt, nBuckets)) %
  nBuckets` formula in a ```text fence so rustdoc skips it
  instead of compiling. Caught by GitHub Actions CI; pre-publish
  verification used `cargo test --lib` which skips doctests.

## v0.13.4 — 2026-05-03

PVA + CA reconnect-after-IOC-restart parity with pvxs
`Channel::disconnect`. Skips v0.13.3 because the PVA-only fix
matured into a paired PVA+CA bundle in the same release cycle.

End-to-end pvmonitor-rs / camonitor-rs reconnect after a brief
IOC restart was 5-30 s + dependent on beacon arrival luck;
post-fix it's ≤ 1 s on both paths (next 1 Hz tick).

### epics-pva-rs

- **fix**: `placement_bucket` / `cascade_smoothed_next` free fns
  extracted; `Reconnect` placement is now `current_bucket`
  (pvxs `client.cpp:213` parity, holdoff = 0). Per-channel retry
  escalation follows pvxs `tickSearch:1193-1196` (`nSearch+1`
  bucket forward push: 1 s, 2 s, 3 s, …, 30 s cap) plus 100+
  delta cascade smoothing (`client.cpp:1199-1206`). Removes the
  earlier `(current+1+sid%30)` formula and the misnamed
  `holdoff_cycles + RETRY_HOLDOFF_BUCKETS=10` that conflated
  pvxs's pre-CREATE_CHANNEL holdoff with the steady-state retry
  cadence.
- **fix**: `Channel::ensure_active` no longer applies an outer
  timeout to `Reconnect` `find()`. The 200 ms cap was
  cancelling SEARCHes before their bucket fired (F6 zombie-drop
  path). The engine now drives recovery indefinitely until
  SEARCH_RESPONSE arrives or the caller drops the future.
- **fix**: paired with the above, single-shot ops
  (`pvget` / `pvput` / `pvrpc`) now wrap `ensure_active` in
  `tokio::time::timeout(op_timeout, …)`. Without this the
  user-facing future would hang forever when the server
  permanently disappears. Monitor loops keep the bare
  unbounded await — their cancel path is `SubscriptionHandle`
  drop.
- **internal**: stale "sid-hashed" comments rewritten;
  `RECONNECT_FIND_TIMEOUT` constant deleted; `Pending.holdoff_cycles`
  field deleted; SearchReason doc rewritten with the new model.
- **test**: 7 unit tests against the extracted free fns
  (placement, escalation, smoothing default, smoothing boundary
  at delta=100), 3 integration tests
  (`reconnect_search_broadcasts_within_one_tick`,
  `hurry_up_kicks_pending_searches_at_fast_tick_cadence`,
  `retry_escalation_pvxs_pattern`), 1 regression guard
  (`reconnect_find_does_not_complete_without_response` — catches
  any future PR that reintroduces a caller-side timeout). Total
  `epics-pva-rs --lib` is now 191 tests.

### epics-ca-rs

- **fix**: same five-part pvxs-parity port applied to
  `epics-ca-rs/src/client/search.rs`. CA's 3-way `SearchReason`
  (Initial / BeaconAnomaly / Reconnect) folds into the shared
  `placement_bucket` shape: Initial and BeaconAnomaly land at
  `current+1` (immediate broadcast / fast-tick-driven retransmit
  pair), Reconnect at `current_bucket`. Pre-existing comment on
  `handle_request` flagged this as the gap that "made ca-rs
  single-channel reconnect feel slower than pva-rs"; the port
  closes it.
- **fix**: `process_bucket` re-arm is inline (split-borrow on
  `state.{pending, buckets}`) so `cascade_smoothed_next` sees
  the running per-tick bucket buildup. The earlier batched
  `rearm: Vec<(u32, usize)>` defeated within-tick smoothing — a
  5000-channel mass-disconnect saw delta=0 for every cid and
  piled them all into `current+1`. PVA-rs uses the equivalent
  pattern; this commit recovers parity.
- **internal**: `RETRY_HOLDOFF_CYCLES` const + `holdoff_cycles`
  field deleted; bucket-placement / retry-escalation logic
  shared via the same free-fn pair as PVA.
- **test**: replaced the now-incorrect `reconnect_bucket_spread`
  test (it asserted cid-hash spread, which we no longer do)
  with five unit tests against the extracted free fns + 2
  integration tests (`reconnect_search_broadcasts_within_one_tick`,
  `retry_escalation_pvxs_pattern`). Total `epics-ca-rs --lib`
  is now 95 tests.

## v0.13.2 — 2026-05-03

Single-fix patch for the multi-IOC-on-one-host workflow: starting a
second PVA IOC while a first was already running used to panic the
server task with `Os { code: 98, kind: AddrInUse }` from the
hard-coded TCP port 5075 bind. CA path was unaffected (its server
defaults to ephemeral TCP). UDP 5076 was already shareable across
local PVA processes via SO_REUSEADDR + SO_REUSEPORT, and the
v0.13.0 ORIGIN_TAG forwarding path already routes SEARCH between
co-bound UDP responders — only the TCP single-bind was the
remaining bottleneck.

### epics-pva-rs

- **fix**: `PvaServer::start` falls back to ephemeral (`tcp_port = 0`)
  on `AddrInUse` / `PermissionDenied` if the requested port is
  non-zero. Single retry, mirrors pvxs `serverconn.cpp:493-499`
  (`bind_addr.setPort(0); fallback = false; continue;`). The
  actually-bound port flows out via `bound_tcp_port` and is what
  the UDP responder advertises in SEARCH_RESPONSE / beacons, so
  clients still reach the second server. A `tracing::warn!` with
  requested / bound / error fields is emitted on fallback so
  operators can see when 5075 was contended.
- **test**: 2 unit tests in `tcp_fallback_tests` —
  port-blocked-by-pinned-listener triggers fallback (no panic,
  different port returned, blocker still holds original);
  requested-port-available happy path. Total `epics-pva-rs --lib`
  is now 184 tests (up from 182).

## v0.13.1 — 2026-05-03

CA client beacon-watchdog rewrite for libca parity. Eliminates a
false-positive disconnect storm that surfaced whenever multiple
`CaClient` instances co-existed in one process (e.g. pyepics shim +
ophyd-async backend + integration-test fixture, all in the same
Python process). Each fresh client used to fire a spurious
`EchoProbe` on its very first beacon from every IOC; under load
the 5-s echo deadline tripped and produced cascading
`TcpClosed` → reconnect events that the user perceived as random
"restored N subscriptions" log spam.

The fix splits beacon handling into a libca-style dual-path
design: search-engine wake-up on classified anomalies, and a
per-circuit watchdog that healthy beacons refresh and anomaly
beacons leave alone. Internal-only API changes — no public
breaking changes.

### epics-ca-rs

- **fix**: beacon anomalies are now classified into
  `BeaconAnomalyKind::{FirstSighting, IdMismatch, PeriodCollapse}`.
  Only the latter two emit warn-level "IOC may have restarted"
  diagnostics and feed the
  `ca_client_beacon_anomalies_total` metric; `FirstSighting` is a
  per-client bookkeeping event (our beacon map was empty for this
  server, not "the IOC restarted") and now logs at debug under
  `ca_client_beacon_first_sighting_total`. Resolves the misleading
  warns that started appearing for every IOC at process start when
  several `CaClient`s came up in parallel.
- **fix**: removed the immediate `EchoProbe` on beacon anomaly
  (libca's `tcpRecvWatchdog` model). The transport's per-circuit
  read loop is now structured around a single pinned
  `tokio::time::Sleep` whose deadline is mutated in place by:
  data arrival (clear flags + reset to now + 30 s — libca
  `messageArrivalNotify`), healthy beacon arrival (reset to
  now + 30 s when the anomaly flag isn't set — libca
  `beaconArrivalNotify`), and anomaly beacon arrival (set sticky
  flag, deadline UNCHANGED — libca `beaconAnomalyNotify`).
  Idle expiry still sends an echo and switches to the 5-s
  echo-pending state; the change is that we no longer pre-empt
  the 30-s schedule on a beacon anomaly. The previous fast-track
  was the trigger for the disconnect storm under load.
- **fix**: libca `bhe.cpp:179` parity (narrowed) — a beacon whose
  sequence number jumps forward by 2 or 3, or backwards by 1-4,
  is dropped as a duplicate-route artifact rather than classified
  as `IdMismatch`. Without this, multi-NIC sites that delivered
  redundant copies tripped the watchdog flag and suppressed
  healthy-beacon refreshes for ~30 s on what was in reality a
  perfectly healthy IOC. We deliberately narrow libca's
  256-id backwards window to 4 because our `IdMismatch` branch
  catches restart-to-1 directly via the id sequence (libca relies
  on period-collapse instead and would otherwise swallow that
  signal into the dedup path).
- **fix**: `BeaconArrival` routing falls back to port-only
  matching when the beacon's announced address doesn't exactly
  match an operational circuit's `server_addr`. Two real-world
  cases fold into the same fallback: INADDR_ANY (the IOC sent
  `available = 0` and the upstream repeater didn't rewrite it)
  and multi-homed IOCs whose beacon NIC differs from the NIC the
  search-reply came in on. Cross-host port collisions cause a
  benign false-refresh — the wrong circuit's deadline is pushed
  by 30 s, but its own watchdog still detects death within
  30 + 5 s if it actually died. Routing logic extracted into
  `beacon_arrival_targets` and unit-tested.
- **fix**: `connect_server` now runs in a `tokio::task::JoinSet`
  rather than awaiting inline in the transport command loop.
  Previously a 5-s TCP / 15-s TLS handshake on server A blocked
  every other command — `BeaconArrivalNotify` for already-
  connected circuits, `CreateChannel` for server B, etc. — for
  the duration. Per-server FIFO is preserved by a
  `HashMap<SocketAddr, Vec<TransportCommand>>` queue that drains
  on connect completion. Connect failure surfaces
  `ChannelCreateFailed` for queued `CreateChannel` commands and
  a single `TcpClosed` so the coordinator can clear server
  state.
- **internal**: introduced `CoordRequest::BeaconArrival` (separate
  from `ForceRescanServer`); `TransportCommand::EchoProbe` removed
  in favour of `TransportCommand::BeaconArrivalNotify`. Read loop
  drops `Arc<Notify>` echo_probe in favour of an
  `mpsc::UnboundedSender<bool>` per circuit. The `biased;` hint on
  read_loop's select is removed — tokio's randomized polling
  gives starvation-free fairness, and the bias was risking the
  opposite of what the comment claimed.
- **test**: 3 new transport `read_loop` virtual-clock tests
  (healthy-beacon-extends, anomaly-suppresses-refresh,
  data-clears-flag) using `tokio::test(start_paused = true)` and
  `tokio::io::duplex` for the mock peer; 5 new `beacon_monitor`
  classification / dedup tests; 6 new `beacon_arrival_targets`
  routing tests. Total `epics-ca-rs --lib` is now 89 tests, up
  from 76.
- **dev-deps**: added `tokio` with `test-util` feature for the
  virtual-clock tests.

## v0.13.0 — 2026-05-01

Operational fixes for the local-IOC zero-config workflow + CLI tool
output parity with the C counterparts. Two SEARCH-path bugs that
left `pvget-rs PV` hanging against a local pva-rs server are fixed
at root cause; the four CA / four PVA tools now match `caget` /
`pvget` byte-for-byte on the legacy `-M nt` path. New ORIGIN_TAG
forwarding port lands the pvxs UDP-collector mechanism for
multi-server-on-one-host topologies.

### Breaking
- CLI tool default output (caget-rs / camonitor-rs / caput-rs /
  cainfo-rs / pvget-rs / pvmonitor-rs / pvput-rs) now matches the
  legacy C tools byte-for-byte (PV name padded to 30 chars, `%g`
  6-digit precision, double-space ts↔value, `Old :` / `New :` echo
  with timestamps). Scripts that parsed the previous shape need
  updating.

### epics-pva-rs
- **perf**: `pvget-rs <PV>` first-response latency 1 s → 5–10 ms
  (legacy `pvget` parity). Two root causes: search-engine
  `Multi`/FindAll deadline check was tied to the 1 Hz tick — a
  `SEARCH_RESPONSE` arriving in 5 ms still sat in `accumulated`
  until the next tick; `channel.ensure_active` used `find_all()`
  (always 200 ms) for the initial resolve. Added a
  `tokio::time::sleep_until(earliest_deadline)` arm to the engine
  select; switched ensure_active to `find()` (delivers on first
  response) wrapped in a `MULTI_SERVER_WINDOW` timeout.
- **fix**: `EPICS_PVA_AUTO_ADDR_LIST=YES` (the default) now adds
  per-NIC IPv4 broadcast addresses + `127.0.0.1` to SEARCH
  destinations. Previously only `255.255.255.255` was sent — macOS
  doesn't reliably translate that into per-subnet broadcast, so
  local IOCs bound to `192.168.X.255:5076` never saw the SEARCH.
- **fix**: client beacon socket no longer binds the loopback NIC.
  SO_REUSEPORT load-balanced inbound packets between the client
  beacon socket and any local pva-rs server's UDP responder,
  randomly losing SEARCH traffic.
- **fix**: `EPICS_PVA_ADDR_LIST` DNS hostnames (`localhost`,
  `ioc01.lab.local`, etc.) now resolve. Spawn-time resolve via
  `parse_addr_list_with_port`; IPv4 preferred over IPv6 since
  macOS's `localhost` → `::1` ordering broke
  `EPICS_PVA_ADDR_LIST=localhost`.
- **feat**: ORIGIN_TAG forwarding port (server-side). UDP responder
  receives `CMD_ORIGIN_TAG` packets on `224.0.0.128` loopback
  multicast and forwards unicast SEARCHes via the same channel for
  multi-server-on-one-host topologies. `Origin` enum
  (Direct / FromOriginTag) tags how a SEARCH reached the responder;
  anti-loop guard prevents re-forwarding.
- **feat**: `PvaCodec::build_origin_tag_prefix` /
  `try_peel_origin_tag` codec helpers (24-byte prefix shape, BE PVA
  header `cmd=22 len=16` + IPv4-mapped IPv6 dest).
- **feat**: legacy `pv*` flag set on every PVA tool (`-V`, `-w`,
  `-r`, `-p`, `-M`, `-v`, `-q`, `-d`).

### epics-ca-rs
- **fix**: `EPICS_CA_ADDR_LIST` with an unresolvable hostname token
  now drops the bad entry and continues. Previously the first bad
  token propagated via `?` and panicked main() (caget / camonitor /
  caput).
- **feat**: full C-tool flag set on every CA tool — `-V`, `-t`,
  `-a`, `-d`, `-c`, `-p`, `-n`, `-#`, `-S`, `-e`/`-f`/`-g`, `-s`,
  `-lx`/`-lo`/`-lb`, `-0x`/`-0o`/`-0b`, `-F`. `-a`/`-l` echo real
  DBR_TIME server timestamps + alarm pairs.

### epics-base-rs
- **feat**: `IfaceMap::spawn_refresh(period)` — periodic
  `getifaddrs()` poller (pvxs `IfMapDaemon` parity, 15 s default).
  Refreshes the shared interface snapshot so dynamic-NIC scenarios
  (DHCP / hot-plug / VM live-migration) update SEARCH/beacon
  destinations without a process restart.
- **feat**: `AsyncUdpV4::bind_non_loopback(port, broadcast)` —
  bind one socket per IPv4 NIC except loopback. Used by the PVA
  client beacon socket to avoid SO_REUSEPORT races with co-located
  servers.
- **feat**: `bind_loopback_mcast(port)` — wildcard-bound UDP
  socket joined to `224.0.0.128` via `127.0.0.1` for the
  ORIGIN_TAG forwarding channel.

## v0.12.0 — 2026-04-30

PVA/CA stability sweep. A cold-eye cross-review across pva-rs / ca-rs
/ bridge-rs surfaced dead-letter disconnect paths and silent
beacon-anomaly handling that unit tests had missed; pvxs git-history
archaeology (1220 commits triaged) ported the remaining
protocol-level gaps.

### Breaking
- `SearchEngine::find` / `find_all` gain a `reason: SearchReason`
  argument so mass-reconnect cascades spread across the bucket ring
  instead of bursting in a single tick.

### epics-pva-rs
- Server-initiated `CMD_DESTROY_CHANNEL` now cancels every in-flight
  op for the destroyed SID; monitor streams previously hung silently
  until the whole TCP connection died.
- `CMD_MESSAGE` from server is decoded and logged at the level
  matching its `mtype` — previously corrupted the monitor data
  stream (mtype=0) or was silently dropped (Warn/Err).
- `DESTROY_REQUEST` payload corrected to `sid + ioid` (no spurious
  subcmd byte) for pvxs interop.
- `DiscoverPing` uses the spec wire format (`MustReply` flag, empty
  protocol/channel list, raw `::`); old packet shape was silently
  ignored by pvxs servers.
- `random_guid()` seeds from `/dev/urandom`; `BeaconTracker` caps
  at 20 000 entries with warn-once on cap (DoS / poison-feed
  defence).
- Reason-aware search: `Reconnect` is sid-hashed across all 30
  buckets with no immediate fire; `Initial` keeps the immediate
  broadcast for fast single-channel latency.
- `find_all` flushes `Vec::new()` at deadline + drops closed
  responders so missing PVs no longer hang past the caller's
  timeout.

### epics-ca-rs
- `CMD_SERVER_DISCONN` wakes blocked `caget` / `caput` waiters with
  `CaError::Disconnected` (was leaving them parked until the
  caller's outer timeout).
- Reason-aware search scheduler matches the pva-rs split.
- Beacon stale-prune (180 s) replaces the every-beacon soft-poke
  that trapped multi-IOC networks in 200 ms fast-tick mode.
- Multi-NIC duplicate-beacon detection (same `cid`) + 50 ms
  period-collapse floor.
- Nameserver TCP read task no longer leaks on client shutdown.

### epics-bridge-rs
- `BeaconAnomaly::request()` from `ca_gateway` now actually emits a
  beacon via the new `CaServer::beacon_anomaly_handle` pulse —
  previously silent on the wire.

### Tooling / docs
- Full pvxs 1220-commit cross-check with per-batch verdicts.

## v0.11.1 — 2026-04-29

Patch release. v0.11.0 shipped a regression in which default
`pvmonitor` callers stalled after ~5 events; this release fixes that
and supersedes v0.11.0 (which has been yanked from crates.io).

### epics-pva-rs
- **fix**: server-side pipeline credit window (P-G11, originally added
  in v0.10.5 → 0.11.0 round-6) was applied unconditionally to every
  Monitor op. pvxs only enables flow control when the client's
  pvRequest sets `record._options.pipeline=true`; without that opt-in,
  default `pvmonitor` callers stalled after the initial snapshot + 4
  updates. The window is now gated on the actual pvRequest option.

## v0.11.0 — 2026-04-29

Highlights since v0.10.5:

### epics-pva-rs
- Axum-style PVA service framework: `#[pva_service]` attribute macro,
  `#[derive(NTScalar)]` / `#[derive(NTTable)]`, `pvget_typed` /
  `pvput_typed` / `pvmonitor_typed` typed entry points.
- Zero-copy `ScalarArray` encode/decode (memcpy fast path) and
  raw-frame monitor forwarding (default-on in bridge gateways).
- `PvaClient` API: `discover()`, `pvget_with_request()`,
  `pvput_with_request()`, `pvmonitor_with_request()`, `pvput_field()`,
  `pvinfo()` now uses `GET_FIELD` instead of full `GET`,
  per-server TLS SNI from `EPICS_CA_NAME_SERVERS` hostnames,
  peer connection stats, async `Operation` handle.
- `PvaServer::start` binds the TCP listener synchronously inside
  `start()`, removing the pick-and-drop race that previously needed
  cross-binary serialisation in tests.

### epics-bridge-rs
- `pva_gateway` — PVA-to-PVA proxy mirroring pvAccessCPP's `pva2pva`
  / `p2pApp`, with multi-downstream fan-out and tower-style
  middleware (`ReadOnlyLayer`, `AclLayer`, `AuditLayer` with mpsc
  sink + `Put` / `Get` / `Subscribe` / `Rpc` event kinds).
- Stability gap closures from kodex-driven re-audits (rounds 4–18):
  segmented-message reassembly, `Vec::with_capacity` OOM caps,
  beacon burst-then-slowdown smoothing, server task leak on
  disconnect, GET_FIELD on unknown SID, audit-string allocation
  cap, search-request OOM follow-up.

### epics-tools-rs
- `procserv` — Rust port of `epics-modules/procServ` (forkpty
  child supervisor with restart policy and telnet log shell).

### Tooling
- `cargo-nextest` adoption (`.config/nextest.toml`) — default-suite
  warm runtime drops from ~30 s to ~7 s. Test-groups cap concurrency
  on PVA listener / softIoc / tempfile-bound suites.
- Workspace clippy clean under `-D warnings`.

## v0.10.5 — 2026-04-28 — libca/RSRV deeper parity + kodex-driven review fixes

Continues the v0.10.4 line by closing the deeper libca/RSRV gaps surfaced
by kodex 0.9.0 analysis, then applying the actionable items from a
layer-by-layer code review across `pva-rs`, `ca-rs`, and `bridge-rs`.

### epics-ca-rs — libca/RSRV API parity

**Round 1 (commit `957d506`)**
- `SyncGroup` (`ca_sg_create`/`get`/`put`/`block` analog) — batch async
  ops with collective wait via `try_join_all`.
- Runtime address-list mutation: `CaClient::add_address(addr)` /
  `set_address_list(addrs)` (libca `addAddrToChannelAccessAddressList` /
  `configureChannelAccessAddressList`).
- `casr` iocsh command (RSRV `casr` analog) on `epics_ca_rs::server::iocsh`,
  reading from `Arc<ServerStats>` (connects/disconnects/uptime).
- `Channel::on_access_rights_change(cb)` callback wrapper (removed at
  `ecf39866d`).

**Round 2 (commit `007346e`)**
- `Channel::on_connection_change(cb)` — libca `ca_change_connection_event`
  analog. Filters Connected / Disconnected events from the broadcast.
  Removed at `ecf39866d`.
- `Channel::host_name()` — libca `ca_host_name` analog returning the
  resolved server address.
- `Channel::receive_watchdog_delay() -> Duration` — libca
  `ca_receive_watchdog_delay`. New `CoordRequest::GetWatchdogDelay`
  variant; coordinator tracks per-server `last_rx_at` updated from every
  TransportEvent that implies an inbound frame.
- `CaClient::ioc_connection_count() -> usize` — libca
  `ca_get_ioc_connection_count`.
- Server-side ACF reload broadcast (RSRV `sendAllUpdateAS` analog):
  `CaServer.acf_reload_tx: broadcast::Sender<()>`; each accepted TCP
  client races read against reload notifications via `tokio::select!`,
  re-pushing `CA_PROTO_ACCESS_RIGHTS` for every open channel on signal.
  Both `reload_acf*()` and the introspection `POST /reload-acf` route
  fire it.

### Review-driven fixes

- **Dead code removal**: `epics-pva-rs/src/client_native/{ops.rs, conn.rs}`
  deleted (~750 LOC). The legacy one-shot `Connection`+`op_*` path was
  superseded by `ops_v2` (Channel-aware with auto-reconnect) months ago;
  only a stale doc comment in `channel.rs:19` referenced it.
- **bridge-rs group `field[N]` indexing semantic fix**: `qsrv::group::get_nested_field`
  changed return type from `Option<&PvField>` to `Option<Cow<PvField>>`.
  `field[N]` on a `ScalarArray` now returns the indexed element wrapped
  as `PvField::Scalar`; `field[N].child` on a `StructureArray` descends
  into the element and continues navigating. Previously both cases
  silently returned the whole array, breaking NTTable column[N] paths.
- **bridge-rs gateway PUT/GET channel reuse**: `UpstreamManager` now stores
  `UpstreamSubscription { channel: Arc<CaChannel>, task }` per upstream
  PV. Direct put/get reuse the subscribed channel instead of opening a
  fresh one — 3 round-trips → 1 RT per write/read.
- **CaChannel clone safety**: `CaChannel` was `Clone` but its `Drop` impl
  fired `CoordRequest::DropChannel` per drop, so cloning + dropping the
  clone tore down the original. Introduced a private `ChannelLifecycle`
  guard wrapped in `Arc`; `DropChannel` now fires exactly once when the
  last clone is dropped. Fixes a latent bug in `SyncGroup::get/put`
  where each scheduled future cloned the channel.
- **pvalink resolver sync fast path**: added `PvaLink::try_read_cached()`
  and `PvaLinkRegistry::try_get()` so the record-link `ExternalPvResolver`
  closure (and `LinkSet::get_value` / `is_connected`) hit a sync
  `parking_lot` cache without ever calling `block_on` when the monitor
  has already delivered. `block_on` is only paid on first-open / first-event.
- **pvalink scheme tightening**: `strip_scheme` no longer accepts `ca://`
  — pvalink handles PVA only; `ca://` belongs to the libca link scheme.

## v0.10.4 — 2026-04-28 — pvxs API parity (src + ioc + tools) and lset abstraction

A nine-commit pass closing every kodex-flagged gap relative to the
pvxs upstream. The `pva-rs` ↔ `pvxs/src` surface is now functionally
equivalent (modulo C++ STL idioms that don't translate to Rust);
`bridge-rs` ↔ `pvxs/ioc` covers QSRV + pvalink at iocsh + record-link
levels; new CLIs in `pva-rs/src/bin` mirror `pvxs/tools`.

### epics-pva-rs — pvxs API parity (3 rounds)

**Round 1 — lifecycle, multi-source, monitor handle, name servers**
- `PvaClient`: `close`, `hurry_up`, `cache_clear`,
  `ignore_server_guids`, per-call forced server (`pvget_from`,
  `pvput_to`), `name_servers` env wired (`EPICS_PVA_NAME_SERVERS`),
  multicast UDP join, `report` snapshot.
- `PvaServer`: `start` / `stop` / `wait` / `run` / `interrupt` (SIGINT
  trap), `client_config()`, `config()`, `report()`, `ignore_addrs`
  ACL, `monitor_*_watermark` diagnostics.
- `CompositeSource` multi-source registry with priority order.
- `pvmonitor_handle` returns `SubscriptionHandle` (pause/resume/
  stats/stop). `SubscriptionStat` metrics.
- Wire: `build_monitor_pause` / `build_monitor_resume` (subcmd
  0x04/0x44).

**Round 2 — SharedPV callbacks, builders, Discover**
- `SharedPV`: `on_first_connect`, `on_last_disconnect`, `on_put`,
  `on_rpc`, `attach`, `fetch`, `prune_subscribers`.
- `MonitorBuilder::server` → `pvmonitor_handle_from(pv, addr, cb)`.
- `ConnectBuilder`: `server()`, `sync_cancel(bool)`,
  `ConnectHandle::wait()`. `SubscriptionHandle::stop_sync` (pvxs
  syncCancel(true) analog).
- `PvaClientBuilder`: `priority(0..7)`, `tcp_timeout(Duration)`,
  `share_udp(bool)` (process-wide search engine via OnceCell),
  `MonitorEvent` / `MonitorEventMask` typed events.
- Discover: `Discovered::Online` carries `peer` + `proto`; beacon
  parser rewrites 0.0.0.0 → peer.ip(). `SearchEngine::ping_all()` /
  `PvaClient::ping_all()` (`DiscoverBuilder::pingAll`).
- `PvaServerConfig::isolated()` + `PvaServer::isolated()` factories.
- `PvRequestBuilder` (`field`/`record`/`pv_request`/`raw_request`/
  `build`) — pvxs RequestBuilder parity.

**Round 3 — TypeDef, Value coercion, ca-auth roles, log reload**
- `Value::clone_empty()` (pvxs `cloneEmpty` parity).
- `Value::copy_in` / `copy_out` / `try_copy_in` / `try_copy_out`
  (pvxs naming aliases).
- `TypeDef` + `Member` fluent builder for `FieldDesc` trees.
- `crate::log` module: `init_filter` (reload::Layer), `set_global_handle`,
  `set_log_filter(spec)`, `set_log_level(target, level)`. pvxs
  `logger_config_str` / `logger_level_set` parity.
- `auth::posix_groups()` POSIX `getgrouplist(2)` wrapper.
- ca-auth wire payload now advertises `groups: string[]`; server-side
  `ClientCredentials.roles` reads `groups`/`roles` either name.
- `ClientCredentials::peer_label(peer)` formatter.
- `PvaServerConfig::auth_complete` post-validation hook.
- `version_int()` const fn + `VERSION` const.

### epics-bridge-rs — QSRV + pvalink (3 rounds)

**Round 1 — iocsh integration**
- `dbLoadGroup` / `processGroups` / `qsrvStats` iocsh commands,
  bound to a shared `Arc<BridgeProvider>`. `BridgeProvider.groups`
  switched to `parking_lot::RwLock` for interior mutability.

**Round 2 — pvalink record-link wiring**
- `PvaLinkResolver` wraps the registry + tokio handle + read counter.
  `install_pvalink_resolver(db, handle)` registers both an
  `ExternalPvResolver` closure and (in round 3) the new
  `LinkSet`.
- `pvxr` / `pvxrefdiff` / `dbpvxr` iocsh commands.
- `wait_for_link_connected(pv, timeout)` (pvxs
  `testqsrvWaitForLinkConnected` analog).

**Round 3 — completeness pass**
- `resetGroups` iocsh + `BridgeProvider::reset_groups()`.
- `dbLoadGroup` macros arg now expands `${NAME}` against the
  `name=value,...` macros string with `std::env::var` fallback.
- `BridgeProvider::group_member` / `get_group_field` /
  `put_group_field` (pvxs `getGroupField`/`putGroupField`).
- `op_stats()` cumulative counters (channels created, GET, PUT,
  SUBSCRIBE) surfaced via `qsrvStats`.
- `PvaLinkConfig::scan_on_update`. `PvaLink::is_connected` /
  `alarm_message` / `time_stamp` / `latest_value` (pvxs lset
  helpers).
- `PvaLinkResolver::set_enabled` / `is_enabled`. `pvalink_enable`
  / `pvalink_disable` iocsh.

### epics-base-rs — LinkSet abstraction

- New `LinkSet` trait + `LinkSetRegistry` keyed on URL scheme.
- `PvDatabase::register_link_set(scheme, lset)` /
  `link_set(scheme)` / `registered_link_schemes()`.
- `resolve_external_pv` dispatches through the lset registry first,
  falls back to the legacy `ExternalPvResolver`. Backward-compat.
- `PvDatabase::record_link_fields(name)` enumerates link-shaped
  String fields by parsing each value through `parse_link_v2` —
  underpins per-record `dbpvxr`.
- `dbpvxr <record>` is now a real per-record dump: connected /
  value / alarm / timeStamp for each `pva://` link, plus single-line
  descriptions of `ca://` / db / constant links.

### epics-pva-rs/src/bin — pvxs/tools parity

- `pvcall-rs`: RPC client. `field=value` → NTURI request → `pvrpc`.
- `pvlist-rs`: server discovery via `SearchEngine::discover` +
  optional `ping_all`. Verbose mode adds GUID / proto / peer.
- `pvxvct-rs`: PVA Virtual Cable Tester. Decodes SEARCH / BEACON
  frames. `-C` / `-S` direction filter, `-H` host filter.
- `mshim-rs`: beacon / search multicast shim. `-L listen` /
  `-F forward` endpoints, auto multicast join, same-peer feedback
  guard. Bug found via `testudpfwd` integration test: send_sock
  needs `set_nonblocking(true)` for tokio::UdpSocket::from_std.

### Tests — pvxs test/* parity (final round)

- 9 `testTypeDef` parity unit tests (TypeDef + Member builder).
- 6 `testqsingle` parity tests (BridgeChannel get/put e2e: ai /
  longin / stringin / waveform).
- 4 `testqgroup` parity tests (atomic + non-atomic group put-then-get,
  config parse + finalize).
- 2 `testudpfwd` integration tests (mshim-rs binary forwarding,
  invalid-endpoint exit code).
- 7 inline `parse_endpoint` unit tests in mshim-rs.

### Workspace bump

- `0.10.3` → `0.10.4` across workspace + dependency pins.

## v0.10.3 — 2026-04-28 — pva-rs reconnect machinery brought up to pvxs parity

A focused pass on `epics-pva-rs` client-side reconnect: the v0.10.2
review identified the gaps relative to pvxs (`pva-rs reconnect gaps vs
pvxs` in kodex). All five items closed in this release. The protocol
behaviour now mirrors pvxs `client.cpp` and `clientconn.cpp` — same
constants, same trigger conditions — without the libca-only extras
(penalty box, circuit breaker, multi-lane retry).

### Cooperative search-bucket ring

- Replaces the per-channel `BACKOFF_SECS` exponential schedule with a
  30-bucket ring rotated at 1 s. Each tick processes exactly one
  bucket so steady-state UDP search load is `O(pending / 30)` packets
  per second instead of `O(pending)`. Mirrors pvxs `client.cpp`
  `searchBuckets[nBuckets=30]`.
- New searches land in `(current + 1) % 30`; first retry rotates
  back to the same slot 30 ticks later; subsequent retries shift by
  an extra `RETRY_HOLDOFF_BUCKETS = 10` (matches pvxs
  `Channel::disconnect` holdoff at client.cpp:155-163).

### `poke()` — fast-tick mode on fresh server identity

- When a beacon delivers a new (server, GUID) pair (server restart or
  brand-new server), the search engine flips its tick interval to
  200 ms for one full revolution (≈ 6 s) so every pending search
  retries quickly. Reverts to 1 s afterwards. Mirrors pvxs
  `ContextImpl::poke()` (client.cpp:713) with the 30 s pokeHoldoff
  enforced by the same `first_announce` gate that drives the
  `Discovered` events.
- Periodic same-GUID beacons no longer pull pending searches'
  `last_attempt` forward (closes a regression: every 15 s beacon
  effectively reset every backoff regardless of whether anything
  changed).

### Beacon-timeout pruning + `Discovered::Timeout`

- `BeaconTracker::prune_stale(max_age)` walks the throttle map and
  evicts entries whose `last_seen` is older than `max_age`,
  returning the (server, guid) tuples that were dropped.
- The search engine now runs a `BEACON_CLEAN_INTERVAL = 180 s` tick
  that calls `prune_stale(BEACON_TIMEOUT = 360 s)` and emits
  `Discovered::Timeout` for each pruned server. Application
  observers subscribed via `SearchEngine::discover()` see online /
  timeout transitions both ways. Mirrors pvxs `tickBeaconClean`
  (client.cpp:1254).
- New `Discovered::Timeout { server, guid }` variant on the public
  enum.

### Connect-fail holdoff per channel

- `Channel` gained `holdoff_until: Option<Instant>` and
  `connect_fail_count: AtomicU32`. `ensure_active` now sleeps until
  `holdoff_until` before issuing a fresh search; on every full
  candidate-list failure the counter increments and the holdoff is
  set to `2^min(fails-1, 4)` seconds (1 s → 16 s cap). On the next
  successful Active transition both fields reset. Mirrors pvxs
  `Channel::disconnect` 10-bucket future-push, generalised so
  callers that retry tightly (e.g. monitor reconnect loops) don't
  spin against a dead server.

### Tests

- `beacon_throttle::tests::prune_stale_returns_aged_out_entries`
  covers the new prune API.
- All existing 128 lib tests + 118 parity tests + 4 stability tests
  pass against the new tick / bucket logic.

### What was deliberately NOT added

Per the v0.10.2 kodex `tech_debt` entry: pvxs deliberately omits the
libca penalty box, circuit breaker, and multi-lane retry buckets. We
match that decision — those features remain CA-only (in `epics-ca-rs`)
and would re-introduce complexity that pvxs ships without for a
reason. If a real flapping-server incident in production calls for
them later, the data point goes through CA-rs first.

## v0.10.2 — 2026-04-28 — kodex-driven cross-crate review pass

A self-review using the kodex knowledge graph as a baseline (so we
didn't re-examine the v0.10.1 wire-format fixes) plus three parallel
agent reviews surfaced a set of polish + correctness items that
weren't worth blocking v0.10.1 on but accumulate now into a clean
release.

### ca-rs (client TLS)

- `CaClientConfig::tls_server_name: Option<String>` (env
  `EPICS_CA_TLS_SERVER_NAME`) overrides the SNI / cert-hostname-
  verification name when wrapping a TCP virtual circuit in rustls.
  Without it, SNI fell back to the server's IP literal — which only
  validates against IP-bound certs. The override unblocks
  hostname-bound rustls cert verification for hostname-bound deployments.

### ca-rs (server cap-token verification)

- `CaServerBuilder::with_cap_token_verifier(verifier)` (feature
  `cap-tokens`) installs a `TokenVerifier` on the listener. CLIENT_NAME
  payloads beginning with `cap:` now flow through the verifier; the
  resolved `sub` claim becomes the ACF username. Verification failure
  yields an `unverified:<raw>` sentinel that ACF can deliberately deny.
  Plain (non-`cap:`) usernames pass through unchanged for legacy compat.
  Earlier code stored the raw payload as the username regardless of
  prefix — closing this loophole was the original intent of cap-tokens
  but the wiring was missing.

### ca-rs (signed beacon mixed mode)

- `EPICS_CA_BEACON_REQUIRE_SIGNED=NO` opts the verifier into a soft
  mode where unsigned beacons are accepted (with a counter increment)
  alongside signed ones. Lets operators run mixed deployments while
  servers roll out signing instead of forcing a flag day. Default
  remains strict.

### pva-rs (server identity + beacons)

- `ClientCredentials` parsed from CONNECTION_VALIDATION reply (method,
  account, host) and logged at handshake. Mirrors pvxs serverconn.cpp
  `server::ClientCredentials` at the wire-parse level. Available for
  future per-op authorisation hooks; today's use is `tracing` audit.
- Beacon `change_count` (u16) now increments whenever the source's
  `list_pvs()` set churns between ticks (compared via stable hash of
  the sorted name list). Sequence (u8) was already incrementing;
  together they let clients re-issue searches on PV-set churn even
  when the beacon stream is otherwise in lock-step (pvxs
  `server.cpp::doBeacons`).

### bridge-rs (live ACF reload)

- `BridgeProvider` now stores access policy in
  `Arc<parking_lot::RwLock<Arc<dyn AccessControl>>>` and vends an
  `Arc<LiveAccessProxy>` to each `AccessContext`. `set_access_control`
  swaps the inner Arc and is picked up by every existing channel on
  its next can_read / can_write call — matches C++ QSRV "ACF reload
  takes effect without recreating channels". The earlier direct-clone
  pattern pinned each channel to the policy at creation time.
- `BridgeProvider::live_access()` is a public helper for downstream
  code that constructs its own AccessContexts.

### bridge-rs (rename + lifecycle test)

- `qsrv::spvirit_adapter` → `qsrv::pva_adapter` (the file's own header
  comment already noted "no spvirit_* types appear in this module" —
  the name was the last remaining `spvirit_*` artifact in the
  workspace).
- `qsrv::monitor::tests::monitor_stop_releases_subscription` —
  start → poll → stop → idempotent stop → re-subscribe round-trip
  against a fresh BridgeMonitor on the same record. Locks in Drop
  semantics so a future refactor can't silently leak DbSubscription
  senders.

### Tests

- `qsrv::provider::tests::live_access_proxy_observes_policy_swap` —
  AccessContext bound to `live_access()` observes
  `set_access_control` mid-flight (regression for the cached-Arc
  pattern this release replaces).
- `server_native::udp::tests::beacon_payload_carries_sequence_and_change_count`
  — beacon byte layout regression: sequence at offset 13, change_count
  little-endian at offsets 14-15.
- `client::tls_sni_config_tests::tls_server_name_round_trip` —
  `CaClientConfig::tls_server_name` default + assignment.

### Build / publish hygiene

- `epics-base-rs` dropped the `experimental-rust-tls` feature
  passthrough into a dev-dep. `cargo publish` strips dev-deps before
  parsing features, so the passthrough broke `cargo workspaces
  publish`. Nothing outside the crate referenced it.

## v0.10.1 — 2026-04-28 — pvxs / pvAccessCPP wire-format interop

`epics-pva-rs` server and client are now byte-exact compatible with
the upstream EPICS C++ implementations (`pvxs` 1.x and `pvAccessCPP`
shipping with EPICS Base 7.x). The push came from a real-world
deployment where Base's `pvmonitor` either disconnected immediately
or printed garbled values against our server. A walk through pvxs
`servermon.cpp` / `serverget.cpp` / `serverchan.cpp` /
`clientget.cpp` exposed five separate wire-format mismatches. All
are fixed; e2e and unit tests cover each one.

### Wire-format fixes (server)

- **MONITOR data field order** — the payload is now `changed bitset →
  partial value → overrun bitset`, matching pvxs `servermon.cpp:173-
  175`. The previous order (`changed → overrun → value`) shifted the
  client's value-decode cursor by one byte whenever overrun was
  empty, corrupting timestamps and double values for every Base
  client.
- **MONITOR FINISH** — when the source's broadcast channel is
  dropped the subscriber task now emits `subcmd 0x10 + Status::OK`
  before exiting (pvxs `servermon.cpp:148`). Clients receive a
  graceful end-of-stream instead of waiting for a TCP timeout.
- **INIT type-descriptor encoding** — RPC INIT no longer emits the
  type descriptor (pvxs `serverget.cpp:97` —
  `if (cmd != CMD_RPC) to_wire(R, type)`). For
  GET/PUT/MONITOR it defaults to inline; the
  `0xFD` / `0xFE` cache markers are now opt-in via
  `PvaServerConfig::emit_type_cache` because pvAccessCPP doesn't
  parse them and reads past the payload boundary, breaking the next
  frame.
- **PUT_GET (`subcmd & 0x40`)** — the response now carries
  `bitset + partial value` after the status (pvxs
  `serverget.cpp:103-104`). Previously only `Status::OK` was sent and
  the client got no readback.
- **CreateChannel access_rights** — drop the unnecessary `u16`
  trailing the status. pvxs `serverchan.cpp:349-351` emits
  `cid + sid + status` only.
- **RPC DATA request** — server now decodes `type(arg) +
  full_value(arg)` instead of treating the channel introspection
  from INIT as the argument shape (pvxs `serverget.cpp:444-446`,
  `from_wire_type_value`).
- **MESSAGE / CancelRequest** — now dispatched. MESSAGE (cmd 18) is
  surfaced through `tracing` at the matching severity. CancelRequest
  (cmd 21) aborts the in-flight monitor task and resets
  `monitor_started` so a re-START respawns cleanly. Both previously
  fell through to a no-op catchall.
- **`request_to_mask`** — an empty pvRequest with no `field`
  substructure now selects every field (pvxs convention) instead of
  "root only". This was silently dropping every leaf for the
  canonical no-filter sentinel `[0xFD,0x02,0x00,0x80,0x00,0x00]` the
  Rust client sends by default.

### Wire-format fixes (client)

- **RPC INIT response** — the type descriptor is no longer expected
  (mirrors the server fix above).
- **RPC DATA response** — decoded as `status + type + full_value`
  (pvxs `clientget.cpp:415-421`). The previous bitset-driven path
  could not parse RPC replies at all.
- **RPC DATA request** — sends `type(arg) + full_value(arg)`. v1
  (`ops.rs`) and v2 (`ops_v2.rs`) paths both updated.
- **Monitor data overrun bitset** — the trailing `BitSet` is now
  consumed.
- **`OpResponse::Status` from `subcmd & 0x10`** — the FINISH frame
  is routed to the status path so `pvmonitor` returns `Ok(())`
  instead of hanging.
- **`OpDataResponse.response_desc: Option<FieldDesc>`** — new field
  carrying the server-side response type for RPC, so callers can
  reconstruct the result without relying on the now-empty INIT
  introspection.

### pvData decode tightening

- **Structure-array presence byte** — strict `0x00` (null) / `0x01`
  (present) per pvxs `dataencode.cpp:359-361`. The previous code
  also accepted `0xFF` and silently rewound the cursor on unknown
  markers; both branches were defensive guesses with no pvxs
  counterpart and could mask real protocol errors.
- **Union / UnionArray selector** — the manual peek-and-pushback was
  replaced by a direct `decode_size` match. `decode_size` already
  returns `None` for the 0xFF null marker, so the rewind dance was
  redundant and made the future "selector ≥ 254" extended-Size case
  awkward to handle.

### Server lifecycle / resource management

- **Spawned MONITOR subscribers are now cancelled deterministically**
  on DestroyRequest, DestroyChannel, CancelRequest, and connection
  end. The abort handle is wrapped in `Arc<AbortOnDrop>` and stashed
  on `OpState`; dropping the OpState (via HashMap removal or
  HashMap drop on connection teardown) fires the abort
  automatically. Previously, orphaned monitor tasks ran until their
  next write tripped on a closed socket — keeping the source's
  broadcast subscription alive in the meantime.
- **Per-connection write queue** — replaced
  `Arc<Mutex<SrvWrite>>` with a bounded `mpsc::channel` plus a
  single dedicated writer task. Producers (main read loop,
  heartbeat, monitor subscribers) `tx.send(buf).await` instead of
  serialising on the writer Mutex across `write_all().await`.
  A slow client now backpressures monitor delivery rather than
  blocking the heartbeat or other channels' writes.
  Configurable via `PvaServerConfig::write_queue_depth` (default
  1024). Writer-task I/O failures are logged at `debug!` with
  peer info before the connection tears down.

### pvRequest field filtering

- The pvRequest sent at INIT time is now translated through
  `request_to_mask` and stored on the OpState. GET and MONITOR
  emission consult the mask via `encode_pv_field_with_bitset`, so
  the server only ships the fields the client asked for. Previously
  the request was decoded and discarded; the wire always carried
  every field.

### Tests

- `parity/test_pvrequest_filter.rs` — e2e: empty pvRequest returns
  every field; `pvget_fields(["value"])` omits alarm/timeStamp on the
  wire.
- `parity/test_monitor_finish.rs` — e2e: dropping the source's
  broadcast sender mid-stream causes the client `pvmonitor` to
  return `Ok(())` via the FINISH frame.
- `server_native::tcp::tests` — synthetic-frame unit coverage for
  `handle_message` (every severity, truncated payload guard) and
  `handle_cancel_request` (abort guard fires, `monitor_started`
  resets).
- `server_native::tcp::tests::monitor_payload_orders_overrun_after_value`
  — round-trip regression for the corrected MONITOR layout.

### Configuration additions

- `PvaServerConfig::emit_type_cache: bool` (default `false`) — opt
  in to `0xFD`/`0xFE` type-cache markers in INIT and RPC responses.
- `PvaServerConfig::write_queue_depth: usize` (default `1024`) —
  bounded write queue capacity per connection.

## v0.9.4 — 2026-04-16

### Async / reliable plugin data path

- **`asyn-rs`, `ad-core-rs`** — plugin pipeline on a fully async data
  path with bounded backpressure for parameter updates and array
  propagation.
- **`ad-core-rs`** — driver-facing async runtime facade (`rt::spawn`,
  `rt::timeout`, `rt::CommandReceiver`, …) so drivers no longer depend
  on `tokio` directly. All example acquisition tasks migrated.

### Scan scheduler

- Dedupe entries on registration — a record can no longer be scanned
  twice after rate changes.
- Preserve PINI → init-hook ordering across the dual schedulers.

### mqtt-rs

- Connected PV no longer latches at 0 after a recoverable `rumqttc`
  state error. Connected=1 is now also restored on any inbound
  `Publish` or `PingResp`, not just `ConnAck`.
- `mqtt-ioc` installs `tracing_subscriber` (EnvFilter, default `info`,
  `RUST_LOG`-controlled) so MQTT connection errors and reconnects
  reach stdout.

## v0.9.3 — 2026-04-15 — First production-ready pvAccess support

`epics-rs` now ships a full pvAccess (PVA) stack — client, server,
and QSRV-equivalent bridge — powered by
[spvirit](https://github.com/ISISNeutronMuon/spvirit). PVA was
introduced experimentally in v0.9.2; v0.9.3 is the release where it
leaves experimental status and becomes a first-class peer to Channel
Access across the entire workspace.

### What spvirit provides

[spvirit](https://github.com/ISISNeutronMuon/spvirit) is a pure-Rust
implementation of the pvAccess wire protocol maintained by the ISIS
Neutron & Muon Source. `epics-pva-rs` wraps `spvirit-server` /
`spvirit-client` / `spvirit-codec` / `spvirit-types` (v0.1.9 from
crates.io) and exposes:

- **Client** — `search`, `get`, `put`, `monitor`, `info` over UDP
  discovery (port 5076) + TCP virtual circuits (port 5075)
- **Server** — `PvaServer` that hosts a `PvDatabase` and answers the
  full pvAccess command set
- **NormativeTypes** — NTScalar, NTEnum, NTScalarArray, NTNDArray,
  NTTable
- **BitSet-delta monitors**, segmentation, `SET_BYTE_ORDER`
  handshake, and connection validation

### epics-bridge-rs — QSRV-equivalent

Pure-Rust analogue of the C++ QSRV (`modules/pva2pva/pdbApp/`):
translates `epics-base-rs` record state into pvAccess `PvStructure`
values and vice versa.

- **Single-record channels** — NTScalar, NTEnum (with choices),
  NTScalarArray with full `alarm / timeStamp / display / control /
  valueAlarm` metadata
- **Group PV channels** — composite structures defined via
  `info(Q:group, …)` JSON tags on records (C++ QSRV JSON format
  compatible)
- **Monitor bridge** — initial Snapshot on connect, full Snapshot on
  every update, fan-in group monitor with trigger rules
- **pvRequest** — field selection, `record._options.process` / `block`
- **Pluggable access control** — ChannelProvider / Channel /
  PvaMonitor traits, record metadata cache

### Dual-protocol across every example

All seven remaining example IOCs now serve CA **and** PVA
simultaneously from the same `PvDatabase` via
`epics_bridge_rs::qsrv::run_ca_pva_qsrv_ioc`:

| Example           | Protocols                   |
|-------------------|-----------------------------|
| `mini-beamline`   | CA + PVA                    |
| `xrt-beamline`    | CA + PVA                    |
| `qsrv-ioc`        | CA + PVA                    |
| `sim-detector`    | CA + PVA                    |
| `ophyd-test-ioc`  | CA + PVA *(new in 0.9.3)*   |
| `scope-ioc`       | CA + PVA *(new in 0.9.3)*   |
| `mqtt-ioc`        | CA + PVA *(new in 0.9.3)*   |

The programmatic `random-signals` demo was removed in favour of a
uniform st.cmd-driven example set.

### PVA CLI tools

Shipped alongside the CA tools (`caget-rs`, `caput-rs`,
`camonitor-rs`, `cainfo-rs`, `ca-repeater-rs`):

- `pvget-rs` — read
- `pvput-rs` — write
- `pvmonitor-rs` — subscribe
- `pvinfo-rs` — type / introspection info

### Documentation

- "Experimental" status removed from `epics-pva-rs`,
  `epics-bridge-rs`, and the pvAccess CLI tool section in the
  top-level and per-crate READMEs.
- `epics-pva-rs` README refreshed — stale "server-side is planned"
  notes replaced with a working `PvaServer` +
  `run_ca_pva_qsrv_ioc` example.

### Acknowledgements

Huge thanks to the [spvirit](https://github.com/ISISNeutronMuon/spvirit)
maintainers at ISIS Neutron & Muon Source for the pvAccess wire-protocol
implementation that makes this release possible.

## v0.9.2 — 2026-04-16

### pvAccess / QSRV

- **pvAccess protocol support** — full client & server via [spvirit](https://crates.io/crates/spvirit-server) integration
- **QSRV bridge** — map EPICS records to PVA NormativeTypes (NTScalar, NTEnum, NTNDArray) via `info(Q:group)` JSON configuration
- **NDPluginPva** — serve AreaDetector NDArray as NTNDArray over pvAccess, compatible with C++ `pvget -m`
- **Dual-protocol CA+PVA runner** — `run_ca_pva_qsrv_ioc()` for all example IOCs
- **PVA CLI tools** — `pvget-rs`, `pvmonitor-rs`, `pvput-rs`, `pvinfo-rs` (renamed from `pvaget-rs` etc.)
- **spvirit 0.1.9** from crates.io (removed `[patch.crates-io]` path overrides)

### xrt-beamline example

- **Real-time ray tracing simulation** — Undulator → DCM Si(111) → HFM → VFM → Sample at 8 keV
- 25 motors driving [xrt-rs](https://github.com/physwkim/xrt-rs) ray tracing with AreaDetector output
- Accumulation over `AcquireTime` for improved statistics
- PyDM viewer with contrast control, xrtGlow 3D viewer with pyepics PV monitoring
- Coddington-calculated mirror radii (HFM R=3.27 km, VFM R=1.82 km)

### xrt-rs fixes (companion repo)

- **position_roll**: implement as roll addition matching xrt Python behavior
- **bracketing**: increase t_min clamp from -1e-6 to -100 mm for large pitch angles (DCM at 14°)
- **reflect()**: use `state==1` filter to prevent Over ray reprocessing

### Other

- Upgrade spvirit dependencies 0.1.8 → 0.1.9
- Fix clippy warnings across workspace

## v0.9.1 — 2026-04-13

### motor-rs

- **Fix RBV monitor updates during motion**: `process()` was returning
  `AsyncPendingNotify` on every poll cycle with only DMOV/VAL/DVAL/RVAL
  fields — RBV and DRBV were missing. Now uses `AsyncPendingNotify` only
  for the initial DMOV 1→0 transition; subsequent polls return `Complete`
  which posts monitors for all changed fields including RBV.
- **Fix missing DMOV monitor on back-to-back motions**: When a new put
  arrives while the previous motion's done status is consumed in the same
  process cycle, `dmov_notified` was not reset. Fixed by resetting the
  flag in `plan_motion()`.
- **Fix same-direction NTM retarget**: `ExtendMove` accepted the new
  DVAL but never re-dispatched a `MoveAbsolute` to the driver. On
  completion, `evaluate_position_error()` only retried under retry
  conditions (RTRY>0, RDBD>0). Now sets `verify_retarget_on_completion`
  so the completion path replans if DVAL ≠ DRBV regardless of retry
  settings.

### epics-ca-rs

- **CA repeater**: Rewrite to use per-client connected UDP sockets
  matching C EPICS architecture. Fixes compatibility with C CA clients
  (camonitor, caget) that could not register with the Rust repeater.
- **Pre-connection subscription**: `subscribe()` now registers
  subscriptions even when disconnected. On connect, the coordinator
  fills in native type and element count and issues `CA_PROTO_EVENT_ADD`.
  Eliminates the need for application-level resubscribe loops.
- **Add `get_with_timeout()`** for explicit timeout control on reads.
- **Monitor flow control**: Client-side backlog tracking replaces TCP
  read count heuristic. Server-side `FlowControlGate` with
  `coalesce_while_paused()` matching C EPICS `dbEvent.c` behavior.
- **Add `ioc` feature** to umbrella crate for IOC builds.
- **Fix proc macro path resolution**: `epics_main`/`epics_test` now
  resolve `epics_base_rs` path for umbrella crate users via
  `proc-macro-crate`.

### CA tools (C parity)

- **camonitor-rs**: Use server timestamp, print disconnect to stdout
  as `*** disconnected`, add `-w` initial connection timeout. Subscribe
  once and rely on library auto-restore (no resubscribe loop).
- **caput-rs**: Re-read value from server for `New` line. Apply `-w`
  timeout to all reads. Fix `-c` description.
- **caget-rs**: Parallel PV connect+read via `tokio::spawn`. Add `-w`
  timeout. Distinguish "Not connected" from "timeout" errors.
- **cainfo-rs**: Add `-w` timeout, use explicit channel connect.
- All tools: Rename help text from `rcaXXX` to `caXXX`.

## v0.9.0

### motor-rs — Complete C parity (~95 fixes across 12 review rounds)

#### State machine
- Fix MSTA bit positions for wire compatibility with C clients
- Fix all 4 retry modes (Default/Arithmetic/Geometric/InPosition)
- Fix SPMG Pause/Stop/Go transitions to match C postProcess pipeline
- Add MIP_EXTERNAL detection for externally-initiated motion
- Add clear_buttons on limit switch hit or PROBLEM
- Add stop-first pattern for home-while-moving and jog-while-moving
- Add DLY → DELAY_ACK → fresh poll → retry evaluation flow
- Add limit switch direction guard before retries (user_cdir)
- Implement two-phase jog backlash (BL1 slew + BL2 backlash velocity)
- Add sub-step deadband check with DMOV pulse for ophyd compatibility

#### Coordinate system
- Fix CDIR to account for MRES sign
- Fix DIR handler FOFF branching (Variable preserves VAL)
- Fix SET+FOFF=Frozen cascade for VAL/DVAL/RVAL
- Fix FOFF=Frozen in non-SET mode (no effect, matches C)
- Fix RDIF type (i32) and formula (NINT(diff/mres))
- Fix LVIO escape logic using ldvl, pretarget only for non-preferred direction
- Fix soft limit disable only when dhlm==dllm==0
- Add RHLM/RLLM fields for MRES cascade invariance

#### New features
- Add MoveRelative command and use_rel logic (ueip/urip)
- Add FRAC progressive approach scaling
- Add dual poll rate (moving/idle intervals, forced fast polls)
- Add auto power on/off with configurable delays
- Add deferred moves and profile moves framework
- Add RDBL/URIP readback link support
- Add velocity cross-calculation and range validation

#### Driver interface
- Expand MotorStatus with direction, slip_stall, comms_error, homed, gain_support, has_encoder, velocity
- Add move_velocity, move_relative, set_deferred_moves trait methods
- Add profile move trait methods (initialize, define, build, execute, abort, readback)
- Fix SetPosition to send dial coordinates (not raw steps)
- Fix MOVN ls_active to use raw limit switches before user mapping

### asyn-rs
- Fix race condition in PortManager register/unregister
- Fix COMM_ALARM constant, HTTP connect-per-transaction
- Fix write retry timeout, HTTP write reconnect, EOS storage
- Fix param defined tracking, IP port auto-disconnect
- Fix trace masks, serial flush, baud rates, break/ixany
- Fix asyn_record connect_device clearing drv_user_create error
- Add PortHandle convenience methods for new operations
- Add `set_params_and_notify` for atomic background thread parameter updates
- Add ParamSetValue::Float64Array for waveform parameter updates
- Add AsynMotor::move_relative, set_deferred_moves, profile move methods
- Move set_rs485_option out of PortDriver trait impl
- Document `set_params_and_notify` vs `write_int32_no_wait` for driver authors

### epics-base-rs
- Fix ai/ao conversion pipeline (ASLO/AOFF/ESLO/EOFF)
- Fix bi/bo records and COS alarm
- Fix calc division by zero to return NaN
- Fix mbbi/mbbo state handling and field access
- Fix sel record High/Low/Median algorithms
- Fix calcout missing OUT link write (pval timing + cached should_output)
- Fix WriteDbLink to use resolve_field for common fields (OUT/DOL)
- Fix monitor deadband for binary records (bi/bo/busy/mbbi/mbbo always post)
- Document DeviceReadOutcome ok() vs computed() convention

### ad-core-rs
- Fix ADDriverBase MaxSizeX/Y init from constructor args
- Fix NDArrayPool threshold and free-list logic
- Fix plugin runtime interrupt notifications
- Add ParamUpdate::Float64Array for waveform param updates in plugins

### ad-plugins-rs
- Fix ROIStat time series waveform readback (was accumulating but never writing to params)
- Fix ROI, Stats, Process, HDF5, TIFF, JPEG, NetCDF, Nexus plugins
- Add attr_plot param indices and buffer output infrastructure

### examples
- Migrate all acquisition tasks to set_params_and_notify
- Fix beam_current and time_of_day DeviceReadOutcome to skip ai conversion
- Fix moving_dot acquire_busy and status in writeInt32

## v0.8.3

### asyn-rs

- Remove unbounded sync channel from `InterruptManager`, replacing it with a simpler notification mechanism to eliminate memory leaks when interrupt callbacks accumulate faster than consumed.

### motor-rs

- Fix tight poll loop consuming excessive CPU when motor is in motion.
- Defer `StartPolling` to `after_init` hook to prevent premature polling during st.cmd and autosave restore.
- Throttle `StartPolling` and send only on idle-to-active transition, removing redundant poll requests.
- Clear `last_write` in init to prevent restore-triggered moves.
- Sync driver position from pass0-restored VAL during initialization.

### epics-base-rs

- Add `after_init` hooks that run after PINI processing, matching C EPICS `initHookAfterIocRun` timing.

### epics-ca-rs

#### Client

- **Fix**: Slow reconnection after IOC restart (~50s → ~5s). Beacon monitor was skipping `available=INADDR_ANY` beacons (all modern IOCs), reading the wrong header field for server port, and doing per-server rescan instead of global rescan.
- **Fix**: ECHO ping-pong loop causing 50%+ CPU usage. Client was echoing back the server's echo responses, creating a tight infinite loop after the first 30-second idle timeout.
- **Fix**: Search response `INADDR_ANY` check (`0xFFFFFFFF` → `0`) for C server interoperability.
- **Fix**: `handle_disconnect` operator precedence bug causing channels on unrelated servers to be incorrectly disconnected.
- **Fix**: Pending read/write waiters now receive `CaError::Disconnected` on server disconnect instead of hanging forever.
- **Fix**: `DropChannel` now properly cleans up all channel states (Connecting, Disconnected, Unresponsive).
- Beacon-TCP watchdog integration: immediate echo probe on beacon anomaly detects dead connections in ~5s instead of ~35s.
- Send buffer backpressure: close stalled connections at 4096 pending frames.
- Search datagram sequence validation to reject stale responses from previous rounds.
- TCP read buffer capped at 1MB to protect against malformed servers.
- Defensive bounds checks and malformed message logging.
- `align8` overflow protection with `saturating_add`.

#### Server

- **Fix**: Beacon header field swap (`data_type`/`count` were swapped), breaking C client interop.
- **Fix**: Search response `INADDR_ANY` sentinel (`0xFFFFFFFF` → `0`), matching C protocol.
- **Fix**: `WRITE_NOTIFY` response `count` field was hardcoded to 1 instead of echoing the request count.
- **Fix**: `CLEAR_CHANNEL` response was missing `data_type` and `count` fields.

#### Repeater

- **Fix**: Accept zero-length UDP registration for C client backward compatibility (pre-3.12 protocol).
- **Fix**: Fill in beacon `available` field with source IP on relay, matching C repeater behavior.

### optics-rs

- Add HSC and QXBPM async driver support with deferred poll start.

## v0.8.2

### epics-bridge-rs (new crate)

New umbrella crate for EPICS protocol bridges. Hosts feature-gated sub-modules:

- **`qsrv`** (default) — Record ↔ pvAccess channels (C++ EPICS QSRV equivalent). Single PVs (NTScalar/NTEnum/NTScalarArray) and multi-record group PVs with full metadata, pvRequest filtering, process/block put options, AccessControl enforcement on get/put/monitor, nested field paths, info(Q:group, ...) parsing, and trigger validation.
- **`ca-gateway`** (default) — CA fan-out gateway (C++ ca-gateway equivalent). Includes `.pvlist` parser with regex backreferences, ACF integration, lazy on-demand resolution via search hook, per-host connection tracking, statistics PVs, beacon throttle, putlog, runtime command interface, and an auto-restart supervisor.
- **`pvalink`**, **`pva-gateway`** — placeholders for future implementations.

The `ca-gateway-rs` daemon binary builds via `cargo build --release -p epics-bridge-rs --bin ca-gateway-rs` and lands in `target/release/ca-gateway-rs`.

The umbrella `epics-rs` crate gains a `bridge` feature that re-exports `epics-bridge-rs` as `epics_rs::bridge`.

### epics-base-rs

#### **Behavior change**: `PvDatabase::has_name()` / `find_entry()` now invoke an optional async search resolver on miss

`PvDatabase` gained `set_search_resolver(SearchResolver)` / `clear_search_resolver()` plus a new `SearchResolver` type alias. When set, both `has_name()` and `find_entry()` invoke the resolver on a database miss; the resolver may populate the database (e.g. by subscribing to an upstream IOC) and return `true` to make the lookup succeed on the immediate re-check.

**Compatibility**: with no resolver installed (the default), behavior is unchanged. However, callers that previously assumed `has_name()`/`find_entry()` were *cheap, side-effect-free* lookups should be aware these methods can now `.await` arbitrary work when a resolver is registered. The current in-tree usage (CA UDP search responder, TCP create-channel handler) is consistent with this design.

This hook is what enables `epics-bridge-rs::ca_gateway` to lazily subscribe upstream PVs on first downstream search instead of requiring a `--preload` file.

#### `Snapshot` / `DisplayInfo` — additive fields

- `DisplayInfo` gained `form: i16` (display format hint, from `Q:form` info tag) and `description: String` (DESC). Existing initializers need `..Default::default()` to remain forward-compatible — internal call sites have been updated.
- `Snapshot` gained `user_tag: i32` (from `Q:time:tag` nsec LSB splitting). Defaults to 0.

These fields propagate into PVA NTScalar `display.form` / `display.description` and `timeStamp.userTag` via `epics-bridge-rs::qsrv::pvif`.

### epics-ca-rs

#### **Breaking**: `tcp::run_tcp_listener()` signature changed

Added a 6th parameter:

```rust
pub async fn run_tcp_listener(
    db: Arc<PvDatabase>,
    port: u16,
    acf: Arc<Option<AccessSecurityConfig>>,
    tcp_port_tx: tokio::sync::oneshot::Sender<u16>,
    beacon_reset: Arc<tokio::sync::Notify>,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>, // ← new
) -> CaResult<()>;
```

External callers of `run_tcp_listener()` must pass `None` (opt out of connection lifecycle events) or a `broadcast::Sender` to subscribe.

In-workspace consumers (`server::ca_server::CaServer::run` and `crates/epics-base-rs/tests/client_server.rs`) have been updated.

#### Additive: `CaServer::connection_events()` and `ServerConnectionEvent`

`CaServer` now exposes `connection_events()` which returns a `broadcast::Receiver<ServerConnectionEvent>` (`Connected(SocketAddr)` / `Disconnected(SocketAddr)`). Used by `epics-bridge-rs::ca_gateway` for per-host downstream client tracking. Servers that don't subscribe see no behavior change.

## v0.8.1

### Fix: Plugin param update re-entrancy (CPU 100% on idle)

Plugin `on_param_change` handlers that return `ParamUpdate` values (readback pushes)
previously used `write_int32_no_wait` which sends `Int32Write` to the port actor.
The port actor then calls `io_write_int32` → `on_param_change` again, causing
**infinite re-entrancy loops** (e.g., Overlay Position↔Center bidirectional update).

This is now fixed by introducing `ParamSetValue` and `set_params_and_notify()`,
which mirrors C ADCore's `setIntegerParam()` + `callParamCallbacks()` pattern:
values are stored directly in the param store without going through the driver's
write path, so `on_param_change` is never re-triggered.

- **asyn-rs**: Add `ParamSetValue` enum, extend `CallParamCallbacks` with inline param updates, add `PortHandle::set_params_and_notify()`
- **ad-core-rs**: `publish_result` now uses `set_params_and_notify` instead of `write_int32_no_wait` for plugin readback values
- **ad-plugins-rs**: Restore Overlay Position↔Center bidirectional readback (safe with new path)
- **commonPlugins.cmd**: Add missing `NDTimeSeriesConfigure` commands for Stats/ROIStat/Attr TS ports

## v0.8.0

### HDF5 Plugin — Complete Rewrite
- **Pure Rust HDF5**: Switch from fallback binary format to real HDF5 via `rust-hdf5` (crates.io `0.2`). No C dependencies.
- **Compression**: zlib, SZIP, LZ4, Blosc (with sub-codecs: BloscLZ, LZ4, LZ4HC, Snappy, Zlib, Zstd). All via `rust-hdf5` filter pipeline.
- **SWMR streaming**: Single Writer Multiple Reader support — `SwmrFileWriter` with `append_frame`, periodic flush, ordered fsyncs.
- **Store performance**: Write timing measurement with Run time / I/O speed readback.
- **Store attributes**: Controllable via param (on/off).
- **File number fix**: Last filename now shows the actual written file, not the next incremented number.

### NeXus File Plugin (New)
- **NDFileNexus**: HDF5-based NeXus format writer with `/entry/instrument/detector/data` group hierarchy via `rust-hdf5` group API.

### Plugin on_param_change — All Plugins Complete
- **Process**: Full `on_param_change` for all 34 params. Filter type presets (RecursiveAve, Average, Sum, Difference, RecursiveAveDiff, CopyToFilter). Auto offset/scale calc. Separate low/high clip threshold and value. Scale flat field param.
- **Transform**: `on_param_change` for TRANSFORM_TYPE.
- **ColorConvert**: `on_param_change` for COLOR_MODE_OUT and FALSE_COLOR.
- **Overlay**: 8 runtime-configurable overlay slots via addr, with Position↔Center bidirectional readback.
- **FFT**: `on_param_change` for direction, suppress DC, num_average, reset_average. Num averaged readback.
- **CircularBuff**: `on_param_change` for Start/Stop, trigger A/B attributes, calc expression, pre/post count, preset triggers, soft trigger, flush on trigger. Status/triggered/trigger count readback.
- **Codec**: `on_param_change` for mode, compressor (LZ4/JPEG/Blosc), JPEG quality, Blosc sub-compressor/level/shuffle. Compression factor and status readback. Blosc compress/decompress via `rust-hdf5` filter pipeline.
- **Stats**: `on_param_change` for compute_statistics toggle.
- **BadPixel**: `on_param_change` for BAD_PIXEL_FILE_NAME — loads JSON bad pixel list at runtime. Moved from stub to real processor.
- **Attribute**: 8-channel multi-addr attribute extraction with TimeSeries integration. Moved from stub to real processor.

### Scatter/Gather — C ADCore Compatible
- **Scatter**: Round-robin distribution via `ProcessResult::scatter_index`. New `NDArrayOutput::publish_to(index)` for selective delivery.
- **Gather**: Multi-upstream wiring in `NDGatherConfigure` — accepts multiple port names.

### TimeSeries Refactor
- **`TsReceiverRegistry`**: Shared registry pattern. Stats/ROIStat/Attribute store TS receivers; `NDTimeSeriesConfigure` picks them up. Eliminates duplicate TS port creation code.
- **`NDTimeSeriesConfigure`**: Fully implemented (no longer a stub).

### File Plugin Infrastructure
- **Lazy open / Delete driver file / Free buffer**: Params wired in `FilePluginController` (shared by all file plugins).
- **ROIStat**: 32 ROIs (up from 8), with `NDROIStatN.template` × 32 in commonPlugins.cmd.

### Dependencies
- **rust-hdf5**: Switch from git dependency to crates.io `0.2`. Pure Rust HDF5 with all compression filters.

## v0.7.12

### CA Client Connection Stability
- **TCP keepalive**: Enable `SO_KEEPALIVE` with 15s idle time and 5s probe interval on all CA TCP connections. OS detects dead sockets within ~30s on idle circuits.
- **Client-side echo heartbeat**: Send `CA_PROTO_ECHO` after 30s of idle (matching C EPICS `CA_CONN_VERIFY_PERIOD`). If no response within 5s (`CA_ECHO_TIMEOUT`), declare connection dead and trigger automatic re-search + subscription recovery. Detects hung server processes that TCP keepalive alone cannot catch.
- **`EPICS_CA_CONN_TMO` support**: Echo interval configurable via environment variable, matching C EPICS behavior.

### Motor Record
- **Fix MOVN not resetting to 0**: `finalize_motion()` now clears MOVN when motion completes. Previously MOVN was computed before the phase transition to Idle and never updated, causing ophyd `PVPositionerPC` (which reads `.MOVN`) to report moving=true after `move(wait=True)` returned.

### areaDetector Plugins
- **NDFileMagick plugin**: New file writer using the `image` crate. Supports PNG, JPEG, BMP, GIF, TIFF (format determined by file extension), UInt8/UInt16 data, mono and RGB color modes. Parameters: `MAGICK_QUALITY`, `MAGICK_BIT_DEPTH`, `MAGICK_COMPRESS_TYPE`.
- **Idempotent plugin Configure commands**: Skip if port already exists, allowing `commonPlugins.cmd` to be loaded multiple times with different `PREFIX` for alias records.
- **Activate NDFileMagick** in `commonPlugins.cmd`.

### Asyn Device Support
- **Initial readback for input records**: Enable `with_initial_readback()` for input records (stringin, longin, etc.), matching C EPICS `devAsynXxx` `init_common()` behavior. Fixes `PluginType_RBV` and other I/O Intr input records returning template defaults ("Unknown") instead of the driver's current value.

### Wiring
- **Fix sender loss on failed rewire**: Validate new upstream exists before extracting sender from old upstream. Previously a failed rewire (e.g., invalid port name) would drop the sender, causing all subsequent rewires to fail.

## v0.7.11

### CA Client Transport Rewrite
- **Single-owner writer task**: Replace `Arc<Mutex<OwnedWriteHalf>>` with a dedicated `write_loop` task + mpsc channel. Eliminates writer lock contention between command dispatch and read_loop (ECHO responses).
- **Batch coalescing**: Writer task drains all pending frames via `try_recv` before issuing a single `write_all`, reducing TCP segment count under burst load.
- **TCP_NODELAY**: Set on all CA transport connections. Fixes ~45ms stall on `get()` immediately after `put()` caused by Nagle's algorithm + delayed ACK interaction.
- **Immediate write-error propagation**: `write_loop` sends `TcpClosed` on socket write failure, so pending `get()`/`put()` waiters fail immediately instead of hanging until timeout.

### CA Client Connection Fix
- **Channel starvation during concurrent PV creation**: `WaitConnected` and `Found` responses arriving before `RegisterChannel` are now buffered in `pending_wait_connected` / `pending_found` maps and drained on registration, preventing lost connections and infinite search loops.

## v0.7.10

### CA Client Search Engine Rewrite (libca++ level)
- **Adaptive deadline scheduler**: BTreeSet-based global scheduler replaces per-PV exponential backoff — lane-indexed retry with `period = (1 << lane) * RTT estimate`, max 5 min (configurable via `EPICS_CA_MAX_SEARCH_PERIOD`, floor 60s)
- **Per-path RTT estimation**: Jacobson/Karels algorithm (RFC 6298) per server address, 32ms floor — backoff adapts to actual network conditions instead of fixed 100ms→2s
- **Batch UDP search**: multiple SEARCH commands packed into single datagrams (≤1024 bytes), reducing packet count by ~30-50x for large PV sets
- **AIMD congestion control**: `frames_per_try` with additive increase (+1 on >50% response rate) / multiplicative decrease (reset to 1 on <10%) — prevents network flooding during mass PV search
- **Beacon anomaly detection**: dedicated `BeaconMonitor` task registers with CA repeater, tracks per-server beacon sequence/period, detects IOC restart (ID gap or period drop) and triggers selective rescan with 5s fast-rescan window
- **Connect-feedback penalty box**: servers that fail TCP create are deprioritized for 30s — prevents repeated connection attempts to unreachable servers
- **Selective rescan**: coordinator maintains server→channel reverse index, beacon anomaly rescans only affected channels (not global storm)
- **Immediate search on Schedule**: drain queued requests and send in same event loop iteration — fixes starvation where burst `create_channel` calls could delay first UDP search indefinitely

### CA Client Connection Improvements
- **Keep connect waiters on ChannelCreateFailed**: waiters stay pending so immediate re-search can still resolve before caller timeout (was: drain waiters on first failure)
- **AccessRightsChanged on channel create and reconnect**: fire event immediately after channel becomes connected
- **DBE_LOG in monitor mask**: match pyepics default (DBE_VALUE | DBE_LOG | DBE_ALARM)
- **Search recv buffer**: 256KB SO_RCVBUF for burst search response handling
- **Internal CA timeouts**: read/subscribe raised from 5s to 30s

### CA Client API
- **`CaChannel::info()`**: get channel metadata (native type, element count, host, access rights) without performing a CA read
- **`Snapshot` monitors**: `CaChannel::subscribe()` returns `Snapshot` with EPICS timestamp and alarm status

### IOC Shell
- **Output redirection**: `> file` and `>> file` support in iocsh without libc dependency

### Asyn
- **Synchronous write**: `can_block=false` ports use direct write instead of async channel, fixing write_op type coercion

## v0.7.9

### File Plugin Architecture (C ADCore NDPluginFile pattern)
- **`FilePluginController<W: NDFileWriter>`**: generic file plugin controller extracted to `ad-core-rs`, matching C ADCore's `NDPluginFile` base class — all file control logic (auto_save, capture, stream, temp_suffix rename, create_dir, param updates, error reporting) in one place
- All file plugins (TIFF, HDF5, JPEG, NetCDF) now delegate to `FilePluginController` via composition, eliminating ~300 lines of duplicated control logic
- **Auto-save**: write each incoming array as a single file when `AutoSave=Yes` (matches C `processCallbacks` autoSave)
- **Stream mode auto-stop**: close stream when `NumCaptured >= NumCapture` (NumCapture > 0), matching C `doCapture(0)` pattern
- **Capture mode**: full buffer → flush → close cycle with `NumCaptured` tracking
- **Temp suffix rename**: write to `path.tmp`, rename to `path` on close (all three modes)
- **Create dir**: `create_dir != 0` triggers `create_dir_all` (was `> 0` only, negative values like `-5` were ignored)
- **Write message cleared on success**: prevents stale error messages from persisting after successful writes
- **printf-style file template**: proper `%s%s_%3.3d.tif` expansion with sequential `%s` → filePath/fileName, `%d` with width/precision

### Waveform FTVL=CHAR Support
- asynOctetWrite device support for waveform records with `FTVL=CHAR`
- `write_only` flag: `read()` performs write (waveform is input record type in EPICS)
- Dynamic `field_list()` returns FTVL-appropriate VAL type (prevents CA write coercion errors)
- String → CharArray coercion in `put_field` for FTVL=CHAR
- NELM padding preserved on put (resize to NELM, prevents element count shrink)
- Trailing null trimming from CharArray before OctetWrite

### Plugin Infrastructure
- `register_params` implemented for all 12+ areaDetector plugins (was missing, causing silent `drv_user_create` failures)
- `on_param_change` with `Vec<ParamUpdate>` return for immediate param feedback (FILE_PATH_EXISTS, FULL_FILE_NAME, etc.)
- `ParamUpdate::Octet` variant for string param updates from data plane
- Fix NDArrayPort rewire: skip no-op rewire when `new_port == current_upstream` (eliminates startup race condition errors)

### Other
- `AdIoc::register_record_type()` for custom record type registration
- `put_notify` completion: `complete_async_record` fires `put_notify_tx.send(())` for CA WRITE_NOTIFY responses
- ophyd-test-ioc: all plugin ports reused for ADSIM prefix, motor record type registered

## v0.7.8

### Universal Asyn Device Support (C EPICS pattern)
- **`universal_asyn_factory`**: single factory handles all standard asyn DTYPs (`asynInt32`, `asynFloat64`, `asynOctet`, all array types) by parsing `@asyn(PORT,ADDR,TIMEOUT)DRVINFO` links and resolving params via `drv_user_create` → `find_param`, matching C EPICS asyn behavior exactly
- **All custom device support eliminated**: `MovingDotDeviceSupport`, `PointDetectorDeviceSupport`, `SimDeviceSupport`, `ScopeDeviceSupport`, `PluginDeviceSupport` — replaced by universal factory (~1,800 lines removed)
- **`ParamRegistry` infrastructure removed**: `ParamRegistry`, `ParamInfo`, `RegistryParamType`, all `build_param_registry` functions — `drv_user_create`/`find_param` replaces them
- **Plugin dynamic factory removed**: `PluginManager` no longer provides device support dispatch — only manages lifecycle, port registration, and NDArray wiring

### Template Migration
- All templates converted from `$(DTYP)` to standard asyn DTYPs with `@asyn(PORT,...)DRVINFO` links
- CP-linked records use 2-stage pattern (C ADCore `NDOverlayN` pattern): Soft Channel link receiver → asyn record via `OUT PP`
- `commonPlugins_settings.req` aligned with C ADCore (added StdArrays, Scatter/Gather, AttributeN, file-type-specific .req)

### Array Data (C EPICS pattern)
- Full array type support: `Int8`, `Int16`, `Int32`, `Int64`, `Float32`, `Float64` (read + write)
- `PluginPortDriver::read_*_array` overrides serve pixel data from NDArray (matching C `NDPluginStdArrays::readArray`)
- Array data pushed via direct interrupt (bypasses port actor channel), matching C `arrayInterruptCallback` pattern
- `param_value_to_epics_value` handles all array `ParamValue` variants

### Param Names (C ADCore alignment)
- All `create_param` names aligned with C ADCore `#define` strings: `ACQ_TIME`, `ACQ_PERIOD`, `NIMAGES`, `STATUS`, `ENABLE_CALLBACKS`, `ARRAY_NDIMENSIONS`, etc.
- Added missing `NDPluginDriver` params: `MAX_THREADS`, `NUM_THREADS`, `SORT_MODE`, `SORT_TIME`, `SORT_SIZE`, `SORT_FREE`, `DISORDERED_ARRAYS`, `DROPPED_OUTPUT_ARRAYS`, `PROCESS_PLUGIN`, `MIN_CALLBACK_TIME`, `MAX_BYTE_RATE`

### Other
- Per-parameter callback flush (`call_param_callback`) to avoid unintended side-flush
- `normalize_asyn_dtyp`: strips direction suffixes (`asynOctetRead` → `asynOctet`, `asynFloat64ArrayIn` → `asynFloat64Array`)
- Graceful `drv_user_create` failure: silently disables device support for records without matching driver param
- MovingDot: binning support (BinX/BinY), fix NDArray dims order
- Autosave for MovingDot cam1, `commonPlugins_settings.req` fixes
- `PvDatabase::get_pv_blocking` for sync access from std::threads
- `AdIoc::keep_alive` for driver runtime lifetime management
- `EpicsTimestamp::to_system_time` for interrupt timestamp consistency
- Fix array interrupt: handle I64/U64 types, use NDArray timestamp (not wall clock)
- Fix ADCORE path in AdIoc (`ad-core` → `ad-core-rs`)
- ophyd-test-ioc: switch from MovingDot to SimDetector (provides GainX/Y, Noise, etc.)
- ophyd-test-ioc: use AdIoc, add ADSIM: prefix for ophyd test compatibility
- All crate READMEs: fix license to EPICS Open License, add missing READMEs

## v0.7.7

_Superseded by v0.7.8 — v0.7.7 was an intermediate release._

## v0.7.6

### Runtime Facade
- **asyn-rs**: add `runtime::sync` (mpsc, oneshot, broadcast, Notify, Mutex, RwLock), `runtime::task` (spawn, sleep, interval, RuntimeHandle), and `runtime::select!` re-exports — driver authors no longer need to depend on tokio directly
- **epics-base-rs**: add matching re-exports in `runtime::sync` and `runtime::task`, plus `select!` macro re-export and hidden `__tokio` re-export for macro hygiene

### Proc Macros
- **`#[epics_main]`**: attribute macro replacing `#[tokio::main]` — validates `async fn main()`, no args, no generics, no attribute arguments; builds multi-thread runtime via `epics_base_rs::__tokio`
- **`#[epics_test]`**: attribute macro replacing `#[tokio::test]` — validates async fn with no args/generics, rejects duplicate `#[test]`; builds current-thread runtime (matching `#[tokio::test]` default)

### Examples Modernized
- All examples (`mini-beamline`, `scope-ioc`, `sim-detector`, `ophyd-test-ioc`, `random-signals`) now use the runtime facade instead of tokio directly
- `scope-ioc`: `epics-base-rs` promoted from optional to required dependency
- Zero `tokio::` references remain in example code (except `#[tokio::main]` → `#[epics_main]`)

### Docs
- Quick Start: add binary location (`target/release/`) and PATH setup
- Quick Start: fix build command to use `--release`
- Update copyright name in LICENSE

## v0.7.5

### areaDetector PV Convention
- Adopt standard areaDetector PV convention (`P=mini:dot:`, `R=cam1:`) in mini-beamline
- Add NDStdArrays `image1` plugin to `commonPlugins.cmd`
- Include `ADBase.template` for full ADBase PV set (TriggerMode, Gain, etc.)
- Add missing param registry entries for NDArrayBase PVs
- Fix param name mismatches with C ADCore templates

### CA Server
- Non-blocking WRITE_NOTIFY: spawn background task for completion instead of blocking `dispatch_message`, matching C EPICS rsrv behavior
- Remove arbitrary 30s timeout — wait indefinitely for record completion

### MovingDot Driver
- Non-blocking port writes in device support and acquisition task to prevent tokio thread starvation
- Remove `call_param_callbacks` from driver write methods to prevent re-entrant message storms
- Add slit aperture simulation (SlitLeft/Right/Top/Bottom in pixels)
- Output UInt16 image data (realistic photon counts)
- Tolerate read failures during config refresh instead of aborting acquisition

### Waveform Record
- Add SHORT/USHORT and FLOAT FTVL support (was falling through to DOUBLE)
- Fix `DbFieldType`-to-`menuFtype` mapping in `new()`
- `PluginDeviceSupport`: native `EpicsValue` types for NDArray data

### AsynDeviceSupport
- Add public accessors (`reason`, `addr`, `handle`, `write_op_pub`)

### Docs
- Quick Start: add binary location (`target/release/`) and PATH setup
- Quick Start: fix build command to use `--release`
- Update copyright name in LICENSE

## v0.7.4

### New Crate
- **optics-rs**: Port of EPICS optics synApps module — table record (6-DOF, 4 geometry modes), Kohzu/HR/ML-mono DCM controllers, 4-circle orientation matrix, XIA PF4 dual filter, auto filter drive, HSC-1 slit, quad BPM, ion chamber, Chantler X-ray absorption data (22 elements), 36 database templates, PyDM UI screens, 362 tests including 46 golden tests vs C tableRecord.c

### dbAccess: C EPICS Parity
- **Three-tier DB write API** matching C EPICS semantics:
  - `put_pv` / `put_f64` = C `dbPut` — value + special, no monitor, no process
  - `put_pv_and_post` / `put_f64_post` = C `dbPut` + `db_post_events` — value + monitor on change
  - `put_record_field_from_ca` / `put_f64_process` = C `dbPutField` — value + process + monitor
- **Event source tagging** — origin ID prevents sequencer self-feedback loops; `DbChannel::with_origin()`, `DbMultiMonitor::new_filtered()`, origin-aware `DbSubscription`
- **DbChannel API**: add `put_i16_process`, `put_i32_process`, `put_string_process`, `get_i32`
- **TPRO** trace processing output when field is set
- **Pre-write special** hook in CA put path (`special(field, false)` before write)
- **Read-only field** enforcement in `put_record_field_from_ca`
- **ACKS/ACKT** alarm acknowledge with severity comparison
- **Menu string resolution** in type conversion (String → Enum/Short)
- **dbValueSize / dbBufferSize** equivalents
- **is_soft_dtyp**: recognize "Raw Soft Channel", "Async Soft Channel", "Soft Timestamp", "Sec Past Epoch"
- **stringout**: add OMSL/DOL fields and framework DOL processing support

### SNL Programs: CA → DbChannel Migration
- All 7 optics-rs SNL programs converted from CA client to direct database access:
  kohzu_ctl, hr_ctl, ml_mono_ctl, kohzu_ctl_soft, orient, pf4, filter_drive
- Origin tagging + filtered monitors prevent write-back loops
- Kohzu DCM: non-blocking move with `tokio::select!` retarget support

### Bug Fixes
- **I/O Intr read timeout**: cache interrupt value in adapter, skip blocking read on cache miss
- **ao DOL/OIF conflict**: remove duplicate DOL handling from ao process() (framework handles it)
- **put_pv_and_post timestamp**: update `common.time` before posting monitor events
- **Redundant monitors**: suppress duplicate events when value unchanged

### Breaking Changes
- Remove `epics-seq-rs`, `snc-core-rs`, `snc-rs` (replaced by native Rust async state machines in optics-rs and std-rs)

## v0.7.3

### New Crates
- **std-rs**: Port of EPICS std module — epid (PID/MaxMin feedback), throttle (rate-limited output), timestamp (formatted time strings) records, plus device support (Soft/Async/Fast Epid, Time of Day, Sec Past Epoch) and SNL programs (femto gain control, delayDo state machine)
- **scaler-rs**: Port of EPICS scaler module — 64-channel 32-bit counter record with preset-based counting, OneShot/AutoCount modes, DLY/DLY1 delayed start, RATE periodic display update, asyn device support, and software scaler driver

### Framework: ProcessOutcome / ProcessAction
- **Breaking**: `Record::process()` now returns `CaResult<ProcessOutcome>` instead of `CaResult<RecordProcessResult>`
- `ProcessOutcome` contains `result` (Complete/AsyncPending) + `actions` (side-effect requests)
- `ProcessAction::WriteDbLink` — record requests a DB link write without direct DB access
- `ProcessAction::ReadDbLink` — record requests a DB link read (pre-process execution)
- `ProcessAction::ReprocessAfter(Duration)` — delayed self re-process (replaces C `callbackRequestDelayed` + `scanOnce`)
- `ProcessAction::DeviceCommand` — record sends named commands to device support via `handle_command()`
- Processing layer executes actions at the correct point in the cycle (ReadDbLink before process, WriteDbLink/DeviceCommand after, ReprocessAfter via tokio::spawn)

### Framework: DeviceReadOutcome
- **Breaking**: `DeviceSupport::read()` now returns `CaResult<DeviceReadOutcome>` instead of `CaResult<()>`
- `DeviceReadOutcome` carries `did_compute` flag and `actions` list
- `did_compute`: signals that device support already performed the record's compute step (e.g., PID), passed to record via `set_device_did_compute()` before `process()`
- Device support actions are merged into the record's ProcessOutcome by the framework

### Framework: Other Improvements
- `Record::pre_process_actions()` — return ReadDbLink actions executed BEFORE process() (matches C `dbGetLink` immediate semantics)
- `Record::put_field_internal()` — bypasses read-only checks for framework-internal writes
- `Record::set_device_did_compute()` — framework signals device support compute status
- `DeviceSupport::handle_command()` — handle named commands from ProcessAction::DeviceCommand
- `field_io.rs`: `put_pv()` and `put_record_field_from_ca()` now call `on_put()` + `special()` for record-owned fields (was previously only for common fields)
- ReprocessAfter timer cancellation via generation counter in RecordInstance (prevents stale timer accumulation)

### Workspace Integration
- Add `std-rs` and `scaler-rs` to workspace members and default-members
- Add `std` and `scaler` feature flags to epics-rs umbrella crate
- Bundle 70+ database templates (.db) and autosave request files (.req)

### Testing
- Add 390+ new tests across all crates:
  - std-rs: 94 tests (epid PID algorithm, throttle rate limiting, timestamp formats, SNL state machines, framework integration, e2e autosave)
  - scaler-rs: 40 tests (64-channel field access, state machine, TP↔PR1 conversion, soft driver, DLY delayed start, COUT/COUTP link firing)
  - asyn-rs: 20 integration tests (port driver parameters, octet echo, error handling, interrupt callbacks, enum, blocking API)
  - ad-core-rs: 47 tests (NDArray types/dimensions, pool allocation/reuse/memory limits, attributes, concurrent access)
  - epics-macros-rs: 27 tests (derive macro field generation, type mapping, read-only, snake_case conversion)
  - epics-ca-rs: 30 tests (protocol header encoding, server builder, get/put API, field access, multiple record types)
  - epics-pva-rs: 49 tests (scalar types, PvStructure, serialization roundtrip, protocol header, codec)
  - epics-seq-rs: 30 tests (event flags, channel store, program builder, variable traits)
  - snc-core-rs: 42 tests (lexer tokenization, parser AST, codegen output, end-to-end pipeline)
  - snc-rs: 11 tests (CLI help, compilation, error handling, debug flags)

## v0.7.2

- Fix asyn-rs epics feature compilation (get_port export, AsynRecord import)
- Migrate record factory registration from global registry to IocApplication injection
- Replace global port registry with shared PortRegistry instance
- Add feature matrix to CI (asyn-rs/epics, ad-core-rs/ioc, ad-plugins-rs/ioc)
- Add IocApplication::register_record_type() method
- Add motor_record_factory() and asyn_record_factory() returning injectable tuples

## v0.7.1

### Architecture
- Extract `IocBuilder` from `CaServerBuilder` into epics-base-rs (protocol-agnostic IOC bootstrap)
- Move `IocApplication` to epics-base-rs with pluggable protocol runner closure
- Split `database.rs` into modules: field_io, processing, links, scan_index
- Split `record.rs` into modules: alarm, scan, link, common_fields, record_trait, record_instance
- Split `types.rs` into modules: value, dbr, codec
- Split `db_loader.rs` into parser + include expander modules
- Split `asyn_record.rs` registry into separate module
- Extract motor field dispatch to `field_access.rs`
- Remove thin wrapper crates (autosave-rs, busy-rs, epics-calc-rs) — now re-exported from epics-base-rs
- Remove legacy autosave API, migrate to SaveSetConfig/AutosaveManager
- Remove unused calc feature flags
- Crate directory names now match crate names (crates/motor → crates/motor-rs, etc.)

### API
- Reduce public API surface: 7 internal modules → pub(crate) (recgbl, scan_event, exception, interpose, protocol, transport, channel)
- Motor lib.rs: fields, coordinate → pub(crate); remove pub use fields::*, flags::*
- Add `create_record_with_factories()` for dependency injection (avoids global registry)
- `IocApplication::run()` now accepts a protocol runner: `.run(run_ca_ioc).await`

### Testing
- Move large inline test blocks to tests/ directory (3,337 lines)
- Add autosave integration test with mini-beamline (save + restore on restart)

### Fixes
- Fix ad-core path references after directory rename
- Fix remaining old crate directory references in README and examples
- Clean all clippy warnings

## v0.7.0

- **Breaking**: Separate Channel Access into `epics-ca-rs` crate
- **Breaking**: Separate pvAccess into `epics-pva-rs` crate
- **Breaking**: Rename crates for consistent `-rs` suffix (ad-core-rs, ad-plugins-rs, epics-macros-rs, epics-seq-rs, snc-core-rs, snc-rs)
- Add `epics-rs` umbrella crate with feature flags (ca, pva, motor, ad, calc, full, etc.)
- Remove msi from workspace (moved to separate repo)
- Add 113 C EPICS parity tests (ai/bi/bo record, deadband, alarm, calc engine, FLNK chains, CA wire protocol, .db parsing, autosave)
- Add SAFETY comments for production unwrap sites
- Clippy lint cleanup across all crates

## v0.6.1

- Fix monitor deadband for records without MDEL field
- Reset beacon interval on TCP connect/disconnect (C EPICS parity)
- Fix caput-rs to use fire-and-forget write like C caput, add `-c` flag for callback mode
- Show Old/New values in caput-rs output
- Support multiple PV names in CA/PVA CLI tools (caget, camonitor, cainfo, pvget, etc.)
- Add per-field change detection for monitor notifications
- Add DMOV same-position transition tests
- Poll motor immediately on StartPolling for faster DMOV response
- Add motor tests ported from ophyd (sequential moves, calibration, RBV updates, homing)
- Update minimum Rust version to 1.85+ for edition 2024

## v0.6.0

- Deferred write_notify via callback for motor records
- Motor display/ctrl metadata support
- SET mode RBV updates

## v0.5.2

- Fix monitor notify, DMOV transition, timestamp, and IPv4 resolution

## v0.5.1

- Add DMOV 1->0->1 monitor transition for motor moves

## v0.5.0

- Fix motor record process chain, client error handling, and connection speed
- Add ophyd-test-ioc example

## v0.4.6

- Add client-side DBR_TIME/CTRL decode and get_with_metadata() API

## v0.4.5

- Upgrade Rust edition 2021 -> 2024

## v0.4.4

- Bug fixes

## v0.4.3

- Add generalTime framework for priority-based time providers
- Add random-signals example
- Add GitHub Actions CI workflow

## v0.4.2

- Implement C-compatible autosave iocsh commands and request file infrastructure

## v0.4.1

- Implement full YUV color mode support and refactor color convert plugin

## v0.4.0

- Initial crates.io publish
- Move to epics-rs GitHub organization

## v0.3.0

- Unify workspace version management
