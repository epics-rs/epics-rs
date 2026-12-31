# epics-tools-rs

`procserv-rs`, a port of EPICS [procServ](https://github.com/ralphlange/procServ):
it runs an IOC on a pseudo terminal, restarts it when it ends, and serves its
console over telnet or a UNIX socket.

It runs on Linux, macOS and the BSDs. On Windows the command only reports that
it is not supported.

## Use

```bash
cargo install epics-tools-rs

# console on localhost port 4051, in the background
procserv-rs -P 4051 -L /var/log/ioc.log -p /run/ioc.pid -n myioc ./softIoc -d my.db

# in the foreground, for systemd or a terminal
procserv-rs -f -P 4051 ./softIoc -d my.db

telnet localhost 4051
```

The command line is that of C procServ. The options end at the first argument
that is not one; the rest is the command to run. `--help` lists the options.

- `-P` can be given more than once and takes `<port>`, `<address>:<port>`,
  `unix:<path>`, `unix:<user>:<group>:<mode>:<path>` or `unix:@<name>`.
- Control ports are on localhost unless `--allow` is given. The read-only log
  port of `-l` is on every interface unless `--restrict` is given.
- The child is restarted at most every 15 s (`--holdoff`).

## Console keys

| Key | |
|---|---|
| `Ctrl-X` | kill the child (`-k` sets another key, `--killsig` the signal) |
| `Ctrl-T` | next restart mode: on exit, off, one shot (`--autorestartcmd`) |
| `Ctrl-R` | start the child when it is down |
| `Ctrl-Q` | end `procserv-rs` when the child is down |
| none | leave the console; `--logoutcmd=$'\x1d'` makes it `Ctrl-]` |

## Signals and environment

| | |
|---|---|
| `SIGTERM` | kill the child and end; the exit status is that of the child's last normal exit |
| `SIGHUP` | open the log file anew, for log rotation |
| `PROCSERV_PID` | the pid file, when `-p` is not given |
| `PROCSERV_DEBUG` | when set, as `-d` |
| `RUST_LOG` | filter of the messages on stderr |
| `PROCSERV_INFO` | set for the child: pid and endpoints of the server |

## Different from C procServ

- `--unixpath`, `--max-restarts` and `--restart-window` are new, and so are the
  short options `-C -F -K -N -S -T`.
- A terminal that stops reading does not stop the child. What is over 1 MiB is
  replaced by `@@@ <n> bytes of output are missing here`.

## Library

```toml
[dependencies]
epics-tools-rs = { version = "0.38", default-features = false, features = ["procserv"] }
```

`ProcServ::new(config)?.run().await?` runs a server;
[procserv_e2e.rs](tests/integration/procserv_e2e.rs) has a complete `ProcServConfig`.

[API](https://docs.rs/epics-tools-rs)
