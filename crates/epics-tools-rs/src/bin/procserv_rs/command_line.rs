//! The command line of C `procServ`, read as its `getopt_long` loop reads it
//! (`procServ.cc:229-425`).

use std::ffi::{OsStr, OsString};
use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::Duration;

use epics_base_rs::runtime::getopt::{Getopt, HasArg, OptName, Refusal};
use epics_base_rs::runtime::stdlib::{atoi, atol};
use epics_tools_rs::procserv::restart::RestartMode;

use HasArg::{No, Optional, Required};

#[derive(Clone, Copy)]
enum Id {
    Allow,
    AutorestartCmd,
    CoreSize,
    Chdir,
    Debug,
    Exec,
    Foreground,
    Help,
    Holdoff,
    Ignore,
    InfoFile,
    KillCmd,
    KillSig,
    LogPort,
    LogFile,
    LogStamp,
    Name,
    NoAutorestart,
    OneShot,
    PidFile,
    Port,
    Quiet,
    Restrict,
    TimeFmt,
    Version,
    Wait,
    LogoutCmd,
    UnixPath,
    MaxRestarts,
    RestartWindow,
}

struct Opt {
    id: Id,
    letter: Option<char>,
    name: &'static str,
    has_arg: HasArg,
}

const fn opt(id: Id, letter: Option<char>, name: &'static str, has_arg: HasArg) -> Opt {
    Opt {
        id,
        letter,
        name,
        has_arg,
    }
}

/// C's `long_options`, in its order. The letters C, F, K, N, S and T are ours:
/// C has them in the table alone and refuses them on a command line.
const C_OPTIONS: [Opt; 27] = [
    opt(Id::Allow, None, "allow", No),
    opt(Id::AutorestartCmd, Some('T'), "autorestartcmd", Required),
    opt(Id::CoreSize, Some('C'), "coresize", Required),
    opt(Id::Chdir, Some('c'), "chdir", Required),
    opt(Id::Debug, Some('d'), "debug", No),
    opt(Id::Exec, Some('e'), "exec", Required),
    opt(Id::Foreground, Some('f'), "foreground", No),
    opt(Id::Help, Some('h'), "help", No),
    opt(Id::Holdoff, None, "holdoff", Required),
    opt(Id::Ignore, Some('i'), "ignore", Required),
    opt(Id::InfoFile, Some('I'), "info-file", Required),
    opt(Id::KillCmd, Some('k'), "killcmd", Required),
    opt(Id::KillSig, Some('K'), "killsig", Required),
    opt(Id::LogPort, Some('l'), "logport", Required),
    opt(Id::LogFile, Some('L'), "logfile", Required),
    opt(Id::LogStamp, Some('S'), "logstamp", Optional),
    opt(Id::Name, Some('n'), "name", Required),
    opt(Id::NoAutorestart, Some('N'), "noautorestart", No),
    opt(Id::OneShot, Some('o'), "oneshot", No),
    opt(Id::PidFile, Some('p'), "pidfile", Required),
    opt(Id::Port, Some('P'), "port", Required),
    opt(Id::Quiet, Some('q'), "quiet", No),
    opt(Id::Restrict, None, "restrict", No),
    opt(Id::TimeFmt, Some('F'), "timefmt", Required),
    opt(Id::Version, Some('V'), "version", No),
    opt(Id::Wait, Some('w'), "wait", No),
    opt(Id::LogoutCmd, Some('x'), "logoutcmd", Required),
];

const OWN_OPTIONS: [Opt; 3] = [
    opt(Id::UnixPath, None, "unixpath", Required),
    opt(Id::MaxRestarts, None, "max-restarts", Required),
    opt(Id::RestartWindow, None, "restart-window", Required),
];

/// The option a long name stands for, or every option it may stand for.
///
/// `getopt_long`'s rule: the whole name, or an abbreviation no other name
/// begins with. An abbreviation is looked up among C's names first, so one C
/// takes means here what it means there.
fn named(name: &str) -> Result<&'static Opt, Vec<&'static Opt>> {
    let mut all = C_OPTIONS.iter().chain(&OWN_OPTIONS);
    if let Some(whole) = all.find(|o| o.name == name) {
        return Ok(whole);
    }
    let begun = |table: &'static [Opt]| -> Vec<&'static Opt> {
        table.iter().filter(|o| o.name.starts_with(name)).collect()
    };
    let mut candidates = begun(&C_OPTIONS);
    if candidates.is_empty() {
        candidates = begun(&OWN_OPTIONS);
    }
    match candidates[..] {
        [only] => Ok(only),
        _ => Err(candidates),
    }
}

fn find(name: OptName<'_>) -> Option<&'static Opt> {
    match name {
        OptName::Short(letter) => C_OPTIONS.iter().find(|o| o.letter == Some(letter)),
        OptName::Long(name) => named(name).ok(),
    }
}

/// What the options and the arguments after them ask for.
pub struct Args {
    /// The `-P` specs in their order, or the first argument that is not an
    /// option when no option names a control endpoint.
    pub control: Vec<OsString>,
    pub unix_path: Option<PathBuf>,
    pub allow: bool,
    pub log_port: Option<OsString>,
    pub restrict: bool,
    pub foreground: bool,
    pub debug: bool,
    pub quiet: bool,
    pub log_file: Option<PathBuf>,
    pub stamp_log: bool,
    pub stamp_format: Option<String>,
    pub time_format: Option<String>,
    /// Empty for none, which `PROCSERV_PID` does not override.
    pub pid_file: Option<PathBuf>,
    pub info_file: Option<PathBuf>,
    pub holdoff: Duration,
    pub wait: bool,
    pub restart_mode: RestartMode,
    pub chdir: Option<PathBuf>,
    pub name: Option<String>,
    pub exec: Option<PathBuf>,
    /// The three command keys, 0 for none.
    pub kill_key: u8,
    pub toggle_key: u8,
    pub logout_key: u8,
    pub core_size: Option<u64>,
    pub kill_signal: i32,
    pub ignore: Vec<u8>,
    /// Ours. C never gives up on a count.
    pub max_restarts: Option<u32>,
    pub restart_window: Duration,
    /// The command and its arguments; never empty.
    pub command: Vec<OsString>,
}

impl Default for Args {
    fn default() -> Self {
        Args {
            control: Vec::new(),
            unix_path: None,
            allow: false,
            log_port: None,
            restrict: false,
            foreground: false,
            debug: false,
            quiet: false,
            log_file: None,
            stamp_log: false,
            stamp_format: None,
            time_format: None,
            pid_file: None,
            info_file: None,
            holdoff: Duration::from_secs(15),
            wait: false,
            restart_mode: RestartMode::OnExit,
            chdir: None,
            name: None,
            exec: None,
            kill_key: 0x18,
            toggle_key: 0x14,
            logout_key: 0,
            core_size: None,
            kill_signal: libc::SIGKILL,
            ignore: Vec::new(),
            max_restarts: None,
            restart_window: Duration::from_secs(600),
            command: Vec::new(),
        }
    }
}

pub enum CommandLine {
    Run(Box<Args>),
    /// `-h`, `-V`: C acts on them where they stand, whatever follows.
    Help,
    Version,
    /// Refused, for the reasons in `said`.
    Refused,
}

/// Reads `argv` in C's order, and adds to `said` what C prints on stderr on the
/// way.
pub fn read(argv: &[OsString], said: &mut String) -> CommandLine {
    let program = argv.first().map(|a| a.to_string_lossy());
    let program = program.as_deref().unwrap_or("procserv-rs");
    let mut args = Args::default();
    let mut refused = false;

    let tool = Getopt {
        has_arg: |name: OptName<'_>| find(name).map(|o| o.has_arg),
        posixly_correct: true,
    };
    let mut options = tool.options(argv);
    for option in options.by_ref() {
        let taken = match option {
            Ok((name, value)) => match find(name).expect("getopt asked for it").id {
                Id::Help => return CommandLine::Help,
                Id::Version => return CommandLine::Version,
                id => args.take(id, value),
            },
            Err(refusal) => Err(Complaint::Refuse(getopt_message(refusal))),
        };
        if let Err(complaint) = taken {
            let (Complaint::Warn(text) | Complaint::Refuse(text)) = &complaint;
            let _ = writeln!(said, "{program}: {text}");
            refused |= matches!(complaint, Complaint::Refuse(_));
        }
    }

    let mut operands = options.into_operands().into_iter().map(OsStr::to_owned);
    if args.control.is_empty() && args.unix_path.is_none() {
        args.control.extend(operands.next());
    }
    args.command = operands.collect();
    if args.command.is_empty() {
        let _ = writeln!(said, "{program}: missing argument");
        refused = true;
    }
    if refused {
        CommandLine::Refused
    } else {
        CommandLine::Run(Box::new(args))
    }
}

/// What an option's value may be told off for.
enum Complaint {
    /// The option is left as it was.
    Warn(String),
    /// The command line is refused.
    Refuse(String),
}

impl Args {
    fn take(&mut self, id: Id, value: Option<&OsStr>) -> Result<(), Complaint> {
        let given = value.unwrap_or_default();
        let bytes = given.as_encoded_bytes();
        let text = || given.to_string_lossy().into_owned();
        match id {
            Id::Allow => self.allow = true,
            Id::AutorestartCmd => self.toggle_key = option_char(bytes),
            Id::CoreSize => {
                if let Ok(size) = u64::try_from(atol(&text())) {
                    self.core_size = Some(size);
                }
            }
            Id::Chdir => self.chdir = Some(given.into()),
            Id::Debug => self.debug = true,
            Id::Exec => self.exec = Some(given.into()),
            Id::Foreground => self.foreground = true,
            Id::Holdoff => {
                if let Ok(seconds) = u64::try_from(atoi(bytes)) {
                    self.holdoff = Duration::from_secs(seconds);
                }
            }
            Id::Ignore => self.ignore = ignored_chars(bytes),
            Id::InfoFile => self.info_file = Some(given.into()),
            Id::KillCmd => self.kill_key = option_char(bytes),
            Id::KillSig => {
                let signal = atoi(bytes).wrapping_abs();
                if !(0..32).contains(&signal) {
                    return Err(Complaint::Warn(format!(
                        "invalid kill signal {signal} (>31) - using default ({})",
                        self.kill_signal
                    )));
                }
                self.kill_signal = signal;
            }
            Id::LogPort => self.log_port = Some(given.into()),
            Id::LogFile => self.log_file = Some(given.into()),
            Id::LogStamp => {
                self.stamp_log = true;
                if value.is_some() {
                    self.stamp_format = Some(text());
                }
            }
            Id::Name => self.name = Some(text()),
            Id::NoAutorestart => self.restart_mode = RestartMode::Disabled,
            Id::OneShot => self.restart_mode = RestartMode::OneShot,
            Id::PidFile => self.pid_file = Some(given.into()),
            Id::Port => self.control.push(given.into()),
            Id::Quiet => self.quiet = true,
            Id::Restrict => self.restrict = true,
            Id::TimeFmt => self.time_format = Some(text()),
            Id::Wait => self.wait = true,
            Id::LogoutCmd => self.logout_key = option_char(bytes),
            Id::UnixPath => self.unix_path = Some(given.into()),
            Id::MaxRestarts => self.max_restarts = Some(own_number("max-restarts", given)?),
            Id::RestartWindow => {
                self.restart_window = Duration::from_secs(own_number("restart-window", given)?);
            }
            Id::Help | Id::Version => unreachable!("read returns for them"),
        }
        Ok(())
    }
}

fn own_number<N: std::str::FromStr>(name: &str, value: &OsStr) -> Result<N, Complaint> {
    let number = value.to_str().and_then(|v| v.parse().ok());
    number.ok_or_else(|| {
        let value = value.to_string_lossy();
        Complaint::Refuse(format!("option '--{name}': '{value}' is not a number"))
    })
}

/// `getopt_long`'s own messages, as glibc words them.
fn getopt_message(refusal: Refusal<'_>) -> String {
    let whole = |name| named(name).map_or(name, |o| o.name);
    match refusal {
        Refusal::UnknownLetter(letter) => format!("invalid option -- '{letter}'"),
        Refusal::MissingValue(OptName::Short(letter)) => {
            format!("option requires an argument -- '{letter}'")
        }
        Refusal::MissingValue(OptName::Long(name)) => {
            format!("option '--{}' requires an argument", whole(name))
        }
        Refusal::UnwantedValue(name) => {
            format!("option '--{}' doesn't allow an argument", whole(name))
        }
        Refusal::UnknownName(element) => {
            let element = element.to_string_lossy();
            let name = element.strip_prefix("--").unwrap_or(&element);
            let name = name.split_once('=').map_or(name, |(name, _)| name);
            match named(name) {
                Err(candidates) if !candidates.is_empty() => {
                    let mut text = format!("option '{element}' is ambiguous; possibilities:");
                    for candidate in candidates {
                        let _ = write!(text, " '--{}'", candidate.name);
                    }
                    text
                }
                _ => format!("unrecognized option '{element}'"),
            }
        }
    }
}

/// C's `getOptionChar` (`procServ.cc:142-152`): `^A`..`^Z` for a control
/// character, `^^` for a `^`, else the first byte; 0, for no key, when empty.
fn option_char(value: &[u8]) -> u8 {
    match value {
        [] => 0,
        [b'^', b'^', ..] => b'^',
        [b'^', letter @ b'A'..=b'Z', ..] => letter - 64,
        [first, ..] => *first,
    }
}

/// The characters `--ignore` names, in [`option_char`]'s notation
/// (`procServ.cc:322-336`).
fn ignored_chars(mut value: &[u8]) -> Vec<u8> {
    let mut chars = Vec::with_capacity(value.len());
    while !value.is_empty() {
        chars.push(option_char(value));
        let escaped = matches!(value, [b'^', b'^' | b'A'..=b'Z', ..]);
        value = &value[if escaped { 2 } else { 1 }..];
    }
    chars
}

/// C's `printUsage`.
pub fn usage(program: &str) -> String {
    format!(
        "Usage: {program} [options] -P <endpoint>... <command args ...>    (-h for help)\n       \
         {program} [options] <endpoint> <command args ...>\n"
    )
}

/// C's `printHelp`, less its usage, and the options C does not have.
pub const HELP: &str = "\
<endpoint>:          endpoint to use for control connections
    <port>           TCP <port> on local/all interfaces (see --allow/--restrict)
    <iface>:<port>   TCP <port> on specific IP <iface> (numeric)
    unix:<path>      UNIX domain socket at <path> (@... for abstract)
<command args ...>   command line to start child process
Options:
    --allow               allow control connections from anywhere
    --autorestartcmd      command to toggle auto restart flag (^ for ctrl)
    --coresize <n>        set maximum core size for child to <n>
 -c --chdir <dir>         change directory to <dir> before starting child
 -d --debug               debug mode (keeps child in foreground)
 -e --exec <str>          specify child executable (default: arg0 of <command>)
 -f --foreground          keep child in foreground (interactive)
 -h --help                print this message
    --holdoff <n>         set holdoff time [sec] between child restarts
 -i --ignore <str>        ignore all chars in <str> (^ for ctrl)
 -I --info-file <file>    write instance information to this file
 -k --killcmd <str>       command to kill (reboot) the child (^ for ctrl)
    --killsig <n>         signal to send to child when killing
 -l --logport <endpoint>  allow log connections through telnet <endpoint>
 -L --logfile <file>      write log to <file>, '-' logs to stdout
    --logstamp [<str>]    prefix log lines with timestamp [strftime format]
 -n --name <str>          set child's name (default: arg0 of <command>)
    --noautorestart       do not restart child on exit by default
 -o --oneshot             after child exits, exit the server
 -p --pidfile <str>       write PID file (for server PID)
 -P --port <endpoint>     allow control connections through telnet <endpoint>
 -q --quiet               suppress informational output (server)
    --restrict            restrict log access to connections from localhost
    --timefmt <str>       set time format (strftime) to <str>
 -V --version             print program version
 -w --wait                wait for cmd on control connection to start child
 -x --logoutcmd <str>     command to logout client connection (^ for ctrl)
Options procServ does not have:
    --unixpath <path>     same as --port unix:<path>
    --max-restarts <n>    give up after <n> restarts in the restart window
    --restart-window <n>  set the restart window [sec] (default: 600)
 -C -F -K -N -S -T        --coresize --timefmt --killsig --noautorestart
                          --logstamp --autorestartcmd
";

#[cfg(test)]
mod tests {
    use super::*;

    fn read_all(argv: &[&str]) -> (CommandLine, String) {
        let argv: Vec<OsString> = ["procServ"].iter().chain(argv).map(Into::into).collect();
        let mut said = String::new();
        let command_line = read(&argv, &mut said);
        (command_line, said)
    }

    /// The arguments of a command line taken without a word.
    fn args(argv: &[&str]) -> Args {
        match read_all(argv) {
            (CommandLine::Run(args), said) if said.is_empty() => *args,
            (_, said) => panic!("{argv:?}: {said}"),
        }
    }

    /// What a refused command line is told.
    fn refusal(argv: &[&str]) -> String {
        match read_all(argv) {
            (CommandLine::Refused, said) => said,
            _ => panic!("{argv:?} is not refused"),
        }
    }

    #[test]
    fn the_endpoint_is_the_first_argument_when_no_option_names_one() {
        for (argv, control, command) in [
            (&["4051", "ioc", "a"][..], &["4051"][..], &["ioc", "a"][..]),
            (&["-f", "4051", "ioc"], &["4051"], &["ioc"]),
            (&["-P", "4051", "ioc", "a"], &["4051"], &["ioc", "a"]),
            (&["-P", "1", "--port=2", "ioc"], &["1", "2"], &["ioc"]),
            (&["--unixpath", "/run/s", "ioc", "a"], &[], &["ioc", "a"]),
        ] {
            let args = args(argv);
            assert_eq!(args.control, control, "{argv:?}");
            assert_eq!(args.command, command, "{argv:?}");
        }
        for argv in [&[][..], &["4051"], &["-P", "4051"], &["--unixpath", "/s"]] {
            assert_eq!(refusal(argv), "procServ: missing argument\n", "{argv:?}");
        }
    }

    #[test]
    fn what_follows_the_first_argument_is_the_child_s() {
        for (argv, command) in [
            (
                &["0", "ioc", "-f", "-P", "5", "--bogus", "-k=", "-h"][..],
                &["ioc", "-f", "-P", "5", "--bogus", "-k=", "-h"][..],
            ),
            (&["0", "ioc", "--", "a"], &["ioc", "--", "a"]),
            (&["-f", "--", "0", "ioc", "--", "a"], &["ioc", "--", "a"]),
            (&["-P", "0", "--", "-ioc", "-f"], &["-ioc", "-f"]),
            (&["0", "-ioc", "-f"], &["-ioc", "-f"]),
            (&["-S", "0", "ioc", "-S"], &["ioc", "-S"]),
        ] {
            assert_eq!(args(argv).command, command, "{argv:?}");
        }
    }

    #[test]
    fn a_long_name_may_be_shortened_as_getopt_long_allows() {
        assert!(args(&["--fore", "0", "ioc"]).foreground);
        assert_eq!(args(&["--po=1", "--po", "2", "ioc"]).control, ["1", "2"]);
        // `rest` begins C's --restrict and our --restart-window.
        assert!(args(&["--rest", "0", "ioc"]).restrict);
        assert_eq!(args(&["--max=5", "0", "ioc"]).max_restarts, Some(5));
        assert_eq!(
            refusal(&["--log", "x", "0", "ioc"]),
            "procServ: option '--log' is ambiguous; possibilities: \
             '--logport' '--logfile' '--logstamp' '--logoutcmd'\n"
        );
        assert_eq!(
            refusal(&["--no=1", "0", "ioc"]),
            "procServ: option '--noautorestart' doesn't allow an argument\n"
        );
    }

    #[test]
    fn the_last_of_a_repeated_option_holds() {
        let args_of = args;
        let args = args_of(&[
            "-n",
            "a",
            "-n",
            "b",
            "-i",
            "x",
            "-i",
            "yz",
            "--holdoff=3",
            "--holdoff",
            "4",
            "-k",
            "q",
            "-k",
            "",
            "0",
            "ioc",
        ]);
        assert_eq!(args.name.as_deref(), Some("b"));
        assert_eq!(args.ignore, b"yz");
        assert_eq!(args.holdoff, Duration::from_secs(4));
        assert_eq!(args.kill_key, 0);
        for (argv, mode) in [
            (&["-o", "--noautorestart"][..], RestartMode::Disabled),
            (&["--noautorestart", "-o"], RestartMode::OneShot),
            (&[], RestartMode::OnExit),
        ] {
            let argv = [argv, &["0", "ioc"]].concat();
            assert_eq!(args_of(&argv).restart_mode, mode, "{argv:?}");
        }
        let args = args_of(&["--logstamp=X", "--logstamp", "0", "ioc"]);
        assert!(args.stamp_log);
        assert_eq!(args.stamp_format.as_deref(), Some("X"));
    }

    #[test]
    fn a_value_is_what_stands_there_attached_or_not() {
        let args = args(&[
            "-fP4051", "-S=%c", "-n=x", "-k=", "-L-", "-i", "--", "-c", "-1", "ioc", "a",
        ]);
        assert!(args.foreground);
        assert_eq!(args.control, ["4051"]);
        assert_eq!(args.stamp_format.as_deref(), Some("%c"));
        assert_eq!(args.name.as_deref(), Some("=x"));
        assert_eq!(args.kill_key, b'=');
        assert_eq!(args.log_file, Some("-".into()));
        assert_eq!(args.ignore, b"--");
        assert_eq!(args.chdir, Some("-1".into()));
        assert_eq!(args.command, ["ioc", "a"]);
        assert_eq!(
            refusal(&["-P"]),
            "procServ: option requires an argument -- 'P'\nprocServ: missing argument\n"
        );
    }

    #[test]
    fn letters_after_the_log_stamp_s_are_options_unless_an_equals_sign_follows_it() {
        for (argv, port, name, stamp) in [
            (&["-SP", "4051"][..], "4051", None, None),
            (&["-Sn", "nm", "-P", "4051"], "4051", Some("nm"), None),
            (&["-fSP4051"], "4051", None, None),
            (&["-fS=Pn", "-P", "4051"], "4051", None, Some("Pn")),
        ] {
            let args = args(&[argv, &["ioc", "-S"]].concat());
            assert_eq!(args.control, [port], "{argv:?}");
            assert_eq!(args.name.as_deref(), name, "{argv:?}");
            assert!(args.stamp_log, "{argv:?}");
            assert_eq!(args.stamp_format.as_deref(), stamp, "{argv:?}");
            assert_eq!(args.command, ["ioc", "-S"], "{argv:?}");
        }
    }

    #[test]
    fn numbers_are_read_as_atoi_reads_them() {
        for (value, seconds) in [("7", 7), (" 7s", 7), ("x", 0), ("0", 0), ("-1", 15)] {
            let args = args(&["--holdoff", value, "0", "ioc"]);
            assert_eq!(args.holdoff, Duration::from_secs(seconds), "{value}");
        }
        for (value, size) in [("1048576", Some(1_048_576)), ("0", Some(0)), ("-1", None)] {
            assert_eq!(args(&["--coresize", value, "0", "ioc"]).core_size, size);
        }
        for (value, signal) in [("2", 2), ("-2", 2), ("31", 31), ("TERM", 0)] {
            assert_eq!(args(&["--killsig", value, "0", "ioc"]).kill_signal, signal);
        }
    }

    #[test]
    fn a_kill_signal_out_of_range_leaves_the_one_before_it() {
        let (command_line, said) = read_all(&["--killsig=15", "--killsig=32", "0", "ioc"]);
        let CommandLine::Run(args) = command_line else {
            panic!("refused: {said}");
        };
        assert_eq!(args.kill_signal, 15);
        assert_eq!(
            said,
            "procServ: invalid kill signal 32 (>31) - using default (15)\n"
        );
    }

    #[test]
    fn keys_and_ignored_characters_take_the_caret_notation() {
        for (value, key) in [
            ("", 0),
            ("^X", 0x18),
            ("^^", b'^'),
            ("q", b'q'),
            ("^]", b'^'),
            ("^a", b'^'),
            ("abc", b'a'),
        ] {
            let args = args(&["-k", value, "-x", value, "-T", value, "0", "ioc"]);
            assert_eq!([args.kill_key, args.logout_key, args.toggle_key], [key; 3]);
        }
        for (value, chars) in [
            ("^X^A", &[0x18, 0x01][..]),
            ("^^", b"^"),
            ("ab", b"ab"),
            ("^]", b"^]"),
            ("^a", b"^a"),
            ("a^", b"a^"),
        ] {
            assert_eq!(args(&["-i", value, "0", "ioc"]).ignore, chars, "{value}");
        }
    }

    #[test]
    fn an_option_that_is_none_is_refused_and_the_rest_still_read() {
        assert_eq!(
            refusal(&["-fZ", "--bogus=1", "--port"]),
            "procServ: invalid option -- 'Z'\n\
             procServ: unrecognized option '--bogus=1'\n\
             procServ: option '--port' requires an argument\n\
             procServ: missing argument\n"
        );
        assert_eq!(
            refusal(&["--max-restarts=x", "0", "ioc"]),
            "procServ: option '--max-restarts': 'x' is not a number\n"
        );
        let (command_line, said) = read_all(&["-Z", "-h", "-V"]);
        assert!(matches!(command_line, CommandLine::Help));
        assert_eq!(said, "procServ: invalid option -- 'Z'\n");
        assert!(matches!(read_all(&["-V", "-Z"]).0, CommandLine::Version));
    }
}
