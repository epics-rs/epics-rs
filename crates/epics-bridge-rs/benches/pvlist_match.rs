//! Lookups per second against a synthetic 5,040-rule pvlist, in each
//! gateway's dialect: `cold` matches 10,000 distinct names once each on a
//! freshly loaded list, `storm` matches them three times over, as a connect
//! storm does (search, create, client retry).

use std::hint::black_box;
use std::net::SocketAddr;
use std::time::Instant;

use epics_bridge_rs::pvlist::{PolicyHost, PvList, PvListSyntax, parse_pvlist};

const RULES: usize = 5_040;
const NAMES: usize = 10_000;
const RUNS: usize = 5;
const SYSTEMS: [&str; 7] = ["BPM", "VAC", "PS", "RF", "MAG", "DIAG", "ID"];

fn prefix(p: usize) -> String {
    format!("S{:02}{}{}:", p % 40 + 1, SYSTEMS[(p / 40) % 7], p / 280)
}

fn pvlist_text(syntax: PvListSyntax) -> String {
    let (group, backref) = match syntax.patterns {
        epics_bridge_rs::pvlist::PatternSyntax::GnuBre => (r"\(.*\)", r"\1"),
        epics_bridge_rs::pvlist::PatternSyntax::PythonRe => ("(.*)", r"\1"),
    };
    let mut text = String::from(".* ALLOW\n");
    for k in 0..RULES - 1 {
        let p = prefix(k / 6);
        let line = if k % 100 == 99 {
            format!(".*:X{k}:.* DENY")
        } else {
            match k % 6 {
                0 => format!("{p}.* ALLOW ASG{} 1", k % 8),
                1 => format!("{p}.*:SP DENY"),
                2 => format!("{p}{group} ALIAS U{p}{backref}"),
                3 => format!("{p}[0-9]+:.* ALLOW"),
                4 => format!(r"{p}.*\.VAL ALLOW"),
                _ => format!("{p}.* DENY FROM 10.0.{}.1", k % 250),
            }
        };
        text.push_str(&line);
        text.push('\n');
    }
    text
}

fn names() -> Vec<Vec<u8>> {
    let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state as usize
    };
    (0..NAMES)
        .map(|j| {
            let r = next();
            let p = prefix(r % 840);
            let n = (r >> 12) % 64;
            match (r >> 20) % 5 {
                0 => format!("XF{j}:FOO"),
                1 => format!("{p}{n}:SP"),
                2 => format!("{p}{n}:RBV"),
                3 => format!("{p}{n}.VAL"),
                _ => format!("{p}CH{n}:STAT"),
            }
            .into_bytes()
        })
        .collect()
}

fn lookups_per_second(syntax: PvListSyntax, text: &str, names: &[Vec<u8>], passes: usize) -> u64 {
    let host = PolicyHost::from_peer(SocketAddr::from(([10, 0, 0, 9], 5064)));
    let mut rates: Vec<u64> = (0..RUNS)
        .map(|_| {
            let list: PvList = parse_pvlist(text, syntax).unwrap();
            let start = Instant::now();
            for _ in 0..passes {
                for name in names {
                    black_box(list.match_name_for_host(black_box(name), &host));
                }
            }
            ((names.len() * passes) as f64 / start.elapsed().as_secs_f64()) as u64
        })
        .collect();
    rates.sort();
    rates[RUNS / 2]
}

fn main() {
    let names = names();
    for (dialect, syntax) in [
        ("ca-gateway", PvListSyntax::CA_GATEWAY),
        ("p4p", PvListSyntax::P4P),
    ] {
        let text = pvlist_text(syntax);
        for (scenario, passes) in [("cold", 1), ("storm", 3)] {
            let rate = lookups_per_second(syntax, &text, &names, passes);
            println!("{dialect:<10} {scenario:<5} {rate:>14} lookups/s (median of {RUNS})");
        }
    }
}
