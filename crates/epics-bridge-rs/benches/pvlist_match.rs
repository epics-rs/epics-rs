//! Lookups per second against a synthetic 5,040-rule pvlist, in each
//! gateway's dialect, with 10%, 50% and all of its rules starting `.*` so that
//! no literal prefix files them: `cold` matches 10,000 distinct names once
//! each on a freshly loaded list, `storm` matches them three times over, as a
//! connect storm does (search, create, client retry); and the time to load the
//! list.

use std::collections::HashSet;
use std::hint::black_box;
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use epics_bridge_rs::pvlist::{PatternSyntax, PolicyHost, PvList, PvListSyntax, parse_pvlist};

const RULES: usize = 5_040;
const NAMES: usize = 10_000;
const RUNS: usize = 5;
const SYSTEMS: [&str; 7] = ["BPM", "VAC", "PS", "RF", "MAG", "DIAG", "ID"];

fn prefix(p: usize) -> String {
    format!("S{:02}{}{}:", p % 40 + 1, SYSTEMS[(p / 40) % 7], p / 280)
}

/// Rule `k`'s ALIAS group and the target's name for it. p4p numbers a `\1`
/// after every group of the grants below, which past 99 names no group.
fn alias_group(patterns: PatternSyntax, k: usize) -> (String, String) {
    match patterns {
        PatternSyntax::GnuBre => (r"\(.*\)".into(), r"\1".into()),
        PatternSyntax::PythonRe => (format!("(?P<g{k}>.*)"), format!(r"\g<g{k}>")),
    }
}

fn pvlist_text(syntax: PvListSyntax, unprefixed_percent: usize) -> String {
    let mut text = String::from(".* ALLOW\n");
    for k in 0..RULES - 1 {
        let p = prefix(k / 6);
        let lead = if (k / 6 * unprefixed_percent) % 100 < unprefixed_percent {
            ".*"
        } else {
            ""
        };
        let line = match k % 6 {
            0 => format!("{lead}{p}.* ALLOW ASG{} 1", k % 8),
            1 => format!("{lead}{p}.*:SP DENY"),
            2 => {
                let (group, backref) = alias_group(syntax.patterns, k);
                format!("{lead}{p}{group} ALIAS U{p}{backref}")
            }
            3 => format!("{lead}{p}[0-9]+:.* ALLOW"),
            4 => format!(r"{lead}{p}.*\.VAL ALLOW"),
            _ => format!("{lead}{p}.* DENY FROM 10.0.{}.1", k % 250),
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
    let mut seen = HashSet::new();
    (0..)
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
        .filter(|name| seen.insert(name.clone()))
        .take(NAMES)
        .collect()
}

fn median<T: Ord>(mut runs: Vec<T>) -> T {
    runs.sort();
    runs.swap_remove(runs.len() / 2)
}

fn lookups_per_second(syntax: PvListSyntax, text: &str, names: &[Vec<u8>], passes: usize) -> u64 {
    let host = PolicyHost::from_peer(SocketAddr::from(([10, 0, 0, 9], 5064)));
    median(
        (0..RUNS)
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
            .collect(),
    )
}

fn load_time(syntax: PvListSyntax, text: &str) -> Duration {
    median(
        (0..RUNS)
            .map(|_| {
                let start = Instant::now();
                black_box(parse_pvlist(text, syntax).unwrap());
                start.elapsed()
            })
            .collect(),
    )
}

fn main() {
    let names = names();
    for (dialect, syntax) in [
        ("ca-gateway", PvListSyntax::CA_GATEWAY),
        ("p4p", PvListSyntax::P4P),
    ] {
        for unprefixed_percent in [10, 50, 100] {
            let text = pvlist_text(syntax, unprefixed_percent);
            let case = format!("{dialect} {unprefixed_percent:>3}%");
            if let Err(e) = parse_pvlist(&text, syntax) {
                panic!("the {case} list does not load: {e}");
            }
            let load = load_time(syntax, &text).as_millis();
            println!("{case:<15} load  {load:>10} ms (median of {RUNS})");
            for (scenario, passes) in [("cold", 1), ("storm", 3)] {
                let rate = lookups_per_second(syntax, &text, &names, passes);
                println!("{case:<15} {scenario:<5} {rate:>10} lookups/s (median of {RUNS})");
            }
        }
    }
}
