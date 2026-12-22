//! BIND-style zone snippet generator.
//!
//! Operators who don't run dynamic DNS update can drop the output of
//! `ZoneSnippet::render()` straight into a zone file and reload.

#![cfg(feature = "discovery")]

use std::fmt::Write;

/// Builder for a DNS-SD zone snippet.
pub struct ZoneSnippet {
    instances: Vec<Instance>,
}

struct Instance {
    name: String,
    host: String,
    port: u16,
    txt: Vec<(String, String)>,
}

impl ZoneSnippet {
    pub fn new() -> Self {
        Self {
            instances: Vec::new(),
        }
    }

    /// Register an IOC instance. `name` is the unique service-instance
    /// name (e.g. "motor-ioc"), `host` is a hostname A record on the
    /// same zone (e.g. "motor-host"), `port` is the UDP search port a client
    /// sends SEARCH to: a discovering client adds the SRV `host:port` to its
    /// SEARCH destinations. It equals the TCP port in the default setup, and
    /// differs only when the server was given distinct ones. The snippet is
    /// written offline, so the operator supplies the number.
    ///
    /// Both names may hold zone-file escapes, such as `\.` for a dot inside a
    /// label; `render` escapes what else needs it.
    pub fn instance(mut self, name: impl Into<String>, host: impl Into<String>, port: u16) -> Self {
        self.instances.push(Instance {
            name: name.into(),
            host: host.into(),
            port,
            txt: Vec::new(),
        });
        self
    }

    /// Attach a key=value pair to the most recently added instance's
    /// TXT record. Use for metadata like `version`, `asg`, `owner`.
    pub fn txt(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        if let Some(last) = self.instances.last_mut() {
            last.txt.push((key.into(), value.into()));
        }
        self
    }

    /// Render the snippet for inclusion in a BIND zone file. Caller is
    /// expected to add `$ORIGIN <zone>.` at the top if not already
    /// implicit from the file's location.
    pub fn render(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "; epics-ca-rs DNS-SD snippet");
        let _ = writeln!(out, "; Append to your zone file and `rndc reload`.\n");

        // PTR records
        for inst in &self.instances {
            let _ = writeln!(
                out,
                "_epics-ca._tcp                  PTR    {name}._epics-ca._tcp",
                name = name(&inst.name)
            );
        }
        let _ = writeln!(out);

        // SRV + TXT per instance
        for inst in &self.instances {
            let _ = writeln!(
                out,
                "{name}._epics-ca._tcp        SRV    0 0 {port} {host}",
                name = name(&inst.name),
                port = inst.port,
                host = name(&inst.host)
            );
            if !inst.txt.is_empty() {
                let mut txt_line = format!("{}._epics-ca._tcp        TXT    ", name(&inst.name));
                for (k, v) in &inst.txt {
                    let text = escape(&format!("{k}={v}"), b"\"\\");
                    txt_line.push_str(&format!("\"{text}\" "));
                }
                let _ = writeln!(out, "{}", txt_line.trim_end());
            }
        }

        out
    }
}

impl Default for ZoneSnippet {
    fn default() -> Self {
        Self::new()
    }
}

/// A name in a zone file. Its dots stay label separators, and its escapes
/// (RFC 1035 5.1) stay as they are.
fn name(mut text: &str) -> String {
    let special = b" \";()$";
    let mut out = String::new();
    while let Some(at) = text.find('\\') {
        out += &escape(&text[..at], special);
        text = &text[at..];
        let is_byte = |ddd: &str| ddd.parse::<u8>().is_ok();
        let len = if text.get(1..4).is_some_and(is_byte) {
            4
        } else if matches!(text.as_bytes(), [_, b' '..=b'/' | b':'..=b'~', ..]) {
            2
        } else {
            // A backslash that escapes nothing.
            out += "\\092";
            text = &text[1..];
            continue;
        };
        out += &text[..len];
        text = &text[len..];
    }
    out + &escape(text, special)
}

/// Writes every byte that is `special` or not printable ASCII as `\DDD`, in
/// decimal (RFC 1035 5.1).
fn escape(text: &str, special: &[u8]) -> String {
    let mut out = String::new();
    for byte in text.bytes() {
        if matches!(byte, b' '..=b'~') && !special.contains(&byte) {
            out.push(byte.into());
        } else {
            let _ = write!(out, "\\{byte:03}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snippet_includes_all_records() {
        let s = ZoneSnippet::new()
            .instance("motor-ioc", "motor-host", 5064)
            .txt("version", "4.13")
            .txt("asg", "BEAM")
            .instance("bpm-ioc", "bpm-host", 5064)
            .render();
        assert!(s.contains("PTR    motor-ioc._epics-ca._tcp"));
        assert!(s.contains("PTR    bpm-ioc._epics-ca._tcp"));
        assert!(s.contains("motor-ioc._epics-ca._tcp        SRV    0 0 5064 motor-host"));
        assert!(s.contains("\"version=4.13\""));
        assert!(s.contains("\"asg=BEAM\""));
        assert!(s.contains("bpm-ioc._epics-ca._tcp        SRV    0 0 5064 bpm-host"));
    }

    /// dnspython reads the names and strings back out of these lines.
    #[test]
    fn what_a_zone_file_reads_as_syntax_is_escaped() {
        let s = ZoneSnippet::new()
            .instance("$bl 7\";(é)@", "h;1.site.org.", 5064)
            .txt("desc", "a \"b\" \\ c; (d) $@\né~")
            .render();
        let name = r"\036bl\0327\034\059\040\195\169\041@._epics-ca._tcp";
        for line in [
            format!("_epics-ca._tcp                  PTR    {name}"),
            format!(r"{name}        SRV    0 0 5064 h\0591.site.org."),
            format!(r#"{name}        TXT    "desc=a \034b\034 \092 c; (d) $@\010\195\169~""#),
        ] {
            assert!(s.lines().any(|l| l == line), "{line}\nnot in\n{s}");
        }
    }

    /// `name` is what an operator writes in the zone file, `\.` for a dot
    /// inside a label and `@` for the zone itself included.
    #[test]
    fn what_a_name_already_escapes_stays() {
        for (name, rendered) in [
            (r"bl7\.motor", r"bl7\.motor"),
            (r"a\046b\255", r"a\046b\255"),
            (r"a\;\\\ b;", r"a\;\\\ b\059"),
            (r"a\256", r"a\092256"),
            (r"a\04", r"a\09204"),
            (r"a\é", r"a\092\195\169"),
            (r"a\", r"a\092"),
            ("@", "@"),
        ] {
            let s = ZoneSnippet::new().instance("i", name, 5064).render();
            let line = format!("i._epics-ca._tcp        SRV    0 0 5064 {rendered}");
            assert!(s.lines().any(|l| l == line), "{line}\nnot in\n{s}");
        }
    }

    #[test]
    fn empty_snippet_still_has_header() {
        let s = ZoneSnippet::new().render();
        assert!(s.contains("epics-ca-rs DNS-SD snippet"));
    }
}
