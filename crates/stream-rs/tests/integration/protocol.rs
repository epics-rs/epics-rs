//! Parser behaviour the C oracle cannot show: where the port deliberately
//! differs from C, and the values a record reads from a compiled protocol.

use crate::common;

use std::io::Write;

use stream_rs::converter::ESC;
use stream_rs::core::{IGNORE_EXTRA_INPUT, commands};
use stream_rs::error::{capture_stderr, take_captured};
use stream_rs::protocol::{codes, print_string};

fn proto_file(text: &str) -> (tempfile::TempDir, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("t.proto");
    std::fs::File::create(&path)
        .unwrap()
        .write_all(text.as_bytes())
        .unwrap();
    let path = path.to_str().unwrap().to_string();
    (dir, path)
}

/// The bytes of the protocol's one `out`, without their escapes.
fn sent(core: &common::Core) -> String {
    let code = core.lock().commands.borrow().clone();
    let mut code = code.bytes().iter();
    assert_eq!(code.next(), Some(&commands::OUT));
    let mut sent = Vec::new();
    while let Some(&c) = code.next() {
        match c {
            codes::EOS => break,
            ESC => sent.push(*code.next().unwrap()),
            c => sent.push(c),
        }
    }
    String::from_utf8(sent).unwrap()
}

#[test]
fn nul_in_an_output_string_is_escaped() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let (_dir, path) = proto_file("p { out \"a\" nul \"b\"; }\n");
    let (core, ok) = common::load(&path, "p", "rec", &[]);
    assert!(ok);
    // C leaves it bare, so the string ended after "a" and "b" was read as
    // the next command.
    assert_eq!(
        &core.lock().commands.borrow().bytes()[..6],
        &[commands::OUT, b'a', ESC, 0, b'b', codes::EOS]
    );
}

#[test]
fn print_string_shows_a_compiled_string_as_it_was_written() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let (_dir, path) = proto_file("p { in \"x\\r\" ? \"%3d\" \"\\_\\\\\" 1; }\n");
    let (core, ok) = common::load(&path, "p", "rec", &[]);
    assert!(ok);
    let code = core.lock().commands.borrow().clone();
    let code = code.bytes();
    assert_eq!(code[0], commands::IN);
    let mut shown = stream_rs::StreamBuffer::new();
    let next = print_string(&mut shown, stream_rs::cstr::CPtr::at_offset(code, 1));
    // Escaped bytes compile to ESC + byte, which C shows as \xhh.
    assert_eq!(shown.bytes(), b"x\\x0d\\?%3d\\_\\x5c\\x01");
    assert_eq!(next.offset(), code.len() - 1);
}

#[test]
fn a_record_reads_the_protocol_variables() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    stream_rs::protocol::set_path(Some("tests/oracle"));
    let (core, ok) = common::load("features.proto", "locals", "rec", &[]);
    assert!(ok);
    let c = core.lock();
    assert_eq!(c.flags.get() & IGNORE_EXTRA_INPUT, IGNORE_EXTRA_INPUT);
    assert_eq!(
        (
            c.lock_timeout.get(),
            c.read_timeout.get(),
            c.reply_timeout.get(),
            c.write_timeout.get(),
            c.max_input.get()
        ),
        (0x100, 50, 2000, 100, 10)
    );
    // pollperiod defaults to replytimeout
    assert_eq!(c.poll_period.get(), 2000);
    assert_eq!(c.in_terminator.borrow().bytes(), b"");
    assert_eq!(c.out_terminator.borrow().bytes(), b"\n");
    assert_eq!(c.separator.borrow().bytes(), b",");
    // An empty interminator is defined: the bus is told so.
    assert_eq!(c.get_in_terminator(), Some(Vec::new()));
    let (core, ok) = common::load("features.proto", "reference", "rec", &[]);
    assert!(ok);
    let c = core.lock();
    assert_eq!(c.in_terminator.borrow().bytes(), b"\r\n");
    assert_eq!(c.out_terminator.borrow().bytes(), b"\r\n");
}

/// A terminator is sent and looked for as it is stored.
#[test]
fn a_terminator_is_stored_as_the_bytes_written() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let (_dir, path) = proto_file(
        "p { interminator = 0x01 \"\\x02\" ESC \"\\r\"; outterminator = STX \"\\e\"; out \"a\"; }\n",
    );
    let (core, ok) = common::load(&path, "p", "rec", &[]);
    assert!(ok);
    let c = core.lock();
    assert_eq!(c.in_terminator.borrow().bytes(), b"\x01\x02\x1b\r");
    assert_eq!(c.out_terminator.borrow().bytes(), b"\x02\x1b");
}

#[test]
fn a_reference_in_its_own_value_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let (_dir, path) = proto_file(
        "y = $1;\n\
         p { out $1; }\n\
         twice { out $1 $1; }\n\
         h { out $@init; @init { cr $@init; } }\n",
    );
    for (protocol, name) in [
        ("p($1)", "1"),
        ("p($2,$3,$1)", "1"),
        ("p($y)", "1"),
        ("h", "@init"),
    ] {
        capture_stderr();
        let (_core, ok) = common::load(&path, protocol, "rec", &[]);
        let said = String::from_utf8(take_captured()).unwrap();
        assert!(!ok, "{protocol}");
        let want = format!("The value of ${name} refers to itself\n");
        assert!(said.contains(&want), "{protocol}: {said}");
    }
    for (protocol, bytes) in [("p($2,$3,65)", "A"), ("twice($2,65)", "AA")] {
        let (core, ok) = common::load(&path, protocol, "rec", &[]);
        assert!(ok, "{protocol}");
        assert_eq!(sent(&core), bytes, "{protocol}");
    }
}

#[test]
fn text_after_a_variable_in_quotes_is_text_of_the_string() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    const FOLDED: &str = "t.proto line 3: Blanks after a variable in a quoted string";
    for (string, bytes, told) in [
        (r#""\$1#Y""#, "A#Y", false),
        (r#""\$1 #Y""#, "A #Y", false),
        (r#""\${x}#Y""#, "b#Y", false),
        (r#""\$x#Y""#, "b#Y", false),
        (r#""\$x #Y""#, "b #Y", false),
        (r#""\$1 'Y'""#, "A 'Y'", false),
        (r#""\$1 X""#, "A X", false),
        (r#""\$1   X""#, "A X", true),
        (r#""\${x}  X""#, "b X", true),
        (r#""\$x  X""#, "b X", true),
        ("\"\\$1\tX\"", "A X", true),
        ("\"\\$x\n  X\"", "b X", true),
        (r#""\$1  ""#, "A ", true),
        (r#""\$1\x20\x20X   Y""#, "A  X   Y", false),
        (r#""\$x\x20\x20X""#, "b  X", false),
        (r#""\$x\r""#, "b\r", false),
        (r#""\$x\"Y""#, "b\"Y", false),
        (r#""\$x\$2""#, "bC", false),
        (r#""\$1\$2   X""#, "AC X", true),
        (r#""\$1" # Y"#, "A", false),
    ] {
        let (_dir, path) = proto_file(&format!("x = b;\n\np {{ out {string}\n; }}\n"));
        capture_stderr();
        let (core, ok) = common::load(&path, "p(A,C)", "rec", &[]);
        let said = String::from_utf8(take_captured()).unwrap();
        assert!(ok, "{string}: {said}");
        assert_eq!(sent(&core), bytes, "{string}");
        assert_eq!(
            said.matches(FOLDED).count(),
            told as usize,
            "{string}: {said}"
        );
        assert_eq!(said.lines().count(), told as usize, "{string}: {said}");
    }
}
