# source-guard

Test-only, not published: for tests that search the source of a crate for
something that must not stand there. It leaves out `#[cfg(test)]` items and, on
request, comments; line numbers stay.

```rust
use source_guard::{Comments, module_dir, production, sweep};

#[test]
fn no_process_exit_in_the_library() {
    for (file, text) in sweep(module_dir!("src"), &["main.rs"]) {
        for (n, line) in production(text, Comments::Strip).lines().enumerate() {
            assert!(!line.contains("process::exit"), "{file}:{}: {line}", n + 1);
        }
    }
}
```

`sweep` reads every `.rs` file under a folder but the named ones, and panics when
none is left. `test_lines` tells for each line whether it is test code.
