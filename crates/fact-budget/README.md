# fact-budget

Test-only, not published: `FACT_BUDGET`, the 60 s a test may wait for something
it expects, and `barrier`, the way to show that something did not happen.

```rust
#[test]
fn nothing_is_sent_before_the_probe() {
    let mut frames = vec!["hello", "world", "PROBE"].into_iter();
    let seen = fact_budget::barrier::until(
        "no DENIED frame",
        |f: &&str| *f == "DENIED", // must not come before the barrier
        |f: &&str| *f == "PROBE",  // the barrier
        |_time_left| frames.next(),
    );
    assert_eq!(seen, ["hello", "world", "PROBE"]);
}
```

The barrier is an answer the peer can send only after the denied frame, not a
wait. `barrier::until_async` takes an async source. `with_read_timeout(&socket,
wait)` is for a read that may time out and be repeated: on Windows
`set_read_timeout` can lose bytes there.
