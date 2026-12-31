# stream-pcre-sys

PCRE 8.45, vendored in `pcre/` and built 8-bit without UTF, UCP or JIT. The
tests of [`epics-stream-rs`](../stream-rs) compare its Rust port of PCRE with
it. An IOC does not need this crate.

```rust
use std::ffi::CStr;

let version = unsafe { CStr::from_ptr(stream_pcre_sys::pcre_version()) };
assert_eq!(version.to_bytes(), b"8.45 2021-06-15");
```

Building needs a C compiler. The package sets `links = "pcre"`, and a
dependent's build script finds the headers in `DEP_PCRE_INCLUDE`.

License: BSD-3-Clause, PCRE's own (`pcre/LICENCE`).
