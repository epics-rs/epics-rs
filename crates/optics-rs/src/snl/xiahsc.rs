//! `xiahsc.st`, compiled by snc-rs from `build.rs` and run on
//! `epics-seq-rs`. Its escaped C is four `#include`s, `putTime`, `timeNow` and
//! `upTime` here in Rust under their C names, `hsc1Answer.h` in
//! [`super::hsc1`], and the `communications error` `sprintf` in `idle`.

use std::sync::LazyLock;
use std::time::Instant;

use epics_base_rs::types::WallTime;
use epics_libcom_rs::runtime::general_time::get_current;
use epics_seq_rs::c::*;

use super::hsc1::{isAnswer, validateResponse};

macro_rules! seqg_escaped {
    (r#"#include <math.h>"#) => {};
    (r#"#include <string.h>"#) => {};
    (r#"#include <epicsThread.h>"#) => {};
    (r#"#include <epicsTime.h>"#) => {};
    // Below in Rust.
    (r#"static double putTime(epicsTimeStamp at) { return at.secPastEpoch + at.nsec / 1e9; }"#) => {};
    (r#"static double timeNow(void) { epicsTimeStamp now; epicsTimeGetCurrent(&now); return putTime(now); }"#) => {};
    (r#"static double upTime(void) { return epicsMonotonicGet() / 1e9; }"#) => {};
    // In super::hsc1.
    (r#"int validateResponse(char *out, char *in) { int return_val; int k=1; if (strlen(in) == 0) { return_val = 0; } else { while (out[k] != ' ') { if (out[k] != in[k]) { return_val = 0; break; } else { return_val = 1; k += 1; } } } return return_val; } int isAnswer(char *out, char *in) { int n, a, b; char word[40]; if (!validateResponse(out, in) || in[strcspn(out, " ")] != ' ') return 0; n = sscanf(in, "%*s %39s %d %d", word, &a, &b); if (strstr(out, " R ")) return n == 2 && !strchr("PE-0123456789", word[0]); return n == 3 || (sscanf(in, "%*s %*s %39s", word) == 1 && !strcmp(word, "BUSY;")); } int isRefusal(char *out, char *in) { char word[40]; return validateResponse(out, in) && in[strcspn(out, " ")] == ' ' && sscanf(in, "%*s %39s", word) == 1 && !strcmp(word, "ERROR;"); }"#) => {};
    ($env:ident, r#"sprintf (pVar->scratch, "communications error: %d", pVar->failed);"#) => {{
        let v = $env.var();
        epics_seq_rs::c::sprintf(
            &v.scratch,
            "communications error: %d",
            &[epics_seq_rs::c::CArg::from(v.failed.get())],
        );
    }};
}

epics_seq_rs::include_program!("xiahsc");

/// `putTime`: when a put was made, in seconds.
#[allow(non_snake_case)]
fn putTime(at: WallTime) -> f64 {
    at.since_unix_epoch().as_secs_f64()
}

/// `timeNow`: the time a record processed now would get, on that scale.
#[allow(non_snake_case)]
fn timeNow() -> f64 {
    putTime(get_current())
}

/// `upTime`: seconds on a scale that no setting of the clock moves.
#[allow(non_snake_case)]
fn upTime() -> f64 {
    static START: LazyLock<Instant> = LazyLock::new(Instant::now);
    START.elapsed().as_secs_f64()
}
