//! sequencer R2-2-9 `test/validate`, compiled by snc-rs from `build.rs` and run
//! on epics-seq-rs: a companion module per program, the `testSupport.c` it
//! includes ([`support`]), and the `epicsUnitTest.c` calls it makes
//! ([`unit_test`]). `tests/integration/validate.rs` runs each program as the
//! validate `.t` scripts do and holds its results to C's.

pub mod delay_do_held;
pub mod seq_snc;
pub mod stdlib;
pub mod support;
pub mod unit_test;

/// A companion: the escaped C every program has, the include of
/// `testSupport.h`, and each other fragment's text with what it expands
/// to; then `$item`s the program names beside the escaped C.
macro_rules! program {
    ($module:ident, $stem:literal $(, $text:tt => $body:tt)* $(; $($item:item)*)?) => {
        pub mod $module {
            use crate::support::*;
            use crate::unit_test::*;

            $($($item)*)?

            macro_rules! seqg_escaped {
                (r#"#include "../testSupport.h""#) => {};
                $(($text) => $body;)*
            }

            epics_seq_rs::include_program!($stem);
        }
    };
}

program!(array, "array");
program!(assign, "assign");
program!(bittypes, "bittypes");
program!(change, "change",
    r#"#include <time.h>"# => {},
    r#"#include <stdlib.h>"# => {};
    use crate::stdlib::rand;
);
program!(comma_operator, "commaOperator");
program!(entry_opte, "entryOpte");
program!(evflag, "evflag";
    use self::sleep_until_sent_back as epicsThreadSleep;
    use epics_seq_rs::{SeqThreadId, c, seq_current_state};

    /// `write` sleeps for `read` to send the round's value back, which its
    /// next check needs. On a busy machine 0.1 s is too short for that, in C
    /// too, so its sleep goes on until the value is sent; after 200 times as
    /// long the event is lost, and the check fails.
    fn sleep_until_sent_back(seconds: f64) {
        c::epicsThreadSleep(seconds);
        if seq_current_state(SeqThreadId::current()) != Some("recv") {
            return;
        }
        for _ in 1..200 {
            let diags = report().diags;
            let last = |put| diags.iter().rev().find_map(|d| d.strip_prefix(put));
            if last("read: pvPut(anonymous=") == last("write: pvPut(named=") {
                return;
            }
            c::epicsThreadSleep(seconds);
        }
    }
);
program!(evflag_ext, "evflagExt",
    r#"static void extfun(SS_ID ssid);"# => {},
    r#"static void extfun(SS_ID ssid) { seq_efSet(ssid, e); }"# => {
        fn extfun(ssid: &seqg_rt::StateSet<seqg_vars>) {
            ssid.ef_set(e);
        }
    }
);
program!(exit_optx, "exitOptx");
program!(local, "local");
program!(monitor_evflag, "monitorEvflag", r#"#include <stdio.h>"# => {});
program!(norace, "norace"; use crate::seq_snc::MAX_STRING_SIZE;);
program!(optt_var, "opttVar"; use epics_seq_rs::c::{sprintf, strcmp};);
program!(pv_assign_stress, "pvAssignStress");
program!(pv_assign_subst, "pvAssignSubst"; use epics_seq_rs::c::strcmp;);
program!(pv_get_async, "pvGetAsync");
program!(pv_get_complete, "pvGetComplete");
program!(pv_get_sync, "pvGetSync");
program!(pv_put_and_monitor, "pvPutAndMonitor");
program!(pv_put_async, "pvPutAsync");
program!(pv_sync_db, "pvSyncDb");
program!(pv_sync_no_db, "pvSyncNoDb");
program!(reassign, "reassign"; use crate::seq_snc::{epicsThreadGetIdSelf, seqShow};);
program!(safe_mode_not_assigned, "safeModeNotAssigned");
program!(safe_monitor, "safeMonitor"; use epics_seq_rs::c::epicsThreadSleep;);
program!(stop, "stop", r#"#include <stdlib.h>"# => {};
    use crate::seq_snc::{epicsThreadGetIdSelf, seqStop};
);
program!(userfunc, "userfunc",
    r#"static void incr(SS_ID ssId, int *pv, VAR_ID v); static void incr_compat(SS_ID ssId, int *pv, VAR_ID v); static void set_i(USER_VAR *const pVar, int value); static void null(void);"# => {},
    r#"static void incr_compat(SS_ID ssId, int *pv, VAR_ID v) { seq_pvGet(ssId, v, SYNC); *pv += 1; seq_pvPut(ssId, v, SYNC); } static void incr(SS_ID ssId, int *pv, VAR_ID v) { seq_pvGetTmo(ssId, v, SYNC, 1.0); *pv += 1; seq_pvPutTmo(ssId, v, SYNC, 1.0); } static void set_i(USER_VAR *const pVar, int value) { pVar->i = value; } static void null(void) { }"# => {
        fn incr_compat(
            ss_id: &seqg_rt::StateSet<seqg_vars>,
            pv: &seqg_rt::SeqVar<std::ffi::c_int>,
            v: u32,
        ) {
            ss_id.pv_get(seqg_rt::ChId(v), seqg_rt::CompType::Sync);
            pv.set(pv.get() + 1);
            ss_id.pv_put(seqg_rt::ChId(v), seqg_rt::CompType::Sync);
        }

        fn incr(
            ss_id: &seqg_rt::StateSet<seqg_vars>,
            pv: &seqg_rt::SeqVar<std::ffi::c_int>,
            v: u32,
        ) {
            ss_id.pv_get_tmo(seqg_rt::ChId(v), seqg_rt::CompType::Sync, 1.0);
            pv.set(pv.get() + 1);
            ss_id.pv_put_tmo(seqg_rt::ChId(v), seqg_rt::CompType::Sync, 1.0);
        }

        fn set_i(p_var: &seqg_vars, value: std::ffi::c_int) {
            p_var.i.set(value);
        }

        fn null() {}
    }
);
program!(userfunc_ef, "userfuncEf",
    r#"static void efSet_x(SS_ID ssId, EV_ID x) { seq_efSet(ssId, x); }"# => {
        // C's parameter `x` shadows the program's evflag `x`; a Rust
        // parameter cannot shadow a const.
        fn efSet_x(ss_id: &seqg_rt::StateSet<seqg_vars>, ev: u32) {
            ss_id.ef_set(seqg_rt::EfId(ev));
        }
    }
);

// `own/`.
program!(assign_monitor, "assignMonitor");
program!(assign_req, "assignReq");
program!(cond_first, "condFirst");
program!(cond_text, "condText"; use epics_seq_rs::c::{strcmp, strcpy, strlen};);
program!(flush_queue, "flushQueue",
    r#"#include <sched.h>"# => {},
    r#"#include <time.h>"# => {},
    r#"static int yield_us(void) { struct timespec a, b; clock_gettime(CLOCK_MONOTONIC, &a); sched_yield(); clock_gettime(CLOCK_MONOTONIC, &b); return (b.tv_sec - a.tv_sec) * 1000000 + (b.tv_nsec - a.tv_nsec) / 1000; }"# => {
        fn yield_us() -> i32 {
            let began = std::time::Instant::now();
            std::thread::yield_now();
            began.elapsed().as_micros() as i32
        }
    }
);
program!(for_scope, "forScope");
program!(hidden_names, "hiddenNames",
    r#"static int count = 5;"# => {},
    r#"static int twice(int n) { return 2 * n; }"# => {};
    #[allow(non_upper_case_globals)]
    static count: i32 = 5;
    fn twice(n: i32) -> i32 {
        2 * n
    }
);
program!(init_foreign, "initForeign",
    r#"#define ONE "one""# => {},
    r#"#define FOUR "four""# => {},
    r#"#define LONG "0123456789012345678901234567890123456789""# => {},
    r#"#define CH_A 'A'"# => {},
    r#"#define CH_B 'B'"# => {},
    r#"#define name(i) "name" #i"# => {},
    r#"#define LABEL "label""# => {},
    r#"#define label(i) "label" #i"# => {};
    use epics_seq_rs::c::{CSrc, strcmp};
    const ONE: &str = "one";
    const FOUR: &str = "four";
    const LONG: &str = "0123456789012345678901234567890123456789";
    const CH_A: i32 = b'A' as i32;
    const CH_B: i32 = b'B' as i32;
    fn name(i: i32) -> &'static str {
        ["name0", "name1"][i as usize]
    }
    /// A text only its own type tells.
    struct Label(&'static str);
    impl CSrc for Label {
        fn with_c_buffer<R>(&self, f: impl FnOnce(&[u8]) -> R) -> R {
            self.0.with_c_buffer(f)
        }
    }
    const LABEL: Label = Label("label");
    fn label(i: i32) -> Label {
        Label(["label1", "label2", "label3", "label4", "label5"][i as usize - 1])
    }
);
program!(init_rows, "initRows",
    r#"#define ROW {1, 2}"# => {},
    r#"#define LONG_ROW {1.9, 2.5, 3}"# => {},
    r#"#define MAC {1, 0, 3, 4, 5, 255}"# => {},
    r#"#define MAT {{1, 2}, {3, 4}}"# => {},
    r#"#define ONE 11"# => {},
    r#"#define TEXT "text""# => {},
    r#"struct pt { int x; double y; };"# => {},
    r#"#define PT {5, 6.5}"# => {},
    r#"enum color { RED, GREEN, BLUE };"# => {};
    use Pt as pt;
    use epics_seq_rs::{Zeroed, c::strcmp};
    const ROW: [i32; 2] = [1, 2];
    const LONG_ROW: [f64; 3] = [1.9, 2.5, 3.0];
    const MAC: [u8; 6] = [1, 0, 3, 4, 5, 255];
    const MAT: [[i32; 2]; 2] = [[1, 2], [3, 4]];
    const ONE: i32 = 11;
    const TEXT: &str = "text";
    #[derive(Clone)]
    pub struct Pt {
        pub x: i32,
        pub y: f64,
    }
    const PT: Pt = Pt { x: 5, y: 6.5 };
    enum Color {
        Red,
        Green,
        Blue,
    }
    use Color::{Blue as BLUE, Green as GREEN, Red as RED};
    impl Zeroed for Pt {
        fn zeroed() -> Self {
            Pt { x: 0, y: 0.0 }
        }
    }
);
program!(init_shapes, "initShapes",
    r#"#define ROW {1, 2}"# => {},
    r#"#define ROW3 {1, 2, 3}"# => {},
    r#"#define NONE {}"# => {},
    r#"#define ONE 11"# => {},
    r#"#define TEXT "text""# => {},
    r#"#define CHAR 'c'"# => {},
    r#"struct arr { int n; int a[3]; };"# => {},
    r#"#define ARR {4, {5, 6, 7}}"# => {};
    use Arr as arr;
    use epics_seq_rs::{Zeroed, c::strcmp};
    const ROW: [i32; 2] = [1, 2];
    const ROW3: [i32; 3] = [1, 2, 3];
    const NONE: [i32; 0] = [];
    const ONE: i32 = 11;
    const TEXT: &str = "text";
    const CHAR: u8 = b'c';
    #[derive(Clone)]
    pub struct Arr {
        pub n: i32,
        pub a: [i32; 3],
    }
    const ARR: Arr = Arr { n: 4, a: [5, 6, 7] };
    impl Zeroed for Arr {
        fn zeroed() -> Self {
            Arr { n: 0, a: [0; 3] }
        }
    }
    impl From<(i32, [i32; 3])> for Arr {
        fn from((n, a): (i32, [i32; 3])) -> Self {
            Arr { n, a }
        }
    }
    impl From<(i32, (i32, i32))> for Arr {
        fn from((n, (a, b)): (i32, (i32, i32))) -> Self {
            Arr { n, a: [a, b, 0] }
        }
    }
);
program!(init_text, "initText"; use epics_seq_rs::c::strcmp;);
program!(member_cond, "memberCond",
    r#"struct foo { int i; int j; double d; };"# => {},
    r#"static int first(int *p) { return *p; }"# => {};
    use Foo as foo;
    use epics_seq_rs::{Ptr, Zeroed};
    #[derive(Clone)]
    pub struct Foo {
        pub i: i32,
        pub j: i32,
        pub d: f64,
    }
    impl Zeroed for Foo {
        fn zeroed() -> Self {
            Foo { i: 0, j: 0, d: 0.0 }
        }
    }
    fn first(p: Ptr<i32>) -> i32 {
        p.get()
    }
);
program!(null_const, "nullConst",
    r#"#include <string.h>"# => {},
    r#"#include <epicsString.h>"# => {},
    r#"struct Held { char *p; double *d; long n; }; static char *kept = "kept"; static int is_null(const char *p) { return !p; } static char *same(char *p) { return p; } static long number(long n) { return n; }"# => {};
    use epics_seq_rs::c::{epicsStrtok_r, strcmp, strlen};
    use epics_seq_rs::{CharPtr, Ptr, SeqVar, Zeroed, c::CSrc};
    use {KEPT as kept, std::sync::LazyLock};
    #[derive(Clone)]
    pub struct Held {
        pub p: CharPtr,
        pub d: Ptr<f64>,
        pub n: i64,
    }
    impl Zeroed for Held {
        fn zeroed() -> Self {
            Held { p: CharPtr::default(), d: Ptr::default(), n: 0 }
        }
    }
    static KEPT: LazyLock<SeqVar<CharPtr>> = LazyLock::new(|| SeqVar::new(CharPtr::from("kept")));
    fn is_null(p: impl CSrc) -> i32 {
        p.is_null() as i32
    }
    fn same(p: impl Into<CharPtr>) -> CharPtr {
        p.into()
    }
    fn number(n: i64) -> i64 {
        n
    }
);
program!(null_name, "nullName");
program!(own_answer, "ownAnswer");
program!(own_beat, "ownBeat");
program!(own_echo, "ownEcho");
program!(own_pause, "ownPause");
program!(own_pause_safe, "ownPauseSafe");
program!(own_put_echo, "ownPutEcho");
program!(own_put_poll, "ownPutPoll");
program!(ptr_foreign, "ptrForeign",
    r#"#define ONE "one""# => {},
    r#"#define TWO "two""# => {},
    r#"#define name(i) "name" #i"# => {};
    use epics_seq_rs::c::{malloc, strcmp, strlen};
    const ONE: &str = "one";
    const TWO: &str = "two";
    fn name(i: i32) -> &'static str {
        ["name0", "name1"][i as usize]
    }
);
program!(rust_names, "rustNames",
    r#"struct impl { int match; double self; };"# => {},
    r#"static int loop[2] = {5, 6};"# => {};
    use {Impl as r#impl, LOOP as r#loop};
    #[derive(Clone)]
    pub struct Impl {
        pub r#match: i32,
        pub seqg_id_self: f64,
    }
    impl epics_seq_rs::Zeroed for Impl {
        fn zeroed() -> Self {
            Impl { r#match: 0, seqg_id_self: 0.0 }
        }
    }
    static LOOP: [i32; 2] = [5, 6];
);
program!(show_keeps, "showKeeps"; use crate::seq_snc::{epicsThreadGetIdSelf, seqShow};);
program!(std_bool, "stdBool",
    r#"#include <stdbool.h>"# => {},
    r#"static int inverse(bool b) { return !b; }"# => {
        fn inverse(b: bool) -> i32 {
            !b as i32
        }
    },
    r#"static int negated(int i) { return -i; }"# => {
        fn negated(i: i32) -> i32 {
            -i
        }
    },
    r#"struct mode { int on; };"# => {
        use Mode as mode;
        #[derive(Clone)]
        pub struct Mode {
            pub on: i32,
        }
        impl From<(i32,)> for Mode {
            fn from((on,): (i32,)) -> Self {
                Mode { on }
            }
        }
        impl epics_seq_rs::Zeroed for Mode {
            fn zeroed() -> Self {
                Mode { on: 0 }
            }
        }
    }
);
program!(sync_wait, "syncWait"; use crate::seq_snc::{epicsThreadGetIdSelf, seqStop};);

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
