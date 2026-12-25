//! `tokio::signal` for signals none of which may be lost. tokio puts its handler
//! in place before the listener it is for: a signal between the two is caught
//! and told to nobody. Here handlers of ours count each signal before tokio is
//! told of it, and a new listener compares the count. Another handler of the
//! program's may stand over ours, or tokio's own be put back over them: while
//! that stands, what tokio tells of and ours have not counted is told too.

#[cfg(unix)]
pub use unix::{Seen, Signal, arrivals, listen, signal, signal_after};

/// `tokio::signal::ctrl_c`. On Windows tokio's own loses none: one that finds no
/// listener ends the process.
pub async fn ctrl_c() -> std::io::Result<()> {
    #[cfg(unix)]
    signal(tokio::signal::unix::SignalKind::interrupt())?
        .recv()
        .await;
    #[cfg(not(unix))]
    #[expect(clippy::disallowed_methods, reason = "the owner")]
    tokio::signal::ctrl_c().await?;
    Ok(())
}

#[cfg(unix)]
mod unix {
    use std::ffi::{c_int, c_void};
    use std::io;
    use std::sync::atomic::{AtomicPtr, AtomicUsize, Ordering::SeqCst};
    use std::sync::{Mutex, PoisonError};
    use tokio::signal::unix::SignalKind;

    use crate::runtime::key_signals::{own_action, own_handler};

    type Handler = extern "C" fn(c_int, *mut libc::siginfo_t, *mut c_void);

    /// The kernel calls [`last`], that calls tokio's handler, that calls
    /// [`first`], and that what was there before.
    struct Counted {
        arrivals: AtomicUsize,
        /// The handler in force at the last of them: ours, or one that calls
        /// ours.
        in_force: AtomicUsize,
        /// What each took the place of, never freed. Null until it is put.
        beneath_first: AtomicPtr<libc::sigaction>,
        beneath_last: AtomicPtr<libc::sigaction>,
    }

    /// By signal number.
    static COUNTED: [Counted; 65] = [const {
        Counted {
            arrivals: AtomicUsize::new(0),
            in_force: AtomicUsize::new(libc::SIG_DFL),
            beneath_first: AtomicPtr::new(std::ptr::null_mut()),
            beneath_last: AtomicPtr::new(std::ptr::null_mut()),
        }
    }; 65];

    impl Counted {
        fn count(&self, signo: c_int) {
            if let Ok(now) = sigaction(signo, std::ptr::null()) {
                self.in_force.store(now.sa_sigaction, SeqCst);
            }
            self.arrivals.fetch_add(1, SeqCst);
        }

        /// No handler was there before [`first`].
        fn first_alone(&self) -> bool {
            // SAFETY: `put` has set it; never freed.
            let beneath = unsafe { &*self.beneath_first.load(SeqCst) };
            [libc::SIG_DFL, libc::SIG_IGN].contains(&beneath.sa_sigaction)
        }

        /// The default action for an arrival that [`first`] took from it, once
        /// it is in force again. Of [`first`] and [`Alone`], each changes its
        /// side before it looks at the other's.
        fn default_if_back(&self, signo: c_int) {
            if self.first_alone()
                && sigaction(signo, std::ptr::null())
                    .is_ok_and(|now| now.sa_sigaction == libc::SIG_DFL)
            {
                // SAFETY: plain calls, allowed in a handler.
                unsafe { libc::kill(libc::getpid(), signo) };
            }
        }
    }

    fn number(kind: SignalKind) -> io::Result<usize> {
        match kind.as_raw_value() {
            // tokio refuses these too: a fault whose handler returns repeats.
            libc::SIGSEGV | libc::SIGILL | libc::SIGFPE => None,
            signo => usize::try_from(signo).ok(),
        }
        .filter(|&signo| signo < COUNTED.len())
        .ok_or_else(|| io::ErrorKind::InvalidInput.into())
    }

    /// For [`first`] in the place of the kernel's context: [`last`] has counted
    /// this arrival. The kernel's begins with flags, never with this address.
    #[repr(C)]
    struct Through {
        counted: *const Counted,
        context: *mut c_void,
    }

    /// Put before tokio's handler: an arrival that finds no listener yet is
    /// counted.
    pub(super) extern "C" fn first(signo: c_int, info: *mut libc::siginfo_t, context: *mut c_void) {
        let counted = &COUNTED[signo as usize];
        // SAFETY: the kernel's context, longer than a word, or a `Through`.
        let through = unsafe { context.cast::<*const Counted>().as_ref() };
        if through.is_some_and(|&through| std::ptr::eq(through, counted)) {
            // SAFETY: so it is `tell`'s.
            let context = unsafe { (*context.cast::<Through>()).context };
            return go_on(&counted.beneath_first, signo, info, context);
        }
        counted.count(signo);
        if counted.beneath_last.load(SeqCst).is_null() {
            // The listener these handlers are put for has yet to compare, or
            // there is none and this has gone.
            go_on(&counted.beneath_first, signo, info, context);
            counted.default_if_back(signo);
        } else {
            // It may have compared: the kernel chose this handler before
            // tokio's stood over it.
            tell(counted, signo, info, context);
        }
    }

    /// Put over tokio's handler, so that [`first`] knows an arrival tokio is
    /// told of from one it is not.
    extern "C" fn last(signo: c_int, info: *mut libc::siginfo_t, context: *mut c_void) {
        let counted = &COUNTED[signo as usize];
        counted.count(signo);
        tell(counted, signo, info, context);
    }

    fn tell(counted: &Counted, signo: c_int, info: *mut libc::siginfo_t, context: *mut c_void) {
        let mut through = Through { counted, context };
        go_on(
            &counted.beneath_last,
            signo,
            info,
            (&raw mut through).cast(),
        );
    }

    fn go_on(
        beneath: &AtomicPtr<libc::sigaction>,
        signo: c_int,
        info: *mut libc::siginfo_t,
        context: *mut c_void,
    ) {
        // SAFETY: `put` has set it before the handler; never freed.
        let beneath = unsafe { &*beneath.load(SeqCst) };
        let handler = beneath.sa_sigaction;
        if handler == libc::SIG_DFL || handler == libc::SIG_IGN {
            return;
        }
        // SAFETY: the kernel would have called it so, by the same flag.
        unsafe {
            if beneath.sa_flags & libc::SA_SIGINFO != 0 {
                std::mem::transmute::<libc::sighandler_t, Handler>(handler)(signo, info, context);
            } else {
                std::mem::transmute::<libc::sighandler_t, extern "C" fn(c_int)>(handler)(signo);
            }
        }
    }

    /// Set `new` for `signo`, or only ask where it is null; what was set.
    fn sigaction(signo: c_int, new: *const libc::sigaction) -> io::Result<libc::sigaction> {
        // SAFETY: `new` is null or whole, and all-zero is a valid `sigaction`
        // for the call to fill.
        unsafe {
            let mut old = std::mem::zeroed();
            match libc::sigaction(signo, new, &mut old) {
                0 => Ok(old),
                _ => Err(io::Error::last_os_error()),
            }
        }
    }

    /// Set `handler` for `signo`, and `beneath` to what it takes the place of.
    fn put(signo: c_int, handler: Handler, beneath: &AtomicPtr<libc::sigaction>) -> io::Result<()> {
        // SAFETY: all-zero is a valid `sigaction`; it is given `handler` with
        // the flag of its type.
        let mut new: libc::sigaction = unsafe { std::mem::zeroed() };
        new.sa_sigaction = handler as libc::sighandler_t;
        // As tokio's.
        new.sa_flags = libc::SA_SIGINFO | libc::SA_RESTART;
        // First only asked for, so that the handler never runs without; then
        // what it did replace, should another have been set in between.
        for new in [std::ptr::null(), &raw const new] {
            let old = sigaction(signo, new)?;
            beneath.store(Box::into_raw(Box::new(old)), SeqCst);
        }
        Ok(())
    }

    /// Set `new` for `signo` in the place of the handler `old`. An action that
    /// another thread has set meanwhile stays.
    pub(super) fn replace(signo: c_int, mut old: libc::sighandler_t, new: &libc::sigaction) {
        let mut new = *new;
        while let Ok(found) = sigaction(signo, &new)
            && found.sa_sigaction != old
        {
            (old, new) = (new.sa_sigaction, found);
        }
    }

    /// Puts back what [`first`] took the place of, where tokio puts no handler
    /// over it: the signal keeps the effect it had.
    struct Alone {
        signo: c_int,
        counted: &'static Counted,
        /// Of its arrivals, those from before [`first`] was put.
        before: usize,
    }

    impl Alone {
        fn stands(&self) -> bool {
            sigaction(self.signo, std::ptr::null())
                .is_ok_and(|now| now.sa_sigaction == first as Handler as libc::sighandler_t)
        }
    }

    impl Drop for Alone {
        fn drop(&mut self) {
            if self.stands() {
                // SAFETY: `put` has set it; never freed.
                let beneath = unsafe { &*self.counted.beneath_first.load(SeqCst) };
                replace(self.signo, first as Handler as libc::sighandler_t, beneath);
            }
            if self.counted.arrivals.load(SeqCst) != self.before {
                self.counted.default_if_back(self.signo);
            }
        }
    }

    /// tokio's own listener. An arrival it stood too late for is among
    /// [`arrivals`]; whether one it tells of is new, [`Seen`] says.
    #[expect(clippy::disallowed_methods, reason = "the owner")]
    pub fn listen(kind: SignalKind) -> io::Result<tokio::signal::unix::Signal> {
        static PUT: Mutex<()> = Mutex::new(());
        let counted = &COUNTED[number(kind)?];
        let signo = kind.as_raw_value();
        let stand = || !counted.beneath_last.load(SeqCst).is_null();
        if stand() {
            return tokio::signal::unix::signal(kind);
        }
        // Not a stand-in: what ours go over is to stay beneath them.
        let _own = own_action(signo);
        let _one = PUT.lock().unwrap_or_else(PoisonError::into_inner);
        if stand() {
            return tokio::signal::unix::signal(kind);
        }
        let before = counted.arrivals.load(SeqCst);
        put(signo, first, &counted.beneath_first)?;
        let alone = Alone {
            signo,
            counted,
            before,
        };
        // It sets its handler once: from here it does not come over ours.
        let listener = tokio::signal::unix::signal(kind)?;
        if alone.stands() && counted.first_alone() {
            // It had, and the program has since put another action for it.
            return Ok(listener);
        }
        std::mem::forget(alone);
        put(signo, last, &counted.beneath_last)?;
        Ok(listener)
    }

    /// How often `kind` has arrived since this process first listened to it here.
    pub fn arrivals(kind: SignalKind) -> usize {
        number(kind).map_or(0, |signo| COUNTED[signo].arrivals.load(SeqCst))
    }

    /// Which arrivals have been told to one who hears of them by the count and
    /// from tokio, by one listener of [`listen`]'s or one after another: each
    /// arrival once.
    #[derive(Debug)]
    pub struct Seen {
        kind: SignalKind,
        /// Of [`arrivals`], those told or gone by.
        pub(super) counted: usize,
        /// Of those, tokio may still tell of so many at most.
        late: usize,
    }

    impl Seen {
        /// The first `gone_by` [`arrivals`] are not to be told.
        pub fn new(kind: SignalKind, gone_by: usize) -> Self {
            Self {
                kind,
                counted: gone_by,
                late: gone_by,
            }
        }

        /// Whether any more have been counted.
        pub fn more(&mut self) -> bool {
            let now = arrivals(self.kind);
            let more = now - std::mem::replace(&mut self.counted, now);
            self.late += more;
            more > 0
        }

        /// tokio tells of one: whether it is a new one.
        pub fn is_new(&mut self) -> bool {
            let more = self.more();
            if !more && (self.late == 0 || self.passes_ours_by()) {
                return true;
            }
            self.late -= 1;
            more
        }

        /// The signal has a handler that is not known to call ours: tokio's
        /// own, put back by who had saved it, does not count what it tells of.
        fn passes_ours_by(&self) -> bool {
            let own = own_handler(self.kind.as_raw_value());
            let calls_ours = |signo: usize| COUNTED[signo].in_force.load(SeqCst) == own;
            let ours = [first, last].map(|ours: Handler| ours as libc::sighandler_t);
            ![libc::SIG_DFL, libc::SIG_IGN].contains(&own)
                && !ours.contains(&own)
                && !number(self.kind).is_ok_and(calls_ours)
        }
    }

    /// `tokio::signal::unix::Signal`, told of every arrival after it was asked for.
    #[derive(Debug)]
    #[must_use = "it tells nothing unless polled"]
    pub struct Signal {
        listener: tokio::signal::unix::Signal,
        /// There was an arrival `listener` may have stood too late for.
        missed: bool,
        pub(super) seen: Seen,
    }

    /// `tokio::signal::unix::signal`, with no arrival lost while it is set up.
    pub fn signal(kind: SignalKind) -> io::Result<Signal> {
        signal_after(kind, arrivals(kind))
    }

    /// [`signal`], told also of those that came after the first `seen`
    /// [`arrivals`].
    pub fn signal_after(kind: SignalKind, seen: usize) -> io::Result<Signal> {
        let listener = listen(kind)?;
        Ok(Signal {
            listener,
            missed: arrivals(kind) > seen,
            seen: Seen::new(kind, seen),
        })
    }

    impl Signal {
        /// The next arrival, those since the last one it told of being one.
        /// Always `Some`.
        pub async fn recv(&mut self) -> Option<()> {
            loop {
                let new = if std::mem::take(&mut self.missed) {
                    self.seen.more()
                } else {
                    self.listener.recv().await?;
                    self.seen.is_new()
                };
                if new {
                    return Some(());
                }
            }
        }
    }
}

/// Each test has signals of its own: a handler is the process's.
#[cfg(all(test, unix, tokio_backend))]
#[expect(clippy::disallowed_methods, reason = "listeners not ours")]
mod tests {
    use super::unix::*;
    use crate::runtime::key_signals::Command;
    use std::ffi::{c_int, c_void};
    use std::io;
    use std::os::unix::process::ExitStatusExt;
    use std::pin::pin;
    use std::sync::atomic::{AtomicPtr, AtomicUsize, Ordering};
    use std::task::{Context, Waker};
    use tokio::signal::unix::SignalKind;

    /// Handled on this thread before it returns.
    fn raise(kind: SignalKind) {
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(kind.as_raw_value()) }, 0);
    }

    fn action(kind: SignalKind) -> libc::sigaction {
        // SAFETY: all-zero is a valid `sigaction` for the call to fill.
        unsafe {
            let mut now = std::mem::zeroed();
            let rc = libc::sigaction(kind.as_raw_value(), std::ptr::null(), &mut now);
            assert_eq!(rc, 0);
            now
        }
    }

    /// `flags` say of which type `handler` is.
    fn put(kind: SignalKind, handler: libc::sighandler_t, flags: c_int) {
        // SAFETY: all-zero but for a handler that fits its flags.
        unsafe {
            let mut new: libc::sigaction = std::mem::zeroed();
            new.sa_sigaction = handler;
            new.sa_flags = flags;
            let rc = libc::sigaction(kind.as_raw_value(), &new, std::ptr::null_mut());
            assert_eq!(rc, 0);
        }
    }

    /// Of what a listener beside it has been told of, where no other runtime
    /// may still be handing it out.
    fn is_told(listener: &mut Signal) -> bool {
        let mut look = Context::from_waker(Waker::noop());
        pin!(listener.recv()).poll(&mut look).is_ready()
    }

    async fn soon<T>(told: impl Future<Output = T>) -> T {
        tokio::time::timeout(fact_budget::FACT_BUDGET, told)
            .await
            .expect("not told")
    }

    #[tokio::test]
    async fn a_signal_is_told_from_the_moment_its_listener_is_asked_for() {
        let kind = SignalKind::window_change();
        raise(kind);
        let before = arrivals(kind);
        let mut tokio_s = listen(kind).unwrap();
        raise(kind);
        let mut listener = signal_after(kind, before).unwrap();
        assert!(is_told(&mut listener), "since our handler was set");
        soon(tokio_s.recv()).await;
        assert!(!is_told(&mut listener), "told twice");

        raise(kind);
        raise(kind);
        soon(tokio_s.recv()).await;
        assert!(is_told(&mut listener));
        assert!(!is_told(&mut listener), "two before a look are one");

        raise(kind);
        let mut later = signal(kind).unwrap();
        soon(tokio_s.recv()).await;
        assert!(!is_told(&mut later), "from before it was asked for");
    }

    /// Ours goes over tokio's handler, and tokio's never over ours.
    #[tokio::test]
    async fn listeners_of_tokio_from_before_and_after_are_told_too() {
        let [before, after] = [libc::SIGUSR1, libc::SIGCONT].map(SignalKind::from_raw);
        let mut theirs_before = tokio::signal::unix::signal(before).unwrap();
        let mut ours = [before, after].map(|kind| signal(kind).unwrap());
        let found = action(after).sa_sigaction;
        let mut theirs_after = tokio::signal::unix::signal(after).unwrap();
        assert_eq!(action(after).sa_sigaction, found);
        for _ in 0..2 {
            let [ours_before, ours_after] = &mut ours;
            let told = async {
                tokio::join!(
                    ours_before.recv(),
                    ours_after.recv(),
                    theirs_before.recv(),
                    theirs_after.recv(),
                )
            };
            let come = async {
                tokio::task::yield_now().await;
                raise(before);
                raise(after);
            };
            soon(async { tokio::join!(told, come) }).await;
        }
        assert_eq!([before, after].map(arrivals), [2, 2]);
    }

    /// The kernel may choose the handler beneath tokio's before that stands, and
    /// the thread it chose it for run once a listener waits.
    #[tokio::test]
    async fn an_arrival_that_passed_tokio_by_is_told() {
        static BENEATH: AtomicUsize = AtomicUsize::new(0);
        extern "C" fn beneath(_: c_int) {
            BENEATH.fetch_add(1, Ordering::Relaxed);
        }
        let [over_tokio_s, under] = [libc::SIGTSTP, libc::SIGQUIT].map(SignalKind::from_raw);
        for kind in [over_tokio_s, under] {
            put(kind, beneath as *const () as _, 0);
        }
        let _theirs = tokio::signal::unix::signal(over_tokio_s).unwrap();
        for (kind, had) in [(over_tokio_s, 0), (under, 1)] {
            let mut ours = signal(kind).unwrap();
            let stands = action(kind);
            put(kind, first as *const () as _, stands.sa_flags);
            raise(kind);
            put(kind, stands.sa_sigaction, stands.sa_flags);
            soon(ours.recv()).await;
            assert_eq!(arrivals(kind), 1, "{kind:?}");
            assert_eq!(BENEATH.load(Ordering::Relaxed), had + 1, "{kind:?}");
        }
    }

    #[tokio::test]
    async fn no_arrival_is_lost_while_another_is_told() {
        let kind = SignalKind::from_raw(libc::SIGXFSZ);
        let mut listener = signal(kind).unwrap();
        for round in 0..6000 {
            let raised = tokio::task::spawn_blocking(move || {
                raise(kind);
                for _ in 0..round % 1500 {
                    std::hint::spin_loop();
                }
                raise(kind);
            });
            while listener.seen.counted < 2 * (round + 1) {
                soon(listener.recv()).await;
            }
            raised.await.unwrap();
        }
    }

    #[tokio::test]
    async fn the_handler_replaced_goes_on() {
        static BY_INFO: AtomicUsize = AtomicUsize::new(0);
        static CONTEXT: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());
        static BY_NUMBER: AtomicUsize = AtomicUsize::new(0);
        extern "C" fn by_info(signo: c_int, info: *mut libc::siginfo_t, context: *mut c_void) {
            // SAFETY: the kernel's, passed on.
            assert_eq!(unsafe { (*info).si_signo }, signo);
            BY_INFO.fetch_add(1, Ordering::Relaxed);
            CONTEXT.store(context, Ordering::Relaxed);
        }
        extern "C" fn by_number(_: c_int) {
            BY_NUMBER.fetch_add(1, Ordering::Relaxed);
        }
        let [info, number, ignored, default] =
            [libc::SIGURG, libc::SIGIO, libc::SIGPROF, libc::SIGVTALRM].map(SignalKind::from_raw);
        put(info, by_info as *const () as _, libc::SA_SIGINFO);
        put(number, by_number as *const () as _, 0);
        put(ignored, libc::SIG_IGN, 0);
        put(default, libc::SIG_DFL, 0);
        for kind in [info, number, ignored, default] {
            drop(listen(kind).unwrap());
            raise(kind);
            assert_eq!(arrivals(kind), 1, "{kind:?}");
        }
        assert_eq!(BY_INFO.load(Ordering::Relaxed), 1);
        assert_eq!(BY_NUMBER.load(Ordering::Relaxed), 1);

        // SAFETY: an action with `SA_SIGINFO`, called as the kernel calls it.
        unsafe {
            let handler: extern "C" fn(c_int, *mut libc::siginfo_t, *mut c_void) =
                std::mem::transmute(action(info).sa_sigaction);
            let mut said: libc::siginfo_t = std::mem::zeroed();
            said.si_signo = info.as_raw_value();
            let mut context: libc::ucontext_t = std::mem::zeroed();
            let context = (&raw mut context).cast();
            handler(said.si_signo, &mut said, context);
            assert_eq!(CONTEXT.load(Ordering::Relaxed), context);
        }
    }

    #[tokio::test]
    async fn callers_at_once_put_the_handlers_once() {
        let kind = SignalKind::alarm();
        let runtime = tokio::runtime::Handle::current();
        let start = std::sync::Barrier::new(8);
        std::thread::scope(|scope| {
            for _ in 0..8 {
                scope.spawn(|| {
                    let _in = runtime.enter();
                    start.wait();
                    drop(listen(kind).unwrap());
                });
            }
        });
        // Put twice, one would call itself.
        raise(kind);
        assert_eq!(arrivals(kind), 1);
    }

    #[tokio::test]
    async fn a_handler_that_cannot_be_put_is_an_error_every_time() {
        for signo in [libc::SIGKILL, libc::SIGSEGV, 0, -1, 1000] {
            let kind = SignalKind::from_raw(signo);
            assert!(listen(kind).is_err(), "{signo}");
            assert!(listen(kind).is_err(), "{signo} the second time");
        }
    }

    #[test]
    fn a_signal_tokio_cannot_tell_of_keeps_its_effect() {
        let kind = SignalKind::from_raw(libc::SIGXCPU);
        let without_io = tokio::runtime::Builder::new_current_thread().build();
        let listens = std::thread::spawn(move || {
            without_io.unwrap().block_on(async { listen(kind).is_ok() })
        });
        assert!(listens.join().is_err(), "tokio panics");
        assert_eq!(action(kind).sa_sigaction, libc::SIG_DFL);
        if own_process::is_child() {
            // The kernel chose it for a thread that runs it only now.
            first(
                kind.as_raw_value(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            );
            return;
        }
        let ended = own_process::Child::of_this_test().output().status;
        assert_eq!(ended.signal(), Some(libc::SIGXCPU), "{ended:?}");

        let mut with_io = tokio::runtime::Builder::new_current_thread();
        with_io.enable_all().build().unwrap().block_on(async {
            let mut listener = signal(kind).unwrap();
            raise(kind);
            soon(listener.recv()).await;
        });
    }

    /// The program has taken the signal from tokio, whose handler is put once.
    #[tokio::test]
    async fn an_action_put_over_tokio_s_stays() {
        for (signo, theirs) in [
            (libc::SIGTERM, libc::SIG_DFL),
            (libc::SIGHUP, libc::SIG_IGN),
        ] {
            let kind = SignalKind::from_raw(signo);
            drop(tokio::signal::unix::signal(kind).unwrap());
            put(kind, theirs, 0);
            drop(listen(kind).unwrap());
            assert_eq!(action(kind).sa_sigaction, theirs, "{kind:?}");
        }
    }

    /// Who has saved tokio's handler puts it back, as `system` does, over ours
    /// or where ours have not stayed.
    #[tokio::test]
    async fn an_arrival_only_tokio_hears_of_is_told_once() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        extern "C" fn theirs(_: c_int) {}
        for (signo, over) in [
            (libc::SIGUSR2, libc::SIG_DFL),
            (libc::SIGSYS, libc::SIG_IGN),
            (libc::SIGTRAP, theirs as *const () as _),
        ] {
            let kind = SignalKind::from_raw(signo);
            let mut tokio_s = tokio::signal::unix::signal(kind).unwrap();
            let saved = action(kind);
            put(kind, over, 0);
            let mut ours = vec![signal(kind).unwrap()];
            put(kind, saved.sa_sigaction, saved.sa_flags);
            for told in 0..4 {
                raise(kind);
                soon(tokio_s.recv()).await;
                for listener in &mut ours {
                    assert!(is_told(listener), "{kind:?} after {told}");
                    assert!(!is_told(listener), "{kind:?} twice after {told}");
                }
                if told == 1 {
                    assert_eq!(arrivals(kind), 0, "{kind:?}");
                    ours.push(signal(kind).unwrap());
                }
            }
        }
    }

    /// tokio tells of one told already, or of one it alone heard of.
    #[tokio::test]
    async fn an_arrival_told_ahead_of_tokio_is_told_once() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let kind = SignalKind::user_defined1();
        let mut tokio_s = tokio::signal::unix::signal(kind).unwrap();
        let saved = action(kind);
        drop(listen(kind).unwrap());
        let stands = action(kind);
        for since in [libc::SIG_DFL, libc::SIG_IGN, stands.sa_sigaction] {
            let before = arrivals(kind);
            raise(kind);
            let mut ours = signal_after(kind, before).unwrap();
            assert!(is_told(&mut ours));
            put(kind, since, stands.sa_flags);
            soon(tokio_s.recv()).await;
            assert!(!is_told(&mut ours), "twice");

            put(kind, saved.sa_sigaction, saved.sa_flags);
            raise(kind);
            soon(tokio_s.recv()).await;
            if before == 0 {
                // It has told of all that were counted: the action says no more.
                put(kind, since, stands.sa_flags);
            }
            assert!(is_told(&mut ours), "tokio's handler was back");
            assert!(!is_told(&mut ours), "that twice");
            put(kind, stands.sa_sigaction, stands.sa_flags);
        }

        static STANDS: AtomicUsize = AtomicUsize::new(0);
        extern "C" fn theirs(signo: c_int, info: *mut libc::siginfo_t, context: *mut c_void) {
            // SAFETY: ours, of the same type.
            let ours: extern "C" fn(c_int, *mut libc::siginfo_t, *mut c_void) =
                unsafe { std::mem::transmute(STANDS.load(Ordering::SeqCst)) };
            ours(signo, info, context);
        }
        STANDS.store(stands.sa_sigaction, Ordering::SeqCst);
        let theirs = theirs as *const () as libc::sighandler_t;
        for since in [theirs, stands.sa_sigaction] {
            put(kind, theirs, stands.sa_flags);
            let before = arrivals(kind);
            raise(kind);
            let mut ours = signal_after(kind, before).unwrap();
            assert!(is_told(&mut ours));
            put(kind, since, stands.sa_flags);
            soon(tokio_s.recv()).await;
            assert!(!is_told(&mut ours), "twice, as theirs calls ours");
        }
    }

    #[test]
    fn an_action_put_meanwhile_stays() {
        extern "C" fn theirs(_: c_int) {}
        let kind = SignalKind::from_raw(libc::SIGABRT);
        let theirs = theirs as *const () as libc::sighandler_t;
        put(kind, libc::SIG_IGN, 0);
        let ignored = action(kind);
        put(kind, theirs, 0);
        replace(kind.as_raw_value(), first as *const () as _, &ignored);
        assert_eq!(action(kind).sa_sigaction, theirs);
        replace(kind.as_raw_value(), theirs, &ignored);
        assert_eq!(action(kind).sa_sigaction, libc::SIG_IGN);
    }

    /// A shell's command has the keys, and the program listened before it.
    #[tokio::test]
    async fn a_listener_asked_for_under_a_command_has_the_key_after_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let kind = SignalKind::interrupt();
        let mut theirs = tokio::signal::unix::signal(kind).unwrap();
        let command = Command::begin();
        let mut ours = signal(kind).unwrap();
        raise(kind);
        assert_eq!(arrivals(kind), 0, "the command's");
        drop(command);
        raise(kind);
        soon(async { tokio::join!(ours.recv(), theirs.recv()) }).await;

        let before = arrivals(kind);
        raise(kind);
        let mut ours = signal_after(kind, before).unwrap();
        assert!(is_told(&mut ours));
        let _command = Command::begin();
        soon(theirs.recv()).await;
        assert!(!is_told(&mut ours), "told twice");
    }

    #[tokio::test]
    async fn the_action_is_as_tokio_s_and_leaves_errno() {
        let [ours, theirs] = [libc::SIGTTIN, libc::SIGTTOU].map(SignalKind::from_raw);
        let _theirs = tokio::signal::unix::signal(theirs).unwrap();
        let _ours = listen(ours).unwrap();
        assert_eq!(action(ours).sa_flags, action(theirs).sa_flags);

        // SAFETY: a descriptor that never is.
        unsafe { libc::close(-1) };
        raise(ours);
        let errno = io::Error::last_os_error().raw_os_error();
        assert_eq!(errno, Some(libc::EBADF));
    }
}
