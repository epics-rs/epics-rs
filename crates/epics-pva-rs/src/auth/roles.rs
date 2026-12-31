//! The roles of a connection's account, asked off the threads that serve
//! connections: with an LDAP or sssd group database one lookup may take
//! seconds.

use epics_base_rs::types::PvString;

/// [`osd_get_roles`](super::osd_get_roles), awaited. A lookup that fails has
/// the same answer: the account is its only role.
#[cfg(local_account_db)]
pub(crate) async fn roles_of(account: &[u8]) -> Vec<PvString> {
    static LOOKUPS: lookups::Lookups = lookups::Lookups::new(super::osd_get_roles);
    LOOKUPS.roles_of(account).await
}

/// No account database to wait for.
#[cfg(not(local_account_db))]
pub(crate) async fn roles_of(account: &[u8]) -> Vec<PvString> {
    super::osd_get_roles(account)
}

#[cfg(local_account_db)]
mod lookups {
    use std::collections::BTreeMap;
    use std::panic::AssertUnwindSafe;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex, MutexGuard, Weak};

    use epics_base_rs::runtime::background::facility::contain;
    use epics_base_rs::runtime::offload::{MAX_OFFLOAD_WORKERS, OffloadPool};
    use epics_base_rs::runtime::task::HELPER_BAND;
    use epics_base_rs::types::PvString;
    use tokio::sync::{Semaphore, watch};

    type Roles = Vec<PvString>;

    /// A lookup takes its slot before it goes to the pool, so the pool never
    /// queues one: what waits is the callers, and a caller that leaves takes
    /// its place with it.
    pub(super) struct Lookups {
        lookup: fn(&[u8]) -> Roles,
        pool: OffloadPool,
        slots: Semaphore,
        /// The accounts being asked about, each held by its callers and its
        /// lookup alone.
        asked: Mutex<BTreeMap<Vec<u8>, Weak<Ask>>>,
    }

    struct Ask {
        of: &'static Lookups,
        account: Vec<u8>,
        /// Set by the one caller that sends the lookup off.
        sent: AtomicBool,
        answer: watch::Sender<Option<Roles>>,
    }

    impl Lookups {
        pub(super) const fn new(lookup: fn(&[u8]) -> Roles) -> Self {
            Self {
                lookup,
                pool: OffloadPool::new("pvaRoles", HELPER_BAND),
                slots: Semaphore::const_new(MAX_OFFLOAD_WORKERS),
                asked: Mutex::new(BTreeMap::new()),
            }
        }

        pub(super) async fn roles_of(&'static self, account: &[u8]) -> Roles {
            let ask = self.ask(account);
            let slot = tokio::select! {
                biased;
                roles = ask.answered() => return roles,
                slot = self.slots.acquire() => slot.expect("the slots are never closed"),
            };
            if ask.sent.swap(true, Ordering::Relaxed) {
                drop(slot);
            } else {
                let sent = ask.clone();
                let lookup = move || {
                    let account = &sent.account;
                    let roles = contain(AssertUnwindSafe(|| (self.lookup)(account)))
                        .unwrap_or_else(|_| vec![PvString::from(account.as_slice())]);
                    drop(slot);
                    sent.answer(roles);
                };
                if let Err(e) = self.pool.spawn(lookup) {
                    tracing::warn!(error = %e, "no thread to look up an account's roles on");
                    ask.answer(vec![PvString::from(account)]);
                }
            }
            ask.answered().await
        }

        fn ask(&'static self, account: &[u8]) -> Arc<Ask> {
            let mut asked = self.asked();
            if let Some(ask) = asked.get(account).and_then(Weak::upgrade) {
                return ask;
            }
            let ask = Arc::new(Ask {
                of: self,
                account: account.to_vec(),
                sent: AtomicBool::new(false),
                answer: watch::Sender::new(None),
            });
            asked.insert(account.to_vec(), Arc::downgrade(&ask));
            ask
        }

        fn asked(&self) -> MutexGuard<'_, BTreeMap<Vec<u8>, Weak<Ask>>> {
            self.asked.lock().unwrap_or_else(|e| e.into_inner())
        }
    }

    impl Ask {
        async fn answered(&self) -> Roles {
            let mut answer = self.answer.subscribe();
            let roles = answer.wait_for(Option::is_some).await;
            let roles = roles.expect("`self` holds the sender");
            roles.clone().expect("waited for")
        }

        /// Whoever asks from here on asks the database again.
        fn answer(&self, roles: Roles) {
            self.leave();
            self.answer.send_replace(Some(roles));
        }

        fn leave(&self) {
            let mut asked = self.of.asked();
            if asked
                .get(&self.account)
                .is_some_and(|ask| std::ptr::eq(ask.as_ptr(), self))
            {
                asked.remove(&self.account);
            }
        }
    }

    impl Drop for Ask {
        fn drop(&mut self) {
            self.leave();
        }
    }

    #[cfg(test)]
    mod tests {
        use std::future::Future;
        use std::pin::Pin;
        use std::sync::Condvar;
        use std::sync::atomic::AtomicUsize;

        use futures_util::FutureExt;

        use super::*;

        /// A database whose lookups last until it opens.
        struct Db {
            open: Mutex<bool>,
            opened: Condvar,
            running: AtomicUsize,
            most: AtomicUsize,
            lookups: AtomicUsize,
        }

        impl Db {
            const fn new() -> Self {
                Self {
                    open: Mutex::new(false),
                    opened: Condvar::new(),
                    running: AtomicUsize::new(0),
                    most: AtomicUsize::new(0),
                    lookups: AtomicUsize::new(0),
                }
            }

            fn lookup(&self, account: &[u8]) -> Roles {
                self.lookups.fetch_add(1, Ordering::SeqCst);
                let running = self.running.fetch_add(1, Ordering::SeqCst) + 1;
                self.most.fetch_max(running, Ordering::SeqCst);
                let open = self.open.lock().unwrap();
                drop(self.opened.wait_while(open, |open| !*open).unwrap());
                self.running.fetch_sub(1, Ordering::SeqCst);
                [b"group of ", account]
                    .map(PvString::from)
                    .into_iter()
                    .collect()
            }

            fn open(&self) {
                *self.open.lock().unwrap() = true;
                self.opened.notify_all();
            }
        }

        type Asking = Pin<Box<dyn Future<Output = Roles> + Send>>;

        /// A caller as far as it gets without waiting.
        fn ask(of: &'static Lookups, account: &str) -> Asking {
            let account = account.as_bytes().to_vec();
            let mut asking: Asking = Box::pin(async move { of.roles_of(&account).await });
            assert!((&mut asking).now_or_never().is_none());
            asking
        }

        fn answer_of(account: &str) -> Roles {
            vec!["group of ".into(), account.into()]
        }

        fn nothing_is_left(of: &'static Lookups) {
            assert_eq!(of.asked().len(), 0);
            assert_eq!(of.slots.available_permits(), MAX_OFFLOAD_WORKERS);
            assert_eq!(of.pool.queue_depth().0, 0);
        }

        /// However many ask, at most [`MAX_OFFLOAD_WORKERS`] lookups run, the
        /// pool queues none, and every caller is answered for its account.
        #[epics_macros_rs::epics_test]
        async fn a_crowd_takes_the_slots_and_no_more() {
            static DB: Db = Db::new();
            static OF: Lookups = Lookups::new(|account| DB.lookup(account));
            let accounts: Vec<String> = (0..5 * MAX_OFFLOAD_WORKERS)
                .map(|n| format!("crowd{n}"))
                .collect();
            let asking: Vec<_> = accounts.iter().map(|a| ask(&OF, a)).collect();
            assert_eq!(OF.slots.available_permits(), 0);
            assert!(OF.pool.worker_count() <= MAX_OFFLOAD_WORKERS);
            assert_eq!(OF.asked().len(), accounts.len());
            DB.open();
            let answers = futures_util::future::join_all(asking).await;
            for (account, roles) in accounts.iter().zip(answers) {
                assert_eq!(roles, answer_of(account));
            }
            assert!(DB.most.load(Ordering::SeqCst) <= MAX_OFFLOAD_WORKERS);
            assert_eq!(DB.lookups.load(Ordering::SeqCst), accounts.len());
            nothing_is_left(&OF);
        }

        /// One account many ask for is looked up once at a time, also when
        /// the caller that sent the lookup off leaves; who asks after the
        /// answer has it looked up again.
        #[epics_macros_rs::epics_test]
        async fn one_account_is_looked_up_once_at_a_time() {
            static DB: Db = Db::new();
            static OF: Lookups = Lookups::new(|account| DB.lookup(account));
            let first = ask(&OF, "same");
            let others: Vec<_> = (0..20).map(|_| ask(&OF, "same")).collect();
            drop(first);
            let late = ask(&OF, "same");
            assert_eq!(OF.slots.available_permits(), MAX_OFFLOAD_WORKERS - 1);
            DB.open();
            for roles in futures_util::future::join_all(others).await {
                assert_eq!(roles, answer_of("same"));
            }
            assert_eq!(late.await, answer_of("same"));
            assert_eq!(DB.lookups.load(Ordering::SeqCst), 1);
            assert_eq!(OF.roles_of(b"same").await, answer_of("same"));
            assert_eq!(DB.lookups.load(Ordering::SeqCst), 2);
            nothing_is_left(&OF);
        }

        /// Callers that leave while they wait take their accounts with them,
        /// and no lookup is made for them.
        #[epics_macros_rs::epics_test]
        async fn callers_that_leave_leave_nothing() {
            static DB: Db = Db::new();
            static OF: Lookups = Lookups::new(|account| DB.lookup(account));
            let held: Vec<_> = (0..MAX_OFFLOAD_WORKERS)
                .map(|n| ask(&OF, &format!("held{n}")))
                .collect();
            for n in 0..100 {
                drop(ask(&OF, &format!("gone{n}")));
            }
            assert_eq!(OF.asked().len(), MAX_OFFLOAD_WORKERS);
            let last = ask(&OF, "last");
            DB.open();
            futures_util::future::join_all(held).await;
            assert_eq!(last.await, answer_of("last"));
            assert_eq!(DB.lookups.load(Ordering::SeqCst), MAX_OFFLOAD_WORKERS + 1);
            nothing_is_left(&OF);
        }

        /// A lookup that fails answers with the account alone, and gives its
        /// slot back.
        #[epics_macros_rs::epics_test]
        async fn a_failed_lookup_is_the_account_alone() {
            static OF: Lookups = Lookups::new(|_| panic!("the lookup fails"));
            for _ in 0..2 * MAX_OFFLOAD_WORKERS {
                assert_eq!(OF.roles_of(b"fails").await, vec![PvString::from("fails")]);
            }
            nothing_is_left(&OF);
        }

        /// Every client that connects waits for its roles.
        #[cfg(all(tokio_backend, target_os = "linux"))]
        #[test]
        fn a_lookup_runs_above_the_workers() {
            use epics_base_rs::runtime::task::{
                current_thread_id, ioc_runtime_builder, thread_by_id,
            };
            fn band() -> u32 {
                let row = thread_by_id(current_thread_id());
                row.expect("the thread is listed").epics_priority()
            }
            static OF: Lookups = Lookups::new(|_| vec![band().to_string().into()]);
            let rt = ioc_runtime_builder().worker_threads(1).build().unwrap();
            let asked = rt.spawn(async { (band(), OF.roles_of(b"op").await) });
            let (workers, lookup) = rt.block_on(asked).unwrap();
            let lookup: u32 = lookup[0].to_string().parse().unwrap();
            assert!(lookup > workers, "at {lookup}, the workers at {workers}");
        }
    }
}
