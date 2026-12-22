//! Who a client logs in as: the one place that decides how its circuits, those
//! to name servers included, answer CONNECTION_VALIDATION and whether they
//! present its TLS certificate.

use epics_base_rs::types::PvString;

use super::context::AssertedIdentity;
use super::transport::without_certificate;
use crate::auth::ClientTls;

/// What the `ca` method carries.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Account {
    pub(super) user: PvString,
    pub(super) host: PvString,
}

#[derive(Debug, Clone)]
pub(super) enum Login {
    /// As itself.
    Own(Account),
    /// As a user somebody else vouches for.
    Asserted(Account, AssertedIdentity),
    /// As nobody, for a user who has no account.
    Anonymous(AssertedIdentity),
}

/// A CONNECTION_VALIDATION answer: the method and what goes with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Credential<'a> {
    Ca(&'a Account),
    Anonymous,
}

impl Credential<'_> {
    pub(super) fn method(&self) -> &'static str {
        match self {
            Self::Ca(_) => "ca",
            Self::Anonymous => "anonymous",
        }
    }
}

impl Login {
    pub(super) fn own(user: impl Into<PvString>, host: impl Into<PvString>) -> Self {
        Self::Own(Account {
            user: user.into(),
            host: host.into(),
        })
    }

    fn account(&self) -> Option<&Account> {
        match self {
            Self::Own(account) | Self::Asserted(account, _) => Some(account),
            Self::Anonymous(_) => None,
        }
    }

    pub(super) fn account_mut(&mut self) -> Option<&mut Account> {
        match self {
            Self::Own(account) | Self::Asserted(account, _) => Some(account),
            Self::Anonymous(_) => None,
        }
    }

    pub(super) fn asserted(&self) -> Option<&AssertedIdentity> {
        match self {
            Self::Own(_) => None,
            Self::Asserted(_, by) | Self::Anonymous(by) => Some(by),
        }
    }

    /// This login, vouched for by `by`.
    pub(super) fn asserted_by(self, by: AssertedIdentity) -> Self {
        match self {
            Self::Own(account) | Self::Asserted(account, _) => Self::Asserted(account, by),
            Self::Anonymous(_) => Self::Anonymous(by),
        }
    }

    /// The answer to a server offering `methods`: `ca` before `anonymous`, as
    /// pvxs selects (clientconn.cpp:235-243). `None` when it offers nothing
    /// this login uses, which pvxs answers with an `anonymous` that was not
    /// offered (clientconn.cpp:252-258).
    pub(super) fn credential(&self, methods: &[String]) -> Option<Credential<'_>> {
        let offers = |method: &str| methods.iter().any(|m| m == method);
        match self.account() {
            Some(account) if offers("ca") => Some(Credential::Ca(account)),
            _ => offers("anonymous").then_some(Credential::Anonymous),
        }
    }

    /// What a client configured with `tls` does about TLS under this login. A
    /// server takes a certificate's name over the login, so only a client that
    /// is itself presents one.
    pub(super) fn tls(&self, tls: ClientTls) -> ClientTls {
        match self {
            Self::Own(_) => tls,
            Self::Asserted(..) | Self::Anonymous(_) => without_certificate(&tls),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn by() -> AssertedIdentity {
        AssertedIdentity {
            downstream_method: "x509".into(),
            downstream_authority: "Site CA".into(),
        }
    }

    #[test]
    fn a_login_with_an_account_takes_ca_and_an_anonymous_one_never_does() {
        let own = Login::own("op", "box");
        let asserted = own.clone().asserted_by(by());
        let anonymous = Login::Anonymous(by());
        let answer = |login: &Login, methods: &[&str]| {
            let methods: Vec<String> = methods.iter().map(|m| m.to_string()).collect();
            login.credential(&methods).map(|c| c.method())
        };
        for (offered, account, nobody) in [
            (&["anonymous", "ca"][..], Some("ca"), Some("anonymous")),
            (&["ca", "anonymous"], Some("ca"), Some("anonymous")),
            (&["ca"], Some("ca"), None),
            (&["anonymous"], Some("anonymous"), Some("anonymous")),
            (&["x509"], None, None),
            (&[], None, None),
        ] {
            assert_eq!(answer(&own, offered), account, "{offered:?}");
            assert_eq!(answer(&asserted, offered), account, "{offered:?}");
            assert_eq!(answer(&anonymous, offered), nobody, "{offered:?}");
        }
    }
}
