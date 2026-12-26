//! The one value a put to a drive field, or DOL, leaves waiting for do_work.
//!
//! Its number, SET and FOFF are taken with the put. C goes by the fields that
//! differ from their lasts and by what SET and FOFF are when it gets to them
//! (2163-2263), so it loads a target as the position, moves the axis to a
//! position, and loses a second put to the first.

/// What gives a target. The relative fields count from the target put last and
/// become [`Drive::Val`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Drive {
    Val,
    Dval,
    Rval,
    /// The VAL its source gave.
    Dol,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Order {
    /// To go to. `at_rest`: put with MOVN 0, where C starts the move at once,
    /// and no motion has been sent since. `held`: put under a Pause, for Go to
    /// serve, which may send a home or a jog first.
    Target {
        dial: f64,
        from: Drive,
        at_rest: bool,
        held: bool,
        again: Again,
    },
    /// VAL put in SET mode with a variable offset: it names the position that
    /// waits, else the place, and no command goes out for it.
    Name { val: f64, waits: Option<Position> },
    /// To load.
    Position(Position),
    /// do_work chooses among the fields, as OMSL may come later in the file.
    Restored(Restored),
}

/// The target the record stood at, put with no other since. C drops it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Again {
    No,
    /// A home ends it (2241).
    AtRest,
    /// So does the motion that goes there, with its settle delay (1054-1073).
    OnTheWay,
}

/// Where the axis is said to be. `val` is the VAL put with it: without one, a
/// frozen offset gives it, and a variable one keeps the VAL there is at the
/// load.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Position {
    pub dial: f64,
    pub val: Option<f64>,
    pub frozen: bool,
}

/// The drive fields a restore after init has changed, and the mode it leaves.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Restored {
    pub val: bool,
    pub dval: bool,
    pub rval: bool,
    pub set: bool,
    pub frozen: bool,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Asked {
    /// What was put last.
    order: Option<Order>,
    /// The target the limits admitted last while a motion kept it waiting:
    /// what a put refused after it goes back to once that motion is given up.
    admitted: Option<f64>,
}

impl Asked {
    pub(crate) fn get(&self) -> Option<Order> {
        self.order
    }

    pub(crate) fn admitted(&self) -> Option<f64> {
        self.admitted
    }

    pub(crate) fn admit(&mut self, target: Option<f64>) {
        self.admitted = target;
    }

    pub(crate) fn is_none(&self) -> bool {
        self.order.is_none()
    }

    pub(crate) fn is_some(&self) -> bool {
        self.order.is_some()
    }

    /// Whether what waits redefines the position and moves nothing.
    pub(crate) fn is_position(&self) -> bool {
        match self.order {
            Some(Order::Name { .. } | Order::Position(_)) => true,
            Some(Order::Restored(restored)) => restored.set,
            Some(Order::Target { .. }) | None => false,
        }
    }

    pub(crate) fn dial(&self) -> Option<f64> {
        match self.order? {
            Order::Target { dial, .. } => Some(dial),
            _ => self.position().map(|p| p.dial),
        }
    }

    /// The position that waits for its load.
    pub(crate) fn position(&self) -> Option<Position> {
        match self.order? {
            Order::Position(position) => Some(position),
            Order::Name { waits, .. } => waits,
            Order::Target { .. } | Order::Restored(_) => None,
        }
    }

    /// A newer one replaces the one that waits. A position ends every target.
    pub(crate) fn put(&mut self, order: Order) {
        self.order = Some(order);
        if !matches!(order, Order::Target { .. }) {
            self.admitted = None;
        }
    }

    pub(crate) fn motion_sent(&mut self) {
        if let Some(Order::Target { at_rest, .. }) = &mut self.order {
            *at_rest = false;
        }
    }

    pub(crate) fn end(&mut self) {
        *self = Self::default();
    }

    /// Out of reach of what the caller is about to store.
    #[must_use]
    pub(crate) fn set_aside(&mut self) -> Self {
        std::mem::take(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_position_ends_the_target_admitted_before_it_and_a_target_does_not() {
        let from = Drive::Dval;
        let position = Position {
            dial: 2.0,
            val: None,
            frozen: true,
        };
        let name = Order::Name {
            val: 2.0,
            waits: None,
        };
        for (order, admitted) in [
            (
                Order::Target {
                    dial: 2.0,
                    from,
                    at_rest: true,
                    held: false,
                    again: Again::No,
                },
                Some(1.0),
            ),
            (Order::Position(position), None),
            (name, None),
        ] {
            let mut asked = Asked::default();
            asked.put(Order::Target {
                dial: 1.0,
                from,
                at_rest: true,
                held: false,
                again: Again::No,
            });
            asked.admit(Some(1.0));
            asked.put(order);
            assert_eq!(asked.admitted(), admitted, "{order:?}");
            asked.end();
            assert!(asked.is_none() && asked.admitted().is_none());
        }
    }
}
