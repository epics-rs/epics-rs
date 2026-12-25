use epics_libcom_rs::cfmt::CFloat;

use crate::flags::{MotorDir, MotorError};

/// Convert dial position to user position.
/// user = dir.sign() * dial + off
pub fn dial_to_user(dial: f64, dir: MotorDir, off: f64) -> f64 {
    dir.sign() * dial + off
}

/// Convert user position to dial position.
/// dial = (user - off) * dir.sign()
pub fn user_to_dial(user: f64, dir: MotorDir, off: f64) -> f64 {
    (user - off) * dir.sign()
}

/// Convert dial position to raw steps.
/// raw = round(dial / mres), stored as C's DBF_LONG (`epicsInt32`).
pub fn dial_to_raw(dial: f64, mres: f64) -> Result<i32, MotorError> {
    if mres == 0.0 {
        return Err(MotorError::InvalidFieldValue("MRES cannot be zero".into()));
    }
    let raw = dial / mres;
    // A non-finite result (NaN dial, infinite ratio) would silently cast to
    // 0 or i64::MIN/MAX. Reject it so the caller does not corrupt RVAL.
    if !raw.is_finite() {
        return Err(MotorError::InvalidFieldValue(format!(
            "dial/mres is not finite (dial={}, mres={})",
            CFloat(dial).g(),
            CFloat(mres).g()
        )));
    }
    Ok(to_long(raw.round()))
}

/// Assign a rounded step count to a DBF_LONG field: C `NINT` yields a
/// `long` (motor.h:88) that the `epicsInt32` field assignment truncates.
pub fn to_long(v: f64) -> i32 {
    epics_base_rs::types::c_cast::f64_to_c_long(v) as i32
}

/// Convert raw steps to dial position.
/// dial = raw * mres
pub fn raw_to_dial(raw: i32, mres: f64) -> f64 {
    raw as f64 * mres
}

/// Translate dial limits to user limits — C `set_userlimits`
/// (motorRecord.cc:4334-4348). DIR=Neg cross-maps the pair: the user
/// high limit comes from the dial LOW limit (`hlm = -dllm + off`) and
/// vice versa. An inverted pair is carried through as written, never
/// re-ordered — C blocks all moves on it via LVIO instead.
pub fn dial_limits_to_user(dhlm: f64, dllm: f64, dir: MotorDir, off: f64) -> (f64, f64) {
    if dir == MotorDir::POS {
        (dhlm + off, dllm + off)
    } else {
        (-dllm + off, -dhlm + off)
    }
}

/// Calculate offset from user and dial values: off = user - dir.sign() * dial.
///
/// A C defect not copied: C stores this offset unchecked (motorRecord.cc
/// 2215, 2777, 3796-3798), so a NaN or infinite VAL or DVAL leaves OFF, RBV
/// and the user limits non-finite. An offset that is not finite is None;
/// OFF is never stored non-finite.
pub fn calc_offset(user: f64, dial: f64, dir: MotorDir) -> Option<f64> {
    Some(user - dir.sign() * dial).filter(|off| off.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dial_to_raw_names_a_non_finite_dial_in_c_spelling() {
        let Err(MotorError::InvalidFieldValue(msg)) = dial_to_raw(f64::NAN, 1e-5) else {
            panic!("a NaN dial is refused");
        };
        assert_eq!(msg, "dial/mres is not finite (dial=nan, mres=1e-05)");
    }

    #[test]
    fn test_dial_to_user_pos_no_off() {
        assert_eq!(dial_to_user(10.0, MotorDir::POS, 0.0), 10.0);
    }

    #[test]
    fn test_dial_to_user_neg_no_off() {
        assert_eq!(dial_to_user(10.0, MotorDir::NEG, 0.0), -10.0);
    }

    #[test]
    fn test_dial_to_user_pos_with_off() {
        assert_eq!(dial_to_user(10.0, MotorDir::POS, 5.0), 15.0);
    }

    #[test]
    fn test_dial_to_user_neg_with_off() {
        assert_eq!(dial_to_user(10.0, MotorDir::NEG, 5.0), -5.0);
    }

    #[test]
    fn test_user_to_dial_pos_no_off() {
        assert_eq!(user_to_dial(10.0, MotorDir::POS, 0.0), 10.0);
    }

    #[test]
    fn test_user_to_dial_neg_no_off() {
        assert_eq!(user_to_dial(-10.0, MotorDir::NEG, 0.0), 10.0);
    }

    #[test]
    fn test_user_to_dial_pos_with_off() {
        assert_eq!(user_to_dial(15.0, MotorDir::POS, 5.0), 10.0);
    }

    #[test]
    fn test_user_to_dial_neg_with_off() {
        assert_eq!(user_to_dial(-5.0, MotorDir::NEG, 5.0), 10.0);
    }

    #[test]
    fn test_dial_to_raw_positive_mres() {
        assert_eq!(dial_to_raw(10.0, 0.01).unwrap(), 1000);
    }

    #[test]
    fn test_dial_to_raw_negative_mres() {
        assert_eq!(dial_to_raw(10.0, -0.01).unwrap(), -1000);
    }

    #[test]
    fn test_dial_to_raw_zero_mres() {
        assert!(dial_to_raw(10.0, 0.0).is_err());
    }

    #[test]
    fn test_dial_to_raw_rejects_non_finite() {
        // NaN/Inf must error, not silently cast to 0 or i64 saturation.
        assert!(dial_to_raw(f64::NAN, 0.01).is_err());
        assert!(dial_to_raw(f64::INFINITY, 0.01).is_err());
        assert!(dial_to_raw(f64::NEG_INFINITY, 0.01).is_err());
    }

    #[test]
    fn test_dial_to_raw_rounding() {
        assert_eq!(dial_to_raw(0.005, 0.01).unwrap(), 1); // 0.5 rounds to 1
        assert_eq!(dial_to_raw(0.004, 0.01).unwrap(), 0); // 0.4 rounds to 0
    }

    // C set_userlimits (motorRecord.cc:4336-4340): DIR=Pos maps each
    // dial limit straight across.
    #[test]
    fn test_dial_limits_to_user_pos() {
        let (hlm, llm) = dial_limits_to_user(100.0, -50.0, MotorDir::POS, 10.0);
        assert_eq!(hlm, 110.0);
        assert_eq!(llm, -40.0);
    }

    // C set_userlimits (motorRecord.cc:4341-4345): DIR=Neg cross-maps —
    // hlm = -dllm + off, llm = -dhlm + off.
    #[test]
    fn test_dial_limits_to_user_neg_cross_maps() {
        let (hlm, llm) = dial_limits_to_user(100.0, -50.0, MotorDir::NEG, 10.0);
        assert_eq!(hlm, 60.0); // -(-50) + 10
        assert_eq!(llm, -90.0); // -(100) + 10
    }

    // An inverted dial pair stays inverted in user coordinates — C never
    // re-orders limits; LVIO blocks moves instead.
    #[test]
    fn test_dial_limits_to_user_preserves_inverted_pair() {
        let (hlm, llm) = dial_limits_to_user(-20.0, -10.0, MotorDir::POS, 0.0);
        assert_eq!(hlm, -20.0);
        assert_eq!(llm, -10.0);
        assert!(hlm < llm, "inverted pair must be carried through");
    }
}
