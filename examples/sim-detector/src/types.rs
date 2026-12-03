/// Simulation mode for image generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum SimMode {
    LinearRamp = 0,
    Peaks = 1,
    Sine = 2,
    OffsetNoise = 3,
}

impl SimMode {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::LinearRamp,
            1 => Self::Peaks,
            2 => Self::Sine,
            3 => Self::OffsetNoise,
            _ => Self::LinearRamp,
        }
    }
}

/// Operation to combine sine waves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum SineOperation {
    Add = 0,
    Multiply = 1,
}

impl SineOperation {
    pub fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Multiply,
            _ => Self::Add,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sim_mode_roundtrip() {
        for v in 0..4 {
            let mode = SimMode::from_i32(v);
            assert_eq!(mode as i32, v);
        }
    }

    #[test]
    fn test_sine_operation_roundtrip() {
        assert_eq!(SineOperation::from_i32(0), SineOperation::Add);
        assert_eq!(SineOperation::from_i32(1), SineOperation::Multiply);
    }
}
