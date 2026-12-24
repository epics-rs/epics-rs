use asyn_rs::error::AsynError;

/// Error type for areaDetector operations.
#[derive(Debug, thiserror::Error)]
pub enum ADError {
    #[error("invalid dimensions: {0}")]
    InvalidDimensions(String),

    #[error("buffer size mismatch: expected {expected}, actual {actual}")]
    BufferSizeMismatch { expected: usize, actual: usize },

    #[error("data type mismatch: expected {expected:?}, actual {actual:?}")]
    DataTypeMismatch {
        expected: super::ndarray::NDDataType,
        actual: super::ndarray::NDDataType,
    },

    #[error("pool exhausted: {0} bytes requested, {1} bytes limit")]
    PoolExhausted(usize, usize),

    /// The system refused the memory, or no size can say it: `0` is the
    /// bytes asked for, as a product.
    #[error("no memory for {0} bytes")]
    OutOfMemory(String),

    #[error("unsupported conversion: {0}")]
    UnsupportedConversion(String),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("asyn error: {0}")]
    Asyn(#[from] AsynError),

    /// A failure C reports itself: `lines` are what it prints, in order, and
    /// `message` is what it leaves in `NDFileWriteMessage`. `cause` is what
    /// the file library said that no line states, which C's library prints
    /// to stderr itself.
    #[error("{message}")]
    Reported {
        lines: Vec<String>,
        message: String,
        cause: Option<String>,
    },

    /// A writer call after which C's writer has dropped the capture itself,
    /// setting NDFileCapture and NDWriteFile to 0, and holds no open file, so
    /// no `closeFileBase` follows (NDFileHDF5.cpp:192-203, :1519-1557).
    #[error("{0}")]
    Aborted(Box<ADError>),
}

impl ADError {
    /// The console lines C prints for this failure; none unless `Reported`.
    pub fn lines(&self) -> &[String] {
        match self {
            Self::Reported { lines, .. } => lines,
            Self::Aborted(e) => e.lines(),
            _ => &[],
        }
    }

    /// What no line of [`ADError::lines`] says about this failure: a
    /// reported failure's `cause`, or the whole of any other.
    pub fn unstated(&self) -> Option<String> {
        match self {
            Self::Reported { cause, .. } => cause.clone(),
            Self::Aborted(e) => e.unstated(),
            e => Some(e.to_string()),
        }
    }

    pub fn is_aborted(&self) -> bool {
        matches!(self, Self::Aborted(_))
    }

    /// The same failure with its lines dropped, once they have been printed.
    pub fn without_lines(self) -> Self {
        match self {
            Self::Reported { message, cause, .. } => Self::Reported {
                lines: Vec::new(),
                message,
                cause,
            },
            Self::Aborted(e) => Self::Aborted(Box::new(e.without_lines())),
            e => e,
        }
    }
}

pub type ADResult<T> = Result<T, ADError>;
