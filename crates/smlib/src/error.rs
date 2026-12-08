use std::ffi::CStr;
use std::fmt;

/// Numeric status code returned by SMLib / `smlib-sys`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SmStatus {
    Success,
    GenericError,
    OutOfMemory,
    Unknown,
    Fatal,
    AssertFailure,
    NullPointer,
    InvalidInput,
    OutsideOfDomain,
    NotWithinTolerance,
    NotConverging,
    AxisInsideFace,
    BadIntersections,
    BadCoincidentVertices,
    BadSurfacePoint,
    BadTangentDrop,
    DegenerateSurface,
    BadFindDegenParam,
    MethodFailureQuitting,
    NotYetHealFace,
    TessFailFace,
    CppException,
    NotInitialized,
    Other(i32),
}

impl SmStatus {
    pub fn from_raw(code: i32) -> Self {
        match code {
            1000 => Self::Success,
            1001 => Self::GenericError,
            1002 => Self::OutOfMemory,
            1003 => Self::Unknown,
            1004 => Self::Fatal,
            1005 => Self::AssertFailure,
            1006 => Self::NullPointer,
            1007 => Self::InvalidInput,
            1020 => Self::OutsideOfDomain,
            1021 => Self::NotWithinTolerance,
            1022 => Self::NotConverging,
            1025 => Self::AxisInsideFace,
            1027 => Self::BadIntersections,
            1028 => Self::BadCoincidentVertices,
            1030 => Self::BadSurfacePoint,
            1032 => Self::BadTangentDrop,
            1034 => Self::DegenerateSurface,
            1036 => Self::BadFindDegenParam,
            1038 => Self::MethodFailureQuitting,
            1040 => Self::NotYetHealFace,
            1041 => Self::TessFailFace,
            -1000 => Self::CppException,
            -1001 => Self::NotInitialized,
            other => Self::Other(other),
        }
    }

    pub fn raw_code(self) -> i32 {
        match self {
            Self::Success => 1000,
            Self::GenericError => 1001,
            Self::OutOfMemory => 1002,
            Self::Unknown => 1003,
            Self::Fatal => 1004,
            Self::AssertFailure => 1005,
            Self::NullPointer => 1006,
            Self::InvalidInput => 1007,
            Self::OutsideOfDomain => 1020,
            Self::NotWithinTolerance => 1021,
            Self::NotConverging => 1022,
            Self::AxisInsideFace => 1025,
            Self::BadIntersections => 1027,
            Self::BadCoincidentVertices => 1028,
            Self::BadSurfacePoint => 1030,
            Self::BadTangentDrop => 1032,
            Self::DegenerateSurface => 1034,
            Self::BadFindDegenParam => 1036,
            Self::MethodFailureQuitting => 1038,
            Self::NotYetHealFace => 1040,
            Self::TessFailFace => 1041,
            Self::CppException => -1000,
            Self::NotInitialized => -1001,
            Self::Other(code) => code,
        }
    }
}

/// Error returned by safe SMLib wrappers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SmError {
    pub status: SmStatus,
    pub message: String,
}

impl SmError {
    pub fn new(status: SmStatus, message: impl Into<String>) -> Self {
        Self {
            status,
            message: message.into(),
        }
    }
}

impl fmt::Display for SmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.message.is_empty() {
            write!(
                f,
                "SMLib error {:?} ({})",
                self.status,
                self.status.raw_code()
            )
        } else {
            write!(f, "{}", self.message)
        }
    }
}

impl std::error::Error for SmError {}

pub type Result<T> = std::result::Result<T, SmError>;

pub(crate) fn check_status(code: i32) -> Result<()> {
    if code == smlib_sys::SM_SHIM_SUCCESS {
        return Ok(());
    }
    let msg = unsafe {
        let ptr = smlib_sys::sm_last_error_message();
        if ptr.is_null() {
            String::new()
        } else {
            CStr::from_ptr(ptr).to_string_lossy().into_owned()
        }
    };
    Err(SmError::new(SmStatus::from_raw(code), msg))
}
