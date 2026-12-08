use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErrorKind {
    Input,
    Feature,
    Worker,
}

#[derive(Debug)]
pub struct DriverError {
    pub kind: ErrorKind,
    message: String,
}

impl DriverError {
    pub fn input(message: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Input,
            message: message.into(),
        }
    }

    pub fn feature(message: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Feature,
            message: message.into(),
        }
    }

    pub fn worker(message: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Worker,
            message: message.into(),
        }
    }

    pub fn exit_code(&self) -> u8 {
        match self.kind {
            ErrorKind::Input => 3,
            ErrorKind::Feature => 2,
            ErrorKind::Worker => 4,
        }
    }
}

impl fmt::Display for DriverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for DriverError {}

impl From<std::io::Error> for DriverError {
    fn from(error: std::io::Error) -> Self {
        Self::input(error.to_string())
    }
}

impl From<serde_json::Error> for DriverError {
    fn from(error: serde_json::Error) -> Self {
        Self::input(error.to_string())
    }
}

pub type Result<T> = std::result::Result<T, DriverError>;
