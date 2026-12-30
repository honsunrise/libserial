//! Error types for `libserial`.

use std::fmt;

/// Error returned by `libserial` configuration, authorization, and I/O operations.
#[derive(Debug)]
#[non_exhaustive]
pub enum SerialError {
    /// Access policy rejected the serial port operation.
    AccessDenied {
        /// Capability domain (for example `"fs"` or `"application"`).
        permission: &'static str,
        /// Port path or operation.
        resource: String,
        /// Human-readable reason.
        message: String,
    },
    /// Invalid port path or malformed argument.
    InvalidInput(String),
    /// Out-of-range serial parameter (for example `baudRate == 0`, `dataBits`, `stopBits`).
    Range(String),
    /// Port has already been closed.
    Closed(String),
    /// Port is busy with a conflicting concurrent operation.
    Busy(String),
    /// Underlying OS I/O error.
    Io(std::io::Error),
    /// Error returned by the `serialport` backend.
    Backend(serialport::Error),
}

impl fmt::Display for SerialError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AccessDenied { message, .. }
            | Self::InvalidInput(message)
            | Self::Range(message)
            | Self::Closed(message)
            | Self::Busy(message) => f.write_str(message),
            Self::Io(err) => fmt::Display::fmt(err, f),
            Self::Backend(err) => fmt::Display::fmt(err, f),
        }
    }
}

impl std::error::Error for SerialError {}

impl From<std::io::Error> for SerialError {
    fn from(err: std::io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<serialport::Error> for SerialError {
    fn from(err: serialport::Error) -> Self {
        Self::Backend(err)
    }
}
