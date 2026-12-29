//! Error types and stable error codes for `nsh-serial`.

use std::fmt;

use nsh_core::element::{JsError, io_code};

/// Error returned by `nsh-serial` configuration, authorization, and I/O operations.
#[derive(Debug)]
#[non_exhaustive]
pub enum SerialError {
    /// Capability check rejected the serial port access.
    AccessDenied {
        /// Capability domain (`"fs"` or `"application"`).
        permission: &'static str,
        /// Port path or operation.
        resource: String,
        /// Human-readable reason.
        message: String,
    },
    /// Invalid port path or malformed argument.
    InvalidInput(String),
    /// Out-of-range serial parameter (e.g. `baudRate == 0`, `dataBits`, `stopBits`).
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

impl From<SerialError> for JsError {
    fn from(err: SerialError) -> Self {
        match err {
            SerialError::AccessDenied {
                permission,
                resource,
                message,
            } => JsError::access_denied(message, permission, resource),
            SerialError::InvalidInput(message) => JsError::Type(message).with_code("EINVAL"),
            SerialError::Range(message) => JsError::Range(message).with_code("EINVAL"),
            SerialError::Closed(message) => JsError::Error(message).with_code("ERR_SERIAL_CLOSED"),
            SerialError::Busy(message) => JsError::Error(message).with_code("EBUSY"),
            SerialError::Io(io_err) => JsError::from(io_err),
            SerialError::Backend(sp_err) => {
                let message = sp_err.description.clone();
                match sp_err.kind {
                    serialport::ErrorKind::NoDevice => JsError::Error(message).with_code("ENOENT"),
                    serialport::ErrorKind::InvalidInput => JsError::Type(message).with_code("EINVAL"),
                    serialport::ErrorKind::Io(kind) => {
                        let synth = std::io::Error::new(kind, message.clone());
                        match io_code(&synth) {
                            Some(code) => JsError::Error(message).with_code(code),
                            None => JsError::Error(message),
                        }
                    },
                    serialport::ErrorKind::Unknown => JsError::Error(message),
                }
            },
        }
    }
}
