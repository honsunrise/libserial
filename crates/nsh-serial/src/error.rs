//! Error re-exports and Native Shell (`JsError`) error-code mapping for `nsh-serial`.

pub use libserial::error::SerialError;
use nsh_core::element::{JsError, io_code};

/// Maps a [`SerialError`] to a Native Shell [`JsError`] with stable error codes.
pub fn serial_error_to_js(err: SerialError) -> JsError {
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
        other => JsError::Error(other.to_string()),
    }
}
