//! Native Shell capability authorization helpers and re-exports of [`libserial::port`] primitives.

use std::path::{Path, PathBuf};

pub use libserial::port::{
    CancellationToken, MAX_READ_CHUNK_SIZE, MAX_SERIAL_TIMEOUT, MAX_SUBSCRIBER_QUEUE_BYTES,
    MAX_SUBSCRIBER_QUEUED_CHUNKS, ReaderStopHandle, ReaderSubscription, SerialConnection, SerialStateHandle,
    ValidatedSerialConfig, canonical_windows_com_name, validate_open_config,
};
use nsh_core::access::FileRefusal;
use nsh_core::element::System;

use crate::error::SerialError;
use crate::nsh_api::{SerialFlowControl, SerialParity, SerialPortInfo};

#[cfg(any(windows, test))]
fn caps_allow_windows_com(caps: &nsh_core::access::Capabilities, canonical_device: &str) -> bool {
    caps.fs.write.iter().any(|entry| {
        canonical_windows_com_name(entry.trim())
            .is_some_and(|grant| grant.eq_ignore_ascii_case(canonical_device))
    })
}

/// Validates user-supplied serial parameters into a [`ValidatedSerialConfig`].
pub fn validate_serial_config(
    baud_rate: u32,
    data_bits: u16,
    parity: SerialParity,
    stop_bits: u16,
    flow_control: SerialFlowControl,
    timeout_ms: u32,
) -> Result<ValidatedSerialConfig, SerialError> {
    libserial::validate_serial_config(
        baud_rate,
        data_bits,
        parity.into(),
        stop_bits,
        flow_control.into(),
        timeout_ms,
    )
}

/// Authorizes serial device path access against `System` capabilities.
///
/// Uses `Access::authorize_file_with_paths` (rather than `System::readable_file`)
/// so character device nodes (such as `/dev/ttyUSB0` or paths under `/dev/pts`)
/// are permitted when covered by `capabilities.fs.write` path-root grants, while
/// symlink escapes are rejected. On Windows, canonical `COM<N>` identifiers
/// returned by `listPorts()` are normalized to `\\.\COM<N>` and authorized
/// against both declared and granted `fs.write` rules.
pub fn authorize_serial_path(path: &str, sys: &System) -> Result<PathBuf, SerialError> {
    if path.is_empty() || path.contains('\0') {
        return Err(SerialError::InvalidInput(
            "serial port path must be a non-empty string without NUL bytes".to_owned(),
        ));
    }

    #[cfg(windows)]
    if let Some(canonical_device) = canonical_windows_com_name(path) {
        if sys.access.is_unrestricted() {
            return Ok(PathBuf::from(canonical_device));
        }
        let declared_ok = caps_allow_windows_com(&sys.access.declared, &canonical_device);
        let granted_ok = sys
            .access
            .granted
            .as_ref()
            .is_none_or(|caps| caps_allow_windows_com(caps, &canonical_device));
        if declared_ok && granted_ok {
            return Ok(PathBuf::from(canonical_device));
        }
        return Err(SerialError::AccessDenied {
            permission: "fs",
            resource: path.to_owned(),
            message: format!(
                "nsh-serial access to '{path}' denied: device is not granted by capabilities.fs.write"
            ),
        });
    }

    if sys.access.is_unrestricted() {
        return Ok(PathBuf::from(path));
    }

    let data_dir = sys.data_dir.as_deref().unwrap_or_else(|| Path::new(""));

    match sys
        .access
        .authorize_file_with_paths(Path::new(path), data_dir, &sys.paths, true)
    {
        Ok(resolved) => Ok(resolved),
        Err(FileRefusal::NotGranted(reason)) => Err(SerialError::AccessDenied {
            permission: "fs",
            resource: path.to_owned(),
            message: format!(
                "nsh-serial access to '{path}' denied: {reason} (add path to capabilities.fs.write)"
            ),
        }),
        Err(FileRefusal::Invalid(reason)) => Err(SerialError::InvalidInput(reason)),
        Err(other) => Err(SerialError::AccessDenied {
            permission: "fs",
            resource: path.to_owned(),
            message: format!("nsh-serial access to '{path}' refused: {other:?}"),
        }),
    }
}

/// Authorizes serial port enumeration against `System` capabilities.
pub fn authorize_list_ports(sys: &System) -> Result<(), SerialError> {
    if sys.access.is_unrestricted() || sys.access.allows_application() {
        return Ok(());
    }
    Err(SerialError::AccessDenied {
        permission: "application",
        resource: "serial:list".to_owned(),
        message: "nsh-serial.listPorts() is not granted by app capabilities".to_owned(),
    })
}

/// Enumerates available serial ports on the host OS after enforcing `System` capabilities.
pub fn enumerate_ports(sys: &System) -> Result<Vec<SerialPortInfo>, SerialError> {
    authorize_list_ports(sys)?;
    let ports = libserial::enumerate_ports()?;
    Ok(ports.into_iter().map(Into::into).collect())
}

/// Authorizes `path` against `sys` capabilities and opens a [`SerialConnection`].
pub fn open_authorized_connection(
    path: &str,
    config: ValidatedSerialConfig,
    sys: &System,
) -> Result<SerialConnection, SerialError> {
    validate_open_config(&config)?;
    let authorized_path = authorize_serial_path(path, sys)?;
    let path_str = authorized_path.to_str().ok_or_else(|| {
        SerialError::InvalidInput("resolved serial device path contains non-UTF-8 bytes".to_owned())
    })?;
    SerialConnection::open(path_str, config)
}

#[cfg(test)]
mod tests {
    use std::io;

    use nsh_core::access::Capabilities;

    use super::caps_allow_windows_com;
    use crate::error::{SerialError, serial_error_to_js};

    #[test]
    fn windows_com_grant_matching_handles_non_ascii_safely() {
        let mut caps = Capabilities::default();
        caps.fs.write = vec!["A串口".to_owned(), "COM3".to_owned()];
        assert!(caps_allow_windows_com(&caps, r"\\.\COM3"));
        assert!(!caps_allow_windows_com(&caps, r"\\.\COM4"));
        assert!(!caps_allow_windows_com(&caps, r"\\.\COM30"));
    }

    #[test]
    fn serial_error_to_js_maps_codes_deterministically() {
        let eacces = serial_error_to_js(SerialError::Io(io::Error::new(
            io::ErrorKind::PermissionDenied,
            "Access is denied.",
        )));
        assert_eq!(eacces.code(), Some("EACCES"));

        let ebusy = serial_error_to_js(SerialError::Busy("Sharing violation.".to_owned()));
        assert_eq!(ebusy.code(), Some("EBUSY"));

        let enoent =
            serial_error_to_js(SerialError::Io(io::Error::new(io::ErrorKind::NotFound, "File not found.")));
        assert_eq!(enoent.code(), Some("ENOENT"));

        let closed = serial_error_to_js(SerialError::Closed("closed".to_owned()));
        assert_eq!(closed.code(), Some("ERR_SERIAL_CLOSED"));

        let range = serial_error_to_js(SerialError::Range("bad baud".to_owned()));
        assert_eq!(range.code(), Some("EINVAL"));
    }
}
