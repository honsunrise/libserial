//! Cross-platform serial port enumeration, configuration, and async/evented I/O for Native Shell (`nshm`),
//! backed by [`libserial`].
//!
//! Uses `serialport` with `default-features = false` (pure-Rust sysfs/termios/Win32) so no
//! `libudev` C dependency is required by default.

#![deny(missing_docs)]
#![forbid(unsafe_code)]

pub mod error;
pub mod nsh_api;
pub mod port;

pub use error::{SerialError, serial_error_to_js};
pub use nsh_api::{
    CancellableChunk, Serial, SerialFlowControl, SerialOpenOptions, SerialParity, SerialPort, SerialPortInfo,
    active_on_data_task_count,
};
pub use port::{
    CancellationToken, MAX_READ_CHUNK_SIZE, MAX_SERIAL_TIMEOUT, MAX_SUBSCRIBER_QUEUE_BYTES,
    MAX_SUBSCRIBER_QUEUED_CHUNKS, ReaderStopHandle, ReaderSubscription, SerialConnection, SerialStateHandle,
    ValidatedSerialConfig, authorize_list_ports, authorize_serial_path, canonical_windows_com_name,
    enumerate_ports, open_authorized_connection, validate_open_config, validate_serial_config,
};

/// Native Shell (`nshm`) entry point exporting `Serial` and `SerialPort` under `"nsh-serial"`.
#[nsh_core::element::native_module("nsh-serial")]
fn native(
    #[cfg_attr(not(feature = "nsh"), allow(unused_variables))] registry: &mut nsh_core::element::Registry,
) {
    #[cfg(feature = "nsh")]
    {
        registry.module::<nsh_api::Serial>();
        registry.class::<nsh_api::SerialPort>();
    }
}
