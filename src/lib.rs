//! Pure-Rust cross-platform serial port enumeration, configuration, and async/evented I/O.
//!
//! Uses `serialport` with `default-features = false` (pure-Rust sysfs/termios/Win32) so no
//! `libudev` C dependency is required by default.

#![deny(missing_docs)]
#![forbid(unsafe_code)]

pub mod error;
pub mod port;
pub mod types;

pub use error::SerialError;
pub use port::{
    CancellationToken, MAX_READ_CHUNK_SIZE, MAX_SERIAL_TIMEOUT, MAX_SUBSCRIBER_QUEUE_BYTES,
    MAX_SUBSCRIBER_QUEUED_CHUNKS, ReaderStopHandle, ReaderSubscription, SerialConnection, SerialStateHandle,
    ValidatedSerialConfig, canonical_windows_com_name, enumerate_ports, validate_open_config,
    validate_serial_config,
};
pub use types::{SerialFlowControl, SerialOpenOptions, SerialParity, SerialPortInfo};
