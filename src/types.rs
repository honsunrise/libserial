//! Pure-Rust serial port metadata and configuration types for `libserial`.

use serde::{Deserialize, Serialize};

/// Serial parity checking mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum SerialParity {
    /// No parity bit.
    #[default]
    None,
    /// Odd parity bit.
    Odd,
    /// Even parity bit.
    Even,
}

/// Serial flow control mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum SerialFlowControl {
    /// No flow control.
    #[default]
    None,
    /// Software XON/XOFF flow control.
    Software,
    /// Hardware RTS/CTS flow control.
    Hardware,
}

/// Discovered host serial port metadata.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
#[non_exhaustive]
pub struct SerialPortInfo {
    /// System device path or port identifier (e.g. `"/dev/ttyUSB0"`, `"COM3"`).
    pub port_name: String,
    /// Port transport classification (`"usb" | "pci" | "bluetooth" | "unknown"`).
    pub port_type: String,
    /// USB Vendor ID when `port_type == "usb"`.
    pub vid: Option<u16>,
    /// USB Product ID when `port_type == "usb"`.
    pub pid: Option<u16>,
    /// USB serial number string when available.
    pub serial_number: Option<String>,
    /// USB manufacturer string when available.
    pub manufacturer: Option<String>,
    /// USB product name string when available.
    pub product: Option<String>,
}

/// Options for opening a serial port.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
#[non_exhaustive]
pub struct SerialOpenOptions {
    /// Baud rate in bits per second (e.g. `9600`, `115200`).
    pub baud_rate: u32,
    /// Number of data bits per frame (`5 | 6 | 7 | 8`; defaults to `8`).
    pub data_bits: Option<u16>,
    /// Parity checking mode (defaults to `SerialParity::None`).
    pub parity: Option<SerialParity>,
    /// Number of stop bits (`1 | 2`; defaults to `1`).
    pub stop_bits: Option<u16>,
    /// Flow control mode (defaults to `SerialFlowControl::None`).
    pub flow_control: Option<SerialFlowControl>,
    /// Blocking read/write timeout in milliseconds (defaults to `1000`).
    pub timeout_ms: Option<u32>,
}

impl SerialOpenOptions {
    /// Constructs serial open options.
    pub fn new(
        baud_rate: u32,
        data_bits: Option<u16>,
        parity: Option<SerialParity>,
        stop_bits: Option<u16>,
        flow_control: Option<SerialFlowControl>,
        timeout_ms: Option<u32>,
    ) -> Self {
        Self {
            baud_rate,
            data_bits,
            parity,
            stop_bits,
            flow_control,
            timeout_ms,
        }
    }
}
