//! Native Shell (`nshm`) classes, types, and `Serial` module bindings backed by [`libserial`].

use std::cell::RefCell;
use std::future::Future;
use std::rc::Rc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::task::Poll;
use std::time::Duration;

use libserial::port::{CancellationToken, SerialConnection};
use nsh_core::element::{
    CallCx, Callback, CallbackArgs, ClassDef, Instance, JsError, JsHost, JsObject, JsOwned, PropEnum,
    PropError, Spawned, Stop, System, TsTypes, class, module, spawn,
};

use crate::error::serial_error_to_js;
use crate::port::{enumerate_ports, open_authorized_connection, validate_serial_config};

static ACTIVE_ON_DATA_TASKS: AtomicUsize = AtomicUsize::new(0);

/// Returns the number of live spawned JS `onData` listener tasks in this process.
#[doc(hidden)]
pub fn active_on_data_task_count() -> usize {
    ACTIVE_ON_DATA_TASKS.load(Ordering::Acquire)
}

struct ActiveOnDataTaskGuard;

impl ActiveOnDataTaskGuard {
    fn enter() -> Self {
        ACTIVE_ON_DATA_TASKS.fetch_add(1, Ordering::AcqRel);
        Self
    }
}

impl Drop for ActiveOnDataTaskGuard {
    fn drop(&mut self) {
        ACTIVE_ON_DATA_TASKS.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Byte chunk passed to `onData` listeners that verifies cancellation right before JS invocation.
pub struct CancellableChunk {
    bytes: Vec<u8>,
    token: CancellationToken,
}

impl CallbackArgs for CancellableChunk {
    const ARITY: usize = <Vec<u8> as CallbackArgs>::ARITY;

    fn ts_params(types: &mut TsTypes, names: &[&str]) -> String {
        <Vec<u8> as CallbackArgs>::ts_params(types, names)
    }

    fn into_js_args<'a>(self, host: &'a dyn JsHost) -> Result<Vec<JsOwned<'a>>, PropError> {
        if self.token.is_cancelled() {
            return Err(PropError("serial subscription cancelled before callback execution".to_owned()));
        }
        <Vec<u8> as CallbackArgs>::into_js_args(self.bytes, host)
    }

    fn classes(out: &mut Vec<&'static ClassDef>) {
        <Vec<u8> as CallbackArgs>::classes(out);
    }
}

/// Serial parity checking mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PropEnum)]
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

impl From<SerialParity> for libserial::SerialParity {
    fn from(value: SerialParity) -> Self {
        match value {
            SerialParity::None => Self::None,
            SerialParity::Odd => Self::Odd,
            SerialParity::Even => Self::Even,
        }
    }
}

impl From<libserial::SerialParity> for SerialParity {
    fn from(value: libserial::SerialParity) -> Self {
        match value {
            libserial::SerialParity::None => Self::None,
            libserial::SerialParity::Odd => Self::Odd,
            libserial::SerialParity::Even => Self::Even,
            _ => Self::None,
        }
    }
}

/// Serial flow control mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PropEnum)]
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

impl From<SerialFlowControl> for libserial::SerialFlowControl {
    fn from(value: SerialFlowControl) -> Self {
        match value {
            SerialFlowControl::None => Self::None,
            SerialFlowControl::Software => Self::Software,
            SerialFlowControl::Hardware => Self::Hardware,
        }
    }
}

impl From<libserial::SerialFlowControl> for SerialFlowControl {
    fn from(value: libserial::SerialFlowControl) -> Self {
        match value {
            libserial::SerialFlowControl::None => Self::None,
            libserial::SerialFlowControl::Software => Self::Software,
            libserial::SerialFlowControl::Hardware => Self::Hardware,
            _ => Self::None,
        }
    }
}

/// Discovered host serial port metadata.
#[derive(Clone, Debug, PartialEq, Eq, JsObject)]
#[non_exhaustive]
pub struct SerialPortInfo {
    /// System device path or port identifier (e.g. `"/dev/ttyUSB0"`, `"COM3"`).
    pub port_name: String,
    /// Port transport classification (`"usb" | "pci" | "bluetooth" | "unknown"`).
    pub port_type: String,
    /// USB Vendor ID when `portType === "usb"`.
    pub vid: Option<u16>,
    /// USB Product ID when `portType === "usb"`.
    pub pid: Option<u16>,
    /// USB serial number string when available.
    pub serial_number: Option<String>,
    /// USB manufacturer string when available.
    pub manufacturer: Option<String>,
    /// USB product name string when available.
    pub product: Option<String>,
}

impl From<libserial::SerialPortInfo> for SerialPortInfo {
    fn from(info: libserial::SerialPortInfo) -> Self {
        Self {
            port_name: info.port_name,
            port_type: info.port_type,
            vid: info.vid,
            pid: info.pid,
            serial_number: info.serial_number,
            manufacturer: info.manufacturer,
            product: info.product,
        }
    }
}

/// Options for opening a serial port.
#[derive(Clone, Debug, PartialEq, Eq, JsObject)]
#[non_exhaustive]
pub struct SerialOpenOptions {
    /// Baud rate in bits per second (e.g. `9600`, `115200`).
    pub baud_rate: u32,
    /// Number of data bits per frame (`5 | 6 | 7 | 8`; defaults to `8`).
    pub data_bits: Option<u16>,
    /// Parity checking mode (defaults to `"none"`).
    pub parity: Option<SerialParity>,
    /// Number of stop bits (`1 | 2`; defaults to `1`).
    pub stop_bits: Option<u16>,
    /// Flow control mode (defaults to `"none"`).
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

impl From<SerialOpenOptions> for libserial::SerialOpenOptions {
    fn from(opts: SerialOpenOptions) -> Self {
        Self::new(
            opts.baud_rate,
            opts.data_bits,
            opts.parity.map(Into::into),
            opts.stop_bits,
            opts.flow_control.map(Into::into),
            opts.timeout_ms,
        )
    }
}

/// Open serial port handle exposing async reads/writes, modem lines, and `onData` streaming.
#[class]
pub struct SerialPort {
    conn: SerialConnection,
}

impl SerialPort {
    /// Grants direct Rust access to the underlying [`SerialConnection`].
    pub fn connection_mut(&mut self) -> &mut SerialConnection {
        &mut self.conn
    }

    /// Grants shared Rust access to the underlying [`SerialConnection`].
    pub fn connection(&self) -> &SerialConnection {
        &self.conn
    }
}

#[class]
impl SerialPort {
    /// Opens a serial port at `path` with the given `options`.
    pub fn open(path: String, options: SerialOpenOptions, sys: System) -> Result<Self, JsError> {
        let config = validate_serial_config(
            options.baud_rate,
            options.data_bits.unwrap_or(8),
            options.parity.unwrap_or(SerialParity::None),
            options.stop_bits.unwrap_or(1),
            options.flow_control.unwrap_or(SerialFlowControl::None),
            options.timeout_ms.unwrap_or(1000),
        )
        .map_err(serial_error_to_js)?;
        let conn = open_authorized_connection(&path, config, &sys).map_err(serial_error_to_js)?;
        Ok(Self { conn })
    }

    /// Writes raw bytes to the serial port, returning the number of bytes written.
    pub async fn write(this: Instance<Self>, data: Vec<u8>) -> Result<u32, JsError> {
        let state = this.with(|port| port.conn.state_handle());
        state.write_all(data).await.map_err(serial_error_to_js)
    }

    /// Writes a UTF-8 string to the serial port, returning the number of bytes written.
    pub async fn write_text(this: Instance<Self>, text: String) -> Result<u32, JsError> {
        Self::write(this, text.into_bytes()).await
    }

    /// Reads up to `maxBytes` from the serial port.
    pub async fn read(this: Instance<Self>, max_bytes: u32) -> Result<Vec<u8>, JsError> {
        let state = this.with(|port| port.conn.state_handle());
        state.read_chunk(max_bytes).await.map_err(serial_error_to_js)
    }

    /// Subscribes to incoming byte chunks from the serial port on a shared background reader thread.
    pub fn on_data(&mut self, listener: Callback<CancellableChunk>, cx: CallCx<'_>) -> Result<Stop, JsError> {
        let (mut rx, mut subscription) = self
            .conn
            .spawn_reader(Duration::from_millis(25), 4096)
            .map_err(serial_error_to_js)?;
        let token = subscription.cancellation_token();
        let stop_handle = subscription.stop_handle();
        let task_slot: Rc<RefCell<Option<Spawned<()>>>> = Rc::new(RefCell::new(None));
        let setup_slot = Rc::clone(&task_slot);

        // `cx.start` completes immediately after spawning the long-lived listener on the core
        // executor, so idle listeners do not hold `Core::async_calls_pending()` permanently true.
        cx.start(async move {
            if token.is_cancelled() {
                subscription.stop();
                return;
            }
            let clear_slot = Rc::clone(&setup_slot);
            let spawned = spawn(async move {
                let _task_guard = ActiveOnDataTaskGuard::enter();
                // Runs on `nsh_core`'s component executor rather than a Tokio task; bypass any
                // enclosing thread-local Tokio coop budget so high-chunk streams never stall.
                while let Some(chunk) = tokio::task::coop::unconstrained(rx.recv()).await {
                    if token.is_cancelled() {
                        break;
                    }
                    let sub_notified = token.sub_notifier().notified();
                    let close_notified = token.close_notifier().notified();
                    tokio::pin!(sub_notified);
                    tokio::pin!(close_notified);
                    sub_notified.as_mut().enable();
                    close_notified.as_mut().enable();
                    if token.is_cancelled() {
                        break;
                    }
                    let call_fut = listener.call_async(CancellableChunk {
                        bytes: chunk,
                        token: token.clone(),
                    });
                    tokio::pin!(call_fut);
                    let completed = std::future::poll_fn(|cx| {
                        if token.is_cancelled() {
                            return Poll::Ready(false);
                        }
                        if call_fut.as_mut().poll(cx).is_ready() {
                            return Poll::Ready(true);
                        }
                        if sub_notified.as_mut().poll(cx).is_ready()
                            || close_notified.as_mut().poll(cx).is_ready()
                        {
                            return Poll::Ready(false);
                        }
                        Poll::Pending
                    })
                    .await;
                    if !completed || token.is_cancelled() {
                        break;
                    }
                }
                subscription.stop();
                let _ = clear_slot.borrow_mut().take();
            });
            *setup_slot.borrow_mut() = Some(spawned);
        });

        Ok(Stop::new(move || {
            stop_handle.stop();
            if let Some(spawned) = task_slot.borrow_mut().take() {
                spawned.cancel();
            }
        }))
    }

    /// Sets the DTR (Data Terminal Ready) control signal.
    pub fn set_dtr(&mut self, level: bool) -> Result<(), JsError> {
        self.conn.set_dtr(level).map_err(serial_error_to_js)
    }

    /// Sets the RTS (Request To Send) control signal.
    pub fn set_rts(&mut self, level: bool) -> Result<(), JsError> {
        self.conn.set_rts(level).map_err(serial_error_to_js)
    }

    /// Flushes pending outbound data to the OS driver.
    pub fn flush(&mut self) -> Result<(), JsError> {
        self.conn.flush().map_err(serial_error_to_js)
    }

    /// Closes the serial port and stops any active `onData` listeners.
    pub fn close(&mut self) {
        self.conn.close();
    }

    /// Whether the serial port is currently open.
    #[getter]
    pub fn is_open(&self) -> bool {
        self.conn.is_open()
    }

    /// System path or identifier of the opened serial port.
    #[getter]
    pub fn port_name(&self) -> String {
        self.conn.port_name().to_owned()
    }
}

/// Serial port discovery and opening module exported to NSH JS/TSX.
#[module]
#[derive(Default)]
#[non_exhaustive]
pub struct Serial;

#[module]
impl Serial {
    /// Lists serial ports currently attached to the host OS.
    pub fn list_ports(sys: System) -> Result<Vec<SerialPortInfo>, JsError> {
        enumerate_ports(&sys).map_err(serial_error_to_js)
    }

    /// Opens a serial port device at `path` with `options`.
    pub fn open(path: String, options: SerialOpenOptions, sys: System) -> Result<SerialPort, JsError> {
        SerialPort::open(path, options, sys)
    }
}
