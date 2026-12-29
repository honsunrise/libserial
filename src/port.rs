//! Core serial port discovery, validation, authorization, and thread-safe I/O primitives.

use std::collections::VecDeque;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, Weak};
use std::thread::{JoinHandle, ThreadId};
use std::time::{Duration, Instant};

use nsh_core::access::FileRefusal;
use nsh_core::element::System;
use serialport::{DataBits, FlowControl, Parity, SerialPort as SysSerialPort, StopBits};
use tokio::sync::{Notify, mpsc};

use crate::error::SerialError;
use crate::nsh_api::{SerialFlowControl, SerialParity, SerialPortInfo};

/// Maximum permitted read buffer size in bytes (1 MiB) for both direct reads and background readers.
pub const MAX_READ_CHUNK_SIZE: usize = 1024 * 1024;

/// Maximum permitted serial I/O timeout duration (`u32::MAX` milliseconds).
pub const MAX_SERIAL_TIMEOUT: Duration = Duration::from_millis(u32::MAX as u64);

/// Maximum number of buffered chunks queued per reader subscription before overflow closes that subscriber.
pub const MAX_SUBSCRIBER_QUEUED_CHUNKS: usize = 256;

/// Target maximum buffered byte budget per reader subscription (4 MiB).
pub const MAX_SUBSCRIBER_QUEUE_BYTES: usize = 4 * 1024 * 1024;

const IO_POLL_SLICE: Duration = Duration::from_millis(10);

const READ_HANDOFF_PENDING: u8 = 0;
const READ_HANDOFF_RUNNING: u8 = 1;
const READ_HANDOFF_TIMED_OUT: u8 = 2;

#[cfg(windows)]
const WINDOWS_IO_SLICE: Duration = Duration::from_millis(2);

#[cfg(windows)]
const WINDOWS_ZERO_WRITE_WAIT_LIMIT: Duration = Duration::from_millis(100);

#[cfg(unix)]
type NativePort = Arc<Mutex<serialport::TTYPort>>;
#[cfg(windows)]
type NativePort = serialport::COMPort;

#[cfg(unix)]
type IoHandle = DupFd;
#[cfg(windows)]
type IoHandle = serialport::COMPort;

#[cfg(all(test, unix))]
mod test_hooks {
    use std::sync::{Mutex, MutexGuard};

    type HookFn = Box<dyn FnOnce() + Send>;

    static HOOK_TEST_LOCK: Mutex<()> = Mutex::new(());
    static AFTER_DIRECT_READ: Mutex<Option<HookFn>> = Mutex::new(None);
    static BEFORE_READER_SYSCALL: Mutex<Option<HookFn>> = Mutex::new(None);
    static BEFORE_READER_PENDING_DRAIN: Mutex<Option<HookFn>> = Mutex::new(None);
    static BEFORE_WORKER_FINISH: Mutex<Option<HookFn>> = Mutex::new(None);
    static AFTER_DETACH_STASH: Mutex<Option<HookFn>> = Mutex::new(None);
    static BEFORE_PENDING_DELIVER: Mutex<Option<HookFn>> = Mutex::new(None);

    pub(super) struct TestHooksGuard {
        _lock: MutexGuard<'static, ()>,
    }

    impl TestHooksGuard {
        pub(super) fn acquire() -> Self {
            let lock = HOOK_TEST_LOCK.lock().unwrap_or_else(|err| err.into_inner());
            clear_all();
            Self { _lock: lock }
        }
    }

    impl Drop for TestHooksGuard {
        fn drop(&mut self) {
            clear_all();
        }
    }

    fn clear_all() {
        *AFTER_DIRECT_READ.lock().unwrap_or_else(|err| err.into_inner()) = None;
        *BEFORE_READER_SYSCALL
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = None;
        *BEFORE_READER_PENDING_DRAIN
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = None;
        *BEFORE_WORKER_FINISH.lock().unwrap_or_else(|err| err.into_inner()) = None;
        *AFTER_DETACH_STASH.lock().unwrap_or_else(|err| err.into_inner()) = None;
        *BEFORE_PENDING_DELIVER
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = None;
    }

    pub(super) fn set_after_direct_read(hook: impl FnOnce() + Send + 'static) {
        *AFTER_DIRECT_READ.lock().unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_after_direct_read() {
        let hook = AFTER_DIRECT_READ
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }

    pub(super) fn set_before_reader_syscall(hook: impl FnOnce() + Send + 'static) {
        *BEFORE_READER_SYSCALL
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_before_reader_syscall() {
        let hook = BEFORE_READER_SYSCALL
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }

    pub(super) fn set_before_reader_pending_drain(hook: impl FnOnce() + Send + 'static) {
        *BEFORE_READER_PENDING_DRAIN
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_before_reader_pending_drain() {
        let hook = BEFORE_READER_PENDING_DRAIN
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }

    pub(super) fn set_before_worker_finish(hook: impl FnOnce() + Send + 'static) {
        *BEFORE_WORKER_FINISH.lock().unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_before_worker_finish() {
        let hook = BEFORE_WORKER_FINISH
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }

    pub(super) fn set_after_detach_stash(hook: impl FnOnce() + Send + 'static) {
        *AFTER_DETACH_STASH.lock().unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_after_detach_stash() {
        let hook = AFTER_DETACH_STASH
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }

    pub(super) fn set_before_pending_deliver(hook: impl FnOnce() + Send + 'static) {
        *BEFORE_PENDING_DELIVER
            .lock()
            .unwrap_or_else(|err| err.into_inner()) = Some(Box::new(hook));
    }

    pub(super) fn run_before_pending_deliver() {
        let hook = BEFORE_PENDING_DELIVER
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .take();
        if let Some(f) = hook {
            f();
        }
    }
}

/// Fully resolved serial port configuration passed to internal Rust interfaces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ValidatedSerialConfig {
    /// Baud rate in symbols per second (must be > 0 for public validation).
    pub baud_rate: u32,
    /// Data bits per frame (`5 | 6 | 7 | 8`).
    pub data_bits: DataBits,
    /// Parity checking mode.
    pub parity: Parity,
    /// Stop bits (`1 | 2`).
    pub stop_bits: StopBits,
    /// Hardware/software flow control mode.
    pub flow_control: FlowControl,
    /// Blocking read/write timeout.
    pub timeout: Duration,
}

fn validate_baud_rate(baud_rate: u32) -> Result<(), SerialError> {
    if baud_rate == 0 {
        return Err(SerialError::Range("serial baudRate must be greater than 0".to_owned()));
    }
    Ok(())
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
    validate_baud_rate(baud_rate)?;

    let data_bits = match data_bits {
        5 => DataBits::Five,
        6 => DataBits::Six,
        7 => DataBits::Seven,
        8 => DataBits::Eight,
        other => {
            return Err(SerialError::Range(format!(
                "invalid serial dataBits {other}; expected 5, 6, 7, or 8"
            )));
        },
    };

    let stop_bits = match stop_bits {
        1 => StopBits::One,
        2 => StopBits::Two,
        other => {
            return Err(SerialError::Range(format!("invalid serial stopBits {other}; expected 1 or 2")));
        },
    };

    let parity = match parity {
        SerialParity::None => Parity::None,
        SerialParity::Odd => Parity::Odd,
        SerialParity::Even => Parity::Even,
    };

    let flow_control = match flow_control {
        SerialFlowControl::None => FlowControl::None,
        SerialFlowControl::Software => FlowControl::Software,
        SerialFlowControl::Hardware => FlowControl::Hardware,
    };

    Ok(ValidatedSerialConfig {
        baud_rate,
        data_bits,
        parity,
        stop_bits,
        flow_control,
        timeout: Duration::from_millis(u64::from(timeout_ms)),
    })
}

fn validate_timeout_range(timeout: Duration) -> Result<(), SerialError> {
    if timeout > MAX_SERIAL_TIMEOUT || Instant::now().checked_add(timeout).is_none() {
        return Err(SerialError::Range(format!(
            "serial timeout {timeout:?} exceeds maximum supported timeout ({MAX_SERIAL_TIMEOUT:?})"
        )));
    }
    Ok(())
}

fn validate_write_len(len: usize) -> Result<u32, SerialError> {
    u32::try_from(len).map_err(|_| {
        SerialError::Range(format!(
            "serial write length {len} exceeds maximum supported write size ({} bytes)",
            u32::MAX
        ))
    })
}

fn checked_deadline(now: Instant, timeout: Duration) -> Result<Instant, SerialError> {
    now.checked_add(timeout).ok_or_else(|| {
        SerialError::Range(format!("serial timeout {timeout:?} exceeds representable Instant range"))
    })
}

/// Normalizes a Windows COM device identifier (`COM3`, `\\.\COM3`, `\\?\COM3`) to `\\.\COM<N>`.
#[cfg(any(windows, test))]
fn canonical_windows_com_name(input: &str) -> Option<String> {
    let stripped = input
        .strip_prefix(r"\\.\")
        .or_else(|| input.strip_prefix(r"\\?\"))
        .unwrap_or(input);
    let prefix = stripped.as_bytes().get(..3)?;
    if !prefix.eq_ignore_ascii_case(b"COM") {
        return None;
    }
    let digits = stripped.get(3..)?;
    if digits.is_empty() || digits.starts_with('0') || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    digits.parse::<u32>().ok().filter(|&n| n > 0)?;
    Some(format!(r"\\.\COM{digits}"))
}

#[cfg(any(windows, test))]
fn caps_allow_windows_com(caps: &nsh_core::access::Capabilities, canonical_device: &str) -> bool {
    caps.fs.write.iter().any(|entry| {
        canonical_windows_com_name(entry.trim())
            .is_some_and(|grant| grant.eq_ignore_ascii_case(canonical_device))
    })
}

/// Maps Win32 `CreateFileW` error codes when `serialport` collapses them to `NoDevice` or `Io(Other)`.
#[cfg(any(windows, test))]
fn classify_windows_open_error(raw_os_error: Option<i32>, original: serialport::Error) -> SerialError {
    const ERROR_FILE_NOT_FOUND: i32 = 2;
    const ERROR_PATH_NOT_FOUND: i32 = 3;
    const ERROR_ACCESS_DENIED: i32 = 5;
    const ERROR_SHARING_VIOLATION: i32 = 32;

    match raw_os_error {
        Some(ERROR_ACCESS_DENIED) => {
            SerialError::Io(io::Error::new(io::ErrorKind::PermissionDenied, original.description))
        },
        Some(ERROR_SHARING_VIOLATION) => SerialError::Busy(original.description),
        Some(ERROR_FILE_NOT_FOUND | ERROR_PATH_NOT_FOUND) => {
            SerialError::Io(io::Error::new(io::ErrorKind::NotFound, original.description))
        },
        _ => SerialError::Backend(original),
    }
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

/// Enumerates available serial ports on the host OS.
pub fn enumerate_ports(sys: &System) -> Result<Vec<SerialPortInfo>, SerialError> {
    authorize_list_ports(sys)?;

    // Upstream `serialport 4.10.1` panics with `.expect(...)` on Linux non-libudev builds when
    // `/sys/class/tty` is absent or unreadable (e.g. minimal chroot/container without mounted sysfs).
    // Pre-check sysfs readability and guard against TOCTOU unmounts with `catch_unwind`.
    #[cfg(all(target_os = "linux", any(target_env = "musl", not(feature = "libudev"))))]
    {
        let _ = std::fs::read_dir("/sys/class/tty").map_err(SerialError::Io)?;
    }

    let ports = match std::panic::catch_unwind(serialport::available_ports) {
        Ok(res) => res?,
        Err(_) => {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::NotFound,
                "serial port enumeration backend failed: /sys/class/tty unavailable",
            )));
        },
    };
    Ok(ports.into_iter().map(convert_port_info).collect())
}

fn convert_port_info(info: serialport::SerialPortInfo) -> SerialPortInfo {
    match info.port_type {
        serialport::SerialPortType::UsbPort(usb) => SerialPortInfo {
            port_name: info.port_name,
            port_type: "usb".to_owned(),
            vid: Some(usb.vid),
            pid: Some(usb.pid),
            serial_number: usb.serial_number,
            manufacturer: usb.manufacturer,
            product: usb.product,
        },
        serialport::SerialPortType::PciPort => SerialPortInfo {
            port_name: info.port_name,
            port_type: "pci".to_owned(),
            vid: None,
            pid: None,
            serial_number: None,
            manufacturer: None,
            product: None,
        },
        serialport::SerialPortType::BluetoothPort => SerialPortInfo {
            port_name: info.port_name,
            port_type: "bluetooth".to_owned(),
            vid: None,
            pid: None,
            serial_number: None,
            manufacturer: None,
            product: None,
        },
        serialport::SerialPortType::Unknown => SerialPortInfo {
            port_name: info.port_name,
            port_type: "unknown".to_owned(),
            vid: None,
            pid: None,
            serial_number: None,
            manufacturer: None,
            product: None,
        },
    }
}

fn serial_err_to_io(err: SerialError) -> io::Error {
    match err {
        SerialError::Io(io_err) => io_err,
        SerialError::Closed(msg) => io::Error::new(io::ErrorKind::BrokenPipe, msg),
        SerialError::Range(msg) | SerialError::InvalidInput(msg) => {
            io::Error::new(io::ErrorKind::InvalidInput, msg)
        },
        SerialError::Busy(msg) => io::Error::new(io::ErrorKind::ResourceBusy, msg),
        SerialError::AccessDenied { message, .. } => io::Error::new(io::ErrorKind::PermissionDenied, message),
        SerialError::Backend(sp_err) => io::Error::from(sp_err),
    }
}

/// Safe RAII wrapper around a duplicated Unix fd whose `Drop` closes only the dup fd
/// without issuing `TIOCNXCL` (unlike `serialport::TTYPort::drop`).
#[cfg(unix)]
struct DupFd(std::os::fd::RawFd);

#[cfg(unix)]
impl DupFd {
    fn duplicate_from_raw(raw_fd: std::os::fd::RawFd) -> Result<Self, SerialError> {
        use nix::fcntl::{FcntlArg, fcntl};

        let dup = fcntl(raw_fd, FcntlArg::F_DUPFD_CLOEXEC(0))
            .map_err(|err| SerialError::Io(io::Error::from(err)))?;
        Ok(Self(dup))
    }

    fn duplicate_from(port: &serialport::TTYPort) -> Result<Self, SerialError> {
        use std::os::fd::AsRawFd as _;
        Self::duplicate_from_raw(port.as_raw_fd())
    }

    fn as_raw_fd(&self) -> std::os::fd::RawFd {
        self.0
    }
}

#[cfg(unix)]
impl Drop for DupFd {
    fn drop(&mut self) {
        let _ = nix::unistd::close(self.0);
    }
}

/// Cloned Unix `SerialPort` proxy backed by [`DupFd`] and a shared control handle to the
/// underlying `TTYPort` so dropping a clone never issues `TIOCNXCL` prematurely, while closing
/// or dropping the primary [`SerialConnection`] leaves cloned `flush()` and config queries working
/// until all clones drop.
#[cfg(unix)]
struct UnixClonedPort {
    fd: DupFd,
    control: Arc<Mutex<serialport::TTYPort>>,
    port_name: String,
    timeout: Duration,
}

#[cfg(unix)]
impl UnixClonedPort {
    fn with_control_ref<R>(
        &self,
        f: impl FnOnce(&serialport::TTYPort) -> serialport::Result<R>,
    ) -> serialport::Result<R> {
        let guard = self.control.lock().map_err(|_| {
            serialport::Error::new(
                serialport::ErrorKind::Io(io::ErrorKind::Other),
                "serial port lock poisoned",
            )
        })?;
        f(&guard)
    }

    fn with_control_mut<R>(
        &mut self,
        f: impl FnOnce(&mut serialport::TTYPort) -> serialport::Result<R>,
    ) -> serialport::Result<R> {
        let mut guard = self.control.lock().map_err(|_| {
            serialport::Error::new(
                serialport::ErrorKind::Io(io::ErrorKind::Other),
                "serial port lock poisoned",
            )
        })?;
        f(&mut guard)
    }
}

#[cfg(unix)]
impl io::Read for UnixClonedPort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        use nix::errno::Errno;
        use nix::poll::{PollFd, PollFlags, poll};

        let fd = self.fd.as_raw_fd();
        let allow_zero_attempt = self.timeout.is_zero();
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;
        let mut attempted = false;

        loop {
            if (!allow_zero_attempt || attempted) && Instant::now() >= deadline {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
            }
            attempted = true;

            match nix::unistd::read(fd, buf) {
                Ok(n) => return Ok(n),
                Err(Errno::EINTR) => {},
                Err(Errno::EAGAIN) => {
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    if remaining.is_zero() {
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
                    }
                    let mut pfd = [PollFd::new(fd, PollFlags::POLLIN)];
                    match poll(&mut pfd, duration_to_poll_ms(remaining)) {
                        Ok(0) => {
                            // Re-check exact deadline at loop top instead of truncating fractional
                            // milliseconds or capping > i32::MAX ms timeouts at 24.86 days.
                        },
                        Ok(_) => {
                            if let Some(events) = pfd[0].revents() {
                                if events.contains(PollFlags::POLLIN) {
                                    continue;
                                }
                                if events.contains(PollFlags::POLLHUP) || events.contains(PollFlags::POLLNVAL)
                                {
                                    return Err(io::Error::new(
                                        io::ErrorKind::BrokenPipe,
                                        "serial port disconnected",
                                    ));
                                }
                                if events.contains(PollFlags::POLLERR) {
                                    return Err(io::Error::other("serial port read error"));
                                }
                            }
                        },
                        Err(Errno::EINTR) => {},
                        Err(err) => return Err(io::Error::from(err)),
                    }
                },
                Err(err) => return Err(io::Error::from(err)),
            }
        }
    }
}

#[cfg(unix)]
impl io::Write for UnixClonedPort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        use nix::errno::Errno;
        use nix::poll::{PollFd, PollFlags, poll};

        let fd = self.fd.as_raw_fd();
        let allow_zero_attempt = self.timeout.is_zero();
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;
        let mut attempted = false;

        loop {
            if (!allow_zero_attempt || attempted) && Instant::now() >= deadline {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
            }
            attempted = true;

            match nix::unistd::write(fd, buf) {
                Ok(n) => return Ok(n),
                Err(Errno::EINTR) => {},
                Err(Errno::EAGAIN) => {
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    if remaining.is_zero() {
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
                    }
                    let mut pfd = [PollFd::new(fd, PollFlags::POLLOUT)];
                    match poll(&mut pfd, duration_to_poll_ms(remaining)) {
                        Ok(0) => {
                            // Re-check exact deadline at loop top.
                        },
                        Ok(_) => {
                            if let Some(events) = pfd[0].revents() {
                                if events.contains(PollFlags::POLLNVAL) || events.contains(PollFlags::POLLHUP)
                                {
                                    return Err(io::Error::new(
                                        io::ErrorKind::BrokenPipe,
                                        "serial port disconnected",
                                    ));
                                }
                                if events.contains(PollFlags::POLLERR) {
                                    return Err(io::Error::other("serial port write error"));
                                }
                            }
                        },
                        Err(Errno::EINTR) => {},
                        Err(err) => return Err(io::Error::from(err)),
                    }
                },
                Err(err) => return Err(io::Error::from(err)),
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;
        loop {
            let queued = self
                .with_control_ref(SysSerialPort::bytes_to_write)
                .map_err(io::Error::from)?;
            if queued == 0 {
                return Ok(());
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "serial flush timed out"));
            }
            std::thread::sleep(remaining.min(IO_POLL_SLICE));
        }
    }
}

#[cfg(unix)]
impl SysSerialPort for UnixClonedPort {
    fn name(&self) -> Option<String> {
        Some(self.port_name.clone())
    }

    fn baud_rate(&self) -> serialport::Result<u32> {
        self.with_control_ref(SysSerialPort::baud_rate)
    }

    fn data_bits(&self) -> serialport::Result<DataBits> {
        self.with_control_ref(SysSerialPort::data_bits)
    }

    fn flow_control(&self) -> serialport::Result<FlowControl> {
        self.with_control_ref(SysSerialPort::flow_control)
    }

    fn parity(&self) -> serialport::Result<Parity> {
        self.with_control_ref(SysSerialPort::parity)
    }

    fn stop_bits(&self) -> serialport::Result<StopBits> {
        self.with_control_ref(SysSerialPort::stop_bits)
    }

    fn timeout(&self) -> Duration {
        self.timeout
    }

    fn set_baud_rate(&mut self, baud_rate: u32) -> serialport::Result<()> {
        self.with_control_mut(|port| port.set_baud_rate(baud_rate))
    }

    fn set_data_bits(&mut self, data_bits: DataBits) -> serialport::Result<()> {
        self.with_control_mut(|port| port.set_data_bits(data_bits))
    }

    fn set_flow_control(&mut self, flow_control: FlowControl) -> serialport::Result<()> {
        self.with_control_mut(|port| port.set_flow_control(flow_control))
    }

    fn set_parity(&mut self, parity: Parity) -> serialport::Result<()> {
        self.with_control_mut(|port| port.set_parity(parity))
    }

    fn set_stop_bits(&mut self, stop_bits: StopBits) -> serialport::Result<()> {
        self.with_control_mut(|port| port.set_stop_bits(stop_bits))
    }

    fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
        validate_timeout_range(timeout)
            .map_err(|err| serialport::Error::new(serialport::ErrorKind::InvalidInput, err.to_string()))?;
        self.timeout = timeout;
        Ok(())
    }

    fn write_request_to_send(&mut self, level: bool) -> serialport::Result<()> {
        self.with_control_mut(|port| port.write_request_to_send(level))
    }

    fn write_data_terminal_ready(&mut self, level: bool) -> serialport::Result<()> {
        self.with_control_mut(|port| port.write_data_terminal_ready(level))
    }

    fn read_clear_to_send(&mut self) -> serialport::Result<bool> {
        self.with_control_mut(SysSerialPort::read_clear_to_send)
    }

    fn read_data_set_ready(&mut self) -> serialport::Result<bool> {
        self.with_control_mut(SysSerialPort::read_data_set_ready)
    }

    fn read_ring_indicator(&mut self) -> serialport::Result<bool> {
        self.with_control_mut(SysSerialPort::read_ring_indicator)
    }

    fn read_carrier_detect(&mut self) -> serialport::Result<bool> {
        self.with_control_mut(SysSerialPort::read_carrier_detect)
    }

    fn bytes_to_read(&self) -> serialport::Result<u32> {
        self.with_control_ref(SysSerialPort::bytes_to_read)
    }

    fn bytes_to_write(&self) -> serialport::Result<u32> {
        self.with_control_ref(SysSerialPort::bytes_to_write)
    }

    fn clear(&self, buffer_to_clear: serialport::ClearBuffer) -> serialport::Result<()> {
        self.with_control_ref(|port| port.clear(buffer_to_clear))
    }

    fn try_clone(&self) -> serialport::Result<Box<dyn SysSerialPort>> {
        let dup = DupFd::duplicate_from_raw(self.fd.as_raw_fd()).map_err(|err| {
            serialport::Error::new(serialport::ErrorKind::Io(io::ErrorKind::Other), err.to_string())
        })?;
        Ok(Box::new(Self {
            fd: dup,
            control: Arc::clone(&self.control),
            port_name: self.port_name.clone(),
            timeout: self.timeout,
        }))
    }

    fn set_break(&self) -> serialport::Result<()> {
        self.with_control_ref(SysSerialPort::set_break)
    }

    fn clear_break(&self) -> serialport::Result<()> {
        self.with_control_ref(SysSerialPort::clear_break)
    }
}

/// Cloned Windows `SerialPort` proxy keeping an independent logical timeout without ever mutating
/// the underlying shared device `COMMTIMEOUTS` (fixed to `WINDOWS_IO_SLICE` at open).
#[cfg(windows)]
struct WindowsClonedPort {
    port: serialport::COMPort,
    port_name: String,
    timeout: Duration,
}

#[cfg(windows)]
impl io::Read for WindowsClonedPort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let allow_zero_attempt = self.timeout.is_zero();
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;
        match read_windows_bounded(&mut self.port, buf, deadline, allow_zero_attempt, None, None) {
            Ok(0) => Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out")),
            Ok(n) => Ok(n),
            Err(err) => Err(serial_err_to_io(err)),
        }
    }
}

#[cfg(windows)]
impl io::Write for WindowsClonedPort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }

        // Cap each WriteFile call to u32::MAX so 64-bit slices >= 4 GiB never truncate to 0.
        let max_slice = usize::try_from(u32::MAX).unwrap_or(usize::MAX);
        let chunk = &buf[..buf.len().min(max_slice)];

        let allow_zero_attempt = self.timeout.is_zero();
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;

        if allow_zero_attempt {
            return match self.port.write(chunk) {
                Ok(0) => Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out")),
                Ok(n) => Ok(n),
                Err(err) => Err(err),
            };
        }

        loop {
            match self.port.write(chunk) {
                Ok(0) => {
                    if Instant::now() >= deadline {
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
                    }
                },
                Ok(n) => return Ok(n),
                Err(err)
                    if matches!(
                        err.kind(),
                        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                    ) =>
                {
                    if Instant::now() >= deadline {
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "Operation timed out"));
                    }
                },
                Err(err) => return Err(err),
            }
        }
    }

    fn flush(&mut self) -> io::Result<()> {
        let deadline = checked_deadline(Instant::now(), self.timeout).map_err(serial_err_to_io)?;
        loop {
            match self.port.bytes_to_write() {
                Ok(0) => return Ok(()),
                Ok(_) => {
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    if remaining.is_zero() {
                        return Err(io::Error::new(io::ErrorKind::TimedOut, "serial flush timed out"));
                    }
                    std::thread::sleep(remaining.min(IO_POLL_SLICE));
                },
                Err(err) => return Err(io::Error::from(err)),
            }
        }
    }
}

#[cfg(windows)]
impl SysSerialPort for WindowsClonedPort {
    fn name(&self) -> Option<String> {
        Some(self.port_name.clone())
    }

    fn baud_rate(&self) -> serialport::Result<u32> {
        self.port.baud_rate()
    }

    fn data_bits(&self) -> serialport::Result<DataBits> {
        self.port.data_bits()
    }

    fn flow_control(&self) -> serialport::Result<FlowControl> {
        self.port.flow_control()
    }

    fn parity(&self) -> serialport::Result<Parity> {
        self.port.parity()
    }

    fn stop_bits(&self) -> serialport::Result<StopBits> {
        self.port.stop_bits()
    }

    fn timeout(&self) -> Duration {
        self.timeout
    }

    fn set_baud_rate(&mut self, baud_rate: u32) -> serialport::Result<()> {
        self.port.set_baud_rate(baud_rate)
    }

    fn set_data_bits(&mut self, data_bits: DataBits) -> serialport::Result<()> {
        self.port.set_data_bits(data_bits)
    }

    fn set_flow_control(&mut self, flow_control: FlowControl) -> serialport::Result<()> {
        self.port.set_flow_control(flow_control)
    }

    fn set_parity(&mut self, parity: Parity) -> serialport::Result<()> {
        self.port.set_parity(parity)
    }

    fn set_stop_bits(&mut self, stop_bits: StopBits) -> serialport::Result<()> {
        self.port.set_stop_bits(stop_bits)
    }

    fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
        validate_timeout_range(timeout)
            .map_err(|err| serialport::Error::new(serialport::ErrorKind::InvalidInput, err.to_string()))?;
        // Store logical timeout locally; never call SetCommTimeouts on the shared device handle.
        self.timeout = timeout;
        Ok(())
    }

    fn write_request_to_send(&mut self, level: bool) -> serialport::Result<()> {
        self.port.write_request_to_send(level)
    }

    fn write_data_terminal_ready(&mut self, level: bool) -> serialport::Result<()> {
        self.port.write_data_terminal_ready(level)
    }

    fn read_clear_to_send(&mut self) -> serialport::Result<bool> {
        self.port.read_clear_to_send()
    }

    fn read_data_set_ready(&mut self) -> serialport::Result<bool> {
        self.port.read_data_set_ready()
    }

    fn read_ring_indicator(&mut self) -> serialport::Result<bool> {
        self.port.read_ring_indicator()
    }

    fn read_carrier_detect(&mut self) -> serialport::Result<bool> {
        self.port.read_carrier_detect()
    }

    fn bytes_to_read(&self) -> serialport::Result<u32> {
        self.port.bytes_to_read()
    }

    fn bytes_to_write(&self) -> serialport::Result<u32> {
        self.port.bytes_to_write()
    }

    fn clear(&self, buffer_to_clear: serialport::ClearBuffer) -> serialport::Result<()> {
        self.port.clear(buffer_to_clear)
    }

    fn try_clone(&self) -> serialport::Result<Box<dyn SysSerialPort>> {
        let cloned = self.port.try_clone_native()?;
        Ok(Box::new(Self {
            port: cloned,
            port_name: self.port_name.clone(),
            timeout: self.timeout,
        }))
    }

    fn set_break(&self) -> serialport::Result<()> {
        self.port.set_break()
    }

    fn clear_break(&self) -> serialport::Result<()> {
        self.port.clear_break()
    }
}

#[cfg(unix)]
fn duplicate_io_handle(port: &NativePort) -> Result<IoHandle, SerialError> {
    let guard = port
        .lock()
        .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
    DupFd::duplicate_from(&guard)
}

#[cfg(windows)]
fn duplicate_io_handle(port: &NativePort) -> Result<IoHandle, SerialError> {
    Ok(port.try_clone_native()?)
}

#[cfg(unix)]
struct WakeSignal {
    reader: io::PipeReader,
    writer: Mutex<Option<io::PipeWriter>>,
}

#[cfg(unix)]
impl WakeSignal {
    fn new() -> Result<Self, SerialError> {
        let (reader, writer) = io::pipe().map_err(SerialError::Io)?;
        Ok(Self {
            reader,
            writer: Mutex::new(Some(writer)),
        })
    }

    fn read_fd(&self) -> std::os::fd::RawFd {
        use std::os::fd::AsRawFd as _;
        self.reader.as_raw_fd()
    }

    fn trigger(&self) {
        use std::io::Write as _;
        if let Ok(mut guard) = self.writer.lock()
            && let Some(mut writer) = guard.take()
        {
            let _ = writer.write(&[1u8]);
        }
    }

    fn wait_timeout(&self, timeout: Duration) -> Result<bool, SerialError> {
        use nix::errno::Errno;
        use nix::poll::{PollFd, PollFlags, poll};

        let mut pfd = [PollFd::new(self.read_fd(), PollFlags::POLLIN)];
        match poll(&mut pfd, duration_to_poll_ms(timeout)) {
            Ok(0) => Ok(false),
            Ok(_) => Ok(pfd[0].revents().is_some_and(|events| !events.is_empty())),
            Err(Errno::EINTR) => Ok(false),
            Err(err) => Err(SerialError::Io(io::Error::from(err))),
        }
    }
}

#[cfg(windows)]
struct WakeState {
    stopped: bool,
    generation: u64,
}

#[cfg(windows)]
struct WakeSignal {
    state: Mutex<WakeState>,
    cv: Condvar,
}

#[cfg(windows)]
impl WakeSignal {
    fn new() -> Result<Self, SerialError> {
        Ok(Self {
            state: Mutex::new(WakeState {
                stopped: false,
                generation: 0,
            }),
            cv: Condvar::new(),
        })
    }

    fn trigger(&self) {
        let mut state = self.state.lock().unwrap_or_else(|err| err.into_inner());
        state.stopped = true;
        self.cv.notify_all();
    }

    fn reconfigure(&self) {
        let mut state = self.state.lock().unwrap_or_else(|err| err.into_inner());
        state.generation = state.generation.wrapping_add(1);
        self.cv.notify_all();
    }

    fn generation(&self) -> u64 {
        self.state
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .generation
    }

    fn wait_timeout(&self, timeout: Duration) -> bool {
        let state = self.state.lock().unwrap_or_else(|err| err.into_inner());
        if state.stopped {
            return true;
        }
        let (guard, _) = self
            .cv
            .wait_timeout_while(state, timeout, |s| !s.stopped)
            .unwrap_or_else(|err| err.into_inner());
        guard.stopped
    }

    fn wait_timeout_for_generation(&self, timeout: Duration, expected_gen: u64) -> bool {
        let state = self.state.lock().unwrap_or_else(|err| err.into_inner());
        if state.stopped {
            return true;
        }
        if state.generation != expected_gen {
            return false;
        }
        let (guard, _) = self
            .cv
            .wait_timeout_while(state, timeout, |s| !s.stopped && s.generation == expected_gen)
            .unwrap_or_else(|err| err.into_inner());
        guard.stopped
    }
}

#[cfg(unix)]
fn set_nonblocking(fd: std::os::fd::RawFd) -> Result<(), SerialError> {
    use nix::fcntl::{FcntlArg, OFlag, fcntl};

    let current = fcntl(fd, FcntlArg::F_GETFL).map_err(|err| SerialError::Io(io::Error::from(err)))?;
    let flags = OFlag::from_bits_truncate(current) | OFlag::O_NONBLOCK;
    fcntl(fd, FcntlArg::F_SETFL(flags)).map_err(|err| SerialError::Io(io::Error::from(err)))?;
    Ok(())
}

#[cfg(unix)]
fn duration_to_poll_ms(duration: Duration) -> nix::libc::c_int {
    let ms = duration.as_millis();
    if ms == 0 && !duration.is_zero() {
        1
    } else {
        nix::libc::c_int::try_from(ms).unwrap_or(nix::libc::c_int::MAX)
    }
}

#[cfg(target_os = "macos")]
fn is_macos_pty_path(path: &Path) -> bool {
    let canonical = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let Some(file_name) = canonical.file_name().and_then(|s| s.to_str()) else {
        return false;
    };
    let Some(parent) = canonical.parent() else {
        return false;
    };
    if parent != Path::new("/dev") {
        return false;
    }
    file_name
        .strip_prefix("ttys")
        .is_some_and(|rest| !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
}

fn try_alloc_buffer(len: usize) -> Result<Vec<u8>, SerialError> {
    let mut buf = Vec::new();
    buf.try_reserve_exact(len)
        .map_err(|err| SerialError::Io(io::Error::new(io::ErrorKind::OutOfMemory, err)))?;
    buf.resize(len, 0);
    Ok(buf)
}

fn subscriber_channel_capacity(read_chunk_size: usize) -> usize {
    (MAX_SUBSCRIBER_QUEUE_BYTES / read_chunk_size.max(1)).clamp(1, MAX_SUBSCRIBER_QUEUED_CHUNKS)
}

fn join_if_other_thread(handle: Option<JoinHandle<()>>) {
    if let Some(handle) = handle
        && handle.thread().id() != std::thread::current().id()
    {
        let _ = handle.join();
    }
}

/// Shared cancellation token observed across explicit `close()`, `stop()`, and JS callback execution.
///
/// Natural device EOF/HUP does not set this token, allowing receivers to drain already-queued final frames.
#[derive(Clone)]
pub(crate) struct CancellationToken {
    conn_open: Arc<AtomicBool>,
    sub_cancelled: Arc<AtomicBool>,
    sub_notify: Arc<Notify>,
    close_notify: Arc<Notify>,
}

impl CancellationToken {
    pub(crate) fn is_cancelled(&self) -> bool {
        !self.conn_open.load(Ordering::Acquire) || self.sub_cancelled.load(Ordering::Acquire)
    }

    pub(crate) fn sub_notifier(&self) -> &Arc<Notify> {
        &self.sub_notify
    }

    pub(crate) fn close_notifier(&self) -> &Arc<Notify> {
        &self.close_notify
    }
}

struct WriteHandoffState {
    caller_alive: bool,
    worker_done: bool,
    write_guard: Option<tokio::sync::OwnedMutexGuard<()>>,
    payload: Option<Vec<u8>>,
}

/// Synchronizes `write_lock` and payload lifetime between a blocking write worker and its async
/// caller so cancelled/timed-out queued writes immediately release both `write_lock` and the
/// queued `Vec<u8>` buffer while already-running workers retain exclusive write access until done.
struct WriteHandoffSlot {
    inner: Mutex<WriteHandoffState>,
}

impl WriteHandoffSlot {
    fn new(write_guard: tokio::sync::OwnedMutexGuard<()>, payload: Vec<u8>) -> Self {
        Self {
            inner: Mutex::new(WriteHandoffState {
                caller_alive: true,
                worker_done: false,
                write_guard: Some(write_guard),
                payload: Some(payload),
            }),
        }
    }

    fn take_payload(&self) -> Option<Vec<u8>> {
        self.inner
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .payload
            .take()
    }

    fn worker_finish(&self) {
        let (guard_to_drop, payload_to_drop) = {
            let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
            inner.worker_done = true;
            if !inner.caller_alive {
                (inner.write_guard.take(), inner.payload.take())
            } else {
                (None, None)
            }
        };
        drop(payload_to_drop);
        drop(guard_to_drop);
    }

    fn caller_detach(&self, worker_never_started: bool) {
        let (guard_to_drop, payload_to_drop) = {
            let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
            inner.caller_alive = false;
            if worker_never_started {
                inner.worker_done = true;
                (inner.write_guard.take(), inner.payload.take())
            } else if inner.worker_done {
                (inner.write_guard.take(), inner.payload.take())
            } else {
                (None, None)
            }
        };
        drop(payload_to_drop);
        drop(guard_to_drop);
    }
}

struct WorkerWriteGuard {
    slot: Arc<WriteHandoffSlot>,
}

impl Drop for WorkerWriteGuard {
    fn drop(&mut self) {
        self.slot.worker_finish();
    }
}

struct WriteCancelGuard {
    slot: Arc<WriteHandoffSlot>,
    cancelled: Arc<AtomicBool>,
    handoff: Arc<AtomicU8>,
    completed: bool,
}

impl WriteCancelGuard {
    fn mark_completed(&mut self) {
        self.completed = true;
    }
}

impl Drop for WriteCancelGuard {
    fn drop(&mut self) {
        if !self.completed {
            self.cancelled.store(true, Ordering::Release);
            let worker_never_started = self
                .handoff
                .compare_exchange(
                    READ_HANDOFF_PENDING,
                    READ_HANDOFF_TIMED_OUT,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok();
            self.slot.caller_detach(worker_never_started);
        }
    }
}

struct ReadDeliveryState {
    caller_alive: bool,
    worker_done: bool,
    bytes: Option<Vec<u8>>,
    read_guard: Option<tokio::sync::OwnedMutexGuard<()>>,
}

/// Synchronizes handoff of consumed bytes and `read_lock` release between a direct-read blocking
/// worker and its async caller so timeout or Future cancellation can never drop, duplicate, or
/// reorder bytes already read from the OS.
struct ReadDeliverySlot {
    state: Arc<SerialState>,
    inner: Mutex<ReadDeliveryState>,
}

impl ReadDeliverySlot {
    fn new(state: Arc<SerialState>, read_guard: tokio::sync::OwnedMutexGuard<()>) -> Self {
        Self {
            state,
            inner: Mutex::new(ReadDeliveryState {
                caller_alive: true,
                worker_done: false,
                bytes: None,
                read_guard: Some(read_guard),
            }),
        }
    }

    /// Called by the blocking worker after consuming `bytes` from the OS or pending buffer
    /// (while `read_guard` is still held by this slot).
    fn deliver_or_stash(&self, bytes: Vec<u8>) {
        if bytes.is_empty() {
            return;
        }
        let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
        if inner.caller_alive {
            inner.bytes = Some(bytes);
        } else {
            // Stash to the front while still holding `inner` so `read_guard` cannot be released
            // before recovery completes and FIFO order with any remaining buffered bytes is preserved.
            self.state.stash_pending_read_bytes_front(&bytes);
        }
    }

    /// Called when the blocking worker exits or is aborted before starting. Releases `read_guard`
    /// only if the caller has already detached.
    fn worker_finish(&self) {
        let guard_to_drop = {
            let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
            inner.worker_done = true;
            if !inner.caller_alive {
                inner.read_guard.take()
            } else {
                None
            }
        };
        drop(guard_to_drop);
    }

    /// Called by the async caller upon completion or timeout to claim any delivered bytes and detach.
    /// When `worker_never_started` is true (`READ_HANDOFF_PENDING -> READ_HANDOFF_TIMED_OUT` won),
    /// `read_guard` is released immediately even if the aborted blocking task is still queued.
    fn claim_and_detach(&self, worker_never_started: bool) -> Option<Vec<u8>> {
        let (bytes, guard_to_drop) = {
            let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
            inner.caller_alive = false;
            if worker_never_started {
                inner.worker_done = true;
            }
            let bytes = inner.bytes.take();
            let guard = if inner.worker_done {
                inner.read_guard.take()
            } else {
                None
            };
            (bytes, guard)
        };
        drop(guard_to_drop);
        bytes
    }

    /// Called if the async Future is dropped or closed before claiming: stashes any already-delivered
    /// bytes to the front of `pending_read_buf` while still holding `inner` lock so `worker_finish()`
    /// cannot release `read_guard` before the stash completes.
    /// When `worker_never_started` is true (`READ_HANDOFF_PENDING -> READ_HANDOFF_TIMED_OUT` won),
    /// `read_guard` is released immediately even if the aborted blocking task is still queued.
    fn detach_and_stash(&self, worker_never_started: bool) {
        let guard_to_drop = {
            let mut inner = self.inner.lock().unwrap_or_else(|err| err.into_inner());
            inner.caller_alive = false;
            if worker_never_started {
                inner.worker_done = true;
            }
            if let Some(bytes) = inner.bytes.take() {
                self.state.stash_pending_read_bytes_front(&bytes);
                #[cfg(all(test, unix))]
                test_hooks::run_after_detach_stash();
            }
            if inner.worker_done {
                inner.read_guard.take()
            } else {
                None
            }
        };
        drop(guard_to_drop);
    }
}

struct WorkerDeliveryGuard {
    delivery: Arc<ReadDeliverySlot>,
}

impl Drop for WorkerDeliveryGuard {
    fn drop(&mut self) {
        #[cfg(all(test, unix))]
        test_hooks::run_before_worker_finish();
        self.delivery.worker_finish();
    }
}

struct ReadDeliveryGuard {
    delivery: Arc<ReadDeliverySlot>,
    cancelled: Arc<AtomicBool>,
    handoff: Arc<AtomicU8>,
    completed: bool,
}

impl ReadDeliveryGuard {
    fn mark_completed(&mut self) {
        self.completed = true;
    }
}

impl Drop for ReadDeliveryGuard {
    fn drop(&mut self) {
        if !self.completed {
            self.cancelled.store(true, Ordering::Release);
            let worker_never_started = self
                .handoff
                .compare_exchange(
                    READ_HANDOFF_PENDING,
                    READ_HANDOFF_TIMED_OUT,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok();
            self.delivery.detach_and_stash(worker_never_started);
        }
        let mut lifecycle = self
            .delivery
            .state
            .lifecycle
            .lock()
            .unwrap_or_else(|err| err.into_inner());
        lifecycle.active_direct_reads = lifecycle.active_direct_reads.saturating_sub(1);
        if lifecycle.active_direct_reads == 0 {
            self.delivery.state.in_flight_cv.notify_all();
        }
    }
}

#[derive(Clone, Copy)]
enum InFlightKind {
    Write,
    DirectRead,
    ReaderThread,
}

struct InFlightOpGuard {
    state: Arc<SerialState>,
    kind: InFlightKind,
}

impl Drop for InFlightOpGuard {
    fn drop(&mut self) {
        let mut lifecycle = self.state.lifecycle.lock().unwrap_or_else(|err| err.into_inner());
        lifecycle.in_flight_ops = lifecycle.in_flight_ops.saturating_sub(1);
        match self.kind {
            InFlightKind::Write => {},
            InFlightKind::DirectRead => {
                lifecycle.direct_reads_in_flight = lifecycle.direct_reads_in_flight.saturating_sub(1);
            },
            InFlightKind::ReaderThread => {
                lifecycle.reader_threads_in_flight = lifecycle.reader_threads_in_flight.saturating_sub(1);
                if lifecycle.reader_threads_in_flight == 0 {
                    lifecycle.reader_thread_id = None;
                }
            },
        }
        if lifecycle.in_flight_ops <= 1
            || lifecycle.reader_threads_in_flight == 0
            || lifecycle.direct_reads_in_flight == 0
        {
            self.state.in_flight_cv.notify_all();
        }
    }
}

struct ReaderExitGuard {
    state: Arc<SerialState>,
    driver_id: u64,
}

impl Drop for ReaderExitGuard {
    fn drop(&mut self) {
        self.state.on_reader_thread_exit(self.driver_id);
    }
}

struct SubscriberEntry {
    id: u64,
    tx: mpsc::Sender<Vec<u8>>,
    chunk_size: usize,
    cancelled: Arc<AtomicBool>,
    cancel_notify: Arc<Notify>,
}

struct ReaderDriver {
    id: u64,
    stop_flag: Arc<AtomicBool>,
    exited: Arc<AtomicBool>,
    chunk_size: Arc<AtomicUsize>,
    poll_interval_ms: Arc<AtomicU64>,
    wake: Arc<WakeSignal>,
    join_handle: Option<JoinHandle<()>>,
}

#[derive(Default)]
struct ReaderHub {
    next_sub_id: u64,
    next_driver_id: u64,
    subscribers: Vec<SubscriberEntry>,
    driver: Option<ReaderDriver>,
}

impl ReaderHub {
    fn sync_driver_chunk_size(&self) {
        if let Some(driver) = &self.driver
            && let Some(max_chunk) = self.subscribers.iter().map(|sub| sub.chunk_size).max()
        {
            driver.chunk_size.store(max_chunk, Ordering::Release);
        }
    }

    /// Removes exited drivers and closed/cancelled subscribers without dropping any removed
    /// `SubscriberEntry` (and its `mpsc::Sender`) while `hub` is locked.
    ///
    /// Callers MUST drop `removed` and join any returned `JoinHandle` only AFTER releasing
    /// the `hub` lock, because dropping the last `Sender` can synchronously invoke a receiver's
    /// `Waker` which may re-enter `ReaderSubscription::stop()`.
    fn prune_stale(&mut self, removed: &mut Vec<SubscriberEntry>) -> Option<JoinHandle<()>> {
        if let Some(driver) = &self.driver
            && driver.exited.load(Ordering::Acquire)
        {
            let handle = self
                .driver
                .take()
                .and_then(|mut finished| finished.join_handle.take());
            removed.append(&mut self.subscribers);
            return handle;
        }

        extract_removed_subscribers(&mut self.subscribers, removed, |sub| {
            !sub.cancelled.load(Ordering::Acquire) && !sub.tx.is_closed()
        });

        if self.subscribers.is_empty()
            && let Some(mut driver) = self.driver.take()
        {
            driver.stop_flag.store(true, Ordering::Release);
            driver.wake.trigger();
            return driver.join_handle.take();
        }

        self.sync_driver_chunk_size();
        None
    }
}

/// Retains subscribers matching `keep` and appends removed entries into `removed` without dropping
/// them, so callers can drop the removed `mpsc::Sender`s after releasing `hub`.
fn extract_removed_subscribers(
    subscribers: &mut Vec<SubscriberEntry>,
    removed: &mut Vec<SubscriberEntry>,
    keep: impl Fn(&SubscriberEntry) -> bool,
) {
    let mut kept = Vec::with_capacity(subscribers.len());
    for sub in subscribers.drain(..) {
        if keep(&sub) {
            kept.push(sub);
        } else {
            removed.push(sub);
        }
    }
    *subscribers = kept;
}

struct PortLifecycle {
    open: bool,
    port: Option<NativePort>,
    close_wake: Option<Arc<WakeSignal>>,
    in_flight_ops: usize,
    active_direct_reads: usize,
    direct_reads_in_flight: usize,
    reader_threads_in_flight: usize,
    reader_thread_id: Option<ThreadId>,
    reader_generation: u64,
}

/// Shared connection state coordinating lifecycle, reader fan-out, and interruptible I/O.
///
/// Lock order is strictly `hub` -> `lifecycle` -> `pending_read_buf` -> `wake`.
pub(crate) struct SerialState {
    port_name: String,
    timeout: Duration,
    open_fast: Arc<AtomicBool>,
    close_notify: Arc<Notify>,
    read_lock: Arc<tokio::sync::Mutex<()>>,
    write_lock: Arc<tokio::sync::Mutex<()>>,
    hub: Mutex<ReaderHub>,
    lifecycle: Mutex<PortLifecycle>,
    pending_read_buf: Mutex<VecDeque<u8>>,
    in_flight_cv: Condvar,
}

impl SerialState {
    fn is_open(&self) -> bool {
        self.open_fast.load(Ordering::Acquire)
    }

    fn stash_pending_read_bytes(&self, bytes: &[u8]) {
        if bytes.is_empty() || !self.is_open() {
            return;
        }
        let mut pending = self
            .pending_read_buf
            .lock()
            .unwrap_or_else(|err| err.into_inner());
        if self.is_open() {
            pending.extend(bytes.iter().copied());
        }
    }

    fn stash_pending_read_bytes_front(&self, bytes: &[u8]) {
        if bytes.is_empty() || !self.is_open() {
            return;
        }
        let mut pending = self
            .pending_read_buf
            .lock()
            .unwrap_or_else(|err| err.into_inner());
        if self.is_open() {
            for &byte in bytes.iter().rev() {
                pending.push_front(byte);
            }
        }
    }

    fn has_pending_read_bytes(&self) -> bool {
        !self
            .pending_read_buf
            .lock()
            .unwrap_or_else(|err| err.into_inner())
            .is_empty()
    }

    fn drain_pending_read_bytes(&self, max_len: usize) -> Vec<u8> {
        let mut pending = self
            .pending_read_buf
            .lock()
            .unwrap_or_else(|err| err.into_inner());
        let take = pending.len().min(max_len);
        if take == 0 {
            return Vec::new();
        }
        pending.drain(..take).collect()
    }

    fn clone_boxed_port(self: &Arc<Self>) -> Result<Box<dyn SysSerialPort>, SerialError> {
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        let guard = self
            .lifecycle
            .lock()
            .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
        if !guard.open {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        let inner = guard
            .port
            .as_ref()
            .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;

        #[cfg(unix)]
        {
            let dup = duplicate_io_handle(inner)?;
            Ok(Box::new(UnixClonedPort {
                fd: dup,
                control: Arc::clone(inner),
                port_name: self.port_name.clone(),
                timeout: self.timeout,
            }))
        }

        #[cfg(windows)]
        {
            let cloned = inner.try_clone_native()?;
            Ok(Box::new(WindowsClonedPort {
                port: cloned,
                port_name: self.port_name.clone(),
                timeout: self.timeout,
            }))
        }
    }

    #[cfg(unix)]
    fn write_zero_timeout_inline(
        self: &Arc<Self>,
        data: &[u8],
        expected_written: u32,
    ) -> Result<u32, SerialError> {
        use nix::errno::Errno;

        let _write_guard = self.write_lock.clone().try_lock_owned().map_err(|_| {
            SerialError::Io(io::Error::new(io::ErrorKind::TimedOut, "serial write timed out"))
        })?;
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if data.is_empty() {
            return Ok(0);
        }

        let io_handle = {
            let mut lifecycle = self
                .lifecycle
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            if !lifecycle.open {
                return Err(SerialError::Closed("serial port is closed".to_owned()));
            }
            let inner = lifecycle
                .port
                .as_ref()
                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
            let dup = duplicate_io_handle(inner)?;
            lifecycle.in_flight_ops += 1;
            dup
        };

        let _op_guard = InFlightOpGuard {
            state: Arc::clone(self),
            kind: InFlightKind::Write,
        };

        let fd = io_handle.as_raw_fd();
        let mut offset = 0usize;
        let result = loop {
            match nix::unistd::write(fd, &data[offset..]) {
                Ok(0) => {
                    break Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::WriteZero,
                        "serial port accepted zero bytes",
                    )));
                },
                Ok(n) => {
                    offset += n;
                    if offset >= data.len() {
                        break Ok(expected_written);
                    }
                },
                Err(Errno::EINTR) => {},
                Err(Errno::EAGAIN) => {
                    break Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                },
                Err(err) => break Err(SerialError::Io(io::Error::from(err))),
            }
        };

        drop(io_handle);
        result
    }

    pub(crate) async fn write_all(self: &Arc<Self>, data: Vec<u8>) -> Result<u32, SerialError> {
        let expected_written = validate_write_len(data.len())?;
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }

        let allow_zero_attempt = self.timeout.is_zero();

        #[cfg(unix)]
        if allow_zero_attempt {
            return self.write_zero_timeout_inline(&data, expected_written);
        }

        let deadline = checked_deadline(Instant::now(), self.timeout)?;
        let start_deadline = if allow_zero_attempt {
            #[cfg(windows)]
            {
                checked_deadline(Instant::now(), WINDOWS_ZERO_WRITE_WAIT_LIMIT)?
            }
            #[cfg(not(windows))]
            {
                deadline
            }
        } else {
            deadline
        };

        let write_guard = if allow_zero_attempt {
            self.write_lock.clone().try_lock_owned().map_err(|_| {
                SerialError::Io(io::Error::new(io::ErrorKind::TimedOut, "serial write timed out"))
            })?
        } else {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timed out",
                )));
            }
            match race_with_close(self, tokio::time::timeout(remaining, self.write_lock.clone().lock_owned()))
                .await
            {
                CloseOr::Closed => return Err(SerialError::Closed("serial port is closed".to_owned())),
                CloseOr::Ready(Ok(guard)) => guard,
                CloseOr::Ready(Err(_)) => {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                },
            }
        };

        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if Instant::now() >= start_deadline {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                "serial write timed out",
            )));
        }

        let cancelled = Arc::new(AtomicBool::new(false));
        let handoff = Arc::new(AtomicU8::new(READ_HANDOFF_PENDING));
        let slot = Arc::new(WriteHandoffSlot::new(write_guard, data));
        let mut cancel_guard = WriteCancelGuard {
            slot: Arc::clone(&slot),
            cancelled: cancelled.clone(),
            handoff: handoff.clone(),
            completed: false,
        };
        let worker_cancelled = cancelled.clone();
        let worker_handoff = handoff.clone();
        let worker_slot = Arc::clone(&slot);
        let worker_guard = WorkerWriteGuard {
            slot: Arc::clone(&slot),
        };
        let state = Arc::clone(self);

        let mut join_handle = tokio::task::spawn_blocking(move || {
            let _worker_guard = worker_guard;
            if worker_cancelled.load(Ordering::Acquire) {
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "serial write cancelled",
                )));
            }
            if Instant::now() >= start_deadline {
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timed out",
                )));
            }

            let (mut io_handle, close_wake) = {
                let mut lifecycle = state
                    .lifecycle
                    .lock()
                    .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                if worker_cancelled.load(Ordering::Acquire) {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::Interrupted,
                        "serial write cancelled",
                    )));
                }
                if !lifecycle.open {
                    return Err(SerialError::Closed("serial port is closed".to_owned()));
                }
                if Instant::now() >= start_deadline {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                }
                if worker_handoff
                    .compare_exchange(
                        READ_HANDOFF_PENDING,
                        READ_HANDOFF_RUNNING,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_err()
                {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::Interrupted,
                        "serial write cancelled",
                    )));
                }
                let inner = lifecycle
                    .port
                    .as_ref()
                    .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                let close_wake = lifecycle
                    .close_wake
                    .as_ref()
                    .map(Arc::clone)
                    .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                let dup = duplicate_io_handle(inner)?;
                lifecycle.in_flight_ops += 1;
                (dup, close_wake)
            };

            let _op_guard = InFlightOpGuard {
                state: Arc::clone(&state),
                kind: InFlightKind::Write,
            };

            let Some(data) = worker_slot.take_payload() else {
                drop(io_handle);
                drop(close_wake);
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "serial write cancelled",
                )));
            };

            let write_result = write_all_platform(
                &mut io_handle,
                &data,
                start_deadline,
                allow_zero_attempt,
                &worker_cancelled,
                &state.open_fast,
                &close_wake,
            );
            drop(io_handle);
            drop(close_wake);
            write_result?;
            Ok::<u32, SerialError>(expected_written)
        });

        let wait_limit = start_deadline.saturating_duration_since(Instant::now());

        let result = match race_with_close(self, tokio::time::timeout(wait_limit, &mut join_handle)).await {
            CloseOr::Closed => {
                cancelled.store(true, Ordering::Release);
                let worker_never_started = handoff
                    .compare_exchange(
                        READ_HANDOFF_PENDING,
                        READ_HANDOFF_TIMED_OUT,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_ok();
                if worker_never_started {
                    join_handle.abort();
                }
                slot.caller_detach(worker_never_started);
                Err(SerialError::Closed("serial port is closed".to_owned()))
            },
            CloseOr::Ready(Ok(joined)) => {
                slot.caller_detach(false);
                joined.map_err(|err| SerialError::Io(io::Error::other(err)))?
            },
            CloseOr::Ready(Err(_)) => {
                cancelled.store(true, Ordering::Release);
                let worker_never_started = handoff
                    .compare_exchange(
                        READ_HANDOFF_PENDING,
                        READ_HANDOFF_TIMED_OUT,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_ok();
                if worker_never_started {
                    join_handle.abort();
                }
                slot.caller_detach(worker_never_started);
                Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timed out",
                )))
            },
        };

        cancel_guard.mark_completed();
        result
    }

    fn read_zero_timeout_inline(self: &Arc<Self>, cap: usize) -> Result<Vec<u8>, SerialError> {
        let _read_guard = match self.read_lock.clone().try_lock_owned() {
            Ok(guard) => guard,
            Err(_) => return Ok(Vec::new()),
        };
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }

        let mut dropped_subs = Vec::new();
        let stale_handle = {
            let mut hub = self
                .hub
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            let stale = hub.prune_stale(&mut dropped_subs);
            if hub.driver.is_some() && !hub.subscribers.is_empty() {
                return Err(SerialError::Busy(
                    "serial port has an active reader subscription; stop onData before calling read()"
                        .to_owned(),
                ));
            }
            stale
        };
        drop(dropped_subs);
        join_if_other_thread(stale_handle);

        #[cfg_attr(unix, allow(unused_mut))]
        let mut io_handle = {
            let hub = self
                .hub
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            if hub.driver.is_some() && !hub.subscribers.is_empty() {
                return Err(SerialError::Busy(
                    "serial port has an active reader subscription; stop onData before calling read()"
                        .to_owned(),
                ));
            }
            let mut lifecycle = self
                .lifecycle
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            if !lifecycle.open {
                return Err(SerialError::Closed("serial port is closed".to_owned()));
            }
            if lifecycle.reader_threads_in_flight > 0 {
                return Ok(Vec::new());
            }
            let buffered = self.drain_pending_read_bytes(cap);
            if !buffered.is_empty() {
                return Ok(buffered);
            }
            let inner = lifecycle
                .port
                .as_ref()
                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
            let dup = duplicate_io_handle(inner)?;
            lifecycle.in_flight_ops += 1;
            lifecycle.direct_reads_in_flight += 1;
            dup
        };

        let _op_guard = InFlightOpGuard {
            state: Arc::clone(self),
            kind: InFlightKind::DirectRead,
        };

        let mut buf = try_alloc_buffer(cap)?;

        #[cfg(unix)]
        let read_result = {
            use nix::errno::Errno;
            match nix::unistd::read(io_handle.as_raw_fd(), &mut buf) {
                Ok(n) => Ok(n),
                Err(Errno::EAGAIN | Errno::EINTR) => Ok(0),
                Err(err) => Err(SerialError::Io(io::Error::from(err))),
            }
        };

        #[cfg(windows)]
        let read_result = {
            use std::io::Read as _;
            match io_handle.bytes_to_read() {
                Ok(0) => Ok(0),
                Ok(available) => {
                    let to_read = usize::try_from(available).unwrap_or(buf.len()).min(buf.len());
                    match io_handle.read(&mut buf[..to_read]) {
                        Ok(n) => Ok(n),
                        Err(err)
                            if matches!(
                                err.kind(),
                                io::ErrorKind::TimedOut
                                    | io::ErrorKind::WouldBlock
                                    | io::ErrorKind::Interrupted
                            ) =>
                        {
                            Ok(0)
                        },
                        Err(err) => Err(SerialError::Io(err)),
                    }
                },
                Err(err) => Err(SerialError::Backend(err)),
            }
        };

        drop(io_handle);
        let n = read_result?;
        buf.truncate(n);
        Ok(buf)
    }

    pub(crate) async fn read_chunk(self: &Arc<Self>, max_bytes: u32) -> Result<Vec<u8>, SerialError> {
        if max_bytes == 0 {
            return Err(SerialError::Range("maxBytes must be greater than 0".to_owned()));
        }
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }

        let cap = usize::try_from(max_bytes)
            .unwrap_or(65_536)
            .min(MAX_READ_CHUNK_SIZE);
        let allow_zero_attempt = self.timeout.is_zero();

        if allow_zero_attempt {
            return self.read_zero_timeout_inline(cap);
        }

        let deadline = checked_deadline(Instant::now(), self.timeout)?;

        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Ok(Vec::new());
        }
        let read_guard =
            match race_with_close(self, tokio::time::timeout(remaining, self.read_lock.clone().lock_owned()))
                .await
            {
                CloseOr::Closed => return Err(SerialError::Closed("serial port is closed".to_owned())),
                CloseOr::Ready(Ok(guard)) => guard,
                CloseOr::Ready(Err(_)) => return Ok(Vec::new()),
            };

        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }

        if Instant::now() >= deadline {
            return Ok(Vec::new());
        }

        let mut dropped_subs = Vec::new();
        let stale_handle = {
            let mut hub = self
                .hub
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            let stale = hub.prune_stale(&mut dropped_subs);
            if hub.driver.is_some() && !hub.subscribers.is_empty() {
                return Err(SerialError::Busy(
                    "serial port has an active reader subscription; stop onData before calling read()"
                        .to_owned(),
                ));
            }
            let mut lifecycle = self
                .lifecycle
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            if !lifecycle.open {
                return Err(SerialError::Closed("serial port is closed".to_owned()));
            }
            if stale.is_none() && lifecycle.reader_threads_in_flight == 0 {
                let buffered = self.drain_pending_read_bytes(cap);
                if !buffered.is_empty() {
                    return Ok(buffered);
                }
            }
            lifecycle.active_direct_reads += 1;
            stale
        };
        drop(dropped_subs);

        let cancelled = Arc::new(AtomicBool::new(false));
        let handoff = Arc::new(AtomicU8::new(READ_HANDOFF_PENDING));
        let delivery = Arc::new(ReadDeliverySlot::new(Arc::clone(self), read_guard));
        let mut delivery_guard = ReadDeliveryGuard {
            delivery: Arc::clone(&delivery),
            cancelled: cancelled.clone(),
            handoff: handoff.clone(),
            completed: false,
        };

        let worker_cancelled = cancelled.clone();
        let worker_handoff = handoff.clone();
        let worker_delivery = Arc::clone(&delivery);
        let worker_guard = WorkerDeliveryGuard {
            delivery: Arc::clone(&delivery),
        };
        let state = Arc::clone(self);

        let mut join_handle = tokio::task::spawn_blocking(move || {
            let _worker_guard = worker_guard;
            join_if_other_thread(stale_handle);

            if worker_cancelled.load(Ordering::Acquire) {
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::Interrupted,
                    "serial read cancelled",
                )));
            }
            if Instant::now() >= deadline {
                return Ok(());
            }

            let (mut io_handle, close_wake) = loop {
                let mut dropped_subs = Vec::new();
                let stale = {
                    let mut hub = state
                        .hub
                        .lock()
                        .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                    let stale = hub.prune_stale(&mut dropped_subs);
                    if stale.is_none() {
                        if hub.driver.is_some() && !hub.subscribers.is_empty() {
                            return Err(SerialError::Busy(
                                "serial port has an active reader subscription; stop onData before calling read()"
                                    .to_owned(),
                            ));
                        }
                        let mut lifecycle = state
                            .lifecycle
                            .lock()
                            .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                        if worker_cancelled.load(Ordering::Acquire) {
                            return Err(SerialError::Io(io::Error::new(
                                io::ErrorKind::Interrupted,
                                "serial read cancelled",
                            )));
                        }
                        if !lifecycle.open {
                            return Err(SerialError::Closed("serial port is closed".to_owned()));
                        }
                        if Instant::now() >= deadline {
                            return Ok(());
                        }
                        if lifecycle.reader_threads_in_flight == 0 {
                            if worker_handoff
                                .compare_exchange(
                                    READ_HANDOFF_PENDING,
                                    READ_HANDOFF_RUNNING,
                                    Ordering::AcqRel,
                                    Ordering::Acquire,
                                )
                                .is_err()
                            {
                                return Ok(());
                            }
                            let buffered = state.drain_pending_read_bytes(cap);
                            if !buffered.is_empty() {
                                // Keep `hub` held until `deliver_or_stash` finishes so a concurrent
                                // `spawn_reader()` after Future cancellation cannot drain remaining
                                // bytes before `buffered` is restored to the front of `pending_read_buf`.
                                drop(lifecycle);
                                #[cfg(all(test, unix))]
                                test_hooks::run_before_pending_deliver();
                                worker_delivery.deliver_or_stash(buffered);
                                drop(hub);
                                drop(dropped_subs);
                                return Ok(());
                            }
                            let inner = lifecycle
                                .port
                                .as_ref()
                                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                            let close_wake = lifecycle
                                .close_wake
                                .as_ref()
                                .map(Arc::clone)
                                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                            let dup = duplicate_io_handle(inner)?;
                            lifecycle.in_flight_ops += 1;
                            lifecycle.direct_reads_in_flight += 1;
                            break (dup, close_wake);
                        }
                    }
                    stale
                };
                drop(dropped_subs);

                if stale.is_some() {
                    join_if_other_thread(stale);
                    continue;
                }

                let mut lifecycle = state
                    .lifecycle
                    .lock()
                    .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                while lifecycle.reader_threads_in_flight > 0
                    && lifecycle.open
                    && !worker_cancelled.load(Ordering::Acquire)
                {
                    let rem = deadline.saturating_duration_since(Instant::now());
                    if rem.is_zero() {
                        return Ok(());
                    }
                    let (guard, _) = state
                        .in_flight_cv
                        .wait_timeout(lifecycle, rem.min(IO_POLL_SLICE))
                        .unwrap_or_else(|err| err.into_inner());
                    lifecycle = guard;
                }
            };

            let _op_guard = InFlightOpGuard {
                state: Arc::clone(&state),
                kind: InFlightKind::DirectRead,
            };

            let mut buf = try_alloc_buffer(cap)?;
            let read_result = read_once_platform(
                &mut io_handle,
                &mut buf,
                deadline,
                false,
                &worker_cancelled,
                &state.open_fast,
                &close_wake,
            );
            drop(io_handle);
            drop(close_wake);

            let n = read_result?;
            buf.truncate(n);
            #[cfg(all(test, unix))]
            if !buf.is_empty() {
                test_hooks::run_after_direct_read();
            }
            worker_delivery.deliver_or_stash(buf);
            Ok::<(), SerialError>(())
        });

        let remaining = deadline.saturating_duration_since(Instant::now());
        let result = match race_with_close(self, tokio::time::timeout(remaining, &mut join_handle)).await {
            CloseOr::Closed => {
                cancelled.store(true, Ordering::Release);
                let worker_never_started = handoff
                    .compare_exchange(
                        READ_HANDOFF_PENDING,
                        READ_HANDOFF_TIMED_OUT,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_ok();
                if worker_never_started {
                    join_handle.abort();
                }
                delivery.detach_and_stash(worker_never_started);
                Err(SerialError::Closed("serial port is closed".to_owned()))
            },
            CloseOr::Ready(Ok(joined)) => {
                let outcome = joined.map_err(|err| SerialError::Io(io::Error::other(err)))?;
                let bytes = delivery.claim_and_detach(false).unwrap_or_default();
                outcome.map(|()| bytes)
            },
            CloseOr::Ready(Err(_)) => {
                cancelled.store(true, Ordering::Release);
                let worker_never_started = handoff
                    .compare_exchange(
                        READ_HANDOFF_PENDING,
                        READ_HANDOFF_TIMED_OUT,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_ok();
                if worker_never_started {
                    join_handle.abort();
                }
                // Claim any bytes already placed in the slot before detach; if the worker finishes
                // reading after this point, `deliver_or_stash` preserves them in `pending_read_buf`.
                // When `worker_never_started` is true, release `read_guard` immediately so queued
                // aborted tasks cannot hold `read_lock` while the blocking pool is saturated.
                let bytes = delivery
                    .claim_and_detach(worker_never_started)
                    .unwrap_or_default();
                Ok(bytes)
            },
        };

        delivery_guard.mark_completed();
        result
    }

    fn spawn_reader(
        self: &Arc<Self>,
        poll_interval: Duration,
        read_chunk_size: usize,
    ) -> Result<(mpsc::Receiver<Vec<u8>>, ReaderSubscription), SerialError> {
        if read_chunk_size == 0 || read_chunk_size > MAX_READ_CHUNK_SIZE {
            return Err(SerialError::Range(format!(
                "read_chunk_size must be between 1 and {MAX_READ_CHUNK_SIZE} bytes; got {read_chunk_size}"
            )));
        }

        let poll_ms = u64::try_from(poll_interval.as_millis())
            .unwrap_or(u64::MAX)
            .max(1);
        let channel_cap = subscriber_channel_capacity(read_chunk_size);

        loop {
            let stale_handle;
            let mut dropped_subs = Vec::new();
            let mut wait_target: Option<(bool, bool, u64)> = None;
            let result = {
                let mut hub = self
                    .hub
                    .lock()
                    .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                stale_handle = hub.prune_stale(&mut dropped_subs);
                if stale_handle.is_some() {
                    None
                } else {
                    let need_new_driver = hub.driver.is_none();
                    let driver_setup = {
                        let mut lifecycle = self
                            .lifecycle
                            .lock()
                            .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                        if !lifecycle.open {
                            return Err(SerialError::Closed("serial port is closed".to_owned()));
                        }
                        if lifecycle.active_direct_reads > 0 {
                            return Err(SerialError::Busy(
                                "serial port has an active direct read; await read() before starting onData"
                                    .to_owned(),
                            ));
                        }
                        let wait_direct = lifecycle.direct_reads_in_flight > 0;
                        let wait_old_reader = need_new_driver && lifecycle.reader_threads_in_flight > 0;
                        if wait_old_reader && lifecycle.reader_thread_id == Some(std::thread::current().id())
                        {
                            return Err(SerialError::Busy(
                                "cannot respawn serial reader synchronously from its own exiting reader thread; retry after callback returns"
                                    .to_owned(),
                            ));
                        }
                        if wait_direct || wait_old_reader {
                            wait_target = Some((wait_direct, wait_old_reader, lifecycle.reader_generation));
                            None
                        } else if need_new_driver {
                            let initial_buf = try_alloc_buffer(read_chunk_size)?;
                            let wake = Arc::new(WakeSignal::new()?);
                            let inner = lifecycle
                                .port
                                .as_ref()
                                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                            let reader_handle = duplicate_io_handle(inner)?;
                            lifecycle.in_flight_ops += 1;
                            lifecycle.reader_threads_in_flight += 1;
                            lifecycle.reader_generation = lifecycle.reader_generation.wrapping_add(1);
                            Some(Some((reader_handle, initial_buf, wake)))
                        } else {
                            Some(None)
                        }
                    };

                    match driver_setup {
                        None => None,
                        Some(maybe_setup) => {
                            if let Some((reader_handle, initial_buf, wake)) = maybe_setup {
                                let op_guard = InFlightOpGuard {
                                    state: Arc::clone(self),
                                    kind: InFlightKind::ReaderThread,
                                };
                                hub.next_driver_id = hub.next_driver_id.wrapping_add(1);
                                let driver_id = hub.next_driver_id;
                                let driver_stop = Arc::new(AtomicBool::new(false));
                                let driver_exited = Arc::new(AtomicBool::new(false));
                                let chunk_size = Arc::new(AtomicUsize::new(read_chunk_size));
                                let poll_interval_ms = Arc::new(AtomicU64::new(poll_ms));

                                let thread_state = Arc::clone(self);
                                let thread_stop = driver_stop.clone();
                                let thread_chunk = chunk_size.clone();
                                let thread_poll = poll_interval_ms.clone();
                                let thread_wake = wake.clone();

                                let spawn_res = std::thread::Builder::new()
                                    .name(format!("nsh-serial-reader:{}", self.port_name))
                                    .spawn(move || {
                                        let _op_guard = op_guard;
                                        let _exit_guard = ReaderExitGuard {
                                            state: Arc::clone(&thread_state),
                                            driver_id,
                                        };
                                        {
                                            let mut reader_handle = reader_handle;
                                            let mut buf = initial_buf;
                                            reader_loop_platform(
                                                &mut reader_handle,
                                                &mut buf,
                                                &thread_state,
                                                driver_id,
                                                &thread_stop,
                                                &thread_chunk,
                                                &thread_poll,
                                                &thread_wake,
                                            );
                                        }
                                    });

                                let join_handle = match spawn_res {
                                    Ok(handle) => handle,
                                    Err(err) => return Err(SerialError::Io(err)),
                                };

                                {
                                    let mut lifecycle =
                                        self.lifecycle.lock().unwrap_or_else(|err| err.into_inner());
                                    if lifecycle.reader_threads_in_flight > 0 {
                                        lifecycle.reader_thread_id = Some(join_handle.thread().id());
                                    }
                                }

                                hub.driver = Some(ReaderDriver {
                                    id: driver_id,
                                    stop_flag: driver_stop,
                                    exited: driver_exited,
                                    chunk_size,
                                    poll_interval_ms,
                                    wake,
                                    join_handle: Some(join_handle),
                                });
                            } else if let Some(driver) = &hub.driver {
                                driver.chunk_size.fetch_max(read_chunk_size, Ordering::AcqRel);
                                let prev = driver.poll_interval_ms.fetch_min(poll_ms, Ordering::AcqRel);
                                if poll_ms < prev {
                                    #[cfg(windows)]
                                    driver.wake.reconfigure();
                                }
                            }

                            hub.next_sub_id = hub.next_sub_id.wrapping_add(1);
                            let sub_id = hub.next_sub_id;
                            let (tx, rx) = mpsc::channel(channel_cap);
                            let sub_cancelled = Arc::new(AtomicBool::new(false));
                            let cancel_notify = Arc::new(Notify::new());
                            hub.subscribers.push(SubscriberEntry {
                                id: sub_id,
                                tx,
                                chunk_size: read_chunk_size,
                                cancelled: sub_cancelled.clone(),
                                cancel_notify: cancel_notify.clone(),
                            });

                            Some(Ok((
                                rx,
                                ReaderSubscription {
                                    id: sub_id,
                                    cancelled: sub_cancelled,
                                    cancel_notify,
                                    state: Arc::clone(self),
                                },
                            )))
                        },
                    }
                }
            };

            drop(dropped_subs);
            if let Some(res) = result {
                return res;
            }
            if stale_handle.is_some() {
                join_if_other_thread(stale_handle);
                continue;
            }
            if let Some((wait_direct, wait_old_reader, observed_gen)) = wait_target {
                // Release `hub` before waiting so stopping reader threads or winding-down
                // timed-out direct reads can finish without deadlock, then re-verify state.
                let lifecycle = self
                    .lifecycle
                    .lock()
                    .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                let still_waiting = lifecycle.open
                    && lifecycle.active_direct_reads == 0
                    && ((wait_direct && lifecycle.direct_reads_in_flight > 0)
                        || (wait_old_reader
                            && lifecycle.reader_threads_in_flight > 0
                            && lifecycle.reader_generation == observed_gen));
                if still_waiting {
                    let _guard = self
                        .in_flight_cv
                        .wait(lifecycle)
                        .unwrap_or_else(|err| err.into_inner());
                }
            }
        }
    }

    fn has_live_subscribers(&self, driver_id: u64) -> bool {
        let mut removed = Vec::new();
        let live = {
            let mut hub = match self.hub.lock() {
                Ok(guard) => guard,
                Err(_) => return false,
            };
            if !hub.driver.as_ref().is_some_and(|driver| driver.id == driver_id) {
                return false;
            }
            extract_removed_subscribers(&mut hub.subscribers, &mut removed, |sub| {
                !sub.cancelled.load(Ordering::Acquire) && !sub.tx.is_closed()
            });
            hub.sync_driver_chunk_size();
            !hub.subscribers.is_empty()
        };
        drop(removed);
        live
    }

    /// Sends `data` to snapshot targets outside `self.hub` so synchronous receiver `Waker::wake()`
    /// callbacks cannot deadlock re-entering `ReaderSubscription::stop()` / `close()`.
    ///
    /// Returns `(max_delivered_prefix, overflowed_any, failed_ids)` where `max_delivered_prefix`
    /// is the longest byte prefix of `data` successfully delivered to at least one subscriber.
    /// Subscribers evicted due to `TrySendError::Full` are marked cancelled and notified outside
    /// `self.hub` so stuck async JS listeners exit promptly while the port remains open.
    #[allow(clippy::type_complexity)]
    fn send_to_snapshot(
        targets: Vec<(u64, mpsc::Sender<Vec<u8>>, usize, Arc<AtomicBool>, Arc<Notify>)>,
        data: &[u8],
    ) -> (usize, bool, Vec<u64>) {
        let mut max_delivered_prefix = 0usize;
        let mut overflowed_any = false;
        let mut failed_ids = Vec::new();
        let mut overflowed_notifiers = Vec::new();

        for (sub_id, tx, chunk_size, cancelled, cancel_notify) in targets {
            if cancelled.load(Ordering::Acquire) || tx.is_closed() {
                failed_ids.push(sub_id);
                continue;
            }
            let mut sub_delivered = 0usize;
            for piece in data.chunks(chunk_size) {
                if cancelled.load(Ordering::Acquire) {
                    failed_ids.push(sub_id);
                    break;
                }
                match tx.try_send(piece.to_vec()) {
                    Ok(()) => {
                        sub_delivered += piece.len();
                    },
                    Err(mpsc::error::TrySendError::Full(_)) => {
                        overflowed_any = true;
                        cancelled.store(true, Ordering::Release);
                        overflowed_notifiers.push(cancel_notify);
                        failed_ids.push(sub_id);
                        break;
                    },
                    Err(mpsc::error::TrySendError::Closed(_)) => {
                        failed_ids.push(sub_id);
                        break;
                    },
                }
            }
            max_delivered_prefix = max_delivered_prefix.max(sub_delivered);
        }

        for notify in overflowed_notifiers {
            notify.notify_waiters();
        }

        (max_delivered_prefix, overflowed_any, failed_ids)
    }

    fn dispatch_pending_read_bytes(&self, driver_id: u64) -> bool {
        let mut removed_pre = Vec::new();
        let (drained, targets) = {
            let mut hub = match self.hub.lock() {
                Ok(guard) => guard,
                Err(_) => return false,
            };
            if !hub.driver.as_ref().is_some_and(|driver| driver.id == driver_id) {
                return false;
            }
            extract_removed_subscribers(&mut hub.subscribers, &mut removed_pre, |sub| {
                !sub.cancelled.load(Ordering::Acquire) && !sub.tx.is_closed()
            });
            if hub.subscribers.is_empty() {
                hub.sync_driver_chunk_size();
                return false;
            }
            let drained = self.drain_pending_read_bytes(MAX_READ_CHUNK_SIZE);
            if drained.is_empty() {
                return true;
            }
            let snapshot = hub
                .subscribers
                .iter()
                .map(|sub| {
                    (
                        sub.id,
                        sub.tx.clone(),
                        sub.chunk_size,
                        Arc::clone(&sub.cancelled),
                        Arc::clone(&sub.cancel_notify),
                    )
                })
                .collect::<Vec<_>>();
            (drained, snapshot)
        };
        drop(removed_pre);

        let (max_delivered_prefix, overflowed_any, failed_ids) = Self::send_to_snapshot(targets, &drained);

        let mut removed_post = Vec::new();
        let still_active = {
            let mut hub = match self.hub.lock() {
                Ok(guard) => guard,
                Err(_) => return false,
            };
            let driver_matches = hub.driver.as_ref().is_some_and(|driver| driver.id == driver_id);
            if driver_matches {
                extract_removed_subscribers(&mut hub.subscribers, &mut removed_post, |sub| {
                    !failed_ids.contains(&sub.id)
                        && !sub.cancelled.load(Ordering::Acquire)
                        && !sub.tx.is_closed()
                });
                hub.sync_driver_chunk_size();
            }
            if !overflowed_any && max_delivered_prefix < drained.len() && self.is_open() {
                self.stash_pending_read_bytes_front(&drained[max_delivered_prefix..]);
            }
            driver_matches && !hub.subscribers.is_empty()
        };
        drop(removed_post);
        still_active
    }

    fn dispatch_chunk(&self, driver_id: u64, data: &[u8]) -> bool {
        let mut removed_pre = Vec::new();
        let targets = {
            let mut hub = match self.hub.lock() {
                Ok(guard) => guard,
                Err(_) => return false,
            };
            if !hub.driver.as_ref().is_some_and(|driver| driver.id == driver_id) {
                if self.is_open() {
                    self.stash_pending_read_bytes(data);
                }
                return false;
            }
            extract_removed_subscribers(&mut hub.subscribers, &mut removed_pre, |sub| {
                !sub.cancelled.load(Ordering::Acquire) && !sub.tx.is_closed()
            });
            if hub.subscribers.is_empty() {
                if self.is_open() {
                    self.stash_pending_read_bytes(data);
                }
                hub.sync_driver_chunk_size();
                return false;
            }
            hub.subscribers
                .iter()
                .map(|sub| {
                    (
                        sub.id,
                        sub.tx.clone(),
                        sub.chunk_size,
                        Arc::clone(&sub.cancelled),
                        Arc::clone(&sub.cancel_notify),
                    )
                })
                .collect::<Vec<_>>()
        };
        drop(removed_pre);

        let (max_delivered_prefix, overflowed_any, failed_ids) = Self::send_to_snapshot(targets, data);

        let mut removed_post = Vec::new();
        let still_active = {
            let mut hub = match self.hub.lock() {
                Ok(guard) => guard,
                Err(_) => return false,
            };
            let driver_matches = hub.driver.as_ref().is_some_and(|driver| driver.id == driver_id);
            if driver_matches {
                extract_removed_subscribers(&mut hub.subscribers, &mut removed_post, |sub| {
                    !failed_ids.contains(&sub.id)
                        && !sub.cancelled.load(Ordering::Acquire)
                        && !sub.tx.is_closed()
                });
                hub.sync_driver_chunk_size();
            }
            if !overflowed_any && max_delivered_prefix < data.len() && self.is_open() {
                self.stash_pending_read_bytes(&data[max_delivered_prefix..]);
            }
            driver_matches && !hub.subscribers.is_empty()
        };
        drop(removed_post);
        still_active
    }

    fn on_reader_thread_exit(&self, driver_id: u64) {
        let removed = {
            let mut hub = self.hub.lock().unwrap_or_else(|err| err.into_inner());
            if let Some(driver) = &hub.driver
                && driver.id == driver_id
            {
                driver.exited.store(true, Ordering::Release);
                std::mem::take(&mut hub.subscribers)
            } else {
                Vec::new()
            }
        };
        drop(removed);
    }

    fn stop_subscription(&self, sub_id: u64, sub_cancelled: &AtomicBool, cancel_notify: &Notify) {
        sub_cancelled.store(true, Ordering::Release);
        cancel_notify.notify_waiters();

        let mut removed_subs = Vec::new();
        let handle_to_join = {
            let mut hub = self.hub.lock().unwrap_or_else(|err| err.into_inner());
            extract_removed_subscribers(&mut hub.subscribers, &mut removed_subs, |sub| {
                sub.id != sub_id && !sub.cancelled.load(Ordering::Acquire) && !sub.tx.is_closed()
            });
            if hub.subscribers.is_empty() {
                if let Some(mut driver) = hub.driver.take() {
                    driver.stop_flag.store(true, Ordering::Release);
                    driver.wake.trigger();
                    driver.join_handle.take()
                } else {
                    None
                }
            } else {
                hub.sync_driver_chunk_size();
                None
            }
        };

        drop(removed_subs);
        join_if_other_thread(handle_to_join);
    }

    fn active_reader_count(&self) -> usize {
        let stale_handle;
        let mut dropped_subs = Vec::new();
        let count = {
            let mut hub = self.hub.lock().unwrap_or_else(|err| err.into_inner());
            stale_handle = hub.prune_stale(&mut dropped_subs);
            if hub.driver.is_none() {
                0
            } else {
                hub.subscribers.len()
            }
        };
        drop(dropped_subs);
        join_if_other_thread(stale_handle);
        count
    }

    fn close(&self) {
        let (handle_to_join, drained_subs, dropped_port, dropped_wake) = {
            let mut hub = self.hub.lock().unwrap_or_else(|err| err.into_inner());
            let subs = std::mem::take(&mut hub.subscribers);
            for sub in &subs {
                sub.cancelled.store(true, Ordering::Release);
            }
            let handle = if let Some(mut driver) = hub.driver.take() {
                driver.stop_flag.store(true, Ordering::Release);
                driver.wake.trigger();
                driver.join_handle.take()
            } else {
                None
            };

            let mut lifecycle = self.lifecycle.lock().unwrap_or_else(|err| err.into_inner());
            lifecycle.open = false;
            self.open_fast.store(false, Ordering::Release);
            self.in_flight_cv.notify_all();
            let port = lifecycle.port.take();
            let wake = lifecycle.close_wake.take();
            if let Some(ref w) = wake {
                w.trigger();
            }
            self.pending_read_buf
                .lock()
                .unwrap_or_else(|err| err.into_inner())
                .clear();
            (handle, subs, port, wake)
        };

        // Notify and drop subscriber channels strictly outside `hub`/`lifecycle` locks so
        // synchronous receiver Wakers can safely re-enter `stop()` without deadlock.
        for sub in &drained_subs {
            sub.cancel_notify.notify_waiters();
        }
        drop(drained_subs);

        self.close_notify.notify_waiters();

        drop(dropped_port);
        join_if_other_thread(handle_to_join);

        let current_tid = std::thread::current().id();
        let mut lifecycle = self.lifecycle.lock().unwrap_or_else(|err| err.into_inner());
        loop {
            // If `close()` (or `SerialConnection::drop()`) was re-entered synchronously from
            // this connection's own reader thread via a receiver Waker, exclude this thread's
            // own `InFlightOpGuard` so it waits for all other operations without deadlocking itself.
            let self_ops = usize::from(lifecycle.reader_thread_id == Some(current_tid));
            if lifecycle.in_flight_ops <= self_ops {
                break;
            }
            lifecycle = self
                .in_flight_cv
                .wait(lifecycle)
                .unwrap_or_else(|err| err.into_inner());
        }
        drop(lifecycle);
        drop(dropped_wake);
    }

    /// Bounded, close-interruptible flush that polls OS output queue (`TIOCOUTQ` / `cbOutQue`)
    /// without holding `lifecycle` across waits or blocking indefinitely in `tcdrain`/`FlushFileBuffers`.
    fn flush_bounded(self: &Arc<Self>, timeout: Duration) -> Result<(), SerialError> {
        let deadline = checked_deadline(Instant::now(), timeout)?;
        let close_wake = {
            let mut lifecycle = self
                .lifecycle
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            if !lifecycle.open {
                return Err(SerialError::Closed("serial port is closed".to_owned()));
            }
            let close_wake = lifecycle
                .close_wake
                .as_ref()
                .map(Arc::clone)
                .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
            lifecycle.in_flight_ops += 1;
            close_wake
        };

        let _op_guard = InFlightOpGuard {
            state: Arc::clone(self),
            kind: InFlightKind::Write,
        };

        let result = loop {
            if !self.is_open() {
                break Err(SerialError::Closed("serial port is closed".to_owned()));
            }
            let queued = {
                let lifecycle = self
                    .lifecycle
                    .lock()
                    .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                if !lifecycle.open {
                    break Err(SerialError::Closed("serial port is closed".to_owned()));
                }
                let port = lifecycle
                    .port
                    .as_ref()
                    .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
                #[cfg(unix)]
                {
                    let guard = port
                        .lock()
                        .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
                    guard.bytes_to_write()
                }
                #[cfg(windows)]
                {
                    port.bytes_to_write()
                }
            };
            match queued {
                Ok(0) => break Ok(()),
                Ok(_) => {
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    if remaining.is_zero() {
                        break Err(SerialError::Io(io::Error::new(
                            io::ErrorKind::TimedOut,
                            "serial flush timed out",
                        )));
                    }
                    let slice = remaining.min(IO_POLL_SLICE);
                    #[cfg(unix)]
                    match close_wake.wait_timeout(slice) {
                        Ok(true) => break Err(SerialError::Closed("serial port is closed".to_owned())),
                        Ok(false) => {},
                        Err(err) => break Err(err),
                    }
                    #[cfg(windows)]
                    if close_wake.wait_timeout(slice) {
                        break Err(SerialError::Closed("serial port is closed".to_owned()));
                    }
                },
                Err(err) => break Err(SerialError::Backend(err)),
            }
        };

        drop(close_wake);
        result
    }

    fn with_port_mut<R>(
        &self,
        f: impl FnOnce(&mut dyn SysSerialPort) -> Result<R, SerialError>,
    ) -> Result<R, SerialError> {
        if !self.is_open() {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        let mut guard = self
            .lifecycle
            .lock()
            .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
        if !guard.open {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        let port = guard
            .port
            .as_mut()
            .ok_or_else(|| SerialError::Closed("serial port is closed".to_owned()))?;
        #[cfg(unix)]
        {
            let mut inner = port
                .lock()
                .map_err(|_| SerialError::Closed("serial port lock poisoned".to_owned()))?;
            f(&mut *inner)
        }
        #[cfg(windows)]
        {
            f(port)
        }
    }
}

enum CloseOr<T> {
    Closed,
    Ready(T),
}

async fn race_with_close<F: std::future::Future>(state: &SerialState, fut: F) -> CloseOr<F::Output> {
    let mut close_notified = std::pin::pin!(state.close_notify.notified());
    close_notified.as_mut().enable();
    if !state.is_open() {
        return CloseOr::Closed;
    }
    let mut fut = std::pin::pin!(fut);
    std::future::poll_fn(|cx| {
        if !state.is_open() {
            return std::task::Poll::Ready(CloseOr::Closed);
        }
        if close_notified.as_mut().poll(cx).is_ready() {
            return std::task::Poll::Ready(CloseOr::Closed);
        }
        match fut.as_mut().poll(cx) {
            std::task::Poll::Ready(val) => std::task::Poll::Ready(CloseOr::Ready(val)),
            std::task::Poll::Pending => std::task::Poll::Pending,
        }
    })
    .await
}

#[cfg(unix)]
fn write_all_platform(
    port: &mut IoHandle,
    data: &[u8],
    deadline: Instant,
    allow_zero_attempt: bool,
    cancelled: &AtomicBool,
    open: &AtomicBool,
    close_wake: &WakeSignal,
) -> Result<(), SerialError> {
    use nix::errno::Errno;
    use nix::poll::{PollFd, PollFlags, poll};

    let fd = port.as_raw_fd();
    let wake_fd = close_wake.read_fd();
    let mut offset = 0usize;

    while offset < data.len() {
        if cancelled.load(Ordering::Acquire) {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial write cancelled",
            )));
        }
        if !open.load(Ordering::Acquire) {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if (!allow_zero_attempt || offset > 0) && Instant::now() >= deadline {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                "serial write timed out",
            )));
        }

        match nix::unistd::write(fd, &data[offset..]) {
            Ok(0) => {
                return Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::WriteZero,
                    "serial port accepted zero bytes",
                )));
            },
            Ok(n) => {
                offset += n;
            },
            Err(Errno::EINTR) => {
                if Instant::now() >= deadline {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                }
            },
            Err(Errno::EAGAIN) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                }

                let mut fds = [
                    PollFd::new(fd, PollFlags::POLLOUT),
                    PollFd::new(wake_fd, PollFlags::POLLIN),
                ];
                let slice = remaining.min(IO_POLL_SLICE);
                match poll(&mut fds, duration_to_poll_ms(slice)) {
                    Ok(0) => {},
                    Ok(_) => {
                        if fds[1].revents().is_some_and(|events| !events.is_empty()) {
                            return Err(SerialError::Closed("serial port is closed".to_owned()));
                        }
                        if let Some(events) = fds[0].revents() {
                            if events.contains(PollFlags::POLLNVAL) || events.contains(PollFlags::POLLHUP) {
                                return Err(SerialError::Io(io::Error::new(
                                    io::ErrorKind::BrokenPipe,
                                    "serial port disconnected",
                                )));
                            }
                            if events.contains(PollFlags::POLLERR) {
                                return Err(SerialError::Io(io::Error::other("serial port write error")));
                            }
                        }
                    },
                    Err(Errno::EINTR) => {},
                    Err(err) => return Err(SerialError::Io(io::Error::from(err))),
                }
            },
            Err(err) => return Err(SerialError::Io(io::Error::from(err))),
        }
    }

    Ok(())
}

#[cfg(unix)]
fn read_once_platform(
    port: &mut IoHandle,
    buf: &mut [u8],
    deadline: Instant,
    allow_zero_attempt: bool,
    cancelled: &AtomicBool,
    open: &AtomicBool,
    close_wake: &WakeSignal,
) -> Result<usize, SerialError> {
    use nix::errno::Errno;
    use nix::poll::{PollFd, PollFlags, poll};

    let fd = port.as_raw_fd();
    let wake_fd = close_wake.read_fd();
    let mut attempted = false;

    loop {
        if cancelled.load(Ordering::Acquire) {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial read cancelled",
            )));
        }
        if !open.load(Ordering::Acquire) {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if (!allow_zero_attempt || attempted) && Instant::now() >= deadline {
            return Ok(0);
        }
        attempted = true;

        match nix::unistd::read(fd, buf) {
            Ok(n) => return Ok(n),
            Err(Errno::EINTR) => {
                if Instant::now() >= deadline {
                    return Ok(0);
                }
            },
            Err(Errno::EAGAIN) => {
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Ok(0);
                }

                let mut fds = [
                    PollFd::new(fd, PollFlags::POLLIN),
                    PollFd::new(wake_fd, PollFlags::POLLIN),
                ];
                let slice = remaining.min(IO_POLL_SLICE);
                match poll(&mut fds, duration_to_poll_ms(slice)) {
                    Ok(0) => {},
                    Ok(_) => {
                        if fds[1].revents().is_some_and(|events| !events.is_empty()) {
                            return Err(SerialError::Closed("serial port is closed".to_owned()));
                        }
                        if let Some(events) = fds[0].revents() {
                            if events.contains(PollFlags::POLLIN) {
                                continue;
                            }
                            if events.contains(PollFlags::POLLHUP) {
                                return Ok(0);
                            }
                            if events.contains(PollFlags::POLLNVAL) {
                                return Err(SerialError::Io(io::Error::new(
                                    io::ErrorKind::BrokenPipe,
                                    "serial port closed",
                                )));
                            }
                            if events.contains(PollFlags::POLLERR) {
                                return Err(SerialError::Io(io::Error::other("serial port read error")));
                            }
                        }
                    },
                    Err(Errno::EINTR) => {},
                    Err(err) => return Err(SerialError::Io(io::Error::from(err))),
                }
            },
            Err(err) => return Err(SerialError::Io(io::Error::from(err))),
        }
    }
}

#[cfg(unix)]
#[allow(clippy::too_many_arguments)]
fn reader_loop_platform(
    port: &mut IoHandle,
    buf: &mut Vec<u8>,
    state: &SerialState,
    driver_id: u64,
    driver_stop: &AtomicBool,
    chunk_size: &AtomicUsize,
    poll_interval_ms: &AtomicU64,
    wake: &WakeSignal,
) {
    use nix::errno::Errno;
    use nix::poll::{PollFd, PollFlags, poll};

    let fd = port.as_raw_fd();
    let wake_fd = wake.read_fd();

    while !driver_stop.load(Ordering::Acquire) && state.open_fast.load(Ordering::Acquire) {
        if state.has_pending_read_bytes() {
            #[cfg(all(test, unix))]
            test_hooks::run_before_reader_pending_drain();
            if driver_stop.load(Ordering::Acquire) || !state.open_fast.load(Ordering::Acquire) {
                break;
            }
            if !state.dispatch_pending_read_bytes(driver_id) {
                break;
            }
            continue;
        }

        let desired = chunk_size.load(Ordering::Acquire).clamp(1, MAX_READ_CHUNK_SIZE);
        if buf.len() < desired && buf.try_reserve_exact(desired - buf.len()).is_ok() {
            buf.resize(desired, 0);
        }

        let poll_dur = Duration::from_millis(poll_interval_ms.load(Ordering::Acquire).max(1));
        let mut fds = [
            PollFd::new(fd, PollFlags::POLLIN),
            PollFd::new(wake_fd, PollFlags::POLLIN),
        ];

        match poll(&mut fds, duration_to_poll_ms(poll_dur)) {
            Ok(0) => {
                if !state.has_live_subscribers(driver_id) {
                    break;
                }
            },
            Ok(_) => {
                if fds[1].revents().is_some_and(|events| !events.is_empty()) {
                    break;
                }
                let Some(events) = fds[0].revents() else {
                    break;
                };
                if events.contains(PollFlags::POLLIN) {
                    if driver_stop.load(Ordering::Acquire)
                        || !state.open_fast.load(Ordering::Acquire)
                        || !state.has_live_subscribers(driver_id)
                    {
                        break;
                    }
                    #[cfg(all(test, unix))]
                    test_hooks::run_before_reader_syscall();
                    let read_len = chunk_size
                        .load(Ordering::Acquire)
                        .clamp(1, buf.len().min(MAX_READ_CHUNK_SIZE));
                    match nix::unistd::read(fd, &mut buf[..read_len]) {
                        Ok(0) => break,
                        Ok(n) => {
                            if !state.dispatch_chunk(driver_id, &buf[..n]) {
                                break;
                            }
                        },
                        Err(Errno::EAGAIN) => {
                            if events.contains(PollFlags::POLLHUP) {
                                break;
                            }
                        },
                        Err(Errno::EINTR) => {},
                        Err(_) => break,
                    }
                } else if events.contains(PollFlags::POLLHUP)
                    || events.contains(PollFlags::POLLERR)
                    || events.contains(PollFlags::POLLNVAL)
                {
                    break;
                }
            },
            Err(Errno::EINTR) => {},
            Err(_) => break,
        }
    }
}

#[cfg(windows)]
fn write_all_platform(
    port: &mut IoHandle,
    data: &[u8],
    deadline: Instant,
    allow_zero_attempt: bool,
    cancelled: &AtomicBool,
    open: &AtomicBool,
    _close_wake: &WakeSignal,
) -> Result<(), SerialError> {
    use std::io::Write as _;

    if data.is_empty() {
        return Ok(());
    }

    // For zero timeout, issue one full-buffer attempt so payloads > 4096 bytes are not
    // artificially split and rejected on the second iteration, while still rejecting
    // writes whose queued start deadline already expired.
    if allow_zero_attempt {
        if cancelled.load(Ordering::Acquire) {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial write cancelled",
            )));
        }
        if !open.load(Ordering::Acquire) {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if Instant::now() >= deadline {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                "serial write timed out",
            )));
        }
        return match port.write(data) {
            Ok(n) if n == data.len() => Ok(()),
            Ok(0) => Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                "serial write timed out",
            ))),
            Ok(n) => Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                format!("serial write timed out after sending {n} of {} bytes", data.len()),
            ))),
            Err(err)
                if matches!(
                    err.kind(),
                    io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                Err(SerialError::Io(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timed out",
                )))
            },
            Err(err) => Err(SerialError::Io(err)),
        };
    }

    // Underlying COMMTIMEOUTS is configured once at open() to WINDOWS_IO_SLICE (2 ms),
    // so each WriteFile call is bounded and cancellation/close checks run promptly.
    let mut offset = 0usize;

    while offset < data.len() {
        if cancelled.load(Ordering::Acquire) {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial write cancelled",
            )));
        }
        if !open.load(Ordering::Acquire) {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if Instant::now() >= deadline {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::TimedOut,
                "serial write timed out",
            )));
        }

        let end = (offset + 4096).min(data.len());
        match port.write(&data[offset..end]) {
            Ok(0) => {
                if cancelled.load(Ordering::Acquire) {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::Interrupted,
                        "serial write cancelled",
                    )));
                }
                if !open.load(Ordering::Acquire) {
                    return Err(SerialError::Closed("serial port is closed".to_owned()));
                }
                if Instant::now() >= deadline {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                }
            },
            Ok(n) => {
                offset += n;
            },
            Err(err)
                if matches!(
                    err.kind(),
                    io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                if Instant::now() >= deadline {
                    return Err(SerialError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        "serial write timed out",
                    )));
                }
            },
            Err(err) => return Err(SerialError::Io(err)),
        }
    }

    Ok(())
}

/// Shared Windows bounded read used by both `read_once_platform` and `WindowsClonedPort::read`.
///
/// Uses the kernel RX-event-driven `ReadFile` timeout (`WINDOWS_IO_SLICE`, configured once at
/// open in `COMMTIMEOUTS` and never mutated) whenever `remaining >= WINDOWS_IO_SLICE`, so incoming
/// bytes wake the read immediately even for short timeouts (`<= 10 ms`), and switches to a brief
/// non-blocking `bytes_to_read()` tail for the final `< WINDOWS_IO_SLICE` remainder so expired
/// reads never overshoot `deadline` or consume post-deadline arrivals.
#[cfg(windows)]
fn read_windows_bounded(
    port: &mut serialport::COMPort,
    buf: &mut [u8],
    deadline: Instant,
    allow_zero_attempt: bool,
    cancelled: Option<&AtomicBool>,
    open: Option<&AtomicBool>,
) -> Result<usize, SerialError> {
    use std::io::Read as _;

    if buf.is_empty() {
        return Ok(0);
    }

    // Cap single ReadFile length to u32::MAX so 64-bit slices >= 4 GiB never truncate to 0.
    let max_read = usize::try_from(u32::MAX).unwrap_or(usize::MAX);
    let read_len = buf.len().min(max_read);
    let read_buf = &mut buf[..read_len];
    let mut attempted = false;

    loop {
        if cancelled.is_some_and(|flag| flag.load(Ordering::Acquire)) {
            return Err(SerialError::Io(io::Error::new(
                io::ErrorKind::Interrupted,
                "serial read cancelled",
            )));
        }
        if open.is_some_and(|flag| !flag.load(Ordering::Acquire)) {
            return Err(SerialError::Closed("serial port is closed".to_owned()));
        }
        if (!allow_zero_attempt || attempted) && Instant::now() >= deadline {
            return Ok(0);
        }
        attempted = true;

        match port.bytes_to_read() {
            Ok(available) if available > 0 => {
                let to_read = usize::try_from(available)
                    .unwrap_or(read_buf.len())
                    .min(read_buf.len());
                match port.read(&mut read_buf[..to_read]) {
                    Ok(n) => return Ok(n),
                    Err(err)
                        if matches!(
                            err.kind(),
                            io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                        ) => {},
                    Err(err) => return Err(SerialError::Io(err)),
                }
            },
            Ok(_) => {
                if allow_zero_attempt {
                    return Ok(0);
                }
                let remaining = deadline.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    return Ok(0);
                }
                if remaining >= WINDOWS_IO_SLICE {
                    match port.read(read_buf) {
                        Ok(n) => return Ok(n),
                        Err(err)
                            if matches!(
                                err.kind(),
                                io::ErrorKind::TimedOut
                                    | io::ErrorKind::WouldBlock
                                    | io::ErrorKind::Interrupted
                            ) => {},
                        Err(err) => return Err(SerialError::Io(err)),
                    }
                } else {
                    std::thread::yield_now();
                }
            },
            Err(err) if err.kind == serialport::ErrorKind::Io(io::ErrorKind::Unsupported) => {
                if !allow_zero_attempt
                    && deadline.saturating_duration_since(Instant::now()) < WINDOWS_IO_SLICE
                {
                    return Ok(0);
                }
                match port.read(read_buf) {
                    Ok(n) => return Ok(n),
                    Err(io_err)
                        if matches!(
                            io_err.kind(),
                            io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                        ) => {},
                    Err(io_err) => return Err(SerialError::Io(io_err)),
                }
            },
            Err(err) => return Err(SerialError::Backend(err)),
        }
    }
}

#[cfg(windows)]
fn read_once_platform(
    port: &mut IoHandle,
    buf: &mut [u8],
    deadline: Instant,
    allow_zero_attempt: bool,
    cancelled: &AtomicBool,
    open: &AtomicBool,
    _close_wake: &WakeSignal,
) -> Result<usize, SerialError> {
    read_windows_bounded(port, buf, deadline, allow_zero_attempt, Some(cancelled), Some(open))
}

#[cfg(windows)]
#[allow(clippy::too_many_arguments)]
fn reader_loop_platform(
    port: &mut IoHandle,
    buf: &mut Vec<u8>,
    state: &SerialState,
    driver_id: u64,
    driver_stop: &AtomicBool,
    chunk_size: &AtomicUsize,
    poll_interval_ms: &AtomicU64,
    wake: &WakeSignal,
) {
    use std::io::Read as _;

    // Never call `set_timeout` on cloned handles so shared device `COMMTIMEOUTS` stay immutable.
    while !driver_stop.load(Ordering::Acquire) && state.open_fast.load(Ordering::Acquire) {
        if state.has_pending_read_bytes() {
            if !state.dispatch_pending_read_bytes(driver_id) {
                break;
            }
            continue;
        }

        let desired = chunk_size.load(Ordering::Acquire).clamp(1, MAX_READ_CHUNK_SIZE);
        if buf.len() < desired && buf.try_reserve_exact(desired - buf.len()).is_ok() {
            buf.resize(desired, 0);
        }

        match port.bytes_to_read() {
            Ok(0) => {
                if !state.has_live_subscribers(driver_id) {
                    break;
                }
                // Snapshot generation BEFORE reading `poll_interval_ms` so any concurrent
                // `reconfigure()` between loading the interval and sleeping is never lost.
                let expected_gen = wake.generation();
                let wait = Duration::from_millis(poll_interval_ms.load(Ordering::Acquire).max(1));
                if wake.wait_timeout_for_generation(wait, expected_gen) {
                    break;
                }
            },
            Ok(available) => {
                if driver_stop.load(Ordering::Acquire)
                    || !state.open_fast.load(Ordering::Acquire)
                    || !state.has_live_subscribers(driver_id)
                {
                    break;
                }
                let read_cap = chunk_size
                    .load(Ordering::Acquire)
                    .clamp(1, buf.len().min(MAX_READ_CHUNK_SIZE));
                let to_read = usize::try_from(available).unwrap_or(read_cap).min(read_cap);
                match port.read(&mut buf[..to_read]) {
                    Ok(0) => break,
                    Ok(n) => {
                        if !state.dispatch_chunk(driver_id, &buf[..n]) {
                            break;
                        }
                    },
                    Err(err)
                        if matches!(
                            err.kind(),
                            io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                        ) => {},
                    Err(_) => break,
                }
            },
            Err(err)
                if matches!(
                    err.kind,
                    serialport::ErrorKind::Io(
                        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                    )
                ) => {},
            Err(_) => break,
        }
    }
}

/// Weak, non-RAII stop handle used by JS `Stop` callbacks so discarding a JS return value does not
/// prematurely cancel `onData` and long-lived JS owners do not retain closed `SerialState` resources.
#[derive(Clone)]
pub(crate) struct ReaderStopHandle {
    id: u64,
    cancelled: Arc<AtomicBool>,
    cancel_notify: Arc<Notify>,
    state: Weak<SerialState>,
}

impl ReaderStopHandle {
    pub(crate) fn stop(&self) {
        self.cancelled.store(true, Ordering::Release);
        self.cancel_notify.notify_waiters();
        if let Some(state) = self.state.upgrade() {
            state.stop_subscription(self.id, &self.cancelled, &self.cancel_notify);
        }
    }
}

/// Guard controlling a subscription to the connection's background serial reader.
pub struct ReaderSubscription {
    id: u64,
    cancelled: Arc<AtomicBool>,
    cancel_notify: Arc<Notify>,
    state: Arc<SerialState>,
}

impl ReaderSubscription {
    /// Stops this subscription and, if it was the last active subscription, stops and joins the reader thread.
    pub fn stop(&mut self) {
        self.state
            .stop_subscription(self.id, &self.cancelled, &self.cancel_notify);
    }

    pub(crate) fn cancellation_token(&self) -> CancellationToken {
        CancellationToken {
            conn_open: self.state.open_fast.clone(),
            sub_cancelled: self.cancelled.clone(),
            sub_notify: self.cancel_notify.clone(),
            close_notify: self.state.close_notify.clone(),
        }
    }

    pub(crate) fn stop_handle(&self) -> ReaderStopHandle {
        ReaderStopHandle {
            id: self.id,
            cancelled: self.cancelled.clone(),
            cancel_notify: self.cancel_notify.clone(),
            state: Arc::downgrade(&self.state),
        }
    }
}

impl Drop for ReaderSubscription {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Thread-safe handle around an open OS serial port.
pub struct SerialConnection {
    state: Arc<SerialState>,
}

impl SerialConnection {
    /// Opens `path` with an explicit [`ValidatedSerialConfig`] and `System` authorization.
    pub fn open(path: &str, config: ValidatedSerialConfig, sys: &System) -> Result<Self, SerialError> {
        validate_baud_rate(config.baud_rate)?;
        validate_timeout_range(config.timeout)?;
        let authorized_path = authorize_serial_path(path, sys)?;
        let path_str = authorized_path
            .to_str()
            .ok_or_else(|| {
                SerialError::InvalidInput("resolved serial device path contains non-UTF-8 bytes".to_owned())
            })?
            .to_owned();

        #[cfg(target_os = "macos")]
        let open_baud_rate = if is_macos_pty_path(&authorized_path) {
            0
        } else {
            config.baud_rate
        };
        #[cfg(not(target_os = "macos"))]
        let open_baud_rate = config.baud_rate;

        #[cfg(windows)]
        let backend_timeout = WINDOWS_IO_SLICE;
        #[cfg(not(windows))]
        let backend_timeout = config.timeout;

        let opened = serialport::new(&path_str, open_baud_rate)
            .data_bits(config.data_bits)
            .parity(config.parity)
            .stop_bits(config.stop_bits)
            .flow_control(config.flow_control)
            .timeout(backend_timeout)
            .open_native()
            .map_err(|err| {
                #[cfg(unix)]
                if err.kind == serialport::ErrorKind::NoDevice {
                    return SerialError::Busy(err.description);
                }
                #[cfg(windows)]
                if matches!(
                    err.kind,
                    serialport::ErrorKind::NoDevice | serialport::ErrorKind::Io(io::ErrorKind::Other)
                ) {
                    return match std::fs::OpenOptions::new().read(true).write(true).open(&path_str) {
                        Ok(file) => {
                            drop(file);
                            if err.kind == serialport::ErrorKind::NoDevice {
                                SerialError::Busy(err.description)
                            } else {
                                SerialError::Backend(err)
                            }
                        },
                        Err(probe_err) => classify_windows_open_error(probe_err.raw_os_error(), err),
                    };
                }
                SerialError::Backend(err)
            })?;

        #[cfg(unix)]
        let stored_port = {
            use std::os::fd::AsRawFd as _;
            set_nonblocking(opened.as_raw_fd())?;
            Arc::new(Mutex::new(opened))
        };
        #[cfg(windows)]
        let stored_port = opened;

        let close_wake = Arc::new(WakeSignal::new()?);

        Ok(Self {
            state: Arc::new(SerialState {
                port_name: path_str,
                timeout: config.timeout,
                open_fast: Arc::new(AtomicBool::new(true)),
                close_notify: Arc::new(Notify::new()),
                read_lock: Arc::new(tokio::sync::Mutex::new(())),
                write_lock: Arc::new(tokio::sync::Mutex::new(())),
                hub: Mutex::new(ReaderHub::default()),
                lifecycle: Mutex::new(PortLifecycle {
                    open: true,
                    port: Some(stored_port),
                    close_wake: Some(close_wake),
                    in_flight_ops: 0,
                    active_direct_reads: 0,
                    direct_reads_in_flight: 0,
                    reader_threads_in_flight: 0,
                    reader_thread_id: None,
                    reader_generation: 0,
                }),
                pending_read_buf: Mutex::new(VecDeque::new()),
                in_flight_cv: Condvar::new(),
            }),
        })
    }

    pub(crate) fn state_handle(&self) -> Arc<SerialState> {
        Arc::clone(&self.state)
    }

    /// Returns the resolved port name/path.
    pub fn port_name(&self) -> &str {
        &self.state.port_name
    }

    /// Returns `true` if the port has not been closed.
    pub fn is_open(&self) -> bool {
        self.state.is_open()
    }

    /// Clones the underlying OS serial descriptor handle for concurrent blocking I/O.
    pub fn clone_port(&self) -> Result<Box<dyn SysSerialPort>, SerialError> {
        self.state.clone_boxed_port()
    }

    /// Writes all bytes in `data` to the port within the configured timeout.
    pub async fn write_all_async(&self, data: Vec<u8>) -> Result<u32, SerialError> {
        self.state.write_all(data).await
    }

    /// Reads up to `max_bytes` from the port within the configured timeout.
    pub async fn read_chunk_async(&self, max_bytes: u32) -> Result<Vec<u8>, SerialError> {
        self.state.read_chunk(max_bytes).await
    }

    /// Returns the number of active (non-stopped, non-exited) background reader subscriptions tracked by this connection.
    pub fn active_reader_count(&mut self) -> usize {
        self.state.active_reader_count()
    }

    /// Subscribes to incoming byte chunks from the connection's single background OS reader thread.
    pub fn spawn_reader(
        &mut self,
        poll_interval: Duration,
        read_chunk_size: usize,
    ) -> Result<(mpsc::Receiver<Vec<u8>>, ReaderSubscription), SerialError> {
        self.state.spawn_reader(poll_interval, read_chunk_size)
    }

    /// Sets the Data Terminal Ready (DTR) control signal.
    pub fn set_dtr(&mut self, level: bool) -> Result<(), SerialError> {
        self.state
            .with_port_mut(|port| port.write_data_terminal_ready(level).map_err(Into::into))
    }

    /// Sets the Request To Send (RTS) control signal.
    pub fn set_rts(&mut self, level: bool) -> Result<(), SerialError> {
        self.state
            .with_port_mut(|port| port.write_request_to_send(level).map_err(Into::into))
    }

    /// Flushes buffered output bytes to the OS serial driver within the configured timeout.
    pub fn flush(&mut self) -> Result<(), SerialError> {
        self.state.flush_bounded(self.state.timeout)
    }

    /// Closes the port, stops and joins the background reader thread, releases wakeup descriptors,
    /// and waits for all in-flight I/O handles to drop.
    pub fn close(&mut self) {
        self.state.close();
    }
}

impl Drop for SerialConnection {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use nsh_core::access::Capabilities;
    use nsh_core::element::JsError;

    use super::{
        canonical_windows_com_name, caps_allow_windows_com, classify_windows_open_error, validate_write_len,
    };
    use crate::error::SerialError;

    #[test]
    fn windows_com_normalization_and_grant_matching_handles_non_ascii_safely() {
        assert_eq!(canonical_windows_com_name("COM3").as_deref(), Some(r"\\.\COM3"));
        assert_eq!(canonical_windows_com_name("com12").as_deref(), Some(r"\\.\COM12"));
        assert_eq!(canonical_windows_com_name(r"\\.\COM3").as_deref(), Some(r"\\.\COM3"));
        assert_eq!(canonical_windows_com_name(r"\\?\COM9").as_deref(), Some(r"\\.\COM9"));
        assert_eq!(canonical_windows_com_name("COM0"), None);
        assert_eq!(canonical_windows_com_name("COM03"), None);
        assert_eq!(canonical_windows_com_name(r"COM3\..\COM4"), None);
        assert_eq!(canonical_windows_com_name("/dev/ttyUSB0"), None);

        // Multi-byte UTF-8 inputs whose byte offset 3 falls inside a code point must never panic.
        assert_eq!(canonical_windows_com_name("A串口"), None);
        assert_eq!(canonical_windows_com_name("AB设备"), None);
        assert_eq!(canonical_windows_com_name("😀"), None);
        assert_eq!(canonical_windows_com_name(r"\\.\A串口"), None);

        let mut caps = Capabilities::default();
        caps.fs.write = vec!["A串口".to_owned(), "COM3".to_owned()];
        assert!(caps_allow_windows_com(&caps, r"\\.\COM3"));
        assert!(!caps_allow_windows_com(&caps, r"\\.\COM4"));
        assert!(!caps_allow_windows_com(&caps, r"\\.\COM30"));
    }

    #[test]
    fn windows_open_error_classification_distinguishes_access_busy_and_not_found() {
        let access_js: JsError = classify_windows_open_error(
            Some(5),
            serialport::Error::new(serialport::ErrorKind::NoDevice, "Access is denied."),
        )
        .into();
        assert_eq!(access_js.code(), Some("EACCES"));

        let busy_from_other: JsError = classify_windows_open_error(
            Some(32),
            serialport::Error::new(
                serialport::ErrorKind::Io(std::io::ErrorKind::Other),
                "Sharing violation.",
            ),
        )
        .into();
        assert_eq!(busy_from_other.code(), Some("EBUSY"));

        let missing_file_js: JsError = classify_windows_open_error(
            Some(2),
            serialport::Error::new(serialport::ErrorKind::NoDevice, "File not found."),
        )
        .into();
        assert_eq!(missing_file_js.code(), Some("ENOENT"));

        let missing_path_js: JsError = classify_windows_open_error(
            Some(3),
            serialport::Error::new(serialport::ErrorKind::NoDevice, "Path not found."),
        )
        .into();
        assert_eq!(missing_path_js.code(), Some("ENOENT"));

        // Unrecognized Win32 error preserves original Io(Other) rather than misreporting Busy/ENOENT.
        let other = classify_windows_open_error(
            Some(999),
            serialport::Error::new(serialport::ErrorKind::Io(std::io::ErrorKind::Other), "Some other error"),
        );
        assert!(matches!(
            other,
            SerialError::Backend(ref sp) if sp.kind == serialport::ErrorKind::Io(std::io::ErrorKind::Other)
        ));
    }

    #[test]
    fn write_len_validation_rejects_lengths_over_u32_max() {
        assert_eq!(validate_write_len(0).expect("0 allowed"), 0);
        assert_eq!(validate_write_len(u32::MAX as usize).expect("u32::MAX allowed"), u32::MAX);

        #[cfg(target_pointer_width = "64")]
        {
            let err = validate_write_len(u32::MAX as usize + 1).expect_err("u32::MAX + 1 must fail");
            assert!(matches!(err, SerialError::Range(_)));
        }
    }

    #[cfg(unix)]
    mod unix_barrier_tests {
        use std::future::Future;
        use std::io::Write;
        use std::sync::Arc;
        use std::task::{Context, Poll, Waker};
        use std::time::{Duration, Instant};

        use nsh_core::access::{Access, TrustedPaths};
        use nsh_core::element::{Quotas, System};
        use serialport::SerialPort as _;

        use super::super::{SerialConnection, ValidatedSerialConfig, test_hooks};
        use crate::error::SerialError;

        fn unrestricted_sys() -> System {
            System::new(Arc::new(Access::all()), None, TrustedPaths::default(), Quotas::default())
        }

        fn test_config(timeout: Duration) -> ValidatedSerialConfig {
            ValidatedSerialConfig {
                baud_rate: 115_200,
                data_bits: serialport::DataBits::Eight,
                parity: serialport::Parity::None,
                stop_bits: serialport::StopBits::One,
                flow_control: serialport::FlowControl::None,
                timeout,
            }
        }

        #[test]
        fn direct_read_timeout_after_os_read_preserves_bytes_without_loss_or_duplication() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();

            // Sub-case A: blocking worker consumes `frame1`, pauses at post-read hook while outer
            // timeout fires, then stashes `frame1` so subsequent reads receive `frame1 + frame2`.
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(200)), &sys)
                        .expect("open PTY");

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                test_hooks::set_after_direct_read(move || {
                    let _ = entered_tx.send(());
                    let _ = release_rx.recv_timeout(Duration::from_secs(5));
                });

                let frame1 = b"FRAME_0001_PRESERVED".to_vec();
                master.write_all(&frame1).expect("write frame1");
                master.flush().expect("flush frame1");

                let first = conn.read_chunk_async(64).await.expect("first read");
                entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("worker reached post-read hook");
                assert!(
                    first.is_empty(),
                    "outer timeout should have fired while worker was paused: {first:?}"
                );

                let frame2 = b"FRAME_0002_FOLLOWUP".to_vec();
                master.write_all(&frame2).expect("write frame2");
                master.flush().expect("flush frame2");

                release_tx.send(()).expect("release worker");

                let mut combined = Vec::new();
                let expected = [frame1.as_slice(), frame2.as_slice()].concat();
                for _ in 0..10 {
                    let chunk = conn.read_chunk_async(64).await.expect("subsequent read");
                    combined.extend_from_slice(&chunk);
                    if combined.len() >= expected.len() {
                        break;
                    }
                }
                assert_eq!(combined, expected);
                conn.close();
                drop(slave);
            });

            // Sub-case B: saturated single blocking worker forces queued read expiry without ever
            // running the post-read hook; test must remain bounded and subsequent read recovers frame.
            let single_rt = tokio::runtime::Builder::new_current_thread()
                .max_blocking_threads(1)
                .enable_time()
                .build()
                .expect("build single-worker runtime");

            single_rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(40)), &sys)
                        .expect("open PTY");

                let (hog_entered_tx, hog_entered_rx) = std::sync::mpsc::channel();
                let (hog_release_tx, hog_release_rx) = std::sync::mpsc::channel();
                let hog = tokio::task::spawn_blocking(move || {
                    let _ = hog_entered_tx.send(());
                    let _ = hog_release_rx.recv_timeout(Duration::from_secs(5));
                });
                hog_entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("hog occupied sole blocking thread");

                let (hook_tx, hook_rx) = std::sync::mpsc::channel::<()>();
                test_hooks::set_after_direct_read(move || {
                    let _ = hook_tx.send(());
                });

                let payload = b"QUEUED_EXPIRY_INTACT".to_vec();
                master.write_all(&payload).expect("write payload");
                master.flush().expect("flush payload");

                let expired = conn.read_chunk_async(64).await.expect("expired queued read");
                assert!(expired.is_empty());
                assert!(
                    hook_rx.recv_timeout(Duration::from_millis(30)).is_err(),
                    "expired queued read must not execute post-read hook"
                );

                hog_release_tx.send(()).expect("release hog");
                hog.await.expect("join hog");

                let mut recovered = Vec::new();
                for _ in 0..10 {
                    let chunk = conn.read_chunk_async(64).await.expect("recover payload");
                    recovered.extend_from_slice(&chunk);
                    if recovered.len() >= payload.len() {
                        break;
                    }
                }
                assert_eq!(recovered, payload);
                conn.close();
                drop(slave);
            });
        }

        #[test]
        fn concurrent_cancelled_direct_reads_preserve_byte_order_ab() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .max_blocking_threads(1)
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(400)), &sys)
                        .expect("open PTY");

                let (read1_done_tx, read1_done_rx) = std::sync::mpsc::channel();
                test_hooks::set_after_direct_read(move || {
                    let _ = read1_done_tx.send(());
                });

                let mut cx = Context::from_waker(Waker::noop());

                // Start read #1 and read #2 concurrently without polling read #1 to completion.
                let mut fut1 = Box::pin(conn.read_chunk_async(1));
                assert!(matches!(fut1.as_mut().poll(&mut cx), Poll::Pending));

                let mut fut2 = Box::pin(conn.read_chunk_async(1));
                assert!(matches!(fut2.as_mut().poll(&mut cx), Poll::Pending));

                // Write 'A' then 'B': worker #1 consumes 'A' and exits, while keeping `read_lock`
                // held inside `ReadDeliverySlot` so worker #2 cannot consume 'B' prematurely.
                master.write_all(b"AB").expect("write AB");
                master.flush().expect("flush AB");
                read1_done_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("worker #1 consumed byte A");
                std::thread::sleep(Duration::from_millis(25));

                // Poll fut2 again while fut1 is still alive (unclaimed); fut2 must remain Pending.
                assert!(matches!(fut2.as_mut().poll(&mut cx), Poll::Pending));

                // Drop in reverse order: fut2 first, then fut1.
                drop(fut2);
                drop(fut1);

                // Subsequent reads must return strict FIFO order `AB`, followed by empty read.
                let mut got = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while got.len() < 2 && Instant::now() < deadline {
                    let chunk = conn.read_chunk_async(16).await.expect("recover AB");
                    got.extend_from_slice(&chunk);
                }
                assert_eq!(got, b"AB");

                conn.close();
                let mut short_conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(20)), &sys)
                        .expect("reopen PTY");
                let empty = short_conn
                    .read_chunk_async(16)
                    .await
                    .expect("trailing empty read");
                assert!(empty.is_empty(), "expected no extra bytes, got {empty:?}");
                short_conn.close();
                drop(slave);
            });
        }

        #[test]
        fn cancelled_pending_read_holds_hub_so_concurrent_spawn_reader_preserves_abc() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(500)), &sys)
                        .expect("open PTY");

                let (old_rx, _kept_old_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn old reader");

                let (reader_paused_tx, reader_paused_rx) = std::sync::mpsc::channel();
                let (reader_release_tx, reader_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_syscall(move || {
                    let _ = reader_paused_tx.send(());
                    let _ = reader_release_rx.recv_timeout(Duration::from_secs(5));
                });

                master.write_all(b"ABC").expect("write ABC");
                master.flush().expect("flush ABC");
                reader_paused_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("old reader paused before syscall");

                // Drop sole `old_rx`, then pause direct read worker AFTER draining `A` and
                // BEFORE `deliver_or_stash(A)` while still holding `hub`.
                drop(old_rx);

                let (deliver_paused_tx, deliver_paused_rx) = std::sync::mpsc::channel();
                let (deliver_release_tx, deliver_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_pending_deliver(move || {
                    let _ = deliver_paused_tx.send(());
                    let _ = deliver_release_rx.recv_timeout(Duration::from_secs(5));
                });

                let mut cx = Context::from_waker(Waker::noop());
                let state1 = conn.state_handle();
                let mut fut = Box::pin(async move { state1.read_chunk(1).await });
                assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));

                reader_release_tx.send(()).expect("release old reader");
                deliver_paused_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("direct read worker paused before deliver_or_stash");

                // Cancel the direct read Future (decrementing active_direct_reads to 0 and setting
                // caller_alive = false) while the worker still holds `hub`.
                drop(fut);

                // Spawn a new reader on another thread; it must wait for `hub` until `A` is
                // restored to the front of `pending_read_buf`.
                let state_for_spawn = conn.state_handle();
                let spawner = std::thread::spawn(move || {
                    state_for_spawn
                        .spawn_reader(Duration::from_millis(20), 256)
                        .expect("spawn new reader")
                });

                std::thread::sleep(Duration::from_millis(20));
                deliver_release_tx
                    .send(())
                    .expect("release worker to restore A and drop hub");

                let (mut new_rx, mut new_sub) = spawner.join().expect("join spawner");

                let mut got = Vec::new();
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                while got.len() < 3 {
                    let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                    let chunk = tokio::time::timeout(rem, new_rx.recv())
                        .await
                        .expect("new subscriber timed out waiting for ABC")
                        .expect("new subscriber open");
                    got.extend_from_slice(&chunk);
                }
                assert_eq!(got, b"ABC", "new subscriber received out-of-order bytes");

                new_sub.stop();
                drop(_kept_old_sub);
                conn.close();

                let mut short_conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(20)), &sys)
                        .expect("reopen PTY");
                let empty = short_conn
                    .read_chunk_async(16)
                    .await
                    .expect("trailing empty read");
                assert!(empty.is_empty(), "expected no duplicate bytes, got {empty:?}");
                short_conn.close();
                drop(slave);
            });
        }

        #[test]
        fn detach_and_stash_holds_inner_lock_so_worker_finish_cannot_release_read_lock_early() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(500)), &sys)
                        .expect("open PTY");

                let (worker_paused_tx, worker_paused_rx) = std::sync::mpsc::channel();
                let (worker_release_tx, worker_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_worker_finish(move || {
                    let _ = worker_paused_tx.send(());
                    let _ = worker_release_rx.recv_timeout(Duration::from_secs(5));
                });

                let (detach_paused_tx, detach_paused_rx) = std::sync::mpsc::channel();
                let (detach_release_tx, detach_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_after_detach_stash(move || {
                    let _ = detach_paused_tx.send(());
                    let _ = detach_release_rx.recv_timeout(Duration::from_secs(5));
                });

                let mut cx = Context::from_waker(Waker::noop());
                let state_for_read1 = conn.state_handle();
                let mut fut1 = Box::pin(async move { state_for_read1.read_chunk(1).await });
                assert!(matches!(fut1.as_mut().poll(&mut cx), Poll::Pending));

                master.write_all(b"AB").expect("write AB");
                master.flush().expect("flush AB");

                // Wait until worker #1 has delivered 'A' to the slot and paused before `worker_finish`.
                worker_paused_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("worker #1 paused before worker_finish");

                // Drop fut1 on a background thread so `detach_and_stash` acquires `inner`, stashes
                // 'A' to the front, and pauses while STILL holding `inner`.
                let state_for_read2 = conn.state_handle();
                let cancel_thread = std::thread::spawn(move || {
                    drop(fut1);
                });
                detach_paused_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("detach_and_stash paused inside inner lock");

                // Release worker #1 so `worker_finish()` attempts to acquire `inner` concurrently;
                // it must stay blocked behind `detach_and_stash`, keeping `read_lock` held.
                worker_release_tx.send(()).expect("release worker_finish");
                std::thread::sleep(Duration::from_millis(20));

                // Start read #2 while `detach_and_stash` still holds `inner`: read #2 must stay
                // blocked on `read_lock` and cannot consume 'B'.
                let mut fut2 = Box::pin(state_for_read2.read_chunk(1));
                assert!(matches!(fut2.as_mut().poll(&mut cx), Poll::Pending));

                // Release `detach_and_stash`; worker #1 finishes and releases `read_lock`.
                detach_release_tx.send(()).expect("release detach_and_stash");
                cancel_thread.join().expect("join cancel thread");

                // Read #2 must receive 'A' first, and read #3 must receive 'B' (strict FIFO `AB`).
                let first = fut2.await.expect("read #2");
                let second = conn.read_chunk_async(1).await.expect("read #3");
                assert_eq!([first.as_slice(), second.as_slice()].concat(), b"AB");

                conn.close();
                drop(slave);
            });
        }

        #[test]
        fn cancelled_direct_read_from_pending_buffer_preserves_abc_order() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(500)), &sys)
                        .expect("open PTY");

                let (rx, _kept_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn reader");

                let (reader_paused_tx, reader_paused_rx) = std::sync::mpsc::channel();
                let (reader_release_tx, reader_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_syscall(move || {
                    let _ = reader_paused_tx.send(());
                    let _ = reader_release_rx.recv_timeout(Duration::from_secs(5));
                });

                master.write_all(b"ABC").expect("write ABC");
                master.flush().expect("flush ABC");
                reader_paused_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("reader paused before syscall");

                // Drop sole `rx`, then start `read_chunk_async(1)` while old reader is still in flight
                // so direct read enters the worker and waits for the old reader to stash `ABC`.
                drop(rx);

                let (worker_done_tx, worker_done_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_worker_finish(move || {
                    let _ = worker_done_tx.send(());
                });

                let mut cx = Context::from_waker(Waker::noop());
                let mut fut = Box::pin(conn.read_chunk_async(1));
                assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));

                // Release old reader -> reads `ABC`, stashes `ABC`, exits -> direct read worker
                // drains `A` (leaving `BC` in `pending_read_buf`), delivers `A` into slot, finishes.
                reader_release_tx.send(()).expect("release reader");
                worker_done_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("direct read worker drained A from pending buffer");
                std::thread::sleep(Duration::from_millis(20));

                // Cancel `fut` without claiming `A`: `A` must be pushed back to the FRONT (`ABC`).
                drop(fut);

                let mut recovered = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while recovered.len() < 3 && Instant::now() < deadline {
                    let chunk = conn.read_chunk_async(16).await.expect("recover ABC");
                    recovered.extend_from_slice(&chunk);
                }
                assert_eq!(recovered, b"ABC", "cancelled pending-buffer read reordered bytes");

                drop(_kept_sub);
                conn.close();
                let mut short_conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(20)), &sys)
                        .expect("reopen PTY");
                let empty = short_conn
                    .read_chunk_async(16)
                    .await
                    .expect("trailing empty read");
                assert!(empty.is_empty(), "expected no duplicate bytes, got {empty:?}");
                short_conn.close();
                drop(slave);
            });
        }

        #[test]
        fn reader_drop_rx_before_syscall_preserves_frame_for_direct_read() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(300)), &sys)
                        .expect("open PTY");

                // Sub-case A: sole subscriber drops `rx` after reader passes `has_live_subscribers`
                // and before `read()` runs; the frame read by the exiting reader must be preserved.
                let (rx, _kept_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn sole reader");

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_syscall(move || {
                    let _ = entered_tx.send(());
                    let _ = release_rx.recv_timeout(Duration::from_secs(5));
                });

                let frame = b"SEQ_0042_MUST_NOT_DROP".to_vec();
                master.write_all(&frame).expect("write frame");
                master.flush().expect("flush frame");
                entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("reader paused before syscall");

                // Drop sole `rx` (without calling stop) while reader is paused before `read()`.
                drop(rx);
                release_tx.send(()).expect("release reader");

                // Wait for reader to observe closed rx, stash the bytes, and exit.
                let mut recovered = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while recovered.len() < frame.len() && Instant::now() < deadline {
                    let chunk = conn
                        .read_chunk_async(64)
                        .await
                        .expect("direct read after drop(rx)");
                    recovered.extend_from_slice(&chunk);
                }
                assert_eq!(recovered, frame);

                // Verify frame appears exactly once (next read times out empty).
                drop(_kept_sub);
                let extra = tokio::time::timeout(Duration::from_millis(500), conn.read_chunk_async(64))
                    .await
                    .expect("read completed")
                    .expect("read ok");
                assert!(extra.is_empty(), "frame was duplicated: {extra:?}");

                // Sub-case B (control): with two subscribers, dropping one delivers the frame to
                // the live subscriber and does NOT duplicate it into pending_read_buf.
                let (rx1, mut sub1) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn sub1");
                let (mut rx2, mut sub2) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn sub2");

                let (entered2_tx, entered2_rx) = std::sync::mpsc::channel();
                let (release2_tx, release2_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_syscall(move || {
                    let _ = entered2_tx.send(());
                    let _ = release2_rx.recv_timeout(Duration::from_secs(5));
                });

                let control_frame = b"CONTROL_TWO_SUBS".to_vec();
                master.write_all(&control_frame).expect("write control frame");
                master.flush().expect("flush control frame");
                entered2_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("reader paused before control syscall");

                drop(rx1);
                release2_tx.send(()).expect("release control reader");

                let mut sub2_got = Vec::new();
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                while sub2_got.len() < control_frame.len() {
                    let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                    let chunk = tokio::time::timeout(rem, rx2.recv())
                        .await
                        .expect("sub2 timed out")
                        .expect("sub2 open");
                    sub2_got.extend_from_slice(&chunk);
                }
                assert_eq!(sub2_got, control_frame);

                sub1.stop();
                sub2.stop();
                let trailing = conn
                    .read_chunk_async(64)
                    .await
                    .expect("trailing read after control");
                assert!(
                    trailing.is_empty(),
                    "control frame delivered to sub2 must not also stash into pending_read_buf: {trailing:?}"
                );

                conn.close();
                drop(slave);
            });
        }

        #[test]
        fn active_subscriber_blocks_direct_read_even_with_pending_read_buffer() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(200)), &sys)
                        .expect("open PTY");

                // Step 1: Populate `pending_read_buf` via a cancelled/timed-out direct read.
                let (read_entered_tx, read_entered_rx) = std::sync::mpsc::channel();
                let (read_release_tx, read_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_after_direct_read(move || {
                    let _ = read_entered_tx.send(());
                    let _ = read_release_rx.recv_timeout(Duration::from_secs(5));
                });

                let stashed = b"STASHED_FOR_SUBSCRIBER".to_vec();
                master.write_all(&stashed).expect("write stashed");
                master.flush().expect("flush stashed");

                let first = conn.read_chunk_async(64).await.expect("first timed-out read");
                read_entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("direct read paused after OS read");
                assert!(first.is_empty());
                read_release_tx.send(()).expect("release direct read to stash");

                // Step 2: Pause the new reader thread BEFORE it drains `pending_read_buf`.
                let (drain_entered_tx, drain_entered_rx) = std::sync::mpsc::channel();
                let (drain_release_tx, drain_release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_pending_drain(move || {
                    let _ = drain_entered_tx.send(());
                    let _ = drain_release_rx.recv_timeout(Duration::from_secs(5));
                });

                let (mut rx, mut sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn reader after timed-out direct read");
                drain_entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("reader paused before draining pending_read_buf");

                // Step 3: While subscriber is active and `pending_read_buf` is still non-empty,
                // direct `read_chunk_async` MUST return Busy instead of stealing buffered bytes.
                let busy = conn
                    .read_chunk_async(64)
                    .await
                    .expect_err("direct read must return Busy while subscriber is active");
                assert!(matches!(busy, SerialError::Busy(_)), "expected SerialError::Busy, got {busy:?}");

                // Step 4: Release reader and confirm subscriber receives full stashed payload.
                drain_release_tx.send(()).expect("release reader drain");
                let mut got = Vec::new();
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                while got.len() < stashed.len() {
                    let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                    let chunk = tokio::time::timeout(rem, rx.recv())
                        .await
                        .expect("subscriber timed out waiting for stashed bytes")
                        .expect("subscriber open");
                    got.extend_from_slice(&chunk);
                }
                assert_eq!(got, stashed);

                // Step 5: Stop subscriber and verify direct read works normally afterwards.
                sub.stop();
                let after_stop = b"AFTER_SUB_STOP".to_vec();
                master.write_all(&after_stop).expect("write after_stop");
                master.flush().expect("flush after_stop");

                let mut direct = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while direct.len() < after_stop.len() && Instant::now() < deadline {
                    let chunk = conn.read_chunk_async(64).await.expect("direct read after stop");
                    direct.extend_from_slice(&chunk);
                }
                assert_eq!(direct, after_stop);

                conn.close();
                drop(slave);
            });
        }

        #[test]
        fn concurrent_stop_and_spawn_reader_waits_for_old_reader_exit() {
            let _hook_guard = test_hooks::TestHooksGuard::acquire();
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime");

            rt.block_on(async {
                let (mut master, slave) = serialport::TTYPort::pair().expect("create PTY pair");
                let slave_path = slave.name().expect("slave PTY name");
                let sys = unrestricted_sys();
                let mut conn =
                    SerialConnection::open(&slave_path, test_config(Duration::from_millis(200)), &sys)
                        .expect("open PTY");

                let (_old_rx, mut old_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("spawn old reader");

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                test_hooks::set_before_reader_syscall(move || {
                    let _ = entered_tx.send(());
                    let _ = release_rx.recv_timeout(Duration::from_secs(5));
                });

                // Wake the old reader so it passes `has_live_subscribers` and pauses right before `read()`.
                master.write_all(b"OLD_TRIGGER").expect("write trigger");
                master.flush().expect("flush trigger");
                entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("old reader reached pre-syscall hook");

                // Move old_sub to another thread to call `stop()`, which detaches the old driver and blocks in join.
                let stopper = std::thread::spawn(move || {
                    old_sub.stop();
                });

                // Release the old reader shortly after `spawn_reader` begins waiting on `reader_threads_in_flight`.
                let releaser = std::thread::spawn(move || {
                    std::thread::sleep(Duration::from_millis(40));
                    let _ = release_tx.send(());
                });

                // `spawn_reader` must wait for the old reader to exit before returning the new subscription.
                let (mut new_rx, mut new_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 256)
                    .expect("respawn reader");

                releaser.join().expect("join releaser");
                stopper.join().expect("join stopper");

                // Every byte written AFTER `spawn_reader` returned must be delivered intact to `new_rx`.
                let fresh = b"NEW_SUB_MUST_RECEIVE_ALL_12345".to_vec();
                master.write_all(&fresh).expect("write fresh");
                master.flush().expect("flush fresh");

                let mut collected = Vec::new();
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                while !collected.ends_with(&fresh) {
                    let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                    assert!(!rem.is_zero(), "timed out waiting for fresh suffix; got {collected:?}");
                    let chunk = tokio::time::timeout(rem, new_rx.recv())
                        .await
                        .expect("timed out waiting for fresh bytes")
                        .expect("new_rx closed early");
                    collected.extend_from_slice(&chunk);
                }
                assert!(
                    collected.ends_with(&fresh),
                    "new subscription missed bytes: got {collected:?}, expected suffix {fresh:?}"
                );

                new_sub.stop();
                conn.close();
                drop(slave);
            });
        }
    }
}
