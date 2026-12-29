//! End-to-end integration tests for `nsh-serial` using real kernel PTY pairs (`libc::openpty`),
//! real `Serial::list_ports` enumeration, Native Shell capability enforcement, and the real
//! `nsh-js` / `nsh-core` runtime.

use std::sync::Arc;

use nsh_core::access::{Access, Capabilities, TrustedPaths};
use nsh_core::element::{Quotas, System, declarations};
use nsh_serial::{Serial, SerialOpenOptions, SerialPort, authorize_serial_path, registry};

fn build_unrestricted_system() -> System {
    System::new(Arc::new(Access::all()), None, TrustedPaths::default(), Quotas::default())
}

#[test]
fn list_ports_enumerates_host_cleanly() {
    let sys = build_unrestricted_system();
    let ports = Serial::list_ports(sys).expect("list_ports succeeds on host");
    for port in &ports {
        assert!(!port.port_name.is_empty());
        assert!(matches!(port.port_type.as_str(), "usb" | "pci" | "bluetooth" | "unknown"));
    }
}

#[test]
fn invalid_serial_parameters_are_rejected_with_range_error() {
    let sys = build_unrestricted_system();

    let err_bits = SerialPort::open(
        "/dev/null".to_owned(),
        SerialOpenOptions::new(9600, Some(9), None, None, None, None),
        sys.clone(),
    )
    .err()
    .expect("data_bits=9 must fail");
    assert_eq!(err_bits.code(), Some("EINVAL"));

    let err_stop = SerialPort::open(
        "/dev/null".to_owned(),
        SerialOpenOptions::new(9600, Some(8), None, Some(3), None, None),
        sys.clone(),
    )
    .err()
    .expect("stop_bits=3 must fail");
    assert_eq!(err_stop.code(), Some("EINVAL"));

    let err_baud = SerialPort::open(
        "/dev/null".to_owned(),
        SerialOpenOptions::new(0, Some(8), None, Some(1), None, None),
        sys,
    )
    .err()
    .expect("baud_rate=0 must fail");
    assert_eq!(err_baud.code(), Some("EINVAL"));
}

#[test]
fn typescript_declarations_contain_serial_api() {
    let reg = registry();
    let decls = declarations(&reg, &[]);
    #[cfg(feature = "nsh")]
    {
        assert!(decls.contains("Serial"), "missing Serial in declarations:\n{decls}");
        assert!(decls.contains("SerialPort"), "missing SerialPort in declarations:\n{decls}");
        assert!(
            decls.contains("SerialOpenOptions"),
            "missing SerialOpenOptions in declarations:\n{decls}"
        );
        assert!(
            decls.contains("onData(listener: (value: Uint8Array) => void): () => void"),
            "unexpected onData signature in declarations:\n{decls}"
        );
        assert!(decls.contains("dataBits"), "missing dataBits in declarations:\n{decls}");
    }
    #[cfg(not(feature = "nsh"))]
    {
        assert!(
            !decls.contains("Serial"),
            "nsh feature disabled must not export Serial:\n{decls}"
        );
        assert!(
            !decls.contains("SerialPort"),
            "nsh feature disabled must not export SerialPort:\n{decls}"
        );
    }
}

fn extract_readme_json_block(markdown: &str) -> String {
    let mut lines = markdown.lines();
    let mut in_json_fence = false;
    let mut block = Vec::new();
    for line in &mut lines {
        let trimmed = line.trim();
        if !in_json_fence {
            if trimmed == "```json" {
                in_json_fence = true;
            }
        } else if trimmed == "```" {
            return block.join("\n");
        } else {
            block.push(line);
        }
    }
    panic!("README must include a fenced ```json capabilities example");
}

#[test]
fn readme_capability_example_parses_and_rejects_globs() {
    let readme = include_str!("../README.md");
    let readme_lf = readme.replace("\r\n", "\n");
    let readme_crlf = readme_lf.replace('\n', "\r\n");

    let json_lf = extract_readme_json_block(&readme_lf);
    let json_crlf = extract_readme_json_block(&readme_crlf);
    assert_eq!(json_lf, json_crlf, "CRLF and LF extraction must match");

    let parsed: serde_json::Value = serde_json::from_str(&json_lf).expect("valid README JSON");
    let caps = Capabilities::from_json(&parsed).expect("README capabilities example must parse cleanly");
    assert!(caps.application);
    assert!(caps.fs.write.iter().any(|p| p == "/dev/ttyUSB0"));
    assert!(caps.fs.write.iter().any(|p| p == "/dev/pts"));

    // Verify Native Shell rejects wildcard globs like /dev/tty* or /dev/pts/*.
    for glob in ["/dev/tty*", "/dev/pts/*"] {
        let bad = serde_json::json!({ "fs": { "write": [glob] } });
        assert!(
            Capabilities::from_json(&bad).is_err(),
            "wildcard pattern `{glob}` must be rejected by Capabilities::from_json"
        );
    }

    // Verify non-ASCII path inputs never panic in authorize_serial_path on any OS.
    let restricted_sys = System::new(
        Arc::new(Access {
            declared: caps,
            granted: None,
        }),
        None,
        TrustedPaths::default(),
        Quotas::default(),
    );
    for input in ["A串口", "AB设备", "😀"] {
        let _ = authorize_serial_path(input, &restricted_sys);
    }
}

#[cfg(unix)]
mod unix_pty_tests {
    use std::cell::{Cell, RefCell};
    use std::fs::File;
    use std::io::{Read, Write};
    use std::os::fd::{AsRawFd, FromRawFd};
    use std::path::Path;
    use std::pin::pin;
    use std::sync::{Arc, RwLock, RwLockReadGuard};
    use std::task::{Context, Poll, Waker};
    use std::time::{Duration, Instant};

    use nsh_core::access::{Access, Capabilities, TrustedPaths};
    use nsh_core::element::{Quotas, System, codes};
    use nsh_serial::{
        MAX_READ_CHUNK_SIZE, MAX_SUBSCRIBER_QUEUED_CHUNKS, Serial, SerialConnection, SerialError,
        SerialFlowControl, SerialOpenOptions, SerialParity, SerialPort, ValidatedSerialConfig,
    };

    use super::build_unrestricted_system;

    fn build_fs_restricted_system(data_dir: &Path, write_roots: Vec<String>) -> System {
        let mut caps = Capabilities::default();
        caps.fs.write = write_roots;
        let access = Access {
            declared: caps,
            granted: None,
        };
        System::new(
            Arc::new(access),
            Some(data_dir.to_path_buf()),
            TrustedPaths::default(),
            Quotas::default(),
        )
    }

    /// Prevents subprocess-spawning tests from `vfork`/`exec`ing while in-process tests hold
    /// `flock`-locked PTY descriptors (which are inherited briefly between `vfork` and `execve`).
    static IN_PROCESS_PTY_LOCK: RwLock<()> = RwLock::new(());

    thread_local! {
        static PTY_LOCK_DEPTH: Cell<usize> = const { Cell::new(0) };
        static PTY_LOCK_GUARD: RefCell<Option<RwLockReadGuard<'static, ()>>> = const { RefCell::new(None) };
    }

    struct PtyLockLease;

    impl PtyLockLease {
        fn acquire() -> Self {
            PTY_LOCK_DEPTH.with(|depth| {
                let d = depth.get();
                if d == 0 {
                    let guard = IN_PROCESS_PTY_LOCK.read().unwrap_or_else(|err| err.into_inner());
                    PTY_LOCK_GUARD.with(|slot| {
                        *slot.borrow_mut() = Some(guard);
                    });
                }
                depth.set(d + 1);
            });
            Self
        }
    }

    impl Drop for PtyLockLease {
        fn drop(&mut self) {
            PTY_LOCK_DEPTH.with(|depth| {
                let d = depth.get().saturating_sub(1);
                depth.set(d);
                if d == 0 {
                    PTY_LOCK_GUARD.with(|slot| {
                        let _ = slot.borrow_mut().take();
                    });
                }
            });
        }
    }

    struct PtyPair {
        master: File,
        slave_path: String,
        _slave_keepalive: File,
        _in_process_guard: PtyLockLease,
    }

    fn create_kernel_pty() -> PtyPair {
        let in_process_guard = PtyLockLease::acquire();
        let mut master_fd: libc::c_int = -1;
        let mut slave_fd: libc::c_int = -1;
        let mut name_buf = [0 as libc::c_char; 256];

        // SAFETY: valid pointers to stack integers and fixed-size name buffer.
        let rc = unsafe {
            libc::openpty(
                &mut master_fd,
                &mut slave_fd,
                name_buf.as_mut_ptr(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        assert_eq!(rc, 0, "libc::openpty failed: {}", std::io::Error::last_os_error());

        // Set FD_CLOEXEC on test PTY descriptors so child processes never inherit them.
        // SAFETY: master_fd and slave_fd are valid open descriptors returned by openpty.
        unsafe {
            let _ = libc::fcntl(master_fd, libc::F_SETFD, libc::FD_CLOEXEC);
            let _ = libc::fcntl(slave_fd, libc::F_SETFD, libc::FD_CLOEXEC);
        }

        // Put master into raw mode so binary bytes (0x0a, 0x0d, 0x03, etc.) pass unmodified.
        // SAFETY: master_fd is a valid open PTY master descriptor.
        unsafe {
            let mut termios: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(master_fd, &mut termios) == 0 {
                libc::cfmakeraw(&mut termios);
                libc::tcsetattr(master_fd, libc::TCSANOW, &termios);
            }
        }

        // SAFETY: name_buf is NUL-terminated by openpty.
        let slave_cstr = unsafe { std::ffi::CStr::from_ptr(name_buf.as_ptr()) };
        let slave_path = slave_cstr
            .to_str()
            .expect("PTY slave path must be UTF-8")
            .to_owned();

        // SAFETY: master_fd and slave_fd are owned descriptors returned by openpty.
        let master = unsafe { File::from_raw_fd(master_fd) };
        let slave_keepalive = unsafe { File::from_raw_fd(slave_fd) };

        PtyPair {
            master,
            slave_path,
            _slave_keepalive: slave_keepalive,
            _in_process_guard: in_process_guard,
        }
    }

    fn set_fd_nonblocking(fd: libc::c_int) {
        // SAFETY: valid open file descriptor.
        unsafe {
            let flags = libc::fcntl(fd, libc::F_GETFL);
            assert!(flags >= 0, "F_GETFL failed: {}", std::io::Error::last_os_error());
            let rc = libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
            assert_eq!(rc, 0, "F_SETFL O_NONBLOCK failed: {}", std::io::Error::last_os_error());
        }
    }

    fn open_pty_port(slave_path: &str, timeout_ms: u32, sys: System) -> SerialPort {
        SerialPort::open(
            slave_path.to_owned(),
            SerialOpenOptions::new(
                115_200,
                Some(8),
                Some(SerialParity::None),
                Some(1),
                Some(SerialFlowControl::None),
                Some(timeout_ms),
            ),
            sys,
        )
        .expect("open PTY slave via public SerialPort::open")
    }

    fn pty_test_config(timeout: Duration) -> ValidatedSerialConfig {
        ValidatedSerialConfig {
            baud_rate: 115_200,
            data_bits: serialport::DataBits::Eight,
            parity: serialport::Parity::None,
            stop_bits: serialport::StopBits::One,
            flow_control: serialport::FlowControl::None,
            timeout,
        }
    }

    fn open_pty_connection(slave_path: &str, timeout: Duration, sys: &System) -> SerialConnection {
        SerialConnection::open(slave_path, pty_test_config(timeout), sys)
            .expect("open PTY slave via SerialConnection::open")
    }

    async fn read_exact_channel(rx: &mut tokio::sync::mpsc::Receiver<Vec<u8>>, expected: usize) -> Vec<u8> {
        let mut out = Vec::new();
        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        while out.len() < expected {
            let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
            let chunk = tokio::time::timeout(rem, rx.recv())
                .await
                .expect("timed out waiting for channel bytes")
                .expect("subscriber channel closed early");
            out.extend_from_slice(&chunk);
        }
        out
    }

    #[tokio::test]
    async fn real_kernel_pty_loopback_write_read_and_on_data_stream() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut port = open_pty_port(&pty.slave_path, 500, sys);

        assert!(port.is_open());
        assert_eq!(port.port_name(), pty.slave_path);

        // 1. Write from SerialPort -> verify exact bytes arrive on PTY master fd.
        let outbound = b"AT+PING\r\n\x01\x02\xfe\xff".to_vec();
        let written = port
            .connection()
            .write_all_async(outbound.clone())
            .await
            .expect("write to PTY slave");
        assert_eq!(written as usize, outbound.len());

        let mut master_reader = pty.master.try_clone().expect("clone PTY master");
        let expected_len = outbound.len();
        let received_on_master = tokio::task::spawn_blocking(move || {
            let mut buf = vec![0u8; expected_len];
            master_reader.read_exact(&mut buf)?;
            Ok::<Vec<u8>, std::io::Error>(buf)
        })
        .await
        .expect("join master read")
        .expect("read_exact from PTY master");
        assert_eq!(received_on_master, outbound);

        // 2. Write from PTY master -> verify exact framing via spawn_reader (onData channel).
        let (mut rx, mut subscription) = port
            .connection_mut()
            .spawn_reader(Duration::from_millis(20), 1024)
            .expect("spawn serial reader thread");

        let inbound = b"OK+PONG\r\n\x10\x20\x30".to_vec();
        pty.master.write_all(&inbound).expect("write to PTY master");
        pty.master.flush().expect("flush PTY master");

        let collected = read_exact_channel(&mut rx, inbound.len()).await;
        assert_eq!(collected, inbound);

        // Stop reader subscription cleanly and test direct read_chunk_async.
        subscription.stop();
        let direct_payload = b"DIRECT_FRAME".to_vec();
        pty.master
            .write_all(&direct_payload)
            .expect("write direct payload");
        pty.master.flush().expect("flush direct payload");

        let mut direct_collected = Vec::new();
        for _ in 0..10 {
            let chunk = port
                .connection()
                .read_chunk_async(64)
                .await
                .expect("direct read_chunk_async");
            direct_collected.extend_from_slice(&chunk);
            if direct_collected.len() >= direct_payload.len() {
                break;
            }
        }
        assert_eq!(direct_collected, direct_payload);

        // Close cleanly and verify closed state rejects subsequent I/O.
        port.close();
        assert!(!port.is_open());
        let closed_err = port
            .connection()
            .write_all_async(b"after-close".to_vec())
            .await
            .expect_err("writing to closed port must fail");
        assert!(matches!(closed_err, SerialError::Closed(_)));
    }

    #[test]
    fn capability_authorization_enforces_fs_write_and_symlink_containment() {
        let pty = create_kernel_pty();
        let tmp = tempfile::tempdir().expect("create tempdir");

        // 1. Restricted fs.write covering only tempdir must deny the PTY slave path.
        let denied_sys = build_fs_restricted_system(tmp.path(), vec!["${dataDir}".to_owned()]);
        let err = SerialPort::open(
            pty.slave_path.clone(),
            SerialOpenOptions::new(9600, None, None, None, None, Some(200)),
            denied_sys.clone(),
        )
        .err()
        .expect("ungranted PTY path must be rejected");
        assert_eq!(err.code(), Some(codes::ACCESS_DENIED));

        // 2. Symlink inside granted tempdir pointing to PTY device outside root must be denied.
        let link_path = tmp.path().join("escaped-tty");
        std::os::unix::fs::symlink(&pty.slave_path, &link_path).expect("create symlink");
        let escape_err = SerialPort::open(
            link_path.to_string_lossy().into_owned(),
            SerialOpenOptions::new(9600, None, None, None, None, Some(200)),
            denied_sys.clone(),
        )
        .err()
        .expect("symlink escape must be rejected");
        assert_eq!(escape_err.code(), Some(codes::ACCESS_DENIED));

        // 3. Empty capabilities deny list_ports.
        let list_err = Serial::list_ports(denied_sys).expect_err("list_ports denied without grant");
        assert_eq!(list_err.code(), Some(codes::ACCESS_DENIED));

        // 4. Restricted fs.write explicitly granting the actual PTY parent directory permits opening.
        let slave_parent = Path::new(&pty.slave_path)
            .parent()
            .expect("PTY slave parent directory")
            .to_string_lossy()
            .into_owned();
        let dir_caps = Capabilities::from_json(&serde_json::json!({
            "fs": { "write": [slave_parent] }
        }))
        .expect("parse directory-root capabilities");
        let dir_sys = System::new(
            Arc::new(Access {
                declared: dir_caps,
                granted: None,
            }),
            Some(tmp.path().to_path_buf()),
            TrustedPaths::default(),
            Quotas::default(),
        );
        let mut port = open_pty_port(&pty.slave_path, 200, dir_sys);
        assert!(port.is_open());
        port.close();

        // 5. Exact device-path grant parsed via Capabilities::from_json also permits opening.
        let exact_caps = Capabilities::from_json(&serde_json::json!({
            "fs": { "write": [pty.slave_path] }
        }))
        .expect("parse exact-device capabilities");
        let exact_sys = System::new(
            Arc::new(Access {
                declared: exact_caps,
                granted: None,
            }),
            Some(tmp.path().to_path_buf()),
            TrustedPaths::default(),
            Quotas::default(),
        );
        let mut exact_port = open_pty_port(&pty.slave_path, 200, exact_sys);
        assert!(exact_port.is_open());
        exact_port.close();
    }

    #[tokio::test]
    async fn timeout_empty_read_and_repeated_reader_stop_prunes_handles() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(15), &sys);

        // Empty read on timeout/WouldBlock returns Ok(vec![]).
        let empty = conn
            .read_chunk_async(64)
            .await
            .expect("empty read on timeout must return Ok([])");
        assert!(empty.is_empty());

        // Repeated reader start/stop cycles must prune stopped reader handles instead of leaking.
        for _ in 0..10 {
            let (_rx, mut sub) = conn
                .spawn_reader(Duration::from_millis(10), 256)
                .expect("spawn reader");
            assert_eq!(conn.active_reader_count(), 1);
            sub.stop();
            assert_eq!(conn.active_reader_count(), 0);
        }

        // Verify PTY stream still delivers bytes cleanly after repeated start/stop cycles.
        let (mut rx, mut sub) = conn
            .spawn_reader(Duration::from_millis(15), 256)
            .expect("spawn final reader");
        pty.master.write_all(b"ALIVE").expect("write to master");
        pty.master.flush().expect("flush master");
        let chunk = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .expect("timed out waiting for ALIVE")
            .expect("reader channel open");
        assert_eq!(chunk, b"ALIVE");
        sub.stop();
        conn.close();
    }

    #[tokio::test]
    async fn multi_subscriber_fanout_bounded_stop_and_busy_direct_read() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

        let (mut rx1, mut sub1) = conn
            .spawn_reader(Duration::from_secs(2), 1024)
            .expect("spawn first subscriber");
        let (mut rx2, mut sub2) = conn
            .spawn_reader(Duration::from_secs(2), 1024)
            .expect("spawn second subscriber");
        assert_eq!(conn.active_reader_count(), 2);

        // Direct read while streaming must fail cleanly with Busy instead of stealing bytes.
        let busy_err = conn
            .read_chunk_async(64)
            .await
            .expect_err("direct read must reject while streaming");
        assert!(matches!(busy_err, SerialError::Busy(_)));

        // Send numbered binary payload; BOTH subscribers must receive every byte in order.
        let mut phase1 = Vec::new();
        for seq in 0u8..32 {
            phase1.extend_from_slice(&[0xaa, seq, 0xff ^ seq, 0x55]);
        }
        pty.master.write_all(&phase1).expect("write phase1");
        pty.master.flush().expect("flush phase1");

        let (got1, got2) = tokio::join!(
            read_exact_channel(&mut rx1, phase1.len()),
            read_exact_channel(&mut rx2, phase1.len()),
        );
        assert_eq!(got1, phase1);
        assert_eq!(got2, phase1);

        // Stopping subscriber 1 must complete immediately without hanging, leaving subscriber 2 active.
        let stop1_start = Instant::now();
        sub1.stop();
        assert!(
            stop1_start.elapsed() < Duration::from_millis(500),
            "sub1.stop() blocked for {:?}",
            stop1_start.elapsed()
        );
        assert_eq!(conn.active_reader_count(), 1);

        let phase2 = b"PHASE2_ONLY_SUB2\x00\x01\x02".to_vec();
        pty.master.write_all(&phase2).expect("write phase2");
        pty.master.flush().expect("flush phase2");
        let got2_phase2 = read_exact_channel(&mut rx2, phase2.len()).await;
        assert_eq!(got2_phase2, phase2);

        // Stopping last subscriber must wake the 2-second poll immediately and join cleanly.
        let stop2_start = Instant::now();
        sub2.stop();
        assert!(
            stop2_start.elapsed() < Duration::from_millis(500),
            "sub2.stop() blocked for {:?}",
            stop2_start.elapsed()
        );
        assert_eq!(conn.active_reader_count(), 0);

        // Direct read works again once all subscriptions stopped.
        let direct = b"DIRECT_AFTER_STOP".to_vec();
        pty.master.write_all(&direct).expect("write direct");
        pty.master.flush().expect("flush direct");
        let mut got_direct = Vec::new();
        for _ in 0..10 {
            let chunk = conn.read_chunk_async(64).await.expect("direct read after stop");
            got_direct.extend_from_slice(&chunk);
            if got_direct.len() >= direct.len() {
                break;
            }
        }
        assert_eq!(got_direct, direct);
        conn.close();
    }

    #[tokio::test]
    async fn dropping_rx_without_stop_terminates_reader_before_direct_read() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

        for round in 0u8..8 {
            let (rx, _kept_sub) = conn
                .spawn_reader(Duration::from_secs(2), 256)
                .expect("spawn reader");

            // Drop ONLY the receiver without calling `active_reader_count()` or `stop()`.
            drop(rx);

            // Write a frame and give the background reader thread time to wake on POLLIN.
            // Because it checks live subscribers before reading, it must exit without consuming bytes.
            let frame = format!("INTACT_DIRECT_ROUND_{round:02}").into_bytes();
            pty.master.write_all(&frame).expect("write direct frame");
            pty.master.flush().expect("flush direct frame");
            tokio::time::sleep(Duration::from_millis(25)).await;

            let mut received = Vec::new();
            for _ in 0..10 {
                let chunk = conn
                    .read_chunk_async(64)
                    .await
                    .expect("direct read after drop(rx)");
                received.extend_from_slice(&chunk);
                if received.len() >= frame.len() {
                    break;
                }
            }
            assert_eq!(received, frame, "direct frame corrupted on round {round}");
        }

        // Control: dropping one receiver while a second subscriber remains live keeps delivering to the second.
        let (rx1, _sub1) = conn
            .spawn_reader(Duration::from_millis(20), 256)
            .expect("spawn first");
        let (mut rx2, mut sub2) = conn
            .spawn_reader(Duration::from_millis(20), 256)
            .expect("spawn second");
        drop(rx1);
        let control_frame = b"STILL_LIVE_SUB2".to_vec();
        pty.master.write_all(&control_frame).expect("write control");
        pty.master.flush().expect("flush control");
        let got = read_exact_channel(&mut rx2, control_frame.len()).await;
        assert_eq!(got, control_frame);
        sub2.stop();

        conn.close();
    }

    #[tokio::test]
    async fn multi_subscriber_respects_per_subscriber_chunk_size_bounds() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

        let (mut small_rx, mut small_sub) = conn
            .spawn_reader(Duration::from_millis(15), 1)
            .expect("spawn 1-byte subscriber");
        let (mut large_rx, mut large_sub) = conn
            .spawn_reader(Duration::from_millis(15), 4096)
            .expect("spawn 4096-byte subscriber");

        let payload: Vec<u8> = (0u8..128).collect();
        pty.master.write_all(&payload).expect("write 128 bytes");
        pty.master.flush().expect("flush 128 bytes");

        let collect_small = async {
            let mut out = Vec::new();
            let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
            while out.len() < payload.len() {
                let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                let chunk = tokio::time::timeout(rem, small_rx.recv())
                    .await
                    .expect("small subscriber timed out")
                    .expect("small subscriber closed early");
                assert_eq!(
                    chunk.len(),
                    1,
                    "1-byte subscriber received oversized chunk of {} bytes",
                    chunk.len()
                );
                out.extend_from_slice(&chunk);
            }
            out
        };

        let (small_got, large_got) =
            tokio::join!(collect_small, read_exact_channel(&mut large_rx, payload.len()));
        assert_eq!(small_got, payload);
        assert_eq!(large_got, payload);

        // Stop the large subscriber and verify the 1-byte subscriber still receives 1-byte chunks.
        large_sub.stop();
        let tail: Vec<u8> = (128u8..144).collect();
        pty.master.write_all(&tail).expect("write tail");
        pty.master.flush().expect("flush tail");

        let mut tail_got = Vec::new();
        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        while tail_got.len() < tail.len() {
            let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
            let chunk = tokio::time::timeout(rem, small_rx.recv())
                .await
                .expect("small subscriber tail timed out")
                .expect("small subscriber closed early");
            assert_eq!(chunk.len(), 1);
            tail_got.extend_from_slice(&chunk);
        }
        assert_eq!(tail_got, tail);

        small_sub.stop();
        conn.close();
    }

    #[tokio::test]
    async fn bounded_subscriber_overflow_closes_slow_subscriber_without_blocking_healthy_one() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

        // Sub-case A: single bulk write. Slow subscriber has read_chunk_size=4 so even if the OS
        // coalesces everything into a single read(), splitting into 4-byte chunks guarantees
        // > MAX_SUBSCRIBER_QUEUED_CHUNKS queued items.
        for single_bulk_write in [true, false] {
            let (mut healthy_rx, mut healthy_sub) = conn
                .spawn_reader(Duration::from_millis(10), 256)
                .expect("spawn healthy subscriber");
            let (mut slow_rx, mut slow_sub) = conn
                .spawn_reader(Duration::from_millis(10), 4)
                .expect("spawn slow subscriber");
            assert_eq!(conn.active_reader_count(), 2);

            let total_chunks = MAX_SUBSCRIBER_QUEUED_CHUNKS + 40;
            let expected_bytes = total_chunks * 4;
            let healthy_task = tokio::spawn(async move {
                let mut total_bytes = 0usize;
                while total_bytes < expected_bytes {
                    let chunk = tokio::time::timeout(Duration::from_secs(5), healthy_rx.recv())
                        .await
                        .expect("healthy subscriber timed out")
                        .expect("healthy subscriber closed unexpectedly");
                    total_bytes += chunk.len();
                }
                (healthy_rx, total_bytes)
            });

            if single_bulk_write {
                let mut bulk = Vec::with_capacity(expected_bytes);
                for seq in 0..total_chunks {
                    bulk.extend_from_slice(&(seq as u32).to_le_bytes());
                }
                pty.master.write_all(&bulk).expect("write bulk overflow payload");
                pty.master.flush().expect("flush bulk overflow payload");
            } else {
                for seq in 0..total_chunks {
                    let tag = (seq as u32).to_le_bytes();
                    pty.master.write_all(&tag).expect("write overflow chunk");
                }
                pty.master.flush().expect("flush overflow chunks");
            }

            let (mut healthy_rx, healthy_bytes) = healthy_task.await.expect("join healthy task");
            assert_eq!(healthy_bytes, expected_bytes);

            // Reader must evict the overflowed slow subscriber without waiting for slow_rx to drain.
            let deadline = Instant::now() + Duration::from_secs(2);
            while conn.active_reader_count() != 1 && Instant::now() < deadline {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            assert_eq!(
                conn.active_reader_count(),
                1,
                "slow subscriber must be evicted on overflow (single_bulk_write={single_bulk_write})"
            );

            // Confirm slow subscriber closed after draining at most MAX_SUBSCRIBER_QUEUED_CHUNKS.
            let mut slow_drained = 0usize;
            while tokio::time::timeout(Duration::from_secs(2), slow_rx.recv())
                .await
                .expect("slow subscriber channel must close on overflow")
                .is_some()
            {
                slow_drained += 1;
            }
            assert!(
                slow_drained <= MAX_SUBSCRIBER_QUEUED_CHUNKS,
                "slow subscriber buffered {slow_drained} chunks > {MAX_SUBSCRIBER_QUEUED_CHUNKS}"
            );

            // Healthy subscriber must continue receiving post-overflow frames.
            let post = b"POST_OVERFLOW_OK";
            pty.master.write_all(post).expect("write post-overflow payload");
            pty.master.flush().expect("flush post-overflow payload");
            let got_post = read_exact_channel(&mut healthy_rx, post.len()).await;
            assert_eq!(got_post, post);

            let stop_start = Instant::now();
            slow_sub.stop();
            healthy_sub.stop();
            assert!(stop_start.elapsed() < Duration::from_millis(500));
            assert_eq!(conn.active_reader_count(), 0);
        }

        conn.close();
    }

    #[tokio::test]
    async fn posix_write_respects_timeout_on_full_pty_buffer() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(100), &sys);

        // Do NOT read from master so the kernel PTY output buffer fills completely.
        let payload = vec![0x5au8; 1024 * 1024];
        let started = Instant::now();
        let write_result = tokio::time::timeout(Duration::from_secs(2), conn.write_all_async(payload))
            .await
            .expect("write_all_async hung past outer 2s guard");
        let elapsed = started.elapsed();

        let err = write_result.expect_err("write to full PTY buffer must time out");
        assert!(
            matches!(err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::TimedOut),
            "expected TimedOut error, got {err:?}"
        );
        assert!(elapsed < Duration::from_secs(1), "write timeout took too long: {elapsed:?}");

        // Drain everything buffered on master, then verify normal writes succeed again.
        set_fd_nonblocking(pty.master.as_raw_fd());
        let mut drain_buf = [0u8; 4096];
        loop {
            match pty.master.read(&mut drain_buf) {
                Ok(0) => break,
                Ok(_) => {},
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(err) => panic!("unexpected master drain error: {err}"),
            }
        }

        let recovery = b"RECOVERED_AFTER_TIMEOUT".to_vec();
        let written = conn
            .write_all_async(recovery.clone())
            .await
            .expect("write succeeds after master resumes draining");
        assert_eq!(written as usize, recovery.len());

        let mut received = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while received.len() < recovery.len() && Instant::now() < deadline {
            match pty.master.read(&mut drain_buf) {
                Ok(n) if n > 0 => received.extend_from_slice(&drain_buf[..n]),
                Ok(_) => break,
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                },
                Err(err) => panic!("unexpected master read error: {err}"),
            }
        }
        assert_eq!(received, recovery);
        conn.close();
    }

    #[test]
    fn cancelled_and_expired_queued_write_and_read_do_not_touch_serial_port() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .max_blocking_threads(1)
            .enable_time()
            .build()
            .expect("build single-blocking-thread runtime");

        rt.block_on(async {
            // Part A: Cancelled queued write + close must deliver 0 bytes to master.
            {
                let mut pty = create_kernel_pty();
                set_fd_nonblocking(pty.master.as_raw_fd());
                let sys = build_unrestricted_system();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                {
                    let mut write_fut = pin!(conn.write_all_async(b"CANCELLED_WRITE".to_vec()));
                    let mut cx = Context::from_waker(Waker::noop());
                    assert!(
                        matches!(write_fut.as_mut().poll(&mut cx), Poll::Pending),
                        "write future must be pending while blocking thread is occupied"
                    );
                }

                conn.close();
                assert!(!conn.is_open());

                release_tx.send(()).expect("release blocking thread");
                blocker.await.expect("join blocker");
                tokio::time::sleep(Duration::from_millis(50)).await;

                let mut buf = [0u8; 64];
                match pty.master.read(&mut buf) {
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
                    Ok(0) => {},
                    Ok(n) => panic!("cancelled write leaked {n} bytes to master: {:?}", &buf[..n]),
                    Err(err) => panic!("unexpected master read error: {err}"),
                }
            }

            // Part B: Cancelled queued read must not consume bytes intended for a later read.
            {
                let mut pty = create_kernel_pty();
                let sys = build_unrestricted_system();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                {
                    let mut read_fut = pin!(conn.read_chunk_async(64));
                    let mut cx = Context::from_waker(Waker::noop());
                    assert!(
                        matches!(read_fut.as_mut().poll(&mut cx), Poll::Pending),
                        "read future must be pending while blocking thread is occupied"
                    );
                }

                let expected = b"INTACT_FOR_NEXT_READ".to_vec();
                pty.master.write_all(&expected).expect("write expected payload");
                pty.master.flush().expect("flush expected payload");

                release_tx.send(()).expect("release blocking thread");
                blocker.await.expect("join blocker");

                let mut collected = Vec::new();
                for _ in 0..10 {
                    let chunk = conn.read_chunk_async(64).await.expect("subsequent read");
                    collected.extend_from_slice(&chunk);
                    if collected.len() >= expected.len() {
                        break;
                    }
                }
                assert_eq!(collected, expected);
                conn.close();
            }

            // Part C: Uncancelled queued write & read that expire while queued must not touch port.
            {
                let mut pty = create_kernel_pty();
                set_fd_nonblocking(pty.master.as_raw_fd());
                let sys = build_unrestricted_system();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50), &sys);

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                let err = {
                    let mut write_fut = pin!(conn.write_all_async(b"EXPIRED_WRITE".to_vec()));
                    let mut cx = Context::from_waker(Waker::noop());
                    assert!(matches!(write_fut.as_mut().poll(&mut cx), Poll::Pending));

                    // Wait past the 50 ms write timeout while keeping `write_fut` alive.
                    std::thread::sleep(Duration::from_millis(120));
                    release_tx.send(()).expect("release blocking thread");
                    blocker.await.expect("join blocker");

                    write_fut
                        .await
                        .expect_err("queued write past deadline must time out")
                };
                assert!(
                    matches!(err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::TimedOut),
                    "expected TimedOut, got {err:?}"
                );

                let mut buf = [0u8; 64];
                match pty.master.read(&mut buf) {
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
                    Ok(0) => {},
                    Ok(n) => panic!("expired write leaked {n} bytes to master: {:?}", &buf[..n]),
                    Err(err) => panic!("unexpected master read error: {err}"),
                }

                // Now test expired queued read keeping Future alive past 50 ms timeout.
                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                let expected = b"INTACT_AFTER_EXPIRED_READ".to_vec();
                let expired_read = {
                    let mut read_fut = pin!(conn.read_chunk_async(64));
                    let mut cx = Context::from_waker(Waker::noop());
                    assert!(matches!(read_fut.as_mut().poll(&mut cx), Poll::Pending));

                    std::thread::sleep(Duration::from_millis(120));
                    pty.master.write_all(&expected).expect("write expected payload");
                    pty.master.flush().expect("flush expected payload");

                    release_tx.send(()).expect("release blocking thread");
                    blocker.await.expect("join blocker");

                    read_fut.await.expect("expired read returns empty")
                };
                assert!(
                    expired_read.is_empty(),
                    "expired queued read must not consume fresh data: {expired_read:?}"
                );

                let mut collected = Vec::new();
                for _ in 0..10 {
                    let chunk = conn.read_chunk_async(64).await.expect("subsequent read");
                    collected.extend_from_slice(&chunk);
                    if collected.len() >= expected.len() {
                        break;
                    }
                }
                assert_eq!(collected, expected);
                conn.close();
            }

            // Part D: Blocking-pool queuing itself must be bounded by timeout WITHOUT releasing the hog thread.
            {
                let mut pty = create_kernel_pty();
                set_fd_nonblocking(pty.master.as_raw_fd());
                let sys = build_unrestricted_system();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50), &sys);

                let (entered_tx, entered_rx) = std::sync::mpsc::channel();
                let (release_tx, release_rx) = std::sync::mpsc::channel();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                // While the sole blocking thread stays hogged, both write and read must complete within 300ms.
                let write_err = tokio::time::timeout(
                    Duration::from_millis(300),
                    conn.write_all_async(b"HOGGED_WRITE".to_vec()),
                )
                .await
                .expect("write_all_async hung waiting for blocking pool")
                .expect_err("write must time out while blocking pool is saturated");
                assert!(
                    matches!(write_err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::TimedOut),
                    "expected TimedOut, got {write_err:?}"
                );

                let hogged_read = tokio::time::timeout(Duration::from_millis(300), conn.read_chunk_async(64))
                    .await
                    .expect("read_chunk_async hung waiting for blocking pool")
                    .expect("timed-out read returns empty vec");
                assert!(hogged_read.is_empty());

                // Also cancel (drop) a queued direct read while the blocking pool stays saturated;
                // both timed-out and dropped queued reads must release `read_lock` immediately.
                {
                    let mut cancelled_queued = pin!(conn.read_chunk_async(64));
                    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                    assert!(matches!(
                        cancelled_queued.as_mut().poll(&mut cx),
                        std::task::Poll::Pending
                    ));
                }

                // While the sole blocking thread is STILL hogged, spawning a reader succeeds,
                // receives live PTY bytes, and direct `read_chunk_async` immediately returns Busy
                // instead of blocking on a leaked `read_lock` and returning Ok([]).
                let (mut live_rx, mut live_sub) = conn
                    .spawn_reader(Duration::from_millis(10), 256)
                    .expect("spawn_reader after timed-out/cancelled queued reads");
                pty.master.write_all(b"LIVE_SUB_OK").expect("write LIVE_SUB_OK");
                pty.master.flush().expect("flush LIVE_SUB_OK");
                let got_live = read_exact_channel(&mut live_rx, b"LIVE_SUB_OK".len()).await;
                assert_eq!(got_live, b"LIVE_SUB_OK");

                let busy_start = Instant::now();
                let busy_err = conn
                    .read_chunk_async(64)
                    .await
                    .expect_err("direct read during active subscription must return Busy");
                assert!(
                    matches!(busy_err, SerialError::Busy(_)),
                    "expected SerialError::Busy, got {busy_err:?}"
                );
                assert!(
                    busy_start.elapsed() < Duration::from_millis(40),
                    "direct read waited instead of returning Busy immediately: {:?}",
                    busy_start.elapsed()
                );
                live_sub.stop();

                // Release hog thread and confirm no late writes leaked and subsequent I/O succeeds cleanly.
                release_tx.send(()).expect("release blocking thread");
                blocker.await.expect("join blocker");
                tokio::time::sleep(Duration::from_millis(40)).await;

                // Confirm subsequent direct read receives fresh bytes with zero loss or duplication.
                pty.master.write_all(b"POST_HOG_RX").expect("write POST_HOG_RX");
                pty.master.flush().expect("flush POST_HOG_RX");
                let mut post_rx = Vec::new();
                let rx_deadline = Instant::now() + Duration::from_secs(2);
                while post_rx.len() < b"POST_HOG_RX".len() && Instant::now() < rx_deadline {
                    let chunk = conn.read_chunk_async(64).await.expect("post-hog read");
                    post_rx.extend_from_slice(&chunk);
                }
                assert_eq!(post_rx, b"POST_HOG_RX");
                let trailing_empty = conn.read_chunk_async(64).await.expect("trailing empty read");
                assert!(trailing_empty.is_empty());

                let mut buf = [0u8; 64];
                match pty.master.read(&mut buf) {
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
                    Ok(0) => {},
                    Ok(n) => panic!("timed-out queued write leaked {n} bytes: {:?}", &buf[..n]),
                    Err(err) => panic!("unexpected master read error: {err}"),
                }

                let ok_payload = b"AFTER_POOL_RELEASE".to_vec();
                let written = conn
                    .write_all_async(ok_payload.clone())
                    .await
                    .expect("normal write succeeds after pool release");
                assert_eq!(written as usize, ok_payload.len());

                let mut got_master = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while got_master.len() < ok_payload.len() && Instant::now() < deadline {
                    match pty.master.read(&mut buf) {
                        Ok(n) if n > 0 => got_master.extend_from_slice(&buf[..n]),
                        Ok(_) => break,
                        Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                            std::thread::sleep(Duration::from_millis(5));
                        },
                        Err(err) => panic!("unexpected master read error: {err}"),
                    }
                }
                assert_eq!(got_master, ok_payload);
                conn.close();
            }

            // Part E: timeoutMs == 0 must complete immediately inline on Unix even while the
            // sole Tokio blocking worker thread remains hogged without being released.
            {
                let mut pty = create_kernel_pty();
                set_fd_nonblocking(pty.master.as_raw_fd());
                let sys = build_unrestricted_system();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::ZERO, &sys);

                let (entered_tx, entered_rx) = std::sync::mpsc::channel::<()>();
                let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
                let blocker = tokio::task::spawn_blocking(move || {
                    entered_tx.send(()).expect("signal blocking thread entered");
                    let _ = release_rx.recv();
                });
                entered_rx.recv().expect("wait for blocking thread occupation");

                // Empty zero-timeout read must return Ok([]) immediately without blocking pool.
                let empty = tokio::time::timeout(Duration::from_millis(150), conn.read_chunk_async(64))
                    .await
                    .expect("zero-timeout read hung on saturated blocking pool")
                    .expect("zero-timeout empty read should return Ok([])");
                assert!(empty.is_empty());

                // Zero-timeout write must complete immediately without blocking pool and reach master.
                let inline_payload = b"ZERO_TIMEOUT_INLINE".to_vec();
                let written = tokio::time::timeout(
                    Duration::from_millis(150),
                    conn.write_all_async(inline_payload.clone()),
                )
                .await
                .expect("zero-timeout write hung on saturated blocking pool")
                .expect("zero-timeout write to empty PTY should succeed");
                assert_eq!(written as usize, inline_payload.len());

                let mut got_master = Vec::new();
                let mut buf = [0u8; 64];
                let deadline = Instant::now() + Duration::from_secs(2);
                while got_master.len() < inline_payload.len() && Instant::now() < deadline {
                    match pty.master.read(&mut buf) {
                        Ok(n) if n > 0 => got_master.extend_from_slice(&buf[..n]),
                        Ok(_) => break,
                        Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                            std::thread::sleep(Duration::from_millis(5));
                        },
                        Err(err) => panic!("unexpected master read error: {err}"),
                    }
                }
                assert_eq!(got_master, inline_payload);

                // Zero-timeout read with buffered data must also succeed inline while pool stays hogged.
                let inbound = b"INLINE_INBOUND";
                pty.master.write_all(inbound).expect("write inbound");
                pty.master.flush().expect("flush inbound");
                let mut got_inbound = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while got_inbound.len() < inbound.len() && Instant::now() < deadline {
                    let chunk = tokio::time::timeout(Duration::from_millis(150), conn.read_chunk_async(64))
                        .await
                        .expect("zero-timeout read hung on saturated blocking pool")
                        .expect("zero-timeout read failed");
                    if chunk.is_empty() {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    } else {
                        got_inbound.extend_from_slice(&chunk);
                    }
                }
                assert_eq!(got_inbound, inbound);

                release_tx.send(()).expect("release blocking thread");
                blocker.await.expect("join blocker");
                conn.close();
            }
        });
    }

    #[tokio::test]
    async fn close_joins_reader_and_allows_immediate_reopen_while_subscription_alive() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);

        let (mut rx, _kept_subscription) = conn
            .spawn_reader(Duration::from_secs(2), 256)
            .expect("spawn reader with 2s poll interval");

        // Confirm reader thread is actively running before closing.
        pty.master.write_all(b"WARMUP").expect("write warmup");
        pty.master.flush().expect("flush warmup");
        let warmup = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .expect("timed out waiting for warmup")
            .expect("channel open");
        assert_eq!(warmup, b"WARMUP");

        // Close WITHOUT dropping `_kept_subscription` and assert prompt return + immediate reopen.
        let close_start = Instant::now();
        conn.close();
        assert!(
            close_start.elapsed() < Duration::from_millis(500),
            "close() waited on 2s poll interval: {:?}",
            close_start.elapsed()
        );
        assert!(!conn.is_open());

        let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(500), &sys);
        assert!(reopened.is_open());

        let fresh = b"AFTER_REOPEN".to_vec();
        pty.master.write_all(&fresh).expect("write after reopen");
        pty.master.flush().expect("flush after reopen");

        let mut received = Vec::new();
        for _ in 0..10 {
            let chunk = reopened
                .read_chunk_async(64)
                .await
                .expect("read on reopened port");
            received.extend_from_slice(&chunk);
            if received.len() >= fresh.len() {
                break;
            }
        }
        assert_eq!(received, fresh);

        // Old subscription channel must be closed and not have received `fresh`.
        assert!(rx.recv().await.is_none());
        reopened.close();
    }

    #[tokio::test]
    async fn active_reader_count_becomes_zero_after_master_eof_without_stop() {
        let pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50), &sys);

        let (mut rx, _kept_sub) = conn
            .spawn_reader(Duration::from_millis(50), 256)
            .expect("spawn reader");
        assert_eq!(conn.active_reader_count(), 1);

        drop(pty);

        let closed = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .expect("timed out waiting for EOF channel close");
        assert!(closed.is_none(), "expected None on EOF, got {closed:?}");

        assert_eq!(conn.active_reader_count(), 0);
        conn.close();
    }

    #[tokio::test]
    async fn spawn_reader_validates_read_chunk_size_bounds_synchronously() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

        for invalid in [0usize, MAX_READ_CHUNK_SIZE + 1, usize::MAX] {
            let err = conn
                .spawn_reader(Duration::from_millis(25), invalid)
                .err()
                .unwrap_or_else(|| panic!("read_chunk_size={invalid} must fail"));
            assert!(
                matches!(err, SerialError::Range(_)),
                "expected Range error for {invalid}, got {err:?}"
            );
            assert_eq!(conn.active_reader_count(), 0);
        }

        for valid in [1usize, MAX_READ_CHUNK_SIZE] {
            let (mut rx, mut sub) = conn
                .spawn_reader(Duration::from_millis(25), valid)
                .unwrap_or_else(|err| panic!("read_chunk_size={valid} must succeed: {err:?}"));
            assert_eq!(conn.active_reader_count(), 1);

            let payload = b"OK".to_vec();
            pty.master.write_all(&payload).expect("write payload");
            pty.master.flush().expect("flush payload");

            let got = read_exact_channel(&mut rx, payload.len()).await;
            assert_eq!(got, payload);
            sub.stop();
            assert_eq!(conn.active_reader_count(), 0);
        }

        conn.close();
    }

    #[test]
    fn double_open_returns_ebusy_and_missing_path_returns_enoent() {
        let pty = create_kernel_pty();
        let sys = build_unrestricted_system();

        let mut first = open_pty_port(&pty.slave_path, 200, sys.clone());
        assert!(first.is_open());

        let busy_err = SerialPort::open(
            pty.slave_path.clone(),
            SerialOpenOptions::new(115_200, Some(8), None, Some(1), None, Some(200)),
            sys.clone(),
        )
        .err()
        .expect("second open of exclusive PTY must fail");
        assert_eq!(busy_err.code(), Some("EBUSY"));

        first.close();

        let mut reopened = open_pty_port(&pty.slave_path, 200, sys.clone());
        assert!(reopened.is_open());
        reopened.close();

        let missing_err = SerialPort::open(
            "/dev/nsh-serial-nonexistent-device-999999".to_owned(),
            SerialOpenOptions::new(115_200, Some(8), None, Some(1), None, Some(200)),
            sys,
        )
        .err()
        .expect("missing device path must fail");
        assert_eq!(missing_err.code(), Some("ENOENT"));
    }

    #[tokio::test]
    async fn rust_serial_connection_open_rejects_zero_baud_and_accepts_valid_bauds_on_pty() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();

        let zero_cfg = ValidatedSerialConfig {
            baud_rate: 0,
            data_bits: serialport::DataBits::Eight,
            parity: serialport::Parity::None,
            stop_bits: serialport::StopBits::One,
            flow_control: serialport::FlowControl::None,
            timeout: Duration::from_millis(200),
        };
        let err = SerialConnection::open(&pty.slave_path, zero_cfg, &sys)
            .err()
            .expect("SerialConnection::open must reject baud_rate == 0");
        assert!(
            matches!(err, SerialError::Range(_)),
            "expected SerialError::Range for baud_rate == 0, got {err:?}"
        );

        for baud in [9_600u32, 115_200u32] {
            let cfg = ValidatedSerialConfig {
                baud_rate: baud,
                data_bits: serialport::DataBits::Eight,
                parity: serialport::Parity::None,
                stop_bits: serialport::StopBits::One,
                flow_control: serialport::FlowControl::None,
                timeout: Duration::from_millis(200),
            };
            let mut conn = SerialConnection::open(&pty.slave_path, cfg, &sys)
                .unwrap_or_else(|err| panic!("open PTY at {baud} baud failed: {err:?}"));

            let tx_msg = format!("TX_BAUD_{baud}").into_bytes();
            let written = conn
                .write_all_async(tx_msg.clone())
                .await
                .expect("write_all_async");
            assert_eq!(written as usize, tx_msg.len());
            let mut master_rx = vec![0u8; tx_msg.len()];
            pty.master.read_exact(&mut master_rx).expect("master read_exact");
            assert_eq!(master_rx, tx_msg);

            let rx_msg = format!("RX_BAUD_{baud}").into_bytes();
            pty.master.write_all(&rx_msg).expect("master write_all");
            pty.master.flush().expect("master flush");
            let mut got = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            while got.len() < rx_msg.len() && Instant::now() < deadline {
                let chunk = conn.read_chunk_async(64).await.expect("read_chunk_async");
                got.extend_from_slice(&chunk);
            }
            assert_eq!(got, rx_msg);
            conn.close();
        }
    }

    #[test]
    fn reentrant_sync_waker_stopping_subscription_on_send_and_close_never_deadlocks() {
        use std::sync::Mutex;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::task::{Context, Poll, Wake, Waker};

        const SUBPROCESS_ENV: &str = "NSH_SERIAL_REENTRANT_WAKER_SUBPROCESS";
        if std::env::var_os(SUBPROCESS_ENV).is_none() {
            let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
            let exe = std::env::current_exe().expect("locate test binary");
            let mut child = std::process::Command::new(exe)
                .arg("--exact")
                .arg("unix_pty_tests::reentrant_sync_waker_stopping_subscription_on_send_and_close_never_deadlocks")
                .arg("--nocapture")
                .env(SUBPROCESS_ENV, "1")
                .spawn()
                .expect("spawn isolated reentrant-waker subprocess");

            let deadline = Instant::now() + Duration::from_secs(10);
            loop {
                match child.try_wait().expect("poll subprocess status") {
                    Some(status) => {
                        assert!(status.success(), "reentrant-waker subprocess failed: {status}");
                        return;
                    },
                    None if Instant::now() >= deadline => {
                        let _ = child.kill();
                        let _ = child.wait();
                        panic!("reentrant-waker subprocess deadlocked (> 10s)");
                    },
                    None => std::thread::sleep(Duration::from_millis(20)),
                }
            }
        }

        struct StopOnWake {
            sub: Mutex<Option<nsh_serial::ReaderSubscription>>,
            woke: AtomicBool,
        }

        impl Wake for StopOnWake {
            fn wake(self: Arc<Self>) {
                self.woke.store(true, Ordering::Release);
                if let Some(mut sub) = self.sub.lock().unwrap_or_else(|e| e.into_inner()).take() {
                    sub.stop();
                }
            }
        }

        let sys = build_unrestricted_system();

        // Sub-case A: incoming byte triggers `try_send()` -> synchronous `StopOnWake::wake()`
        // calls `sub.stop()` on the reader thread without deadlocking `hub`.
        {
            let mut pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            let (mut rx, sub) = conn
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("spawn reader for send-wake");

            let state = Arc::new(StopOnWake {
                sub: Mutex::new(Some(sub)),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(rx.poll_recv(&mut cx), Poll::Pending));

            pty.master.write_all(b"Z").expect("write Z");
            pty.master.flush().expect("flush Z");

            let deadline = Instant::now() + Duration::from_secs(2);
            while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(state.woke.load(Ordering::Acquire), "send-triggered waker never fired");
            let deadline = Instant::now() + Duration::from_secs(2);
            while conn.active_reader_count() != 0 && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert_eq!(conn.active_reader_count(), 0);
            conn.close();

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            assert!(reopened.is_open());
            reopened.close();
        }

        // Sub-case B: `conn.close()` drops the last `Sender` outside `hub` -> synchronous
        // `StopOnWake::wake()` calls `sub.stop()` without deadlocking `close()`.
        {
            let pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            let (mut rx, sub) = conn
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("spawn reader for close-wake");

            let state = Arc::new(StopOnWake {
                sub: Mutex::new(Some(sub)),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(rx.poll_recv(&mut cx), Poll::Pending));

            conn.close();
            assert!(state.woke.load(Ordering::Acquire), "close-triggered waker never fired");
            assert!(!conn.is_open());

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            assert!(reopened.is_open());
            reopened.close();
        }

        // Sub-case C: `CloseOnWake` calls `conn.close()` synchronously from the reader thread on
        // the first incoming byte without deadlocking on `in_flight_ops`.
        {
            struct CloseOnWake {
                conn: Arc<Mutex<SerialConnection>>,
                woke: AtomicBool,
            }
            impl Wake for CloseOnWake {
                fn wake(self: Arc<Self>) {
                    self.woke.store(true, Ordering::Release);
                    self.conn.lock().unwrap_or_else(|e| e.into_inner()).close();
                }
            }

            let mut pty = create_kernel_pty();
            let conn = Arc::new(Mutex::new(open_pty_connection(
                &pty.slave_path,
                Duration::from_millis(200),
                &sys,
            )));
            let (mut rx, _sub) = conn
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("spawn reader for CloseOnWake");

            let state = Arc::new(CloseOnWake {
                conn: Arc::clone(&conn),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(rx.poll_recv(&mut cx), Poll::Pending));

            pty.master.write_all(b"C").expect("write C");
            pty.master.flush().expect("flush C");

            let deadline = Instant::now() + Duration::from_secs(2);
            while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(state.woke.load(Ordering::Acquire), "CloseOnWake never fired");
            assert!(!conn.lock().unwrap_or_else(|e| e.into_inner()).is_open());

            // Once reader thread finishes unwinding its InFlightOpGuard, PTY can be reopened cleanly.
            let deadline = Instant::now() + Duration::from_secs(2);
            let mut reopened = loop {
                match SerialConnection::open(
                    &pty.slave_path,
                    pty_test_config(Duration::from_millis(200)),
                    &sys,
                ) {
                    Ok(port) => break port,
                    Err(_) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(5)),
                    Err(err) => panic!("failed to reopen PTY after CloseOnWake: {err:?}"),
                }
            };
            assert!(reopened.is_open());
            reopened.close();
        }

        // Sub-case D: `DropConnOnWake` drops the last `SerialConnection` owner synchronously from
        // the reader thread without deadlocking in `SerialConnection::drop -> close()`.
        {
            struct DropConnOnWake {
                conn: Mutex<Option<SerialConnection>>,
                woke: AtomicBool,
            }
            impl Wake for DropConnOnWake {
                fn wake(self: Arc<Self>) {
                    self.woke.store(true, Ordering::Release);
                    let owned = self.conn.lock().unwrap_or_else(|e| e.into_inner()).take();
                    drop(owned);
                }
            }

            let mut pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            let (mut rx, _sub) = conn
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("spawn reader for DropConnOnWake");

            let state = Arc::new(DropConnOnWake {
                conn: Mutex::new(Some(conn)),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(rx.poll_recv(&mut cx), Poll::Pending));

            pty.master.write_all(b"D").expect("write D");
            pty.master.flush().expect("flush D");

            let deadline = Instant::now() + Duration::from_secs(2);
            while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(state.woke.load(Ordering::Acquire), "DropConnOnWake never fired");

            let deadline = Instant::now() + Duration::from_secs(2);
            let mut reopened = loop {
                match SerialConnection::open(
                    &pty.slave_path,
                    pty_test_config(Duration::from_millis(200)),
                    &sys,
                ) {
                    Ok(port) => break port,
                    Err(_) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(5)),
                    Err(err) => panic!("failed to reopen PTY after DropConnOnWake: {err:?}"),
                }
            };
            assert!(reopened.is_open());
            reopened.close();
        }

        // Sub-case E: synchronous Waker calls `sub.stop()` then immediately `conn.spawn_reader()`
        // on the exiting reader thread -> must return `SerialError::Busy` instead of deadlocking,
        // and caller thread can subsequently spawn a new reader receiving fresh frames in order.
        {
            struct StopAndRespawnOnWake {
                sub: Mutex<Option<nsh_serial::ReaderSubscription>>,
                conn: Arc<Mutex<SerialConnection>>,
                respawn_was_busy: AtomicBool,
                woke: AtomicBool,
            }
            impl Wake for StopAndRespawnOnWake {
                fn wake(self: Arc<Self>) {
                    if let Some(mut sub) = self.sub.lock().unwrap_or_else(|e| e.into_inner()).take() {
                        sub.stop();
                    }
                    let res = self
                        .conn
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .spawn_reader(Duration::from_millis(20), 256);
                    if matches!(res, Err(SerialError::Busy(_))) {
                        self.respawn_was_busy.store(true, Ordering::Release);
                    }
                    self.woke.store(true, Ordering::Release);
                }
            }

            let mut pty = create_kernel_pty();
            let conn = Arc::new(Mutex::new(open_pty_connection(
                &pty.slave_path,
                Duration::from_millis(200),
                &sys,
            )));
            let (mut rx, sub) = conn
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("spawn reader for StopAndRespawnOnWake");

            let state = Arc::new(StopAndRespawnOnWake {
                sub: Mutex::new(Some(sub)),
                conn: Arc::clone(&conn),
                respawn_was_busy: AtomicBool::new(false),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(rx.poll_recv(&mut cx), Poll::Pending));

            pty.master.write_all(b"E").expect("write E");
            pty.master.flush().expect("flush E");

            let deadline = Instant::now() + Duration::from_secs(2);
            while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(state.woke.load(Ordering::Acquire), "StopAndRespawnOnWake never fired");
            assert!(
                state.respawn_was_busy.load(Ordering::Acquire),
                "in-thread spawn_reader on exiting reader must return SerialError::Busy"
            );

            // Caller thread can now spawn a fresh reader (waiting cleanly for old reader exit)
            // and receive new numbered frames in strict order.
            let (mut new_rx, mut new_sub) = conn
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .spawn_reader(Duration::from_millis(20), 256)
                .expect("caller spawn_reader after exiting reader");
            let fresh = b"RESPAWN_OK_0123456789";
            pty.master.write_all(fresh).expect("write fresh");
            pty.master.flush().expect("flush fresh");

            let mut got = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            while got.len() < fresh.len() && Instant::now() < deadline {
                match new_rx.try_recv() {
                    Ok(chunk) => got.extend_from_slice(&chunk),
                    Err(tokio::sync::mpsc::error::TryRecvError::Empty) => {
                        std::thread::sleep(Duration::from_millis(5));
                    },
                    Err(tokio::sync::mpsc::error::TryRecvError::Disconnected) => {
                        panic!("new_rx disconnected early");
                    },
                }
            }
            assert_eq!(got, fresh);
            new_sub.stop();
            conn.lock().unwrap_or_else(|e| e.into_inner()).close();
        }

        // Sub-case F: Stopping a small-chunk subscriber (`chunk_size = 1`) synchronously inside its
        // Waker on the first chunk must immediately halt delivery of remaining pieces of the same
        // multi-byte OS read while the large-chunk subscriber (`chunk_size = 4096`) receives all bytes.
        {
            let mut pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

            let (mut small_rx, small_sub) = conn
                .spawn_reader(Duration::from_millis(20), 1)
                .expect("spawn small_sub");
            let (mut large_rx, mut large_sub) = conn
                .spawn_reader(Duration::from_millis(20), 4096)
                .expect("spawn large_sub");

            let state = Arc::new(StopOnWake {
                sub: Mutex::new(Some(small_sub)),
                woke: AtomicBool::new(false),
            });
            let waker = Waker::from(Arc::clone(&state));
            let mut cx = Context::from_waker(&waker);
            assert!(matches!(small_rx.poll_recv(&mut cx), Poll::Pending));

            let payload = b"01234567";
            pty.master.write_all(payload).expect("write 01234567");
            pty.master.flush().expect("flush 01234567");

            let deadline = Instant::now() + Duration::from_secs(2);
            while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(state.woke.load(Ordering::Acquire), "small_rx waker never fired");

            // Large subscriber must receive the entire 8-byte payload intact.
            let mut large_got = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            while large_got.len() < payload.len() && Instant::now() < deadline {
                match large_rx.try_recv() {
                    Ok(chunk) => large_got.extend_from_slice(&chunk),
                    Err(tokio::sync::mpsc::error::TryRecvError::Empty) => {
                        std::thread::sleep(Duration::from_millis(5));
                    },
                    Err(tokio::sync::mpsc::error::TryRecvError::Disconnected) => {
                        panic!("large_rx disconnected early");
                    },
                }
            }
            assert_eq!(large_got, payload);

            // Small subscriber stopped on chunk 0 must only have received that single 1-byte chunk.
            let mut small_chunks = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            loop {
                match small_rx.try_recv() {
                    Ok(chunk) => small_chunks.push(chunk),
                    Err(tokio::sync::mpsc::error::TryRecvError::Disconnected) => break,
                    Err(tokio::sync::mpsc::error::TryRecvError::Empty) => {
                        assert!(
                            Instant::now() < deadline,
                            "small_rx should have closed after stop(), got {small_chunks:?}"
                        );
                        std::thread::sleep(Duration::from_millis(5));
                    },
                }
            }
            assert_eq!(
                small_chunks,
                vec![vec![b'0']],
                "stopped small subscriber must not receive trailing pieces of the same read"
            );

            large_sub.stop();
            conn.close();
        }

        // Sub-case G: Stopping ALL subscribers synchronously on the first byte of a multi-byte
        // OS read preserves the undelivered suffix (`BCDEFGH`) for subsequent direct reads,
        // while keeping a full-frame subscriber alive delivers all bytes without duplicating them.
        {
            struct StopAllOnWake {
                subs: Mutex<Vec<nsh_serial::ReaderSubscription>>,
                woke: AtomicBool,
            }
            impl Wake for StopAllOnWake {
                fn wake(self: Arc<Self>) {
                    self.woke.store(true, Ordering::Release);
                    let to_stop = std::mem::take(&mut *self.subs.lock().unwrap_or_else(|e| e.into_inner()));
                    for mut sub in to_stop {
                        sub.stop();
                    }
                }
            }

            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("build runtime for suffix-recovery check");

            rt.block_on(async {
                let mut pty = create_kernel_pty();
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

                let (mut small_rx, small_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 1)
                    .expect("spawn 1-byte sub");
                let (mut large_rx, large_sub) = conn
                    .spawn_reader(Duration::from_millis(20), 4096)
                    .expect("spawn 4096-byte sub");

                let state = Arc::new(StopAllOnWake {
                    subs: Mutex::new(vec![small_sub, large_sub]),
                    woke: AtomicBool::new(false),
                });
                let waker = Waker::from(Arc::clone(&state));
                let mut cx = Context::from_waker(&waker);
                assert!(matches!(small_rx.poll_recv(&mut cx), Poll::Pending));

                let payload = b"ABCDEFGH";
                pty.master.write_all(payload).expect("write ABCDEFGH");
                pty.master.flush().expect("flush ABCDEFGH");

                let deadline = Instant::now() + Duration::from_secs(2);
                while !state.woke.load(Ordering::Acquire) && Instant::now() < deadline {
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(state.woke.load(Ordering::Acquire), "StopAllOnWake never fired");

                let first_byte = small_rx.recv().await.expect("first byte delivered to small_rx");
                assert_eq!(first_byte, b"A");
                assert!(small_rx.recv().await.is_none(), "small_rx must close after stop");
                assert!(large_rx.recv().await.is_none(), "stopped large_rx must receive nothing");

                // Next direct read must recover the exact undelivered suffix `BCDEFGH` once.
                let mut suffix = Vec::new();
                let deadline = Instant::now() + Duration::from_secs(2);
                while suffix.len() < payload.len() - 1 && Instant::now() < deadline {
                    let chunk = conn
                        .read_chunk_async(64)
                        .await
                        .expect("recover undelivered suffix");
                    suffix.extend_from_slice(&chunk);
                }
                assert_eq!(suffix, b"BCDEFGH");

                let trailing = conn.read_chunk_async(64).await.expect("trailing empty check");
                assert!(trailing.is_empty(), "suffix was duplicated: {trailing:?}");

                // Control: when large subscriber remains active while small subscriber stops on
                // byte 0, large subscriber receives the full frame and direct read receives nothing.
                let (mut small_rx2, small_sub2) = conn
                    .spawn_reader(Duration::from_millis(20), 1)
                    .expect("spawn control small sub");
                let (mut large_rx2, mut large_sub2) = conn
                    .spawn_reader(Duration::from_millis(20), 4096)
                    .expect("spawn control large sub");

                let state2 = Arc::new(StopOnWake {
                    sub: Mutex::new(Some(small_sub2)),
                    woke: AtomicBool::new(false),
                });
                let waker2 = Waker::from(Arc::clone(&state2));
                let mut cx2 = Context::from_waker(&waker2);
                assert!(matches!(small_rx2.poll_recv(&mut cx2), Poll::Pending));

                let control = b"IJKLMNOP";
                pty.master.write_all(control).expect("write IJKLMNOP");
                pty.master.flush().expect("flush IJKLMNOP");

                let mut large_got = Vec::new();
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                while large_got.len() < control.len() {
                    let rem = deadline.saturating_duration_since(tokio::time::Instant::now());
                    let chunk = tokio::time::timeout(rem, large_rx2.recv())
                        .await
                        .expect("control large_rx2 timed out")
                        .expect("control large_rx2 open");
                    large_got.extend_from_slice(&chunk);
                }
                assert_eq!(large_got, control);
                large_sub2.stop();

                let no_dup = conn.read_chunk_async(64).await.expect("control trailing read");
                assert!(
                    no_dup.is_empty(),
                    "full frame already delivered to large subscriber must not be duplicated: {no_dup:?}"
                );
                conn.close();
            });
        }
    }

    #[cfg(not(target_os = "macos"))]
    #[test]
    fn non_utf8_symlink_target_is_rejected_with_einval_while_utf8_pty_opens() {
        use std::ffi::OsStr;
        use std::os::unix::ffi::OsStrExt;

        let dir = tempfile::tempdir().expect("create tempdir");
        let target_path = dir.path().join(OsStr::from_bytes(b"tty_\xff_nonutf8"));
        std::fs::write(&target_path, b"").expect("create non-utf8 file");

        let link_path = dir.path().join("utf8_serial_link");
        std::os::unix::fs::symlink(&target_path, &link_path).expect("create utf8 symlink to non-utf8 target");
        let link_str = link_path.to_str().expect("symlink path is valid utf8").to_owned();

        let dir_str = dir.path().to_str().expect("tempdir path is utf8").to_owned();
        let restricted_sys = System::new(
            Arc::new(Access {
                declared: Capabilities::from_json(&serde_json::json!({
                    "fs": { "write": [dir_str] }
                }))
                .expect("valid dir capability"),
                granted: None,
            }),
            None,
            TrustedPaths::default(),
            Quotas::default(),
        );

        let err =
            SerialConnection::open(&link_str, pty_test_config(Duration::from_millis(100)), &restricted_sys)
                .err()
                .expect("non-UTF-8 canonical target must be rejected");
        assert!(
            matches!(err, SerialError::InvalidInput(_)),
            "expected SerialError::InvalidInput, got {err:?}"
        );

        let js_err = SerialPort::open(
            link_str,
            SerialOpenOptions::new(115_200, Some(8), None, Some(1), None, Some(100)),
            restricted_sys,
        )
        .err()
        .expect("SerialPort::open must reject non-UTF-8 canonical target");
        assert_eq!(js_err.code(), Some("EINVAL"));

        // Control: authorized UTF-8 PTY still opens cleanly.
        let pty = create_kernel_pty();
        let pty_sys = System::new(
            Arc::new(Access {
                declared: Capabilities::from_json(&serde_json::json!({
                    "fs": { "write": [pty.slave_path.clone()] }
                }))
                .expect("valid PTY capability"),
                granted: None,
            }),
            None,
            TrustedPaths::default(),
            Quotas::default(),
        );
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &pty_sys);
        assert!(conn.is_open());
        conn.close();
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn cancelled_and_timed_out_queued_writes_release_large_payload_memory_immediately() {
        const SUBPROCESS_ENV: &str = "NSH_SERIAL_QUEUED_WRITE_MEM_SUBPROCESS";
        if std::env::var_os(SUBPROCESS_ENV).is_none() {
            let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
            let exe = std::env::current_exe().expect("locate test binary");
            let output = std::process::Command::new(exe)
                .arg("--exact")
                .arg("unix_pty_tests::cancelled_and_timed_out_queued_writes_release_large_payload_memory_immediately")
                .arg("--nocapture")
                .env(SUBPROCESS_ENV, "1")
                .output()
                .expect("spawn isolated queued-write-memory subprocess");
            assert!(
                output.status.success(),
                "isolated queued-write-memory subprocess failed:\nstdout:\n{}\nstderr:\n{}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr),
            );
            return;
        }

        let rt = tokio::runtime::Builder::new_current_thread()
            .max_blocking_threads(1)
            .enable_time()
            .build()
            .expect("build single-worker runtime");

        rt.block_on(async {
            let mut pty = create_kernel_pty();
            set_fd_nonblocking(pty.master.as_raw_fd());
            let sys = build_unrestricted_system();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(15), &sys);

            let (entered_tx, entered_rx) = std::sync::mpsc::channel();
            let (release_tx, release_rx) = std::sync::mpsc::channel();
            let blocker = tokio::task::spawn_blocking(move || {
                let _ = entered_tx.send(());
                let _ = release_rx.recv_timeout(Duration::from_secs(10));
            });
            entered_rx
                .recv_timeout(Duration::from_secs(2))
                .expect("sole blocking worker occupied");

            let baseline_kib = current_rss_kib();

            // Submit 48 large (2 MiB) writes = 96 MiB total while the sole blocking worker stays
            // hogged: half expire via timeout, half are cancelled via Future drop.
            for idx in 0..48usize {
                let payload = vec![0x5Au8; 2 * 1024 * 1024];
                if idx % 2 == 0 {
                    let err = conn
                        .write_all_async(payload)
                        .await
                        .expect_err("queued write must time out");
                    assert!(
                        matches!(err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::TimedOut),
                        "expected TimedOut, got {err:?}"
                    );
                } else {
                    let mut fut = pin!(conn.write_all_async(payload));
                    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                    assert!(matches!(fut.as_mut().poll(&mut cx), std::task::Poll::Pending));
                }
            }

            let after_kib = current_rss_kib();
            let growth_kib = after_kib.saturating_sub(baseline_kib);
            assert!(
                growth_kib < 24 * 1024,
                "48 cancelled/timed-out 2 MiB queued writes retained {growth_kib} KiB RSS (baseline={baseline_kib} KiB, after={after_kib} KiB)"
            );

            // Release the blocking worker and verify zero cancelled bytes leaked & normal write works.
            release_tx.send(()).expect("release blocking worker");
            blocker.await.expect("join blocker");
            tokio::time::sleep(Duration::from_millis(40)).await;

            let mut buf = [0u8; 64];
            match pty.master.read(&mut buf) {
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
                Ok(0) => {},
                Ok(n) => panic!("cancelled queued writes leaked {n} bytes"),
                Err(err) => panic!("unexpected master read error: {err}"),
            }

            let ok_payload = b"WRITE_RECOVERY_OK".to_vec();
            let written = conn
                .write_all_async(ok_payload.clone())
                .await
                .expect("normal write recovers after blocking pool release");
            assert_eq!(written as usize, ok_payload.len());

            let mut got = Vec::new();
            let deadline = Instant::now() + Duration::from_secs(2);
            while got.len() < ok_payload.len() && Instant::now() < deadline {
                match pty.master.read(&mut buf) {
                    Ok(n) if n > 0 => got.extend_from_slice(&buf[..n]),
                    Ok(_) => break,
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(5));
                    },
                    Err(err) => panic!("unexpected master read error: {err}"),
                }
            }
            assert_eq!(got, ok_payload);
            conn.close();
        });
    }

    #[test]
    fn cancelled_or_timed_out_queued_write_releases_write_lock_for_other_runtime() {
        let rt_a = tokio::runtime::Builder::new_current_thread()
            .max_blocking_threads(1)
            .enable_time()
            .build()
            .expect("build runtime A");
        let rt_b = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .build()
            .expect("build runtime B");

        let mut pty = create_kernel_pty();
        set_fd_nonblocking(pty.master.as_raw_fd());
        let sys = build_unrestricted_system();
        let conn = Arc::new(open_pty_connection(&pty.slave_path, Duration::from_millis(50), &sys));

        let (entered_tx, entered_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let blocker = rt_a.spawn_blocking(move || {
            let _ = entered_tx.send(());
            let _ = release_rx.recv_timeout(Duration::from_secs(5));
        });
        entered_rx
            .recv_timeout(Duration::from_secs(2))
            .expect("runtime A blocking worker occupied");

        // 1. Timed-out queued write on saturated runtime A must release `write_lock` immediately.
        let conn_a = Arc::clone(&conn);
        rt_a.block_on(async move {
            let err = conn_a
                .write_all_async(b"EXPIRED_A".to_vec())
                .await
                .expect_err("queued write on runtime A must time out");
            assert!(
                matches!(err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::TimedOut),
                "expected TimedOut, got {err:?}"
            );

            // 2. Dropped (cancelled) queued write on saturated runtime A must also release `write_lock`.
            {
                let mut dropped_fut = pin!(conn_a.write_all_async(b"DROPPED_A".to_vec()));
                let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
                assert!(matches!(dropped_fut.as_mut().poll(&mut cx), std::task::Poll::Pending));
            }
        });

        // Without releasing runtime A's hogged worker, runtime B must write cleanly right away.
        let marker = b"VALID_FROM_RT_B".to_vec();
        let conn_b = Arc::clone(&conn);
        let marker_clone = marker.clone();
        let written = rt_b
            .block_on(async move { conn_b.write_all_async(marker_clone).await })
            .expect("runtime B write must succeed while runtime A worker stays hogged");
        assert_eq!(written as usize, marker.len());

        let mut master_got = Vec::new();
        let mut buf = [0u8; 64];
        let deadline = Instant::now() + Duration::from_secs(2);
        while master_got.len() < marker.len() && Instant::now() < deadline {
            match pty.master.read(&mut buf) {
                Ok(n) if n > 0 => master_got.extend_from_slice(&buf[..n]),
                Ok(_) => break,
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(5));
                },
                Err(err) => panic!("unexpected master read error: {err}"),
            }
        }
        assert_eq!(master_got, marker);

        // Release runtime A's hogged blocking worker and confirm zero late bytes leak to master.
        release_tx.send(()).expect("release runtime A worker");
        rt_a.block_on(async move {
            blocker.await.expect("join runtime A blocker");
            tokio::time::sleep(Duration::from_millis(40)).await;
        });

        match pty.master.read(&mut buf) {
            Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
            Ok(0) => {},
            Ok(n) => panic!("cancelled/expired writes leaked {n} late bytes: {:?}", &buf[..n]),
            Err(err) => panic!("unexpected master read error: {err}"),
        }
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn linux_enumerate_ports_handles_missing_sysfs_without_panic() {
        const SUBPROCESS_ENV: &str = "NSH_SERIAL_MISSING_SYSFS_SUBPROCESS";
        if std::env::var_os(SUBPROCESS_ENV).is_some() {
            let sys = build_unrestricted_system();
            let res = nsh_serial::enumerate_ports(&sys);
            #[cfg(not(feature = "libudev"))]
            {
                let err = res.expect_err("missing /sys/class/tty must return a controlled error");
                assert!(
                    matches!(err, SerialError::Io(ref io_err) if io_err.kind() == std::io::ErrorKind::NotFound),
                    "expected Io(NotFound), got {err:?}"
                );
            }
            #[cfg(feature = "libudev")]
            {
                let _ = res;
            }
            return;
        }

        // Control: on normal mounted sysfs, enumeration succeeds cleanly.
        let sys = build_unrestricted_system();
        assert!(
            nsh_serial::enumerate_ports(&sys).is_ok(),
            "enumerate_ports on normal sysfs should succeed"
        );

        // Isolated Linux mount namespace with an empty tmpfs mounted over `/sys` (so `/sys/class/tty`
        // genuinely does not exist in the kernel namespace).
        let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
        let exe = std::env::current_exe().expect("locate test binary");
        let output = std::process::Command::new("unshare")
            .args([
                "-Ur",
                "-m",
                "sh",
                "-c",
                r#"mount -t tmpfs tmpfs /sys && exec "$1" --exact unix_pty_tests::linux_enumerate_ports_handles_missing_sysfs_without_panic --nocapture"#,
                "sh",
            ])
            .arg(&exe)
            .env(SUBPROCESS_ENV, "1")
            .output();

        match output {
            Ok(out) if out.status.success() => {},
            Ok(out) => {
                let stderr = String::from_utf8_lossy(&out.stderr);
                if stderr.contains("Operation not permitted") || stderr.contains("unshare failed") {
                    // Environment forbids unprivileged user/mount namespaces.
                    return;
                }
                panic!(
                    "missing-sysfs namespace subprocess failed ({}):\nstdout:\n{}\nstderr:\n{}",
                    out.status,
                    String::from_utf8_lossy(&out.stdout),
                    stderr,
                );
            },
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {},
            Err(err) => panic!("failed to spawn unshare subprocess: {err}"),
        }
    }

    #[test]
    fn unix_cloned_port_respects_fractional_timeout_and_bounded_flush() {
        let pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(100), &sys);

        let mut cloned = conn.clone_port().expect("clone_port");
        let fractional = Duration::from_micros(25_500);
        cloned.set_timeout(fractional).expect("set fractional timeout");
        assert_eq!(cloned.timeout(), fractional);

        // Empty read must wait until the full fractional deadline instead of returning early.
        let mut buf = [0u8; 16];
        let start = Instant::now();
        let err = cloned
            .read(&mut buf)
            .expect_err("empty read on cloned port must time out");
        let elapsed = start.elapsed();
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
        assert!(
            elapsed >= Duration::from_millis(20),
            "fractional timeout returned prematurely in {elapsed:?}"
        );

        // Writing through cloned port and flushing both cloned port and main connection succeeds.
        // Drain the PTY master concurrently so macOS `tcdrain`/`TIOCOUTQ` observes buffer drain.
        let payload = b"CLONED_FLUSH_OK";
        let mut master_reader = pty.master.try_clone().expect("clone pty master");
        let expected_len = payload.len();
        let reader_thread = std::thread::spawn(move || {
            let mut master_buf = vec![0u8; expected_len];
            master_reader
                .read_exact(&mut master_buf)
                .expect("master reads cloned payload");
            master_buf
        });
        cloned.write_all(payload).expect("write through cloned port");
        cloned.flush().expect("bounded flush on cloned port");
        conn.flush().expect("bounded flush on main connection");

        let master_buf = reader_thread.join().expect("join master reader");
        assert_eq!(master_buf, payload);

        drop(cloned);
        conn.close();
    }

    #[test]
    fn unix_cloned_port_flush_and_queries_survive_primary_close_and_drop_and_reopen_after_clones_drop() {
        for explicit_close in [true, false] {
            let pty = create_kernel_pty();
            let sys = build_unrestricted_system();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

            let mut cloned = conn.clone_port().expect("clone_port");
            let mut cloned_again = cloned.try_clone().expect("cloned.try_clone");

            let expected_data_bits = cloned.data_bits().expect("data_bits before close");
            let expected_parity = cloned.parity().expect("parity before close");
            let expected_stop_bits = cloned.stop_bits().expect("stop_bits before close");
            let expected_flow = cloned.flow_control().expect("flow_control before close");

            if explicit_close {
                conn.close();
                assert!(!conn.is_open());
            } else {
                drop(conn);
            }

            // Cloned handles remain fully functional for I/O, bounded flush, and config queries
            // after either explicit close() or drop(conn).
            let payload = if explicit_close {
                b"AFTER_EXPLICIT_CLOSE"
            } else {
                b"AFTER_PRIMARY_DROP!!"
            };
            let mut master_reader = pty.master.try_clone().expect("clone pty master");
            let expected_len = payload.len();
            let reader_thread = std::thread::spawn(move || {
                let mut master_buf = vec![0u8; expected_len];
                master_reader
                    .read_exact(&mut master_buf)
                    .expect("master reads payload from surviving clone");
                master_buf
            });
            cloned
                .write_all(payload)
                .expect("write through cloned after primary end");
            cloned.flush().expect("flush through cloned after primary end");
            cloned_again
                .flush()
                .expect("flush through second clone after primary end");

            let master_buf = reader_thread.join().expect("join master reader");
            assert_eq!(master_buf, payload);

            assert_eq!(cloned.data_bits().expect("data_bits after primary end"), expected_data_bits);
            assert_eq!(cloned.parity().expect("parity after primary end"), expected_parity);
            assert_eq!(cloned.stop_bits().expect("stop_bits after primary end"), expected_stop_bits);
            assert_eq!(cloned.flow_control().expect("flow_control after primary end"), expected_flow);
            let _ = cloned.bytes_to_read().expect("bytes_to_read after primary end");
            let _ = cloned.bytes_to_write().expect("bytes_to_write after primary end");

            // Dropping all clones releases the shared TTYPort control handle, allowing immediate reopen.
            drop(cloned_again);
            drop(cloned);

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);
            assert!(reopened.is_open());
            reopened.close();
        }
    }

    #[cfg(target_os = "linux")]
    fn current_rss_kib() -> usize {
        let status = std::fs::read_to_string("/proc/self/status").expect("read /proc/self/status");
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                let kib = rest
                    .split_whitespace()
                    .next()
                    .expect("VmRSS numeric field")
                    .parse::<usize>()
                    .expect("parse VmRSS KiB");
                return kib;
            }
        }
        panic!("VmRSS not found in /proc/self/status");
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn queued_max_size_direct_reads_do_not_preallocate_buffers() {
        const SUBPROCESS_ENV: &str = "NSH_SERIAL_QUEUED_READ_MEM_SUBPROCESS";
        if std::env::var_os(SUBPROCESS_ENV).is_none() {
            let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
            let exe = std::env::current_exe().expect("locate test binary");
            let output = std::process::Command::new(exe)
                .arg("--exact")
                .arg("unix_pty_tests::queued_max_size_direct_reads_do_not_preallocate_buffers")
                .arg("--nocapture")
                .env(SUBPROCESS_ENV, "1")
                .output()
                .expect("spawn isolated queued-read-memory subprocess");
            assert!(
                output.status.success(),
                "isolated queued-read-memory subprocess failed:\nstdout:\n{}\nstderr:\n{}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr),
            );
            return;
        }

        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_secs(5), &sys);

        let waker = std::task::Waker::noop();
        let mut cx = std::task::Context::from_waker(waker);

        // First read holds `read_lock` and allocates at most one 1 MiB buffer inside the worker.
        let mut active = Box::pin(conn.read_chunk_async(MAX_READ_CHUNK_SIZE as u32));
        assert!(matches!(active.as_mut().poll(&mut cx), std::task::Poll::Pending));
        tokio::time::sleep(Duration::from_millis(30)).await;

        let baseline_kib = current_rss_kib();

        // Queue 128 concurrent max-size (1 MiB) reads behind `active`.
        // Pre-allocating before `read_lock` would reserve & zero-fill 128 MiB of RSS.
        const QUEUED_READERS: usize = 128;
        let mut queued = Vec::with_capacity(QUEUED_READERS);
        for _ in 0..QUEUED_READERS {
            let mut fut = Box::pin(conn.read_chunk_async(MAX_READ_CHUNK_SIZE as u32));
            assert!(
                matches!(fut.as_mut().poll(&mut cx), std::task::Poll::Pending),
                "queued max-size read should wait on read_lock without failing early"
            );
            queued.push(fut);
        }

        let after_queue_kib = current_rss_kib();
        let growth_kib = after_queue_kib.saturating_sub(baseline_kib);
        assert!(
            growth_kib < 16 * 1024,
            "128 queued 1 MiB reads grew RSS by {growth_kib} KiB (baseline={baseline_kib} KiB, after={after_queue_kib} KiB)"
        );

        // Cancel all queued waiters and the active read, then verify normal reading still works.
        drop(queued);
        drop(active);
        tokio::time::sleep(Duration::from_millis(30)).await;

        let payload = b"AFTER_CANCEL_OK";
        pty.master.write_all(payload).expect("write payload");
        pty.master.flush().expect("flush payload");

        let mut got = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while got.len() < payload.len() && Instant::now() < deadline {
            let chunk = conn.read_chunk_async(64).await.expect("read after cancel");
            got.extend_from_slice(&chunk);
        }
        assert_eq!(got, payload);
        conn.close();
    }

    #[tokio::test]
    async fn direct_read_short_timeouts_preserve_continuous_stream_without_loss_or_duplication() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(2), &sys);

        let total_frames = 200u32;
        let mut expected = Vec::with_capacity(total_frames as usize * 4);
        for seq in 0..total_frames {
            expected.extend_from_slice(&seq.to_le_bytes());
        }

        let writer = std::thread::spawn(move || {
            for seq in 0..total_frames {
                pty.master
                    .write_all(&seq.to_le_bytes())
                    .expect("write numbered frame");
                if seq % 4 == 0 {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            pty.master.flush().expect("flush numbered frames");
            pty
        });

        let mut received = Vec::with_capacity(expected.len());
        let deadline = Instant::now() + Duration::from_secs(5);
        while received.len() < expected.len() && Instant::now() < deadline {
            let chunk = conn.read_chunk_async(16).await.expect("direct read");
            received.extend_from_slice(&chunk);
        }

        let _pty = writer.join().expect("join writer");
        assert_eq!(received.len(), expected.len(), "byte count mismatch across short timeouts");
        assert_eq!(received, expected, "stream lost or duplicated bytes across short timeouts");
        conn.close();
    }

    #[tokio::test]
    async fn timeout_range_rejects_duration_max_and_allows_zero_and_u32_max_ms() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();

        let err = SerialConnection::open(&pty.slave_path, pty_test_config(Duration::MAX), &sys)
            .err()
            .expect("Duration::MAX must be rejected");
        assert!(matches!(err, SerialError::Range(_)));

        // Zero timeout opens cleanly and performs immediate non-blocking I/O.
        let mut zero_conn = open_pty_connection(&pty.slave_path, Duration::ZERO, &sys);
        let empty = zero_conn
            .read_chunk_async(64)
            .await
            .expect("zero timeout empty read");
        assert!(empty.is_empty());
        pty.master.write_all(b"Z").expect("write Z");
        pty.master.flush().expect("flush Z");
        tokio::time::sleep(Duration::from_millis(10)).await;
        let got = zero_conn
            .read_chunk_async(64)
            .await
            .expect("zero timeout data read");
        assert_eq!(got, b"Z");
        zero_conn.close();

        // u32::MAX milliseconds timeout opens cleanly and supports flush/read/write without panic.
        let mut max_conn =
            open_pty_connection(&pty.slave_path, Duration::from_millis(u64::from(u32::MAX)), &sys);
        max_conn.flush().expect("flush succeeds with u32::MAX ms timeout");
        pty.master.write_all(b"M").expect("write M");
        pty.master.flush().expect("flush M");
        let got = max_conn.read_chunk_async(64).await.expect("read M");
        assert_eq!(got, b"M");
        max_conn.close();
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn linux_tiocgexcl_remains_set_across_write_read_and_reader_stop_until_close() {
        let mut pty = create_kernel_pty();
        let sys = build_unrestricted_system();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200), &sys);

        let check_excl = |fd: libc::c_int| -> libc::c_int {
            let mut excl: libc::c_int = -1;
            // SAFETY: valid PTY slave fd and pointer to stack c_int for TIOCGEXCL.
            let rc = unsafe { libc::ioctl(fd, libc::TIOCGEXCL, &mut excl) };
            assert_eq!(rc, 0, "TIOCGEXCL failed: {}", std::io::Error::last_os_error());
            excl
        };

        let slave_fd = pty._slave_keepalive.as_raw_fd();
        assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must be set after open");

        // After write
        conn.write_all_async(b"EX".to_vec()).await.expect("write EX");
        let mut drain = [0u8; 2];
        pty.master.read_exact(&mut drain).expect("read EX from master");
        assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must survive write");

        // After direct read
        pty.master.write_all(b"RD").expect("write RD");
        pty.master.flush().expect("flush RD");
        let mut got = Vec::new();
        for _ in 0..10 {
            got.extend_from_slice(&conn.read_chunk_async(16).await.expect("read RD"));
            if got.len() >= 2 {
                break;
            }
        }
        assert_eq!(got, b"RD");
        assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must survive direct read");

        // After background reader spawn + stop
        let (mut rx, mut sub) = conn
            .spawn_reader(Duration::from_millis(20), 256)
            .expect("spawn reader");
        pty.master.write_all(b"BG").expect("write BG");
        pty.master.flush().expect("flush BG");
        assert_eq!(read_exact_channel(&mut rx, 2).await, b"BG");
        sub.stop();
        assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must survive reader stop");

        // After public clone_port(), I/O through clone, cloning the clone, and dropping clones.
        {
            let mut cloned = conn.clone_port().expect("clone_port");
            cloned.write_all(b"CL").expect("write via clone");
            let mut drain_clone = [0u8; 2];
            pty.master
                .read_exact(&mut drain_clone)
                .expect("read CL from master");
            assert_eq!(&drain_clone, b"CL");

            pty.master.write_all(b"RC").expect("write RC");
            pty.master.flush().expect("flush RC");
            let mut clone_read = [0u8; 2];
            cloned.read_exact(&mut clone_read).expect("read via clone");
            assert_eq!(&clone_read, b"RC");

            let cloned_again = cloned.try_clone().expect("try_clone on cloned port");
            drop(cloned_again);
            assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must survive dropping nested clone");
            drop(cloned);
        }
        assert_eq!(check_excl(slave_fd), 1, "TIOCEXCL must survive dropping clone_port()");

        // After explicit close, exclusivity is released.
        conn.close();
        assert_eq!(check_excl(slave_fd), 0, "TIOCEXCL must clear on close");
    }

    #[cfg(all(target_os = "linux", feature = "nsh"))]
    mod linux_js_engine_tests {
        use std::io::Write;
        use std::time::{Duration, Instant};

        use nsh_core::access::Access;
        use nsh_core::element::Posts;
        use nsh_core::geometry::{Size, px};
        use nsh_core::{ApproxTextEngine, Core};
        use nsh_js::{Host, HostOptions};

        use super::{IN_PROCESS_PTY_LOCK, create_kernel_pty};

        struct JsTestHarness {
            core: Core<ApproxTextEngine>,
            host: Host,
        }

        impl JsTestHarness {
            fn new() -> Self {
                let posts = Posts::new();
                let mut core = Core::new(ApproxTextEngine, Size::new(px(400.0), px(300.0)));
                core.set_posts(posts.clone());
                core.set_task_runtime(tokio::runtime::Handle::current());

                let host = Host::with_options(HostOptions {
                    ui_sets: vec![nsh_serial::registry()],
                    posts,
                    ..HostOptions::default()
                })
                .expect("create nsh-js Host");
                host.set_system_access(Access::all(), None);

                Self { core, host }
            }

            fn pump_tasks_only(&mut self) {
                let taken = self.host.take_ops();
                for op in taken.ops {
                    let _ = self.core.apply(op);
                }
                self.core.run_component_tasks();
                let _ = self.core.commit();
            }

            fn pump_posted_and_events(&mut self) {
                self.host.run_posted();
                let mut events = Vec::new();
                self.core.take_events(&mut events);
                for event in events {
                    self.host.deliver(event);
                }
                self.host.run_jobs();
            }

            fn pump_once(&mut self) {
                self.pump_tasks_only();
                self.pump_posted_and_events();
            }

            fn pump_for(&mut self, duration: Duration) {
                let deadline = Instant::now() + duration;
                while Instant::now() < deadline {
                    self.pump_once();
                    std::thread::sleep(Duration::from_millis(5));
                }
            }

            fn check_js(&self, expr: &str) -> bool {
                self.host
                    .eval_script("assert", expr)
                    .unwrap_or_else(|err| panic!("JS assertion script failed for `{expr}`: {err}"))
            }
        }

        fn open_fd_count() -> usize {
            std::fs::read_dir("/proc/self/fd")
                .expect("read /proc/self/fd")
                .count()
        }

        #[tokio::test]
        async fn js_on_data_multi_subscriber_fanout_and_bounded_stop() {
            let mut pty = create_kernel_pty();
            let mut harness = JsTestHarness::new();

            let script = format!(
                r#"
                import {{ Serial }} from "nsh-serial";
                const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                globalThis.port = port;
                globalThis.a = [];
                globalThis.b = [];
                globalThis.stopA = port.onData((chunk) => {{ for (const byte of chunk) globalThis.a.push(byte); }});
                globalThis.stopB = port.onData((chunk) => {{ for (const byte of chunk) globalThis.b.push(byte); }});
                "#,
                path = pty.slave_path
            );
            harness.host.eval_source(&script).expect("eval setup script");
            harness.pump_once();
            harness.pump_once();

            let frame1: Vec<u8> = (0u8..24).collect();
            pty.master.write_all(&frame1).expect("write frame1");
            pty.master.flush().expect("flush frame1");

            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.a.length === 24 && globalThis.b.length === 24") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(
                harness.check_js(
                    "globalThis.a.length === 24 && globalThis.b.length === 24 && \
                     globalThis.a.every((v, i) => v === i) && globalThis.b.every((v, i) => v === i)"
                ),
                "both JS listeners must receive all 24 ordered bytes"
            );

            let stop_start = Instant::now();
            harness
                .host
                .eval_script("stop_a", "globalThis.stopA(); true")
                .expect("call stopA()");
            assert!(stop_start.elapsed() < Duration::from_millis(500));

            let frame2 = [0x90u8, 0x91, 0x92, 0x93];
            pty.master.write_all(&frame2).expect("write frame2");
            pty.master.flush().expect("flush frame2");

            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.b.length === 28") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(harness.check_js("globalThis.a.length === 24"));
            assert!(harness.check_js(
                "globalThis.b.length === 28 && globalThis.b[24] === 0x90 && globalThis.b[27] === 0x93"
            ));

            let stop_b_start = Instant::now();
            harness
                .host
                .eval_script("cleanup", "globalThis.stopB(); globalThis.port.close(); true")
                .expect("cleanup JS port");
            assert!(stop_b_start.elapsed() < Duration::from_millis(500));
            harness.pump_once();
        }

        #[tokio::test]
        async fn js_async_listener_promise_does_not_deadlock_other_listeners_and_stop_works() {
            let mut pty = create_kernel_pty();
            let mut harness = JsTestHarness::new();

            // Part A: Listener 1 awaits a Promise resolved by Listener 2 on the same frame.
            let script = format!(
                r#"
                import {{ Serial }} from "nsh-serial";
                const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                globalThis.port = port;
                let resolveFirst;
                const pending = new Promise((r) => {{ resolveFirst = r; }});
                globalThis.firstDone = false;
                globalThis.secondCount = 0;
                globalThis.stop1 = port.onData(async () => {{
                    await pending;
                    globalThis.firstDone = true;
                }});
                globalThis.stop2 = port.onData(() => {{
                    globalThis.secondCount += 1;
                    resolveFirst();
                }});
                "#,
                path = pty.slave_path
            );
            harness
                .host
                .eval_source(&script)
                .expect("eval async-listener script");
            harness.pump_once();
            harness.pump_once();

            pty.master.write_all(b"GO").expect("write GO");
            pty.master.flush().expect("flush GO");

            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.firstDone === true && globalThis.secondCount >= 1") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(
                harness.check_js("globalThis.firstDone === true && globalThis.secondCount >= 1"),
                "async listener awaiting second listener must not deadlock"
            );

            harness
                .host
                .eval_script("stop_part_a", "globalThis.stop1(); globalThis.stop2(); true")
                .expect("stop part A listeners");
            harness.pump_once();

            // Part B: Listener 1 returns a never-settling Promise; stopping it leaves Listener 2 active.
            harness
                .host
                .eval_script(
                    "setup_part_b",
                    r#"
                    globalThis.stuckCalls = 0;
                    globalThis.liveBytes = [];
                    globalThis.stopStuck = globalThis.port.onData(() => {
                        globalThis.stuckCalls += 1;
                        return new Promise(() => {});
                    });
                    globalThis.stopLive = globalThis.port.onData((chunk) => {
                        for (const b of chunk) globalThis.liveBytes.push(b);
                    });
                    true
                    "#,
                )
                .expect("setup part B");
            harness.pump_once();
            harness.pump_once();

            pty.master.write_all(b"A").expect("write A");
            pty.master.flush().expect("flush A");
            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.stuckCalls === 1 && globalThis.liveBytes.length === 1") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(harness.check_js("globalThis.stuckCalls === 1 && globalThis.liveBytes.length === 1"));

            harness
                .host
                .eval_script("stop_stuck", "globalThis.stopStuck(); true")
                .expect("stop stuck listener");
            harness.pump_once();

            pty.master.write_all(b"BC").expect("write BC");
            pty.master.flush().expect("flush BC");
            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.liveBytes.length === 3") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(harness.check_js("globalThis.stuckCalls === 1 && globalThis.liveBytes.length === 3"));

            harness
                .host
                .eval_script("cleanup", "globalThis.stopLive(); globalThis.port.close(); true")
                .expect("cleanup");
            harness.pump_once();
        }

        #[tokio::test]
        async fn js_natural_eof_drains_queued_final_frames_before_closing() {
            let mut pty = create_kernel_pty();
            let mut harness = JsTestHarness::new();

            let script = format!(
                r#"
                import {{ Serial }} from "nsh-serial";
                const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                globalThis.port = port;
                globalThis.bytes = [];
                globalThis.stop = port.onData((chunk) => {{
                    for (const b of chunk) globalThis.bytes.push(b);
                }});
                "#,
                path = pty.slave_path
            );
            harness.host.eval_source(&script).expect("eval eof drain script");
            harness.pump_once();
            harness.pump_once();

            // Pause JS pumping, send final frame, let background reader enqueue it, then close master.
            let final_frame = b"FINAL_FRAME_BEFORE_EOF";
            pty.master.write_all(final_frame).expect("write final frame");
            pty.master.flush().expect("flush final frame");
            std::thread::sleep(Duration::from_millis(40));

            // Natural device disconnect while JS pumping is still paused.
            drop(pty);
            std::thread::sleep(Duration::from_millis(40));

            // Resume pumping; the already-queued final frame must still be delivered intact.
            harness.pump_for(Duration::from_millis(150));
            let expected_str = std::str::from_utf8(final_frame).expect("utf8");
            assert!(
                harness.check_js(&format!("String.fromCharCode(...globalThis.bytes) === {expected_str:?}")),
                "natural EOF must deliver already-queued final frame"
            );

            harness
                .host
                .eval_script("cleanup", "globalThis.port.close(); true")
                .expect("close port");
            harness.pump_once();
        }

        #[tokio::test]
        async fn js_close_and_stop_suppress_queued_and_posted_on_data_callbacks() {
            // Case 1: Close while multiple chunks are queued before resuming engine pumping.
            {
                let mut pty = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.port = port;
                    globalThis.calls = 0;
                    globalThis.stop = port.onData((_chunk) => {{ globalThis.calls += 1; }});
                    "#,
                    path = pty.slave_path
                );
                harness
                    .host
                    .eval_source(&script)
                    .expect("eval close-suppression script");
                harness.pump_once();
                harness.pump_once();

                for idx in 0u8..5 {
                    pty.master.write_all(&[b'A' + idx]).expect("write chunk");
                    pty.master.flush().expect("flush chunk");
                    std::thread::sleep(Duration::from_millis(15));
                }

                harness
                    .host
                    .eval_script("close_port", "globalThis.port.close(); true")
                    .expect("close port from JS");

                harness.pump_for(Duration::from_millis(100));
                assert!(
                    harness.check_js("globalThis.calls === 0"),
                    "close() must suppress all queued onData callbacks"
                );
            }

            // Case 2: Call stop() inside the first callback while multiple chunks are already queued.
            {
                let mut pty = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.port = port;
                    globalThis.calls = 0;
                    globalThis.stop = port.onData((_chunk) => {{
                        globalThis.calls += 1;
                        globalThis.stop();
                    }});
                    "#,
                    path = pty.slave_path
                );
                harness
                    .host
                    .eval_source(&script)
                    .expect("eval stop-in-callback script");
                harness.pump_once();
                harness.pump_once();

                for idx in 0u8..5 {
                    pty.master.write_all(&[b'0' + idx]).expect("write chunk");
                    pty.master.flush().expect("flush chunk");
                    std::thread::sleep(Duration::from_millis(15));
                }

                harness.pump_for(Duration::from_millis(150));
                assert!(
                    harness.check_js("globalThis.calls === 1"),
                    "stop() in first callback must suppress remaining queued chunks"
                );

                harness
                    .host
                    .eval_script("close_port", "globalThis.port.close(); true")
                    .expect("close port");
                harness.pump_once();
            }

            // Case 3: Split pump — callback already posted into `host.posts` BEFORE `stop()` / `close()`.
            for action in ["globalThis.stop(); true", "globalThis.port.close(); true"] {
                let mut pty = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    const port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.port = port;
                    globalThis.calls = 0;
                    globalThis.stop = port.onData((_chunk) => {{ globalThis.calls += 1; }});
                    "#,
                    path = pty.slave_path
                );
                harness.host.eval_source(&script).expect("eval split-pump script");
                harness.pump_once();
                harness.pump_once();

                pty.master.write_all(b"POSTED").expect("write POSTED");
                pty.master.flush().expect("flush POSTED");
                std::thread::sleep(Duration::from_millis(30));

                // Poll tasks so `call_async` queues the JsCall into `host.posts`, without running `run_posted()`.
                harness.pump_tasks_only();
                assert!(
                    harness.host.has_posted(),
                    "callback must already be queued in host.posts before {action}"
                );

                // Cancel BEFORE `run_posted()` runs.
                harness.host.eval_script("cancel_posted", action).expect("cancel");
                harness.pump_posted_and_events();
                harness.pump_for(Duration::from_millis(50));

                assert!(
                    harness.check_js("globalThis.calls === 0"),
                    "already-posted callback must not fire after `{action}`"
                );
                harness
                    .host
                    .eval_script("cleanup", "globalThis.port.close(); true")
                    .expect("cleanup");
                harness.pump_once();
            }

            // Case 4: Cross-port close in the SAME `run_posted` batch + EBUSY on `port.read()`.
            {
                let mut pty_a = create_kernel_pty();
                let mut pty_b = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    globalThis.portA = Serial.open({path_a:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.portB = Serial.open({path_b:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.callsA = 0;
                    globalThis.callsB = 0;
                    globalThis.busyCode = null;
                    portA.onData((_chunk) => {{
                        globalThis.callsA += 1;
                        globalThis.portB.close();
                    }});
                    portB.onData((_chunk) => {{
                        globalThis.callsB += 1;
                    }});
                    portA.read(64).then(
                        (v) => {{ globalThis.busyCode = "UNEXPECTED_OK:" + JSON.stringify(v); }},
                        (err) => {{ globalThis.busyCode = err?.code ?? String(err); }},
                    );
                    "#,
                    path_a = pty_a.slave_path,
                    path_b = pty_b.slave_path,
                );
                harness.host.eval_source(&script).expect("eval cross-port script");

                let deadline = Instant::now() + Duration::from_secs(2);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if harness.check_js("globalThis.busyCode !== null") {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(
                    harness.check_js(
                        "if (globalThis.busyCode !== 'EBUSY') throw new Error('unexpected busyCode: ' + String(globalThis.busyCode)); true"
                    ),
                    "port.read() during active onData must reject with EBUSY"
                );

                // Write to portA first, then portB, and pump tasks so BOTH are queued in the same `run_posted()` batch.
                pty_a.master.write_all(b"A").expect("write A");
                pty_a.master.flush().expect("flush A");
                std::thread::sleep(Duration::from_millis(20));
                harness.pump_tasks_only();

                pty_b.master.write_all(b"B").expect("write B");
                pty_b.master.flush().expect("flush B");
                std::thread::sleep(Duration::from_millis(20));
                harness.pump_tasks_only();

                // Execute the single combined `run_posted()` batch: portA runs first and closes portB.
                harness.pump_posted_and_events();
                harness.pump_for(Duration::from_millis(80));

                assert!(
                    harness.check_js("globalThis.callsA === 1 && globalThis.callsB === 0"),
                    "closing portB inside portA's callback must suppress portB's already-queued callback"
                );

                harness
                    .host
                    .eval_script("cleanup", "globalThis.portA.close(); globalThis.portB.close(); true")
                    .expect("cleanup");
                harness.pump_once();
            }
        }

        #[tokio::test]
        async fn js_idle_on_data_does_not_keep_async_calls_pending_and_active_read_does() {
            let mut pty = create_kernel_pty();
            let mut harness = JsTestHarness::new();

            let script = format!(
                r#"
                import {{ Serial }} from "nsh-serial";
                globalThis.port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 250 }});
                globalThis.got = [];
                globalThis.stop = globalThis.port.onData((chunk) => {{
                    for (const b of chunk) globalThis.got.push(b);
                }});
                "#,
                path = pty.slave_path
            );
            harness.host.eval_source(&script).expect("eval idle check script");
            harness.pump_once();
            harness.pump_once();

            assert!(
                !harness.core.async_calls_pending(),
                "idle onData listener must not keep core.async_calls_pending() true"
            );

            // Confirm listener still actively receives data while idle flag is false.
            pty.master.write_all(b"IDLE_OK").expect("write IDLE_OK");
            pty.master.flush().expect("flush IDLE_OK");
            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.got.length === 7") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(5));
            }
            assert!(harness.check_js("String.fromCharCode(...globalThis.got) === 'IDLE_OK'"));
            assert!(!harness.core.async_calls_pending());

            // Stop onData and start an unfinished direct read(): MUST count as async_calls_pending.
            harness
                .host
                .eval_script(
                    "start_read",
                    r#"
                    globalThis.stop();
                    globalThis.readDone = false;
                    globalThis.port.read(64).then(() => { globalThis.readDone = true; });
                    true
                    "#,
                )
                .expect("start read");
            harness.pump_once();
            assert!(
                harness.core.async_calls_pending(),
                "unfinished port.read() must count as async_calls_pending"
            );

            // Let the 250ms read time out and verify async_calls_pending returns to false.
            let deadline = Instant::now() + Duration::from_secs(2);
            while Instant::now() < deadline {
                harness.pump_once();
                if harness.check_js("globalThis.readDone === true") {
                    break;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            assert!(harness.check_js("globalThis.readDone === true"));
            assert!(!harness.core.async_calls_pending());

            harness
                .host
                .eval_script("cleanup", "globalThis.port.close(); true")
                .expect("cleanup");
            harness.pump_once();
        }

        #[tokio::test]
        async fn js_repeated_open_on_data_close_without_calling_stop_does_not_leak_fds() {
            const SUBPROCESS_ENV: &str = "NSH_SERIAL_FD_LEAK_SUBPROCESS";
            if std::env::var_os(SUBPROCESS_ENV).is_none() {
                let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
                let exe = std::env::current_exe().expect("locate test binary");
                let output = std::process::Command::new(exe)
                    .arg("--exact")
                    .arg("unix_pty_tests::linux_js_engine_tests::js_repeated_open_on_data_close_without_calling_stop_does_not_leak_fds")
                    .arg("--nocapture")
                    .env(SUBPROCESS_ENV, "1")
                    .output()
                    .expect("spawn isolated fd-leak test subprocess");
                assert!(
                    output.status.success(),
                    "isolated fd-leak subprocess failed:\nstdout:\n{}\nstderr:\n{}",
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr),
                );
                return;
            }

            let pty = create_kernel_pty();
            let mut harness = JsTestHarness::new();

            let cycle_js = format!(
                r#"
                (function() {{
                    const port = globalThis.Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 100 }});
                    const stop = port.onData(() => {{}});
                    // Intentionally retain stop handle in an array simulating a long-lived owner,
                    // without calling stop(), and close + drop the port.
                    globalThis.stops.push(stop);
                    port.close();
                }})();
                true
                "#,
                path = pty.slave_path
            );
            harness
                .host
                .eval_source(
                    r#"
                    import { Serial } from "nsh-serial";
                    globalThis.Serial = Serial;
                    globalThis.stops = [];
                    "#,
                )
                .expect("import Serial");
            harness.pump_once();

            for _ in 0..3 {
                harness.host.eval_script("warmup", &cycle_js).expect("warmup");
                harness.pump_once();
                harness.pump_once();
            }
            harness.host.collect_garbage();
            harness.pump_once();
            let baseline_fds = open_fd_count();

            for _ in 0..60 {
                harness.host.eval_script("cycle", &cycle_js).expect("cycle");
                harness.pump_once();
                harness.pump_once();
            }
            harness.host.collect_garbage();
            harness.pump_once();

            let after_fds = open_fd_count();
            assert!(
                after_fds <= baseline_fds,
                "fd count leaked across 60 open/onData/close cycles in isolated process: baseline={baseline_fds}, after={after_fds}"
            );
        }

        #[tokio::test]
        async fn js_close_after_eof_and_overflow_wakes_pending_promise_listener() {
            const SUBPROCESS_ENV: &str = "NSH_SERIAL_TASK_TEARDOWN_SUBPROCESS";
            if std::env::var_os(SUBPROCESS_ENV).is_none() {
                let _exclusive = IN_PROCESS_PTY_LOCK.write().unwrap_or_else(|err| err.into_inner());
                let exe = std::env::current_exe().expect("locate test binary");
                let output = std::process::Command::new(exe)
                    .arg("--exact")
                    .arg("unix_pty_tests::linux_js_engine_tests::js_close_after_eof_and_overflow_wakes_pending_promise_listener")
                    .arg("--nocapture")
                    .env(SUBPROCESS_ENV, "1")
                    .output()
                    .expect("spawn isolated task-teardown test subprocess");
                assert!(
                    output.status.success(),
                    "isolated task-teardown subprocess failed:\nstdout:\n{}\nstderr:\n{}",
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr),
                );
                return;
            }

            // Part A: Natural EOF removes subscriber from `hub.subscribers`, then `port.close()` must
            // still wake the listener task awaiting a globally retained pending Promise.
            {
                let mut pty = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    globalThis.port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.retained = [];
                    globalThis.calls = 0;
                    globalThis.port.onData(() => {{
                        globalThis.calls += 1;
                        const p = new Promise(() => {{}});
                        globalThis.retained.push(p);
                        return p;
                    }});
                    "#,
                    path = pty.slave_path
                );
                harness.host.eval_source(&script).expect("eval eof-close script");
                harness.pump_once();
                harness.pump_once();
                assert_eq!(nsh_serial::active_on_data_task_count(), 1);

                pty.master.write_all(b"FIRST").expect("write FIRST");
                pty.master.flush().expect("flush FIRST");
                let deadline = Instant::now() + Duration::from_secs(2);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if harness.check_js("globalThis.calls === 1") {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(harness.check_js("globalThis.calls === 1"));

                // Trigger natural EOF while the listener task is suspended awaiting the pending Promise.
                drop(pty);
                std::thread::sleep(Duration::from_millis(40));
                harness.pump_for(Duration::from_millis(40));
                assert_eq!(
                    nsh_serial::active_on_data_task_count(),
                    1,
                    "listener task is still awaiting the pending Promise before close()"
                );

                // Explicit close() WITHOUT stop() must wake and terminate the listener task immediately.
                harness
                    .host
                    .eval_script("close_after_eof", "globalThis.port.close(); true")
                    .expect("close port after EOF");
                harness.pump_for(Duration::from_millis(50));
                assert_eq!(
                    nsh_serial::active_on_data_task_count(),
                    0,
                    "close() after EOF must wake and terminate listener task stuck on pending Promise"
                );
            }

            // Part B: Subscriber queue overflow immediately marks the evicted subscriber cancelled
            // and wakes its pending-Promise listener task while the port remains open, without
            // disrupting a healthy sibling listener on the same port.
            {
                let mut pty = create_kernel_pty();
                let mut harness = JsTestHarness::new();

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    globalThis.port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 200 }});
                    globalThis.retained = [];
                    globalThis.stuckCalls = 0;
                    globalThis.healthyBytes = [];
                    // Intentionally discard the Stop handle for the stuck listener.
                    globalThis.port.onData(() => {{
                        globalThis.stuckCalls += 1;
                        const p = new Promise(() => {{}});
                        globalThis.retained.push(p);
                        return p;
                    }});
                    globalThis.stopHealthy = globalThis.port.onData((chunk) => {{
                        for (const b of chunk) globalThis.healthyBytes.push(b);
                    }});
                    "#,
                    path = pty.slave_path
                );
                harness
                    .host
                    .eval_source(&script)
                    .expect("eval overflow-eviction script");
                harness.pump_once();
                harness.pump_once();
                assert_eq!(nsh_serial::active_on_data_task_count(), 2);

                pty.master.write_all(b"B").expect("write B");
                pty.master.flush().expect("flush B");
                let deadline = Instant::now() + Duration::from_secs(2);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if harness.check_js("globalThis.stuckCalls === 1 && globalThis.healthyBytes.length === 1")
                    {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(
                    harness.check_js("globalThis.stuckCalls === 1 && globalThis.healthyBytes.length === 1")
                );

                // Overflow the stuck subscriber's bounded queue while keeping the port open.
                let mut overflow_written = 0usize;
                for idx in 0..(nsh_serial::MAX_SUBSCRIBER_QUEUED_CHUNKS + 200) {
                    let b = [(idx & 0xff) as u8];
                    pty.master.write_all(&b).expect("write overflow byte");
                    pty.master.flush().expect("flush overflow byte");
                    overflow_written += 1;
                    harness.pump_once();
                    if nsh_serial::active_on_data_task_count() == 1 {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(1));
                }

                // Stuck listener task must exit promptly upon overflow eviction WITHOUT calling close(),
                // and the healthy sibling must receive every pre-post byte without loss.
                let expected_pre_len = 1 + overflow_written;
                let pre_len_check = format!("globalThis.healthyBytes.length === {expected_pre_len}");
                let deadline = Instant::now() + Duration::from_secs(2);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if nsh_serial::active_on_data_task_count() == 1 && harness.check_js(&pre_len_check) {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert_eq!(
                    nsh_serial::active_on_data_task_count(),
                    1,
                    "overflow-evicted stuck listener task must exit while port remains open"
                );
                assert!(
                    harness.check_js(&pre_len_check),
                    "healthy sibling must drain all pre-post bytes without loss"
                );

                // Healthy sibling listener must continue receiving subsequent bytes while port stays open.
                let before_len_expr = "globalThis.beforeLen = globalThis.healthyBytes.length; true";
                assert!(harness.check_js(before_len_expr));
                pty.master.write_all(b"HEALTHY_POST").expect("write HEALTHY_POST");
                pty.master.flush().expect("flush HEALTHY_POST");
                let deadline = Instant::now() + Duration::from_secs(2);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if harness.check_js(
                        "String.fromCharCode(...globalThis.healthyBytes.slice(globalThis.beforeLen)) === 'HEALTHY_POST'",
                    ) {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(harness.check_js(
                    "String.fromCharCode(...globalThis.healthyBytes.slice(globalThis.beforeLen)) === 'HEALTHY_POST'"
                ));

                harness
                    .host
                    .eval_script(
                        "cleanup_overflow",
                        "globalThis.stopHealthy(); globalThis.port.close(); true",
                    )
                    .expect("cleanup overflow test");
                harness.pump_for(Duration::from_millis(50));
                assert_eq!(nsh_serial::active_on_data_task_count(), 0);
            }
        }

        #[test]
        fn js_close_wakes_queued_read_and_write_on_saturated_blocking_pool() {
            use std::io::Read as _;
            use std::os::fd::AsRawFd as _;

            use super::set_fd_nonblocking;

            let rt = tokio::runtime::Builder::new_current_thread()
                .max_blocking_threads(1)
                .enable_time()
                .build()
                .expect("build single-blocking-thread runtime");

            rt.block_on(async {
                let mut pty = create_kernel_pty();
                set_fd_nonblocking(pty.master.as_raw_fd());
                let mut harness = JsTestHarness::new();

                // Occupy the sole Tokio blocking thread and keep it occupied while closing.
                let (entered_tx, entered_rx) = std::sync::mpsc::channel::<()>();
                let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
                let hog = tokio::task::spawn_blocking(move || {
                    let _ = entered_tx.send(());
                    let _ = release_rx.recv_timeout(Duration::from_secs(5));
                });
                entered_rx
                    .recv_timeout(Duration::from_secs(2))
                    .expect("hog entered sole blocking worker");

                let script = format!(
                    r#"
                    import {{ Serial }} from "nsh-serial";
                    globalThis.port = Serial.open({path:?}, {{ baudRate: 115200, timeoutMs: 60000 }});
                    globalThis.readErr = null;
                    globalThis.writeErr = null;
                    globalThis.port.read(64).then(
                        () => {{ globalThis.readErr = "UNEXPECTED_OK"; }},
                        (err) => {{ globalThis.readErr = err.code ?? String(err); }}
                    );
                    globalThis.port.write(new Uint8Array([0x51, 0x52, 0x53, 0x54])).then(
                        () => {{ globalThis.writeErr = "UNEXPECTED_OK"; }},
                        (err) => {{ globalThis.writeErr = err.code ?? String(err); }}
                    );
                    "#,
                    path = pty.slave_path
                );
                harness
                    .host
                    .eval_source(&script)
                    .expect("eval queued read/write script");
                harness.pump_once();
                harness.pump_once();

                // Close the port while the sole blocking worker remains hogged.
                let close_start = Instant::now();
                harness
                    .host
                    .eval_script("close_queued", "globalThis.port.close(); true")
                    .expect("close port while read/write queued");

                let deadline = Instant::now() + Duration::from_millis(500);
                while Instant::now() < deadline {
                    harness.pump_once();
                    if harness.check_js(
                        "globalThis.readErr === 'ERR_SERIAL_CLOSED' && globalThis.writeErr === 'ERR_SERIAL_CLOSED'",
                    ) {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                assert!(
                    close_start.elapsed() < Duration::from_millis(500),
                    "close() took too long to settle queued read/write: {:?}",
                    close_start.elapsed()
                );
                assert!(
                    harness.check_js(
                        "globalThis.readErr === 'ERR_SERIAL_CLOSED' && globalThis.writeErr === 'ERR_SERIAL_CLOSED'"
                    ),
                    "queued JS read/write did not reject with ERR_SERIAL_CLOSED promptly"
                );

                // Release the hogged blocking thread and verify zero late bytes reach the PTY master.
                release_tx.send(()).expect("release hog");
                hog.await.expect("join hog");
                tokio::time::sleep(Duration::from_millis(40)).await;

                let mut buf = [0u8; 32];
                match pty.master.read(&mut buf) {
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {},
                    Ok(0) => {},
                    Ok(n) => panic!("closed queued write leaked {n} late bytes: {:?}", &buf[..n]),
                    Err(err) => panic!("unexpected master read error: {err}"),
                }
            });
        }
    }
}
