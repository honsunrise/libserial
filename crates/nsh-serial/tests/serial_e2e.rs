//! End-to-end Native Shell integration tests for `nsh-serial` covering capability enforcement,
//! TypeScript declaration generation, `Serial` / `SerialPort` JS error-code contracts, and the
//! real `nsh-js` / `nsh-core` runtime.

use std::path::Path;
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

fn read_crate_readme() -> String {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let packaged_readme = manifest_dir.join("README.md");
    if packaged_readme.exists() {
        return std::fs::read_to_string(&packaged_readme)
            .unwrap_or_else(|err| panic!("read '{}': {err}", packaged_readme.display()));
    }
    let workspace_readme = manifest_dir.join("../../README.md");
    std::fs::read_to_string(&workspace_readme)
        .unwrap_or_else(|err| panic!("read '{}': {err}", workspace_readme.display()))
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
    let readme = read_crate_readme();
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
    use std::os::fd::FromRawFd;
    use std::path::Path;
    use std::sync::{Arc, RwLock, RwLockReadGuard};
    use std::time::Duration;

    use nsh_core::access::{Access, Capabilities, TrustedPaths};
    use nsh_core::element::{Quotas, System, codes};
    use nsh_serial::{Serial, SerialError, SerialFlowControl, SerialOpenOptions, SerialParity, SerialPort};
    #[cfg(target_os = "linux")]
    use nsh_serial::{ValidatedSerialConfig, open_authorized_connection};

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

    #[cfg(all(target_os = "linux", feature = "nsh"))]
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

    #[cfg(not(target_os = "macos"))]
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

        let err = open_authorized_connection(
            &link_str,
            pty_test_config(Duration::from_millis(100)),
            &restricted_sys,
        )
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
        let mut conn = open_authorized_connection(
            &pty.slave_path,
            pty_test_config(Duration::from_millis(200)),
            &pty_sys,
        )
        .expect("authorized UTF-8 PTY opens cleanly");
        assert!(conn.is_open());
        conn.close();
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
