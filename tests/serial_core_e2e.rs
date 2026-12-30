//! End-to-end pure-Rust integration tests for `libserial` using real kernel PTY pairs
//! (`libc::openpty`) and host serial port enumeration.

use libserial::{SerialError, SerialFlowControl, SerialParity, enumerate_ports, validate_serial_config};

#[test]
fn list_ports_enumerates_host_cleanly() {
    let ports = enumerate_ports().expect("enumerate_ports succeeds on host");
    for port in &ports {
        assert!(!port.port_name.is_empty());
        assert!(matches!(port.port_type.as_str(), "usb" | "pci" | "bluetooth" | "unknown"));
    }
}

#[test]
fn invalid_serial_parameters_are_rejected_with_range_error() {
    let err_bits = validate_serial_config(9600, 9, SerialParity::None, 1, SerialFlowControl::None, 1000)
        .expect_err("data_bits=9 must fail");
    assert!(matches!(err_bits, SerialError::Range(_)));

    let err_stop = validate_serial_config(9600, 8, SerialParity::None, 3, SerialFlowControl::None, 1000)
        .expect_err("stop_bits=3 must fail");
    assert!(matches!(err_stop, SerialError::Range(_)));

    let err_baud = validate_serial_config(0, 8, SerialParity::None, 1, SerialFlowControl::None, 1000)
        .expect_err("baud_rate=0 must fail");
    assert!(matches!(err_baud, SerialError::Range(_)));
}

#[cfg(unix)]
mod unix_pty_tests {
    use std::cell::{Cell, RefCell};
    use std::fs::File;
    use std::io::{Read, Write};
    use std::os::fd::{AsRawFd, FromRawFd};
    use std::pin::pin;
    use std::sync::{Arc, RwLock, RwLockReadGuard};
    use std::task::{Context, Poll, Waker};
    use std::time::{Duration, Instant};

    #[cfg(target_os = "linux")]
    use libserial::enumerate_ports;
    use libserial::{
        MAX_READ_CHUNK_SIZE, MAX_SUBSCRIBER_QUEUED_CHUNKS, ReaderSubscription, SerialConnection, SerialError,
        ValidatedSerialConfig,
    };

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

    fn open_pty_connection(slave_path: &str, timeout: Duration) -> SerialConnection {
        SerialConnection::open(slave_path, pty_test_config(timeout))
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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

        assert!(conn.is_open());
        assert_eq!(conn.port_name(), pty.slave_path);

        // 1. Write from SerialConnection -> verify exact bytes arrive on PTY master fd.
        let outbound = b"AT+PING\r\n\x01\x02\xfe\xff".to_vec();
        let written = conn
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

        // 2. Write from PTY master -> verify exact framing via spawn_reader.
        let (mut rx, mut subscription) = conn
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
            let chunk = conn.read_chunk_async(64).await.expect("direct read_chunk_async");
            direct_collected.extend_from_slice(&chunk);
            if direct_collected.len() >= direct_payload.len() {
                break;
            }
        }
        assert_eq!(direct_collected, direct_payload);

        // Close cleanly and verify closed state rejects subsequent I/O.
        conn.close();
        assert!(!conn.is_open());
        let closed_err = conn
            .write_all_async(b"after-close".to_vec())
            .await
            .expect_err("writing to closed port must fail");
        assert!(matches!(closed_err, SerialError::Closed(_)));
    }

    #[tokio::test]
    async fn timeout_empty_read_and_repeated_reader_stop_prunes_handles() {
        let mut pty = create_kernel_pty();
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(15));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(100));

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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50));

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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50));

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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::ZERO);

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(500));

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

        let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(500));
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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(50));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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
    fn double_open_returns_busy_and_missing_path_returns_not_found() {
        let pty = create_kernel_pty();

        let mut first = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
        assert!(first.is_open());

        let busy_err = SerialConnection::open(&pty.slave_path, pty_test_config(Duration::from_millis(200)))
            .err()
            .expect("second open of exclusive PTY must fail");
        assert!(matches!(busy_err, SerialError::Busy(_)));

        first.close();

        let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
        assert!(reopened.is_open());
        reopened.close();

        let missing_err = SerialConnection::open(
            "/dev/libserial-nonexistent-device-999999",
            pty_test_config(Duration::from_millis(200)),
        )
        .err()
        .expect("missing device path must fail");
        assert!(matches!(
            missing_err,
            SerialError::Backend(ref err) if err.kind == serialport::ErrorKind::Io(std::io::ErrorKind::NotFound)
        ));
    }

    #[tokio::test]
    async fn rust_serial_connection_open_rejects_zero_baud_and_accepts_valid_bauds_on_pty() {
        let mut pty = create_kernel_pty();

        let zero_cfg = ValidatedSerialConfig {
            baud_rate: 0,
            data_bits: serialport::DataBits::Eight,
            parity: serialport::Parity::None,
            stop_bits: serialport::StopBits::One,
            flow_control: serialport::FlowControl::None,
            timeout: Duration::from_millis(200),
        };
        let err = SerialConnection::open(&pty.slave_path, zero_cfg)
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
            let mut conn = SerialConnection::open(&pty.slave_path, cfg)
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

        const SUBPROCESS_ENV: &str = "LIBSERIAL_REENTRANT_WAKER_SUBPROCESS";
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
            sub: Mutex<Option<ReaderSubscription>>,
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

        // Sub-case A: incoming byte triggers `try_send()` -> synchronous `StopOnWake::wake()`
        // calls `sub.stop()` on the reader thread without deadlocking `hub`.
        {
            let mut pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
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

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
            assert!(reopened.is_open());
            reopened.close();
        }

        // Sub-case B: `conn.close()` drops the last `Sender` outside `hub` -> synchronous
        // `StopOnWake::wake()` calls `sub.stop()` without deadlocking `close()`.
        {
            let pty = create_kernel_pty();
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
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

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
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
            let conn = Arc::new(Mutex::new(open_pty_connection(&pty.slave_path, Duration::from_millis(200))));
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
                match SerialConnection::open(&pty.slave_path, pty_test_config(Duration::from_millis(200))) {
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
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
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
                match SerialConnection::open(&pty.slave_path, pty_test_config(Duration::from_millis(200))) {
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
                sub: Mutex<Option<ReaderSubscription>>,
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
            let conn = Arc::new(Mutex::new(open_pty_connection(&pty.slave_path, Duration::from_millis(200))));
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
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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
                subs: Mutex<Vec<ReaderSubscription>>,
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
                let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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

    #[cfg(target_os = "linux")]
    #[test]
    fn cancelled_and_timed_out_queued_writes_release_large_payload_memory_immediately() {
        const SUBPROCESS_ENV: &str = "LIBSERIAL_QUEUED_WRITE_MEM_SUBPROCESS";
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
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(15));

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
        let conn = Arc::new(open_pty_connection(&pty.slave_path, Duration::from_millis(50)));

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
        const SUBPROCESS_ENV: &str = "LIBSERIAL_MISSING_SYSFS_SUBPROCESS";
        if std::env::var_os(SUBPROCESS_ENV).is_some() {
            let res = enumerate_ports();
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
        assert!(enumerate_ports().is_ok(), "enumerate_ports on normal sysfs should succeed");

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(100));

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
            let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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

            let mut reopened = open_pty_connection(&pty.slave_path, Duration::from_millis(200));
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
        const SUBPROCESS_ENV: &str = "LIBSERIAL_QUEUED_READ_MEM_SUBPROCESS";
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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_secs(5));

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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(2));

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

        let err = SerialConnection::open(&pty.slave_path, pty_test_config(Duration::MAX))
            .err()
            .expect("Duration::MAX must be rejected");
        assert!(matches!(err, SerialError::Range(_)));

        // Zero timeout opens cleanly and performs immediate non-blocking I/O.
        let mut zero_conn = open_pty_connection(&pty.slave_path, Duration::ZERO);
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
        let mut max_conn = open_pty_connection(&pty.slave_path, Duration::from_millis(u64::from(u32::MAX)));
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
        let mut conn = open_pty_connection(&pty.slave_path, Duration::from_millis(200));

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
}
