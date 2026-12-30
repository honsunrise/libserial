# libserial

Pure-Rust cross-platform serial port enumeration, configuration, and async/evented I/O, shipped with its Native Shell (`nsh` `0.12.0`) module wrapper (`nsh-serial`).

Repository: <https://github.com/honsunrise/libserial>

## Workspace Layout

- Root crate (`libserial`): Pure-Rust serial port engine (`#![forbid(unsafe_code)]`, `#![deny(missing_docs)]`) with zero dependency on `nsh-core`, `nsh-engine`, `nsh-testing`, or `nsh-js`. Uses `serialport` with `default-features = false` (pure-Rust sysfs/termios/Win32) and optional `libudev` support on Linux.
- `crates/nsh-serial` (`nsh-serial`): Native Shell (`nshm`) module (`#![forbid(unsafe_code)]`, `#![deny(missing_docs)]`) re-exporting `libserial` primitives and exposing `Serial` and `SerialPort` with NSH capability enforcement.
- `crates/nsh-serial/examples/serial-console`: Standalone TSX Serial Port Console application verified headless via `nsh-testing`.

## Features

- **`libserial`**:
  - `default = []` (pure-Rust sysfs/termios/Win32 without a `libudev` C dependency)
  - `libudev`: optional `serialport/libudev` support on Linux (disabled by default; default builds inspect sysfs metadata without opening serial devices).
- **`nsh-serial`**:
  - `default = ["nsh"]`
  - `nsh`: exports `Serial` and `SerialPort` under `"nsh-serial"`.
  - `libudev`: forwards `libserial/libudev`.

## Known Upstream Limitations (`serialport 4.10.1`)

- **Linux `libudev` enumeration (`serial8250`)**: When the optional `libudev` feature is enabled on non-musl Linux, upstream `serialport::available_ports()` probes `serial8250` UART device nodes by opening them at 9600 baud without restoring prior termios settings. Keep `libudev` disabled unless udev-based enumeration is explicitly required.
- **Windows handle inheritance on cloned handles**: Upstream `COMPort::try_clone_native()` passes `bInheritHandle = TRUE` to Win32 `DuplicateHandle`. On Windows, child processes spawned with default handle inheritance while background reads or cloned handles exist can retain the duplicated COM handle until the child exits, delaying reopen after `close()`.
- **Unix concurrent open exclusivity (`TIOCEXCL` + `flock`)**: Upstream `TTYPort::open()` sets `TIOCEXCL` before acquiring the non-blocking exclusive `flock`, and its temporary fd `Drop` invokes `TIOCNXCL` when `flock` fails. Under concurrent opens or `CAP_SYS_ADMIN` opens against an already-open port, a failing second open can clear the kernel `TIOCEXCL` flag while leaving the primary connection's `flock` intact.

## Required Capabilities (`nsh-serial`)

- Restricted apps must grant concrete serial device paths (e.g. `"/dev/ttyUSB0"`, `"COM3"`) or directory roots (e.g. `"/dev/pts"`) in `capabilities.fs.write`. Grants use path-root containment without glob wildcards (`*` patterns are rejected by Native Shell's capability parser), and symlink escapes outside granted roots are blocked.
- `Serial.listPorts()` requires unrestricted access or `capabilities.application: true`.

```json
{
  "application": true,
  "fs": {
    "write": ["/dev/ttyUSB0", "/dev/pts"]
  }
}
```

## Usage

### Pure Rust (`libserial`)

```rust
use libserial::{
    SerialConnection, SerialFlowControl, SerialParity, enumerate_ports, validate_serial_config,
};

let ports = enumerate_ports()?;
let config = validate_serial_config(115_200, 8, SerialParity::None, 1, SerialFlowControl::None, 1_000)?;
let mut conn = SerialConnection::open("/dev/ttyUSB0", config)?;
conn.write_all_async(b"AT\r\n".to_vec()).await?;
let chunk = conn.read_chunk_async(256).await?;
conn.close();
```

### Native Shell TSX (`nsh-serial`)

```ts
import { Serial } from "nsh-serial";

const ports = Serial.listPorts();
const port = Serial.open("/dev/ttyUSB0", { baudRate: 115200, dataBits: 8, stopBits: 1 });
const stop = port.onData((chunk) => console.log(chunk));
await port.writeText("AT\r\n");
stop();
port.close();
```

## Examples

Complete, standalone Native Shell (`0.12.0`) TSX example applications live under [`crates/nsh-serial/examples/`](crates/nsh-serial/examples/README.md):

- [`crates/nsh-serial/examples/serial-console`](crates/nsh-serial/examples/serial-console): Interactive Serial Port Console demonstrating `Serial.listPorts`, baud-rate configuration (`9600` / `115200`), capability-gated `Serial.open`, `onData` streaming, `writeText("AT\r\n")`, graceful error formatting, and `cleanup` port teardown.

## Development

This repository uses [devenv](https://devenv.sh/) (native 2.x workflow) with:

- Pinned Rust toolchain in `rust-toolchain.toml` (`1.99.1`, MSRV `1.97`) via `oxalica/rust-overlay`
- Nightly `rustfmt` (`RUSTFMT`) and `taplo` for Rust and TOML formatting
- Native Shell CLI (`nsh 0.12.0`) via [`honsunrise/nsh-nix`](https://github.com/honsunrise/nsh-nix) (plus `pkg-config` and `systemdMinimal` on Linux for the `libudev` feature)

Enter the shell or run project commands directly (works identically in CI without direnv):

```sh
# Enter interactive development shell
devenv shell

# Verify tools provided by the environment
devenv shell -- nsh --version

# Format TOML and Rust sources
devenv shell -- taplo format
devenv shell -- cargo fmt --all

# Run the full workspace check suite
devenv shell rust-check
```

## License

Apache-2.0
