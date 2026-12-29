# nsh-serial

Cross-platform serial port enumeration, configuration, and async/evented I/O for Native Shell (`nsh` `0.11.1`).

## Features

- `default = ["nsh"]`
- `nsh`: exports `Serial` and `SerialPort` under `"nsh-serial"`.
- `libudev`: optional `serialport/libudev` support on Linux (disabled by default; default builds use pure-Rust sysfs/termios/Win32 and are recommended because default Linux enumeration inspects sysfs metadata without opening serial devices).

## Known Upstream Limitations (`serialport 4.10.1`)

- **Linux `libudev` enumeration (`serial8250`)**: When the optional `libudev` feature is enabled on non-musl Linux, upstream `serialport::available_ports()` probes `serial8250` UART device nodes by opening them at 9600 baud without restoring prior termios settings. Keep `libudev` disabled unless udev-based enumeration is explicitly required.
- **Windows handle inheritance on cloned handles**: Upstream `COMPort::try_clone_native()` passes `bInheritHandle = TRUE` to Win32 `DuplicateHandle`. On Windows, child processes spawned with default handle inheritance while background reads or cloned handles exist can retain the duplicated COM handle until the child exits, delaying reopen after `close()`.
- **Unix concurrent open exclusivity (`TIOCEXCL` + `flock`)**: Upstream `TTYPort::open()` sets `TIOCEXCL` before acquiring the non-blocking exclusive `flock`, and its temporary fd `Drop` invokes `TIOCNXCL` when `flock` fails. Under concurrent opens or `CAP_SYS_ADMIN` opens against an already-open port, a failing second open can clear the kernel `TIOCEXCL` flag while leaving the primary connection's `flock` intact.

## Required Capabilities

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

## Usage (TSX)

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

Complete, standalone Native Shell (`0.11.1`) TSX example applications live under [`examples/`](examples/README.md):

- [`examples/serial-console`](examples/serial-console): Interactive Serial Port Console demonstrating `Serial.listPorts`, baud-rate configuration (`9600` / `115200`), capability-gated `Serial.open`, `onData` streaming, `writeText("AT\r\n")`, graceful error formatting, and `cleanup` port teardown.

## Development

This repository uses [devenv](https://devenv.sh/) (native 2.x workflow) with:

- Pinned Rust toolchain in `rust-toolchain.toml` (`1.99.1`, MSRV `1.97`) via `oxalica/rust-overlay`
- Nightly `rustfmt` (`RUSTFMT`) and `taplo` for Rust and TOML formatting
- Native Shell CLI (`nsh 0.11.1`) via [`honsunrise/nsh-nix`](https://github.com/honsunrise/nsh-nix) (plus `pkg-config` and `systemdMinimal` on Linux for the `libudev` feature)

Enter the shell or run project commands directly (works identically in CI without direnv):

```sh
# Enter interactive development shell
devenv shell

# Verify tools provided by the environment
devenv shell -- nsh --version

# Format TOML and Rust sources
devenv shell -- taplo format
devenv shell -- cargo fmt --all

# Run the full check suite (taplo, rustfmt, clippy, and tests)
devenv shell rust-check
```

## Verification

```bash
nix-shell -p gcc --run "cargo fmt --all -- --check && cargo clippy --all-targets -- -D warnings && cargo test --all-targets"
```
