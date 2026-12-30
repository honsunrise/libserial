# nsh-serial Examples

Standalone [Native Shell (NSH)](https://nsh.dev) (`0.12.0`) TSX applications demonstrating host serial port discovery, configuration, and async/evented I/O with `nsh-serial`.

| Example | APIs Demonstrated | Capabilities |
| --- | --- | --- |
| [`serial-console`](./serial-console) | `Serial.listPorts`, `Serial.open`, `SerialPort.onData`, `SerialPort.writeText`, `SerialPort.close` | `windows`, `application`, `fs.write` |

## Integrating `nsh-serial` into Your NSH App

Add `nsh-serial` to your app's `nsh.json`:

```sh
nsh add --path /path/to/libserial/crates/nsh-serial
```

Declare `application: true` for `Serial.listPorts()` and explicit serial device paths or directory roots under `capabilities.fs.write` (glob wildcards such as `/dev/tty*` are rejected):

```json
{
  "capabilities": {
    "windows": true,
    "application": true,
    "fs": {
      "write": ["/dev/pts", "/dev/tty", "${dataDir}"]
    }
  },
  "dependencies": {
    "nsh-serial": {
      "path": "../.."
    }
  }
}
```

## Running the Examples

Launch the serial console with the NSH CLI from the repository root:

```sh
devenv shell -- nsh run crates/nsh-serial/examples/serial-console
```

## Automated Headless Verification

The example application (`App.tsx` and `App.test.tsx`) is verified end-to-end by the integration test suite:

```sh
devenv shell -- cargo test -p nsh-serial --test examples_e2e
```
