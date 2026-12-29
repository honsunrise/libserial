import { cleanup, mount, Scroll, signal, Text, View } from "nsh";
import { Window } from "nsh/desktop";
import { Serial, type SerialPort, type SerialPortInfo } from "nsh-serial";

const BAUD_RATES = [9600, 115200] as const;

function formatError(err: unknown): string {
  if (err && typeof err === "object") {
    const code = "code" in err ? String((err as { code?: unknown }).code ?? "") : "";
    const message = "message" in err ? String((err as { message?: unknown }).message ?? err) : String(err);
    return code ? `[${code}] ${message}` : message;
  }
  return String(err);
}

function bytesToAscii(bytes: Uint8Array): string {
  let out = "";
  for (let i = 0; i < bytes.length; i += 1) {
    const b = bytes[i];
    out += b >= 32 && b <= 126 ? String.fromCharCode(b) : `\\x${b.toString(16).padStart(2, "0")}`;
  }
  return out;
}

function ActionButton(props: { label: string; disabled?: boolean; primary?: boolean; onPress: () => void }) {
  const baseClass = props.primary
    ? "rounded-md bg-primary px-4 py-2 active:bg-primary/90"
    : "rounded-md border border-border bg-secondary px-4 py-2";
  const textClass = props.primary ? "text-primary-foreground" : "text-secondary-foreground";
  return (
    <View
      role="button"
      onPress={() => {
        if (!props.disabled) {
          props.onPress();
        }
      }}
      class={baseClass}
    >
      <Text class={textClass}>{props.label}</Text>
    </View>
  );
}

function App() {
  const ports = signal<SerialPortInfo[]>([]);
  const selectedPort = signal<string | null>(null);
  const baudRate = signal<number>(115200);
  const status = signal("Idle — scan serial ports to discover attached devices");
  const scanState = signal("Scan state: idle");
  const scanSummary = signal("Scan not run yet");
  const lastErrorCode = signal("Error code: none");
  const connectionSummary = signal("Disconnected");
  const consoleLines = signal<string[]>([]);

  let activePort: SerialPort | null = null;
  let stopListener: (() => void) | null = null;

  const appendLog = (line: string) => {
    const next = [...consoleLines(), line];
    consoleLines.set(next.slice(-12));
  };

  const closeActivePort = () => {
    const stop = stopListener;
    stopListener = null;
    stop?.();
    const port = activePort;
    activePort = null;
    if (port && port.isOpen) {
      port.close();
    }
  };

  cleanup(() => {
    closeActivePort();
  });

  const scanPorts = () => {
    try {
      const discovered = Serial.listPorts();
      ports.set(discovered);
      const current = selectedPort();
      const stillPresent = current !== null && discovered.some((p) => p.portName === current);
      if (!stillPresent) {
        selectedPort.set(discovered[0]?.portName ?? null);
      }
      scanSummary.set(`Discovered ports: ${discovered.length}`);
      scanState.set("Scan state: done");
      status.set(`Scan complete (${discovered.length} port(s))`);
    } catch (err) {
      ports.set([]);
      selectedPort.set(null);
      const detail = formatError(err);
      scanSummary.set(`Scan failed: ${detail}`);
      scanState.set("Scan state: error");
      status.set(`Port scan failed: ${detail}`);
    }
  };

  const openSelectedPort = () => {
    const target = selectedPort();
    if (!target) {
      status.set("No port selected — scan ports or connect a serial device");
      return;
    }
    try {
      closeActivePort();
      const port = Serial.open(target, {
        baudRate: baudRate(),
        dataBits: 8,
        parity: "none",
        stopBits: 1,
        flowControl: "none",
        timeoutMs: 1000,
      });
      activePort = port;
      stopListener = port.onData((chunk) => {
        appendLog(`RX (${chunk.length} B): ${bytesToAscii(chunk)}`);
      });
      connectionSummary.set(`Connected: ${port.portName} @ ${baudRate()} baud`);
      status.set(`Opened ${port.portName}`);
      appendLog(`OPEN ${port.portName} @ ${baudRate()}`);
    } catch (err) {
      const detail = formatError(err);
      connectionSummary.set("Disconnected");
      status.set(`Open failed: ${detail}`);
    }
  };

  const probeInvalidPort = () => {
    try {
      const port = Serial.open("", { baudRate: baudRate() });
      port.close();
      lastErrorCode.set("Error code: none");
      status.set("Unexpectedly opened empty port path");
    } catch (err) {
      const code =
        err && typeof err === "object" && "code" in err
          ? String((err as { code?: unknown }).code ?? "UNKNOWN")
          : "UNKNOWN";
      lastErrorCode.set(`Error code: ${code}`);
      status.set(`Invalid port rejected: ${formatError(err)}`);
    }
  };

  const sendAtCommand = async () => {
    const port = activePort;
    if (!port || !port.isOpen) {
      status.set("No open port — open a serial port before sending AT");
      return;
    }
    try {
      const written = await port.writeText("AT\r\n");
      appendLog(`TX (${written} B): AT\\r\\n`);
      status.set(`Sent AT (${written} bytes)`);
    } catch (err) {
      status.set(`Write failed: ${formatError(err)}`);
    }
  };

  const closePort = () => {
    closeActivePort();
    connectionSummary.set("Disconnected");
    status.set("Port closed");
  };

  return (
    <Scroll class="flex-1 bg-background">
      <View class="p-6 gap-4">
        <Text class="text-2xl font-semibold text-foreground">Serial Port Console</Text>
        <Text class="text-sm text-muted-foreground">{`Baud rate: ${baudRate()}`}</Text>

        <View class="flex-row flex-wrap gap-3">
          <ActionButton label="Scan Ports" primary onPress={scanPorts} />
          {BAUD_RATES.map((rate) => (
            <ActionButton
              label={`${rate}`}
              primary={baudRate() === rate}
              onPress={() => {
                baudRate.set(rate);
                status.set(`Baud rate set to ${rate}`);
              }}
            />
          ))}
        </View>

        <View class="flex-row flex-wrap gap-3">
          <ActionButton label="Open Selected Port" onPress={openSelectedPort} />
          <ActionButton label="Probe Invalid Port" onPress={probeInvalidPort} />
          <ActionButton label="Send AT" onPress={() => void sendAtCommand()} />
          <ActionButton label="Close Port" onPress={closePort} />
        </View>

        <View class="gap-1 rounded-md border border-border bg-card p-4">
          <Text class="text-sm font-medium text-foreground">{status()}</Text>
          <Text class="text-xs text-muted-foreground">{scanState()}</Text>
          <Text class="text-xs text-muted-foreground">{scanSummary()}</Text>
          <Text class="text-xs text-muted-foreground">{lastErrorCode()}</Text>
          <Text class="text-xs text-muted-foreground">{connectionSummary()}</Text>
          <Text class="text-xs text-muted-foreground">
            {`Selected port: ${selectedPort() ?? "(none)"}`}
          </Text>
          {ports().map((info) => (
            <View
              role="button"
              onPress={() => selectedPort.set(info.portName)}
              class="rounded border border-border px-3 py-1"
            >
              <Text class="text-xs text-foreground">
                {`${info.portName} (${info.portType}${info.product ? ` · ${info.product}` : ""})`}
              </Text>
            </View>
          ))}
        </View>

        <View class="gap-1 rounded-md border border-border bg-card p-4">
          <Text class="text-xs font-medium text-muted-foreground">Console Log</Text>
          {consoleLines().length === 0 ? (
            <Text class="text-xs text-muted-foreground">No I/O activity yet</Text>
          ) : (
            consoleLines().map((line) => <Text class="text-xs text-foreground">{line}</Text>)
          )}
        </View>
      </View>
    </Scroll>
  );
}

mount(() => (
  <Window id="main" title="nsh-serial Console Example" width={720} height={600}>
    {App}
  </Window>
));
