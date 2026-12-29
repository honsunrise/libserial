import os from "os";
import { expect, open, test } from "nsh/test";

function hostDesktopPlatform(): "macos" | "windows" | "linux" {
  const current = os.platform();
  if (current === "macos" || current === "windows" || current === "linux") {
    return current;
  }
  return "linux";
}

test("scans serial ports, switches baud rate, and handles invalid port path safely", async () => {
  const app = await open("./App.tsx", { platform: hostDesktopPlatform() });

  await app.waitFor("text:Serial Port Console");
  await app.press("Scan Ports");
  await app.waitFor("text:Scan state: done");
  expect(app.texts().some((line) => /^Discovered ports: \d+$/.test(line))).toBe(true);

  await app.press("9600");
  await app.waitFor("text:Baud rate: 9600");

  await app.press("115200");
  await app.waitFor("text:Baud rate: 115200");

  await app.press("Probe Invalid Port");
  await app.waitFor("text:Error code: EINVAL");
  expect(app.texts().some((line) => line.includes("Invalid port rejected: [EINVAL]"))).toBe(true);
  expect(app.texts().some((line) => line.includes("Disconnected"))).toBe(true);
});
