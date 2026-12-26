import { describe, expect, it } from "vitest";
import { buildDiagnostics, redact } from "./diagnostics";

// Made-up values of the same shape as the agent's token (secrets.token_urlsafe(24)).
const TOKEN = "Zm9vYmFy_QmF6-cXV4cXV1eGFiY2Rl";
const HEX = "0123456789abcdef0123456789abcdef0123456789";

describe("redact", () => {
  it("removes tokens however they appear", () => {
    for (const text of [
      `Authorization: Bearer ${TOKEN}`,
      `token=${TOKEN}`,
      `"token": "${TOKEN}"`,
      `ws://car:8765/?access_token=abc123`,
      `pasted ${TOKEN} here`,
      `hash ${HEX}`,
    ]) {
      const out = redact(text);
      expect(out).not.toContain(TOKEN);
      expect(out).not.toContain(HEX);
      expect(out).not.toContain("abc123");
      expect(out).toContain("[removed]");
    }
  });

  it("leaves run names, paths and node names alone", () => {
    const text = "/home/racer/car/data/bags/2026-11-13T10-31-27_car_teleop racer_perception_lap_counter_node";
    expect(redact(text)).toBe(text);
  });
});

describe("buildDiagnostics", () => {
  const report = buildDiagnostics({
    now: 0,
    stackRunning: true,
    checks: [{ id: "battery", label: "Battery", level: "red", detail: "10.9 V", required: true }],
    problems: [{ key: "a", at: 0, title: "Stop", detail: `401 for Bearer ${TOKEN}`, kind: "event" }],
    log: Array.from({ length: 45 }, (_, i) => ({
      ts: i,
      action: `act${i}.`,
      ok: i !== 0,
      actor: "app",
      detail: i === 1 ? `token ${TOKEN}` : "",
      warnings: i === 2 ? ["Battery low"] : undefined,
    })),
    driveOutput: `export RACER_TOKEN=${TOKEN}\nstarted`,
  });

  it("has the sections and the last 40 actions", () => {
    for (const part of ["Time: 1970", "[red] Battery: 10.9 V", "FAILED act0.", "warnings: Battery low", "act39.", "started"]) {
      expect(report).toContain(part);
    }
    expect(report).not.toContain("act40.");
  });

  it("never carries the token", () => {
    expect(report).not.toContain(TOKEN);
  });
});
