import { describe, expect, it } from "vitest";
import type { Check, Status } from "./api";
import { OverrideMemory, overridableChecks, overrideMemory, overridePrompt } from "./override";

function status(checks: Partial<Check>[]): Status {
  return {
    checks: {
      overall: "amber",
      ready: false,
      checks: checks.map((c, i) => ({ id: `c${i}`, label: `C${i}`, level: "green", detail: "", required: true, ...c })),
    },
  } as unknown as Status;
}

const AMBER_BATTERY: Partial<Check> = {
  id: "battery",
  label: "Battery",
  level: "amber",
  detail: "VESC 10.90 V, 3.63 V per cell (3S)",
};

describe("OverrideMemory", () => {
  it("sends no override until ticked", () => {
    expect(new OverrideMemory().fields()).toEqual({ override: false, override_reason: "" });
  });

  it("sends the tick and the reason", () => {
    const m = new OverrideMemory();
    m.override = true;
    m.reason = "battery amber, short run";
    expect(m.fields()).toEqual({ override: true, override_reason: "battery amber, short run" });
  });

  it("refuses to send a tick without a reason", () => {
    const m = new OverrideMemory();
    m.override = true;
    m.reason = "  ";
    expect(() => m.fields()).toThrow(/reason/);
  });

  it("keeps an overridable refusal, drops one that is not", () => {
    const m = new OverrideMemory();
    m.refused("pre-drive checks are not all green: Battery (amber)", true);
    expect(m.refusal).toMatch(/Battery/);
    m.refused("refused: Bag recorder: not running", false);
    expect(m.refusal).toBeNull();
  });

  it("needs a fresh tick after an accepted start but keeps the reason", () => {
    const m = new OverrideMemory();
    m.override = true;
    m.reason = "battery amber";
    m.refused("not all green", true);
    m.accepted();
    expect(m.override).toBe(false);
    expect(m.refusal).toBeNull();
    expect(m.reason).toBe("battery amber");
  });

  // 2026-12-07: the Drive tab kept these in component state; a Logs visit unmounted it and the
  // next start went out without the override. The page-wide memory is one object that outlives any
  // component, so a remount reads back what was ticked.
  it("is one page-wide object (a remounted tab reads the same tick)", async () => {
    overrideMemory.override = true;
    overrideMemory.reason = "kept across tabs";
    const again = (await import("./override")).overrideMemory;
    expect(again).toBe(overrideMemory);
    expect(again.fields()).toEqual({ override: true, override_reason: "kept across tabs" });
    overrideMemory.override = false;
    overrideMemory.reason = "";
  });
});

describe("overridableChecks / overridePrompt", () => {
  it("offers the override before the first press when a required check is amber", () => {
    const s = status([AMBER_BATTERY, { id: "lidar" }]);
    expect(overridableChecks(s).map((c) => c.id)).toEqual(["battery"]);
    expect(overridePrompt(null, s)).toMatch(/^Not all green: Battery \(amber\): VESC 10.90 V/);
  });

  it("offers nothing when all required checks are green or the failing one is optional", () => {
    expect(overridePrompt(null, status([{ id: "lidar" }]))).toBeNull();
    expect(overridePrompt(null, status([{ id: "wifi", level: "amber", required: false }]))).toBeNull();
    expect(overridePrompt(null, null)).toBeNull();
  });

  it("never offers to override a hard red check, but does a hard amber one", () => {
    expect(overridableChecks(status([{ id: "recorder", level: "red", hard: true }]))).toEqual([]);
    expect(overridableChecks(status([{ id: "disk", level: "amber", hard: true }])).map((c) => c.id)).toEqual(["disk"]);
  });

  it("shows the agent's refusal over the computed list", () => {
    expect(overridePrompt("pre-drive checks are not all green: Battery", status([AMBER_BATTERY]))).toBe(
      "pre-drive checks are not all green: Battery",
    );
  });
});
