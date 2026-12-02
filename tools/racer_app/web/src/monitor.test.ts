import { describe, expect, it } from "vitest";
import { monitorStrip, parseMonitor } from "./monitor";

// A snapshot shaped like pnp_monitor.py `Monitor.to_json(Monitor.snapshot(t))` while driving.
const SNAP = {
  schema: "pnp-monitor/1",
  t: 12.5,
  planner: {
    state: "DRIVING",
    block_reason: "none",
    cmd_mps: 1.1,
    speed_mps: 1.05,
    cap_mps: 1.3,
    samples: 512,
    solve_ms: 9.81,
    track_age_s: 0.04,
    track_conf: 0.93,
    clearance_m: 0.31,
    collision_fraction: 0.02,
    cycle: 900,
    age_s: 0.01,
    blocked_ticks_1s: 0,
    solve_ms_max_1s: 14.2,
    sample_decreases: 0,
    restarts: 0,
  },
  timing: { limiter: "cap", final_sequence: "mean", age_s: 0.01 },
  perception: { backend: "net", model_id: "trackperc-v2", state: "ok", latency_ms_p50: 6.4, latency_ms_p99: 11.0, valid_count_mean: 40.2, scan_age_s: 0.03, age_s: 0.5 },
  laps: { mode: "v0", source: "camera", phase: "driving", lap: 3, laps_completed: 2, v_cap_mps: 1.1, station_uncertain: false, missed_gates: 0, resets: 0, last_reset: null, source_ready: true, age_s: 0.4 },
  guidance: { lap: 3, v_cap_mps: 1.1, stations: 120, age_s: 0.05 },
  counter: { state: "running", laps: 2, similarity: 0.94, last_lap_s: 6.71, best_lap_s: 6.7, camera_fresh: true, age_s: 0.3 },
  safety: { engages: {}, last: null },
  stale: [],
  malformed: 0,
};

const item = (snap: unknown, label: string) => monitorStrip(parseMonitor(JSON.stringify(snap))!).find((i) => i.label === label)!;

describe("parseMonitor", () => {
  it("reads a snapshot", () => {
    const m = parseMonitor(JSON.stringify(SNAP))!;
    expect(m.planner.state).toBe("DRIVING");
    expect(m.laps.lap).toBe(3);
    expect(m.stale).toEqual([]);
  });
  it("refuses junk and other schemas", () => {
    expect(parseMonitor("garbage")).toBeNull();
    expect(parseMonitor("[]")).toBeNull();
    expect(parseMonitor(JSON.stringify({ ...SNAP, schema: "pnp-monitor/2" }))).toBeNull();
  });
  it("reads a snapshot from before anything reported (every layer empty, everything stale)", () => {
    const m = parseMonitor(
      JSON.stringify({ schema: "pnp-monitor/1", planner: { age_s: null, blocked_ticks_1s: 0, solve_ms_max_1s: null, sample_decreases: 0, restarts: 0 }, safety: { engages: {}, last: null }, stale: ["planner", "timing", "perception", "laps", "guidance", "counter"] }),
    )!;
    const strip = monitorStrip(m);
    expect(strip.find((i) => i.label === "Planner")).toEqual({ label: "Planner", value: "-", level: "off" });
    expect(strip.find((i) => i.label === "Laps")?.value).toBe("-");
    expect(strip.find((i) => i.label === "Stale")?.level).toBe("amber");
  });
});

describe("monitorStrip", () => {
  it("shows the driving state, speeds, limiter, solve, track, perception, laps and counter", () => {
    const strip = monitorStrip(parseMonitor(JSON.stringify(SNAP))!);
    const v = Object.fromEntries(strip.map((i) => [i.label, i.value]));
    expect(v).toMatchObject({
      Planner: "DRIVING",
      "Speed / cap / cmd": "1.05 / 1.30 / 1.10",
      Limiter: "cap",
      Solve: "9.8 / 14.2 ms",
      "Blocked 1 s": "0",
      Track: "conf 0.93, age 0.04 s",
      Perception: "net 6.4 ms",
      Laps: "lap 3, v0, cap 1.10, resets 0, missed 0",
      Counter: "2 laps, sim 0.94",
      Safety: "none",
      Stale: "none",
    });
    expect(strip.every((i) => i.level === "ok")).toBe(true);
  });
  it("marks BLOCKED red with its reason, and blocked ticks red", () => {
    const snap = { ...SNAP, planner: { ...SNAP.planner, state: "BLOCKED", block_reason: "below_speed_floor", blocked_ticks_1s: 7 } };
    expect(item(snap, "Planner")).toEqual({ label: "Planner", value: "BLOCKED (below_speed_floor)", level: "red" });
    expect(item(snap, "Blocked 1 s").level).toBe("red");
  });
  it("marks NO_TRACK amber, resets and safety engagements amber", () => {
    expect(item({ ...SNAP, planner: { ...SNAP.planner, state: "NO_TRACK" } }, "Planner").level).toBe("amber");
    expect(item({ ...SNAP, laps: { ...SNAP.laps, resets: 1 } }, "Laps").level).toBe("amber");
    const s = item({ ...SNAP, safety: { engages: { ttc: 2, watchdog: 1 }, last: null } }, "Safety");
    expect(s).toEqual({ label: "Safety", value: "ttc 2, watchdog 1", level: "amber" });
  });
  it("shows the counter's missed crossings amber, two in a row red (PLAN_PNP P5)", () => {
    const one = { ...SNAP, counter: { ...SNAP.counter, missed_laps: 1, missed_streak: 1 } };
    expect(item(one, "Counter")).toEqual({ label: "Counter", value: "2 laps, sim 0.94, missed 1", level: "amber" });
    const two = { ...SNAP, counter: { ...SNAP.counter, missed_laps: 2, missed_streak: 2 } };
    expect(item(two, "Counter")).toEqual({ label: "Counter", value: "2 laps, sim 0.94, missed 2 (2 in a row)", level: "red" });
    const none = { ...SNAP, counter: { ...SNAP.counter, missed_laps: 0, missed_streak: 0 } };
    expect(item(none, "Counter")).toEqual({ label: "Counter", value: "2 laps, sim 0.94", level: "ok" });
  });
  it("greys out a layer the monitor calls stale", () => {
    const snap = { ...SNAP, stale: ["perception"] };
    expect(item(snap, "Perception").level).toBe("off");
    expect(item(snap, "Stale")).toEqual({ label: "Stale", value: "perception", level: "amber" });
  });
});
