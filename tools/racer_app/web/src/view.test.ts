import { describe, expect, it } from "vitest";
import { DemoCar } from "./demoAgent";
import { OpsStore } from "./ops";
import { SETTLE_MS, StartupTracker, ageLabel, batteryPill, cautionText, connectionState, driveBlocked, driveState, elapsedLabel, freshness, keyAction, modeMatches, readiness, readyPill, recordingPill, runActive, stackState } from "./view";

const never = () => new Promise<never>(() => undefined);

function running() {
  const car = new DemoCar();
  car.containerUp = car.nodesUp = car.recorderUp = true;
  return car;
}

describe("stale values keep their value and show their age", () => {
  it("is fresh just after it arrives and stale later, never blank", () => {
    const s = { value: 1.2, at: 10_000 };
    expect(freshness(s, 10_500)).toMatchObject({ value: 1.2, stale: false });
    const old = freshness(s, 17_000);
    expect(old.value).toBe(1.2);
    expect(old.stale).toBe(true);
    expect(old.ageS).toBeCloseTo(7);
  });
  it("never seen is stale with no value", () => {
    expect(freshness(null, 5)).toEqual({ value: null, ageS: null, stale: true });
  });
  it("labels ages in plain words", () => {
    expect(ageLabel(null)).toBe("no data");
    expect(ageLabel(0.4)).toBe("live");
    expect(ageLabel(7.2)).toBe("7 s ago");
    expect(ageLabel(150)).toBe("3 min ago");
  });
  it("formats elapsed time", () => {
    expect(elapsedLabel(4200)).toBe("4 s");
    expect(elapsedLabel(125_000)).toBe("2 min 05 s");
  });
});

describe("the optimistic state wins over the poll until the operation ends", () => {
  it("stack: starting while a start is in flight, even though the poll says stopped", () => {
    const store = new OpsStore();
    const car = new DemoCar();
    expect(stackState(car.status(), store)).toBe("off");
    store.begin({ kind: "stack-start" }, never);
    expect(stackState(car.status(), store)).toBe("starting");
  });
  it("stack: stopping while the bag closes, though the poll still says running", () => {
    const store = new OpsStore();
    store.begin({ kind: "stack-stop" }, never);
    expect(stackState(running().status(), store)).toBe("stopping");
  });
  it("stack: restarting", () => {
    const store = new OpsStore();
    store.begin({ kind: "stack-restart" }, never);
    expect(stackState(running().status(), store)).toBe("restarting");
  });
  it("falls back to the poll once the operation has failed", async () => {
    const store = new OpsStore();
    store.begin({ kind: "stack-start" }, () => Promise.reject(new Error("nope")));
    await new Promise((r) => setTimeout(r, 0));
    expect(stackState(new DemoCar().status(), store)).toBe("off");
  });
  it("drive: starting shows the target mode before the car reports it", () => {
    const store = new OpsStore();
    store.begin({ kind: "drive-start", target: "pnp" }, never);
    expect(driveState(running().status(), store)).toEqual({ state: "starting", mode: "pnp" });
  });
  it("drive: stopping while STOP ALL is in flight and something still runs", () => {
    const store = new OpsStore();
    const car = running();
    car.driveMode = "gap_follow";
    store.begin({ kind: "stop-all" }, never);
    expect(driveState(car.status(), store)).toEqual({ state: "stopping", mode: "gap_follow" });
  });
  it("drive: idle and running from the poll", () => {
    const store = new OpsStore();
    const car = running();
    expect(driveState(car.status(), store).state).toBe("idle");
    car.driveMode = "park";
    expect(driveState(car.status(), store)).toEqual({ state: "running", mode: "park" });
  });
  it("a run is active while a drive starts, runs or comes from a terminal (camera preview off)", () => {
    const store = new OpsStore();
    const car = running();
    expect(runActive(car.status(), store)).toBe(false);
    expect(runActive(null, store)).toBe(false);
    car.driveMode = "pnp";
    expect(runActive(car.status(), store)).toBe(true);
    car.driveMode = null;
    const external = { ...car.status(), drive: { mode: null, running: false, external: [{ mode: "pnp" }] } };
    expect(runActive(external as never, store)).toBe(true);
    store.begin({ kind: "drive-start", target: "pnp" }, never);
    expect(runActive(car.status(), store)).toBe(true);
  });
  it("a park launch matches the park card", () => {
    expect(modeMatches("park", "park")).toBe(true);
    expect(modeMatches("park_turn", "park")).toBe(true);
    expect(modeMatches("gap_follow", "park")).toBe(false);
    expect(modeMatches(null, "park")).toBe(false);
  });
});

describe("why a drive button is disabled", () => {
  it("explains each case in a few words", () => {
    const store = new OpsStore();
    expect(driveBlocked(null, store, true)).toBe("Loading");
    expect(driveBlocked(new DemoCar().status(), store, false)).toBe("Car offline");
    expect(driveBlocked(new DemoCar().status(), store, true)).toBe("Start the stack first");
    expect(driveBlocked(running().status(), store, true)).toBe("");
    const car = running();
    car.driveMode = "gap_follow";
    expect(driveBlocked(car.status(), store, true)).toBe("gap_follow is running");
  });
  it("blocks every other card while a drive runs or starts, app or terminal", () => {
    const store = new OpsStore();
    const car = running();
    car.driveMode = "gap_follow";
    expect(driveBlocked(car.status(), store, true)).toBe("gap_follow is running");
    const starting = new OpsStore();
    starting.begin({ kind: "drive-start", target: "pnp" }, never);
    expect(driveBlocked(running().status(), starting, true)).toBe("Another drive is starting");
    const ext = running().status();
    ext.drive.external = [{ pid: 42, mode: "tracker", command: "ros2 launch" }];
    expect(driveBlocked(ext, new OpsStore(), true)).toBe("tracker is running from a terminal");
  });
  it("blocks while the stack is starting or stopping", () => {
    const a = new OpsStore();
    a.begin({ kind: "stack-start" }, never);
    expect(driveBlocked(new DemoCar().status(), a, true)).toBe("Stack starting");
    const b = new OpsStore();
    b.begin({ kind: "stack-stop" }, never);
    expect(driveBlocked(running().status(), b, true)).toBe("Stack stopping");
  });
});

describe("pills", () => {
  it("ready, ready with warnings, and cannot drive", () => {
    expect(readyPill(null).text).toBe("Checking");
    expect(readyPill(running().status())).toMatchObject({ level: "green", text: "Ready" }); // optional cameras off
    const low = running();
    low.lowBattery = true;
    expect(readyPill(low.status())).toMatchObject({ level: "amber", text: "Ready, 1 warning" });
    const stopped = readyPill(new DemoCar().status());
    expect(stopped).toMatchObject({ level: "red", text: "Cannot drive" });
    expect(stopped.title).toContain("Stack container");
  });
  it("recording shows the size and the rate", () => {
    const car = running();
    car.bags = [{ name: "run_x", size_mb: 3200, mtime: 0, active: true, growth_mb_s: 0.52 }];
    expect(recordingPill(car.bags, car.status()).text).toBe("REC 3.2 GB +0.52 MB/s");
    expect(recordingPill([], new DemoCar().status()).text).toBe("Not recording");
  });
  it("the battery pill greys out when the reading is stale", () => {
    const fresh = batteryPill({ value: 11.8, ageS: 0.2, stale: false }, 3);
    expect(fresh).toMatchObject({ level: "green", text: "11.8 V" });
    expect(batteryPill({ value: 10.9, ageS: 0, stale: false }, 3).text).toBe("10.9 V Low");
    const stale = batteryPill({ value: 11.8, ageS: 30, stale: true }, 3);
    expect(stale.level).toBe("neutral");
    expect(stale.text).toBe("11.8 V (30 s ago)");
    expect(batteryPill({ value: null, ageS: null, stale: true }, 3).text).toBe("No battery data");
    expect(batteryPill({ value: 10.2, ageS: 0, stale: false }, 3).level).toBe("red");
  });
  it("the connection pill: agent down means reconnecting; a down ROS link only counts with the stack up", () => {
    expect(connectionState(false, false, true)).toBe("reconnecting");
    expect(connectionState(true, true, true)).toBe("connected");
    expect(connectionState(true, false, true)).toBe("live-down");
    expect(connectionState(true, false, false)).toBe("connected");
  });
});

describe("warn, do not block", () => {
  const withCheck = (id: string, level: "amber" | "red") => {
    const s = running().status();
    s.checks.checks = s.checks.checks.map((c) => (c.id === id ? { ...c, level } : c));
    return s;
  };
  it("only a required, hard, red check blocks", () => {
    expect(readiness(running().status()).state).toBe("ready");
    for (const id of ["battery", "lidar", "vesc", "safety"]) {
      expect(readiness(withCheck(id, "red")).state).toBe("warnings");
    }
    expect(readiness(withCheck("disk", "amber")).state).toBe("warnings");
    for (const id of ["stack", "recorder", "disk"]) expect(readiness(withCheck(id, "red")).state).toBe("blocked");
  });
  it("knows the hard checks of an older agent that does not say", () => {
    const s = withCheck("recorder", "red");
    s.checks.checks = s.checks.checks.map(({ hard: _, ...c }) => c);
    expect(readiness(s).blocks.map((c) => c.id)).toEqual(["recorder"]);
  });
  it("says a low battery in plain words", () => {
    const car = running();
    car.lowBattery = true;
    expect(cautionText(readiness(car.status()).warnings[0])).toBe("Battery low: 10.9 V, 3.63 V per cell");
  });
});

describe("quiet startup", () => {
  const off = () => new DemoCar().status();
  const half = () => {
    const car = running();
    car.nodesUp = false;
    return car.status();
  };
  it("is quiet while the app's own operation runs", () => {
    expect(new StartupTracker().quiet(0, true)).toBe(true);
  });
  it("is quiet for the first seconds of a stack that came up by itself", () => {
    const t = new StartupTracker();
    t.update(off(), 0);
    t.update(half(), 1000);
    expect(t.quiet(1000 + SETTLE_MS - 1, false)).toBe(true);
    expect(t.quiet(1000 + SETTLE_MS, false)).toBe(false);
  });
  it("is not quiet for a stack that was already up, unless the car just booted", () => {
    const t = new StartupTracker();
    t.update({ ...half(), uptime_s: 5000 }, 0);
    expect(t.quiet(1, false)).toBe(false);
    const booted = new StartupTracker();
    booted.update({ ...half(), uptime_s: 30 }, 0);
    expect(booted.quiet(1, false)).toBe(true);
  });
  it("ends as soon as everything is green", () => {
    const t = new StartupTracker();
    t.update(off(), 0);
    t.update(half(), 1);
    t.update(running().status(), 2);
    expect(t.quiet(3, false)).toBe(false);
  });
});

describe("keyboard", () => {
  it("Esc stops, Cmd or Ctrl 1 to 5 change tab", () => {
    expect(keyAction({ key: "Escape" })).toEqual({ kind: "stop" });
    expect(keyAction({ key: "1", metaKey: true })).toEqual({ kind: "tab", index: 0 });
    expect(keyAction({ key: "5", ctrlKey: true })).toEqual({ kind: "tab", index: 4 });
    expect(keyAction({ key: "6", ctrlKey: true })).toBeNull();
    expect(keyAction({ key: "1" })).toBeNull();
    expect(keyAction({ key: "1", metaKey: true, shiftKey: true })).toBeNull();
    expect(keyAction({ key: "Escape", repeat: true })).toBeNull();
  });
});
