import { describe, expect, it, vi } from "vitest";
import { ApiError } from "./api";
import { DemoCar } from "./demoAgent";
import {
  doneText,
  OpsStore,
  opSteps,
  recordDuration,
  STOP_UNCONFIRMED_MS,
  stopPhase,
  TIMEOUT_MS,
  usualSeconds,
  type Snapshot,
} from "./ops";
import { SETTLE_MS } from "./view";

function setup() {
  let now = 1_000_000;
  const store = new OpsStore(() => now, 6000);
  const car = new DemoCar(() => now);
  let seq = 0;
  const snap = (over: Partial<Snapshot> = {}): Snapshot => ({
    status: car.status(),
    linkConnected: car.rosUp(),
    bags: [],
    seq: ++seq,
    ...over,
  });
  const advance = (ms: number) => (now += ms);
  const flush = () => new Promise((r) => setTimeout(r, 0));
  return { store, car, snap, advance, flush, clock: () => now };
}

const states = (steps: { state: string }[]) => steps.map((s) => s.state);

describe("optimistic start: requested -> container -> nodes -> recorder -> ready", () => {
  it("shows the target at once, then follows the status, then confirms", async () => {
    const t = setup();
    const op = t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }))!;
    expect(op.phase).toBe("requesting");
    expect(t.store.activeOf("stack-start")).toBeDefined();
    // nothing is up yet: only "requested" is done, "container up" is the active step
    expect(states(opSteps(op, t.snap()))).toEqual(["done", "active", "todo", "todo", "todo"]);

    await t.flush();
    expect(t.store.all()[0].phase).toBe("waiting");

    t.car.containerUp = true;
    t.store.tick(t.snap());
    expect(states(opSteps(t.store.all()[0], t.snap()))).toEqual(["done", "done", "active", "todo", "todo"]);

    t.car.nodesUp = true;
    t.store.tick(t.snap());
    t.car.recorderUp = true;
    expect(t.store.all()[0].phase).toBe("waiting");
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("confirmed");
    expect(states(opSteps(t.store.all()[0], t.snap()))).toEqual(["done", "done", "done", "done", "done"]);
    expect(t.store.active()).toHaveLength(0);
  });

  it("does not confirm on the request reply alone: only the status can confirm", async () => {
    const t = setup();
    t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("waiting");
  });

  it("a refused request fails at once with the agent's reason and sends nothing twice", async () => {
    const t = setup();
    const request = vi.fn(() => Promise.reject(new ApiError("VESC port busy", 500, null)));
    t.store.begin({ kind: "stack-start" }, request);
    expect(t.store.begin({ kind: "stack-start" }, request)).toBeNull(); // double click
    await t.flush();
    expect(request).toHaveBeenCalledTimes(1);
    const op = t.store.all()[0];
    expect(op.phase).toBe("failed");
    expect(op.error).toBe("VESC port busy");
    expect(t.store.active()).toHaveLength(0);
    // failures stay until dismissed, even long after
    t.advance(10 * 60_000);
    t.store.tick(t.snap());
    expect(t.store.all()).toHaveLength(1);
    t.store.dismiss(op.id);
    expect(t.store.all()).toHaveLength(0);
  });

  it("times out when the target is not reached, naming the first unmet step", async () => {
    const t = setup();
    t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.car.containerUp = true; // container comes up, the nodes never do
    t.store.tick(t.snap());
    t.advance(TIMEOUT_MS["stack-start"] + 1);
    t.store.tick(t.snap());
    const op = t.store.all()[0];
    expect(op.phase).toBe("timeout");
    expect(op.error).toContain("nodes up");
    expect(states(opSteps(op, t.snap()))).toEqual(["done", "done", "failed", "todo", "todo"]);
  });

  it("a low battery never fails the start: confirmed, with warnings", async () => {
    const t = setup();
    t.car.lowBattery = true;
    t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.tick(t.snap());
    const op = t.store.all()[0];
    expect(op.phase).toBe("confirmed");
    expect(op.warned).toBe(true);
    expect(doneText("stack-start", op.warned)).toBe("Car ready, with warnings");
    expect(doneText("stack-start", false)).toBe("Car ready");
  });

  it("waits for a silent LiDAR or VESC, but only for the settle time", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    const silent = () => {
      const s = t.car.status();
      s.checks.checks = s.checks.checks.map((c) => (c.id === "vesc" ? { ...c, level: "red" as const } : c));
      return t.snap({ status: s });
    };
    t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(silent());
    t.advance(SETTLE_MS - 1);
    t.store.tick(silent());
    expect(t.store.all()[0].phase).toBe("waiting");
    t.advance(1);
    t.store.tick(silent());
    expect(t.store.all()[0]).toMatchObject({ phase: "confirmed", warned: true });
  });

  it("is not ready while something hard is red", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    const full = () => {
      const s = t.car.status();
      s.checks.checks = s.checks.checks.map((c) => (c.id === "disk" ? { ...c, level: "red" as const } : c));
      return t.snap({ status: s });
    };
    t.store.begin({ kind: "stack-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(full());
    t.advance(TIMEOUT_MS["stack-start"] + 1);
    t.store.tick(full());
    expect(t.store.all()[0].phase).toBe("timeout");
    expect(t.store.all()[0].error).toContain("Blocked: Disk space");
  });

  it("times out with a plain message when the car never answers", async () => {
    const t = setup();
    t.store.begin({ kind: "stack-start" }, () => new Promise(() => undefined));
    t.advance(TIMEOUT_MS["stack-start"] + 1);
    t.store.tick({ status: null, linkConnected: false, bags: [] });
    expect(t.store.all()[0].phase).toBe("timeout");
    expect(t.store.all()[0].error).toContain("No status from the car");
  });

  it("drops a confirmed operation after it has been shown for a while", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.begin({ kind: "cameras-start" }, () => Promise.resolve({ ok: true }));
    t.car.cameras = true;
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("confirmed");
    t.advance(7000);
    t.store.tick(t.snap());
    expect(t.store.all()).toHaveLength(0);
  });
});

describe("optimistic stop: closing the bag", () => {
  it("stays in flight while the container is up, confirms when the car reports it down", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.begin({ kind: "stack-stop" }, () => new Promise(() => undefined));
    t.store.tick(t.snap());
    expect(states(opSteps(t.store.all()[0], t.snap()))).toEqual(["done", "active", "todo"]);
    t.advance(120_000); // a big bag takes minutes: not a failure
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("requesting");
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = false;
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("confirmed");
  });

  it("has a timeout longer than the agent's own SIGINT wait", () => {
    expect(TIMEOUT_MS["stack-stop"]).toBeGreaterThan(600_000);
  });
});

describe("restart waits for a poll made after the reply", () => {
  it("does not confirm on the old running status", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.begin({ kind: "stack-restart" }, () => Promise.resolve({ ok: true }));
    t.store.tick(t.snap({ seq: 5 })); // polls before the reply still show the old stack
    await t.flush();
    expect(t.store.all()[0].ackSeq).toBe(5);
    t.store.tick(t.snap({ seq: 6 })); // may have been in flight when the reply came
    expect(t.store.all()[0].phase).toBe("waiting");
    t.store.tick(t.snap({ seq: 7 }));
    expect(t.store.all()[0].phase).toBe("confirmed");
  });

  it("confirms as soon as the old container is seen going down and the new one up", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.begin({ kind: "stack-restart" }, () => new Promise(() => undefined));
    t.car.containerUp = false;
    t.store.tick(t.snap());
    expect(t.store.all()[0].sawDown).toBe(true);
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("confirmed");
  });
});

describe("drives and STOP ALL", () => {
  it("a drive start confirms when the status reports that mode", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.store.begin({ kind: "drive-start", target: "gap_follow" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("waiting");
    t.car.driveMode = "gap_follow";
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("confirmed");
  });

  it("a different running mode does not confirm it", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.car.driveMode = "wall_follow";
    t.store.begin({ kind: "drive-start", target: "gap_follow" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(t.snap());
    expect(t.store.all()[0].phase).toBe("waiting");
  });

  it("STOP ALL confirms only on a status asked for after the reply that shows nothing driving", async () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.car.driveMode = null;
    const before = t.clock();
    t.advance(10);
    t.store.begin({ kind: "stop-all" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    t.store.tick(t.snap({ polledAt: before })); // asked before the reply: says nothing
    expect(t.store.all()[0].phase).toBe("waiting");
    t.car.driveMode = "gap_follow";
    t.store.tick(t.snap({ polledAt: t.clock() }));
    expect(t.store.all()[0].phase).toBe("waiting");
    t.car.driveMode = null;
    t.store.tick(t.snap({ polledAt: t.clock() }));
    expect(t.store.all()[0].phase).toBe("confirmed");
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("stopped");
  });

  it("STOP without a reply yet is confirmed by two statuses in a row, not by one", () => {
    const t = setup();
    t.car.containerUp = t.car.nodesUp = t.car.recorderUp = true;
    t.car.driveMode = null;
    t.store.begin({ kind: "stop-all" }, () => new Promise(() => undefined));
    t.advance(1000);
    const first = t.snap({ polledAt: t.clock() });
    t.store.tick(first);
    t.store.tick(first); // the watchdog ticks with the same status: still one answer
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("sending");
    t.advance(1000);
    t.car.driveMode = "gap_follow"; // driving after all: start counting again
    t.store.tick(t.snap({ polledAt: t.clock() }));
    t.car.driveMode = null;
    t.advance(1000);
    t.store.tick(t.snap({ polledAt: t.clock() }));
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("sending");
    t.advance(1000);
    t.store.tick(t.snap({ polledAt: t.clock() }));
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("stopped");
  });

  it("STOP during a drive start waits for the reply: the drive may not have appeared yet", () => {
    const t = setup();
    t.car.driveMode = null;
    t.store.begin({ kind: "stop-all", startInFlight: true }, () => new Promise(() => undefined));
    for (let i = 0; i < 3; i++) {
      t.advance(1000);
      t.store.tick(t.snap({ polledAt: t.clock() }));
    }
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("sending");
  });

  it("every STOP press is a new request, even while one is out", () => {
    const t = setup();
    const send = vi.fn(() => new Promise(() => undefined));
    t.store.begin({ kind: "stop-all" }, send);
    t.store.begin({ kind: "stop-all" }, send);
    expect(send).toHaveBeenCalledTimes(2);
    expect(t.store.all()).toHaveLength(1);
  });

  it("the button says sending, then not confirmed, and stopped only when the car says so", async () => {
    const t = setup();
    expect(stopPhase(undefined, 0)).toBe("idle");
    t.store.begin({ kind: "stop-all" }, () => Promise.reject(new Error("cannot reach the car")));
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("sending");
    expect(stopPhase(t.store.all()[0], t.clock() + STOP_UNCONFIRMED_MS)).toBe("unconfirmed");
    await t.flush();
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("unconfirmed");
    t.advance(1000);
    t.store.tick(t.snap({ polledAt: t.clock() })); // the car is back and nothing drives
    expect(stopPhase(t.store.all()[0], t.clock())).toBe("stopped");
  });

  it("whenDone resolves with the finished operation, or null when it was dismissed", async () => {
    const t = setup();
    const a = t.store.begin({ kind: "cameras-start" }, () => Promise.resolve())!;
    const done = t.store.whenDone(a.id);
    t.car.cameras = true;
    t.store.tick(t.snap());
    expect((await done)?.phase).toBe("confirmed");
    const b = t.store.begin({ kind: "drive-start" }, () => new Promise(() => undefined))!;
    const gone = t.store.whenDone(b.id);
    t.store.dismiss(b.id);
    expect(await gone).toBeNull();
  });

  it("remembers the last five durations and gives the middle one", () => {
    let h = {};
    expect(usualSeconds(h, "stack-start")).toBeNull();
    for (const ms of [90_000, 10_000, 12_000, 11_000, 14_000, 13_000]) h = recordDuration(h, "stack-start", ms);
    expect((h as Record<string, number[]>)["stack-start"]).toHaveLength(5);
    expect(usualSeconds(h, "stack-start")).toBe(12);
  });

  it("notifies subscribers on every change", async () => {
    const t = setup();
    const cb = vi.fn();
    t.store.subscribe(cb);
    t.store.begin({ kind: "cameras-start" }, () => Promise.resolve({ ok: true }));
    await t.flush();
    expect(cb).toHaveBeenCalled();
  });
});
