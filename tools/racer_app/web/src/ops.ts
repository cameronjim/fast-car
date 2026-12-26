// Optimistic operations: the UI shows the target state the moment the owner clicks, with a
// timeline of steps, and reconciles it against what the agent's status poll and the ROS link
// actually report. Truth always wins: a step is done only when the status says so, and an
// operation that has not reached its target in time is shown as failed with the first unmet step.
//
// Pure and framework-free (the store takes a clock), so ops.test.ts covers the whole machine.

import type { BagInfo, Status } from "./api";
import { readiness, SETTLE_MS } from "./view";

export type OpKind =
  | "stack-start"
  | "stack-stop"
  | "stack-restart"
  | "cameras-start"
  | "cameras-stop"
  | "perception-start"
  | "perception-stop"
  | "drive-start"
  | "stop-all";

/** requesting: the HTTP call is out. waiting: it was accepted, the status has not caught up. */
export type OpPhase = "requesting" | "waiting" | "confirmed" | "failed" | "timeout";

export interface Snapshot {
  status: Status | null;
  /** The foxglove link to the car is up. */
  linkConnected: boolean;
  bags: BagInfo[];
  /** Counts completed status polls; lets a restart insist on a poll made after its reply. */
  seq?: number;
  /** When the request that produced `status` was sent. */
  polledAt?: number;
}

export interface Op {
  id: number;
  kind: OpKind;
  /** Short title, for example "Starting the stack". */
  title: string;
  /** For drive-start: the mode the status must report. */
  target?: string;
  startedAt: number;
  timeoutMs: number;
  phase: OpPhase;
  /** The HTTP request returned success. */
  acked: boolean;
  /** Restart only: the old container was seen going down. */
  sawDown: boolean;
  /** The poll count when the request returned (restart waits for two more polls). */
  ackSeq?: number;
  error?: string;
  finishedAt?: number;
  /** When the request returned or failed. */
  repliedAt?: number;
  /** Stack start: when the stack, the recorder and the safety node were first all up. */
  nodesUpAt?: number;
  /** Stack start: the sensors have had their time since `nodesUpAt`. */
  settled?: boolean;
  /** Confirmed with checks that are not green. */
  warned?: boolean;
  /** STOP: a drive start was still in flight, so an early "nothing driving" proves nothing. */
  startInFlight?: boolean;
  /** STOP: when the first status saying nothing is driving was asked for. */
  noneAt?: number;
  /** The tab the operation was started from. */
  tab?: string;
}

export type StepState = "done" | "active" | "todo" | "failed";
export interface Step {
  id: string;
  label: string;
  state: StepState;
}

export const TIMEOUT_MS: Record<OpKind, number> = {
  "stack-start": 120_000,
  // The agent waits up to 600 s for the recorder to close the bag, then up to 600 s more.
  "stack-stop": 1_300_000,
  "stack-restart": 1_500_000,
  "cameras-start": 60_000,
  "cameras-stop": 220_000,
  "perception-start": 60_000,
  "perception-stop": 220_000,
  "drive-start": 45_000,
  "stop-all": 20_000,
};

const TITLES: Record<OpKind, string> = {
  "stack-start": "Starting the car",
  "stack-stop": "Stopping the car",
  "stack-restart": "Restarting the car",
  "cameras-start": "Starting cameras",
  "cameras-stop": "Stopping cameras",
  "perception-start": "Starting perception",
  "perception-stop": "Stopping perception",
  "drive-start": "Starting drive",
  "stop-all": "Stopping everything",
};

const DONE: Record<OpKind, string> = {
  "stack-start": "Car ready",
  "stack-stop": "Car stopped, bag closed",
  "stack-restart": "Car ready",
  "cameras-start": "Cameras are on",
  "cameras-stop": "Cameras are off",
  "perception-start": "Perception is on",
  "perception-stop": "Perception is off",
  "drive-start": "Drive is running",
  "stop-all": "Car reports nothing driving",
};

/** The default title of an operation, for example "Starting the stack". */
export function opTitle(kind: OpKind): string {
  return TITLES[kind];
}

/** The toast for a confirmed operation: the car itself reported the target state. */
export function doneText(kind: OpKind, warned = false): string {
  const start = kind === "stack-start" || kind === "stack-restart";
  return start && warned ? `${DONE[kind]}, with warnings` : DONE[kind];
}

// -- what the snapshot says -----------------------------------------------------------------

function safetyGreen(s: Status): boolean {
  return s.checks.checks.find((c) => c.id === "safety")?.level === "green";
}

function nothingDriving(s: Status | null): boolean {
  return !!s && !s.drive.mode && !(s.drive.external?.length ?? 0);
}

function nodesUp(n: Snapshot): boolean {
  return !!n.status?.stack.running && !!n.status.stack.recorder && safetyGreen(n.status);
}

/**
 * The car can drive and the sensors have had their say: nothing hard is red, and the LiDAR and
 * VESC are not red (or had SETTLE_MS since the nodes came up). Battery and amber checks never
 * hold this back.
 */
function carReady(n: Snapshot, op: Op): boolean {
  if (!n.status || !nodesUp(n) || readiness(n.status).state === "blocked") return false;
  const silent = n.status.checks.checks.some((c) => (c.id === "lidar" || c.id === "vesc") && c.level === "red");
  return !silent || !!op.settled;
}

function driveMatches(s: Status, mode: string | undefined): boolean {
  const m = s.drive.mode;
  if (!m) return false;
  return !mode || m === mode || m.startsWith(mode);
}

type StepDef = { id: string; label: string; done: (snap: Snapshot, op: Op) => boolean };

const requested: StepDef = { id: "requested", label: "Requested", done: () => true };

/** A restart is atomic on the agent, so only a poll made after its reply shows the new stack. */
function restartSettled(n: Snapshot, op: Op): boolean {
  return op.sawDown || (op.acked && (n.seq ?? 0) >= (op.ackSeq ?? 0) + 2);
}

function startSteps(): StepDef[] {
  return [
    requested,
    {
      id: "container",
      label: "Container up",
      done: (n, op) => !!n.status?.stack.running && (op.kind !== "stack-restart" || restartSettled(n, op)),
    },
    { id: "nodes", label: "Nodes up", done: (n) => !!n.status && safetyGreen(n.status) },
    { id: "recorder", label: "Recorder up", done: (n) => !!n.status?.stack.recorder },
    { id: "ready", label: "Sensors ready", done: carReady },
  ];
}

const DEFS: Record<OpKind, StepDef[]> = {
  "stack-start": startSteps(),
  "stack-restart": [
    requested,
    { id: "closed", label: "Bag closed", done: (n, op) => restartSettled(n, op) },
    ...startSteps().slice(1),
  ],
  "stack-stop": [
    requested,
    { id: "closing", label: "Closing the bag", done: (n) => !!n.status && !n.status.stack.running },
    { id: "stopped", label: "Stopped", done: (n) => !!n.status && !n.status.stack.running && !n.status.stack.recorder },
  ],
  "cameras-start": [requested, { id: "cameras", label: "Cameras up", done: (n) => !!n.status?.cameras.running }],
  "cameras-stop": [requested, { id: "cameras", label: "Cameras stopped", done: (n) => !!n.status && !n.status.cameras.running }],
  "perception-start": [
    requested,
    { id: "perception", label: "Perception up", done: (n) => !!n.status?.perception.running },
  ],
  "perception-stop": [
    requested,
    { id: "perception", label: "Perception stopped", done: (n) => !!n.status && !n.status.perception.running },
  ],
  "drive-start": [
    requested,
    { id: "accepted", label: "Accepted", done: (n, op) => op.acked || (!!n.status && driveMatches(n.status, op.target)) },
    { id: "running", label: "Running", done: (n, op) => !!n.status && driveMatches(n.status, op.target) },
  ],
  "stop-all": [
    requested,
    {
      id: "stopped",
      label: "Stopped",
      // Only a status asked for after the press can say the car stopped: one asked for after the
      // reply, or two in a row when the reply is slow or lost (the agent waits for the launch to
      // exit before it answers, so a good stop can be visible in the status first).
      done: (n, op) => {
        const asked = n.polledAt ?? -Infinity;
        if (!nothingDriving(n.status) || asked < op.startedAt) return false;
        if (op.repliedAt !== undefined && asked >= op.repliedAt) return true;
        return !op.startInFlight && op.noneAt !== undefined && asked > op.noneAt;
      },
    },
  ],
};

/** The timeline for the view: every step with its state. */
export function opSteps(op: Op, snap: Snapshot): Step[] {
  const defs = DEFS[op.kind];
  const done = defs.map((d) => d.done(snap, op));
  const finished = op.phase === "confirmed";
  const firstUnmet = done.findIndex((d) => !d);
  return defs.map((d, i) => {
    let state: StepState;
    if (finished || done[i]) state = "done";
    else if (i === firstUnmet) state = op.phase === "failed" || op.phase === "timeout" ? "failed" : "active";
    else state = "todo";
    return { id: d.id, label: d.label, state };
  });
}

function reached(op: Op, snap: Snapshot): boolean {
  return DEFS[op.kind].every((d) => d.done(snap, op));
}

function unmetReason(op: Op, snap: Snapshot): string {
  const defs = DEFS[op.kind];
  const unmet = defs.find((d) => !d.done(snap, op));
  const seconds = Math.round(op.timeoutMs / 1000);
  const when = seconds >= 120 ? `${Math.round(seconds / 60)} min` : `${seconds} s`;
  if (!snap.status) return `No status from the car after ${when}.`;
  let tail = "";
  if (unmet?.id === "ready") {
    const bad = readiness(snap.status).blocks.map((c) => c.label);
    if (bad.length) tail = ` Blocked: ${bad.join(", ")}.`;
  }
  return `Not done after ${when}: waiting for "${(unmet?.label ?? "target").toLowerCase()}".${tail}`;
}

// -- the store --------------------------------------------------------------------------------

export interface BeginSpec {
  kind: OpKind;
  title?: string;
  target?: string;
  tab?: string;
  startInFlight?: boolean;
}

export class OpsStore {
  private list: Op[] = [];
  private nextId = 1;
  private lastSeq = 0;
  private listeners = new Set<() => void>();

  constructor(
    private now: () => number = () => Date.now(),
    /** How long a finished operation stays visible before it is dropped. */
    private keepMs = 6000,
  ) {}

  subscribe(cb: () => void): () => void {
    this.listeners.add(cb);
    return () => this.listeners.delete(cb);
  }

  private emit(): void {
    this.listeners.forEach((cb) => cb());
  }

  all(): Op[] {
    return this.list;
  }

  /** Operations still in flight (requesting or waiting). */
  active(): Op[] {
    return this.list.filter((o) => o.phase === "requesting" || o.phase === "waiting");
  }

  activeOf(...kinds: OpKind[]): Op | undefined {
    return this.active().find((o) => kinds.includes(o.kind));
  }

  /** Resolves when the operation is no longer in flight; null if it was dismissed meanwhile. */
  whenDone(id: number): Promise<Op | null> {
    return new Promise((resolve) => {
      let off: (() => void) | undefined;
      const check = () => {
        const op = this.list.find((o) => o.id === id) ?? null;
        if (op && (op.phase === "requesting" || op.phase === "waiting")) return false;
        off?.();
        resolve(op);
        return true;
      };
      if (!check()) off = this.subscribe(check);
    });
  }

  /**
   * Show the target state now and send the request. Returns null (and sends nothing) when the
   * same kind is already in flight, so a double click can never double-send. STOP ALL is the
   * exception: every press replaces the one before it.
   */
  begin(spec: BeginSpec, request: () => Promise<unknown>): Op | null {
    if (spec.kind === "stop-all") this.list = this.list.filter((o) => o.kind !== "stop-all");
    else if (this.activeOf(spec.kind)) return null;
    const op: Op = {
      id: this.nextId++,
      kind: spec.kind,
      title: spec.title ?? TITLES[spec.kind],
      target: spec.target,
      startedAt: this.now(),
      timeoutMs: TIMEOUT_MS[spec.kind],
      phase: "requesting",
      acked: false,
      sawDown: false,
      tab: spec.tab,
      startInFlight: spec.startInFlight,
    };
    // An older finished op of the same kind is replaced by the new one.
    this.list = [...this.list.filter((o) => o.kind !== spec.kind || o.phase === "requesting" || o.phase === "waiting"), op];
    this.emit();
    request().then(
      () => this.ack(op.id),
      (e: unknown) => this.fail(op.id, e instanceof Error ? e.message : String(e)),
    );
    return op;
  }

  private patch(id: number, f: (o: Op) => Op): void {
    let changed = false;
    this.list = this.list.map((o) => {
      if (o.id !== id) return o;
      const n = f(o);
      if (n !== o) changed = true;
      return n;
    });
    if (changed) this.emit();
  }

  private ack(id: number): void {
    const seq = this.lastSeq;
    const repliedAt = this.now();
    this.patch(id, (o) =>
      o.phase === "requesting"
        ? { ...o, acked: true, ackSeq: seq, repliedAt, phase: "waiting" }
        : { ...o, acked: true, ackSeq: seq, repliedAt },
    );
  }

  fail(id: number, message: string): void {
    this.patch(id, (o) =>
      o.phase === "requesting" || o.phase === "waiting"
        ? { ...o, phase: "failed", error: message, finishedAt: this.now(), repliedAt: this.now() }
        : o,
    );
  }

  dismiss(id: number): void {
    const before = this.list.length;
    this.list = this.list.filter((o) => o.id !== id);
    if (this.list.length !== before) this.emit();
  }

  /** Feed a fresh snapshot (status poll or ROS link change): confirm, time out, expire. */
  tick(snap: Snapshot): void {
    const now = this.now();
    this.lastSeq = snap.seq ?? this.lastSeq;
    let changed = false;
    const next: Op[] = [];
    for (const o of this.list) {
      let op = o;
      if (op.phase === "requesting" || op.phase === "waiting") {
        if (op.kind === "stack-restart" && !op.sawDown && snap.status && !snap.status.stack.running) {
          op = { ...op, sawDown: true };
        }
        if (op.kind === "stack-start" || op.kind === "stack-restart") {
          if (op.nodesUpAt === undefined && nodesUp(snap) && (op.kind === "stack-start" || restartSettled(snap, op))) {
            op = { ...op, nodesUpAt: now };
          }
          if (!op.settled && op.nodesUpAt !== undefined && now - op.nodesUpAt >= SETTLE_MS) op = { ...op, settled: true };
        }
        if (reached(op, snap)) {
          const warned = !!snap.status && readiness(snap.status).warnings.length > 0;
          op = { ...op, phase: "confirmed", finishedAt: now, warned };
        } else if (now - op.startedAt > op.timeoutMs) {
          op = { ...op, phase: "timeout", error: unmetReason(op, snap), finishedAt: now };
        }
      } else if (op.kind === "stop-all" && op.phase !== "confirmed" && reached(op, snap)) {
        // a STOP that was not confirmed in time, and the car now says nothing is driving
        op = { ...op, phase: "confirmed", finishedAt: now, error: undefined };
      } else if (op.phase === "confirmed" && op.finishedAt !== undefined && now - op.finishedAt > this.keepMs) {
        changed = true;
        continue; // drop it; failures stay until dismissed
      }
      if (op.kind === "stop-all" && op.phase !== "confirmed") {
        const none = nothingDriving(snap.status) && (snap.polledAt ?? -Infinity) >= op.startedAt;
        const noneAt = none ? (op.noneAt ?? snap.polledAt) : undefined;
        if (noneAt !== op.noneAt) op = { ...op, noneAt };
      }
      if (op !== o) changed = true;
      next.push(op);
    }
    if (changed) {
      this.list = next;
      this.emit();
    }
  }
}

// -- the STOP button --------------------------------------------------------------------------

export type StopPhase = "idle" | "sending" | "sent" | "stopped" | "unconfirmed";
/** After this long without the car's confirmation the button says to use the radio kill. */
export const STOP_UNCONFIRMED_MS = 6_000;

export function stopPhase(op: Op | undefined, now: number): StopPhase {
  if (!op) return "idle";
  if (op.phase === "confirmed") return "stopped";
  if (op.phase === "failed" || op.phase === "timeout") return "unconfirmed";
  return now - op.startedAt >= STOP_UNCONFIRMED_MS ? "unconfirmed" : "sending";
}

// -- how long things usually take --------------------------------------------------------------

/** The last few durations in ms per operation kind, kept on this device. */
export type DurationHistory = Partial<Record<OpKind, number[]>>;
const KEEP = 5;
const DURATIONS_KEY = "racer-op-durations";

export function recordDuration(h: DurationHistory, kind: OpKind, ms: number): DurationHistory {
  return { ...h, [kind]: [...(h[kind] ?? []), Math.round(ms)].slice(-KEEP) };
}

/** The median of the last durations in whole seconds, or null before the first one. */
export function usualSeconds(h: DurationHistory, kind: OpKind): number | null {
  const list = [...(h[kind] ?? [])].sort((a, b) => a - b);
  if (!list.length) return null;
  return Math.max(1, Math.round(list[Math.floor(list.length / 2)] / 1000));
}

export function loadDurations(): DurationHistory {
  try {
    const raw: unknown = JSON.parse(localStorage.getItem(DURATIONS_KEY) ?? "{}");
    const out: DurationHistory = {};
    for (const [k, v] of Object.entries(raw as Record<string, unknown>)) {
      if (Array.isArray(v)) out[k as OpKind] = v.filter((n): n is number => Number.isFinite(n));
    }
    return out;
  } catch {
    return {};
  }
}

export function saveDurations(h: DurationHistory): void {
  try {
    localStorage.setItem(DURATIONS_KEY, JSON.stringify(h));
  } catch {
    /* no storage: the usual time is just not shown next launch */
  }
}
