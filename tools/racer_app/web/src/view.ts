// Pure view helpers: what each card and pill shows, derived from the agent's status, the live
// ROS values and the in-flight operations. No DOM here, so view.test.ts covers it.

import type { BagInfo, Check, Status } from "./api";
import { batteryReading, DEFAULT_BATTERY, fmtBagSize, fmtGrowth, type Level } from "./model";
import type { Op, OpsStore } from "./ops";

// -- stale values -------------------------------------------------------------------------------

export const STALE_MS = 2500;

export interface Freshness<T> {
  value: T | null;
  /** Seconds since it arrived, null if it never has. */
  ageS: number | null;
  stale: boolean;
}

/** The last value with its age. Stale values are kept (greyed out), not blanked. */
export function freshness<T>(s: { value: T; at: number } | null, now: number, staleMs = STALE_MS): Freshness<T> {
  if (!s) return { value: null, ageS: null, stale: true };
  const ageMs = Math.max(0, now - s.at);
  return { value: s.value, ageS: ageMs / 1000, stale: ageMs >= staleMs };
}

/** "3 s ago", "2 min ago", "no data". */
export function ageLabel(ageS: number | null): string {
  if (ageS === null) return "no data";
  if (ageS < 1.5) return "live";
  if (ageS < 60) return `${Math.round(ageS)} s ago`;
  if (ageS < 3600) return `${Math.round(ageS / 60)} min ago`;
  return `${Math.round(ageS / 3600)} h ago`;
}

// -- services (stack, cameras, perception) -----------------------------------------------------

export type ServiceState = "off" | "starting" | "on" | "stopping";

/**
 * The state to show: an in-flight start or stop wins over the polled value (that is the
 * optimistic update), and the poll takes over the moment the operation is done.
 */
export function serviceState(running: boolean, store: OpsStore, startKinds: Op["kind"][], stopKinds: Op["kind"][]): ServiceState {
  if (store.activeOf(...stopKinds)) return "stopping";
  if (store.activeOf(...startKinds)) return "starting";
  return running ? "on" : "off";
}

export function stackState(status: Status | null, store: OpsStore): ServiceState | "restarting" {
  if (store.activeOf("stack-restart")) return "restarting";
  return serviceState(status?.stack.running ?? false, store, ["stack-start"], ["stack-stop"]);
}

export interface DriveView {
  state: "idle" | "starting" | "running" | "stopping";
  /** The mode that is running, or being started. */
  mode: string | null;
}

export function driveState(status: Status | null, store: OpsStore): DriveView {
  const starting = store.activeOf("drive-start");
  const stopping = store.activeOf("stop-all");
  const running = status?.drive.mode ?? null;
  if (stopping && (running || starting)) return { state: "stopping", mode: running ?? starting?.target ?? null };
  if (starting && !running) return { state: "starting", mode: starting.target ?? null };
  if (running) return { state: "running", mode: running };
  return { state: "idle", mode: null };
}

/**
 * Is a run active: a drive starting, running or stopping, or one started from a terminal. The Live
 * tab's camera preview is unsubscribed while this holds (PLAN_PNP P2).
 */
export function runActive(status: Status | null, store: OpsStore): boolean {
  return driveState(status, store).state !== "idle" || (status?.drive.external?.length ?? 0) > 0;
}

/** Does a running mode (for example "park" or "gap_follow") belong to this card? */
export function modeMatches(running: string | null, card: string): boolean {
  return !!running && (running === card || running.startsWith(card));
}

/**
 * Why a drive card cannot start right now, in a few words, or "" when it can. Only the car's
 * state is looked at here; checks that block are `readiness`, and cautions never block.
 */
export function driveBlocked(status: Status | null, store: OpsStore, agentUp: boolean): string {
  if (!agentUp) return "Car offline";
  if (!status) return "Loading";
  const stack = stackState(status, store);
  if (stack === "starting" || stack === "restarting") return "Stack starting";
  if (stack === "stopping") return "Stack stopping";
  if (stack !== "on") return "Start the stack first";
  const d = driveState(status, store);
  if (d.state === "starting") return "Another drive is starting";
  if (d.state === "stopping") return "Stopping";
  if (d.state === "running") return `${d.mode} is running`;
  const ext = status.drive.external ?? [];
  if (ext.length) return `${ext[0].mode} is running from a terminal`;
  return "";
}

// -- warn, do not block --------------------------------------------------------------------------

export interface Readiness {
  state: "ready" | "warnings" | "blocked";
  /** Required, hard and red: the drive cannot start (the agent refuses it too). */
  blocks: Check[];
  /** Required and not green otherwise: shown, logged by the agent, never blocking. */
  warnings: Check[];
}

/** An older agent does not say which checks are hard; these are the ones it never lets past. */
const HARD_IDS = ["stack", "recorder", "disk"];

export function readiness(status: Status): Readiness {
  const bad = status.checks.checks.filter((c) => c.required && c.level !== "green");
  const blocks = bad.filter((c) => (c.hard ?? HARD_IDS.includes(c.id)) && c.level === "red");
  const warnings = bad.filter((c) => !blocks.includes(c));
  return { state: blocks.length ? "blocked" : warnings.length ? "warnings" : "ready", blocks, warnings };
}

/** A check in plain words, for example "Battery low: 10.9 V, 3.63 V per cell". */
export function cautionText(c: Check): string {
  if (c.id === "battery") {
    const volts = /([\d.]+) V read/.exec(c.detail);
    const cell = /([\d.]+) V per cell/.exec(c.detail);
    if (volts && cell && !c.detail.includes("above a full cell")) {
      return `Battery ${c.level === "red" ? "very low" : "low"}: ${Number(volts[1]).toFixed(1)} V, ${cell[1]} V per cell`;
    }
  }
  return `${c.label}: ${c.detail}`;
}

/** What to do about a check that blocks. */
export function blockFix(c: Check): string {
  if (c.id === "stack") return "Press Start car.";
  if (c.id === "recorder") return "Stop car, then Start car.";
  if (c.id === "disk") return "Delete old runs in the Runs tab.";
  return "See System, Health.";
}

export function warningsText(n: number): string {
  return `Ready, ${n} warning${n === 1 ? "" : "s"}`;
}

// -- pills -------------------------------------------------------------------------------------

export interface PillView {
  level: Level | "neutral" | "busy";
  text: string;
  title?: string;
}

export function readyPill(status: Status | null): PillView {
  if (!status) return { level: "neutral", text: "Checking" };
  const r = readiness(status);
  if (r.state === "ready") return { level: "green", text: "Ready" };
  if (r.state === "warnings") {
    return { level: "amber", text: warningsText(r.warnings.length), title: r.warnings.map(cautionText).join("; ") };
  }
  return { level: "red", text: "Cannot drive", title: r.blocks.map(cautionText).join("; ") };
}

export function recordingPill(bags: BagInfo[], status: Status | null, quiet = false): PillView {
  const bag = bags.find((b) => b.active);
  if (!bag) {
    if (status?.stack.running && !status.stack.recorder) {
      return quiet ? { level: "neutral", text: "Not recording yet" } : { level: "red", text: "Not recording" };
    }
    return { level: "neutral", text: "Not recording" };
  }
  return {
    level: "red",
    text: `REC ${fmtBagSize(bag.size_mb)} ${fmtGrowth(bag.growth_mb_s)}`,
    title: bag.name,
  };
}

/** The word next to a voltage that is not fine, or "". */
export function batteryWord(level: Level): string {
  return level === "red" ? "Very low" : level === "amber" ? "Low" : "";
}

export function batteryPill(volts: Freshness<number>, cells: number): PillView {
  if (volts.value === null) return { level: "neutral", text: "No battery data" };
  const b = batteryReading(volts.value, { ...DEFAULT_BATTERY, cells });
  const word = batteryWord(b.level);
  return {
    level: volts.stale ? "neutral" : b.level,
    text: `${volts.value.toFixed(1)} V${word ? ` ${word}` : ""}${volts.stale ? ` (${ageLabel(volts.ageS)})` : ""}`,
    title: b.perCell === null ? undefined : `${b.perCell.toFixed(2)} V per cell`,
  };
}

// -- quiet startup -------------------------------------------------------------------------------

/** How long the sensors get after the nodes or the stack come up before red means a fault. */
export const SETTLE_MS = 15_000;
/** A Jetson that booted this recently may still be starting its own stack. */
const BOOT_S = 90;

/**
 * Says when red checks are only a stack starting (or stopping): while the app's own operation is
 * in flight, and for the first seconds of a stack that came up by itself (autostart, terminal).
 */
export class StartupTracker {
  private since: number | null = null;
  private was: boolean | null = null;

  update(status: Status, now: number): void {
    const up = status.stack.running;
    const fresh = this.was === false || (this.was === null && (status.uptime_s ?? Infinity) < BOOT_S);
    if (!up) this.since = null;
    else if (fresh) this.since = now;
    this.was = up;
    if (up && readiness(status).state === "ready") this.since = null;
  }

  /** The app's own start finished: nothing more to wait for. */
  settle(): void {
    this.since = null;
  }

  quiet(now: number, opActive: boolean): boolean {
    return opActive || (this.since !== null && now - this.since < SETTLE_MS);
  }
}

// -- keyboard ------------------------------------------------------------------------------------

export type KeyAction = { kind: "stop" } | { kind: "tab"; index: number } | null;

/** Esc stops (even while typing); Cmd or Ctrl with 1 to `tabs` picks a tab. */
export function keyAction(
  e: { key: string; metaKey?: boolean; ctrlKey?: boolean; altKey?: boolean; shiftKey?: boolean; repeat?: boolean },
  tabs = 5,
): KeyAction {
  if (e.repeat) return null;
  if (e.key === "Escape") return { kind: "stop" };
  if (!(e.metaKey || e.ctrlKey) || e.altKey || e.shiftKey) return null;
  const n = Number(e.key);
  return Number.isInteger(n) && n >= 1 && n <= tabs ? { kind: "tab", index: n - 1 } : null;
}

export type ConnLabel = "connected" | "reconnecting" | "live-down";

/** The ROS link only counts once the stack is up: with the stack off it is meant to be down. */
export function connectionState(agentUp: boolean, linkUp: boolean, stackRunning: boolean): ConnLabel {
  if (!agentUp) return "reconnecting";
  return linkUp || !stackRunning ? "connected" : "live-down";
}

export function elapsedLabel(ms: number): string {
  const s = Math.max(0, Math.round(ms / 1000));
  if (s < 60) return `${s} s`;
  return `${Math.floor(s / 60)} min ${String(s % 60).padStart(2, "0")} s`;
}

const MODE_NAMES: Record<string, string> = {
  gap_follow: "Gap follow",
  pnp: "ML driver",
  tracker: "Racer",
  ml_policy: "ML policy",
  wall_follow: "Wall follow",
  track_follow: "Track follow",
  park: "Park",
  spiderbot: "Spiderbot",
};

/** "gap_follow:lane-2026-10-25 (started from a terminal)" becomes "Gap follow". */
export function modeLabel(mode: string): string {
  const base = mode.replace(/ \(started from a terminal\)$/, "").split(":")[0];
  return MODE_NAMES[base] ?? base;
}
