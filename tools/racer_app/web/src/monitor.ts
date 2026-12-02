// The Plug-and-Play monitor (PLAN_PNP P1/P2): racer_tools' pnp_monitor_node publishes one JSON
// std_msgs/String on /pnp/monitor at 5 Hz. This parses it and turns it into the Live tab's status
// strip. A view only: nothing here is on the command path.

export const MONITOR_TOPIC = "/pnp/monitor";
export const MONITOR_SCHEMA = "pnp-monitor/1";

type Obj = Record<string, unknown>;

/** The snapshot as published (pnp_monitor.py `Monitor.snapshot`); every layer may be empty. */
export interface PnpMonitor {
  planner: Obj;
  timing: Obj;
  perception: Obj;
  laps: Obj;
  guidance: Obj;
  counter: Obj;
  safety: { engages: Record<string, number>; last: Obj | null };
  stale: string[];
}

const isObj = (x: unknown): x is Obj => typeof x === "object" && x !== null && !Array.isArray(x);
const obj = (x: unknown): Obj => (isObj(x) ? x : {});
const num = (x: unknown): number | null => (typeof x === "number" && Number.isFinite(x) ? x : null);
const str = (x: unknown): string | null => (typeof x === "string" && x !== "" ? x : null);

/** Parse the String payload of /pnp/monitor; null for anything that is not a monitor snapshot. */
export function parseMonitor(text: string): PnpMonitor | null {
  let raw: unknown;
  try {
    raw = JSON.parse(text);
  } catch {
    return null;
  }
  if (!isObj(raw) || raw.schema !== MONITOR_SCHEMA) return null;
  const safety = obj(raw.safety);
  const engages: Record<string, number> = {};
  for (const [k, v] of Object.entries(obj(safety.engages))) {
    const n = num(v);
    if (n !== null) engages[k] = n;
  }
  return {
    planner: obj(raw.planner),
    timing: obj(raw.timing),
    perception: obj(raw.perception),
    laps: obj(raw.laps),
    guidance: obj(raw.guidance),
    counter: obj(raw.counter),
    safety: { engages, last: isObj(safety.last) ? safety.last : null },
    stale: Array.isArray(raw.stale) ? raw.stale.filter((s): s is string => typeof s === "string") : [],
  };
}

export type StripLevel = "ok" | "amber" | "red" | "off";

export interface StripItem {
  label: string;
  value: string;
  level: StripLevel;
}

const f = (x: unknown, nd = 2): string => {
  const n = num(x);
  return n === null ? "-" : n.toFixed(nd);
};

const STATE_RED = new Set(["BLOCKED", "FAULT"]);

/**
 * The strip, one item per layer, in the order the driver runs: planner state, speed, limiter,
 * solve time, track, perception, laps, counter, safety, and the inputs the monitor calls stale.
 * A layer that never reported reads "-" and is greyed out.
 */
export function monitorStrip(m: PnpMonitor): StripItem[] {
  const p = m.planner;
  const stale = new Set(m.stale);
  const lvl = (layer: string, level: StripLevel = "ok"): StripLevel => (stale.has(layer) ? "off" : level);
  const state = str(p.state);
  const reason = str(p.block_reason);
  const stateText = state === null ? "-" : state === "BLOCKED" && reason ? `BLOCKED (${reason})` : state;
  const stateLevel: StripLevel = state === null ? "off" : STATE_RED.has(state) ? "red" : state === "DRIVING" ? "ok" : "amber";
  const blocked = num(p.blocked_ticks_1s) ?? 0;
  const solveMax = num(p.solve_ms_max_1s);

  const la = m.laps;
  const lapParts: string[] = [];
  if (la.lap !== undefined && la.lap !== null) lapParts.push(`lap ${String(la.lap)}`);
  if (str(la.mode)) lapParts.push(String(la.mode));
  if (num(la.v_cap_mps) !== null) lapParts.push(`cap ${f(la.v_cap_mps)}`);
  const resets = num(la.resets) ?? 0;
  const missed = num(la.missed_gates) ?? 0;
  if (lapParts.length) lapParts.push(`resets ${resets}`, `missed ${missed}`);

  const c = m.counter;
  // PLAN_PNP P5: laps the counter placed by odometry (no crossing in its window); two in a row warn
  const counterMissed = num(c.missed_laps) ?? 0;
  const counterStreak = num(c.missed_streak) ?? 0;
  const counterText =
    num(c.laps) === null
      ? "-"
      : `${String(c.laps)} laps, sim ${f(c.similarity)}` +
        (counterMissed > 0 ? `, missed ${counterMissed}` : "") +
        (counterStreak >= 2 ? ` (${counterStreak} in a row)` : "");
  const counterLevel: StripLevel = counterStreak >= 2 ? "red" : counterMissed > 0 ? "amber" : "ok";

  const pe = m.perception;
  const peText = str(pe.backend) === null ? "-" : `${String(pe.backend)} ${f(pe.latency_ms_p50, 1)} ms`;

  const engages = Object.entries(m.safety.engages);
  const engageTotal = engages.reduce((a, [, n]) => a + n, 0);
  const safetyText = engages.length ? engages.map(([k, n]) => `${k} ${n}`).join(", ") : "none";

  return [
    { label: "Planner", value: stateText, level: lvl("planner", stateLevel) },
    { label: "Speed / cap / cmd", value: `${f(p.speed_mps)} / ${f(p.cap_mps)} / ${f(p.cmd_mps)}`, level: lvl("planner") },
    { label: "Limiter", value: str(m.timing.limiter) ?? "-", level: lvl("timing") },
    {
      label: "Solve",
      value: `${f(p.solve_ms, 1)} / ${solveMax === null ? "-" : solveMax.toFixed(1)} ms`,
      level: lvl("planner"),
    },
    { label: "Blocked 1 s", value: String(blocked), level: lvl("planner", blocked > 0 ? "red" : "ok") },
    { label: "Track", value: `conf ${f(p.track_conf)}, age ${f(p.track_age_s)} s`, level: lvl("planner") },
    { label: "Perception", value: peText, level: lvl("perception") },
    { label: "Laps", value: lapParts.length ? lapParts.join(", ") : "-", level: lvl("laps", resets > 0 || missed > 0 ? "amber" : "ok") },
    { label: "Counter", value: counterText, level: lvl("counter", counterLevel) },
    { label: "Safety", value: safetyText, level: engageTotal > 0 ? "amber" : "ok" },
    { label: "Stale", value: m.stale.length ? m.stale.join(", ") : "none", level: m.stale.length ? "amber" : "ok" },
  ];
}
