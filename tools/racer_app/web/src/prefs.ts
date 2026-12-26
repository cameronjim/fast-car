// The saved drive settings (Tune tab) and what the Drive buttons send from them, worked out in
// one place so it can be tested. The agent checks every value again on save and on every drive
// start; this only keeps the UI from saving or sending something it knows will be refused.

import type { LapMode, LapSource, Options, Prefs, Status } from "./api";
import { selectedBundle, selectedParamsFile, type SpeedBounds } from "./drivePick";

/** The agent's defaults, used until the first GET /api/prefs answers. */
export const DEFAULT_PREFS: Prefs = {
  record_camera: true,
  camera_usb_fps: null,
  camera_csi: true,
  stack: { mode: "teleop", map: "" },
  gap_follow: {
    profile: "lane-2026-10-25",
    max_speed_mps: null,
    min_speed_mps: null,
    a_lat_max_mps2: null,
    side_cap_min_speed_mps: null,
  },
  pnp: {
    v_max_mps: 0.5,
    backend: "geometric",
    dynamics: "",
    perception: "",
    params_file: "",
    v_lap1_mps: null,
    lap_memory: false,
    lap_mode: "v0",
    lap_source: "start_scan",
    lap_counter: true,
    require_lap_counter: false,
    shadow_perception: "",
    lap_length_ratio_min: 0,
    lap_length_ratio_max: 0,
    lap_rate_hz: 0,
    dv1_variant: "registered",
    dynamics_fast_mlp: false,
    dynamics_mlp_float32: false,
    driving_reference: false,
    dynamics_adaptation: false,
    rt_sched: false,
    recovery_off: false,
    v_cap_step_mps: null,
    terminal_value: "",
  },
  tracker: { raceline: "" },
};

/** gap_follow_node's own defaults, shown where a value is left to the profile. */
export const GAP_NODE_DEFAULTS = { min_speed_mps: 0.36, a_lat_max_mps2: 2.0, side_cap_min_speed_mps: 0.36 };
/** physics_speed's lateral acceleration range (the node's declared range). */
export const A_LAT_RANGE: [number, number] = [0.1, 20];

export type GapField = "max_speed_mps" | "min_speed_mps" | "a_lat_max_mps2" | "side_cap_min_speed_mps";

/** Per field: the reason it cannot be saved, or nothing. */
export type FieldErrors<K extends string> = Partial<Record<K, string>>;

const num = (v: number | null): v is number => v !== null && Number.isFinite(v);

/** The bounds the agent enforces for gap follow, given the profile's max speed bounds. */
export function gapErrors(g: Prefs["gap_follow"], bounds: SpeedBounds | undefined): FieldErrors<GapField> {
  const e: FieldErrors<GapField> = {};
  if (num(g.max_speed_mps) && bounds && (g.max_speed_mps < bounds.min || g.max_speed_mps > bounds.max)) {
    e.max_speed_mps = `${bounds.min} to ${bounds.max}`;
  }
  const maxOk = num(g.max_speed_mps) && !e.max_speed_mps;
  const ceiling = maxOk ? (g.max_speed_mps as number) : bounds?.max;
  for (const f of ["min_speed_mps", "side_cap_min_speed_mps"] as const) {
    const v = g[f];
    if (num(v) && (v < 0 || (ceiling !== undefined && v > ceiling))) e[f] = `0 to ${ceiling ?? "max"}`;
  }
  const a = g.a_lat_max_mps2;
  if (num(a) && (a < A_LAT_RANGE[0] || a > A_LAT_RANGE[1])) e.a_lat_max_mps2 = `${A_LAT_RANGE[0]} to ${A_LAT_RANGE[1]}`;
  return e;
}

export type PnpField =
  | "v_max_mps"
  | "v_lap1_mps"
  | "v_cap_step_mps"
  | "lap_mode"
  | "lap_source"
  | "require_lap_counter"
  | "shadow_perception"
  | "lap_length_ratio_min"
  | "lap_rate_hz"
  | "dv1_variant";

export const DV1_VARIANTS = ["registered", "K1", "K2", "K3", "K3s", "K4", "K5", "K6", "K7", "K8", "K8M"] as const;

/**
 * The Prototype preset (owner decision 29): every learned part together. The same defaults as
 * `profile:=prototype` of pnp.launch.py (prefs.test.ts checks them against the launch file). D v1
 * K6 (decision 40) replaces K3s (0 TTC warnings on the prototype stack where K3s warned). Owner
 * decision 45 makes it the car default with RT scheduling on; PLAN_PNP P4 adds lap 1 at 0.9, cap
 * step 0.2, the float32 MLP and no automatic reverse. It runs under the speed cap with the owner on
 * the kill switch. PLAN_PNP2 P0 (owner decision 47): dyn-v0.11, the bundle that drove 2026-12-02.
 */
export const PROTOTYPE = {
  perception: "trackperc-v2-2026-11-14",
  dynamics: "dyn-v0.11-2026-12-01",
  v_max_mps: 1.3,
  v_lap1_mps: 0.9,
  v_cap_step_mps: 0.2,
  lap_rate_hz: 30,
} as const;

/** Bundles that did not pass their rule and are on the car only to be tried (decision 29). */
export const CANDIDATE_BUNDLES: readonly string[] = [
  "trackperc-v3-2026-11-23",
  "trackperc-v4-2026-11-25",
  "trackperc-v5-2026-11-25",
  "trackperc-v6-2026-11-25",
  "trackperc-v8-2026-11-25",
  "dyn-v0.6r-2026-11-24",
  "dyn-v0.8-2026-11-25",
  "dyn-v0.9-2026-11-25",
  "dyn-v0.10-2026-11-25",
];

/** A bundle name as the pickers show it. */
export const bundleLabel = (id: string): string => (CANDIDATE_BUNDLES.includes(id) ? `${id} (candidate)` : id);

/** The ML driver fields the Prototype preset sets (the rest of the card is left as the owner had it). */
export function prototypePatch(options: Options | null): Partial<Prefs["pnp"]> {
  const limit = pnpSpeedLimit({ dynamics: PROTOTYPE.dynamics }, options);
  return {
    backend: "net",
    perception: PROTOTYPE.perception,
    dynamics: PROTOTYPE.dynamics,
    v_max_mps: Math.min(PROTOTYPE.v_max_mps, limit.max),
    v_lap1_mps: PROTOTYPE.v_lap1_mps,
    v_cap_step_mps: PROTOTYPE.v_cap_step_mps,
    lap_memory: true,
    lap_mode: "v1",
    lap_source: "camera",
    lap_counter: true,
    require_lap_counter: true,
    lap_rate_hz: PROTOTYPE.lap_rate_hz,
    lap_length_ratio_min: RATIO_BAND.min,
    lap_length_ratio_max: RATIO_BAND.max,
    dv1_variant: "K6",
    dynamics_fast_mlp: true,
    dynamics_mlp_float32: true,
    driving_reference: true, // PLAN_PNP P5: PROFILES["prototype"] of pnp.launch.py
    dynamics_adaptation: false,
    rt_sched: true,
    recovery_off: true,
  };
}

/**
 * The Lean preset (PLAN_PNP P1/P2, owner decisions 41 to 44): `PROFILES["lean"]` of pnp.launch.py,
 * the stack of run 4 on 2026-11-30 with D v0. Like the Prototype preset the app never sends
 * `profile:=lean`; it sends these values as explicit arguments (prefs.test.ts checks them against
 * the launch file).
 */
export const LEAN = {
  perception: "trackperc-v2-2026-11-14",
  dynamics: "dyn-v0.1-2026-11-12",
  v_max_mps: 1.3,
  v_lap1_mps: 0.9,
  v_cap_step_mps: 0.2,
  lap_rate_hz: 30,
} as const;

/** The ML driver fields the Lean preset sets (the rest of the card is left as the owner had it). */
export function leanPatch(options: Options | null): Partial<Prefs["pnp"]> {
  const limit = pnpSpeedLimit({ dynamics: LEAN.dynamics }, options);
  return {
    backend: "net",
    perception: LEAN.perception,
    dynamics: LEAN.dynamics,
    v_max_mps: Math.min(LEAN.v_max_mps, limit.max),
    v_lap1_mps: LEAN.v_lap1_mps,
    v_cap_step_mps: LEAN.v_cap_step_mps,
    lap_memory: true,
    lap_mode: "v0",
    lap_source: "camera",
    lap_counter: true,
    require_lap_counter: false,
    lap_rate_hz: LEAN.lap_rate_hz,
    lap_length_ratio_min: RATIO_BAND.min,
    lap_length_ratio_max: RATIO_BAND.max,
    dv1_variant: "registered",
    dynamics_fast_mlp: false,
    dynamics_mlp_float32: false,
    driving_reference: true, // PLAN_PNP P5: PROFILES["lean"] of pnp.launch.py
    dynamics_adaptation: false,
    rt_sched: false,
    recovery_off: true,
  };
}

/** Which preset the card's values are, or "" when neither matches (shown as Custom). */
export function activePreset(n: Prefs["pnp"], options: Options | null): "prototype" | "lean" | "" {
  const is = (want: Partial<Prefs["pnp"]>) => Object.entries(want).every(([k, v]) => n[k as keyof Prefs["pnp"]] === v);
  if (is(prototypePatch(options))) return "prototype";
  return is(leanPatch(options)) ? "lean" : "";
}

/** The Tune tab's folded ML driver groups and the settings in each. */
export const PNP_GROUPS = {
  models: ["backend", "dynamics", "perception", "params_file", "terminal_value", "shadow_perception"],
  compute: ["dynamics_fast_mlp", "dynamics_mlp_float32", "rt_sched"],
  behaviour: ["driving_reference", "dynamics_adaptation", "recovery_off"],
  laps: ["lap_source", "lap_length_ratio_min", "lap_length_ratio_max", "lap_counter", "lap_rate_hz", "require_lap_counter"],
} as const satisfies Record<string, readonly (keyof Prefs["pnp"])[]>;

/** How many of these settings differ from the default (the length ratio pair counts once). */
export function changedCount(n: Prefs["pnp"], d: Prefs["pnp"], keys: readonly (keyof Prefs["pnp"])[]): number {
  const changed = keys.filter((k) => n[k] !== d[k]);
  return changed.length - (changed.includes("lap_length_ratio_min") && changed.includes("lap_length_ratio_max") ? 1 : 0);
}

/** The band owner decision 21 used on the car (2026-11-22): at least 0.75 and at most 1.5 times the reference. */
export const RATIO_BAND = { min: 0.75, max: 1.5 } as const;

/** The lap learning choice the card shows: off, observe, D v0, D v1. */
export type LapChoice = "off" | LapMode;

export const LAP_CHOICES: { id: LapChoice; label: string }[] = [
  { id: "off", label: "off" },
  { id: "observe", label: "observe" },
  { id: "v0", label: "D v0" },
  { id: "v1", label: "D v1" },
];

/** Observe is lap memory in observe mode (the launch is given lap_memory:=true as well). */
export function lapChoice(p: Prefs["pnp"]): LapChoice {
  if (p.lap_mode === "observe") return "observe";
  return p.lap_memory ? p.lap_mode : "off";
}

/** The saved fields for a lap learning choice (off goes back to D v0 so no stale mode stays). */
export function lapChoicePatch(c: LapChoice): Pick<Prefs["pnp"], "lap_memory" | "lap_mode"> {
  return c === "off" ? { lap_memory: false, lap_mode: "v0" } : { lap_memory: true, lap_mode: c };
}

/** Whether the car's launch file offers a lap mode / lap source. An agent that does not report
 * the lists (older build) is taken to offer them: it checks again when the drive starts. */
export function lapModeOffered(options: Options | null, mode: LapMode): boolean {
  const list = options?.pnp?.lap_modes;
  return !list || list.includes(mode);
}
export function lapSourceOffered(options: Options | null, source: LapSource): boolean {
  const list = options?.pnp?.lap_sources;
  return !list || list.includes(source);
}

/** The driving perception bundle that will be sent (net backend only), or "". */
function drivingPerception(p: Prefs["pnp"], options: Options | null): string {
  return p.backend === "net" ? selectedBundle(p.perception, options?.pnp?.perception) : "";
}

/**
 * The speed cap range for the ML driver: the agent's range, with its top lowered to the selected
 * dynamics bundle's validity v_max_mps (mppi_planner_node refuses a cap above it and the launch
 * exits). `bundle` names that bundle when its validity is what limits the cap. An older agent that
 * reports no validity is not second-guessed: the car checks again when the drive starts.
 */
export function pnpSpeedLimit(
  p: Pick<Prefs["pnp"], "dynamics">,
  options: Options | null,
): { min: number; max: number; bundle: string } {
  const [min, top] = options?.pnp?.speed_range ?? [0.2, 1.5];
  const bundle = selectedBundle(p.dynamics, options?.pnp?.dynamics);
  const validity = bundle ? options?.pnp?.dynamics_v_max_mps?.[bundle] : undefined;
  if (typeof validity === "number" && Number.isFinite(validity) && validity < top) {
    return { min, max: validity, bundle };
  }
  return { min, max: top, bundle: "" };
}

/** pnp.launch.py v_cap_step_mps range (PLAN_PNP P4), the agent's PNP_CAP_STEP_RANGE. */
export const CAP_STEP_RANGE = [0.01, 1.0] as const;

/** The cap as the agent sends it (two decimals), so 1.304 counts as 1.30. */
const asSent = (v: number) => Number(v.toFixed(2));

/**
 * Per field: why the ML driver settings cannot be saved or started, or nothing. The wording of
 * the lap rules is the agent's, so the same refusal reads the same in the card and from the car.
 */
export function pnpErrors(p: Prefs["pnp"], options: Options | null): FieldErrors<PnpField> {
  const e: FieldErrors<PnpField> = {};
  const range = options?.pnp?.speed_range ?? [0.2, 1.5];
  const limit = pnpSpeedLimit(p, options);
  if (!Number.isFinite(p.v_max_mps) || p.v_max_mps < range[0] || p.v_max_mps > range[1]) {
    e.v_max_mps = `${range[0]} to ${range[1]}`;
  } else if (limit.bundle && asSent(p.v_max_mps) > limit.max) {
    e.v_max_mps = `max ${limit.max} m/s for ${limit.bundle}`;
  }
  const on = lapChoice(p) !== "off";
  if (p.lap_mode !== "v0" && !p.lap_memory && p.lap_mode !== "observe") {
    e.lap_mode = `pnp lap mode ${p.lap_mode} needs lap memory on`;
  } else if (on && !lapModeOffered(options, p.lap_mode)) {
    e.lap_mode = `lap_mode=${p.lap_mode} is not available in this build`;
  }
  if (p.lap_mode === "v1" && p.lap_source !== "start_scan" && p.lap_source !== "camera") {
    e.lap_source = "pnp lap mode v1 needs lap source start_scan or camera";
  } else if (on && !lapSourceOffered(options, p.lap_source)) {
    e.lap_source = `lap_source=${p.lap_source} is not available in this build`;
  }
  const cap = p.v_lap1_mps;
  if (cap !== null) {
    if (!on) {
      e.v_lap1_mps = "pnp lap 1 cap needs lap memory on or lap mode observe";
    } else if (!Number.isFinite(cap) || cap < range[0] || cap > range[1]) {
      e.v_lap1_mps = `pnp lap 1 cap must be between ${range[0]} and ${range[1]} m/s`;
    } else if (cap > p.v_max_mps) {
      e.v_lap1_mps = "pnp lap 1 cap cannot exceed the speed cap";
    }
  }
  const step = p.v_cap_step_mps;
  if (step !== null && (!Number.isFinite(step) || step < CAP_STEP_RANGE[0] || step > CAP_STEP_RANGE[1])) {
    e.v_cap_step_mps = `pnp cap step must be between ${CAP_STEP_RANGE[0]} and ${CAP_STEP_RANGE[1]} m/s`;
  }
  if (p.require_lap_counter && !p.lap_counter) {
    e.require_lap_counter = "require lap counter needs the lap counter on";
  }
  if (!Number.isFinite(p.lap_rate_hz) || p.lap_rate_hz < 0 || p.lap_rate_hz > 30) {
    e.lap_rate_hz = "pnp lap counter rate must be a number from 0 to 30 Hz";
  } else if (p.lap_rate_hz !== 0 && !p.lap_counter) {
    e.lap_rate_hz = "pnp lap counter rate needs the lap counter on";
  }
  if (!(DV1_VARIANTS as readonly string[]).includes(p.dv1_variant)) {
    e.dv1_variant = `pnp D v1 variant must be one of ${JSON.stringify([...DV1_VARIANTS])}`;
  } else if (p.dv1_variant !== "registered" && !(on && p.lap_mode === "v1")) {
    e.dv1_variant = "pnp D v1 variant needs lap mode v1";
  }
  const ratioOn = p.lap_length_ratio_min !== 0 || p.lap_length_ratio_max !== 0;
  if (ratioOn) {
    const lo = p.lap_length_ratio_min;
    const hi = p.lap_length_ratio_max;
    if (!(Number.isFinite(lo) && Number.isFinite(hi) && lo > 0 && lo < 1 && hi > 1 && hi < 2)) {
      e.lap_length_ratio_min = "pnp lap length ratios must be 0 < min < 1 < max < 2";
    } else if (!on || p.lap_source !== "camera") {
      e.lap_length_ratio_min = "pnp lap length ratios apply to lap source camera only";
    }
  }
  const driving = drivingPerception(p, options);
  if (p.shadow_perception && driving && p.shadow_perception === driving) {
    e.shadow_perception = "the shadow perception bundle cannot be the driving one";
  }
  return e;
}

/** Every reason the settings cannot be saved, flattened, or [] when they can. */
export function prefsProblems(p: Prefs, options: Options | null): string[] {
  const bounds = options?.gap_follow_speed?.[p.gap_follow.profile];
  const out: string[] = [];
  for (const [k, v] of Object.entries(gapErrors(p.gap_follow, bounds))) out.push(`gap follow ${k}: ${v}`);
  for (const [k, v] of Object.entries(pnpErrors(p.pnp, options))) out.push(`ML driver ${k}: ${v}`);
  if (p.stack.mode === "localization" && !p.stack.map) out.push("start mode: choose a map");
  return out;
}

/** Turn a number box's text into a value: "" is null (the profile's own), junk is NaN. */
export function parseNum(text: string): number | null {
  const t = text.trim();
  if (t === "") return null;
  const n = Number(t);
  return Number.isFinite(n) ? n : Number.NaN;
}

const opt = (v: number | null): number | undefined => (v === null ? undefined : v);

/** What the Gap follow button sends. */
export function gapBody(p: Prefs) {
  const g = p.gap_follow;
  return {
    mode: "gap_follow",
    profile: g.profile,
    max_speed_mps: opt(g.max_speed_mps),
    min_speed_mps: opt(g.min_speed_mps),
    a_lat_max_mps2: opt(g.a_lat_max_mps2),
    side_cap_min_speed_mps: opt(g.side_cap_min_speed_mps),
  };
}

/** The ratio band is sent only with the camera lap source (the launch refuses it otherwise) and when set. */
function ratioSent(n: Prefs["pnp"]): boolean {
  return lapChoice(n) !== "off" && n.lap_source === "camera" && (n.lap_length_ratio_min !== 0 || n.lap_length_ratio_max !== 0);
}

/**
 * What the ML driver (Plug-and-Play) button sends: the saved bundles if still on offer. The lap
 * learning fields are left out while they are at their default, so an unchanged card sends
 * today's request.
 */
export function pnpBody(p: Prefs, options: Options | null) {
  const n = p.pnp;
  const pnp = options?.pnp;
  const on = lapChoice(n) !== "off";
  const shadow = selectedParamsFile(n.shadow_perception, pnp?.perception);
  const terminal = selectedParamsFile(n.terminal_value, pnp?.terminal_value);
  return {
    mode: "pnp",
    pnp_backend: n.backend,
    pnp_dynamics: selectedBundle(n.dynamics, pnp?.dynamics),
    pnp_perception: n.backend === "net" ? selectedBundle(n.perception, pnp?.perception) : "",
    pnp_params: selectedParamsFile(n.params_file, pnp?.params_files),
    pnp_v_max_mps: n.v_max_mps,
    pnp_v_lap1_mps: on && n.v_lap1_mps !== null ? n.v_lap1_mps : undefined,
    pnp_v_cap_step_mps: on && n.lap_mode !== "observe" && n.v_cap_step_mps !== null ? n.v_cap_step_mps : undefined,
    pnp_lap_memory: on ? true : undefined,
    pnp_lap_mode: on && n.lap_mode !== "v0" ? n.lap_mode : undefined,
    pnp_lap_source: on && n.lap_source !== "start_scan" ? n.lap_source : undefined,
    pnp_lap_counter: n.lap_counter ? undefined : false,
    pnp_require_lap_counter: n.require_lap_counter ? true : undefined,
    pnp_shadow_perception: shadow || undefined,
    pnp_lap_rate_hz: n.lap_counter && n.lap_rate_hz !== 0 ? n.lap_rate_hz : undefined,
    pnp_dv1_variant: on && n.lap_mode === "v1" && n.dv1_variant !== "registered" ? n.dv1_variant : undefined,
    pnp_dynamics_fast_mlp: n.dynamics_fast_mlp ? true : undefined,
    pnp_dynamics_mlp_float32: n.dynamics_mlp_float32 ? true : undefined,
    pnp_driving_reference: n.driving_reference ? true : undefined,
    pnp_dynamics_adaptation: n.dynamics_adaptation ? true : undefined,
    pnp_rt_sched: n.rt_sched ? true : undefined,
    pnp_recovery_off: n.recovery_off ? true : undefined,
    pnp_terminal_value: terminal || undefined,
    ...(ratioSent(n) ? { pnp_lap_length_ratio_min: n.lap_length_ratio_min, pnp_lap_length_ratio_max: n.lap_length_ratio_max } : {}),
  };
}

export function trackerBody(p: Prefs) {
  return { mode: "tracker", raceline: p.tracker.raceline };
}

/** What Start car sends: LiDAR and VESC, in the saved start mode. */
export function stackBody(p: Prefs) {
  return {
    lidar: true,
    vesc: true,
    mapping: p.stack.mode === "mapping",
    localization: p.stack.mode === "localization",
    map: p.stack.mode === "localization" ? p.stack.map : "",
  };
}

/** Why a mode's own settings stop it from starting ("" when they do not). Few words. */
export function gapWhy(p: Prefs, options: Options | null): string {
  return Object.keys(gapErrors(p.gap_follow, options?.gap_follow_speed?.[p.gap_follow.profile])).length ? "Fix Tune values" : "";
}

export function pnpWhy(p: Prefs, options: Options | null): string {
  const pnp = options?.pnp;
  if (!pnp?.available) return pnp?.reason ? "Unavailable" : "Loading";
  const b = pnpBody(p, options);
  if (!b.pnp_dynamics) return "Pick a dynamics bundle in Tune";
  if (p.pnp.backend === "net" && !b.pnp_perception) return "Pick a perception bundle in Tune";
  if (Object.keys(pnpErrors(p.pnp, options)).length) return "Fix Tune values";
  return "";
}

export function trackerWhy(p: Prefs, status: Status | null): string {
  if (!p.tracker.raceline) return "Pick a raceline in Tune";
  if (status?.stack.running && status.stack.flags.localization !== "true") return "Needs a map: set Start mode in Tune";
  return "";
}

/** One short line under each Drive button: what it will run with. */
export function gapSummary(p: Prefs): string {
  const g = p.gap_follow;
  const speed = g.max_speed_mps === null ? "profile speed" : `${g.max_speed_mps.toFixed(2)} m/s`;
  return `${g.profile}, ${speed}`;
}

/** What the ML driver will run, from the same fields pnpBody sends. */
export function pnpSummary(p: Prefs, options: Options | null = null): string {
  const n = p.pnp;
  const choice = lapChoice(n);
  const parts = [n.backend, `cap ${n.v_max_mps.toFixed(2)}`];
  if (choice === "off") {
    parts.push("lap learning off");
  } else {
    const label = LAP_CHOICES.find((c) => c.id === choice)?.label ?? choice;
    parts.push(`${label} from ${(n.v_lap1_mps ?? n.v_max_mps).toFixed(2)}`);
    if (n.lap_mode !== "observe" && n.v_cap_step_mps !== null) parts.push(`step ${n.v_cap_step_mps.toFixed(2)}`);
    if (n.lap_source !== "start_scan") parts.push(`source ${n.lap_source}`);
    if (n.lap_mode === "v1" && n.dv1_variant !== "registered") parts.push(`variant ${n.dv1_variant}`);
    if (ratioSent(n)) parts.push(`length ${n.lap_length_ratio_min} to ${n.lap_length_ratio_max} x reference`);
  }
  parts.push(n.lap_counter ? (n.require_lap_counter ? "lap counter required" : "lap counter on") : "lap counter off");
  if (n.lap_counter && n.lap_rate_hz !== 0) parts.push(`counter ${n.lap_rate_hz} Hz`);
  if (n.dynamics_fast_mlp) parts.push("fast MLP");
  if (n.dynamics_mlp_float32) parts.push("float32 MLP");
  if (n.driving_reference) parts.push("driving reference");
  if (n.dynamics_adaptation) parts.push("adaptation");
  if (n.rt_sched) parts.push("rt_sched");
  if (n.recovery_off) parts.push("no reverse");
  const shadow = pnpBody(p, options).pnp_shadow_perception;
  if (shadow) parts.push(`shadow ${shadow}`);
  const terminal = pnpBody(p, options).pnp_terminal_value;
  if (terminal) parts.push(`terminal ${terminal}`);
  return parts.join(", ");
}

/**
 * The tag the Drive tab's run header shows next to "ML driver": the lap learning in use and, for
 * D v1, the selected variant ("D v1 K6"), from the saved settings the ML driver button sends.
 * "" for any other mode or with lap learning off.
 */
export function runVariantTag(p: Prefs, mode: string | null): string {
  if (!mode || !mode.replace(/ \(started from a terminal\)$/, "").startsWith("pnp")) return "";
  const choice = lapChoice(p.pnp);
  if (choice === "off") return "";
  const label = LAP_CHOICES.find((c) => c.id === choice)?.label ?? choice;
  return choice === "v1" ? `${label} ${p.pnp.dv1_variant}` : label;
}

export function trackerSummary(p: Prefs): string {
  return p.tracker.raceline || "no raceline";
}

/** Deep copy with one section patched. */
export function patch<K extends keyof Prefs>(p: Prefs, key: K, value: Partial<Prefs[K]> | Prefs[K]): Prefs {
  const cur = p[key];
  const next = typeof cur === "object" && cur !== null ? { ...(cur as object), ...(value as object) } : value;
  return { ...p, [key]: next } as Prefs;
}

export function samePrefs(a: Prefs, b: Prefs): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}
