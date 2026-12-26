// The Tune tab: the values the Drive buttons use, one mode at a time. Saved on the car
// (GET/POST /api/prefs) a moment after each change, so every phone and laptop sees the same
// settings. Values that are out of bounds are marked and not saved. Named setups stay on the device.

import type { ComponentChildren } from "preact";
import { useEffect, useRef, useState } from "preact/hooks";
import type { Prefs } from "./api";
import { useApp } from "./ctx";
import { errorText } from "./feedback";
import { NumRow } from "./NumRow";
import {
  A_LAT_RANGE,
  GAP_NODE_DEFAULTS,
  DV1_VARIANTS,
  LAP_CHOICES,
  PNP_GROUPS,
  activePreset,
  bundleLabel,
  CAP_STEP_RANGE,
  changedCount,
  gapErrors,
  lapChoice,
  lapChoicePatch,
  lapModeOffered,
  lapSourceOffered,
  patch,
  pnpErrors,
  pnpSpeedLimit,
  prefsProblems,
  leanPatch,
  prototypePatch,
  samePrefs,
  RATIO_BAND,
  type LapChoice,
  type PnpField,
} from "./prefs";
import { applySetup, deleteSetup, listSetups, NAME_MAX, saveSetup, type SetupSection, type SetupStorage } from "./setups";
import { ActionButton, Card, Icon, SkeletonCard, Spinner } from "./ui";
import { runActive } from "./view";

type SaveState = { kind: "saved" } | { kind: "saving" } | { kind: "invalid" } | { kind: "error"; why: string };

type Mode = "pnp" | "gap_follow" | "tracker" | "stack";
const MODES: { id: Mode; label: string }[] = [
  { id: "pnp", label: "ML driver" },
  { id: "gap_follow", label: "Gap follow" },
  { id: "tracker", label: "Racer" },
  { id: "stack", label: "Car start" },
];
const MODE_KEY = "racer-tune-mode";

const FIELD_NAMES: Record<string, string> = {
  profile: "Profile",
  max_speed_mps: "Max speed",
  min_speed_mps: "Min speed",
  a_lat_max_mps2: "Corner grip",
  side_cap_min_speed_mps: "Wall speed",
  v_max_mps: "Speed cap",
  v_lap1_mps: "Lap 1 cap",
  v_cap_step_mps: "Cap step",
  lap_mode: "Lap learning",
  lap_memory: "Lap learning",
  lap_source: "Lap source",
  require_lap_counter: "Require the counter",
  lap_counter: "Camera lap counter",
  shadow_perception: "Shadow net",
  lap_length_ratio_min: "Lap length check",
  lap_length_ratio_max: "Lap length check",
  lap_rate_hz: "Counter rate",
  dv1_variant: "D v1 variant",
  backend: "Perception",
  dynamics: "Dynamics",
  perception: "Net bundle",
  params_file: "Planner file",
  terminal_value: "Terminal value",
  dynamics_fast_mlp: "Fast MLP",
  dynamics_mlp_float32: "Float32 MLP",
  rt_sched: "RT scheduling",
  driving_reference: "Driving reference",
  dynamics_adaptation: "Adaptation",
  recovery_off: "No reverse",
  raceline: "Raceline",
};

const VARIANT_NOTES: Partial<Record<(typeof DV1_VARIANTS)[number], { warn: string; more: string }>> = {
  K3: { warn: "K3 was unsafe in sim (B11): start with the speed cap, owner on the kill switch.", more: "" },
  K3s: {
    warn: "",
    more: "K3s is a development fix of K3: heavier gate cost and TTC margin, TTC warning zones, bound held after a doubtful lap.",
  },
  K4: { warn: "", more: "K4 is K3s's lap parts with a gate barrier in the planner (charges only plans inside the TTC warning band) instead of the heavier gate cost." },
  K5: { warn: "", more: "K5 is K4 with the gate barrier judged from the predicted pose of each plan step." },
  K6: { warn: "", more: "K6 is K5 with the gate barrier on the first 4 plan steps; 0 TTC warnings in sim on the prototype stack where K3s warns, about as fast late in a run." },
  K7: {
    warn: "",
    more: "K7 is K6 with the margin-driven bound (PLAN_PNP2 P4): each station's bound rises while its clearance and lateral margins are healthy and steps down locally on a caution, so it cannot lock where the planner is the limit.",
  },
  K8: {
    warn: "",
    more: "K8 is K7 with the value updated every lap (PLAN_PNP2 P6): the planner's time to go comes from the newest 3 stored laps, and a plan that ends faster than any of them drove there pays for it.",
  },
  K8M: {
    warn: "",
    more: "K8M is K8 with memory proposals (PLAN_PNP2 P6, owner decision 4): the planner also tries 3 plans that replay the fastest stored lap's commands from where the car is, at 100, 90 and 110 percent speed, clipped to the cap and the bound.",
  },
};
const UNREGISTERED = "Unregistered development variant: start with the speed cap, owner on the kill switch.";

/** localStorage, or null where the browser refuses it. */
function deviceStorage(): SetupStorage | null {
  try {
    return globalThis.localStorage ?? null;
  } catch {
    return null;
  }
}

function savedMode(): Mode {
  try {
    const m = deviceStorage()?.getItem(MODE_KEY);
    return MODES.find((x) => x.id === m)?.id ?? "pnp";
  } catch {
    return "pnp";
  }
}

export function TuneTab() {
  const c = useApp();
  const { options } = c;
  const [draft, setDraft] = useState<Prefs>(c.prefs);
  const [save, setSave] = useState<SaveState>({ kind: "saved" });
  const [retry, setRetry] = useState(0);
  const [mode, setModeState] = useState<Mode>(savedMode);
  const dirty = useRef(false);
  /** The last draft handed to savePrefs. An edit that is not this one is still unsaved. */
  const sent = useRef<Prefs | null>(null);
  const latest = useRef(draft);
  latest.current = draft;
  const ctx = useRef(c);
  ctx.current = c;

  // Leaving the tab inside the save delay sends a valid edit at once. It works from the edit itself
  // (`latest`), because the effects of a very recent edit may not have run yet.
  useEffect(
    () => () => {
      const { prefs, options, savePrefs } = ctx.current;
      const last = latest.current;
      if (!dirty.current || last === sent.current || samePrefs(last, prefs) || prefsProblems(last, options).length) return;
      savePrefs(last).catch(() => undefined); // savePrefs records a failure itself
    },
    [],
  );

  // Follow the car's copy until the owner edits here (another client may have saved).
  useEffect(() => {
    if (!dirty.current) setDraft(c.prefs);
  }, [c.prefs]);

  useEffect(() => {
    if (!dirty.current || samePrefs(draft, c.prefs)) {
      if (dirty.current) dirty.current = false;
      setSave({ kind: "saved" });
      return;
    }
    if (prefsProblems(draft, options).length) {
      setSave({ kind: "invalid" });
      return;
    }
    setSave({ kind: "saving" });
    const timer = setTimeout(() => {
      sent.current = draft;
      c.savePrefs(draft).then(
        () => {
          if (latest.current !== draft) return; // a newer edit is on its way
          dirty.current = false;
          setSave({ kind: "saved" });
        },
        (e: unknown) => {
          if (latest.current === draft) setSave({ kind: "error", why: errorText(e) });
        },
      );
    }, 700);
    return () => clearTimeout(timer);
  }, [draft, retry]);

  if (!c.status || !options || !c.prefsLoaded) {
    return (
      <div class="grid">
        {Array.from({ length: 4 }, (_, i) => <SkeletonCard key={i} lines={3} />)}
      </div>
    );
  }

  const edit = (next: Prefs) => {
    dirty.current = true;
    latest.current = next;
    setDraft(next);
  };
  const d = c.prefsDefaults;
  const g = draft.gap_follow;
  const bounds = options.gap_follow_speed?.[g.profile];
  const gErr = gapErrors(g, bounds);
  const maxInEffect = g.max_speed_mps !== null && !gErr.max_speed_mps ? g.max_speed_mps : (bounds?.max ?? 1.5);
  const n = draft.pnp;
  const dn = d.pnp;
  const pnp = options.pnp;
  const pRange = pnp?.speed_range ?? [0.2, 1.5];
  const pErr = pnpErrors(n, options);
  const pLimit = pnpSpeedLimit(n, options);
  const lap = lapChoice(n);
  const preset = activePreset(n, options);
  const setGap = (v: Partial<Prefs["gap_follow"]>) => edit(patch(draft, "gap_follow", v));
  const setPnp = (v: Partial<Prefs["pnp"]>) => edit(patch(draft, "pnp", v));

  // A bundle that covers less than the saved cap brings the cap down to what it covers.
  const chooseDynamics = (dynamics: string) => {
    const { max } = pnpSpeedLimit({ dynamics }, options);
    setPnp(n.v_max_mps > max ? { dynamics, v_max_mps: max } : { dynamics });
  };
  const chooseLap = (id: LapChoice) =>
    setPnp({ ...lapChoicePatch(id), ...(id === "v1" && n.lap_source === "map_pose" ? { lap_source: "start_scan" as const } : {}), ...(id === "off" ? { v_lap1_mps: null } : {}), ...(id !== "v1" ? { dv1_variant: "registered" as const } : {}) });
  const chooseCounter = (on: boolean) => setPnp({ lap_counter: on, ...(on ? {} : { require_lap_counter: false, lap_rate_hz: 0 }) });

  const stackErr = draft.stack.mode === "localization" && !draft.stack.map ? "choose a map" : "";
  const problems: string[] = [];
  const say = (where: string, errs: Record<string, string | undefined>) => {
    for (const [k, v] of Object.entries(errs)) {
      if (v) problems.push(`${where}, ${FIELD_NAMES[k] ?? k}: ${/^[-\d]/.test(v) ? `must be ${v}` : v}`);
    }
  };
  say("Gap follow", gErr);
  say("ML driver", pErr);
  if (stackErr) problems.push(`Car start: ${stackErr}`);
  const badModes: Partial<Record<Mode, boolean>> = {
    gap_follow: Object.keys(gErr).length > 0,
    pnp: Object.keys(pErr).length > 0,
    stack: !!stackErr,
  };

  const setMode = (m: Mode) => {
    setModeState(m);
    try {
      deviceStorage()?.setItem(MODE_KEY, m);
    } catch {
      /* not remembered */
    }
  };

  const resetAll = (key: "gap_follow" | "pnp" | "tracker" | "stack") => (
    <button class="btn ghost sm" aria-label={`Reset all ${MODES.find((m) => m.id === key)?.label} settings`} onClick={() => edit(patch(draft, key, d[key]))} disabled={samePrefs({ ...draft, [key]: d[key] }, draft)}>
      <Icon name="reset" />
      Reset all
    </button>
  );

  const err = (f: PnpField) => pErr[f] && <div class="why bad">{pErr[f]}</div>;
  const select = (aria: string, value: string, onChange: (v: string) => void, choices: [string, string][]) => (
    <select value={value} onChange={(e) => onChange(e.currentTarget.value)} aria-label={aria}>
      {choices.map(([v, text]) => <option key={v} value={v}>{text}</option>)}
    </select>
  );
  /** A pnp on/off setting as a switch, with its mark and reset. */
  const flag = (key: keyof Prefs["pnp"], label: string, aria: string, change?: (on: boolean) => void, disabled?: boolean) => {
    const on = n[key] as boolean;
    const set = change ?? ((v: boolean) => setPnp({ [key]: v }));
    return (
      <SwitchRow
        label={label}
        aria={aria}
        checked={on}
        disabled={disabled}
        onChange={set}
        changed={on !== dn[key]}
        onReset={() => set(dn[key] as boolean)}
      />
    );
  };

  const ratio = n.lap_length_ratio_min !== 0 || n.lap_length_ratio_max !== 0;
  const setRatio = (min: number, max: number) => setPnp({ lap_length_ratio_min: min, lap_length_ratio_max: max });
  const bundle = (v: string, list: string[] | undefined) => v || (list?.length === 1 ? "auto" : "not chosen");
  const variant = VARIANT_NOTES[n.dv1_variant];
  const groupBad = (keys: readonly string[]) => keys.some((k) => pErr[k as PnpField]);
  const onOff = (on: boolean) => (on ? "on" : "off");

  return (
    <div class="tune">
      <SaveHead
        state={save}
        problems={problems}
        driving={runActive(c.status, c.ops)}
        onRetry={() => setRetry((x) => x + 1)}
        onLogs={() => c.setTab("logs")}
      />
      <div class="seg tune-modes" role="group" aria-label="Tune mode">
        {MODES.map((m) => (
          <button key={m.id} aria-pressed={mode === m.id} class={badModes[m.id] ? "bad" : ""} onClick={() => setMode(m.id)}>
            {m.label}
            {badModes[m.id] && <span class="bad-mark" title="Has a value to fix">!<span class="sr"> has a value to fix</span></span>}
          </button>
        ))}
      </div>

      {mode === "gap_follow" && (
        <div class="tune-cols">
          <Card title="Speed" icon="route" tools={resetAll("gap_follow")} label="Gap follow">
            <Row label="Profile" changed={g.profile !== d.gap_follow.profile} onReset={() => setGap({ profile: d.gap_follow.profile })}>
              {select("Gap follow profile", g.profile, (profile) => setGap({ profile }), options.gap_follow_profiles.map((x) => [x, x]))}
            </Row>
            <NumRow
              label="Max speed"
              unit="m/s"
              value={g.max_speed_mps}
              changed={g.max_speed_mps !== d.gap_follow.max_speed_mps}
              min={bounds?.min ?? 0}
              max={bounds?.max ?? 1.5}
              step={0.05}
              fallback={bounds?.max ?? 1}
              error={gErr.max_speed_mps}
              onChange={(v) => setGap({ max_speed_mps: v })}
            />
            <NumRow
              label="Min speed"
              unit="m/s"
              value={g.min_speed_mps}
              changed={g.min_speed_mps !== d.gap_follow.min_speed_mps}
              min={0}
              max={maxInEffect}
              step={0.05}
              fallback={GAP_NODE_DEFAULTS.min_speed_mps}
              error={gErr.min_speed_mps}
              onChange={(v) => setGap({ min_speed_mps: v })}
            />
          </Card>
          <Card title="Corners and walls" icon="sliders">
            <NumRow
              label="Corner grip (a_lat_max)"
              unit="m/s²"
              value={g.a_lat_max_mps2}
              changed={g.a_lat_max_mps2 !== d.gap_follow.a_lat_max_mps2}
              min={A_LAT_RANGE[0]}
              max={6}
              inputMax={A_LAT_RANGE[1]}
              step={0.1}
              fallback={GAP_NODE_DEFAULTS.a_lat_max_mps2}
              fallbackUnknown
              error={gErr.a_lat_max_mps2}
              onChange={(v) => setGap({ a_lat_max_mps2: v })}
            />
            <NumRow
              label="Wall speed (side_cap_min)"
              unit="m/s"
              value={g.side_cap_min_speed_mps}
              changed={g.side_cap_min_speed_mps !== d.gap_follow.side_cap_min_speed_mps}
              min={0}
              max={maxInEffect}
              step={0.05}
              fallback={GAP_NODE_DEFAULTS.side_cap_min_speed_mps}
              fallbackUnknown
              error={gErr.side_cap_min_speed_mps}
              onChange={(v) => setGap({ side_cap_min_speed_mps: v })}
            />
          </Card>
        </div>
      )}

      {mode === "pnp" && (
        <div class="tune-cols">
          <Card title="Basics" icon="chip" tools={resetAll("pnp")} label="ML driver">
            {!pnp?.available && <div class="caution">Unavailable: {pnp?.reason ?? "loading"}</div>}
            <div class="tune-row">
              <span class="tune-label">
                Preset
                <span class="tune-note">{preset === "prototype" ? "Prototype in use" : preset === "lean" ? "Lean in use" : "Custom"}</span>
              </span>
              <div class="seg" role="group" aria-label="ML driver preset">
                <button aria-pressed={preset === "prototype"} onClick={() => setPnp(prototypePatch(options))}>Prototype (all learned parts)</button>
                <button aria-pressed={preset === "lean"} onClick={() => setPnp(leanPatch(options))}>Lean (D v0)</button>
              </div>
              <div class="sub">Prototype is the car default, Lean the baseline. Keep the speed cap, owner on the kill switch.</div>
              <details class="more">
                <summary>What each preset sets</summary>
                <p>Prototype: net perception, dyn-v0.11 with fast float32 MLP, D v1 K6 on the camera source, the session 2 lap settings, lap 1 at 0.9, cap step 0.2, RT scheduling on, no reverse.</p>
                <p>Lean: the same as profile:=lean, net perception v2, dyn-v0.1, no adaptation, D v0 on the camera source, the session 2 lap settings, lap 1 at 0.9, cap step 0.2, no reverse.</p>
              </details>
            </div>
            <NumRow
              label="Speed cap"
              unit="m/s"
              value={n.v_max_mps}
              changed={n.v_max_mps !== dn.v_max_mps}
              min={pLimit.min}
              max={pLimit.max}
              step={0.05}
              fallback={Math.min(dn.v_max_mps, pLimit.max)}
              error={pErr.v_max_mps}
              nullable={false}
              onChange={(v) => setPnp({ v_max_mps: v ?? Math.min(dn.v_max_mps, pLimit.max) })}
            />
            {pLimit.bundle && !pErr.v_max_mps && (
              <div class="sub">
                max {pLimit.max} m/s for {pLimit.bundle}
              </div>
            )}
            <Row label="Lap learning" changed={lap !== lapChoice(dn)} onReset={() => chooseLap(lapChoice(dn))}>
              <div class="seg" role="group" aria-label="ML driver lap learning">
                {LAP_CHOICES.map((x) => (
                  <button key={x.id} aria-pressed={lap === x.id} disabled={x.id !== "off" && !lapModeOffered(options, x.id)} onClick={() => chooseLap(x.id)}>
                    {x.id === "off" ? "Off" : x.id === "observe" ? "Observe" : x.label}
                  </button>
                ))}
              </div>
            </Row>
            {err("lap_mode")}
            {lap !== "off" && (
              <>
                <NumRow
                  label="Lap 1 cap"
                  unit="m/s"
                  value={n.v_lap1_mps}
                  changed={n.v_lap1_mps !== dn.v_lap1_mps}
                  min={pRange[0]}
                  max={Math.min(pRange[1], n.v_max_mps)}
                  step={0.05}
                  fallback={n.v_max_mps}
                  defaultLabel={`speed cap (${n.v_max_mps})`}
                  error={pErr.v_lap1_mps}
                  onChange={(v) => setPnp({ v_lap1_mps: v })}
                />
                {lap !== "observe" && (
                  <NumRow
                    label="Cap step"
                    unit="m/s"
                    value={n.v_cap_step_mps}
                    changed={n.v_cap_step_mps !== dn.v_cap_step_mps}
                    min={CAP_STEP_RANGE[0]}
                    max={CAP_STEP_RANGE[1]}
                    step={0.05}
                    fallback={0.1}
                    defaultLabel="lap node (0.1)"
                    error={pErr.v_cap_step_mps}
                    onChange={(v) => setPnp({ v_cap_step_mps: v })}
                  />
                )}
              </>
            )}
            {(lap === "v1" || pErr.dv1_variant) && (
              <>
                {/* A select, not a row of buttons: the row clipped after K4 (owner, 2026-11-30). */}
                <Row label="D v1 variant" changed={n.dv1_variant !== dn.dv1_variant} onReset={() => setPnp({ dv1_variant: dn.dv1_variant })}>
                  {select("ML driver D v1 variant", n.dv1_variant, (v) => setPnp({ dv1_variant: v as Prefs["pnp"]["dv1_variant"] }), DV1_VARIANTS.map((v) => [v, v]))}
                </Row>
                {variant && (
                  <>
                    <div class="caution">{variant.warn || UNREGISTERED}</div>
                    {variant.more && (
                      <details class="more">
                        <summary>What {n.dv1_variant} changes</summary>
                        <p>{variant.more}</p>
                      </details>
                    )}
                  </>
                )}
                {err("dv1_variant")}
              </>
            )}
          </Card>

          <div class="tune-stack">
            <Group
              title="Models"
              bad={groupBad(PNP_GROUPS.models)}
              changed={changedCount(n, dn, PNP_GROUPS.models)}
              summary={[
                n.backend === "net" ? `net ${bundle(n.perception, pnp?.perception)}` : n.backend,
                `dynamics ${bundle(n.dynamics, pnp?.dynamics)}`,
                `planner ${n.params_file || "default"}`,
                `terminal ${n.terminal_value || "none"}`,
                `shadow ${n.shadow_perception || "none"}`,
              ].join(", ")}
            >
              <Row label="Perception" changed={n.backend !== dn.backend} onReset={() => setPnp({ backend: dn.backend })}>
                <div class="seg" role="group" aria-label="ML driver perception backend">
                  {(pnp?.backends ?? ["geometric", "net"]).map((b) => (
                    <button key={b} aria-pressed={n.backend === b} onClick={() => setPnp({ backend: b })}>
                      {b === "net" ? "Net" : "Geometric"}
                    </button>
                  ))}
                </div>
              </Row>
              <Row label="Dynamics" changed={n.dynamics !== dn.dynamics} onReset={() => chooseDynamics(dn.dynamics)}>
                {select("ML driver dynamics bundle", n.dynamics, chooseDynamics, [
                  ["", pnp?.dynamics.length === 1 ? `auto (${pnp.dynamics[0]})` : "choose"],
                  ...(pnp?.dynamics ?? []).map((x): [string, string] => [x, bundleLabel(x)]),
                ])}
              </Row>
              {n.backend === "net" && (
                <Row label="Net bundle" changed={n.perception !== dn.perception} onReset={() => setPnp({ perception: dn.perception })}>
                  {select("ML driver perception bundle", n.perception, (v) => setPnp({ perception: v }), [
                    ["", pnp?.perception.length === 1 ? `auto (${pnp.perception[0]})` : "choose"],
                    ...(pnp?.perception ?? []).map((x): [string, string] => [x, bundleLabel(x)]),
                  ])}
                </Row>
              )}
              <Row label="Planner file" changed={n.params_file !== dn.params_file} onReset={() => setPnp({ params_file: dn.params_file })}>
                {select("ML driver planner file", n.params_file, (v) => setPnp({ params_file: v }), [
                  ["", "default"],
                  ...(pnp?.params_files ?? []).map((x): [string, string] => [x, x]),
                ])}
              </Row>
              <Row label="Terminal value" changed={n.terminal_value !== dn.terminal_value} onReset={() => setPnp({ terminal_value: dn.terminal_value })}>
                {select("ML driver terminal value bundle", n.terminal_value, (v) => setPnp({ terminal_value: v }), [
                  ["", "none"],
                  ...(pnp?.terminal_value ?? []).map((x): [string, string] => [x, x]),
                ])}
              </Row>
              <details class="more">
                <summary>Terminal value is in development, off by default</summary>
                <p>PLAN_PNP2 P9: a bounded correction to the first-lap progress term.</p>
              </details>
              <Row label="Shadow net" changed={n.shadow_perception !== dn.shadow_perception} onReset={() => setPnp({ shadow_perception: dn.shadow_perception })}>
                {select("ML driver shadow net bundle", n.shadow_perception, (v) => setPnp({ shadow_perception: v }), [
                  ["", "none"],
                  ...(pnp?.perception ?? []).map((x): [string, string] => [x, bundleLabel(x)]),
                ])}
              </Row>
              {err("shadow_perception")}
            </Group>

            <Group
              title="Compute"
              changed={changedCount(n, dn, PNP_GROUPS.compute)}
              summary={`Fast MLP ${onOff(n.dynamics_fast_mlp)}, float32 ${onOff(n.dynamics_mlp_float32)}, RT scheduling ${onOff(n.rt_sched)}`}
            >
              {flag("dynamics_fast_mlp", "Fast MLP", "ML driver fast MLP")}
              {flag("dynamics_mlp_float32", "Float32 MLP", "ML driver float32 MLP")}
              {flag("rt_sched", "RT scheduling", "ML driver rt_sched")}
            </Group>

            <Group
              title="Behaviour"
              changed={changedCount(n, dn, PNP_GROUPS.behaviour)}
              summary={`Driving reference ${onOff(n.driving_reference)}, adaptation ${onOff(n.dynamics_adaptation)}, no reverse ${onOff(n.recovery_off)}`}
            >
              {flag("driving_reference", "Driving reference and lap window", "ML driver driving reference")}
              {flag("dynamics_adaptation", "Adaptation", "ML driver dynamics adaptation")}
              {flag("recovery_off", "No reverse (recovery off)", "ML driver recovery off")}
            </Group>

            <Group
              title="Lap counting"
              bad={groupBad(PNP_GROUPS.laps)}
              changed={changedCount(n, dn, PNP_GROUPS.laps)}
              summary={[
                lap === "off" ? "" : `source ${n.lap_source.replace("_", " ")}`,
                `counter ${n.lap_counter ? `on, ${n.lap_rate_hz || 15} Hz` : "off"}`,
                n.require_lap_counter ? "required" : "not required",
              ].filter(Boolean).join(", ")}
            >
              {lap !== "off" && (
                <>
                  <Row label="Lap source" changed={n.lap_source !== dn.lap_source} onReset={() => setPnp({ lap_source: dn.lap_source })}>
                    <div class="seg" role="group" aria-label="ML driver lap source">
                      {(["start_scan", "map_pose", "camera"] as const).map((s) => (
                        <button key={s} aria-pressed={n.lap_source === s} disabled={(s === "map_pose" && lap === "v1") || !lapSourceOffered(options, s)} onClick={() => setPnp({ lap_source: s })}>
                          {s === "start_scan" ? "Start scan" : s === "map_pose" ? "Map pose" : "Camera"}
                        </button>
                      ))}
                    </div>
                  </Row>
                  {err("lap_source")}
                </>
              )}
              {/* Also shown while it blocks saving, so it can be fixed. */}
              {((lap !== "off" && n.lap_source === "camera") || pErr.lap_length_ratio_min) && (
                <>
                  <Row label="Lap length check" changed={n.lap_length_ratio_min !== dn.lap_length_ratio_min || n.lap_length_ratio_max !== dn.lap_length_ratio_max} onReset={() => setRatio(dn.lap_length_ratio_min, dn.lap_length_ratio_max)}>
                    <div class="seg" role="group" aria-label="ML driver camera lap length check">
                      <button aria-pressed={!ratio} onClick={() => setRatio(0, 0)}>Registered band</button>
                      <button aria-pressed={ratio} onClick={() => setRatio(RATIO_BAND.min, RATIO_BAND.max)}>{`${RATIO_BAND.min} to ${RATIO_BAND.max} x reference`}</button>
                    </div>
                  </Row>
                  {err("lap_length_ratio_min")}
                </>
              )}
              {flag("lap_counter", "Camera lap counter", "ML driver camera lap counter", chooseCounter)}
              {n.lap_counter && (
                <Row label="Counter rate" changed={n.lap_rate_hz !== dn.lap_rate_hz} onReset={() => setPnp({ lap_rate_hz: dn.lap_rate_hz })}>
                  <div class="seg" role="group" aria-label="ML driver camera lap counter rate">
                    {[0, 30].map((hz) => (
                      <button key={hz} aria-pressed={n.lap_rate_hz === hz} onClick={() => setPnp({ lap_rate_hz: hz })}>
                        {hz === 0 ? "15 Hz (default)" : "30 Hz"}
                      </button>
                    ))}
                  </div>
                </Row>
              )}
              {err("lap_rate_hz")}
              {flag("require_lap_counter", "Require the counter", "ML driver require lap counter", undefined, !n.require_lap_counter && !n.lap_counter)}
              {!n.lap_counter && <div class="sub">Requiring it needs the camera lap counter on.</div>}
              {err("require_lap_counter")}
            </Group>
          </div>
        </div>
      )}

      {mode === "tracker" && (
        <div class="tune-cols">
          <Card title="Racer" icon="flag" tools={resetAll("tracker")}>
            <Row label="Raceline" changed={draft.tracker.raceline !== d.tracker.raceline} onReset={() => edit(patch(draft, "tracker", { raceline: d.tracker.raceline }))}>
              {select("Raceline", draft.tracker.raceline, (raceline) => edit(patch(draft, "tracker", { raceline })), [
                ["", "choose"],
                ...options.racelines.map((x): [string, string] => [x, x]),
              ])}
            </Row>
            <div class="sub">Needs Car start, start mode: Localisation.</div>
          </Card>
        </div>
      )}

      {mode === "stack" && (
        <div class="tune-cols">
          <Card title="Car start" icon="power" tools={resetAll("stack")}>
            <Row label="Start mode" changed={draft.stack.mode !== d.stack.mode} onReset={() => edit(patch(draft, "stack", d.stack))}>
              <div class="seg" role="group" aria-label="Start mode">
                {(
                  [
                    ["teleop", "Plain"],
                    ["mapping", "Mapping"],
                    ["localization", "Localisation"],
                  ] as const
                ).map(([m, label]) => (
                  <button key={m} aria-pressed={draft.stack.mode === m} onClick={() => edit(patch(draft, "stack", { mode: m, map: m === "localization" ? draft.stack.map : "" }))}>
                    {label}
                  </button>
                ))}
              </div>
            </Row>
            {draft.stack.mode === "localization" && (
              <Row label="Map" changed={draft.stack.map !== d.stack.map}>
                {select("Map", draft.stack.map, (map) => edit(patch(draft, "stack", { map })), [
                  ["", "choose"],
                  ...options.maps.map((m): [string, string] => [m, m]),
                ])}
              </Row>
            )}
            {stackErr && <div class="why bad">Choose a map</div>}
            <div class="sub">Starts with LiDAR and VESC. Applies at the next Start car.</div>
          </Card>
        </div>
      )}

      {mode !== "stack" && <Setups key={mode} section={mode} draft={draft} onLoad={edit} />}
    </div>
  );
}

/** The title and the save state, in a place of fixed height so nothing below moves. */
function SaveHead(p: { state: SaveState; problems: string[]; driving: boolean; onRetry: () => void; onLogs: () => void }) {
  const s = p.state;
  const why = s.kind === "invalid" ? p.problems.join("; ") : s.kind === "error" ? s.why : "";
  return (
    <div class="tune-head">
      <h1>Tune</h1>
      <div class="tune-state" role="status">
        <div class="tune-state-line">
          {s.kind === "saving" && <><Spinner />Saving</>}
          {s.kind === "saved" && <span class="lvl-green">Saved on the car</span>}
          {(s.kind === "invalid" || s.kind === "error") && <span class="lvl-red">Not saved</span>}
          {p.driving && <span class="tune-next">Applies to the next drive</span>}
        </div>
        {why && <div class="tune-why" title={why}>{why}</div>}
      </div>
      {s.kind === "error" && (
        <div class="tune-head-acts">
          <button class="btn sm" onClick={p.onRetry}>Retry</button>
          <button class="btn ghost sm" onClick={p.onLogs}>Logs</button>
        </div>
      )}
    </div>
  );
}

/** A labelled control, marked when it differs from the default, with its own reset. */
function Row(p: { label: string; changed: boolean; onReset?: () => void; children: ComponentChildren }) {
  return (
    <div class="tune-row">
      <span class="tune-label">
        <span class={p.changed ? "changed" : ""} title={p.changed ? "Changed from the default" : undefined}>{p.label}</span>
        {p.changed && p.onReset && (
          <button class="iconbtn" aria-label={`Reset ${p.label}`} title="Back to the default" onClick={p.onReset}>
            <Icon name="reset" size={15} />
          </button>
        )}
      </span>
      {p.children}
    </div>
  );
}

function SwitchRow(p: { label: string; aria: string; checked: boolean; disabled?: boolean; changed: boolean; onChange: (v: boolean) => void; onReset: () => void }) {
  return (
    <div class="tune-switch">
      <label class={`switch ${p.disabled ? "disabled" : ""}`}>
        <input type="checkbox" role="switch" aria-label={p.aria} checked={p.checked} disabled={p.disabled} onChange={(e) => p.onChange(e.currentTarget.checked)} />
        <span class="track" />
        <span class={p.changed ? "changed" : ""} title={p.changed ? "Changed from the default" : undefined}>{p.label}</span>
      </label>
      <span class="muted">{p.checked ? "On" : "Off"}</span>
      {p.changed && (
        <button class="iconbtn" aria-label={`Reset ${p.label}`} title="Back to the default" onClick={p.onReset}>
          <Icon name="reset" size={15} />
        </button>
      )}
    </div>
  );
}

/** A folded group: its values in one line. It opens itself while it holds a value to fix. */
function Group(p: { title: string; summary: string; changed: number; bad?: boolean; children: ComponentChildren }) {
  const [wanted, setWanted] = useState(false);
  const open = wanted || !!p.bad;
  return (
    <section class={`card tune-group ${p.bad ? "bad" : ""}`} aria-label={p.title}>
      <button class="tune-group-head" aria-expanded={open} onClick={() => setWanted(!open)}>
        <span class="tune-group-title">
          {p.title}
          {p.changed > 0 && <span class="tune-count">{p.changed} changed</span>}
          {p.bad && <span class="tune-count bad">Needs a fix</span>}
        </span>
        <span class="tune-summary">{p.summary}</span>
        <Icon name="chevron" size={16} />
      </button>
      {open && <div class="tune-group-body">{p.children}</div>}
    </section>
  );
}

/** Save the shown mode's settings under a name on this device, and load them again. */
function Setups(p: { section: SetupSection; draft: Prefs; onLoad: (next: Prefs) => void }) {
  const { options } = useApp();
  const storage = deviceStorage();
  const [name, setName] = useState("");
  const [note, setNote] = useState("");
  const list = listSetups(storage).filter((s) => s.section === p.section);
  const exists = list.some((s) => s.name === name.trim());
  return (
    <Card title="Setups" icon="copy" class="tune-setups">
      <div class="sub">Kept on this device. A setup holds the settings shown above.</div>
      <form
        class="tune-save"
        onSubmit={(e) => {
          e.preventDefault();
          const ok = saveSetup(storage, p.section, name, p.draft);
          setNote(ok ? `${exists ? "Replaced" : "Saved"} "${name.trim()}".` : "Could not keep it on this device.");
          if (ok) setName("");
        }}
      >
        <input placeholder="Setup name" aria-label="Setup name" maxLength={NAME_MAX} value={name} onInput={(e) => setName(e.currentTarget.value)} />
        <button class="btn" type="submit" disabled={!name.trim()}>{exists ? "Replace setup" : "Save setup"}</button>
      </form>
      {!name.trim() && <div class="sub">Type a name to save the current settings.</div>}
      {note && <div class="hint" role="status">{note}</div>}
      {list.length > 0 && (
        <ul class="tune-list">
          {list.map((s) => (
            <li key={s.name}>
              <span class="tune-name">{s.name}</span>
              <button
                class="btn sm"
                aria-label={`Load setup ${s.name}`}
                onClick={() => {
                  const { next, skipped } = applySetup(p.draft, s, options);
                  p.onLoad(next);
                  const gone = skipped.map((x) => `${FIELD_NAMES[x.key] ?? x.key} (${String(x.value)})`).join(", ");
                  setNote(gone ? `Loaded "${s.name}". Not on this car any more, left unchanged: ${gone}.` : `Loaded "${s.name}".`);
                }}
              >
                Load
              </button>
              <ActionButton
                label="Delete"
                ariaLabel={`Delete setup ${s.name}`}
                size="sm"
                variant="danger"
                confirm="Delete for good?"
                onAction={async () => {
                  if (!deleteSetup(storage, p.section, s.name)) throw new Error("Could not delete it on this device");
                  setNote(`Deleted "${s.name}".`);
                }}
              />
            </li>
          ))}
        </ul>
      )}
    </Card>
  );
}
