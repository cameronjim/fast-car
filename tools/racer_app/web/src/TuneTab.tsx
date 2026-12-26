// The Tune tab: the values the Drive buttons use, per mode, with the defaults and a reset. Saved
// on the car (GET/POST /api/prefs) a moment after each change, so every phone and laptop sees the
// same settings. Values that are out of bounds are marked and not saved.

import { useEffect, useRef, useState } from "preact/hooks";
import type { Prefs } from "./api";
import { useApp } from "./ctx";
import { errorText } from "./feedback";
import { Field } from "./modes";
import {
  A_LAT_RANGE,
  GAP_NODE_DEFAULTS,
  DV1_VARIANTS,
  LAP_CHOICES,
  bundleLabel,
  CAP_STEP_RANGE,
  gapErrors,
  lapChoice,
  lapChoicePatch,
  lapModeOffered,
  lapSourceOffered,
  parseNum,
  patch,
  pnpErrors,
  pnpSpeedLimit,
  prefsProblems,
  leanPatch,
  prototypePatch,
  samePrefs,
  RATIO_BAND,
} from "./prefs";
import { Card, ErrorBadge, Icon, Pill, SkeletonCard } from "./ui";

type SaveState = { kind: "saved" } | { kind: "saving" } | { kind: "invalid"; why: string } | { kind: "error"; why: string };

export function TuneTab() {
  const c = useApp();
  const { options } = c;
  const [draft, setDraft] = useState<Prefs>(c.prefs);
  const [save, setSave] = useState<SaveState>({ kind: "saved" });
  const dirty = useRef(false);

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
    const problems = prefsProblems(draft, options);
    if (problems.length) {
      setSave({ kind: "invalid", why: problems.join("; ") });
      return;
    }
    setSave({ kind: "saving" });
    const timer = setTimeout(() => {
      c.savePrefs(draft).then(
        () => {
          dirty.current = false;
          setSave({ kind: "saved" });
        },
        (e: unknown) => setSave({ kind: "error", why: errorText(e) }),
      );
    }, 700);
    return () => clearTimeout(timer);
  }, [draft]);

  if (!c.status || !options || !c.prefsLoaded) {
    return (
      <div class="grid">
        {Array.from({ length: 4 }, (_, i) => <SkeletonCard key={i} lines={3} />)}
      </div>
    );
  }

  const edit = (next: Prefs) => {
    dirty.current = true;
    setDraft(next);
  };
  const d = c.prefsDefaults;
  const g = draft.gap_follow;
  const bounds = options.gap_follow_speed?.[g.profile];
  const gErr = gapErrors(g, bounds);
  const maxInEffect = g.max_speed_mps !== null && !gErr.max_speed_mps ? g.max_speed_mps : (bounds?.max ?? 1.5);
  const n = draft.pnp;
  const pnp = options.pnp;
  const pRange = pnp?.speed_range ?? [0.2, 1.5];
  const pErr = pnpErrors(n, options);
  const pLimit = pnpSpeedLimit(n, options);
  const lap = lapChoice(n);
  const setGap = (v: Partial<Prefs["gap_follow"]>) => edit(patch(draft, "gap_follow", v));
  const setPnp = (v: Partial<Prefs["pnp"]>) => edit(patch(draft, "pnp", v));

  const reset = (key: "gap_follow" | "pnp" | "tracker" | "stack") => (
    <button class="btn ghost sm" onClick={() => edit(patch(draft, key, d[key]))} disabled={samePrefs({ ...draft, [key]: d[key] }, draft)}>
      <Icon name="reset" />
      Reset
    </button>
  );

  return (
    <div class="stack-col">
      <div class="pagehead">
        <SaveBadge state={save} onLogs={() => c.setTab("health")} />
      </div>
      <div class="grid">
        <Card title="Gap follow" icon="route" tools={reset("gap_follow")}>
          <Field label="Profile">
            <select value={g.profile} onChange={(e) => setGap({ profile: e.currentTarget.value })} aria-label="Gap follow profile">
              {options.gap_follow_profiles.map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
          <NumRow
            label="Max speed"
            unit="m/s"
            value={g.max_speed_mps}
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
            min={0}
            max={maxInEffect}
            step={0.05}
            fallback={GAP_NODE_DEFAULTS.min_speed_mps}
            error={gErr.min_speed_mps}
            onChange={(v) => setGap({ min_speed_mps: v })}
          />
          <NumRow
            label="Corner grip (a_lat_max)"
            unit="m/s²"
            value={g.a_lat_max_mps2}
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
            min={0}
            max={maxInEffect}
            step={0.05}
            fallback={GAP_NODE_DEFAULTS.side_cap_min_speed_mps}
            fallbackUnknown
            error={gErr.side_cap_min_speed_mps}
            onChange={(v) => setGap({ side_cap_min_speed_mps: v })}
          />
        </Card>

        <Card title="ML driver" icon="chip" tools={reset("pnp")}>
          {!pnp?.available && <div class="why">Unavailable: {pnp?.reason ?? "loading"}</div>}
          <div class="field">
            <span>Preset</span>
            <div class="seg" role="group" aria-label="ML driver preset">
              <button onClick={() => setPnp(prototypePatch(options))}>Prototype (all learned parts)</button>
              <button onClick={() => setPnp(leanPatch(options))}>Lean (D v0)</button>
            </div>
          </div>
          <div class="sub">Prototype (the car default): net perception, dyn-v0.11 with fast float32 MLP, D v1 K6 on the camera source, the session 2 lap settings, lap 1 at 0.9, cap step 0.2, RT scheduling on, no reverse. Lean (the baseline): the same as profile:=lean, net perception v2, dyn-v0.1, no adaptation, D v0 on the camera source, the session 2 lap settings, lap 1 at 0.9, cap step 0.2, no reverse. Keep the speed cap, owner on the kill switch.</div>
          <NumRow
            label="Speed cap"
            unit="m/s"
            value={n.v_max_mps}
            min={pLimit.min}
            max={pLimit.max}
            step={0.05}
            fallback={Math.min(d.pnp.v_max_mps, pLimit.max)}
            error={pErr.v_max_mps}
            nullable={false}
            onChange={(v) => setPnp({ v_max_mps: v ?? Math.min(d.pnp.v_max_mps, pLimit.max) })}
          />
          {pLimit.bundle && !pErr.v_max_mps && (
            <div class="sub">
              max {pLimit.max} m/s for {pLimit.bundle}
            </div>
          )}
          <div class="field">
            <span>Perception</span>
            <div class="seg" role="group" aria-label="ML driver perception backend">
              {(pnp?.backends ?? ["geometric", "net"]).map((b) => (
                <button key={b} aria-pressed={n.backend === b} onClick={() => setPnp({ backend: b })}>
                  {b}
                </button>
              ))}
            </div>
          </div>
          <Field label="Dynamics">
            <select value={n.dynamics} onChange={(e) => {
              // A bundle that covers less than the saved cap brings the cap down to what it covers.
              const dynamics = e.currentTarget.value;
              const { max } = pnpSpeedLimit({ dynamics }, options);
              setPnp(n.v_max_mps > max ? { dynamics, v_max_mps: max } : { dynamics });
            }} aria-label="ML driver dynamics bundle">
              <option value="">{pnp?.dynamics.length === 1 ? `auto (${pnp.dynamics[0]})` : "choose"}</option>
              {pnp?.dynamics.map((x) => <option key={x} value={x}>{bundleLabel(x)}</option>)}
            </select>
          </Field>
          {n.backend === "net" && (
            <Field label="Net bundle">
              <select value={n.perception} onChange={(e) => setPnp({ perception: e.currentTarget.value })} aria-label="ML driver perception bundle">
                <option value="">{pnp?.perception.length === 1 ? `auto (${pnp.perception[0]})` : "choose"}</option>
                {pnp?.perception.map((x) => <option key={x} value={x}>{bundleLabel(x)}</option>)}
              </select>
            </Field>
          )}
          <Field label="Planner file">
            <select value={n.params_file} onChange={(e) => setPnp({ params_file: e.currentTarget.value })} aria-label="ML driver planner file">
              <option value="">default</option>
              {(pnp?.params_files ?? []).map((x) => <option key={x} value={x}>{x}</option>)}
            </select>
          </Field>
          {(
            [
              ["dynamics_fast_mlp", "Fast MLP", "ML driver fast MLP"],
              ["dynamics_mlp_float32", "Float32 MLP", "ML driver float32 MLP"],
              ["driving_reference", "Driving reference and lap window", "ML driver driving reference"],
              ["dynamics_adaptation", "Adaptation", "ML driver dynamics adaptation"],
              ["rt_sched", "RT scheduling", "ML driver rt_sched"],
              ["recovery_off", "No reverse (recovery off)", "ML driver recovery off"],
            ] as const
          ).map(([key, label, aria]) => (
            <div class="field" key={key}>
              <span>{label}</span>
              <div class="seg" role="group" aria-label={aria}>
                {([false, true] as const).map((on) => (
                  <button key={String(on)} aria-pressed={n[key] === on} onClick={() => setPnp({ [key]: on })}>
                    {on ? "on" : "off"}
                  </button>
                ))}
              </div>
            </div>
          ))}
          <div class="field">
            <span>Lap learning</span>
            <div class="seg" role="group" aria-label="ML driver lap learning">
              {LAP_CHOICES.map((c) => (
                <button
                  key={c.id}
                  aria-pressed={lap === c.id}
                  disabled={c.id !== "off" && !lapModeOffered(options, c.id)}
                  onClick={() => setPnp({ ...lapChoicePatch(c.id), ...(c.id === "v1" && n.lap_source === "map_pose" ? { lap_source: "start_scan" as const } : {}), ...(c.id === "off" ? { v_lap1_mps: null } : {}), ...(c.id !== "v1" ? { dv1_variant: "registered" as const } : {}) })}
                >
                  {c.label}
                </button>
              ))}
            </div>
          </div>
          {pErr.lap_mode && <div class="why">{pErr.lap_mode}</div>}
          {lap !== "off" && (
            <>
              <NumRow
                label="Lap 1 cap"
                unit="m/s"
                value={n.v_lap1_mps}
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
                  min={CAP_STEP_RANGE[0]}
                  max={CAP_STEP_RANGE[1]}
                  step={0.05}
                  fallback={0.1}
                  defaultLabel="lap node (0.1)"
                  error={pErr.v_cap_step_mps}
                  onChange={(v) => setPnp({ v_cap_step_mps: v })}
                />
              )}
              <div class="field">
                <span>Lap source</span>
                <div class="seg" role="group" aria-label="ML driver lap source">
                  {(["start_scan", "map_pose", "camera"] as const).map((s) => (
                    <button
                      key={s}
                      aria-pressed={n.lap_source === s}
                      disabled={(s === "map_pose" && lap === "v1") || !lapSourceOffered(options, s)}
                      onClick={() => setPnp({ lap_source: s })}
                    >
                      {s}
                    </button>
                  ))}
                </div>
              </div>
              {pErr.lap_source && <div class="why">{pErr.lap_source}</div>}
              {lap === "v1" && (
                <>
                  {/* A select, not a row of buttons: the row clipped after K4 (owner, 2026-11-30). */}
                  <Field label="D v1 variant">
                    <select
                      value={n.dv1_variant}
                      onChange={(e) => setPnp({ dv1_variant: e.currentTarget.value as (typeof DV1_VARIANTS)[number] })}
                      aria-label="ML driver D v1 variant"
                    >
                      {DV1_VARIANTS.map((v) => (
                        <option key={v} value={v}>{v}</option>
                      ))}
                    </select>
                  </Field>
                  {n.dv1_variant === "K3" && <div class="sub">K3 was unsafe in sim (B11): start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K3s" && <div class="sub">K3s is a development fix of K3 (heavier gate cost and TTC margin, TTC warning zones, bound held after a doubtful lap), unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K4" && <div class="sub">K4 is K3s's lap parts with a gate barrier in the planner (charges only plans inside the TTC warning band) instead of the heavier gate cost, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K5" && <div class="sub">K5 is K4 with the gate barrier judged from the predicted pose of each plan step, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K6" && <div class="sub">K6 is K5 with the gate barrier on the first 4 plan steps; 0 TTC warnings in sim on the prototype stack where K3s warns, about as fast late in a run, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K7" && <div class="sub">K7 is K6 with the margin-driven bound (PLAN_PNP2 P4): each station's bound rises while its clearance and lateral margins are healthy and steps down locally on a caution, so it cannot lock where the planner is the limit. Development, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K8" && <div class="sub">K8 is K7 with the value updated every lap (PLAN_PNP2 P6): the planner's time to go comes from the newest 3 stored laps, and a plan that ends faster than any of them drove there pays for it. Development, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {n.dv1_variant === "K8M" && <div class="sub">K8M is K8 with memory proposals (PLAN_PNP2 P6, owner decision 4): the planner also tries 3 plans that replay the fastest stored lap's commands from where the car is, at 100, 90 and 110 percent speed, clipped to the cap and the bound. Development, unregistered: start with the speed cap, owner on the kill switch.</div>}
                  {pErr.dv1_variant && <div class="why">{pErr.dv1_variant}</div>}
                </>
              )}
              {n.lap_source === "camera" && (
                <>
                  <div class="field">
                    <span>Lap length check</span>
                    <div class="seg" role="group" aria-label="ML driver camera lap length check">
                      {([false, true] as const).map((ratio) => {
                        const isRatio = n.lap_length_ratio_min !== 0 || n.lap_length_ratio_max !== 0;
                        return (
                          <button
                            key={String(ratio)}
                            aria-pressed={isRatio === ratio}
                            onClick={() =>
                              setPnp(
                                ratio
                                  ? { lap_length_ratio_min: RATIO_BAND.min, lap_length_ratio_max: RATIO_BAND.max }
                                  : { lap_length_ratio_min: 0, lap_length_ratio_max: 0 },
                              )
                            }
                          >
                            {ratio ? `${RATIO_BAND.min} to ${RATIO_BAND.max} x reference` : "registered band"}
                          </button>
                        );
                      })}
                    </div>
                  </div>
                  {pErr.lap_length_ratio_min && <div class="why">{pErr.lap_length_ratio_min}</div>}
                </>
              )}
            </>
          )}
          <div class="field">
            <span>Camera lap counter</span>
            <div class="seg" role="group" aria-label="ML driver camera lap counter">
              {([true, false] as const).map((on) => (
                <button key={String(on)} aria-pressed={n.lap_counter === on} onClick={() => setPnp({ lap_counter: on, ...(on ? {} : { require_lap_counter: false, lap_rate_hz: 0 }) })}>
                  {on ? "on" : "off"}
                </button>
              ))}
            </div>
          </div>
          {n.lap_counter && (
            <>
              <div class="field">
                <span>Counter rate</span>
                <div class="seg" role="group" aria-label="ML driver camera lap counter rate">
                  {([0, 30] as const).map((hz) => (
                    <button key={hz} aria-pressed={n.lap_rate_hz === hz} onClick={() => setPnp({ lap_rate_hz: hz })}>
                      {hz === 0 ? "15 Hz (default)" : "30 Hz"}
                    </button>
                  ))}
                </div>
              </div>
              {pErr.lap_rate_hz && <div class="why">{pErr.lap_rate_hz}</div>}
            </>
          )}
          <div class="field">
            <span>Require the counter</span>
            <div class="seg" role="group" aria-label="ML driver require lap counter">
              {([false, true] as const).map((req) => (
                <button key={String(req)} aria-pressed={n.require_lap_counter === req} disabled={req && !n.lap_counter} onClick={() => setPnp({ require_lap_counter: req })}>
                  {req ? "yes" : "no"}
                </button>
              ))}
            </div>
          </div>
          {pErr.require_lap_counter && <div class="why">{pErr.require_lap_counter}</div>}
          <Field label="Shadow net">
            <select value={n.shadow_perception} onChange={(e) => setPnp({ shadow_perception: e.currentTarget.value })} aria-label="ML driver shadow net bundle">
              <option value="">none</option>
              {(pnp?.perception ?? []).map((x) => <option key={x} value={x}>{bundleLabel(x)}</option>)}
            </select>
          </Field>
          {pErr.shadow_perception && <div class="why">{pErr.shadow_perception}</div>}
          <Field label="Terminal value">
            <select value={n.terminal_value} onChange={(e) => setPnp({ terminal_value: e.currentTarget.value })} aria-label="ML driver terminal value bundle">
              <option value="">none</option>
              {(pnp?.terminal_value ?? []).map((x) => <option key={x} value={x}>{x}</option>)}
            </select>
          </Field>
          <div class="sub">PLAN_PNP2 P9, development, off by default: a bounded correction to the first-lap progress term.</div>
        </Card>

        <Card title="Racer" icon="flag" tools={reset("tracker")}>
          <Field label="Raceline">
            <select value={draft.tracker.raceline} onChange={(e) => edit(patch(draft, "tracker", { raceline: e.currentTarget.value }))} aria-label="Raceline">
              <option value="">choose</option>
              {options.racelines.map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
          <div class="sub">Needs Start mode: Localisation.</div>
        </Card>

        <Card title="Start car" icon="power" tools={reset("stack")}>
          <div class="field">
            <span>Start mode</span>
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
          </div>
          {draft.stack.mode === "localization" && (
            <Field label="Map">
              <select value={draft.stack.map} onChange={(e) => edit(patch(draft, "stack", { map: e.currentTarget.value }))} aria-label="Map">
                <option value="">choose</option>
                {options.maps.map((m) => <option key={m} value={m}>{m}</option>)}
              </select>
            </Field>
          )}
          <div class="sub">LiDAR and VESC. Applies at the next Start car.</div>
        </Card>
      </div>
    </div>
  );
}

function SaveBadge({ state, onLogs }: { state: SaveState; onLogs: () => void }) {
  if (state.kind === "saved") return <Pill view={{ level: "green", text: "Saved on the car" }} />;
  if (state.kind === "saving") return <Pill view={{ level: "busy", text: "Saving" }} />;
  if (state.kind === "invalid") return <Pill view={{ level: "amber", text: "Not saved: fix the red values", title: state.why }} />;
  return <ErrorBadge title={state.why} onClick={onLogs} />;
}

/** A slider and a number box for one value. Empty box (or reset) means the profile's own value. */
function NumRow(p: {
  label: string;
  unit: string;
  value: number | null;
  min: number;
  max: number;
  /** The number box may go above the slider's range (rarely needed values). */
  inputMax?: number;
  step: number;
  /** Where the slider rests while the value is the profile's own. */
  fallback: number;
  error?: string;
  nullable?: boolean;
  /** The profile may set its own value, so the resting slider position is not the real value. */
  fallbackUnknown?: boolean;
  /** What a null value means, when it is not "the profile" (for example "speed cap (0.5)"). */
  defaultLabel?: string;
  onChange: (v: number | null) => void;
}) {
  const nullable = p.nullable ?? true;
  const show = (v: number | null) => (v === null ? "" : String(Number(v.toFixed(3))));
  const [text, setText] = useState(show(p.value));
  useEffect(() => {
    const parsed = parseNum(text);
    if (parsed !== p.value && !(Number.isNaN(parsed) && p.value === null)) setText(show(p.value));
  }, [p.value]);
  const bad = !!p.error || Number.isNaN(parseNum(text));
  const isDefault = p.value === null;
  return (
    <div class={`numrow ${bad ? "bad" : ""}`}>
      <div class="numrow-head">
        <span>{p.label}</span>
        <span class={`numrow-val num ${isDefault ? "muted" : ""}`}>{isDefault ? (p.defaultLabel ?? (p.fallbackUnknown ? "profile" : `profile (${p.fallback})`)) : `${show(p.value)} ${p.unit}`}</span>
      </div>
      <div class="numrow-ctl">
        <input
          type="range"
          class={isDefault ? "dim" : ""}
          min={p.min}
          max={p.max}
          step={p.step}
          value={Math.min(p.max, Math.max(p.min, p.value ?? p.fallback))}
          aria-label={`${p.label} slider`}
          onInput={(e) => {
            const v = Number(e.currentTarget.value);
            setText(show(v));
            p.onChange(v);
          }}
        />
        <input
          type="number"
          inputMode="decimal"
          class="numbox"
          min={p.min}
          max={p.inputMax ?? p.max}
          step={p.step}
          value={text}
          placeholder={nullable ? "profile" : String(p.fallback)}
          aria-label={`${p.label} in ${p.unit}`}
          aria-invalid={bad}
          onInput={(e) => {
            const t = e.currentTarget.value;
            setText(t);
            const v = parseNum(t);
            if (v === null) p.onChange(nullable ? null : p.fallback);
            else if (!Number.isNaN(v)) p.onChange(v);
          }}
        />
        <button
          class="iconbtn"
          title={nullable ? "Back to the profile's value" : "Back to the default"}
          aria-label={`Reset ${p.label}`}
          disabled={nullable ? isDefault : p.value === p.fallback}
          onClick={() => {
            setText(nullable ? "" : show(p.fallback));
            p.onChange(nullable ? null : p.fallback);
          }}
        >
          <Icon name="reset" size={15} />
        </button>
      </div>
      {bad && <span class="field-err">{p.error ?? "not a number"}</span>}
    </div>
  );
}
