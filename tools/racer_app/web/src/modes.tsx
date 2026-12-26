// Starting drives, shared by every place a drive can start, and the cards for the less common
// modes (park, wall follow, ML policy, spiderbot) under "More modes" on the Drive tab. The agent
// enforces the safety gating; warnings never block.

import type { ComponentChildren } from "preact";
import { useState } from "preact/hooks";
import type { Options } from "./api";
import { useApp, type Ctx } from "./ctx";
import { ActionButton, Card, SkeletonCard, StateBadge } from "./ui";
import { driveBlocked, driveState, modeLabel, modeMatches, readiness } from "./view";

export type DriveBody = Parameters<ReturnType<typeof useApp>["api"]["startDrive"]>[0];

/**
 * Sent with every start: warnings never block here (the agent logs them). The car's older agent
 * builds need these two fields to start past a warning; newer ones ignore them.
 */
export const OVERRIDE = { override: true, override_reason: "warnings shown in the app" } as const;

/** `drive(label, body)` starts a drive as an operation: shown at once, confirmed by the status. */
export function useDriveStarter() {
  const c = useApp();
  const drive = (label: string, body: DriveBody) =>
    c.runOp({ kind: "drive-start", title: `Starting ${label}`, target: body.mode }, () => c.api.startDrive({ ...body, ...OVERRIDE }));
  return { drive };
}

/** Why no drive can start right now, in the words of the Drive tab, or "". */
export function blockedWords(c: Ctx): string {
  const why = driveBlocked(c.status, c.ops, c.agentUp);
  if (why === "Start the stack first") return "Start car first";
  if (why === "Stack starting") return "Car starting";
  if (why === "Stack stopping") return "Car stopping";
  const m = /^(\S+) is running( from a terminal)?$/.exec(why);
  if (m) return `${modeLabel(m[1])} is running${m[2] ?? ""}`;
  if (why) return why;
  const blocks = c.status ? readiness(c.status).blocks : [];
  if (!blocks.length) return "";
  return c.quiet ? "Car starting" : `Cannot drive: ${blocks.map((b) => b.label).join(", ")}`;
}

/** Park, turn around and abort, while the park launch runs. */
export function ParkControls() {
  const c = useApp();
  const command = (name: string) => c.act(() => c.api.park(name, OVERRIDE.override, OVERRIDE.override_reason), `Park ${name}`);
  return (
    <div class="inner-row">
      <ActionButton label="Park" pendingLabel="Sending..." variant="primary" onAction={() => command("start")} />
      <ActionButton label="3-point turn" pendingLabel="Sending..." onAction={() => command("three_point_turn")} />
      <ActionButton label="Abort" pendingLabel="Sending..." onAction={() => c.act(() => c.api.park("abort"), "Park abort")} />
    </div>
  );
}

export function Field({ label, value, children }: { label: string; value?: string; children: ComponentChildren }) {
  return (
    <label class="field">
      <span>
        {label}
        {value && <span class="val num">{value}</span>}
      </span>
      {children}
    </label>
  );
}

export function ModeCard(p: {
  mode: string;
  title: string;
  info: string;
  blocked: string;
  /** A reason from this card's own inputs (nothing chosen yet). */
  extra?: string;
  /** The feature is not available on this car at all. */
  unavailable?: string;
  onStart: () => Promise<unknown>;
  children?: ComponentChildren;
  /** Extra buttons shown while this mode runs. */
  runningControls?: ComponentChildren;
}) {
  const c = useApp();
  const d = driveState(c.status, c.ops);
  const mine = modeMatches(d.mode, p.mode);
  const running = mine && d.state === "running";
  const starting = mine && d.state === "starting";
  const stopping = mine && d.state === "stopping";
  const why = p.unavailable || p.blocked || p.extra || "";
  const state = running ? "running" : starting ? "starting" : stopping ? "stopping" : p.unavailable || p.blocked ? "blocked" : "idle";
  const badge =
    state === "running" ? "Running" : state === "starting" ? "Starting..." : state === "stopping" ? "Stopping..." : p.unavailable ? "Unavailable" : "Idle";
  return (
    <Card title={p.title} info={p.info} class={`state-${state}`} badge={<StateBadge kind={state}>{badge}</StateBadge>} label={p.title}>
      {p.children}
      {running && p.runningControls}
      {running || stopping ? (
        <ActionButton
          label="Stop"
          pendingLabel="Stopping..."
          variant="danger"
          size="lg"
          block
          disabled={stopping}
          onAction={() => c.stopAll()}
          ariaLabel={`Stop ${p.title}`}
        />
      ) : (
        <ActionButton
          label="Start"
          pendingLabel="Starting..."
          successLabel="Started"
          variant="primary"
          size="lg"
          block
          disabled={starting || !!why}
          title={why || undefined}
          onAction={p.onStart}
          ariaLabel={`Start ${p.title}`}
        />
      )}
      <div class="why" aria-live="polite">
        {!running && !starting && !stopping && why}
        {starting && "Waiting for the car"}
      </div>
    </Card>
  );
}

/** Park, wall follow, the ML policy and the spiderbot: the Drive tab's "More modes". */
export function OtherDrives() {
  const c = useApp();
  const { status, options } = c;
  const { drive } = useDriveStarter();
  const [parkProfile, setParkProfile] = useState("floor-2026-10-07");
  const [mlRaceline, setMlRaceline] = useState("");
  const [policyName, setPolicyName] = useState("");
  const [patrol, setPatrol] = useState("");
  const [rule, setRule] = useState("arms_raised");
  const [patrolSpeed, setPatrolSpeed] = useState(0.5);

  if (!status || !options) return <SkeletonCard lines={2} />;

  const blocked = blockedWords(c);
  const policy = options.policy ?? status.policy;
  const spiderbot = status.spiderbot ?? options.spiderbot ?? null;
  const speedRange = options.spiderbot_speed_range ?? [0.1, 1.0];

  return (
    <>
      <ParkCard
        blocked={blocked}
        profile={parkProfile}
        setProfile={setParkProfile}
        options={options}
        onStart={() => drive("park", { mode: "park", profile: parkProfile })}
      />

      <ModeCard
        mode="wall_follow"
        title="Wall follow"
        info="Keeps a fixed distance to the wall on one side."
        blocked={blocked}
        onStart={() => drive("wall follow", { mode: "wall_follow" })}
      />

      <ModeCard
        mode="ml_policy"
        title="ML policy"
        info="Tracker plus a bounded learned residual. Same localisation needs as the tracker. The policy node refuses to start on any mismatch with this car's parameters. First trials: wheels off the ground, hand on the knob."
        blocked={blocked}
        unavailable={policy?.available ? "" : (policy?.reason ?? "No usable policy")}
        extra={mlRaceline ? ((policy?.valid.length ?? 0) > 1 && !policyName ? "Choose a policy" : "") : "Choose a raceline"}
        onStart={() => drive("ML policy", { mode: "ml_policy", raceline: mlRaceline, policy: policyName })}
      >
        <div class="controls">
          <Field label="Policy">
            <select value={policyName} onChange={(e) => setPolicyName(e.currentTarget.value)} aria-label="ML policy" disabled={!policy?.available}>
              <option value="">{policy?.available ? (policy.valid.length > 1 ? "choose" : "default") : "none usable"}</option>
              {policy?.valid.map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
          <Field label="Raceline">
            <select value={mlRaceline} onChange={(e) => setMlRaceline(e.currentTarget.value)} aria-label="ML policy raceline" disabled={!policy?.available}>
              <option value="">choose</option>
              {options.racelines.map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
        </div>
      </ModeCard>

      <ModeCard
        mode="spiderbot"
        title="Spiderbot"
        info="Patrols the loop on the map. Stops, turns to face a person who holds the pose, raises an alert, then resumes. Needs localisation and perception running. Goes through the safety node like every other drive."
        blocked={blocked}
        unavailable={spiderbot?.available ? "" : (spiderbot?.reason ?? "Unavailable")}
        extra={patrol ? "" : "Choose a patrol"}
        onStart={() => drive("spiderbot", { mode: "spiderbot", patrol, rule, speed_mps: patrolSpeed })}
      >
        <div class="controls">
          <Field label="Patrol">
            <select value={patrol} onChange={(e) => setPatrol(e.currentTarget.value)} aria-label="Patrol" disabled={!spiderbot?.available}>
              <option value="">choose</option>
              {(options.patrols ?? []).map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
          <Field label="Pose">
            <select value={rule} onChange={(e) => setRule(e.currentTarget.value)} aria-label="Pose rule" disabled={!spiderbot?.available}>
              {(options.spiderbot_rules ?? ["arms_raised"]).map((x) => <option key={x}>{x}</option>)}
            </select>
          </Field>
          <Field label="Speed (m/s)">
            <input
              type="number"
              aria-label="Patrol speed in metres per second"
              min={speedRange[0]}
              max={speedRange[1]}
              step={0.1}
              value={patrolSpeed}
              disabled={!spiderbot?.available}
              onInput={(e) => setPatrolSpeed(Number(e.currentTarget.value))}
            />
          </Field>
        </div>
      </ModeCard>
    </>
  );
}

function ParkCard(p: {
  blocked: string;
  profile: string;
  setProfile: (v: string) => void;
  options: Options;
  onStart: () => Promise<unknown>;
}) {
  return (
    <ModeCard
      mode="park"
      title="Park"
      info="Launches the parking behaviour, then Park runs the manoeuvre and Three-point turn turns around. Abort stops the manoeuvre."
      blocked={p.blocked}
      onStart={p.onStart}
      runningControls={<ParkControls />}
    >
      <Field label="Profile">
        <select value={p.profile} onChange={(e) => p.setProfile(e.currentTarget.value)} aria-label="Park profile">
          {p.options.park_profiles.map((x) => <option key={x}>{x}</option>)}
        </select>
      </Field>
    </ModeCard>
  );
}
