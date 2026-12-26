// The Drive tab. Idle: a status row, Start car, the camera options and the three drive tiles.
// While something drives, the tiles give way to a run panel with live values and one Stop driving.
// Nothing here asks for a tick: what blocks disables the tiles with the reason, everything else is
// a caution shown under them. Every state follows what the car reports.

import { useEffect, useState } from "preact/hooks";
import type { Status } from "./api";
import { useApp, useNow, useStore, type Ctx } from "./ctx";
import { DEFAULT_BATTERY, batteryReading, fmt } from "./model";
import { blockedWords, OtherDrives, ParkControls, useDriveStarter, type DriveBody } from "./modes";
import { opSteps, usualSeconds, type Op, type OpKind } from "./ops";
import {
  gapBody,
  gapSummary,
  gapWhy,
  pnpBody,
  pnpSummary,
  pnpWhy,
  runVariantTag,
  stackBody,
  trackerBody,
  trackerSummary,
  trackerWhy,
} from "./prefs";
import { ActionButton, Card, Icon, InlineError, Light, SkeletonCard, Spinner, StepList, Toggle, type IconName } from "./ui";
import {
  ageLabel,
  batteryWord,
  blockFix,
  cautionText,
  driveState,
  elapsedLabel,
  freshness,
  modeLabel,
  modeMatches,
  readiness,
  readyPill,
  serviceState,
  stackState,
} from "./view";

export function DriveTab() {
  const c = useApp();
  const { status, options } = c;
  useStore((cb) => c.ops.subscribe(cb));
  const [more, setMore] = useState(false);

  if (!status || !options) {
    return (
      <div class="dash" aria-busy="true">
        <SkeletonCard lines={2} />
        <SkeletonCard lines={4} />
      </div>
    );
  }

  const d = driveState(status, c.ops);
  const external = status.drive.external ?? [];
  const driving = d.state !== "idle" || external.length > 0;

  return (
    <div class="dash">
      {driving && <RunPanel />}

      <Card
        title={driving ? "Car" : "Drive"}
        icon="wheel"
        label="Drive"
        tools={
          <button class="btn ghost sm" onClick={() => c.setTab("tune")}>
            <Icon name="sliders" />
            Tune
          </button>
        }
      >
        <StatusRow />
        <CarRow />
        {!driving && (
          <>
            <CameraOptions />
            <Tiles />
            <Cautions status={status} />
          </>
        )}
      </Card>

      <details class="more" onToggle={(e) => setMore((e.currentTarget as HTMLDetailsElement).open)}>
        <summary>
          More modes <span class="muted">park, wall follow, ML policy, spiderbot</span>
        </summary>
        {more && (
          <div class="grid">
            <OtherDrives />
          </div>
        )}
      </details>
    </div>
  );
}

// -- status and the car --------------------------------------------------------------------------

function StatusRow() {
  const c = useApp();
  const status = c.status!;
  const stack = stackState(status, c.ops);
  const cams = serviceState(status.cameras.running, c.ops, ["cameras-start"], ["cameras-stop"]);
  const safety = status.checks.checks.find((x) => x.id === "safety")?.level ?? "amber";
  const ready = readyPill(status);
  const carLight = !c.agentUp
    ? { level: "amber" as const, text: "Offline", busy: true }
    : stack === "stopping"
      ? { level: "info" as const, text: "Stopping", busy: true }
      : stack === "starting" || stack === "restarting" || (stack === "on" && c.quiet && ready.level !== "green")
        ? { level: "info" as const, text: "Starting", busy: true }
        : stack === "off"
          ? { level: "off" as const, text: "Off" }
          : !c.link.connected
            ? { level: "amber" as const, text: "No live data" }
            : { level: ready.level as "green" | "amber" | "red", text: ready.text };
  const safetyLight = !status.stack.running
    ? { level: "off" as const, text: "Off" }
    : safety === "green"
      ? { level: "green" as const, text: "OK" }
      : c.quiet
        ? { level: "info" as const, text: "Starting" }
        : { level: safety, text: safety === "red" ? "Down" : "Check" };
  const camLight =
    cams === "on"
      ? { level: "green" as const, text: status.cameras.record === false ? "On" : "Recording" }
      : cams === "off"
        ? { level: "off" as const, text: "Off" }
        : { level: "info" as const, text: cams === "starting" ? "Starting" : "Stopping", busy: true };
  return (
    <div class="status-row">
      <Light label="Car" icon="car" {...carLight} />
      <Light label="Safety" icon="shield" {...safetyLight} />
      <Light label="Camera" icon="camera" {...camLight} />
    </div>
  );
}

const CAR_OPS: OpKind[] = ["stack-start", "stack-stop", "stack-restart", "cameras-start", "cameras-stop"];

/** Start or Stop car, and beside it the fixed place where their progress and failures show. */
function CarRow() {
  const c = useApp();
  const { api, prefs, status } = c;
  const stack = stackState(status, c.ops);
  const [armed, setArmed] = useState(false);
  useEffect(() => {
    if (!armed) return;
    const t = setTimeout(() => setArmed(false), 4000);
    return () => clearTimeout(t);
  }, [armed]);

  // failures are read from the operations, which are kept until dismissed
  const quietly = (p: Promise<unknown>) => void p.catch(() => undefined);
  const startCar = () =>
    quietly(
      c.runOp({ kind: "stack-start", title: "Starting the car" }, async () => {
        const reply = await api.startStack(stackBody(prefs));
        // the cameras follow once the stack was accepted (a failed start leaves them off)
        if (!status?.cameras.running && !c.ops.activeOf("cameras-start")) {
          quietly(c.runOp({ kind: "cameras-start" }, () => api.startCameras()));
        }
        return reply;
      }),
    );
  const stopCar = () => {
    if (!armed) return setArmed(true);
    setArmed(false);
    if (status?.cameras.running) quietly(c.runOp({ kind: "cameras-stop" }, () => api.stopCameras()));
    quietly(c.runOp({ kind: "stack-stop", title: "Stopping the car" }, () => api.stopStack()));
  };

  const starting = stack === "starting" || stack === "restarting";
  const stopping = stack === "stopping";
  return (
    <div class="car-row">
      {(stack === "on" && !starting) || stopping ? (
        <button class={`btn lg ${armed ? "confirming" : ""}`} disabled={stopping || !c.agentUp} aria-busy={stopping} onClick={stopCar}>
          {stopping ? <Spinner /> : <Icon name="power" />}
          {stopping ? "Stopping..." : armed ? "Stop car? Recording ends" : "Stop car"}
        </button>
      ) : (
        <button class="btn primary lg" disabled={starting || !c.agentUp || !c.prefsLoaded} aria-busy={starting} onClick={startCar}>
          {starting ? <Spinner /> : <Icon name="power" />}
          {starting ? "Starting..." : "Start car"}
        </button>
      )}
      <CarProgress />
    </div>
  );
}

function CarProgress() {
  const c = useApp();
  const list = c.ops.all().filter((o) => CAR_OPS.includes(o.kind));
  const failed = list.filter((o) => o.phase === "failed" || o.phase === "timeout");
  // the stack leads; the cameras only show when they are all there is
  const active = list.filter((o) => o.phase === "requesting" || o.phase === "waiting");
  const main = active.find((o) => o.kind.startsWith("stack")) ?? active[0];
  return (
    <div class="car-progress" aria-live="polite">
      {main ? (
        <Progress op={main} />
      ) : failed.length === 0 ? (
        <span class="muted">{restingWords(c)}</span>
      ) : null}
      {failed.map((o) => (
        <InlineError key={o.id} text={`${o.title} failed: ${o.error ?? "no reason given"}`} onDismiss={() => c.ops.dismiss(o.id)} />
      ))}
    </div>
  );
}

/** What the progress area says when nothing is in progress. */
function restingWords(c: Ctx): string {
  const status = c.status!;
  if (!c.agentUp) return "Car offline, last known state shown";
  if (!status.stack.running) return "Car is off";
  if (c.quiet) return "Car starting";
  const r = readiness(status).state;
  return r === "ready" ? "Car ready" : r === "warnings" ? "Car ready, with warnings" : "Car on, cannot drive yet";
}

function Progress({ op }: { op: Op }) {
  const c = useApp();
  const now = useNow(500);
  const usual = usualSeconds(c.durations, op.kind);
  const steps = opSteps(op, { status: c.status, linkConnected: c.link.connected, bags: c.bags });
  return (
    <>
      <div class="progress-head">
        <b>{op.title}</b>
        <span class="num muted">
          {elapsedLabel(now - op.startedAt)}
          {usual !== null && `, usually about ${usual} s`}
        </span>
      </div>
      <StepList steps={steps.slice(1)} />
    </>
  );
}

function CameraOptions() {
  const c = useApp();
  const { status, prefs } = c;
  const running = !!status?.cameras.running;
  const record = running && status?.cameras.record != null ? status.cameras.record : prefs.record_camera;
  const locked = running || !c.prefsLoaded || !c.agentUp;
  return (
    <details class="camopts">
      <summary>
        Camera options{" "}
        <span class="muted">
          {record ? "recorded" : "not recorded"}, CSI {prefs.camera_csi ? "on" : "off"}, USB {prefs.camera_usb_fps ?? 60} fps
        </span>
      </summary>
      <div class="camopts-body">
        <Toggle label="Record camera" checked={record} disabled={locked} onChange={(next) => c.savePrefs({ ...prefs, record_camera: next })} />
        <Toggle label="CSI camera" checked={prefs.camera_csi} disabled={locked} onChange={(next) => c.savePrefs({ ...prefs, camera_csi: next })} />
        <Toggle
          label="USB 30 fps"
          checked={prefs.camera_usb_fps === 30}
          disabled={locked}
          onChange={(next) => c.savePrefs({ ...prefs, camera_usb_fps: next ? 30 : null })}
        />
      </div>
      <p class="sub">
        {running ? "Set these before Start car. " : ""}LiDAR and telemetry always record. CSI off saves CPU for ML driver runs. The lap counter needs
        at least 30 fps.
      </p>
    </details>
  );
}

// -- cautions ------------------------------------------------------------------------------------

/** What is not green. Blocks come with a fix; cautions never stop anything. */
function Cautions({ status }: { status: Status }) {
  const c = useApp();
  // with the car off every check is red by design, and while it starts red means nothing yet
  if (!status.stack.running || c.quiet) return null;
  const r = readiness(status);
  if (r.state === "ready") return null;
  return (
    <ul class="cautions" aria-label="Warnings" aria-live="polite">
      {r.blocks.map((x) => (
        <li key={x.id} class="block">
          <Icon name="x" />
          <span>
            <b>Cannot drive.</b> {cautionText(x)}. {blockFix(x)}
          </span>
        </li>
      ))}
      {r.warnings.map((x) => (
        <li key={x.id} class={x.level === "red" ? "strong" : ""}>
          <Icon name="warn" />
          <span>{cautionText(x)}</span>
        </li>
      ))}
    </ul>
  );
}

// -- tiles ---------------------------------------------------------------------------------------

/** A reason that is fixed on the Tune tab rather than by the car. */
const needsSetup = (why: string) => why.startsWith("Pick ") || why.startsWith("Fix ") || why.startsWith("Needs a map");

function Tiles() {
  const c = useApp();
  const { options, prefs, status } = c;
  const { drive } = useDriveStarter();
  const blocked = blockedWords(c);
  return (
    <div class="tiles">
      <Tile
        mode="gap_follow"
        label="Gap follow"
        icon="route"
        summary={gapSummary(prefs)}
        blocked={blocked}
        setup={gapWhy(prefs, options)}
        onStart={() => drive("gap follow", gapBody(prefs) as DriveBody)}
      />
      <Tile
        mode="pnp"
        label="ML driver"
        icon="chip"
        summary={pnpSummary(prefs, options)}
        blocked={blocked}
        setup={pnpWhy(prefs, options)}
        onStart={() => drive("ML driver", pnpBody(prefs, options) as DriveBody)}
      />
      <Tile
        mode="tracker"
        label="Racer"
        icon="flag"
        summary={trackerSummary(prefs)}
        blocked={blocked}
        setup={trackerWhy(prefs, status)}
        onStart={() => drive("racer", trackerBody(prefs) as DriveBody)}
      />
    </div>
  );
}

/** One big drive button: what it will run with, or why it cannot, or where to set it up. */
function Tile(p: {
  mode: string;
  label: string;
  icon: IconName;
  summary: string;
  blocked: string;
  setup: string;
  onStart: () => Promise<unknown>;
}) {
  const c = useApp();
  // kept in the operation, not the tile, so the reason survives a tab switch
  const op = c.ops.all().find((o) => o.kind === "drive-start" && o.target === p.mode);
  const pending = op?.phase === "requesting" || op?.phase === "waiting";
  const failed = op && (op.phase === "failed" || op.phase === "timeout") ? op : null;
  const link = !pending && needsSetup(p.setup);
  const why = p.blocked || p.setup;
  const state = pending ? "starting" : link ? "setup" : why ? "blocked" : "idle";
  const sub = pending ? "Starting..." : link ? p.setup : why || p.summary;
  return (
    <div class="tile-wrap">
      <button
        class={`tile ${state}`}
        disabled={pending || (!link && !!why)}
        aria-busy={pending}
        aria-label={`${p.label}: ${sub}`}
        title={link ? "Open Tune" : why || p.summary}
        onClick={() => (link ? c.setTab("tune") : void p.onStart().catch(() => undefined))}
      >
        <span class="tile-ic">{pending ? <Spinner /> : <Icon name={link ? "sliders" : p.icon} size={24} />}</span>
        <span class="tile-name">{p.label}</span>
        <span class="tile-sub">{sub}</span>
      </button>
      {failed && <InlineError text={failed.error ?? "Did not start"} onDismiss={() => c.ops.dismiss(failed.id)} />}
    </div>
  );
}

// -- the run panel -------------------------------------------------------------------------------

function RunPanel() {
  const c = useApp();
  const status = c.status!;
  const d = driveState(status, c.ops);
  const external = status.drive.external ?? [];
  const mode = d.mode ?? external[0]?.mode ?? "";
  const tag = d.mode ? runVariantTag(c.prefs, d.mode) : "";
  const word = d.state === "starting" ? "Starting" : d.state === "stopping" ? "Stopping" : c.agentUp ? "Driving" : "Last seen driving";
  const busy = d.state === "starting" || d.state === "stopping";
  return (
    <section class={`card runpanel ${busy ? "busy" : c.agentUp ? "" : "lost"}`} aria-label="Run">
      <header>
        {busy ? <Spinner /> : c.agentUp ? <span class="ldot pulse" /> : <Icon name="warn" size={16} />}
        <h2>
          <span role="status">
            {word} {modeLabel(mode)}
          </span>
        </h2>
        {tag && <span class="tag quiet" title="From the saved Tune settings">{tag}</span>}
        {external.length > 0 && <span class="tag quiet">terminal</span>}
        <Elapsed />
      </header>
      <Speed />
      <dl class="run-stats">
        <Laps />
        <Battery />
      </dl>
      <Cautions status={status} />
      {modeMatches(d.mode, "park") && d.state === "running" && <ParkControls />}
      <StopDriving />
      <ActionButton
        label="Mark"
        icon="flag"
        pendingLabel="Marking..."
        successLabel="Marked"
        block
        title="Mark this moment in the bag, for example when the car clicks or wobbles"
        ariaLabel="Mark this moment in the bag"
        onAction={() => c.api.markRun()}
      />
      <div class="sub center">Software stop (Esc). The radio kill always works.</div>
    </section>
  );
}

function StopDriving() {
  const c = useApp();
  const stopping = !!c.ops.activeOf("stop-all");
  // never disabled: every press sends again
  return (
    <button class="btn stop-driving block" aria-busy={stopping} onClick={() => void c.stopAll().catch(() => undefined)}>
      {stopping ? <Spinner /> : <Icon name="stop" />}
      {stopping ? "Stopping..." : "Stop driving"}
    </button>
  );
}

function Elapsed() {
  const c = useApp();
  const now = useNow(1000);
  if (c.driveSince === null) return null;
  return (
    <span class="elapsed num" title="Since this app saw the drive running">
      {elapsedLabel(now - c.driveSince)}
    </span>
  );
}

function Speed() {
  const c = useApp();
  const now = useNow(200);
  const s = freshness(c.live.speed, now);
  return (
    <div class={`run-speed ${s.stale ? "stale" : ""}`}>
      <span class="num">{fmt(s.value, 2)}</span>
      <small>
        m/s{s.stale ? `, ${ageLabel(s.ageS)}` : ""}
      </small>
    </div>
  );
}

function Stat({ label, value, stale }: { label: string; value: string; stale?: boolean }) {
  return (
    <div class={`stat ${stale ? "stale" : ""}`}>
      <dt>{label}</dt>
      <dd class="num">{value}</dd>
    </div>
  );
}

function Laps() {
  const c = useApp();
  const now = useNow(200);
  const f = freshness(c.live.lap, now);
  // a count left over from before this drive is not this drive's
  const lap = c.live.lap && c.driveSince !== null && c.live.lap.at >= c.driveSince ? f.value : null;
  const age = lap && f.stale ? ` (${ageLabel(f.ageS)})` : "";
  const time = (s: number | null | undefined) => (s === null || s === undefined ? "--" : `${s.toFixed(2)} s`);
  return (
    <>
      <Stat label={`Laps${age}`} value={lap ? String(lap.laps) : "--"} stale={!lap || f.stale} />
      <Stat label="Last lap" value={time(lap?.lastLapS)} stale={!lap || f.stale} />
      <Stat label="Best lap" value={time(lap?.bestLapS)} stale={!lap || f.stale} />
    </>
  );
}

function Battery() {
  const c = useApp();
  const now = useNow(200);
  const f = freshness(c.live.voltage, now);
  const b = batteryReading(f.value, { ...DEFAULT_BATTERY, cells: c.status?.thresholds.battery_cells ?? 3 });
  const word = f.value === null || f.stale ? "" : batteryWord(b.level);
  return (
    <div class={`stat ${f.stale ? "stale" : word ? `lvl-${b.level}` : ""}`}>
      <dt>Battery{f.stale && f.value !== null ? ` (${ageLabel(f.ageS)})` : ""}</dt>
      <dd class="num">
        {f.value === null ? "--" : `${f.value.toFixed(1)} V`}
        {word && ` ${word}`}
      </dd>
    </div>
  );
}
