// The System tab (the gear at the bottom of the sidebar): health, services (car software with its
// start options, cameras, perception, start at boot, reboot, shut down, connection) and logs.

import { useEffect, useState } from "preact/hooks";
import { useApp, useNow, useRunner, type SystemSection } from "./ctx";
import { HealthSection, LogsSection } from "./LogsTab";
import { ActionButton, Card, Icon, SkeletonCard, Spinner, StateBadge, Toggle } from "./ui";
import { elapsedLabel, serviceState, stackState, type ServiceState } from "./view";

function badge(st: ServiceState | "restarting", on = "Running", off = "Off") {
  if (st === "on") return <StateBadge kind="running">{on}</StateBadge>;
  if (st === "off") return <StateBadge kind="idle">{off}</StateBadge>;
  const text = st === "starting" ? "Starting..." : st === "restarting" ? "Restarting..." : "Stopping...";
  return <StateBadge kind={st === "stopping" ? "stopping" : "starting"}>{text}</StateBadge>;
}

const SECTIONS: { id: SystemSection; label: string }[] = [
  { id: "health", label: "Health" },
  { id: "services", label: "Services" },
  { id: "logs", label: "Logs" },
];

export function SystemTab() {
  const c = useApp();
  return (
    <div class="stack-col">
      <div class="seg" role="group" aria-label="System sections">
        {SECTIONS.map((s) => (
          <button key={s.id} aria-pressed={c.section === s.id} onClick={() => c.setTab(s.id)}>{s.label}</button>
        ))}
      </div>
      {c.section === "health" && <HealthSection />}
      {c.section === "services" && <ServicesSection />}
      {c.section === "logs" && <LogsSection />}
    </div>
  );
}

type State = ServiceState | "restarting";

const BUSY_LABEL: Partial<Record<State, string>> = { starting: "Starting...", stopping: "Stopping...", restarting: "Restarting..." };

/**
 * The one button of a service: Start while it is off, Stop while it is on, a spinner while it
 * changes. It stays mounted through all three, so a failed request keeps its reason under it.
 */
function ServiceButton(p: {
  name: string;
  state: State;
  onStart: () => Promise<unknown>;
  onStop: () => Promise<unknown>;
  /** Stop asks twice, with this text. */
  confirmStop?: string;
  stoppingLabel?: string;
  /** Why Start or Stop cannot be pressed, in words; "" when it can. */
  why: string;
}) {
  const runner = useRunner();
  const [armed, setArmed] = useState(false);
  useEffect(() => {
    if (!armed) return;
    const t = setTimeout(() => setArmed(false), 4000);
    return () => clearTimeout(t);
  }, [armed]);
  useEffect(() => setArmed(false), [p.state]);
  const pending = runner.state.phase === "pending";
  const on = p.state === "on";
  const busy =
    (p.state === "stopping" && p.stoppingLabel) || BUSY_LABEL[p.state] || (pending ? (on ? "Stopping..." : "Starting...") : "");
  const click = () => {
    if (on && p.confirmStop && !armed) return setArmed(true);
    setArmed(false);
    void runner.run(async () => (await (on ? p.onStop() : p.onStart())) as { message?: string } | void);
  };
  const variant = armed ? "armed" : on ? "danger" : "primary";
  return (
    <div class="action">
      <button
        class={`btn ${busy ? "is-pending" : variant}`}
        disabled={!!busy || !!p.why}
        aria-busy={!!busy}
        aria-label={`${on ? "Stop" : "Start"} ${p.name}`}
        onClick={click}
      >
        {busy ? <><Spinner />{busy}</> : armed ? p.confirmStop : on ? "Stop" : "Start"}
      </button>
      {!busy && p.why && <div class="why">{p.why}</div>}
      {runner.state.phase === "error" && (
        <div class="inline-error" role="alert">
          <Icon name="warn" />
          <span>{runner.state.error}</span>
        </div>
      )}
    </div>
  );
}

/** What the running car software was started with, in words. */
function runningWith(flags: Record<string, string>): string {
  if (Object.keys(flags).length === 0) return "Running with the default options.";
  const parts = [flags.lidar === "true" ? "LiDAR on" : "LiDAR off", flags.vesc === "true" ? "VESC on" : "VESC off"];
  const map = flags.map ? ` on map ${flags.map}` : "";
  parts.push(flags.localization === "true" ? `localisation${map}` : flags.mapping === "true" ? "mapping" : "teleop mode");
  return `Running with ${parts.join(", ")}.`;
}

const MODE_NAMES = { plain: "Teleop", mapping: "Mapping", localization: "Localisation" } as const;

function ServicesSection() {
  const c = useApp();
  const now = useNow(1000);
  const { status, options, api } = c;
  const [lidar, setLidar] = useState(true);
  const [vesc, setVesc] = useState(true);
  const [mode, setMode] = useState<"plain" | "mapping" | "localization">("plain");
  const [map, setMap] = useState("");
  const [mapName, setMapName] = useState("");
  const [optionsOpen, setOptionsOpen] = useState(false);

  if (!status) {
    return (
      <div class="grid">
        {Array.from({ length: 4 }, (_, i) => <SkeletonCard key={i} lines={2} />)}
      </div>
    );
  }

  const stack = stackState(status, c.ops);
  const cams = serviceState(status.cameras.running, c.ops, ["cameras-start"], ["cameras-stop"]);
  const perc = status.perception ?? options?.perception;
  const percState = serviceState(perc?.running ?? false, c.ops, ["perception-start"], ["perception-stop"]);
  const off = !c.agentUp;
  const offline = off ? "Car offline" : "";
  const flags = status.stack.flags;
  const stopOp = c.ops.activeOf("stack-stop", "stack-restart");
  const needMap = mode === "localization" && !map;
  const percWhy =
    offline || (percState !== "off" ? "" : !perc?.available ? `Unavailable: ${perc?.reason ?? "unknown"}` : !status.cameras.running ? "Start the cameras first" : "");

  return (
    <div class="svc">
      <h2 class="section">Software</h2>
      <div class="grid">
        <Card
          title="Car software"
          info="Starts the car software (a container) with the bag recorder. Stopping waits for the recorder to close the bag, which takes minutes for a big one: do not unplug anything."
          badge={badge(stack)}
        >
          {stack === "off" && (
            <details class="more" open={optionsOpen || needMap} onToggle={(e) => setOptionsOpen(e.currentTarget.open)}>
              <summary>
                Start options: {MODE_NAMES[mode]}{lidar ? "" : ", no LiDAR"}{vesc ? "" : ", no VESC"}
              </summary>
              <div class="svc-options">
                <div class="inner-row">
                  <label class="check"><input type="checkbox" checked={lidar} onChange={(e) => setLidar(e.currentTarget.checked)} /> LiDAR</label>
                  <label class="check"><input type="checkbox" checked={vesc} onChange={(e) => setVesc(e.currentTarget.checked)} /> VESC</label>
                </div>
                <div class="seg" role="group" aria-label="Car software mode">
                  {(Object.keys(MODE_NAMES) as (keyof typeof MODE_NAMES)[]).map((m) => (
                    <button key={m} aria-pressed={mode === m} onClick={() => setMode(m)}>{MODE_NAMES[m]}</button>
                  ))}
                </div>
                {mode === "localization" && (
                  <label class="field">
                    <span>Map</span>
                    <select value={map} onChange={(e) => setMap(e.currentTarget.value)} aria-label="Map">
                      <option value="">choose a map</option>
                      {options?.maps.map((m) => <option key={m} value={m}>{m}</option>)}
                    </select>
                  </label>
                )}
              </div>
            </details>
          )}
          {stack === "on" && <div class="sub">{runningWith(flags)}</div>}
          <ServiceButton
            name="car software"
            state={stack}
            confirmStop="Stop? Recording ends."
            stoppingLabel="Closing the bag..."
            why={offline || (stack === "off" && needMap ? "Choose a map under Start options" : "")}
            onStart={() =>
              c.runOp({ kind: "stack-start" }, () =>
                api.startStack({ lidar, vesc, mapping: mode === "mapping", localization: mode === "localization", map: mode === "localization" ? map : "" }),
              )
            }
            onStop={() => c.runOp({ kind: "stack-stop" }, () => api.stopStack())}
          />
          {/* Kept mounted so a failed restart keeps its reason. */}
          <div hidden={stack !== "on"}>
            <ActionButton
              label="Restart"
              pendingLabel="Restarting..."
              successLabel="Restarted"
              block
              disabled={off}
              ariaLabel="Restart car software"
              onAction={() => c.runOp({ kind: "stack-restart" }, () => api.restartStack())}
            />
          </div>
          {stopOp && (
            <div class="hint" role="status">
              Closing the bag, {elapsedLabel(now - stopOp.startedAt)} so far. A big bag takes a few minutes. Do not unplug anything.
            </div>
          )}
          {stack === "on" && flags.mapping === "true" && (
            <>
              <div class="inner-row">
                <input placeholder="Map name" value={mapName} onInput={(e) => setMapName(e.currentTarget.value)} aria-label="Map name" />
                <ActionButton
                  label="Save map"
                  pendingLabel="Saving..."
                  successLabel="Saved"
                  disabled={!mapName}
                  onAction={() => c.act(() => api.saveMap(mapName))}
                />
              </div>
              {!mapName && <div class="why">Type a map name to save it</div>}
            </>
          )}
        </Card>

        <Card
          title="Cameras"
          info={`The bag takes a small 5 Hz stream per camera, only while a drive is running (about 0.25 MB/s per camera while driving, nothing while idle). The live view stays full rate. Needs ${status.thresholds.cameras_min_free_gb} GiB free; the disk guard stops them when space runs low.`}
          badge={badge(cams, "On", "Off")}
        >
          <ServiceButton
            name="cameras"
            state={cams}
            why={offline}
            onStart={() => c.runOp({ kind: "cameras-start" }, () => api.startCameras())}
            onStop={() => c.runOp({ kind: "cameras-stop" }, () => api.stopCameras())}
          />
        </Card>

        <Card
          title="Perception"
          info="Runs the person and pose detector on the camera. Drives nothing. Needs the cameras running."
          badge={badge(percState, "On", "Off")}
        >
          <ServiceButton
            name="perception"
            state={percState}
            why={percWhy}
            onStart={() => c.runOp({ kind: "perception-start" }, () => api.startPerception({ mode: "pose", device: "cuda" }))}
            onStop={() => c.runOp({ kind: "perception-stop" }, () => api.stopPerception())}
          />
        </Card>
      </div>

      <h2 class="section">Car computer</h2>
      <div class="grid">
        <Card title="Startup" info="Starts the car software at boot with LiDAR and VESC, no cameras.">
          <div class="setting">
            <Toggle
              label="Start the car software at boot"
              checked={status.autostart}
              disabled={off}
              onChange={(next) => c.act(() => api.setAutostart(next))}
            />
          </div>
          {off && <div class="why">Car offline</div>}
        </Card>

        <Card title="Power" class="svc-power" info="Reboot and shut down act on the Jetson. Running car software closes its bag first.">
          <div class="btnrow">
            <ActionButton
              label="Reboot"
              pendingLabel="Rebooting..."
              variant="danger"
              confirm="Reboot the Jetson?"
              disabled={off}
              onAction={() => c.act(() => api.power("reboot"))}
            />
            <ActionButton
              label="Shut down"
              pendingLabel="Shutting down..."
              variant="danger"
              confirm="Shut it down?"
              disabled={off}
              onAction={() => c.act(() => api.power("shutdown"))}
            />
          </div>
          {off && <div class="why">Car offline</div>}
        </Card>
      </div>

      <h2 class="section">Connection</h2>
      <div class="grid">
        <Card
          title="Connection"
          info={c.tokenNote ?? "The access token is checked by the car on every request. The car stores only its hash, so a lost token is replaced with racer-agent init --rotate-token on the Jetson."}
        >
          <dl class="kv">
            <dt>Car</dt>
            <dd>{c.carName}</dd>
            <dt>Token kept in</dt>
            <dd>{c.tokenWhere}</dd>
          </dl>
          {c.tokenNote && <div class="warnline">{c.tokenNote}</div>}
        </Card>
      </div>
    </div>
  );
}
