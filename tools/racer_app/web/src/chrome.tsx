// The persistent frame: the top bar (car, link, state, recording, battery, problems and the red
// STOP), the sidebar and the fixed status chip. STOP is on screen on every tab, and on the login
// screen too (it needs no token on purpose).

import { useEffect, useRef } from "preact/hooks";
import { useNow, useApp, useStore, TABS, type Ctx, type TabId } from "./ctx";
import { lastSeenText } from "./feedback";
import { stopPhase, type Op, type StopPhase } from "./ops";
import { badgeCount, liveProblems } from "./problems";
import { ErrorBadge, Icon, Pill, Skeleton, Spinner, type IconName } from "./ui";
import {
  batteryPill,
  connectionState,
  driveState,
  elapsedLabel,
  freshness,
  keyAction,
  modeLabel,
  recordingPill,
  stackState,
  type PillView,
} from "./view";

/** Esc stops; Cmd or Ctrl with 1 to 5 changes tab. Caught before any field can swallow it. */
export function Keys({ onStop, onTab }: { onStop: () => void; onTab?: (index: number) => void }) {
  const ref = useRef({ onStop, onTab });
  ref.current = { onStop, onTab };
  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      const a = keyAction(e, TABS.length);
      if (!a) return;
      if (a.kind === "stop") {
        e.preventDefault();
        ref.current.onStop();
      } else if (ref.current.onTab) {
        e.preventDefault();
        ref.current.onTab(a.index);
      }
    };
    window.addEventListener("keydown", down, true);
    return () => window.removeEventListener("keydown", down, true);
  }, []);
  return null;
}

const isMac = () => /Mac|iPhone|iPad/.test(globalThis.navigator?.platform ?? "");

/** The car in one or two words: offline, off, starting, or what it is driving. */
function carState(c: Ctx): PillView {
  if (!c.agentUp) return { level: "amber", text: "Offline" };
  const stack = stackState(c.status, c.ops);
  const drive = driveState(c.status, c.ops);
  const external = c.status?.drive.external ?? [];
  if (drive.state === "stopping" || stack === "stopping") return { level: "busy", text: "Stopping" };
  if (drive.state === "starting") return { level: "busy", text: "Starting drive" };
  if (drive.state === "running") return { level: "neutral", text: modeLabel(drive.mode ?? "") };
  if (external.length) return { level: "neutral", text: modeLabel(external[0].mode) };
  if (stack === "starting" || stack === "restarting" || (stack === "on" && c.quiet)) return { level: "busy", text: "Starting" };
  return { level: "neutral", text: stack === "on" ? "Car on" : "Car off" };
}

export function TopBar() {
  const c = useApp();
  const now = useNow(1000);
  const onTab = c.setTab;
  useStore((cb) => c.problems.subscribe(cb));
  useStore((cb) => c.ops.subscribe(cb));
  const conn = connectionState(c.agentUp, c.link.connected, c.status?.stack.running ?? false);
  const connPill: PillView =
    conn === "connected"
      ? { level: "green", text: "Linked" }
      : conn === "reconnecting"
        ? { level: "amber", text: "No link" }
        : c.quiet
          ? { level: "neutral", text: "Linking" }
          : { level: "amber", text: "No live data", title: "The agent answers, the ROS link does not" };
  const volts = freshness(c.live.voltage, now);
  const battery = batteryPill(volts, c.status?.thresholds.battery_cells ?? 3);
  const rec = recordingPill(c.bags, c.status, c.quiet);
  const recording = c.bags.some((b) => b.active);
  const count = badgeCount(liveProblems(c.status, now, c.quiet), c.tab === "system" && c.section === "health" ? [] : c.problems.unseen());
  const icon = (p: PillView, normal: IconName): IconName => (p.level === "amber" || p.level === "red" ? "warn" : normal);
  return (
    <header class="topbar">
      <div class="brand">
        <span class="logo" aria-hidden="true"><Icon name="bolt" size={16} /></span>
        <span class="name">{c.carName}</span>
      </div>
      <div class="pills" role="group" aria-label="Car status">
        <Pill class="p-link" icon={icon(connPill, "pulse")} view={connPill} />
        {!c.status ? (
          <Skeleton w={110} h={24} />
        ) : (
          <>
            <Pill class="p-state" icon="car" view={carState(c)} onClick={() => onTab("drive")} />
            <Pill
              class={`p-rec ${recording ? "rec" : ""}`}
              icon={recording ? undefined : icon(rec, "disk")}
              view={
                recording
                  ? { ...rec, text: rec.text.replace(/ \+.*$/, ""), title: `${rec.title}, ${rec.text}` }
                  : { ...rec, text: rec.level === "red" ? "Not recording" : "REC off", title: rec.text }
              }
              onClick={() => onTab("data")}
            />
            <Pill class="p-batt" icon={icon(battery, "bolt")} view={volts.value === null ? { ...battery, text: "No battery", title: battery.text } : battery} onClick={() => onTab("live")} />
          </>
        )}
      </div>
      <div class="badge-slot">
        {count > 0 && <ErrorBadge count={count} title={`${count} problem${count > 1 ? "s" : ""}`} onClick={() => onTab("health")} />}
      </div>
      <StopButton phase={stopPhase(c.ops.all().find((o) => o.kind === "stop-all"), now)} onStop={() => void c.stopAll().catch(() => undefined)} />
    </header>
  );
}

export function Sidebar({ tab, onTab }: { tab: TabId; onTab: (t: TabId) => void }) {
  return (
    <nav class="sidebar" aria-label="Sections">
      <ul>
        {TABS.map((t, i) => (
          <li key={t.id} class={t.id === "system" ? "bottom" : ""}>
            <button
              class="navitem"
              aria-current={tab === t.id ? "page" : undefined}
              title={`${t.label} (${isMac() ? "Cmd" : "Ctrl"}+${i + 1})`}
              onClick={() => onTab(t.id)}
            >
              <Icon name={t.icon} size={20} />
              <span>{t.label}</span>
            </button>
          </li>
        ))}
      </ul>
    </nav>
  );
}

/**
 * Fixed above the bottom edge, so it moves nothing: the link being away, and (off the Drive tab,
 * which shows the steps itself) whatever is in progress.
 */
export function StatusChip() {
  const c = useApp();
  const now = useNow(500);
  useStore((cb) => c.ops.subscribe(cb));
  const away = !c.agentUp || (!c.link.connected && !!c.status?.stack.running && !c.quiet);
  // under 300 ms nothing is shown
  const busy: Op | undefined = c.tab === "drive" ? undefined : c.ops.active().find((o) => o.kind !== "stop-all" && now - o.startedAt >= 300);
  return (
    <div class="chips" role="status" aria-live="polite">
      {away && (
        <div class="chip warnchip">
          <Spinner />
          <b>{c.agentUp ? "Live data down" : "Reconnecting"}</b>
          <span>{lastSeenText(c.agentUp ? c.linkLastSeen : c.agentLastSeen, now)}</span>
        </div>
      )}
      {busy && (
        <button class="chip" onClick={() => c.setTab("drive")}>
          <Spinner />
          <b>{busy.title}</b>
          <span class="num">{elapsedLabel(now - busy.startedAt)}</span>
        </button>
      )}
    </div>
  );
}

const STOP_WORDS: Record<StopPhase, string> = {
  idle: "Stop",
  sending: "Sending",
  sent: "Sent",
  stopped: "Stopped",
  unconfirmed: "Not confirmed",
};

/**
 * The red STOP. A software stop: it SIGINTs every driving launch. Wi-Fi can drop, so the radio
 * kill is the stop that always works, and the button names it when the car has not confirmed.
 * Fixed size, never disabled, one press.
 */
export function StopButton({ phase, onStop }: { phase: StopPhase; onStop: () => void }) {
  const icon: IconName = phase === "stopped" || phase === "sent" ? "check" : phase === "unconfirmed" ? "warn" : "stop";
  return (
    <>
      <button
        class={`stopbtn is-${phase}`}
        onClick={onStop}
        title="Stop all driving (Esc). Software stop: keep a hand on the radio kill."
        aria-label="Stop all driving"
        aria-keyshortcuts="Escape"
      >
        <span class="stop-main">
          {phase === "sending" ? <Spinner /> : <Icon name={icon} size={18} />}
          {STOP_WORDS[phase]}
        </span>
        {phase === "unconfirmed" && <span class="stop-sub">Use the radio kill</span>}
      </button>
      <span class="sr" role="status" aria-live="assertive">
        {phase === "idle" ? "" : phase === "unconfirmed" ? "Stop not confirmed. Use the radio kill." : STOP_WORDS[phase]}
      </span>
    </>
  );
}

/** The login screen's stop bar: same STOP, with the one-line warning spelled out. */
export function StopBar({ phase, onStop }: { phase: StopPhase; onStop: () => void }) {
  return (
    <div class="stopbar" role="region" aria-label="Stop">
      <div class="note">
        <b>Software stop only.</b> Keep a hand on the radio kill.
      </div>
      <StopButton phase={phase} onStop={onStop} />
    </div>
  );
}
