// System > Health (what is wrong now, and the checks) and System > Logs (what the app asked the
// car to do, and the raw output).

import { useEffect, useLayoutEffect, useRef, useState } from "preact/hooks";
import { ChecksTab } from "./ChecksTab";
import { useApp, useStore } from "./ctx";
import { buildDiagnostics, type LoggedEntry } from "./diagnostics";
import { errorText } from "./feedback";
import { modeLabel } from "./view";
import { failedActions, liveProblems, type Problem } from "./problems";
import { ActionButton, Card, Icon, Skeleton } from "./ui";

const OPENED_S = Date.now() / 1000;

const ACTIONS: Record<string, string> = {
  "agent": "Car app started",
  "agent.start": "Car app started",
  "autostart": "Start at boot",
  "stack.start": "Start car",
  "stack.stop": "Stop car",
  "stack.restart": "Restart car",
  "stop": "Stop",
  "stop_all": "Stop",
  "drive.mark": "Mark",
  "cameras.start": "Start cameras",
  "cameras.stop": "Stop cameras",
  "perception.start": "Start perception",
  "perception.stop": "Stop perception",
  "map.save": "Save map",
  "bag.delete": "Delete run",
  "bags.delete": "Delete run",
  "prefs.save": "Save settings",
  "settings.autostart": "Change start at boot",
  "system.cleanup": "Free up space",
  "system.reboot": "Reboot",
  "system.shutdown": "Shut down",
};

/** "drive.start.gap_follow" becomes "Start Gap follow"; an unknown action keeps its own name. */
export function actionName(action: string): string {
  const a = action.replace(/\//g, ".");
  if (a.startsWith("drive.start")) {
    const mode = a.slice("drive.start.".length);
    return mode ? `Start ${modeLabel(mode)}` : "Start driving";
  }
  if (a.startsWith("park.")) return `Park ${a.slice(5)}`;
  return ACTIONS[a] ?? action;
}

function useProblems(): { list: Problem[]; mine: Problem[] } {
  const c = useApp();
  useStore((cb) => c.problems.subscribe(cb));
  const live = liveProblems(c.status, Date.now(), c.quiet);
  const mine = c.problems.all();
  const fromAgent = failedActions(c.log, OPENED_S - 3600)
    .filter((a) => !mine.some((m) => Math.abs(m.at - a.at) < 3000 && m.detail === a.detail))
    .map((a) => ({ ...a, title: `${actionName(a.title)} failed` }));
  return { list: [...live, ...mine, ...fromAgent].sort((a, b) => b.at - a.at), mine };
}

/** System > Health: the checks, and what has gone wrong. */
export function HealthSection() {
  const c = useApp();
  // Opening Health counts as having seen the problems: the badge clears, the list stays.
  useEffect(() => {
    c.problems.markSeen();
  }, []);
  const { list, mine } = useProblems();

  return (
    <div class="stack-col">
      <Diagnostics problems={list} />
      <div class="grid wide">
        <ChecksTab />
        <Card
          title="Problems"
          icon="warn"
          label="Problems"
          badge={<span class={list.length ? "lvl-red" : "muted"}>{list.length || ""}</span>}
          tools={
            mine.length > 0 && (
              <button class="btn ghost sm" onClick={() => c.problems.clear()}>
                Clear
              </button>
            )
          }
        >
          {list.length === 0 && <div class="empty">Nothing wrong</div>}
          <ul class="timeline">
            {list.map((p) => (
              <li key={p.key} class="bad">
                <span class="when">{p.kind === "live" ? "now" : new Date(p.at).toLocaleTimeString()}</span>
                <span class="what">{p.title}</span>
                {p.detail && <span class="detail">{p.detail}</span>}
              </li>
            ))}
          </ul>
        </Card>
      </div>
    </div>
  );
}

function Diagnostics({ problems }: { problems: Problem[] }) {
  const c = useApp();
  const [state, setState] = useState<{ copied: boolean; text: string | null }>({ copied: false, text: null });
  const copy = async () => {
    let driveOutput: string;
    try {
      driveOutput = (await c.api.driveLog()).log;
    } catch (e) {
      driveOutput = `(could not read it: ${errorText(e)})`;
    }
    const text = buildDiagnostics({
      now: Date.now(),
      stackRunning: c.status?.stack.running ?? null,
      checks: c.status?.checks.checks ?? [],
      problems,
      log: c.log,
      driveOutput,
    });
    try {
      await navigator.clipboard.writeText(text);
      setState({ copied: true, text: null });
    } catch {
      setState({ copied: false, text });
    }
  };
  return (
    <div class="diag">
      <button class="btn" onClick={() => void copy()}>
        <Icon name={state.copied ? "check" : "copy"} />
        Copy diagnostics
      </button>
      <span class="sub" role="status">
        {state.copied
          ? "Copied. Paste it into a message."
          : state.text !== null
            ? "This browser cannot copy. Select the text below."
            : "Checks, problems, recent actions and drive output as text. No access token."}
      </span>
      {state.text !== null && (
        <textarea class="diag-text" readOnly rows={10} value={state.text} aria-label="Diagnostics" onFocus={(e) => e.currentTarget.select()} />
      )}
    </div>
  );
}

type Filter = "all" | "failed" | "warnings";
const FILTERS: { id: Filter; label: string }[] = [
  { id: "all", label: "All" },
  { id: "failed", label: "Failed" },
  { id: "warnings", label: "Warnings" },
];

const warned = (e: LoggedEntry) => !!e.warnings?.length || !!e.override;

/** System > Logs: what the app asked the car to do, and the raw output. */
export function LogsSection() {
  const c = useApp();
  const loading = !c.status;
  const [filter, setFilter] = useState<Filter>("all");
  const entries = (c.log as LoggedEntry[]).filter((e) => filter === "all" || (filter === "failed" ? !e.ok : warned(e)));
  return (
    <div class="grid wide">
      {c.lastOutput && (
        <Card
          title={c.lastOutput.title}
          icon="list"
          tools={
            <button class="btn ghost sm" onClick={() => c.setLastOutput(null)}>
              Close
            </button>
          }
        >
          <pre class="raw">{c.lastOutput.text || "(no output)"}</pre>
        </Card>
      )}

      <Card title="Action log" icon="list" label="Action log" info="Everything the app asked the car to do, newest first. Warnings marks a drive started while a check was not green.">
        <div class="seg logfilter" role="group" aria-label="Show">
          {FILTERS.map((f) => (
            <button key={f.id} aria-pressed={filter === f.id} onClick={() => setFilter(f.id)}>{f.label}</button>
          ))}
        </div>
        {loading && Array.from({ length: 4 }, (_, i) => <Skeleton key={i} h={34} />)}
        {!loading && entries.length === 0 && (
          <div class="empty">{filter === "all" ? "Nothing yet" : filter === "failed" ? "No failed actions" : "No warnings"}</div>
        )}
        <ul class="timeline">
          {entries.map((e, i) => (
            <li key={`${e.ts}-${i}`} class={e.ok ? (warned(e) ? "ovr" : "") : "bad"}>
              <span class="when">{new Date(e.ts * 1000).toLocaleTimeString()}</span>
              <span class="what">
                {actionName(e.action)}
                {!!e.warnings?.length && <span class="tag">WARNINGS</span>}
                {e.override && <span class="tag">OVERRIDE</span>}
                {!e.ok && <span class="tag bad">FAILED</span>}
              </span>
              {e.detail && <span class="detail">{e.detail}</span>}
              {!!e.warnings?.length && <span class="detail">Warnings: {e.warnings.join("; ")}</span>}
              {e.override_reason && <span class="detail">Reason: {e.override_reason}</span>}
            </li>
          ))}
        </ul>
      </Card>

      <DriveOutput />
    </div>
  );
}

/** The last lines the driving launch printed (its log inside the stack container). */
function DriveOutput() {
  const c = useApp();
  const [text, setText] = useState<string | null>(null);
  const box = useRef<HTMLPreElement>(null);
  const atEnd = useRef(true);
  const load = async () => {
    let next: string;
    try {
      next = (await c.api.driveLog()).log;
    } catch (e) {
      next = `(could not read it: ${errorText(e)})`;
    }
    const el = box.current;
    atEnd.current = !el || el.scrollHeight - el.scrollTop - el.clientHeight < 8;
    setText(next);
  };
  useEffect(() => {
    void load();
  }, [c.status?.drive.mode ?? ""]);
  // follow the end only if the reader was already there
  useLayoutEffect(() => {
    const el = box.current;
    if (el && atEnd.current) el.scrollTop = el.scrollHeight;
  }, [text]);
  return (
    <Card
      title="Drive output"
      icon="list"
      label="Drive output"
      info="The last lines the driving launch printed on the car."
      tools={<ActionButton label="Refresh" pendingLabel="Reading..." successLabel="Updated" size="sm" variant="ghost" onAction={load} />}
    >
      {text === null ? (
        <Skeleton h={60} />
      ) : (
        <pre class="raw" ref={box} tabIndex={0}>{text.trim() || "No output. It appears here once a drive has started."}</pre>
      )}
    </Card>
  );
}
