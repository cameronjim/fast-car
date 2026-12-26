import { createContext } from "preact";
import { useContext, useEffect, useRef, useState } from "preact/hooks";
import type { ActionReply, Api, BagInfo, BagsReply, LogEntry, Options, Prefs, Status } from "./api";
import { ActionRunner, type RunnerOptions } from "./feedback";
import type { ToastStore } from "./feedback";
import type { BeginSpec, DurationHistory, OpsStore } from "./ops";
import type { ProblemStore } from "./problems";
import type { Live } from "./live";
import type { LinkStatus } from "./ros";
import type { IconName } from "./ui";

export type TabId = "drive" | "live" | "tune" | "data" | "system";
/** The parts of the System tab. */
export type SystemSection = "health" | "services" | "logs";
/** Where setTab can go: a tab, or straight to a part of System. */
export type NavTarget = TabId | SystemSection;
/** The sidebar, top to bottom, by task. System sits apart at the bottom, like a settings gear. */
export const TABS: { id: TabId; label: string; icon: IconName }[] = [
  { id: "drive", label: "Drive", icon: "wheel" },
  { id: "live", label: "Live", icon: "pulse" },
  { id: "tune", label: "Tune", icon: "sliders" },
  { id: "data", label: "Runs", icon: "disk" },
  { id: "system", label: "System", icon: "gear" },
];

export interface Ctx {
  api: Api;
  status: Status | null;
  options: Options | null;
  bags: BagInfo[];
  /** The whole GET /api/bags reply: disk usage and the copy hint's user and folder. */
  bagsInfo: BagsReply | null;
  log: LogEntry[];
  /** The saved drive settings (agent-side), and the agent's defaults for "reset". */
  prefs: Prefs;
  prefsDefaults: Prefs;
  /** True once the car has answered GET /api/prefs. */
  prefsLoaded: boolean;
  /** Save the settings on the car; resolves with what the car stored. */
  savePrefs: (p: Prefs) => Promise<Prefs>;
  problems: ProblemStore;
  /** The car's host name, for the copy command. */
  carHost: string;
  /** Raw output of the last cleanup, shown in Logs. */
  lastOutput: { title: string; text: string } | null;
  setLastOutput: (o: { title: string; text: string } | null) => void;
  agentUp: boolean;
  /** Date.now() of the last good status reply. */
  agentLastSeen: number | null;
  link: LinkStatus;
  linkLastSeen: number | null;
  ops: OpsStore;
  toasts: ToastStore;
  /** The latest live values. Mutable: a component that shows them re-reads them with useNow(). */
  live: Live;
  refresh: () => void;
  /** Run a request, refresh, record a failure, and rethrow so the button shows the error. */
  act: (fn: () => Promise<ActionReply>, title?: string) => Promise<ActionReply>;
  /**
   * Like act, but also shows the target state at once with a timeline (see ops.ts). Resolves when
   * the car reports the target state, rejects with the reason when it does not.
   */
  runOp: (spec: BeginSpec, fn: () => Promise<ActionReply>) => Promise<ActionReply>;
  stopAll: () => Promise<ActionReply>;
  tab: TabId;
  section: SystemSection;
  setTab: (t: NavTarget) => void;
  carName: string;
  /** The stack is starting or stopping: red checks are not problems yet. */
  quiet: boolean;
  /** When this app first saw the current drive, or null. */
  driveSince: number | null;
  durations: DurationHistory;
  /** Where the token is kept, and a warning when it is not the keychain (desktop only). */
  tokenWhere: string;
  tokenNote: string | null;
}

export const AppCtx = createContext<Ctx>(null as unknown as Ctx);
export const useApp = (): Ctx => useContext(AppCtx);

/**
 * Date.now(), re-rendering the calling component every `ms`. Only the parts that show live values
 * or ages use it, so the rest of the page does not redraw. Ask for the slowest rate that reads
 * well: 200 for moving values, 1000 for ages and elapsed times.
 */
export function useNow(ms = 1000): number {
  const [, set] = useState(0);
  useEffect(() => {
    const t = setInterval(() => {
      if (!document.hidden) set((n) => n + 1);
    }, ms);
    return () => clearInterval(t);
  }, [ms]);
  return Date.now();
}

/** Re-render when any of the stores' subscribe() fires. */
export function useStore(sub: (cb: () => void) => () => void): void {
  const [, set] = useState(0);
  useEffect(() => sub(() => set((n) => n + 1)), [sub]);
}

/** One ActionRunner per button, re-rendering the button on every phase change. */
export function useRunner(opts?: RunnerOptions): ActionRunner {
  const ref = useRef<ActionRunner | null>(null);
  if (!ref.current) ref.current = new ActionRunner(opts);
  const r = ref.current;
  const [, set] = useState(0);
  useEffect(() => {
    const off = r.subscribe(() => set((n) => n + 1));
    return () => {
      off();
      r.dispose();
    };
  }, [r]);
  return r;
}
