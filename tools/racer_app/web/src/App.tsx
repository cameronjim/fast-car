import { useEffect, useMemo, useRef, useState } from "preact/hooks";
import {
  Api,
  ApiError,
  type ActionReply,
  type BagInfo,
  type BagsReply,
  type FetchLike,
  loginError,
  type LogEntry,
  type Options,
  type Prefs,
  type Status,
  type TokenStore,
} from "./api";
import { Keys, Sidebar, StatusChip, StopBar, TopBar } from "./chrome";
import { AppCtx, TABS, useRunner, useStore, type Ctx, type NavTarget, type SystemSection, type TabId } from "./ctx";
import { carHost } from "./data";
import { DataTab } from "./DataTab";
import { DriveTab } from "./DriveTab";
import { ConnectionTracker, errorText, ToastStore } from "./feedback";
import { emptyLive, startLive } from "./live";
import { LiveTab } from "./LiveTab";
import type { VehicleInfo } from "./model";
import { doneText, loadDurations, opTitle, OpsStore, recordDuration, saveDurations } from "./ops";
import { DEFAULT_PREFS } from "./prefs";
import { ProblemStore } from "./problems";
import { runActive, StartupTracker } from "./view";
import { describeTokenStorage, type Target, type TokenStorageInfo } from "./platform";
import { RosLink, type LinkStatus, type RosSource } from "./ros";
import { SystemTab } from "./SystemTab";
import { TuneTab } from "./TuneTab";
import { Toasts } from "./ui";

export interface AppProps {
  target: Target;
  tokens: TokenStore;
  fetchImpl?: FetchLike;
  /** Desktop only: where the token is kept, so the UI can say when it is not the keychain. */
  tokenStorage?: TokenStorageInfo | null;
  /** Demo mode swaps in a fake ROS link. */
  rosFactory?: () => RosSource;
  carName?: string;
  /** Status poll period in ms (the poll doubles in speed while an operation is in flight). */
  pollMs?: number;
}

const TAB_KEY = "racer-tab";

function loadTab(): TabId {
  try {
    const t = localStorage.getItem(TAB_KEY);
    if (TABS.some((x) => x.id === t)) return t as TabId;
  } catch {
    /* no storage: start on Drive */
  }
  return "drive";
}

function saveTab(t: TabId): void {
  try {
    localStorage.setItem(TAB_KEY, t);
  } catch {
    /* private mode */
  }
}

function tokenWhere(info: TokenStorageInfo | null | undefined): string {
  if (!info) return "This browser";
  if (info.storage === "keychain") return "System keychain";
  if (info.storage === "file") return "App data file (only you can read it)";
  return "Memory only (lost on quit)";
}

export function App({ target, tokens, fetchImpl, tokenStorage, rosFactory, carName, pollMs = 2000 }: AppProps) {
  const api = useMemo(() => new Api(tokens, fetchImpl, target.apiBase), [target.apiBase]);
  const live = useRef(emptyLive()).current;
  const ops = useMemo(() => new OpsStore(), []);
  const toasts = useMemo(() => new ToastStore(), []);
  const problems = useMemo(() => new ProblemStore(), []);
  const agentConn = useRef(new ConnectionTracker(2)).current;
  const linkConn = useRef(new ConnectionTracker(1)).current;
  const seq = useRef(0);
  const startup = useRef(new StartupTracker()).current;
  const statusAsked = useRef(0);
  const driveSince = useRef<number | null>(null);
  const [durations, setDurations] = useState(loadDurations);
  const [needLogin, setNeedLogin] = useState(!api.hasToken());
  const [rejected, setRejected] = useState(false);
  const [status, setStatus] = useState<Status | null>(null);
  const [options, setOptions] = useState<Options | null>(null);
  const [vehicle, setVehicle] = useState<VehicleInfo | null>(null);
  const [bags, setBags] = useState<BagInfo[]>([]);
  const [bagsInfo, setBagsInfo] = useState<BagsReply | null>(null);
  const [prefs, setPrefs] = useState<Prefs>(DEFAULT_PREFS);
  const [prefsDefaults, setPrefsDefaults] = useState<Prefs>(DEFAULT_PREFS);
  const [prefsLoaded, setPrefsLoaded] = useState(false);
  const [lastOutput, setLastOutput] = useState<{ title: string; text: string } | null>(null);
  const [log, setLog] = useState<LogEntry[]>([]);
  const [agentUp, setAgentUp] = useState(true);
  const [agentLastSeen, setAgentLastSeen] = useState<number | null>(null);
  const [link, setLink] = useState<LinkStatus>({ connected: false, topics: [] });
  const [linkLastSeen, setLinkLastSeen] = useState<number | null>(null);
  const [tab, setTabState] = useState<TabId>(loadTab);
  const [section, setSection] = useState<SystemSection>("health");
  const latest = useRef({ status, link, bags });
  latest.current = { status, link, bags };
  const tabRef = useRef(tab);
  tabRef.current = tab;

  const setTab = (t: NavTarget) => {
    // leaving Health: what was listed there has been seen, so the badge clears
    if (tab === "system" && section === "health" && t !== "health") problems.markSeen();
    const next: TabId = t === "health" || t === "services" || t === "logs" ? "system" : t;
    if (next !== t) setSection(t as SystemSection);
    setTabState(next);
    saveTab(next);
  };

  api.onUnauthorized = () => {
    // The saved token is stale (the owner rotated it, or it came from another car): drop it so
    // the next launch does not loop on it, and say so on the login screen.
    setRejected(true);
    tokens.clear();
    setNeedLogin(true);
  };

  const tickOps = (over: Partial<{ status: Status | null; link: LinkStatus; bags: BagInfo[] }> = {}) => {
    const cur = { ...latest.current, ...over };
    const snap = { status: cur.status, linkConnected: cur.link.connected, bags: cur.bags };
    ops.tick({ ...snap, seq: seq.current, polledAt: statusAsked.current });
  };

  const refreshSlow = async () => {
    try {
      const [o, b, l] = await Promise.all([api.options(), api.bags(), api.log(40)]);
      setOptions(o);
      setBags(b.bags);
      setBagsInfo(b);
      setLog(l.entries);
      latest.current = { ...latest.current, bags: b.bags };
    } catch {
      /* the status poll reports the connection problem */
    }
  };

  const refreshStatus = async () => {
    const asked = Date.now();
    try {
      const s = await api.status();
      // replies can cross: an older answer must not replace a newer one
      if (asked < statusAsked.current) return;
      statusAsked.current = asked;
      seq.current += 1;
      const now = Date.now();
      startup.update(s, now);
      const driving = !!s.drive.mode || (s.drive.external?.length ?? 0) > 0;
      driveSince.current = driving ? (driveSince.current ?? ops.activeOf("drive-start")?.startedAt ?? now) : null;
      const back = agentConn.ok(now);
      latest.current = { ...latest.current, status: s };
      setStatus(s);
      setAgentUp(true);
      setAgentLastSeen(now);
      if (back) {
        toasts.push("Reconnected to the car", "ok");
        void refreshSlow();
      }
      tickOps({ status: s });
    } catch (e) {
      if (e instanceof ApiError && (e.status === 0 || e.status >= 500)) {
        agentConn.fail(); // the fixed "Reconnecting" chip says it, on every tab
        setAgentUp(agentConn.state.up);
      }
    }
  };

  const refreshAll = () => {
    void refreshStatus();
    void refreshSlow();
  };

  const loadPrefs = async () => {
    try {
      const r = await api.prefs();
      setPrefs(r.prefs);
      setPrefsDefaults(r.defaults);
      setPrefsLoaded(true);
    } catch {
      /* the status poll reports the connection problem; the next slow poll retries */
    }
  };

  const savePrefs = async (next: Prefs): Promise<Prefs> => {
    try {
      const r = await api.savePrefs(next);
      const stored = r.prefs ?? next;
      setPrefs(stored);
      return stored;
    } catch (e) {
      problems.add("Saving settings", errorText(e));
      throw e;
    }
  };

  useEffect(() => {
    if (needLogin) return;
    let alive = true;
    let timer: ReturnType<typeof setTimeout> | null = null;
    void api.vehicle().then(setVehicle).catch(() => undefined);
    void refreshSlow();
    void loadPrefs();
    // One poll at a time. While an operation is in flight the poll runs twice as often, so its
    // timeline follows the car closely.
    const loop = async () => {
      await refreshStatus();
      if (alive) timer = setTimeout(() => void loop(), ops.active().length ? Math.max(250, pollMs / 2) : pollMs);
    };
    void loop();
    const slow = setInterval(() => {
      void refreshSlow();
      void loadPrefs();
    }, 4000);
    // Timeouts must fire even when no poll answers (the car is gone mid-operation).
    const watchdog = setInterval(() => tickOps(), 1000);
    return () => {
      alive = false;
      if (timer) clearTimeout(timer);
      clearInterval(slow);
      clearInterval(watchdog);
    };
  }, [needLogin, api]);

  useEffect(() => {
    const ros: RosSource = rosFactory ? rosFactory() : new RosLink(target.rosUrl);
    const off = ros.onStatus((s) => {
      const now = Date.now();
      const change = linkConn.set(s.connected, now);
      setLink(s);
      if (s.connected || change === "lost") setLinkLastSeen(now);
      latest.current = { ...latest.current, link: s };
      tickOps({ link: s });
    });
    const stop = startLive(ros, live, () => !document.hidden, () => runActive(latest.current.status, ops));
    ros.connect();
    return () => {
      stop();
      off();
      ros.close();
    };
  }, [target.rosUrl, rosFactory]);

  // Each operation's end: remember how long it took, record a timeout, and toast only what the
  // owner cannot see (it finished on another tab). STOP has its own button on every tab.
  const announced = useRef(new Set<number>());
  useStore((cb) => ops.subscribe(cb));
  useEffect(() => {
    for (const op of ops.all()) {
      if (op.phase === "requesting" || op.phase === "waiting" || announced.current.has(op.id)) continue;
      announced.current.add(op.id);
      if (op.kind === "stop-all") continue;
      const elsewhere = op.tab !== undefined && op.tab !== tabRef.current;
      if (op.phase === "confirmed") {
        if (op.kind === "stack-start" || op.kind === "stack-restart") startup.settle();
        const next = recordDuration(durations, op.kind, (op.finishedAt ?? Date.now()) - op.startedAt);
        saveDurations(next);
        setDurations(next);
        if (elsewhere) toasts.push(doneText(op.kind, op.warned), "ok");
      } else {
        if (op.phase === "timeout") problems.add(`${op.title} timed out`, op.error ?? "");
        if (elsewhere) toasts.push(`${op.title} failed: ${op.error ?? ""}`, "error");
      }
    }
  });

  // No toast here: the control that was pressed shows the outcome. A failure is also kept in
  // System's problem list.
  const act: Ctx["act"] = async (fn, title) => {
    try {
      const r = await fn();
      refreshAll();
      return r;
    } catch (e) {
      problems.add(title ?? "Request", errorText(e));
      refreshAll();
      throw e;
    }
  };

  const runOp: Ctx["runOp"] = (spec, fn) => {
    const box: { p: Promise<ActionReply> | null } = { p: null };
    if (spec.kind === "drive-start") {
      for (const o of ops.all()) if (o.kind === "stop-all") ops.dismiss(o.id);
    }
    const op = ops.begin({ tab: tabRef.current, ...spec }, () => (box.p = act(fn, spec.title ?? opTitle(spec.kind))));
    const reply = box.p;
    if (!op || !reply) return Promise.reject(new ApiError(`${spec.title ?? spec.kind} is already in progress`, 409, null));
    reply.catch(() => undefined);
    tickOps();
    return ops.whenDone(op.id).then((done) => {
      if (!done) return reply;
      if (done.phase === "confirmed") return { ok: true };
      throw new ApiError(done.error ?? `${done.title} failed`, 408, null);
    });
  };

  const stopAll: Ctx["stopAll"] = () => {
    // STOP is never blocked by anything in flight: it is always sent. A drive still starting is
    // no longer waited for; the agent stops it.
    const starting = ops.activeOf("drive-start");
    if (starting) ops.dismiss(starting.id);
    const p = act(() => api.stopAll(), "Stop");
    ops.begin({ kind: "stop-all", startInFlight: !!starting }, () => p);
    tickOps();
    return p;
  };

  if (needLogin) {
    return (
      <Login
        api={api}
        rejected={rejected}
        tokenStorage={tokenStorage ?? null}
        onDone={() => {
          setRejected(false);
          setNeedLogin(false);
        }}
      />
    );
  }

  const ctx: Ctx = {
    api,
    status,
    options,
    bags,
    bagsInfo,
    log,
    prefs,
    prefsDefaults,
    prefsLoaded,
    savePrefs,
    problems,
    carHost: carHost(target.apiBase, globalThis.location?.hostname),
    lastOutput,
    setLastOutput,
    agentUp,
    agentLastSeen,
    link,
    linkLastSeen,
    ops,
    toasts,
    live,
    refresh: refreshAll,
    act,
    runOp,
    stopAll,
    tab,
    section,
    setTab,
    carName: carName ?? "Racer",
    quiet: startup.quiet(Date.now(), !!ops.activeOf("stack-start", "stack-restart", "stack-stop")),
    driveSince: driveSince.current,
    durations,
    tokenWhere: tokenWhere(tokenStorage),
    tokenNote: describeTokenStorage(tokenStorage ?? null),
  };

  return (
    <AppCtx.Provider value={ctx}>
      <Keys
        onStop={() => void stopAll().catch(() => undefined)}
        onTab={(i) => setTab(TABS[i].id)}
      />
      <div class="app shell">
        <TopBar />
        <Sidebar tab={tab} onTab={setTab} />
        <main class={`page ${agentUp ? "" : "offline"}`} aria-label={tab}>
          {tab === "drive" && <DriveTab />}
          {tab === "tune" && <TuneTab />}
          {tab === "live" && <LiveTab vehicle={vehicle} />}
          {tab === "data" && <DataTab />}
          {tab === "system" && <SystemTab />}
        </main>
        <StatusChip />
        <Toasts store={toasts} />
      </div>
    </AppCtx.Provider>
  );
}

function Login({
  api,
  rejected,
  tokenStorage,
  onDone,
}: {
  api: Api;
  rejected: boolean;
  tokenStorage: TokenStorageInfo | null;
  onDone: () => void;
}) {
  const [token, setToken] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const stop = useRunner({ reentrant: true, successMs: 4000 });
  const press = () => void stop.run(() => api.stopAll());
  const phase =
    stop.state.phase === "pending" ? "sending" : stop.state.phase === "success" ? "sent" : stop.state.phase === "error" ? "unconfirmed" : "idle";
  const submit = async (e: Event) => {
    e.preventDefault();
    setBusy(true);
    setError("");
    try {
      // Check it first and save it only if the car accepts it: a typo must not replace a good
      // saved token, and a good one is stored the moment it works.
      await api.verifyToken(token);
      api.setToken(token);
      onDone();
    } catch (err) {
      setError(loginError(err));
    } finally {
      setBusy(false);
    }
  };
  const note = describeTokenStorage(tokenStorage);
  return (
    <div class="app">
      <div class="login">
        <h1>Racer</h1>
        {rejected && (
          <div class="warn" role="alert">
            The car rejected the saved token. Paste a new one. If it was rotated or lost, make a new one on the Jetson with <code>racer-agent init --rotate-token</code>.
          </div>
        )}
        <form onSubmit={submit}>
          <label class="field">
            <span>Access token</span>
            <input type="password" value={token} autocomplete="off" onInput={(e) => setToken(e.currentTarget.value)} />
          </label>
          <button class="btn primary lg" type="submit" disabled={!token || busy} aria-busy={busy}>
            {busy ? "Checking..." : "Connect"}
          </button>
          {error && <div class="warn" role="alert">{error}</div>}
        </form>
        <p class="sub">Shown once when the app was installed on the car.</p>
        {note && <p class="sub">{note}</p>}
      </div>
      <Keys onStop={press} />
      <StopBar phase={phase} onStop={press} />
    </div>
  );
}
