// Client for the racer agent's HTTP API. In a browser the page is served by the agent, so paths
// are same-origin; in the desktop app the platform layer passes the car's http://host:port base.

export interface Check {
  id: string;
  label: string;
  level: "green" | "amber" | "red";
  detail: string;
  required: boolean;
  /** Never overridable when red (agent 2026-12-07; older agents leave it out). */
  hard?: boolean;
}

/** A driving launch the app did not start (`docker exec ... ros2 launch` in a terminal). */
export interface ExternalDrive {
  pid: number;
  mode: string;
  command: string;
}

/** A feature that can be disabled on this car, with the reason shown next to its button. */
export interface Capability {
  available: boolean;
  reason: string;
}

export interface Status {
  time: number;
  /** can_drive: no hard check is red (absent on an older agent). */
  checks: { overall: "green" | "amber" | "red"; ready: boolean; can_drive?: boolean; checks: Check[] };
  stack: { running: boolean; recorder: boolean; flags: Record<string, string> };
  /** record: does the RUNNING camera container feed the bag (null while the cameras are off). */
  cameras: { running: boolean; record?: boolean | null };
  drive: { mode: string | null; running: boolean; external?: ExternalDrive[] };
  containers: Record<string, string>;
  disk_free_gb: number | null;
  uptime_s: number | null;
  ros_connected: boolean;
  autostart: boolean;
  policy: { available: boolean; reason: string; valid: string[] };
  perception: Capability & { running: boolean };
  spiderbot: Capability;
  thresholds: { disk_red_gb: number; cameras_min_free_gb: number; battery_cells: number };
}

/** The Plug-and-Play driver: bundles found under data/pnp/models, by kind. */
export interface PnpOptions {
  available: boolean;
  reason: string;
  perception: string[];
  dynamics: string[];
  /** PLAN_PNP2 P9 learned first-lap terminal value bundles (absent on an older agent). */
  terminal_value?: string[];
  /**
   * Per dynamics bundle: its manifest's io.validity.v_max_mps, the highest speed cap the planner
   * accepts with it, or null when the agent read none (absent on an older agent).
   */
  dynamics_v_max_mps?: Record<string, number | null>;
  backends: string[];
  speed_range: [number, number];
  default_speed: number;
  /** Planner parameter files found under data/pnp/*.yaml (names only). */
  params_files?: string[];
  /** Lap modes and lap sources the car's pnp.launch.py declares (absent on an older agent). */
  lap_modes?: string[];
  lap_sources?: string[];
}

export interface Options {
  gap_follow_profiles: string[];
  park_profiles: string[];
  maps: string[];
  racelines: string[];
  drive_modes: string[];
  /** Gap follow's max speed bounds in m/s per profile (profile ceiling, vehicle_params cap). */
  gap_follow_speed?: Record<string, { min: number; max: number }>;
  policy: { available: boolean; reason: string; valid: string[] };
  pnp?: PnpOptions;
  patrols?: string[];
  spiderbot_rules?: string[];
  spiderbot_speed_range?: [number, number];
  spiderbot_default_speed?: number;
  perception_modes?: string[];
  perception_devices?: string[];
  perception?: Capability & { running: boolean };
  spiderbot?: Capability;
}

export interface BagInfo {
  name: string;
  size_mb: number;
  mtime: number;
  active: boolean;
  /** MB/s over the last 30 s; only on the active bag, null until two samples exist. */
  growth_mb_s?: number | null;
}

/** GET /api/bags: the runs, the disk they are on, and what the copy hint needs. */
export interface BagsReply {
  bags: BagInfo[];
  disk_free_gb: number | null;
  disk?: { total_gb: number | null; used_gb: number | null; free_gb: number | null };
  bags_mb?: number;
  bag_dir?: string;
  user?: string;
}

export type LapMode = "v0" | "v1" | "observe";
/** pnp.launch.py dv1_variant: the registered D v1 or a brief 53 candidate (development runs). */
export type Dv1Variant = "registered" | "K1" | "K2" | "K3" | "K3s" | "K4" | "K5" | "K6" | "K7" | "K8" | "K8M";
export type LapSource = "start_scan" | "map_pose" | "camera";

/** The owner's saved drive settings (the Tune tab), kept on the car. null: the profile's own. */
export interface Prefs {
  record_camera: boolean;
  /** cameras.launch.py usb_fps; null: the launch default (60). */
  camera_usb_fps: number | null;
  /** Start CSI camera 0; false sends csi:=false. */
  camera_csi: boolean;
  stack: { mode: "teleop" | "mapping" | "localization"; map: string };
  gap_follow: {
    profile: string;
    max_speed_mps: number | null;
    min_speed_mps: number | null;
    a_lat_max_mps2: number | null;
    side_cap_min_speed_mps: number | null;
  };
  pnp: {
    v_max_mps: number;
    backend: string;
    dynamics: string;
    perception: string;
    params_file: string;
    /** Lap 1 cap in m/s; null: equal to the speed cap (not sent). */
    v_lap1_mps: number | null;
    lap_memory: boolean;
    lap_mode: LapMode;
    lap_source: LapSource;
    lap_counter: boolean;
    require_lap_counter: boolean;
    /** A perception bundle for the shadow net, or "" for none. */
    shadow_perception: string;
    /** Owner decision 21: the camera lap gate's length ratio band; 0 and 0 is the registered band. */
    lap_length_ratio_min: number;
    lap_length_ratio_max: number;
    /** pnp.launch.py lap_rate_hz, the camera lap counter's rate; 0 is the launch default (15). */
    lap_rate_hz: number;
    /** Prototype switches (owner decision 29), all off by default: nothing is sent while off. */
    dv1_variant: Dv1Variant;
    dynamics_fast_mlp: boolean;
    dynamics_mlp_float32: boolean;
    driving_reference: boolean;
    dynamics_adaptation: boolean;
    rt_sched: boolean;
    /** PLAN_PNP P3: true sends recovery_enabled:=false (no automatic reverse; the Lean preset). */
    recovery_off: boolean;
    /** PLAN_PNP P4: the lap memory's cap step per clean lap in m/s; null: the node's own (not sent). */
    v_cap_step_mps: number | null;
    /** PLAN_PNP2 P9: a learned first-lap terminal value bundle, or "" for none (not sent). */
    terminal_value: string;
  };
  tracker: { raceline: string };
}

export interface PrefsReply {
  prefs: Prefs;
  defaults: Prefs;
}

export interface LogEntry {
  ts: number;
  action: string;
  ok: boolean;
  actor: string;
  detail: string;
  override?: boolean;
  override_reason?: string;
  /** Checks that were not green when a drive started. */
  warnings?: string[];
}

export interface ActionReply {
  ok: boolean;
  message?: string;
  error?: string;
  overridable?: boolean;
  failing?: string[];
  [k: string]: unknown;
}

/** What the login screen says for a failed token check. */
export function loginError(err: unknown): string {
  if (err instanceof ApiError) {
    if (err.status === 401) return "That token was not accepted. Check it and paste it again.";
    if (err.status === 429) return "Too many wrong tokens from this computer. Wait a minute and try again.";
    if (err.status === 0) return "Cannot reach the car. Check it is on and on the same Wi-Fi.";
  }
  return String(err);
}

export class ApiError extends Error {
  constructor(
    message: string,
    public status: number,
    public body: ActionReply | null,
    /** No reply in time: the request may or may not have reached the car. */
    public timedOut = false,
  ) {
    super(message);
  }
}

/** STOP ALL is idempotent, so it is sent again on a network failure or a timeout. */
export const STOP_ATTEMPTS = 3;
const STOP_RETRY_MS = 300;

/**
 * How long a request may take before it is given up as lost. A request the agent is still working
 * on is not cancelled by this, so each value sits above the agent's own subprocess timeouts
 * (controller.py): docker run 120 s, container stop 120 s or 600 s plus the grace and kill steps,
 * the recorder's own 600 s wait, map save 60 s, docker cleanup two runs of 600 s. STOP is short
 * on purpose: it is retried, and the screen reads the car's status to confirm it.
 */
export function timeoutMs(method: string, path: string): number {
  const p = path.split("?")[0];
  if (method === "GET") return 6_000;
  if (p === "/api/stop") return 5_000;
  if (p === "/api/drive/start" || p.startsWith("/api/park/")) return 45_000;
  if (p === "/api/stack/start" || p === "/api/cameras/start" || p === "/api/perception/start") return 180_000;
  if (p === "/api/cameras/stop" || p === "/api/perception/stop") return 220_000;
  if (p === "/api/stack/stop") return 1_300_000;
  if (p === "/api/stack/restart") return 1_500_000;
  if (p === "/api/map/save") return 90_000;
  if (p === "/api/system/cleanup") return 1_260_000;
  return 60_000;
}

export interface TokenStore {
  get(): string | null;
  set(token: string): void;
  clear(): void;
}

const KEY = "racer-token";

export function browserTokenStore(): TokenStore {
  return {
    get: () => {
      try {
        return localStorage.getItem(KEY);
      } catch {
        return null;
      }
    },
    set: (t) => {
      try {
        localStorage.setItem(KEY, t);
      } catch {
        /* private mode: the token lives until reload */
      }
    },
    clear: () => {
      try {
        localStorage.removeItem(KEY);
      } catch {
        /* nothing to clear */
      }
    },
  };
}

export type FetchLike = (input: string, init?: RequestInit) => Promise<Response>;

export class Api {
  onUnauthorized: () => void = () => undefined;

  constructor(
    private tokens: TokenStore,
    private fetchImpl: FetchLike = (i, init) => fetch(i, init),
    private base = "",
  ) {}

  hasToken(): boolean {
    return !!this.tokens.get();
  }

  setToken(token: string): void {
    this.tokens.set(token.trim());
  }

  /**
   * Ask the car whether `token` is accepted, without storing it and without the "unauthorized"
   * callback. The login form uses it so a mistyped token never replaces a good saved one.
   */
  async verifyToken(token: string): Promise<void> {
    await this.call<unknown>("GET", "/api/status", undefined, true, token.trim());
  }

  private async call<T>(
    method: string,
    path: string,
    body?: unknown,
    auth = true,
    tokenOverride?: string,
  ): Promise<T> {
    const headers: Record<string, string> = {};
    const token = tokenOverride ?? this.tokens.get();
    if (auth && token) headers["Authorization"] = `Bearer ${token}`;
    if (body !== undefined) headers["Content-Type"] = "application/json";
    // The desktop app's fetch is a Tauri plugin that may ignore the abort, so the reply is also
    // raced against the timer: the call always settles.
    const limit = timeoutMs(method, path);
    const abort = new AbortController();
    let timer: ReturnType<typeof setTimeout> | undefined;
    const expired = new Promise<never>((_, reject) => {
      timer = setTimeout(() => {
        reject(new ApiError(`the car did not answer in ${Math.round(limit / 1000)} s`, 0, null, true));
        abort.abort();
      }, limit);
    });
    const exchange = async () => {
      let res: Response;
      try {
        res = await this.fetchImpl(this.base + path, {
          method,
          headers,
          body: body === undefined ? undefined : JSON.stringify(body),
          signal: abort.signal,
        });
      } catch {
        throw new ApiError("cannot reach the car (network)", 0, null);
      }
      let json: unknown = null;
      try {
        json = await res.json();
      } catch {
        /* not JSON */
      }
      return { res, json };
    };
    let res: Response;
    let json: unknown;
    try {
      ({ res, json } = await Promise.race([exchange(), expired]));
    } finally {
      clearTimeout(timer);
    }
    if (res.status === 401 && tokenOverride === undefined) this.onUnauthorized();
    if (!res.ok) {
      const reply = (json ?? null) as ActionReply | null;
      throw new ApiError(reply?.error ?? `HTTP ${res.status}`, res.status, reply);
    }
    return json as T;
  }

  status = () => this.call<Status>("GET", "/api/status");
  options = () => this.call<Options>("GET", "/api/options");
  vehicle = () => this.call<import("./model").VehicleInfo>("GET", "/api/vehicle");
  bags = () => this.call<BagsReply>("GET", "/api/bags");
  prefs = () => this.call<PrefsReply>("GET", "/api/prefs");
  savePrefs = (p: Prefs) => this.call<ActionReply & { prefs?: Prefs }>("POST", "/api/prefs", p);
  cleanup = () => this.call<ActionReply & { output?: string }>("POST", "/api/system/cleanup", { confirm: "cleanup" });
  log = (limit = 40) => this.call<{ entries: LogEntry[] }>("GET", `/api/log?limit=${limit}`);
  driveLog = () => this.call<{ log: string }>("GET", "/api/drive/log");

  /** STOP ALL needs no token on purpose: a phone with a stale token must still stop the car. */
  stopAll = async (): Promise<ActionReply> => {
    for (let attempt = 1; ; attempt++) {
      try {
        return await this.call<ActionReply>("POST", "/api/stop", undefined, false);
      } catch (e) {
        const lost = e instanceof ApiError && e.status === 0;
        if (!lost || attempt >= STOP_ATTEMPTS) throw e;
        // a timeout has already waited; an instant network error gets a short breath
        if (!e.timedOut) await new Promise((r) => setTimeout(r, STOP_RETRY_MS));
      }
    }
  };

  startStack = (flags: { lidar: boolean; vesc: boolean; mapping: boolean; localization: boolean; map: string }) =>
    this.call<ActionReply>("POST", "/api/stack/start", flags);
  stopStack = () => this.call<ActionReply>("POST", "/api/stack/stop");
  restartStack = () => this.call<ActionReply>("POST", "/api/stack/restart", {});
  startCameras = () => this.call<ActionReply>("POST", "/api/cameras/start");
  stopCameras = () => this.call<ActionReply>("POST", "/api/cameras/stop");
  /** PLAN_PNP2 P1: an operator mark (a click, a wobble) into the bag being recorded. */
  markRun = (note = "") => this.call<ActionReply>("POST", "/api/drive/mark", { note });
  startDrive = (b: {
    mode: string;
    profile?: string;
    raceline?: string;
    policy?: string;
    override?: boolean;
    override_reason?: string;
    patrol?: string;
    rule?: string;
    speed_mps?: number;
    pnp_perception?: string;
    pnp_dynamics?: string;
    pnp_backend?: string;
    pnp_v_max_mps?: number;
    pnp_params?: string;
    pnp_v_lap1_mps?: number;
    pnp_lap_memory?: boolean;
    pnp_lap_mode?: LapMode;
    pnp_lap_source?: LapSource;
    pnp_lap_counter?: boolean;
    pnp_require_lap_counter?: boolean;
    pnp_shadow_perception?: string;
    pnp_lap_length_ratio_min?: number;
    pnp_lap_length_ratio_max?: number;
    pnp_lap_rate_hz?: number;
    pnp_dv1_variant?: Dv1Variant;
    pnp_dynamics_fast_mlp?: boolean;
    pnp_dynamics_mlp_float32?: boolean;
    pnp_driving_reference?: boolean;
    pnp_dynamics_adaptation?: boolean;
    pnp_rt_sched?: boolean;
    pnp_recovery_off?: boolean;
    pnp_v_cap_step_mps?: number;
    pnp_terminal_value?: string;
    max_speed_mps?: number;
    min_speed_mps?: number;
    a_lat_max_mps2?: number;
    side_cap_min_speed_mps?: number;
  }) => this.call<ActionReply>("POST", "/api/drive/start", b);
  startPerception = (b: { mode: string; device: string }) =>
    this.call<ActionReply>("POST", "/api/perception/start", b);
  stopPerception = () => this.call<ActionReply>("POST", "/api/perception/stop");
  park = (name: string, override = false, override_reason = "") =>
    this.call<ActionReply>("POST", `/api/park/${encodeURIComponent(name)}`, { override, override_reason });
  saveMap = (name: string) => this.call<ActionReply>("POST", "/api/map/save", { name });
  deleteBag = (name: string) => this.call<ActionReply>("POST", "/api/bags/delete", { name, confirm: name });
  power = (kind: "reboot" | "shutdown") =>
    this.call<ActionReply>("POST", `/api/system/${kind}`, { confirm: kind });
  setAutostart = (autostart: boolean) => this.call<ActionReply>("POST", "/api/settings", { autostart });
}
