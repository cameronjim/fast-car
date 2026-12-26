// Wiring from the ROS link to one mutable "latest values" object the dashboard reads.

import { addLap, emptyLaps, Ring, type LapHistory } from "./history";
import type { RosSource, Unsubscribe } from "./ros";
import {
  bytesToBlobUrl,
  eventLine,
  pushEvent,
  parseLapStatus,
  poseOf,
  speedFromOdom,
  steeringFromDrive,
  type DriveLike,
  type EventLine,
  type LapStatus,
  type LaserScanLike,
  type OccupancyGridLike,
  type OdometryLike,
  type PoseStampedLike,
  type SafetyEventLike,
} from "./model";
import { MONITOR_TOPIC, parseMonitor, type PnpMonitor } from "./monitor";

export interface Stamped<T> {
  value: T;
  at: number; // Date.now() when it arrived
}

export interface Live {
  speed: Stamped<number> | null;
  steering: Stamped<{ angleRad: number; speedMps: number }> | null;
  voltage: Stamped<number> | null;
  currentIn: Stamped<number> | null;
  tempFet: Stamped<number> | null;
  tempMotor: Stamped<number> | null;
  fault: Stamped<string> | null;
  lap: Stamped<LapStatus> | null;
  scan: Stamped<LaserScanLike> | null;
  map: OccupancyGridLike | null;
  pose: Stamped<{ x: number; y: number; yaw: number }> | null;
  events: EventLine[];
  /** The ML driver's /pnp/monitor snapshot (5 Hz while pnp runs with its monitor). */
  monitor: Stamped<PnpMonitor> | null;
  camUsb: string | null;
  camCsi: string | null;
  /** False while the camera preview is unsubscribed because a run is active. */
  camerasOn: boolean;
  /** The last 60 s, for the trend lines. */
  speedHistory: Ring;
  voltageHistory: Ring;
  laps: LapHistory;
}

export function emptyLive(): Live {
  return {
    speed: null,
    steering: null,
    voltage: null,
    currentIn: null,
    tempFet: null,
    tempMotor: null,
    fault: null,
    lap: null,
    scan: null,
    map: null,
    pose: null,
    events: [],
    monitor: null,
    camUsb: null,
    camCsi: null,
    camerasOn: true,
    speedHistory: new Ring(),
    voltageHistory: new Ring(),
    laps: emptyLaps(),
  };
}

/** Topic names the demo's fake link emits on (the only place besides this file naming /drive). */
export const LIVE_TOPICS = {
  odom: "/odom/wheel",
  drive: "/drive",
  voltage: "/telemetry/vesc/voltage_v",
  currentIn: "/telemetry/vesc/current_input_a",
  tempFet: "/telemetry/vesc/temp_fet_degc",
  tempMotor: "/telemetry/vesc/temp_motor_degc",
  fault: "/telemetry/vesc/fault",
  lap: "/lap/status",
  scan: "/scan",
  map: "/map",
  pose: "/pose",
  events: "/safety/events",
  monitor: MONITOR_TOPIC,
} as const;

export const CAMERA_USB = "/camera/usb/image_raw/compressed";
export const CAMERA_CSI = "/camera/csi0/image_raw/compressed";
const CAMERA_PERIOD_MS = 700;
/** How often the camera subscriptions follow runActive() (ms). */
export const CAMERA_GATE_MS = 250;

interface FloatMsg {
  data: number;
}
interface StringMsg {
  data: string;
}
interface CompressedImageLike {
  data: ArrayBufferView;
  /** Only the demo sets this (it sends SVG, not JPEG). */
  mime?: string;
}

/**
 * Subscribe the dashboard. `showCameras` drops camera frames (page hidden); `runActive` turns the
 * camera preview subscriptions off altogether while a drive runs (PLAN_PNP P2: the duty-cycled
 * preview made foxglove_bridge create and destroy the USB camera subscription about twice a
 * second during runs, VERIFY_PNP F41). The bag records its own camera stream either way.
 */
export function startLive(
  ros: Pick<RosSource, "subscribe">,
  live: Live,
  showCameras: () => boolean,
  runActive: () => boolean = () => false,
): Unsubscribe {
  const now = () => Date.now();
  let eventCounter = 0;
  const unsubs: Unsubscribe[] = [];
  const num = (topic: string, key: "voltage" | "currentIn" | "tempFet" | "tempMotor") =>
    ros.subscribe<FloatMsg>(topic, (m) => {
      const at = now();
      live[key] = { value: m.data, at };
      if (key === "voltage") live.voltageHistory.push(at, m.data);
    });

  unsubs.push(
    ros.subscribe<OdometryLike>("/odom/wheel", (m) => {
      const at = now();
      const value = speedFromOdom(m);
      live.speed = { value, at };
      live.speedHistory.push(at, value);
    }),
    ros.subscribe<DriveLike>("/drive", (m) => {
      live.steering = { value: steeringFromDrive(m), at: now() };
    }),
    num("/telemetry/vesc/voltage_v", "voltage"),
    num("/telemetry/vesc/current_input_a", "currentIn"),
    num("/telemetry/vesc/temp_fet_degc", "tempFet"),
    num("/telemetry/vesc/temp_motor_degc", "tempMotor"),
    ros.subscribe<StringMsg>("/telemetry/vesc/fault", (m) => {
      live.fault = { value: m.data, at: now() };
    }),
    ros.subscribe<StringMsg>("/lap/status", (m) => {
      const lap = parseLapStatus(m.data);
      if (!lap) return;
      live.lap = { value: lap, at: now() };
      live.laps = addLap(live.laps, lap, now());
    }),
    ros.subscribe<LaserScanLike>("/scan", (m) => {
      live.scan = { value: m, at: now() };
    }),
    ros.subscribe<OccupancyGridLike>("/map", (m) => {
      live.map = m;
    }),
    ros.subscribe<PoseStampedLike>("/pose", (m) => {
      live.pose = { value: poseOf(m), at: now() };
    }),
    ros.subscribe<SafetyEventLike>("/safety/events", (m) => {
      live.events = pushEvent(live.events, eventLine(m, eventCounter++));
    }),
    ros.subscribe<StringMsg>(MONITOR_TOPIC, (m) => {
      const snap = parseMonitor(m.data);
      if (snap) live.monitor = { value: snap, at: now() };
    }),
  );

  // Cameras: one frame every CAMERA_PERIOD_MS, and none at all while the card is hidden.
  const camera = (topic: string, key: "camUsb" | "camCsi") =>
    ros.subscribe<CompressedImageLike>(
      topic,
      (m) => {
        if (!showCameras()) return;
        const url = bytesToBlobUrl(m.data, m.mime);
        const old = live[key];
        live[key] = url;
        if (old) URL.revokeObjectURL(old);
      },
      { oneShotEveryMs: CAMERA_PERIOD_MS },
    );
  let cams: Unsubscribe[] = [];
  const gate = () => {
    const want = !runActive();
    live.camerasOn = want;
    if (want === (cams.length > 0)) return;
    if (want) {
      cams = [camera(CAMERA_USB, "camUsb"), camera(CAMERA_CSI, "camCsi")];
    } else {
      cams.forEach((u) => u());
      cams = [];
    }
  };
  gate();
  const timer = setInterval(gate, CAMERA_GATE_MS);

  return () => {
    clearInterval(timer);
    cams.forEach((u) => u());
    cams = [];
    unsubs.forEach((u) => u());
  };
}
