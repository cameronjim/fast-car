// The Live tab, in the order that matters while driving: speed, laps, battery, steering; then the
// motor controller, the last minute, the lap times, the ML driver, and the sensor views. Values
// that stop arriving are kept, dimmed with their age, never silently blanked.

import { useEffect, useMemo, useState } from "preact/hooks";
import type { ComponentChildren } from "preact";
import { useApp, useNow } from "./ctx";
import { bestLap, downsample, HISTORY_MS, lapDiff, segments, yRange, type Ring } from "./history";
import { type Live } from "./live";
import {
  batteryReading,
  fmt,
  lapSubline,
  occupancyToImage,
  scanToPoints,
  worldToPixel,
  type VehicleInfo,
} from "./model";
import { monitorStrip, MONITOR_TOPIC } from "./monitor";
import { Card, Icon, Skeleton } from "./ui";
import { ageLabel, freshness, type Freshness } from "./view";

function Age<T>({ f }: { f: Freshness<T> }) {
  return f.stale && f.value !== null ? <span class="age">{ageLabel(f.ageS)}</span> : null;
}

export function LiveTab({ vehicle }: { vehicle: VehicleInfo | null }) {
  const c = useApp();
  useNow(200);
  const live = c.live;
  const off = !!c.status && !c.status.stack.running;
  if (off) {
    return (
      <div class="stack-col">
        <section class="card live-off" aria-label="No live data">
          <h2>The car is off</h2>
          <p>Speed, battery, laps and the sensor views appear here once it is running.</p>
          <button class="btn primary lg" onClick={() => c.setTab("drive")}>Go to Drive</button>
        </section>
        {live.laps.list.length > 0 && <LapTable live={live} />}
      </div>
    );
  }
  return (
    <div class="stack-col">
      <Gauges live={live} vehicle={vehicle} />
      <Controller live={live} />
      <div class="grid wide">
        <Trends live={live} />
        <LapTable live={live} />
      </div>
      <MonitorStrip live={live} />
      <div class="grid wide">
        <LidarView live={live} vehicle={vehicle} />
        <MapView live={live} />
        <Cameras live={live} />
        <EventsFeed live={live} />
      </div>
    </div>
  );
}

/** The ML driver's status strip. One quiet line until it has ever reported. */
function MonitorStrip({ live }: { live: Live }) {
  const [info, setInfo] = useState(false);
  const m = freshness(live.monitor, Date.now());
  const about = (
    <button class="infobtn" aria-expanded={info} aria-label="About the ML driver status" onClick={() => setInfo(!info)}>
      <Icon name="info" />
    </button>
  );
  const note = info && (
    <div class="hint" role="note">
      The ML driver's own report, five times a second while it runs (topic {MONITOR_TOPIC}).
    </div>
  );
  if (!m.value) {
    return (
      <section class="quiet-line" aria-label="ML driver status">
        <span class="muted">ML driver is not running.</span>
        {about}
        {note}
      </section>
    );
  }
  return (
    <section class={`strip ${m.stale ? "stale" : ""}`} aria-label="ML driver status">
      <div class="strip-head">
        <b>ML driver</b>
        <span class="strip-side">
          <span class={m.stale ? "lvl-amber" : "muted"}>{m.stale ? `stale, ${ageLabel(m.ageS)}` : "live"}</span>
          {about}
        </span>
      </div>
      {note}
      <dl class="strip-items">
        {monitorStrip(m.value).map((it) => (
          <div key={it.label} class={`strip-item s-${m.stale ? "off" : it.level}`}>
            <dt>{it.label}</dt>
            <dd class="num">{it.value}</dd>
          </div>
        ))}
      </dl>
    </section>
  );
}

function Gauges({ live, vehicle }: { live: Live; vehicle: VehicleInfo | null }) {
  const c = useApp();
  const now = Date.now();
  const speed = freshness(live.speed, now);
  const steer = freshness(live.steering, now);
  const volts = freshness(live.voltage, now);
  const lap = freshness(live.lap, now);
  const cells = c.status?.thresholds.battery_cells ?? 3;
  const battery = batteryReading(volts.value, { cells, cellGreenV: 3.7, cellRedV: 3.5 });
  const maxSpeed = vehicle?.actuation.throttle_full_scale_mps ?? null;
  const maxSteer = vehicle?.steering.max_angle_rad ?? null;
  const steerDeg = steer.value ? (steer.value.angleRad * 180) / Math.PI : null;
  const loading = !c.status;
  const why = (text: string) => (c.link.connected ? text : "Live data link is not connected");
  const big = (f: { stale: boolean }, content: ComponentChildren, level = "") =>
    loading ? <Skeleton h={36} /> : <div class={`big ${f.stale ? "stale" : level}`}>{content}</div>;
  return (
    <section class="gauges primary" aria-label="Gauges">
      <div class="gauge">
        <div class="label">Speed <Age f={speed} /></div>
        {big(speed, <>{fmt(speed.value, 2)}<small>m/s</small></>)}
        <Bar value={speed.value === null ? null : Math.abs(speed.value)} max={maxSpeed} stale={speed.stale} />
        {speed.value === null && <div class="sub">{why("No wheel speed received yet")}</div>}
      </div>
      <div class="gauge">
        <div class="label">Laps <Age f={lap} /></div>
        {big(lap, lap.value ? lap.value.laps : "--")}
        <div class="sub">{lap.value ? lapSubline(lap.value) : why("Lap counter is not running")}</div>
      </div>
      <div class="gauge">
        <div class="label">Battery <Age f={volts} /></div>
        {big(volts, <>{fmt(volts.value, 2)}<small>V</small></>, `lvl-${battery.level}`)}
        <div class="sub">
          {battery.perCell === null
            ? why("No battery voltage from the motor controller")
            : `${battery.perCell.toFixed(2)} V per cell, ${cells}S${battery.level === "green" ? "" : battery.level === "red" ? ". Too low" : ". Getting low"}`}
        </div>
      </div>
      <div class="gauge">
        <div class="label">Steering <Age f={steer} /></div>
        {big(steer, <>{fmt(steerDeg, 1)}<small>deg</small></>)}
        <SteerBar angle={steer.value?.angleRad ?? null} max={maxSteer} stale={steer.stale} />
        <div class="sub">{steer.value ? "Left is positive" : why("No drive command received yet")}</div>
      </div>
    </section>
  );
}

/** The motor controller's state, temperatures and current, in one compact row. */
function Controller({ live }: { live: Live }) {
  const now = Date.now();
  const fault = freshness(live.fault, now);
  const fet = freshness(live.tempFet, now);
  const motor = freshness(live.tempMotor, now);
  const amps = freshness(live.currentIn, now);
  const text = fault.value;
  const bad = text !== null && !["", "NONE", "FAULT_CODE_NONE"].includes(text.trim().toUpperCase());
  const item = (label: string, f: Freshness<unknown>, value: string, level = "") => (
    <div class="ctl-item">
      <dt>{label}</dt>
      <dd class={`num ${f.stale ? "stale" : level}`}>
        {value} <Age f={f} />
      </dd>
    </div>
  );
  return (
    <section class="ctl" aria-label="Motor controller">
      <dl>
        {item("Motor controller", fault, text === null ? "--" : bad ? text : "No fault", bad ? "lvl-red" : "")}
        {item("Controller temp", fet, fmt(fet.value, 0, " C"))}
        {item("Motor temp", motor, motor.value === null ? "--" : motor.value > 0 ? fmt(motor.value, 0, " C") : "no sensor")}
        {item("Battery current", amps, fmt(amps.value, 1, " A"))}
      </dl>
      {text === null && <div class="sub">Nothing received from the motor controller yet.</div>}
    </section>
  );
}

function Bar({ value, max, stale }: { value: number | null; max: number | null; stale: boolean }) {
  const pct = value === null || !max ? 0 : Math.min(100, (value / max) * 100);
  return (
    <div class={`bar ${stale ? "stale" : ""}`}><div class="fill" style={{ width: `${pct}%` }} /></div>
  );
}

function SteerBar({ angle, max, stale }: { angle: number | null; max: number | null; stale: boolean }) {
  const frac = angle === null || !max ? 0 : Math.max(-1, Math.min(1, angle / max));
  // left positive: the fill grows to the left of centre for a left turn
  const style = frac >= 0 ? { right: "50%", left: "auto", width: `${frac * 50}%` } : { left: "50%", width: `${-frac * 50}%` };
  return (
    <div class={`bar centre ${stale ? "stale" : ""}`}><div class="fill" style={style} /></div>
  );
}

// -- trends and laps --------------------------------------------------------------------------

function Trends({ live }: { live: Live }) {
  return (
    <Card title="Last 60 seconds" label="Last 60 seconds">
      <Trend name="Speed" unit="m/s" ring={live.speedHistory} minSpan={1} floorZero />
      <Trend name="Battery" unit="V" ring={live.voltageHistory} minSpan={1} />
    </Card>
  );
}

const TW = 300;
const TH = 60;

function Trend({ name, unit, ring, minSpan, floorZero }: { name: string; unit: string; ring: Ring; minSpan: number; floorZero?: boolean }) {
  const now = Date.now();
  const from = now - HISTORY_MS;
  const samples = ring.since(from);
  const r = yRange(samples, minSpan, floorZero);
  if (!r) {
    return (
      <div class="trend">
        <div class="trend-head"><b>{name}</b></div>
        <div class="sub">No {name.toLowerCase()} in the last 60 seconds.</div>
      </div>
    );
  }
  const last = samples[samples.length - 1];
  const stale = now - last.t > 2500;
  const x = (t: number) => (((t - from) / HISTORY_MS) * TW).toFixed(1);
  const y = (v: number) => (TH - 2 - ((v - r.y0) / (r.y1 - r.y0)) * (TH - 4)).toFixed(1);
  const d = segments(samples)
    .map((seg) => {
      const pts = downsample(seg, 500).map((s) => `${x(s.t)} ${y(s.v)}`);
      return `M${pts[0]}${pts.length === 1 ? "h0.1" : `L${pts.slice(1).join(" ")}`}`;
    })
    .join("");
  const text = `${name} over the last 60 seconds: ${stale ? "latest" : "now"} ${last.v.toFixed(2)}, lowest ${r.min.toFixed(2)}, highest ${r.max.toFixed(2)} ${unit}`;
  return (
    <div class={`trend ${stale ? "stale" : ""}`}>
      <div class="trend-head">
        <b>{name}</b>
        <span class="muted num">
          min {r.min.toFixed(2)}, max {r.max.toFixed(2)} {unit}
          {stale && `, ${ageLabel((now - last.t) / 1000)}`}
        </span>
      </div>
      <svg viewBox={`0 0 ${TW} ${TH}`} preserveAspectRatio="none" role="img" aria-label={text}>
        <path d={d} />
      </svg>
    </div>
  );
}

function LapTable({ live }: { live: Live }) {
  const list = live.laps.list;
  const best = bestLap(list);
  return (
    <Card title="Lap times" label="Lap times" info="Times from the car's lap counter, for laps finished while this page was open. The counter starting again starts a new list.">
      {list.length === 0 ? (
        <div class="empty">No finished laps yet. Each lap the counter reports is listed here.</div>
      ) : (
        <div class="laps">
          <table class="num">
            <thead>
              <tr><th>Lap</th><th>Time</th><th>To best</th></tr>
            </thead>
            <tbody>
              {[...list].reverse().map((l) => {
                const diff = lapDiff(l.timeS, best);
                return (
                  <tr key={l.n} class={diff === "Best" ? "best" : ""}>
                    <td>{l.n}</td>
                    <td>{l.timeS === null ? "no time" : `${l.timeS.toFixed(2)} s`}</td>
                    <td>{diff === "Best" ? <span class="besttag"><Icon name="flag" size={14} />Best</span> : diff}</td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      )}
    </Card>
  );
}

// -- canvases ---------------------------------------------------------------------------------

/** A callback ref, plus the element's CSS size in device pixels' terms: redraw when it changes. */
function useCanvas() {
  const [el, setEl] = useState<HTMLCanvasElement | null>(null);
  const [size, setSize] = useState({ w: 0, h: 0, dpr: 1 });
  useEffect(() => {
    if (!el) return;
    const measure = () => {
      const next = { w: el.clientWidth, h: el.clientHeight, dpr: window.devicePixelRatio || 1 };
      setSize((s) => (s.w === next.w && s.h === next.h && s.dpr === next.dpr ? s : next));
    };
    measure();
    const ro = new ResizeObserver(measure);
    ro.observe(el);
    return () => ro.disconnect();
  }, [el]);
  return { el, setEl, size };
}

/** Size the backing store for the screen and return a context that draws in CSS pixels. */
function prepare(el: HTMLCanvasElement, size: { w: number; h: number; dpr: number }) {
  el.width = Math.round(size.w * size.dpr);
  el.height = Math.round(size.h * size.dpr);
  const ctx = el.getContext("2d");
  ctx?.setTransform(size.dpr, 0, 0, size.dpr, 0, 0);
  return ctx;
}

function LidarView({ live, vehicle }: { live: Live; vehicle: VehicleInfo | null }) {
  const { el, setEl, size } = useCanvas();
  const scan = freshness(live.scan, Date.now());
  const mount = vehicle?.lidar ?? null;
  const unknownMount = !!vehicle && (vehicle.lidar.mount_x_m === null || vehicle.lidar.mount_yaw_rad === null);
  useEffect(() => {
    if (!el || !size.w) return;
    const ctx = prepare(el, size);
    if (!ctx) return;
    const css = getComputedStyle(el);
    const { w, h } = size;
    const range = 4; // metres from the rear axle to the edge of the view, each way
    const scale = Math.min(w, h) / 2 / range;
    // vehicle frame: x forward = canvas up, y left = canvas left; origin at the middle
    const cx = w / 2;
    const cy = h / 2;
    const toPx = (x: number, y: number): [number, number] => [cx - y * scale, cy - x * scale];
    ctx.strokeStyle = css.getPropertyValue("--grid") || "#8883";
    ctx.lineWidth = 1;
    for (let r = 1; r <= range; r++) {
      ctx.beginPath();
      ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(cx, 0);
    ctx.lineTo(cx, h);
    ctx.moveTo(0, cy);
    ctx.lineTo(w, cy);
    ctx.stroke();
    const ch = vehicle?.chassis;
    if (ch?.length_m && ch.width_m && ch.wheelbase_m) {
      const front = ch.wheelbase_m + (ch.front_overhang_m ?? 0);
      const rear = -(ch.rear_overhang_m ?? 0);
      const [x0, y0] = toPx(front, ch.width_m / 2);
      const [x1, y1] = toPx(rear, -ch.width_m / 2);
      ctx.fillStyle = css.getPropertyValue("--car") || "#2a7";
      ctx.fillRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
    }
    const pts = scan.value && scanToPoints(scan.value, mount);
    if (pts) {
      ctx.fillStyle = css.getPropertyValue("--accent") || "#08f";
      for (let i = 0; i < pts.length; i += 2) {
        const [px, py] = toPx(pts[i], pts[i + 1]);
        ctx.fillRect(px - 1, py - 1, 2.5, 2.5);
      }
    }
  }, [el, size, scan.value, scan.stale, vehicle]);
  return (
    <Card
      title="LiDAR"
      label="LiDAR"
      info={`Seen from above, the car's front is up, one ring per metre (topic /scan). The sensor position comes from vehicle_params${vehicle?.schema_version ? ` ${vehicle.schema_version}` : ""}.`}
      badge={scan.value ? <span class={scan.stale ? "lvl-amber" : "muted"}>{scan.stale ? `stale, ${ageLabel(scan.ageS)}` : "live"}</span> : null}
    >
      {!scan.value ? (
        <div class="empty">No LiDAR scan yet. Start the car with LiDAR switched on.</div>
      ) : unknownMount ? (
        <div class="empty">The LiDAR position is not set in the vehicle settings, so the scan is not drawn.</div>
      ) : (
        <canvas ref={setEl} class={`square lidar ${scan.stale ? "stale" : ""}`} role="img" aria-label="LiDAR scan around the car, seen from above" />
      )}
    </Card>
  );
}

function MapView({ live }: { live: Live }) {
  const { el, setEl, size } = useCanvas();
  const grid = live.map;
  const pose = freshness(live.pose, Date.now());
  const poseValue = pose.value;
  const picture = useMemo(() => {
    if (!grid) return null;
    const img = occupancyToImage(grid);
    const off = document.createElement("canvas");
    off.width = img.width;
    off.height = img.height;
    off.getContext("2d")?.putImageData(new ImageData(img.rgba, img.width, img.height), 0, 0);
    return off;
  }, [grid]);
  useEffect(() => {
    if (!el || !size.w || !grid || !picture) return;
    const ctx = prepare(el, size);
    if (!ctx) return;
    const k = Math.min(size.w / picture.width, size.h / picture.height);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(picture, 0, 0, picture.width * k, picture.height * k);
    if (poseValue) {
      const { px, py } = worldToPixel(grid, poseValue.x, poseValue.y);
      const x = px * k;
      const y = py * k;
      ctx.fillStyle = "#e33";
      ctx.beginPath();
      ctx.arc(x, y, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#e33";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + Math.cos(poseValue.yaw) * 14, y - Math.sin(poseValue.yaw) * 14); // map y is up
      ctx.stroke();
    }
  }, [el, size, picture, poseValue, pose.stale]);
  return (
    <Card
      title="Map"
      label="Map"
      info="The track map with the car in red, while mapping or localisation runs (topics /map and /pose)."
      badge={grid ? <span class={pose.stale && poseValue ? "lvl-amber" : "muted"}>{poseValue ? (pose.stale ? `position ${ageLabel(pose.ageS)}` : "live") : "no position yet"}</span> : null}
    >
      {grid ? (
        <canvas
          ref={setEl}
          class={`mapview ${pose.stale && poseValue ? "stale" : ""}`}
          style={{ aspectRatio: `${grid.info.width} / ${grid.info.height}` }}
          role="img"
          aria-label="Track map with the car's position"
        />
      ) : (
        <div class="empty">No map. Start the car in Mapping or Localisation mode (System, Services).</div>
      )}
      {poseValue && <div class="sub num">x {poseValue.x.toFixed(2)} y {poseValue.y.toFixed(2)} m</div>}
    </Card>
  );
}

function Cameras({ live }: { live: Live }) {
  const none = !live.camUsb && !live.camCsi;
  return (
    <Card
      title="Cameras"
      label="Cameras"
      info="About one picture a second while this page is open, and none while a drive runs. The recording keeps its own slower stream."
      badge={<span class="muted">{live.camerasOn ? (none ? null : "preview") : "paused while driving"}</span>}
    >
      {!live.camerasOn ? (
        <div class="empty">Camera preview is off while a drive runs. The run still records the cameras.</div>
      ) : none ? (
        <div class="empty">No camera picture yet. Start the cameras in System, Services.</div>
      ) : (
        <div class="camgrid">
          <figure>
            {live.camUsb ? <img src={live.camUsb} alt="USB camera" /> : <div class="ph">No USB picture</div>}
            <figcaption>USB global shutter</figcaption>
          </figure>
          <figure>
            {live.camCsi ? <img src={live.camCsi} alt="CSI camera" /> : <div class="ph">No CSI picture</div>}
            <figcaption>CSI camera 0</figcaption>
          </figure>
        </div>
      )}
    </Card>
  );
}

function EventsFeed({ live }: { live: Live }) {
  return (
    <Card
      title="Safety events"
      label="Safety events"
      badge={<span class="muted">{live.events.length ? `${live.events.length} shown` : ""}</span>}
      info="What the safety node reported since this page opened. Red lines braked the car, amber lines are warnings."
    >
      {live.events.length === 0 ? (
        <div class="empty">No safety events since this page opened.</div>
      ) : (
        <ul class="events">
          {live.events.map((e) => (
            <li key={e.key} class={`ev-${e.severity}`}>{e.text}</li>
          ))}
        </ul>
      )}
    </Card>
  );
}
