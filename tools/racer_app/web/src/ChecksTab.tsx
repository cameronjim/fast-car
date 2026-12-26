// System > Health: the checks. Only three stop a drive (the stack, the recorder, a full disk);
// every other check warns. Problems come first with their reason shown, the good ones fold away.

import type { Check } from "./api";
import { useApp } from "./ctx";
import { fmt, fmtDuration } from "./model";
import { Card, Skeleton } from "./ui";

const HARD = ["stack", "recorder", "disk"];
/** These can only pass once the car is running; with it off they are not failures. */
const NEEDS_CAR = ["stack", "recorder", "safety", "lidar", "vesc", "battery", "cameras"];

const stopsDrive = (x: Check) => x.level === "red" && (x.hard ?? HARD.includes(x.id));
const rank = (x: Check) => (stopsDrive(x) ? 0 : (x.required ? 1 : 3) + (x.level === "red" ? 0 : 1));

function Row({ x }: { x: Check }) {
  const bad = x.level !== "green";
  return (
    <li class={`check-row ${bad ? "" : "good"}`}>
      <span class={`dot lg lvl-${x.level}`} aria-hidden="true" />
      <span class="label">
        {x.label}
        {!x.required && <small> optional</small>}
      </span>
      <span class={`word lvl-${x.level}`}>{!bad ? "OK" : stopsDrive(x) ? "Stops a drive" : "Warning"}</span>
      <span class="row-detail">{x.detail}</span>
    </li>
  );
}

export function ChecksTab() {
  const c = useApp();
  const status = c.status;
  if (!status) {
    return (
      <Card title="Checks" label="Checks">
        {Array.from({ length: 5 }, (_, i) => <Skeleton key={i} h={34} />)}
      </Card>
    );
  }
  const off = !status.stack.running;
  const all = status.checks.checks;
  const waiting = off ? all.filter((x) => NEEDS_CAR.includes(x.id)) : [];
  const checks = all.filter((x) => !waiting.includes(x));
  const bad = checks.filter((x) => x.level !== "green").sort((a, b) => rank(a) - rank(b));
  const good = checks.filter((x) => x.level === "green");
  const stops = bad.filter(stopsDrive).length;
  const warns = bad.length - stops;
  const summary = [stops && `${stops} stops a drive`, warns && `${warns} ${warns === 1 ? "warning" : "warnings"}`]
    .filter(Boolean)
    .join(", ");
  return (
    <Card
      title="Checks"
      label="Checks"
      info="Only the car stack, the recorder and a full disk stop a drive. Everything else is a warning: you can still drive, and the run log notes it."
      badge={<span class={stops ? "lvl-red" : warns ? "lvl-amber" : "muted"}>{summary || (off ? "car off" : "all OK")}</span>}
    >
      {waiting.length > 0 && (
        <div class="hint">
          Start the car to check these: {waiting.map((x) => x.label).join(", ")}.
        </div>
      )}
      {bad.length > 0 && (
        <ul class="rows">
          {bad.map((x) => <Row key={x.id} x={x} />)}
        </ul>
      )}
      {good.length > 0 && (
        <details class="fold">
          <summary>{good.length} OK</summary>
          <ul class="rows">
            {good.map((x) => <Row key={x.id} x={x} />)}
          </ul>
        </details>
      )}
      <div class="sub num">
        Disk {fmt(status.disk_free_gb, 1, " GiB")} free. Car computer up {fmtDuration(status.uptime_s)}.
      </div>
    </Card>
  );
}
