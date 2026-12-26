// The Live tab's short history: a fixed-size ring of samples, a downsample that keeps the peaks,
// and the lap list. Pure, covered by history.test.ts.

import type { LapStatus } from "./model";

export interface Sample {
  t: number; // ms
  v: number;
}

export const HISTORY_MS = 60_000;
/** 5 Hz at most. */
export const SAMPLE_GAP_MS = 200;
/** A hole longer than this is drawn as a hole, not bridged by a line. */
export const BREAK_MS = 1000;
export const MAX_LAPS = 50;

export class Ring {
  private buf: Sample[] = [];
  private head = 0; // index of the oldest once full

  constructor(private size = HISTORY_MS / SAMPLE_GAP_MS + 10) {}

  get last(): Sample | null {
    if (!this.buf.length) return null;
    return this.buf[(this.head + this.buf.length - 1) % this.buf.length];
  }

  /** Store a sample unless the previous one is closer than `minGapMs`. */
  push(t: number, v: number, minGapMs = SAMPLE_GAP_MS): void {
    const last = this.last;
    if (!Number.isFinite(v) || (last && t - last.t < minGapMs)) return;
    if (this.buf.length < this.size) this.buf.push({ t, v });
    else {
      this.buf[this.head] = { t, v };
      this.head = (this.head + 1) % this.size;
    }
  }

  /** Samples from `from` on, oldest first. */
  since(from: number): Sample[] {
    return [...this.buf.slice(this.head), ...this.buf.slice(0, this.head)].filter((s) => s.t >= from);
  }
}

/** Split where the data stopped for longer than `gapMs`. */
export function segments(samples: Sample[], gapMs = BREAK_MS): Sample[][] {
  const out: Sample[][] = [];
  let prev: Sample | null = null;
  for (const s of samples) {
    if (!prev || s.t - prev.t > gapMs) out.push([s]);
    else out[out.length - 1].push(s);
    prev = s;
  }
  return out;
}

/**
 * The lowest and highest sample of every `bucketMs` slice, in time order, so a one-sample spike
 * survives. Slices are aligned to absolute time, so the picture does not shimmer as it scrolls.
 */
export function downsample(samples: Sample[], bucketMs: number): Sample[] {
  const out: Sample[] = [];
  let key: number | null = null;
  let lo: Sample | null = null;
  let hi: Sample | null = null;
  const flush = () => {
    if (!lo || !hi) return;
    if (lo === hi) out.push(lo);
    else out.push(...(lo.t < hi.t ? [lo, hi] : [hi, lo]));
  };
  for (const s of samples) {
    const k = Math.floor(s.t / bucketMs);
    if (k !== key) {
      flush();
      key = k;
      lo = hi = s;
      continue;
    }
    if (s.v < lo!.v) lo = s;
    if (s.v > hi!.v) hi = s;
  }
  flush();
  return out;
}

export interface Range {
  /** The y axis. */
  y0: number;
  y1: number;
  /** The data's own extremes. */
  min: number;
  max: number;
}

/** A y axis at least `minSpan` tall, so sensor noise does not look like a swing. */
export function yRange(samples: Sample[], minSpan: number, floorZero = false): Range | null {
  if (!samples.length) return null;
  let min = Infinity;
  let max = -Infinity;
  for (const s of samples) {
    if (s.v < min) min = s.v;
    if (s.v > max) max = s.v;
  }
  let y0 = min;
  let y1 = max;
  if (y1 - y0 < minSpan) {
    const mid = (min + max) / 2;
    y0 = mid - minSpan / 2;
    y1 = mid + minSpan / 2;
  }
  if (floorZero && min >= 0 && y0 < 0) {
    y1 -= y0;
    y0 = 0;
  }
  return { y0, y1, min, max };
}

// -- laps -------------------------------------------------------------------------------------

export interface Lap {
  n: number;
  /** null when the counter gave no time for it: never guessed from our own clock. */
  timeS: number | null;
  at: number;
}

export interface LapHistory {
  /** The counter's last lap count; null before the first status. */
  count: number | null;
  /** Oldest first. */
  list: Lap[];
}

export const emptyLaps = (): LapHistory => ({ count: null, list: [] });

export function addLap(h: LapHistory, status: LapStatus, at: number): LapHistory {
  const { laps } = status;
  // the first status only sets where we start; a count going down is a new session
  if (h.count === null || laps < h.count) return { count: laps, list: [] };
  if (laps === h.count) return h;
  return { count: laps, list: [...h.list, { n: laps, timeS: status.lastLapS, at }].slice(-MAX_LAPS) };
}

export function bestLap(list: Lap[]): number | null {
  const times = list.flatMap((l) => (l.timeS === null ? [] : [l.timeS]));
  return times.length ? Math.min(...times) : null;
}

/** "Best", "+0.42 s" or "--". */
export function lapDiff(timeS: number | null, best: number | null): string {
  if (timeS === null || best === null) return "--";
  const d = timeS - best;
  return d < 0.005 ? "Best" : `+${d.toFixed(2)} s`;
}
