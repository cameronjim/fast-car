import { describe, expect, it } from "vitest";
import { addLap, bestLap, downsample, emptyLaps, lapDiff, MAX_LAPS, Ring, segments, yRange } from "./history";
import type { LapStatus } from "./model";

const lap = (laps: number, lastLapS: number | null): LapStatus => ({ state: "running", similarity: null, laps, lastLapS, bestLapS: null });

describe("Ring", () => {
  it("keeps the newest samples in order and no faster than the gap", () => {
    const r = new Ring(3);
    r.push(0, 1);
    r.push(100, 9); // too soon
    r.push(200, 2);
    r.push(400, 3);
    r.push(600, 4);
    r.push(800, Number.NaN);
    expect(r.since(0).map((s) => s.v)).toEqual([2, 3, 4]);
    expect(r.since(400).map((s) => s.v)).toEqual([3, 4]);
    expect(r.last).toEqual({ t: 600, v: 4 });
  });
});

describe("segments and downsample", () => {
  it("splits at gaps", () => {
    const s = [0, 200, 400, 3000, 3200].map((t) => ({ t, v: 1 }));
    expect(segments(s).map((g) => g.length)).toEqual([3, 2]);
    expect(segments([])).toEqual([]);
  });

  it("keeps both peaks of a bucket, in time order", () => {
    const s = [1, 1, 9, 1, -4, 1].map((v, i) => ({ t: i * 100, v }));
    expect(downsample(s, 1000).map((x) => x.v)).toEqual([9, -4]);
    expect(downsample(s.slice(0, 1), 1000)).toEqual(s.slice(0, 1));
  });

  it("never shows a range smaller than the minimum", () => {
    const noise = [{ t: 0, v: 11.8 }, { t: 1, v: 11.82 }];
    const r = yRange(noise, 1)!;
    expect(r.y1 - r.y0).toBeCloseTo(1);
    expect(r).toMatchObject({ min: 11.8, max: 11.82 });
    expect(yRange([{ t: 0, v: 0 }], 1, true)).toMatchObject({ y0: 0, y1: 1 });
    expect(yRange([], 1)).toBeNull();
  });
});

describe("laps", () => {
  it("records a lap only when the count goes up", () => {
    let h = addLap(emptyLaps(), lap(2, 9), 1); // joined mid-session: baseline only
    expect(h.list).toEqual([]);
    h = addLap(h, lap(2, 9), 2);
    h = addLap(h, lap(3, 5.6), 3);
    h = addLap(h, lap(4, null), 4);
    expect(h.list.map((l) => [l.n, l.timeS])).toEqual([[3, 5.6], [4, null]]);
  });

  it("starts a new list when the count goes down, and keeps the last 50", () => {
    let h = addLap(emptyLaps(), lap(0, null), 0);
    for (let n = 1; n <= MAX_LAPS + 5; n++) h = addLap(h, lap(n, 5), n);
    expect(h.list).toHaveLength(MAX_LAPS);
    expect(h.list[0].n).toBe(6);
    expect(addLap(h, lap(0, null), 99).list).toEqual([]);
  });

  it("gives the difference to the best", () => {
    const list = [{ n: 1, timeS: 6.02, at: 0 }, { n: 2, timeS: null, at: 0 }, { n: 3, timeS: 5.6, at: 0 }];
    const best = bestLap(list);
    expect(best).toBe(5.6);
    expect(list.map((l) => lapDiff(l.timeS, best))).toEqual(["+0.42 s", "--", "Best"]);
    expect(bestLap([])).toBeNull();
  });
});
