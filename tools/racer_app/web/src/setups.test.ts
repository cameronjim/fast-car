import { describe, expect, it } from "vitest";
import type { Options, Prefs } from "./api";
import { DEFAULT_PREFS } from "./prefs";
import { applySetup, deleteSetup, listSetups, saveSetup, SETUPS_KEY, type SetupStorage } from "./setups";

function memory(initial?: string): SetupStorage {
  const m = new Map<string, string>(initial === undefined ? [] : [[SETUPS_KEY, initial]]);
  return { getItem: (k) => m.get(k) ?? null, setItem: (k, v) => void m.set(k, v) };
}

const options = {
  gap_follow_profiles: ["none", "lane-2026-10-25"],
  racelines: ["track:gym_oval"],
  pnp: { backends: ["geometric", "net"], dynamics: ["dyn-a"], perception: ["net-a"], params_files: [] },
} as unknown as Options;

const with_ = (v: Partial<Prefs["pnp"]>): Prefs => ({ ...DEFAULT_PREFS, pnp: { ...DEFAULT_PREFS.pnp, ...v } });

describe("named setups", () => {
  it("saves, replaces by name per section, and deletes", () => {
    const s = memory();
    expect(saveSetup(s, "pnp", " fast ", with_({ v_max_mps: 1.2 }))).toBe(true);
    saveSetup(s, "pnp", "fast", with_({ v_max_mps: 1.3 }));
    saveSetup(s, "gap_follow", "fast", DEFAULT_PREFS);
    expect(listSetups(s).map((x) => [x.section, x.name])).toEqual([["pnp", "fast"], ["gap_follow", "fast"]]);
    expect(listSetups(s)[0]!.values.v_max_mps).toBe(1.3);
    deleteSetup(s, "pnp", "fast");
    expect(listSetups(s).map((x) => x.section)).toEqual(["gap_follow"]);
  });

  it("does not save without a name, or claim to when storage fails", () => {
    expect(saveSetup(memory(), "pnp", "  ", DEFAULT_PREFS)).toBe(false);
    const broken: SetupStorage = {
      getItem: () => {
        throw new Error("denied");
      },
      setItem: () => {
        throw new Error("full");
      },
    };
    expect(listSetups(broken)).toEqual([]);
    expect(saveSetup(broken, "pnp", "a", DEFAULT_PREFS)).toBe(false);
    expect(saveSetup(null, "pnp", "a", DEFAULT_PREFS)).toBe(false);
  });

  it("reads corrupt storage as empty", () => {
    for (const bad of ["{", "null", '{"a":1}', '[1,null,{"name":2}]']) expect(listSetups(memory(bad))).toEqual([]);
  });

  it("loads what exists on this car and leaves the rest as it was", () => {
    const cur = with_({ dynamics: "dyn-a", v_max_mps: 0.6 });
    const { next, skipped } = applySetup(
      cur,
      { name: "old", section: "pnp", values: { dynamics: "dyn-gone", perception: "net-a", v_max_mps: 1.1, v_lap1_mps: null, lap_counter: "yes", gone_field: 1 } },
      options,
    );
    expect(next.pnp).toMatchObject({ dynamics: "dyn-a", perception: "net-a", v_max_mps: 1.1, v_lap1_mps: null, lap_counter: true });
    expect(skipped.map((x) => x.key)).toEqual(["dynamics", "lap_counter", "gone_field"]);
    expect(next.gap_follow).toBe(cur.gap_follow);
  });

  it("checks the gap follow profile and the raceline", () => {
    const g = applySetup(DEFAULT_PREFS, { name: "g", section: "gap_follow", values: { profile: "race-gone", max_speed_mps: 0.8 } }, options);
    expect(g.next.gap_follow).toMatchObject({ profile: "lane-2026-10-25", max_speed_mps: 0.8 });
    const t = applySetup(DEFAULT_PREFS, { name: "t", section: "tracker", values: { raceline: "data:gone" } }, options);
    expect(t.skipped).toEqual([{ key: "raceline", value: "data:gone" }]);
  });
});
