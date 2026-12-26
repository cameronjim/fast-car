import { readFileSync } from "node:fs";
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import type { Options, Prefs, Status } from "./api";
import {
  activePreset,
  changedCount,
  PNP_GROUPS,
  CANDIDATE_BUNDLES,
  DEFAULT_PREFS,
  LEAN,
  PROTOTYPE,
  bundleLabel,
  gapBody,
  gapErrors,
  gapSummary,
  gapWhy,
  lapChoice,
  lapChoicePatch,
  leanPatch,
  parseNum,
  patch,
  pnpBody,
  pnpErrors,
  pnpSpeedLimit,
  pnpSummary,
  pnpWhy,
  prefsProblems,
  prototypePatch,
  runVariantTag,
  samePrefs,
  stackBody,
  trackerBody,
  trackerWhy,
} from "./prefs";

const prefs = (over: Partial<Prefs> = {}): Prefs => ({ ...structuredClone(DEFAULT_PREFS), ...over });

const options = {
  gap_follow_profiles: ["lane-2026-10-25", "race-2026-11-13"],
  gap_follow_speed: { "lane-2026-10-25": { min: 0.36, max: 0.64 }, "race-2026-11-13": { min: 0.36, max: 1.3 } },
  pnp: {
    available: true,
    reason: "",
    perception: ["net-a"],
    dynamics: ["dyn-a", "dyn-b"],
    backends: ["geometric", "net"],
    speed_range: [0.2, 1.5],
    default_speed: 0.5,
    params_files: ["tight.yaml"],
    lap_modes: ["v0", "v1"],
    lap_sources: ["start_scan", "map_pose"],
  },
} as unknown as Options;

describe("defaults", () => {
  it("record the camera, leave gap follow to the profile, start plain", () => {
    expect(DEFAULT_PREFS.record_camera).toBe(true);
    expect(DEFAULT_PREFS.gap_follow.max_speed_mps).toBeNull();
    expect(DEFAULT_PREFS.stack.mode).toBe("teleop");
  });
});

describe("gap follow bounds", () => {
  const b = { min: 0.36, max: 1.3 };
  it("accepts nulls and values inside the bounds", () => {
    expect(gapErrors(DEFAULT_PREFS.gap_follow, b)).toEqual({});
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, max_speed_mps: 1.0, min_speed_mps: 0.5, a_lat_max_mps2: 2.5, side_cap_min_speed_mps: 0.3 }, b)).toEqual({});
  });
  it("refuses a max outside the profile bounds", () => {
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, max_speed_mps: 2 }, b).max_speed_mps).toBe("0.36 to 1.3");
  });
  it("checks min and the side cap against the max in effect", () => {
    const e = gapErrors({ ...DEFAULT_PREFS.gap_follow, max_speed_mps: 0.5, min_speed_mps: 0.6, side_cap_min_speed_mps: 0.6 }, b);
    expect(e.min_speed_mps).toBe("0 to 0.5");
    expect(e.side_cap_min_speed_mps).toBe("0 to 0.5");
    // with the max left to the profile, the profile's ceiling is the limit
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, min_speed_mps: 1.2 }, b)).toEqual({});
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, min_speed_mps: -0.1 }, b).min_speed_mps).toBeDefined();
  });
  it("keeps the lateral acceleration inside the node's range", () => {
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, a_lat_max_mps2: 0.05 }, b).a_lat_max_mps2).toBe("0.1 to 20");
    expect(gapErrors({ ...DEFAULT_PREFS.gap_follow, a_lat_max_mps2: 21 }, b).a_lat_max_mps2).toBe("0.1 to 20");
  });
});

describe("ML driver bounds", () => {
  it("keeps the speed cap inside the agent's range", () => {
    expect(pnpErrors(DEFAULT_PREFS.pnp, options)).toEqual({});
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, v_max_mps: 1.6 }, options).v_max_mps).toBe("0.2 to 1.5");
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, v_max_mps: Number.NaN }, options).v_max_mps).toBeDefined();
  });
});

describe("ML driver speed cap against the dynamics bundle's validity", () => {
  // 2026-11-14 on the car: 1.5 m/s was offered, the planner refused it (bundle validity 1.3)
  // and the launch exited, so the car never moved.
  const withValidity = {
    ...options,
    pnp: {
      ...options.pnp!,
      dynamics: ["dyn-v0.1-2026-11-12", "dyn-fast", "dyn-unknown"],
      dynamics_v_max_mps: { "dyn-v0.1-2026-11-12": 1.3, "dyn-fast": 2.0, "dyn-unknown": null },
    },
  } as Options;
  const cap = (dynamics: string, v_max_mps: number) => pnpErrors({ ...DEFAULT_PREFS.pnp, dynamics, v_max_mps }, withValidity);
  it("refuses a cap above the selected bundle's validity, naming the bundle", () => {
    expect(cap("dyn-v0.1-2026-11-12", 1.5).v_max_mps).toBe("max 1.3 m/s for dyn-v0.1-2026-11-12");
    expect(cap("dyn-v0.1-2026-11-12", 1.31).v_max_mps).toBe("max 1.3 m/s for dyn-v0.1-2026-11-12");
    expect(prefsProblems(prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "dyn-v0.1-2026-11-12", v_max_mps: 1.5 } }), withValidity)).toEqual([
      "ML driver v_max_mps: max 1.3 m/s for dyn-v0.1-2026-11-12",
    ]);
  });
  it("accepts the validity itself and a cap that is sent as it", () => {
    expect(cap("dyn-v0.1-2026-11-12", 1.3)).toEqual({});
    expect(cap("dyn-v0.1-2026-11-12", 1.304)).toEqual({});
  });
  it("keeps the agent's range when the bundle covers more, or reports nothing", () => {
    expect(cap("dyn-fast", 1.5)).toEqual({});
    expect(cap("dyn-fast", 1.6).v_max_mps).toBe("0.2 to 1.5");
    expect(cap("dyn-unknown", 1.5)).toEqual({});
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, v_max_mps: 1.5 }, options)).toEqual({});
  });
  it("gives the card's slider range per selected bundle", () => {
    expect(pnpSpeedLimit({ dynamics: "dyn-v0.1-2026-11-12" }, withValidity)).toEqual({ min: 0.2, max: 1.3, bundle: "dyn-v0.1-2026-11-12" });
    expect(pnpSpeedLimit({ dynamics: "dyn-fast" }, withValidity)).toEqual({ min: 0.2, max: 1.5, bundle: "" });
    expect(pnpSpeedLimit({ dynamics: "" }, withValidity)).toEqual({ min: 0.2, max: 1.5, bundle: "" });
    expect(pnpSpeedLimit({ dynamics: "dyn-a" }, options)).toEqual({ min: 0.2, max: 1.5, bundle: "" });
  });
  it("uses the only bundle on offer when none is picked", () => {
    const one = { ...withValidity, pnp: { ...withValidity.pnp!, dynamics: ["dyn-v0.1-2026-11-12"] } } as Options;
    expect(pnpSpeedLimit({ dynamics: "" }, one).max).toBe(1.3);
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, v_max_mps: 1.5 }, one).v_max_mps).toBe("max 1.3 m/s for dyn-v0.1-2026-11-12");
  });
  it("stops the ML driver button", () => {
    const p = prefs({ pnp: { ...DEFAULT_PREFS.pnp, backend: "geometric", dynamics: "dyn-v0.1-2026-11-12", v_max_mps: 1.5 } });
    expect(pnpWhy(p, withValidity)).toBe("Fix Tune values");
  });
});

describe("prefsProblems", () => {
  it("lists every reason not to save", () => {
    expect(prefsProblems(prefs(), options)).toEqual([]);
    const bad = prefs({
      gap_follow: { ...DEFAULT_PREFS.gap_follow, max_speed_mps: 5 },
      stack: { mode: "localization", map: "" },
    });
    const list = prefsProblems(bad, options);
    expect(list).toHaveLength(2);
    expect(list.join(" ")).toContain("choose a map");
  });
});

describe("parseNum", () => {
  it("turns an empty box into null and junk into NaN", () => {
    expect(parseNum("")).toBeNull();
    expect(parseNum("  ")).toBeNull();
    expect(parseNum("0.5")).toBe(0.5);
    expect(parseNum("0")).toBe(0);
    expect(Number.isNaN(parseNum("abc") as number)).toBe(true);
  });
});

describe("what the Drive buttons send", () => {
  it("gap follow sends only the values that are set", () => {
    expect(gapBody(prefs())).toEqual({
      mode: "gap_follow",
      profile: "lane-2026-10-25",
      max_speed_mps: undefined,
      min_speed_mps: undefined,
      a_lat_max_mps2: undefined,
      side_cap_min_speed_mps: undefined,
    });
    const p = prefs({ gap_follow: { profile: "race-2026-11-13", max_speed_mps: 1, min_speed_mps: 0, a_lat_max_mps2: 1.8, side_cap_min_speed_mps: null } });
    const body = gapBody(p);
    expect(body.max_speed_mps).toBe(1);
    expect(body.min_speed_mps).toBe(0); // zero is a value, not "unset"
    expect(body.a_lat_max_mps2).toBe(1.8);
    expect(body.side_cap_min_speed_mps).toBeUndefined();
    expect(JSON.parse(JSON.stringify(body))).not.toHaveProperty("side_cap_min_speed_mps");
  });

  it("the ML driver names a bundle only when it is on offer", () => {
    const p = prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "dyn-b", params_file: "gone.yaml" } });
    expect(pnpBody(p, options)).toMatchObject({ pnp_dynamics: "dyn-b", pnp_perception: "", pnp_params: "" });
    const stale = prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "deleted" } });
    expect(pnpBody(stale, options).pnp_dynamics).toBe(""); // two offered, none chosen
    const net = prefs({ pnp: { ...DEFAULT_PREFS.pnp, backend: "net", dynamics: "dyn-a" } });
    expect(pnpBody(net, options).pnp_perception).toBe("net-a"); // the only one
  });

  it("the racer sends the saved raceline, Start car the saved mode", () => {
    expect(trackerBody(prefs({ tracker: { raceline: "track:gym_oval" } }))).toEqual({ mode: "tracker", raceline: "track:gym_oval" });
    expect(stackBody(prefs())).toEqual({ lidar: true, vesc: true, mapping: false, localization: false, map: "" });
    expect(stackBody(prefs({ stack: { mode: "localization", map: "lab.yaml" } }))).toMatchObject({ localization: true, map: "lab.yaml" });
    expect(stackBody(prefs({ stack: { mode: "mapping", map: "lab.yaml" } }))).toMatchObject({ mapping: true, map: "" });
  });
});

describe("why a button is disabled", () => {
  it("gap follow: only when a saved value is out of bounds", () => {
    expect(gapWhy(prefs(), options)).toBe("");
    expect(gapWhy(prefs({ gap_follow: { ...DEFAULT_PREFS.gap_follow, max_speed_mps: 3 } }), options)).toBe("Fix Tune values");
  });
  it("ML driver: needs a dynamics bundle", () => {
    expect(pnpWhy(prefs(), options)).toBe("Pick a dynamics bundle in Tune");
    expect(pnpWhy(prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "dyn-a" } }), options)).toBe("");
    expect(pnpWhy(prefs(), { ...options, pnp: { ...options.pnp!, available: false, reason: "no bundles" } })).toBe("Unavailable");
  });
  it("racer: needs a raceline and a localised stack", () => {
    const running = { stack: { running: true, recorder: true, flags: { localization: "false" } } } as unknown as Status;
    expect(trackerWhy(prefs(), null)).toBe("Pick a raceline in Tune");
    const p = prefs({ tracker: { raceline: "track:gym_oval" } });
    expect(trackerWhy(p, running)).toContain("Start mode");
    expect(trackerWhy(p, { ...running, stack: { ...running.stack, flags: { localization: "true" } } })).toBe("");
  });
});

describe("helpers", () => {
  it("patch copies, never mutates", () => {
    const a = prefs();
    const b = patch(a, "gap_follow", { max_speed_mps: 0.5 });
    expect(a.gap_follow.max_speed_mps).toBeNull();
    expect(b.gap_follow).toEqual({ ...a.gap_follow, max_speed_mps: 0.5 });
    expect(patch(a, "record_camera", false).record_camera).toBe(false);
    expect(samePrefs(a, prefs())).toBe(true);
    expect(samePrefs(a, b)).toBe(false);
  });
  it("summaries say what will run", () => {
    expect(gapSummary(prefs())).toBe("lane-2026-10-25, profile speed");
    expect(gapSummary(prefs({ gap_follow: { ...DEFAULT_PREFS.gap_follow, max_speed_mps: 1 } }))).toBe("lane-2026-10-25, 1.00 m/s");
  });
});

// -- lap learning (brief 35) ---------------------------------------------------------------------

const pnpPrefs = (over: Partial<Prefs["pnp"]>): Prefs => prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "dyn-a", ...over } });
const errs = (over: Partial<Prefs["pnp"]>) => pnpErrors({ ...DEFAULT_PREFS.pnp, ...over }, options);

describe("lap learning choice", () => {
  it("maps the four buttons to the saved fields and back", () => {
    expect(lapChoice(DEFAULT_PREFS.pnp)).toBe("off");
    for (const c of ["off", "observe", "v0", "v1"] as const) {
      expect(lapChoice({ ...DEFAULT_PREFS.pnp, ...lapChoicePatch(c) })).toBe(c);
    }
    expect(lapChoicePatch("observe")).toEqual({ lap_memory: true, lap_mode: "observe" });
  });
});

describe("pnpErrors lap rules, in the agent's words", () => {
  it("defaults are valid", () => expect(errs({})).toEqual({}));
  it("a mode other than v0 needs lap memory, except observe", () => {
    expect(errs({ lap_mode: "v1", lap_memory: false }).lap_mode).toBe("pnp lap mode v1 needs lap memory on");
    expect(errs({ lap_mode: "observe", lap_memory: false }).lap_mode).toBe("lap_mode=observe is not available in this build");
  });
  it("v1 needs start_scan or camera", () => {
    expect(errs({ lap_memory: true, lap_mode: "v1", lap_source: "map_pose" }).lap_source).toBe("pnp lap mode v1 needs lap source start_scan or camera");
    expect(errs({ lap_memory: true, lap_mode: "v0", lap_source: "map_pose" })).toEqual({});
    // brief 51: the camera source is a lap source the build offers once the launch declares it
    // owner decision 29: v1 on the camera source is allowed where the build offers the camera
    expect(errs({ lap_memory: true, lap_mode: "v1", lap_source: "camera" }).lap_source).toBe("lap_source=camera is not available in this build");
    expect(errs({ lap_memory: true, lap_mode: "v0", lap_source: "camera" }).lap_source).toBe("lap_source=camera is not available in this build");
  });
  it("the lap 1 cap needs lap memory or observe, a valid range and at most the speed cap", () => {
    expect(errs({ v_lap1_mps: 0.3 }).v_lap1_mps).toBe("pnp lap 1 cap needs lap memory on or lap mode observe");
    expect(errs({ v_lap1_mps: 0.3, lap_memory: true })).toEqual({});
    expect(errs({ v_lap1_mps: 0.6, lap_memory: true }).v_lap1_mps).toBe("pnp lap 1 cap cannot exceed the speed cap");
    expect(errs({ v_lap1_mps: 0.1, lap_memory: true }).v_lap1_mps).toBe("pnp lap 1 cap must be between 0.2 and 1.5 m/s");
    expect(errs({ v_lap1_mps: Number.NaN, lap_memory: true }).v_lap1_mps).toBeDefined();
  });
  it("require needs the counter", () => {
    expect(errs({ require_lap_counter: true, lap_counter: false }).require_lap_counter).toBe("require lap counter needs the lap counter on");
    expect(errs({ require_lap_counter: true })).toEqual({});
  });
  it("the shadow net may not be the driving net", () => {
    const net = { backend: "net", perception: "net-a", shadow_perception: "net-a" };
    expect(errs(net).shadow_perception).toBe("the shadow perception bundle cannot be the driving one");
    expect(errs({ ...net, backend: "geometric" })).toEqual({});
  });
  it("a mode the car's launch file does not declare is not available in this build", () => {
    const observe = { ...DEFAULT_PREFS.pnp, ...lapChoicePatch("observe") };
    expect(pnpErrors(observe, options).lap_mode).toBe("lap_mode=observe is not available in this build");
    const withObserve = { ...options, pnp: { ...options.pnp!, lap_modes: ["v0", "v1", "observe"] } } as Options;
    expect(pnpErrors(observe, withObserve)).toEqual({});
    // an older agent that reports no list is not second-guessed
    const old = { ...options, pnp: { ...options.pnp!, lap_modes: undefined } } as Options;
    expect(pnpErrors(observe, old)).toEqual({});
  });
  it("shows up in prefsProblems and stops the button", () => {
    const bad = pnpPrefs({ lap_mode: "v1", lap_memory: false });
    expect(prefsProblems(bad, options).join(" ")).toContain("needs lap memory on");
    expect(pnpWhy(bad, options)).toBe("Fix Tune values");
  });
});

describe("pnpBody lap learning", () => {
  const json = (p: Prefs) => JSON.parse(JSON.stringify(pnpBody(p, options)));
  it("an untouched card sends today's request: no lap fields", () => {
    expect(json(pnpPrefs({}))).toEqual({
      mode: "pnp",
      pnp_backend: "geometric",
      pnp_dynamics: "dyn-a",
      pnp_perception: "",
      pnp_params: "",
      pnp_v_max_mps: 0.5,
    });
  });
  it("includes only the fields that changed", () => {
    expect(json(pnpPrefs({ lap_memory: true, v_lap1_mps: 0.4 }))).toMatchObject({ pnp_lap_memory: true, pnp_v_lap1_mps: 0.4 });
    const v1 = json(pnpPrefs({ ...lapChoicePatch("v1"), lap_counter: false, shadow_perception: "net-a" }));
    expect(v1).toMatchObject({ pnp_lap_memory: true, pnp_lap_mode: "v1", pnp_lap_counter: false, pnp_shadow_perception: "net-a" });
    expect(v1).not.toHaveProperty("pnp_lap_source");
    expect(v1).not.toHaveProperty("pnp_require_lap_counter");
    expect(json(pnpPrefs({ lap_memory: true, lap_source: "map_pose" }))).toMatchObject({ pnp_lap_source: "map_pose" });
    expect(json(pnpPrefs({ require_lap_counter: true }))).toMatchObject({ pnp_require_lap_counter: true });
    expect(json(pnpPrefs({ ...lapChoicePatch("observe") }))).toMatchObject({ pnp_lap_mode: "observe", pnp_lap_memory: true });
  });
  it("lap settings are not sent while lap learning is off, and a stale shadow name is dropped", () => {
    const off = json(pnpPrefs({ v_lap1_mps: 0.3, lap_source: "map_pose", shadow_perception: "gone" }));
    expect(off).not.toHaveProperty("pnp_v_lap1_mps");
    expect(off).not.toHaveProperty("pnp_lap_source");
    expect(off).not.toHaveProperty("pnp_lap_memory");
    expect(off).not.toHaveProperty("pnp_shadow_perception");
  });
});

describe("the camera lap length ratio band (owner decision 21)", () => {
  const cam = { ...options, pnp: { ...options.pnp!, lap_sources: ["start_scan", "map_pose", "camera"] } } as Options;
  const band = { lap_memory: true, lap_source: "camera" as const, lap_length_ratio_min: 0.75, lap_length_ratio_max: 1.5 };
  const bodyOf = (over: Partial<Prefs["pnp"]>) => JSON.parse(JSON.stringify(pnpBody(pnpPrefs(over), cam)));
  it("defaults to the registered band and sends nothing", () => {
    expect(DEFAULT_PREFS.pnp.lap_length_ratio_min).toBe(0);
    expect(DEFAULT_PREFS.pnp.lap_length_ratio_max).toBe(0);
    expect(bodyOf({ lap_memory: true, lap_source: "camera" })).not.toHaveProperty("pnp_lap_length_ratio_min");
  });
  it("sends both ratios with the camera source", () => {
    expect(bodyOf(band)).toMatchObject({ pnp_lap_length_ratio_min: 0.75, pnp_lap_length_ratio_max: 1.5, pnp_lap_source: "camera" });
    expect(pnpSummary({ ...DEFAULT_PREFS, pnp: { ...DEFAULT_PREFS.pnp, ...band } }, cam)).toContain("length 0.75 to 1.5 x reference");
  });
  it("does not send them for another source or with lap learning off", () => {
    expect(bodyOf({ ...band, lap_source: "map_pose" })).not.toHaveProperty("pnp_lap_length_ratio_max");
    expect(bodyOf({ ...band, lap_memory: false })).not.toHaveProperty("pnp_lap_length_ratio_max");
  });
  it("refuses a band that does not straddle one, or a source that is not camera", () => {
    const e = (over: Partial<Prefs["pnp"]>) => pnpErrors({ ...DEFAULT_PREFS.pnp, ...band, ...over }, cam);
    expect(e({})).toEqual({});
    expect(e({ lap_length_ratio_min: 1 }).lap_length_ratio_min).toBe("pnp lap length ratios must be 0 < min < 1 < max < 2");
    expect(e({ lap_length_ratio_max: 2 }).lap_length_ratio_min).toBe("pnp lap length ratios must be 0 < min < 1 < max < 2");
    expect(e({ lap_length_ratio_max: 0 }).lap_length_ratio_min).toBe("pnp lap length ratios must be 0 < min < 1 < max < 2");
    expect(e({ lap_source: "map_pose" }).lap_length_ratio_min).toBe("pnp lap length ratios apply to lap source camera only");
  });
});

describe("pnpSummary", () => {
  it("says what will run", () => {
    expect(pnpSummary(pnpPrefs({}), options)).toBe("geometric, cap 0.50, lap learning off, lap counter on");
    const p = pnpPrefs({ v_max_mps: 1, v_lap1_mps: 0.5, ...lapChoicePatch("v0") });
    expect(pnpSummary(p, options)).toBe("geometric, cap 1.00, D v0 from 0.50, lap counter on");
    const full = pnpPrefs({ ...lapChoicePatch("v1"), lap_counter: true, require_lap_counter: true, shadow_perception: "net-a" });
    expect(pnpSummary(full, options)).toBe("geometric, cap 0.50, D v1 from 0.50, lap counter required, shadow net-a");
    expect(pnpSummary(pnpPrefs({ lap_counter: false }), options)).toContain("lap counter off");
    expect(pnpSummary(pnpPrefs({ ...lapChoicePatch("observe"), lap_source: "map_pose" }), options)).toContain("observe from 0.50, source map_pose");
  });
});

describe("the camera lap counter rate", () => {
  const bodyOf = (over: Partial<Prefs["pnp"]>) => JSON.parse(JSON.stringify(pnpBody(pnpPrefs(over), options)));
  it("defaults to the launch's own rate and sends nothing", () => {
    expect(DEFAULT_PREFS.pnp.lap_rate_hz).toBe(0);
    expect(bodyOf({})).not.toHaveProperty("pnp_lap_rate_hz");
  });
  it("sends 30 Hz while the counter is on, and not with it off", () => {
    expect(bodyOf({ lap_rate_hz: 30 })).toMatchObject({ pnp_lap_rate_hz: 30 });
    expect(bodyOf({ lap_rate_hz: 30, lap_counter: false })).not.toHaveProperty("pnp_lap_rate_hz");
    expect(pnpSummary({ ...DEFAULT_PREFS, pnp: { ...DEFAULT_PREFS.pnp, lap_rate_hz: 30 } }, options)).toContain("counter 30 Hz");
  });
  it("refuses a rate out of range or with the counter off", () => {
    const e = (over: Partial<Prefs["pnp"]>) => pnpErrors({ ...DEFAULT_PREFS.pnp, ...over }, options);
    expect(e({ lap_rate_hz: 30 })).toEqual({});
    expect(e({ lap_rate_hz: 31 }).lap_rate_hz).toBe("pnp lap counter rate must be a number from 0 to 30 Hz");
    expect(e({ lap_rate_hz: 30, lap_counter: false }).lap_rate_hz).toBe("pnp lap counter rate needs the lap counter on");
  });
});

describe("prototype switches (owner decision 29)", () => {
  const camera = { ...options, pnp: { ...options.pnp!, lap_sources: ["start_scan", "map_pose", "camera"] } } as unknown as Options;
  const withP = (over: Partial<Prefs["pnp"]>): Prefs => prefs({ pnp: { ...DEFAULT_PREFS.pnp, dynamics: "dyn-a", ...over } });
  const e = (over: Partial<Prefs["pnp"]>) => pnpErrors({ ...DEFAULT_PREFS.pnp, ...over }, camera);
  const v1 = { lap_memory: true, lap_mode: "v1" as const, lap_source: "camera" as const };

  it("send nothing while off", () => {
    const b = pnpBody(withP({}), options);
    for (const k of ["pnp_dv1_variant", "pnp_dynamics_fast_mlp", "pnp_dynamics_mlp_float32", "pnp_driving_reference", "pnp_dynamics_adaptation", "pnp_rt_sched"]) {
      expect(b).not.toHaveProperty(k, expect.anything());
    }
    expect(DEFAULT_PREFS.pnp).toMatchObject({ dv1_variant: "registered", dynamics_fast_mlp: false, dynamics_mlp_float32: false, driving_reference: false, dynamics_adaptation: false, rt_sched: false });
  });
  it("sends the driving reference switch only when on", () => {
    expect(pnpBody(withP({ driving_reference: true }), options)).toMatchObject({ pnp_driving_reference: true });
  });
  it("send each switch when on", () => {
    expect(pnpBody(withP({ ...v1, dv1_variant: "K3" }), options)).toMatchObject({ pnp_dv1_variant: "K3", pnp_lap_mode: "v1", pnp_lap_source: "camera" });
    expect(pnpBody(withP({ ...v1, dv1_variant: "K3s" }), options)).toMatchObject({ pnp_dv1_variant: "K3s", pnp_lap_mode: "v1" });
    expect(pnpBody(withP({ ...v1, dv1_variant: "K4" }), options)).toMatchObject({ pnp_dv1_variant: "K4", pnp_lap_mode: "v1" });
    expect(pnpBody(withP({ ...v1, dv1_variant: "K5" }), options)).toMatchObject({ pnp_dv1_variant: "K5", pnp_lap_mode: "v1" });
    expect(pnpBody(withP({ ...v1, dv1_variant: "K6" }), options)).toMatchObject({ pnp_dv1_variant: "K6", pnp_lap_mode: "v1" });
    expect(pnpBody(withP({ dynamics_fast_mlp: true, dynamics_mlp_float32: true, dynamics_adaptation: true, rt_sched: true }), options)).toMatchObject({
      pnp_dynamics_fast_mlp: true,
      pnp_dynamics_mlp_float32: true,
      pnp_dynamics_adaptation: true,
      pnp_rt_sched: true,
    });
  });
  it("refuse a D v1 variant outside lap mode v1, with the agent's words", () => {
    expect(e({ dv1_variant: "K3" }).dv1_variant).toBe("pnp D v1 variant needs lap mode v1");
    expect(e({ lap_memory: true, lap_mode: "v0", dv1_variant: "K1" }).dv1_variant).toBe("pnp D v1 variant needs lap mode v1");
    expect(e({ ...v1, dv1_variant: "K3" })).toEqual({});
    expect(e({ ...v1, dv1_variant: "K3s" })).toEqual({});
    expect(e({ ...v1, dv1_variant: "K4" })).toEqual({});
    expect(e({ ...v1, dv1_variant: "K5" })).toEqual({});
    expect(e({ ...v1, dv1_variant: "K6" })).toEqual({});
    expect(e({ ...v1, dv1_variant: "K9" as never }).dv1_variant).toContain("must be one of");
  });
  it("show up in the summary", () => {
    const s = pnpSummary(withP({ ...v1, dv1_variant: "K3", dynamics_fast_mlp: true, dynamics_mlp_float32: true, rt_sched: true }), options);
    expect(s).toContain("variant K3");
    expect(s).toContain("fast MLP");
    expect(s).toContain("float32 MLP");
    expect(s).toContain("rt_sched");
  });
  it("preset sets every learned part, RT scheduling, float32 and no reverse, and leaves adaptation off", () => {
    const p = prototypePatch(options);
    expect(p).toMatchObject({
      backend: "net",
      perception: PROTOTYPE.perception,
      dynamics: PROTOTYPE.dynamics,
      v_max_mps: 1.3,
      v_lap1_mps: 0.9,
      v_cap_step_mps: 0.2,
      lap_memory: true,
      lap_mode: "v1",
      lap_source: "camera",
      lap_rate_hz: 30,
      lap_length_ratio_min: 0.75,
      lap_length_ratio_max: 1.5,
      dv1_variant: "K6",
      dynamics_fast_mlp: true,
      dynamics_mlp_float32: true,
      driving_reference: true,
      dynamics_adaptation: false,
      rt_sched: true,
      recovery_off: true,
    });
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, ...p }, camera)).toEqual({});
    expect(pnpBody(prefs({ pnp: { ...DEFAULT_PREFS.pnp, ...p } }), camera)).toMatchObject({
      pnp_v_lap1_mps: 0.9,
      pnp_v_cap_step_mps: 0.2,
      pnp_dynamics_fast_mlp: true,
      pnp_dynamics_mlp_float32: true,
      pnp_driving_reference: true,
      pnp_rt_sched: true,
      pnp_recovery_off: true,
      pnp_dv1_variant: "K6",
    });
  });
  it("preset matches PROFILES['prototype'] of pnp.launch.py (owner decision 45, PLAN_PNP P4)", () => {
    const src = readFileSync(join(__dirname, "../../../../ros_ws/src/racer_bringup/launch/pnp.launch.py"), "utf8");
    const block = /^\s*"prototype": \{\n([\s\S]*?)^\s*\},/m.exec(src);
    expect(block, "PROFILES['prototype'] in pnp.launch.py").not.toBeNull();
    const proto: Record<string, string> = {};
    for (const m of block![1].matchAll(/^\s*"(\w+)": "([^"]*)",/gm)) proto[m[1]] = m[2];
    const p = prototypePatch(camera);
    const base = (path: string) => path.split("/").pop();
    expect(Object.keys(proto).sort()).toEqual(
      ["backend", "driving_reference", "dv1_variant", "dynamics_adaptation", "dynamics_bundle", "dynamics_fast_mlp", "dynamics_mlp_float32", "lap_counter", "lap_length_ratio_max", "lap_length_ratio_min", "lap_memory", "lap_mode", "lap_rate_hz", "lap_source", "perception_bundle", "recovery_enabled", "reset_on_brake", "v_cap_step_mps", "v_lap1_mps", "v_max_mps"].sort(),
    );
    expect(String(p.driving_reference)).toBe(proto.driving_reference); // PLAN_PNP P5
    expect(p.backend).toBe(proto.backend);
    expect(p.perception).toBe(base(proto.perception_bundle));
    expect(p.dynamics).toBe(base(proto.dynamics_bundle));
    expect(p.dv1_variant).toBe(proto.dv1_variant);
    expect(String(p.dynamics_fast_mlp)).toBe(proto.dynamics_fast_mlp);
    expect(String(p.dynamics_mlp_float32)).toBe(proto.dynamics_mlp_float32);
    expect(String(p.dynamics_adaptation)).toBe(proto.dynamics_adaptation);
    expect(String(!p.recovery_off)).toBe(proto.recovery_enabled);
    expect(proto.reset_on_brake).toBe("false"); // the launch default: the app sends nothing
    expect(String(p.lap_memory)).toBe(proto.lap_memory);
    expect(p.lap_mode).toBe(proto.lap_mode);
    expect(p.lap_source).toBe(proto.lap_source);
    expect(String(p.lap_counter)).toBe(proto.lap_counter);
    expect(p.lap_rate_hz).toBe(Number(proto.lap_rate_hz));
    expect(p.lap_length_ratio_min).toBe(Number(proto.lap_length_ratio_min));
    expect(p.lap_length_ratio_max).toBe(Number(proto.lap_length_ratio_max));
    expect(p.v_lap1_mps).toBe(Number(proto.v_lap1_mps));
    expect(p.v_cap_step_mps).toBe(Number(proto.v_cap_step_mps));
    expect(p.v_max_mps).toBe(Number(proto.v_max_mps));
    // rt_sched is a launch argument, not a profile key; owner decision 45 runs the profile with it on
    expect(proto).not.toHaveProperty("rt_sched");
    expect(p.rt_sched).toBe(true);
  });
  it("cap step: sent only with lap memory (not observe), range checked, in the summary", () => {
    const on = { lap_memory: true, v_cap_step_mps: 0.2 };
    expect(pnpBody(withP(on), options)).toMatchObject({ pnp_v_cap_step_mps: 0.2 });
    expect(pnpBody(withP({ v_cap_step_mps: 0.2 }), options)).not.toHaveProperty("pnp_v_cap_step_mps", expect.anything());
    expect(pnpBody(withP({ ...on, lap_mode: "observe" }), options)).not.toHaveProperty("pnp_v_cap_step_mps", expect.anything());
    expect(pnpBody(withP({ lap_memory: true }), options)).not.toHaveProperty("pnp_v_cap_step_mps", expect.anything());
    expect(e({ v_cap_step_mps: 0 }).v_cap_step_mps).toBe("pnp cap step must be between 0.01 and 1 m/s");
    expect(e({ v_cap_step_mps: 0.2 })).toEqual({});
    expect(pnpSummary(withP(on), options)).toContain("step 0.20");
    expect(DEFAULT_PREFS.pnp.v_cap_step_mps).toBeNull();
  });
  it("preset keeps the cap under the dynamics bundle's validity", () => {
    const limited = {
      ...options,
      pnp: { ...options.pnp!, dynamics: [PROTOTYPE.dynamics], dynamics_v_max_mps: { [PROTOTYPE.dynamics]: 1.0 } },
    } as unknown as Options;
    expect(prototypePatch(limited).v_max_mps).toBe(1.0);
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, ...prototypePatch(limited) }, limited).v_max_mps).toBeUndefined();
  });
  it("marks the v3 perception bundle as a candidate, not v2", () => {
    expect(CANDIDATE_BUNDLES).toContain("trackperc-v3-2026-11-23");
    expect(bundleLabel("trackperc-v3-2026-11-23")).toBe("trackperc-v3-2026-11-23 (candidate)");
    expect(bundleLabel(PROTOTYPE.perception)).toBe(PROTOTYPE.perception);
  });
  it("marks the v4 perception bundle as a candidate (its stated rule failed), and the prototype keeps v2", () => {
    expect(bundleLabel("trackperc-v4-2026-11-25")).toBe("trackperc-v4-2026-11-25 (candidate)");
    expect(PROTOTYPE.perception).toBe("trackperc-v2-2026-11-14");
  });
  it("marks the v5 perception bundle as a candidate (its stated rule failed), and the prototype keeps v2", () => {
    expect(bundleLabel("trackperc-v5-2026-11-25")).toBe("trackperc-v5-2026-11-25 (candidate)");
    expect(PROTOTYPE.perception).toBe("trackperc-v2-2026-11-14");
  });
  it("marks the v6 perception bundle as a candidate (its internal screen failed), and the prototype keeps v2", () => {
    expect(bundleLabel("trackperc-v6-2026-11-25")).toBe("trackperc-v6-2026-11-25 (candidate)");
    expect(PROTOTYPE.perception).toBe("trackperc-v2-2026-11-14");
  });
  it("marks the v8 perception bundle (arc-length labels) as a candidate, and the prototype keeps v2", () => {
    expect(bundleLabel("trackperc-v8-2026-11-25")).toBe("trackperc-v8-2026-11-25 (candidate)");
    expect(PROTOTYPE.perception).toBe("trackperc-v2-2026-11-14");
  });
  it("marks the R6 dynamics bundle as a candidate (GP2g-R failed), not dyn-v0.1 or the prototype", () => {
    expect(bundleLabel("dyn-v0.6r-2026-11-24")).toBe("dyn-v0.6r-2026-11-24 (candidate)");
    expect(bundleLabel("dyn-v0.1-2026-11-12")).toBe("dyn-v0.1-2026-11-12");
    expect(bundleLabel(PROTOTYPE.dynamics)).toBe(PROTOTYPE.dynamics);
  });
  it("marks dyn-v0.8 as a candidate (its rule against dyn-v0.7p failed)", () => {
    expect(bundleLabel("dyn-v0.8-2026-11-25")).toBe("dyn-v0.8-2026-11-25 (candidate)");
    expect(PROTOTYPE.dynamics).not.toBe("dyn-v0.8-2026-11-25");
  });
  it("marks dyn-v0.9 (ground scale) as a candidate (Y1 and solve items failed)", () => {
    expect(bundleLabel("dyn-v0.9-2026-11-25")).toBe("dyn-v0.9-2026-11-25 (candidate)");
  });
  it("marks dyn-v0.10 (8 wide, ground scale) as a candidate (Y1 item failed); the prototype uses dyn-v0.11 (PLAN_PNP2 P0)", () => {
    expect(bundleLabel("dyn-v0.10-2026-11-25")).toBe("dyn-v0.10-2026-11-25 (candidate)");
    expect(PROTOTYPE.dynamics).toBe("dyn-v0.11-2026-12-01");
  });
});

describe("lean preset (PLAN_PNP P2, profile:=lean)", () => {
  const camera = { ...options, pnp: { ...options.pnp!, lap_modes: ["v0", "v1", "observe"], lap_sources: ["start_scan", "map_pose", "camera"], dynamics: [LEAN.dynamics], perception: [LEAN.perception] } } as unknown as Options;
  const LAUNCH = join(__dirname, "../../../../ros_ws/src/racer_bringup/launch/pnp.launch.py");

  /** PROFILES["lean"] of pnp.launch.py as name -> text. */
  function launchLean(): Record<string, string> {
    const src = readFileSync(LAUNCH, "utf8");
    const block = /^\s*"lean": \{\n([\s\S]*?)^\s*\},/m.exec(src);
    expect(block, "PROFILES['lean'] in pnp.launch.py").not.toBeNull();
    const out: Record<string, string> = {};
    for (const m of block![1].matchAll(/^\s*"(\w+)": "([^"]*)",/gm)) out[m[1]] = m[2];
    return out;
  }

  it("matches PROFILES['lean'] of pnp.launch.py", () => {
    const lean = launchLean();
    const p = leanPatch(camera);
    const base = (path: string) => path.split("/").pop();
    expect(Object.keys(lean).sort()).toEqual(
      ["backend", "driving_reference", "dynamics_adaptation", "dynamics_bundle", "dynamics_fast_mlp", "lap_counter", "lap_length_ratio_max", "lap_length_ratio_min", "lap_memory", "lap_mode", "lap_rate_hz", "lap_source", "perception_bundle", "recovery_enabled", "v_cap_step_mps", "v_lap1_mps", "v_max_mps"].sort(),
    );
    expect(String(p.driving_reference)).toBe(lean.driving_reference); // PLAN_PNP P5
    expect(String(!p.recovery_off)).toBe(lean.recovery_enabled); // PLAN_PNP P3
    expect(p.backend).toBe(lean.backend);
    expect(p.perception).toBe(base(lean.perception_bundle));
    expect(p.dynamics).toBe(base(lean.dynamics_bundle));
    expect(String(p.dynamics_fast_mlp)).toBe(lean.dynamics_fast_mlp);
    expect(String(p.dynamics_adaptation)).toBe(lean.dynamics_adaptation);
    expect(String(p.lap_memory)).toBe(lean.lap_memory);
    expect(p.lap_mode).toBe(lean.lap_mode);
    expect(p.lap_source).toBe(lean.lap_source);
    expect(String(p.lap_counter)).toBe(lean.lap_counter);
    expect(p.lap_rate_hz).toBe(Number(lean.lap_rate_hz));
    expect(p.lap_length_ratio_min).toBe(Number(lean.lap_length_ratio_min));
    expect(p.lap_length_ratio_max).toBe(Number(lean.lap_length_ratio_max));
    expect(p.v_lap1_mps).toBe(Number(lean.v_lap1_mps));
    expect(p.v_cap_step_mps).toBe(Number(lean.v_cap_step_mps)); // PLAN_PNP P4
    expect(p.v_max_mps).toBe(Number(lean.v_max_mps));
  });

  it("sends explicit arguments, D v0 and no prototype switches, and is valid", () => {
    const p = leanPatch(camera);
    expect(pnpErrors({ ...DEFAULT_PREFS.pnp, ...p }, camera)).toEqual({});
    const b = pnpBody(prefs({ pnp: { ...DEFAULT_PREFS.pnp, ...p } }), camera);
    expect(b).toMatchObject({
      mode: "pnp",
      pnp_backend: "net",
      pnp_perception: LEAN.perception,
      pnp_dynamics: LEAN.dynamics,
      pnp_v_max_mps: 1.3,
      pnp_v_lap1_mps: 0.9,
      pnp_v_cap_step_mps: 0.2,
      pnp_lap_memory: true,
      pnp_lap_source: "camera",
      pnp_lap_rate_hz: 30,
      pnp_lap_length_ratio_min: 0.75,
      pnp_lap_length_ratio_max: 1.5,
      pnp_recovery_off: true,
      pnp_driving_reference: true, // PLAN_PNP P5
    });
    // lap_mode v0, fast MLP off and adaptation off are the launch defaults: left out, as today
    for (const k of ["pnp_lap_mode", "pnp_dv1_variant", "pnp_dynamics_fast_mlp", "pnp_dynamics_adaptation", "pnp_rt_sched", "pnp_require_lap_counter"]) {
      expect(b).not.toHaveProperty(k, expect.anything());
    }
    expect(b).not.toHaveProperty("profile");
  });

  it("clears a D v1 variant left from the Prototype preset", () => {
    const after = { ...DEFAULT_PREFS.pnp, ...prototypePatch(camera), ...leanPatch(camera) };
    expect(after).toMatchObject({ lap_mode: "v0", dv1_variant: "registered", dynamics_fast_mlp: false });
  });

  it("turns automatic reverse off, and so does the Prototype preset (P3, owner decision 45)", () => {
    expect(leanPatch(camera).recovery_off).toBe(true);
    const back = { ...DEFAULT_PREFS.pnp, ...leanPatch(camera), ...prototypePatch(camera) };
    expect(back.recovery_off).toBe(true);
    expect(pnpBody(prefs({ pnp: back }), camera)).toMatchObject({ pnp_recovery_off: true });
    expect(DEFAULT_PREFS.pnp.recovery_off).toBe(false);
  });
  it("turns RT scheduling and float32 back off when switching from Prototype to Lean", () => {
    const after = { ...DEFAULT_PREFS.pnp, ...prototypePatch(camera), ...leanPatch(camera) };
    expect(after).toMatchObject({ rt_sched: false, dynamics_mlp_float32: false });
  });

  it("keeps the cap under the dynamics bundle's validity", () => {
    const limited = { ...camera, pnp: { ...camera.pnp!, dynamics_v_max_mps: { [LEAN.dynamics]: 1.0 } } } as unknown as Options;
    expect(leanPatch(limited).v_max_mps).toBe(1.0);
  });
});

describe("run header variant tag (PLAN_PNP P2)", () => {
  const withP = (over: Partial<Prefs["pnp"]>): Prefs => prefs({ pnp: { ...DEFAULT_PREFS.pnp, ...over } });
  it("names D v1 and the selected variant for the ML driver", () => {
    expect(runVariantTag(withP({ lap_memory: true, lap_mode: "v1", dv1_variant: "K6" }), "pnp")).toBe("D v1 K6");
    expect(runVariantTag(withP({ lap_memory: true, lap_mode: "v1", dv1_variant: "registered" }), "pnp")).toBe("D v1 registered");
    expect(runVariantTag(withP({ lap_memory: true, lap_mode: "v0" }), "pnp")).toBe("D v0");
  });
  it("is empty for other modes, no mode, or lap learning off", () => {
    expect(runVariantTag(withP({ lap_memory: true, lap_mode: "v1", dv1_variant: "K6" }), "gap_follow:lane")).toBe("");
    expect(runVariantTag(withP({ lap_memory: true, lap_mode: "v1", dv1_variant: "K6" }), null)).toBe("");
    expect(runVariantTag(withP({ lap_memory: false }), "pnp")).toBe("");
  });
});

describe("the learned first-lap terminal value (PLAN_PNP2 P9)", () => {
  const withTerminal = { ...options, pnp: { ...options.pnp!, terminal_value: ["terminal-a"] } } as unknown as Options;
  const bodyOf = (over: Partial<Prefs["pnp"]>, opts: Options = withTerminal) => JSON.parse(JSON.stringify(pnpBody(pnpPrefs(over), opts)));
  it("defaults to none and sends nothing", () => {
    expect(DEFAULT_PREFS.pnp.terminal_value).toBe("");
    expect(bodyOf({})).not.toHaveProperty("pnp_terminal_value");
    expect(pnpSummary(pnpPrefs({}), withTerminal)).not.toContain("terminal");
  });
  it("sends a bundle on offer and says so in the summary", () => {
    expect(bodyOf({ terminal_value: "terminal-a" })).toMatchObject({ pnp_terminal_value: "terminal-a" });
    expect(pnpSummary(pnpPrefs({ terminal_value: "terminal-a" }), withTerminal)).toContain("terminal terminal-a");
  });
  it("drops a stale name and one an older agent does not offer", () => {
    expect(bodyOf({ terminal_value: "gone" })).not.toHaveProperty("pnp_terminal_value");
    expect(bodyOf({ terminal_value: "terminal-a" }, options)).not.toHaveProperty("pnp_terminal_value");
  });
  it("the Prototype and Lean presets leave it alone", () => {
    const camera = { ...withTerminal, pnp: { ...withTerminal.pnp!, lap_modes: ["v0", "v1", "observe"], lap_sources: ["start_scan", "map_pose", "camera"] } } as unknown as Options;
    expect(prototypePatch(camera)).not.toHaveProperty("terminal_value");
    expect(leanPatch(camera)).not.toHaveProperty("terminal_value");
    const picked = { ...DEFAULT_PREFS.pnp, terminal_value: "terminal-a" };
    expect({ ...picked, ...prototypePatch(camera) }.terminal_value).toBe("terminal-a");
    expect({ ...picked, ...leanPatch(camera) }.terminal_value).toBe("terminal-a");
  });
});

describe("the Tune tab's preset mark and changed counts", () => {
  const with_ = (v: Partial<Prefs["pnp"]>): Prefs["pnp"] => ({ ...DEFAULT_PREFS.pnp, ...v });

  it("names the preset the values match, else none", () => {
    expect(activePreset(with_(prototypePatch(null)), null)).toBe("prototype");
    expect(activePreset(with_(leanPatch(null)), null)).toBe("lean");
    expect(activePreset(with_({ ...leanPatch(null), rt_sched: true }), null)).toBe("");
    expect(activePreset(DEFAULT_PREFS.pnp, null)).toBe("");
  });

  it("counts changed settings per group, the length ratios once", () => {
    const n = with_({ lap_length_ratio_min: 0.75, lap_length_ratio_max: 1.5, rt_sched: true });
    expect(changedCount(n, DEFAULT_PREFS.pnp, PNP_GROUPS.laps)).toBe(1);
    expect(changedCount(n, DEFAULT_PREFS.pnp, PNP_GROUPS.compute)).toBe(1);
    expect(changedCount(n, DEFAULT_PREFS.pnp, PNP_GROUPS.models)).toBe(0);
  });
});
