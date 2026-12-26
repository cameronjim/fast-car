// Named setups: the gap follow, ML driver or racer settings kept under a name on this device.
// Pure: the storage is passed in. Loading only takes values that still exist on this car.

import type { Options, Prefs } from "./api";
import { DEFAULT_PREFS, DV1_VARIANTS } from "./prefs";

export type SetupSection = "gap_follow" | "pnp" | "tracker";

export interface Setup {
  name: string;
  section: SetupSection;
  values: Record<string, unknown>;
}

export type SetupStorage = Pick<Storage, "getItem" | "setItem">;

export const SETUPS_KEY = "racer-setups-v1";
export const NAME_MAX = 40;

const SECTIONS: readonly string[] = ["gap_follow", "pnp", "tracker"];

const isRecord = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);

/** Every readable setup; corrupt or unreadable storage gives an empty list. */
export function listSetups(storage: SetupStorage | null): Setup[] {
  try {
    const raw: unknown = JSON.parse(storage?.getItem(SETUPS_KEY) ?? "[]");
    if (!Array.isArray(raw)) return [];
    return raw.filter(
      (s): s is Setup => isRecord(s) && typeof s.name === "string" && SECTIONS.includes(s.section as string) && isRecord(s.values),
    );
  } catch {
    return [];
  }
}

function write(storage: SetupStorage | null, list: Setup[]): boolean {
  try {
    if (!storage) return false;
    storage.setItem(SETUPS_KEY, JSON.stringify(list));
    return true;
  } catch {
    return false;
  }
}

const same = (a: Setup, section: SetupSection, name: string) => a.section === section && a.name === name;

/** Save (or replace) the section's current values under a name. False when it could not be kept. */
export function saveSetup(storage: SetupStorage | null, section: SetupSection, name: string, prefs: Prefs): boolean {
  const n = name.trim().slice(0, NAME_MAX);
  if (!n) return false;
  const setup: Setup = { name: n, section, values: { ...prefs[section] } };
  return write(storage, [...listSetups(storage).filter((s) => !same(s, section, n)), setup]);
}

export function deleteSetup(storage: SetupStorage | null, section: SetupSection, name: string): boolean {
  return write(storage, listSetups(storage).filter((s) => !same(s, section, name)));
}

/** Whether this car still offers a stored value. Fields that name nothing on the car always pass. */
function onCar(section: SetupSection, key: string, v: unknown, options: Options | null): boolean {
  if (section === "gap_follow") return key !== "profile" || !!options?.gap_follow_profiles.includes(v as string);
  if (section === "tracker") return v === "" || !!options?.racelines.includes(v as string);
  const pnp = options?.pnp;
  const listed = (list: readonly string[] | undefined) => v === "" || !!list?.includes(v as string);
  switch (key) {
    case "backend":
      return (pnp?.backends ?? ["geometric", "net"]).includes(v as "net");
    case "dynamics":
      return listed(pnp?.dynamics);
    case "perception":
    case "shadow_perception":
      return listed(pnp?.perception);
    case "params_file":
      return listed(pnp?.params_files);
    case "terminal_value":
      return listed(pnp?.terminal_value);
    // An older agent reports no lists: taken as offered, as the card does.
    case "lap_mode":
      return !pnp?.lap_modes || (pnp.lap_modes as string[]).includes(v as string);
    case "lap_source":
      return !pnp?.lap_sources || (pnp.lap_sources as string[]).includes(v as string);
    case "dv1_variant":
      return (DV1_VARIANTS as readonly string[]).includes(v as string);
    default:
      return true;
  }
}

/**
 * The prefs with a setup's values put in. `skipped` names the stored values that do not exist on
 * this car (or in this app) any more; those settings are left as they were.
 */
export function applySetup(prefs: Prefs, setup: Setup, options: Options | null): { next: Prefs; skipped: { key: string; value: unknown }[] } {
  const section = setup.section;
  const defaults = DEFAULT_PREFS[section] as unknown as Record<string, unknown>;
  const values: Record<string, unknown> = { ...(prefs[section] as unknown as Record<string, unknown>) };
  const skipped: { key: string; value: unknown }[] = [];
  for (const [key, v] of Object.entries(setup.values)) {
    const known = Object.prototype.hasOwnProperty.call(defaults, key);
    // A default of null is a number that may be left to the profile.
    const typed =
      known &&
      (defaults[key] === null ? v === null || Number.isFinite(v) : typeof v === typeof defaults[key] && (typeof v !== "number" || Number.isFinite(v)));
    if (typed && onCar(section, key, v, options)) values[key] = v;
    else skipped.push({ key, value: v });
  }
  return { next: { ...prefs, [section]: values } as Prefs, skipped };
}
