// The pre-drive override: what the operator ticked and why, kept outside any one tab.
//
// 2026-12-07 on the car: the Drive tab held the tick, the reason and the refusal in its own state.
// A refused start says "See Logs"; going to Logs and back unmounted the Drive tab, wiped all three,
// and the next press went out without the override and was refused again, however often the
// owner ticked it. This module keeps them for the life of the page, and says when to offer the
// override before the first press (a required check is not green and the agent can override it).

import { ApiError, type Check, type Status } from "./api";

export interface OverrideFields {
  override: boolean;
  override_reason: string;
}

/** The tick, the reason and the last overridable refusal, shared by every drive start. */
export class OverrideMemory {
  override = false;
  reason = "";
  refusal: string | null = null;

  /**
   * The fields a start sends. Throws (and sends nothing) when the override is ticked without a
   * reason, the same rule the agent applies.
   */
  fields(): OverrideFields {
    if (this.override && !this.reason.trim()) throw new ApiError("Give a reason to override", 400, null);
    return { override: this.override, override_reason: this.override ? this.reason : "" };
  }

  /** After a start the agent accepted: the next start needs a fresh tick (each override is logged). */
  accepted(): void {
    this.override = false;
    this.refusal = null;
  }

  /** After a refusal: keep its message when the agent says it can be overridden. */
  refused(message: string, overridable: boolean): void {
    this.refusal = overridable ? message : null;
  }
}

/** One per page: survives tab switches. */
export const overrideMemory = new OverrideMemory();

/**
 * The required checks that are not green and that an override can pass (the agent never lets an
 * override past a hard red check, such as the bag recorder).
 */
export function overridableChecks(status: Status | null): Check[] {
  if (!status) return [];
  return status.checks.checks.filter((c) => c.required && c.level !== "green" && !(c.hard && c.level === "red"));
}

/** The panel's message, or null when there is nothing to override. */
export function overridePrompt(refusal: string | null, status: Status | null): string | null {
  if (refusal) return refusal;
  const bad = overridableChecks(status);
  if (!bad.length) return null;
  return `Not all green: ${bad.map((c) => `${c.label} (${c.level}): ${c.detail}`).join("; ")}`;
}
