// "Copy diagnostics": one plain-text report to paste when asking for help. It is built only from
// what the screens show, and everything goes through redact() so a token cannot slip out with a
// log line. Pure, covered by diagnostics.test.ts.

import type { Check, LogEntry } from "./api";
import type { Problem } from "./problems";

export type LoggedEntry = LogEntry & { warnings?: string[] };

export interface DiagnosticsInput {
  now: number;
  stackRunning: boolean | null;
  checks: Check[];
  problems: Problem[];
  log: LoggedEntry[];
  driveOutput: string;
}

const NAMED = /\b(bearer\s+|[\w-]*(?:token|authorization|password|passwd|secret|api[_-]?key)["']?\s*[:=]\s*["']?(?:bearer\s+)?)([^\s"',&]+)/gi;
const RUN = /[A-Za-z0-9_-]{24,}/g;
const RUN_NAME = /^\d{4}-\d{2}-\d{2}/;

/** Blank anything that is, or looks like, a secret. */
export function redact(text: string): string {
  return text
    .replace(NAMED, "$1[removed]")
    .replace(RUN, (s) => {
      if (RUN_NAME.test(s)) return s;
      return (/[a-z]/.test(s) && /[A-Z]/.test(s)) || /^[0-9a-fA-F]{32,}$/.test(s) ? "[removed]" : s;
    });
}

export function buildDiagnostics(d: DiagnosticsInput): string {
  const iso = (ms: number) => new Date(ms).toISOString();
  const stack = d.stackRunning === null ? "unknown (no status yet)" : d.stackRunning ? "running" : "off";
  const lines = [
    "Racer diagnostics",
    `Time: ${iso(d.now)}`,
    `Car stack: ${stack}`,
    "",
    "Checks",
    ...d.checks.map((c) => `  [${c.level}] ${c.label}${c.required ? "" : " (optional)"}: ${c.detail}`),
    "",
    "Problems",
    ...(d.problems.length ? d.problems.map((p) => `  ${iso(p.at)} ${p.title}: ${p.detail}`) : ["  none"]),
    "",
    "Action log (newest first)",
    ...d.log.slice(0, 40).map((e) => {
      const warn = e.warnings?.length ? ` warnings: ${e.warnings.join("; ")}` : "";
      const over = e.override ? ` override: ${e.override_reason ?? ""}` : "";
      return `  ${iso(e.ts * 1000)} ${e.ok ? "ok" : "FAILED"} ${e.action} ${e.detail}${warn}${over}`;
    }),
    "",
    "Drive output",
    d.driveOutput.trim() || "(empty)",
  ];
  return redact(lines.join("\n")) + "\n";
}
