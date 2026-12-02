"""Data roles of the second dynamics iteration (dyn-v0.11 and later, owner decision 45).

The first iteration (`iter_roles.py`, dyn-v0.8 to v0.10) kept the 2026-11-23 session (session 2)
out as confirmation data and decided on H1 (the GP2g-R held-out parts of 2026-11-22), which had
been scored four times by its end. This iteration adds the 2026-11-30 car session (session 3, one
bag, four runs: run 1 driven by dyn-v0.7p, runs 2 to 4 by dyn-v0.1) and decides on a part of it
that no model has been scored on. Roles, fixed here before any fit of the iteration:

* train and validation: everything the first iteration's "pnp" mix fits on (dyn-v0.7p's train and
  validation parts of 2026-11-15 and 2026-11-22), plus every part of session 2 (dyn-v0.7p's train
  parts as train, its validation and development parts as validation: dyn-v0.7p trained on that
  session and its development parts were scored once, by dyn-v0.7p's own development evaluation),
  plus the train and validation parts of session 3 below;
* H3 (decides a version): the last `H3_SHARE` of each session 3 run driven at the 1.3 m/s cap
  (runs 2 to 4), after a `GUARD_S` gap. Run 1 (cap 0.6 m/s, the overloaded dyn-v0.7p run that
  stopped and reversed) has no H3 part: it is train and validation only;
* never read here: H1 and H2 of the first iteration (not trained on, not scored), so their counts
  stay at 4 and 6.

The split of session 3 is computed from the bag's run table by `plan_parts` and written to
`SPLIT_FILE`, which must be committed before any fit (`load_parts` refuses an uncommitted one).
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from pathlib import Path

from . import proto

SESSION3_BAG = "2026-12-01T05-50-01_car_teleop"
SESSION2_BAG = "2026-11-24T04-36-54_car_teleop"
SPLIT_FILE = Path("evaluation") / "prereg" / "dyn-iter" / "split-2026-11-30.yaml"

H3 = "h3"
ROLES = (proto.TRAIN, proto.VAL, H3)
FIT_ROLES = (proto.TRAIN, proto.VAL)

MIN_RUN_S = 15.0
MIN_WHEEL_M = 1.0
H3_SHARE = 0.40
GUARD_S = 2.0
VAL_SHARE = 0.15
H3_MIN_CAP_MPS = 1.25  # runs driven at the 1.3 m/s cap; run 1 (0.6) has no H3 part


class RoleRefused(PermissionError):
    """A part was asked for in a role this iteration does not give it."""


def parts_of_run(bag: str, row: Mapping[str, float]) -> list[proto.RunPart]:
    """The train, validation and (for a run at the full cap) H3 parts of one session 3 run."""
    start, end = float(row["start_s"]), float(row["end_s"])
    if end - start < MIN_RUN_S or float(row["wheel_distance_m"]) < MIN_WHEEL_M:
        return []
    run_id = str(row["run_id"])
    if float(row["cap_mps"]) >= H3_MIN_CAP_MPS:
        h3_start = end - H3_SHARE * (end - start)
        fit_end = h3_start - GUARD_S
        h3 = proto.RunPart(bag, run_id, H3, h3_start, end)
    else:
        fit_end, h3 = end, None
    val_start = fit_end - VAL_SHARE * (fit_end - start)
    out = [
        proto.RunPart(bag, run_id, proto.TRAIN, start, val_start),
        proto.RunPart(bag, run_id, proto.VAL, val_start, fit_end),
    ]
    if h3 is not None:
        out.append(h3)
    return out


def plan_parts(bag: str, runs: Sequence[Mapping[str, float]]) -> list[proto.RunPart]:
    return [p for row in runs for p in parts_of_run(bag, row)]


def split_document(parts: Sequence[proto.RunPart], first_scan_log_time_s: float) -> str:
    """The session 3 roles as a byte-stable yaml text."""
    lines = [
        "# Roles of the 2026-11-30 bag (session 3) for the second dynamics iteration",
        "# (training/racer_pnp_dynamics iter2_roles.py). Committed before any fit or score.",
        "kind: development split and held-out H3 (unregistered, owner decision 45)",
        (
            f"rule: {{min_run_s: {MIN_RUN_S}, min_wheel_m: {MIN_WHEEL_M}, h3_share: {H3_SHARE}, "
            f"guard_s: {GUARD_S}, val_share: {VAL_SHARE}, h3_min_cap_mps: {H3_MIN_CAP_MPS}}}"
        ),
        "bags:",
        f"  {SESSION3_BAG}:",
        f"    first_scan_log_time_s: {first_scan_log_time_s:.6f}",
        "    parts:",
    ]
    for p in parts:
        lines.append(
            f"      - {{run: {p.run_id}, role: {p.role}, t_from_s: {p.t_from_s:.3f}, "
            f"t_to_s: {p.t_to_s:.3f}}}"
        )
    return "\n".join(lines) + "\n"


def parse_split(text: str) -> list[proto.RunPart]:
    import yaml

    doc = yaml.safe_load(text)
    parts = [
        proto.RunPart(bag, str(p["run"]), p["role"], float(p["t_from_s"]), float(p["t_to_s"]))
        for bag, entry in doc["bags"].items()
        for p in entry["parts"]
    ]
    check_parts(parts)
    return parts


def check_parts(parts: Iterable[proto.RunPart]) -> None:
    by_run: dict[tuple[str, str], list[proto.RunPart]] = {}
    for p in parts:
        if p.bag != SESSION3_BAG:
            raise RoleRefused(f"{p.name}: the session 3 split holds only {SESSION3_BAG}")
        if p.role not in ROLES:
            raise RoleRefused(f"{p.name}: unknown role {p.role!r}")
        by_run.setdefault((p.bag, p.run_id), []).append(p)
    for key, ps in by_run.items():
        ps = sorted(ps, key=lambda q: q.t_from_s)
        for a, b in zip(ps, ps[1:], strict=False):
            if b.t_from_s < a.t_to_s - 1e-9:
                raise ValueError(f"{key}: parts {a.role} and {b.role} overlap")


def fit_parts(v07p_parts: Iterable[proto.RunPart], s3_parts: Iterable[proto.RunPart]):
    """The parts this iteration fits on: dyn-v0.7p's train and validation parts outside session 2,
    every part of session 2, and the train and validation parts of session 3. Never H3, never a
    development part of the 2026-11-15 session (H2)."""
    out = []
    for p in v07p_parts:
        if p.bag == SESSION2_BAG:
            out.append(p)
        elif p.role in FIT_ROLES and not p.bag.startswith("2026-11-24T"):
            out.append(p)
    out += [p for p in s3_parts if p.role in FIT_ROLES]
    for p in out:
        if p.role == H3:
            raise RoleRefused(f"{p.name}: H3 is never fitted on")
    return out


def fit_split(part_bag: str, role: str) -> str:
    """The split a fitted part's segments take: session 2 development parts validate."""
    if part_bag == SESSION2_BAG and role == proto.DEV:
        return proto.VAL
    return role


def check_fit_segments(names: Sequence[str], splits: Sequence[str]) -> None:
    for name, split in zip(names, splits, strict=True):
        if split not in FIT_ROLES:
            raise RoleRefused(f"{name}: role {split!r} is not train or validation")
