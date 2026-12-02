"""Selection and rule of the second dynamics iteration (dyn-v0.11 and later, owner decision 45).

Goal: a residual at least as accurate as dyn-v0.7p and cheap enough for 512 MPPI samples on the
Jetson. Each version has a rule file, `evaluation/prereg/dyn-iter/<model_id>.yaml`, committed
before its one pass on H3 (`iter2_roles.py`). The items:

* 0: H3 has at least `min_windows` windows;
* 1: macro P1 at 1.0 s at most `max_p1_ratio` times dyn-v0.7p's on H3;
* 2: macro Y1 at 1.0 s at most `max_y1_ratio` times dyn-v0.7p's on H3;
* 3: planner solve p50 (mppi_bench, 512 samples, fast_mlp and float32, ros-dev:ci arm64) at most
  `max_solve_ratio` times dyn-v0.7p's with the same flags, measured before the pass;
* 4: the random sweep of the validity box stays finite and inside the state bounds.

C1, S1, A1, the per direction numbers and the bootstrap intervals are reported, not gated. Only the
shipping model (chosen on validation) is decided; the frontier models (one per config, also chosen
on validation) are scored in the same pass and reported only.
"""

from __future__ import annotations

import hashlib
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
import yaml

PASS, FAIL, INSUFFICIENT = "PASS", "FAIL", "INSUFFICIENT"
REQUIRED_GATE = ("min_windows", "max_p1_ratio", "max_y1_ratio", "max_solve_ratio", "sweep_samples")


class RuleInvalid(ValueError):
    """A rule file that lacks an item or is looser than the iteration's goal."""


@dataclass(frozen=True)
class Rule:
    sha256: str
    doc: Mapping[str, Any]

    @property
    def gate(self) -> Mapping[str, Any]:
        return self.doc["gate"]


def parse_rule(blob: bytes) -> Rule:
    doc = yaml.safe_load(blob.decode("utf-8"))
    for key in ("gate", "reference", "candidate", "heldout"):
        if key not in doc:
            raise RuleInvalid(f"rule lacks {key!r}")
    g = doc["gate"]
    for key in REQUIRED_GATE:
        if key not in g:
            raise RuleInvalid(f"gate lacks {key!r}")
    # the owner's goal: no worse than dyn-v0.7p on P1 and Y1, at most 0.6 times its solve time
    if float(g["max_p1_ratio"]) > 1.0 or float(g["max_y1_ratio"]) > 1.0:
        raise RuleInvalid("P1 and Y1 may not be looser than 1.00 times dyn-v0.7p")
    if float(g["max_solve_ratio"]) > 0.6:
        raise RuleInvalid("the solve item may not be looser than 0.60 times dyn-v0.7p")
    return Rule(hashlib.sha256(blob).hexdigest(), doc)


def worst_ratio(m: Mapping[str, float], ref: Mapping[str, float]) -> float:
    """The larger of the P1 and Y1 ratios to the reference (what the rule's items 1 and 2 bound)."""
    return max(m["P1"] / ref["P1"], m["Y1"] / ref["Y1"])


def select(
    val: Mapping[tuple[str, int], Mapping[str, float]],
    ref: Mapping[str, float],
    allowed_configs: Sequence[str],
) -> tuple[tuple[str, int], dict[str, tuple[str, int]], dict[str, dict[str, float]]]:
    """Choose on validation. `val[(config, seed)]` holds validation P1 and Y1; `ref` dyn-v0.7p's.

    Per config: the seed with the lowest worst ratio (the frontier entry). Shipping: among
    `allowed_configs` (those whose solve item is met), the config with the lowest mean worst ratio
    over its seeds (ties: the narrower name order), then its frontier seed."""
    by_cfg: dict[str, list[tuple[int, float]]] = {}
    for (name, seed), m in val.items():
        by_cfg.setdefault(name, []).append((seed, worst_ratio(m, ref)))
    table: dict[str, dict[str, float]] = {}
    frontier: dict[str, tuple[str, int]] = {}
    for name, rows in by_cfg.items():
        rows.sort()
        best_seed = min(rows, key=lambda r: (r[1], r[0]))[0]
        frontier[name] = (name, best_seed)
        table[name] = {
            "mean_worst_ratio": float(np.mean([w for _, w in rows])),
            **{f"seed{s}": w for s, w in rows},
        }
    ok = [n for n in allowed_configs if n in table]
    if not ok:
        raise ValueError("no allowed config was trained")
    ship = min(ok, key=lambda n: (table[n]["mean_worst_ratio"], n))
    return frontier[ship], frontier, table


@dataclass(frozen=True)
class Item:
    name: str
    value: float
    limit: float
    passed: bool
    note: str = ""


def decide(
    rule: Rule,
    windows: int,
    ref: Mapping[str, float],
    cand: Mapping[str, float],
    solve_ratio: float,
    sweep_passed: bool,
    sweep_samples: int,
) -> tuple[str, list[Item]]:
    g = rule.gate
    items = [
        Item("0 H3 windows", float(windows), float(g["min_windows"]),
             windows >= int(g["min_windows"])),
        Item("1 P1 ratio / dyn-v0.7p", cand["P1"] / ref["P1"], float(g["max_p1_ratio"]),
             cand["P1"] / ref["P1"] <= float(g["max_p1_ratio"])),
        Item("2 Y1 ratio / dyn-v0.7p", cand["Y1"] / ref["Y1"], float(g["max_y1_ratio"]),
             cand["Y1"] / ref["Y1"] <= float(g["max_y1_ratio"])),
        Item("3 solve p50 ratio / dyn-v0.7p (fast_mlp, float32)", solve_ratio,
             float(g["max_solve_ratio"]), solve_ratio <= float(g["max_solve_ratio"])),
        Item("4 validity sweep finite and bounded", float(sweep_samples),
             float(g["sweep_samples"]), sweep_passed and sweep_samples >= int(g["sweep_samples"])),
    ]  # fmt: skip
    if not items[0].passed:
        return INSUFFICIENT, items
    return (PASS if all(i.passed for i in items) else FAIL), items
