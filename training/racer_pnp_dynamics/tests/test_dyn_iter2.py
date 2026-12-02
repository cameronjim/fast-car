"""L1 of the second dynamics iteration (dyn-v0.11 and later): the session 3 split (H3 only on runs
at the full cap, after a guard, never fitted on), the fit roles (session 2 in, H2 and H3 out), the
committed split file matching the rule, the rule file checks (never looser than 1.00 x dyn-v0.7p on
P1 and Y1 or 0.60 x its solve time), the decision at pass, at threshold and over, and the
validation selection (worst of the P1 and Y1 ratios, shipping only from eligible configs)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml
from racer_pnp_dynamics import iter2_roles, iter2_rule, proto
from racer_pnp_dynamics.vehicle import repo_root

ROOT = repo_root()
S3 = iter2_roles.SESSION3_BAG
S2 = iter2_roles.SESSION2_BAG


def _row(run_id: str, start: float, end: float, cap: float, wheel: float = 50.0) -> dict:
    return {"run_id": run_id, "start_s": start, "end_s": end, "cap_mps": cap,
            "wheel_distance_m": wheel}  # fmt: skip


def test_full_cap_run_has_h3_at_the_end_after_a_guard():
    parts = iter2_roles.parts_of_run(S3, _row("R1", 100.0, 200.0, 1.3))
    roles = [p.role for p in parts]
    assert roles == ["train", "val", "h3"]
    tr, va, h3 = parts
    assert h3.t_to_s == pytest.approx(200.0)
    assert h3.t_from_s == pytest.approx(200.0 - iter2_roles.H3_SHARE * 100.0)
    assert h3.t_from_s - va.t_to_s == pytest.approx(iter2_roles.GUARD_S)
    assert tr.t_to_s == pytest.approx(va.t_from_s)
    assert va.duration_s == pytest.approx(iter2_roles.VAL_SHARE * (va.t_to_s - tr.t_from_s))


def test_slow_run_is_fit_only_and_short_runs_are_dropped():
    parts = iter2_roles.parts_of_run(S3, _row("R0", 0.0, 90.0, 0.6))
    assert [p.role for p in parts] == ["train", "val"]
    assert parts[-1].t_to_s == pytest.approx(90.0)
    assert iter2_roles.parts_of_run(S3, _row("R9", 0.0, 10.0, 1.3)) == []
    assert iter2_roles.parts_of_run(S3, _row("R9", 0.0, 60.0, 1.3, wheel=0.5)) == []


def test_split_document_round_trips_and_refuses_overlap_and_other_bags():
    parts = iter2_roles.plan_parts(S3, [_row("R0", 0, 90, 0.6), _row("R1", 100, 200, 1.3)])
    back = iter2_roles.parse_split(iter2_roles.split_document(parts, 123.0))
    assert [(p.run_id, p.role) for p in back] == [(p.run_id, p.role) for p in parts]
    with pytest.raises(iter2_roles.RoleRefused):
        iter2_roles.check_parts([proto.RunPart(S2, "R0", "train", 0, 1)])
    with pytest.raises(ValueError):
        iter2_roles.check_parts(
            [proto.RunPart(S3, "R0", "train", 0, 5), proto.RunPart(S3, "R0", "h3", 4, 9)]
        )


def test_committed_split_matches_the_rule_and_the_runs_table():
    text = (ROOT / iter2_roles.SPLIT_FILE).read_text()
    parts = iter2_roles.parse_split(text)
    assert {p.role for p in parts} == set(iter2_roles.ROLES)
    runs = Path("/Users/cameronjim/code/car-data/pnp/cache") / f"{S3}.runs-v05.json"
    if runs.is_file():  # the bag's runs table lives on the training machine only
        doc = json.loads(runs.read_text())
        expect = iter2_roles.split_document(
            iter2_roles.plan_parts(S3, doc["runs"]), float(doc["first_scan_log_time_s"])
        )
        assert expect == text


def test_fit_parts_take_session2_and_never_h2_or_h3():
    v07p = [
        proto.RunPart("2026-11-16T02-18-54_car_teleop", "R0", "train", 0, 1),
        proto.RunPart("2026-11-16T02-18-54_car_teleop", "R0", "dev", 2, 3),  # H2
        proto.RunPart(S2, "R0", "train", 0, 1),
        proto.RunPart(S2, "R0", "dev", 2, 3),
    ]
    s3 = [proto.RunPart(S3, "R1", r, i, i + 1) for i, r in enumerate(("train", "val", "h3"))]
    got = {(p.bag, p.role) for p in iter2_roles.fit_parts(v07p, s3)}
    assert ("2026-11-16T02-18-54_car_teleop", "dev") not in got
    assert (S3, "h3") not in got
    assert (S2, "dev") in got and (S2, "train") in got and (S3, "val") in got
    assert iter2_roles.fit_split(S2, "dev") == "val"
    assert iter2_roles.fit_split(S3, "train") == "train"
    with pytest.raises(iter2_roles.RoleRefused):
        iter2_roles.check_fit_segments(["x"], ["h3"])


# ---- rule ------------------------------------------------------------------------------------------

GATE = {"min_windows": 300, "max_p1_ratio": 1.0, "max_y1_ratio": 1.0, "max_solve_ratio": 0.6,
        "sweep_samples": 1000}  # fmt: skip


def _rule(**gate) -> iter2_rule.Rule:
    doc = {"reference": "r", "candidate": {}, "heldout": {}, "gate": {**GATE, **gate}}
    return iter2_rule.parse_rule(yaml.safe_dump(doc).encode())


@pytest.mark.parametrize(
    "gate", [{"max_p1_ratio": 1.01}, {"max_y1_ratio": 1.1}, {"max_solve_ratio": 0.61}]
)
def test_rule_refuses_a_looser_threshold(gate):
    with pytest.raises(iter2_rule.RuleInvalid):
        _rule(**gate)


def test_rule_refuses_a_missing_item():
    doc = {"reference": "r", "candidate": {}, "heldout": {}, "gate": {"max_p1_ratio": 1.0}}
    with pytest.raises(iter2_rule.RuleInvalid):
        iter2_rule.parse_rule(yaml.safe_dump(doc).encode())


REF = {"P1": 0.10, "Y1": 0.05}


def test_decide_pass_at_threshold_and_fail_over():
    r = _rule()
    out, items = iter2_rule.decide(r, 400, REF, {"P1": 0.10, "Y1": 0.05}, 0.6, True, 1000)
    assert out == iter2_rule.PASS and all(i.passed for i in items)
    out, _ = iter2_rule.decide(r, 400, REF, {"P1": 0.1001, "Y1": 0.04}, 0.5, True, 1000)
    assert out == iter2_rule.FAIL
    out, _ = iter2_rule.decide(r, 400, REF, {"P1": 0.09, "Y1": 0.0501}, 0.5, True, 1000)
    assert out == iter2_rule.FAIL
    out, _ = iter2_rule.decide(r, 400, REF, {"P1": 0.09, "Y1": 0.04}, 0.62, True, 1000)
    assert out == iter2_rule.FAIL
    out, _ = iter2_rule.decide(r, 400, REF, {"P1": 0.09, "Y1": 0.04}, 0.5, False, 1000)
    assert out == iter2_rule.FAIL
    out, _ = iter2_rule.decide(r, 299, REF, {"P1": 0.09, "Y1": 0.04}, 0.5, True, 1000)
    assert out == iter2_rule.INSUFFICIENT


def test_select_ships_only_an_eligible_config_by_worst_ratio():
    val = {
        ("a_h8", 0): {"P1": 0.09, "Y1": 0.055},  # worst 1.10
        ("a_h8", 1): {"P1": 0.095, "Y1": 0.051},  # worst 1.02
        ("b_h8", 0): {"P1": 0.099, "Y1": 0.050},  # worst 1.00
        ("b_h8", 1): {"P1": 0.104, "Y1": 0.050},  # worst 1.04
        ("c_h16", 0): {"P1": 0.08, "Y1": 0.04},  # best, not eligible
    }
    ship, frontier, table = iter2_rule.select(val, REF, ("a_h8", "b_h8"))
    assert ship == ("b_h8", 0)
    assert frontier["a_h8"] == ("a_h8", 1)
    assert frontier["c_h16"] == ("c_h16", 0)
    assert table["b_h8"]["mean_worst_ratio"] == pytest.approx(1.02)
    with pytest.raises(ValueError):
        iter2_rule.select(val, REF, ("missing",))


def test_the_committed_rule_files_parse():
    from racer_pnp_dynamics.stages_iter2 import VERSIONS, rule_relative

    for v in VERSIONS.values():
        r = iter2_rule.parse_rule((ROOT / rule_relative(v.model_id)).read_bytes())
        assert r.doc["reference"] == "dyn-v0.7p-2026-11-24"
        assert r.doc["candidate"]["model_id"] == v.model_id
        assert r.doc["candidate"]["configs"] == list(v.configs)
        assert r.doc["candidate"]["shipping_from"] == list(v.allowed_configs)
        assert r.doc["candidate"]["seeds"] == list(v.seeds)
