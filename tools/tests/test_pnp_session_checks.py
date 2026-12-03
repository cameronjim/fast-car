"""tools/pnp_session/session_checks.py (checklist P2 of claude-docs/fix-checklist-2026-11-22.md): the
checks done by hand on car session 1, on small written message lists (L1) and on a cut of the
real 2026-11-22 bag (L4, tools/tests/fixtures/pnp_session_2026_11_22_cut.mcap, made by
pnp_session/cut_session_fixture.py). The synthetic runs are a planner at 50 Hz with the gate
cycle at 50 Hz, wheel odometry, and the lap node and the camera at fixed laps."""

from __future__ import annotations

import io
import json
import math
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

pytest.importorskip("mcap")
pytest.importorskip("mcap_ros2")

from pnp_session import cli, cut_session_fixture
from pnp_session import session_checks as sc

FIX = Path(__file__).parent / "fixtures" / "pnp_session_2026_11_22_cut.mcap"
T0_NS = 1_700_000_000 * 1_000_000_000
DT = 0.02


def _stamp(t: float) -> SimpleNamespace:
    # header stamps are absolute (epoch) seconds; the bag axis starts at T0_NS
    a = T0_NS / 1e9 + t
    return SimpleNamespace(sec=int(a), nanosec=round((a - int(a)) * 1e9))


def ns(t: float) -> int:
    return T0_NS + round(t * 1e9)


class Bag:
    """Messages of one synthetic bag, on the bag axis."""

    def __init__(self) -> None:
        self.msgs: list[tuple[int, str, Any]] = []

    def add(self, t: float, topic: str, msg: Any) -> None:
        self.msgs.append((ns(t), topic, msg))

    def planner(
        self, t: float, state: int = 1, cmd: float = 1.0, est: float = 1.0, reason: int = 0,
        samples: int = 256, solve: float = 0.002, clear: float = 0.3, cap: float = 1.0,
        cycle: int | None = None, age: float = 0.1, conf: float = 1.0,
    ) -> None:  # fmt: skip
        self.add(
            t,
            sc.TOPIC_PLANNER,
            SimpleNamespace(
                header=SimpleNamespace(stamp=_stamp(t)), state=state, cmd_speed_mps=cmd,
                est_speed_mps=est, v_cap_mps=cap, plan_min_clearance_m=clear,
                solve_time_s=solve, samples=samples, block_reason=reason,
                cycle=round(t / DT) + 1 if cycle is None else cycle, track_age_s=age,
                track_confidence=conf,
            ),
        )  # fmt: skip

    def timing(self, t: float, cycle: int, limiter: int) -> None:
        self.add(t, sc.TOPIC_TIMING, SimpleNamespace(cycle=cycle, speed_limiter=limiter))

    def guidance(self, t: float, cap: float) -> None:
        self.add(t, sc.TOPIC_GUIDANCE, SimpleNamespace(v_cap_mps=cap))

    def log(self, t: float, level: int, name: str, msg: str) -> None:
        self.add(t, sc.TOPIC_ROSOUT, SimpleNamespace(level=level, name=name, msg=msg))

    def odom(self, t: float, v: float) -> None:
        self.add(
            t,
            sc.TOPIC_ODOM,
            SimpleNamespace(
                header=SimpleNamespace(stamp=_stamp(t)),
                twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=v))),
            ),
        )

    def raw(self, t: float) -> None:
        self.add(t, sc.TOPIC_DRIVE_RAW, SimpleNamespace(header=SimpleNamespace(stamp=_stamp(t))))

    def cycle(self, t: float, count: int, dt: float = DT, age: float = 0.01) -> None:
        self.add(
            t,
            sc.TOPIC_SAFETY_CYCLE,
            SimpleNamespace(has_command=True, drive_raw_age_s=age, drive_raw_count=count, cycle_dt_s=dt),
        )  # fmt: skip

    def safety(self, t: float, source: str, phase: int = 0, severity: int = 0) -> None:
        self.add(
            t,
            sc.TOPIC_SAFETY_EVENTS,
            SimpleNamespace(severity=severity, phase=phase, source=source, detail="x"),
        )

    def camera(self, t: float, lap: int, peak: float, dist: float) -> None:
        d = {
            "lap": lap, "lap_time_s": dist, "peak_similarity": peak,
            "crossing_time_s": T0_NS / 1e9 + t - 0.2, "distance_m": dist,
        }  # fmt: skip
        self.add(t, sc.TOPIC_CAM_EVENT, SimpleNamespace(data=json.dumps(d)))

    def lap(
        self, t: float, lap: int, length: float, clean: bool = True, brakes: int = 0,
        clear: float = 0.3, cap: float = 1.0,
    ) -> None:  # fmt: skip
        self.add(
            t,
            sc.TOPIC_PNP_EVENT,
            SimpleNamespace(
                lap_index=lap, lap_time_s=length, lap_length_m=length, v_cap_mps=cap,
                safety_brakes=brakes, min_clearance_m=clear, clean=clean,
            ),
        )  # fmt: skip

    def status(self, t: float, **kw: Any) -> None:
        d = {"lap_mode": "observe", "lap_source": "camera", "l_ref_m": 5.5, **kw}
        self.add(t, sc.TOPIC_PNP_STATUS, SimpleNamespace(data=json.dumps(d)))

    def drive(self, t0: float, t1: float, v: float = 1.0, **planner: Any) -> None:
        """Planner, odometry, /drive_raw and gate cycle at 50 Hz over [t0, t1]."""
        n = round((t1 - t0) / DT)
        for k in range(n + 1):
            t = t0 + k * DT
            self.planner(t, est=v, **planner)
            self.odom(t, v)
            self.raw(t)
            self.cycle(t + 0.001, k + 1)

    def data(self) -> sc.SessionData:
        self.msgs.sort(key=lambda m: m[0])
        return sc.data_from_messages("synthetic", T0_NS, self.msgs)


def blocked_run(t_block: float, ticks: int, v: float = 1.0) -> Bag:
    """A run of 20 s at v with BLOCKED (below the speed floor) for `ticks` ticks from t_block."""
    b = Bag()
    b.drive(0.0, 20.0, v)
    # overwrite the planner ticks of the block
    for k, m in enumerate(b.msgs):
        if m[1] == sc.TOPIC_PLANNER:
            t = (m[0] - T0_NS) / 1e9
            if t_block - 1e-6 <= t < t_block + ticks * DT - 1e-6:
                m[2].state = sc.STATE_BLOCKED
                m[2].block_reason = 2
                m[2].cmd_speed_mps = 0.0
                m[2].est_speed_mps = v * 0.5
    return b


# ---- runs -------------------------------------------------------------------------------------------


def test_runs_split_on_a_gap_over_five_seconds() -> None:
    b = Bag()
    b.drive(0.0, 3.0)
    b.drive(8.02, 10.0)  # gap of 5.04 s
    b.drive(14.0, 15.0)  # gap of 4.0 s: the same run
    runs = sc.find_runs(b.data())
    assert len(runs) == 2
    assert runs[0] == pytest.approx((0.0, 3.0))
    assert runs[1] == pytest.approx((8.02, 15.0))


def test_a_bag_with_no_planner_status_has_no_run_and_says_so() -> None:
    d = Bag().data()
    assert sc.find_runs(d) == []
    assert "no run found" in sc.markdown(sc.analyse(d))


# ---- blips ------------------------------------------------------------------------------------------


def test_a_short_blocked_stretch_while_moving_is_a_blip_with_its_speed_lost() -> None:
    d = blocked_run(10.0, ticks=3).data()
    (x,) = sc.blips(d, 0.0, 20.0)
    assert x["kind"] == "blip"
    assert x["reason"] == "below_speed_floor"
    assert x["ticks"] == 3
    assert x["duration_s"] == pytest.approx(0.06, abs=1e-6)
    assert x["cmd_min_mps"] == 0.0
    assert x["speed_before_mps"] == pytest.approx(1.0)
    assert x["speed_lost_mps"] == pytest.approx(0.5)


def test_a_long_blocked_stretch_is_a_block_not_a_blip() -> None:
    d = blocked_run(10.0, ticks=40).data()  # 0.8 s
    (x,) = sc.blips(d, 0.0, 20.0)
    assert x["kind"] == "block"


def test_a_blocked_stretch_with_the_car_standing_is_a_block() -> None:
    d = blocked_run(10.0, ticks=3, v=0.1).data()
    (x,) = sc.blips(d, 0.0, 20.0)
    assert x["kind"] == "block"


def test_a_blocked_stretch_at_the_end_of_the_run_is_a_block() -> None:
    d = blocked_run(19.9, ticks=6).data()
    (x,) = sc.blips(d, 0.0, 20.0)
    assert x["kind"] == "block"


# ---- samples ----------------------------------------------------------------------------------------


def test_samples_histogram_share_at_max_and_late_solves() -> None:
    b = Bag()
    for k in range(100):
        b.planner(k * DT, samples=512 if k < 10 else 256, solve=0.020 if k == 50 else 0.002)
    b.planner(2.1, state=0, samples=999)  # not DRIVING: not in the histogram
    s = sc.samples_block(b.data(), 0.0, 3.0)
    assert s["histogram"] == {256: 90, 512: 10}
    assert s["driving_ticks"] == 100
    assert s["share_at_max"] == pytest.approx(0.10)
    assert s["share_at_full"] == pytest.approx(0.10) and s["median"] == 256.0
    assert s["solve_ms"]["late_over_15ms"] == 1
    assert s["solve_ms"]["max"] == pytest.approx(20.0)
    assert s["solve_ms"]["p50"] == pytest.approx(2.0)


def test_a_status_repeated_for_the_same_cycle_is_not_a_second_solve() -> None:
    # PLAN_PNP2 P2: count solves by planner cycle; and the solves over the 12 ms aim
    b = Bag()
    for k in range(10):
        b.planner(k * DT, cycle=k + 1, solve=0.013 if k == 3 else 0.002)
    b.planner(10 * DT, cycle=10, solve=0.002)  # the cycle-10 status again
    s = sc.samples_block(b.data(), 0.0, 3.0)["solve_ms"]
    assert s["solves"] == 10 and s["repeated_status"] == 1
    assert s["over_12ms"] == 1 and s["late_over_15ms"] == 0


# ---- start ------------------------------------------------------------------------------------------


def test_start_reports_the_wheel_response_and_flags_an_unanswered_car() -> None:
    ok = Bag()
    for k in range(100):
        t = k * DT
        ok.planner(t, cmd=1.0)
        ok.odom(t, 0.0 if t < 0.5 else 0.8)
    s = sc.start_block(ok.data(), 0.0, 2.0)
    assert s["wheel_response_s"] == pytest.approx(0.5, abs=DT)
    assert not s["unanswered"]
    stuck = Bag()
    for k in range(400):
        t = k * DT
        stuck.planner(t, cmd=1.0)
        stuck.odom(t, 0.0 if t < 5.0 else 0.8)
    s = sc.start_block(stuck.data(), 0.0, 8.0)
    assert s["wheel_response_s"] == pytest.approx(5.0, abs=DT)
    assert s["unanswered"]
    never = Bag()
    for k in range(100):
        never.planner(k * DT, cmd=1.0)
        never.odom(k * DT, 0.0)
    assert sc.start_block(never.data(), 0.0, 2.0)["unanswered"]
    idle = Bag()
    idle.planner(0.0, cmd=0.0)
    assert sc.start_block(idle.data(), 0.0, 1.0)["first_command_s"] is None


# ---- engagements and latch --------------------------------------------------------------------------


def _cycles_with(b: Bag, late_at: float | None = None, gap_at: float | None = None) -> None:
    """Planner, odometry and a gate cycle, with one late gate cycle or one missing /drive_raw."""
    count = 0
    for k in range(500):
        t = k * DT
        b.planner(t)
        b.odom(t, 1.0)
        if gap_at is None or not (gap_at <= t < gap_at + 0.06):
            b.raw(t)
            count += 1
        late = late_at is not None and abs(t - late_at) < 1e-9
        b.cycle(t + 0.001, count, dt=0.066 if late else DT)


def test_a_late_gate_cycle_is_the_leg_at_fault() -> None:
    b = Bag()
    _cycles_with(b, late_at=5.0)
    b.safety(5.01, "watchdog")
    (x,) = sc.engagements(b.data(), 0.0, 10.0)
    assert x["leg"] == "safety_cycle_late"
    assert x["cycle_dt_max_s"] == pytest.approx(0.066)


def test_a_drive_raw_publish_gap_is_the_leg_at_fault() -> None:
    b = Bag()
    _cycles_with(b, gap_at=5.0)  # 3 messages missing: a receive gap of 80 ms
    b.safety(5.07, "watchdog")
    (x,) = sc.engagements(b.data(), 0.0, 10.0)
    assert x["leg"] == "command_gap"
    assert x["drive_raw_gap_max_s"] == pytest.approx(0.08, abs=1e-6)


def test_late_cycle_and_gap_together_and_neither() -> None:
    b = Bag()
    _cycles_with(b, late_at=5.0, gap_at=4.96)
    b.safety(5.01, "watchdog")
    b.safety(8.0, "rate_limit")
    first, second = sc.engagements(b.data(), 0.0, 10.0)
    assert first["leg"] == "both"
    assert second["leg"] == "undetermined"


def test_only_engages_of_watchdog_and_rate_limit_inside_the_run_count() -> None:
    b = Bag()
    _cycles_with(b)
    b.safety(5.0, "watchdog", phase=1)  # a release
    b.safety(5.0, "ttc", severity=2)  # another gate
    b.safety(5.0, "rate_limit")
    b.safety(60.0, "watchdog")  # outside
    out = sc.engagements(b.data(), 0.0, 10.0)
    assert [x["source"] for x in out] == ["rate_limit"]


def test_an_engagement_at_the_first_drive_raw_is_marked() -> None:
    b = Bag()
    _cycles_with(b)
    b.safety(0.1, "rate_limit")
    b.safety(5.0, "rate_limit")
    first, later = sc.engagements(b.data(), 0.0, 10.0)
    assert first["at_first_command"] and not later["at_first_command"]


def test_latch_repeats_and_skips() -> None:
    b = Bag()
    counts = [1, 2, 2, 2, 4, 5, 7, 7]
    for k, c in enumerate(counts):
        b.cycle(k * DT, c, dt=DT, age=0.02)
    lt = sc.latch_block(b.data(), 0.0, 1.0)
    assert lt["cycles"] == 8
    assert lt["repeated"] == 3  # 2->2, 2->2, 7->7
    assert lt["skipped"] == 2  # 2->4 and 5->7; 4->5 is a step of one
    assert lt["command_age_ms_p50"] == pytest.approx(20.0)
    assert lt["command_age_ms_p99"] == pytest.approx(20.0)
    assert lt["command_age_ms_max"] == pytest.approx(20.0)
    assert lt["dt_ms"]["over_45ms"] == 0


# ---- lap table --------------------------------------------------------------------------------------


def _laps_bag() -> Bag:
    b = Bag()
    b.drive(0.0, 60.0)
    # lap 1 starts without a reference, laps 2 to 4 are 5.5, 5.6 and 11.0 (a missed crossing)
    for t, lap, peak, dist in ((6.0, 1, 0.91, 5.5), (12.0, 2, 0.86, 5.6), (24.0, 3, 0.83, 11.0)):
        b.camera(t - 0.05, lap, peak, dist)
    b.status(5.0, l_ref_m=0.0)
    b.status(7.0, l_ref_m=5.5)
    b.status(
        30.0,
        l_ref_m=5.5,
        doubtful_laps=[{"lap": 3, "event_lap": 3, "reasons": ["length", "heading"]}],
        missed_gate_laps=[3],
    )
    b.lap(6.0, 1, 5.5)
    b.lap(12.0, 2, 5.6, clean=False, clear=0.05)
    b.lap(24.0, 3, 11.0, clean=False, brakes=1)
    return b


def test_lap_table_rows_ratio_and_why_not_clean() -> None:
    d = _laps_bag().data()
    t = sc.lap_table(d, 0.0, 60.0, [])
    r1, r2, r3 = t["rows"]
    assert r1["peak"] == pytest.approx(0.91) and r1["ref_m"] is None and r1["ratio"] is None
    assert r1["clean"] and r1["why_not_clean"] == []
    assert r2["ratio"] == pytest.approx(5.6 / 5.5)
    assert r2["why_not_clean"] == ["clearance 0.05"]
    assert r3["why_not_clean"] == ["brakes 1", "doubtful length+heading", "gate missed"]
    assert t["camera_events"] == 3 and t["lap_node_events"] == 3
    assert t["mode"] == "observe" and t["source"] == "camera"


def test_peak_table_and_missed_crossings() -> None:
    t = sc.lap_table(_laps_bag().data(), 0.0, 60.0, [])
    p = t["peaks"]
    assert (p["n"], p["min"], p["max"]) == (3, pytest.approx(0.83), pytest.approx(0.91))
    assert p["median"] == pytest.approx(0.86)
    assert p["under_floor"] == [0.83, 0.86]
    (m,) = t["missed_crossings"]
    assert (m["camera_lap"], m["laps_in_it"], m["missed"]) == (3, 2, 1)
    assert t["reference_m"] == pytest.approx(5.5)
    assert t["wheel_distance_m"] == pytest.approx(60.0, rel=1e-3)
    assert t["laps_driven"] == pytest.approx(60.0 / 5.5, rel=1e-3)


def test_a_blip_and_a_non_driving_tick_inside_a_lap_are_named() -> None:
    b = _laps_bag()
    for m in b.msgs:
        if m[1] == sc.TOPIC_PLANNER and abs((m[0] - T0_NS) / 1e9 - 8.0) < 1e-6:
            m[2].state = sc.STATE_BLOCKED
    d = b.data()
    t = sc.lap_table(d, 0.0, 60.0, sc.blips(d, 0.0, 60.0))
    assert t["rows"][1]["blips"] == 1
    assert "blip x1" in t["rows"][1]["why_not_clean"]
    assert "not DRIVING x1" in t["rows"][1]["why_not_clean"]


def test_a_clean_lap_with_a_brake_keeps_it_as_a_flag_not_a_reason() -> None:
    b = Bag()
    b.drive(0.0, 10.0)
    b.status(1.0)
    b.lap(5.0, 1, 5.5, clean=True, brakes=1)
    (row,) = sc.lap_table(b.data(), 0.0, 10.0, [])["rows"]
    assert row["clean"] and row["why_not_clean"] == [] and row["other_flags"] == ["brakes 1"]


def test_the_report_text_and_json_of_a_synthetic_bag() -> None:
    b = _laps_bag()
    b.safety(5.0, "watchdog")
    doc = sc.analyse(b.data())
    text = sc.markdown(doc)
    assert "## Run 1" in text and "Missed crossings: camera lap 3" in text
    assert f"log time {T0_NS / 1e9:.3f} to {T0_NS / 1e9 + 60.0:.3f}" in text
    assert "Watchdog and rate_limit engagements:" in text
    assert "Blips: none." in text
    json.dumps(doc)  # serialisable as it is


# ---- L4: a cut of the real bag ----------------------------------------------------------------------


@pytest.fixture(scope="module")
def real() -> dict[str, Any]:
    d = sc.read_bag(FIX)
    assert all(rep.complete for rep in d.reports)
    return sc.analyse(d)


def test_real_cut_has_the_four_windows_as_runs(real: dict[str, Any]) -> None:
    starts = [r["start_s"] for r in real["runs"]]
    assert starts == pytest.approx([428.5, 1204.5, 1256.0, 1265.5], abs=0.05)


def test_real_cut_the_double_lap_and_the_blip_of_run_one_of_the_session(
    real: dict[str, Any],
) -> None:
    run = real["runs"][0]
    (row,) = run["laps"]["rows"]
    assert row["peak"] == pytest.approx(0.849, abs=0.001)
    assert row["length_m"] == pytest.approx(11.16, abs=0.01)
    assert row["ratio"] == pytest.approx(2.03, abs=0.01)
    assert not row["clean"]
    assert {"doubtful length+heading", "gate missed", "blip x1"} <= set(row["why_not_clean"])
    (m,) = run["laps"]["missed_crossings"]
    assert m["missed"] == 1
    (blip,) = run["blips"]
    assert blip["t_s"] == pytest.approx(430.35, abs=0.02)
    assert blip["reason"] == "below_speed_floor"
    assert blip["duration_s"] == pytest.approx(0.037, abs=0.01)
    assert blip["speed_lost_mps"] == pytest.approx(0.45, abs=0.05)


def test_real_cut_the_three_watchdog_engagements_with_their_legs(real: dict[str, Any]) -> None:
    late = real["runs"][1]["engagements"]
    assert [x["source"] for x in late] == ["watchdog", "rate_limit"]
    assert {x["leg"] for x in late} == {"safety_cycle_late"}
    assert late[0]["cycle_dt_max_s"] == pytest.approx(0.066, abs=0.002)
    (gap1,) = real["runs"][2]["engagements"]
    (gap2,) = real["runs"][3]["engagements"]
    assert (gap1["leg"], gap2["leg"]) == ("command_gap", "command_gap")
    assert gap1["drive_raw_gap_max_s"] == pytest.approx(0.074, abs=0.002)
    assert gap2["drive_raw_gap_max_s"] == pytest.approx(0.075, abs=0.002)


def test_real_cut_lap_five_and_six_of_the_d_run(real: dict[str, Any]) -> None:
    (five,) = real["runs"][2]["laps"]["rows"]
    (six,) = real["runs"][3]["laps"]["rows"]
    assert five["peak"] == pytest.approx(0.901, abs=0.001) and five["clean"]
    assert five["ratio"] == pytest.approx(0.98, abs=0.01)
    assert six["peak"] == pytest.approx(0.873, abs=0.001) and not six["clean"]
    assert six["ratio"] == pytest.approx(0.87, abs=0.01)
    assert "doubtful length" in six["why_not_clean"]
    assert real["runs"][3]["laps"]["peaks"]["under_floor"] == [0.873]


def test_real_cut_samples_are_far_below_the_most_seen(real: dict[str, Any]) -> None:
    pl = real["runs"][2]["planner"]
    assert pl["max_samples"] == 160 and pl["median"] == 128.0
    assert pl["share_at_full"] == 0.0
    assert pl["solve_ms"]["p50"] == pytest.approx(1.5, abs=0.3)


# ---- the command line and the cutting tool ----------------------------------------------------------


def test_cli_session_prints_and_writes_json(tmp_path: Path) -> None:
    out = tmp_path / "s.json"
    buf = io.StringIO()
    with redirect_stdout(buf):
        code = cli.main(["session", "--bag", str(FIX), "--out", str(out)])
    assert code == 0
    assert "# Session report: pnp_session_2026_11_22_cut.mcap" in buf.getvalue()
    doc = json.loads(out.read_text())
    assert doc["schema"] == sc.SCHEMA and len(doc["bags"][0]["runs"]) == 4


def test_cut_session_fixture_keeps_the_axis_and_the_window(tmp_path: Path) -> None:
    out = tmp_path / "cut.mcap"
    n = cut_session_fixture.cut(FIX, [(1256.0, 1257.5)], out)
    assert 0 < n < 2315
    d = sc.read_bag(out)
    (run,) = sc.find_runs(d)
    assert run[0] == pytest.approx(1256.0, abs=0.05) and run[1] <= 1257.5
    assert d.t0_log_s == pytest.approx(sc.read_bag(FIX).t0_log_s)
    assert math.isfinite(run[1])


# ---- P1 of docs/research/PLAN_PNP.md ----------------------------------------------------------------


def _set_planner(b: Bag, t_from: float, t_to: float, **fields: Any) -> None:
    """Overwrite fields of the planner ticks in [t_from, t_to)."""
    for m in b.msgs:
        if m[1] == sc.TOPIC_PLANNER and t_from - 1e-6 <= (m[0] - T0_NS) / 1e9 < t_to - 1e-6:
            for k, v in fields.items():
                setattr(m[2], k, v)


def _set_odom(b: Bag, t_from: float, t_to: float, v: float) -> None:
    for m in b.msgs:
        if m[1] == sc.TOPIC_ODOM and t_from - 1e-6 <= (m[0] - T0_NS) / 1e9 < t_to - 1e-6:
            m[2].twist.twist.linear.x = v


def test_a_cycle_restart_with_no_gap_starts_a_run_and_the_boundary_says_why() -> None:
    b = Bag()
    b.drive(0.0, 2.0)
    for k in range(50):  # a new planner process 0.1 s later: cycle counts from 1 again
        b.planner(2.1 + k * DT, cycle=k + 1)
    b.drive(10.0, 11.0)  # a gap of 5.92 s, the cycle counter going on
    d = b.data()
    sl = sc.run_slices(d)
    assert [why for _, _, why in sl] == ["first", "cycle_restart", "gap"]
    doc = sc.analyse(d)
    bd = [r["boundary"] for r in doc["runs"]]
    assert [x["ticks"] for x in bd] == [101, 50, 51]
    assert bd[1]["first_cycle"] == 1 and bd[1]["last_cycle"] == 50
    assert bd[1]["start_status_s"] == pytest.approx(2.1)
    assert doc["status_t0_s"] == 0.0
    text = sc.markdown(doc)
    assert "| 2 | 50 | 1 to 50 | 2.10 |" in text and "cycle_restart" in text


def test_blocked_episodes_split_by_reason_with_the_state_at_entry() -> None:
    b = Bag()
    b.drive(0.0, 10.0, cap=1.2, clear=0.25)
    _set_planner(b, 5.0, 5.1, state=sc.STATE_BLOCKED, block_reason=2, est_speed_mps=0.9)
    _set_planner(b, 5.1, 5.2, state=sc.STATE_BLOCKED, block_reason=5)  # same stretch, new reason
    _set_planner(b, 8.0, 8.04, state=sc.STATE_BLOCKED, block_reason=2)
    _set_planner(b, 4.98, 5.0, cmd_speed_mps=0.7)
    b.timing(4.981, round(4.98 / DT) + 1, 5)  # the tick before the first block: lap bound
    b.timing(5.001, round(5.0 / DT) + 1, 0)
    be = sc.blocked_episodes(b.data(), 0.0, 10.0)
    assert be["count"] == 3
    assert be["by_reason"] == {
        "below_speed_floor": {"episodes": 2, "ticks": 7},
        "recovery_exhausted": {"episodes": 1, "ticks": 5},
    }
    first = be["episodes"][0]
    assert first["t_status_s"] == pytest.approx(5.0)
    assert first["speed_mps"] == pytest.approx(0.9)
    assert first["cmd_before_mps"] == pytest.approx(0.7)
    assert first["cap_mps"] == pytest.approx(1.2) and first["clearance_m"] == pytest.approx(0.25)
    assert first["limiter"] == "none" and first["limiter_before"] == "lap_bound"
    assert be["episodes"][2]["limiter"] is None  # no timing message for that cycle


def test_command_drops_name_every_cause() -> None:
    b = Bag()
    b.drive(0.0, 10.0)
    _set_planner(b, 2.0, 2.1, state=sc.STATE_BLOCKED, block_reason=2, cmd_speed_mps=0.0)
    _set_planner(b, 4.0, 4.02, state=0, cmd_speed_mps=0.0)  # STARTING
    _set_planner(b, 6.0, 6.02, cmd_speed_mps=0.1, v_cap_mps=0.5)
    _set_planner(b, 8.0, 8.02, cmd_speed_mps=0.3)
    _set_planner(b, 9.0, 9.02, cmd_speed_mps=0.65)  # 65 percent: not a drop
    # a late tick at 7.0: its stamp 80 ms after the one before
    for m in b.msgs:
        if m[1] == sc.TOPIC_PLANNER and abs((m[0] - T0_NS) / 1e9 - 7.0) < 1e-6:
            m[2].header.stamp = _stamp(7.06)
            m[2].cmd_speed_mps = 0.2
    b.safety(8.0, "ttc", severity=2)
    drops = sc.command_drops(b.data(), 0.0, 10.0)
    by_t = {round(x["t_status_s"], 2): x for x in drops}
    assert sorted(by_t) == [2.0, 4.0, 6.0, 7.0, 8.0]
    assert by_t[2.0]["causes"] == ["block below_speed_floor"]
    assert by_t[4.0]["causes"] == ["state STARTING"] and by_t[4.0]["state"] == "STARTING"
    assert by_t[6.0]["causes"] == ["cap 1.00 to 0.50"]
    assert by_t[7.0]["causes"] == ["tick gap 80 ms"]
    assert by_t[8.0]["causes"] == ["safety ttc"]
    assert by_t[2.0]["from_mps"] == pytest.approx(1.0) and by_t[2.0]["to_mps"] == 0.0


def test_a_drop_with_no_cause_found_says_so_and_a_slow_command_is_not_a_drop() -> None:
    b = Bag()
    b.drive(0.0, 4.0, cmd=0.15)
    _set_planner(b, 1.0, 1.02, cmd_speed_mps=0.0)  # from 0.15: under DROP_FROM_MPS
    _set_planner(b, 2.0, 3.0, cmd_speed_mps=0.8)
    _set_planner(b, 3.0, 3.02, cmd_speed_mps=0.1)
    (x,) = sc.command_drops(b.data(), 0.0, 4.0)
    assert x["t_status_s"] == pytest.approx(3.0) and x["causes"] == ["unexplained"]


def test_wheel_locks_are_found_merged_and_kept_inside_the_run() -> None:
    b = Bag()
    b.drive(0.0, 10.0, v=0.6)
    _set_odom(b, 3.0, 3.5, 0.02)  # 0.6 to 0.02 in one sample: a lock, 25 samples, one event
    _set_planner(b, 2.8, 3.0, cmd_speed_mps=0.0, state=sc.STATE_BLOCKED)
    b.safety(2.7, "ttc", severity=2)
    _set_odom(b, 6.0, 6.2, 0.35)  # a slow fall: 0.6 to 0.35 to 0.05 over 0.2 + 0.2 s ...
    _set_odom(b, 6.2, 6.5, 0.05)  # ... the last 0.4 m/s sample is 0.22 s before: a lock too
    _set_odom(b, 8.0, 8.3, 0.3)  # under 0.4 first for 0.3 s, then 0.05: no lock
    _set_odom(b, 8.3, 8.6, 0.05)
    for k in range(10):  # after the run: not counted
        b.odom(12.0 + k * DT, 0.6 if k < 5 else 0.0)
    locks = sc.wheel_locks(b.data(), 0.0, 10.0)
    assert [round(x["t_status_s"], 2) for x in locks] == [3.0, 6.2]
    first = locks[0]
    assert first["speed_before_mps"] == pytest.approx(0.6)
    assert first["speed_mps"] == pytest.approx(0.02)
    assert first["cmd_min_mps"] == 0.0 and first["planner_states"] == ["BLOCKED", "DRIVING"]
    assert first["safety"] == ["ttc"]
    assert locks[1]["safety"] == []


def test_a_fall_slower_than_the_lock_window_is_not_a_lock() -> None:
    b = Bag()
    b.drive(0.0, 10.0, v=0.6)
    _set_odom(b, 6.0, 6.24, 0.35)  # the last sample over 0.4 is at 5.98, 0.26 s before 6.24
    _set_odom(b, 6.24, 6.5, 0.05)
    assert sc.wheel_locks(b.data(), 0.0, 10.0) == []


def _cap_bag() -> Bag:
    """Laps of 5 s at a logged cap of 1.3; lap 3 with the guidance at 0.5 for 2 s mid lap, lap 4
    with the planner scaling the cap down for 0.5 s, and a 0.1 s dip after the lap 1 event."""
    b = Bag()
    b.drive(0.0, 20.0, cap=1.3)
    for k in range(int(20 / 0.1)):
        t = k * 0.1
        b.guidance(t, 0.5 if 11.5 <= t < 13.5 else 1.3)
    _set_planner(b, 11.52, 13.52, v_cap_mps=0.5)
    _set_planner(b, 16.0, 16.5, v_cap_mps=0.7)
    _set_planner(b, 5.0, 5.1, v_cap_mps=0.6)
    for lap, t in ((1, 5.0), (2, 10.0), (3, 15.0), (4, 19.9)):
        b.lap(t, lap, 5.5, cap=1.3)
    return b


def test_the_planner_cap_against_the_lap_cap_shows_a_mid_lap_drop() -> None:
    cap = sc.cap_check(_cap_bag().data(), 0.0, 20.0)
    assert [x["lap"] for x in cap["laps"]] == [1, 2, 3, 4]
    assert cap["laps"][2]["planner_cap_min_mps"] == pytest.approx(0.5)
    assert cap["laps"][2]["ticks_low"] == 100
    guid, scaling = cap["drops"]  # the 0.1 s dip after lap 1 is too short to count
    assert guid["lap"] == 3 and guid["t_status_s"] == pytest.approx(11.52)
    assert guid["duration_s"] == pytest.approx(1.98) and guid["from"] == "lap_guidance"
    assert guid["planner_cap_mps"] == pytest.approx(0.5)
    assert guid["lap_cap_mps"] == pytest.approx(1.3)
    assert scaling["lap"] == 4 and scaling["from"] == "planner_scaling"
    assert scaling["guidance_cap_mps"] == pytest.approx(1.3)
    (fall,) = cap["guidance_falls"]
    assert fall["t_status_s"] == pytest.approx(11.5) and fall["mid_lap"]
    assert (fall["from_mps"], fall["to_mps"]) == (pytest.approx(1.3), pytest.approx(0.5))


def test_a_guidance_fall_at_a_lap_event_is_not_mid_lap() -> None:
    b = Bag()
    b.drive(0.0, 10.0)
    b.guidance(4.0, 1.3)
    b.guidance(5.2, 1.2)
    b.lap(5.0, 1, 5.5, cap=1.3)
    (fall,) = sc.cap_check(b.data(), 0.0, 10.0)["guidance_falls"]
    assert not fall["mid_lap"]


def test_sample_count_changes_are_counted_from_the_status_messages() -> None:
    b = Bag()
    for k, n in enumerate([512, 256, 320, 400, 200, 250, 250, 128]):
        b.planner(k * DT, samples=n)
    s = sc.sample_changes(b.data(), 0.0, 1.0)
    assert (s["decreases"], s["increases"], s["min"]) == (3, 3, 128)
    assert s["first_decreases_status_s"] == [0.02, 0.08, 0.14]


def test_track_age_confidence_and_the_deepest_dips() -> None:
    b = Bag()
    b.drive(0.0, 10.0)
    _set_planner(b, 2.0, 2.2, track_confidence=0.6, track_age_s=0.3)
    _set_planner(b, 2.1, 2.12, track_confidence=0.4)
    _set_planner(b, 5.0, 5.04, track_confidence=0.0)
    _set_planner(b, 7.0, 7.1, track_confidence=0.9, state=sc.STATE_BLOCKED)  # not DRIVING
    tq = sc.track_quality(b.data(), 0.0, 10.0)
    assert tq["driving_ticks"] == 501 - 5
    assert tq["age_over_full_ticks"] == 10
    assert tq["conf_under_1_ticks"] == 12 and tq["conf_zero_ticks"] == 2
    assert tq["dips"] == 2
    first, second = tq["deepest_dips"]
    assert first["conf_min"] == 0.0 and first["t_status_s"] == pytest.approx(5.0)
    assert second["conf_min"] == pytest.approx(0.4) and second["ticks"] == 10
    assert second["track_age_at_min_s"] == pytest.approx(0.3)
    assert tq["age_s"]["max"] == pytest.approx(0.3)


def test_lap_resets_from_the_status_list_and_a_new_lap_node() -> None:
    b = Bag()
    b.drive(0.0, 30.0)
    b.status(1.0, resets=[])
    b.status(5.0, resets=[{"lap": 11, "reason": "brake_where_bound_above_lap1_cap"}])
    b.status(6.0, resets=[{"lap": 11, "reason": "brake_where_bound_above_lap1_cap"}])
    b.status(10.0)  # no key: nothing
    b.status(20.0, resets=[{"lap": 2, "reason": "length"}, {"lap": 4, "reason": "length"}])
    b.status(21.0, resets=[{"lap": 6, "reason": "closure"}])  # shorter: a new lap node
    b.status(22.0, resets="bad")
    out = sc.lap_resets(b.data(), 0.0, 30.0)
    assert [(x["lap"], x["reason"]) for x in out] == [
        (11, "brake_where_bound_above_lap1_cap"),
        (2, "length"),
        (4, "length"),
        (6, "closure"),
    ]
    assert out[0]["t_status_s"] == pytest.approx(5.0)
    assert sc.lap_resets(b.data(), 0.0, 3.0) == []


def test_warnings_grouped_by_node_and_text_without_numbers() -> None:
    b = Bag()
    b.planner(0.0)
    b.log(1.0, 30, "mppi_planner_node", "sample count 512 -> 256 (last solve 40.9 ms)")
    b.log(2.0, 30, "mppi_planner_node", "sample count 256 -> 128 (last solve 17.4 ms)")
    b.log(3.0, 20, "mppi_planner_node", "sample count 128 -> 160 (last solve 2.0 ms)")  # INFO
    b.log(
        4.0,
        30,
        "lap_memory_node",
        "lap memory reset after lap 11: brake_where_bound_above_lap1_cap",
    )
    b.log(
        5.0,
        40,
        "mppi_planner_node",
        "plan stale: the newest plan is 0.121 s old, publishing speed 0",
    )
    w = sc.warnings(b.data())
    assert [(g["node"], g["level"], g["count"]) for g in w] == [
        ("mppi_planner_node", "WARN", 2),
        ("lap_memory_node", "WARN", 1),
        ("mppi_planner_node", "ERROR", 1),
    ]
    assert w[0]["pattern"] == "sample count # -> # (last solve # ms)"
    assert (w[0]["first_status_s"], w[0]["last_status_s"]) == (1.0, 2.0)
    assert w[1]["pattern"] == "lap memory reset after lap #: brake_where_bound_above_lap1_cap"
    assert w[2]["pattern"] == "plan stale: the newest plan is # s old, publishing speed #"


def test_the_p1_tables_in_the_report_text() -> None:
    b = _cap_bag()
    _set_planner(b, 8.0, 8.06, state=sc.STATE_BLOCKED, block_reason=2, cmd_speed_mps=0.0)
    _set_odom(b, 8.1, 8.3, 0.0)
    b.status(9.0, resets=[{"lap": 1, "reason": "brake_where_bound_above_lap1_cap"}])
    b.log(9.5, 30, "lap_memory_node", "lap memory reset after lap 1: x")
    text = sc.markdown(sc.analyse(b.data()))
    assert "BLOCKED episodes: 1 (below_speed_floor 1 (3 ticks))." in text
    assert "- t=8.00: below_speed_floor, 3 ticks" in text
    assert "cause block below_speed_floor" in text
    assert "Wheel locks: 1" in text and "- t=8.10: wheel 1.00 to 0.00 m/s" in text
    assert "lap 3 logged 1.30, planner 0.50 for 1.98 s" in text
    assert "Guidance cap falls: t=11.50 1.30 to 0.50 (mid lap)." in text
    assert "Sample count (status messages): 0 decreases" in text
    assert "Lap memory resets: t=9.00 after lap 1: brake_where_bound_above_lap1_cap." in text
    assert "1 x lap_memory_node WARN: lap memory reset after lap #: x" in text
    quiet = Bag()
    quiet.drive(0.0, 2.0)
    qt = sc.markdown(sc.analyse(quiet.data()))
    assert "BLOCKED episodes: 0." in qt and "Wheel locks: 0." in qt
    assert "Guidance cap falls: none." in qt and "Lap memory resets: none." in qt
    assert "/rosout WARN and higher, grouped: 0 groups." in qt


# ---- L4: a cut of the 2026-11-30 bag (docs/research/VERIFY_PNP.md) ------------------------------------

FIX_1130 = Path(__file__).parent / "fixtures" / "pnp_session_2026_11_30_cut.mcap"


@pytest.fixture(scope="module")
def real1130() -> dict[str, Any]:
    d = sc.read_bag(FIX_1130)
    assert all(rep.complete for rep in d.reports)
    return sc.analyse(d)


def _bag_s(doc: dict[str, Any], t_status_s: float) -> float:
    """The 2026-11-30 status axis (VERIFY_PNP) on the bag axis: the first status was at 239.723."""
    return t_status_s + 239.723


def test_1130_cut_runs_split_on_the_planner_restart(real1130: dict[str, Any]) -> None:
    splits = [r["boundary"]["split"] for r in real1130["runs"]]
    assert splits == ["first", "cycle_restart", "gap", "gap"]


def test_1130_cut_the_mid_lap_cap_drop_of_run_three(real1130: dict[str, Any]) -> None:
    run = real1130["runs"][0]
    (drop,) = run["cap"]["drops"]
    assert drop["t_s"] == pytest.approx(_bag_s(real1130, 677.77), abs=0.02)
    assert drop["lap"] == 9 and drop["lap_cap_mps"] == pytest.approx(1.3, abs=0.01)
    assert drop["planner_cap_mps"] == pytest.approx(0.5, abs=0.01)
    assert drop["duration_s"] == pytest.approx(5.6, abs=0.1)
    assert drop["from"] == "lap_guidance"
    (cmd,) = run["command_drops"]
    assert cmd["causes"] == ["cap 1.30 to 0.50"]


def test_1130_cut_the_reset_after_lap_eleven_and_its_block(real1130: dict[str, Any]) -> None:
    run = real1130["runs"][1]
    (reset,) = run["lap_resets"]
    assert reset["lap"] == 11 and reset["reason"] == "brake_where_bound_above_lap1_cap"
    assert reset["t_s"] == pytest.approx(_bag_s(real1130, 899.24), abs=0.05)
    (ep,) = run["blocked_episodes"]["episodes"]
    assert ep["t_s"] == pytest.approx(_bag_s(real1130, 899.28), abs=0.02)
    assert ep["ticks"] == 14 and ep["cap_mps"] == pytest.approx(0.5, abs=0.01)
    assert ep["speed_mps"] == pytest.approx(1.14, abs=0.01)
    assert ep["clearance_m"] == pytest.approx(0.189, abs=0.001)
    assert [x["causes"] for x in run["command_drops"]] == [
        ["safety ttc"],
        ["block below_speed_floor", "safety ttc"],
    ]
    (fall,) = run["cap"]["guidance_falls"]
    assert fall["mid_lap"] and fall["to_mps"] == pytest.approx(0.5, abs=0.01)


def test_1130_cut_the_two_wheel_locks_at_the_lap_bound(real1130: dict[str, Any]) -> None:
    for run, t_lock, t_block in (
        (real1130["runs"][2], 931.8, 931.66),
        (real1130["runs"][3], 950.6, 950.50),
    ):
        (lock,) = run["wheel_locks"]
        assert lock["t_s"] == pytest.approx(_bag_s(real1130, t_lock), abs=0.05)
        assert lock["speed_mps"] < 0.1 and lock["speed_before_mps"] > 0.6
        assert lock["cmd_min_mps"] == 0.0
        first = run["blocked_episodes"]["episodes"][0]
        assert first["t_s"] == pytest.approx(_bag_s(real1130, t_block), abs=0.02)
        assert first["limiter_before"] == "lap_bound"


# ---- P3 of docs/research/PLAN_PNP.md ----------------------------------------------------------------


def _p3_timing(b: Bag, t0: float, t1: float, slowing: set[int], binding: dict[int, int]) -> None:
    """P3 timing messages at 50 Hz over [t0, t1], one per planner cycle."""
    for k in range(round((t1 - t0) / DT) + 1):
        t = t0 + k * DT
        cycle = round(t / DT) + 1
        b.add(
            t + 0.0005,
            sc.TOPIC_TIMING,
            SimpleNamespace(
                cycle=cycle, speed_limiter=1, slowing=cycle in slowing,
                confidence_binding=binding.get(cycle, 0),
            ),
        )  # fmt: skip


def test_stop_check_counts_moving_blocks_reverses_slowing_and_the_binding_ramp() -> None:
    b = Bag()
    b.drive(0.0, 10.0)
    _set_planner(b, 2.0, 2.1, state=sc.STATE_BLOCKED, block_reason=2, est_speed_mps=0.6)
    _set_planner(b, 3.0, 3.1, state=sc.STATE_BLOCKED, block_reason=2, est_speed_mps=0.1)
    _set_planner(b, 4.0, 4.06, state=7, cmd_speed_mps=-0.3)
    _set_planner(b, 6.0, 6.1, track_confidence=0.7)
    c = {round(t / DT) + 1 for t in (6.0, 6.02, 6.04, 6.06, 6.08)}
    binding = {x: 5 for x in c} | {round(6.08 / DT) + 1: 2}
    slow = {round(t / DT) + 1 for t in (8.0, 8.02, 8.04, 9.0)}
    _p3_timing(b, 0.0, 10.0, slow, binding)
    st = sc.stop_check(b.data(), 0.0, 10.0)
    assert st["blocked_moving_ticks"] == 5  # not the 5 at 0.1 m/s
    assert st["reverse_commands"] == 3
    assert st["slowing_ticks"] == 4 and st["slowing_episodes"] == 2
    assert st["confidence_binding"] == {"age": 4, "intrusion": 1}
    text = "\n".join(sc._p1_lines(sc.run_block(b.data(), 1, 0.0, 10.0)))
    assert "Stop check (P3): BLOCKED ticks at speed over 0.3 m/s 5, reverse commands 3;" in text
    assert "slowing 4 ticks in 2 episodes; confidence under 1 held by age 4, intrusion 1." in text


def test_stop_check_on_a_bag_from_before_p3_says_so() -> None:
    b = Bag()
    b.drive(0.0, 2.0)
    b.timing(0.5, round(0.5 / DT) + 1, 1)
    st = sc.stop_check(b.data(), 0.0, 2.0)
    assert st["slowing_ticks"] is None and st["confidence_binding"] is None
    text = "\n".join(sc._p1_lines(sc.run_block(b.data(), 1, 0.0, 2.0)))
    assert "slowing and confidence binding not in this bag (before P3)" in text


# -- PLAN_PNP2 P1: what the lap memory learned, and active braking ---------------------------------


def _learning_data(stored_key: str, stored: int, clean: int) -> sc.SessionData:
    d = sc.SessionData(name="x", t0_log_s=0.0)
    for k in range(clean):
        d.pnp_events.append((10.0 + 5.0 * k, {"lap": k + 1, "clean": True}))
    status = {stored_key: stored, "event_latency_s_max": 1.77}
    if stored_key == "laps_stored":
        status.update({"laps_clean": clean, "not_stored": [{"lap": 4, "reason": "low_coverage"}]})
    d.pnp_status.append((9.0 + 5.0 * clean, status))
    d.mc_t = [float(t) for t in range(100)]
    d.mc_a = [(-5.0 if t % 25 in (3, 4) else 1.0) for t in range(100)]  # four episodes
    return d


def test_learning_block_flags_clean_laps_that_were_not_stored():
    old = sc.learning_block(_learning_data("safe_set_laps", 2, 20), 0.0, 120.0)
    assert old["laps_stored"] == 2 and old["laps_clean"] == 20 and old["fail"]
    assert old["braking_episodes"] == 4 and old["braking_per_lap"] == pytest.approx(0.2)
    new = sc.learning_block(_learning_data("laps_stored", 20, 20), 0.0, 120.0)
    assert not new["fail"] and new["not_stored"] == [{"lap": 4, "reason": "low_coverage"}]
    assert (
        sc.learning_block(sc.SessionData(name="x", t0_log_s=0.0), 0.0, 1.0)["laps_stored"] is None
    )


def test_learning_block_reports_the_k7_margin_bound():
    # PLAN_PNP2 P4: the bound's range and the stations each lap stepped
    d = _learning_data("laps_stored", 5, 5)
    _t, st = d.pnp_status[-1]
    st.update(
        {
            "bound_mode": "margin",
            "margin_bound_min": 0.75,
            "margin_bound_max": 1.1,
            "margin_steps": [
                {"lap": 5, "up": 40, "hold": 3, "down": 11, "caution": 11, "g_max": 1.2}
            ],
        }
    )
    ln = sc.learning_block(d, 0.0, 120.0)
    assert ln["bound_mode"] == "margin" and ln["margin_bound_max"] == 1.1
    assert ln["margin_steps"][0]["down"] == 11
    assert sc.learning_block(_learning_data("laps_stored", 5, 5), 0.0, 120.0)["bound_mode"] is None


def test_learning_block_reports_the_value_laps_and_age():
    # PLAN_PNP2 P6: K8 updates the value every lap, so its age is 1 lap
    d = _learning_data("laps_stored", 5, 5)
    _t, st = d.pnp_status[-1]
    st.update({"value_profile_mode": "update", "value_laps_used": [3, 4, 5], "value_age_laps": 1})
    ln = sc.learning_block(d, 0.0, 120.0)
    assert ln["value_laps_used"] == [3, 4, 5] and ln["value_age_laps"] == 1
    assert ln["value_profile_mode"] == "update"
    assert (
        sc.learning_block(_learning_data("laps_stored", 5, 5), 0.0, 120.0)["value_age_laps"] is None
    )


def test_learning_block_reports_the_memory_sample_share():
    # PLAN_PNP2 P6 memory proposals: the share of solves a memory sample won, solves without
    # memory samples (None) not counted
    d = _learning_data("laps_stored", 5, 5)
    _t, st = d.pnp_status[-1]
    st.update({"memory_proposals": True, "memory_lap": 4})
    d.tm_t = [1.0, 2.0, 3.0, 4.0, 5.0, 200.0]
    d.tm_memory_best = [None, True, False, False, True, True]
    ln = sc.learning_block(d, 0.0, 120.0)
    assert ln["memory_lap"] == 4 and ln["memory_ticks"] == 4
    assert ln["memory_best_share"] == pytest.approx(0.5)
    off = sc.learning_block(_learning_data("laps_stored", 5, 5), 0.0, 120.0)
    assert off["memory_ticks"] == 0 and off["memory_best_share"] is None


def test_operator_marks_are_placed_on_the_bag_time_line(tmp_path):
    # PLAN_PNP2 P1: the app's marks (wall clock) against braking episodes in the bag
    import json

    d = _learning_data("laps_stored", 5, 5)  # braking starts at 3, 28, 53 and 78 s
    d.t0_log_s = 1000.0
    (tmp_path / sc.OPERATOR_MARKS_FILE).write_text(
        json.dumps([{"t_unix_s": 1028.4, "note": "click"}, {"t_unix_s": 1040.0}, {"bad": 1}])
    )
    marks = sc.marks_block(d, sc.read_marks(tmp_path))
    assert [m["t_s"] for m in marks] == pytest.approx([28.4, 40.0])
    assert marks[0]["braking_near_s"] == [-0.4] and marks[0]["note"] == "click"
    assert marks[1]["braking_near_s"] == []
    assert sc.read_marks(tmp_path / "none") == []
