"""PLAN_PNP2 P6 memory proposals (owner decision 4): the planner seeds samples from the car's own
fastest value lap. The lap node stores each clean lap's commands per station and, with
`memory_proposals` on, publishes those of the fastest value lap as `u_speed_mps` and
`u_steering_rad`.
"""

from __future__ import annotations

import numpy as np
import pytest
from racer_laps.station_set import StationSet, resample_station_commands

L = 5.0


def _lap(s: StationSet, index: int, speed: float, steer: float, with_cmds: bool = True) -> None:
    st = np.linspace(0.0, L, 101)
    v = np.full(st.shape, speed)
    t = np.concatenate([[0.0], np.cumsum(np.diff(st) / v[:-1])])
    cmd_v = np.full(st.shape, speed + 0.05)
    cmd_d = steer * np.sin(2.0 * np.pi * st / L)
    kw = {"cmd_speed_mps": cmd_v, "cmd_steering_rad": cmd_d} if with_cmds else {}
    assert s.add_lap(index, st, t, v, float(t[-1]), L, speed, **kw)


def _set(**kw) -> StationSet:
    s = StationSet(**kw)
    s.set_reference_length(L)
    return s


def test_commands_are_resampled_per_station_and_skip_missing_samples() -> None:
    st = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    cmd_v = np.array([0.5, np.nan, 0.7, 0.8, -0.2])
    cmd_d = np.array([0.1, 0.2, 0.3, 0.4, 0.5])
    us, ud = resample_station_commands(st, 5.0, 5.0, 5, cmd_v, cmd_d)
    assert us == pytest.approx([0.5, 0.6, 0.7, 0.8, 0.0])  # the NaN sample dropped, no reverse
    assert ud == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5])
    assert resample_station_commands(st, 5.0, 5.0, 5, np.full(5, np.nan), cmd_d) is None
    assert resample_station_commands(st, 5.0, 5.0, 5, cmd_v[:3], cmd_d) is None


def test_the_memory_lap_is_the_fastest_value_lap_with_commands() -> None:
    s = _set(value_profile_mode="update", value_laps=3)
    assert s.memory_lap_index == -1 and s.commands_at(1.0)[0].shape == (0,)
    _lap(s, 1, 1.5, 0.2)  # fastest but leaves the window
    _lap(s, 2, 0.8, 0.3)
    _lap(s, 3, 1.0, 0.25)
    _lap(s, 4, 1.2, 0.1, with_cmds=False)  # fastest in the window, but no commands
    assert s.value_lap_indices == [2, 3, 4]
    assert s.memory_lap_index == 3
    stations = np.array([0.0, L / 4.0, L + L / 4.0])
    us, ud = s.commands_at(stations)
    assert us == pytest.approx([1.05, 1.05, 1.05], abs=1e-9)
    assert ud == pytest.approx([0.0, 0.25, 0.25], abs=0.01)  # periodic in the lap


def test_commands_survive_save_load_and_rescale(tmp_path) -> None:
    s = _set(value_profile_mode="update", value_laps=3)
    _lap(s, 1, 1.0, 0.2)
    path = tmp_path / "set.npz"
    s.save(path)
    back = StationSet.load(path)
    assert back.memory_lap_index == 1
    assert back.commands_at(L / 4.0)[1] == pytest.approx(s.commands_at(L / 4.0)[1])
    s.rescale(2.0 * L)
    assert s.commands_at(L / 2.0)[1] == pytest.approx([0.2], abs=0.01)
    s.clear_laps()
    assert s.memory_lap_index == -1


def test_the_engine_publishes_commands_only_when_asked() -> None:
    from external_support import LAP_M, EngineRig

    on = EngineRig(
        mode="v1",
        speed=0.6,
        value_profile_mode="update",
        value_laps=3,
        memory_proposals=True,
    )
    off = EngineRig(mode="v1", speed=0.6, value_profile_mode="update", value_laps=3)
    for rig in (on, off):
        rig.mem.on_drive_raw(0.65, 0.12)
        for i in range(4):
            rig.event(LAP_M / 0.6 * (i + 1), i + 1)
        rig.drive_until(rig.t + 0.5)
    g = on.mem.guidance()
    assert g.s_m.shape[0] >= 2 and g.u_speed_mps.shape == g.s_m.shape
    assert g.u_speed_mps == pytest.approx(np.full(g.s_m.shape, 0.65), abs=1e-6)
    assert g.u_steering_rad == pytest.approx(np.full(g.s_m.shape, 0.12), abs=1e-6)
    st = on.mem.status()
    assert st["memory_proposals"] is True and st["memory_lap"] in st["value_laps_used"]
    g_off = off.mem.guidance()
    assert g_off.s_m.shape[0] >= 2 and g_off.u_speed_mps.shape == (0,)
    assert g_off.u_steering_rad.shape == (0,)
