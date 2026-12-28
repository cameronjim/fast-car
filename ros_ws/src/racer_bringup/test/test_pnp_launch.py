"""L1 check of pnp.launch.py (launch-description inspection, no processes started): argument
defaults, exactly the two driver nodes, parameters forwarded, the recorder guard on by default
and off with require_recorder:=false, a bundle refusal before anything starts, shutdown with
either node, and no /drive remap or mention. Also the recorder regex's /pnp/ alternative."""

from __future__ import annotations

import importlib.util
import re
import sys
import types
from pathlib import Path

import pytest

pytest.importorskip("launch_ros")

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import Shutdown
from launch.launch_context import LaunchContext
from launch.utilities import perform_substitutions

_LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), _LAUNCH_DIR / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _module():
    return _load("pnp.launch.py")


def _context(**overrides: str) -> LaunchContext:
    configs = {
        "perception_bundle": "/b/trackperc",
        "dynamics_bundle": "/b/dyn",
        "backend": "net",
        "v_max_mps": "0.5",
        "require_recorder": "true",
        "laser_yaw_from_vehicle_params": "true",
        "lap_memory": "false",
        "v_lap1_mps": "",
        "lap_mode": "v0",
        "lap_source": "start_scan",
        "lap_length_ratio_min": "0.0",
        "lap_length_ratio_max": "0.0",
        "lap_counter": "false",
        "lap_rate_hz": "15.0",
        "require_lap_counter": "false",
        "deskew": "false",
        "shadow_perception_bundle": "",
        "params_file": "",
        # the monitor (PLAN_PNP P1) is off here so the node and action counts below are the
        # driver's; test_monitor_* cover it
        "monitor": "false",
    }
    configs.update(overrides)
    context = LaunchContext()
    context.launch_configurations.update(configs)
    return context


def _node_params(node) -> list:
    return list(node._Node__parameters)


def _perform(value):
    if isinstance(value, (tuple, list)):
        # launch_ros turns a string parameter into a YAML scalar document ("net\n...\n").
        text = perform_substitutions(LaunchContext(), list(value))
        return text.split("\n", 1)[0]
    return value


def _flat_params(node) -> dict:
    merged: dict = {}
    for entry in _node_params(node):
        if isinstance(entry, dict):
            merged.update({_perform(k): _perform(v) for k, v in entry.items()})
    return merged


def _params_file(node) -> str:
    first = _node_params(node)[0]
    return str(first.param_file[0].text)


def test_argument_defaults() -> None:
    declared = {
        e.name: e
        for e in _module().generate_launch_description().entities
        if isinstance(e, DeclareLaunchArgument)
    }
    defaults = {name: "".join(t.text for t in arg.default_value) for name, arg in declared.items()}
    assert defaults == {
        "profile": "none",
        "perception_bundle": "",
        "dynamics_bundle": "",
        "backend": "geometric",
        "v_max_mps": "0.5",
        "require_recorder": "true",
        "laser_yaw_from_vehicle_params": "true",
        "lap_memory": "false",
        "v_lap1_mps": "",
        "v_cap_step_mps": "",
        "reset_on_brake": "false",
        "lap_length_ratio_min": "0.0",
        "lap_length_ratio_max": "0.0",
        "lap_mode": "v0",
        "dv1_variant": "registered",
        "lap_source": "start_scan",
        "lap_shadow": "",
        "lap_counter": "true",
        "lap_rate_hz": "15.0",
        "require_lap_counter": "false",
        "deskew": "false",
        "shadow_perception_bundle": "",
        "rt_sched": "off",
        "terminal_bundle": "",
        "lap_descriptor_bundle": "",
        "dynamics_adaptation": "false",
        "recovery_enabled": "true",
        "stall_fix": "false",
        "dynamics_fast_mlp": "false",
        "dynamics_mlp_float32": "false",
        "learned_confidence": "false",
        "driving_reference": "false",
        "lap_gate_ratio": "0.85",
        "monitor": "true",
        "params_file": "",
        "solve_threads": "1",
    }
    assert declared["profile"].choices == ["none", "prototype", "lean"]
    assert declared["monitor"].choices == ["true", "false"]
    assert declared["rt_sched"].choices == ["off", "on"]
    assert declared["deskew"].choices == ["true", "false"]
    assert declared["dynamics_adaptation"].choices == [
        "off",
        "speed",
        "last_layer",
        "true",
        "false",
    ]
    assert declared["recovery_enabled"].choices == ["true", "false"]
    assert declared["reset_on_brake"].choices == ["true", "false"]
    assert declared["dynamics_fast_mlp"].choices == ["true", "false"]
    assert declared["dynamics_mlp_float32"].choices == ["true", "false"]
    assert declared["backend"].choices == ["net", "geometric"]
    assert declared["lap_mode"].choices == ["v0", "v1", "observe"]
    assert declared["dv1_variant"].choices == [
        "registered",
        "K1",
        "K2",
        "K3",
        "K3s",
        "K4",
        "K5",
        "K6",
        "K7",
        "K8",
        "K8M",
    ]
    assert declared["lap_source"].choices == ["start_scan", "map_pose", "camera", "truth"]


def test_launch_description_builds() -> None:
    assert isinstance(_module().generate_launch_description(), LaunchDescription)


def test_starts_exactly_the_two_driver_nodes(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    from launch_ros.actions import Node

    nodes = [a for a in m._make_actions(_context()) if isinstance(a, Node)]
    assert [(n.node_package, n.node_executable) for n in nodes] == [
        ("racer_track_perception", "track_perception_node"),
        ("racer_planner", "mppi_planner_node"),
    ]


def test_parameters_are_forwarded(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    ctx = _context(v_max_mps="0.4", laser_yaw_from_vehicle_params="false", params_file="/p.yaml")
    perception, planner = (a for a in m._make_actions(ctx) if hasattr(a, "node_package"))
    p, q = _flat_params(perception), _flat_params(planner)
    assert p["backend"] == "net" and p[m.PERCEPTION_BUNDLE_PARAM] == "/b/trackperc"
    assert q[m.DYNAMICS_BUNDLE_PARAM] == "/b/dyn" and float(q["v_max_mps"]) == 0.4
    assert p["laser_yaw_from_vehicle_params"] is False
    assert q["laser_yaw_from_vehicle_params"] is False
    for node in (perception, planner):
        assert _params_file(node) == "/p.yaml"


def test_geometric_backend_needs_no_perception_bundle() -> None:
    m = _module()
    p, q = m.parameters_for("", "/b/dyn", "geometric", 0.5, True)
    assert p["backend"] == "geometric" and m.PERCEPTION_BUNDLE_PARAM not in p
    assert q["v_max_mps"] == 0.5


@pytest.mark.parametrize(
    ("perception", "dynamics", "backend", "match"),
    [
        ("", "/b/dyn", "net", "perception_bundle"),
        ("/b/p", "", "net", "dynamics_bundle"),
        ("", "", "geometric", "dynamics_bundle"),
        ("/b/p", "/b/dyn", "teleport", "backend"),
    ],
)
def test_refuses_to_build_on_a_bad_bundle_or_backend(perception, dynamics, backend, match) -> None:
    with pytest.raises(RuntimeError, match=match):
        _module().parameters_for(perception, dynamics, backend, 0.5, True)


def test_recorder_guard_runs_by_default_and_refuses(monkeypatch) -> None:
    m = _module()
    calls = []
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: calls.append(1) or False)
    with pytest.raises(RuntimeError, match="no rosbag recorder in the graph"):
        m._make_actions(_context())
    assert calls == [1]


def test_recorder_guard_passes_when_a_recorder_is_there(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    assert len(m._make_actions(_context())) == 4


def test_recorder_guard_is_absent_with_require_recorder_false(monkeypatch) -> None:
    m = _module()

    def boom(*a, **k):
        raise AssertionError("recorder checked although require_recorder is false")

    monkeypatch.setattr(m, "recorder_in_graph", boom)
    assert len(m._make_actions(_context(require_recorder="false"))) == 4


def test_bad_boolean_argument_is_refused() -> None:
    with pytest.raises(RuntimeError, match="require_recorder"):
        _module()._make_actions(_context(require_recorder="maybe"))


def test_either_node_exiting_shuts_the_launch_down(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context())
    handlers = [a for a in actions if isinstance(a, RegisterEventHandler)]
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert len(handlers) == 2
    watched = [h.event_handler._OnActionEventBase__action_matcher for h in handlers]
    assert watched == nodes
    for handler in handlers:
        (action,) = handler.event_handler._OnActionEventBase__actions_on_event
        assert isinstance(action, EmitEvent) and isinstance(action.event, Shutdown)


def test_nothing_names_or_remaps_drive(monkeypatch) -> None:
    """Invariant 1: the only command topic is /drive_raw, owned by the planner node."""
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    for node in (a for a in m._make_actions(_context()) if hasattr(a, "node_package")):
        assert node._Node__remappings is None or list(node._Node__remappings) == []
        assert "/drive" not in [str(v) for v in _flat_params(node).values()]
    source = (_LAUNCH_DIR / "pnp.launch.py").read_text()
    assert not re.search(r"""["']/drive["']""", source)


class _FakeNode:
    def __init__(self, names: list[str]) -> None:
        self._names = names

    def get_node_names(self) -> list[str]:
        return self._names

    def destroy_node(self) -> None:
        pass


def _fake_rclpy(names: list[str]) -> types.ModuleType:
    fake = types.ModuleType("rclpy")
    fake.Context = lambda: object()
    fake.init = lambda context=None: None
    fake.shutdown = lambda context=None: None
    fake.create_node = lambda name, context=None: _FakeNode(names)
    return fake


def test_recorder_in_graph_finds_the_real_recorder_node_name(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "rclpy", _fake_rclpy(["a", "rosbag2_recorder"]))
    assert _module().recorder_in_graph(0.2) is True


def test_recorder_in_graph_times_out_without_one(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "rclpy", _fake_rclpy(["a", "safety_node"]))
    assert _module().recorder_in_graph(0.2) is False


@pytest.mark.parametrize(
    "topic", ["/pnp/local_track", "/pnp/planner/status", "/pnp/planner/timing", "/pnp/plan"]
)
def test_recorder_regex_takes_the_pnp_topics(topic) -> None:
    regex = _load("car_teleop.launch.py")._RECORDED_TOPIC_REGEX
    assert re.search(regex, topic), topic


@pytest.mark.parametrize("topic", ["/pnpx", "/pnp", "/xpnp/plan"])
def test_recorder_regex_leaves_out_lookalikes(topic) -> None:
    regex = _load("car_teleop.launch.py")._RECORDED_TOPIC_REGEX
    assert re.search(regex, topic) is None, topic


def _bundle(tmp_path: Path, v_max: float = 0.9) -> str:
    (tmp_path / "manifest.yaml").write_text(
        f"io:\n  validity: {{v_min_mps: 0.0, v_max_mps: {v_max}}}\n"
    )
    return str(tmp_path)


def test_dynamics_adaptation_is_off_by_default_and_adds_nothing(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    for ctx in (_context(), _context(dynamics_adaptation="false")):
        planner = next(
            a for a in m._make_actions(ctx) if getattr(a, "node_package", "") == "racer_planner"
        )
        assert m.ADAPTATION_PARAM not in _flat_params(planner)


def test_dynamics_adaptation_true_switches_the_planner_parameter_on(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(dynamics_adaptation="true"))
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    assert _flat_params(planner)[m.ADAPTATION_PARAM] is True
    perception = next(
        a for a in actions if getattr(a, "node_package", "") == "racer_track_perception"
    )
    assert m.ADAPTATION_PARAM not in _flat_params(perception)


def test_dynamics_adaptation_bad_value_is_refused(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError):
        m._make_actions(_context(dynamics_adaptation="yes"))


def test_dynamics_adaptation_off_mode_adds_nothing_like_false(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    params = []
    for value in ("false", "off", "OFF"):
        planner = next(
            a
            for a in m._make_actions(_context(dynamics_adaptation=value))
            if getattr(a, "node_package", "") == "racer_planner"
        )
        params.append(_flat_params(planner))
        assert m.ADAPTATION_PARAM not in params[-1]
    assert params[0] == params[1] == params[2]  # exactly the parameters of a launch without it


def test_dynamics_adaptation_speed_mode_is_the_old_true(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    got = []
    for value in ("true", "speed"):
        planner = next(
            a
            for a in m._make_actions(_context(dynamics_adaptation=value))
            if getattr(a, "node_package", "") == "racer_planner"
        )
        got.append(_flat_params(planner))
        assert got[-1][m.ADAPTATION_PARAM] is True
    assert got[0] == got[1]


def test_dynamics_adaptation_last_layer_mode_passes_the_mode(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(dynamics_adaptation="last_layer"))
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    assert _flat_params(planner)[m.ADAPTATION_PARAM] == "last_layer"


def test_adaptation_parameters_take_modes_and_the_old_booleans() -> None:
    m = _module()
    assert m.adaptation_parameters(False) == {} == m.adaptation_parameters("off")
    assert m.adaptation_parameters(True) == {"dynamics_adaptation": True}
    assert m.adaptation_parameters("speed") == {"dynamics_adaptation": True}
    assert m.adaptation_parameters(" Last_Layer ") == {"dynamics_adaptation": "last_layer"}
    for bad in ("yes", "", "lastlayer", "1"):
        with pytest.raises(RuntimeError):
            m.adaptation_parameters(bad)


def test_dynamics_fast_mlp_is_off_by_default_and_adds_nothing(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    for ctx in (_context(), _context(dynamics_fast_mlp="false")):
        planner = next(
            a for a in m._make_actions(ctx) if getattr(a, "node_package", "") == "racer_planner"
        )
        assert m.FAST_MLP_PARAM not in _flat_params(planner)


def test_dynamics_fast_mlp_true_switches_the_planner_parameter_on(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(dynamics_fast_mlp="true"))
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    assert _flat_params(planner)[m.FAST_MLP_PARAM] is True
    perception = next(
        a for a in actions if getattr(a, "node_package", "") == "racer_track_perception"
    )
    assert m.FAST_MLP_PARAM not in _flat_params(perception)


def test_dynamics_fast_mlp_bad_value_is_refused(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError):
        m._make_actions(_context(dynamics_fast_mlp="yes"))


def test_learned_confidence_is_off_by_default_and_true_sets_the_planner_parameter(
    monkeypatch,
) -> None:
    # PLAN_PNP2 P8
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)

    def planner_params(ctx):  # type: ignore[no-untyped-def]
        planner = next(
            a for a in m._make_actions(ctx) if getattr(a, "node_package", "") == "racer_planner"
        )
        return _flat_params(planner)

    for ctx in (_context(), _context(learned_confidence="false")):
        assert m.LEARNED_CONFIDENCE_PARAM not in planner_params(ctx)
    assert planner_params(_context(learned_confidence="true"))[m.LEARNED_CONFIDENCE_PARAM] is True
    with pytest.raises(RuntimeError):
        m._make_actions(_context(learned_confidence="yes"))


def test_dynamics_mlp_float32_is_off_by_default_and_adds_nothing(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    for ctx in (_context(), _context(dynamics_mlp_float32="false")):
        planner = next(
            a for a in m._make_actions(ctx) if getattr(a, "node_package", "") == "racer_planner"
        )
        assert m.MLP_FLOAT32_PARAM not in _flat_params(planner)


def test_dynamics_mlp_float32_true_switches_the_planner_parameter_on(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(dynamics_mlp_float32="true"))
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    params = _flat_params(planner)
    assert params[m.MLP_FLOAT32_PARAM] is True
    assert m.FAST_MLP_PARAM not in params  # independent of the fast switch
    perception = next(
        a for a in actions if getattr(a, "node_package", "") == "racer_track_perception"
    )
    assert m.MLP_FLOAT32_PARAM not in _flat_params(perception)


def test_dynamics_mlp_float32_bad_value_is_refused(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError):
        m._make_actions(_context(dynamics_mlp_float32="yes"))


def test_solve_threads_default_adds_nothing_and_a_count_reaches_the_planner(monkeypatch) -> None:
    # PLAN_PNP2 P3: 1 (every profile's default until the stand table) passes nothing
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    for ctx in (_context(), _context(solve_threads="1")):
        planner = next(
            a for a in m._make_actions(ctx) if getattr(a, "node_package", "") == "racer_planner"
        )
        assert m.SOLVE_THREADS_PARAM not in _flat_params(planner)
    actions = m._make_actions(_context(solve_threads="3"))
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    assert _flat_params(planner)[m.SOLVE_THREADS_PARAM] == 3
    for bad in ("0", "7", "two", "1.5", "-1", ""):
        with pytest.raises(RuntimeError):
            m._make_actions(_context(solve_threads=bad))


def test_the_launch_and_the_planner_agree_on_solve_threads() -> None:
    src = (_LAUNCH_DIR.parents[1] / "racer_planner" / "src" / "mppi_planner_node.cpp").read_text()
    assert '"solve_threads", 1, 1, WorkerPool::kMaxThreads' in src
    hpp = (
        _LAUNCH_DIR.parents[1] / "racer_planner" / "include" / "racer_planner" / "worker_pool.hpp"
    ).read_text()
    k_max = int(re.search(r"kMaxThreads = (\d+);", hpp).group(1))
    assert _module().SOLVE_THREADS_MAX <= k_max


def _counter_include_args(m, **kw):
    inc = next(
        (
            a
            for a in m.lap_counter_actions(False, 30.0, **kw)
            if type(a).__name__ == "IncludeLaunchDescription"
        ),
        None,
    )
    if inc is None:
        pytest.skip("racer_perception is not installed here (a colcon workspace has it)")
    return {k: v for k, v in inc.launch_arguments}


def test_driving_reference_passes_nothing_to_the_counter_by_default() -> None:
    m = _module()
    assert _counter_include_args(m) == {"rate_hz": "30.0"}


def test_driving_reference_on_passes_the_switch_and_the_ratio_to_the_counter() -> None:
    m = _module()
    args = _counter_include_args(m, driving_reference=True, lap_gate_ratio=0.8)
    assert args == {
        "rate_hz": "30.0",
        "driving_reference": "true",
        "lap_gate_ratio": "0.8",
        "start_stretch": "true",
    }


def test_lap_descriptor_bundle_is_passed_to_the_counter_only_when_named() -> None:
    # PLAN_PNP2 P10: the learned lap descriptor runs in shadow inside the counter this launch
    # starts; empty passes nothing, so the counter is the registered one.
    m = _module()
    assert "descriptor_bundle" not in _counter_include_args(m, descriptor_bundle="")
    args = _counter_include_args(m, descriptor_bundle="/models/lapdesc-v1")
    assert args == {"rate_hz": "30.0", "descriptor_bundle": "/models/lapdesc-v1"}


def test_lap_descriptor_bundle_launch_arg_defaults_empty() -> None:
    c = _declared_context("none").launch_configurations
    assert c[_module().LAP_DESCRIPTOR_ARG] == ""


def test_driving_reference_launch_args_default_off_and_bad_values_are_refused(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    decl = {
        d.name: d
        for d in m.generate_launch_description().entities
        if type(d).__name__ == "DeclareLaunchArgument"
    }
    assert "".join(s.text for s in decl["driving_reference"].default_value) == "false"
    assert "".join(s.text for s in decl["lap_gate_ratio"].default_value) == "0.85"
    with pytest.raises(RuntimeError):
        m._make_actions(_context(driving_reference="yes"))
    with pytest.raises(RuntimeError):
        m._make_actions(_context(lap_gate_ratio="1.5"))
    m._make_actions(_context(driving_reference="true", lap_gate_ratio="0.8"))


def test_lap_memory_is_off_by_default(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context())
    assert not [a for a in actions if getattr(a, "node_package", "") == "racer_laps"]
    planner = next(a for a in actions if getattr(a, "node_package", "") == "racer_planner")
    assert "use_lap_guidance" not in _flat_params(planner)


def test_lap_memory_adds_the_node_with_the_cap_range_and_the_planner_fallback(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    ctx = _context(
        lap_memory="true",
        dynamics_bundle=_bundle(tmp_path, 0.9),
        v_max_mps="0.8",
        v_lap1_mps="0.4",
        lap_mode="v1",
    )
    actions = m._make_actions(ctx)
    laps = [a for a in actions if getattr(a, "node_package", "") == "racer_laps"]
    assert len(laps) == 1 and laps[0].node_executable == "lap_memory_node"
    p = _flat_params(laps[0])
    assert float(p["v_cap_ceiling_mps"]) == 0.8 and float(p["v_cap_start_mps"]) == 0.4
    assert p["lap_mode"] == "v1" and p["lap_source"] == "start_scan"
    planner = _planner_of(actions)
    q = _flat_params(planner)
    assert q["use_lap_guidance"] is True
    assert float(q["v_max_mps"]) == 0.8
    assert float(q["v_no_guidance_mps"]) == 0.4  # a dead lap node leaves lap 1's cap, not 0.8
    assert len([a for a in actions if isinstance(a, RegisterEventHandler)]) == 3


def test_lap_mode_observe_starts_the_lap_node_and_launches_the_planner_as_without_lap_memory(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    bundle = _bundle(tmp_path, 0.9)
    plain = m._make_actions(_context(v_max_mps="0.7", dynamics_bundle=bundle))
    plain_planner = next(a for a in plain if getattr(a, "node_package", "") == "racer_planner")
    # v_lap1_mps 0.9 is above v_max_mps 0.7: refused with v0/v1, ignored with observe
    ctx = _context(
        lap_memory="true",
        lap_mode="observe",
        dynamics_bundle=bundle,
        v_max_mps="0.7",
        v_lap1_mps="0.9",
    )
    actions = m._make_actions(ctx)
    laps = [a for a in actions if getattr(a, "node_package", "") == "racer_laps"]
    assert len(laps) == 1
    p = _flat_params(laps[0])
    assert p["lap_mode"] == "observe" and p["lap_source"] == "start_scan"
    planner = _planner_of(actions)
    q = _flat_params(planner)
    assert "use_lap_guidance" not in q and "v_no_guidance_mps" not in q
    assert float(q["v_max_mps"]) == 0.7
    # the planner's parameters are exactly those of lap_memory:=false
    assert q == _flat_params(plain_planner)
    logs = [a for a in actions if type(a).__name__ == "LogInfo"]
    assert any("v_lap1_mps is ignored" in "".join(t.text for t in a.msg) for a in logs)


def test_observe_parameters_ignore_v_lap1_and_never_refuse_it(tmp_path) -> None:
    m = _module()
    params = m.lap_memory_parameters(_bundle(tmp_path, 0.9), 0.7, 0.95, "observe", "start_scan")
    assert params["lap_mode"] == "observe"
    assert params["v_cap_ceiling_mps"] == 0.7 and params["v_cap_start_mps"] == 0.7


def test_v_lap1_defaults_to_v_max_so_a_launch_without_lap_memory_is_as_before(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    plain = m._make_actions(_context(v_max_mps="0.7", v_lap1_mps="0.3"))
    planner = next(a for a in plain if getattr(a, "node_package", "") == "racer_planner")
    assert "v_no_guidance_mps" not in _flat_params(planner)  # no lap memory: untouched
    assert float(_flat_params(planner)["v_max_mps"]) == 0.7
    ctx = _context(lap_memory="true", dynamics_bundle=_bundle(tmp_path, 0.9), v_max_mps="0.7")
    actions = m._make_actions(ctx)
    laps = next(a for a in actions if getattr(a, "node_package", "") == "racer_laps")
    assert float(_flat_params(laps)["v_cap_start_mps"]) == 0.7  # empty v_lap1_mps: equal to v_max


def test_lap_memory_ceiling_is_the_lower_of_v_max_and_the_bundle_validity(tmp_path) -> None:
    m = _module()
    params = m.lap_memory_parameters(_bundle(tmp_path, 0.5), 0.8)
    assert params["v_cap_ceiling_mps"] == 0.5 and params["v_cap_start_mps"] == 0.5
    params = m.lap_memory_parameters(_bundle(tmp_path, 1.5), 0.8, 0.3)
    assert params["v_cap_ceiling_mps"] == 0.8 and params["v_cap_start_mps"] == 0.3


@pytest.mark.parametrize(
    ("kwargs", "match"),
    [
        ({"v_lap1_mps": 0.9, "v_max_mps": 0.8}, "v_lap1_mps"),
        ({"lap_mode": "v1", "lap_source": "map_pose"}, "start_scan or camera"),
        ({"lap_mode": "v2"}, "lap_mode"),
        ({"lap_source": "gps"}, "lap_source"),
    ],
)
def test_lap_memory_refusals(tmp_path, kwargs, match) -> None:
    m = _module()
    args = {"v_max_mps": 0.8, "v_lap1_mps": None, "lap_mode": "v0", "lap_source": "start_scan"}
    args.update(kwargs)
    with pytest.raises(RuntimeError, match=match):
        m.lap_memory_parameters(_bundle(tmp_path, 1.5), **args)


def test_the_launch_refuses_v_lap1_above_v_max(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    ctx = _context(
        lap_memory="true", dynamics_bundle=_bundle(tmp_path, 1.5), v_max_mps="0.5", v_lap1_mps="0.6"
    )
    with pytest.raises(RuntimeError, match="v_lap1_mps"):
        m._make_actions(ctx)
    # without lap memory v_lap1_mps is unused and not checked
    assert m._make_actions(_context(v_max_mps="0.5", v_lap1_mps="0.6"))


def test_lap_memory_refuses_a_bundle_without_validity(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    (tmp_path / "manifest.yaml").write_text("io: {}\n")
    with pytest.raises(RuntimeError, match="validity"):
        m._make_actions(_context(lap_memory="true", dynamics_bundle=str(tmp_path)))
    with pytest.raises(RuntimeError, match="validity"):
        m._make_actions(_context(lap_memory="true", dynamics_bundle=str(tmp_path / "none")))


def test_the_planner_declares_the_parameter_the_launch_sets() -> None:
    """The launch hands the planner `v_no_guidance_mps` (the lap-1 cap used when the guidance is
    missing, stale or malformed). The planner must DECLARE it: brief 25 adds it. Until that is on
    main this test is red on purpose: with lap_memory:=true and no fallback, a dead lap node would
    release the ceiling."""
    path = _LAUNCH_DIR.parents[1] / "racer_planner" / "src" / "mppi_planner_node.cpp"
    assert re.search(r"""["']v_no_guidance_mps["']""", path.read_text()), (
        "mppi_planner_node.cpp does not declare v_no_guidance_mps"
    )


# -- the camera lap counter ----------------------------------------------------------------------


def _with_perception_installed(monkeypatch) -> None:
    """The launch includes racer_perception's lap_counter.launch.py from its share directory;
    CI's L3 workspace may not have the package built, so make it findable."""
    from ament_index_python import packages

    monkeypatch.setattr(packages, "get_package_share_directory", lambda name: f"/fake/share/{name}")


def _types():
    from launch.actions import ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction

    return ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction


def _shutdown_handlers(actions) -> list:
    return [
        h
        for h in actions
        if isinstance(h, RegisterEventHandler)
        and any(
            isinstance(x, EmitEvent)
            for x in getattr(h.event_handler, "_OnActionEventBase__actions_on_event", [])
        )
    ]


def test_the_lap_counter_is_started_and_reset_by_default_and_the_driver_is_untouched(
    monkeypatch,
) -> None:
    _with_perception_installed(monkeypatch)
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    execute, include, _log, timer = _types()
    actions = m._make_actions(_context(lap_counter="true"))
    includes = [a for a in actions if isinstance(a, include)]
    assert len(includes) == 1
    source = includes[0]._IncludeLaunchDescription__launch_description_source
    location = "".join(t.text for t in source._LaunchDescriptionSource__location)
    assert location.endswith("launch/lap_counter.launch.py")
    resets = [a for a in actions if type(a) is execute]
    assert len(resets) == 1
    cmd = [str(c[0].text) if isinstance(c, (list, tuple)) else str(c) for c in resets[0].cmd]
    assert cmd[0] == "timeout" and cmd[2:6] == ["ros2", "service", "call", "/lap_counter/reset"]
    assert "std_srvs/srv/Trigger" in cmd
    assert not [a for a in actions if isinstance(a, timer)]
    # the driving nodes are exactly as before, and only they shut the launch down
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert [n.node_package for n in nodes] == ["racer_track_perception", "racer_planner"]
    assert len(_shutdown_handlers(actions)) == 2


def test_the_lap_rate_is_forwarded_to_the_counter_this_launch_starts(monkeypatch) -> None:
    _with_perception_installed(monkeypatch)
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    _execute, include, _log, _timer = _types()
    for given, expected in (("15.0", "15.0"), ("30", "30.0")):
        actions = m._make_actions(_context(lap_counter="true", lap_rate_hz=given))
        (inc,) = [a for a in actions if isinstance(a, include)]
        args = {
            "".join(getattr(t, "text", str(t)) for t in k): "".join(
                getattr(t, "text", str(t)) for t in v
            )
            for k, v in inc.launch_arguments
        }
        assert args == {"rate_hz": expected}


def test_a_non_finite_lap_rate_is_refused(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError, match="lap_rate_hz"):
        m._make_actions(_context(lap_counter="true", lap_rate_hz="nan"))


def test_a_clean_lap_counter_exit_is_info_not_error(monkeypatch) -> None:
    _with_perception_installed(monkeypatch)
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    _execute, _include, log, _timer = _types()
    actions = m._make_actions(_context(lap_counter="true"))
    handlers = [
        h
        for h in actions
        if isinstance(h, RegisterEventHandler)
        and getattr(h.event_handler, "_OnActionEventBase__action_matcher", None) is None
    ]
    on_exit = handlers[0].event_handler._OnActionEventBase__on_event
    event = types.SimpleNamespace(process_name="lap_counter_node-3", returncode=0)
    out = on_exit(event, LaunchContext())
    assert len(out) == 1 and isinstance(out[0], log)
    text = "".join(getattr(t, "text", str(t)) for t in out[0].msg)
    assert "ERROR" not in text and "cleanly" in text
    assert not any(isinstance(x, EmitEvent) for x in out)


def test_a_lap_counter_already_in_the_graph_is_not_started_again_but_is_reset(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    execute, include, _log, _timer = _types()
    actions = m._make_actions(_context(lap_counter="true"))
    assert not [a for a in actions if isinstance(a, include)]
    assert len([a for a in actions if type(a) is execute]) == 1


def test_lap_counter_false_starts_and_resets_nothing(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)

    def boom(*a, **k):
        raise AssertionError("the graph was probed for a counter although lap_counter is false")

    monkeypatch.setattr(m, "lap_counter_in_graph", boom)
    execute, include, _log, _timer = _types()
    actions = m._make_actions(_context(lap_counter="false"))
    assert not [a for a in actions if isinstance(a, include) or type(a) is execute]


def test_a_missing_racer_perception_is_one_logged_error_and_the_driver_keeps_running(
    monkeypatch,
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    from ament_index_python import packages

    def missing(name):
        raise packages.PackageNotFoundError(name)

    monkeypatch.setattr(packages, "get_package_share_directory", missing)
    _execute, include, log, _timer = _types()
    actions = m._make_actions(_context(lap_counter="true"))
    assert not [a for a in actions if isinstance(a, include)]
    assert len([a for a in actions if isinstance(a, log)]) == 1
    assert len([a for a in actions if hasattr(a, "node_package")]) == 2
    assert len(_shutdown_handlers(actions)) == 2


def test_the_counter_exiting_with_code_3_logs_the_opencv_error_and_does_not_shut_down(
    monkeypatch,
) -> None:
    _with_perception_installed(monkeypatch)
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    _execute, _include, log, _timer = _types()
    actions = m._make_actions(_context(lap_counter="true"))
    handlers = [
        h
        for h in actions
        if isinstance(h, RegisterEventHandler)
        and getattr(h.event_handler, "_OnActionEventBase__action_matcher", None) is None
    ]
    assert len(handlers) == 1
    on_exit = handlers[0].event_handler._OnActionEventBase__on_event
    assert callable(on_exit)
    event = types.SimpleNamespace(process_name="lap_counter_node-3", returncode=3)
    out = on_exit(event, LaunchContext())
    assert len(out) == 1 and isinstance(out[0], log)
    assert not any(isinstance(x, EmitEvent) for x in out)
    text = "".join(getattr(t, "text", str(t)) for t in out[0].msg)
    assert "OpenCV" in text and "keeps running" in text
    other = types.SimpleNamespace(process_name="mppi_planner_node-2", returncode=1)
    assert on_exit(other, LaunchContext()) == []


def test_require_lap_counter_with_the_counter_off_refuses_when_none_is_in_the_graph(
    monkeypatch,
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    waited = []
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda t=0.0: waited.append(t) or False)
    with pytest.raises(RuntimeError, match="no lap_counter_node"):
        m._make_actions(_context(lap_counter="false", require_lap_counter="true"))
    assert waited == [m.LAP_COUNTER_WAIT_S]  # it waited the five seconds
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda t=0.0: True)
    assert m._make_actions(_context(lap_counter="false", require_lap_counter="true"))


def _gated(m, monkeypatch):
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    return m._make_actions(_context(lap_counter="true", require_lap_counter="true"))


def test_require_lap_counter_does_not_start_the_planner_up_front(monkeypatch) -> None:
    m = _module()
    actions = _gated(m, monkeypatch)
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert [n.node_executable for n in nodes] == ["track_perception_node"]
    # no timer that races the counter's startup any more
    _execute, _include, _log, timer = _types()
    assert not [a for a in actions if isinstance(a, timer)]


def test_the_gate_starts_the_planner_only_once_the_counter_is_in_the_graph(monkeypatch) -> None:
    m = _module()
    from launch.actions import OpaqueFunction, TimerAction

    _execute, _include, log, _timer = _types()
    actions = _gated(m, monkeypatch)
    gate = [a for a in actions if isinstance(a, OpaqueFunction)][-1]
    probes: list[bool] = [False, False, True]
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: probes.pop(0))
    for _ in range(2):  # counter still coming up: retry on a timer, planner not started
        out = gate.execute(LaunchContext())
        assert len(out) == 1 and isinstance(out[0], TimerAction)
        assert not any(isinstance(x, EmitEvent) for x in out)
        gate = out[0].actions[0]
    out = gate.execute(LaunchContext())  # counter up: the planner is released
    planners = [x for x in out if hasattr(x, "node_package")]
    assert [n.node_executable for n in planners] == ["mppi_planner_node"]
    assert any(isinstance(x, log) for x in out)


def test_the_gate_refuses_and_never_starts_the_planner_if_the_counter_never_comes(
    monkeypatch,
) -> None:
    m = _module()
    from launch.actions import OpaqueFunction

    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    now = [100.0]
    planner = m.nodes_for({}, {}, "")[1]
    gate = m.require_counter_gate(planner, wait_s=10.0, clock=lambda: now[0])
    gate.execute(LaunchContext())  # first call: start of the wait
    now[0] += 10.0
    out = gate.execute(LaunchContext())
    assert any(isinstance(x, EmitEvent) and isinstance(x.event, Shutdown) for x in out)
    assert planner not in out
    assert not [x for x in out if hasattr(x, "node_package")]
    assert isinstance(gate, OpaqueFunction)


def test_require_lap_counter_off_keeps_both_nodes_and_no_gate(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    from launch.actions import OpaqueFunction

    plain = m._make_actions(_context(lap_counter="true", require_lap_counter="false"))
    assert len([a for a in plain if hasattr(a, "node_package")]) == 2
    assert not [a for a in plain if isinstance(a, OpaqueFunction)]


@pytest.mark.parametrize(
    "topic", ["/lap/event", "/lap/status", "/pnp/lap/event", "/pnp/shadow/local_track"]
)
def test_recorder_regex_takes_the_lap_and_shadow_topics(topic) -> None:
    regex = _load("car_teleop.launch.py")._RECORDED_TOPIC_REGEX
    assert re.search(regex, topic), topic


# -- the shadow perception node ------------------------------------------------------------------


def test_shadow_perception_is_a_second_node_with_remapped_outputs_that_does_not_stop_the_launch(
    monkeypatch,
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(shadow_perception_bundle="/b/shadow", backend="geometric"))
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert [n.node_package for n in nodes] == [
        "racer_track_perception",
        "racer_planner",
        "racer_track_perception",
    ]
    shadow = nodes[2]
    assert shadow.node_executable == "track_perception_node"
    assert "track_perception_shadow" in str(shadow._Node__node_name)
    p = _flat_params(shadow)
    assert p["backend"] == "net" and p[m.PERCEPTION_BUNDLE_PARAM] == "/b/shadow"
    remaps = [
        ("".join(t.text for t in a[0]), "".join(t.text for t in a[1]))
        for a in shadow._Node__remappings
    ]
    assert remaps == [
        ("/pnp/local_track", "/pnp/shadow/local_track"),
        ("/pnp/perception/status", "/pnp/shadow/perception/status"),
    ]
    # the driving perception node is the geometric one and is NOT remapped
    assert _flat_params(nodes[0])["backend"] == "geometric"
    assert nodes[0]._Node__remappings is None or list(nodes[0]._Node__remappings) == []
    # the shadow's exit logs and does not shut the launch down; the others still do
    assert len(_shutdown_handlers(actions)) == 2
    watching_shadow = [
        h
        for h in actions
        if isinstance(h, RegisterEventHandler)
        and h.event_handler._OnActionEventBase__action_matcher == shadow
    ]
    assert len(watching_shadow) == 1
    assert callable(watching_shadow[0].event_handler._OnActionEventBase__on_event)


def test_no_shadow_node_by_default(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    nodes = [a for a in m._make_actions(_context()) if hasattr(a, "node_package")]
    assert len(nodes) == 2


def test_nothing_in_the_planner_the_lap_memory_or_safety_reads_a_shadow_topic() -> None:
    """The shadow outputs are recorded, never read: no mention of /pnp/shadow/ in the planner,
    the lap memory or the safety node."""
    src = _LAUNCH_DIR.parents[1]
    for rel in (
        "racer_planner/src/mppi_planner_node.cpp",
        "racer_laps/src/racer_laps/lap_memory_node.py",
        "racer_safety/src/safety_node.cpp",
    ):
        path = src / rel
        assert path.is_file(), path
        assert "/pnp/shadow" not in path.read_text(), rel


# -- scan deskew (brief 33) ----------------------------------------------------------------------


def _remaps(node) -> list | None:
    """The node's remappings as (from, to) strings ([] when it has none)."""
    remaps = node._Node__remappings
    if remaps is None:
        return None
    return [
        tuple(perform_substitutions(LaunchContext(), list(side)) for side in pair)
        for pair in remaps
    ]


def _describe(node) -> tuple:
    return (
        node.node_package,
        node.node_executable,
        sorted(_flat_params(node).items(), key=lambda kv: kv[0]),
        _remaps(node),
    )


def test_deskew_false_leaves_the_existing_nodes_exactly_as_they_were(monkeypatch) -> None:
    """The golden is the description of the driving nodes before the deskew option existed: no
    remapping on either, the same parameters, four actions (two nodes, two shutdown handlers)."""
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(deskew="false"))
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert len(actions) == 4
    assert [_describe(n) for n in nodes] == [
        (
            "racer_track_perception",
            "track_perception_node",
            [
                ("backend", "net"),
                ("bundle_dir", "/b/trackperc"),
                ("laser_yaw_from_vehicle_params", True),
            ],
            [],
        ),
        (
            "racer_planner",
            "mppi_planner_node",
            [
                ("dynamics_bundle", "/b/dyn"),
                ("laser_yaw_from_vehicle_params", True),
                ("v_max_mps", 0.5),
            ],
            [],
        ),
    ]


def test_deskew_true_is_refused_while_the_m_dsk_choices_are_unset(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "DESKEW_STAMP_IS", None)
    monkeypatch.setattr(m, "DESKEW_BEAM_ORDER", None)
    with pytest.raises(RuntimeError, match="DESKEW_STAMP_IS"):
        m._make_actions(_context(deskew="true"))


def _deskew_actions(monkeypatch, **overrides):
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "DESKEW_STAMP_IS", "sweep_start")
    monkeypatch.setattr(m, "DESKEW_BEAM_ORDER", "index_descending")
    return m, m._make_actions(_context(deskew="true", **overrides))


def test_deskew_true_starts_the_node_and_remaps_the_three_consumers(monkeypatch, tmp_path) -> None:
    _m, actions = _deskew_actions(
        monkeypatch,
        lap_memory="true",
        dynamics_bundle=_bundle(tmp_path, 0.9),
        shadow_perception_bundle="/b/shadow",
    )
    nodes = [a for a in actions if hasattr(a, "node_package")]
    perception = [n for n in nodes if n.node_executable == "track_perception_node"]
    others = {n.node_executable: n for n in nodes if n.node_executable != "track_perception_node"}
    assert len(perception) == 2  # the driving one and the shadow one
    assert "scan_deskew_node" in others
    want = ("/scan", "/pnp/scan_deskewed")
    for n in (*perception, others["mppi_planner_node"], others["lap_memory_node"]):
        assert want in (_remaps(n) or []), n.node_executable
    deskew = others["scan_deskew_node"]
    assert deskew.node_package == "racer_track_perception"
    assert not deskew._Node__remappings
    p = _flat_params(deskew)
    assert p["stamp_is"] == "sweep_start" and p["beam_order"] == "index_descending"
    # the relay exiting shuts the launch down, like the driving nodes
    assert len(_shutdown_handlers(actions)) == 4  # perception, planner, deskew, laps


def test_deskew_true_never_touches_the_command_path_or_safety(monkeypatch) -> None:
    _m, actions = _deskew_actions(monkeypatch)
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert not [n for n in nodes if n.node_package == "racer_safety"]
    for n in nodes:
        for r in _remaps(n) or []:
            assert "/drive" not in r
    source = (_LAUNCH_DIR / "pnp.launch.py").read_text()
    assert not re.search(r"""["']/drive["']""", source)


# -- brief 51: the camera lap source, the truth refusal and the shadow lap node ---------------------


def _laps_nodes(actions) -> list:
    return [a for a in actions if getattr(a, "node_package", "") == "racer_laps"]


def _planner_of(actions):
    """The planner node: at the top level when the launch starts it at once, else the one the
    camera start chain holds back (brief 51c: a camera lap node, primary or shadow, gates it)."""
    from launch.actions import OpaqueFunction

    top = [a for a in actions if getattr(a, "node_package", "") == "racer_planner"]
    if top:
        return top[0]
    return [a for a in actions if isinstance(a, OpaqueFunction)][-1].chain.planner


def _described_nodes(m, monkeypatch, **overrides):
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(**overrides))
    return actions, [_describe(n) for n in actions if hasattr(n, "node_package")]


def test_lap_memory_false_is_the_launch_it_was_whatever_the_new_arguments_say(
    monkeypatch,
) -> None:
    """E6: the node list and every parameter of `lap_memory:=false` are the golden of the deskew
    test, with the camera as `lap_source` as well."""
    m = _module()
    base, base_nodes = _described_nodes(m, monkeypatch)
    assert len(base) == 4
    assert base_nodes == [
        (
            "racer_track_perception",
            "track_perception_node",
            [
                ("backend", "net"),
                ("bundle_dir", "/b/trackperc"),
                ("laser_yaw_from_vehicle_params", True),
            ],
            [],
        ),
        (
            "racer_planner",
            "mppi_planner_node",
            [
                ("dynamics_bundle", "/b/dyn"),
                ("laser_yaw_from_vehicle_params", True),
                ("v_max_mps", 0.5),
            ],
            [],
        ),
    ]
    for source in ("start_scan", "map_pose", "camera"):
        actions, nodes = _described_nodes(m, monkeypatch, lap_source=source)
        assert nodes == base_nodes and len(actions) == 4, source


def test_lap_source_camera_starts_the_lap_node_on_the_camera_source(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    actions = m._make_actions(
        _context(
            lap_memory="true",
            lap_source="camera",
            lap_counter="false",
            dynamics_bundle=_bundle(tmp_path, 0.9),
            v_max_mps="0.8",
            v_lap1_mps="0.5",
        )
    )
    laps = _laps_nodes(actions)
    assert len(laps) == 1 and laps[0].node_executable == "lap_memory_node"
    p = _flat_params(laps[0])
    assert p["lap_source"] == "camera" and p["lap_mode"] == "v0"
    assert float(p["v_cap_start_mps"]) == 0.5 and float(p["v_cap_ceiling_mps"]) == 0.8
    planner = _planner_of(actions)
    q = _flat_params(planner)
    assert q["use_lap_guidance"] is True and float(q["v_no_guidance_mps"]) == 0.5


def test_lap_length_ratio_reaches_the_camera_lap_node(monkeypatch, tmp_path) -> None:
    """Owner decision 21: the ratio arguments become the lap node's length_ratio_min/max; the
    defaults (0, 0) add no parameter, so the registered band is untouched."""
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    base = {
        "lap_memory": "true",
        "lap_source": "camera",
        "lap_counter": "false",
        "dynamics_bundle": _bundle(tmp_path, 1.3),
        "v_max_mps": "1.3",
        "v_lap1_mps": "0.5",
    }
    p = _flat_params(_laps_nodes(m._make_actions(_context(**base)))[0])
    assert "length_ratio_min" not in p and "length_ratio_max" not in p
    ctx = _context(**base, lap_length_ratio_min="0.75", lap_length_ratio_max="1.5")
    p = _flat_params(_laps_nodes(m._make_actions(ctx))[0])
    assert float(p["length_ratio_min"]) == 0.75 and float(p["length_ratio_max"]) == 1.5
    assert float(p["v_cap_ceiling_mps"]) == 1.3


@pytest.mark.parametrize(
    ("driving_reference", "source", "expected"),
    [("true", "camera", 10.0), ("false", "camera", None), ("true", "start_scan", None)],
)
def test_the_window_rule_raises_the_lap_nodes_event_latency(
    monkeypatch, tmp_path, driving_reference, source, expected
) -> None:
    """2026-12-27, 20 m track: the window closed 6.4 s after the line and the registered 2.5 s
    rejected every lap. The app sends the arguments one by one, with no profile."""
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    ctx = _context(
        lap_memory="true",
        lap_source=source,
        driving_reference=driving_reference,
        dynamics_bundle=_bundle(tmp_path, 1.3),
        v_max_mps="1.3",
        v_lap1_mps="0.9",
    )
    p = _flat_params(_laps_nodes(m._make_actions(ctx))[0])
    assert p.get("max_event_latency_s") == expected
    assert p.get("heading_slack_per_m") == (None if expected is None else 0.1)


@pytest.mark.parametrize(
    ("ratio", "source", "match"),
    [
        ((0.75, 2.0), "camera", "0 < min < 1 < max < 2"),
        ((1.0, 1.5), "camera", "0 < min < 1 < max < 2"),
        ((0.75, 0.0), "camera", "0 < min < 1 < max < 2"),
        ((0.75, 1.5), "start_scan", "camera or truth only"),
    ],
)
def test_lap_length_ratio_refusals(tmp_path, ratio, source, match) -> None:
    m = _module()
    with pytest.raises(RuntimeError, match=match):
        m.lap_memory_parameters(_bundle(tmp_path, 1.5), 0.8, 0.5, "v0", source, ratio)


def test_lap_source_camera_without_a_counter_refuses_with_the_counter_wording(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    waited = []
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda t=0.0: waited.append(t) or False)
    ctx = _context(
        lap_memory="true",
        lap_source="camera",
        lap_counter="false",
        dynamics_bundle=_bundle(tmp_path),
    )
    with pytest.raises(RuntimeError, match="no lap_counter_node"):
        m._make_actions(ctx)
    assert waited == [m.LAP_COUNTER_WAIT_S]
    with pytest.raises(RuntimeError) as err:
        m._make_actions(ctx)
    assert str(err.value) == m.LAP_COUNTER_REFUSAL  # the wording of require_lap_counter
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda t=0.0: True)
    assert _laps_nodes(m._make_actions(ctx))


def test_lap_source_camera_with_the_counter_started_here_waits_for_it(
    monkeypatch, tmp_path
) -> None:
    """Like require_lap_counter: the planner is not started until the counter is in the graph."""
    _with_perception_installed(monkeypatch)
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    actions = m._make_actions(
        _context(
            lap_memory="true",
            lap_source="camera",
            lap_counter="true",
            dynamics_bundle=_bundle(tmp_path),
        )
    )
    nodes = [a for a in actions if hasattr(a, "node_package")]
    assert [n.node_executable for n in nodes] == ["track_perception_node", "lap_memory_node"]


def test_lap_source_start_scan_does_not_wait_for_the_counter(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)

    def boom(*a, **k):
        raise AssertionError("the graph was probed for a counter")

    monkeypatch.setattr(m, "lap_counter_in_graph", boom)
    actions = m._make_actions(
        _context(lap_memory="true", lap_counter="false", dynamics_bundle=_bundle(tmp_path))
    )
    assert len(_laps_nodes(actions)) == 1


@pytest.mark.parametrize("lap_memory", ["true", "false"])
def test_lap_source_truth_is_refused_on_the_car(monkeypatch, tmp_path, lap_memory) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError, match="no truth"):
        m._make_actions(
            _context(lap_memory=lap_memory, lap_source="truth", dynamics_bundle=_bundle(tmp_path))
        )


def test_lap_memory_parameters_still_accept_truth_for_the_sim_runner(tmp_path) -> None:
    m = _module()
    params = m.lap_memory_parameters(_bundle(tmp_path, 0.9), 0.8, 0.5, "v0", "truth")
    assert params["lap_source"] == "truth" and params["v_cap_start_mps"] == 0.5
    # owner decision 29 (changed expectation: v1 on an external source was refused)
    for source in ("camera", "truth"):
        params = m.lap_memory_parameters(_bundle(tmp_path, 0.9), 0.8, 0.5, "v1", source)
        assert params["lap_mode"] == "v1" and params["lap_source"] == source


@pytest.mark.parametrize(
    "variant", ["registered", "K1", "K2", "K3", "K3s", "K4", "K5", "K6", "K7", "K8", "K8M"]
)
def test_lap_mode_v1_with_the_camera_launches_with_each_variant(
    monkeypatch, tmp_path, variant
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    actions = m._make_actions(
        _context(
            lap_memory="true",
            lap_mode="v1",
            lap_source="camera",
            dynamics_bundle=_bundle(tmp_path),
            dv1_variant=variant,
        )
    )
    p = _flat_params(_laps_nodes(actions)[0])
    q = _flat_params(_planner_of(actions))
    assert p["lap_mode"] == "v1" and p["lap_source"] == "camera"
    assert q["use_lap_guidance"] is True
    lap, planner = m.DV1_VARIANTS[variant]
    for k, v in lap.items():
        assert p[k] == v, k
    for k, v in planner.items():
        assert q[k] == v, k
    if variant == "registered":
        assert "zone_floor_mode" not in p and "lap_reward_mode" not in q


@pytest.mark.parametrize("mode", ["v0", "observe"])
def test_the_dv1_variant_changes_nothing_outside_v1(monkeypatch, tmp_path, mode) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    base = {"lap_memory": "true", "lap_mode": mode, "dynamics_bundle": _bundle(tmp_path)}
    a = m._make_actions(_context(**base))
    b = m._make_actions(_context(**base, dv1_variant="K2"))
    assert _flat_params(_laps_nodes(a)[0]) == _flat_params(_laps_nodes(b)[0])
    assert _flat_params(_planner_of(a)) == _flat_params(_planner_of(b))


def test_k3s_is_k3_with_the_gate_weight_ttc_zones_and_the_bound_hold_only() -> None:
    m = _module()
    k3_lap, k3_planner = m.DV1_VARIANTS["K3"]
    lap, planner = m.DV1_VARIANTS["K3s"]
    assert lap == {
        **k3_lap,
        "bound_hold_after_doubtful": True,
        "ttc_warning_zone_laps": m.K3S_TTC_ZONE_LAPS,
    }
    assert m.K3S_TTC_ZONE_LAPS == 2  # PLAN_PNP P4 (was 100, the rest of a run)
    assert planner == {
        **k3_planner,
        "w_gate": m.K3S_W_GATE,
        "gate_ttc_margin": m.K3S_GATE_TTC_MARGIN,
    }
    # heavier and wider than the planner defaults (3.0 and 1.1)
    assert m.K3S_W_GATE > 3.0 and m.K3S_GATE_TTC_MARGIN > 1.1


def test_k4_is_k3s_lap_parts_with_the_gate_barrier_instead_of_the_heavier_gate_cost() -> None:
    m = _module()
    _k3_lap, k3_planner = m.DV1_VARIANTS["K3"]
    k3s_lap, _ = m.DV1_VARIANTS["K3s"]
    lap, planner = m.DV1_VARIANTS["K4"]
    assert lap == k3s_lap
    assert planner == {
        **k3_planner,
        "w_gate_barrier": m.K4_W_GATE_BARRIER,
        "gate_barrier_margin": m.K4_GATE_BARRIER_MARGIN,
        "gate_barrier_steps": m.K4_GATE_BARRIER_STEPS,
    }
    # the soft gate cost stays at the planner defaults (not in the dict), the barrier is on
    assert "w_gate" not in planner and "gate_ttc_margin" not in planner
    assert m.K4_W_GATE_BARRIER > 0.0 and m.K4_GATE_BARRIER_MARGIN >= 1.0
    assert 1 <= m.K4_GATE_BARRIER_STEPS <= 6


def test_k5_is_k4_with_the_predicted_pose_barrier_only() -> None:
    m = _module()
    k4_lap, k4_planner = m.DV1_VARIANTS["K4"]
    lap, planner = m.DV1_VARIANTS["K5"]
    assert lap == k4_lap
    assert planner == {**k4_planner, "gate_barrier_predicted": True}


def test_k6_is_k5_with_the_barrier_on_the_first_four_steps_only() -> None:
    m = _module()
    k5_lap, k5_planner = m.DV1_VARIANTS["K5"]
    lap, planner = m.DV1_VARIANTS["K6"]
    assert lap == k5_lap
    assert planner == {**k5_planner, "gate_barrier_steps": m.K6_GATE_BARRIER_STEPS}
    assert m.K6_GATE_BARRIER_STEPS == 4


def test_an_unknown_dv1_variant_is_refused(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError, match="dv1_variant"):
        m._make_actions(
            _context(
                lap_memory="true",
                lap_mode="v1",
                dynamics_bundle=_bundle(tmp_path),
                dv1_variant="K9",
            )
        )


def test_the_shadow_lap_node_is_a_second_node_in_observe_that_does_not_stop_the_launch(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    common = {
        "lap_memory": "true",
        "lap_mode": "v0",
        "lap_source": "start_scan",
        "lap_counter": "false",
        "dynamics_bundle": _bundle(tmp_path, 0.9),
        "v_max_mps": "0.8",
    }
    actions = m._make_actions(_context(lap_shadow="camera", **common))
    laps = _laps_nodes(actions)
    assert len(laps) == 2
    primary, shadow = laps
    assert "lap_memory_shadow_node" in str(shadow._Node__node_name)
    assert "lap_memory_shadow_node" not in str(primary._Node__node_name)
    sp = _flat_params(shadow)
    assert sp["lap_mode"] == "observe" and sp["lap_source"] == "camera"
    assert sp["output_prefix"] == "/pnp/lap_shadow"
    assert sp["output_dir"].endswith("/shadow")
    assert _flat_params(primary)["lap_mode"] == "v0"
    assert "output_prefix" not in _flat_params(primary)
    # the planner and the primary are those of a run with no shadow
    solo = m._make_actions(_context(**common))
    planner = _planner_of(actions)
    planner_solo = _planner_of(solo)
    assert _flat_params(planner) == _flat_params(planner_solo)
    assert _flat_params(primary) == _flat_params(_laps_nodes(solo)[0])
    # the primary's exit shuts the launch down, the shadow's only logs
    assert len(_shutdown_handlers(actions)) == 3
    watching = [
        h
        for h in actions
        if isinstance(h, RegisterEventHandler)
        and h.event_handler._OnActionEventBase__action_matcher == shadow
    ]
    assert len(watching) == 1 and callable(watching[0].event_handler._OnActionEventBase__on_event)


def test_the_shadow_lap_parameters_are_observe_with_their_own_topics(tmp_path) -> None:
    m = _module()
    params = m.lap_shadow_parameters(_bundle(tmp_path, 0.9), 0.8, "start_scan", True)
    assert params["lap_mode"] == "observe" and params["lap_source"] == "start_scan"
    assert params["output_prefix"] == "/pnp/lap_shadow"
    # observe: the ceiling is the start cap (the node publishes no guidance at all)
    assert params["v_cap_start_mps"] == params["v_cap_ceiling_mps"] == 0.8


@pytest.mark.parametrize(
    ("kwargs", "match"),
    [
        ({"lap_shadow": "camera", "lap_source": "camera"}, "equals lap_source"),
        ({"lap_shadow": "start_scan", "lap_source": "start_scan"}, "equals lap_source"),
        ({"lap_shadow": "map_pose", "lap_source": "start_scan"}, "lap_shadow must be"),
        ({"lap_shadow": "camera", "lap_memory": "false"}, "needs lap_memory"),
    ],
)
def test_lap_shadow_refusals(monkeypatch, tmp_path, kwargs, match) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    ctx = {"lap_memory": "true", "lap_counter": "false", "dynamics_bundle": _bundle(tmp_path)}
    ctx.update(kwargs)
    with pytest.raises(RuntimeError, match=match):
        m._make_actions(_context(**ctx))


def test_no_shadow_lap_node_by_default(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(
        _context(lap_memory="true", lap_counter="false", dynamics_bundle=_bundle(tmp_path))
    )
    assert len(_laps_nodes(actions)) == 1


def test_the_recorder_regex_takes_the_shadow_lap_topics() -> None:
    text = (Path(__file__).resolve().parents[1] / "launch" / "car_teleop.launch.py").read_text()
    assert (
        '|/lap/(event|status|similarity|thumb)|/pnp/.*)$"' in text
    )  # /pnp/lap_shadow/* is under /pnp/


# profile:=prototype (owner decision 29): only the defaults change, an explicit argument wins.
def _declared_context(profile: str | None, **explicit: str) -> LaunchContext:
    """The launch context after the DeclareLaunchArguments ran in order, as `ros2 launch` does:
    arguments given on the command line are in the context before their declaration runs."""
    context = LaunchContext()
    if profile is not None:
        context.launch_configurations["profile"] = profile
    context.launch_configurations.update(explicit)
    for entity in _module().generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    return context


def test_profile_none_is_every_default_as_before() -> None:
    plain = _declared_context(None)
    none = _declared_context("none")
    assert plain.launch_configurations == {**none.launch_configurations}
    assert plain.launch_configurations["backend"] == "geometric"
    assert plain.launch_configurations["lap_memory"] == "false"
    assert plain.launch_configurations["lap_mode"] == "v0"
    assert plain.launch_configurations["dynamics_fast_mlp"] == "false"
    assert plain.launch_configurations["v_max_mps"] == "0.5"


def test_profile_prototype_sets_the_learned_defaults() -> None:
    c = _declared_context("prototype").launch_configurations
    assert c["backend"] == "net"
    assert c["perception_bundle"].endswith("/trackperc-v2-2026-11-14")
    assert c["dynamics_bundle"].endswith("/dyn-v0.11-2026-12-01")
    assert c["dynamics_fast_mlp"] == "true"
    assert c["dynamics_adaptation"] == "false"
    assert c["dynamics_mlp_float32"] == "true"  # P4 / owner decision 45, with fast_mlp
    assert c["lap_memory"] == "true"
    assert c["lap_mode"] == "v1" and c["dv1_variant"] == "K6"
    assert c["lap_source"] == "camera" and c["lap_counter"] == "true"
    assert float(c["lap_rate_hz"]) == 30.0
    assert (float(c["lap_length_ratio_min"]), float(c["lap_length_ratio_max"])) == (0.75, 1.5)
    assert float(c["v_lap1_mps"]) == 0.9 and float(c["v_max_mps"]) == 1.3
    assert float(c["v_cap_step_mps"]) == 0.2
    assert c["recovery_enabled"] == "false" and c["reset_on_brake"] == "false"
    assert c["driving_reference"] == "true" and float(c["lap_gate_ratio"]) == 0.85  # P5
    # not part of the profile: rt_sched stays a launch argument (the app turns it on)
    assert c["rt_sched"] == "off" and c["deskew"] == "false" and c["lap_shadow"] == ""


def test_profile_prototype_explicit_arguments_win() -> None:
    c = _declared_context(
        "prototype",
        backend="geometric",
        dynamics_fast_mlp="false",
        dv1_variant="registered",
        v_max_mps="0.9",
        dynamics_bundle="/b/dyn-v0.1",
        lap_memory="false",
    ).launch_configurations
    assert c["backend"] == "geometric" and c["dynamics_fast_mlp"] == "false"
    assert c["dv1_variant"] == "registered" and c["v_max_mps"] == "0.9"
    assert c["dynamics_bundle"] == "/b/dyn-v0.1" and c["lap_memory"] == "false"
    # the rest still follows the profile
    assert c["lap_mode"] == "v1" and c["lap_source"] == "camera"


def test_an_unknown_profile_is_refused() -> None:
    with pytest.raises(Exception, match="profile"):
        _declared_context("bogus")


def test_profile_prototype_builds_the_whole_learned_stack(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    context = _declared_context(
        "prototype", dynamics_bundle=_bundle(tmp_path, v_max=1.5), params_file=""
    )
    actions = m._make_actions(context)
    q = _flat_params(_planner_of(actions))
    p = _flat_params(_laps_nodes(actions)[0])
    assert q["dynamics_fast_mlp"] is True and "dynamics_adaptation" not in q
    assert q["dynamics_mlp_float32"] is True and q["recovery_enabled"] is False
    assert q["use_lap_guidance"] is True and q["v_max_mps"] == 1.3
    assert q["v_no_guidance_mps"] == 0.9
    assert p["lap_mode"] == "v1" and p["lap_source"] == "camera"
    assert p["v_cap_start_mps"] == 0.9 and p["v_cap_step_mps"] == 0.2
    assert "reset_on_brake" not in p  # false: the node default
    assert p["ttc_warning_zone_laps"] == 2
    lap, planner = m.DV1_VARIANTS["K6"]
    for k, v in lap.items():
        assert p[k] == v, k
    for k, v in planner.items():
        assert q[k] == v, k
    assert p["length_ratio_min"] == 0.75 and p["length_ratio_max"] == 1.5
    assert p["heading_slack_per_m"] == 0.1  # a long lap may carry more steering offset
    assert p["max_event_latency_s"] == 10.0  # the window rule reports a quarter lap late
    # nothing on the command path changed
    assert not any("/drive" in str(getattr(a, "_Node__remappings", "")) for a in actions)


# profile:=lean (PLAN_PNP P1): the stack of run 4 on 2026-11-30 with D v0.
def test_profile_lean_sets_its_defaults() -> None:
    c = _declared_context("lean").launch_configurations
    assert c["backend"] == "net"
    assert c["perception_bundle"].endswith("/trackperc-v2-2026-11-14")
    assert c["dynamics_bundle"].endswith("/dyn-v0.1-2026-11-12")
    assert c["dynamics_fast_mlp"] == "false" and c["dynamics_adaptation"] == "false"
    assert c["lap_memory"] == "true" and c["lap_mode"] == "v0"
    assert c["lap_source"] == "camera" and c["lap_counter"] == "true"
    assert float(c["lap_rate_hz"]) == 30.0
    assert (float(c["lap_length_ratio_min"]), float(c["lap_length_ratio_max"])) == (0.75, 1.5)
    assert float(c["v_lap1_mps"]) == 0.9 and float(c["v_max_mps"]) == 1.3
    assert float(c["v_cap_step_mps"]) == 0.2  # P4 (owner decision 43)
    assert c["recovery_enabled"] == "false"  # P3: no automatic reverse
    assert c["dynamics_mlp_float32"] == "false" and c["reset_on_brake"] == "false"
    assert c["driving_reference"] == "true" and float(c["lap_gate_ratio"]) == 0.85  # P5
    # not part of the profile: rt_sched stays a launch argument
    assert c["rt_sched"] == "off" and c["dv1_variant"] == "registered"
    assert c["deskew"] == "false" and c["lap_shadow"] == "" and c["monitor"] == "true"


@pytest.mark.parametrize("profile", ["prototype", "lean"])
def test_profiles_turn_the_driving_reference_on_and_an_explicit_false_wins(profile) -> None:
    # PLAN_PNP P5: the counter the profiles start runs the expected-line window
    assert _declared_context(profile).launch_configurations["driving_reference"] == "true"
    c = _declared_context(profile, driving_reference="false").launch_configurations
    assert c["driving_reference"] == "false"
    assert _declared_context("none").launch_configurations["driving_reference"] == "false"


@pytest.mark.parametrize("profile", ["prototype", "lean"])
def test_profile_counter_include_gets_the_driving_reference(monkeypatch, tmp_path, profile) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: False)
    seen = {}
    real = m.lap_counter_actions

    def spy(
        require, rate_hz=15.0, driving_reference=False, lap_gate_ratio=0.85, descriptor_bundle=""
    ):
        seen.update(rate_hz=rate_hz, driving_reference=driving_reference, ratio=lap_gate_ratio)
        assert descriptor_bundle == ""  # PLAN_PNP2 P10: no profile names a descriptor
        return real(require, rate_hz, driving_reference, lap_gate_ratio, descriptor_bundle)

    monkeypatch.setattr(m, "lap_counter_actions", spy)
    context = _declared_context(
        profile, dynamics_bundle=_bundle(tmp_path, v_max=1.5), params_file="", monitor="false"
    )
    m._make_actions(context)
    assert seen == {"rate_hz": 30.0, "driving_reference": True, "ratio": 0.85}


def test_profile_lean_explicit_arguments_win() -> None:
    c = _declared_context(
        "lean", v_lap1_mps="0.6", v_cap_step_mps="0.1", lap_mode="observe"
    ).launch_configurations
    assert c["v_lap1_mps"] == "0.6" and c["lap_mode"] == "observe"
    assert c["v_cap_step_mps"] == "0.1"
    assert c["lap_source"] == "camera"


def test_profile_lean_builds_d_v0_with_no_learned_switch(monkeypatch, tmp_path) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    monkeypatch.setattr(m, "lap_counter_in_graph", lambda *a, **k: True)
    context = _declared_context(
        "lean", dynamics_bundle=_bundle(tmp_path, v_max=1.3), params_file="", monitor="false"
    )
    actions = m._make_actions(context)
    q = _flat_params(_planner_of(actions))
    p = _flat_params(_laps_nodes(actions)[0])
    assert "dynamics_fast_mlp" not in q and "dynamics_adaptation" not in q
    assert q["use_lap_guidance"] is True and q["v_max_mps"] == 1.3
    assert q["v_no_guidance_mps"] == 0.9
    assert q["recovery_enabled"] is False
    assert "dynamics_mlp_float32" not in q
    assert p["lap_mode"] == "v0" and p["lap_source"] == "camera"
    assert p["v_cap_start_mps"] == 0.9 and p["v_cap_step_mps"] == 0.2
    assert p["length_ratio_min"] == 0.75 and p["length_ratio_max"] == 1.5
    for k in m.DV1_VARIANTS["K6"][1]:
        assert k not in q, k


# recovery_enabled (PLAN_PNP P3): on by default without a parameter, lean turns it off.
def test_recovery_enabled_default_passes_nothing_and_false_turns_it_off(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    assert _declared_context("none").launch_configurations["recovery_enabled"] == "true"
    assert _declared_context("prototype").launch_configurations["recovery_enabled"] == "false"
    q = _flat_params(_planner_of(m._make_actions(_context())))
    assert "recovery_enabled" not in q
    q = _flat_params(_planner_of(m._make_actions(_context(recovery_enabled="false"))))
    assert q["recovery_enabled"] is False
    c = _declared_context("lean", recovery_enabled="true").launch_configurations
    assert c["recovery_enabled"] == "true"  # an explicit argument wins over the profile


# stall_fix (car 2026-12-07 layout 2): off by default without a parameter, true adds the two.
def test_stall_fix_default_passes_nothing_and_true_turns_both_switches_on(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    assert _declared_context("none").launch_configurations["stall_fix"] == "false"
    q = _flat_params(_planner_of(m._make_actions(_context())))
    assert "creep_on_tie" not in q and "soft_room_fraction" not in q
    q = _flat_params(_planner_of(m._make_actions(_context(stall_fix="true"))))
    assert q["creep_on_tie"] is True
    assert q["soft_room_fraction"] == m.STALL_FIX_ROOM_FRACTION
    assert m.stall_fix_parameters(False) == {}
    with pytest.raises(RuntimeError):
        m._make_actions(_context(stall_fix="yes"))


def test_recovery_enabled_refuses_a_bad_value(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError):
        m._make_actions(_context(recovery_enabled="yes"))


# monitor (PLAN_PNP P1): on by default, a view only.
def _monitor_nodes(actions) -> list:
    from launch_ros.actions import Node

    return [a for a in actions if isinstance(a, Node) and a.node_executable == "pnp_monitor_node"]


def test_monitor_true_adds_the_node_and_its_exit_does_not_stop_the_launch(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    actions = m._make_actions(_context(monitor="true"))
    (node,) = _monitor_nodes(actions)
    assert node.node_package == "racer_tools"
    assert not _remaps(node)  # publishes /pnp/monitor only
    # the monitor's two actions come last: the node, then its exit handler
    assert actions[-2] is node and isinstance(actions[-1], RegisterEventHandler)
    on_exit = actions[-1].event_handler._OnActionEventBase__on_event
    out = on_exit(types.SimpleNamespace(process_name="pnp_monitor_node-1", returncode=1), None)
    assert len(out) == 1 and not any(isinstance(x, EmitEvent) for x in out)
    text = "".join(getattr(t, "text", str(t)) for t in out[0].msg)
    assert "pnp monitor" in text and "driver keeps running" in text
    assert not _monitor_nodes(m._make_actions(_context(monitor="false")))


def test_monitor_refuses_a_bad_value(monkeypatch) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    with pytest.raises(RuntimeError, match="monitor must be true or false"):
        m._make_actions(_context(monitor="yes"))


# PLAN_PNP P4: v_cap_step_mps and reset_on_brake pass nothing at their defaults.
def test_lap_step_arguments_pass_nothing_by_default_and_reach_the_lap_node(
    monkeypatch, tmp_path
) -> None:
    m = _module()
    monkeypatch.setattr(m, "recorder_in_graph", lambda *a, **k: True)
    base = {"lap_memory": "true", "dynamics_bundle": _bundle(tmp_path)}
    p = _flat_params(_laps_nodes(m._make_actions(_context(**base)))[0])
    assert "v_cap_step_mps" not in p and "reset_on_brake" not in p
    p = _flat_params(
        _laps_nodes(m._make_actions(_context(**base, v_cap_step_mps="0.2", reset_on_brake="true")))[
            0
        ]
    )
    assert p["v_cap_step_mps"] == 0.2 and p["reset_on_brake"] is True
    assert m.lap_step_parameters("", "false") == {}
    for bad in (("0.0", "false"), ("2.0", "false"), ("nan", "false"), ("", "yes")):
        with pytest.raises(RuntimeError):
            m.lap_step_parameters(*bad)


def test_mppi_bench_maps_every_planner_parameter_of_every_dv1_variant() -> None:
    # PLAN_PNP2 P2: tools/jetson_load_bench.sh --k6 passes DV1_VARIANTS["K6"]'s planner parameters
    # to mppi_bench --mppi-param, which refuses a key it does not map; keep the two in step.
    src = (_LAUNCH_DIR.parents[1] / "racer_planner" / "src" / "mppi_bench.cpp").read_text()
    body = src[src.index("bool apply_mppi_param") :]
    body = body[: body.index("\n}\n")]
    mapped = set(re.findall(r'k == "([a-z_0-9]+)"', body))
    m = _module()
    for variant, (_lap, planner) in m.DV1_VARIANTS.items():
        assert set(planner) <= mapped, (variant, set(planner) - mapped)


def test_k7_is_k6_with_the_margin_bound_only() -> None:
    # PLAN_PNP2 P4
    m = _module()
    k6_lap, k6_planner = m.DV1_VARIANTS["K6"]
    lap, planner = m.DV1_VARIANTS["K7"]
    assert planner == k6_planner
    assert lap == {**k6_lap, "bound_mode": "margin"}


def test_k8m_is_k8_with_memory_proposals_only() -> None:
    m = _module()
    k8_lap, k8_planner = m.DV1_VARIANTS["K8"]
    lap, planner = m.DV1_VARIANTS["K8M"]
    assert lap == {**k8_lap, "memory_proposals": True}
    assert planner == {**k8_planner, "memory_samples": m.K8M_MEMORY_SAMPLES}
    assert m.K8M_MEMORY_SAMPLES == 3


def test_k8_is_k7_with_the_value_updated_every_lap_only() -> None:
    # PLAN_PNP2 P6
    m = _module()
    k7_lap, k7_planner = m.DV1_VARIANTS["K7"]
    lap, planner = m.DV1_VARIANTS["K8"]
    assert planner == {**k7_planner, "w_lap_end_speed": m.K8_W_LAP_END_SPEED}
    assert lap == {
        **k7_lap,
        "value_profile_mode": "update",
        "value_laps": 3,
        "value_end_speed": True,
    }


def test_terminal_bundle_passes_the_bundle_and_weight_only_when_given() -> None:
    mod = _module()
    assert mod.terminal_parameters("") == {}
    assert mod.terminal_parameters("/models/term-v1") == {
        "terminal_bundle": "/models/term-v1",
        "w_learned_terminal": mod.LEARNED_TERMINAL_WEIGHT,
    }
