"""L1 checks of lap_counter.launch.py and the lap_counter pieces of cameras.launch.py.

Skipped where launch / launch_ros are absent (the bare `uv run pytest` run).
"""

from __future__ import annotations

import importlib.util
import pathlib

import pytest

pytest.importorskip("launch")
pytest.importorskip("launch_ros")

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
from racer_perception.lap_counter import LapConfig

_PKG = pathlib.Path(__file__).resolve().parents[1]
_CAMERAS = _PKG.parent / "racer_bringup" / "launch" / "cameras.launch.py"
_LAUNCH = _PKG / "launch" / "lap_counter.launch.py"


def _load(path: pathlib.Path):
    spec = importlib.util.spec_from_file_location(path.name.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _defaults(entities) -> dict[str, str]:
    context = LaunchContext()
    return {
        e.name: "".join(s.perform(context) for s in e.default_value)
        for e in entities
        if isinstance(e, DeclareLaunchArgument)
    }


def test_launch_defaults_equal_lapconfig_defaults():
    defaults = _defaults(_load(_LAUNCH).generate_launch_description().entities)
    cfg = LapConfig()
    for name in (
        "similarity_threshold",
        "rearm_threshold",
        "min_lap_time_s",
        "min_lap_distance_m",
        "start_speed_mps",
    ):
        assert float(defaults[name]) == getattr(cfg, name), name


def test_launch_s4_switch_is_off_by_default_and_the_ratio_is_lapconfigs():
    entities = _load(_LAUNCH).generate_launch_description().entities
    defaults = _defaults(entities)
    cfg = LapConfig()
    assert defaults["driving_reference"] == "false" and cfg.driving_reference is False
    assert float(defaults["lap_gate_ratio"]) == cfg.lap_gate_ratio
    for name in ("window_close_ratio", "window_floor", "peak_fall"):  # PLAN_PNP P5
        assert float(defaults[name]) == getattr(cfg, name), name
    node = next(e for e in entities if isinstance(e, LaunchNode))
    context = LaunchContext()
    context.launch_configurations.update({**defaults, "driving_reference": "true"})
    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        merged.update(entry)
    assert merged["driving_reference"] is True and isinstance(merged["lap_gate_ratio"], float)
    # a fresh description (evaluate_parameters caches what it evaluated), nothing overridden
    fresh = _load(_LAUNCH).generate_launch_description().entities
    node = next(e for e in fresh if isinstance(e, LaunchNode))
    context = LaunchContext()
    context.launch_configurations.update(_defaults(fresh))
    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        merged.update(entry)
    assert merged["driving_reference"] is False


def test_launch_starts_exactly_one_node_with_typed_parameters():
    entities = _load(_LAUNCH).generate_launch_description().entities
    nodes = [e for e in entities if isinstance(e, LaunchNode)]
    assert len(nodes) == 1
    node = nodes[0]
    assert (node.node_package, node.node_executable) == ("racer_perception", "lap_counter_node")
    context = LaunchContext()
    context.launch_configurations.update(
        {**_defaults(entities), "similarity_threshold": "0.9", "rate_hz": "5"}
    )
    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        merged.update(entry)
    assert merged["similarity_threshold"] == 0.9 and merged["rate_hz"] == 5.0
    assert merged["image_topic"] == "/camera/usb/image_raw/compressed"


def test_cameras_launch_lap_defaults_equal_lapconfig_defaults():
    module = _load(_CAMERAS)
    cfg = LapConfig()
    for param, default, _desc, kind in module.LAP_FORWARDED.values():
        if kind is float and param == "rate_hz":
            assert float(default) == 15.0  # the node's own default (S1: the session passes 30)
        elif kind is float:
            assert float(default) == getattr(cfg, param), param


def test_launch_rate_default_is_the_node_default_15_and_not_the_session_value():
    defaults = _defaults(_load(_LAUNCH).generate_launch_description().entities)
    assert float(defaults["rate_hz"]) == 15.0  # the session passes 30 (pnp/cameras lap_rate_hz)


def test_launch_descriptor_bundle_defaults_empty_so_no_shadow_runs():
    # PLAN_PNP2 P10: the learned descriptor runs in shadow only when a bundle is named
    defaults = _defaults(_load(_LAUNCH).generate_launch_description().entities)
    assert defaults["descriptor_bundle"] == ""
