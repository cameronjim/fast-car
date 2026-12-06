"""Brief 35: the lap learning, lap counter and shadow net arguments of pnp.launch.py, through the
same closed whitelist the PnP card already uses (docs 13 section 15.7)."""

from __future__ import annotations

import re
from pathlib import Path

import pytest
from conftest import TOKEN
from fastapi.testclient import TestClient
from hypothesis import given, settings
from hypothesis import strategies as st
from racer_agent import commands as cmd
from racer_agent.controller import ActionError
from racer_agent.prefs import Prefs
from racer_agent.service import create_app

REPO_ROOT = Path(__file__).resolve().parents[4]
LAUNCH = REPO_ROOT / "ros_ws/src/racer_bringup/launch/pnp.launch.py"
PNP = "/workspace/data/pnp/models/"
DYN = "dyn-v0-2026-11-12"
NET = "trackperc-v0-2026-11-12"
SHADOW = "trackperc-shadow"
AUTH = {"Authorization": f"Bearer {TOKEN}"}

#: Two fixture launch texts: one with an `observe` lap mode, one without (brief 29 adds it).
LAUNCH_WITHOUT_OBSERVE = """
LAP_MODES = ("v0", "v1")
LAP_SOURCES = ("start_scan", "map_pose")
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lap_memory", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lap_mode", default_value="v0", choices=list(LAP_MODES)),
        DeclareLaunchArgument("lap_source", default_value="start_scan", choices=list(LAP_SOURCES)),
        DeclareLaunchArgument("lap_counter", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("require_lap_counter", default_value="false"),
        DeclareLaunchArgument("v_lap1_mps", default_value=""),
        DeclareLaunchArgument("shadow_perception_bundle", default_value=""),
    ])
"""
LAUNCH_WITH_OBSERVE = LAUNCH_WITHOUT_OBSERVE.replace(
    'LAP_MODES = ("v0", "v1")', 'LAP_MODES = ("v0", "v1", "observe")'
)
OLD_LAUNCH = """
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("backend", default_value="geometric")])
"""

DECL_NO_OBSERVE = cmd.parse_launch_declarations(LAUNCH_WITHOUT_OBSERVE)
DECL_OBSERVE = cmd.parse_launch_declarations(LAUNCH_WITH_OBSERVE)

# The command of main, byte for byte, before this brief.
MAIN_GEOMETRIC = (
    f"ros2 launch racer_bringup pnp.launch.py dynamics_bundle:={PNP}{DYN} "
    "backend:=geometric v_max_mps:=0.50"
)
MAIN_NET_PARAMS = (
    f"ros2 launch racer_bringup pnp.launch.py perception_bundle:={PNP}{NET} "
    f"dynamics_bundle:={PNP}{DYN} backend:=net v_max_mps:=0.80 "
    "params_file:=/workspace/data/pnp/planner-a.yaml"
)


def build(lap: cmd.PnpLap | None = None, launch=DECL_OBSERVE, **kw) -> str:
    args = {
        "pnp_dynamics_container_path": PNP + DYN,
        "pnp_backend": "geometric",
        "pnp_v_max_mps": 0.5,
    }
    args.update(kw)
    return cmd.ros_cmd_for("pnp", pnp_lap=lap, pnp_launch=launch, **args)


def lap(**kw) -> cmd.PnpLap:
    return cmd.PnpLap(**kw)


# -- defaults are today's command ----------------------------------------------------------------


def test_the_default_request_is_the_command_of_main_byte_for_byte():
    assert build() == MAIN_GEOMETRIC
    assert build(None, launch=None) == MAIN_GEOMETRIC
    assert build(lap(), launch=DECL_NO_OBSERVE) == MAIN_GEOMETRIC
    # even against a launch file that has none of the lap arguments (nothing is sent)
    assert build(lap(), launch=cmd.parse_launch_declarations(OLD_LAUNCH)) == MAIN_GEOMETRIC
    full = cmd.ros_cmd_for(
        "pnp",
        pnp_perception_container_path=PNP + NET,
        pnp_dynamics_container_path=PNP + DYN,
        pnp_backend="net",
        pnp_v_max_mps=0.8,
        pnp_params_container_path="/workspace/data/pnp/planner-a.yaml",
        pnp_lap=lap(),
        pnp_launch=DECL_OBSERVE,
    )
    assert full == MAIN_NET_PARAMS


# -- each field, accepted values -----------------------------------------------------------------


def test_v_lap1_is_formatted_and_needs_lap_memory():
    out = build(lap(v_lap1_mps=0.3, lap_memory=True), pnp_v_max_mps=0.8)
    assert out == f"{MAIN_GEOMETRIC.replace('0.50', '0.80')} v_lap1_mps:=0.30 lap_memory:=true"
    assert " v_lap1_mps:=1.00 " not in out
    assert build(lap(v_lap1_mps=1, lap_memory=True), pnp_v_max_mps=1).endswith(
        "v_lap1_mps:=1.00 lap_memory:=true"
    )


@pytest.mark.parametrize("value", [True, False])
def test_lap_memory_true_is_sent_and_false_is_not(value):
    out = build(lap(lap_memory=value))
    assert out.endswith(" lap_memory:=true") == value
    assert ("lap_memory" in out) == value


@pytest.mark.parametrize(
    ("mode", "tail"),
    [
        ("v0", " lap_memory:=true"),
        ("v1", " lap_memory:=true lap_mode:=v1"),
        ("observe", " lap_memory:=true lap_mode:=observe"),
    ],
)
def test_lap_mode_values(mode, tail):
    assert build(lap(lap_memory=True, lap_mode=mode)) == MAIN_GEOMETRIC + tail


def test_observe_without_lap_memory_sends_both():
    assert build(lap(lap_mode="observe")) == (
        MAIN_GEOMETRIC + " lap_memory:=true lap_mode:=observe"
    )


def test_lap_source_values():
    assert build(lap(lap_memory=True, lap_source="start_scan")).endswith("lap_memory:=true")
    assert build(lap(lap_memory=True, lap_source="map_pose")).endswith(
        "lap_memory:=true lap_source:=map_pose"
    )


def test_lap_counter_and_require_values():
    assert build(lap(lap_counter=True)) == MAIN_GEOMETRIC
    assert build(lap(lap_counter=False)) == MAIN_GEOMETRIC + " lap_counter:=false"
    assert build(lap(require_lap_counter=True)) == MAIN_GEOMETRIC + " require_lap_counter:=true"


def test_the_shadow_bundle_is_sent_through_the_bundle_check():
    out = build(lap(shadow_container_path=PNP + SHADOW))
    assert out == f"{MAIN_GEOMETRIC} shadow_perception_bundle:={PNP}{SHADOW}"


def test_every_argument_together_in_a_fixed_order():
    out = build(
        lap(
            v_lap1_mps=0.4,
            lap_memory=True,
            lap_mode="v1",
            lap_source="start_scan",
            lap_counter=False,
            require_lap_counter=False,
            shadow_container_path=PNP + SHADOW,
        ),
        pnp_v_max_mps=0.9,
        pnp_perception_container_path=PNP + NET,
        pnp_backend="net",
    )
    assert out.endswith(
        " v_lap1_mps:=0.40 lap_memory:=true lap_mode:=v1 lap_counter:=false "
        f"shadow_perception_bundle:={PNP}{SHADOW}"
    )


# -- refusals ------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("kw", "message"),
    [
        ({"lap_mode": "v1"}, "needs lap memory"),
        ({"lap_memory": True, "lap_mode": "v1", "lap_source": "map_pose"}, "start_scan"),
        ({"v_lap1_mps": 0.3}, "needs lap memory on or lap mode observe"),
        ({"v_lap1_mps": 0.6, "lap_memory": True}, "cannot exceed the speed cap"),
        ({"v_lap1_mps": 0.1, "lap_memory": True}, "between"),
        ({"v_lap1_mps": 9, "lap_memory": True}, "between"),
        ({"require_lap_counter": True, "lap_counter": False}, "needs the lap counter on"),
        ({"lap_mode": "v2", "lap_memory": True}, "lap mode must be one of"),
        ({"lap_mode": "v0; reboot"}, "lap mode must be one of"),
        ({"lap_source": "gps"}, "lap source must be one of"),
    ],
)
def test_each_rule_is_a_command_error_with_a_plain_message(kw, message):
    with pytest.raises(cmd.CommandError, match=message):
        build(lap(**kw))


def test_the_shadow_bundle_may_not_be_the_driving_one():
    with pytest.raises(cmd.CommandError, match="cannot be the driving one"):
        build(
            lap(shadow_container_path=PNP + NET),
            pnp_perception_container_path=PNP + NET,
            pnp_backend="net",
        )
    # a geometric drive has no driving perception bundle, so any listed bundle is fine
    assert SHADOW in build(lap(shadow_container_path=PNP + SHADOW))


@pytest.mark.parametrize(
    "kw",
    [
        {"lap_memory": "true"},
        {"lap_memory": 1},
        {"lap_memory": None},
        {"lap_counter": "false"},
        {"lap_counter": 0},
        {"require_lap_counter": "true"},
        {"require_lap_counter": 1},
        {"v_lap1_mps": "0.3", "lap_memory": True},
        {"v_lap1_mps": True, "lap_memory": True},
        {"v_lap1_mps": [0.3], "lap_memory": True},
        {"lap_mode": 1},
        {"lap_source": ["start_scan"]},
        {"shadow_container_path": 5},
    ],
)
def test_wrong_types_are_refused(kw):
    with pytest.raises(cmd.CommandError):
        build(lap(**kw))


@pytest.mark.parametrize(
    "name",
    ["x; reboot", "$(reboot)", "x y", "a/b", "..", "x`id`", "x|y", "x&y", "x\nreboot", "x>y"],
)
def test_shell_metacharacters_in_the_shadow_bundle_name_are_refused(name):
    with pytest.raises(cmd.CommandError):
        build(lap(shadow_container_path=PNP + name))


# -- the launch file decides what exists in this build ------------------------------------------


def test_observe_is_refused_by_a_launch_file_without_it_and_accepted_by_one_with_it():
    request = lap(lap_memory=True, lap_mode="observe")
    with pytest.raises(cmd.CommandError, match="not available in this build"):
        build(request, launch=DECL_NO_OBSERVE)
    assert "lap_mode:=observe" in build(request, launch=DECL_OBSERVE)


def test_a_launch_file_without_the_lap_arguments_refuses_each_of_them():
    old = cmd.parse_launch_declarations(OLD_LAUNCH)
    for request in (
        lap(lap_memory=True),
        lap(v_lap1_mps=0.3, lap_memory=True),
        lap(lap_counter=False),
        lap(require_lap_counter=True),
        lap(shadow_container_path=PNP + SHADOW),
    ):
        with pytest.raises(cmd.CommandError, match="not available in this build"):
            build(request, launch=old)


def test_the_declaration_parser_reads_choices_by_name_and_literal():
    decl = cmd.parse_launch_declarations(LAUNCH_WITH_OBSERVE)
    assert decl["lap_mode"] == ("v0", "v1", "observe")
    assert decl["lap_memory"] == ("true", "false")
    assert decl["v_lap1_mps"] is None
    assert cmd.parse_launch_declarations("def broken(:") == {}


# -- mirror: the app only sends what the real launch file declares -------------------------------


@pytest.mark.skipif(not LAUNCH.exists(), reason="repo launch file not present")
def test_every_argument_the_app_sends_is_declared_by_pnp_launch_py():
    declared = cmd.parse_launch_declarations(LAUNCH.read_text())
    sent: set[str] = set()
    for counter, require in ((False, False), (True, True)):
        out = cmd.ros_cmd_for(
            "pnp",
            pnp_perception_container_path=PNP + NET,
            pnp_dynamics_container_path=PNP + DYN,
            pnp_backend="net",
            pnp_v_max_mps=1.0,
            pnp_params_container_path="/workspace/data/pnp/p.yaml",
            pnp_lap=lap(
                v_lap1_mps=0.5,
                lap_memory=True,
                lap_mode="v1",
                lap_source="start_scan",
                lap_counter=counter,
                require_lap_counter=require,
                shadow_container_path=PNP + SHADOW,
            ),
            pnp_launch=declared,
        )
        sent |= set(re.findall(r" ([a-z0-9_]+):=", out))
    assert {
        "v_lap1_mps", "lap_memory", "lap_mode", "lap_counter", "require_lap_counter",
        "shadow_perception_bundle",
    } <= sent  # fmt: skip
    for name in sent:
        assert name in declared, f"the app sends {name}, pnp.launch.py does not declare it"


@pytest.mark.skipif(not LAUNCH.exists(), reason="repo launch file not present")
def test_every_choice_the_app_allows_is_a_declared_choice():
    declared = cmd.parse_launch_declarations(LAUNCH.read_text())
    # `observe` is added by brief 29: until then the agent refuses it by reading the file, so it
    # is the one allowed mode that may be missing from the launch file.
    assert set(cmd.PNP_LAP_MODES) - {"observe"} <= set(declared["lap_mode"])
    assert set(declared["lap_mode"]) <= set(cmd.PNP_LAP_MODES)
    # the app offers every source the launch declares except the declared sim-only ones
    assert set(cmd.PNP_LAP_SOURCES) == set(declared["lap_source"]) - cmd.PNP_SIM_ONLY_LAP_SOURCES
    assert not set(cmd.PNP_LAP_SOURCES) & cmd.PNP_SIM_ONLY_LAP_SOURCES
    for name in ("lap_memory", "lap_counter", "require_lap_counter"):
        assert name in declared


# -- L2: any request is refused or made only of whitelisted tokens -------------------------------

_TOKEN = re.compile(
    r"^ros2 launch racer_bringup pnp\.launch\.py "
    r"(perception_bundle:=/workspace/data/pnp/models/[A-Za-z0-9][A-Za-z0-9_.-]{0,63} )?"
    r"dynamics_bundle:=/workspace/data/pnp/models/[A-Za-z0-9][A-Za-z0-9_.-]{0,63} "
    r"backend:=(net|geometric) v_max_mps:=[0-9]+\.[0-9]{2}"
    r"( params_file:=/workspace/data/pnp/[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\.yaml)?"
    r"( v_lap1_mps:=[0-9]+\.[0-9]{2})?"
    r"( lap_memory:=true)?"
    r"( lap_mode:=(v1|observe))?"
    r"( lap_source:=map_pose)?"
    r"( lap_counter:=false)?"
    r"( require_lap_counter:=true)?"
    r"( shadow_perception_bundle:=/workspace/data/pnp/models/[A-Za-z0-9][A-Za-z0-9_.-]{0,63})?$"
)

_junk = st.one_of(
    st.none(),
    st.booleans(),
    st.integers(-5, 5),
    st.floats(allow_nan=True, allow_infinity=True),
    st.text(max_size=20),
    st.lists(st.integers(), max_size=2),
    st.dictionaries(st.text(max_size=3), st.integers(), max_size=2),
)
_names = st.one_of(
    st.just(""),
    st.sampled_from([PNP + DYN, PNP + NET, PNP + SHADOW, "/workspace/data/pnp/models/x;id"]),
    st.text(max_size=30).map(lambda t: PNP + t),
    _junk,
)


@settings(max_examples=400, deadline=None)
@given(
    backend=st.sampled_from(["net", "geometric", "x"]),
    speed=st.one_of(st.floats(0.0, 2.0), _junk),
    perception=_names,
    dynamics=_names,
    v_lap1=st.one_of(st.none(), st.floats(0.0, 2.0), _junk),
    memory=st.one_of(st.booleans(), _junk),
    mode=st.one_of(st.sampled_from(["v0", "v1", "observe"]), _junk),
    source=st.one_of(st.sampled_from(["start_scan", "map_pose"]), _junk),
    counter=st.one_of(st.booleans(), _junk),
    require=st.one_of(st.booleans(), _junk),
    shadow=_names,
    launch=st.sampled_from([None, DECL_NO_OBSERVE, DECL_OBSERVE]),
)
def test_any_request_is_refused_or_made_only_of_whitelisted_tokens(
    backend, speed, perception, dynamics, v_lap1, memory, mode, source, counter, require, shadow,
    launch,
):  # fmt: skip
    try:
        out = cmd.ros_cmd_for(
            "pnp",
            pnp_perception_container_path=perception,
            pnp_dynamics_container_path=dynamics,
            pnp_backend=backend,
            pnp_v_max_mps=speed,
            pnp_lap=cmd.PnpLap(v_lap1, memory, mode, source, counter, require, shadow),
            pnp_launch=launch,
        )
    except cmd.CommandError:
        return
    assert _TOKEN.match(out), out


# -- the controller, the options endpoint and the HTTP layer -------------------------------------


def make_bundle(env, name, kind):
    folder = env.settings.pnp_models_dir / name
    folder.mkdir(parents=True)
    (folder / "manifest.yaml").write_text(f"kind: {kind}\n")


@pytest.fixture
def pnp_car(env):
    env.running_car()
    make_bundle(env, DYN, "dynamics")
    make_bundle(env, NET, "track_perception")
    make_bundle(env, SHADOW, "track_perception")
    launch = env.repo / "ros_ws/src/racer_bringup/launch"
    launch.mkdir(parents=True, exist_ok=True)
    (launch / "pnp.launch.py").write_text(LAUNCH_WITHOUT_OBSERVE)
    return env


@pytest.fixture
def client(pnp_car):
    app = create_app(pnp_car.controller, pnp_car.settings, web_dist=None, start_background=False)
    return TestClient(app, client=("192.168.1.50", 40000))


def post(client, **body):
    return client.post(
        "/api/drive/start",
        headers=AUTH,
        json={"mode": "pnp", "pnp_backend": "geometric", "pnp_dynamics": DYN, **body},
    )


def test_the_options_list_the_modes_and_sources_the_launch_file_declares(pnp_car):
    status = pnp_car.controller.options()["pnp"]
    assert status["lap_modes"] == ["v0", "v1"]
    assert status["lap_sources"] == ["start_scan", "map_pose"]
    assert set(status) - {"lap_modes", "lap_sources"} == {
        "available", "reason", "perception", "dynamics", "backends", "speed_range",
        "default_speed", "params_files", "dynamics_v_max_mps", "terminal_value",
    }  # fmt: skip


def test_the_options_list_observe_once_the_launch_file_has_it(pnp_car):
    launch = pnp_car.repo / "ros_ws/src/racer_bringup/launch/pnp.launch.py"
    launch.write_text(LAUNCH_WITH_OBSERVE)
    assert pnp_car.controller.options()["pnp"]["lap_modes"] == ["v0", "v1", "observe"]


def test_a_default_http_drive_is_the_command_of_main(client, pnp_car):
    r = post(client)
    assert r.status_code == 200, r.text
    assert pnp_car.world.drive_cmd == MAIN_GEOMETRIC


def test_a_drive_request_with_the_lap_fields_round_trips(client, pnp_car):
    r = post(
        client,
        pnp_v_max_mps=0.8,
        pnp_v_lap1_mps=0.4,
        pnp_lap_memory=True,
        pnp_lap_mode="v1",
        pnp_lap_counter=False,
        pnp_shadow_perception=SHADOW,
    )
    assert r.status_code == 200, r.text
    sent = pnp_car.world.drive_cmd
    assert sent.endswith(
        " v_lap1_mps:=0.40 lap_memory:=true lap_mode:=v1 lap_counter:=false "
        f"shadow_perception_bundle:={PNP}{SHADOW}"
    )


@pytest.mark.parametrize(
    "body",
    [
        {"pnp_lap_mode": "v1"},
        {"pnp_lap_memory": "true"},
        {"pnp_lap_memory": True, "pnp_lap_mode": "v1", "pnp_lap_source": "map_pose"},
        {"pnp_v_lap1_mps": 0.3},
        {"pnp_lap_memory": True, "pnp_v_lap1_mps": "0.3"},
        {"pnp_lap_memory": True, "pnp_v_lap1_mps": 0.9},
        {"pnp_require_lap_counter": True, "pnp_lap_counter": False},
        {"pnp_lap_mode": "observe"},  # this fixture's launch file has no observe
        {"pnp_shadow_perception": "nope"},
        {"pnp_shadow_perception": "x; reboot"},
        {"pnp_lap_counter": 0},
    ],
)
def test_a_bad_lap_request_is_a_400_and_starts_nothing(client, pnp_car, body):
    r = post(client, **body)
    assert r.status_code == 400, r.text
    assert r.json()["error"]
    assert pnp_car.world.drive_cmd == ""


def test_the_shadow_bundle_may_not_be_the_driving_bundle_over_http(client, pnp_car):
    r = post(client, pnp_backend="net", pnp_perception=NET, pnp_shadow_perception=NET)
    assert r.status_code == 400 and "driving one" in r.json()["error"]


def test_an_unknown_field_is_still_a_422(client):
    assert post(client, pnp_lap_modee="v1").status_code == 422


def test_the_controller_refuses_a_shadow_bundle_that_is_not_a_perception_bundle(pnp_car):
    with pytest.raises(ActionError, match="unknown shadow perception bundle"):
        pnp_car.controller.start_drive(
            "pnp", pnp_backend="geometric", pnp_dynamics=DYN, pnp_shadow_perception=DYN
        )


# -- prefs ---------------------------------------------------------------------------------------


def test_the_default_prefs_reproduce_todays_command():
    n = Prefs().pnp
    assert (n.v_lap1_mps, n.lap_memory, n.lap_mode, n.lap_source) == (
        None,
        False,
        "v0",
        "start_scan",
    )
    assert (n.lap_counter, n.require_lap_counter, n.shadow_perception) == (True, False, "")


def test_prefs_with_the_lap_fields_save_and_a_broken_combination_does_not(pnp_car):
    prefs = Prefs()
    prefs.pnp.lap_memory = True
    prefs.pnp.lap_mode = "v1"
    prefs.pnp.v_lap1_mps = 0.4
    prefs.pnp.shadow_perception = SHADOW
    pnp_car.controller.set_prefs(prefs)
    assert pnp_car.controller.get_prefs()["prefs"]["pnp"]["lap_mode"] == "v1"
    prefs.pnp.lap_source = "map_pose"
    with pytest.raises(ActionError, match="start_scan"):
        pnp_car.controller.set_prefs(prefs)
    prefs.pnp.lap_source = "start_scan"
    prefs.pnp.shadow_perception = "x; reboot"
    with pytest.raises(ActionError):
        pnp_car.controller.set_prefs(prefs)


@pytest.mark.skipif(not LAUNCH.exists(), reason="repo launch file not present")
def test_the_sim_only_sources_are_declared_choices_of_the_launch():
    """SIM_ONLY is part of the contract, not a way to hide a typo: each entry is a launch choice."""
    declared = cmd.parse_launch_declarations(LAUNCH.read_text())
    assert cmd.PNP_SIM_ONLY_LAP_SOURCES == {"truth"}
    assert cmd.PNP_SIM_ONLY_LAP_SOURCES <= set(declared["lap_source"])


def test_the_app_refuses_truth_and_sends_camera_when_the_launch_declares_it():
    with_camera = cmd.parse_launch_declarations(
        LAUNCH_WITH_OBSERVE.replace(
            'LAP_SOURCES = ("start_scan", "map_pose")',
            'LAP_SOURCES = ("start_scan", "map_pose", "camera", "truth")',
        )
    )
    out = build(lap(lap_memory=True, lap_source="camera"), launch=with_camera)
    assert out.endswith("lap_memory:=true lap_source:=camera")
    with pytest.raises(cmd.CommandError, match="lap source must be one of"):
        build(lap(lap_memory=True, lap_source="truth"), launch=with_camera)
    # a launch without `camera` refuses it as not available in this build
    with pytest.raises(cmd.CommandError):
        build(lap(lap_memory=True, lap_source="camera"))
    # owner decision 29: D v1 on the camera source (refused before)
    out = build(lap(lap_memory=True, lap_mode="v1", lap_source="camera"), launch=with_camera)
    assert out.endswith("lap_memory:=true lap_mode:=v1 lap_source:=camera")
    with pytest.raises(cmd.CommandError, match="start_scan or camera"):
        build(lap(lap_memory=True, lap_mode="v1", lap_source="map_pose"), launch=with_camera)


# -- owner decision 21: the ratio length check of the camera lap gate ----------------------------

DECL_RATIO = cmd.parse_launch_declarations(
    LAUNCH_WITH_OBSERVE.replace(
        '"lap_source", default_value="start_scan", choices=list(LAP_SOURCES)),',
        '"lap_source", default_value="start_scan", choices=list(LAP_SOURCES)),\n'
        '        DeclareLaunchArgument("lap_length_ratio_min", default_value="0.0"),\n'
        '        DeclareLaunchArgument("lap_length_ratio_max", default_value="0.0"),',
    ).replace('"map_pose")', '"map_pose", "camera")')
)
CAMERA_RATIO = {"lap_source": "camera", "length_ratio_min": 0.75, "length_ratio_max": 1.5}


def test_the_ratio_arguments_are_sent_with_the_camera_source():
    out = build(lap(lap_mode="observe", **CAMERA_RATIO), launch=DECL_RATIO)
    assert out.endswith(" lap_source:=camera lap_length_ratio_min:=0.75 lap_length_ratio_max:=1.50")


def test_the_registered_band_sends_no_ratio_argument():
    out = build(lap(lap_source="camera", lap_mode="observe"), launch=DECL_RATIO)
    assert "ratio" not in out


@pytest.mark.parametrize(
    ("lo", "hi"), [(1.0, 1.5), (0.75, 1.0), (0.0, 1.5), (0.75, 0.0), (0.75, 2.0), (-1, 1.5)]
)
def test_a_ratio_band_must_straddle_one_and_stay_below_two(lo, hi):
    with pytest.raises(cmd.CommandError, match="0 < min < 1 < max < 2"):
        build(lap(lap_source="camera", length_ratio_min=lo, length_ratio_max=hi), launch=DECL_RATIO)


def test_ratios_need_the_camera_source():
    with pytest.raises(cmd.CommandError, match="camera only"):
        build(lap(length_ratio_min=0.75, length_ratio_max=1.5), launch=DECL_RATIO)


def test_ratios_must_be_numbers():
    with pytest.raises(cmd.CommandError, match="must be numbers"):
        build(lap(lap_source="camera", length_ratio_min="0.75", length_ratio_max=1.5))


def test_ratios_are_refused_when_this_build_does_not_declare_them():
    with pytest.raises(cmd.CommandError, match="lap_length_ratio_min is not available"):
        no_ratio = {k: v for k, v in DECL_RATIO.items() if "ratio" not in k}
        build(lap(**CAMERA_RATIO), launch=no_ratio)


def test_the_real_launch_declares_the_ratio_arguments_the_app_sends():
    declared = cmd.parse_launch_declarations(LAUNCH.read_text())
    assert {"lap_length_ratio_min", "lap_length_ratio_max"} <= set(declared)
    assert "camera" in (declared["lap_source"] or ())


def test_a_speed_cap_of_1_3_is_inside_the_range_and_the_validity_check():
    out = build(None, pnp_v_max_mps=1.3, pnp_dynamics_v_max_mps=1.3)
    assert out.endswith("v_max_mps:=1.30")
    with pytest.raises(cmd.CommandError, match="too fast"):
        build(None, pnp_v_max_mps=1.31, pnp_dynamics_v_max_mps=1.3)


def test_ratio_prefs_default_to_the_registered_band():
    prefs = Prefs.model_validate(
        {"pnp": {"lap_source": "camera", "lap_length_ratio_min": 0.75, "lap_length_ratio_max": 1.5}}
    )
    assert prefs.pnp.lap_length_ratio_max == 1.5
    assert Prefs().pnp.lap_length_ratio_min == 0.0


# -- the camera lap counter rate (pnp.launch.py lap_rate_hz) -------------------------------------

DECL_RATE = {**DECL_RATIO, "lap_rate_hz": None}


def test_the_rate_is_sent_only_when_set_and_declared():
    assert "lap_rate_hz" not in build(lap(), launch=DECL_RATE)
    assert build(lap(rate_hz=30), launch=DECL_RATE).endswith(" lap_rate_hz:=30")
    assert build(lap(rate_hz=7.5), launch=DECL_RATE).endswith(" lap_rate_hz:=7.5")
    with pytest.raises(cmd.CommandError, match="lap_rate_hz is not available"):
        build(lap(rate_hz=30), launch=DECL_RATIO)


@pytest.mark.parametrize("bad", [-1, 31, "30", True, float("nan")])
def test_a_bad_rate_is_refused(bad):
    with pytest.raises(cmd.CommandError, match="rate"):
        build(lap(rate_hz=bad), launch=DECL_RATE)


def test_a_rate_needs_the_counter_on():
    with pytest.raises(cmd.CommandError, match="needs the lap counter on"):
        build(lap(rate_hz=30, lap_counter=False), launch=DECL_RATE)


def test_the_real_launch_declares_lap_rate_hz_and_the_pref_defaults_to_none_sent():
    assert "lap_rate_hz" in cmd.parse_launch_declarations(LAUNCH.read_text())
    assert Prefs().pnp.lap_rate_hz == 0.0
    assert Prefs.model_validate({"pnp": {"lap_rate_hz": 30}}).pnp.lap_rate_hz == 30
    with pytest.raises(ValueError):
        Prefs.model_validate({"pnp": {"lap_rate_hz": 31}})


# -- prototype switches (owner decision 29): D v1 variant, fast MLP, adaptation, rt_sched ---------

REAL = cmd.parse_launch_declarations(LAUNCH.read_text())
V1 = {"lap_memory": True, "lap_mode": "v1", "lap_source": "camera"}


def test_the_prototype_switches_send_nothing_at_their_defaults():
    assert build(lap(), launch=REAL) == MAIN_GEOMETRIC
    assert build(lap(**V1, dv1_variant="registered"), launch=REAL) == build(lap(**V1), launch=REAL)


def test_the_real_launch_declares_every_prototype_switch_the_app_sends():
    assert REAL["dv1_variant"] == (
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
    )
    assert REAL["rt_sched"] == ("off", "on")
    for name in (
        "dynamics_fast_mlp",
        "dynamics_mlp_float32",
        "driving_reference",
        "dynamics_adaptation",
        "profile",
    ):
        assert name in REAL


@pytest.mark.parametrize("variant", ["K1", "K2", "K3", "K3s", "K4", "K5", "K6", "K7", "K8", "K8M"])
def test_a_dv1_variant_is_sent_with_lap_mode_v1(variant):
    assert build(lap(**V1, dv1_variant=variant), launch=REAL).endswith(f" dv1_variant:={variant}")


@pytest.mark.parametrize("bad", ["K9", "k3", "", None, 3, True])
def test_a_bad_dv1_variant_is_refused(bad):
    with pytest.raises(cmd.CommandError, match="D v1 variant"):
        build(lap(**V1, dv1_variant=bad), launch=REAL)


@pytest.mark.parametrize("mode", ["v0", "observe"])
def test_a_dv1_variant_needs_lap_mode_v1(mode):
    with pytest.raises(cmd.CommandError, match="needs lap mode v1"):
        build(lap(lap_memory=True, lap_mode=mode, dv1_variant="K3"), launch=REAL)


def test_the_boolean_switches_are_sent_as_the_launch_spells_them():
    out = build(
        lap(
            dynamics_fast_mlp=True,
            dynamics_mlp_float32=True,
            dynamics_adaptation=True,
            rt_sched=True,
        ),
        launch=REAL,
    )
    assert " dynamics_fast_mlp:=true" in out
    assert " dynamics_mlp_float32:=true" in out
    assert " dynamics_mlp_float32:=true" not in build(lap(dynamics_fast_mlp=True), launch=REAL)
    assert "dynamics_fast_mlp" not in build(lap(dynamics_mlp_float32=True), launch=REAL)
    assert " dynamics_adaptation:=true" in out
    assert out.endswith(" rt_sched:=on")
    assert "rt_sched" not in build(lap(), launch=REAL)


@pytest.mark.parametrize(
    "field", ["dynamics_fast_mlp", "dynamics_mlp_float32", "dynamics_adaptation", "rt_sched"]
)
@pytest.mark.parametrize("bad", ["true", 1, None])
def test_a_non_boolean_switch_is_refused(field, bad):
    with pytest.raises(cmd.CommandError, match="must be true or false"):
        build(lap(**{field: bad}), launch=REAL)


def test_a_switch_this_build_does_not_declare_is_refused():
    with pytest.raises(cmd.CommandError, match="dynamics_fast_mlp is not available"):
        build(lap(dynamics_fast_mlp=True), launch=DECL_RATE)
    with pytest.raises(cmd.CommandError, match="dynamics_mlp_float32 is not available"):
        build(lap(dynamics_mlp_float32=True), launch=DECL_RATE)
    with pytest.raises(cmd.CommandError, match="rt_sched=on is not available"):
        build(lap(rt_sched=True), launch=DECL_RATE)


def test_the_full_prototype_request_builds_and_never_sends_the_profile_arg():
    out = cmd.ros_cmd_for(
        "pnp",
        pnp_perception_container_path=PNP + "trackperc-v2-2026-11-14",
        pnp_dynamics_container_path=PNP + "dyn-v0.7p-2026-11-24",
        pnp_backend="net",
        pnp_v_max_mps=1.3,
        pnp_lap=lap(
            v_lap1_mps=0.5,
            lap_memory=True,
            lap_mode="v1",
            lap_source="camera",
            rate_hz=30,
            length_ratio_min=0.75,
            length_ratio_max=1.5,
            dv1_variant="K3",
            dynamics_fast_mlp=True,
        ),
        pnp_launch=REAL,
    )
    for part in (
        "backend:=net",
        "v_max_mps:=1.30",
        "dynamics_bundle:=/workspace/data/pnp/models/dyn-v0.7p-2026-11-24",
        "lap_mode:=v1",
        "lap_source:=camera",
        "dv1_variant:=K3",
        "dynamics_fast_mlp:=true",
        "lap_rate_hz:=30",
    ):
        assert part in out
    assert "profile:=" not in out and "dynamics_adaptation" not in out


def test_the_prefs_default_the_switches_off_and_reject_a_bad_variant():
    p = Prefs().pnp
    assert (
        p.dv1_variant,
        p.dynamics_fast_mlp,
        p.dynamics_mlp_float32,
        p.dynamics_adaptation,
        p.rt_sched,
    ) == ("registered", False, False, False, False)
    assert Prefs.model_validate({"pnp": {"dynamics_mlp_float32": True}}).pnp.dynamics_mlp_float32
    assert Prefs.model_validate({"pnp": {"dv1_variant": "K3"}}).pnp.dv1_variant == "K3"
    with pytest.raises(ValueError):
        Prefs.model_validate({"pnp": {"dv1_variant": "K9"}})


def test_the_driving_reference_switch_is_sent_only_when_on_and_only_if_declared():
    assert "driving_reference" not in build(lap(), launch=REAL)
    assert " driving_reference:=true" in build(lap(driving_reference=True), launch=REAL)
    with pytest.raises(cmd.CommandError, match="must be true or false"):
        build(lap(driving_reference="true"), launch=REAL)
    with pytest.raises(cmd.CommandError, match="driving_reference is not available"):
        build(lap(driving_reference=True), launch=DECL_RATE)


def test_the_prefs_default_the_driving_reference_off():
    assert Prefs().pnp.driving_reference is False
    assert Prefs.model_validate({"pnp": {"driving_reference": True}}).pnp.driving_reference


# -- PLAN_PNP P3: recovery off (the Lean preset) ---------------------------------------------------


def test_recovery_off_sends_recovery_enabled_false_only_when_on_and_only_if_declared():
    assert REAL["recovery_enabled"] == ("true", "false")
    assert "recovery_enabled" not in build(lap(), launch=REAL)
    assert build(lap(recovery_off=True), launch=REAL).endswith(" recovery_enabled:=false")
    with pytest.raises(cmd.CommandError, match="must be true or false"):
        build(lap(recovery_off="true"), launch=REAL)
    with pytest.raises(cmd.CommandError, match="recovery_enabled=false is not available"):
        build(lap(recovery_off=True), launch=DECL_RATE)
    assert Prefs().pnp.recovery_off is False
    assert Prefs.model_validate({"pnp": {"recovery_off": True}}).pnp.recovery_off


# -- PLAN_PNP P4: the lap memory's cap step (the Lean and Prototype presets) ------------------------


def test_cap_step_is_sent_only_when_set_and_only_if_declared():
    assert "v_cap_step_mps" in REAL
    assert "v_cap_step_mps" not in build(lap(), launch=REAL)
    assert " v_cap_step_mps:=0.20 " in build(lap(lap_memory=True, v_cap_step_mps=0.2), launch=REAL)
    with pytest.raises(cmd.CommandError, match="must be a number"):
        build(lap(lap_memory=True, v_cap_step_mps="0.2"), launch=REAL)
    for bad in (0.0, 1.5):
        with pytest.raises(cmd.CommandError, match="between"):
            build(lap(lap_memory=True, v_cap_step_mps=bad), launch=REAL)
    with pytest.raises(cmd.CommandError, match="v_cap_step_mps is not available"):
        build(lap(lap_memory=True, v_cap_step_mps=0.2), launch=DECL_RATE)
    assert Prefs().pnp.v_cap_step_mps is None
    assert Prefs.model_validate({"pnp": {"v_cap_step_mps": 0.2}}).pnp.v_cap_step_mps == 0.2


# -- PLAN_PNP2 P9: the learned first-lap terminal value bundle (terminal_bundle) ------------------

TERMINAL = "terminal-v0-2026-12-04"
DECL_TERMINAL = {**DECL_OBSERVE, "terminal_bundle": None}


def test_the_terminal_bundle_is_sent_only_when_set():
    assert build(lap(), launch=DECL_TERMINAL) == MAIN_GEOMETRIC
    assert build(lap(terminal_container_path=""), launch=REAL) == MAIN_GEOMETRIC
    out = build(lap(terminal_container_path=PNP + TERMINAL), launch=DECL_TERMINAL)
    assert out == f"{MAIN_GEOMETRIC} terminal_bundle:={PNP}{TERMINAL}"


def test_the_real_launch_declares_terminal_bundle():
    assert "terminal_bundle" in REAL
    out = build(lap(terminal_container_path=PNP + TERMINAL), launch=REAL)
    assert out.endswith(f" terminal_bundle:={PNP}{TERMINAL}")


def test_a_launch_without_terminal_bundle_refuses_it():
    with pytest.raises(cmd.CommandError, match="terminal_bundle is not available in this build"):
        build(lap(terminal_container_path=PNP + TERMINAL), launch=DECL_OBSERVE)
    with pytest.raises(cmd.CommandError, match="not available in this build"):
        build(
            lap(terminal_container_path=PNP + TERMINAL),
            launch=cmd.parse_launch_declarations(OLD_LAUNCH),
        )


@pytest.mark.parametrize(
    "name",
    ["x; reboot", "$(reboot)", "x y", "a/b", "..", "x`id`", "x|y", "x&y", "x\nreboot", "x>y"],
)
def test_shell_metacharacters_in_the_terminal_bundle_name_are_refused(name):
    with pytest.raises(cmd.CommandError):
        build(lap(terminal_container_path=PNP + name), launch=DECL_TERMINAL)


@pytest.mark.parametrize("bad", [5, None, True, ["x"]])
def test_a_terminal_bundle_that_is_not_a_name_is_refused(bad):
    with pytest.raises(cmd.CommandError, match="terminal value bundle"):
        build(lap(terminal_container_path=bad), launch=DECL_TERMINAL)


@pytest.fixture
def terminal_car(pnp_car):
    make_bundle(pnp_car, TERMINAL, "terminal_value")
    launch = pnp_car.repo / "ros_ws/src/racer_bringup/launch/pnp.launch.py"
    launch.write_text(
        LAUNCH_WITHOUT_OBSERVE.replace(
            "    ])\n",
            '        DeclareLaunchArgument(TERMINAL_BUNDLE_ARG, default_value=""),\n    ])\n',
        ).replace(
            'LAP_MODES = ("v0", "v1")',
            'LAP_MODES = ("v0", "v1")\nTERMINAL_BUNDLE_ARG = "terminal_bundle"',
        )
    )
    return pnp_car


def test_the_options_list_only_terminal_value_bundles(terminal_car):
    status = terminal_car.controller.options()["pnp"]
    assert status["terminal_value"] == [TERMINAL]
    assert TERMINAL not in status["perception"] + status["dynamics"]


def test_a_drive_with_a_terminal_bundle_sends_it_and_one_without_is_main(terminal_car):
    c = terminal_car.controller
    c.start_drive("pnp", pnp_backend="geometric", pnp_dynamics=DYN, pnp_terminal_value=TERMINAL)
    assert terminal_car.world.drive_cmd == f"{MAIN_GEOMETRIC} terminal_bundle:={PNP}{TERMINAL}"


def test_a_default_drive_against_a_launch_with_terminal_bundle_is_the_command_of_main(
    terminal_car,
):
    terminal_car.controller.start_drive("pnp", pnp_backend="geometric", pnp_dynamics=DYN)
    assert terminal_car.world.drive_cmd == MAIN_GEOMETRIC


@pytest.mark.parametrize("name", [DYN, NET, "nope", "x; reboot", 5])
def test_the_controller_refuses_a_terminal_bundle_of_another_kind_or_unknown(terminal_car, name):
    with pytest.raises(ActionError, match="unknown terminal value bundle"):
        terminal_car.controller.start_drive(
            "pnp", pnp_backend="geometric", pnp_dynamics=DYN, pnp_terminal_value=name
        )
    assert terminal_car.world.drive_cmd == ""


def test_a_terminal_bundle_is_refused_when_the_cars_launch_lacks_the_arg(client, pnp_car):
    make_bundle(pnp_car, TERMINAL, "terminal_value")
    r = post(client, pnp_terminal_value=TERMINAL)
    assert r.status_code == 400 and "not available in this build" in r.json()["error"]
    assert pnp_car.world.drive_cmd == ""


def test_the_terminal_bundle_round_trips_over_http(terminal_car):
    app = create_app(
        terminal_car.controller, terminal_car.settings, web_dist=None, start_background=False
    )
    r = post(TestClient(app, client=("192.168.1.50", 40000)), pnp_terminal_value=TERMINAL)
    assert r.status_code == 200, r.text
    assert terminal_car.world.drive_cmd.endswith(f" terminal_bundle:={PNP}{TERMINAL}")


def test_the_terminal_pref_defaults_to_none_and_an_unsafe_name_is_not_saved(pnp_car):
    assert Prefs().pnp.terminal_value == ""
    prefs = Prefs()
    prefs.pnp.terminal_value = TERMINAL
    pnp_car.controller.set_prefs(prefs)
    assert pnp_car.controller.get_prefs()["prefs"]["pnp"]["terminal_value"] == TERMINAL
    prefs.pnp.terminal_value = "x; reboot"
    with pytest.raises(ActionError, match="bad terminal value bundle name"):
        pnp_car.controller.set_prefs(prefs)
