"""Every command the agent can run, built from validated pieces. This is the whitelist.

The docker flags are the ones the runbook uses today (docs/notes/first-boot-runbook.md,
docker/car/README.md "Cameras"); nothing here invents a new container flag. The only thing
that varies is which `--device` lines are present (docker refuses to start a container naming
a device that is not there) and the `ros2 launch` arguments, and those come from the closed
sets below.

Nothing the HTTP layer receives is ever passed through as free text: a profile must be a key
of a table in this file, a map must be a file the agent found itself, a name must match
`NAME_RE`. `shlex.quote` is applied anyway to everything that lands in a `bash -lc` string.
"""

from __future__ import annotations

import ast
import importlib.util
import re
import shlex
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from .hostinfo import HostInfo

# -- closed sets -------------------------------------------------------------------------

#: Profile names of ros_ws/src/racer_control/launch/gap_follow.launch.py and park.launch.py.
#: tests/test_whitelist.py checks these against the launch files so they cannot drift.
#: race-2026-11-12 (2026-11-12) has a 1.0 m/s ceiling and has never been driven: the app launches a
#: profile with no speed argument, so choosing it here runs the car at that ceiling.
GAP_FOLLOW_PROFILES = (
    "none",
    "floor-2026-10-06",
    "lane-2026-10-25",
    "race-2026-11-12",
    "race-2026-11-13",
    "race-2026-11-16",
)
PARK_PROFILES = ("none", "floor-2026-10-07")

DRIVE_MODES = ("gap_follow", "wall_follow", "tracker", "park", "ml_policy", "spiderbot", "pnp")

#: The Plug-and-Play driver (racer_bringup pnp.launch.py): perception backends, the speed cap bounds
#: in m/s (the planner and the dynamics bundle's validity range refuse above what they cover), and
#: where model bundles live as the stack container sees them.
PNP_BACKENDS = ("net", "geometric")
PNP_SPEED_RANGE = (0.2, 1.5)
PNP_DEFAULT_SPEED_MPS = 0.5
PNP_MODELS_IN_CONTAINER = "/workspace/data/pnp/models/"
#: Lap learning arguments of pnp.launch.py (docs 13 section 15.7). The sets are the app's closed
#: lists; which of them THIS build's launch file declares is read from the file (see
#: `parse_launch_declarations`), so a mode the launch does not have yet is refused, not sent.
PNP_LAP_MODES = ("v0", "v1", "observe")
PNP_LAP_SOURCES = ("start_scan", "map_pose", "camera")
#: D v1 variants of pnp.launch.py `dv1_variant` (brief 53; development runs, owner decision 29). Only
#: with lap mode v1; `registered` is the launch default and is not sent.
PNP_DV1_VARIANTS = ("registered", "K1", "K2", "K3", "K3s", "K4", "K5", "K6", "K7", "K8", "K8M")
#: Sources pnp.launch.py declares that the app never offers: `truth` is the simulator's line
#: crossing (brief 51) and the car has no truth. The app's sources are the launch's choices minus this.
PNP_SIM_ONLY_LAP_SOURCES = frozenset({"truth"})
#: Planner parameter files the PnP card can pick: plain `*.yaml` files directly under data/pnp (not
#: under models/), passed as `params_file:=` to pnp.launch.py. The name is checked by NAME_RE.
PNP_PARAMS_IN_CONTAINER = "/workspace/data/pnp/"

#: Gap follow's speed ceiling per profile, in m/s: the profile's `max_speed_mps`, or the launch
#: file's default (1.43) for `none`. A mirror of gap_follow.launch.py, checked against it by
#: test_gap_follow_speed_ceilings_match_the_launch_file. The caller's cap can only go lower, and
#: never above vehicle_params limits.global_speed_cap_mps (read at run time, not copied here).
GAP_FOLLOW_PROFILE_MAX_SPEED_MPS = {
    "none": 1.43,
    "floor-2026-10-06": 0.64,
    "lane-2026-10-25": 0.64,
    "race-2026-11-12": 1.0,
    "race-2026-11-13": 1.3,
    "race-2026-11-16": 1.3,
}
#: The node refuses min_speed_mps > max_speed_mps and every profile uses its default 0.36, so a
#: cap below that is refused here instead of at launch. The caller may also set min_speed_mps,
#: in [0, the max speed in effect]; unset leaves this profile value.
GAP_FOLLOW_MIN_SPEED_MPS = 0.36
#: physics_speed's lateral acceleration limit in m/s^2: the node's declared range for
#: a_lat_max_mps2 (gap_follow_node.cpp, mirrored in the launch file's description). Checked against
#: the launch file by test_gap_follow_tuning_args_exist_in_the_launch_file.
GAP_FOLLOW_A_LAT_RANGE = (0.1, 20.0)

#: Pose rules of racer_apps' spiderbot (racer_apps/spiderbot/pose_rules.py). test_spiderbot_whitelist
#: checks this against the source so the two cannot drift.
SPIDERBOT_RULES = ("arms_raised", "one_arm_raised", "person_present", "arm_swing")
#: Detector modes of racer_perception's perception.launch.py, and the devices it accepts here.
PERCEPTION_MODES = ("pose", "detect")
PERCEPTION_DEVICES = ("cuda", "cpu")
#: Patrol speed bounds in m/s. The launch file enforces its own ceiling (1.0) and vehicle_params.
SPIDERBOT_SPEED_RANGE = (0.1, 1.0)
SPIDERBOT_DEFAULT_SPEED_MPS = 0.5
PARK_SERVICES = {
    "start": "/park_node/start",
    "three_point_turn": "/park_node/three_point_turn",
    "abort": "/park_node/abort",
}

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
#: A bag directory name as car_teleop.launch.py makes it: <ISO-ish stamp>_car_teleop.
BAG_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:+-]{0,100}$")

# -- fixed pieces ------------------------------------------------------------------------

ROS_SOURCE = "source /opt/ros/humble/setup.bash && source /workspace/ros_ws/install/setup.bash"
DRIVE_PID_FILE = "/tmp/racer-drive.pid"
DRIVE_MODE_FILE = "/tmp/racer-drive.mode"
DRIVE_LOG_FILE = "/tmp/racer-drive.log"
LIDAR_DEVICE = "/dev/ttyUSB0"
VESC_DEVICE = "/dev/ttyTHS1"
PWM_SYSFS = (
    "/sys/devices/platform/bus@0/3280000.pwm",
    "/sys/devices/platform/bus@0/32c0000.pwm",
)
FASTDDS_UDP_ONLY = "/workspace/ros_ws/src/racer_bringup/config/fastdds_udp_only.xml"
CAMERA_USB_TOPIC = "/camera/usb/image_raw/compressed"
#: Where perception caches weights inside its container (HOME is /tmp there) and where the spiderbot
#: writes its event log and snapshots, as the container sees them.
PERCEPTION_CACHE_IN_CONTAINER = "/tmp/.cache/racer_perception"
SPIDERBOT_OUTPUT_IN_CONTAINER = "/workspace/data/spiderbot"


class CommandError(ValueError):
    """A request that does not fit the whitelist. The message is safe to show to the client."""


def container_path(settings_repo: Path, host_path: Path) -> str:
    """Translate a path under the repo to where the container sees it (/workspace/...)."""
    try:
        rel = host_path.resolve().relative_to(settings_repo.resolve())
    except ValueError as exc:
        raise CommandError(f"{host_path} is not inside the repo") from exc
    return "/workspace/" + rel.as_posix()


def _quoted_ok(value: str) -> str:
    if not re.fullmatch(r"[A-Za-z0-9_./:@=+-]+", value):
        raise CommandError(f"unsafe characters in {value!r}")
    return shlex.quote(value)


# -- stack -------------------------------------------------------------------------------


@dataclass(frozen=True)
class StackFlags:
    lidar: bool = True
    vesc: bool = True
    mapping: bool = False
    localization: bool = False
    map: str = ""  # host path of the map yaml, only with localization

    def validate(self) -> None:
        if self.mapping and self.localization:
            raise CommandError("mapping and localisation are exclusive: pick one")
        if (self.mapping or self.localization) and not (self.lidar and self.vesc):
            raise CommandError("mapping and localisation need both the LiDAR and the VESC")
        if self.localization and not self.map:
            raise CommandError("localisation needs a map")
        if self.map and not self.localization:
            raise CommandError("a map is only used with localisation")


def launch_args(flags: StackFlags, container_map: str = "") -> list[str]:
    flags.validate()
    args = [f"lidar:={'true' if flags.lidar else 'false'}"]
    args.append(f"vesc:={'true' if flags.vesc else 'false'}")
    if flags.mapping:
        args.append("mapping:=true")
    if flags.localization:
        args.append("localization:=true")
        args.append(f"map:={container_map}")
    return args


def rtprio_ulimit(repo_dir: Path) -> int:
    """`rt.rtprio_ulimit` of repo_dir/config/scheduling.yaml (brief 52), through the repo's own
    loader (config/scheduling.py), so the number and its checks have one home. A missing or bad
    file refuses the stack start: the flag is always added, and a stack that cannot say what it
    grants does not start."""
    path = repo_dir / "config" / "scheduling.py"
    spec = importlib.util.spec_from_file_location("racer_scheduling_config_agent", path)
    if spec is None or spec.loader is None or not path.is_file():
        raise CommandError(f"cannot load {path}: config/scheduling.py is missing")
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        return int(module.load(repo_dir / "config" / "scheduling.yaml").rtprio_ulimit)
    except (OSError, ValueError) as exc:  # SchedulingConfigError is a ValueError
        raise CommandError(f"config/scheduling.yaml refused: {exc}") from exc


def stack_run_argv(
    host: HostInfo,
    repo_dir: Path,
    image: str,
    container: str,
    flags: StackFlags,
    container_map: str = "",
) -> list[str]:
    """`docker run -d --name car-stack ...`: the runbook's stack command, flag for flag."""
    args = launch_args(flags, container_map)
    gpio = host.group_id("gpio")
    dialout = host.group_id("dialout")
    argv = [
        "docker",
        "run",
        "-d",
        "--name",
        container,
        "--network",
        "host",
        "--user",
        f"{host.uid}:{host.gid}",
        # brief 52: lets the unprivileged user ask for SCHED_FIFO up to this priority and nothing
        # else (no capability). Inert unless a launch is started with rt_sched:=on.
        "--ulimit",
        f"rtprio={rtprio_ulimit(repo_dir)}",
    ]
    if gpio is not None:
        argv += ["--group-add", str(gpio)]
    if dialout is not None:
        argv += ["--group-add", str(dialout)]
    if flags.lidar:
        argv += ["--device", LIDAR_DEVICE]
    if flags.vesc:
        argv += ["--device", VESC_DEVICE]
    argv += ["-e", "HOME=/tmp"]
    for path in PWM_SYSFS:
        argv += ["-v", f"{path}:{path}"]
    argv += [
        "-v",
        f"{repo_dir}:/workspace",
        "-w",
        "/workspace/ros_ws",
        image,
        "bash",
        "-lc",
        "source /opt/ros/humble/setup.bash && source install/setup.bash && "
        "exec ros2 launch racer_bringup car_teleop.launch.py " + " ".join(args),
    ]
    return argv


def camera_run_argv(
    host: HostInfo,
    repo_dir: Path,
    image: str,
    container: str,
    usb_device: str | None,
    record_streams: bool = True,
    lap_record_rate_hz: float | None = None,
    usb_fps: int | None = None,
    csi: bool = True,
) -> list[str]:
    """`docker run -d --name car-camera --runtime nvidia ...`: docker/car/README.md "Cameras".

    `record_streams=False` passes cameras.launch.py's own `record_streams:=false`: no
    camera_record_node, so no /camera/<name>/record/compressed for the stack's recorder to take.
    `lap_record_rate_hz` is passed as cameras.launch.py's own `lap_record_rate_hz:=` (the lap
    counter's camera records at that rate, so the bag can be replayed by the counter); None leaves
    the launch's default. It is ignored with `record_streams=False`.
    `usb_fps` and `csi` are cameras.launch.py's own `usb_fps:=` and `csi:=` (the stall analysis
    of 2026-11: both cameras at 720p60 with CPU JPEG starve the control loop). None and True leave
    the launch's defaults (60 fps, CSI on), so the default command is unchanged.
    The live full-rate topics are unchanged, and so is the stack's bag (LiDAR, drive, telemetry,
    rail voltage), which this never touches (CLAUDE.md invariant 5).
    """
    argv = [
        "docker",
        "run",
        "-d",
        "--name",
        container,
        "--network",
        "host",
        "--runtime",
        "nvidia",
        "--user",
        f"{host.uid}:{host.gid}",
    ]
    video = host.group_id("video")
    if video is not None:
        argv += ["--group-add", str(video)]
    argv += [
        "-e",
        "HOME=/tmp",
        "-e",
        f"FASTRTPS_DEFAULT_PROFILES_FILE={FASTDDS_UDP_ONLY}",
        "-v",
        "/tmp/argus_socket:/tmp/argus_socket",
    ]
    launch = "ros2 launch racer_bringup cameras.launch.py"
    if usb_device:
        if not re.fullmatch(r"/dev/video\d{1,3}", usb_device):
            raise CommandError(f"not a video device: {usb_device!r}")
        argv += ["--device", usb_device]
        launch += f" usb_device:={usb_device}"
    if usb_fps is not None:
        if isinstance(usb_fps, bool) or not isinstance(usb_fps, int) or not (5 <= usb_fps <= 60):
            raise CommandError("usb camera fps must be a whole number from 5 to 60")
        launch += f" usb_fps:={usb_fps}"
    if not csi:
        launch += " csi:=false"
    if not record_streams:
        launch += " record_streams:=false"
    elif lap_record_rate_hz is not None:
        if not _is_number(lap_record_rate_hz) or not (0.0 < float(lap_record_rate_hz) <= 30.0):
            raise CommandError("lap record rate must be between 0 and 30 Hz")
        launch += f" lap_record_rate_hz:={float(lap_record_rate_hz):.1f}"
    argv += [
        "-v",
        f"{repo_dir}:/workspace",
        "-w",
        "/workspace/ros_ws",
        image,
        "bash",
        "-lc",
        f"source /opt/ros/humble/setup.bash && source install/setup.bash && exec {launch}",
    ]
    return argv


def perception_run_argv(
    host: HostInfo,
    repo_dir: Path,
    cache_dir: Path,
    image: str,
    container: str,
    mode: str = "pose",
    device: str = "cuda",
) -> list[str]:
    """`docker run -d --name car-perception --runtime nvidia ...` for perception.launch.py.

    The same flags as the camera container (docs/notes/perception-2026-10-23.md "Running it"):
    host network, the NVIDIA runtime, the UDP-only DDS profile, the repo at /workspace, and a
    weights cache volume. No device is passed through: it reads the camera topic, not the camera.
    It never goes in car-stack and publishes nothing the command path reads.
    """
    if mode not in PERCEPTION_MODES:
        raise CommandError(f"perception mode must be one of {list(PERCEPTION_MODES)}")
    if device not in PERCEPTION_DEVICES:
        raise CommandError(f"perception device must be one of {list(PERCEPTION_DEVICES)}")
    launch = f"ros2 launch racer_perception perception.launch.py mode:={mode} device:={device}"
    return [
        "docker",
        "run",
        "-d",
        "--name",
        container,
        "--network",
        "host",
        "--runtime",
        "nvidia",
        "--user",
        f"{host.uid}:{host.gid}",
        "-e",
        "HOME=/tmp",
        "-e",
        f"FASTRTPS_DEFAULT_PROFILES_FILE={FASTDDS_UDP_ONLY}",
        "-v",
        f"{cache_dir}:{PERCEPTION_CACHE_IN_CONTAINER}",
        "-v",
        f"{repo_dir}:/workspace",
        "-w",
        "/workspace/ros_ws",
        image,
        "bash",
        "-lc",
        f"source /opt/ros/humble/setup.bash && source install/setup.bash && exec {launch}",
    ]


# -- inside the stack container ------------------------------------------------------------


def exec_bash(container: str, script: str, login: bool = False) -> list[str]:
    return ["docker", "exec", container, "bash", "-lc" if login else "-c", script]


def drive_launch_script(mode: str, ros_cmd: str) -> str:
    """The script `docker exec -d` runs: record pid and mode, log output, exec the launch.

    `exec` keeps the pid, so the pid file names the ros2 process itself and a SIGINT sent to it
    shuts the launch down the way Ctrl-C does (the runbook's "Stopping" section: not SIGTERM).
    """
    return (
        f"echo $$ > {DRIVE_PID_FILE}; echo {_quoted_ok(mode)} > {DRIVE_MODE_FILE}; "
        f"{ROS_SOURCE} && exec {ros_cmd} > {DRIVE_LOG_FILE} 2>&1"
    )


def _inside_repo(path: str, what: str) -> str:
    if not path.startswith("/workspace/") or ".." in path:
        raise CommandError(f"{what} must be a file inside the repo")
    return path


def ros_cmd_for(
    mode: str,
    profile: str = "",
    raceline_container_path: str = "",
    pose_frame: str = "map",
    policy_container_path: str = "",
    pnp_perception_container_path: str = "",
    pnp_dynamics_container_path: str = "",
    pnp_backend: str = "net",
    pnp_v_max_mps: float = PNP_DEFAULT_SPEED_MPS,
    pnp_params_container_path: str = "",
    pnp_lap: PnpLap | None = None,
    pnp_launch: dict[str, tuple[str, ...] | None] | None = None,
    pnp_dynamics_name: str = "",
    pnp_dynamics_v_max_mps: float | None = None,
    max_speed_mps: float | None = None,
    min_speed_mps: float | None = None,
    a_lat_max_mps2: float | None = None,
    side_cap_min_speed_mps: float | None = None,
) -> str:
    """The ros2 command for a driving mode. Raises CommandError for anything off the lists."""
    if mode == "gap_follow":
        if profile not in GAP_FOLLOW_PROFILES:
            raise CommandError(f"gap_follow profile must be one of {list(GAP_FOLLOW_PROFILES)}")
        speed_arg = ""
        if max_speed_mps is not None:
            if isinstance(max_speed_mps, bool) or not isinstance(max_speed_mps, (int, float)):
                raise CommandError("gap follow max speed must be a number")
            speed_arg = f" max_speed_mps:={float(max_speed_mps):.2f}"
        if min_speed_mps is not None:
            if isinstance(min_speed_mps, bool) or not isinstance(min_speed_mps, (int, float)):
                raise CommandError("gap follow min speed must be a number")
            speed_arg += f" min_speed_mps:={float(min_speed_mps):.2f}"
        for name, value in (
            ("a_lat_max_mps2", a_lat_max_mps2),
            ("side_cap_min_speed_mps", side_cap_min_speed_mps),
        ):
            if value is not None:
                if isinstance(value, bool) or not isinstance(value, (int, float)):
                    raise CommandError(f"gap follow {name} must be a number")
                speed_arg += f" {name}:={float(value):.2f}"
        return f"ros2 launch racer_control gap_follow.launch.py profile:={profile}{speed_arg}"
    if mode == "wall_follow":
        return "ros2 launch racer_control wall_follow.launch.py"
    if mode == "park":
        if profile not in PARK_PROFILES:
            raise CommandError(f"park profile must be one of {list(PARK_PROFILES)}")
        return f"ros2 launch racer_control park.launch.py profile:={profile}"
    if mode == "tracker":
        if not raceline_container_path.startswith("/workspace/") or ".." in raceline_container_path:
            raise CommandError("raceline must be a file inside the repo")
        # tracker.launch.py only forwards raceline_path, and pose_frame:=map is what makes the
        # tracker read the localised pose, so this runs the node directly (no launch edit).
        return (
            "ros2 run racer_control tracker_node --ros-args "
            f"-p raceline_path:={_quoted_ok(raceline_container_path)} "
            f"-p pose_frame:={_quoted_ok(pose_frame)}"
        )
    if mode == "ml_policy":
        # policy.launch.py starts the tracker in handoff mode and policy_node, which refuses to
        # start on any contract mismatch; this only builds the command from checked paths.
        policy = _inside_repo(policy_container_path, "policy directory")
        line = _inside_repo(raceline_container_path, "raceline")
        return (
            "ros2 launch racer_bringup policy.launch.py "
            f"policy_dir:={_quoted_ok(policy)} raceline:={_quoted_ok(line)} "
            f"pose_frame:={_quoted_ok(pose_frame)}"
        )
    if mode == "pnp":
        return _pnp_cmd(
            pnp_perception_container_path,
            pnp_dynamics_container_path,
            pnp_backend,
            pnp_v_max_mps,
            pnp_params_container_path,
            pnp_lap or PnpLap(),
            pnp_launch,
            pnp_dynamics_name,
            pnp_dynamics_v_max_mps,
        )
    raise CommandError(f"unknown driving mode {mode!r}")


def _pnp_bundle(path: str, what: str) -> str:
    """A bundle directory directly under /workspace/data/pnp/models/, shell-safe."""
    if not isinstance(path, str):
        raise CommandError(f"{what} must be a directory under {PNP_MODELS_IN_CONTAINER}")
    path = _inside_repo(path, what)
    name = path[len(PNP_MODELS_IN_CONTAINER) :] if path.startswith(PNP_MODELS_IN_CONTAINER) else ""
    if not NAME_RE.match(name):
        raise CommandError(f"{what} must be a directory under {PNP_MODELS_IN_CONTAINER}")
    return _quoted_ok(path)


def _pnp_params(path: str) -> str:
    """A planner parameter file directly under /workspace/data/pnp/, a plain *.yaml name."""
    if not isinstance(path, str):
        raise CommandError("planner params file must be a *.yaml name")
    path = _inside_repo(path, "planner params file")
    name = path[len(PNP_PARAMS_IN_CONTAINER) :] if path.startswith(PNP_PARAMS_IN_CONTAINER) else ""
    if not name.endswith(".yaml") or not NAME_RE.match(name):
        raise CommandError(
            f"planner params file must be a *.yaml directly under {PNP_PARAMS_IN_CONTAINER}"
        )
    return _quoted_ok(path)


@dataclass(frozen=True)
class PnpLap:
    """The lap learning part of a PnP request, as received (not yet checked). The defaults are
    today's command: nothing here is sent while it is at its default."""

    v_lap1_mps: object = None
    lap_memory: object = False
    lap_mode: object = "v0"
    lap_source: object = "start_scan"
    lap_counter: object = True
    require_lap_counter: object = False
    shadow_container_path: object = ""
    # Owner decision 21: 0.0 and 0.0 is the registered band (nothing sent).
    length_ratio_min: object = 0.0
    length_ratio_max: object = 0.0
    # lap_rate_hz of the camera lap counter pnp.launch.py starts; 0.0: the launch default.
    rate_hz: object = 0.0
    # Prototype switches (owner decision 29), all default off: nothing is sent at the default.
    dv1_variant: object = "registered"
    dynamics_fast_mlp: object = False
    dynamics_mlp_float32: object = False
    driving_reference: object = False
    dynamics_adaptation: object = False
    rt_sched: object = False
    # PLAN_PNP P3: true sends recovery_enabled:=false (the planner never reverses).
    recovery_off: object = False
    # PLAN_PNP P4: the lap memory's cap step per clean lap (D v0); None: not sent.
    v_cap_step_mps: object = None
    # PLAN_PNP2 P9: a learned first-lap terminal value bundle (terminal_bundle); "": not sent.
    terminal_container_path: object = ""


def parse_launch_declarations(text: str) -> dict[str, tuple[str, ...] | None]:
    """The `DeclareLaunchArgument` calls of a launch file: name -> its choices (None when it
    declares none). Read with `ast`, never imported or run. A `choices=` that is a list or tuple
    of strings, or `list(NAME)` / `tuple(NAME)` / `NAME` of a module-level tuple of strings, is
    understood; anything else counts as no choices (so nothing is allowed through it)."""
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return {}
    consts: dict[str, tuple[str, ...]] = {}
    names: dict[str, str] = {}  # module-level NAME = "text", for `DeclareLaunchArgument(NAME, ...)`
    for node in tree.body:
        if isinstance(node, (ast.Assign, ast.AnnAssign)):
            value = node.value
            target = node.targets[0] if isinstance(node, ast.Assign) else node.target
            if isinstance(target, ast.Name) and value is not None:
                if isinstance(value, ast.Constant) and isinstance(value.value, str):
                    names[target.id] = value.value
                strings = _string_seq(value, consts)
                if strings is None and isinstance(value, ast.Dict):
                    # list(NAME) of a dict is its keys
                    keys = value.keys
                    if all(isinstance(k, ast.Constant) and isinstance(k.value, str) for k in keys):
                        strings = tuple(k.value for k in keys)  # type: ignore[union-attr]
                if strings is not None:
                    consts[target.id] = strings
    out: dict[str, tuple[str, ...] | None] = {}
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and _call_name(node) == "DeclareLaunchArgument"):
            continue
        if not node.args:
            continue
        first = node.args[0]
        if isinstance(first, ast.Constant):
            name = first.value
        elif isinstance(first, ast.Name):
            name = names.get(first.id)
        else:
            continue
        if not isinstance(name, str):
            continue
        choices: tuple[str, ...] | None = None
        for kw in node.keywords:
            if kw.arg == "choices":
                choices = _string_seq(kw.value, consts)
        out[name] = choices
    return out


def _call_name(node: ast.Call) -> str:
    f = node.func
    return f.id if isinstance(f, ast.Name) else f.attr if isinstance(f, ast.Attribute) else ""


def _string_seq(node: ast.AST, consts: dict[str, tuple[str, ...]]) -> tuple[str, ...] | None:
    if isinstance(node, (ast.List, ast.Tuple)):
        if all(isinstance(e, ast.Constant) and isinstance(e.value, str) for e in node.elts):
            return tuple(e.value for e in node.elts)  # type: ignore[attr-defined]
        return None
    if isinstance(node, ast.Name):
        return consts.get(node.id)
    if isinstance(node, ast.Call) and _call_name(node) in ("list", "tuple") and len(node.args) == 1:
        return _string_seq(node.args[0], consts)
    return None


#: pnp.launch.py v_cap_step_mps range (PLAN_PNP P4), m/s.
PNP_CAP_STEP_RANGE = (0.01, 1.0)


def _is_number(v: object) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _pnp_lap_args(
    lap: PnpLap,
    driving_bundle: str,
    v_max_mps: float,
    launch: dict[str, tuple[str, ...] | None] | None,
) -> str:
    """The lap learning launch arguments, each checked against a closed set or a range and
    formatted here. Values at their default are left out, so a default request is today's
    command. `launch` is `parse_launch_declarations` of pnp.launch.py: with it, an argument or a
    choice the file does not declare is refused as not available in this build."""
    for name, value in (
        ("pnp_lap_memory", lap.lap_memory),
        ("pnp_lap_counter", lap.lap_counter),
        ("pnp_require_lap_counter", lap.require_lap_counter),
    ):
        if not isinstance(value, bool):
            raise CommandError(f"{name} must be true or false")
    if lap.v_lap1_mps is not None and not _is_number(lap.v_lap1_mps):
        raise CommandError("pnp lap 1 cap must be a number")
    if lap.v_cap_step_mps is not None and not _is_number(lap.v_cap_step_mps):
        raise CommandError("pnp cap step must be a number")
    if not isinstance(lap.lap_mode, str) or lap.lap_mode not in PNP_LAP_MODES:
        raise CommandError(f"pnp lap mode must be one of {list(PNP_LAP_MODES)}")
    if not isinstance(lap.lap_source, str) or lap.lap_source not in PNP_LAP_SOURCES:
        raise CommandError(f"pnp lap source must be one of {list(PNP_LAP_SOURCES)}")
    if not isinstance(lap.shadow_container_path, str):
        raise CommandError("pnp shadow perception bundle must be a bundle name")
    if not isinstance(lap.terminal_container_path, str):
        raise CommandError("pnp terminal value bundle must be a bundle name")
    ratios = (lap.length_ratio_min, lap.length_ratio_max)
    if not all(_is_number(r) for r in ratios):
        raise CommandError("pnp lap length ratios must be numbers")
    r_lo, r_hi = float(lap.length_ratio_min), float(lap.length_ratio_max)  # type: ignore[arg-type]
    ratio_on = (r_lo, r_hi) != (0.0, 0.0)
    if ratio_on:
        if not (0.0 < r_lo < 1.0 < r_hi < 2.0):
            raise CommandError("pnp lap length ratios must be 0 < min < 1 < max < 2")
        if lap.lap_source != "camera":
            raise CommandError("pnp lap length ratios apply to lap source camera only")

    for name, value in (
        ("pnp_dynamics_fast_mlp", lap.dynamics_fast_mlp),
        ("pnp_dynamics_mlp_float32", lap.dynamics_mlp_float32),
        ("pnp_driving_reference", lap.driving_reference),
        ("pnp_dynamics_adaptation", lap.dynamics_adaptation),
        ("pnp_rt_sched", lap.rt_sched),
        ("pnp_recovery_off", lap.recovery_off),
    ):
        if not isinstance(value, bool):
            raise CommandError(f"{name} must be true or false")
    if not isinstance(lap.dv1_variant, str) or lap.dv1_variant not in PNP_DV1_VARIANTS:
        raise CommandError(f"pnp D v1 variant must be one of {list(PNP_DV1_VARIANTS)}")
    if lap.dv1_variant != "registered" and lap.lap_mode != "v1":
        raise CommandError("pnp D v1 variant needs lap mode v1")

    if not _is_number(lap.rate_hz) or not (0.0 <= float(lap.rate_hz) <= 30.0):  # type: ignore[arg-type]
        raise CommandError("pnp lap counter rate must be a number from 0 to 30 Hz")
    rate_hz = float(lap.rate_hz)  # type: ignore[arg-type]
    if rate_hz and not lap.lap_counter:
        raise CommandError("pnp lap counter rate needs the lap counter on")

    mode = lap.lap_mode
    observe = mode == "observe"
    if mode != "v0" and not lap.lap_memory and not observe:
        raise CommandError(f"pnp lap mode {mode} needs lap memory on")
    if mode == "v1" and lap.lap_source not in ("start_scan", "camera"):
        raise CommandError("pnp lap mode v1 needs lap source start_scan or camera")
    memory = bool(lap.lap_memory) or observe
    if lap.v_lap1_mps is not None:
        if not memory:
            raise CommandError("pnp lap 1 cap needs lap memory on or lap mode observe")
        low, high = PNP_SPEED_RANGE
        if not (low <= float(lap.v_lap1_mps) <= high):
            raise CommandError(f"pnp lap 1 cap must be between {low} and {high} m/s")
        if float(lap.v_lap1_mps) > float(v_max_mps):
            raise CommandError("pnp lap 1 cap cannot exceed the speed cap")
    if lap.v_cap_step_mps is not None:
        # only read by the lap node, so harmless (and sent as asked) with lap memory off
        low, high = PNP_CAP_STEP_RANGE
        if not (low <= float(lap.v_cap_step_mps) <= high):  # type: ignore[arg-type]
            raise CommandError(f"pnp cap step must be between {low} and {high} m/s")
    if lap.require_lap_counter and not lap.lap_counter:
        raise CommandError("require lap counter needs the lap counter on")

    shadow = ""
    if lap.shadow_container_path:
        shadow = _pnp_bundle(str(lap.shadow_container_path), "shadow perception bundle")
        if driving_bundle and shadow == driving_bundle:
            raise CommandError("the shadow perception bundle cannot be the driving one")
    terminal = ""
    if lap.terminal_container_path:
        terminal = _pnp_bundle(str(lap.terminal_container_path), "terminal value bundle")

    used: list[tuple[str, str, str | None]] = []  # launch argument, value, choice to check
    if lap.v_lap1_mps is not None:
        used.append(("v_lap1_mps", f"{float(lap.v_lap1_mps):.2f}", None))
    if lap.v_cap_step_mps is not None:
        used.append(("v_cap_step_mps", f"{float(lap.v_cap_step_mps):.2f}", None))  # type: ignore[arg-type]
    if memory:
        used.append(("lap_memory", "true", None))
    if mode != "v0":
        used.append(("lap_mode", mode, mode))
    if lap.lap_source != "start_scan":
        used.append(("lap_source", str(lap.lap_source), str(lap.lap_source)))
    if not lap.lap_counter:
        used.append(("lap_counter", "false", None))
    if lap.require_lap_counter:
        used.append(("require_lap_counter", "true", None))
    if shadow:
        used.append(("shadow_perception_bundle", shadow, None))
    if rate_hz:
        used.append(("lap_rate_hz", f"{rate_hz:g}", None))
    if lap.dv1_variant != "registered":
        used.append(("dv1_variant", str(lap.dv1_variant), str(lap.dv1_variant)))
    if lap.dynamics_fast_mlp:
        used.append(("dynamics_fast_mlp", "true", None))
    if lap.dynamics_mlp_float32:
        used.append(("dynamics_mlp_float32", "true", None))
    if lap.driving_reference:
        used.append(("driving_reference", "true", None))
    if lap.dynamics_adaptation:
        used.append(("dynamics_adaptation", "true", None))
    if lap.rt_sched:
        used.append(("rt_sched", "on", "on"))
    if lap.recovery_off:
        used.append(("recovery_enabled", "false", "false"))
    if ratio_on:
        used.append(("lap_length_ratio_min", f"{r_lo:.2f}", None))
        used.append(("lap_length_ratio_max", f"{r_hi:.2f}", None))
    if terminal:
        used.append(("terminal_bundle", terminal, None))
    if launch is not None:
        for arg, _value, choice in used:
            if arg not in launch or (choice is not None and choice not in (launch[arg] or ())):
                label = f"{arg}={choice}" if choice is not None else arg
                raise CommandError(f"{label} is not available in this build")
    return "".join(f" {arg}:={value}" for arg, value, _ in used)


def check_pnp_lap(lap: PnpLap, driving_bundle: str, v_max_mps: float) -> None:
    """Raise CommandError when the lap learning choices break a rule (used to check saved
    settings, which are only defaults: every drive start is checked again)."""
    _pnp_lap_args(lap, driving_bundle, v_max_mps, None)


def check_pnp_validity(v_max_mps: float, dynamics_name: str, validity_v_max: float | None) -> None:
    """Refuse a speed cap above the dynamics bundle's io.validity.v_max_mps: mppi_planner_node
    refuses it (ValidityExceeded) and the whole launch exits, so the car would never move. The cap
    is compared as it is sent (two decimals). None means the agent read no validity from the
    manifest; the planner then refuses the bundle itself."""
    if validity_v_max is None:
        return
    if round(float(v_max_mps), 2) > validity_v_max:
        name = dynamics_name or "the dynamics bundle"
        raise CommandError(
            f"speed cap {float(v_max_mps):.2f} m/s is too fast for {name}: "
            f"max {validity_v_max:g} m/s (the bundle's validity range)"
        )


def _pnp_cmd(
    perception: str,
    dynamics: str,
    backend: str,
    v_max_mps: float,
    params_file: str = "",
    lap: PnpLap | None = None,
    launch: dict[str, tuple[str, ...] | None] | None = None,
    dynamics_name: str = "",
    dynamics_v_max_mps: float | None = None,
) -> str:
    """`ros2 launch racer_bringup pnp.launch.py ...` from checked bundle paths, a fixed backend
    and a speed cap formatted here. The nodes refuse any bundle that does not match this car;
    this only keeps the command inside the whitelist. The launch also refuses to start without
    a recorder, so a drive that is not logged cannot be started from the app either."""
    if backend not in PNP_BACKENDS:
        raise CommandError(f"pnp backend must be one of {list(PNP_BACKENDS)}")
    if isinstance(v_max_mps, bool) or not isinstance(v_max_mps, (int, float)):
        raise CommandError("pnp speed cap must be a number")
    low, high = PNP_SPEED_RANGE
    if not (low <= float(v_max_mps) <= high):
        raise CommandError(f"pnp speed cap must be between {low} and {high} m/s")
    check_pnp_validity(v_max_mps, dynamics_name, dynamics_v_max_mps)
    dynamics_arg = _pnp_bundle(dynamics, "dynamics bundle")
    if backend == "net":
        driving = _pnp_bundle(perception, "perception bundle")
        perception_arg = f"perception_bundle:={driving} "
    else:
        driving = ""
        perception_arg = ""
    params_arg = f" params_file:={_pnp_params(params_file)}" if params_file else ""
    lap_args = _pnp_lap_args(lap or PnpLap(), driving, v_max_mps, launch)
    return (
        "ros2 launch racer_bringup pnp.launch.py "
        f"{perception_arg}dynamics_bundle:={dynamics_arg} "
        f"backend:={backend} v_max_mps:={float(v_max_mps):.2f}{params_arg}{lap_args}"
    )


def spiderbot_cmd(
    patrol_container_path: str,
    rule: str = "arms_raised",
    speed_mps: float = SPIDERBOT_DEFAULT_SPEED_MPS,
) -> str:
    """`ros2 launch racer_apps spiderbot.launch.py ...`: patrol, rule and speed from closed sets.

    The patrol is a file the agent found itself under data/patrols (the caller passes its
    container path); the rule is one of SPIDERBOT_RULES; the speed is a number inside
    SPIDERBOT_SPEED_RANGE formatted here, never passed through as text. The launch file
    enforces its own ceiling and the vehicle_params limits on top.
    """
    if not patrol_container_path.startswith("/workspace/") or ".." in patrol_container_path:
        raise CommandError("the patrol must be a file inside the repo")
    if rule not in SPIDERBOT_RULES:
        raise CommandError(f"spiderbot rule must be one of {list(SPIDERBOT_RULES)}")
    if isinstance(speed_mps, bool) or not isinstance(speed_mps, (int, float)):
        raise CommandError("patrol speed must be a number")
    low, high = SPIDERBOT_SPEED_RANGE
    if not (low <= float(speed_mps) <= high):
        raise CommandError(f"patrol speed must be between {low} and {high} m/s")
    return (
        "ros2 launch racer_apps spiderbot.launch.py "
        f"patrol:={_quoted_ok(patrol_container_path)} rule:={rule} "
        f"speed_mps:={float(speed_mps):.2f} output_dir:={SPIDERBOT_OUTPUT_IN_CONTAINER}"
    )


#: Prints the pid and then the mode of the drive the app started, and exits 0 when it is alive;
#: exits 1 when there is none.
DRIVE_STATUS_SCRIPT = (
    f'p=$(cat {DRIVE_PID_FILE} 2>/dev/null) && [ -n "$p" ] && '
    f"grep -aq ros2 /proc/$p/cmdline 2>/dev/null && echo $p && cat {DRIVE_MODE_FILE}"
)


def drive_signal_script(signal: str) -> str:
    if signal not in ("INT", "TERM", "KILL"):
        raise CommandError("bad signal")
    # The children first, then the ros2 process: `ros2 run` (the tracker) does not pass a signal
    # on to the node it started, so killing only the ros2 process left the node driving
    # (2026-11-13). A terminal Ctrl-C reaches the whole process group; this does the same for the
    # one level a ros2 command has. `ros2 launch` nodes get it twice, as with Ctrl-C.
    return (
        f'p=$(cat {DRIVE_PID_FILE} 2>/dev/null) && [ -n "$p" ] && '
        f"grep -aq ros2 /proc/$p/cmdline 2>/dev/null && "
        f"{{ pkill -{signal} -P $p; kill -{signal} $p; }}"
    )


#: Driving launches the agent recognises by their command line, wherever they were started from
#: (the app, or `docker exec ... ros2 launch` in a terminal). Launch file name -> mode.
DRIVE_LAUNCH_FILES = {
    "gap_follow.launch.py": "gap_follow",
    "wall_follow.launch.py": "wall_follow",
    "track_follow.launch.py": "track_follow",
    "tracker.launch.py": "tracker",
    "park.launch.py": "park",
    "pnp.launch.py": "pnp",
    "policy.launch.py": "ml_policy",
    "spiderbot.launch.py": "spiderbot",
}
#: `ros2 run <pkg> <executable>` forms of the same drivers.
DRIVE_RUN_EXECUTABLES = {
    "gap_follow_node": "gap_follow",
    "wall_follow_node": "wall_follow",
    "tracker_node": "tracker",
    "park_node": "park",
    "mppi_planner_node": "pnp",
    "policy_node": "ml_policy",
    "spiderbot_node": "spiderbot",
}
_FIELD_SEP = "\x1f"

#: Prints `PID<space>argv0<US>argv1...` for every process in the container whose command line
#: mentions ros2, read from /proc: no `ps` needed in the image, and the pids are the container's
#: own, which is what a `kill` run inside it needs (`docker top` shows host pids).
DRIVE_SCAN_SCRIPT = (
    r"for d in /proc/[0-9]*; do a=$(tr '\0' '\037' 2>/dev/null < $d/cmdline); "
    r'case "$a" in *ros2*) echo "${d#/proc/} $a";; esac; done'
)


@dataclass(frozen=True)
class DriveProcess:
    pid: int
    mode: str
    command: str


def parse_drive_processes(scan_output: str) -> list[DriveProcess]:
    """The driving launches in the output of DRIVE_SCAN_SCRIPT.

    A line counts only when the process itself is `ros2 launch` or `ros2 run` (argv[0] or argv[1]
    is the ros2 script, as in `python3 /opt/ros/humble/bin/ros2 launch ...`) and it names a
    launch file or executable from the tables above. A `bash -c "ros2 launch ..."` wrapper is one
    single argument and never matches, and neither does the stack's own car_teleop launch.
    """
    found: list[DriveProcess] = []
    for line in scan_output.splitlines():
        pid_text, _, rest = line.partition(" ")
        if not pid_text.isdigit():
            continue
        argv = rest.split(_FIELD_SEP)
        idx = next(
            (i for i in (0, 1) if i < len(argv) and argv[i].rsplit("/", 1)[-1] == "ros2"), None
        )
        if idx is None or idx + 1 >= len(argv):
            continue
        verb, tail = argv[idx + 1], argv[idx + 2 :]
        names = [a.rsplit("/", 1)[-1] for a in tail if ":=" not in a and not a.startswith("-")]
        table = DRIVE_LAUNCH_FILES if verb == "launch" else DRIVE_RUN_EXECUTABLES
        mode = (
            next((table[n] for n in names if n in table), None)
            if verb in ("launch", "run")
            else None
        )
        if mode:
            found.append(DriveProcess(int(pid_text), mode, " ".join(argv[idx:])[:300]))
    return found


def drive_pids_signal_script(pids: Sequence[int], signal: str) -> str:
    """Send `signal` to these container pids, each only if it is still a ros2 process."""
    if signal not in ("INT", "TERM", "KILL"):
        raise CommandError("bad signal")
    clean = [int(p) for p in pids]
    if not clean or any(p <= 1 for p in clean):
        raise CommandError("bad pid list")
    pid_list = " ".join(str(p) for p in clean)
    return (
        f"for p in {pid_list}; do "
        f"grep -aq ros2 /proc/$p/cmdline 2>/dev/null && "
        f"{{ pkill -{signal} -P $p; kill -{signal} $p; }}; done"
    )


#: `docker system` housekeeping the Data tab offers behind a confirm. `image prune -f` removes only
#: dangling (untagged) images, never car:local or car:perception or an image a container uses;
#: `builder prune -f` drops the build cache. Neither touches a bag, a volume or a container.
CLEANUP_ARGVS: tuple[tuple[str, ...], ...] = (
    ("docker", "image", "prune", "-f"),
    ("docker", "builder", "prune", "-f"),
)


def park_service_script(service: str) -> str:
    if service not in PARK_SERVICES.values():
        raise CommandError("unknown park service")
    return f'{ROS_SOURCE} && ros2 service call {service} std_srvs/srv/Trigger "{{}}"'


def save_map_script(container_base: str) -> str:
    return (
        f"{ROS_SOURCE} && mkdir -p {_quoted_ok(str(Path(container_base).parent))} && "
        "ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "
        f'"{{name: {{data: {_quoted_ok(container_base)}}}}}"'
    )


def recorder_check_argv(container: str) -> list[str]:
    """`docker top` lists the container's processes from the host, no exec needed."""
    # Newer docker refuses a ps format without a pid column.
    return ["docker", "top", container, "-eo", "pid,args"]


#: Signals only the bag recorder inside the stack container. `[r]os2` keeps the pattern from
#: matching this shell's own command line. The recorder is `ros2 bag record` (a python process).
RECORDER_SIGINT_SCRIPT = "pkill -INT -f '[r]os2 bag record'"


def recorder_running(top_output: str) -> bool:
    return any("bag record" in line for line in top_output.splitlines())


def parse_launch_flags(cmd_json_text: str) -> dict[str, str]:
    """Read lidar:=true style arguments back out of `docker inspect ... .Config.Cmd`."""
    return dict(re.findall(r"\b([a-z_]+):=([^\s\"'\\]+)", cmd_json_text))


def tail_argv(container: str, lines: int = 60) -> Sequence[str]:
    return exec_bash(container, f"tail -n {int(lines)} {DRIVE_LOG_FILE} 2>/dev/null")
