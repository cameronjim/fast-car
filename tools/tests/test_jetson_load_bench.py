"""tools/jetson_load_bench.sh (PLAN_PNP P1, PLAN_PNP2 P2): the command it runs in the stack container and the
verdict it prints, with a fake `docker` (DOCKER=...) that records its arguments."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "jetson_load_bench.sh"

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


K6_OUT = " --mppi-param w_gate_barrier=10.0 --mppi-param gate_barrier_predicted=true"


def _fake_docker(
    tmp_path: Path, running: str = "true", bench_exit: int = 0, nodes: str = ""
) -> Path:
    log = tmp_path / "calls.log"
    fake = tmp_path / "docker"
    listed = "/rosbag2_recorder\\n/sllidar_node\\n" + nodes
    fake.write_text(
        "#!/usr/bin/env bash\n"
        f'printf "%s\\n" "$*" >> "{log}"\n'
        'if [ "$1" = inspect ]; then echo ' + running + "; exit 0; fi\n"
        'case "$*" in\n'
        f'  *"node list"*) printf "{listed}"; exit 0 ;;\n'
        f'  *DV1_VARIANTS*) printf -- "{K6_OUT}"; exit 0 ;;\n'
        f'  *mppi_bench*) echo "solve ms: p99 6.8"; exit {bench_exit} ;;\n'
        "esac\n"
    )
    fake.chmod(0o755)
    return fake


def _run(tmp_path: Path, *args: str, **fake: object) -> subprocess.CompletedProcess:
    env = {**os.environ, "DOCKER": str(_fake_docker(tmp_path, **fake))}  # type: ignore[arg-type]
    return subprocess.run(
        ["bash", str(SCRIPT), *args], env=env, capture_output=True, text=True, check=False
    )


def _bench_calls(tmp_path: Path) -> list[str]:
    return [c for c in (tmp_path / "calls.log").read_text().splitlines() if "mppi_bench" in c]


def test_the_default_measures_the_drive_rt_duty_cycled_k6_prototype(tmp_path: Path) -> None:
    # PLAN_PNP2 P2: FIFO 40, one solve per 20 ms, the prototype bundle and MLP, K6 parameters
    # from the launch file, three repeats of 3000, no synthetic load
    r = _run(tmp_path)
    assert r.returncode == 0, r.stderr
    assert "VERDICT: PASS" in r.stdout
    bench = _bench_calls(tmp_path)
    assert len(bench) == 3
    for i, b in enumerate(bench, 1):
        assert b.startswith("exec car-stack bash -lc ")
        assert (
            "chrt -f 40 ros2 run racer_planner mppi_bench --bundle "
            "'/workspace/data/pnp/models/dyn-v0.11-2026-12-01' --samples 512 --solves 3000 "
            "--threads 1 --period-ms 20 --scenes lap --max-over-15 0" in b
        )
        assert f"/repeat-{i}.json'" in b
        assert "--fast-mlp --float32-mlp" + K6_OUT in b
        assert "--background" not in b and "--budget-ms" not in b  # the tool's own 12 ms
    calls = (tmp_path / "calls.log").read_text()
    assert "pnp.launch.py" in calls and "DV1_VARIANTS['K6'][1]" in calls
    assert "sched_rt_runtime_us" in calls and "sha256sum" in calls and "thermal_zone" in calls
    assert "stack: rosbag2_recorder running" in r.stdout
    assert "stack: camera_usb not in the graph" in r.stdout
    assert "OVERLOAD" not in r.stdout


def test_a_running_planner_is_refused(tmp_path: Path) -> None:
    r = _run(tmp_path, nodes="/mppi_planner\\n")
    assert r.returncode == 2 and "VERDICT: ERROR" in r.stdout and "planner is running" in r.stderr
    assert _bench_calls(tmp_path) == []


def test_one_failing_repeat_fails_and_another_code_is_error(tmp_path: Path) -> None:
    r = _run(tmp_path, bench_exit=1)
    assert r.returncode == 1 and "VERDICT: FAIL" in r.stdout
    r = _run(tmp_path, bench_exit=127)
    assert r.returncode == 2 and "VERDICT: ERROR" in r.stdout


def test_the_options_change_the_command(tmp_path: Path) -> None:
    r = _run(
        tmp_path,
        *("--bundle", "/m/dyn-x", "--container", "stack2", "--samples", "1024"),
        *("--solves", "100", "--repeats", "1", "--label", "usb+csi", "--pin", "2,3,4"),
        *("--threads", "3"),
        *("--exact-mlp", "--no-k6", "--no-rt", "--stress", "6"),
    )
    assert r.returncode == 0, r.stderr
    calls = (tmp_path / "calls.log").read_text()
    assert "inspect -f {{.State.Running}} stack2" in calls
    assert "DV1_VARIANTS" not in calls
    (b,) = _bench_calls(tmp_path)
    assert b.startswith("exec stack2 bash -lc ")
    assert (
        "&& ros2 run racer_planner mppi_bench --bundle '/m/dyn-x' --samples 1024 --solves 100 --threads 3"
        in b
    )
    assert "chrt" not in b and "--fast-mlp" not in b and "--mppi-param" not in b
    assert b.endswith("--pin 2,3,4 --background-threads 6")
    assert "-usb+csi/repeat-1.json" in b
    assert "OVERLOAD DIAGNOSTIC (6 busy threads)" in r.stdout


def test_the_old_mlp_flags_are_still_accepted(tmp_path: Path) -> None:
    r = _run(tmp_path, "--repeats", "1", "--fast-mlp", "--float32-mlp")
    assert r.returncode == 0, r.stderr
    (b,) = _bench_calls(tmp_path)
    assert b.count("--fast-mlp") == 1


def test_a_stopped_stack_or_a_bad_argument_is_an_error(tmp_path: Path) -> None:
    r = _run(tmp_path, running="false")
    assert r.returncode == 2 and "VERDICT: ERROR" in r.stdout and "not running" in r.stderr
    assert "mppi_bench" not in (tmp_path / "calls.log").read_text()
    r = _run(tmp_path, "--nope")
    assert r.returncode == 2 and "unknown argument --nope" in r.stderr
    for bad in (
        ("--samples", "x"),
        ("--repeats", "0"),
        ("--label", "a b"),
        ("--label", "a;b"),
        ("--pin", "2,"),
        ("--pin", "x"),
        ("--threads", "0"),
    ):
        r = _run(tmp_path, *bad)
        assert r.returncode == 2, bad
    r = _run(tmp_path, "--help")
    assert r.returncode == 0 and "jetson_load_bench.sh [--bundle DIR]" in r.stdout
