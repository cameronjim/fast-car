"""tools/jetson_load_bench.sh (PLAN_PNP P1): the command it runs in the stack container and the
verdict it prints, with a fake `docker` (DOCKER=...) that records its arguments."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "jetson_load_bench.sh"

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


def _fake_docker(tmp_path: Path, running: str = "true", bench_exit: int = 0) -> Path:
    log = tmp_path / "calls.log"
    fake = tmp_path / "docker"
    fake.write_text(
        "#!/usr/bin/env bash\n"
        f'printf "%s\\n" "$*" >> "{log}"\n'
        'if [ "$1" = inspect ]; then echo ' + running + "; exit 0; fi\n"
        'case "$*" in\n'
        '  *"node list"*) printf "/rosbag2_recorder\\n/sllidar_node\\n"; exit 0 ;;\n'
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


def test_pass_runs_the_bench_in_the_stack_with_the_default_budget(tmp_path: Path) -> None:
    r = _run(tmp_path)
    assert r.returncode == 0, r.stderr
    assert "VERDICT: PASS" in r.stdout
    calls = (tmp_path / "calls.log").read_text().splitlines()
    bench = [c for c in calls if "mppi_bench" in c]
    assert len(bench) == 1
    assert bench[0].startswith("exec car-stack bash -lc ")
    assert (
        "ros2 run racer_planner mppi_bench --bundle '/workspace/data/pnp/models/dyn-v0.1-2026-11-12' "
        "--samples 512 --solves 2000 --background-load" in bench[0]
    )
    assert "--budget-ms" not in bench[0]  # the tool's own default, 12 ms
    assert "stack: rosbag2_recorder running" in r.stdout
    assert "stack: WARNING camera_usb not in the graph" in r.stdout


def test_over_budget_is_fail_and_another_code_is_error(tmp_path: Path) -> None:
    r = _run(tmp_path, bench_exit=1)
    assert r.returncode == 1 and "VERDICT: FAIL" in r.stdout
    r = _run(tmp_path, bench_exit=127)
    assert r.returncode == 2 and "VERDICT: ERROR (mppi_bench exit 127" in r.stdout


def test_bundle_and_container_arguments(tmp_path: Path) -> None:
    r = _run(tmp_path, "--bundle", "/m/dyn-x", "--container", "stack2")
    assert r.returncode == 0
    calls = (tmp_path / "calls.log").read_text()
    assert "inspect -f {{.State.Running}} stack2" in calls
    assert "exec stack2 bash -lc" in calls and "--bundle '/m/dyn-x'" in calls


def test_mlp_flags_pass_through_to_the_bench(tmp_path: Path) -> None:
    r = _run(tmp_path, "--bundle", "/m/dyn-x", "--fast-mlp", "--float32-mlp")
    assert r.returncode == 0, r.stderr
    bench = [c for c in (tmp_path / "calls.log").read_text().splitlines() if "mppi_bench" in c]
    assert "--background-load --fast-mlp --float32-mlp" in bench[0]
    assert "mlp flags: --fast-mlp --float32-mlp" in r.stdout


def test_no_mlp_flags_by_default(tmp_path: Path) -> None:
    r = _run(tmp_path)
    bench = [c for c in (tmp_path / "calls.log").read_text().splitlines() if "mppi_bench" in c]
    assert "--fast-mlp" not in bench[0] and "--float32-mlp" not in bench[0]
    assert "mlp flags: none" in r.stdout


def test_a_stopped_stack_or_a_bad_argument_is_an_error(tmp_path: Path) -> None:
    r = _run(tmp_path, running="false")
    assert r.returncode == 2 and "VERDICT: ERROR" in r.stdout and "not running" in r.stderr
    assert "mppi_bench" not in (tmp_path / "calls.log").read_text()
    r = _run(tmp_path, "--nope")
    assert r.returncode == 2 and "unknown argument --nope" in r.stderr
    r = _run(tmp_path, "--help")
    assert r.returncode == 0 and "jetson_load_bench.sh [--bundle DIR]" in r.stdout
