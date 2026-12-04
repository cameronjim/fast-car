"""L1: PLAN_PNP2 P8, the learned confidence table: its contract, the monotone map, the bundle
entry (checksummed payload file, refused when wrong) and its use in the core."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from bundle_fixture import write_bundle
from racer_track_perception import bundle as bd
from racer_track_perception import core
from racer_track_perception import errors as er
from racer_track_perception import track as tr
from racer_track_perception.confidence import FEATURES, ConfidenceTable, track_features
from racer_track_perception.runtime import CircConv1dV0
from racer_track_perception.vehicle import LiveVehicle
from scan_fixture import SCAN, corridor_ranges

KIND = "track_perception"


def table_dict(**over: Any) -> dict[str, Any]:
    d = {
        "version": 1,
        "features": list(FEATURES),
        "horizon_stations": 8,
        "target_error_m": 0.10,
        "mean": [10.0, 0.05, 0.01, -3.0],
        "scale": [4.0, 0.05, 0.02, 0.5],
        "weights": [0.8, -0.6, -0.4, -0.7],
        "bias": 1.2,
        "temperature": 1.3,
    }
    d.update(over)
    return d


def a_track(valid: int = 12, residual: float = 0.04, intrusion: float = 0.0, sigma: float = 0.05):
    t = tr.LocalTrackData()
    t.x_m = np.arange(tr.K_STATIONS, dtype=np.float32) * 0.2
    t.half_width_left_m[:] = 0.5
    t.half_width_right_m[:] = 0.5
    t.sigma_m[:] = sigma
    t.valid_count = valid
    t.boundary_residual_m = residual
    t.intrusion_fraction = intrusion
    return t


def test_round_trip_and_values_in_the_unit_interval() -> None:
    t = ConfidenceTable.from_dict(table_dict())
    assert ConfidenceTable.from_dict(t.to_dict()) == t
    c = t.predict(a_track())
    assert 0.0 < c < 1.0


@pytest.mark.parametrize(
    ("change", "match"),
    [
        ({"version": 2}, "version"),
        ({"features": ["valid_count"]}, "features"),
        ({"horizon_stations": 1}, "horizon"),
        ({"horizon_stations": 17}, "horizon"),
        ({"target_error_m": 0.0}, "target"),
        ({"scale": [4.0, 0.0, 0.02, 0.5]}, "positive"),
        ({"temperature": -1.0}, "positive"),
        ({"weights": [0.8, -0.6, -0.4]}, "one value per feature"),
        ({"weights": [-0.1, -0.6, -0.4, -0.7]}, "monotone"),
        ({"weights": [0.8, 0.6, -0.4, -0.7]}, "monotone"),
        ({"bias": float("nan")}, "finite"),
    ],
)
def test_a_table_this_code_does_not_implement_is_refused(change: dict, match: str) -> None:
    with pytest.raises(ValueError, match=match):
        ConfidenceTable.from_dict(table_dict(**change))


def test_the_map_is_monotone_in_every_feature() -> None:
    t = ConfidenceTable.from_dict(table_dict())
    vs = [t.predict(a_track(valid=v)) for v in range(2, 17)]
    assert np.all(np.diff(vs) >= 0.0)
    rs = [t.predict(a_track(residual=r)) for r in np.linspace(0.0, 0.5, 11)]
    assert np.all(np.diff(rs) <= 0.0)
    ins = [t.predict(a_track(intrusion=i)) for i in np.linspace(0.0, 0.5, 11)]
    assert np.all(np.diff(ins) <= 0.0)
    ss = [t.predict(a_track(sigma=s)) for s in np.linspace(0.01, 0.25, 11)]
    assert np.all(np.diff(ss) <= 0.0)


def test_an_unusable_track_has_confidence_zero() -> None:
    t = ConfidenceTable.from_dict(table_dict())
    assert t.predict(tr.no_track()) == 0.0
    assert t.predict(a_track(residual=math.nan)) == 0.0
    assert track_features(a_track(intrusion=math.nan), 8) is None
    f = track_features(a_track(valid=12, residual=2.0, intrusion=-1.0, sigma=0.05), 8)
    assert f is not None and f[1] == 1.0 and f[2] == 0.0  # clipped to [0, 1]
    assert f[3] == pytest.approx(math.log(0.05), abs=1e-6)


def with_table(directory: Path, body: str, sha: str | None = None, listed: bool = True):
    (directory).mkdir(parents=True, exist_ok=True)
    (directory / "confidence.json").write_text(body)

    def mutate(m: dict[str, Any]) -> None:
        m["io"]["confidence"] = {"file": "confidence.json", "version": 1}
        if listed:
            m["payload"].append(
                {
                    "file": "confidence.json",
                    "sha256": sha or hashlib.sha256(body.encode()).hexdigest(),
                }
            )

    return mutate


def test_a_bundle_with_a_table_loads_it(tmp_path: Path, live: LiveVehicle) -> None:
    body = json.dumps(table_dict())
    path = write_bundle(tmp_path / "b", live, with_table(tmp_path / "b", body))
    b = bd.load_bundle(path, KIND, live)
    assert b.confidence_table == ConfidenceTable.from_dict(table_dict())
    plain = write_bundle(tmp_path / "p", live)
    assert bd.load_bundle(plain, KIND, live).confidence_table is None


def test_a_wrong_table_refuses_the_bundle(tmp_path: Path, live: LiveVehicle) -> None:
    body = json.dumps(table_dict())
    bad_sha = write_bundle(tmp_path / "s", live, with_table(tmp_path / "s", body, sha="0" * 64))
    with pytest.raises(er.ChecksumMismatch):
        bd.load_bundle(bad_sha, KIND, live)
    unlisted = write_bundle(tmp_path / "u", live, with_table(tmp_path / "u", body, listed=False))
    with pytest.raises(er.PayloadMissing):
        bd.load_bundle(unlisted, KIND, live)
    signs = json.dumps(table_dict(weights=[-0.8, -0.6, -0.4, -0.7]))
    broken = write_bundle(tmp_path / "w", live, with_table(tmp_path / "w", signs))
    with pytest.raises(er.IoContractMismatch, match="monotone"):
        bd.load_bundle(broken, KIND, live)

    def wrong_version(m: dict[str, Any]) -> None:
        with_table(tmp_path / "v", body)(m)
        m["io"]["confidence"]["version"] = 2

    with pytest.raises(er.ManifestInvalid):
        bd.load_bundle(write_bundle(tmp_path / "v", live, wrong_version), KIND, live)


def test_the_core_sets_the_confidence_of_the_net_track_only(
    tmp_path: Path, live: LiveVehicle
) -> None:
    body = json.dumps(table_dict())
    b = bd.load_bundle(
        write_bundle(tmp_path / "b", live, with_table(tmp_path / "b", body)), KIND, live
    )
    net = CircConv1dV0.from_npz(b.payload_path("weights.npz"))
    table = b.confidence_table
    with_c = core.TrackPerceiver(core.BACKEND_NET, live, net=net, confidence_table=table)
    without = core.TrackPerceiver(core.BACKEND_NET, live, net=net)
    geo = core.TrackPerceiver(core.BACKEND_GEOMETRIC, live, confidence_table=table)
    ranges = corridor_ranges(live)
    args = (
        ranges,
        SCAN["angle_min"],
        SCAN["angle_increment"],
        SCAN["range_min"],
        SCAN["range_max"],
    )
    t = with_c.process(*args)
    assert 0.0 <= t.confidence <= 1.0
    assert t.confidence == pytest.approx(table.predict(t))
    assert math.isnan(without.process(*args).confidence)
    assert math.isnan(geo.process(*args).confidence)
    # everything else about the track is unchanged by the table
    u = without.process(*args)
    assert np.array_equal(t.x_m, u.x_m) and t.valid_count == u.valid_count
