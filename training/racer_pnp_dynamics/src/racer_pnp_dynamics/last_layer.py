"""Python reference of the planner's between-lap last-layer adaptation (racer_planner
last_layer_adaptation.hpp, PLAN_PNP2 P7 step 3, owner decision 5 of PLAN_PNP2).

The residual is r_i = output_scale_i * (row_i . [h2; 1]) with h2 the second hidden layer's
activations, so each row of the last layer is a linear model on H + 1 features (2 x 9 numbers for
the 4-8-8-2 dyn-v0.11). Only row 0 (dv_dt) is estimated: the wheel speed is the only measurement
on the car, so row 1 (the yaw rate) stays the bundle's.

Each comparison window gives the sensitivity S of the shadow's end speed to row 0 (the shadow runs
with the APPLIED row) and the error e = measured - shadow, one sample of e = S . (row0 - applied).
Recursive least squares (normalised by error_sigma_mps, forgetting per window, covariance ceiling)
estimates row 0 from the bundle's as the prior, clamped to a box around the bundle (each weight
within max(box_fraction * |w|, box_abs)). A clean lap boundary applies the estimate; an unclean one
(or a lap with a non-finite window) puts the bundle back and restarts the estimate.

Line for line the C++ class, in plain Python floats and the same summation order, so the two agree
far inside the 1e-9 the parity fixture checks (`write_parity_fixture`, committed at
ros_ws/src/racer_planner/test/fixtures/last_layer_rls/parity.csv and replayed by the C++ test).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

MAX_ROW = 33  # kLastLayerMaxRow: H + 1 for H <= 32


@dataclass(frozen=True)
class LastLayerParams:
    enabled: bool = True
    forgetting: float = 0.98  # per window
    initial_variance: float = 0.01
    variance_max: float = 0.1
    error_sigma_mps: float = 0.05
    box_fraction: float = 0.2
    box_abs: float = 0.05
    min_speed_mps: float = 0.3
    min_dt_s: float = 0.05
    max_dt_s: float = 2.0
    window_s: float = 0.5
    innovation_max_mps2: float = 4.0


@dataclass
class LapStatus:
    enabled: bool = False
    lap_index: int = 0
    clean: bool = False
    applied: bool = False
    windows_used: int = 0
    windows_skipped: int = 0
    innovation_rms_mps: float = 0.0
    innovation_mean_mps: float = 0.0
    drift_max_box: float = 0.0
    drift_rms: float = 0.0
    at_box: int = 0
    laps: int = 0
    resets: int = 0


def _finite_or(x: float, fallback: float) -> float:
    return x if math.isfinite(x) else fallback


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else min(x, hi)  # min(x, hi) is `hi < x ? hi : x`, as in the C++


class LastLayerAdaptation:
    """Line for line the C++ LastLayerAdaptation."""

    def __init__(self, params: LastLayerParams, bundle_rows) -> None:
        p = params
        iv = max(1e-9, _finite_or(p.initial_variance, 0.01))
        self.p = replace(
            p,
            forgetting=_clamp(_finite_or(p.forgetting, 0.98), 0.9, 1.0),
            box_fraction=_clamp(_finite_or(p.box_fraction, 0.0), 0.0, 0.2),
            box_abs=_clamp(_finite_or(p.box_abs, 0.0), 0.0, 0.05),
            initial_variance=iv,
            variance_max=max(iv, _finite_or(p.variance_max, 0.1)),
            error_sigma_mps=p.error_sigma_mps
            if math.isfinite(p.error_sigma_mps) and p.error_sigma_mps > 0.0
            else 0.05,
        )
        self.bundle = [float(w) for w in bundle_rows]
        self.applied = list(self.bundle)
        size = len(self.bundle)
        ok = size % 2 == 0 and size >= 4 and size // 2 <= MAX_ROW
        ok = ok and all(math.isfinite(w) for w in self.bundle)
        self.lap_bad = False
        self.lap_used = 0
        self.lap_skipped = 0
        self.lap_err_sum = 0.0
        self.lap_err_sq = 0.0
        self.laps = 0
        self.resets = 0
        self.last = LapStatus()
        if not ok:
            self.p = replace(self.p, enabled=False)
            self.n = 0
            self.half: list[float] = []
            self.theta: list[float] = []
            self.P: list[list[float]] = []
            return
        self.n = size // 2
        self.half = [
            max(self.p.box_fraction * abs(self.bundle[j]), self.p.box_abs) for j in range(self.n)
        ]
        self._restart_estimate()

    def _restart_estimate(self) -> None:
        n = self.n
        self.theta = [self.bundle[i] for i in range(n)]
        self.P = [[self.p.initial_variance if i == j else 0.0 for j in range(n)] for i in range(n)]

    def reset(self) -> None:
        self._restart_estimate()
        self.applied = list(self.bundle)
        self.lap_bad = False
        self.lap_used = self.lap_skipped = 0
        self.lap_err_sum = self.lap_err_sq = 0.0
        self.resets += 1

    def _bad(self) -> bool:
        self.lap_skipped += 1
        self.lap_bad = True
        self._restart_estimate()
        return False

    def update(self, sensitivity, error_mps, v_start, span_s, forward) -> bool:
        p, n = self.p, self.n
        if not p.enabled:
            return False
        s = [float(x) for x in sensitivity[:n]]
        if not all(math.isfinite(x) for x in [*s, error_mps, v_start, span_s]):
            return self._bad()
        if (
            not forward
            or v_start < p.min_speed_mps
            or span_s < p.min_dt_s
            or span_s > p.max_dt_s
            or abs(error_mps) > p.innovation_max_mps2 * span_s
        ):
            self.lap_skipped += 1
            return False
        lam = p.forgetting
        phi = [s[j] / p.error_sigma_mps for j in range(n)]
        e = error_mps / p.error_sigma_mps
        pred = 0.0
        for j in range(n):
            pred += phi[j] * (self.theta[j] - self.applied[j])
        eps = e - pred
        P = self.P
        pphi = []
        for i in range(n):
            acc = 0.0
            for j in range(n):
                acc += P[i][j] * phi[j]
            pphi.append(acc)
        denom = lam
        for i in range(n):
            denom += phi[i] * pphi[i]
        if not (denom > 0.0) or not math.isfinite(denom):
            return self._bad()
        k = [pphi[i] / denom for i in range(n)]
        for i in range(n):
            self.theta[i] += k[i] * eps
        for i in range(n):
            for j in range(i, n):
                v = 0.5 * ((P[i][j] - k[i] * pphi[j]) + (P[j][i] - k[j] * pphi[i])) / lam
                P[i][j] = v
                P[j][i] = v
        dmax = 0.0
        for i in range(n):
            dmax = max(dmax, P[i][i])
        if dmax > p.variance_max:
            sc = p.variance_max / dmax
            for i in range(n):
                for j in range(n):
                    P[i][j] *= sc
        sane = all(math.isfinite(self.theta[i]) and P[i][i] >= 0.0 for i in range(n))
        sane = sane and all(math.isfinite(x) for row in P for x in row)
        if not sane:
            return self._bad()
        for j in range(n):
            b = self.bundle[j]
            self.theta[j] = _clamp(self.theta[j], b - self.half[j], b + self.half[j])
        self.lap_used += 1
        self.lap_err_sum += error_mps
        self.lap_err_sq += error_mps * error_mps
        return True

    def lap_end(self, lap_index: int, clean: bool) -> LapStatus:
        s = LapStatus(enabled=self.p.enabled, lap_index=lap_index, clean=clean)
        self.laps += 1
        if self.p.enabled:
            if clean and not self.lap_bad:
                for j in range(self.n):
                    self.applied[j] = self.theta[j]
                s.applied = True
            else:
                self._restart_estimate()
                self.applied = list(self.bundle)
                self.resets += 1
            s.windows_used = self.lap_used
            s.windows_skipped = self.lap_skipped
            if self.lap_used > 0:
                s.innovation_rms_mps = math.sqrt(self.lap_err_sq / self.lap_used)
                s.innovation_mean_mps = self.lap_err_sum / self.lap_used
            sq = 0.0
            for j in range(self.n):
                b, a = self.bundle[j], self.applied[j]
                d = a - b
                sq += d * d
                if self.half[j] > 0.0:
                    s.drift_max_box = max(s.drift_max_box, min(1.0, abs(d) / self.half[j]))
                if a == b - self.half[j] or a == b + self.half[j]:
                    s.at_box += 1
            s.drift_rms = math.sqrt(sq / self.n)
        self.lap_bad = False
        self.lap_used = self.lap_skipped = 0
        self.lap_err_sum = self.lap_err_sq = 0.0
        s.laps = self.laps
        s.resets = self.resets
        self.last = s
        return s


# -- the parity fixture ------------------------------------------------------------------------

PARITY_HIDDEN = 8  # dyn-v0.11's width: 2 x 9
N_IN = 13  # update: 9 sensitivities, error, v_start, span, forward; lap: lap_index, clean
LAP_FIELDS = (
    "applied_flag",
    "windows_used",
    "windows_skipped",
    "innovation_rms_mps",
    "innovation_mean_mps",
    "drift_max_box",
    "drift_rms",
    "at_box",
    "laps",
    "resets",
)


def parity_header(n: int = PARITY_HIDDEN + 1) -> str:
    cols = ["kind", *[f"in{i}" for i in range(N_IN)], "ret"]
    cols += [f"theta{j}" for j in range(n)] + [f"applied{j}" for j in range(n)]
    cols += [f"pdiag{j}" for j in range(n)] + list(LAP_FIELDS)
    return ",".join(cols)


def _fmt(x: float) -> str:
    return repr(float(x))


def _q(x: float) -> float:
    """A random draw rounded to 1e-9: numpy's normal sampler differs in the last bit between
    macOS and Linux, and the fixture must come out byte-identical on both."""
    return round(float(x), 9)


def parity_rows(seed: int = 20261205, n_ops: int = 600) -> list[str]:
    """A seeded sequence of windows and lap boundaries with the state after each: the bundle row
    first (kind `bundle`, its 18 numbers in in0..), then `update` and `lap` rows. Covers every
    branch: used, gated (not forward, slow, short, long, outlier), non-finite, clamped at the box,
    clean and unclean laps."""
    n = PARITY_HIDDEN + 1
    rng = np.random.default_rng(seed)
    bundle = [_q(x) for x in rng.normal(0.0, 0.4, 2 * n)]
    bundle[3] = 0.0  # a zero weight: the box is box_abs wide
    est = LastLayerAdaptation(LastLayerParams(), bundle)
    true_row = [b + _q(d) for b, d in zip(bundle[:n], rng.normal(0.0, 0.08, n))]
    width = len(parity_header().split(","))
    rows = ["bundle," + ",".join(_fmt(w) for w in bundle) + ",0" * (width - 1 - 2 * n)]
    lap = 0
    for op in range(n_ops):
        if op % 50 == 49:
            lap += 1
            clean = bool(rng.uniform() < 0.75)
            st = est.lap_end(lap, clean)
            ins = [float(lap), 1.0 if clean else 0.0] + [0.0] * (N_IN - 2)
            extra = [
                1.0 if st.applied else 0.0,
                st.windows_used,
                st.windows_skipped,
                st.innovation_rms_mps,
                st.innovation_mean_mps,
                st.drift_max_box,
                st.drift_rms,
                st.at_box,
                st.laps,
                st.resets,
            ]
            kind, ret = "lap", 0
        else:
            s = [_q(x) for x in rng.uniform(-0.25, 0.25, n)]
            s[n - 1] = _q(rng.uniform(0.05, 0.25))  # the bias feature is 1: S grows with dt
            err = sum(s[j] * (true_row[j] - est.applied[j]) for j in range(n))
            err += _q(rng.normal(0.0, 0.01))
            v0, span, fwd = _q(rng.uniform(0.35, 1.4)), 0.5, True
            pick = int(rng.integers(0, 40))
            if pick == 0:
                fwd = False
            elif pick == 1:
                v0 = 0.1
            elif pick == 2:
                span = 0.02
            elif pick == 3:
                span = 2.5
            elif pick == 4:
                err = 3.0
            elif pick == 5 and op > 300:
                err = math.nan
            elif pick == 6:
                err = 50.0 * err  # pushes the estimate onto the box
                err = max(-1.9, min(1.9, err))
            ret = 1 if est.update(s, err, v0, span, fwd) else 0
            ins = [*s, err, v0, span, 1.0 if fwd else 0.0]
            extra = [0.0] * len(LAP_FIELDS)
            kind = "update"
        state = list(est.theta) + list(est.applied[:n]) + [est.P[j][j] for j in range(n)] + extra
        rows.append(",".join([kind, *(_fmt(x) for x in ins), str(ret), *(_fmt(x) for x in state)]))
    return rows


def write_parity_fixture(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join([parity_header(), *parity_rows()]) + "\n", encoding="utf-8")


def main() -> None:  # pragma: no cover - the regeneration entry point
    import argparse

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out", type=Path, help="parity.csv to write")
    write_parity_fixture(ap.parse_args().out)


if __name__ == "__main__":  # pragma: no cover
    main()
